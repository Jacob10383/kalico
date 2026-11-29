// Extruder stepper pulse time generation
//
// Copyright (C) 2018-2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stddef.h> // offsetof
#include <stdlib.h> // malloc
#include <string.h> // memset
#include "compiler.h" // __visible
#include "itersolve.h" // struct stepper_kinematics
#include "list.h" // list_node
#include "pyhelper.h" // errorf
#include "trapq.h" // move_get_distance

struct pa_params {
    double pressure_advance, active_print_time;
    struct list_node node;
};

// Without pressure advance, the extruder stepper position is:
//     extruder_position(t) = nominal_position(t)
// When pressure advance is enabled, additional filament is pushed
// into the extruder during acceleration (and retracted during
// deceleration). The formula is:
//     pa_position(t) = (nominal_position(t)
//                       + pressure_advance * nominal_velocity(t))
// Which is then "smoothed" using a weighted average:
//     smooth_position(t) = (
//         definitive_integral(pa_position(x) * (smooth_time/2 - abs(t-x)) * dx,
//                             from=t-smooth_time/2, to=t+smooth_time/2)
//         / ((smooth_time/2)**2))

// Calculate the definitive integral of the motion formula:
//   position(t) = base + t * (start_v + t * half_accel)
static double
extruder_integrate(double base, double start_v, double half_accel
                   , double start, double end)
{
    double half_v = .5 * start_v, sixth_a = (1. / 3.) * half_accel;
    double si = start * (base + start * (half_v + start * sixth_a));
    double ei = end * (base + end * (half_v + end * sixth_a));
    return ei - si;
}

// Calculate the definitive integral of time weighted position:
//   weighted_position(t) = t * (base + t * (start_v + t * half_accel))
static double
extruder_integrate_time(double base, double start_v, double half_accel
                        , double start, double end)
{
    double half_b = .5 * base, third_v = (1. / 3.) * start_v;
    double eighth_a = .25 * half_accel;
    double si = start * start * (half_b + start * (third_v + start * eighth_a));
    double ei = end * end * (half_b + end * (third_v + end * eighth_a));
    return ei - si;
}

// Integrals of the extruder position (*iext) and of the position times
// move-local time (returned) over part of a move
static double
pa_move_moments(struct move *m, struct list_head *pa_list
                , double base, double start, double end, double *iext)
{
    if (start < 0.)
        start = 0.;
    if (end > m->move_t)
        end = m->move_t;
    // Determine pressure_advance value
    int can_pressure_advance = m->axes_r.y != 0.;
    double pressure_advance = 0.;
    if (can_pressure_advance) {
        struct pa_params *pa = list_last_entry(pa_list, struct pa_params, node);
        while (unlikely(pa->active_print_time > m->print_time) &&
                !list_is_first(&pa->node, pa_list)) {
            pa = list_prev_entry(pa, node);
        }
        pressure_advance = pa->pressure_advance;
    }
    // Calculate base position and velocity with pressure advance
    base += pressure_advance * m->start_v;
    double start_v = m->start_v + pressure_advance * 2. * m->half_accel;
    // Calculate definitive integral
    double ha = m->half_accel;
    *iext = extruder_integrate(base, start_v, ha, start, end);
    return extruder_integrate_time(base, start_v, ha, start, end);
}

// Calculate the definitive integral of extruder for a given move
static double
pa_move_integrate(struct move *m, struct list_head *pa_list
                  , double base, double start, double end, double time_offset)
{
    double iext;
    double wgt_ext = pa_move_moments(m, pa_list, base, start, end, &iext);
    return wgt_ext - time_offset * iext;
}

// Calculate the definitive integral of the extruder over a range of moves
// by walking them (used when the window array can't be allocated)
static double
pa_range_walk(struct move *m, double move_time
              , struct list_head *pa_list, double hst)
{
    // Calculate integral for the current move
    double res = 0., start = move_time - hst, end = move_time + hst;
    double start_base = m->start_pos.x;
    res += pa_move_integrate(m, pa_list, 0., start, move_time, start);
    res -= pa_move_integrate(m, pa_list, 0., move_time, end, end);
    // Integrate over previous moves
    struct move *prev = m;
    while (unlikely(start < 0.)) {
        prev = list_prev_entry(prev, node);
        start += prev->move_t;
        double base = prev->start_pos.x - start_base;
        res += pa_move_integrate(prev, pa_list, base, start
                                 , prev->move_t, start);
    }
    // Integrate over future moves
    while (unlikely(end > m->move_t)) {
        end -= m->move_t;
        m = list_next_entry(m, node);
        double base = m->start_pos.x - start_base;
        res -= pa_move_integrate(m, pa_list, base, 0., end, end);
    }
    return res;
}

// With many short moves inside the smoothing window, walking and
// integrating every move on each call is slow, so the moves around the
// current move are kept in an array along with running sums of their
// integrals.  Each call then only integrates the moves at the window
// edges.  Sums restart after the current move and are taken relative to
// its end, so a long current move doesn't swamp the short moves after
// it (no call sums moves on both sides of it).  The array is rebuilt for
// each move and dropped by the post callback (and keyed on
// last_flush_time), so the move pointers in it are only used while the
// move list can't change.
struct pa_win_entry {
    struct move *m;
    double start, origin, sum0, sum1;
};

struct pa_window {
    struct move *key;
    double key_print_time, key_flush_time;
    struct pa_win_entry *entries;
    int count, alloc, key_index;
};

static int
pa_window_build(struct pa_window *w, struct move *m, double flush_time
                , struct trapq *tq, struct list_head *pa_list, double hst)
{
    struct move *fm = m;
    double start = 0.;
    while (start > -hst && !list_is_first(&fm->node, &tq->moves)) {
        fm = list_prev_entry(fm, node);
        start -= fm->move_t;
    }
    // Running sums start after the first entry (which is never summed)
    double sum0 = 0., sum1 = 0., origin = 0.;
    int n = 0, past_m = 0;
    for (;;) {
        if (n >= w->alloc) {
            int alloc = w->alloc ? w->alloc * 2 : 64;
            struct pa_win_entry *entries = realloc(
                w->entries, alloc * sizeof(*entries));
            if (!entries) {
                w->key = NULL;
                return -1;
            }
            w->entries = entries;
            w->alloc = alloc;
        }
        if (fm == m) {
            past_m = 1;
            w->key_index = n;
        }
        if (past_m ? fm == m : start > 0.)
            // Keep start times sorted despite rounding
            start = 0.;
        struct pa_win_entry *e = &w->entries[n++];
        e->m = fm;
        e->start = start;
        e->origin = origin;
        e->sum0 = sum0;
        e->sum1 = sum1;
        if (start + fm->move_t >= m->move_t + hst
            || list_is_last(&fm->node, &tq->moves))
            break;
        if (fm == m) {
            sum0 = sum1 = 0.;
            origin = m->move_t;
        } else if (n > 1) {
            double base = fm->start_pos.x - m->start_pos.x, i0;
            double i1 = pa_move_moments(fm, pa_list, base, 0., fm->move_t
                                        , &i0);
            sum0 += i0;
            sum1 += i1 + (start - origin) * i0;
        }
        start += fm->move_t;
        fm = list_next_entry(fm, node);
    }
    w->count = n;
    w->key = m;
    w->key_print_time = m->print_time;
    w->key_flush_time = flush_time;
    return 0;
}

// Find the last window entry starting at or before time t
static int
pa_window_find(struct pa_window *w, int lo, double t)
{
    int hi = w->count - 1;
    while (lo < hi) {
        int mid = (lo + hi + 1) / 2;
        if (w->entries[mid].start <= t)
            lo = mid;
        else
            hi = mid - 1;
    }
    return lo;
}

// Integral of the extruder position times (t - c) from time a (in entry
// ia) to b (in entry ib)
static double
pa_window_integrate(struct pa_window *w, struct list_head *pa_list
                    , int ia, int ib, double a, double b, double c)
{
    struct pa_win_entry *ea = &w->entries[ia], *eb = &w->entries[ib];
    double start_base = w->key->start_pos.x;
    double res = pa_move_integrate(ea->m, pa_list
                                   , ea->m->start_pos.x - start_base
                                   , a - ea->start, b - ea->start
                                   , c - ea->start);
    if (ia == ib)
        return res;
    if (ib > ia + 1) {
        struct pa_win_entry *ef = ea + 1;
        res += ((eb->sum1 - ef->sum1)
                - (c - ef->origin) * (eb->sum0 - ef->sum0));
    }
    res += pa_move_integrate(eb->m, pa_list, eb->m->start_pos.x - start_base
                             , 0., b - eb->start, c - eb->start);
    return res;
}

// Calculate the definitive integral of the extruder over a range of moves
static double
pa_range_integrate(struct move *m, double move_time
                   , struct list_head *pa_list, double hst
                   , struct pa_window *w, double flush_time
                   , struct trapq *tq)
{
    double start = move_time - hst, end = move_time + hst;
    if (start >= 0. && end <= m->move_t)
        // Window inside the current move
        return (pa_move_integrate(m, pa_list, 0., start, move_time, start)
                - pa_move_integrate(m, pa_list, 0., move_time, end, end));
    if ((w->key != m || w->key_print_time != m->print_time
         || w->key_flush_time != flush_time)
        && pa_window_build(w, m, flush_time, tq, pa_list, hst))
        return pa_range_walk(m, move_time, pa_list, hst);
    // move_time is in the key move; pin it there so neither half sums
    // moves on both sides of it (a lookup at its very end would land on
    // the next move)
    int mi = w->key_index;
    int ia = pa_window_find(w, 0, start), ib = pa_window_find(w, mi, end);
    if (ia > mi)
        ia = mi;
    // An edge inside a long neighbouring move (a slow purge, say) sits at
    // a large time into it, where the reordered sums round differently
    // from the walk; those windows hold few moves, so just walk them
    if ((ia != mi && w->entries[ia].m->move_t > hst)
        || (ib != mi && w->entries[ib].m->move_t > hst))
        return pa_range_walk(m, move_time, pa_list, hst);
    return (pa_window_integrate(w, pa_list, ia, mi, start, move_time, start)
            - pa_window_integrate(w, pa_list, mi, ib, move_time, end, end));
}

struct extruder_stepper {
    struct stepper_kinematics sk;
    struct list_head pa_list;
    double half_smooth_time, inv_half_smooth_time2;
    struct pa_window win;
};

static void
extruder_post_cb(struct stepper_kinematics *sk)
{
    struct extruder_stepper *es = container_of(sk, struct extruder_stepper, sk);
    es->win.key = NULL;
}

static double
extruder_calc_position(struct stepper_kinematics *sk, struct move *m
                       , double move_time)
{
    struct extruder_stepper *es = container_of(sk, struct extruder_stepper, sk);
    double hst = es->half_smooth_time;
    if (!hst)
        // Pressure advance not enabled
        return m->start_pos.x + move_get_distance(m, move_time);
    // Apply pressure advance and average over smooth_time
    double area = pa_range_integrate(m, move_time, &es->pa_list, hst
                                     , &es->win, sk->last_flush_time
                                     , sk->tq);
    return m->start_pos.x + area * es->inv_half_smooth_time2;
}

void __visible
extruder_set_pressure_advance(struct stepper_kinematics *sk, double print_time
                              , double pressure_advance, double smooth_time)
{
    struct extruder_stepper *es = container_of(sk, struct extruder_stepper, sk);
    double hst = smooth_time * .5, old_hst = es->half_smooth_time;
    es->half_smooth_time = hst;
    es->win.key = NULL;
    es->sk.gen_steps_pre_active = es->sk.gen_steps_post_active = hst;

    // Cleanup old pressure advance parameters
    double cleanup_time = sk->last_flush_time - (old_hst > hst ? old_hst : hst);
    struct pa_params *first_pa = list_first_entry(
            &es->pa_list, struct pa_params, node);
    while (!list_is_last(&first_pa->node, &es->pa_list)) {
        struct pa_params *next_pa = list_next_entry(first_pa, node);
        if (next_pa->active_print_time >= cleanup_time) break;
        list_del(&first_pa->node);
        free(first_pa);
        first_pa = next_pa;
    }

    if (! hst)
        return;
    es->inv_half_smooth_time2 = 1. / (hst * hst);

    if (list_last_entry(&es->pa_list, struct pa_params, node)->pressure_advance
            == pressure_advance) {
        // Retain old pa_params
        return;
    }
    // Add new pressure advance parameters
    struct pa_params *pa = malloc(sizeof(*pa));
    memset(pa, 0, sizeof(*pa));
    pa->pressure_advance = pressure_advance;
    pa->active_print_time = print_time;
    list_add_tail(&pa->node, &es->pa_list);
}

struct stepper_kinematics * __visible
extruder_stepper_alloc(void)
{
    struct extruder_stepper *es = malloc(sizeof(*es));
    memset(es, 0, sizeof(*es));
    es->sk.calc_position_cb = extruder_calc_position;
    es->sk.active_flags = AF_X;
    es->sk.post_cb = extruder_post_cb;
    list_init(&es->pa_list);
    struct pa_params *pa = malloc(sizeof(*pa));
    memset(pa, 0, sizeof(*pa));
    list_add_tail(&pa->node, &es->pa_list);
    return &es->sk;
}

void __visible
extruder_stepper_free(struct stepper_kinematics *sk)
{
    struct extruder_stepper *es = container_of(sk, struct extruder_stepper, sk);
    while (!list_empty(&es->pa_list)) {
        struct pa_params *pa = list_first_entry(
                &es->pa_list, struct pa_params, node);
        list_del(&pa->node);
        free(pa);
    }
    free(es->win.entries);
    free(sk);
}
