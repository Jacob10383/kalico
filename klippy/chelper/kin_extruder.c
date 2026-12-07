// Extruder stepper pulse time generation
//
// Copyright (C) 2018-2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <math.h> // INFINITY, isfinite
#include <stddef.h> // offsetof
#include <stdlib.h> // malloc
#include <string.h> // memcmp, memset
#include "compiler.h" // __visible
#include "itersolve.h" // struct stepper_kinematics
#include "list.h" // list_node
#include "pyhelper.h" // errorf
#include "trapq.h" // move_get_distance

#define PA_CURVE_MIN_KNOTS 2
#define PA_CURVE_MAX_KNOTS 1025
#define PA_CURVE_WEIGHT_MIN 1e-15
#define PA_MAX_SMOOTH_TIME 10.0

struct pa_params {
    double pressure_advance, active_print_time;
    struct list_node node;
    int n_seg;
    double inv_dv, v_max, tail_a, tail_m;
    double coef[][4];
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
struct pa_vel_sums {
    double vsum0, vsum1;
};

struct pa_win_entry {
    struct move *m;
    double start, origin, sum0, sum1;
};

struct pa_window {
    struct move *key;
    double key_print_time, key_flush_time;
    struct pa_win_entry *entries;
    struct pa_vel_sums *vsums;
    int count, alloc, vsums_alloc, key_index, have_vel;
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
    w->have_vel = 0;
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

// Integrals of PA-enabled velocity (*ivel) and of velocity times move-local
// time (returned) over part of a move
static double
pa_vel_moments(struct move *m, double start, double end, double *ivel)
{
    if (m->axes_r.y == 0.) {
        *ivel = 0.;
        return 0.;
    }
    if (start < 0.)
        start = 0.;
    if (end > m->move_t)
        end = m->move_t;
    if (end <= start) {
        *ivel = 0.;
        return 0.;
    }
    double sv = m->start_v, ha = m->half_accel;
    double si0 = start * (sv + start * ha);
    double ei0 = end * (sv + end * ha);
    *ivel = ei0 - si0;
    double half_v = .5 * sv, twothirds_a = (2. / 3.) * ha;
    double si1 = start * start * (half_v + start * twothirds_a);
    double ei1 = end * end * (half_v + end * twothirds_a);
    return ei1 - si1;
}

static double
pa_vel_integrate(struct move *m, double start, double end, double time_offset)
{
    double ivel;
    double wgt_vel = pa_vel_moments(m, start, end, &ivel);
    return wgt_vel - time_offset * ivel;
}

// Integrate PA-enabled velocity times (t - c) over [a, b] relative to m's
// start by walking moves (OOM and long-neighbour fallback)
static double
pa_vel_walk_range(struct move *m, struct trapq *tq
                  , double a, double b, double c)
{
    double res = 0.;
    if (b > 0. && a < m->move_t)
        res += pa_vel_integrate(m, a, b, c);
    if (unlikely(a < 0.)) {
        struct move *prev = m;
        double pa = a, pb = b, pc = c;
        while (pa < 0. && !list_is_first(&prev->node, &tq->moves)) {
            prev = list_prev_entry(prev, node);
            pa += prev->move_t;
            pb += prev->move_t;
            pc += prev->move_t;
            if (pb > 0.)
                res += pa_vel_integrate(prev, pa, pb, pc);
        }
    }
    if (unlikely(b > m->move_t)) {
        struct move *next = m;
        double na = a, nb = b, nc = c;
        while (nb > next->move_t && !list_is_last(&next->node, &tq->moves)) {
            double mt = next->move_t;
            na -= mt;
            nb -= mt;
            nc -= mt;
            next = list_next_entry(next, node);
            if (na < next->move_t)
                res += pa_vel_integrate(next, na, nb, nc);
        }
    }
    return res;
}

// Fill parallel velocity running sums for an already-built pa_window
static int
pa_window_build_vsums(struct pa_window *w)
{
    if (w->count > w->vsums_alloc) {
        int alloc = w->alloc;
        struct pa_vel_sums *vsums = realloc(w->vsums, alloc * sizeof(*vsums));
        if (!vsums)
            return -1;
        w->vsums = vsums;
        w->vsums_alloc = alloc;
    }
    double vsum0 = 0., vsum1 = 0.;
    int n = w->count, mi = w->key_index;
    for (int i = 0; i < n; i++) {
        w->vsums[i].vsum0 = vsum0;
        w->vsums[i].vsum1 = vsum1;
        if (i == n - 1)
            break;
        if (i == mi) {
            vsum0 = vsum1 = 0.;
        } else if (i > 0) {
            struct pa_win_entry *e = &w->entries[i];
            double iv0;
            double iv1 = pa_vel_moments(e->m, 0., e->m->move_t, &iv0);
            vsum0 += iv0;
            vsum1 += iv1 + (e->start - e->origin) * iv0;
        }
    }
    w->have_vel = 1;
    return 0;
}

static double
pa_vel_window_integrate(struct pa_window *w, int ia, int ib
                        , double a, double b, double c)
{
    struct pa_win_entry *ea = &w->entries[ia], *eb = &w->entries[ib];
    double res = pa_vel_integrate(ea->m, a - ea->start, b - ea->start
                                  , c - ea->start);
    if (ia == ib)
        return res;
    if (ib > ia + 1) {
        struct pa_win_entry *ef = ea + 1;
        struct pa_vel_sums *vf = &w->vsums[ia + 1], *vb = &w->vsums[ib];
        res += ((vb->vsum1 - vf->vsum1)
                - (c - ef->origin) * (vb->vsum0 - vf->vsum0));
    }
    res += pa_vel_integrate(eb->m, 0., b - eb->start, c - eb->start);
    return res;
}

static double
pa_vel_range(struct move *m, double hst, struct pa_window *w
             , double flush_time, struct trapq *tq
             , double lo, double hi, double c, int side)
{
    if (w->key != m || w->key_print_time != m->print_time
        || w->key_flush_time != flush_time)
        return pa_vel_walk_range(m, tq, lo, hi, c);
    if (!w->have_vel && pa_window_build_vsums(w))
        return pa_vel_walk_range(m, tq, lo, hi, c);
    int mi = w->key_index, ia, ib;
    if (side == 0) {
        ia = pa_window_find(w, 0, lo);
        ib = pa_window_find(w, ia, hi);
        if (ia > mi)
            ia = mi;
        if (ib > mi)
            ib = mi;
    } else {
        ia = pa_window_find(w, mi, lo);
        ib = pa_window_find(w, ia, hi);
    }
    if ((ia != mi && w->entries[ia].m->move_t > hst)
        || (ib != mi && w->entries[ib].m->move_t > hst))
        return pa_vel_walk_range(m, tq, lo, hi, c);
    return pa_vel_window_integrate(w, ia, ib, lo, hi, c);
}

// Triangle-weighted integral of PA-enabled velocity over [lo, hi] relative
// to m's start
static double
pa_vel_subinterval(struct move *m, double move_time, double hst
                   , struct pa_window *w, double flush_time
                   , struct trapq *tq, double lo, double hi)
{
    double start = move_time - hst, end = move_time + hst;
    if (lo < start)
        lo = start;
    if (hi > end)
        hi = end;
    if (hi <= lo)
        return 0.;
    if (start >= 0. && end <= m->move_t) {
        if (lo == start && hi == end)
            return (m->axes_r.y != 0.
                    ? (m->start_v + 2. * m->half_accel * move_time) * hst * hst
                    : 0.);
        double res = 0.;
        if (lo < move_time) {
            double mid = hi < move_time ? hi : move_time;
            res += pa_vel_integrate(m, lo, mid, start);
        }
        if (hi > move_time) {
            double mid = lo > move_time ? lo : move_time;
            res -= pa_vel_integrate(m, mid, hi, end);
        }
        return res;
    }
    double res = 0.;
    if (lo < move_time) {
        double mid = hi < move_time ? hi : move_time;
        res += pa_vel_range(m, hst, w, flush_time, tq, lo, mid, start, 0);
    }
    if (hi > move_time) {
        double mid = lo > move_time ? lo : move_time;
        res -= pa_vel_range(m, hst, w, flush_time, tq, mid, hi, end, 1);
    }
    return res;
}

// Exact integral of (hst - |move_time - x|) over [lo, hi] clamped to
// [move_time - hst, move_time + hst], avoiding subtractive cancellation
static double
pa_tri_weight(double move_time, double hst, double lo, double hi)
{
    double start = move_time - hst, end = move_time + hst;
    if (lo < start)
        lo = start;
    if (hi > end)
        hi = end;
    if (hi <= lo)
        return 0.;
    double d = 0.;
    if (lo < move_time) {
        double mid = hi < move_time ? hi : move_time;
        double l0 = lo - start, l1 = mid - start;
        d += .5 * (l1 - l0) * (l1 + l0);
    }
    if (hi > move_time) {
        double mid = lo > move_time ? lo : move_time;
        double r0 = end - hi, r1 = end - mid;
        d += .5 * (r1 - r0) * (r1 + r0);
    }
    return d;
}

static inline double
pa_curve_eval(const struct pa_params *p, double v)
{
    double x = v * p->inv_dv;
    if (!(x > 0.))
        return 0.;
    if (x >= p->n_seg)
        return p->tail_m ? p->tail_a + p->tail_m * (v - p->v_max) : p->tail_a;
    int i = (int)x;
    double u = x - i;
    const double *c = p->coef[i];
    return c[0] + u * (c[1] + u * (c[2] + u * c[3]));
}

struct extruder_stepper {
    struct stepper_kinematics sk;
    struct list_head pa_list;
    double half_smooth_time, inv_half_smooth_time2;
    int lut_count;
    struct pa_window win;
};

// Return effective move print_time.  The tail sentinel stands in for the
// null move trapq_add_move() will insert from the end of the last move, so
// use that end time (its own print_time may still be a stale 0).
static inline double
pa_move_print_time(struct move *m, struct trapq *tq)
{
    if (!list_is_last(&m->node, &tq->moves))
        return m->print_time;
    struct move *prev = list_prev_entry(m, node);
    if (list_is_first(&prev->node, &tq->moves))
        return INFINITY;
    return prev->print_time + prev->move_t;
}

// Map an active_print_time threshold s to the move-relative start time of the
// first move overlapping [move_time - hst, move_time + hst] whose print_time
// >= s, matching pa_move_moments()'s per-move lookup.
static double
pa_snap_window(struct pa_window *w, struct trapq *tq, double s)
{
    if (s <= pa_move_print_time(w->entries[0].m, tq))
        return -INFINITY;
    int hi = w->count - 1;
    if (s > pa_move_print_time(w->entries[hi].m, tq))
        return INFINITY;
    int lo = 0;
    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (pa_move_print_time(w->entries[mid].m, tq) < s)
            lo = mid + 1;
        else
            hi = mid;
    }
    return w->entries[lo].start;
}

static double
pa_snap_walk(struct move *m, struct trapq *tq
             , double move_time, double hst, double s)
{
    double start = move_time - hst, end = move_time + hst;
    struct move *fm = m;
    double fm_start = 0.;
    while (fm_start > start && !list_is_first(&fm->node, &tq->moves)) {
        fm = list_prev_entry(fm, node);
        fm_start -= fm->move_t;
    }
    if (s <= pa_move_print_time(fm, tq))
        return -INFINITY;
    for (;;) {
        if (pa_move_print_time(fm, tq) >= s)
            return fm_start;
        if (fm_start + fm->move_t >= end
            || list_is_last(&fm->node, &tq->moves))
            return INFINITY;
        fm_start += fm->move_t;
        fm = list_next_entry(fm, node);
    }
}

static double
pa_curve_advance(struct extruder_stepper *es, struct move *m
                 , double move_time, double hst, double inv_hst2
                 , double flush_time, struct trapq *tq)
{
    double win_start_rel = move_time - hst, win_end_rel = move_time + hst;
    // Single-move fast path (includes itersolve_calc_position_from_coord):
    // match pa_move_moments() by resolving PA at m->print_time.
    if (win_start_rel >= 0. && win_end_rel <= m->move_t) {
        struct pa_params *pa = list_last_entry(
            &es->pa_list, struct pa_params, node);
        while (unlikely(pa->active_print_time > m->print_time)
               && !list_is_first(&pa->node, &es->pa_list))
            pa = list_prev_entry(pa, node);
        if (!pa->n_seg || m->axes_r.y == 0.)
            return 0.;
        double sv = m->start_v + 2. * m->half_accel * move_time;
        return pa_curve_eval(pa, sv);
    }
    int use_win = (es->win.key == m
                   && es->win.key_print_time == m->print_time
                   && es->win.key_flush_time == flush_time);
    struct pa_params *pa = list_last_entry(
        &es->pa_list, struct pa_params, node);
    double tail_s = (list_is_first(&pa->node, &es->pa_list) ? -INFINITY
                     : (use_win
                        ? pa_snap_window(&es->win, tq, pa->active_print_time)
                        : pa_snap_walk(m, tq, move_time, hst
                                       , pa->active_print_time)));
    // Common case: tail entry covers every move overlapping the window
    if (tail_s <= win_start_rel) {
        if (!pa->n_seg)
            return 0.;
        double varea = pa_vel_subinterval(
            m, move_time, hst, &es->win, flush_time, tq
            , win_start_rel, win_end_rel);
        return pa_curve_eval(pa, varea * inv_hst2);
    }
    // General case: blend every curve entry overlapping (win_start_rel,
    // win_end_rel), evaluating each curve at its own sub-window mean velocity.
    double res = 0., bound = INFINITY;
    for (;;) {
        int is_first = list_is_first(&pa->node, &es->pa_list);
        double s = (is_first ? -INFINITY
                    : (use_win
                       ? pa_snap_window(&es->win, tq, pa->active_print_time)
                       : pa_snap_walk(m, tq, move_time, hst
                                      , pa->active_print_time)));
        if (pa->n_seg && s < bound && s < win_end_rel
            && bound > win_start_rel) {
            double lo = s > win_start_rel ? s : win_start_rel;
            double hi = bound < win_end_rel ? bound : win_end_rel;
            double d = pa_tri_weight(move_time, hst, lo, hi);
            double f = d * inv_hst2;
            if (f > PA_CURVE_WEIGHT_MIN) {
                double n = pa_vel_subinterval(
                    m, move_time, hst, &es->win, flush_time, tq, lo, hi);
                res += f * pa_curve_eval(pa, n / d);
            }
        }
        if (is_first)
            break;
        if (s < bound)
            bound = s;
        if (bound <= win_start_rel)
            break;
        pa = list_prev_entry(pa, node);
    }
    return res;
}

static void
extruder_post_cb(struct stepper_kinematics *sk)
{
    struct extruder_stepper *es = container_of(sk, struct extruder_stepper, sk);
    es->win.key = NULL;
    es->win.have_vel = 0;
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
    double pos = m->start_pos.x + area * es->inv_half_smooth_time2;
    if (unlikely(es->lut_count))
        pos += pa_curve_advance(es, m, move_time, hst
                                , es->inv_half_smooth_time2
                                , sk->last_flush_time, sk->tq);
    return pos;
}

static int
pa_params_equal(const struct pa_params *a, const struct pa_params *b)
{
    if (a->n_seg != b->n_seg)
        return 0;
    if (!a->n_seg)
        return a->pressure_advance == b->pressure_advance;
    return (a->inv_dv == b->inv_dv && a->v_max == b->v_max
            && a->tail_a == b->tail_a && a->tail_m == b->tail_m
            && memcmp(a->coef, b->coef
                      , (size_t)a->n_seg * sizeof(a->coef[0])) == 0);
}

static void
extruder_apply_pa_params(struct extruder_stepper *es, struct pa_params *new_pa
                         , double smooth_time)
{
    double hst = smooth_time * .5, old_hst = es->half_smooth_time;
    es->half_smooth_time = hst;
    es->win.key = NULL;
    es->win.have_vel = 0;
    es->sk.gen_steps_pre_active = es->sk.gen_steps_post_active = hst;

    // Cleanup old pressure advance parameters
    double cleanup_time = (es->sk.last_flush_time
                           - (old_hst > hst ? old_hst : hst));
    struct pa_params *first_pa = list_first_entry(
            &es->pa_list, struct pa_params, node);
    while (!list_is_last(&first_pa->node, &es->pa_list)) {
        struct pa_params *next_pa = list_next_entry(first_pa, node);
        if (next_pa->active_print_time >= cleanup_time)
            break;
        if (first_pa->n_seg)
            es->lut_count--;
        list_del(&first_pa->node);
        free(first_pa);
        first_pa = next_pa;
    }

    if (!hst) {
        free(new_pa);
        return;
    }
    es->inv_half_smooth_time2 = 1. / (hst * hst);
    if (!new_pa)
        return;

    struct pa_params *last = list_last_entry(
        &es->pa_list, struct pa_params, node);
    if (pa_params_equal(last, new_pa)) {
        // Retain old pa_params
        free(new_pa);
        return;
    }
    // Replace the untouched initial alloc dummy entry on a connect-time flush
    if (new_pa->active_print_time == 0. && es->sk.last_flush_time == 0.
        && list_is_first(&last->node, &es->pa_list)
        && !last->n_seg && last->pressure_advance == 0.
        && last->active_print_time == 0.) {
        list_del(&last->node);
        free(last);
    }
    list_add_tail(&new_pa->node, &es->pa_list);
    if (new_pa->n_seg)
        es->lut_count++;
}

void __visible
extruder_set_pressure_advance(struct stepper_kinematics *sk, double print_time
                              , double pressure_advance, double smooth_time)
{
    struct extruder_stepper *es = container_of(sk, struct extruder_stepper, sk);
    double hst = smooth_time * .5;
    if (!isfinite(smooth_time) || smooth_time < 0.
        || smooth_time > PA_MAX_SMOOTH_TIME
        || (hst > 0. && !isfinite(1. / (hst * hst)))) {
        errorf("Invalid pressure advance smooth_time\n");
        return;
    }
    struct pa_params *pa = NULL;
    if (hst) {
        pa = malloc(sizeof(*pa));
        if (!pa) {
            errorf("Unable to allocate pressure advance params\n");
        } else {
            memset(pa, 0, sizeof(*pa));
            pa->pressure_advance = pressure_advance;
            pa->active_print_time = print_time;
        }
    }
    extruder_apply_pa_params(es, pa, smooth_time);
}

int __visible
extruder_set_pressure_advance_curve(struct stepper_kinematics *sk
                                    , double print_time, double smooth_time
                                    , int n, double vel_step
                                    , const double *advance
                                    , const double *slope)
{
    if (!sk || !isfinite(print_time) || !isfinite(smooth_time)
        || smooth_time < 0. || smooth_time > PA_MAX_SMOOTH_TIME
        || n < PA_CURVE_MIN_KNOTS || n > PA_CURVE_MAX_KNOTS
        || !advance || !slope
        || !isfinite(vel_step) || !(vel_step > 0.))
        return -1;
    double hst = smooth_time * .5;
    if (hst > 0. && !isfinite(1. / (hst * hst)))
        return -1;
    int n_seg = n - 1;
    double v_max = n_seg * vel_step, inv_dv = 1. / vel_step;
    if (!isfinite(v_max) || !isfinite(inv_dv))
        return -1;
    if (!isfinite(advance[0]) || advance[0] != 0.
        || !isfinite(slope[0]) || slope[0] < 0.)
        return -1;
    for (int i = 0; i < n_seg; i++) {
        double y0 = advance[i], y1 = advance[i + 1];
        double m0 = slope[i], m1 = slope[i + 1];
        if (!isfinite(y1) || !isfinite(m1) || m1 < 0.)
            return -1;
        double dy = y1 - y0;
        if (!isfinite(dy) || dy < 0.)
            return -1;
        double hm0 = vel_step * m0, hm1 = vel_step * m1;
        double limit = 3. * (1. + 1e-9) * dy;
        if (!isfinite(hm0) || !isfinite(hm1) || !isfinite(limit)
            || hm0 > limit || hm1 > limit)
            return -1;
        double c2 = 3. * dy - (2. * hm0 + hm1);
        double c3 = -2. * dy + (hm0 + hm1);
        if (!isfinite(c2) || !isfinite(c3))
            return -1;
    }

    struct extruder_stepper *es = container_of(sk, struct extruder_stepper, sk);
    struct pa_params *pa = NULL;
    if (hst) {
        pa = malloc(sizeof(*pa) + (size_t)n_seg * sizeof(pa->coef[0]));
        if (!pa) {
            errorf("Unable to allocate pressure advance curve params\n");
            return -2;
        }
        memset(pa, 0, sizeof(*pa));
        pa->active_print_time = print_time;
        pa->n_seg = n_seg;
        pa->inv_dv = inv_dv;
        pa->v_max = v_max;
        pa->tail_a = advance[n_seg];
        pa->tail_m = slope[n_seg];
        for (int i = 0; i < n_seg; i++) {
            double dy = advance[i + 1] - advance[i];
            double hm0 = vel_step * slope[i], hm1 = vel_step * slope[i + 1];
            pa->coef[i][0] = advance[i];
            pa->coef[i][1] = hm0;
            pa->coef[i][2] = 3. * dy - (2. * hm0 + hm1);
            pa->coef[i][3] = -2. * dy + (hm0 + hm1);
        }
    }
    extruder_apply_pa_params(es, pa, smooth_time);
    return 0;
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
    free(es->win.vsums);
    free(sk);
}
