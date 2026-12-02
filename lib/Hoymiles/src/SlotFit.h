// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Slot length of the listening grid from the history of the predicted slot centres. No hardware access.
 *
 * The early/late loop keeps the predicted centres on the grid of the inverter. A straight line fit  centre = a + n * slot  over the centres
 * of the last minutes (n = number of slots) gives the slot length much better than the single correction steps of the loop do. Measured
 * (HM300): a fit over 10 minutes extrapolates for 5 minutes within +-1.5 ms in 95 % of the cases. Old centres fade out.
 */
#pragma once

#include <cmath>
#include <cstdint>

static constexpr double FIT_FADE_MS = 900000; // weight of a centre drops to 1/e after this time (temperature)
static constexpr double FIT_MIN_SPAN_MS = 300000; // the fit replaces the slot length of the loop after this time
static constexpr uint32_t FIT_MIN_COUNT = 30;
// after a new lock the loop first pulls the phase into place, these centres would bias the slope
static constexpr double FIT_SETTLE_MS = 120000;
static constexpr double FIT_MAX_PPM = 100;

struct slotfit_t {
    // weighted sums, x = slots and y = time, both relative to the last centre
    double s0 = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
    double last = 0, span = 0; // ms
    uint32_t count = 0;
};

static inline void fit_reset(slotfit_t& f) { f = slotfit_t(); }

// a predicted slot centre at cMs; d = current slot length, used to count the slots since the previous centre
static inline void fit_add(slotfit_t& f, double cMs, double d)
{
    if (f.count == 0) {
        f.s0 = 1;
        f.last = cMs;
        f.count = 1;
        return;
    }
    const double dt = cMs - f.last;
    if (dt <= 0) {
        return;
    }
    const double n = round(dt / d);
    const double w = exp(-dt / FIT_FADE_MS);
    const double sxx = f.sxx - 2 * n * f.sx + f.s0 * n * n;
    const double sxy = f.sxy - n * f.sy - dt * f.sx + f.s0 * n * dt;
    const double sx = f.sx - f.s0 * n;
    const double sy = f.sy - f.s0 * dt;
    f.sxx = w * sxx;
    f.sxy = w * sxy;
    f.sx = w * sx;
    f.sy = w * sy;
    f.s0 = w * f.s0 + 1;
    f.last = cMs;
    f.span += dt;
    f.count++;
}

// true if the fit is good enough to be used; d receives the slot length
static inline bool fit_slot(const slotfit_t& f, double nominal, double& d)
{
    const double det = f.s0 * f.sxx - f.sx * f.sx;
    if (f.count < FIT_MIN_COUNT || f.span < FIT_MIN_SPAN_MS || det <= 0) {
        return false;
    }
    const double slope = (f.s0 * f.sxy - f.sx * f.sy) / det;
    if (fabs(slope / nominal - 1.0) * 1e6 > FIT_MAX_PPM) {
        return false;
    }
    d = slope;
    return true;
}
