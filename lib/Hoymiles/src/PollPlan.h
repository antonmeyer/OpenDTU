// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * How often an inverter should be polled while the predictive method learns its listening grid. No hardware access.
 *
 * Start at the base interval. The longer the grid has been fitted, the longer the interval may become; each step up needs a run of
 * requests that went well. Trouble shortens it again: one step if the grid often seems to be off, back to the base after an unanswered
 * predicted request. A retry with the same offset does not count: lost packets say nothing about the grid. Only an answer that came
 * with the opposite offset hints that the grid has moved.
 */
#pragma once

#include <cstdint>

// Longest interval is 120 s. 300 s did not hold on a HM300: the grid had moved by several ms after 5 minutes although the slot
// length was right, so it looks like a jump rather than drift (cause not established).
static constexpr int PLAN_LEVELS = 4;
static constexpr uint32_t PLAN_INTERVAL_S[PLAN_LEVELS] = { 5, 30, 60, 120 };
static constexpr double PLAN_SPAN_MS[PLAN_LEVELS] = { 0, 300000, 300000, 300000 }; // fitted time needed per level
static constexpr int PLAN_WINDOW = 8; // requests considered
static constexpr int PLAN_UP_AFTER = 6; // requests on a level before the next step
static constexpr int PLAN_UP_MAX_RETRIED = 1; // of the last PLAN_UP_AFTER requests
static constexpr int PLAN_DOWN_RETRIED = 3; // of the last PLAN_WINDOW requests

enum plan_outcome_t {
    PLAN_FIRST, // answered with the offset of the first transmission, at once or by repeating it
    PLAN_RETRIED, // answered only with the opposite offset
    PLAN_FAILED // the predicted transmissions stayed unanswered
};

struct pollplan_t {
    int level = 0;
    int onLevel = 0; // requests since the last change
    uint8_t retried = 0; // bit per request, newest = bit 0
};

static inline void plan_reset(pollplan_t& p) { p = pollplan_t(); }

static inline uint32_t plan_interval(const pollplan_t& p) { return PLAN_INTERVAL_S[p.level]; }

static inline int plan_count(uint8_t bits, int n)
{
    int c = 0;
    for (int i = 0; i < n; i++) {
        c += (bits >> i) & 1;
    }
    return c;
}

// outcome of a data request; fittedMs = time covered by the fit of the grid
static inline void plan_result(pollplan_t& p, plan_outcome_t outcome, double fittedMs)
{
    if (outcome == PLAN_FAILED) {
        plan_reset(p);
        return;
    }
    p.retried = static_cast<uint8_t>((p.retried << 1) | (outcome == PLAN_RETRIED));
    p.onLevel++;

    if (p.level > 0 && p.onLevel >= PLAN_DOWN_RETRIED && plan_count(p.retried, PLAN_WINDOW) >= PLAN_DOWN_RETRIED) {
        p.level--;
        p.onLevel = 0;
        p.retried = 0;
    } else if (p.level + 1 < PLAN_LEVELS && p.onLevel >= PLAN_UP_AFTER && fittedMs >= PLAN_SPAN_MS[p.level + 1]
        && plan_count(p.retried, PLAN_UP_AFTER) <= PLAN_UP_MAX_RETRIED) {
        p.level++;
        p.onLevel = 0;
        p.retried = 0;
    }
}
