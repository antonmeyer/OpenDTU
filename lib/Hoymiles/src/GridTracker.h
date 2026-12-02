// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Phase tracker for the listening grid of Hoymiles HM inverters (nRF24). No hardware access.
 *
 * Model: the inverter listens on channel index h (position in {3,23,40,61,75}) for one slot of length d (ms) and steps +1 index per slot
 * (measured on a HM300: d = 5.188 ms). Continuous slot coordinate  u(t) = ua + (t - ta)/d ; the centre of a slot is where u is an integer,
 * channel index = round(u) mod 5. t is the instant just before a transmission starts.
 *
 * LOCK:  an answer to a short probe tells on which channel the inverter listened at that time.
 * TRACK: a single transmission is sent on the predicted channel at the predicted slot centre, alternately a little early and a little late.
 *        If one side is answered more often than the other, the phase is shifted by a small step; the slot length is corrected from the
 *        rate of these corrections.
 * LOST:  too many unanswered requests in a row; the caller searches again.
 */
#pragma once

#include <cmath>
#include <cstdint>

enum tracker_state_t {
    TR_SEARCH,
    TR_TRACK,
    TR_LOST
};

struct tracker_t {
    tracker_state_t state = TR_SEARCH;
    double d = 0; // slot length, ms (corrected while tracking)
    bool fixedRate = false; // the slot length is known from elsewhere, only the phase is tracked
    double ua = 0, ta = 0; // anchor: u(t) = ua + (t - ta)/d, ua kept in [0,5)
    int miss = 0; // consecutive unanswered requests
    int maxMiss = 0;

    // early/late loop
    bool haveLate = false, haveEarly = false, lateAnswered = false, earlyAnswered = false;
    double score = 0; // leaky integrator of (late hit - early hit)
    int corrRun = 0, corrDir = 0; // consecutive corrections in the same direction (adaptive step)
    double lastCorrT = 0;
    double rateAcc = 0; // corrections since lastCorrT that have not gone into the slot length yet
};

static constexpr double TR_STEP_MS = 0.4; // size of one phase correction
static constexpr double TR_RATE_GAIN = 0.5; // share of the correction rate that goes into the slot length
static constexpr double TR_RATE_MIN_DT_MS = 10000; // the slot length is only corrected over at least this time
static constexpr double TR_LEAK = 0.7; // decay of the score per early/late pair
static constexpr double TR_SCORE_THRESHOLD = 1.5; // |score| needed for a correction

static inline double tr_wrap5(double x)
{
    x = fmod(x, 5.0);
    return x < 0 ? x + 5.0 : x;
}

static inline void tr_init(tracker_t& t, double slotMs, int maxMiss)
{
    t = tracker_t();
    t.d = slotMs;
    t.maxMiss = maxMiss;
}

// back to the search; the learned slot length is kept
static inline void tr_search(tracker_t& t)
{
    t.state = TR_SEARCH;
    t.miss = 0;
    t.haveLate = t.haveEarly = false;
    t.score = 0;
    t.corrRun = t.corrDir = 0;
}

// a transmission on channel index idx at tMs was answered: anchor the grid there (biasMs = estimated slot centre relative to tMs)
static inline void tr_lock(tracker_t& t, int idx, double tMs, double biasMs)
{
    tr_search(t);
    t.state = TR_TRACK;
    t.ta = tMs + biasMs;
    t.ua = idx;
    t.lastCorrT = tMs;
    t.rateAcc = 0;
}

// move the predicted slot centres later by cMs (cMs < 0: earlier), keeping the slot length
static inline void tr_shift(tracker_t& t, double nowMs, double cMs)
{
    const double u = t.ua + (nowMs - t.ta) / t.d;
    t.ta = nowMs;
    t.ua = tr_wrap5(u - cMs / t.d);
}

// set a slot length known from elsewhere, the phase at nowMs is kept
static inline void tr_set_slot(tracker_t& t, double nowMs, double slotMs)
{
    const double u = t.ua + (nowMs - t.ta) / t.d;
    t.ta = nowMs;
    t.ua = tr_wrap5(u);
    t.d = slotMs;
    t.fixedRate = true;
}

// time of the first slot centre after (nowMs + leadMs); ch receives its channel index
static inline double tr_next(const tracker_t& t, double nowMs, double leadMs, int& ch)
{
    const double k = ceil(t.ua + (nowMs + leadMs - t.ta) / t.d);
    ch = static_cast<int>((static_cast<long long>(k) % 5 + 5) % 5);
    return t.ta + (k - t.ua) * t.d;
}

// outcome of a request that was sent eMs after the predicted centre (eMs > 0 late, < 0 early)
static inline void tr_result(tracker_t& t, double nowMs, double eMs, bool answered)
{
    t.miss = answered ? 0 : t.miss + 1;

    if (eMs > 0) {
        t.lateAnswered = answered;
        t.haveLate = true;
    } else if (eMs < 0) {
        t.earlyAnswered = answered;
        t.haveEarly = true;
    }

    if (t.haveLate && t.haveEarly) {
        t.score = t.score * TR_LEAK + (t.lateAnswered ? 1 : 0) - (t.earlyAnswered ? 1 : 0);
        t.haveLate = t.haveEarly = false;

        if (fabs(t.score) >= TR_SCORE_THRESHOLD) {
            const int dir = t.score > 0 ? 1 : -1;
            // the same direction again and again means drift: step faster
            t.corrRun = (dir == t.corrDir) ? t.corrRun + 1 : 1;
            t.corrDir = dir;
            const double c = dir * TR_STEP_MS * (t.corrRun > 3 ? 3 : t.corrRun); // c > 0: the true centre is later than predicted
            tr_shift(t, nowMs, c);

            const double dt = nowMs - t.lastCorrT;
            t.rateAcc += c;
            if (!t.fixedRate && dt >= TR_RATE_MIN_DT_MS) {
                t.d *= 1.0 + TR_RATE_GAIN * t.rateAcc / dt;
                t.rateAcc = 0;
                t.lastCorrT = nowMs;
            }
            t.score = 0;
        }
    }

    if (t.miss >= t.maxMiss) {
        t.state = TR_LOST;
    }
}
