/**
 * @file    ballistics_table.h
 * @brief   Measured firing data. **Currently empty: the machine refuses to aim.**
 *
 * Included only by ballistics.c — it holds data, not declarations.
 *
 * How to fill one curve (repeat per spin mode):
 *   1. Mount the launcher at its final height and fix the spin mode.
 *   2. For each pitch in {5, 10, 15, 20, 25, 30} deg and each common duty in
 *      {500, 600, 700, 800} permille, fire 5 balls onto a gridded floor.
 *   3. Record the MEAN landing distance of each setting whose spread is under
 *      ~40 cm. Discard the rest: an inconsistent setting is not a data point.
 *   4. Sort the survivors by distance ascending, at most BALLISTICS_MAX_POINTS,
 *      paste them below and set the matching BALLISTICS_COUNT_* macro.
 *   5. Distances MUST increase. Non-monotonic data means the sweep is bad, and
 *      Ballistics_SolveCurve silently ignores such a pair — fix the data.
 *
 * Every entry also needs the date, ball batch and battery voltage in the comment;
 * an unlabelled calibration point is worthless three weeks later.
 */

#ifndef BALLISTICS_TABLE_H
#define BALLISTICS_TABLE_H

#include "ballistics.h"

/* One zero element keeps the arrays non-empty; the COUNT macro is what matters.
 * A count of 0 means "not calibrated" and makes the solver refuse everything. */
#define BALLISTICS_EMPTY { { 0.0f, 0, 0U } }

static const BallisticsPoint_t k_spin_none[]  = BALLISTICS_EMPTY;
static const BallisticsPoint_t k_spin_top[]   = BALLISTICS_EMPTY;
static const BallisticsPoint_t k_spin_back[]  = BALLISTICS_EMPTY;
static const BallisticsPoint_t k_spin_left[]  = BALLISTICS_EMPTY;
static const BallisticsPoint_t k_spin_right[] = BALLISTICS_EMPTY;

#define BALLISTICS_COUNT_NONE  0U
#define BALLISTICS_COUNT_TOP   0U
#define BALLISTICS_COUNT_BACK  0U
#define BALLISTICS_COUNT_LEFT  0U
#define BALLISTICS_COUNT_RIGHT 0U

#endif /* BALLISTICS_TABLE_H */
