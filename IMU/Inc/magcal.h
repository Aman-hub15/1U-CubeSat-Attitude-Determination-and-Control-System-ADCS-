/**
 * @file    magcal.h
 * @brief   Magnetometer hard-iron / soft-iron calibration (pure C, no HAL).
 *
 *          A perfect magnetometer turned through every orientation traces a
 *          SPHERE of radius |B_earth| centred on zero. Real ones trace an
 *          ELLIPSOID that is:
 *            - shifted  by hard iron (magnetised parts that turn with the
 *              board, plus the sensor's own offset)       -> offset[3]
 *            - squashed by soft iron (nearby iron bending the field) and by
 *              unequal axis gains                         -> scale[3]
 *
 *          Correction applied by the LSM9DS1 driver:
 *              B_cal = (B_raw - offset) * scale        (per axis)
 *
 *          Two estimators are computed from the same samples and the one
 *          that makes |B| most constant is kept:
 *            1. min/max        : offset = (max+min)/2, scale from half-spans
 *            2. ellipsoid fit  : least squares on
 *                                A x^2 + B y^2 + C z^2 + D x + E y + F z = 1
 *                                (axis-aligned ellipsoid, 6 unknowns)
 *          The fit uses every point, so it does not need the exact
 *          extremes to be visited. A second pass drops points more than
 *          3 sigma off the fitted sphere (interference spikes) and refits.
 */
#ifndef MAGCAL_H
#define MAGCAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define MAGCAL_MAX_POINTS     800U   /* 800 x 12 bytes = 9.6 kB of RAM       */
#define MAGCAL_MIN_POINTS     150U
#define MAGCAL_MIN_PER_FACE   8U     /* points needed facing each of 6 ways  */
#define MAGCAL_MIN_HALFSPAN   15.0f  /* uT; less means it was not rotated    */

typedef struct {
    float    pts[MAGCAL_MAX_POINTS][3];
    uint16_t n;
    float    last[3];
    bool     haveLast;
    float    minStep_uT;          /* store a point only this far from the last */
    float    mn[3], mx[3];
    uint32_t seen;                /* samples offered, stored or not            */
} MagCal_Collector;

typedef enum {
    MAGCAL_OK = 0,
    MAGCAL_TOO_FEW,               /* not enough distinct points                */
    MAGCAL_POOR_COVERAGE,         /* some directions never visited             */
    MAGCAL_FIT_FAILED             /* both estimators unusable                  */
} MagCal_Status;

typedef struct {
    float offset[3];              /* uT                                        */
    float scale[3];               /* dimensionless                             */
    float meanField_uT;           /* mean |B| after correction                 */
    float spreadPct;              /* std(|B|)/mean(|B|) after correction, %    */
    float rawSpreadPct;           /* the same, before any correction           */
    float minmaxSpreadPct;        /* result of estimator 1                     */
    float fitSpreadPct;           /* result of estimator 2 (-1 if it failed)   */
    bool  usedFit;                /* true = ellipsoid fit chosen               */
    uint16_t faces[6];            /* +X -X +Y -Y +Z -Z point counts            */
    uint16_t nPoints;
    uint16_t outliers;            /* points dropped by the 3-sigma second pass */
} MagCal_Result;

void          MagCal_Begin(MagCal_Collector *c, float minStep_uT);
bool          MagCal_Add(MagCal_Collector *c, const float m_uT[3]);
void          MagCal_Faces(const MagCal_Collector *c, uint16_t faces[6]);
void          MagCal_Spans(const MagCal_Collector *c, float span_uT[3]);
MagCal_Status MagCal_Solve(const MagCal_Collector *c, MagCal_Result *r);
const char   *MagCal_StatusString(MagCal_Status s);

/* Correct one raw sample with a result (used for the quality figures). */
void          MagCal_Correct(const float offset[3], const float scale[3],
                             const float raw[3], float out[3]);

#ifdef __cplusplus
}
#endif

#endif /* MAGCAL_H */
