/**
 * @file    magcal.c
 * @brief   Magnetometer hard-iron / soft-iron calibration (pure C, no HAL).
 */
#include "magcal.h"
#include <string.h>
#include <math.h>

/* Points dropped as outliers by the second pass (interference spikes,
 * a moment near a magnet). One byte per point. */
static bool use[MAGCAL_MAX_POINTS];

void MagCal_Begin(MagCal_Collector *c, float minStep_uT)
{
    memset(c, 0, sizeof(*c));
    c->minStep_uT = minStep_uT;
    for (int i = 0; i < 3; i++) { c->mn[i] = 1e9f; c->mx[i] = -1e9f; }
}

/* Keeps a point only if it is minStep away from the last kept one, so a
 * board held still does not fill the buffer with one direction. */
bool MagCal_Add(MagCal_Collector *c, const float m[3])
{
    c->seen++;
    for (int i = 0; i < 3; i++) {
        if (m[i] < c->mn[i]) c->mn[i] = m[i];
        if (m[i] > c->mx[i]) c->mx[i] = m[i];
    }
    if (c->haveLast) {
        const float dx = m[0] - c->last[0], dy = m[1] - c->last[1], dz = m[2] - c->last[2];
        if ((dx * dx + dy * dy + dz * dz) < (c->minStep_uT * c->minStep_uT)) return false;
    }
    if (c->n >= MAGCAL_MAX_POINTS) return false;
    memcpy(c->pts[c->n], m, sizeof(float) * 3U);
    memcpy(c->last, m, sizeof(float) * 3U);
    c->haveLast = true;
    c->n++;
    return true;
}

void MagCal_Spans(const MagCal_Collector *c, float span[3])
{
    for (int i = 0; i < 3; i++) span[i] = (c->n > 0U) ? (c->mx[i] - c->mn[i]) : 0.0f;
}

/* Which way each stored point faces, relative to the min/max centre:
 * the dominant axis and its sign. Six faces of a cube around the sphere. */
void MagCal_Faces(const MagCal_Collector *c, uint16_t faces[6])
{
    float ctr[3];
    memset(faces, 0, sizeof(uint16_t) * 6U);
    if (c->n == 0U) return;
    for (int i = 0; i < 3; i++) ctr[i] = 0.5f * (c->mx[i] + c->mn[i]);

    for (uint16_t k = 0U; k < c->n; k++) {
        float d[3];
        int best = 0;
        for (int i = 0; i < 3; i++) d[i] = c->pts[k][i] - ctr[i];
        for (int i = 1; i < 3; i++) if (fabsf(d[i]) > fabsf(d[best])) best = i;
        faces[best * 2 + ((d[best] >= 0.0f) ? 0 : 1)]++;
    }
}

void MagCal_Correct(const float offset[3], const float scale[3],
                    const float raw[3], float out[3])
{
    for (int i = 0; i < 3; i++) out[i] = (raw[i] - offset[i]) * scale[i];
}

/* std(|B|)/mean(|B|) in % over all stored points, for one correction. */
static float Spread(const MagCal_Collector *c, const float off[3],
                    const float sc[3], float *meanOut)
{
    double sum = 0.0, sq = 0.0;
    uint32_t used = 0U;
    for (uint16_t k = 0U; k < c->n; k++) {
        float v[3];
        if (!use[k]) continue;
        used++;
        MagCal_Correct(off, sc, c->pts[k], v);
        const double m = sqrt((double)v[0] * v[0] + (double)v[1] * v[1] + (double)v[2] * v[2]);
        sum += m;
        sq  += m * m;
    }
    if (used == 0U) return 1e9f;
    const double mean = sum / (double)used;
    double var = sq / (double)used - mean * mean;
    if (var < 0.0) var = 0.0;
    if (meanOut) *meanOut = (float)mean;
    return (mean > 1e-9) ? (float)(100.0 * sqrt(var) / mean) : 1e9f;
}

/* Solve the n x n system M p = v in place, partial pivoting. */
static bool SolveLinear(double M[6][6], double v[6], double p[6])
{
    const int n = 6;
    for (int col = 0; col < n; col++) {
        int piv = col;
        for (int r = col + 1; r < n; r++) if (fabs(M[r][col]) > fabs(M[piv][col])) piv = r;
        if (fabs(M[piv][col]) < 1e-12) return false;
        if (piv != col) {
            for (int k = 0; k < n; k++) { double t = M[col][k]; M[col][k] = M[piv][k]; M[piv][k] = t; }
            double t = v[col]; v[col] = v[piv]; v[piv] = t;
        }
        for (int r = col + 1; r < n; r++) {
            const double f = M[r][col] / M[col][col];
            for (int k = col; k < n; k++) M[r][k] -= f * M[col][k];
            v[r] -= f * v[col];
        }
    }
    for (int r = n - 1; r >= 0; r--) {
        double s = v[r];
        for (int k = r + 1; k < n; k++) s -= M[r][k] * p[k];
        p[r] = s / M[r][r];
    }
    return true;
}

/* Axis-aligned ellipsoid  A x^2 + B y^2 + C z^2 + D x + E y + F z = 1.
 * Data are first shifted to the min/max centre and divided by the mean
 * half-span, so every term is near 1 and the normal equations stay well
 * conditioned in single-precision-sourced data.
 * Completing the square gives:
 *   centre  x0 = -D / 2A  (etc.)
 *   G       = 1 + A x0^2 + B y0^2 + C z0^2
 *   radius  rx = sqrt(G / A) (etc.) */
static bool EllipsoidFit(const MagCal_Collector *c, float off[3], float sc[3])
{
    double c0[3], s0 = 0.0;
    for (int i = 0; i < 3; i++) {
        c0[i] = 0.5 * ((double)c->mx[i] + (double)c->mn[i]);
        s0   += 0.5 * ((double)c->mx[i] - (double)c->mn[i]);
    }
    s0 /= 3.0;
    if (s0 < 1e-6) return false;

    double M[6][6] = {{0}}, v[6] = {0}, p[6] = {0};
    for (uint16_t k = 0U; k < c->n; k++) {
        const double x = ((double)c->pts[k][0] - c0[0]) / s0;
        const double y = ((double)c->pts[k][1] - c0[1]) / s0;
        const double z = ((double)c->pts[k][2] - c0[2]) / s0;
        if (!use[k]) continue;
        const double row[6] = { x * x, y * y, z * z, x, y, z };
        for (int i = 0; i < 6; i++) {
            v[i] += row[i];
            for (int j = 0; j < 6; j++) M[i][j] += row[i] * row[j];
        }
    }
    if (!SolveLinear(M, v, p)) return false;

    const double A = p[0], B = p[1], C = p[2];
    if ((A <= 0.0) || (B <= 0.0) || (C <= 0.0)) return false;
    const double x0 = -p[3] / (2.0 * A), y0 = -p[4] / (2.0 * B), z0 = -p[5] / (2.0 * C);
    const double G  = 1.0 + A * x0 * x0 + B * y0 * y0 + C * z0 * z0;
    if (G <= 0.0) return false;
    const double r[3] = { sqrt(G / A), sqrt(G / B), sqrt(G / C) };
    const double rMean = (r[0] + r[1] + r[2]) / 3.0;

    off[0] = (float)(c0[0] + x0 * s0);
    off[1] = (float)(c0[1] + y0 * s0);
    off[2] = (float)(c0[2] + z0 * s0);
    for (int i = 0; i < 3; i++) sc[i] = (float)(rMean / r[i]);

    /* reject a nonsense fit: scale far from 1 means it fitted noise */
    for (int i = 0; i < 3; i++) if ((sc[i] < 0.5f) || (sc[i] > 2.0f)) return false;
    return true;
}

MagCal_Status MagCal_Solve(const MagCal_Collector *c, MagCal_Result *r)
{
    const float zero[3] = {0.0f, 0.0f, 0.0f}, one[3] = {1.0f, 1.0f, 1.0f};
    float mmOff[3], mmSc[3], fitOff[3], fitSc[3], half[3];

    memset(r, 0, sizeof(*r));
    r->nPoints = c->n;
    MagCal_Faces(c, r->faces);

    if (c->n < MAGCAL_MIN_POINTS) return MAGCAL_TOO_FEW;
    for (int i = 0; i < 6; i++) if (r->faces[i] < MAGCAL_MIN_PER_FACE) return MAGCAL_POOR_COVERAGE;

    for (uint16_t k = 0U; k < c->n; k++) use[k] = true;

    /* Second pass: fit once, drop points whose corrected |B| is more than
     * 3 sigma from the mean (interference spikes), then everything below
     * works on the points that are left. At most 10 % are dropped. */
    if (EllipsoidFit(c, fitOff, fitSc)) {
        float mean;
        const float sp = Spread(c, fitOff, fitSc, &mean);
        const float lim = 3.0f * (sp / 100.0f) * mean;
        uint16_t drop = 0U;
        for (uint16_t k = 0U; k < c->n; k++) {
            float v[3];
            MagCal_Correct(fitOff, fitSc, c->pts[k], v);
            if (fabsf(sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) - mean) > lim) { use[k] = false; drop++; }
        }
        if (drop > c->n / 10U) for (uint16_t k = 0U; k < c->n; k++) use[k] = true;
        else r->outliers = drop;
    }

    /* estimator 1: min / max over the points kept */
    float lo[3] = { 1e9f,  1e9f,  1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
    for (uint16_t k = 0U; k < c->n; k++) {
        if (!use[k]) continue;
        for (int i = 0; i < 3; i++) {
            if (c->pts[k][i] < lo[i]) lo[i] = c->pts[k][i];
            if (c->pts[k][i] > hi[i]) hi[i] = c->pts[k][i];
        }
    }
    float hMean = 0.0f;
    for (int i = 0; i < 3; i++) {
        mmOff[i] = 0.5f * (hi[i] + lo[i]);
        half[i]  = 0.5f * (hi[i] - lo[i]);
        hMean   += half[i];
    }
    hMean /= 3.0f;
    bool mmOk = true;
    for (int i = 0; i < 3; i++) {
        if (half[i] < MAGCAL_MIN_HALFSPAN) mmOk = false;
        mmSc[i] = (half[i] > 1e-3f) ? (hMean / half[i]) : 1.0f;
    }
    if (!mmOk) return MAGCAL_POOR_COVERAGE;

    float mmMean, fitMean;
    r->rawSpreadPct    = Spread(c, zero, one, NULL);
    r->minmaxSpreadPct = Spread(c, mmOff, mmSc, &mmMean);

    /* estimator 2: ellipsoid fit */
    const bool fitOk = EllipsoidFit(c, fitOff, fitSc);
    r->fitSpreadPct = fitOk ? Spread(c, fitOff, fitSc, &fitMean) : -1.0f;

    if (fitOk && (r->fitSpreadPct <= r->minmaxSpreadPct)) {
        memcpy(r->offset, fitOff, sizeof(fitOff));
        memcpy(r->scale,  fitSc,  sizeof(fitSc));
        r->spreadPct    = r->fitSpreadPct;
        r->meanField_uT = fitMean;
        r->usedFit      = true;
    } else {
        memcpy(r->offset, mmOff, sizeof(mmOff));
        memcpy(r->scale,  mmSc,  sizeof(mmSc));
        r->spreadPct    = r->minmaxSpreadPct;
        r->meanField_uT = mmMean;
        r->usedFit      = false;
    }
    return MAGCAL_OK;
}

const char *MagCal_StatusString(MagCal_Status s)
{
    switch (s) {
        case MAGCAL_OK:            return "OK";
        case MAGCAL_TOO_FEW:       return "too few distinct points - rotate more, and more slowly";
        case MAGCAL_POOR_COVERAGE: return "some directions never visited - point every face of the board up and down";
        case MAGCAL_FIT_FAILED:    return "fit failed";
        default:                   return "?";
    }
}
