/**
 * @file    bdot.c
 * @brief   Bang-bang B-dot detumbling law for one magnetorquer coil.
 */
#include "bdot.h"
#include <string.h>
#include <math.h>

#define RAD2DEG  57.29578f

void BDOT_DefaultConfig(BDOT_Config *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->law         = BDOT_LAW_DIFF;
    cfg->axis        = 2U;
    cfg->polarity    = 1;
    cfg->gyroOn_dps  = 1.0f;
    cfg->gyroOff_dps = 0.5f;
    cfg->diffOn_dps  = 4.0f;     /* ~2x the at-rest noise of 1.9 deg/s rms   */
    cfg->diffOff_dps = 2.0f;
    cfg->diffAlpha   = 0.3f;
    cfg->minField_uT = 10.0f;
    cfg->maxGap_ms   = 500U;
}

void BDOT_Init(BDOT_State *s, const BDOT_Config *cfg)
{
    const BDOT_Config c = *cfg;
    memset(s, 0, sizeof(*s));
    s->cfg = c;
}

void BDOT_Reset(BDOT_State *s)
{
    BDOT_Init(s, &s->cfg);
}

void BDOT_SetPolarity(BDOT_State *s, int8_t polarity)
{
    s->cfg.polarity = (polarity < 0) ? -1 : 1;
}

void BDOT_SetLaw(BDOT_State *s, BDOT_Law law)
{
    s->cfg.law = law;
    s->dipoleCmd = 0;
    s->coilCmd   = 0;
}

const char *BDOT_LawName(BDOT_Law law)
{
    return (law == BDOT_LAW_GYRO) ? "GYRO (w x B)" : "DIFF (-dB/dt)";
}

static float Pick(const float v[3], uint8_t axis)
{
    return (axis < 3U) ? v[axis] : 0.0f;
}

int8_t BDOT_Update(BDOT_State *s, const LSM9DS1_Vec3 *b_uT,
                   const LSM9DS1_Vec3 *w_dps, uint32_t t_ms)
{
    const float B[3] = { b_uT->x,  b_uT->y,  b_uT->z  };
    const float W[3] = { w_dps->x, w_dps->y, w_dps->z };
    const float bMag = sqrtf(B[0] * B[0] + B[1] * B[1] + B[2] * B[2]);
    const uint8_t ax = s->cfg.axis;

    s->bMag_uT = bMag;

    /* --- GYRO form: (w x B)_axis / |B|.  W in deg/s, so the result is
     *     already deg/s. -------------------------------------------------- */
    {
        const float c[3] = {
            W[1] * B[2] - W[2] * B[1],
            W[2] * B[0] - W[0] * B[2],
            W[0] * B[1] - W[1] * B[0]
        };
        s->ctrlGyro_dps = (bMag > 1.0f) ? (Pick(c, ax) / bMag) : 0.0f;
    }

    /* --- DIFF form: -(dB/dt)_axis / |B|, converted rad/s -> deg/s ------- */
    if (s->havePrev && (t_ms > s->tPrev_ms) &&
        ((t_ms - s->tPrev_ms) <= s->cfg.maxGap_ms)) {
        const float dt = (float)(t_ms - s->tPrev_ms) * 1.0e-3f;
        const float d[3] = {
            (B[0] - s->bPrev_uT.x) / dt,
            (B[1] - s->bPrev_uT.y) / dt,
            (B[2] - s->bPrev_uT.z) / dt
        };
        for (int i = 0; i < 3; i++) {
            if (s->diffValid) s->dBdt_uTps[i] += s->cfg.diffAlpha * (d[i] - s->dBdt_uTps[i]);
            else              s->dBdt_uTps[i]  = d[i];
        }
        s->diffValid = true;
    } else if (s->havePrev && ((t_ms - s->tPrev_ms) > s->cfg.maxGap_ms)) {
        s->diffValid = false;                     /* stale history: restart */
    }
    s->bPrev_uT.x = B[0];  s->bPrev_uT.y = B[1];  s->bPrev_uT.z = B[2];
    s->tPrev_ms   = t_ms;
    s->havePrev   = true;

    s->ctrlDiff_dps = (s->diffValid && (bMag > 1.0f))
                    ? (-Pick(s->dBdt_uTps, ax) / bMag * RAD2DEG) : 0.0f;

    const bool  gyro  = (s->cfg.law == BDOT_LAW_GYRO);
    const float ctrl  = gyro ? s->ctrlGyro_dps : s->ctrlDiff_dps;
    const float on    = gyro ? s->cfg.gyroOn_dps  : s->cfg.diffOn_dps;
    const float off   = gyro ? s->cfg.gyroOff_dps : s->cfg.diffOff_dps;
    const bool  ready = gyro || s->diffValid;
    const float mag   = fabsf(ctrl);
    const int8_t sgn  = (ctrl >= 0.0f) ? 1 : -1;
    int8_t cmd;

    if (!ready || (bMag < s->cfg.minField_uT)) cmd = 0;
    else if (mag >= on)                        cmd = sgn;
    else if (mag <= off)                       cmd = 0;
    else                                       cmd = (s->dipoleCmd == sgn) ? sgn : 0;

    s->ctrl_dps  = ctrl;
    s->dipoleCmd = cmd;
    s->coilCmd   = (int8_t)(cmd * s->cfg.polarity);
    return s->coilCmd;
}
