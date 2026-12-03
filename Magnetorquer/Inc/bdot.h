
#ifndef BDOT_H
#define BDOT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "lsm9ds1.h"

typedef enum {
    BDOT_LAW_GYRO = 0,
    BDOT_LAW_DIFF = 1
} BDOT_Law;

typedef struct {
    BDOT_Law law;
    uint8_t  axis;           /* body axis along the coil normal: 0 X 1 Y 2 Z  */
    int8_t   polarity;       /* +1: COIL_FWD makes a dipole along +axis       */
    float    gyroOn_dps;     /* GYRO law: switch on above this |ctrl|          */
    float    gyroOff_dps;    /*           switch off below this               */
    float    diffOn_dps;     /* DIFF law: same, larger - differencing is noisy */
    float    diffOff_dps;
    float    diffAlpha;      /* IIR weight on each new dB/dt, 0..1             */
    float    minField_uT;    /* refuse to act if |B| is implausibly small      */
    uint32_t maxGap_ms;      /* longer gap between samples restarts DIFF       */
} BDOT_Config;

typedef struct {
    BDOT_Config  cfg;

    LSM9DS1_Vec3 bPrev_uT;
    uint32_t     tPrev_ms;
    bool         havePrev;
    bool         diffValid;          /* dB/dt filter has a value           */
    float        dBdt_uTps[3];       /* filtered dB/dt                     */

    float        bMag_uT;
    float        ctrlGyro_dps;       /* (w x B)_axis / |B|                 */
    float        ctrlDiff_dps;       /* -(dB/dt)_axis / |B|                */
    float        ctrl_dps;           /* the one the selected law uses      */
    int8_t       dipoleCmd;          /* -1 / 0 / +1 along +axis            */
    int8_t       coilCmd;            /* -1 REV / 0 OFF / +1 FWD            */
} BDOT_State;

void   BDOT_DefaultConfig(BDOT_Config *cfg);
void   BDOT_Init(BDOT_State *s, const BDOT_Config *cfg);
void   BDOT_Reset(BDOT_State *s);        /* forget history, keep config */
void   BDOT_SetPolarity(BDOT_State *s, int8_t polarity);
void   BDOT_SetLaw(BDOT_State *s, BDOT_Law law);

/* b_uT : clean field (coil off), body frame, uT
 * w_dps: angular rate, body frame, deg/s
 * t_ms : time the field was sampled
 * returns the coil command: +1 FWD, 0 OFF, -1 REV */
int8_t BDOT_Update(BDOT_State *s, const LSM9DS1_Vec3 *b_uT,
                   const LSM9DS1_Vec3 *w_dps, uint32_t t_ms);

const char *BDOT_LawName(BDOT_Law law);

#ifdef __cplusplus
}
#endif

#endif /* BDOT_H */
