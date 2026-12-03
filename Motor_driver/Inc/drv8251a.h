/**
 * @file    drv8251a.h
 * @brief   DRV8251A H-bridge driver for a magnetorquer coil (STM32 HAL).
 *
 *          IN1  : PWM channel A (TIM2_CH2 on PB3)
 *          IN2  : PWM channel B (TIM3_CH1 on PB4)
 *          IPROPI -> R_IPROPI -> ADC (PA0, ADC1_IN5, circular DMA)
 *
 *          PWM scheme: drive / brake (slow decay)
 *            forward, duty D : IN1 = 1,       IN2 = PWM(1-D)
 *            reverse, duty D : IN1 = PWM(1-D), IN2 = 1
 *            brake           : IN1 = 1,       IN2 = 1
 *            sleep (coast)   : IN1 = 0,       IN2 = 0
 *          One low-side FET conducts in both drive and brake, so IPROPI
 *          reports the coil current continuously.
 */
#ifndef DRV8251A_H
#define DRV8251A_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32l4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define DRV_ADC_BUF_LEN        64U       /* samples averaged per control tick */
#define DRV_AIPROPI_A_PER_A    1575e-6f  /* current-mirror gain, datasheet 7.5 */

typedef enum {
    DRV_MODE_SLEEP = 0,   /* IN1 = IN2 = 0, outputs Hi-Z, <1 uA            */
    DRV_MODE_BRAKE,       /* IN1 = IN2 = 1, low-side slow decay            */
    DRV_MODE_DUTY,        /* open-loop signed duty                         */
    DRV_MODE_CURRENT      /* closed-loop signed current (PI + feedforward) */
} DRV_Mode;

typedef enum {
    DRV_FAULT_NONE = 0,
    DRV_FAULT_OVERCURRENT,   /* |I| above limit: shorted coil / wrong load   */
    DRV_FAULT_NO_CURRENT     /* commanded but ~0 A: open coil, no VM, OCP,
                                thermal shutdown or UVLO inside the DRV8251A */
} DRV_Fault;

typedef struct {
    TIM_HandleTypeDef *htimIn1;  uint32_t chIn1;
    TIM_HandleTypeDef *htimIn2;  uint32_t chIn2;
    ADC_HandleTypeDef *hadc;

    float vm_V;            /* supply voltage on VM                  */
    float rCoil_Ohm;       /* measured coil DC resistance           */
    float rIpropi_Ohm;     /* IPROPI sense resistor                 */
    float vdda_V;          /* ADC reference (Nucleo VDDA)           */
    float coilTurns;       /* N                                     */
    float coilArea_m2;     /* A                                     */

    float iLimit_A;        /* firmware overcurrent threshold        */
    uint16_t overcurrentTime_ms;
    float noCurrentRatio;  /* fault if I < ratio * expected ...     */
    float noCurrentMinDuty;/* ... while |duty| >= this ...          */
    uint16_t noCurrentTime_ms; /* ... for this long                 */
    uint16_t settleTime_ms;    /* ignore no-current check after a change */

    float kp_dutyPerA;     /* current loop proportional gain        */
    float ki_dutyPerAs;    /* current loop integral gain            */
    float tick_s;          /* control period (1 ms)                 */
} DRV_Config;

typedef struct {
    DRV_Config cfg;

    volatile uint16_t adcBuf[DRV_ADC_BUF_LEN];
    float    adcOffsetCounts;

    volatile DRV_Mode  mode;
    volatile DRV_Fault fault;
    volatile float dutyCmd;      /* requested duty, -1..+1               */
    volatile float currentCmd_A; /* requested current, signed            */
    float    dutyApplied;        /* duty actually on the pins            */
    float    lastDir;            /* +1 / -1: direction of the last drive */
    float    integ;              /* PI integrator (duty units)           */

    float    current_A;          /* measured magnitude, filtered         */
    float    currentSigned_A;    /* measured with direction applied      */
    float    faultCurrent_A;     /* measured current when the fault tripped */
    float    faultDuty;          /* applied duty when the fault tripped     */
    uint16_t ocCount;
    uint16_t ncCount;
    uint16_t settleCount;
    uint8_t  reverseBrakeTicks;
    uint32_t arr1, arr2;
    bool     initialised;
} DRV_Handle;

void      DRV_DefaultConfig(DRV_Config *cfg);
HAL_StatusTypeDef DRV_Init(DRV_Handle *h, const DRV_Config *cfg);

void      DRV_SetDuty(DRV_Handle *h, float duty);        /* -1.0 .. +1.0 */
void      DRV_SetCurrent(DRV_Handle *h, float amps);     /* signed, A    */
void      DRV_Brake(DRV_Handle *h);
void      DRV_Sleep(DRV_Handle *h);
void      DRV_ClearFault(DRV_Handle *h);

/* Call every cfg.tick_s from a timer ISR (TIM6 at 1 kHz). */
void      DRV_Update(DRV_Handle *h);

float     DRV_GetCurrent_A(const DRV_Handle *h);         /* signed       */
float     DRV_GetExpectedCurrent_A(const DRV_Handle *h); /* signed, V/R  */
float     DRV_GetDipole_Am2(const DRV_Handle *h);        /* N * I * A    */
float     DRV_GetIpropiVoltage_V(const DRV_Handle *h);
DRV_Mode  DRV_GetMode(const DRV_Handle *h);
DRV_Fault DRV_GetFault(const DRV_Handle *h);
float     DRV_GetAppliedDuty(const DRV_Handle *h);
const char *DRV_FaultString(DRV_Fault f);
const char *DRV_ModeString(DRV_Mode m);

#ifdef __cplusplus
}
#endif

#endif /* DRV8251A_H */
