
#ifndef COIL_H
#define COIL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32l4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    COIL_OFF = 0,
    COIL_FWD,
    COIL_REV,
    COIL_BRAKE
} Coil_State;

typedef enum {
    COIL_OK = 0,     /* current where it should be                         */
    COIL_LOW,        /* flowing, but well below V/R: resistance in series  */
    COIL_OPEN,       /* commanded on, nothing flows                        */
    COIL_OVER,       /* far above V/R: short across the coil               */
    COIL_LEAK        /* commanded off, current still reads                 */
} Coil_Health;

typedef struct {
    GPIO_TypeDef *in1Port;  uint16_t in1Pin;   /* DRV8251A IN1 (pin 3)      */
    GPIO_TypeDef *in2Port;  uint16_t in2Pin;   /* DRV8251A IN2 (pin 2)      */

    volatile const uint16_t *adcBuf;           /* circular DMA buffer       */
    uint16_t adcLen;

    float vm_V;            /* supply on VM                                  */
    float rCoil_Ohm;       /* coil DC resistance                            */
    float rIpropi_Ohm;     /* IPROPI resistor to GND                        */
    float vdda_V;          /* ADC reference                                 */
    float aIpropi_AperA;   /* current-mirror gain, 1575e-6                  */
    float nTurns;          /* N                                             */
    float area_m2;         /* A                                             */

    float lowRatio;        /* LOW below this fraction of V/R                */
    float open_mA;         /* OPEN below this while commanded on            */
    float over_mA;         /* OVER above this                               */
    float leak_mA;         /* LEAK above this while off                     */
    uint8_t openRunToFault;/* consecutive OPEN checks before latching       */
} Coil_Config;

typedef struct {
    Coil_Config cfg;
    Coil_State  state;
    uint32_t    stateTick;       /* HAL tick when the state was applied     */
    float       zeroCounts;      /* IPROPI ADC reading with the coil off    */
    float       lastCurrent_mA;  /* magnitude, from the last Coil_Check     */
    Coil_Health health;
    bool        faultLatched;    /* OPEN or OVER: coil held off until clear */
    Coil_Health faultCause;
    float       faultCurrent_mA;
    uint8_t     openRun;
} Coil_Handle;

void        Coil_DefaultConfig(Coil_Config *cfg);

/* Drives both inputs low first, then measures the IPROPI zero offset.
 * The ADC + DMA must already be running into cfg->adcBuf. */
void        Coil_Init(Coil_Handle *h, const Coil_Config *cfg);

/* Applies a state. While a fault is latched only COIL_OFF is accepted. */
void        Coil_Set(Coil_Handle *h, Coil_State s);

/* Current magnitude now, mA (mean of the DMA buffer, offset removed). */
float       Coil_ReadCurrent_mA(Coil_Handle *h);

/* Call a few ms after Coil_Set. Measures, classifies, latches OPEN/OVER. */
Coil_Health Coil_Check(Coil_Handle *h);

void        Coil_ClearFault(Coil_Handle *h);

float       Coil_Expected_mA(const Coil_Handle *h);          /* VM / R   */
float       Coil_ExtraOhms(const Coil_Handle *h, float i_mA); /* VM/I - R */
/* Dipole N*I*A, signed: + for FWD, - for REV, 0 otherwise. A.m^2 */
float       Coil_Dipole_Am2(const Coil_Handle *h);

const char *Coil_StateName(Coil_State s);
const char *Coil_HealthName(Coil_Health hl);

#ifdef __cplusplus
}
#endif

#endif /* COIL_H */
