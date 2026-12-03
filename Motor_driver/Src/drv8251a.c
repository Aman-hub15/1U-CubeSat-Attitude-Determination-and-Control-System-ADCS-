/**
 * @file    drv8251a.c
 * @brief   DRV8251A H-bridge driver for a magnetorquer coil (STM32 HAL).
 */
#include "drv8251a.h"
#include <string.h>
#include <math.h>

#define ADC_FULL_SCALE        4095.0f
#define ADC_OFFSET_MAX_COUNTS 200.0f   /* ~160 mV: IPROPI should be ~0 V asleep */
#define REVERSE_BRAKE_TICKS   2U       /* 2 ms of slow decay before reversing  */

/* ------------------------------------------------------------------------- */
/* Pin-level helpers                                                         */
/* ------------------------------------------------------------------------- */
static void setCompare(DRV_Handle *h, uint32_t ccr1, uint32_t ccr2)
{
    __HAL_TIM_SET_COMPARE(h->cfg.htimIn1, h->cfg.chIn1, ccr1);
    __HAL_TIM_SET_COMPARE(h->cfg.htimIn2, h->cfg.chIn2, ccr2);
}

static void applySleep(DRV_Handle *h)
{
    setCompare(h, 0U, 0U);                           /* IN1 = IN2 = 0 */
    h->dutyApplied = 0.0f;
}

static void applyBrake(DRV_Handle *h)
{
    setCompare(h, h->arr1 + 1U, h->arr2 + 1U);       /* IN1 = IN2 = 1 */
}

/* d in [-1, +1]; drive/brake (slow-decay) PWM */
static void applyDuty(DRV_Handle *h, float d)
{
    if (d >  1.0f) d =  1.0f;
    if (d < -1.0f) d = -1.0f;

    if (d > 0.0f) {
        uint32_t ccr2 = (uint32_t)((1.0f - d) * (float)(h->arr2 + 1U) + 0.5f);
        setCompare(h, h->arr1 + 1U, ccr2);           /* IN1 = 1, IN2 = PWM(1-d) */
    } else if (d < 0.0f) {
        uint32_t ccr1 = (uint32_t)((1.0f + d) * (float)(h->arr1 + 1U) + 0.5f);
        setCompare(h, ccr1, h->arr2 + 1U);           /* IN1 = PWM(1-|d|), IN2 = 1 */
    } else {
        applyBrake(h);
    }
    if (d != 0.0f) h->lastDir = (d > 0.0f) ? 1.0f : -1.0f;
    h->dutyApplied = d;
}

static float ipropiCounts(const DRV_Handle *h)
{
    uint32_t sum = 0U;
    for (uint32_t i = 0U; i < DRV_ADC_BUF_LEN; i++) {
        sum += h->adcBuf[i];
    }
    return (float)sum / (float)DRV_ADC_BUF_LEN;
}

static float countsToAmps(const DRV_Handle *h, float counts)
{
    float c = counts - h->adcOffsetCounts;
    if (c < 0.0f) c = 0.0f;
    float v = c * h->cfg.vdda_V / ADC_FULL_SCALE;
    return v / (h->cfg.rIpropi_Ohm * DRV_AIPROPI_A_PER_A);
}

static inline float sgn(float x) { return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f); }

static void tripFault(DRV_Handle *h, DRV_Fault f)
{
    h->faultCurrent_A = h->current_A;    /* snapshot before the coil is shut off */
    h->faultDuty      = h->dutyApplied;
    h->fault = f;
    h->mode  = DRV_MODE_SLEEP;
    h->integ = 0.0f;
    applySleep(h);
}

static void commandChanged(DRV_Handle *h)
{
    h->settleCount = h->cfg.settleTime_ms;
    h->ncCount = 0U;
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                */
/* ------------------------------------------------------------------------- */
void DRV_DefaultConfig(DRV_Config *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->vm_V               = 12.0f;
    cfg->rCoil_Ohm          = 42.3f;      /* 12 V / 0.17 A - measure your coil   */
    cfg->rIpropi_Ohm        = 7000.0f;
    cfg->vdda_V             = 3.3f;
    cfg->coilTurns          = 185.0f;
    cfg->coilArea_m2        = 0.085f * 0.085f;
    cfg->iLimit_A           = 0.30f;
    cfg->overcurrentTime_ms = 5U;
    cfg->noCurrentRatio     = 0.3f;
    cfg->noCurrentMinDuty   = 0.2f;
    cfg->noCurrentTime_ms   = 50U;
    cfg->settleTime_ms      = 20U;
    cfg->kp_dutyPerA        = 2.0f;
    cfg->ki_dutyPerAs       = 1500.0f;
    cfg->tick_s             = 0.001f;
}

HAL_StatusTypeDef DRV_Init(DRV_Handle *h, const DRV_Config *cfg)
{
    if ((h == NULL) || (cfg == NULL) || (cfg->htimIn1 == NULL) ||
        (cfg->htimIn2 == NULL) || (cfg->hadc == NULL) ||
        (cfg->rIpropi_Ohm <= 0.0f) || (cfg->rCoil_Ohm <= 0.0f) || (cfg->vm_V <= 0.0f)) {
        return HAL_ERROR;
    }

    const DRV_Config c = *cfg;
    memset(h, 0, sizeof(*h));
    h->cfg  = c;
    h->mode = DRV_MODE_SLEEP;
    h->lastDir = 1.0f;
    h->arr1 = __HAL_TIM_GET_AUTORELOAD(h->cfg.htimIn1);
    h->arr2 = __HAL_TIM_GET_AUTORELOAD(h->cfg.htimIn2);

    /* Outputs low before the timers start: driver stays asleep */
    setCompare(h, 0U, 0U);
    if (HAL_TIM_PWM_Start(h->cfg.htimIn1, h->cfg.chIn1) != HAL_OK) return HAL_ERROR;
    if (HAL_TIM_PWM_Start(h->cfg.htimIn2, h->cfg.chIn2) != HAL_OK) return HAL_ERROR;

    /* ADC: calibrate, then free-running conversions into the circular buffer */
    if (HAL_ADCEx_Calibration_Start(h->cfg.hadc, ADC_SINGLE_ENDED) != HAL_OK) return HAL_ERROR;
    if (HAL_ADC_Start_DMA(h->cfg.hadc, (uint32_t *)h->adcBuf, DRV_ADC_BUF_LEN) != HAL_OK) return HAL_ERROR;
    /* The buffer is polled each tick; DMA interrupts would only waste CPU */
    if (h->cfg.hadc->DMA_Handle != NULL) {
        __HAL_DMA_DISABLE_IT(h->cfg.hadc->DMA_Handle, DMA_IT_HT | DMA_IT_TC);
    }

    /* Zero-current offset: driver asleep, IPROPI sources no current */
    HAL_Delay(20U);
    h->adcOffsetCounts = ipropiCounts(h);
    if (h->adcOffsetCounts > ADC_OFFSET_MAX_COUNTS) {
        return HAL_ERROR;   /* PA0 not seeing ~0 V: check R_IPROPI / wiring */
    }

    h->initialised = true;
    return HAL_OK;
}

void DRV_SetDuty(DRV_Handle *h, float duty)
{
    if (h->fault != DRV_FAULT_NONE) return;
    if (duty >  1.0f) duty =  1.0f;
    if (duty < -1.0f) duty = -1.0f;
    h->dutyCmd = duty;
    commandChanged(h);
    h->mode = DRV_MODE_DUTY;
}

void DRV_SetCurrent(DRV_Handle *h, float amps)
{
    if (h->fault != DRV_FAULT_NONE) return;
    float lim = 0.9f * h->cfg.iLimit_A;
    if (amps >  lim) amps =  lim;
    if (amps < -lim) amps = -lim;
    if ((h->mode != DRV_MODE_CURRENT) || (sgn(amps) != sgn(h->currentCmd_A))) {
        h->integ = 0.0f;
    }
    h->currentCmd_A = amps;
    commandChanged(h);
    h->mode = DRV_MODE_CURRENT;
}

void DRV_Brake(DRV_Handle *h)
{
    h->mode = DRV_MODE_BRAKE;
    commandChanged(h);
}

void DRV_Sleep(DRV_Handle *h)
{
    h->mode = DRV_MODE_SLEEP;
    commandChanged(h);
}

void DRV_ClearFault(DRV_Handle *h)
{
    h->mode        = DRV_MODE_SLEEP;
    h->dutyCmd     = 0.0f;
    h->currentCmd_A = 0.0f;
    h->integ       = 0.0f;
    h->ocCount     = 0U;
    h->ncCount     = 0U;
    h->fault       = DRV_FAULT_NONE;
}

void DRV_Update(DRV_Handle *h)
{
    if (!h->initialised) return;

    /* 1. Measure (64-sample average spans ~16 PWM periods) */
    h->current_A = countsToAmps(h, ipropiCounts(h));
    h->currentSigned_A = h->lastDir * h->current_A;   /* IPROPI is magnitude only */

    if (h->fault != DRV_FAULT_NONE) {
        applySleep(h);
        return;
    }

    /* 2. Overcurrent: shorted coil or wrong load */
    if (h->current_A > h->cfg.iLimit_A) {
        if (++h->ocCount >= h->cfg.overcurrentTime_ms) { tripFault(h, DRV_FAULT_OVERCURRENT); return; }
    } else {
        h->ocCount = 0U;
    }

    /* 3. No current while driving: open coil, VM missing, or the DRV8251A
     *    is in OCP retry / thermal shutdown / UVLO (it has no nFAULT pin) */
    if (h->settleCount > 0U) {
        h->settleCount--;
        h->ncCount = 0U;
    } else if (((h->mode == DRV_MODE_DUTY) || (h->mode == DRV_MODE_CURRENT)) &&
               (fabsf(h->dutyApplied) >= h->cfg.noCurrentMinDuty)) {
        float expected = fabsf(h->dutyApplied) * h->cfg.vm_V / h->cfg.rCoil_Ohm;
        if (h->current_A < h->cfg.noCurrentRatio * expected) {
            if (++h->ncCount >= h->cfg.noCurrentTime_ms) { tripFault(h, DRV_FAULT_NO_CURRENT); return; }
        } else {
            h->ncCount = 0U;
        }
    } else {
        h->ncCount = 0U;
    }

    /* 4. Work out the duty for this tick */
    float target;
    switch (h->mode) {
        case DRV_MODE_SLEEP:
            h->reverseBrakeTicks = 0U;
            applySleep(h);
            return;

        case DRV_MODE_BRAKE:
            h->reverseBrakeTicks = 0U;
            applyBrake(h);
            h->dutyApplied = 0.0f;
            return;

        case DRV_MODE_DUTY:
            target = h->dutyCmd;
            break;

        case DRV_MODE_CURRENT: {
            float ref = h->currentCmd_A;
            float refMag = fabsf(ref);
            if (refMag <= 0.0f) { h->integ = 0.0f; target = 0.0f; break; }
            float ff = refMag * h->cfg.rCoil_Ohm / h->cfg.vm_V;     /* feedforward */
            float e  = refMag - h->current_A;
            float integNew = h->integ + h->cfg.ki_dutyPerAs * e * h->cfg.tick_s;
            float u = ff + h->cfg.kp_dutyPerA * e + integNew;
            /* Conditional integration: only keep the new integral if the
             * output is not saturated in the direction the error pushes. */
            if (u > 1.0f)      { u = 1.0f; if (e < 0.0f) h->integ = integNew; }
            else if (u < 0.0f) { u = 0.0f; if (e > 0.0f) h->integ = integNew; }
            else               { h->integ = integNew; }
            target = sgn(ref) * u;
            break;
        }

        default:
            applySleep(h);
            return;
    }

    /* 5. Direction reversal: short slow-decay period first */
    if ((sgn(target) != 0.0f) && (sgn(h->dutyApplied) != 0.0f) &&
        (sgn(target) != sgn(h->dutyApplied)) && (h->reverseBrakeTicks == 0U)) {
        h->reverseBrakeTicks = REVERSE_BRAKE_TICKS;
    }
    if (h->reverseBrakeTicks > 0U) {
        h->reverseBrakeTicks--;
        applyBrake(h);
        if (h->reverseBrakeTicks == 0U) h->dutyApplied = 0.0f; /* allow new direction */
        return;
    }

    applyDuty(h, target);
}

float DRV_GetCurrent_A(const DRV_Handle *h)          { return h->currentSigned_A; }
float DRV_GetExpectedCurrent_A(const DRV_Handle *h)  { return h->dutyApplied * h->cfg.vm_V / h->cfg.rCoil_Ohm; }
float DRV_GetDipole_Am2(const DRV_Handle *h)         { return h->cfg.coilTurns * h->currentSigned_A * h->cfg.coilArea_m2; }
float DRV_GetAppliedDuty(const DRV_Handle *h)        { return h->dutyApplied; }
DRV_Mode  DRV_GetMode(const DRV_Handle *h)           { return h->mode; }
DRV_Fault DRV_GetFault(const DRV_Handle *h)          { return h->fault; }

float DRV_GetIpropiVoltage_V(const DRV_Handle *h)
{
    return ipropiCounts(h) * h->cfg.vdda_V / ADC_FULL_SCALE;
}

const char *DRV_FaultString(DRV_Fault f)
{
    switch (f) {
        case DRV_FAULT_NONE:        return "OK";
        case DRV_FAULT_OVERCURRENT: return "OVERCURRENT";
        case DRV_FAULT_NO_CURRENT:  return "NO_CURRENT";
        default:                    return "UNKNOWN";
    }
}

const char *DRV_ModeString(DRV_Mode m)
{
    switch (m) {
        case DRV_MODE_SLEEP:   return "SLEEP";
        case DRV_MODE_BRAKE:   return "BRAKE";
        case DRV_MODE_DUTY:    return "DUTY";
        case DRV_MODE_CURRENT: return "CURRENT";
        default:               return "?";
    }
}
