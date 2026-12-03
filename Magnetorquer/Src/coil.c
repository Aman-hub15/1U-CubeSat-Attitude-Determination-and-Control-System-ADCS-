/**
 * @file    coil.c
 * @brief   DRV8251A magnetorquer coil driver - full-on DC (bang-bang) drive.
 */
#include "coil.h"
#include <string.h>

void Coil_DefaultConfig(Coil_Config *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->vm_V           = 12.0f;
    cfg->rCoil_Ohm      = 42.3f;
    cfg->rIpropi_Ohm    = 2000.0f;
    cfg->vdda_V         = 3.3f;
    cfg->aIpropi_AperA  = 1575e-6f;
    cfg->nTurns         = 185.0f;
    cfg->area_m2        = 0.085f * 0.085f;
    cfg->lowRatio       = 0.60f;     /* < 170 mA of 284 mA -> LOW            */
    cfg->open_mA        = 20.0f;
    cfg->over_mA        = 400.0f;
    cfg->leak_mA        = 20.0f;
    cfg->openRunToFault = 3U;
}

/* Write the low-going input first, then the high-going one. Moving between
 * FWD and REV therefore passes through OFF (coast), never through a state
 * that was not asked for. */
static void WritePins(const Coil_Config *c, GPIO_PinState in1, GPIO_PinState in2)
{
    if (in1 == GPIO_PIN_RESET) HAL_GPIO_WritePin(c->in1Port, c->in1Pin, GPIO_PIN_RESET);
    if (in2 == GPIO_PIN_RESET) HAL_GPIO_WritePin(c->in2Port, c->in2Pin, GPIO_PIN_RESET);
    if (in1 == GPIO_PIN_SET)   HAL_GPIO_WritePin(c->in1Port, c->in1Pin, GPIO_PIN_SET);
    if (in2 == GPIO_PIN_SET)   HAL_GPIO_WritePin(c->in2Port, c->in2Pin, GPIO_PIN_SET);
}

static float AdcMeanCounts(const Coil_Handle *h)
{
    uint32_t sum = 0U;
    for (uint16_t i = 0U; i < h->cfg.adcLen; i++) sum += h->cfg.adcBuf[i];
    return (h->cfg.adcLen > 0U) ? ((float)sum / (float)h->cfg.adcLen) : 0.0f;
}

void Coil_Init(Coil_Handle *h, const Coil_Config *cfg)
{
    const Coil_Config c = *cfg;          /* safe even if cfg == &h->cfg */
    memset(h, 0, sizeof(*h));
    h->cfg = c;

    WritePins(&h->cfg, GPIO_PIN_RESET, GPIO_PIN_RESET);
    h->state     = COIL_OFF;
    h->stateTick = HAL_GetTick();

    HAL_Delay(5U);                       /* DMA buffer refills with coil off */
    h->zeroCounts = AdcMeanCounts(h);
    h->health     = COIL_OK;
}

void Coil_Set(Coil_Handle *h, Coil_State s)
{
    if (h->faultLatched) s = COIL_OFF;

    switch (s) {
        case COIL_FWD:   WritePins(&h->cfg, GPIO_PIN_SET,   GPIO_PIN_RESET); break;
        case COIL_REV:   WritePins(&h->cfg, GPIO_PIN_RESET, GPIO_PIN_SET);   break;
        case COIL_BRAKE: WritePins(&h->cfg, GPIO_PIN_SET,   GPIO_PIN_SET);   break;
        case COIL_OFF:
        default:         WritePins(&h->cfg, GPIO_PIN_RESET, GPIO_PIN_RESET); s = COIL_OFF; break;
    }
    if (s != h->state) {
        h->state     = s;
        h->stateTick = HAL_GetTick();
    }
}

float Coil_ReadCurrent_mA(Coil_Handle *h)
{
    float counts = AdcMeanCounts(h) - h->zeroCounts;
    if (counts < 0.0f) counts = 0.0f;
    const float vIpropi = counts * h->cfg.vdda_V / 4095.0f;
    return vIpropi / (h->cfg.rIpropi_Ohm * h->cfg.aIpropi_AperA) * 1000.0f;
}

static void Latch(Coil_Handle *h, Coil_Health cause, float i_mA)
{
    h->faultLatched    = true;
    h->faultCause      = cause;
    h->faultCurrent_mA = i_mA;
    Coil_Set(h, COIL_OFF);
}

Coil_Health Coil_Check(Coil_Handle *h)
{
    const float i   = Coil_ReadCurrent_mA(h);
    const float exp = Coil_Expected_mA(h);
    Coil_Health hl  = COIL_OK;

    h->lastCurrent_mA = i;

    switch (h->state) {
        case COIL_FWD:
        case COIL_REV:
            if (i > h->cfg.over_mA) {
                hl = COIL_OVER;
                Latch(h, COIL_OVER, i);
            } else if (i < h->cfg.open_mA) {
                hl = COIL_OPEN;
                if (++h->openRun >= h->cfg.openRunToFault) Latch(h, COIL_OPEN, i);
            } else {
                h->openRun = 0U;
                hl = (i < h->cfg.lowRatio * exp) ? COIL_LOW : COIL_OK;
            }
            break;

        case COIL_OFF:
            hl = (i > h->cfg.leak_mA) ? COIL_LEAK : COIL_OK;
            break;

        case COIL_BRAKE:          /* circulating current, nothing to judge */
        default:
            hl = COIL_OK;
            break;
    }

    h->health = hl;
    return hl;
}

void Coil_ClearFault(Coil_Handle *h)
{
    h->faultLatched = false;
    h->faultCause   = COIL_OK;
    h->openRun      = 0U;
    h->health       = COIL_OK;
    Coil_Set(h, COIL_OFF);
}

float Coil_Expected_mA(const Coil_Handle *h)
{
    return (h->cfg.rCoil_Ohm > 0.0f) ? (h->cfg.vm_V / h->cfg.rCoil_Ohm * 1000.0f) : 0.0f;
}

float Coil_ExtraOhms(const Coil_Handle *h, float i_mA)
{
    if (i_mA < 1.0f) return 0.0f;
    return h->cfg.vm_V / (i_mA / 1000.0f) - h->cfg.rCoil_Ohm;
}

float Coil_Dipole_Am2(const Coil_Handle *h)
{
    const float m = h->cfg.nTurns * (h->lastCurrent_mA / 1000.0f) * h->cfg.area_m2;
    if (h->state == COIL_FWD) return  m;
    if (h->state == COIL_REV) return -m;
    return 0.0f;
}

const char *Coil_StateName(Coil_State s)
{
    switch (s) {
        case COIL_FWD:   return "FWD";
        case COIL_REV:   return "REV";
        case COIL_BRAKE: return "BRAKE";
        default:         return "OFF";
    }
}

const char *Coil_HealthName(Coil_Health hl)
{
    switch (hl) {
        case COIL_LOW:  return "LOW current";
        case COIL_OPEN: return "NO current";
        case COIL_OVER: return "OVERCURRENT";
        case COIL_LEAK: return "current while off";
        default:        return "ok";
    }
}
