
#include "main.h"
#include "lsm9ds1.h"
#include "coil.h"
#include "bdot.h"
#include <stdio.h>
#include <string.h>
#include <math.h>




#define VM_VOLTS              12.0f    /* at the DRV8251A VM pin              */
#define COIL_OHMS             42.3f    /* coil DC resistance                  */
#define COIL_TURNS            185.0f
#define COIL_SIDE_M           0.085f   /* square coil, side length            */
#define R_IPROPI_OHMS         2000.0f


#define COIL_AXIS             2U       /* IMU axis along the coil normal 0X 1Y 2Z */
#define COIL_POLARITY_AUTO    1U       /* 1 = self-test sets it (IMU inside coil) */
#define COIL_POLARITY         (1)      /* used if AUTO is 0 or the test can't tell */


#define BDOT_LAW_AT_BOOT      BDOT_LAW_DIFF
#define CONTROL_PERIOD_MS     100U     /* 10 Hz                               */
#define COIL_DECAY_MS         2U       /* coil current gone well before this  */
#define MAG_WAIT_MS           40U      /* timeout for one magnetometer sample */
#define CURRENT_SETTLE_MS     8U       /* after switching, before IPROPI read */
#define RATE_DONE_DPS         2.0f     /* detumbled below this ...            */
#define DONE_HOLD_MS          5000U    /* ... held for this long              */
#define RATE_WAKE_DPS         5.0f     /* restart detumbling above this       */
#define RATE_EMA_ALPHA        0.3f
#define IMU_ERR_RUN_RECOVER   5U       /* failed cycles in a row -> bus reset */


#define REPORT_PERIOD_MS      1000U    /* readable block once a second        */
#define CSV_AT_BOOT           0U       /* 1 = start with the 10 Hz CSV stream */


#define MAG_HARD_IRON_X_UT    0.0f
#define MAG_HARD_IRON_Y_UT    0.0f
#define MAG_HARD_IRON_Z_UT    0.0f
#define MAG_SOFT_IRON_X       1.0f
#define MAG_SOFT_IRON_Y       1.0f
#define MAG_SOFT_IRON_Z       1.0f


#define ADC_BUF_LEN           64U
#define MAG_FULLSCALE_UT      1200.0f  /* +/-12 gauss                        */
#define MU0                   1.25663706e-6f
#define GYRO_CAL_SAMPLES      200U

#define LED_PORT              GPIOB
#define LED_PIN               GPIO_PIN_13
#define IN1_PORT              GPIOB
#define IN1_PIN               GPIO_PIN_3
#define IN2_PORT              GPIOA
#define IN2_PIN               GPIO_PIN_15
#define I2C_PORT              GPIOB
#define I2C_SDA_PIN           GPIO_PIN_7
#define I2C_SCL_PIN           GPIO_PIN_8


ADC_HandleTypeDef  hadc1;
DMA_HandleTypeDef  hdma_adc1;
I2C_HandleTypeDef  hi2c1;
UART_HandleTypeDef hlpuart1;
TIM_HandleTypeDef  htim2;
TIM_HandleTypeDef  htim6;

typedef enum {
    MODE_DETUMBLE = 0,   /* B-dot running, coil fires as the law decides  */
    MODE_STABLE,         /* rate below threshold, coil off, still sensing */
    MODE_PAUSED,         /* user paused, coil off, still sensing          */
    MODE_FAULT           /* coil fault latched, coil off                  */
} AppMode;

static const char *const modeName[] = { "DETUMBLE", "STABLE", "PAUSED", "FAULT" };

static volatile uint16_t adcBuf[ADC_BUF_LEN];
static LSM9DS1_Handle    imu;
static Coil_Handle       coil;
static BDOT_State        bdot;

static AppMode  mode          = MODE_DETUMBLE;
static bool     uartReady     = false;
static const char *bootStage  = "HAL_Init";
static bool     csvOn         = (CSV_AT_BOOT != 0U);
static char     pendingKey    = 0;
static int8_t   polarity      = COIL_POLARITY;
static bool     polarityKnown = false;


static LSM9DS1_Vec3 lastB;
static LSM9DS1_Vec3 lastW;
static float    rateF   = 0.0f;   /* |w|, filtered                    */
static float    perpF   = 0.0f;   /* |w| perpendicular to coil axis   */
static float    axisW   = 0.0f;   /* w about the coil axis (signed)   */
static bool     rateInit = false;

static bool     belowArmed   = false;
static uint32_t belowSince   = 0U;
static uint32_t detStart     = 0U;
static float    detStartRate = 0.0f;


static float    agGD = 0.0f, agGG = 0.0f, agDD = 0.0f;
static uint32_t agN  = 0U;


static uint32_t winCycles = 0U, winOn = 0U, winLow = 0U, winLeak = 0U;
static float    winISum   = 0.0f;
static uint32_t lastReport = 0U;


static uint32_t imuErrRun  = 0U;
static uint32_t magTimeouts = 0U;
static uint32_t overruns   = 0U;
static uint32_t cycleCount = 0U;


void SystemClock_Config(void);
static void GPIO_Init(void);
static void LPUART1_Init(void);
static void ADC1_Init(void);
static void I2C1_Init(void);
static void I2C1_BusRecovery(void);

static bool ImuStart(void);
static void ImuRecover(void);
static bool GyroCalibrate(void);
static void MagCalibrate(uint32_t duration_ms);
static bool CoilSelfTest(void);
static void ControlCycle(void);
static void HandleKey(char k);
static void PrintHelp(void);
static void PrintCsvHeader(void);
static void EnterFault(void);
static void Fatal(const char *why);


static void UartPut(const char *s, int len)
{
    if (!uartReady) return;
    for (int i = 0; i < len; i++) {
        uint32_t guard = 0U;
        while (!__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_TXE)) {
            if (++guard > 2000000U) return;
        }
        hlpuart1.Instance->TDR = (uint8_t)s[i];
    }
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    UartPut(ptr, len);
    return len;
}


static void KeyPoll(void)
{
    if (!uartReady) return;
    if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_FLAG(&hlpuart1, UART_CLEAR_OREF);
    }
    if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_RXNE)) {
        char c = (char)(hlpuart1.Instance->RDR & 0xFFU);
        if ((c != '\r') && (c != '\n')) pendingKey = c;
    }
}


static void WaitUntil(uint32_t tick)
{
    while ((int32_t)(HAL_GetTick() - tick) < 0) KeyPoll();
}

static void WaitMs(uint32_t ms)
{
    WaitUntil(HAL_GetTick() + ms);
}


static bool WaitMagReady(uint32_t timeout_ms)
{
    const uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms) {
        if (LSM9DS1_MagReady(&imu)) return true;
        WaitMs(1U);
    }
    magTimeouts++;
    return false;
}


static bool ReadCleanMag(LSM9DS1_Vec3 *bBody)
{
    if (LSM9DS1_ReadMag(&imu) != LSM9DS1_OK) return false;
    if (!WaitMagReady(MAG_WAIT_MS))           return false;
    if (LSM9DS1_ReadMag(&imu) != LSM9DS1_OK) return false;
    if (!WaitMagReady(MAG_WAIT_MS))           return false;
    if (LSM9DS1_ReadMag(&imu) != LSM9DS1_OK) return false;
    LSM9DS1_MagToAGFrame(&imu.mag_uT, bBody);
    return true;
}


static bool MagAverage(LSM9DS1_Vec3 *out, uint8_t discard, uint8_t n)
{
    LSM9DS1_Vec3 acc = {0.0f, 0.0f, 0.0f}, b;

    (void)LSM9DS1_ReadMag(&imu);
    for (uint8_t i = 0U; i < discard; i++) {
        if (!WaitMagReady(MAG_WAIT_MS)) return false;
        (void)LSM9DS1_ReadMag(&imu);
    }
    for (uint8_t i = 0U; i < n; i++) {
        if (!WaitMagReady(MAG_WAIT_MS)) return false;
        if (LSM9DS1_ReadMag(&imu) != LSM9DS1_OK) return false;
        LSM9DS1_MagToAGFrame(&imu.mag_uT, &b);
        acc.x += b.x;  acc.y += b.y;  acc.z += b.z;
    }
    out->x = acc.x / (float)n;
    out->y = acc.y / (float)n;
    out->z = acc.z / (float)n;
    return true;
}

static float Axis(const LSM9DS1_Vec3 *v, uint8_t ax)
{
    return (ax == 0U) ? v->x : (ax == 1U) ? v->y : v->z;
}

static float Norm(const LSM9DS1_Vec3 *v)
{
    return sqrtf(v->x * v->x + v->y * v->y + v->z * v->z);
}

/* ========================================================================= */
/*  main                                                                     */
/* ========================================================================= */
int main(void)
{
    HAL_Init();
    bootStage = "SystemClock_Config";
    SystemClock_Config();

    bootStage = "GPIO";
    GPIO_Init();                   /* coil inputs driven LOW before anything else */

    bootStage = "LPUART1";
    LPUART1_Init();
    uartReady = true;
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("\r\n\r\n==================================================\r\n");
    printf(" Magnetorquer ADCS - single-axis B-dot detumbling\r\n");
    printf(" NUCLEO-L452RE-P | LSM9DS1 | DRV8251A | %.0f-turn coil\r\n", COIL_TURNS);
    printf("==================================================\r\n");

    /* ---- current sense + coil driver ---------------------------------- */
    bootStage = "ADC1 (IPROPI on PA0)";
    ADC1_Init();

    Coil_Config cc;
    Coil_DefaultConfig(&cc);
    cc.in1Port = IN1_PORT;  cc.in1Pin = IN1_PIN;
    cc.in2Port = IN2_PORT;  cc.in2Pin = IN2_PIN;
    cc.adcBuf  = adcBuf;    cc.adcLen = ADC_BUF_LEN;
    cc.vm_V        = VM_VOLTS;
    cc.rCoil_Ohm   = COIL_OHMS;
    cc.rIpropi_Ohm = R_IPROPI_OHMS;
    cc.nTurns      = COIL_TURNS;
    cc.area_m2     = COIL_SIDE_M * COIL_SIDE_M;
    Coil_Init(&coil, &cc);
    printf("Coil: %.1f V / %.1f ohm = %.0f mA, m_max = %.3f A.m2, IPROPI zero %.0f counts\r\n",
           VM_VOLTS, COIL_OHMS, Coil_Expected_mA(&coil),
           COIL_TURNS * Coil_Expected_mA(&coil) / 1000.0f * cc.area_m2,
           coil.zeroCounts);


    bootStage = "I2C1 / LSM9DS1";
    I2C1_BusRecovery();
    I2C1_Init();
    bool imuOk = false;
    for (int attempt = 0; (attempt < 3) && !imuOk; attempt++) {
        imuOk = ImuStart();
        if (!imuOk) {
            HAL_I2C_DeInit(&hi2c1);
            I2C1_BusRecovery();
            I2C1_Init();
            HAL_Delay(200U);
        }
    }
    if (!imuOk) Fatal("LSM9DS1 not found on I2C1 (PB7 SDA, PB8 SCL)");


    BDOT_Config bc;
    BDOT_DefaultConfig(&bc);
    bc.law      = BDOT_LAW_AT_BOOT;
    bc.axis     = COIL_AXIS;
    bc.polarity = COIL_POLARITY;
    BDOT_Init(&bdot, &bc);

    bootStage = "running";


    if (!GyroCalibrate()) Fatal("gyro calibration failed");
    if (!CoilSelfTest()) {
        EnterFault();
    } else {
        printf("\r\nStarting B-dot in 3 s - give the platform a spin.\r\n");
        WaitMs(3000U);
        mode = MODE_DETUMBLE;
    }

    PrintHelp();
    if (csvOn) PrintCsvHeader();

    BDOT_Reset(&bdot);
    detStart   = HAL_GetTick();
    lastReport = HAL_GetTick();

    while (1)
    {
        ControlCycle();

        if (pendingKey != 0) {
            char k = pendingKey;
            pendingKey = 0;
            HandleKey(k);
        }
    }
}

/* ========================================================================= */
/*  One control cycle                                                        */
/* ========================================================================= */
static void UpdateRates(const LSM9DS1_Vec3 *w)
{
    const float n  = Norm(w);
    const float a  = Axis(w, COIL_AXIS);
    const float p2 = n * n - a * a;
    const float p  = (p2 > 0.0f) ? sqrtf(p2) : 0.0f;

    if (!rateInit) { rateF = n; perpF = p; rateInit = true; detStartRate = p; }
    else {
        rateF += RATE_EMA_ALPHA * (n - rateF);
        perpF += RATE_EMA_ALPHA * (p - perpF);
    }
    axisW = a;
}

/* Normalised correlation between the GYRO and DIFF control signals. Near +1
 * means the gyro and magnetometer axes agree and either law is safe. Near
 * -1 means a magnetometer axis is flipped relative to the gyro: the GYRO
 * law would spin the platform UP. Only meaningful while it is rotating. */
static void UpdateAgreement(void)
{
    const float a = 0.05f;
    if (!bdot.diffValid || (perpF < 3.0f)) return;
    const float g = bdot.ctrlGyro_dps, d = bdot.ctrlDiff_dps;
    agGD += a * (g * d - agGD);
    agGG += a * (g * g - agGG);
    agDD += a * (d * d - agDD);
    agN++;
}

static bool AgreementKnown(void) { return agN >= 30U; }

static float Agreement(void)
{
    const float den = sqrtf(agGG * agDD);
    return (den > 1e-6f) ? (agGD / den) : 0.0f;
}

static void UpdateMode(uint32_t now)
{
    if (mode == MODE_DETUMBLE) {
        if (perpF < RATE_DONE_DPS) {
            if (!belowArmed) { belowArmed = true; belowSince = now; }
            else if ((now - belowSince) >= DONE_HOLD_MS) {
                mode = MODE_STABLE;
                belowArmed = false;
                if (detStartRate > RATE_WAKE_DPS) {
                    printf("\r\n>> DETUMBLED: %.1f -> %.1f deg/s in %.1f s. Coil off, watching.\r\n",
                           detStartRate, perpF, (float)(now - detStart) / 1000.0f);
                } else {
                    printf("\r\n>> rate is %.1f deg/s - nothing to damp. Coil off; spin the\r\n"
                           "   platform faster than %.0f deg/s and B-dot starts by itself.\r\n",
                           perpF, RATE_WAKE_DPS);
                }
            }
        } else {
            belowArmed = false;
        }
    } else if (mode == MODE_STABLE) {
        if (perpF > RATE_WAKE_DPS) {
            mode = MODE_DETUMBLE;
            detStart = now;
            detStartRate = perpF;
            printf("\r\n>> rate rose to %.1f deg/s - detumbling again\r\n", perpF);
        }
    }
}

static void PrintCsvHeader(void)
{
    printf("CSV,t_ms,mode,wx_dps,wy_dps,wz_dps,wperp_dps,bx_uT,by_uT,bz_uT,"
           "ctrl_diff_dps,ctrl_gyro_dps,coil,I_mA,m_Am2\r\n");
}

static void Report(uint32_t now)
{
    const float onPct = (winCycles > 0U) ? (100.0f * (float)winOn / (float)winCycles) : 0.0f;
    const float iAvg  = (winOn > 0U) ? (winISum / (float)winOn) : 0.0f;
    const float mAvg  = COIL_TURNS * iAvg / 1000.0f * COIL_SIDE_M * COIL_SIDE_M;

    printf("\r\n[%7.1f s] %-8s  rate %5.1f deg/s  (acts on %5.1f | about coil axis %+5.1f, not dampable)\r\n",
           (float)now / 1000.0f, modeName[mode], rateF, perpF, axisW);
    printf("            coil %-3s  fired in %3.0f%% of cycles, %3.0f mA, %.3f A.m2",
           Coil_StateName(coil.state), onPct, iAvg, mAvg);
    if (winLow > 0U) {
        printf("   LOW current %lu times: %.0f ohm outside the coil",
               (unsigned long)winLow, Coil_ExtraOhms(&coil, iAvg));
    }
    if (winLeak > 0U) {
        printf("   current reads while OFF (%lu times): IPROPI offset drifted?", (unsigned long)winLeak);
    }
    printf("\r\n");
    printf("            B %+6.1f %+6.1f %+6.1f uT  |B| %5.1f   law %s: %+6.1f deg/s",
           lastB.x, lastB.y, lastB.z, bdot.bMag_uT, BDOT_LawName(bdot.cfg.law), bdot.ctrl_dps);
    if (AgreementKnown()) printf("   gyro/dB-dt agree %+.2f", Agreement());
    printf("\r\n");
    if ((magTimeouts + overruns + imu.i2cErrors) > 0U) {
        printf("            ",
               (unsigned long)magTimeouts, (unsigned long)overruns,
               (unsigned long)imu.i2cErrors);
    }
    if ((bdot.bMag_uT < 15.0f) || (bdot.bMag_uT > 100.0f)) {
        printf("            WARNING |B| = %.1f uT, Earth is 25-65. Steel nearby, or the\r\n"
               "            magnetometer needs calibrating (press m).\r\n", bdot.bMag_uT);
    }

    if (!polarityKnown) {
        printf("            "
               "            ");
    }
    winCycles = winOn = winLow = winLeak = 0U;
    winISum   = 0.0f;
}

static void ControlCycle(void)
{
    const uint32_t t0 = HAL_GetTick();
    LSM9DS1_Vec3 b;
    int8_t cmd = 0;

    cycleCount++;
    HAL_GPIO_TogglePin(LED_PORT, LED_PIN);

    /* 1. MEASURE - coil off, then a clean field sample, then the gyro */
    Coil_Set(&coil, COIL_OFF);
    WaitMs(COIL_DECAY_MS);
    bool sensOk = ReadCleanMag(&b);
    if (sensOk) sensOk = (LSM9DS1_ReadAccelGyro(&imu) == LSM9DS1_OK);
    const uint32_t tMeas = HAL_GetTick();

    if (sensOk) {
        imuErrRun = 0U;
        lastB = b;
        lastW = imu.gyro_dps;

        /* 2. DECIDE - always run the law so its history stays current */
        cmd = BDOT_Update(&bdot, &b, &imu.gyro_dps, tMeas);
        UpdateRates(&imu.gyro_dps);
        UpdateAgreement();
        UpdateMode(tMeas);
    } else if (++imuErrRun >= IMU_ERR_RUN_RECOVER) {
        ImuRecover();
    }

    if ((mode != MODE_DETUMBLE) || !sensOk) cmd = 0;

    /* 3. ACTUATE - full current one way, the other, or nothing */
    Coil_Set(&coil, (cmd > 0) ? COIL_FWD : (cmd < 0) ? COIL_REV : COIL_OFF);
    WaitMs(CURRENT_SETTLE_MS);
    const Coil_Health h = Coil_Check(&coil);

    winCycles++;
    if (cmd != 0) {
        winOn++;
        winISum += coil.lastCurrent_mA;
        if (h == COIL_LOW) winLow++;
    } else if (h == COIL_LEAK) {
        winLeak++;
    }
    if (coil.faultLatched && (mode != MODE_FAULT)) EnterFault();

    /* 4. REPORT */
    if (csvOn) {
        printf("CSV,%lu,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%.0f,%.4f\r\n",
               (unsigned long)tMeas, modeName[mode],
               lastW.x, lastW.y, lastW.z, perpF,
               lastB.x, lastB.y, lastB.z,
               bdot.ctrlDiff_dps, bdot.ctrlGyro_dps, (int)cmd,
               (cmd != 0) ? coil.lastCurrent_mA : 0.0f,
               (float)polarity * Coil_Dipole_Am2(&coil));
    }
    if ((HAL_GetTick() - lastReport) >= REPORT_PERIOD_MS) {
        lastReport = HAL_GetTick();
        if (mode == MODE_FAULT) {
            printf("\r\n>> FAULT: %s at %.0f mA - coil held off. Fix the wiring, then press f.\r\n",
                   Coil_HealthName(coil.faultCause), coil.faultCurrent_mA);
        } else if (!csvOn) {
            Report(lastReport);
        }
    }

    /* 5. WAIT out the rest of the 100 ms period, coil holding its state */
    if ((HAL_GetTick() - t0) > CONTROL_PERIOD_MS) overruns++;
    else WaitUntil(t0 + CONTROL_PERIOD_MS);
}

/* ========================================================================= */
/*  Faults and keys                                                          */
/* ========================================================================= */
static void EnterFault(void)
{
    Coil_Set(&coil, COIL_OFF);
    mode = MODE_FAULT;
    printf("\r\n>> COIL FAULT: %s (%.0f mA, expected %.0f mA). Coil held off.\r\n",
           Coil_HealthName(coil.faultCause), coil.faultCurrent_mA, Coil_Expected_mA(&coil));
    if (coil.faultCause == COIL_OPEN) {
        printf("   Nothing flows: 12 V off or below 4.5 V (UVLO), a coil lead open,\r\n"
               "   VM or GND not reaching the chip, or IN1/IN2 not reaching it.\r\n");
    } else if (coil.faultCause == COIL_OVER) {
        printf("   Far above V/R: OUT1 and OUT2 shorted together, coil shorted, or the\r\n"
               "   coil is a lower resistance than COIL_OHMS.\r\n");
    }
    printf("   Press f to clear (re-runs the self-test).\r\n");
}

static void PrintHelp(void)
{
    printf("\r\nKeys: p pause/resume | t self-test | g gyro cal | m mag cal (30 s)\r\n"
           "      l law DIFF<->GYRO | c CSV on/off | f clear fault | h help\r\n");
}

static void ResetControl(void)
{
    BDOT_Reset(&bdot);
    belowArmed = false;
    rateInit   = false;
}

static void HandleKey(char k)
{
    switch (k) {
        case 'p': case 'P': case ' ':
            if (mode == MODE_FAULT) { printf("\r\n>> in FAULT - press f first\r\n"); break; }
            if (mode == MODE_PAUSED) {
                ResetControl();
                mode = MODE_DETUMBLE;
                detStart = HAL_GetTick();
                detStartRate = perpF;
                printf("\r\n>> resumed\r\n");
            } else {
                Coil_Set(&coil, COIL_OFF);
                mode = MODE_PAUSED;
                printf("\r\n>> paused, coil off (sensing continues)\r\n");
            }
            break;

        case 't': case 'T':
            Coil_Set(&coil, COIL_OFF);
            if (!CoilSelfTest()) EnterFault();
            ResetControl();
            break;

        case 'g': case 'G':
            Coil_Set(&coil, COIL_OFF);
            (void)GyroCalibrate();
            ResetControl();
            break;

        case 'm': case 'M':
            MagCalibrate(30000U);
            ResetControl();
            break;

        case 'l': case 'L':
            if (bdot.cfg.law == BDOT_LAW_DIFF) {
                if (!AgreementKnown() || (Agreement() < 0.5f)) {
                    printf("\r\n>> NOT switching to GYRO: gyro/dB-dt agreement is %s.\r\n"
                           "   Spin the platform for ~10 s under DIFF first. If it settles\r\n"
                           "   negative, a magnetometer axis is flipped relative to the gyro -\r\n"
                           "   fix LSM9DS1_MAG_MAP_x in lsm9ds1.c.\r\n",
                           AgreementKnown() ? "below +0.5" : "not measured yet");
                    break;
                }
                BDOT_SetLaw(&bdot, BDOT_LAW_GYRO);
            } else {
                BDOT_SetLaw(&bdot, BDOT_LAW_DIFF);
            }
            printf("\r\n>> law: %s\r\n", BDOT_LawName(bdot.cfg.law));
            break;

        case 'c': case 'C':
            csvOn = !csvOn;
            if (csvOn) PrintCsvHeader();
            else       printf("\r\n>> CSV off\r\n");
            break;

        case 'f': case 'F':
            if (mode != MODE_FAULT) { printf("\r\n>> no fault to clear\r\n"); break; }
            Coil_ClearFault(&coil);
            if (CoilSelfTest()) {
                ResetControl();
                mode = MODE_DETUMBLE;
                detStart = HAL_GetTick();
                printf("\r\n>> fault cleared, detumbling\r\n");
            } else {
                EnterFault();
            }
            break;

        case 'h': case 'H': case '?':
            PrintHelp();
            break;

        default:
            break;
    }
}

/* ========================================================================= */
/*  IMU bring-up, recovery and calibration                                   */
/* ========================================================================= */
static bool ImuStart(void)
{
    LSM9DS1_Config cfg;
    uint8_t agId = 0U, mId = 0U;

    LSM9DS1_DefaultConfig(&cfg);
    cfg.gyroRange      = LSM9DS1_GYRO_500DPS;   /* hand spins exceed 245 deg/s */
    cfg.accelRange     = LSM9DS1_ACCEL_4G;
    cfg.magRange       = LSM9DS1_MAG_12GAUSS;   /* coil field at the IMU ~650 uT */
    cfg.agOdr          = LSM9DS1_AG_ODR_119HZ;
    cfg.magOdr         = LSM9DS1_M_ODR_80HZ;
    cfg.enableDrdyInt1 = false;                 /* everything is polled */

    LSM9DS1_Status st = LSM9DS1_Init(&imu, &hi2c1, &cfg);
    imu.hi2c = &hi2c1;
    (void)LSM9DS1_CheckWhoAmI(&imu, &agId, &mId);
    printf("LSM9DS1: WHO_AM_I AG 0x%02X (want 0x68), M 0x%02X (want 0x3D) -> %s\r\n",
           agId, mId, (st == LSM9DS1_OK) ? "OK" : "FAILED");
    if (st != LSM9DS1_OK) return false;

    const LSM9DS1_Vec3 hard = { MAG_HARD_IRON_X_UT, MAG_HARD_IRON_Y_UT, MAG_HARD_IRON_Z_UT };
    const LSM9DS1_Vec3 soft = { MAG_SOFT_IRON_X, MAG_SOFT_IRON_Y, MAG_SOFT_IRON_Z };
    LSM9DS1_SetMagCalibration(&imu, &hard, &soft);
    return true;
}

static void ImuRecover(void)
{
    printf("\r\n>> IMU not answering (%lu I2C errors) - resetting the bus\r\n",
           (unsigned long)imu.i2cErrors);
    Coil_Set(&coil, COIL_OFF);

    const LSM9DS1_Config cfgCopy = imu.cfg;
    const LSM9DS1_Vec3 hi = imu.magHardIron_uT, si = imu.magSoftIronScale;
    const LSM9DS1_Vec3 gb = imu.gyroBias_dps;
    const uint32_t errs = imu.i2cErrors;

    HAL_I2C_DeInit(&hi2c1);
    I2C1_BusRecovery();
    I2C1_Init();
    if (LSM9DS1_Init(&imu, &hi2c1, &cfgCopy) == LSM9DS1_OK) {
        imu.gyroBias_dps = gb;
        LSM9DS1_SetMagCalibration(&imu, &hi, &si);
        printf(">> IMU back\r\n");
    }
    imu.i2cErrors = errs + imu.i2cErrors;
    imuErrRun = 0U;
    BDOT_Reset(&bdot);
}

static bool GyroCalibrate(void)
{
    Coil_Set(&coil, COIL_OFF);
    printf("\r\nGyro bias: keep the platform STILL for 2 s...\r\n");
    WaitMs(500U);
    if (LSM9DS1_CalibrateGyro(&imu, GYRO_CAL_SAMPLES) != LSM9DS1_OK) {
        printf("  failed - IMU not delivering gyro samples\r\n");
        return false;
    }
    const LSM9DS1_Vec3 *gb = &imu.gyroBias_dps;
    printf("  bias %+.2f %+.2f %+.2f deg/s", gb->x, gb->y, gb->z);
    if ((fabsf(gb->x) > 10.0f) || (fabsf(gb->y) > 10.0f) || (fabsf(gb->z) > 10.0f)) {
        printf("  <-- large: was it moving? press g to redo");
    }
    printf("\r\n");
    return true;
}

/* Min/max hard- and soft-iron calibration. The coil stays off. */
static void MagCalibrate(uint32_t duration_ms)
{
    const LSM9DS1_Vec3 zero = {0.0f, 0.0f, 0.0f}, one = {1.0f, 1.0f, 1.0f};
    const LSM9DS1_Vec3 saveHard = imu.magHardIron_uT, saveSoft = imu.magSoftIronScale;
    LSM9DS1_Vec3 mn = { 1e9f,  1e9f,  1e9f};
    LSM9DS1_Vec3 mx = {-1e9f, -1e9f, -1e9f};
    const uint32_t t0 = HAL_GetTick();
    uint32_t lastPrint = t0;

    Coil_Set(&coil, COIL_OFF);
    WaitMs(20U);
    LSM9DS1_SetMagCalibration(&imu, &zero, &one);
    printf("\r\nMag calibration: turn the platform through every orientation for %lu s\r\n",
           (unsigned long)(duration_ms / 1000U));

    while ((HAL_GetTick() - t0) < duration_ms) {
        KeyPoll();
        if (!LSM9DS1_MagReady(&imu)) continue;
        if (LSM9DS1_ReadMag(&imu) != LSM9DS1_OK) continue;
        const LSM9DS1_Vec3 *m = &imu.mag_uT;
        if (m->x < mn.x) { mn.x = m->x; }
        if (m->x > mx.x) { mx.x = m->x; }
        if (m->y < mn.y) { mn.y = m->y; }
        if (m->y > mx.y) { mx.y = m->y; }
        if (m->z < mn.z) { mn.z = m->z; }
        if (m->z > mx.z) { mx.z = m->z; }
        if ((HAL_GetTick() - lastPrint) >= 1000U) {
            lastPrint = HAL_GetTick();
            printf("  %2lu s  span X %5.1f  Y %5.1f  Z %5.1f uT (want > 60 each)\r\n",
                   (unsigned long)((lastPrint - t0) / 1000U),
                   mx.x - mn.x, mx.y - mn.y, mx.z - mn.z);
        }
    }
    pendingKey = 0;

    const LSM9DS1_Vec3 hard = { (mx.x + mn.x) * 0.5f, (mx.y + mn.y) * 0.5f, (mx.z + mn.z) * 0.5f };
    const LSM9DS1_Vec3 half = { (mx.x - mn.x) * 0.5f, (mx.y - mn.y) * 0.5f, (mx.z - mn.z) * 0.5f };

    if ((half.x < 20.0f) || (half.y < 20.0f) || (half.z < 20.0f)) {
        printf("  REJECTED - not enough rotation (half-spans %.1f %.1f %.1f uT). "
               "Old values kept.\r\n", half.x, half.y, half.z);
        LSM9DS1_SetMagCalibration(&imu, &saveHard, &saveSoft);
        return;
    }
    const float avg = (half.x + half.y + half.z) / 3.0f;
    const LSM9DS1_Vec3 soft = { avg / half.x, avg / half.y, avg / half.z };
    LSM9DS1_SetMagCalibration(&imu, &hard, &soft);

    printf("  OK and in use now. To keep it after a reset, paste into main.c:\r\n");
    printf("#define MAG_HARD_IRON_X_UT    %.2ff\r\n", hard.x);
    printf("#define MAG_HARD_IRON_Y_UT    %.2ff\r\n", hard.y);
    printf("#define MAG_HARD_IRON_Z_UT    %.2ff\r\n", hard.z);
    printf("#define MAG_SOFT_IRON_X       %.4ff\r\n", soft.x);
    printf("#define MAG_SOFT_IRON_Y       %.4ff\r\n", soft.y);
    printf("#define MAG_SOFT_IRON_Z       %.4ff\r\n", soft.z);
}

/* ========================================================================= */
/*  Coil + magnetometer self-test                                            */
/*                                                                           */
/*  Drives the coil full forward, then full reverse, and measures both the   */
/*  current and the field change the magnetometer sees. This one test proves */
/*  the driver, the coil, the wiring, the current sense and the magnetometer */
/*  together, and gives the coil polarity relative to the IMU axes.          */
/* ========================================================================= */
static const char *CurrentVerdict(float i_mA, float exp_mA)
{
    if (i_mA < coil.cfg.open_mA)            return "NO CURRENT";
    if (i_mA > coil.cfg.over_mA)            return "OVERCURRENT";
    if (i_mA < coil.cfg.lowRatio * exp_mA)  return "LOW - resistance in series with the coil";
    return "ok";
}

static bool Saturated(const LSM9DS1_Vec3 *v)
{
    const float lim = 0.95f * MAG_FULLSCALE_UT;
    return (fabsf(v->x) > lim) || (fabsf(v->y) > lim) || (fabsf(v->z) > lim);
}

static bool CoilSelfTest(void)
{
    LSM9DS1_Vec3 b0, bf, br, b1;
    float iF, iR;
    const float expI = Coil_Expected_mA(&coil);
    bool ok = true;

    printf("\r\n---- coil self-test (about 1 s, keep the platform still) ----\r\n");

    Coil_Set(&coil, COIL_OFF);
    WaitMs(20U);
    if (!MagAverage(&b0, 2U, 8U)) {
        printf("  magnetometer not responding\r\n---- self-test FAILED ----\r\n");
        return false;
    }

    Coil_Set(&coil, COIL_FWD);
    WaitMs(CURRENT_SETTLE_MS);
    iF = Coil_ReadCurrent_mA(&coil);
    const bool mF = MagAverage(&bf, 2U, 8U);
    Coil_Set(&coil, COIL_OFF);
    WaitMs(50U);

    Coil_Set(&coil, COIL_REV);
    WaitMs(CURRENT_SETTLE_MS);
    iR = Coil_ReadCurrent_mA(&coil);
    const bool mR = MagAverage(&br, 2U, 8U);
    Coil_Set(&coil, COIL_OFF);
    WaitMs(50U);

    const bool m1 = MagAverage(&b1, 2U, 8U);

    /* ---- current ---- */
    printf("  current  FWD %5.0f mA  %s\r\n", iF, CurrentVerdict(iF, expI));
    printf("           REV %5.0f mA  %s\r\n", iR, CurrentVerdict(iR, expI));
    printf("           expected %.0f mA\r\n", expI);
    if ((iF < coil.cfg.open_mA) || (iR < coil.cfg.open_mA)) {
        coil.faultLatched    = true;
        coil.faultCause      = COIL_OPEN;
        coil.faultCurrent_mA = (iF < iR) ? iF : iR;
        ok = false;
    } else if ((iF > coil.cfg.over_mA) || (iR > coil.cfg.over_mA)) {
        coil.faultLatched    = true;
        coil.faultCause      = COIL_OVER;
        coil.faultCurrent_mA = (iF > iR) ? iF : iR;
        ok = false;
    } else {
        const float iMin = (iF < iR) ? iF : iR;
        if (iMin < coil.cfg.lowRatio * expI) {
            printf("  WARNING: %.0f ohm outside the coil - a bad joint. It will still run,\r\n"
                   "           with less torque. Move coil and 12 V off the breadboard.\r\n",
                   Coil_ExtraOhms(&coil, iMin));
        }
    }
    coil.lastCurrent_mA = iF;
    if (!ok) {
        printf("---- self-test FAILED ----\r\n");
        return false;
    }

    /* ---- field ---- */
    if (!mF || !mR || !m1) {
        printf("  magnetometer timed out while the coil was on\r\n"
               "---- self-test FAILED ----\r\n");
        return false;
    }
    const LSM9DS1_Vec3 dF = { bf.x - b0.x, bf.y - b0.y, bf.z - b0.z };
    const LSM9DS1_Vec3 dR = { br.x - b0.x, br.y - b0.y, br.z - b0.z };
    const LSM9DS1_Vec3 dr = { b1.x - b0.x, b1.y - b0.y, b1.z - b0.z };
    const float aF = Axis(&dF, COIL_AXIS), aR = Axis(&dR, COIL_AXIS);
    const float centre_uT = 2.0f * 1.41421356f * MU0 * COIL_TURNS * (iF / 1000.0f)
                          / (3.14159265f * COIL_SIDE_M) * 1e6f;
    const char axc = "XYZ"[COIL_AXIS];

    printf("  field change, FWD  %+7.1f %+7.1f %+7.1f uT  (|%.1f|)\r\n", dF.x, dF.y, dF.z, Norm(&dF));
    printf("                REV  %+7.1f %+7.1f %+7.1f uT  (|%.1f|)\r\n", dR.x, dR.y, dR.z, Norm(&dR));
    printf("  along the coil axis (%c): FWD %+.1f, REV %+.1f uT; %.0f uT at the coil centre\r\n",
           axc, aF, aR, centre_uT);

    if (Saturated(&bf) || Saturated(&br)) {
        printf("  WARNING: magnetometer saturated with the coil on - IMU too close to the\r\n"
               "           wire. Move it toward the coil centre.\r\n");
    }
    /* ---- polarity ----
     * Trusted when the coil's effect is clear (> 5 uT), opposite for FWD and
     * REV, and at least 5x larger than any drift from the platform moving. */
    const float motion   = Norm(&dr);
    const float weaker   = (fabsf(aF) < fabsf(aR)) ? fabsf(aF) : fabsf(aR);
    const bool  seen     = weaker > 5.0f;
    const bool  opposite = seen && ((aF > 0.0f) != (aR > 0.0f));
    const bool  dominant = weaker > 5.0f * motion;
    if (seen && opposite && dominant) {
        const int8_t measured = (aF > 0.0f) ? 1 : -1;
        printf("  FWD current makes the field point %c%c at the IMU\r\n",
               (measured > 0) ? '+' : '-', axc);
        if (COIL_POLARITY_AUTO) {
            polarity = measured;
            polarityKnown = true;
            printf("  polarity = %+d (auto; valid with the IMU inside the coil)\r\n", polarity);
        } else {
            polarityKnown = true;
            printf("  polarity = %+d (fixed in main.c); the test suggests %+d\r\n",
                   polarity, measured);
        }
    } else if (!seen) {
        printf("  the magnetometer barely sees the coil along %c (%.1f uT, need > 5).\r\n"
               "  Is the IMU near the coil, and is COIL_AXIS right? Keeping polarity %+d.\r\n",
               axc, weaker, polarity);
    } else if (!opposite) {
        printf("  FWD and REV moved the field the SAME way along %c - not the coil's doing\r\n"
               "  (saturation, or steel being magnetised). Keeping polarity %+d.\r\n",
               axc, polarity);
    } else {
        printf("  platform moved %.1f uT during the test, against %.1f uT from the coil.\r\n"
               "  Keeping polarity %+d; press t again with it still.\r\n",
               motion, weaker, polarity);
    }
    BDOT_SetPolarity(&bdot, polarity);

    printf("---- self-test PASSED ----\r\n");
    return true;
}

/* ========================================================================= */
/*  Peripheral set-up                                                        */
/* ========================================================================= */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef       osc = {0};
    RCC_ClkInitTypeDef       clk = {0};
    RCC_PeriphCLKInitTypeDef per = {0};

    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK) Error_Handler();

    /* MSI 4 MHz -> PLL x40 /2 -> 80 MHz SYSCLK = HCLK = PCLK1 = PCLK2 */
    osc.OscillatorType      = RCC_OSCILLATORTYPE_MSI;
    osc.MSIState            = RCC_MSI_ON;
    osc.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
    osc.MSIClockRange       = RCC_MSIRANGE_6;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_MSI;
    osc.PLL.PLLM            = 1;
    osc.PLL.PLLN            = 40;
    osc.PLL.PLLP            = RCC_PLLP_DIV7;
    osc.PLL.PLLQ            = RCC_PLLQ_DIV2;
    osc.PLL.PLLR            = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) Error_Handler();

    per.PeriphClockSelection  = RCC_PERIPHCLK_LPUART1 | RCC_PERIPHCLK_I2C1 | RCC_PERIPHCLK_ADC;
    per.Lpuart1ClockSelection = RCC_LPUART1CLKSOURCE_PCLK1;
    per.I2c1ClockSelection    = RCC_I2C1CLKSOURCE_PCLK1;
    per.AdcClockSelection     = RCC_ADCCLKSOURCE_SYSCLK;   /* ADC needs a kernel clock */
    if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK) Error_Handler();
}

static void GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Coil inputs: latch LOW in the output register before the pin becomes
     * an output, so the bridge never sees a glitch at power-up. */
    HAL_GPIO_WritePin(IN1_PORT, IN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN2_PORT, IN2_PIN, GPIO_PIN_RESET);
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_PULLDOWN;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin   = IN1_PIN;  HAL_GPIO_Init(IN1_PORT, &g);   /* PB3  D3 -> IN1 */
    g.Pin   = IN2_PIN;  HAL_GPIO_Init(IN2_PORT, &g);   /* PA15 D5 -> IN2 */

    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
    g.Pin  = LED_PIN;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(LED_PORT, &g);

    g.Pin  = GPIO_PIN_0;                               /* PA0 analog, IPROPI */
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);
}

static void LPUART1_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_LPUART1_CLK_ENABLE();
    g.Pin       = GPIO_PIN_2 | GPIO_PIN_3;             /* PA2 TX, PA3 RX */
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF8_LPUART1;
    HAL_GPIO_Init(GPIOA, &g);

    hlpuart1.Instance                    = LPUART1;
    hlpuart1.Init.BaudRate               = 115200;
    hlpuart1.Init.WordLength             = UART_WORDLENGTH_8B;
    hlpuart1.Init.StopBits               = UART_STOPBITS_1;
    hlpuart1.Init.Parity                 = UART_PARITY_NONE;
    hlpuart1.Init.Mode                   = UART_MODE_TX_RX;
    hlpuart1.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
    hlpuart1.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
    hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&hlpuart1) != HAL_OK) Error_Handler();
}

/* Leave deep power-down and start the ADC regulator by hand. ADVREGEN only
 * reads back 1 if the ADC has a kernel clock, so this also proves the clock
 * mux took effect. */
static HAL_StatusTypeDef AdcPowerUp(void)
{
    uint32_t cr = ADC1->CR & ~(ADC_CR_ADEN | ADC_CR_ADDIS | ADC_CR_ADSTART |
                               ADC_CR_JADSTART | ADC_CR_ADSTP | ADC_CR_JADSTP);
    ADC1->CR = cr & ~ADC_CR_DEEPPWD;
    ADC1->CR = (cr & ~ADC_CR_DEEPPWD) | ADC_CR_ADVREGEN;

    const uint32_t t0 = HAL_GetTick();
    while ((ADC1->CR & ADC_CR_ADVREGEN) == 0U) {
        if ((HAL_GetTick() - t0) > 10U) return HAL_ERROR;
    }
    HAL_Delay(2U);
    return HAL_OK;
}

static void ADC1_Init(void)
{
    ADC_ChannelConfTypeDef s = {0};

    __HAL_RCC_ADC_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    if (AdcPowerUp() != HAL_OK) {
        printf("ADC regulator did not start - the ADC has no clock.\r\n");
        Error_Handler();
    }

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_ASYNC_DIV1;
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait      = DISABLE;
    hadc1.Init.ContinuousConvMode    = ENABLE;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.OversamplingMode      = DISABLE;

    /* READY makes HAL_ADC_Init skip HAL_ADC_MspInit, so the generated msp
     * file cannot undo anything done here. */
    hadc1.State     = HAL_ADC_STATE_READY;
    hadc1.ErrorCode = HAL_ADC_ERROR_NONE;
    hadc1.Lock      = HAL_UNLOCKED;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

    s.Channel      = ADC_CHANNEL_5;                    /* PA0 */
    s.Rank         = ADC_REGULAR_RANK_1;
    s.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;       /* 8.2 us per sample */
    s.SingleDiff   = ADC_SINGLE_ENDED;
    s.OffsetNumber = ADC_OFFSET_NONE;
    s.Offset       = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &s) != HAL_OK) Error_Handler();

    hdma_adc1.Instance                 = DMA1_Channel1;
    hdma_adc1.Init.Request             = DMA_REQUEST_0;
    hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode                = DMA_CIRCULAR;
    hdma_adc1.Init.Priority            = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) Error_Handler();
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) Error_Handler();
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcBuf, ADC_BUF_LEN) != HAL_OK) Error_Handler();
    __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT | DMA_IT_TC);   /* no IRQ wanted */
}

static void I2C1_Pins(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin       = I2C_SDA_PIN | I2C_SCL_PIN;           /* PB7 SDA, PB8 SCL */
    g.Mode      = GPIO_MODE_AF_OD;
    g.Pull      = GPIO_NOPULL;                         /* pull-ups on the breakout */
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(I2C_PORT, &g);
}

static void I2C1_Init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();

    hi2c1.Instance              = I2C1;
    hi2c1.Init.Timing           = 0x00702991;          /* 400 kHz at PCLK1 80 MHz */
    hi2c1.Init.OwnAddress1      = 0;
    hi2c1.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2      = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
    if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK) Error_Handler();
    if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK) Error_Handler();

    I2C1_Pins();      /* after HAL_I2C_Init, so these pins win over any msp */
}

/* If a reset caught the IMU mid-byte it can hold SDA low forever. Clock SCL
 * by hand until it lets go, then send a STOP. */
static void I2C1_BusRecovery(void)
{
    GPIO_InitTypeDef g = {0};

    HAL_GPIO_WritePin(I2C_PORT, I2C_SCL_PIN | I2C_SDA_PIN, GPIO_PIN_SET);
    g.Pin   = I2C_SCL_PIN | I2C_SDA_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(I2C_PORT, &g);
    HAL_Delay(1U);

    for (int i = 0; i < 9; i++) {
        if (HAL_GPIO_ReadPin(I2C_PORT, I2C_SDA_PIN) == GPIO_PIN_SET) break;
        HAL_GPIO_WritePin(I2C_PORT, I2C_SCL_PIN, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 200; d++) { }
        HAL_GPIO_WritePin(I2C_PORT, I2C_SCL_PIN, GPIO_PIN_SET);
        for (volatile int d = 0; d < 200; d++) { }
    }
    HAL_GPIO_WritePin(I2C_PORT, I2C_SDA_PIN, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 200; d++) { }
    HAL_GPIO_WritePin(I2C_PORT, I2C_SDA_PIN, GPIO_PIN_SET);
    for (volatile int d = 0; d < 200; d++) { }

    HAL_GPIO_DeInit(I2C_PORT, I2C_SCL_PIN | I2C_SDA_PIN);
}

/* ========================================================================= */
/*  Failure handling - coil off first, then say why, forever                 */
/* ========================================================================= */
static void BusyWait(volatile uint32_t n) { while (n--) { __NOP(); } }

static void CoilPinsLow(void)
{
    HAL_GPIO_WritePin(IN1_PORT, IN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN2_PORT, IN2_PIN, GPIO_PIN_RESET);
}

static void Fatal(const char *why)
{
    CoilPinsLow();
    while (1) {
        printf("\r\nFATAL: %s\r\n", why);
        if (strstr(why, "LSM9DS1") != NULL) {
            printf("  Check: 3V3 and GND to the breakout, SDA to PB7 (CN7-21), SCL to\r\n"
                   "  PB8 (D15), and that the WHO_AM_I values above are 0x68 / 0x3D.\r\n");
        }
        for (int i = 0; i < 20; i++) {
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
            BusyWait(1600000U);
        }
    }
}

void Error_Handler(void)
{
    CoilPinsLow();
    __disable_irq();
    while (1) {
        if (uartReady) {
            const char *a = "\r\nFATAL: start-up failed at: ";
            UartPut(a, (int)strlen(a));
            UartPut(bootStage, (int)strlen(bootStage));
            UartPut("\r\n", 2);
        }
        for (int i = 0; i < 20; i++) {
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
            BusyWait(1600000U);
        }
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file; (void)line;
}
#endif
