/**
 * @file    main.c
 * @brief   LSM9DS1 IMU on NUCLEO-L452RE-P, with magnetometer calibration.
 *          IMU circuit only - no motor driver, no coil.
 *
 *  Wiring
 *    LSM9DS1 VIN -> 3V3        LSM9DS1 GND -> GND
 *    LSM9DS1 SDA -> PB7 (CN7-21)   LSM9DS1 SCL -> PB8 (CN10-3, D15)
 *    Console: ST-LINK virtual COM port (LPUART1 PA2/PA3), 115200 8N1
 *    PB13 LD4 heartbeat
 *
 *  What it does
 *    - prints accel, gyro, magnetometer, |B| and the dip angle once a second
 *    - calibrates the magnetometer (hard + soft iron) on a key press
 *    - checks the calibration (|B| must stay constant as the board turns)
 *    - saves the calibration in the last flash page, so it survives resets
 *
 *  Keys (single key, no Enter)
 *    c  calibrate magnetometer (rotate the board for 40 s; c again stops early)
 *    q  quality check (rotate the board for 20 s)
 *    s  save calibration to flash          e  erase the saved calibration
 *    r  revert to the values compiled in    g  gyro bias calibration (keep still)
 *    v  CSV stream on/off (10 Hz)           h  help
 *
 *  Every peripheral is set up in this file; the CubeMX-generated
 *  MX_xxx_Init functions are not used.
 */
#include "main.h"
#include "lsm9ds1.h"
#include "magcal.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* ========================================================================= */
/*  Settings                                                                 */
/* ========================================================================= */
#define REPORT_PERIOD_MS      1000U
#define CSV_PERIOD_MS         100U
#define CAL_DURATION_MS       40000U
#define CHECK_DURATION_MS     20000U
#define CAL_MIN_STEP_UT       1.5f     /* keep a point only this far from the last */
#define GYRO_CAL_SAMPLES      200U

/* Keep the SAME range as the ADCS firmware (+/-12 gauss), so the constants
 * found here can be pasted straight into it. */
#define MAG_RANGE             LSM9DS1_MAG_12GAUSS

/* Local field for the checks: IGRF-2026, Bhopal. Change for another place. */
#define LOCAL_FIELD_UT        46.0f
#define LOCAL_DIP_DEG         36.4f

/* Calibration compiled in (used when nothing valid is saved in flash).
 * Paste the lines printed after a calibration here. */
#define MAG_HARD_IRON_X_UT    0.0f
#define MAG_HARD_IRON_Y_UT    0.0f
#define MAG_HARD_IRON_Z_UT    0.0f
#define MAG_SOFT_IRON_X       1.0f
#define MAG_SOFT_IRON_Y       1.0f
#define MAG_SOFT_IRON_Z       1.0f

/* Last 2 kB page of the 512 kB flash: STM32L452RE page 255. The program is
 * far smaller than 510 kB, so this page is never part of it. */
#define CAL_FLASH_PAGE        255U
#define CAL_FLASH_ADDR        (0x08000000UL + (CAL_FLASH_PAGE * 2048UL))
#define CAL_MAGIC             0x4D41474CUL     /* "MAGL" */
#define CAL_LAYOUT_VERSION    1UL

#define LED_PORT              GPIOB
#define LED_PIN               GPIO_PIN_13
#define I2C_PORT              GPIOB
#define I2C_SDA_PIN           GPIO_PIN_7
#define I2C_SCL_PIN           GPIO_PIN_8

#define RAD2DEG               57.29578f
#define IMU_ERR_RUN_RECOVER   5U

/* ========================================================================= */
I2C_HandleTypeDef  hi2c1;
UART_HandleTypeDef hlpuart1;

static LSM9DS1_Handle   imu;
static MagCal_Collector collector;        /* 9.6 kB, static on purpose */

typedef enum { CAL_NONE = 0, CAL_COMPILED, CAL_FLASH, CAL_NEW } CalSource;
static const char *const calName[] = {
    "none (raw)", "compiled in main.c", "loaded from flash", "new, not saved"
};
static CalSource calSource   = CAL_NONE;
static float     calSpread   = -1.0f;     /* % from the last solve or check */

static bool        uartReady  = false;
static const char *bootStage  = "HAL_Init";
static char        pendingKey = 0;
static bool        csvOn      = false;
static uint32_t    errRun     = 0U;

/* averages between two reports */
static struct {
    float a[3], g[3], b[3], t;
    uint32_t nAg, nMag;
} avg;

/* saved calibration record: 40 bytes = 5 double-words */
typedef struct {
    uint32_t magic;
    uint32_t version;
    float    offset[3];
    float    scale[3];
    uint32_t check;
    uint32_t pad;
} CalRecord;

void SystemClock_Config(void);
static void GPIO_Init(void);
static void LPUART1_Init(void);
static void I2C1_Init(void);
static void I2C1_BusRecovery(void);
static bool ImuStart(void);
static void ImuRecover(void);
static void HandleKey(char k);
static void PrintHelp(void);

/* ========================================================================= */
/*  Console: polled LPUART1                                                  */
/* ========================================================================= */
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

static char TakeKey(void)
{
    char k = pendingKey;
    pendingKey = 0;
    return k;
}

static void WaitMs(uint32_t ms)
{
    const uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < ms) KeyPoll();
}

/* ========================================================================= */
/*  Small vector helpers                                                     */
/* ========================================================================= */
static float Norm3(float x, float y, float z) { return sqrtf(x * x + y * y + z * z); }

/* Dip (inclination) angle: how far the field points below horizontal.
 * The accelerometer at rest reads +1 g pointing UP, so
 *     dip = asin( -(a . B) / (|a| |B|) ).
 * It must come out the same in every orientation - but only if the
 * magnetometer and accelerometer axes agree AND the magnetometer is
 * calibrated. */
static float DipDeg(const float a[3], const float b[3])
{
    const float na = Norm3(a[0], a[1], a[2]), nb = Norm3(b[0], b[1], b[2]);
    if ((na < 0.3f) || (nb < 1.0f)) return 0.0f;
    float s = -(a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (na * nb);
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    return asinf(s) * RAD2DEG;
}

/* Calibrated field in the accel/gyro axis frame */
static void FieldAG(float out[3])
{
    LSM9DS1_Vec3 b;
    LSM9DS1_MagToAGFrame(&imu.mag_uT, &b);
    out[0] = b.x; out[1] = b.y; out[2] = b.z;
}

/* ========================================================================= */
/*  Calibration storage                                                      */
/* ========================================================================= */
static uint32_t RecordCheck(const CalRecord *r)
{
    const uint32_t *w = (const uint32_t *)r;
    uint32_t h = 2166136261UL;                      /* FNV-1a over 8 words */
    for (int i = 0; i < 8; i++) { h ^= w[i]; h *= 16777619UL; }
    return h;
}

static void ApplyCal(const float off[3], const float sc[3], CalSource src)
{
    const LSM9DS1_Vec3 h = { off[0], off[1], off[2] };
    const LSM9DS1_Vec3 s = { sc[0],  sc[1],  sc[2]  };
    LSM9DS1_SetMagCalibration(&imu, &h, &s);
    calSource = src;
}

static bool FlashLoad(void)
{
    CalRecord r;
    memcpy(&r, (const void *)CAL_FLASH_ADDR, sizeof(r));
    if ((r.magic != CAL_MAGIC) || (r.version != CAL_LAYOUT_VERSION)) return false;
    if (r.check != RecordCheck(&r)) return false;
    for (int i = 0; i < 3; i++) {
        if (!isfinite(r.offset[i]) || !isfinite(r.scale[i])) return false;
        if ((r.scale[i] < 0.5f) || (r.scale[i] > 2.0f))      return false;
    }
    ApplyCal(r.offset, r.scale, CAL_FLASH);
    return true;
}

static bool FlashErasePage(void)
{
    FLASH_EraseInitTypeDef er = {0};
    uint32_t pageError = 0U;
    er.TypeErase = FLASH_TYPEERASE_PAGES;
    er.Banks     = FLASH_BANK_1;
    er.Page      = CAL_FLASH_PAGE;
    er.NbPages   = 1U;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    return (HAL_FLASHEx_Erase(&er, &pageError) == HAL_OK);
}

static bool FlashSave(void)
{
    CalRecord r;
    uint64_t  dw[sizeof(CalRecord) / 8U];
    bool ok;

    memset(&r, 0, sizeof(r));
    r.magic   = CAL_MAGIC;
    r.version = CAL_LAYOUT_VERSION;
    r.offset[0] = imu.magHardIron_uT.x;   r.scale[0] = imu.magSoftIronScale.x;
    r.offset[1] = imu.magHardIron_uT.y;   r.scale[1] = imu.magSoftIronScale.y;
    r.offset[2] = imu.magHardIron_uT.z;   r.scale[2] = imu.magSoftIronScale.z;
    r.check   = RecordCheck(&r);
    memcpy(dw, &r, sizeof(r));

    HAL_FLASH_Unlock();
    ok = FlashErasePage();
    for (uint32_t i = 0U; ok && (i < (sizeof(dw) / 8U)); i++) {
        ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                CAL_FLASH_ADDR + 8U * i, dw[i]) == HAL_OK);
    }
    HAL_FLASH_Lock();

    /* read back and compare */
    if (ok) ok = (memcmp((const void *)CAL_FLASH_ADDR, &r, sizeof(r)) == 0);
    return ok;
}

static bool FlashErase(void)
{
    HAL_FLASH_Unlock();
    const bool ok = FlashErasePage();
    HAL_FLASH_Lock();
    return ok;
}

static void LoadCompiledCal(void)
{
    const float off[3] = { MAG_HARD_IRON_X_UT, MAG_HARD_IRON_Y_UT, MAG_HARD_IRON_Z_UT };
    const float sc[3]  = { MAG_SOFT_IRON_X, MAG_SOFT_IRON_Y, MAG_SOFT_IRON_Z };
    const bool identity = (off[0] == 0.0f) && (off[1] == 0.0f) && (off[2] == 0.0f) &&
                          (sc[0] == 1.0f) && (sc[1] == 1.0f) && (sc[2] == 1.0f);
    ApplyCal(off, sc, identity ? CAL_NONE : CAL_COMPILED);
}

static void PrintCal(void)
{
    printf("  offset (hard iron)  %+8.2f %+8.2f %+8.2f uT\r\n",
           imu.magHardIron_uT.x, imu.magHardIron_uT.y, imu.magHardIron_uT.z);
    printf("  scale  (soft iron)  %8.4f %8.4f %8.4f\r\n",
           imu.magSoftIronScale.x, imu.magSoftIronScale.y, imu.magSoftIronScale.z);
}

static void PrintDefines(void)
{
    printf("  Paste into main.c (this file AND the ADCS firmware) to compile it in:\r\n");
    printf("#define MAG_HARD_IRON_X_UT    %.2ff\r\n", imu.magHardIron_uT.x);
    printf("#define MAG_HARD_IRON_Y_UT    %.2ff\r\n", imu.magHardIron_uT.y);
    printf("#define MAG_HARD_IRON_Z_UT    %.2ff\r\n", imu.magHardIron_uT.z);
    printf("#define MAG_SOFT_IRON_X       %.4ff\r\n", imu.magSoftIronScale.x);
    printf("#define MAG_SOFT_IRON_Y       %.4ff\r\n", imu.magSoftIronScale.y);
    printf("#define MAG_SOFT_IRON_Z       %.4ff\r\n", imu.magSoftIronScale.z);
}

/* ========================================================================= */
/*  Sensor service                                                           */
/* ========================================================================= */
/* Reads whatever is fresh. Returns bit 0 = new accel/gyro, bit 1 = new mag. */
static uint8_t ServiceImu(void)
{
    uint8_t got = 0U;
    bool fail = false;

    if (LSM9DS1_AccelGyroReady(&imu)) {
        if (LSM9DS1_ReadAccelGyro(&imu) == LSM9DS1_OK) got |= 1U; else fail = true;
    }
    if (LSM9DS1_MagReady(&imu)) {
        if (LSM9DS1_ReadMag(&imu) == LSM9DS1_OK) got |= 2U; else fail = true;
    }
    if (fail) {
        if (++errRun >= IMU_ERR_RUN_RECOVER) ImuRecover();
    } else if (got != 0U) {
        errRun = 0U;
    }
    return got;
}

/* ========================================================================= */
/*  Magnetometer calibration                                                 */
/* ========================================================================= */
static void MagCalibrate(void)
{
    const LSM9DS1_Vec3 zero = {0.0f, 0.0f, 0.0f}, one = {1.0f, 1.0f, 1.0f};
    const LSM9DS1_Vec3 keepOff = imu.magHardIron_uT, keepSc = imu.magSoftIronScale;
    const CalSource keepSrc = calSource;
    MagCal_Result res;
    uint32_t t0, lastPrint;

    printf("\r\n================ MAGNETOMETER CALIBRATION ================\r\n");
    printf("Hold the board away from steel, laptops and power supplies.\r\n");
    printf("Turn it slowly through EVERY orientation for %lu s: point each of\r\n"
           "its six faces up, then down, and roll it between them.\r\n",
           (unsigned long)(CAL_DURATION_MS / 1000U));
    printf("Press c again to finish early once all six faces show >= %u.\r\n\r\n",
           (unsigned)MAGCAL_MIN_PER_FACE);

    LSM9DS1_SetMagCalibration(&imu, &zero, &one);     /* collect RAW data */
    MagCal_Begin(&collector, CAL_MIN_STEP_UT);
    (void)TakeKey();

    t0 = HAL_GetTick();
    lastPrint = t0;
    while ((HAL_GetTick() - t0) < CAL_DURATION_MS) {
        KeyPoll();
        if (ServiceImu() & 2U) {
            float b[3];
            FieldAG(b);
            (void)MagCal_Add(&collector, b);
        }
        if ((HAL_GetTick() - lastPrint) >= 1000U) {
            uint16_t f[6];
            float span[3];
            lastPrint = HAL_GetTick();
            MagCal_Faces(&collector, f);
            MagCal_Spans(&collector, span);
            printf("  %2lu s  points %3u | faces +X %3u -X %3u +Y %3u -Y %3u +Z %3u -Z %3u"
                   " | span %5.1f %5.1f %5.1f uT\r\n",
                   (unsigned long)((lastPrint - t0) / 1000U), (unsigned)collector.n,
                   f[0], f[1], f[2], f[3], f[4], f[5], span[0], span[1], span[2]);
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        }
        if (TakeKey() == 'c') { printf("  stopped by key\r\n"); break; }
    }

    const MagCal_Status st = MagCal_Solve(&collector, &res);
    if (st != MAGCAL_OK) {
        printf("\r\nREJECTED: %s\r\n", MagCal_StatusString(st));
        printf("  (%u points; faces +X %u -X %u +Y %u -Y %u +Z %u -Z %u)\r\n",
               (unsigned)res.nPoints, res.faces[0], res.faces[1], res.faces[2],
               res.faces[3], res.faces[4], res.faces[5]);
        printf("  Previous calibration kept. Press c to try again.\r\n");
        LSM9DS1_SetMagCalibration(&imu, &keepOff, &keepSc);
        calSource = keepSrc;
        return;
    }

    ApplyCal(res.offset, res.scale, CAL_NEW);
    calSpread = res.spreadPct;

    printf("\r\nRESULT (%u points, %u dropped as interference spikes)\r\n",
           (unsigned)res.nPoints, (unsigned)res.outliers);
    printf("  |B| spread before    %5.1f %%\r\n", res.rawSpreadPct);
    printf("  min/max method       %5.1f %%\r\n", res.minmaxSpreadPct);
    if (res.fitSpreadPct >= 0.0f) printf("  ellipsoid fit        %5.1f %%\r\n", res.fitSpreadPct);
    else                          printf("  ellipsoid fit        failed\r\n");
    printf("  using %s: spread %.1f %%, mean |B| %.1f uT (local field %.1f uT)\r\n",
           res.usedFit ? "the ellipsoid fit" : "min/max", res.spreadPct,
           res.meanField_uT, LOCAL_FIELD_UT);
    PrintCal();

    if (res.spreadPct < 2.0f)      printf("  verdict: GOOD\r\n");
    else if (res.spreadPct < 5.0f) printf("  verdict: USABLE - repeat further from steel for better\r\n");
    else                           printf("  verdict: POOR - something magnetic moved with the board, or it\r\n"
                                          "           was too close to steel. Repeat.\r\n");
    if (fabsf(res.meanField_uT - LOCAL_FIELD_UT) > 0.25f * LOCAL_FIELD_UT) {
        printf("  NOTE: mean |B| is far from %.0f uT - the room's field is distorted here.\r\n",
               LOCAL_FIELD_UT);
    }
    printf("  In use now. Press s to save to flash, q to check it.\r\n");
    PrintDefines();
}

/* ========================================================================= */
/*  Quality check: |B| and dip must be constant while the board turns        */
/* ========================================================================= */
static void QualityCheck(void)
{
    double sB = 0.0, qB = 0.0, sD = 0.0, qD = 0.0;
    float  bMin = 1e9f, bMax = 0.0f;
    uint32_t n = 0U, t0 = HAL_GetTick(), lastPrint = t0;

    printf("\r\n---- quality check: turn the board slowly in all directions for %lu s ----\r\n",
           (unsigned long)(CHECK_DURATION_MS / 1000U));
    (void)TakeKey();

    while ((HAL_GetTick() - t0) < CHECK_DURATION_MS) {
        KeyPoll();
        if (ServiceImu() & 2U) {
            float b[3];
            const float a[3] = { imu.accel_g.x, imu.accel_g.y, imu.accel_g.z };
            FieldAG(b);
            const float m = Norm3(b[0], b[1], b[2]);
            const float d = DipDeg(a, b);
            sB += m;  qB += (double)m * m;
            sD += d;  qD += (double)d * d;
            if (m < bMin) bMin = m;
            if (m > bMax) bMax = m;
            n++;
        }
        if ((HAL_GetTick() - lastPrint) >= 2000U) {
            lastPrint = HAL_GetTick();
            printf("  %2lu s  |B| now %5.1f uT\r\n",
                   (unsigned long)((lastPrint - t0) / 1000U), Norm3(imu.mag_uT.x, imu.mag_uT.y, imu.mag_uT.z));
        }
        if (TakeKey() == 'q') break;
    }
    if (n < 50U) { printf("  not enough samples\r\n"); return; }

    const double mB = sB / n, mD = sD / n;
    const double vB = qB / n - mB * mB, vD = qD / n - mD * mD;
    const float  spread = (float)(100.0 * sqrt((vB > 0.0) ? vB : 0.0) / mB);
    const float  dipStd = (float)sqrt((vD > 0.0) ? vD : 0.0);
    calSpread = spread;

    printf("  |B|  mean %.1f uT, min %.1f, max %.1f, spread %.1f %%   -> %s\r\n",
           mB, bMin, bMax, spread,
           (spread < 2.0f) ? "GOOD" : (spread < 5.0f) ? "usable" : "POOR: recalibrate (c)");
    printf("  dip  mean %+.1f deg (local %.1f), wobble %.1f deg       -> %s\r\n",
           mD, LOCAL_DIP_DEG, dipStd,
           (dipStd < 3.0f) ? "axes agree" :
           (spread < 5.0f) ? "|B| is fine but the dip moves: a magnetometer axis\r\n"
                             "       is flipped relative to the accelerometer (LSM9DS1_MAG_MAP_x)"
                           : "fix the calibration first");
}

/* ========================================================================= */
/*  Reports                                                                  */
/* ========================================================================= */
static void Accumulate(uint8_t got)
{
    if (got & 1U) {
        avg.a[0] += imu.accel_g.x;  avg.a[1] += imu.accel_g.y;  avg.a[2] += imu.accel_g.z;
        avg.g[0] += imu.gyro_dps.x; avg.g[1] += imu.gyro_dps.y; avg.g[2] += imu.gyro_dps.z;
        avg.t    += imu.temp_C;
        avg.nAg++;
    }
    if (got & 2U) {
        float b[3];
        FieldAG(b);
        avg.b[0] += b[0];  avg.b[1] += b[1];  avg.b[2] += b[2];
        avg.nMag++;
    }
}

static void Report(uint32_t now)
{
    float a[3], g[3], b[3];
    const float na = (avg.nAg  > 0U) ? (float)avg.nAg  : 1.0f;
    const float nm = (avg.nMag > 0U) ? (float)avg.nMag : 1.0f;
    for (int i = 0; i < 3; i++) { a[i] = avg.a[i] / na; g[i] = avg.g[i] / na; b[i] = avg.b[i] / nm; }

    const float roll  = atan2f(a[1], a[2]) * RAD2DEG;
    const float pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD2DEG;
    const float bMag  = Norm3(b[0], b[1], b[2]);

    printf("\r\n[%7.1f s]  magnetometer calibration: %s", (float)now / 1000.0f, calName[calSource]);
    if (calSpread >= 0.0f) printf(" (spread %.1f %%)", calSpread);
    printf("\r\n");
    printf("  ACCEL  %+7.3f %+7.3f %+7.3f g     |a| %6.3f g    roll %+6.1f  pitch %+6.1f deg\r\n",
           a[0], a[1], a[2], Norm3(a[0], a[1], a[2]), roll, pitch);
    printf("  GYRO   %+7.2f %+7.2f %+7.2f dps   |w| %6.2f dps\r\n",
           g[0], g[1], g[2], Norm3(g[0], g[1], g[2]));
    printf("  MAG    %+7.2f %+7.2f %+7.2f uT    |B| %6.2f uT   dip %+5.1f deg  (local %.1f uT, %.1f deg)\r\n",
           b[0], b[1], b[2], bMag, DipDeg(a, b), LOCAL_FIELD_UT, LOCAL_DIP_DEG);
    printf("  TEMP   %5.1f C    samples/s: AG %lu  MAG %lu    I2C errors %lu\r\n",
           avg.t / na, (unsigned long)avg.nAg, (unsigned long)avg.nMag,
           (unsigned long)imu.i2cErrors);
    if (calSource == CAL_NONE) printf("  (raw magnetometer - press c to calibrate)\r\n");
    memset(&avg, 0, sizeof(avg));
}

static void CsvLine(uint32_t now)
{
    float b[3];
    const float a[3] = { imu.accel_g.x, imu.accel_g.y, imu.accel_g.z };
    FieldAG(b);
    printf("CSV,%lu,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f\r\n",
           (unsigned long)now, a[0], a[1], a[2],
           imu.gyro_dps.x, imu.gyro_dps.y, imu.gyro_dps.z,
           b[0], b[1], b[2], Norm3(b[0], b[1], b[2]), DipDeg(a, b));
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
    GPIO_Init();
    bootStage = "LPUART1";
    LPUART1_Init();
    uartReady = true;
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("\r\n\r\n=== LSM9DS1 + magnetometer calibration, NUCLEO-L452RE-P ===\r\n");

    bootStage = "I2C1 / LSM9DS1";
    I2C1_BusRecovery();
    I2C1_Init();
    while (!ImuStart()) {
        printf("IMU not found - check 3V3, GND, SDA->PB7, SCL->PB8. Retrying in 1 s\r\n");
        HAL_Delay(1000U);
        HAL_I2C_DeInit(&hi2c1);
        I2C1_BusRecovery();
        I2C1_Init();
    }
    bootStage = "running";

    if (FlashLoad()) {
        printf("Magnetometer calibration loaded from flash:\r\n");
    } else {
        LoadCompiledCal();
        printf("No calibration in flash; using %s:\r\n", calName[calSource]);
    }
    PrintCal();

    printf("\r\nGyro bias: keep the board STILL for 2 s...\r\n");
    WaitMs(500U);
    if (LSM9DS1_CalibrateGyro(&imu, GYRO_CAL_SAMPLES) == LSM9DS1_OK) {
        printf("  bias %+.2f %+.2f %+.2f dps\r\n",
               imu.gyroBias_dps.x, imu.gyroBias_dps.y, imu.gyroBias_dps.z);
    } else {
        printf("  gyro calibration failed - readings will carry the bias\r\n");
    }

    PrintHelp();
    memset(&avg, 0, sizeof(avg));
    uint32_t lastReport = HAL_GetTick(), lastCsv = lastReport;

    while (1)
    {
        KeyPoll();
        Accumulate(ServiceImu());

        const uint32_t now = HAL_GetTick();
        if (csvOn && ((now - lastCsv) >= CSV_PERIOD_MS)) {
            lastCsv = now;
            CsvLine(now);
        }
        if ((now - lastReport) >= REPORT_PERIOD_MS) {
            lastReport = now;
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
            if (!csvOn) Report(now);
            else        memset(&avg, 0, sizeof(avg));
        }

        const char k = TakeKey();
        if (k != 0) {
            HandleKey(k);
            memset(&avg, 0, sizeof(avg));
            lastReport = HAL_GetTick();
        }
    }
}

/* ========================================================================= */
/*  Keys                                                                     */
/* ========================================================================= */
static void PrintHelp(void)
{
    printf("\r\nKeys: c calibrate mag (40 s) | q quality check (20 s) | s save to flash\r\n"
           "      e erase flash | r revert to compiled | g gyro cal | v CSV | h help\r\n");
}

static void HandleKey(char k)
{
    switch (k) {
        case 'c': case 'C':
            MagCalibrate();
            break;

        case 'q': case 'Q':
            QualityCheck();
            break;

        case 's': case 'S':
            if (calSource == CAL_NONE) { printf("\r\n>> nothing to save - calibrate first (c)\r\n"); break; }
            if (FlashSave()) {
                calSource = CAL_FLASH;
                printf("\r\n>> saved to flash (page %u) and verified. It loads at every reset.\r\n",
                       (unsigned)CAL_FLASH_PAGE);
            } else {
                printf("\r\n>> flash write FAILED - calibration still in use until reset\r\n");
            }
            break;

        case 'e': case 'E':
            printf("\r\n>> %s\r\n", FlashErase() ? "saved calibration erased"
                                                 : "flash erase FAILED");
            break;

        case 'r': case 'R':
            LoadCompiledCal();
            calSpread = -1.0f;
            printf("\r\n>> using %s\r\n", calName[calSource]);
            PrintCal();
            break;

        case 'g': case 'G':
            printf("\r\nGyro bias: keep the board STILL for 2 s...\r\n");
            WaitMs(500U);
            if (LSM9DS1_CalibrateGyro(&imu, GYRO_CAL_SAMPLES) == LSM9DS1_OK) {
                printf("  bias %+.2f %+.2f %+.2f dps\r\n",
                       imu.gyroBias_dps.x, imu.gyroBias_dps.y, imu.gyroBias_dps.z);
            }
            break;

        case 'v': case 'V':
            csvOn = !csvOn;
            if (csvOn) printf("\r\nCSV,t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,bx_uT,by_uT,bz_uT,B_uT,dip_deg\r\n");
            else       printf("\r\n>> CSV off\r\n");
            break;

        case 'h': case 'H': case '?':
            PrintHelp();
            break;

        default:
            break;
    }
}

/* ========================================================================= */
/*  IMU bring-up and recovery                                                */
/* ========================================================================= */
static bool ImuStart(void)
{
    LSM9DS1_Config cfg;
    uint8_t agId = 0U, mId = 0U;

    LSM9DS1_DefaultConfig(&cfg);
    cfg.gyroRange      = LSM9DS1_GYRO_500DPS;
    cfg.accelRange     = LSM9DS1_ACCEL_4G;
    cfg.magRange       = MAG_RANGE;
    cfg.agOdr          = LSM9DS1_AG_ODR_119HZ;
    cfg.magOdr         = LSM9DS1_M_ODR_80HZ;
    cfg.enableDrdyInt1 = false;

    const LSM9DS1_Status st = LSM9DS1_Init(&imu, &hi2c1, &cfg);
    imu.hi2c = &hi2c1;
    (void)LSM9DS1_CheckWhoAmI(&imu, &agId, &mId);
    printf("LSM9DS1: WHO_AM_I AG 0x%02X (want 0x68), M 0x%02X (want 0x3D) -> %s\r\n",
           agId, mId, (st == LSM9DS1_OK) ? "OK" : "FAILED");
    if ((st != LSM9DS1_OK) && (agId == 0x70U)) {
        printf("  0x70 is an MPU-6500, not an LSM9DS1: it has no magnetometer.\r\n");
    }
    return (st == LSM9DS1_OK);
}

static void ImuRecover(void)
{
    const LSM9DS1_Config cfg = imu.cfg;
    const LSM9DS1_Vec3 h = imu.magHardIron_uT, s = imu.magSoftIronScale, gb = imu.gyroBias_dps;
    const uint32_t errs = imu.i2cErrors;

    printf("\r\n>> IMU not answering - resetting the I2C bus\r\n");
    HAL_I2C_DeInit(&hi2c1);
    I2C1_BusRecovery();
    I2C1_Init();
    if (LSM9DS1_Init(&imu, &hi2c1, &cfg) == LSM9DS1_OK) {
        imu.gyroBias_dps = gb;
        LSM9DS1_SetMagCalibration(&imu, &h, &s);
        printf(">> IMU back\r\n");
    }
    imu.i2cErrors = errs + imu.i2cErrors;
    errRun = 0U;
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

    osc.OscillatorType      = RCC_OSCILLATORTYPE_MSI;     /* 4 MHz -> 80 MHz */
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

    per.PeriphClockSelection  = RCC_PERIPHCLK_LPUART1 | RCC_PERIPHCLK_I2C1;
    per.Lpuart1ClockSelection = RCC_LPUART1CLKSOURCE_PCLK1;
    per.I2c1ClockSelection    = RCC_I2C1CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK) Error_Handler();
}

static void GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
    g.Pin   = LED_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &g);
}

static void LPUART1_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_LPUART1_CLK_ENABLE();
    g.Pin       = GPIO_PIN_2 | GPIO_PIN_3;              /* PA2 TX, PA3 RX */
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

static void I2C1_Pins(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin       = I2C_SDA_PIN | I2C_SCL_PIN;            /* PB7 SDA, PB8 SCL */
    g.Mode      = GPIO_MODE_AF_OD;
    g.Pull      = GPIO_NOPULL;                          /* pull-ups on the breakout */
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(I2C_PORT, &g);
}

static void I2C1_Init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();

    hi2c1.Instance              = I2C1;
    hi2c1.Init.Timing           = 0x00702991;           /* 400 kHz at 80 MHz */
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

    I2C1_Pins();
}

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
static void BusyWait(volatile uint32_t n) { while (n--) { __NOP(); } }

void Error_Handler(void)
{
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
