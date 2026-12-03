/**
 * @file    lsm9ds1.c
 * @brief   Register-level HAL driver for the ST LSM9DS1 9-DOF IMU (I2C).
 */
#include "lsm9ds1.h"
#include <string.h>

#define LSM9DS1_I2C_TIMEOUT_MS   10U
#define LSM9DS1_RESET_WAIT_MS    20U

/* Magnetometer -> accel/gyro frame axis map.
 * Each body axis = sign * selected magnetometer axis.
 * Verify on the bench (Test 5 in the document) and edit if needed. */
#ifndef LSM9DS1_MAG_MAP_X
#define LSM9DS1_MAG_MAP_X(m)   ( (m)->x)
#define LSM9DS1_MAG_MAP_Y(m)   ( (m)->y)
#define LSM9DS1_MAG_MAP_Z(m)   ( (m)->z)
#endif

/* ------------------------------------------------------------------------- */
/* Low-level I2C helpers                                                     */
/* ------------------------------------------------------------------------- */
static LSM9DS1_Status writeReg(LSM9DS1_Handle *dev, uint8_t addr7, uint8_t reg, uint8_t val)
{
    if (HAL_I2C_Mem_Write(dev->hi2c, (uint16_t)(addr7 << 1), reg, I2C_MEMADD_SIZE_8BIT,
                          &val, 1U, LSM9DS1_I2C_TIMEOUT_MS) != HAL_OK) {
        dev->i2cErrors++;
        return LSM9DS1_ERR_I2C;
    }
    return LSM9DS1_OK;
}

static LSM9DS1_Status readRegs(LSM9DS1_Handle *dev, uint8_t addr7, uint8_t reg,
                               uint8_t *buf, uint16_t len)
{
    if (HAL_I2C_Mem_Read(dev->hi2c, (uint16_t)(addr7 << 1), reg, I2C_MEMADD_SIZE_8BIT,
                         buf, len, LSM9DS1_I2C_TIMEOUT_MS) != HAL_OK) {
        dev->i2cErrors++;
        return LSM9DS1_ERR_I2C;
    }
    return LSM9DS1_OK;
}

/* Write then read back to confirm the register really holds the value */
static LSM9DS1_Status writeVerify(LSM9DS1_Handle *dev, uint8_t addr7, uint8_t reg, uint8_t val)
{
    uint8_t rb = 0U;
    if (writeReg(dev, addr7, reg, val) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    if (readRegs(dev, addr7, reg, &rb, 1U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    return (rb == val) ? LSM9DS1_OK : LSM9DS1_ERR_I2C;
}

static inline int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* ------------------------------------------------------------------------- */
/* Sensitivity lookup (datasheet Table 3)                                    */
/* ------------------------------------------------------------------------- */
static float accelSens(LSM9DS1_AccelRange r)
{
    switch (r) {
        case LSM9DS1_ACCEL_2G:  return 0.000061f;  /* 0.061 mg/LSB */
        case LSM9DS1_ACCEL_4G:  return 0.000122f;
        case LSM9DS1_ACCEL_8G:  return 0.000244f;
        case LSM9DS1_ACCEL_16G: return 0.000732f;
        default:                return 0.000061f;
    }
}

static float gyroSens(LSM9DS1_GyroRange r)
{
    switch (r) {
        case LSM9DS1_GYRO_245DPS:  return 0.00875f; /* 8.75 mdps/LSB */
        case LSM9DS1_GYRO_500DPS:  return 0.01750f;
        case LSM9DS1_GYRO_2000DPS: return 0.07000f;
        default:                   return 0.00875f;
    }
}

static float magSens(LSM9DS1_MagRange r)
{
    switch (r) {
        case LSM9DS1_MAG_4GAUSS:  return 0.00014f; /* 0.14 mgauss/LSB */
        case LSM9DS1_MAG_8GAUSS:  return 0.00029f;
        case LSM9DS1_MAG_12GAUSS: return 0.00043f;
        case LSM9DS1_MAG_16GAUSS: return 0.00058f;
        default:                  return 0.00014f;
    }
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                */
/* ------------------------------------------------------------------------- */
void LSM9DS1_DefaultConfig(LSM9DS1_Config *cfg)
{
    cfg->accelRange     = LSM9DS1_ACCEL_2G;
    cfg->gyroRange      = LSM9DS1_GYRO_245DPS;
    cfg->magRange       = LSM9DS1_MAG_4GAUSS;
    cfg->agOdr          = LSM9DS1_AG_ODR_119HZ;
    cfg->magOdr         = LSM9DS1_M_ODR_80HZ;
    cfg->enableDrdyInt1 = true;
}

LSM9DS1_Status LSM9DS1_CheckWhoAmI(LSM9DS1_Handle *dev, uint8_t *agId, uint8_t *mId)
{
    uint8_t ag = 0U, m = 0U;
    if (readRegs(dev, LSM9DS1_AG_ADDR, LSM9DS1_WHO_AM_I, &ag, 1U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    if (readRegs(dev, LSM9DS1_M_ADDR, LSM9DS1_WHO_AM_I_M, &m, 1U) != LSM9DS1_OK)  return LSM9DS1_ERR_I2C;
    if (agId) *agId = ag;
    if (mId)  *mId  = m;
    if (ag != LSM9DS1_AG_WHOAMI_VAL) return LSM9DS1_ERR_WHOAMI_AG;
    if (m  != LSM9DS1_M_WHOAMI_VAL)  return LSM9DS1_ERR_WHOAMI_M;
    return LSM9DS1_OK;
}

LSM9DS1_Status LSM9DS1_Init(LSM9DS1_Handle *dev, I2C_HandleTypeDef *hi2c,
                            const LSM9DS1_Config *cfg)
{
    LSM9DS1_Status st;

    if ((dev == NULL) || (hi2c == NULL) || (cfg == NULL)) return LSM9DS1_ERR_PARAM;

    const LSM9DS1_Config cfgLocal = *cfg;   /* safe even if cfg == &dev->cfg */
    memset(dev, 0, sizeof(*dev));
    dev->hi2c = hi2c;
    dev->cfg  = cfgLocal;
    cfg = &dev->cfg;
    dev->magSoftIronScale.x = dev->magSoftIronScale.y = dev->magSoftIronScale.z = 1.0f;

    /* 1. Both sub-devices must answer on the bus */
    if (HAL_I2C_IsDeviceReady(hi2c, LSM9DS1_AG_ADDR << 1, 3U, LSM9DS1_I2C_TIMEOUT_MS) != HAL_OK) {
        dev->i2cErrors++;
        return LSM9DS1_ERR_I2C;
    }
    if (HAL_I2C_IsDeviceReady(hi2c, LSM9DS1_M_ADDR << 1, 3U, LSM9DS1_I2C_TIMEOUT_MS) != HAL_OK) {
        dev->i2cErrors++;
        return LSM9DS1_ERR_I2C;
    }

    /* 2. Identity check */
    st = LSM9DS1_CheckWhoAmI(dev, NULL, NULL);
    if (st != LSM9DS1_OK) return st;

    /* 3. Software reset both sub-devices, then let them reboot */
    if (writeReg(dev, LSM9DS1_AG_ADDR, LSM9DS1_CTRL_REG8, LSM9DS1_CTRL8_SW_RESET) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    if (writeReg(dev, LSM9DS1_M_ADDR, LSM9DS1_CTRL_REG2_M, LSM9DS1_CTRL2M_SOFT_RST) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    HAL_Delay(LSM9DS1_RESET_WAIT_MS);

    /* 4. Accel/gyro: block data update + register auto-increment */
    if (writeVerify(dev, LSM9DS1_AG_ADDR, LSM9DS1_CTRL_REG8,
                    LSM9DS1_CTRL8_BDU | LSM9DS1_CTRL8_IF_ADD_INC) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;

    /* Gyro: ODR + full scale, BW_G = 00 (default LPF2 cut-off) */
    if (writeVerify(dev, LSM9DS1_AG_ADDR, LSM9DS1_CTRL_REG1_G,
                    (uint8_t)cfg->agOdr | (uint8_t)cfg->gyroRange) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    /* No HPF, no output LPF2 chain changes */
    if (writeVerify(dev, LSM9DS1_AG_ADDR, LSM9DS1_CTRL_REG2_G, 0x00U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    if (writeVerify(dev, LSM9DS1_AG_ADDR, LSM9DS1_CTRL_REG3_G, 0x00U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    /* Enable gyro X/Y/Z outputs */
    if (writeVerify(dev, LSM9DS1_AG_ADDR, LSM9DS1_CTRL_REG4, 0x38U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;

    /* Accel: enable X/Y/Z, ODR + full scale; BW set by ODR */
    if (writeVerify(dev, LSM9DS1_AG_ADDR, LSM9DS1_CTRL_REG5_XL, 0x38U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    if (writeVerify(dev, LSM9DS1_AG_ADDR, LSM9DS1_CTRL_REG6_XL,
                    (uint8_t)cfg->agOdr | (uint8_t)cfg->accelRange) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    if (writeVerify(dev, LSM9DS1_AG_ADDR, LSM9DS1_CTRL_REG7_XL, 0x00U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;

    /* INT1_A/G: gyro data-ready (push-pull, active high = CTRL_REG8 defaults) */
    if (writeVerify(dev, LSM9DS1_AG_ADDR, LSM9DS1_INT1_CTRL,
                    cfg->enableDrdyInt1 ? LSM9DS1_INT1_DRDY_G : 0x00U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;

    /* 5. Magnetometer
     * CTRL_REG1_M: TEMP_COMP=1, OM=11 (ultra-high perf X/Y), DO = ODR      */
    if (writeVerify(dev, LSM9DS1_M_ADDR, LSM9DS1_CTRL_REG1_M,
                    (uint8_t)(0x80U | 0x60U | (uint8_t)cfg->magOdr)) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    if (writeVerify(dev, LSM9DS1_M_ADDR, LSM9DS1_CTRL_REG2_M, (uint8_t)cfg->magRange) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    /* CTRL_REG3_M: I2C enabled, continuous-conversion mode (MD = 00) */
    if (writeVerify(dev, LSM9DS1_M_ADDR, LSM9DS1_CTRL_REG3_M, 0x00U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    /* CTRL_REG4_M: OMZ = 11 (ultra-high perf Z), little endian */
    if (writeVerify(dev, LSM9DS1_M_ADDR, LSM9DS1_CTRL_REG4_M, 0x0CU) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    /* CTRL_REG5_M: block data update */
    if (writeVerify(dev, LSM9DS1_M_ADDR, LSM9DS1_CTRL_REG5_M, 0x40U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;

    /* 6. Sensitivities */
    dev->accelSens_g   = accelSens(cfg->accelRange);
    dev->gyroSens_dps  = gyroSens(cfg->gyroRange);
    dev->magSens_gauss = magSens(cfg->magRange);

    /* 7. Discard the first samples after a mode change (datasheet: settling) */
    HAL_Delay(50U);
    {
        uint8_t dummy[12];
        (void)readRegs(dev, LSM9DS1_AG_ADDR, LSM9DS1_OUT_X_L_G, dummy, 12U);
        (void)readRegs(dev, LSM9DS1_M_ADDR, LSM9DS1_OUT_X_L_M | LSM9DS1_M_AUTOINC, dummy, 6U);
    }

    dev->initialised = true;
    return LSM9DS1_OK;
}

bool LSM9DS1_AccelGyroReady(LSM9DS1_Handle *dev)
{
    uint8_t s = 0U;
    if (readRegs(dev, LSM9DS1_AG_ADDR, LSM9DS1_STATUS_REG, &s, 1U) != LSM9DS1_OK) return false;
    return ((s & (LSM9DS1_STATUS_XLDA | LSM9DS1_STATUS_GDA)) == (LSM9DS1_STATUS_XLDA | LSM9DS1_STATUS_GDA));
}

bool LSM9DS1_MagReady(LSM9DS1_Handle *dev)
{
    uint8_t s = 0U;
    if (readRegs(dev, LSM9DS1_M_ADDR, LSM9DS1_STATUS_REG_M, &s, 1U) != LSM9DS1_OK) return false;
    return (s & LSM9DS1_STATUSM_ZYXDA) != 0U;
}

LSM9DS1_Status LSM9DS1_ReadRawGyro(LSM9DS1_Handle *dev, LSM9DS1_Raw3 *raw)
{
    uint8_t b[6];
    if (readRegs(dev, LSM9DS1_AG_ADDR, LSM9DS1_OUT_X_L_G, b, 6U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    raw->x = le16(&b[0]); raw->y = le16(&b[2]); raw->z = le16(&b[4]);
    return LSM9DS1_OK;
}

LSM9DS1_Status LSM9DS1_ReadRawAccel(LSM9DS1_Handle *dev, LSM9DS1_Raw3 *raw)
{
    uint8_t b[6];
    if (readRegs(dev, LSM9DS1_AG_ADDR, LSM9DS1_OUT_X_L_XL, b, 6U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    raw->x = le16(&b[0]); raw->y = le16(&b[2]); raw->z = le16(&b[4]);
    return LSM9DS1_OK;
}

LSM9DS1_Status LSM9DS1_ReadRawMag(LSM9DS1_Handle *dev, LSM9DS1_Raw3 *raw)
{
    uint8_t b[6];
    if (readRegs(dev, LSM9DS1_M_ADDR, LSM9DS1_OUT_X_L_M | LSM9DS1_M_AUTOINC, b, 6U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    raw->x = le16(&b[0]); raw->y = le16(&b[2]); raw->z = le16(&b[4]);
    return LSM9DS1_OK;
}

LSM9DS1_Status LSM9DS1_ReadAccelGyro(LSM9DS1_Handle *dev)
{
    uint8_t t[2];
    LSM9DS1_Raw3 g, a;

    if (!dev->initialised) return LSM9DS1_ERR_NOT_READY;

    /* Temperature: 16 LSB/degC, 0 LSB = 25 degC */
    if (readRegs(dev, LSM9DS1_AG_ADDR, LSM9DS1_OUT_TEMP_L, t, 2U) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
    if (LSM9DS1_ReadRawGyro(dev, &g) != LSM9DS1_OK)  return LSM9DS1_ERR_I2C;
    if (LSM9DS1_ReadRawAccel(dev, &a) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;

    dev->temp_C = 25.0f + (float)le16(t) / 16.0f;

    dev->gyro_dps.x = (float)g.x * dev->gyroSens_dps - dev->gyroBias_dps.x;
    dev->gyro_dps.y = (float)g.y * dev->gyroSens_dps - dev->gyroBias_dps.y;
    dev->gyro_dps.z = (float)g.z * dev->gyroSens_dps - dev->gyroBias_dps.z;

    dev->accel_g.x = (float)a.x * dev->accelSens_g - dev->accelBias_g.x;
    dev->accel_g.y = (float)a.y * dev->accelSens_g - dev->accelBias_g.y;
    dev->accel_g.z = (float)a.z * dev->accelSens_g - dev->accelBias_g.z;

    dev->agSamples++;
    return LSM9DS1_OK;
}

LSM9DS1_Status LSM9DS1_ReadMag(LSM9DS1_Handle *dev)
{
    LSM9DS1_Raw3 m;
    const float gauss_to_uT = 100.0f;   /* 1 gauss = 100 uT */

    if (!dev->initialised) return LSM9DS1_ERR_NOT_READY;
    if (LSM9DS1_ReadRawMag(dev, &m) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;

    dev->mag_uT.x = ((float)m.x * dev->magSens_gauss * gauss_to_uT - dev->magHardIron_uT.x) * dev->magSoftIronScale.x;
    dev->mag_uT.y = ((float)m.y * dev->magSens_gauss * gauss_to_uT - dev->magHardIron_uT.y) * dev->magSoftIronScale.y;
    dev->mag_uT.z = ((float)m.z * dev->magSens_gauss * gauss_to_uT - dev->magHardIron_uT.z) * dev->magSoftIronScale.z;

    dev->magSamples++;
    return LSM9DS1_OK;
}

LSM9DS1_Status LSM9DS1_CalibrateGyro(LSM9DS1_Handle *dev, uint16_t samples)
{
    int32_t sx = 0, sy = 0, sz = 0;
    uint16_t n = 0U;
    uint32_t t0 = HAL_GetTick();
    LSM9DS1_Raw3 g;

    if (!dev->initialised || samples == 0U) return LSM9DS1_ERR_PARAM;

    while (n < samples) {
        if ((HAL_GetTick() - t0) > ((uint32_t)samples * 50U + 500U)) return LSM9DS1_ERR_NOT_READY;
        if (!LSM9DS1_AccelGyroReady(dev)) continue;
        if (LSM9DS1_ReadRawGyro(dev, &g) != LSM9DS1_OK) return LSM9DS1_ERR_I2C;
        sx += g.x; sy += g.y; sz += g.z;
        n++;
    }

    dev->gyroBias_dps.x = ((float)sx / (float)n) * dev->gyroSens_dps;
    dev->gyroBias_dps.y = ((float)sy / (float)n) * dev->gyroSens_dps;
    dev->gyroBias_dps.z = ((float)sz / (float)n) * dev->gyroSens_dps;
    return LSM9DS1_OK;
}

void LSM9DS1_SetMagCalibration(LSM9DS1_Handle *dev,
                               const LSM9DS1_Vec3 *hardIron_uT,
                               const LSM9DS1_Vec3 *softIronScale)
{
    if (hardIron_uT)   dev->magHardIron_uT   = *hardIron_uT;
    if (softIronScale) dev->magSoftIronScale = *softIronScale;
}

void LSM9DS1_MagToAGFrame(const LSM9DS1_Vec3 *magSensor, LSM9DS1_Vec3 *magAG)
{
    LSM9DS1_Vec3 t;
    t.x = LSM9DS1_MAG_MAP_X(magSensor);
    t.y = LSM9DS1_MAG_MAP_Y(magSensor);
    t.z = LSM9DS1_MAG_MAP_Z(magSensor);
    *magAG = t;
}
