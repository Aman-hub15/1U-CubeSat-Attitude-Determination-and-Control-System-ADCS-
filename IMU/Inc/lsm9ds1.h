/**
 * @file    lsm9ds1.h
 * @brief   Register-level HAL driver for the ST LSM9DS1 9-DOF IMU (I2C).
 *          Target: NUCLEO-L452RE-P + Adafruit LSM9DS1 breakout.
 *
 *          Accel/gyro sub-device : 0x6B (SDOAG high on Adafruit board)
 *          Magnetometer          : 0x1E (SDOM  high on Adafruit board)
 */
#ifndef LSM9DS1_H
#define LSM9DS1_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32l4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ------------------------------------------------------------------------- */
/* I2C addresses (7-bit)                                                     */
/* ------------------------------------------------------------------------- */
#define LSM9DS1_AG_ADDR             0x6BU
#define LSM9DS1_M_ADDR              0x1EU

#define LSM9DS1_AG_WHOAMI_VAL       0x68U
#define LSM9DS1_M_WHOAMI_VAL        0x3DU

/* ------------------------------------------------------------------------- */
/* Accel/gyro registers                                                      */
/* ------------------------------------------------------------------------- */
#define LSM9DS1_INT1_CTRL           0x0CU
#define LSM9DS1_WHO_AM_I            0x0FU
#define LSM9DS1_CTRL_REG1_G         0x10U
#define LSM9DS1_CTRL_REG2_G         0x11U
#define LSM9DS1_CTRL_REG3_G         0x12U
#define LSM9DS1_OUT_TEMP_L          0x15U
#define LSM9DS1_STATUS_REG          0x17U
#define LSM9DS1_OUT_X_L_G           0x18U
#define LSM9DS1_CTRL_REG4           0x1EU
#define LSM9DS1_CTRL_REG5_XL        0x1FU
#define LSM9DS1_CTRL_REG6_XL        0x20U
#define LSM9DS1_CTRL_REG7_XL        0x21U
#define LSM9DS1_CTRL_REG8           0x22U
#define LSM9DS1_CTRL_REG9           0x23U
#define LSM9DS1_OUT_X_L_XL          0x28U

/* ------------------------------------------------------------------------- */
/* Magnetometer registers                                                    */
/* ------------------------------------------------------------------------- */
#define LSM9DS1_WHO_AM_I_M          0x0FU
#define LSM9DS1_CTRL_REG1_M         0x20U
#define LSM9DS1_CTRL_REG2_M         0x21U
#define LSM9DS1_CTRL_REG3_M         0x22U
#define LSM9DS1_CTRL_REG4_M         0x23U
#define LSM9DS1_CTRL_REG5_M         0x24U
#define LSM9DS1_STATUS_REG_M        0x27U
#define LSM9DS1_OUT_X_L_M           0x28U

/* Magnetometer needs MSB of sub-address set for multi-byte auto-increment */
#define LSM9DS1_M_AUTOINC           0x80U

/* ------------------------------------------------------------------------- */
/* Bit fields                                                                */
/* ------------------------------------------------------------------------- */
#define LSM9DS1_CTRL8_BOOT          0x80U
#define LSM9DS1_CTRL8_BDU           0x40U
#define LSM9DS1_CTRL8_IF_ADD_INC    0x04U
#define LSM9DS1_CTRL8_SW_RESET      0x01U

#define LSM9DS1_CTRL2M_REBOOT       0x08U
#define LSM9DS1_CTRL2M_SOFT_RST     0x04U

#define LSM9DS1_STATUS_XLDA         0x01U
#define LSM9DS1_STATUS_GDA          0x02U
#define LSM9DS1_STATUS_TDA          0x04U
#define LSM9DS1_STATUSM_ZYXDA       0x08U

#define LSM9DS1_INT1_DRDY_XL        0x01U
#define LSM9DS1_INT1_DRDY_G         0x02U

/* ------------------------------------------------------------------------- */
/* Configuration enums (values are already shifted into register position)   */
/* ------------------------------------------------------------------------- */
typedef enum {
    LSM9DS1_ACCEL_2G  = 0x00U,   /* FS_XL = 00 */
    LSM9DS1_ACCEL_16G = 0x08U,   /* FS_XL = 01 */
    LSM9DS1_ACCEL_4G  = 0x10U,   /* FS_XL = 10 */
    LSM9DS1_ACCEL_8G  = 0x18U    /* FS_XL = 11 */
} LSM9DS1_AccelRange;

typedef enum {
    LSM9DS1_GYRO_245DPS  = 0x00U, /* FS_G = 00 */
    LSM9DS1_GYRO_500DPS  = 0x08U, /* FS_G = 01 */
    LSM9DS1_GYRO_2000DPS = 0x18U  /* FS_G = 11 */
} LSM9DS1_GyroRange;

typedef enum {
    LSM9DS1_MAG_4GAUSS  = 0x00U,  /* FS = 00 */
    LSM9DS1_MAG_8GAUSS  = 0x20U,  /* FS = 01 */
    LSM9DS1_MAG_12GAUSS = 0x40U,  /* FS = 10 */
    LSM9DS1_MAG_16GAUSS = 0x60U   /* FS = 11 */
} LSM9DS1_MagRange;

typedef enum {                     /* ODR_G / ODR_XL[7:5] */
    LSM9DS1_AG_ODR_14_9HZ = 0x20U,
    LSM9DS1_AG_ODR_59_5HZ = 0x40U,
    LSM9DS1_AG_ODR_119HZ  = 0x60U,
    LSM9DS1_AG_ODR_238HZ  = 0x80U,
    LSM9DS1_AG_ODR_476HZ  = 0xA0U,
    LSM9DS1_AG_ODR_952HZ  = 0xC0U
} LSM9DS1_AGOdr;

typedef enum {                     /* DO[4:2] in CTRL_REG1_M */
    LSM9DS1_M_ODR_10HZ = 0x10U,
    LSM9DS1_M_ODR_20HZ = 0x14U,
    LSM9DS1_M_ODR_40HZ = 0x18U,
    LSM9DS1_M_ODR_80HZ = 0x1CU
} LSM9DS1_MagOdr;

typedef enum {
    LSM9DS1_OK = 0,
    LSM9DS1_ERR_I2C,
    LSM9DS1_ERR_WHOAMI_AG,
    LSM9DS1_ERR_WHOAMI_M,
    LSM9DS1_ERR_NOT_READY,
    LSM9DS1_ERR_PARAM
} LSM9DS1_Status;

typedef struct {
    LSM9DS1_AccelRange accelRange;
    LSM9DS1_GyroRange  gyroRange;
    LSM9DS1_MagRange   magRange;
    LSM9DS1_AGOdr      agOdr;
    LSM9DS1_MagOdr     magOdr;
    bool               enableDrdyInt1;   /* route gyro DRDY to INT1_A/G pin */
} LSM9DS1_Config;

/* Raw two's-complement samples */
typedef struct { int16_t x, y, z; } LSM9DS1_Raw3;

/* Scaled sample in physical units, sensor frame */
typedef struct { float x, y, z; } LSM9DS1_Vec3;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    LSM9DS1_Config     cfg;

    /* Sensitivities (derived from ranges in LSM9DS1_Init) */
    float accelSens_g;     /* g / LSB    */
    float gyroSens_dps;    /* dps / LSB  */
    float magSens_gauss;   /* gauss / LSB*/

    /* Calibration terms (sensor frame, physical units) */
    LSM9DS1_Vec3 gyroBias_dps;
    LSM9DS1_Vec3 accelBias_g;
    LSM9DS1_Vec3 magHardIron_uT;
    LSM9DS1_Vec3 magSoftIronScale;   /* diagonal soft-iron scale, 1.0 = none */

    /* Latest scaled data */
    LSM9DS1_Vec3 accel_g;
    LSM9DS1_Vec3 gyro_dps;
    LSM9DS1_Vec3 mag_uT;
    float        temp_C;

    /* Diagnostics */
    uint32_t i2cErrors;
    uint32_t agSamples;
    uint32_t magSamples;
    bool     initialised;
} LSM9DS1_Handle;

/* ------------------------------------------------------------------------- */
/* API                                                                       */
/* ------------------------------------------------------------------------- */
void           LSM9DS1_DefaultConfig(LSM9DS1_Config *cfg);
LSM9DS1_Status LSM9DS1_Init(LSM9DS1_Handle *dev, I2C_HandleTypeDef *hi2c,
                            const LSM9DS1_Config *cfg);
LSM9DS1_Status LSM9DS1_CheckWhoAmI(LSM9DS1_Handle *dev, uint8_t *agId, uint8_t *mId);

LSM9DS1_Status LSM9DS1_ReadAccelGyro(LSM9DS1_Handle *dev);   /* accel + gyro + temp */
LSM9DS1_Status LSM9DS1_ReadMag(LSM9DS1_Handle *dev);
LSM9DS1_Status LSM9DS1_ReadRawAccel(LSM9DS1_Handle *dev, LSM9DS1_Raw3 *raw);
LSM9DS1_Status LSM9DS1_ReadRawGyro(LSM9DS1_Handle *dev, LSM9DS1_Raw3 *raw);
LSM9DS1_Status LSM9DS1_ReadRawMag(LSM9DS1_Handle *dev, LSM9DS1_Raw3 *raw);

bool           LSM9DS1_AccelGyroReady(LSM9DS1_Handle *dev);
bool           LSM9DS1_MagReady(LSM9DS1_Handle *dev);

LSM9DS1_Status LSM9DS1_CalibrateGyro(LSM9DS1_Handle *dev, uint16_t samples);
void           LSM9DS1_SetMagCalibration(LSM9DS1_Handle *dev,
                                         const LSM9DS1_Vec3 *hardIron_uT,
                                         const LSM9DS1_Vec3 *softIronScale);

/* Rotate magnetometer reading into the accel/gyro axis frame */
void           LSM9DS1_MagToAGFrame(const LSM9DS1_Vec3 *magSensor, LSM9DS1_Vec3 *magAG);

#ifdef __cplusplus
}
#endif

#endif /* LSM9DS1_H */
