/**
 * @file    arm_imu.c
 * @brief   姿态检测应用层实现（T4）
 *
 * 三件事：
 *   1) 初始化 + 零偏校准；
 *   2) 20Hz 采样并跑互补滤波，输出实测倾角；
 *   3) 失败计时：连续失败满 1 秒 -> 置 g_i2c_fail + g_fault，并尝试总线恢复。
 *
 * 故障语义：
 *   - g_i2c_fail 是"当前读不到"，恢复成功自动清；
 *   - g_fault 是"故障态"，但如果是 I2C 引起的，恢复后自动清（T4 要求
 *     "重新接入可恢复"）；急停等其它原因置的 g_fault 不受影响，仍需显式复位。
 */

#include <stdio.h>
#include "arm_imu.h"
#include "arm_state.h"
#include "bsp_time.h"
#include "i2c.h"
#include "mpu6050.h"

#define IMU_PERIOD_MS      50U     /* 20Hz */
#define IMU_FAIL_TIMEOUT   950U    /* 50ms 轮询：950+50 <= 1000ms 内进入安全态 */

/* 安装偏移（度）：让实测倾角与机械臂标称角对齐。实测后改这个数 */
#define IMU_PITCH_OFFSET_DEG   (-17.4f)

static uint8_t  s_ok;              /* 当前读数是否正常 */
static uint32_t s_last_ms;         /* 上次采样时刻 */
static uint32_t s_fail_since;      /* 首次失败时刻，0 = 无失败 */
static uint8_t  s_fault_by_i2c;    /* g_fault 是否由 I2C 引起（用于自动恢复） */
static float    s_offset;          /* 安装偏移，deg */
static uint8_t  s_err;             /* 初始化失败原因 */

/* 扫描 I2C 总线，把有应答的地址打出来（初始化失败时用） */
static void imu_scan_bus(void)
{
    printf("[i2c] scan:");

    for (uint8_t a = 0x08U; a <= 0x77U; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 1U, 5U) == HAL_OK) {
            printf(" 0x%02X", (unsigned)a);
        }
    }
    printf("\r\n");
}

uint8_t ArmImu_Init(void)
{
    s_ok           = 0U;
    s_last_ms      = 0U;
    s_fail_since   = 0U;
    s_fault_by_i2c = 0U;
    s_offset       = IMU_PITCH_OFFSET_DEG;

    /* 上电瞬间传感器可能还没准备好，重试几次再判失败 */
    for (uint8_t attempt = 0U; attempt < 5U; attempt++) {
        s_err = MPU6050_Init();
        if (s_err == MPU6050_OK) {
            break;
        }
        HAL_Delay(100U);
    }

    if (s_err != MPU6050_OK) {
        imu_scan_bus();              /* 打印总线上到底有谁 */
        return 0U;
    }

    HAL_Delay(300U);          /* 等机械臂停稳，再采零偏 */
    MPU6050_Calibrate(200U);  /* 只校陀螺，约 0.4s */
    MPU6050_ResetPitch();

    s_ok = 1U;
    return 1U;
}

uint8_t ArmImu_GetError(void)
{
    return s_err;
}

void ArmImu_Poll(void)
{
    uint32_t now = BSP_Time_Ms();
    MPU6050_Data d;

    if ((now - s_last_ms) < IMU_PERIOD_MS) {
        return;
    }
    s_last_ms = now;

    if (MPU6050_Read(&d) != 0U) {
        /* 刚从失败中恢复：以加速度角重新取基准，避免延续断线前的旧值 */
        if (s_ok == 0U) {
            MPU6050_ResetPitch();
        }

        /* 读到了：清失败计时、清 I2C 失效位 */
        s_ok         = 1U;
        s_fail_since = 0U;
        g_i2c_fail   = 0;

        /* 如果故障是 I2C 引起的，恢复后自动清（T4：重新接入可恢复） */
        if (s_fault_by_i2c != 0U) {
            g_fault        = 0;
            s_fault_by_i2c = 0U;
        }

        MPU6050_UpdatePitch(&d, (float)IMU_PERIOD_MS / 1000.0f);
        return;
    }

    /* 读失败 */
    s_ok = 0U;

    if (s_fail_since == 0U) {
        s_fail_since = now;              /* 记第一次失败的时刻 */
    }

    if ((now - s_fail_since) >= IMU_FAIL_TIMEOUT) {
        g_i2c_fail     = 1;
        g_fault        = 1;
        s_fault_by_i2c = 1U;

        MPU6050_BusRecovery();           /* 尝试解 BUSY，重插后能自愈 */
        s_fail_since = now;              /* 每秒重试一次恢复 */
    }
}

float ArmImu_GetPitch(void)
{
    return MPU6050_GetPitch() - s_offset;
}

void ArmImu_SetOffset(float deg)
{
    s_offset = deg;
}

void ArmImu_ResetPitch(void)
{
    MPU6050_ResetPitch();
}
