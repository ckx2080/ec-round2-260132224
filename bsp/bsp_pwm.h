/* bsp/bsp_pwm.h */
#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>

typedef enum {
    PWM_J_BASE = 0,     /* 底座 q1  PA0  TIM2_CH1 */
    PWM_J_SHOULDER,     /* 肩   q2  PA1  TIM2_CH2 */
    PWM_J_ELBOW,        /* 肘   q3  PA2  TIM2_CH3 */
    PWM_J_GRIPPER,      /* 爪   q4  PA3  TIM2_CH4 */
    PWM_J_NUM
} pwm_joint_t;

void     BSP_Pwm_Init(void);
void     BSP_Pwm_SetAngle10(pwm_joint_t j, int16_t q10);
int16_t  BSP_Pwm_GetAngle10(pwm_joint_t j);
void     BSP_Pwm_SetPulseUs(pwm_joint_t j, uint16_t us);   /* 调试：跳过映射 */
/**
 * @brief 当前命令角度换算成"物理角度"（度）
 * @note  q 是 0~1800 的标称刻度，各关节实测脉宽跨度不同（q2 只有 1040µs），
 *        按 2000µs≈180° 换算后物理角度只有标称的一部分。
 *        与 MPU6050 实测倾角对比时用这个，不要直接用 q/10。
 */
float BSP_Pwm_GetAngleDeg(pwm_joint_t j);

/**
 * @brief 把角度钳到该关节软限位内（不改变输出，只做判断）
 * @return 钳位后的角度；与入参不同说明被限位了
 */
int16_t BSP_Pwm_ClampAngle10(pwm_joint_t j, int16_t q10);

#endif