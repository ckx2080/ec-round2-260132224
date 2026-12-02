/* application/arm_motion.h */
#ifndef ARM_MOTION_H
#define ARM_MOTION_H

#include <stdint.h>
#include "bsp_pwm.h"

typedef struct {
    int16_t  q_start[PWM_J_NUM];   /* 起点 0.1° */
    int16_t  q_end[PWM_J_NUM];     /* 终点 0.1° */
    int16_t  q_cmd[PWM_J_NUM];     /* 当前输出 0.1° */
    uint32_t T_ms;                 /* 总时长 */
    uint32_t ta_ms;                /* 加速段时长 */
    uint32_t t_ms;                 /* 已运行 */
    uint8_t  running;
} ArmMotion;

void    ArmMotion_Plan(ArmMotion *m, const int16_t q_tgt[PWM_J_NUM], uint32_t duration_ms);
uint8_t ArmMotion_Step(ArmMotion *m, uint32_t dt_ms);   /* 返回 1 表示这一拍刚好结束 */
/**
 * @brief 立即中止当前运动，停在当前位置（故障/急停用）
 */
void ArmMotion_Abort(ArmMotion *m);

#endif