/* application/arm_motion.h */
#ifndef ARM_MOTION_H
#define ARM_MOTION_H

#include <stdint.h>
#include "bsp_pwm.h"

/* 曲线类型（与协议 0x20 的 profile 字段一致） */
#define ARM_PROFILE_STEP   0U
#define ARM_PROFILE_TRAP   1U   /* 梯形 */
#define ARM_PROFILE_S      2U   /* S 曲线（五次多项式） */

typedef struct {
    int16_t  q_start[PWM_J_NUM];   /* 起点 0.1° */
    int16_t  q_end[PWM_J_NUM];     /* 终点 0.1° */
    int16_t  q_cmd[PWM_J_NUM];     /* 当前输出 0.1° */
    uint32_t T_ms;                 /* 总时长 */
    uint32_t ta_ms;                /* 梯形加速段时长（S 曲线不用） */
    uint32_t t_ms;                 /* 已运行 */
    uint8_t  profile;              /* ARM_PROFILE_* */
    uint8_t  running;
} ArmMotion;

/** 梯形规划（回零等内部调用） */
void    ArmMotion_Plan(ArmMotion *m, const int16_t q_tgt[PWM_J_NUM], uint32_t duration_ms);

/** 指定曲线类型规划：1 梯形 / 2 S 曲线；0 由调用者直接赋值，不走这里 */
void    ArmMotion_PlanEx(ArmMotion *m, const int16_t q_tgt[PWM_J_NUM],
                         uint32_t duration_ms, uint8_t profile);

uint8_t ArmMotion_Step(ArmMotion *m, uint32_t dt_ms);   /* 返回 1 表示这一拍刚好结束 */

/**
 * @brief 立即中止当前运动，停在当前位置（故障/急停用）
 */
void ArmMotion_Abort(ArmMotion *m);

#endif
