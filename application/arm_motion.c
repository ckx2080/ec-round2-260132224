/* application/arm_motion.c */
#include <math.h>
#include "arm_motion.h"
#include "arm_state.h"

/* 每轴限制：v 单位 0.1°/s，a 单位 0.1°/s²（按结构实测再改） */
typedef struct {
    int16_t  q_min, q_max;
    uint16_t v_max;
    uint16_t a_max;
} axis_lim_t;

static const axis_lim_t s_lim[PWM_J_NUM] = {
    {    0, 1800,  900, 1800 },   /* 底座 90°/s, 180°/s² */
    {    0, 1800,  900, 1800 },   /* 肩 */
    {    0, 1800,  900, 1800 },   /* 肘 */
    {    0, 1800, 1800, 3600 },   /* 爪：行程短，可快 */
};

/* S 曲线 s(u)=6u^5-15u^4+10u^3 的特征常数：
 *   峰值速度 max s' = 1.875（u=0.5）
 *   峰值加速度 max|s''| = 5.7735（u=(3±√3)/6）                        */
#define S_PEAK_V   1.875f
#define S_PEAK_A   5.7735f

/* 梯形：单轴最短时间与该轴对应的加速段 */
static void axis_min_time(int32_t d10, uint16_t v10, uint16_t a10,
                          float *T_out, float *ta_out)
{
    float d  = (float)((d10 < 0) ? -d10 : d10) / 10.0f;   /* 0.1° → ° */
    float v  = (float)v10 / 10.0f;                        /* °/s */
    float a  = (float)a10 / 10.0f;                        /* °/s² */
    float ta = v / a;
    float da = 0.5f * a * ta * ta;                        /* 加速段走的距离 */

    if (2.0f * da >= d) {          /* 三角形：还没到最高速就要减速 */
        ta = sqrtf(d / a);
        *ta_out = ta;
        *T_out  = 2.0f * ta;
    } else {                       /* 梯形：有匀速段 */
        float tc = (d - 2.0f * da) / v;
        *ta_out = ta;
        *T_out  = 2.0f * ta + tc;
    }
}

/* S 曲线：由峰值速度与峰值加速度反推最短时间 */
static float axis_min_time_s(int32_t d10, uint16_t v10, uint16_t a10)
{
    float d = (float)((d10 < 0) ? -d10 : d10) / 10.0f;
    float v = (float)v10 / 10.0f;
    float a = (float)a10 / 10.0f;
    float T_v = (d > 0.0f) ? (S_PEAK_V * d / v) : 0.0f;   /* 速度约束 */
    float T_a = (d > 0.0f) ? sqrtf(S_PEAK_A * d / a) : 0.0f; /* 加速度约束 */

    return (T_v > T_a) ? T_v : T_a;
}

void ArmMotion_PlanEx(ArmMotion *m, const int16_t q_tgt[PWM_J_NUM],
                      uint32_t duration_ms, uint8_t profile)
{
    float T_max     = 0.0f;
    float ta_at_max = 1.0f;

    for (uint8_t i = 0; i < PWM_J_NUM; i++) {
        int32_t d;

        m->q_start[i] = BSP_Pwm_GetAngle10((pwm_joint_t)i);
        /* 目标也先按软限位钳位：调用者漏钳时，规划端点不会越界 */
        m->q_end[i]   = BSP_Pwm_ClampAngle10((pwm_joint_t)i, q_tgt[i]);
        m->q_cmd[i]   = m->q_start[i];

        d = (int32_t)m->q_end[i] - (int32_t)m->q_start[i];

        if (profile == ARM_PROFILE_S) {
            float T_i = axis_min_time_s(d, s_lim[i].v_max, s_lim[i].a_max);
            if (T_i > T_max) {         /* 记录最慢的轴 */
                T_max = T_i;
            }
        } else {
            float T_i, ta_i;
            axis_min_time(d, s_lim[i].v_max, s_lim[i].a_max, &T_i, &ta_i);
            if (T_i > T_max) {
                T_max     = T_i;
                ta_at_max = ta_i;
            }
        }
    }

    /* 不低于机械能做到的最短时间 */
    float T_req = (float)duration_ms;
    if (T_req < T_max) T_req = T_max;
    if (T_req < 20.0f) T_req = 20.0f;      /* 至少要几个插补拍 */

    float k = T_req / ((T_max > 0.0f) ? T_max : 1.0f);   /* 拉伸系数 */

    m->profile = profile;
    m->T_ms    = (uint32_t)(T_req + 0.5f);
    m->ta_ms   = (uint32_t)(ta_at_max * k + 0.5f);
    if (m->ta_ms < 1U) m->ta_ms = 1U;
    if (m->ta_ms > m->T_ms / 2U) m->ta_ms = m->T_ms / 2U;
    m->t_ms    = 0U;
    m->running = 1U;
    g_moving   = 1;
}

void ArmMotion_Plan(ArmMotion *m, const int16_t q_tgt[PWM_J_NUM], uint32_t duration_ms)
{
    ArmMotion_PlanEx(m, q_tgt, duration_ms, ARM_PROFILE_TRAP);
}

static float s_of_trap(uint32_t t, uint32_t T, uint32_t ta)
{
    float vn = 1.0f / (float)(T - ta);        /* 归一化峰值速度 */
    float an = vn / (float)ta;                /* 归一化加速度 */
    float st = 0.5f * an * (float)ta * (float)ta;

    if (t <= ta) {
        return 0.5f * an * (float)t * (float)t;
    }
    if (t <= (T - ta)) {
        return st + vn * (float)(t - ta);
    }
    float r = (float)(T - t);
    return 1.0f - 0.5f * an * r * r;
}

/* S 曲线：s(u) = 6u^5 − 15u^4 + 10u^3，两端速度、加速度均为 0 */
static float s_of_s(uint32_t t, uint32_t T)
{
    float u;

    if (T == 0U) {
        return 1.0f;
    }
    u = (float)t / (float)T;
    if (u >= 1.0f) {
        return 1.0f;
    }
    /* Horner：u^3(10 − 15u + 6u²) */
    return u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
}

uint8_t ArmMotion_Step(ArmMotion *m, uint32_t dt_ms)
{
    if (m->running == 0U) return 0U;

    m->t_ms += dt_ms;

    uint8_t done = 0U;
    float s;

    if (m->t_ms >= m->T_ms) {
        s = 1.0f;
        done = 1U;
        m->running = 0U;
        g_moving = 0;
    } else if (m->profile == ARM_PROFILE_S) {
        s = s_of_s(m->t_ms, m->T_ms);
    } else {
        s = s_of_trap(m->t_ms, m->T_ms, m->ta_ms);
    }

    for (uint8_t i = 0; i < PWM_J_NUM; i++) {
        int32_t d = (int32_t)m->q_end[i] - (int32_t)m->q_start[i];
        int32_t q = (int32_t)m->q_start[i] + (int32_t)((float)d * s + 0.5f * ((d >= 0) ? 1.0f : -1.0f));
        m->q_cmd[i] = (int16_t)q;
        BSP_Pwm_SetAngle10((pwm_joint_t)i, m->q_cmd[i]);
    }

    return done;
}

void ArmMotion_Abort(ArmMotion *m)
{
    if (m == 0) {
        return;
    }

    m->running = 0U;
    m->t_ms    = 0U;

    for (uint8_t i = 0; i < PWM_J_NUM; i++) {
        int16_t q = BSP_Pwm_GetAngle10((pwm_joint_t)i);
        m->q_start[i] = q;
        m->q_end[i]   = q;
        m->q_cmd[i]   = q;
    }

    g_moving = 0;
}
