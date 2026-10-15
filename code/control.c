#include <control.h>
#include "track.h"      /* 只为读 track_in_ring（本帧用哪一套 PD），见下 */
#include "menu.h"       /* 只为读 dev_thr（menu_get_dev_threshold），见"自适应 kd" */

DiffTurn_t diff_turn;
int16 left;
int16 right;

/* 上一次 PD 求差速的输出 */
int16 pd_turn_output;

/* 记录上次控制状态，供 NORMAL / CROSS / 左右 DETECT 切换当帧对齐 D 项基准。 */
static TrackState_t turn_last_state = TRACK_STATE_NORMAL;
static uint8 turn_state_have = 0;

/* 自适应 kd 的**最大调整量**（加和减共用这一个数）：偏差走到 dev_thr */
#define KD_ADAPT_GAIN  0.0f

/* 内轮降速的分母（菜单 normal 子页的 idiv，2026-10-11 加）。 */
float diff_inner_divisor;

static float *diff_turn_servo_duty(void)
{
    static float duty = SERVO_CENTER;
    return &duty;
}

void diff_turn_init(float kp, float kd, int16 max_diff, int16 dead_zone)
{
    diff_turn.kp = kp;
    diff_turn.kd = kd;
    diff_turn.kp_ring = kp;
    diff_turn.kd_ring = kd;
    /* 32767 is outside the camera range: first frame only aligns the D baseline. */
    diff_turn.last_deviation = 32767;
    turn_state_have = 0;
    diff_turn.max_diff = max_diff;
    diff_turn.max_diff_ring = max_diff;
    diff_turn.dead_zone = dead_zone;
    *diff_turn_servo_duty() = SERVO_CENTER;
    left = 0;
    right = 0;
}

/* diff_turn_get_diff — PD 求差速 */
int16 diff_turn_get_diff(int16 deviation)
{
    extern int16 *track_raw_deviation(void);
    extern float menu_get_drive_param(uint8 param);
    int16 raw = *track_raw_deviation();
    float kp = track_in_ring ? diff_turn.kp_ring : diff_turn.kp;
    float kd = track_in_ring ? diff_turn.kd_ring : diff_turn.kd;
    float kd_eff = kd;
    float kd_adapt_gain = menu_get_drive_param(3);
    TrackState_t turn_state = track_state;
    int16 dev_pure;
    int d_dev;
    float offset;

    /* ---- 把环岛偏置从 D 项里剔出去（2026-10-13）---- */
    dev_pure = (int16)((int)deviation - (int)deviation_bias);

    if (turn_state_have && turn_last_state != turn_state &&
        (turn_last_state == TRACK_STATE_NORMAL ||
         turn_last_state == TRACK_STATE_CROSS ||
         turn_last_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
         turn_last_state == TRACK_STATE_ENTRY_RIGHT_DETECT) &&
        (turn_state == TRACK_STATE_NORMAL ||
         turn_state == TRACK_STATE_CROSS ||
         turn_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
         turn_state == TRACK_STATE_ENTRY_RIGHT_DETECT))
    {
        /* 仅消除换算法当帧的假差分：D项为0，下一帧恢复正常KD计算。
         * 不将last_deviation置0，否则当前偏差非0时反而会制造一次差分。 */
        diff_turn_resync_d(deviation);
    }
    turn_last_state = turn_state;
    turn_state_have = 1;

    if (diff_turn.last_deviation == 32767)
        diff_turn.last_deviation = dev_pure;
    d_dev = (int)dev_pure - (int)diff_turn.last_deviation;

    if (!track_in_ring)
    {
        int16 dev_thr = menu_get_dev_threshold();
        float ratio = (dev_thr > 0) ? (float)abs(dev_pure) / (float)dev_thr : 1.0f;
        if (ratio > 1.0f) ratio = 1.0f;
        if ((dev_pure > 0 && d_dev > 0) || (dev_pure < 0 && d_dev < 0))
            kd_eff += kd_adapt_gain * ratio;
        else if ((dev_pure > 0 && d_dev < 0) || (dev_pure < 0 && d_dev > 0))
        {
            kd_eff -= kd_adapt_gain * ratio;
            if (kd_eff < 0.0f) kd_eff = 0.0f;
        }
    }

    /* Source control.c: raw P, filtered frame difference D.
     * P 读裸偏差（含环岛偏置），D 微纯相机偏差（偏置已被上面减掉）。 */
    offset = kp * (float)raw + kd_eff * (float)d_dev;

    /* ---- DETECT -> RISE：总偏差同向后才允许入环转向 ----
 * 未同向时把完整 PD 输出置 0，让舵机保持中位，D 项也不能提前打舵。
 * 即使 raw 已同向也不能反向打舵。后面的整形和限幅保持符号。 */
    if (track_state == TRACK_STATE_ENTRY_RIGHT_RISE)
    {
        if (raw <= 0 || offset < 0.0f)
            offset = 0.0f;
    }
    else if (track_state == TRACK_STATE_ENTRY_LEFT_RISE)
    {
        if (raw >= 0 || offset > 0.0f)
            offset = 0.0f;
    }
    /* 环内沿用反向总偏差被钳位时的输出保护。 */
    else if (dev_clamp_dir > 0 && offset < 0.0f)
        offset = 0.0f;
    else if (dev_clamp_dir < 0 && offset > 0.0f)
        offset = 0.0f;

    diff_turn.last_deviation = dev_pure;
    if (offset < -1.0f)
        offset *= 1.25f * (1.0f + 0.5f * (-1.0f - offset) / 50.0f);
    else if (offset > 1.0f)
        offset *= 1.25f * (1.0f + 0.5f * (-1.0f + offset) / 50.0f);
    else
        offset *= 1.25f;

    /* 舵机中值 SERVO_CENTER(500)，行程 ±80（420 ~ 580）；这个返回值是**占空比
     * 偏移量**，不是占空比本身。 */
    if (offset > 80.0f) offset = 80.0f;
    if (offset < -80.0f) offset = -80.0f;
    *diff_turn_servo_duty() = SERVO_CENTER - offset;
/* 串口调试回传读的那一份（见 pd_turn_output 的定义处）：存**夹幅后的最终值**
     * 和 return 出去的是同一个数。 */
    pd_turn_output = (int16)offset;
    return (int16)offset;
}

/* diff_turn_resync_d — 把 D 项的差分基准对齐到本帧偏差 */
void diff_turn_resync_d(int16 deviation)
{
/* ★ 基准存的必须是**纯相机偏差** */
    diff_turn.last_deviation = (int16)((int)deviation - (int)deviation_bias);
}

static void diff_turn_write_motor(int16 left_pwm, int16 right_pwm)
{
    if (left_pwm > PWM_DUTY_MAX) left_pwm = PWM_DUTY_MAX;
    if (left_pwm < -PWM_DUTY_MAX) left_pwm = -PWM_DUTY_MAX;
    if (right_pwm > PWM_DUTY_MAX) right_pwm = PWM_DUTY_MAX;
    if (right_pwm < -PWM_DUTY_MAX) right_pwm = -PWM_DUTY_MAX;

    left = left_pwm;
    right = right_pwm;
    if (left_pwm >= 0)
    {
        pwm_set_duty(ATOM1_CH4_P21_6, (uint32)left_pwm);
        gpio_set_level(P21_5, 0);
    }
    else
    {
        pwm_set_duty(ATOM1_CH4_P21_6, (uint32)(-left_pwm));
        gpio_set_level(P21_5, 1);
    }

    if (right_pwm >= 0)
    {
        pwm_set_duty(ATOM1_CH2_P21_4, (uint32)right_pwm);
        gpio_set_level(P21_3, 0);
    }
    else
    {
        pwm_set_duty(ATOM1_CH2_P21_4, (uint32)(-right_pwm));
        gpio_set_level(P21_3, 1);
    }
}

void diff_turn_set_motor(int16 left_pwm, int16 right_pwm)
{
    if (left_pwm == right_pwm && left_pwm <= 0)
    {
        /* All existing menu/stop/brake callers keep this interface. */
        *diff_turn_servo_duty() = SERVO_CENTER;
        pwm_set_duty(ATOM0_CH1_P33_9, (uint16)SERVO_CENTER);
        diff_turn.last_deviation = 32767;
        turn_state_have = 0;
    }

    diff_turn_write_motor(left_pwm, right_pwm);
}

void diff_turn_control(int16 deviation, int16 L_BASE_SPEED, int16 R_BASE_SPEED)
{
    float servo_duty;
    float left_pwm;
    float right_pwm;

    /* Source uses one base speed for both rear wheels. */
    (void)R_BASE_SPEED;

    /* ---- 舵机：PD 输出 ---- */
    (void)diff_turn_get_diff(deviation);
    servo_duty = *diff_turn_servo_duty();
    pwm_set_duty(ATOM0_CH1_P33_9, (uint16)servo_duty);

/* ---- 内轮降速 ---- */
    left_pwm  = (float)L_BASE_SPEED;
    right_pwm = (float)L_BASE_SPEED;

    /* ---- 后轮差速总开关（菜单 normal 子页的 rwdiff，2026-10-12 加）---- */
    if (menu_diff_enable())
    {
        float total_dev = (float)deviation;
        float abs_dev   = (total_dev < 0.0f) ? -total_dev : total_dev;
        float divisor   = diff_inner_divisor;   /* 菜单 idiv 现取 */

/* 防呆：默认值还没被 menu_init() 填进来（0）、或者读到 NaN / 负数 */
        if (!(divisor >= MENU_DIFF_DIV_MIN))
            divisor = MENU_DIFF_DIV_DEFAULT;

        if (total_dev >= 1.0f)          /* 偏差为正 → 右轮是内轮 */
        {
            right_pwm = (float)L_BASE_SPEED
                      * (1.0f - (abs_dev - 1.0f) / divisor);
        }
        else if (total_dev <= -1.0f)    /* 偏差为负 → 左轮是内轮 */
        {
            left_pwm  = (float)L_BASE_SPEED
                      * (1.0f - (abs_dev - 1.0f) / divisor);
        }
/* |偏差| < 1 = 死区：两轮同速
         * 不看 diff_turn.dead_zone 那个死区 —— 那个是舵机 PD 的） */

        if (left_pwm  < 0.0f) left_pwm  = 0.0f;   /* 内轮最低 0，不允许反转 */
        if (right_pwm < 0.0f) right_pwm = 0.0f;
    }

    /* Clamp floats before int16 conversion: high gains can exceed int16 range. */
    if (left_pwm > (float)PWM_DUTY_MAX) left_pwm = (float)PWM_DUTY_MAX;
    if (left_pwm < -(float)PWM_DUTY_MAX) left_pwm = -(float)PWM_DUTY_MAX;
    if (right_pwm > (float)PWM_DUTY_MAX) right_pwm = (float)PWM_DUTY_MAX;
    if (right_pwm < -(float)PWM_DUTY_MAX) right_pwm = -(float)PWM_DUTY_MAX;
    diff_turn_write_motor((int16)left_pwm, (int16)right_pwm);
}
