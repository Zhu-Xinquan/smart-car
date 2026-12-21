#include <control.h>
#include "track.h"      /* track_in_ring：环岛用单独一套 PD 增益 */
#include "menu.h"       /* 只为读 rwdiff 开关（menu_diff_enable） */
#include "stop.h"

DiffTurn_t diff_turn;
int16 left;
int16 right;

/* 上一次 PD 求差速的输出 */
int16 pd_turn_output;

/* 上一次真正应用的控制帧看到的循迹状态：只用于状态切换当帧对齐 D 基线
 * （NORMAL → DETECT / RISE、NORMAL → CROSS）。
 * 只在 control_pit_tick() 调用链里读写，和 diff_turn 其余状态同一执行上下文。 */
static TrackState_t control_last_track_state = TRACK_STATE_NORMAL;
/* 状态切换的 D 对齐挂起位：偏差台阶出现在"开始按新状态口径发布"的那一帧。
 * 当前 RING_DETECT_HOLD_FRAMES = 0，进 DETECT 当帧 track_in_ring 就是 1，立即对齐；
 * 若以后恢复入场静默期，静默帧仍按 NORMAL 发布（track_in_ring = 0），
 * 这里保持挂起，等静默结束后的第一帧再对齐。
 * ★ 2026-11-04：DETECT → RISE 不再对齐 D 基线（按实车要求去掉）。
 * ★ 2026-11-05：RISE → INSIDE 也按实车要求去掉。
 * 从 NORMAL 直接进入 RISE 时按入环首帧处理。
 * ★ NORMAL → CROSS 另走下面的即时对齐（CROSS 没有静默期）。 */
static uint8 control_align_d_pending = 0;

/* 只缓存正常驱动时 RISE 有角帧实际写出的舵机输出，NORMAL 表示无缓存。 */
static TrackState_t control_rise_pwm_state = TRACK_STATE_NORMAL;
static uint16 control_rise_pwm_duty;
static int16 control_rise_pwm_offset;

volatile uint32 control_frame_seq;
volatile uint32 control_applied_seq;
static volatile float control_pending_deviation;
static volatile int16 control_pending_base_speed_left;
static volatile int16 control_pending_base_speed_right;
static volatile uint8 control_pending_enable;

/* 舵机打角 → 内轮降速比例（菜单 normal 子页的 sratio）：
 * 内轮 = 基速 × (1 - sratio × |pd_turn_output| / SERVO_TRAVEL)。
 * 1 = 满舵时内轮降到 0；0.5 = 满舵时降到 50%；0 = 不做差速。
 * 上电先给默认值，menu_init() 会再按 DFLASH / 菜单默认值覆盖。 */
float diff_steer_ratio = MENU_DIFF_STEER_RATIO_DEFAULT;

/* 差速模式（菜单 normal 子页的 dmode）：
 * 0 = 偏差降速（lidiv / ridiv 生效）
 * 1 = 舵机打角降速（sratio 生效） */
float diff_steer_mode = MENU_DIFF_MODE_DEFAULT;

/* 内轮降速的分母（菜单 normal 子页的 lidiv / ridiv，2026-10-31 由单 idiv 拆开）：
 * 偏差为负 → 左轮内轮用 left；偏差为正 → 右轮内轮用 right。
 * dmode = 0 时生效。 */
float diff_inner_divisor_left;
float diff_inner_divisor_right;

/* ---- 长直道减速状态（2026-11-22 加；2026-12-14 改为阶梯减速）----
 * 识别 / 退出判据保持不变：
 * 合格帧条件：确认前 |偏差| < STR_CONFIRM_DEV_MAX（10）；
 * 一旦确认完成，退出门槛放宽到 |偏差| > STR_EXIT_DEV_MAX（15），
 * 10 ~ 15 之间保持已确认状态（回差）。
 * 确认完成后的减速逻辑按参考工程 camera_car_4.1：
 *   每 lsint ms 把降幅 straight_pwm_drop 再加 lsstep，最多到基速 - lsmin；
 *   退出直道后每 STR_RESTORE_STEP_MS 把降幅减 STR_RESTORE_STEP_DUTY，
 *   直到回到原基速。只在 control_pit_tick() 调用链里读写。 */
static uint8  straight_confirming = 0;       /* 正在累计连续合格帧 */
static uint8  straight_confirmed = 0;        /* 已连续合格满 STR_CONFIRM_MS（减速中=1） */
static uint32 straight_confirm_start_ms = 0; /* 本轮连续合格帧的起点 */
static uint32 straight_last_ok_ms = 0;       /* 上一帧合格的采集 / 处理时刻 */
static int16  straight_pwm_drop = 0;         /* 当前比基速少掉的占空比 */
static uint16 straight_slow_ms = 0;          /* 直道减速：距上次减档过了多少 ms */
static uint16 straight_restore_ms = 0;       /* 退出直道后：距上次回加过了多少 ms */

/* 仅累计本轮确认期的俯仰变化，避免坡道窗口移动或退锁清零影响直道判定。 */
static float  straight_y_delta = 0.0f;

/* ---- 长直道减速的 1ms 电机更新（2026-11-23 加）----
 * 降档 / 恢复靠 1ms 节拍推进，不能等下一帧才生效：
 * 帧路径把本帧的偏差 / 基速和当时用的降速量存成快照；
 * 空闲节拍发现降速量变了，就用这份快照只重算两轮 PWM。
 * ★ 舵机 PD / D 历史仍只按帧更新，绝不能在 1ms 节拍里调用
 *   diff_turn_control() 的舵机段，否则 D 项会被同一帧的重复调用打乱。
 * 只在 control_pit_tick() 调用链里读写。 */
static float  motor_frame_deviation = 0.0f;
static int16  motor_frame_base_left = 0;
static int16  motor_frame_base_right = 0;
static float  motor_applied_cut = 0.0f;   /* 当前电机输出里已经减掉的降速量 */
static uint8  motor_frame_valid = 0;      /* 1 = 快照来自最近一次真正输出电机的循迹帧 */

/* 只清"直道识别"状态：退出直道时调用，降幅 straight_pwm_drop 保留并逐渐恢复。 */
static void straight_detect_reset(void)
{
    straight_confirming = 0;
    straight_confirmed = 0;
    straight_confirm_start_ms = 0;
    straight_last_ok_ms = 0;
}

/* 全清：识别状态 + 已降幅 + 计时（进菜单 / 停车 / dryrun / 重新发车时用）。 */
static void long_straight_reset(void)
{
    straight_detect_reset();
    straight_pwm_drop = 0;
    straight_slow_ms = 0;
    straight_restore_ms = 0;
}

/* 每应用一帧调用一次：按时间连续确认直道，确认完成当帧直接进入方波降速
 * （2026-11-23 起不再等待 strms）。
 * 确认期为"|偏差| < 10，且 Y 轴累计角相对起点变化 <= 2°"；
 * 首条斑马线离线后才开始累计；
 * 不合格帧 / 帧间隔过大 / 离开 NORMAL / 斑马线：整段状态清零。
 * ★ 长直道只是 NORMAL 循迹上的一个"定时降速"附加层：
 *   寻线、拐点、环岛/十字状态机全部照常由 track.c / search.c 完成。 */
static void long_straight_frame_update(float dev)
{
    uint32 now = system_getval_ms();
    float abs_dev = (dev < 0.0f) ? -dev : dev;

    /* stop_update 在发布控制帧前解除首条斑马线保护，离线首帧即可计时。 */
    if (stop_launch_locked || stop_zebra_flag)
    {
        long_straight_reset();
        return;
    }

    if (track_state != TRACK_STATE_NORMAL)
    {
        straight_detect_reset();
        return;
    }

    /* 偏差阈值带回差：
     *   确认前：|dev| >= 10 就不算合格帧（和原来一致）；
     *   确认后（减速中）：|dev| > 15 才退出，
     *   10 ~ 15 之间保持当前状态、继续累计计时。 */
    if (straight_confirmed)
    {
        if (abs_dev > STR_EXIT_DEV_MAX)
        {
            straight_detect_reset();
            return;
        }
    }
    else if (abs_dev >= STR_CONFIRM_DEV_MAX)
    {
        straight_detect_reset();
        return;
    }

    if (!straight_confirming || (uint32)(now - straight_last_ok_ms) > STR_FRAME_GAP_MS)
    {
        /* 首帧或间隔过大时以本帧为起点，不计入进入本帧前的俯仰变化。 */
        straight_confirming = 1;
        straight_confirm_start_ms = now;
        straight_confirmed = 0;
        straight_y_delta = 0.0f;
    }
    else if (!straight_confirmed)
    {
        straight_y_delta += ipc.gyro_y_delta_deg;
        if (straight_y_delta > STR_Y_CHANGE_MAX || straight_y_delta < -STR_Y_CHANGE_MAX)
        {
            straight_detect_reset();
            return;
        }
    }

    straight_last_ok_ms = now;

    /* 连续合格满 100ms 才确认直道；确认当帧开始阶梯减速（参考 4.1 机制）。 */
    if (!straight_confirmed &&
        (uint32)(now - straight_confirm_start_ms) >= STR_CONFIRM_MS)
    {
        straight_confirmed = 1;
    }
}

/* 长直道减法 / 恢复的 1ms 步进（参考 camera_car_4.1 的 straight_slow_apply）：
 *   ready = 1（已确认长直道、仍在直道上）：
 *     每 lsint ms 把 straight_pwm_drop 加 lsstep，上限 = 基速 - lsmin；
 *   ready = 0（退出直道 / 非 NORMAL / 斑马线）：
 *     每 STR_RESTORE_STEP_MS（20ms）把降幅减 STR_RESTORE_STEP_DUTY（100 = 1%），
 *     直到 0，回到原基速。
 * 基速 <= lsmin 时不减速（降幅清 0），和参考工程的 max_drop <= 0 一致。 */
static void long_straight_tick_update(uint8 ready, int16 base_left, int16 base_right)
{
    int16 base_max;
    int16 max_drop;
    int16 step;
    uint16 interval_ms;

    base_max = (base_left > base_right) ? base_left : base_right;
    max_drop = base_max - menu_get_long_straight_min_pwm();

    if (max_drop <= 0)
    {
        straight_pwm_drop = 0;
        straight_slow_ms = 0;
        straight_restore_ms = 0;
        return;
    }

    if (straight_pwm_drop > max_drop) straight_pwm_drop = max_drop;
    if (straight_pwm_drop < 0)        straight_pwm_drop = 0;

    if (ready)
    {
        straight_restore_ms = 0;

        if (straight_slow_ms < 0xFFFFu)
            straight_slow_ms++;

        interval_ms = menu_get_long_straight_interval_ms();
        if (straight_slow_ms >= interval_ms)
        {
            int32 next_drop;

            straight_slow_ms = 0;
            step = menu_get_long_straight_step();
            next_drop = (int32)straight_pwm_drop + (int32)step;
            if (next_drop > (int32)max_drop) next_drop = (int32)max_drop;
            if (next_drop < 0) next_drop = 0;
            straight_pwm_drop = (int16)next_drop;
        }
    }
    else
    {
        straight_slow_ms = 0;

        if (straight_pwm_drop > 0)
        {
            if (straight_restore_ms < 0xFFFFu)
                straight_restore_ms++;

            if (straight_restore_ms >= STR_RESTORE_STEP_MS)
            {
                straight_restore_ms = 0;
                straight_pwm_drop -= STR_RESTORE_STEP_DUTY;
                if (straight_pwm_drop < 0) straight_pwm_drop = 0;
            }
        }
        else
        {
            straight_restore_ms = 0;
        }
    }
}

/* 当前 1ms 节拍下两轮基速要减掉的占空比（= 当前已降幅）：0 = 不降速。
 * 帧路径和空闲 1ms 节拍都调用它；退出直道后降幅按 tick_update 逐步回 0，
 * 恢复期间仍按当前降幅输出，直到回到原基速。 */
static float long_straight_duty_cut(void)
{
    if (straight_pwm_drop <= 0)
        return 0.0f;
    return (float)straight_pwm_drop;
}

/* 舵机占空比缓存。初值只在 menu_init() 之前有效；之后统一由
 * menu_get_servo_center()（菜单 normal 子页的 scenter）给出中值。 */
static float *diff_turn_servo_duty(void)
{
    static float duty = SERVO_CENTER;
    return &duty;
}

void diff_turn_init(float kp, float kd, int16 max_diff, int16 dead_zone)
{
    diff_turn.kp = kp;
    diff_turn.kd = kd;
    diff_turn.kp_ring = kp;    /* 环岛单独一套，默认先跟正常一致 */
    diff_turn.kd_ring = kd;
    diff_turn.in_repair_kp_scale = 1.0f;  /* IN 补线阶段 kp 系数：1 = 不改变 */
    diff_turn.last_deviation = 0.0f;
    diff_turn.have_last = 0;   /* 第一帧只对齐 D 基线 */
    control_last_track_state = track_state;
    control_align_d_pending = 0;
    control_rise_pwm_state = TRACK_STATE_NORMAL;
    diff_turn.max_diff = max_diff;
    diff_turn.max_diff_ring = max_diff;
    diff_turn.dead_zone = dead_zone;
    *diff_turn_servo_duty() = (float)menu_get_servo_center();
    left = 0;
    right = 0;
}

/* diff_turn_get_diff — 纯 PD（2026-10-26）
 *   P = kp * (deviation ∓ dead_zone)   // 死区外 P 从死区边界起算
 *   D = kd * (deviation - last_deviation)
 *   |deviation| <= dead_zone 时输出 0（舵机回中）。
 * ★ 2026-11-06 舵机改 100Hz 后：kp / kd 仍是原来 50Hz 下整定的值，
 *   PD 按原 50Hz 口径算完、取整后再 ×SERVO_PD_SCALE(2) 换算成 100Hz
 *   占空比偏移，所以旧参数不需要重新标定。
 * 偏差是带一位小数的 float；PD 结果四舍五入成整数舵机偏移量。
 * 环岛偏置直接折进本帧 deviation，P / D 共用（2026-11-03 明确：偏置参与 D 项）；
 * 不做输出侧权重整形。
 * 只保留"环岛单独一套参数"：track_in_ring 时用 kp_ring / kd_ring，
 * 否则用 kp / kd（环岛基速 rspd 在 DETECT / RISE 阶段由 cpu0_main 选用）。 */
int16 diff_turn_get_diff(float deviation)
{
    /* 2026-11-06：舵机 50Hz→100Hz。PD 仍**按原 50Hz 口径**计算：
     *   kp / kd 不乘任何系数，限幅仍是原来的 ±80；
     *   算完并把结果取整后，再统一 ×2 换成 100Hz 占空比。
     * 这样旧参数产生的物理打角与原来逐位一致（50Hz 1 count = 2µs，
     * 100Hz 1 count = 1µs），菜单里的 kp / kd 完全不用重调。 */
    float kp = track_in_ring ? diff_turn.kp_ring : diff_turn.kp;
    float kd = track_in_ring ? diff_turn.kd_ring : diff_turn.kd;
    float dead = (float)diff_turn.dead_zone;
    float d_dev;
    float offset;
    int16 out_50hz;
    int16 out;

    if (dead < 0.0f) dead = 0.0f;

    /* IN 补线阶段（外侧拐点已确认、进入补线/丢角收敛阶段）：只把 P 项的 kp
     * 乘菜单 ring 子页的 inkp 系数，kd 不变。1.00 = 原行为。 */
    if (left_follow_mode &&
        (track_state == TRACK_STATE_LEFT_INSIDE ||
         track_state == TRACK_STATE_RIGHT_INSIDE))
        kp *= diff_turn.in_repair_kp_scale;

    if (!diff_turn.have_last)
    {
        /* 第一帧只对齐 D 基线，不让 D 项从 0 起跳。 */
        diff_turn.last_deviation = deviation;
        diff_turn.have_last = 1;
    }

    d_dev = deviation - diff_turn.last_deviation;

    if (deviation > dead)
        offset = kp * (deviation - dead) + kd * d_dev;
    else if (deviation < -dead)
        offset = kp * (deviation + dead) + kd * d_dev;
    else
        offset = 0.0f;

    diff_turn.last_deviation = deviation;

    /* 先按原 50Hz 口径限幅并取整：±SERVO_PD_TRAVEL = ±80，和旧工程完全一致。 */
    if (offset > SERVO_PD_TRAVEL) offset = SERVO_PD_TRAVEL;
    else if (offset < -SERVO_PD_TRAVEL) offset = -SERVO_PD_TRAVEL;
    out_50hz = (int16)(offset >= 0.0f ? offset + 0.5f : offset - 0.5f);

    /* 50Hz 占空比 → 100Hz 占空比：1 count 的脉宽从 2µs 变成 1µs，所以要 ×2。
     * 在取整之后换算，保证与旧工程输出的每个整数一一对应。 */
    out = (int16)((float)out_50hz * SERVO_PD_SCALE);

    /* 舵机中值来自菜单 normal 子页的 scenter（默认 1000，行程 ±160）；
     * 返回值是**占空比偏移量**，不是占空比本身。 */
    *diff_turn_servo_duty() = (float)menu_get_servo_center() - (float)out;

    /* 串口调试回传读的那一份：存夹幅后的最终整数。 */
    pd_turn_output = out;
    return out;
}

/* diff_turn_steer_only — 只更新舵机 PD，不碰电机。
 * 斑马线反拖制动期间由 1ms PIT 调用：循线继续（只算偏差、只打舵），
 * 两轮占空比由 stop.c 固定为反拖占空比，不做内轮降速。 */
static void diff_turn_steer_only(float deviation)
{
    (void)diff_turn_get_diff(deviation);
    pwm_set_duty(SERVO_PWM, (uint16)(*diff_turn_servo_duty()));
}

void diff_turn_write_motor(int16 left_pwm, int16 right_pwm)
{
    if (left_pwm > PWM_DUTY_MAX) left_pwm = PWM_DUTY_MAX;
    if (left_pwm < -PWM_DUTY_MAX) left_pwm = -PWM_DUTY_MAX;
    if (right_pwm > PWM_DUTY_MAX) right_pwm = PWM_DUTY_MAX;
    if (right_pwm < -PWM_DUTY_MAX) right_pwm = -PWM_DUTY_MAX;

    left = left_pwm;
    right = right_pwm;
    if (left_pwm >= 0)
    {
        pwm_set_duty(motor1_PWM, (uint32)left_pwm);
        gpio_set_level(motor1_DIR, 0);
    }
    else
    {
        pwm_set_duty(motor1_PWM, (uint32)(-left_pwm));
        gpio_set_level(motor1_DIR, 1);
    }

    if (right_pwm >= 0)
    {
        pwm_set_duty(motor2_PWM, (uint32)right_pwm);
        gpio_set_level(motor2_DIR, 0);
    }
    else
    {
        pwm_set_duty(motor2_PWM, (uint32)(-right_pwm));
        gpio_set_level(motor2_DIR, 1);
    }
}

void diff_turn_set_motor(int16 left_pwm, int16 right_pwm)
{
    /* 电机被外部接管（菜单 / 停车 / dryrun）：作废快照，
     * 1ms 节拍不允许再改写这里的电机输出。 */
    motor_frame_valid = 0;
    motor_applied_cut = 0.0f;

    if (left_pwm == right_pwm && left_pwm <= 0)
    {
        /* All existing menu/stop/brake callers keep this interface. */
        /* 电机被强制给 0（进菜单 / 停车 / dryrun）：长直道状态一并丢弃，
         * 下次发车重新累计 60 帧，避免带着旧的计时继续降速。 */
        long_straight_reset();
        control_rise_pwm_state = TRACK_STATE_NORMAL;
        *diff_turn_servo_duty() = (float)menu_get_servo_center();
        pwm_set_duty(SERVO_PWM, (uint16)menu_get_servo_center());
        pd_turn_output = 0;
        diff_turn.have_last = 0;
    }

    diff_turn_write_motor(left_pwm, right_pwm);
}

/* 只重算并写出两轮电机占空比：舵机 / PD 历史完全不碰。
 * deviation、基速来自最近一次应用的循迹帧；decel_cut 是长直道当前该减的占空比。
 * 帧路径和空闲 1ms 节拍共用，保证方波换相不必等下一帧。 */
static void diff_turn_apply_motor(float deviation, int16 L_BASE_SPEED, int16 R_BASE_SPEED,
                                  float decel_cut)
{
    float left_pwm;
    float right_pwm;
    float base_left;
    float base_right;
    float cut_left = decel_cut;
    float cut_right = decel_cut;
    float min_pwm = (float)menu_get_long_straight_min_pwm();

    /* 长直道阶梯减速：两轮基速都减去当前降幅 decel_cut，但每轮最低只减到
     * 菜单 lsmin（默认 3500）；基速本身 <= lsmin 时该轮不减。
     * 内轮降速仍基于减后的基速。 */
    if (L_BASE_SPEED > min_pwm)
    {
        float max_cut = (float)L_BASE_SPEED - min_pwm;
        if (cut_left > max_cut) cut_left = max_cut;
    }
    else
    {
        cut_left = 0.0f;
    }
    if (R_BASE_SPEED > min_pwm)
    {
        float max_cut = (float)R_BASE_SPEED - min_pwm;
        if (cut_right > max_cut) cut_right = max_cut;
    }
    else
    {
        cut_right = 0.0f;
    }
    if (cut_left < 0.0f)  cut_left = 0.0f;
    if (cut_right < 0.0f) cut_right = 0.0f;

    base_left  = (float)L_BASE_SPEED - cut_left;
    base_right = (float)R_BASE_SPEED - cut_right;
    if (base_left < 0.0f) base_left = 0.0f;
    if (base_right < 0.0f) base_right = 0.0f;

    left_pwm  = base_left;
    right_pwm = base_right;

    /* ---- 后轮差速总开关（菜单 normal 子页的 rwdiff，2026-10-12 加）----
     * dmode 选差速口径（菜单 normal 子页，2026-11-10 加）：
     *   0 = 按偏差：内轮 = 基速 × (1 - (|偏差| - 1) / lidiv 或 ridiv)；
     *   1 = 按舵机打角：内轮 = 基速 × (1 - sratio × |打角| / SERVO_TRAVEL)。
     * 两种口径都先算出内轮 PWM，最后统一夹到 0 以上（不反转）。 */
    if (menu_diff_enable())
    {
        if (diff_steer_mode >= 0.5f)
        {
            /* ---- 舵机打角降速 ---- */
            float steer = (float)pd_turn_output;     /* 当前舵机打角（±SERVO_TRAVEL） */
            float ratio = (steer < 0.0f) ? -steer : steer;

            ratio /= SERVO_TRAVEL;
            ratio *= diff_steer_ratio;               /* 比例系数：1 = 满舵降到 0，0.5 = 降到 50% */
            if (ratio > 1.0f) ratio = 1.0f;          /* 内轮最低 0 */

            if (pd_turn_output > 0)
                right_pwm = base_right * (1.0f - ratio);
            else if (pd_turn_output < 0)
                left_pwm  = base_left * (1.0f - ratio);
        }
        else
        {
            /* ---- 偏差降速 ---- */
            float total_dev = deviation;
            float abs_dev;
            float divisor;

            abs_dev = (total_dev < 0.0f) ? -total_dev : total_dev;

            if (total_dev >= 2.0f)          /* 偏差为正 → 右轮是内轮，用 ridiv */
            {
                divisor = diff_inner_divisor_right;
                /* 防呆：默认值还没被 menu_init() 填进来（0）、或者读到 NaN / 负数 */
                if (!(divisor >= MENU_DIFF_DIV_MIN))
                    divisor = MENU_DIFF_DIV_RIGHT_DEFAULT;

                right_pwm = base_right
                          * (1.0f - (abs_dev - 1.0f) / divisor);
            }
            else if (total_dev <= -2.0f)    /* 偏差为负 → 左轮是内轮，用 lidiv */
            {
                divisor = diff_inner_divisor_left;
                if (!(divisor >= MENU_DIFF_DIV_MIN))
                    divisor = MENU_DIFF_DIV_LEFT_DEFAULT;

                left_pwm  = base_left
                          * (1.0f - (abs_dev - 1.0f) / divisor);
            }
            /* |偏差| < 2 = 死区：两轮同速。
             * 不看 diff_turn.dead_zone 那个死区 —— 那个是舵机 PD 的。 */
        }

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

void diff_turn_control(float deviation, int16 L_BASE_SPEED, int16 R_BASE_SPEED)
{
    uint16 servo_duty;
    float decel_cut;
    TrackState_t state_now = track_state;
    TrackRiseSteer_t rise_steer = track_rise_steer;

    if (stop_zebra_flag)
    {
        rise_steer = TRACK_RISE_STEER_NONE;
        deviation = 0.0f;
        /* 包括死区为 0 的配置：归零当帧不能由旧偏差产生一次反向 D。 */
        diff_turn.last_deviation = 0.0f;
        diff_turn.have_last = 1;
    }

    /* ---- 从 NORMAL 进入 DETECT 或直接进入 RISE 时对齐 D 基线
     * （2026-11-02 加；2026-11-04 去掉 DETECT → RISE；
     *   2026-11-05 去掉 RISE → INSIDE；CROSS 走下面的即时对齐）----
     * 从 NORMAL 入环时偏差从时间滤波切为环岛直通，同时改用环岛偏置，
     * 直接进入 RISE 还会切换到接角补线。
     * 相对上一帧，这个纯状态切换造成的台阶若拿进 D 求差，会打出一个与赛道
     * 变化无关的尖峰，舵机抖一下。这里只把本帧的 D 基线对准本帧偏差（本帧
     * D=0），P 项和环岛增益照常按新状态出力；下一帧起恢复正常帧间求差。
     * NORMAL → CROSS：十字改由 cross_follow() 发布偏差，没有静默期，
     * 切换当帧重建 D 基线（本帧 kd 项 = 0）。
     * 其他状态切换（DETECT → RISE、RISE → IN）不动 D 口径。 */
    {
        if (control_last_track_state == TRACK_STATE_NORMAL &&
            (state_now == TRACK_STATE_ENTRY_LEFT_DETECT ||
             state_now == TRACK_STATE_ENTRY_RIGHT_DETECT ||
             state_now == TRACK_STATE_ENTRY_LEFT_RISE ||
             state_now == TRACK_STATE_ENTRY_RIGHT_RISE))
            control_align_d_pending = 1;

        if (control_align_d_pending && track_in_ring)
        {
            /* 让 diff_turn_get_diff() 用本帧偏差重建基线，本帧 D = 0。 */
            diff_turn.have_last = 0;
            control_align_d_pending = 0;
        }
        /* NORMAL → CROSS：十字没有静默期，track_in_ring 恒为 0，
         * 切换当帧直接把 D 基线对准本帧偏差（本帧 kd 项 = 0），
         * 避免 NORMAL 中线 → cross_follow() 的偏差台阶打进 D。 */
        if (control_last_track_state == TRACK_STATE_NORMAL &&
            state_now == TRACK_STATE_CROSS)
            diff_turn.have_last = 0;
        control_last_track_state = state_now;
    }

    /* RISE 连续丢角时维持最后有效 PWM；不让回退中线偏差进入舵机 D 历史。 */
    if (rise_steer == TRACK_RISE_STEER_HOLD &&
        control_rise_pwm_state != TRACK_STATE_NORMAL && control_rise_pwm_state == state_now)
    {
        servo_duty = control_rise_pwm_duty;
        pd_turn_output = control_rise_pwm_offset;
    }
    else
    {
        (void)diff_turn_get_diff(deviation);
        servo_duty = (uint16)*diff_turn_servo_duty();
        control_rise_pwm_state = TRACK_STATE_NORMAL;
    }
    pwm_set_duty(SERVO_PWM, servo_duty);
    if (rise_steer == TRACK_RISE_STEER_CORNER)
    {
        control_rise_pwm_duty = servo_duty;
        control_rise_pwm_offset = pd_turn_output;
        control_rise_pwm_state = state_now;
    }

/* ---- 内轮降速 ---- */
    /* 2026-12-14：普通基速由菜单 lspeed / rspeed 分开传入；
     * 环岛阶段仍用统一的 rspd（调用方两轮传同一个值）。 */

    /* 长直道阶梯减速：两轮基速都减去当前降幅（上限受 lsmin 约束，见 apply_motor）；
     * 内轮降速仍基于减后的基速。 */
    decel_cut = long_straight_duty_cut();

    /* 快照：空闲 1ms 节拍换相时，用本帧偏差 / 基速只重算电机，
     * 舵机 PD / D 历史不动。 */
    motor_frame_deviation = deviation;
    motor_frame_base_left = L_BASE_SPEED;
    motor_frame_base_right = R_BASE_SPEED;

    diff_turn_apply_motor(deviation, L_BASE_SPEED, R_BASE_SPEED, decel_cut);
    motor_applied_cut = decel_cut;
    motor_frame_valid = 1;
}

void control_publish_frame(float deviation, int16 left_base_speed, int16 right_base_speed,
                           uint32 frame_seq, uint8 enable)
{
    control_pending_deviation = deviation;
    control_pending_base_speed_left = left_base_speed;
    control_pending_base_speed_right = right_base_speed;
    control_pending_enable = enable;
    __dsync();
    control_frame_seq = frame_seq;
}

void control_pit_tick(void)
{
    uint32 seq = control_frame_seq;

    /* 按键盲盒期间两轮 PWM 由 stop.c 的 box_apply_motor() 直接写，
     * 这里只确认触发帧（control_applied_seq），不碰舵机 / 电机输出。 */
    if (stop_state == STOP_STATE_BOX)
    {
        control_applied_seq = seq;
        __dsync();
        return;
    }

    if (seq != control_applied_seq)
    {
        if (control_pending_enable)
        {
            long_straight_frame_update(control_pending_deviation);

            long_straight_tick_update(
                (uint8)(straight_confirmed && track_state == TRACK_STATE_NORMAL &&
                        !stop_zebra_flag),
                control_pending_base_speed_left,
                control_pending_base_speed_right);

            diff_turn_control(control_pending_deviation,
                              control_pending_base_speed_left,
                              control_pending_base_speed_right);
        }
        else
        {
            long_straight_reset();
            motor_frame_valid = 0;      /* 本帧不输出循迹电机：快照作废 */
            control_rise_pwm_state = TRACK_STATE_NORMAL;
            if (stop_state == STOP_STATE_RUN)
            {
                /* Dry-run/menu output must release the previous drive command. */
                diff_turn_set_motor(0, 0);
            }
            else if (menu_motor_on() && stop_zebra_braking())
            {
                /* 斑马线反拖：保持循线打舵；电机由 stop.c 保持反拖占空比，
                 * 不经过基速 / 内轮降速。 */
                diff_turn_steer_only(control_pending_deviation);
            }
        }
        control_applied_seq = seq;
        __dsync();
    }
    else if (motor_frame_valid &&
             control_pending_enable && !stop_zebra_flag &&
             stop_state == STOP_STATE_RUN)
    {
        /* 阶梯减速 / 退出后回速靠每 1ms 节拍推进，不等下一帧：
         * 用上一帧的偏差 / 基速只重算两轮电机占空比（舵机仍是上一帧的输出，
         * PD 历史不动）。降幅没变就不重复写 PWM。 */
        long_straight_tick_update(
            (uint8)(straight_confirmed && track_state == TRACK_STATE_NORMAL),
            motor_frame_base_left,
            motor_frame_base_right);

        {
            float cut = long_straight_duty_cut();

            if (cut != motor_applied_cut)
            {
                diff_turn_apply_motor(motor_frame_deviation,
                                      motor_frame_base_left,
                                      motor_frame_base_right,
                                      cut);
                motor_applied_cut = cut;
            }
        }
    }
}
