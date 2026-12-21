/* stop.c
 * 标定参数、用法、与原参考实现的差异，全部写在 stop.h 里，改参数先看那里。 */
#include "stop.h"
/* 画斑马线带用 track_draw_image_row。 */
#include "track.h"
/* 斑马线停车的反拖占空比复用菜单 lspeed / rspeed */
#include "menu.h"
#include "control.h"

/* ==================== 模块状态 ==================== */
/* CPU0 写、CPU1（trackline）也会读 stop_zebra_braking()，必须 volatile。 */
volatile StopState_t stop_state = STOP_STATE_RUN;

/* ==================== 出界保护（2026-10-28 按 22 的 Out_Of_Track_Detect() 重做） ==================== */
uint8 stop_oob_flag       = 0;        /* 本帧最下面 6 行黑像素数 > 1100 */
int16 stop_oob_black_pixels = 0;      /* 本帧最下面 6 行的黑像素个数（调试读数） */

/* ---- 放行 / 重新武装（斑马线停车和出界停车共用）---- */
static uint8 stop_armed    = 1;
static uint8 clear_cnt     = 0;

/* 这次停车是谁引起的：PARK 页显示 + 放行时决定要不要做
 * "当前这条斑马线已经处理过"的记账，见 stop_release()。 */
volatile StopReason_t stop_reason = STOP_REASON_NONE;
/* 出界证据连续命中的帧数：stop_update() 里数，
 * 满 STOP_OOB_CONFIRM_FRAMES 帧（22 的 n>3 = 4 帧）才刹车。 */
static uint8 oob_confirm     = 0;

uint8 stop_zebra_count      = 0;      /* 已经跑过去的斑马线条数（离开视野后 +1） */
int16 stop_zebra_rows       = 0;      /* 本帧判成斑马线的行数 */
int16 stop_zebra_row_top    = -1;     /* 本帧斑马线带的最上一行（-1 = 本帧没有） */
int16 stop_zebra_row_bottom = -1;     /* 最下一行 */
int16 stop_jump_max         = 0;      /* 本帧扫过的行里最大的跳变点数（标定用） */
volatile uint8 stop_zebra_flag = 0;   /* CPU1 扫描，CPU0 计数 */
volatile uint8 stop_launch_locked = 1;

/* ---- 模块内部状态（不对外） ---- */
static uint8 zebra_inside  = 0;       /* 现在是否"在斑马线中"（按条计数用） */
static uint8 zebra_confirm = 0;       /* 连续判到斑马线的帧数（防抖） */
static uint8 zebra_clear   = 0;       /* 连续没判到的帧数（判"已离开"） */
static uint8 brake_cnt     = 0;       /* 制动已经输出了几帧 */

/* 仅菜单发车开始新一轮。停车页 F5 是继续本轮，不清空条数。 */
void stop_begin_run(void)
{
    stop_launch_locked = 1;
    stop_zebra_count = 0;
    stop_zebra_flag = 0;
    zebra_inside = zebra_confirm = zebra_clear = 0;
}

/* stop_scan — 每帧扫一次二值图，判本帧有没有斑马线 */
void stop_scan(void)
{
    int16 row;
    int16 col;
    int16 jump;                         /* 本行的「黑 → 白白」跳变点数 */
    int16 rows = 0;                     /* 本帧判成斑马线的行数 */

    stop_zebra_rows       = 0;
    stop_zebra_row_top    = -1;
    stop_zebra_row_bottom = -1;
    stop_jump_max         = 0;

    for (row = STOP_Y_BOTTOM; row >= STOP_Y_TOP; row--)
    {
        jump = 0;

        for (col = STOP_X_MIN; col <= STOP_X_MAX - 2; col++)
        {
            if (STOP_BLACK(row, col) &&
                STOP_WHITE(row, col + 1) &&
                STOP_WHITE(row, col + 2))
            {
                jump++;
            }
        }

        if (jump > stop_jump_max)
            stop_jump_max = jump;       /* 标定读数 j：本帧的最大跳变点数 */

        if (jump > STOP_JUMP_MIN && jump <= STOP_JUMP_MAX)
        {
            /* 从下往上扫：第一次命中的就是最下面那一行 */
            if (stop_zebra_row_bottom < 0)
                stop_zebra_row_bottom = row;

            stop_zebra_row_top = row;   /* 一直覆盖，循环结束时留下的就是最上面那行 */
            rows++;
        }
    }

    stop_zebra_rows = rows;             /* 标定读数 r */
    stop_zebra_flag = (uint8)(rows > STOP_ROW_MIN && rows < STOP_ROW_MAX);
}

/* 制动和停车输出。盲盒按键驱动的两轮 PWM 由 box_apply_motor() 直接写。 */
static void stop_set_motor(int16 left_pwm, int16 right_pwm)
{
    if (!menu_motor_on())
        left_pwm = right_pwm = 0;

    /* 斑马线反拖期间舵机由 control.c 的 1ms 中断继续打舵，
     * 这里只写电机，不能走 diff_turn_set_motor()（左右相等且 ≤0 会把舵机
     * 回中并清掉 PD 历史）。停稳后仍走原接口把舵机回中。 */
    if (stop_zebra_braking())
        diff_turn_write_motor(left_pwm, right_pwm);
    else
        diff_turn_set_motor(left_pwm, right_pwm);
}

/* stop_zebra_braking — 是否正在斑马线反拖制动（BRAKE 且原因 ZEBRA）。
 * 这段时间保持正常循线：track.c 不再把偏差清零，control.c 只更新舵机、
 * 电机继续输出反拖占空比。 */
uint8 stop_zebra_braking(void)
{
    return (uint8)(stop_state == STOP_STATE_BRAKE &&
                   stop_reason == STOP_REASON_ZEBRA);
}

/* stop_brake_duty — 本次停车的左右轮反拖占空比。
 * 斑马线停车分别复用菜单左 / 右轮基速 lspeed / rspeed（取负 = 反转），
 * 和行驶基速一一对应；出界等其它原因两轮仍用固定标定值 STOP_BRAKE_DUTY。 */
static void stop_brake_duty(int16 *left_duty, int16 *right_duty)
{
    if (stop_reason == STOP_REASON_ZEBRA)
    {
        *left_duty  = (int16)(-menu_get_left_base_speed());
        *right_duty = (int16)(-menu_get_right_base_speed());
    }
    else
    {
        *left_duty  = STOP_BRAKE_DUTY;
        *right_duty = STOP_BRAKE_DUTY;
    }
}

/* ---- 盲盒：按键控制两轮启停和正反转（2026-12-20 起，原满舵转圈停用）----
 * 只从菜单 BOX 页的 mtest 项触发（上电进菜单即可，不用先跑赛道 / 停车）：
 *   KEY_1 第一次按下 → 两轮正转；再按一次 → 停止；停止后再按又正转
 *   KEY_2 → 两轮反转（正转或停止时按下都立即反转，已在反转则保持）
 * 两轮同速，速度取 ring 页的 rspd（正转 +rspd，反转 -rspd，DIR 由
 * diff_turn_write_motor 按符号翻转）。F5 退出回菜单（见 stop_box_end）。
 * 斑马线停车不再自动进盲盒：反拖结束直接进 STOP_STATE_PARKED。 */
static StopBoxState_t box_motion = STOP_BOX_STATE_STOP;

uint8 stop_box_state(void)
{
    return (uint8)box_motion;
}

const char *stop_box_state_name(void)
{
    switch (box_motion)
    {
    case STOP_BOX_STATE_FORWARD:
        return "FWD   ";
    case STOP_BOX_STATE_REVERSE:
        return "REV   ";
    case STOP_BOX_STATE_STOP:
    default:
        return "STOP  ";
    }
}

/* 按当前运动状态写两轮 PWM。舵机保持 stop_box_begin() 回中后的中值，不再打角。 */
static void box_apply_motor(void)
{
    int16 speed = menu_get_ring_speed();
    int16 left_pwm = 0;
    int16 right_pwm = 0;

    if (box_motion == STOP_BOX_STATE_FORWARD)
    {
        left_pwm = speed;
        right_pwm = speed;
    }
    else if (box_motion == STOP_BOX_STATE_REVERSE)
    {
        left_pwm = (int16)(-speed);
        right_pwm = (int16)(-speed);
    }

    diff_turn_write_motor(left_pwm, right_pwm);
}

/* 菜单触发：直接进入按键盲盒（不用上赛道、也不等停车）。
 * 返回 1 = 已进入 STOP_STATE_BOX；0 = 当前状态不允许，或 rspd 为 0 没得动。 */
uint8 stop_box_begin(void)
{
    if (stop_state != STOP_STATE_RUN || menu_get_ring_speed() <= 0)
        return 0;

    box_motion = STOP_BOX_STATE_STOP;   /* 两轮从停止开始，等按键 */
    (void)menu_take_key_press(KEY_1);   /* 丢掉进盲盒前残留的按键事件 */
    (void)menu_take_key_press(KEY_2);

    stop_state = STOP_STATE_BOX;
    stop_reason = STOP_REASON_NONE;
    diff_turn_set_motor(0, 0);   /* 两轮 0、舵机回中，并清掉循迹 PD 历史 */
    return 1;
}

/* 退出按键盲盒（主循环在 F5 后调用）：两轮停住回中，状态回 RUN，
 * 随后主循环用 menu_resume() 把 BOX 菜单页重新画出来。
 * 返回 1 = 确实从盲盒退出；0 = 当前不在盲盒。 */
uint8 stop_box_end(void)
{
    if (stop_state != STOP_STATE_BOX)
        return 0;

    box_motion = STOP_BOX_STATE_STOP;
    stop_state = STOP_STATE_RUN;
    brake_cnt = 0;
    stop_reason = STOP_REASON_NONE;
    stop_set_motor(0, 0);    /* 两轮 0；diff_turn_set_motor 同时把舵机回中 */
    return 1;
}

/* 盲盒期间每轮由 stop_update() 调用：只认 KEY_1 / KEY_2 的按下事件，
 * 有事件才重写电机，没事件时保持当前输出。 */
static void box_update(void)
{
    /* KEY_1：停止 → 正转；正在动（正转 / 反转）→ 停止。 */
    if (menu_take_key_press(KEY_1))
    {
        box_motion = (box_motion == STOP_BOX_STATE_STOP) ?
                     STOP_BOX_STATE_FORWARD : STOP_BOX_STATE_STOP;
        box_apply_motor();
    }

    /* KEY_2：立即反转；已在反转则保持反转。 */
    if (menu_take_key_press(KEY_2))
    {
        box_motion = STOP_BOX_STATE_REVERSE;
        box_apply_motor();
    }
}

/* 仅 RUN 接受停车请求，盲盒期间忽略出界和其他赛道事件。 */
uint8 stop_request(StopReason_t reason)
{
    int16 left_duty;
    int16 right_duty;

    if (stop_state != STOP_STATE_RUN)
        return 0;

    stop_reason = reason;
    stop_state  = STOP_STATE_BRAKE;
    brake_cnt   = 1;
    stop_brake_duty(&left_duty, &right_duty);
    stop_set_motor(left_duty, right_duty);
    return 1;
}

/* 当前停车原因的文字（PARK 页显示用）。 */
const char *stop_reason_name(void)
{
    switch (stop_reason)
    {
    case STOP_REASON_ZEBRA: return "ZEBRA";
    case STOP_REASON_OOB:   return "OOB";
    case STOP_REASON_NONE:  return "NONE";
    case STOP_REASON_OTHER: return "OTHER";
    default:                return "OTHER";
    }
}

/* stop_update — 停车状态机（循迹时每帧一次，菜单触发的盲盒期间由主循环独立调用）
 * 负责判据确认 / 重新武装 / 反拖后停车；
 * 任一判据成立后统一调 stop_request() 开始停车。
 * 盲盒（STOP_STATE_BOX）由菜单触发，不在这条停车链路里。 */
uint8 stop_update(void)
{
    if (stop_state == STOP_STATE_BOX)
    {
        box_update();
        return 1;
    }

    /* ---- 已经停稳：电机保持 0 ---- */
    if (stop_state == STOP_STATE_PARKED)
    {
        stop_set_motor(0, 0);
        return 1;
    }

    /* 触发帧已输出第 1 帧反拖。反拖期间不更新斑马线条数。 */
    if (stop_state == STOP_STATE_BRAKE)
    {
        if (brake_cnt < STOP_BRAKE_FRAMES)
        {
            int16 left_duty;
            int16 right_duty;

            stop_brake_duty(&left_duty, &right_duty);
            brake_cnt++;
            stop_set_motor(left_duty, right_duty);
        }
        else
        {
            /* 反拖完成：直接停稳（盲盒只从菜单触发，不再在停车后自动进入）。 */
            stop_state = STOP_STATE_PARKED;
            stop_set_motor(0, 0);   /* 退出反拖后同时回中。 */
        }
        return 1;
    }

    /* ---- 放行之后重新武装：触发条件得先连续干净 STOP_CLEAR_FRAMES 帧 ---- */
    if (!stop_armed)
    {
        if (!stop_zebra_flag && !stop_oob_flag)
        {
            if (clear_cnt < 255)
                clear_cnt++;
            if (clear_cnt >= STOP_CLEAR_FRAMES)
                stop_armed = 1;
        }
        else
        {
            clear_cnt = 0;
        }
    }

    /* ---- 出界优先判：连续 STOP_OOB_CONFIRM_FRAMES 帧命中才刹车 ----
     * 判据见 stop_scan_oob()：最下面 6 行黑像素 > 1100（22 原版 n>3 = 4 帧）。 */
    if (stop_oob_flag)
    {
        if (oob_confirm < 255)
            oob_confirm++;
    }
    else
    {
        oob_confirm = 0;            /* 出界条件断了，确认计数清零 */
    }

    if (stop_armed && oob_confirm >= STOP_OOB_CONFIRM_FRAMES)
    {
        stop_request(STOP_REASON_OOB);
        return 1;
    }

    if (stop_oob_flag) return 0;

    if (!stop_zebra_flag)
    {
        if (zebra_clear < 255)
            zebra_clear++;

        /* CPU1 已处理完离线首帧，下一帧开放状态切换。条数仍按原防抖计。 */
        if (zebra_inside && stop_zebra_count == 0)
            stop_launch_locked = 0;

        /* 连续这么多帧没判到，才算真的离开（中途抖一下不算离开） */
        if (zebra_clear >= STOP_CLEAR_FRAMES)
        {
            if (zebra_inside)           /* 刚离开一条斑马线 → 计入条数 */
            {
                /* 途经斑马线只计数，不在行驶中复位循线或校准陀螺仪。
                 * 停车后的 F5 放行已由主循环复位循线。 */
                zebra_inside = 0;
                if (stop_zebra_count < 255)
                    stop_zebra_count++;
            }
            zebra_confirm = 0;
        }
        return 0;
    }

    /* ---- RUN：本帧判到斑马线 ---- */
    zebra_clear = 0;
    if (stop_zebra_count == 0)
        stop_launch_locked = 1;

    if (!zebra_inside)                  /* 刚进这一条斑马线：确认计数从 0 起 */
    {
        zebra_inside  = 1;
        zebra_confirm = 0;
    }
    if (zebra_confirm < 255)
        zebra_confirm++;

    /* 确认够了，再看是不是"该停的那一条" */
/* ★ stop_armed：按 F5 放行后、车还压在同一条斑马线上的那几帧不能触发
     *   不然"放行 → 立刻重判 → 立刻重刹"，永远出不去。见 stop_release()。 */
    if (stop_armed &&
        zebra_confirm >= STOP_CONFIRM_FRAMES &&
        stop_zebra_count + 1 >= menu_zebra_stop_target())
    {
        /* 统一停车入口：记录斑马线原因，放行时据此做条数记账。 */
        return stop_request(STOP_REASON_ZEBRA);
    }

    return 0;                           /* 这一条是要放过去的，继续循迹 */
}

/* stop_scan_oob — 出界扫线（按 22 的 Out_Of_Track_Detect() 改）
 * 数图像最下面 STOP_OOB_ROWS 行（3 行 × 94 列 = 282 像素）里的黑像素，
 * 超过 STOP_OOB_BLACK_PIXELS（275）就置本帧出界标志。
 * ★ 判据和 22 一致：黑 = BLACK(0)（边线/背景），白 = WHITE(255)（赛道面）。
 * ★ 22 原版用的是 image_two_value[]；本工程用同一张 image_use（二值图），
 *   调用点仍在补线/搜线之前（trackline 的 phase1 之后）。 */
void stop_scan_oob(void)
{
    int16 row;
    int16 col;
    int16 row_last;
    int16 black_pixels = 0;

    /* 防呆：STOP_OOB_ROWS 超过图像高度时只数到第 0 行，不读负行号。 */
    row_last = (int16)(IMAGE_H - STOP_OOB_ROWS);
    if (row_last < 0) row_last = 0;

    for (row = IMAGE_H - 1; row >= row_last; row--)
    {
        for (col = 0; col < IMAGE_W; col++)
        {
            if (STOP_OOB_BLACK(row, col))
                black_pixels++;
        }
    }

    stop_oob_black_pixels = black_pixels;
    stop_oob_flag = (uint8)(black_pixels > STOP_OOB_BLACK_PIXELS);
}

/* stop_release — 放行（见 stop.h） */
void stop_release(void)
{
    /* 只有斑马线停的需要做"当前这条已处理"的记账；出界和其它原因不需要。 */
    uint8 was_zebra = (uint8)(stop_reason == STOP_REASON_ZEBRA);

    if (stop_state == STOP_STATE_BOX) return;

    /* ---- 1) 状态拉回 RUN，电机放开，PARK 页标记清掉 ---- */
    stop_state   = STOP_STATE_RUN;
    brake_cnt    = 0;
    box_motion   = STOP_BOX_STATE_STOP;
    stop_set_motor(0, 0);

    /* ---- 2) 锁住"重新触发"，等触发条件连续干净 STOP_CLEAR_FRAMES 帧 ---- */
    stop_armed = 0;
    clear_cnt  = 0;

    /* ---- 3) 从**斑马线**停下来的：把当前这条按"已经处理过"记账 ---- */
    if (was_zebra)
    {
        zebra_inside  = 1;
        zebra_confirm = 0;
        zebra_clear   = 0;
    }

    stop_reason = STOP_REASON_NONE;
    oob_confirm = 0;
}

uint8 stop_is_parked(void)
{
    return (uint8)(stop_state == STOP_STATE_PARKED);
}

/* stop_draw_zebra — 把本帧斑马线带的最上/最下一行画成两条青色横线 */
void stop_draw_zebra(void)
{
    float  scale_y = (float)IMAGE_DISPLAY_H / (float)IMAGE_H;
    uint16 y_disp;

    if (stop_zebra_row_bottom >= 0)
    {
        y_disp = (uint16)(stop_zebra_row_bottom * scale_y);
        if (y_disp < tft180_height_max)
            track_draw_image_row(y_disp, RGB565_CYAN);
    }

    if (stop_zebra_row_top >= 0)
    {
        y_disp = (uint16)(stop_zebra_row_top * scale_y);
        if (y_disp < tft180_height_max)
            track_draw_image_row(y_disp, RGB565_CYAN);
    }
}

/* 屏幕代码的归属（2026-09-25 两次调整后的最终样子） */
