/* stop.c
 * 标定参数、用法、与原参考实现的差异，全部写在 stop.h 里，改参数先看那里。 */
#include "stop.h"
/* ★ 跑过一条斑马线那一下要把循线状态机拉回"刚上电" */
#include "track.h"

/* ==================== 模块状态 ==================== */
StopState_t stop_state = STOP_STATE_RUN;

/* ==================== 出界保护（2026-09-25；2026-10-07 判据重做） ==================== */
uint8 stop_oob_flag       = 0;        /* 本帧 A 判据命中（锚点行全宽全黑） */
uint8 stop_oob_near_flag  = 0;        /* 本帧 B 判据命中（近场中央多行黑） */
int16 stop_oob_rows_black = 0;        /* 本帧近场窗口里"黑行"的行数（屏幕读数 o） */

/* ---- 放行 / 重新武装（斑马线停车和出界停车共用）---- */
static uint8 stop_armed    = 1;
static uint8 clear_cnt     = 0;

/* 这次停车是谁引起的：1 = 出界，0 = 斑马线。放行时要用它决定要不要做
 * "当前这条斑马线已经处理过"的记账，见 stop_release()。 */
uint8 stop_reason_oob = 0;
/* 出界证据连续命中的帧数
 * 的「出界保护」和 stop_update() 里数它的那一段）。 */
static uint8 oob_confirm     = 0;

uint8 stop_zebra_count      = 0;      /* 已经跑过去的斑马线条数（离开视野后 +1） */
int16 stop_zebra_rows       = 0;      /* 本帧判成斑马线的行数 */
int16 stop_zebra_row_top    = -1;     /* 本帧斑马线带的最上一行（-1 = 本帧没有） */
int16 stop_zebra_row_bottom = -1;     /* 最下一行 */
int16 stop_jump_max         = 0;      /* 本帧扫过的行里最大的跳变点数（标定用） */
uint8 stop_zebra_flag       = 0;      /* 本帧是否判到斑马线 */

/* ---- 模块内部状态（不对外） ---- */
static uint8 zebra_inside  = 0;       /* 现在是否"在斑马线中"（按条计数用） */
static uint8 zebra_confirm = 0;       /* 连续判到斑马线的帧数（防抖） */
static uint8 zebra_clear   = 0;       /* 连续没判到的帧数（判"已离开"） */
static uint8 brake_cnt     = 0;       /* 制动已经输出了几帧 */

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

/* stop_set_motor — 本模块所有电机输出的唯一出口。 */
static void stop_set_motor(int16 left_pwm, int16 right_pwm)
{
    if (!menu_motor_on())
        left_pwm = right_pwm = 0;

    diff_turn_set_motor(left_pwm, right_pwm);
}

/* stop_update — 停车状态机（每帧一次） */
uint8 stop_update(void)
{
    /* ---- 已经停稳：电机保持 0 ---- */
    if (stop_state == STOP_STATE_PARKED)
    {
        stop_set_motor(0, 0);
        return 1;
    }

    /* ---- 制动中：反拖 STOP_BRAKE_FRAMES 帧，然后进 PARKED ---- */
    if (stop_state == STOP_STATE_BRAKE)
    {
        if (brake_cnt < STOP_BRAKE_FRAMES)
        {
            brake_cnt++;
            stop_set_motor(STOP_BRAKE_DUTY, STOP_BRAKE_DUTY);
        }
        else
        {
            stop_set_motor(0, 0);
            stop_state = STOP_STATE_PARKED;
        }
        return 1;
    }

    /* ---- RUN：本帧没判到斑马线 ---- */
    /* ---- 放行之后重新武装：触发条件得先连续干净 STOP_CLEAR_FRAMES 帧 ---- */
    if (!stop_armed)
    {
        if (!stop_zebra_flag && !stop_oob_flag && !stop_oob_near_flag)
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

    /* ---- 出界优先判（A、B 两道都走 STOP_OOB_CONFIRM_FRAMES 帧确认）----
 * 治的是 A 撞十字横线的老毛病（见 stop.h 的「警告：A 与十字横线天然冲突」）。 */
    if (stop_oob_flag || stop_oob_near_flag)
    {
        if (oob_confirm < 255)
            oob_confirm++;
    }
    else
    {
        oob_confirm = 0;            /* 两个出界条件都断了，确认计数清零 */
    }

    if (stop_oob_flag || stop_oob_near_flag)
    {
        if (stop_armed && oob_confirm >= STOP_OOB_CONFIRM_FRAMES)
        {
            stop_state      = STOP_STATE_BRAKE;
            brake_cnt       = 1;
            stop_reason_oob = 1;
            stop_set_motor(STOP_BRAKE_DUTY, STOP_BRAKE_DUTY);   /* 确认够了才刹 */
            return 1;
        }

        return 0;               /* 确认还没够 / 刚放行没武装：这一帧什么都不做 */
    }

    if (!stop_zebra_flag)
    {
        if (zebra_clear < 255)
            zebra_clear++;

        /* 连续这么多帧没判到，才算真的离开（中途抖一下不算离开） */
        if (zebra_clear >= STOP_CLEAR_FRAMES)
        {
            if (zebra_inside)           /* 刚离开一条斑马线 → 计入条数 */
            {
                zebra_inside = 0;
                if (stop_zebra_count < 255)
                    stop_zebra_count++;

                /* ---- 跑过一条斑马线 = 循线状态机回到"刚上电"（2026-09-26）---- */
                track_reset();
                cross_reset_flags();
            }
            zebra_confirm = 0;
        }
        return 0;
    }

    /* ---- RUN：本帧判到斑马线 ---- */
    zebra_clear = 0;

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
        (uint8)(stop_zebra_count + 1) >= STOP_ZEBRA_TARGET)
    {
        stop_state      = STOP_STATE_BRAKE;
        brake_cnt       = 1;
        stop_reason_oob = 0;        /* 这次是斑马线停的，放行时要做条数记账 */
        stop_set_motor(STOP_BRAKE_DUTY, STOP_BRAKE_DUTY);  /* 本帧就刹 */
        return 1;
    }

    return 0;                           /* 这一条是要放过去的，继续循迹 */
}

/* stop_scan_oob — 出界扫线（判据和上车标定方法见 stop.h 那一节）
 * 中央窗口"连续 N 行全黑"，逐行要求**一个白点都不能有**，且是"从锚点行 */
void stop_scan_oob(void)
{
    const int16 start_row = SEARCH_START_ROW;
    const int16 mid_col   = IMAGE_W / 2;
    /* B 的行窗下界。锚点行离图底只有 16 行，默认窗宽 8 够不着 0，但万一有人
     * 把 STOP_OOB_NEAR_ROWS 调大，这里夹一下就不会读到负行号。 */
    int16 row_last;
    int16 col_l;
    int16 col_r;
    int16 row;
    int16 col;
    int16 black_pixels;                 /* 本行窗口里的黑像素数 */
    int16 black_rows;                   /* 本帧算出的"黑行"行数（= 读数 o） */
    int16 col_count;                    /* 窗口列数，2/3 判据要用 */
    uint8 start_row_black;              /* 锚点行本身是不是黑行 */

    /* ---- A：锚点行全宽全黑 ---- */
    stop_oob_flag = 1;
    for (col = 0; col < IMAGE_W; col++)
    {
        if (!STOP_OOB_BLACK(start_row, col))
        {
            stop_oob_flag = 0;          /* 这一行里有赛道面：没出界 */
            break;
        }
    }

    /* ---- B：近场中央多行黑 ---- */
    row_last = (int16)(start_row - (STOP_OOB_NEAR_ROWS - 1));
    if (row_last < 0)  row_last = 0;

    /* 窗口左右界。运行时夹一次，这样即便有人把 STOP_OOB_COL_HALF 调大到
     * 越过画面边界，也只是窗口变窄，不会读到越界的内存。 */
    col_l = (int16)(mid_col - STOP_OOB_COL_HALF);
    col_r = (int16)(mid_col + STOP_OOB_COL_HALF);
    if (col_l < 0)             col_l = 0;
    if (col_r > IMAGE_W - 1)   col_r = (int16)(IMAGE_W - 1);
    col_count = (int16)(col_r - col_l + 1);

    black_rows      = 0;
    start_row_black = 0;

    for (row = start_row; row >= row_last; row--)
    {
        black_pixels = 0;
        for (col = col_l; col <= col_r; col++)
        {
            if (STOP_OOB_BLACK(row, col))
                black_pixels++;
        }

/* 黑像素占窗口 2/3 以上算"黑行"。
         * 不写除法 —— 参考工程那边是 9 列里 ≥6（正好 2/3），口径一致。 */
        if (black_pixels * 3 >= col_count * 2)
        {
            black_rows++;
            if (row == start_row)
                start_row_black = 1;
        }
    }

    stop_oob_rows_black = black_rows;
    stop_oob_near_flag  = (uint8)(start_row_black && black_rows >= STOP_OOB_BLACK_ROWS);
}

/* stop_release — 放行（见 stop.h） */
void stop_release(void)
{
    uint8 was_oob = stop_reason_oob;

    /* ---- 1) 状态拉回 RUN，电机放开，PARK 页标记清掉 ---- */
    stop_state   = STOP_STATE_RUN;
    brake_cnt    = 0;
    stop_set_motor(0, 0);

    /* ---- 2) 锁住"重新触发"，等触发条件连续干净 STOP_CLEAR_FRAMES 帧 ---- */
    stop_armed = 0;
    clear_cnt  = 0;

    /* ---- 3) 从**斑马线**停下来的：把当前这条按"已经处理过"记账 ---- */
    if (!was_oob)
    {
        zebra_inside  = 1;
        zebra_confirm = 0;
        zebra_clear   = 0;
    }

    stop_reason_oob = 0;
    oob_confirm     = 0;
}

uint8 stop_is_parked(void)
{
    return (uint8)(stop_state == STOP_STATE_PARKED);
}

/* stop_draw_zebra — 把本帧斑马线带的最上/最下一行画成两条青色横线 */
void stop_draw_zebra(void)
{
    float  scale_y = (float)(CAMERA_HEIGHT / 2) / (float)IMAGE_H;
    uint16 y_disp;

    if (stop_zebra_row_bottom >= 0)
    {
        y_disp = (uint16)(stop_zebra_row_bottom * scale_y);
        if (y_disp < tft180_height_max)
            tft180_draw_line(0, y_disp, (uint16)(CAMERA_WIDTH / 2 - 1), y_disp, RGB565_CYAN);
    }

    if (stop_zebra_row_top >= 0)
    {
        y_disp = (uint16)(stop_zebra_row_top * scale_y);
        if (y_disp < tft180_height_max)
            tft180_draw_line(0, y_disp, (uint16)(CAMERA_WIDTH / 2 - 1), y_disp, RGB565_CYAN);
    }
}

/* 屏幕代码的归属（2026-09-25 两次调整后的最终样子） */
