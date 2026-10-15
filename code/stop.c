/*
 * stop.c
 *
 *  停车（斑马线）模块 —— 参考 22 届四轮摄像头校赛培训「停车.txt」
 *  标定参数、用法、与原参考实现的差异，全部写在 stop.h 里，改参数先看那里。
 *
 *  创建日期：2026年9月24日
 *  作者：22726
 */
#include "stop.h"
/* ★ 跑过一条斑马线那一下要把循线状态机拉回"刚上电"（见 stop_update() 里那句
 *   track_reset()），所以本模块现在要认识 track.h / search.h 的两个函数：
 *   track_reset() 和 cross_reset_flags()。track.h 自己已经 include 了 search.h，
 *   这里只写 track.h 一句就够。 */
#include "track.h"

/* ==================== 模块状态 ==================== */
StopState_t stop_state = STOP_STATE_RUN;

/* ==================== 出界保护（2026-09-25；2026-10-07 判据重做） ====================
 * 两道判据（A 锚点行全宽全黑 / B 近场中央多行黑）的来龙去脉、和参考工程的
 * 异同、上车标定方法，全写在 stop.h 那一节里，改参数先看那里。这里只记状态：
 *   stop_oob_flag      —— A 命中（锚点行全宽全黑）；
 *   stop_oob_near_flag —— B 命中（近场中央多行黑）。
 *   两个都只是"本帧有出界证据"：stop_update() 要它们**连续命中
 *   STOP_OOB_CONFIRM_FRAMES(10) 帧**（任一命中都算、断了就清零）才进制动。 */
uint8 stop_oob_flag       = 0;        /* 本帧 A 判据命中（锚点行全宽全黑） */
uint8 stop_oob_near_flag  = 0;        /* 本帧 B 判据命中（近场中央多行黑） */
int16 stop_oob_rows_black = 0;        /* 本帧近场窗口里"黑行"的行数（屏幕读数 o） */

/* ---- 放行 / 重新武装（斑马线停车和出界停车共用）----
 *
 * stop_armed = 1 才允许触发停车。按 F5 放行（stop_release）时清零，
 * 之后必须等触发条件**连续干净 STOP_CLEAR_FRAMES 帧**才重新置 1。
 *
 * 为什么必须有这道锁：车是按"判到停车特征"停下来的，所以停下那一刻特征还在
 * 眼前 —— 斑马线停车时车正压在斑马线上、出界停车时车还在界外。不锁的话
 * 放行的下一帧立刻又判到、立刻又刹车，F5 按多少次都出不去。
 *
 * clear_cnt 是"触发条件连续干净了多少帧"的计数器，两个触发条件（斑马线 +
 * 出界）都干净才累加 —— 只清一个条件不够，另一个还在的话照样会立刻重刹。 */
static uint8 stop_armed    = 1;
static uint8 clear_cnt     = 0;

/* 这次停车是谁引起的：1 = 出界，0 = 斑马线。放行时要用它决定要不要做
 * "当前这条斑马线已经处理过"的记账，见 stop_release()。 */
uint8 stop_reason_oob = 0;
/* 出界证据连续命中的帧数（**A、B 共用** —— 2026-10-11 起 A 也走它，见 stop.h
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

/* ================================================================
 *  stop_scan — 每帧扫一次二值图，判本帧有没有斑马线
 * ================================================================
 *  照搬参考实现的逐行判据，一行一行来：
 *    1) 本行从左往右数「黑 → 白白」跳变点（一个黑点 + 右边连续两个白点 =
 *       一条条纹的右边缘）；白点要连续两个，是为了挡掉 1 像素的噪点
 *       （与 cross_follow() 的边界扫线判据同一个写法）；
 *    2) jump 落在 (STOP_JUMP_MIN, STOP_JUMP_MAX] 里，这一行算斑马线行；
 *    3) 整帧的斑马线行数落在 (STOP_ROW_MIN, STOP_ROW_MAX) 里，本帧就算
 *       有斑马线（stop_zebra_flag = 1）。
 *  顺带把这一带的上下边界行号和最大 jump 记下来，给屏幕标定用。
 *
 *  ★ 只读 image_use（= track.c 的 binary_img），不写任何东西、不碰偏差。
 * ================================================================ */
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

/* stop_set_motor — 本模块所有电机输出的唯一出口。
 * ★ 仅图像模式（菜单顶层选的 dryrun，见 menu.h 的 menu_motor_on()）下把反拖压成 0：
 *   斑马线 / 出界的判据和状态照走（屏幕上照常看到 PARK），只是轮子不动。 */
static void stop_set_motor(int16 left_pwm, int16 right_pwm)
{
    if (!menu_motor_on())
        left_pwm = right_pwm = 0;

    diff_turn_set_motor(left_pwm, right_pwm);
}

/* ================================================================
 *  stop_update — 停车状态机（每帧一次）
 * ================================================================
 *  RUN 阶段（正常跑）：
 *    连续 STOP_CONFIRM_FRAMES 帧判到斑马线，再看这是第几条：
 *    已经跑过去 stop_zebra_count 条，眼前这条就是第 stop_zebra_count + 1 条；
 *      达到 STOP_ZEBRA_TARGET → 进 BRAKE（本帧立刻输出第一帧反拖）；
 *      没达到 → 继续循迹（"把这条放过去"），等它离开视野后计入条数。
 *    ★ 每跑过一条（stop_zebra_count 加一那一下）顺手把循线状态机拉回
 *      "刚上电"：track_reset() + cross_reset_flags()。见下面那一支的注释。
 *  BRAKE 阶段：反拖 STOP_BRAKE_FRAMES 帧 → PARKED。
 *  PARKED 阶段：电机恒 0，什么都不做，等 F5 放行（stop_release()）。
 *
 *  返回值：1 = 制动中 / 已停（cpu0_main 不要再输出循迹 PWM），0 = 正常跑。
 * ================================================================ */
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
    /* ---- 放行之后重新武装：触发条件得先连续干净 STOP_CLEAR_FRAMES 帧 ----
     * 见 stop_armed 的注释。两个触发条件（斑马线 + 出界）**都**干净才累加，
     * 只清一个不够 —— 另一个还在的话照样会立刻重刹。 */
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
     * 出界时车底下全是黑背景，斑马线判据那一行里读到的也是一堆黑（不可信），
     * 所以本帧只要有出界证据就直接返回，不再往下走斑马线那套逻辑。
     * 两道像素判据本身在 stop_scan_oob() 里都算好了；这里的计数对两条**一视同仁**：
     *   · 本帧 A 或 B 任一命中 → 都算"这一帧有出界证据"，计数 +1；
     *   · 两条都断了 → 计数清零（要的是**连续**：中间断一帧就从头数）。
     * 连续够 STOP_OOB_CONFIRM_FRAMES(10) 帧才真进制动。
     * ★ 2026-10-11 改之前是 A 单帧即刹、只有 B 数 3 帧；现在 A 也等这 10 帧 ——
     *   治的是 A 撞十字横线的老毛病（见 stop.h 的「警告：A 与十字横线天然冲突」）。 */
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

                /* ---- 跑过一条斑马线 = 循线状态机回到"刚上电"（2026-09-26）----
                 * 治的是斑马线把车带进 CROSS 之后**出不来**这件事：
                 *   · track.c 的十字判据里那道抑制只在"**本帧**判到斑马线"时生效
                 *     （见 track.c 的 TRACK_STATE_NORMAL 分支）—— 条纹一出视野就没有
                 *     保护了，残留的拐点立刻能把车推进 CROSS；
                 *   · 而本工程的 CROSS 只剩 cross_break_flag 一个出口，进去就出不来，
                 *     环岛又只能从 NORMAL 进 —— 车在 CROSS 里等于整车报废。
                 * 走到这一支正说明"这条斑马线已经**完全开出视野**了"（连续
                 * STOP_CLEAR_FRAMES 帧没判到），此刻是唯一能确定"斑马线这件事已经
                 * 过去"的时刻，所以就在这里把状态机清干净。
                 *
                 * 两件事缺一不可（口径和按 F5 放行那一支一致，见 cpu0_main.c）：
                 *   track_reset()        —— track_state 回 NORMAL + reset_ring_state()
                 *                           （conf_cnt / state_frame_cnt / left_follow_mode /
                 *                           left_lost_flag / right_lost_flag）+ 十字重入
                 *                           锁存归零，见 track.h；
                 *   cross_reset_flags()  —— search.c 那两个十字标志位（cross_flag /
                 *                           cross_break_flag）。它们**不是** track.c 里那个
                 *                           同名的文件级 static，光靠 track_reset() 清不到：
                 *                           残留的 cross_flag = 1 会让下一趟进路口的**第一帧**
                 *                           就被当成"已经出路口"，行为一次一个样。
                 *
                 * ★ 调用时机：stop_update() 排在 trackline() **之后**（cpu0_main.c），
                 *   所以这次重置从**下一帧**的 trackline() 开始生效，不会打断本帧已经
                 *   算完的偏差。
                 * ★ 无条件做，不看 track_state：正卡在 CROSS 里当然要拉回来，其余状态
                 *   也一起归位（口径就是"斑马线过去 = 重新开始"）。
                 *   副作用要知道：环岛进行中若判到一条斑马线并把它跑过去，环岛那几个
                 *   状态会被硬拉回 NORMAL，这一次环岛作废 —— 按需求要的就是这个无条件行为。
                 * ★ 重置会把 cross_reentry_lock 一起清 0（track_reset() 的既定动作），
                 *   所以下一帧 NORMAL 不再有"刚出十字"的保护；万一拐点还在，会立刻再进
                 *   CROSS。这时斑马线已经出视野、没有下一次机会来救 —— 现场若真观察到
                 *   这种反复，就把这条斑马线判据（STOP_* 那一组）先标定准。 */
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
    /* ★ stop_armed：按 F5 放行后、车还压在同一条斑马线上的那几帧不能触发，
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

/* ================================================================
 *  stop_scan_oob — 出界扫线（判据和上车标定方法见 stop.h 那一节）
 * ================================================================
 *  两道判据都算在这里，结果分别放两个标志：
 *
 *  【A】锚点行（SEARCH_START_ROW = 103，车头正下方那行）从头到尾 IMAGE_W 列
 *        全黑 → stop_oob_flag = 1。整行扫，没有窗口、没有门限。
 *
 *  【B】锚点行往上 STOP_OOB_NEAR_ROWS 行（103 ~ 96），每行只看正中
 *        ±STOP_OOB_COL_HALF 列：黑像素占到窗口宽度的 2/3 以上算一个"黑行"。
 *        黑行数记进 stop_oob_rows_black（屏幕读数 o）；够 STOP_OOB_BLACK_ROWS
 *        行、**且锚点行本身也是黑行**，才 stop_oob_near_flag = 1。
 *
 *  ★ 两个标志都只是"本帧有出界证据"，**这里不刹车**：要不要进制动由
 *    stop_update() 数够 STOP_OOB_CONFIRM_FRAMES(10) 连续帧决定（2026-10-11 起
 *    A、B 都要数，见 stop.h 的「出界保护」）。
 *
 *  ★ 和上一版（2026-09-25 ~ 2026-10-06）的区别：上一版只有一道判据 ——
 *    中央窗口"连续 N 行全黑"，逐行要求**一个白点都不能有**，且是"从锚点行
 *    往上连着数、断了就停"。现在换成参考工程那套：A 看整行不看窗口，B 允许
 *    每行有 1/3 是白的、数的是**总行数**而不是连续行数，并额外要求锚点行本身黑。
 *    换的理由和两边的对应关系写在 stop.h。
 *
 *  两种典型情况（标定时盯屏幕上的 o）：
 *    压过十字横线 → o 是横线在图上占的行数，一般 1~3
 *    真的出界     → o 到 8（近场整片全黑）
 *  门限取在两者中间。详细说明见 stop.h。
 * ================================================================ */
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

        /* 黑像素占窗口 2/3 以上算"黑行"。写成两边同乘 3 的整数比较，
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

/* ================================================================
 *  stop_release — 放行（见 stop.h）
 * ================================================================
 *  cpu0_main.c 在「已停车 + 按下 F5」时调用。斑马线停车和出界停车共用。
 * ================================================================ */
void stop_release(void)
{
    uint8 was_oob = stop_reason_oob;

    /* ---- 1) 状态拉回 RUN，电机放开，PARK 页标记清掉 ---- */
    stop_state   = STOP_STATE_RUN;
    brake_cnt    = 0;
    stop_set_motor(0, 0);

    /* ---- 2) 锁住"重新触发"，等触发条件连续干净 STOP_CLEAR_FRAMES 帧 ----
     * 车现在是**按着停车特征停下来**的，所以特征就在眼前：斑马线停车时车正压在
     * 斑马线上，出界停车时车还在界外。不锁的话放行的下一帧立刻又判到、又刹车，
     * F5 按多少次都出不去。锁存的解除在 stop_update() 开头。 */
    stop_armed = 0;
    clear_cnt  = 0;

    /* ---- 3) 从**斑马线**停下来的：把当前这条按"已经处理过"记账 ----
     * 车正压在斑马线上，而 stop_zebra_count 还没算上这一条（它要等这条离开
     * 视野才 +1）。不记账的话车一开出去就会被当成"新的一条"再数一遍，
     * 后面的斑马线序号整体错位 —— 本该放过的第一条会被判成该停的那条。
     * zebra_inside = 1 表示"还在这条上"，等真的驶离时照常 +1。
     *
     * ★ 出界的**不做**这一步：出界时车未必在斑马线上，平白置 zebra_inside
     *   会在驶离时凭空 +1，一样会让序号错位。 */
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

/* ================================================================
 *  stop_draw_zebra — 把本帧斑马线带的最上/最下一行画成两条青色横线
 * ================================================================
 *  2026-09-25 从 cpu0_main.c 搬回来的：其它屏幕代码（PARK 页、j/r/n/o 读数）
 *  按需求留在 cpu0_main.c 里一行一句，只有"画斑马线"这一件事回到本模块 ——
 *  它画的行号（stop_zebra_row_top / _bottom）本来就是本模块算出来的，
 *  跟着数据走更顺，也不用在 cpu0_main.c 里现算那个 1/2 缩放的换算式。
 *
 *  ★ 只画在**图像显示区 0~93** 内（CAMERA_WIDTH/2 - 1 = 93）：屏幕右边还有
 *    一列调试读数，横线画过去会盖掉它们。
 *  ★ 必须排在 trackline() 的画图之后调用，否则会被摄像头图像盖掉。
 *  ★ 每帧都要调（和 j/r/n/o 读数一样）—— 它不是"只画一次"的那种：斑马线带的
 *    上下边界每帧都在变，而且是画在图像上面的，图像每帧重画就会把它盖掉。
 * ================================================================ */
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

/* ----------------------------------------------------------------
 *  屏幕代码的归属（2026-09-25 两次调整后的最终样子）
 * ----------------------------------------------------------------
 *  这里原来有两个函数：
 *    stop_show_int_fixed() —— 固定宽度显示「标签 + 整数」，顺便抹掉上一次多写出来的位
 *    stop_draw_debug()     —— PARK 页 + 斑马线带上/下边界（青色横线）+ j/r/n/o 标定读数
 *
 *  现在拆成两处：
 *    · **j/r/n/o 标定读数、PARK 页** → 搬到了 user/cpu0_main.c，写成一行一句
 *      （按需求「除了菜单以外，所有屏幕上显示数据的函数都放进 cpu0_main.c」）：
 *        PARK 页            → 主循环「已停车」那一支里
 *        j/r/n/o 读数       → 主循环正常循迹那一支的末尾
 *    · **画斑马线带**       → 又搬回了本模块，就是下面的 stop_draw_zebra()。
 *      它画的行号（stop_zebra_row_top / _bottom）本来就是本模块算出来的，
 *      实现跟着数据走；cpu0_main.c 那边只剩一句 stop_draw_zebra(); 调用。
 *
 *  所以本模块的屏幕代码**只有画斑马线带这一处**，其余一概不碰屏幕。
 *
 *  ★ stop_reason_oob 因此从 static 改成了全局（stop.h 里有 extern）——
 *    PARK 页要靠它显示 "why: ZEBRA / OOB"。
 *  ★ 「PARK 页只画一次」的锁存 parked_drawn 也跟着搬到了 cpu0_main.c，
 *    stop_release() 里那句复位改由 cpu0_main.c 的放行分支负责。
 *  ★ 搬过去的 j/r/n/o 读数用「标签字符串后跟足量空格、再写数字」来抹残字
 *    （原来是 stop_show_int_fixed 里 blank 那一步干的活）：tft180_show_int()
 *    不补前导空格，数字从 3 位变 2 位时上一帧多写的那一位会留在屏幕上。
 *    那串空格是清位用的，不是排版，别当多余空格删掉。
 */
