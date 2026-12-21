/* track.c */

#include "zf_common_headfile.h"
#include "search.h"
#include "track.h"
#include "stop.h"
#include "imgtx.h"
#include <string.h>

/* ---- 全局变量 ---- */
float deviation;      /* 本帧交给控制侧的偏差（188 口径，正 = 偏右；对外一位小数） */

float deviation_bias; /* 本帧环岛偏置（NORMAL / CROSS 为 0，环岛按阶段取值） */



/* 环岛偏置本体（阶段及拐点补线偏置见 track.h）。 */
float ring_bias_detect;
float ring_bias_rise;
float ring_bias_in;
float ring_bias_found;
/* IN 外侧拐点已见后改用 inif，内侧边界丢失时再追加 inlost。 */
float ring_bias_inif;
float ring_bias_inlost;
/* riselst：ENTRY_LEFT_RISE 且本帧没找到左边界时，额外左偏
 * 配套改过状态机：RISE 丢左边界不再退回 DETECT（否则加的是 +detect 的右偏） */
float ring_bias_riselost;

/* 偏差时间滤波系数（devfilt，%）：上一帧占的比重；0 = 不做时间滤波。 */
float dev_filter_last_pct;

/* 旧 gap 参数仅保留存储兼容；DETECT → RISE 使用前瞻行真实宽度变化序列。 */
float ring_entry_gap_max;

/* 陀螺仪入环 / 出环（IMU660RA）：RISE 与 IN 出环角度独立累计。 */
float ring_gyro_rise_angle;                     /* 菜单 riang（度）：进入 RISE 后转过此角度就切 IN */
static float ring_gyro_rise_angle_deg = 0.0f;    /* RISE 起点以来的有符号净转角；判据取绝对值 */
float ring_gyro_exit_angle;                     /* 菜单 ring 子页的 rang（度）：累计到它就判出环找到；初值由 menu_init() 填 */
float  ring_gyro_angle_deg     = 0.0f;   /* 本次环岛已累计的角度（0~540）：从 IN 状态确认外侧拐点的当帧起算（补线锁存晚一帧） */
/* 待机时显示短窗净俯仰角，锁定后沿用触发窗口的起点直至坡道结束。 */
float gyro_angle_y_deg = 0.0f;
static int16  ring_gyro_bias          = 0;      /* 静止零偏（归一化前的原始值） */
static int16  ring_gyro_bias_y        = 0;      /* Y 轴静止零偏（原始计数） */
/* 四段实车坡道约 0.1 s 抬头 20° 以上，随后从峰顶下俯，再从谷底回升。
 * STM 每拍 10 ns。窗口按实际时间截取，24 个增量可覆盖 200 fps。 */
#define GYRO_Y_WINDOW_TICKS     12000000UL
#define GYRO_Y_WINDOW_SIZE            24U
#define GYRO_Y_RISE_DEG             15.0f
#define GYRO_Y_FALL_DEG             25.0f
#define GYRO_Y_REBOUND_DEG          15.0f
#define GYRO_Y_PHASE_TIMEOUT    45000000UL  /* 下俯、回升各最多等 450 ms */
#define GYRO_Y_HOLD_NORMAL_FRAMES 5U
#define GYRO_Y_SETTLE_TICKS     20000000UL  /* 吸收落地回弹，防止二次触发 */

typedef enum
{
    GYRO_Y_WATCH,
    GYRO_Y_WAIT_FALL,
    GYRO_Y_WAIT_REBOUND,
    GYRO_Y_SETTLE,
    GYRO_Y_HOLD_NORMAL
} GyroYPhase;

static GyroYPhase gyro_y_phase = GYRO_Y_WATCH;
static uint8 gyro_y_hold_left;
static uint32 gyro_y_phase_tick;
static float gyro_y_extreme;     /* 等下俯时跟踪峰值，等回升时跟踪谷值 */
static struct
{
    uint32 start_tick;
    float delta;
} gyro_y_window[GYRO_Y_WINDOW_SIZE];
static uint8 gyro_y_next;
static uint8 gyro_y_count;
static int8   ring_gyro_turn_sign     = 0;      /* 锁定的转向符号（±1），0 = 还没锁 */
static int8   ring_gyro_cand_sign     = 0;      /* 候选符号（连续同向才升级成锁定的） */
static uint8  ring_gyro_sign_frames   = 0U;     /* 候选符号连续同向的帧数 */
static uint8  ring_gyro_started       = 0U;     /* 0 = IN 尚未确认外侧拐点；1 = 已开始积分 */
static uint8  ring_gyro_bad_frames    = 0U;     /* 连续无效采样的帧数 */
static uint8  ring_gyro_ready         = 0U;     /* 1 = imu660ra_init() 自检通过 */
static uint8  ring_gyro_fallback_flag = 0U;     /* 1 = 本圈放弃陀螺仪、退回纯视觉（对外口是 ring_gyro_fallback()） */
static uint32 ring_gyro_last_tick     = 0U;     /* 上一帧的 system_getval()，用来算真实帧间隔 */
volatile int w;   /* 前瞻行真实双边界宽度（屏幕 wd 调试显示，CPU1 写 / CPU0 读） */
/* 陀螺仪采样 / 积分常数；现场通过 riang / rang 标定角度门槛。 */
#define RING_GYRO_MAX_TICK        10000000UL  /* 采样间隔上限（system_getval 是 10ns 一拍 ⇒ 0.1s） */
#define RING_GYRO_SIGN_MIN_DPS         25.0f  /* 判方向时的最小角速度：低于它不算"在转"，只是抖 */
#define RING_GYRO_DEAD_DPS              5.0f  /* 积分死区：直线段和抖动不计 */
#define RING_GYRO_SIGN_FRAMES            3U   /* 连续同向几帧才锁定转向符号 */
#define RING_GYRO_BAD_FRAMES             5U   /* 连续几帧采样无效就回退 */
#define RING_GYRO_ANGLE_MAX_DEG       540.0f  /* 累计量钳位上限（度）—— 一整圈半，再多也没意义 */
#define RING_GYRO_MIN_ON_DEG            1.0f  /* 菜单门槛小于它 = 关掉本功能（见 ring_gyro_decides()） */
/* 零偏上限（原始计数，164 ≈ 10°/s）：超了说明标定那一刻车在动，整份丢弃 */
#define RING_GYRO_BIAS_MAX_COUNTS      164

/* 起行（SEARCH_START_ROW = 51）的实时双边间距，单位为压缩图像素。
 * 目前只给屏幕诊断显示；RISE 接角边起点已改为固定 RING_RISE_START_OFFSET。 */
vint16 start_row_width = -1;
/* 本帧是不是环岛状态（1 = 是）：PD 系数、补线宽度看它；
 * 基速不看它，由 cpu0_main 按 DETECT / RISE 状态单独选 rspd。 */
uint8 track_in_ring = 0;

uint8 gray_img[IMAGE_H][IMAGE_W];
uint8 binary_img[IMAGE_H][IMAGE_W];

volatile TrackState_t track_state = TRACK_STATE_NORMAL;
volatile TrackRiseSteer_t track_rise_steer = TRACK_RISE_STEER_NONE;

/* 核间整帧交接寄存器（字段含义 / 发布顺序见 track.h）。 */
ipc_t ipc;

/* ---- 环岛状态机内部变量 ---- */
static uint16 state_frame_cnt = 0;       // 当前状态持续帧数
static uint8  conf_cnt = 0;              // 置信度累加器（0-255）
/* CROSS → DETECT、NORMAL / CROSS / DETECT → RISE、RISE → IN 的切换延后一帧生效。
 * 本帧只记录 pending，控制继续用旧状态；下一帧开头应用 pending，
 * 让 phase1 直接按新状态搜线，避免切换帧同帧跑两遍。 */
static TrackState_t pending_state = TRACK_STATE_NORMAL;
static uint8 pending_state_valid = 0;
static volatile int16 ring_entries_left = -1;   /* 负数不限，0 关闭新入口，不打断当前环岛 */
static volatile int16 cross_entries_left = -1;  /* CPU0 发车时设置，CPU1 进入 CROSS 时扣减 */
/* DETECT 入场静默期的剩余帧数（见 track.h 的 RING_DETECT_HOLD_FRAMES）
 * ★ fill_missing_bound() 跑在 CPU1，会读这个计数；CPU0 每帧在发 PHASE1 之前更新它。
 *   声明成 volatile，保证跨核读取不被编译器缓存。 */
static vuint8 ring_detect_hold_cnt = 0;
/* DETECT → RISE 的前瞻行宽度判据（2026-10-29）：
 * 每帧在前瞻行这一行上按起点搜索的黑白跳变判据取左右真实边界；
 * 任何一侧没有真实边界时宽度记 -1。
 * 切换顺序：-1 → 有真实双边 → 变窄 → 比本段最小值回升 ≥ RING_DETECT_WIDTH_RISE_MIN。
 * ★ 回升达到门槛的当帧就切 RISE，1~3 像素的回升当噪声忽略。
 * ★ 保底（2026-11-24）：本次 DETECT 里见过第一个 -1、中间出现过有效双边，
 *   再检测到 -1 也直接切 RISE，避免宽度序列凑不齐时一直卡在 DETECT。
 * ★ 跳过前置条件（2026-11-26）：没从 -1 开头也行 —— 有效双边先变窄、
 *   再从最小值回升到门槛（如 100 → 90 → 96），之后变为 -1 同样直接切 RISE；
 *   单纯"变窄 → -1"（100 → 90 → -1）不触发。 */
vint16 detect_dev_left_col  = -1;    /* 前瞻行左边界列（-1 = 本帧无真实边界） */
vint16 detect_dev_right_col = -1;    /* 前瞻行右边界列 */
vint16 detect_dev_width     = -1;    /* 前瞻行左右边界宽度（压缩像素，-1 = 无双边） */
static vint16 detect_width_prev = -1;/* 上一帧的有效宽度 */
static vint16 detect_width_min  = -1;/* 本段有效宽度的最小值（回升基准） */
static uint8  detect_width_armed = 0;/* 已见过序列开头的 -1 */
static uint8  detect_width_dropped = 0; /* 本段有效宽度里出现过变窄 */
static uint8  detect_width_rose = 0;    /* 未 armed 时变窄后又回升到门槛（等 -1 补触发） */
static int16  ref_right_pos = 0;         // 参考右边界位置（正常循迹时持续更新）
static int16  ref_left_pos = 0;          // 参考左边界位置

/* 逐行边界查找表 */
static int16 left_line[IMAGE_H];
static int16 right_line[IMAGE_H];
/* 含补线点的逐行表：flag==1 的真实点和 flag==2 的屏幕占位点都收。
 * 只给 DETECT 宽度计算用（真实循侧做锚点，补出的对侧点可以参与）。 */
static int16 left_any_line[IMAGE_H];
static int16 right_any_line[IMAGE_H];
uint8 right_lost_flag = 0;
uint8 left_lost_flag = 0;
/* 拐点检测结果（每帧由 detect_corner_by_edge() 刷新） */
static vuint8 left_fold_flag  = 0;        // 左边界环岛拐点（近端第一象限、远端第三象限）
static vuint8 right_fold_flag = 0;        // 右边界环岛拐点（近端第二象限、远端第四象限）
static vuint8 left_cross_flag = 0;        // 左侧检测到十字拐点
static vuint8 right_cross_flag = 0;        // 右侧检测到十字拐点
/* 整条已搜边上的拐点存在性（NORMAL 判环岛入口专用）：
 * 只回答"这条边上有没有任何 fold/cross 拐点"，搜索范围不限制在前瞻窗。
 * 用于在 NORMAL 看到环岛回折时，确认另一侧整条边干净。 */
static vuint8 left_any_corner_wide  = 0;
static vuint8 right_any_corner_wide = 0;
static vint16 left_corner_row  = 0;
static vint16 left_corner_col  = 0;
static vint16 right_corner_row = 0;
static vint16 right_corner_col = 0;

/* phase1（CPU1）量到的起行参考边界位罼 CPU0  NORMAL 分支更新 ref_*_pos */
static vint16 curr_left  = 0;
static vint16 curr_right = 0;
/* 十字重入锁存已取消（2026-10-17）：出 CROSS 后不再禁止连续进入 CROSS */
/* devfilt 的滤波记忆：NORMAL / CROSS / DETECT 静默期连续使用同一目标历史。 */
static float dev_filter_out = 0.0f;
static uint8 dev_filter_have = 0;

vuint8 left_follow_mode = 0;       // IN 外侧拐点已见锁存；不再切换单边循线
/* IN → FOUND 视觉出口（2026-10-29 加）：
 * 外侧拐点已见后，对侧（外侧）边界点数曾经归 0 的锁存。
 * 之后该侧点数恢复到 IN_FOUND_EDGE_COUNT 以上即可直接切 FOUND。
 * 左环看 R_edge_count，右环镜像看 L_edge_count；状态切换时清零。 */
static uint8 in_outer_zero_seen = 0;
/* FOUND 只在本帧最终搜线后更新一次，切换状态时整组复位。 */
static struct
{
    uint8 seen, lost, stable;
    int16 last_target_row;
    int16 row, center, width;
} found_exit;
/* 常规确认只累计同一处通过几何检查的外角，保底单独累计连续见角帧数。 */
static uint8 in_outer_corner_frames = 0;
static uint8 in_outer_seen_frames = 0;
static uint8 in_outer_corner_pending = 0;
static int16 in_outer_last_row = 0;
static int16 in_outer_last_col = 0;
/* DETECT / FOUND 的环岛补线仍用 track_width_for_row() 的标定宽度；
 * RISE 仍用固定半宽（38）合成中线；IN 2026-11-16 起改为双边寻线。 */
vuint8 left_ok;
vuint8 right_ok;
/* ---- 辅助函数：拐点检测与几何工具 ---- */

/* quadrant_of：向量落在第几象限（1~4；0 = 在轴上或零向量） */
static uint8 quadrant_of(int16 dx, int16 dy)
{
    if (dx > 0 && dy > 0) return 1;
    if (dx < 0 && dy > 0) return 2;
    if (dx < 0 && dy < 0) return 3;
    if (dx > 0 && dy < 0) return 4;
    return 0;
}

/* edge_vector_quadrant：边界数组上两点构成的向量落在第几象限 */
static uint8 edge_vector_quadrant(const void *edge, uint16 elem_size,
                                  uint16 start_index, uint16 end_index)
{
    const char *start = (const char *)edge + (uint32)start_index * elem_size;
    const char *end   = (const char *)edge + (uint32)end_index * elem_size;
    int16 start_row = *(const int16 *)start;
    int16 start_col = *(const int16 *)(start + sizeof(int16));
    int16 end_row   = *(const int16 *)end;
    int16 end_col   = *(const int16 *)(end + sizeof(int16));

    return quadrant_of(end_col - start_col, start_row - end_row);
}

/* 补线接缝处会跳变，不能把这种数组断点当拐点：要求逐点都是真实边界（flag==1）且相邻行列差 <= 1 */
static uint8 edge_window_is_continuous(const void *edge, uint16 elem_size,
                                       uint16 start_index, uint16 end_index)
{
    uint16 i;
    int16 prev_row;
    int16 prev_col;

    /* flag==2 是 NORMAL 逐行搜索的占位边界（供补线 / 偏置显示用），不算真实点 */
    if (*((const uint8 *)edge + (uint32)start_index * elem_size
          + sizeof(int16) * 2) != 1)
        return 0;

    prev_row = *(const int16 *)((const char *)edge
               + (uint32)start_index * elem_size);
    prev_col = *(const int16 *)((const char *)edge
               + (uint32)start_index * elem_size + sizeof(int16));

    for (i = start_index + 1; i <= end_index; i++)
    {
        const char *point = (const char *)edge + (uint32)i * elem_size;
        int16 row = *(const int16 *)point;
        int16 col = *(const int16 *)(point + sizeof(int16));
        int16 row_delta = row - prev_row;
        int16 col_delta = col - prev_col;

        if (*(const uint8 *)(point + sizeof(int16) * 2) != 1)
            return 0;

        if (row_delta < 0) row_delta = -row_delta;
        if (col_delta < 0) col_delta = -col_delta;
        if (row_delta > 1 || col_delta > 1)
            return 0;

        prev_row = row;
        prev_col = col;
    }

    return 1;
}

/* 对侧也按八邻域的搜线顺序取远端向量，不能把每行最后一点拼成一条假向量。
 * 两端允许在一个基础窗口内错行，起点只向远段偏移；边界末端可缩短窗口，
 * 但至少保留一半点数，覆盖远端少一两行、横向多点的情况。
 * 对侧短窗口若仍在坐标轴上，最多延长到四倍窗口；一旦出现非轴方向就停止，
 * 不能越过已经相反的远段再找另一处弯道。补线和断点不作否决。 */
static uint8 edge_far_matches_quadrant(const void *edge, uint16 elem_size,
                                       uint8 count, uint16 step,
                                       int16 near_row, int16 far_row,
                                       uint8 quadrant, uint8 recovered_reference)
{
    uint16 i;

    for (i = 0; i + 1 < count; i++)
    {
        uint16 end_index = i + step;
        const char *start = (const char *)edge + (uint32)i * elem_size;
        const char *end;
        int16 near_delta = *(const int16 *)start - near_row;
        int16 far_delta;
        int16 row_tolerance = CORNER_VECTOR_STEP;

        if (end_index >= count) end_index = count - 1;
        if (end_index - i < (step + 1) / 2)
            continue;
        end = (const char *)edge + (uint32)end_index * elem_size;
        far_delta = *(const int16 *)end - far_row;

        if (recovered_reference && i < CORNER_VECTOR_STEP)
            row_tolerance = CORNER_VECTOR_STEP * 4;
        if (near_delta < -row_tolerance || near_delta > row_tolerance ||
            far_delta < -row_tolerance || far_delta > row_tolerance)
            continue;
        /* 近端相反方向的窗口不能借错行容差混进远段。 */
        if ((far_row < near_row && near_delta > 0) ||
            (far_row > near_row && near_delta < 0))
            continue;
        for (;;)
        {
            uint8 other_quadrant;
            if (!edge_window_is_continuous(edge, elem_size, i, end_index))
                break;
            other_quadrant = edge_vector_quadrant(edge, elem_size, i, end_index);
            if (other_quadrant != 0)
            {
                if (other_quadrant == quadrant) return 1;
                break;
            }
            /* 三点可能全在同列/同行，象限 0 不能当成与远端不同向。 */
            if (end_index == count - 1 || end_index - i >= step * 4)
                break;
            end_index += step;
            if (end_index >= count) end_index = count - 1;
        }
    }

    return 0;
}

/* 水平远段必须整段同行；端点同行但中途上下摆动仍不是水平线。 */
static uint8 edge_window_is_horizontal(const void *edge, uint16 elem_size,
                                        uint16 start_index, uint16 end_index)
{
    uint16 i;
    const char *start = (const char *)edge + (uint32)start_index * elem_size;
    int16 row = *(const int16 *)start;

    for (i = start_index + 1; i <= end_index; i++)
    {
        const char *point = (const char *)edge + (uint32)i * elem_size;
        if (*(const int16 *)point != row)
            return 0;
    }
    return 1;
}

/* 压缩图的钩头远段可能只有横向退回，不能仅用象限比较对边。
 * 对边也在同一行附近横向退回时，才把它当作整条道路共同转弯。 */
static uint8 edge_far_matches_flat(const void *edge, uint16 elem_size,
                                   uint8 count, uint16 step,
                                   int16 row, uint8 side_right)
{
    uint16 i;
    for (i = 0; i + step < count; i++)
    {
        const char *start = (const char *)edge + (uint32)i * elem_size;
        const char *end = start + (uint32)step * elem_size;
        int16 start_row = *(const int16 *)start;
        int16 end_row = *(const int16 *)end;
        int16 dx = *(const int16 *)(end + sizeof(int16)) -
                   *(const int16 *)(start + sizeof(int16));
        if (abs(start_row - row) > CORNER_VECTOR_STEP ||
            end_row != start_row ||
            (side_right ? dx : -dx) < CORNER_VECTOR_STEP)
            continue;
        if (edge_window_is_continuous(edge, elem_size, i, (uint16)(i + step)) &&
            edge_window_is_horizontal(edge, elem_size, i, (uint16)(i + step)))
            return 1;
    }
    return 0;
}

/* corner_detect_min_row — 本帧拐点检测的最远行（行号越小越远）。
 * = 前瞻行 - CORNER_DETECT_AHEAD_ROWS（2026-10-29 起 15 行），夹到 0。
 * 最近端不设限，边界点数组从 SEARCH_START_ROW 开始，所以整段
 * [前瞻行-15, SEARCH_START_ROW] 都能检出拐点。
 * 前瞻行由 search_dev_servo_row() 按菜单 devrow 现算，所以 devrow 一改，
 * 拐点检测窗口就跟着变。 */
static int16 corner_detect_min_row(void)
{
    int16 row = (int16)(search_dev_servo_row() - CORNER_DETECT_AHEAD_ROWS);

    if (row < 0) row = 0;
    return row;
}

/* 长窗口只确认象限，短窗内也必须真的转向，避免把缓弯拼成角。
 * 上行十字还要求拐点偏离两臂端点连线，压掉一两像素的台阶。
 * step：形状判据使用的半步长；IN 传 CORNER_VECTOR_STEP_IN，其余传 CORNER_VECTOR_STEP。 */
static uint8 edge_corner_has_shape(const char *middle, uint16 elem_size, uint16 step)
{
    const char *near = middle - step * elem_size;
    const char *far = middle + step * elem_size;
    int near_dx = *(const int16 *)(middle + sizeof(int16)) - *(const int16 *)(near + sizeof(int16));
    int far_dx = *(const int16 *)(far + sizeof(int16)) - *(const int16 *)(middle + sizeof(int16));
    int near_up = *(const int16 *)near - *(const int16 *)middle;
    int far_up = *(const int16 *)middle - *(const int16 *)far;

    if (near_up < 2 || abs(far_dx) < 2) return 0;
    if (far_up > 0 && 2 * abs(near_dx * far_up - near_up * far_dx) < 3 * (near_up + far_up))
        return 0;
    return search_corner_has_turn(near_dx, near_up, far_dx, far_up);
}

/* NORMAL 的十字近角还要有向赛道外侧展开的远臂。仅凭短向量换象限，
 * 会把弯道边缘 1~2 像素的短台阶当成十字（如图传 seq 1142）。
 * 最多跟踪三个基础步长：只沿同一条连续实测边向远处走，不借用下行回折或补线。 */
#define NORMAL_CROSS_ARM_MIN_OUT  4  /* 94 x 60 图像横向像素 */
static uint8 normal_cross_has_outward_arm(const char *tip, uint16 elem_size,
                                         uint16 remaining, uint8 side_right)
{
    int16 tip_col = *(const int16 *)(tip + sizeof(int16));
    int16 prev_row = *(const int16 *)tip;
    int16 prev_col = tip_col;

    for (uint16 i = 1; i < remaining && i <= 3 * CORNER_VECTOR_STEP; i++)
    {
        const char *point = tip + (uint32)i * elem_size;
        int16 row = *(const int16 *)point;
        int16 col = *(const int16 *)(point + sizeof(int16));
        int16 outward = side_right ? col - tip_col : tip_col - col;

        if (*(const uint8 *)(point + sizeof(int16) * 2) != 1 ||
            row > prev_row || prev_row - row > 1 || abs(col - prev_col) > 1)
            break;
        if (outward >= NORMAL_CROSS_ARM_MIN_OUT)
            return 1;
        prev_row = row;
        prev_col = col;
    }
    return 0;
}

/* detect_edge_corner：左右共用同一判据，side_right 决定镜像象限。返回 1 环岛回折 / 2 十字 / 0 无拐点 */
static uint8 detect_edge_corner(const void *edge, uint16 elem_size, uint8 count,
                                const void *other_edge, uint16 other_elem_size,
                                uint8 other_count, uint8 side_right, uint8 whole_edge,
                                int16 *corner_row, int16 *corner_col)
{
    const LEFT_EDGE *recovered_edge;
    uint8 recovered_reference = 0;
    uint16 scale;
    uint16 step;
    uint16 start_index;
    uint16 middle_index;
    uint16 end_index;
    uint8 near_expected = side_right ? 2 : 1;
    uint8 fold_expected = side_right ? 4 : 3;
    uint8 cross_expected = side_right ? 1 : 2;
    uint8 cross_found = 0;
    uint16 cross_index = 0;
    int16 cross_row = 0;
    int16 cross_col = 0;
    int16 corner_min_row = corner_detect_min_row();
    /* 2026-11-22：IN 阶段专用口径——更短的检测步长、取消对侧反证。
     * 其余状态（NORMAL / DETECT / 十字入口检查）保持原判据不变。 */
    uint8 inside = (uint8)(track_state == TRACK_STATE_LEFT_INSIDE ||
                           track_state == TRACK_STATE_RIGHT_INSIDE);
    uint16 step_unit = inside ? CORNER_VECTOR_STEP_IN : CORNER_VECTOR_STEP;
    uint8 tracked_outer = (uint8)(left_follow_mode &&
        (((track_state == TRACK_STATE_LEFT_INSIDE) && side_right) ||
         ((track_state == TRACK_STATE_RIGHT_INSIDE) && !side_right)));
    /* IN 首次见角仍用普通前瞻门槛，保持陀螺仪起算时机。
     * 已见的外侧角须在整个搜线范围内继续检测：移出前瞻窗不等于消失，
     * 否则补线会在角仍可见时提前切成丢角后的双边收敛线。
     * 只放开当前 IN 的外侧；普通状态和内侧角仍用原来的行窗。 */
    if (tracked_outer)
        corner_min_row = Boundary_search_end;
    /* 整条边模式：NORMAL 判环岛入口时用，取消前瞻行下限，
     * 在已搜到的整条边上找拐点。 */
    if (whole_edge)
        corner_min_row = Boundary_search_end;

    /* IN 不用对侧反证，也就不需要取对侧参考边。 */
    if (!inside && other_count == 0)
    {
        other_count = search_corner_reference((uint8)!side_right, &recovered_edge);
        if (other_count != 0)
        {
            other_edge = recovered_edge;
            other_elem_size = sizeof(LEFT_EDGE);
            recovered_reference = 1;
        }
    }

    /* 近端和远端取同一个 step，两端窗口等长。
     * IN 用更短的 CORNER_VECTOR_STEP_IN 并跳过对侧反证（2026-11-22）；
     * 其余状态仍用 CORNER_VECTOR_STEP + 对侧反证。
     * 窗口可能只看到环岛钩头的上行：先暂存十字，继续找回折 */
    for (scale = 1; scale <= 4; scale++)
    {
        step = step_unit * scale;
        for (start_index = 0; start_index + step * 2 < count; start_index++)
        {
            const char *start;
            const char *middle;
            const char *end;
            int16 start_row;
            int16 middle_row;
            int16 end_row;
            uint8 near_quadrant;
            uint8 far_quadrant;
            uint8 other_quadrant;
            uint8 flat_fold;

            middle_index = start_index + step;
            end_index = middle_index + step;
            start = (const char *)edge + (uint32)start_index * elem_size;
            middle = (const char *)edge + (uint32)middle_index * elem_size;
            end = (const char *)edge + (uint32)end_index * elem_size;
            middle_row = *(const int16 *)middle;

            if (middle_row < corner_min_row)
                continue;
            near_quadrant = edge_vector_quadrant(edge, elem_size,
                                                 start_index, middle_index);
            far_quadrant = edge_vector_quadrant(edge, elem_size,
                                                middle_index, end_index);
            start_row = *(const int16 *)start;
            end_row = *(const int16 *)end;
            /* 水平钩头只接受远段所有采样点严格同行，不放宽到相差一行。
             * 仍须有真实的向上近段、至少 STEP 像素横向退回和完整连续窗口。
             * 仅用最短窗口识别，避免长窗口跨过两处弯道拼出假钩头。 */
            {
                int16 retreat = *(const int16 *)(end + sizeof(int16)) -
                                *(const int16 *)(middle + sizeof(int16));
                if (!side_right) retreat = (int16)-retreat;
                flat_fold = (uint8)(scale == 1 &&
                    start_row - middle_row >= 2 &&
                    end_row == middle_row &&
                    retreat >= step_unit &&
                    edge_window_is_horizontal(edge, elem_size, middle_index, end_index));
            }
            if (near_quadrant != near_expected ||
                (!flat_fold && far_quadrant != fold_expected && far_quadrant != cross_expected))
                continue;
            /* 先筛象限，通过之后才逐点查真实边界的连续性 */
            if (!edge_corner_has_shape(middle, elem_size, step_unit) ||
                !edge_window_is_continuous(edge, elem_size, start_index, end_index))
                continue;

            if (flat_fold)
            {
                if (cross_found &&
                    (middle_index > cross_index + step_unit * 2 ||
                     cross_index > middle_index + step_unit * 2))
                    continue;
                /* IN 不做对侧反证：对侧同向水平退回也直接认为本侧是回折角。 */
                if (!inside &&
                    edge_far_matches_flat(other_edge, other_elem_size, other_count,
                                          step, middle_row, side_right))
                    continue;
                *corner_row = middle_row;
                *corner_col = *(const int16 *)(middle + sizeof(int16));
                return 1;
            }
            /* IN 不做对侧反证（2026-11-22）：只看本侧几何，不再确认对侧是否同向转弯。 */
            if (!inside)
            {
                other_quadrant = search_opposite_far_quadrant(side_right, middle_row,
                                          *(const int16 *)(middle + sizeof(int16)), step);
                if (other_quadrant == far_quadrant)
                    continue;
                /* 当前图像同行没有可靠方向时，仍可用本遍已测到的连续真实边界。 */
                if (other_quadrant == 0 &&
                    edge_far_matches_quadrant(other_edge, other_elem_size, other_count,
                                              step, middle_row, end_row, far_quadrant,
                                              recovered_reference))
                    continue;
            }
            if (far_quadrant == fold_expected)
            {
                /* 近段保留至少两行的支撑；远段已由象限保证真实向下，
                 * 下行一行也符合回折，不能再用两行门槛排除。 */
                if (start_row - middle_row < 2)
                    continue;
                /* 同一钩头的长窗口可以覆盖十字候选；远处的另一处回折不能吞掉近处已测到的真十字 */
                if (cross_found &&
                    (middle_index > cross_index + step_unit * 2 ||
                     cross_index > middle_index + step_unit * 2))
                    continue;
                *corner_row = middle_row;
                *corner_col = *(const int16 *)(middle + sizeof(int16));
                return 1;
            }

            /* 已见的 IN 外侧角允许长窗口确认：压缩/平滑后的近水平远段
             * 可能在短窗口内同行，不能因此把仍可见的角当成消失。
             * 首次见角和其他状态的十字判据仍只用原窗口。 */
            if ((scale == 1 || tracked_outer) && !cross_found &&
                ((track_state != TRACK_STATE_NORMAL && !search_in_ring_probe()) ||
                 normal_cross_has_outward_arm(middle, elem_size,
                                              (uint16)(count - middle_index), side_right)))
            {
                cross_found = 1;
                cross_index = middle_index;
                cross_row = middle_row;
                cross_col = *(const int16 *)(middle + sizeof(int16));
            }
        }
    }

    if (cross_found)
    {
        *corner_row = cross_row;
        *corner_col = cross_col;
        return 2;
    }
    return 0;
}

/* NORMAL 的外侧复查也用于漏检入口，此时另一侧可能从未出现回折。 */
static uint8 normal_edge_has_corner(uint8 side_right)
{
    int16 row, col;
    if (side_right)
        return (uint8)(detect_edge_corner(R_edge, sizeof(RIGHT_EDGE), R_edge_count,
                                          L_edge, sizeof(LEFT_EDGE), L_edge_count,
                                          1, 1, &row, &col) != 0);
    return (uint8)(detect_edge_corner(L_edge, sizeof(LEFT_EDGE), L_edge_count,
                                      R_edge, sizeof(RIGHT_EDGE), R_edge_count,
                                      0, 1, &row, &col) != 0);
}

/* 真实边界点数（只数 flag==1）：屏幕占位点 flag=2 不算真实点。
 * 2026-10-26 按 "3.0 -111 副本" 恢复；原始 L_edge_count/R_edge_count 则
 * 包含占位点，用于所有"点数够不够"的原始计数判据。 */
static uint8 real_edge_count(const void *edge, uint16 elem_size, uint8 edge_count)
{
    uint16 i;
    uint8 count = 0;

    for (i = 0; i < edge_count; i++)
    {
        const uint8 *point = (const uint8 *)edge + (uint32)i * elem_size;
        if (*(point + sizeof(int16) * 2) == 1)
            count++;
    }
    return count;
}

/* detect_corner_by_edge：用真实边界检测拐点 */
void detect_corner_by_edge(void)
{
    uint8 corner_type;
    int16 corner_row;
    int16 corner_col;
    /* 2026-10-26：计数口径回到原始 L_edge_count / R_edge_count（含 NORMAL
     * 屏幕占位点）；拐点门槛和边界有效性仍用 real_edge_count() 只数 flag==1。 */
    uint8 left_real_count  = real_edge_count(L_edge, sizeof(LEFT_EDGE), L_edge_count);
    uint8 right_real_count = real_edge_count(R_edge, sizeof(RIGHT_EDGE), R_edge_count);

    left_any_corner_wide  = 0;
    right_any_corner_wide = 0;

    /* RISE 由独立爬线定位目标拐点；这里清空通用检测标志后直接返回。 */
    if (track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
        track_state == TRACK_STATE_ENTRY_RIGHT_RISE)
    {
        left_fold_flag = right_fold_flag = 0;
        left_cross_flag = right_cross_flag = 0;
        return;
    }

    left_fold_flag = 0;
    right_fold_flag = 0;
    left_cross_flag = 0;
    right_cross_flag = 0;

    if (left_real_count >= CORNER_VECTOR_MIN_PTS)
    {
        corner_type = detect_edge_corner(L_edge, sizeof(LEFT_EDGE), L_edge_count,
                                          R_edge, sizeof(RIGHT_EDGE), R_edge_count,
                                          0, 0, &corner_row, &corner_col);
        if (corner_type != 0)
        {
            left_fold_flag = (uint8)(corner_type == 1);
            left_cross_flag = (uint8)(corner_type == 2);
            left_corner_row = corner_row;
            left_corner_col = corner_col;
        }
    }

    if (right_real_count >= CORNER_VECTOR_MIN_PTS)
    {
        corner_type = detect_edge_corner(R_edge, sizeof(RIGHT_EDGE), R_edge_count,
                                          L_edge, sizeof(LEFT_EDGE), L_edge_count,
                                          1, 0, &corner_row, &corner_col);
        if (corner_type != 0)
        {
            right_fold_flag = (uint8)(corner_type == 1);
            right_cross_flag = (uint8)(corner_type == 2);
            right_corner_row = corner_row;
            right_corner_col = corner_col;
        }
    }

    /* NORMAL 判环岛入口：在**整条已搜边**上检查另一侧有没有任何拐点。
     * 入口判据用它确认"另一侧整条边干净"，避免只靠前瞻窗漏掉已经在图上、
     * 但不在窗口里的十字拐点。只给 NORMAL 用，不影响 DETECT/IN 的窗口口径。
     * 只有候选回折侧成立、且另一侧前瞻窗内已经干净时才做全边复查，
     * 普通帧不额外跑两次整条边扫描。 */
    if (track_state == TRACK_STATE_NORMAL)
    {
        if (left_fold_flag && !(right_fold_flag || right_cross_flag) &&
            right_real_count >= CORNER_VECTOR_MIN_PTS)
            right_any_corner_wide = normal_edge_has_corner(1);

        if (right_fold_flag && !(left_fold_flag || left_cross_flag) &&
            left_real_count >= CORNER_VECTOR_MIN_PTS)
            left_any_corner_wide = normal_edge_has_corner(0);
    }
}

/* 相邻真实行才代表完整边线；一行上横着绕出的真点和屏幕补点都不增加长度。 */
static uint8 longest_real_edge_run(const int16 *line)
{
    uint8 run = 0, longest = 0;
    for (int16 row = Boundary_search_end; row <= SEARCH_START_ROW; row++)
    {
        if (line[row] >= 0 && line[row] < IMAGE_W)
        {
            if (++run > longest) longest = run;
        }
        else run = 0;
    }
    return longest;
}

/* NORMAL 中先分流入环，再判断十字。双侧有角沿用原规则；单侧十字近角
 * 须有对侧缺边和可信远端出口，完整外侧直线旁的单角不能直接进十字。 */
static uint8 normal_cross_entry(void)
{
    uint8 left_corner  = (uint8)(left_fold_flag || left_cross_flag || left_any_corner_wide);
    uint8 right_corner = (uint8)(right_fold_flag || right_cross_flag || right_any_corner_wide);
    uint8 side;

    if (left_corner && right_corner) return 1;
    if (!(left_cross_flag || right_cross_flag)) return 0;

    side = (uint8)(right_cross_flag != 0);
    if (longest_real_edge_run(side ? left_line : right_line) >= CROSS_SINGLE_OTHER_MIN_ROWS)
        return 0;
    return search_cross_single_entry(side ? right_corner_row : left_corner_row,
                                     side ? right_corner_col : left_corner_col, side);
}

/* 在两段向量的公共点画 5x5 色块：环岛绿色，十字品红色 */
static void draw_corner_marker(int16 row, int16 col, uint16 color)
{
    int16 center_x = (int16)((int32)col * IMAGE_DISPLAY_W / IMAGE_W);
    int16 center_y = (int16)((int32)row * IMAGE_DISPLAY_H / IMAGE_H);
    int8 dx;
    int8 dy;

    for (dy = -2; dy <= 2; dy++)
    {
        for (dx = -2; dx <= 2; dx++)
        {
            int16 x = center_x + dx;
            int16 y = center_y + dy;
            if (x >= 0 && x < (int16)tft180_width_max &&
                y >= 0 && y < (int16)tft180_height_max)
                track_draw_point((uint16)x, (uint16)y, color);
        }
    }
}

static void draw_detected_corners(void)
{
    /* FOUND 内侧只显示独立退出目标；DETECT 正常显示普通拐点：
     * 十字 = 品红，环岛回折 = 绿（不再画独立的黄色尖点）。 */
    uint8 draw_left = (uint8)(track_state != TRACK_STATE_EXIT_LEFT_FOUND);
    uint8 draw_right = (uint8)(track_state != TRACK_STATE_EXIT_RIGHT_FOUND);

    if(draw_left && left_cross_flag == 1)
    {
        draw_corner_marker(left_corner_row, left_corner_col,RGB565_MAGENTA);
    }
    if(draw_left && left_fold_flag == 1)
    {
        draw_corner_marker(left_corner_row, left_corner_col,RGB565_GREEN);
    }
    if(draw_right && right_cross_flag == 1)
    {
        draw_corner_marker(right_corner_row, right_corner_col, RGB565_MAGENTA);
    }

    if(draw_right && right_fold_flag == 1)
    {
        draw_corner_marker(right_corner_row, right_corner_col, RGB565_GREEN);
    }
}

/* build_row_arrays：把 L_edge[] / R_edge[] 展平成逐行查找表 */
static void build_row_arrays(void)
{
    uint16 row;
    uint8 i;

    for (row = 0; row < IMAGE_H; row++)
    {
        left_line[row]  = -1;
        right_line[row] = -1;
        left_any_line[row]  = -1;
        right_any_line[row] = -1;
    }

    /* left_line/right_line 只认真实扫描点（flag==1）：flag==2 是 NORMAL 单侧
     * 缺线时补在图像边缘的占位点，放进这两个表会让 start_row_gap / 参考边界
     * 位置读到假的"图像边缘边线"（2026-10-17 修）。
     * left_any_line/right_any_line 额外收 flag==2，只给 DETECT 宽度计算用：
     * 那儿允许"真实循侧 + 补出的对侧点"配对。 */
    for (i = 0; i < L_edge_count; i++)
    {
        if (L_edge[i].flag != 0 && L_edge[i].row >= 0 && L_edge[i].row < IMAGE_H)
        {
            left_any_line[L_edge[i].row] = L_edge[i].col;
            if (L_edge[i].flag == 1)
                left_line[L_edge[i].row] = L_edge[i].col;
        }
    }
    for (i = 0; i < R_edge_count; i++)
    {
        if (R_edge[i].flag != 0 && R_edge[i].row >= 0 && R_edge[i].row < IMAGE_H)
        {
            right_any_line[R_edge[i].row] = R_edge[i].col;
            if (R_edge[i].flag == 1)
                right_line[R_edge[i].row] = R_edge[i].col;
        }
    }
}

/* 环岛入口的对侧须有足够长的真实边线；允许透视倾斜，不允许普通大弯。
 * 判据用 94x60 处理像素。留出少量超差行，避免单个噪点否决入环。 */
#define RING_ENTRY_OUTER_MIN_ROWS    24
#define RING_ENTRY_OUTER_MAX_OFFSET   5
#define RING_ENTRY_OUTER_BEND_ROWS    4

static uint8 ring_entry_outer_is_straight(const int16 *line)
{
    int16 row;
    int32 count = 0;
    int32 sum_row = 0;
    int32 sum_col = 0;
    int32 sum_row_sq = 0;
    int32 sum_row_col = 0;
    int32 denom, slope_num, intercept_num, limit;
    uint8 bend_rows = 0;

    /* 逐行表只收补线前的 flag==1 点：屏幕占位点不能用来证明外侧是直线。 */
    for (row = Boundary_search_end; row <= SEARCH_START_ROW; row++)
    {
        int16 col = line[row];
        if (col < 0 || col >= IMAGE_W) continue;
        count++;
        sum_row += row;
        sum_col += col;
        sum_row_sq += row * row;
        sum_row_col += row * col;
    }
    if (count < RING_ENTRY_OUTER_MIN_ROWS) return 0;

    /* 最小二乘拟合 col = a * row + b；保留公共分母，直接比较残差，不做除法。 */
    denom = count * sum_row_sq - sum_row * sum_row;
    slope_num = count * sum_row_col - sum_row * sum_col;
    intercept_num = sum_row_sq * sum_col - sum_row * sum_row_col;
    limit = denom * RING_ENTRY_OUTER_MAX_OFFSET;
    for (row = Boundary_search_end; row <= SEARCH_START_ROW; row++)
    {
        int16 col = line[row];
        if (col < 0 || col >= IMAGE_W) continue;
        if (abs(denom * col - slope_num * row - intercept_num) > limit &&
            ++bend_rows >= RING_ENTRY_OUTER_BEND_ROWS)
            return 0;
    }
    return 1;
}

/* 转弯进环的内侧尖部可能缓慢上行，短窗口会读成十字或漏掉。
 * NORMAL 和 CROSS 原图探测共用此判据。 */
#define TURN_RING_ARM_STEPS         8
#define TURN_RING_OUTER_MIN_ROWS   32
#define TURN_RING_ISLAND_ROWS       3
#define TURN_RING_ISLAND_WHITE      5
#define TURN_RING_ISLAND_BLACK      4

static uint8 turn_ring_tip(const void *edge, uint16 elem_size, uint8 count,
                           uint8 side_right, int16 *tip_row, int16 *tip_col)
{
    int16 min_row = corner_detect_min_row();
    int inward = side_right ? -1 : 1;
    uint8 found = 0;

    for (uint16 i = TURN_RING_ARM_STEPS; i + TURN_RING_ARM_STEPS < count; i++)
    {
        const char *tip = (const char *)edge + i * elem_size;
        const char *near = tip - TURN_RING_ARM_STEPS * elem_size;
        const char *far = tip + TURN_RING_ARM_STEPS * elem_size;
        int16 row = *(const int16 *)tip, col = *(const int16 *)(tip + sizeof(int16));
        int near_up = *(const int16 *)near - row, far_up = row - *(const int16 *)far;
        int near_in = inward * (col - *(const int16 *)(near + sizeof(int16)));
        int far_out = inward * (col - *(const int16 *)(far + sizeof(int16)));

        /* 先向车道内突出，随后以横向退回为主。允许浅上行和台阶，
         * 但不允许两臂都只是同一行上的横向绕行。 */
        if (row < min_row || near_up < 4 || near_in < 4 || near_in > 2 * near_up ||
            far_out < 7 || far_up < -1 || 2 * far_up > far_out ||
            !edge_window_is_continuous(edge, elem_size,
                (uint16)(i - TURN_RING_ARM_STEPS), (uint16)(i + TURN_RING_ARM_STEPS)))
            continue;
        if (!found || inward * (col - *tip_col) > 0)
        {
            *tip_row = row;
            *tip_col = col;
            found = 1;
        }
    }
    return found;
}

/* 归一坐标从外侧向环侧增加。分流必须在原图上呈现为连续数行
 * 白-黑-白，并在尖部之前接回同一片白区；单侧路肩/一行噪点不算岛。 */
static uint8 turn_ring_white(uint8 side_right, int16 row, int16 col)
{
    return (uint8)(image_use[row][side_right ? col : IMAGE_W - 1 - col] == WHITE);
}

static uint8 turn_ring_has_island(const int16 *outer_line, uint8 side_right, int16 tip_row)
{
    int16 common_first = 0, common_last = 0, split_bottom = 0;
    uint8 stable = 0;

    for (int16 row = (int16)(tip_row - 2); row >= Boundary_search_end; row--)
    {
        int16 outer = outer_line[row];
        int16 first, last, col;
        if (outer < 0 || outer >= IMAGE_W) { stable = 0; continue; }
        if (!side_right) outer = (int16)(IMAGE_W - 1 - outer);
        col = outer;
        while (col < IMAGE_W && turn_ring_white(side_right, row, col)) col++;
        first = col;
        while (col < IMAGE_W && !turn_ring_white(side_right, row, col)) col++;
        last = (int16)(col - 1);
        while (col < IMAGE_W && turn_ring_white(side_right, row, col)) col++;
        if (first - outer < TURN_RING_ISLAND_WHITE || last - first + 1 < TURN_RING_ISLAND_BLACK ||
            col - last - 1 < TURN_RING_ISLAND_WHITE)
        { stable = 0; continue; }

        if (stable && (first > common_last - 1 || last < common_first + 1)) stable = 0;
        if (!stable)
        {
            common_first = first;
            common_last = last;
            split_bottom = row;
        }
        else
        {
            if (first > common_first) common_first = first;
            if (last < common_last) common_last = last;
        }
        if (++stable == TURN_RING_ISLAND_ROWS)
        {
            for (int16 bridge = (int16)(split_bottom + 1); bridge < tip_row - 1; bridge++)
            {
                for (col = (int16)(common_first - 2); col <= common_last + 2; col++)
                    if (!turn_ring_white(side_right, bridge, col)) break;
                if (col > common_last + 2) return 1;
            }
        }
    }
    return 0;
}

/* 远处斑马线在 94×60 图中只剩几像素宽。提前找相邻短条纹，
 * 屏蔽 NORMAL 的环岛/十字入口及 CROSS 转环，停车由近端 stop_scan() 确认。 */
#define ZEBRA_PREVIEW_ROW_FIRST      8
#define ZEBRA_PREVIEW_ROW_LAST      49
#define ZEBRA_PREVIEW_COL_FIRST     7
#define ZEBRA_PREVIEW_COL_LAST     86
#define ZEBRA_PREVIEW_BLACK_MIN     2
#define ZEBRA_PREVIEW_BLACK_MAX     6
#define ZEBRA_PREVIEW_WHITE_MAX     4
#define ZEBRA_PREVIEW_CONFIRM_GAP   4
#define ZEBRA_PREVIEW_HOLD_FRAMES  10

static uint8 zebra_preview_recent;
static uint8 zebra_preview_hold;

static uint8 zebra_preview_has_stripes(void)
{
    for (int16 row = ZEBRA_PREVIEW_ROW_FIRST; row <= ZEBRA_PREVIEW_ROW_LAST; row++)
    {
        int16 previous_end = -1;   /* 上一条短黑纹之后的第一个白点 */
        int16 col = ZEBRA_PREVIEW_COL_FIRST;
        while (col <= ZEBRA_PREVIEW_COL_LAST)
        {
            if (!STOP_BLACK(row, col) || !STOP_WHITE(row, col - 1))
            {
                col++;
                continue;
            }

            int16 start = col;
            do { col++; } while (col <= ZEBRA_PREVIEW_COL_LAST && STOP_BLACK(row, col));
            int16 width = (int16)(col - start);
            if (col <= ZEBRA_PREVIEW_COL_LAST && STOP_WHITE(row, col) &&
                width >= ZEBRA_PREVIEW_BLACK_MIN && width <= ZEBRA_PREVIEW_BLACK_MAX)
            {
                if (previous_end >= 0 && start - previous_end <= ZEBRA_PREVIEW_WHITE_MAX)
                    return 1;
                previous_end = col;
            }
            else
                previous_end = -1;
        }
    }
    return 0;
}

static uint8 normal_zebra_blocks_entry(void)
{
    /* 发车保护包含首条离线首帧，不把条纹预判的 10 帧延时带到下一帧。 */
    if (stop_launch_locked)
    {
        zebra_preview_recent = 0;
        zebra_preview_hold = 0;
        return 1;
    }
    if (zebra_preview_hold) zebra_preview_hold--;
    if (stop_zebra_flag)
    {
        zebra_preview_hold = ZEBRA_PREVIEW_HOLD_FRAMES;
        zebra_preview_recent = 0;
    }
    else if (zebra_preview_has_stripes())
    {
        /* 除 track_reset() 预开的首帧外，需两次命中，避免十字处的单帧噪点挡住入口。 */
        if (zebra_preview_recent) zebra_preview_hold = ZEBRA_PREVIEW_HOLD_FRAMES;
        zebra_preview_recent = ZEBRA_PREVIEW_CONFIRM_GAP;
    }
    else if (zebra_preview_recent)
        zebra_preview_recent--;

    return (uint8)(zebra_preview_hold != 0);
}

// 环岛拐点附近出现斑马线式黑白横条时，拐点是横条切断边线造成的，
// 不能作为 NORMAL → 环岛入口的依据。只检查拐点下方几行，不影响普通弯道。
#define RING_ZEBRA_ROW_SPAN   6   // 拐点下方检查行数（94×60 处理行）
#define RING_ZEBRA_JUMP_MIN   3   // 单行黑→白白跳变数下限
#define RING_ZEBRA_HIT_ROWS   2   // 命中行数下限

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       判断环岛拐点下方是否紧邻斑马线横条
// 参数说明       corner_row      拐点所在处理行号
// 返回参数       uint8           1 = 是斑马线横条，0 = 否
// 使用示例       turn_ring_entry() / NORMAL 的环岛入口判据中调用
// 备注信息       2026-12-16：斑马线横条会把边线切断成拐点；拐点下方 6 行内
//                有两行以上黑→白白跳变 >= 3 次时，不把该拐点当作环岛入口。
//-------------------------------------------------------------------------------------------------------------------
static uint8 ring_corner_has_zebra(int16 corner_row)
{
    int16 row;
    int16 first_row;
    int16 last_row;
    uint8 hit_rows = 0;

    if (image_use == NULL || corner_row < 0 || corner_row >= IMAGE_H)
        return 0;

    first_row = (int16)(corner_row + 1);
    last_row = (int16)(corner_row + RING_ZEBRA_ROW_SPAN);
    if (first_row >= IMAGE_H)
        return 0;
    if (last_row >= IMAGE_H)
        last_row = (int16)(IMAGE_H - 1);

    for (row = first_row; row <= last_row; row++)
    {
        int16 jump = 0;
        for (int16 col = STOP_X_MIN; col <= STOP_X_MAX - 2; col++)
        {
            if (STOP_BLACK(row, col) &&
                STOP_WHITE(row, col + 1) &&
                STOP_WHITE(row, col + 2))
                jump++;
        }
        if (jump >= RING_ZEBRA_JUMP_MIN)
        {
            hit_rows++;
            if (hit_rows >= RING_ZEBRA_HIT_ROWS)
                return 1;
        }
    }
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介       NORMAL 和 CROSS 原图探测共用的转向进环判定
// 参数说明       side_right      0 = 左环，1 = 右环
// 返回参数       uint8           1 = 判定为环岛入口，0 = 否
// 使用示例       NORMAL 直接判定，CROSS 需先确认环侧连续开口
// 备注信息       2026-12-16：目标拐点下方紧邻斑马线横条时，不判定为环岛入口，
//                避免发车初段斑马线造成的拐点误切环岛状态。
//-------------------------------------------------------------------------------------------------------------------
static uint8 turn_ring_entry(uint8 side_right)
{
    const int16 *outer = side_right ? left_line : right_line;
    const void *inner_edge = side_right ? (const void *)R_edge : (const void *)L_edge;
    uint16 inner_size = side_right ? sizeof(RIGHT_EDGE) : sizeof(LEFT_EDGE);
    uint8 inner_count = side_right ? R_edge_count : L_edge_count;
    int16 row, col;

    if (image_use == NULL || inner_count > RING_DETECT_FOLD_EDGE_MAX ||
        (side_right ? (left_fold_flag || left_cross_flag) : (right_fold_flag || right_cross_flag)) ||
        longest_real_edge_run(outer) < TURN_RING_OUTER_MIN_ROWS ||
        !turn_ring_tip(inner_edge, inner_size, inner_count, side_right, &row, &col) ||
        row < Boundary_search_end + 3 || row > SEARCH_START_ROW - 3)
        return 0;

    for (int16 sample = (int16)(row - 3); sample <= row + 3; sample++)
        if (outer[sample] < 0 || outer[sample] >= IMAGE_W) return 0;
    if (!ring_entry_outer_is_straight(outer) ||
        !turn_ring_has_island(outer, side_right, row) ||
        ring_corner_has_zebra(row) ||
        normal_edge_has_corner((uint8)!side_right))
        return 0;

    /* CROSS 只取判定结果，本帧仍按十字循线和显示。 */
    if (search_in_ring_probe()) return 1;

    /* 像十字的内角也归入环岛标记（屏幕和图传继续用原来的绿色）。 */
    if (side_right)
    {
        right_fold_flag = 1;
        right_cross_flag = 0;
        right_corner_row = row;
        right_corner_col = col;
    }
    else
    {
        left_fold_flag = 1;
        left_cross_flag = 0;
        left_corner_row = row;
        left_corner_col = col;
    }
    return 1;
}

/* is_edge_valid：判断某侧边界是否有效 */
static uint8 is_edge_valid(uint8 findflag, uint16 edge_count)
{
    return (findflag && edge_count >= 8);
}

/* get_ref_bound_pos：取靠近车体（图像最底部）的边界列坐标 */
static int16 get_ref_bound_pos(uint8 side)
{
    int16 row;
    for (row = IMAGE_H - 1; row >= 0; row--)
    {
        if (side == 0 && left_line[row] != -1)
            return left_line[row];
        if (side == 1 && right_line[row] != -1)
            return right_line[row];
    }
    return -1;
}

static int16 detect_width_from_sides(int16 row, uint8 right_ring);

/* start_row_gap：起始行附近左右边界的实时间距（处理像素；-1 = 取不到双边）。
 * 往上找的行数必须留上限：越往高走透视越窄，量到的宽度就不是入环判据要的口径 */
static int16 start_row_gap(void)
{
    int16 row;
    uint16 i;

    /* RISE 的点表可能来自临时黑边，不能把人工边框/合成线量成真实宽度。
     * search_track_edges() 已恢复原图，从原图黑白跳变直接量，且不更改寻线起点。 */
    if (track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
        track_state == TRACK_STATE_ENTRY_RIGHT_RISE)
    {
        for (row = SEARCH_START_ROW;
             row >= SEARCH_START_ROW - RING_ENTRY_GAP_ROW_SPAN;
             row--)
        {
            int16 l, r;
            if (search_row_real_bounds(row, &l, &r))
                return (int16)(r - l);
        }
        return -1;
    }

    /* DETECT：左圆环用真实左边界 + 补出右边界；右圆环镜像。 */
    if (track_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
        track_state == TRACK_STATE_ENTRY_RIGHT_DETECT)
    {
        int16 found = detect_width_from_sides((int16)SEARCH_START_ROW,
                        (uint8)(track_state == TRACK_STATE_ENTRY_RIGHT_DETECT));
        if (found > 0) return found;

        /* 2026-11-16：DETECT 单边搜线时入口侧可能没有点表，配对宽度会失败。
         * 这里再从原图黑白跳变直接量一次真实双边，量不到再走下面的通用回退。 */
        for (row = SEARCH_START_ROW;
             row >= SEARCH_START_ROW - RING_ENTRY_GAP_ROW_SPAN;
             row--)
        {
            int16 l, r;
            if (search_row_real_bounds(row, &l, &r))
                return (int16)(r - l);
        }
    }

    for (row = SEARCH_START_ROW;
         row >= SEARCH_START_ROW - RING_ENTRY_GAP_ROW_SPAN;
         row--)
    {
        int16 left_col = -1;
        int16 right_col = -1;

        for (i = 0; i < L_edge_count; i++)
        {
            if (L_edge[i].flag == 1 && L_edge[i].row == row)
                left_col = L_edge[i].col;
        }
        for (i = 0; i < R_edge_count; i++)
        {
            if (R_edge[i].flag == 1 && R_edge[i].row == row)
                right_col = R_edge[i].col;
        }
        if (left_col != -1 && right_col != -1)
            return (int16)(right_col - left_col);
    }

    return -1;
}

/* 环岛宽度：DETECT / FOUND 内侧补边查标定表；
 * RISE 用固定半宽（38）；IN 2026-11-16 起改为双边寻线。 */

/* confidence_add —— 置信度累加器（带衰减） */
static void confidence_add(uint8 condition)
{
    if (condition)
    {
        if (conf_cnt < 200) conf_cnt++;
    }
    else
    {
        if (conf_cnt > 0) conf_cnt--;
    }
}

/* detect_lookahead_width — 在前瞻行这一行上取左右真实边界。
 * 直接复用八邻域起点搜索的 find_edge_seed_from_col()：从本车道近端基准列
 * 向两侧找黑白跳变，并检查连续黑/竖直支撑。两边都找到才有效；否则记 -1。
 * 返回宽度（右-左）或 -1。 */
static int16 detect_lookahead_width(void)
{
    int16 row = search_dev_servo_row();
    int16 l = -1;
    int16 r = -1;

    if (search_row_real_bounds(row, &l, &r))
    {
        detect_dev_left_col  = l;
        detect_dev_right_col = r;
        detect_dev_width     = (int16)(r - l);
    }
    else
    {
        detect_dev_left_col  = -1;
        detect_dev_right_col = -1;
        detect_dev_width     = -1;
    }

    w = detect_dev_width;   /* 屏幕 wd 调试显示 */
    return detect_dev_width;
}

/* detect_width_pattern — 前瞻行真实宽度按
 *   -1 → 有真实双边 → 变窄 → 比本段最小值回升 ≥ RING_DETECT_WIDTH_RISE_MIN
 * 的顺序出现时返回 1。
 * · 回升判据要求开头先见到 -1，之后的第一个有效宽度才作为回升基准；
 *   跳过前置条件时不要求开头 -1，但有效宽度照常记录位置；
 * · 有效段内记录最小值；先出现至少一次下降（变窄），之后当前宽度
 *   比最小值上升达到门槛的**当帧**返回 1；
 * · 1~3 像素的回升视为噪声，不切；
 * · 保底一：见过第一个 -1、且之后出现过有效双边，再变回 -1 也返回 1
 *   （2026-11-24 加，连续 -1 不算）；
 * · 跳过前置条件（2026-11-26）：没从 -1 开头时，双边先变窄、再从最小值
 *   回升达到门槛（100 → 90 → 96），之后变为 -1 也返回 1；
 *   单纯“变窄 → -1”（100 → 90 → -1）不触发。 */
static uint8 detect_width_pattern(void)
{
    int16 w = detect_lookahead_width();

    if (w < 0)
    {
        /* 保底一：见过第一个 -1、且之后出现过有效双边，再变回 -1 就直接切 RISE。
         * 跳过前置条件（2026-11-26）：本段没见过开头 -1，但“变窄 → 回升到门槛”
         * 已经满足（rose 已置位），随后变为 -1 也直接切。
         * prev >= 0 说明上一帧还是有效双边（连续 -1 不算）。 */
        if (detect_width_prev >= 0 &&
            (detect_width_armed || detect_width_rose))
            return 1;

        /* 第一次 -1（或连续 -1）作为本段序列的开头 */
        detect_width_armed   = 1;
        detect_width_prev    = -1;
        detect_width_min     = -1;
        detect_width_dropped = 0;
        detect_width_rose    = 0;
        return 0;
    }

    /* 有效宽度不论是否已 armed 都要记录：未见过开头 -1 时，
     * 要靠“双边 → 变窄 → 回升”置 rose，等随后的 -1 再跳过前置条件；
     * 当帧回升触发仍只对 armed 生效（序列必须从 -1 开始）。 */
    if (detect_width_min < 0 || w < detect_width_min)
        detect_width_min = w;

    if (detect_width_prev >= 0)
    {
        if (w < detect_width_prev)
            detect_width_dropped = 1;
        else if (w > detect_width_prev && detect_width_dropped &&
                 (int16)(w - detect_width_min) >= RING_DETECT_WIDTH_RISE_MIN)
        {
            if (detect_width_armed)
                return 1;   /* 从本段最小值回升达到门槛，当帧切 RISE */
            /* 没从 -1 开头：先记住回升条件已满足，等本段再变为 -1 时切。 */
            detect_width_rose = 1;
        }
    }
    detect_width_prev = w;
    return 0;
}

/* 前瞻行宽度判据的序列状态清零。状态切换时重新开始累计。 */
static void reset_detect_width_sequence(void)
{
    detect_dev_left_col  = -1;
    detect_dev_right_col = -1;
    detect_dev_width     = -1;
    detect_width_prev    = -1;
    detect_width_min     = -1;
    detect_width_armed   = 0;
    detect_width_dropped = 0;
    detect_width_rose    = 0;
    w = -1;
}

/* NORMAL / CROSS 漏检入口时，左右独立观察开口后的宽度和环侧轮廓。 */
typedef struct
{
    int16 row;
    int16 initial_width;
    int16 min_width;
    int16 prev_width;
    uint8 open_frames;
    uint8 frames_left;
    uint8 width_count;
    uint8 flare_history;
    uint8 outer_missing_frames;
} NormalRingCandidate;

static NormalRingCandidate normal_ring[2];

/* reset_ring_state：重置所有环岛相关内部变量 */
static void reset_ring_state(void)
{
    memset(normal_ring, 0, sizeof(normal_ring));
    search_reset_rise_history();
    track_rise_steer = TRACK_RISE_STEER_NONE;
    conf_cnt = 0;
    state_frame_cnt = 0;
    left_follow_mode = 0;
    memset(&found_exit, 0, sizeof(found_exit));
    in_outer_zero_seen = 0;
    ring_gyro_rise_angle_deg = 0.0f;
    in_outer_corner_frames = 0;
    in_outer_seen_frames = 0;
    in_outer_corner_pending = 0;
    /* left_lost_flag / right_lost_flag 也在这里清（原来只在各转换点单独清，右环岛入口漏清） */
    left_lost_flag  = 0;
    right_lost_flag = 0;
    /* 前瞻行宽度判据随状态切换重新开始 */
    reset_detect_width_sequence();
}

/* request_pending_state：本帧只登记状态切换，不立刻改 track_state。
 * 本帧剩余流程（phase2 跳过判断、偏差、偏置、速度、PD）仍按旧状态走；
 * 下一帧 trackline() 最开头 apply_pending_state() 才切到新状态。 */
static void request_pending_state(TrackState_t next)
{
    pending_state = next;
    pending_state_valid = 1;
}

static void gyro_y_reset(void)
{
    gyro_angle_y_deg = 0.0f;
    gyro_y_phase = GYRO_Y_WATCH;
    gyro_y_hold_left = 0U;
    gyro_y_next = 0U;
    gyro_y_count = 0U;
}

/* apply_pending_state：应用上一帧登记的切换，必须在 ring_gyro_update() 之前。
 * reset_ring_state() 也在这里做，保证上一帧的控制完整使用旧状态。 */
static void apply_pending_state(void)
{
    if (!pending_state_valid) return;
    pending_state_valid = 0;
    if (track_state == TRACK_STATE_CROSS)
        cross_reset_flags();
    /* 只有实际切入 IN 才扣次数，取消的请求和持续的 IN 帧均不计。 */
    if ((pending_state == TRACK_STATE_LEFT_INSIDE || pending_state == TRACK_STATE_RIGHT_INSIDE) &&
        track_state != pending_state && ring_entries_left > 0)
        ring_entries_left--;
    track_state = pending_state;
    reset_ring_state();
    if (track_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
        track_state == TRACK_STATE_ENTRY_RIGHT_DETECT)
        ring_detect_hold_cnt = RING_DETECT_HOLD_FRAMES;

    /* FOUND → NORMAL 真正切换时，重置起点历史和 Y 轴累计角。 */
    if (pending_state == TRACK_STATE_NORMAL)
    {
        search_reset_history();
        gyro_y_reset();
    }
}

/* apply_pending_inside_latch：IN 外侧拐点确认后的锁存。
 * 确认当帧只登记 pending，本函数在下一帧开头（= 切换帧）应用：
 * 从这一帧起 track_repair_ring_bounds() 的补线、inif / inlost 偏置和
 * inkp 系数才生效，确认当帧的控制不会吃到"刚锁存"的台阶。
 * 陀螺仪出环计时不在这里起算（仍在确认当帧，见 IN 状态机）。
 * reset_ring_state() 会丢弃尚未生效的 pending。 */
static void apply_pending_inside_latch(void)
{
    if (!in_outer_corner_pending) return;
    in_outer_corner_pending = 0;
    left_follow_mode = 1;
}

/* clear_pending_state：斑马线 / reset 等强制回 NORMAL 时丢弃尚未生效的切换。 */
static void clear_pending_state(void)
{
    pending_state_valid = 0;
}

/* 保留原 fhold 计时：保护期内不爬出环角，也不启用退出判据。 */
uint8 track_in_found_hold(void)
{
    return (uint8)((track_state == TRACK_STATE_EXIT_LEFT_FOUND ||
                    track_state == TRACK_STATE_EXIT_RIGHT_FOUND) &&
                   state_frame_cnt < menu_get_found_hold_frames());
}

static uint8 found_visual_exit_reached(void)
{
    int16 look = search_dev_servo_row();
    int16 target_row = -1, center = 0, width = 0;
    int16 near_row = (int16)(look + DEV_AVG_ROW_SPAN + FOUND_EXIT_NEAR_ROWS);
    uint8 target;
    if (track_in_found_hold()) return 0;

    if (near_row > SEARCH_START_ROW) near_row = SEARCH_START_ROW;
    target = search_found_target(&target_row, NULL);
    if (target)
    {
        found_exit.seen = 1;
        found_exit.last_target_row = target_row;
        found_exit.lost = 0;
    }
    else if (found_exit.seen && ++found_exit.lost >= FOUND_EXIT_LOST_FRAMES)
    {
        /* 只有目标已越过前瞻窗才按正常出画退出。远处失配则重新初检。 */
        if (found_exit.last_target_row >= near_row) return 1;
        search_reset_rise_history();
        memset(&found_exit, 0, sizeof(found_exit));
    }

    /* 已见角时须越过整个接管窗口，短暂漏检不能绕过位置条件。
     * 从未见角或本帧漏检时，实点数也不能代替连续稳定的双边。 */
    if ((found_exit.seen && found_exit.last_target_row < near_row) ||
        (!target && search_found_inner_real_count() <= FOUND_EXIT_REAL_COUNT) ||
        !search_found_lane_ready(look, found_exit.seen, &center, &width))
    {
        found_exit.stable = 0;
        return 0;
    }
    if (found_exit.stable && (look != found_exit.row ||
        abs(center - found_exit.center) > FOUND_EXIT_MAX_STEP ||
        abs(width - found_exit.width) > FOUND_EXIT_WIDTH_STEP))
        found_exit.stable = 0;
    found_exit.row = look;
    found_exit.center = center;
    found_exit.width = width;
    return (uint8)(++found_exit.stable >= FOUND_EXIT_STABLE_FRAMES);
}

/* in_outer_corner_seen：本帧是否检出 IN 外侧拐点（左环看右边界，右环镜像） */
static uint8 in_outer_corner_seen(void)
{
    if (track_state == TRACK_STATE_LEFT_INSIDE)
        return (uint8)(right_fold_flag || right_cross_flag);
    if (track_state == TRACK_STATE_RIGHT_INSIDE)
        return (uint8)(left_fold_flag || left_cross_flag);
    return 0;
}

/* 94×60，沿同一条真实外边回看近臂、顺看远臂。出口近臂较平，远臂在
 * 越过尖角后仍向外上方延伸。窜入相邻车道时常只有穿过黑带的几步上升。 */
#define IN_EXIT_NEAR_STEPS       12
#define IN_EXIT_FAR_MID           6
#define IN_EXIT_FAR_STEPS        16
#define IN_EXIT_ARM_MIN_OUT       8
#define IN_EXIT_NEAR_MAX_DOWN     4
#define IN_EXIT_FAR_MIN_UP        5
#define IN_EXIT_FAR_CONTINUE_UP   2
#define IN_EXIT_INNER_MARGIN      8
#define IN_EXIT_TRACK_ROWS        4
#define IN_EXIT_TRACK_OUT        14
#define IN_EXIT_TRACK_BACK        4

static uint8 in_exit_has_arms(uint8 side_right, int16 row, int16 col)
{
    const char *edge = side_right ? (const char *)R_edge : (const char *)L_edge;
    uint16 size = side_right ? sizeof(RIGHT_EDGE) : sizeof(LEFT_EDGE);
    uint16 count = side_right ? R_edge_count : L_edge_count;
    int outward = side_right ? 1 : -1;
    uint16 last;
    int16 last_row, last_col;
    uint8 exits_side;

    if (count == 0) return 0;
    last = (uint16)(count - 1);
    last_row = side_right ? R_edge[last].row : L_edge[last].row;
    last_col = side_right ? R_edge[last].col : (int16)(IMAGE_W - 1 - L_edge[last].col);
    exits_side = (uint8)(last_col >= IMAGE_W - 2);
    /* 穿过黑带窜入邻道时，轮廓常在角点附近的高度从侧边出画。 */
    if (exits_side && abs(row - last_row) < IN_EXIT_FAR_MIN_UP) return 0;

    for (uint16 i = IN_EXIT_NEAR_STEPS; i + IN_EXIT_FAR_MID < count; i++)
    {
        const char *tip = edge + i * size;
        const char *near_arm, *far_mid, *far_arm;
        uint16 end;
        int near_down, far_up;

        if (*(const int16 *)tip != row || *(const int16 *)(tip + sizeof(int16)) != col)
            continue;
        /* 远臂可能先到画面顶部，按实际可见长度取样。 */
        end = i + IN_EXIT_FAR_STEPS;
        if (end > last) end = last;
        if (!edge_window_is_continuous(edge, size, (uint16)(i - IN_EXIT_NEAR_STEPS), end))
            continue;
        near_arm = tip - IN_EXIT_NEAR_STEPS * size;
        far_mid = tip + IN_EXIT_FAR_MID * size;
        far_arm = edge + end * size;
        /* 远臂先升到搜索顶行，再绕过黑块背面从角点下方出画时，
         * 末点属于回程段。此时仍要求角后局部实边已经到顶。 */
        if (exits_side && last_row > row && *(const int16 *)far_arm > Boundary_search_end)
            continue;
        near_down = *(const int16 *)near_arm - row;
        far_up = row - *(const int16 *)far_arm;
        if (near_down >= 0 && near_down <= IN_EXIT_NEAR_MAX_DOWN && far_up >= IN_EXIT_FAR_MIN_UP &&
            *(const int16 *)far_mid - *(const int16 *)far_arm >= IN_EXIT_FAR_CONTINUE_UP &&
            outward * (*(const int16 *)(near_arm + sizeof(int16)) - col) >= IN_EXIT_ARM_MIN_OUT &&
            outward * (*(const int16 *)(far_arm + sizeof(int16)) - col) >= IN_EXIT_ARM_MIN_OUT)
            return 1;
    }
    return 0;
}

/* 左环从右侧角向左检查，右环镜像。角所在行和上方两行中至少两行的
 * 白区应通到环内侧屏幕边缘附近，每行容许一个黑噪点。贴边时只查角附近。 */
static uint8 in_exit_has_opening(uint8 side_right, int16 row, int16 col)
{
    int16 inner = (int16)(col - 2);
    uint8 open_rows = 0;
    if (image_use == NULL || !IN_BOUNDS(row, col) || row < 2) return 0;
    if (inner < 0) inner = 0;
    if (inner > IN_EXIT_INNER_MARGIN) inner = IN_EXIT_INNER_MARGIN;
    for (int16 r = row; r >= row - 2; r--)
    {
        uint8 black = 0;
        for (int16 x = inner; x <= col; x++)
            if (!turn_ring_white(side_right, r, x) && ++black > 1) break;
        if (black <= 1) open_rows++;
    }
    return (uint8)(open_rows >= 2);
}

/* track_in_detect_hold：本帧是不是 DETECT 的入场静默期
 * ★ 这是"静默期里 DETECT 当 NORMAL 用"的**唯一**判据：静默期内照常双边循线，
 *   不加 detect 偏置、不走单边搜线、宽度和滤波都按 NORMAL 那一套。
 *   状态机仍然跑：这里只负责压住 DETECT → RISE；DETECT 已不再切 CROSS。
 * ★ 2026-10-29 起 RING_DETECT_HOLD_FRAMES = 0，本函数恒返回 0（静默期已取消）；
 *   机制保留，改回非 0 即可恢复。 */
uint8 track_in_detect_hold(void)
{
    return (uint8)((ring_detect_hold_cnt > 0) &&
                   (track_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
                    track_state == TRACK_STATE_ENTRY_RIGHT_DETECT));
}

/* ---- 陀螺仪入环 / 出环（IMU660RA）：进入 RISE 时独立累计转角，达到 riang 切 IN；
 *      IN 首次确认外侧拐点后重新累计出环角度，达到 rang 切 EXIT_*_FOUND。
 *      ★ 2026-10-27 起这是 IN → FOUND 的主判据；
 *        2026-10-29 另加一条视觉补充出口（外侧拐点后外侧边界 0 → >90 点），
 *        见 track.h 的 IN_FOUND_EDGE_COUNT。 ---- */

/* 清本圈的累计量 / 转向符号 / 回退标志 */
static void ring_gyro_reset(void)
{
    ring_gyro_rise_angle_deg = 0.0f;
    ring_gyro_angle_deg     = 0.0f;
    ring_gyro_turn_sign     = 0;
    ring_gyro_cand_sign     = 0;
    ring_gyro_sign_frames   = 0U;
    ring_gyro_bad_frames    = 0U;
    ring_gyro_fallback_flag      = 0U;
    ring_gyro_started       = 0U;
}

/* DETECT / NORMAL / CROSS 确认入环时开始计时，下一帧才用 RISE 搜线和控制。 */
static void request_ring_rise(uint8 side_right)
{
    request_pending_state(side_right ? TRACK_STATE_ENTRY_RIGHT_RISE : TRACK_STATE_ENTRY_LEFT_RISE);
    if (side_right) right_lost_flag = 0;
    else left_lost_flag = 0;
    ring_gyro_rise_angle_deg = 0.0f;
    ring_gyro_last_tick = system_getval();
}

/* IN 状态首次确认外侧拐点时：从这一刻开始重新记录出环角度。
 * RISE 使用独立的净转角，不影响出环的起算点、方向锁定与门槛；
 * 这里把角度清零，并把帧间隔起点挪到切换这一刻，之后由 ring_gyro_update()
 * 正常累计，并沿用原有的出环转向符号确认逻辑。
 * ★ 不碰 fallback / 零偏：传感器健康状态是整圈共用的。 */
static void ring_gyro_start_from_inside(void)
{
    ring_gyro_angle_deg = 0.0f;
    ring_gyro_last_tick = system_getval();   /* 帧间隔从切换点重新起算 */
    ring_gyro_started   = 1U;
}

/* 已检出外角时，按几何和位置连续性进行常规确认。 */
static uint8 in_exit_corner_confirmed(void)
{
    uint8 side_right;
    int16 row, col, outward_col;

    side_right = (uint8)(track_state == TRACK_STATE_LEFT_INSIDE);
    row = side_right ? right_corner_row : left_corner_row;
    col = side_right ? right_corner_col : left_corner_col;
    outward_col = side_right ? col : (int16)(IMAGE_W - 1 - col);
    if (!in_exit_has_arms(side_right, row, col) ||
        !in_exit_has_opening(side_right, row, outward_col))
    {
        in_outer_corner_frames = 0;
        return 0;
    }

    /* 角应逐渐外移，容许少量回抖。跳到另一处时，本帧作为新候选的首帧。 */
    if (in_outer_corner_frames &&
        (abs(row - in_outer_last_row) > IN_EXIT_TRACK_ROWS ||
         outward_col - in_outer_last_col > IN_EXIT_TRACK_OUT ||
         outward_col - in_outer_last_col < -IN_EXIT_TRACK_BACK))
        in_outer_corner_frames = 0;
    in_outer_last_row = row;
    in_outer_last_col = outward_col;
    return (uint8)(++in_outer_corner_frames >= IN_OUTER_CORNER_CONFIRM_FRAMES);
}

static void update_inside_exit_latch(void)
{
    if (left_follow_mode) return;
    if (!in_outer_corner_seen())
    {
        in_outer_corner_frames = 0;
        in_outer_seen_frames = 0;
        return;
    }

    /* 常规确认优先。仅当它一直未通过时，连续见外角满 10 帧当帧补线。 */
    if (in_exit_corner_confirmed())
    {
        in_outer_corner_pending = 1;
    }
    else if (++in_outer_seen_frames >= IN_OUTER_CORNER_FALLBACK_FRAMES)
    {
        left_follow_mode = 1;
    }
    else return;

    ring_gyro_start_from_inside();
}

/* 本帧算不算"这一圈的环岛流程里"：
 * DETECT / RISE / INSIDE / EXIT_FOUND 都算 —— 状态机怎么切都不 reset，
 * 角速度和传感器健康检查整圈都更新；
 * RISE 独立积分；出环角度从 IN 首次确认外侧拐点时才开始
 *   （ring_gyro_started，见 ring_gyro_start_from_inside()）。
 * NORMAL 和 **CROSS 不算**：进 CROSS 说明这不是环岛（是个假环/十字），
 * 累计量清零，等下一个环岛重新从 0 开始。 */
static uint8 ring_gyro_in_ring(void)
{
    return (uint8)((track_state == TRACK_STATE_ENTRY_LEFT_DETECT)
                || (track_state == TRACK_STATE_ENTRY_RIGHT_DETECT)
                || (track_state == TRACK_STATE_ENTRY_LEFT_RISE)
                || (track_state == TRACK_STATE_ENTRY_RIGHT_RISE)
                || (track_state == TRACK_STATE_LEFT_INSIDE)
                || (track_state == TRACK_STATE_RIGHT_INSIDE)
                || (track_state == TRACK_STATE_EXIT_LEFT_FOUND)
                || (track_state == TRACK_STATE_EXIT_RIGHT_FOUND));
}

/* 本圈陀螺仪还算不算数（自检过了、也没回退）。负责"攒角度"和屏幕读数。 */
static uint8 ring_gyro_active(void)
{
    return (uint8)((ring_gyro_ready != 0U) && (ring_gyro_fallback_flag == 0U));
}

/* 陀螺仪这一圈算不算数：健康 && 菜单没把它关掉（rang 填到 1 度以下 = 关）。
 * ★ 只用来决定"角度这条路要不要参与"，不改变搜线 / 补线 / 偏差那套；
 *   2026-10-27 起 IN → FOUND 主要靠它，但 2026-10-29 又加了视觉补充出口，
 *   所以关掉/回退时车仍可能由外侧边界点数恢复切 FOUND。 */
static uint8 ring_gyro_decides(void)
{
    return (uint8)((ring_gyro_active() != 0U)
                && (ring_gyro_exit_angle >= RING_GYRO_MIN_ON_DEG));
}

static uint8 ring_gyro_rise_decides(void)
{
    return (uint8)((ring_gyro_active() != 0U)
                && (ring_gyro_rise_angle >= RING_GYRO_MIN_ON_DEG));
}

/* RISE → IN：左右环都按净转角绝对值判断，不要求见角、丢角或保护帧数。 */
static uint8 ring_gyro_rise_reached(void)
{
    return (uint8)(ring_gyro_rise_decides()
                && ((ring_gyro_rise_angle_deg >= ring_gyro_rise_angle)
                    || (ring_gyro_rise_angle_deg <= -ring_gyro_rise_angle)));
}

/* 出环角度门槛 —— IN → FOUND 的主判据；RISE 的累计量不参与。
 * 视觉补充出口独立于此函数，见 IN_FOUND_EDGE_COUNT。 */
static uint8 ring_gyro_reached(void)
{
    return (uint8)((ring_gyro_decides() != 0U)
                && (ring_gyro_started != 0U)          /* IN 确认外侧拐点前不算门槛 */
                && (ring_gyro_angle_deg >= ring_gyro_exit_angle));
}

/* ring_gyro_y_accumulates：Y 轴累计角允许积分的状态（2026-11-21）。
 * 只在 NORMAL / CROSS / DETECT / RISE 四类阶段积累；
 * IN 和 FOUND 阶段冻结，避免环内 / 出环阶段的姿态变化污染摆动判据。 */
static uint8 ring_gyro_y_accumulates(void)
{
    return (uint8)(track_state == TRACK_STATE_NORMAL ||
                   track_state == TRACK_STATE_CROSS ||
                   track_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
                   track_state == TRACK_STATE_ENTRY_RIGHT_DETECT ||
                   track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
                   track_state == TRACK_STATE_ENTRY_RIGHT_RISE);
}

/* 只对窗口内完整的采样间隔求和。每帧重算，长期运行也不会累积舍入误差。 */
static void gyro_y_watch(uint32 tick, uint32 elapsed, float delta)
{
    uint8 i;
    uint8 index = gyro_y_next;
    uint8 rising = 0U;
    float angle = 0.0f;

    gyro_y_window[index].start_tick = tick - elapsed;
    gyro_y_window[index].delta = delta;
    gyro_y_next = (uint8)((index + 1U) % GYRO_Y_WINDOW_SIZE);
    if (gyro_y_count < GYRO_Y_WINDOW_SIZE)
        gyro_y_count++;

    for (i = 0U; i < gyro_y_count; i++)
    {
        if (tick - gyro_y_window[index].start_tick > GYRO_Y_WINDOW_TICKS)
            break;
        angle += gyro_y_window[index].delta;
        if (gyro_y_window[index].delta >= 1.0f)
            rising++;
        index = (index == 0U) ? GYRO_Y_WINDOW_SIZE - 1U : index - 1U;
    }
    gyro_y_count = i;
    gyro_angle_y_deg = angle;

    /* 至少三帧明显抬头，排除单帧冲击和负增量移出窗口造成的假上升。 */
    if (angle >= GYRO_Y_RISE_DEG && rising >= 3U && delta > 0.0f)
    {
        gyro_y_phase = GYRO_Y_WAIT_FALL;
        gyro_y_phase_tick = tick;
        gyro_y_extreme = angle;
    }
}

static void gyro_y_update(uint32 tick, uint32 elapsed, float rate_y)
{
    uint32 age = tick - gyro_y_phase_tick;
    uint8 valid = (uint8)(elapsed != 0U && elapsed <= RING_GYRO_MAX_TICK &&
                          rate_y > -2000.0f && rate_y < 2000.0f);
    float delta = valid ? rate_y * (float)elapsed * 0.00000001f : 0.0f;

    ipc.gyro_y_delta_deg = delta;
    if (gyro_y_phase == GYRO_Y_WATCH)
    {
        if (valid)
            gyro_y_watch(tick, elapsed, delta);
        else
            gyro_y_reset();
        return;
    }

    if (gyro_y_phase == GYRO_Y_HOLD_NORMAL)
        return;

    /* 稳定期结束或超时后，触发帧不计入后续 NORMAL 保护帧。 */
    if (age >= GYRO_Y_PHASE_TIMEOUT ||
        (gyro_y_phase == GYRO_Y_SETTLE && age >= GYRO_Y_SETTLE_TICKS))
    {
        gyro_y_phase = GYRO_Y_HOLD_NORMAL;
        gyro_y_hold_left = GYRO_Y_HOLD_NORMAL_FRAMES;
        return;
    }
    gyro_angle_y_deg += delta;
    if (gyro_y_phase == GYRO_Y_WAIT_FALL)
    {
        if (gyro_angle_y_deg > gyro_y_extreme)
            gyro_y_extreme = gyro_angle_y_deg;
        if (gyro_y_extreme - gyro_angle_y_deg >= GYRO_Y_FALL_DEG)
        {
            gyro_y_phase = GYRO_Y_WAIT_REBOUND;
            gyro_y_phase_tick = tick;
            gyro_y_extreme = gyro_angle_y_deg;
        }
    }
    else if (gyro_y_phase == GYRO_Y_WAIT_REBOUND)
    {
        if (gyro_angle_y_deg < gyro_y_extreme)
            gyro_y_extreme = gyro_angle_y_deg;
        if (gyro_angle_y_deg - gyro_y_extreme >= GYRO_Y_REBOUND_DEG)
        {
            gyro_y_phase = GYRO_Y_SETTLE;
            gyro_y_phase_tick = tick;
        }
    }
}

/* CPU1 处理循迹帧，盲盒期间 CPU0 不再发帧，独占 IMU。 */
uint8 track_read_gyro_z(float *rate)
{
    if (!ring_gyro_ready) return 0;
    imu660ra_get_gyro();
    *rate = ((float)imu660ra_gyro_z - (float)ring_gyro_bias)
          / imu660ra_transition_factor[1];
    return 1;
}

/* 每帧一次，由 trackline() 开头调（必须在状态机之前：IN 的陀螺仪出口本帧就要读它）。 */
static void ring_gyro_update(void)
{
    uint32 tick = system_getval();
    uint32 elapsed = tick - ring_gyro_last_tick;   /* 10ns 一拍 */
    float  rate = 0.0f;
    float  directed;
    float  rate_y = 0.0f;
    int8   sample_sign;

    ring_gyro_last_tick = tick;
    ipc.gyro_y_delta_deg = 0.0f;

    if (track_read_gyro_z(&rate))
    {
        if (ring_gyro_y_accumulates())
        {
            rate_y = ((float)imu660ra_gyro_y - (float)ring_gyro_bias_y)
                   / imu660ra_transition_factor[1];
            gyro_y_update(tick, elapsed, rate_y);
        }
    }

    if (ring_gyro_in_ring() == 0U)
    {
        /* 不在环岛流程里（NORMAL / CROSS）：清零，等下一个环岛重新从 0 累。
         * ★ 十字状态（CROSS）不算环岛，角度不算数。 */
        ring_gyro_reset();
        return;
    }
    if (ring_gyro_active() == 0U)
        return;


    /* ---- 采样有效性：帧间隔 0 < dt <= 0.1s、量程之内 ---- */
    if (elapsed == 0U || elapsed > RING_GYRO_MAX_TICK
        || rate <= -2000.0f || rate >= 2000.0f)
    {
        if (++ring_gyro_bad_frames >= RING_GYRO_BAD_FRAMES)
            ring_gyro_fallback_flag = 1U;
        return;
    }
    ring_gyro_bad_frames = 0U;

    /* RISE 从入场即积分：保留旋转符号，反向摆动抵消，左右环取净转角绝对值。
     * 不等待出环用的方向连续确认，首个有效 RISE 采样就能累计。 */
    if (track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
        track_state == TRACK_STATE_ENTRY_RIGHT_RISE)
    {
        if (rate < RING_GYRO_DEAD_DPS && rate > -RING_GYRO_DEAD_DPS)
            return;
        ring_gyro_rise_angle_deg += rate * (float)elapsed * 0.00000001f;
        if (ring_gyro_rise_angle_deg > RING_GYRO_ANGLE_MAX_DEG)
            ring_gyro_rise_angle_deg = RING_GYRO_ANGLE_MAX_DEG;
        if (ring_gyro_rise_angle_deg < -RING_GYRO_ANGLE_MAX_DEG)
            ring_gyro_rise_angle_deg = -RING_GYRO_ANGLE_MAX_DEG;
        return;
    }

    /* 出环角度仍从 IN 首次确认外侧拐点时开始，此前不锁方向、不积分。 */
    if (ring_gyro_started == 0U)
        return;

    /* ---- 方向自适应：连续同向才锁符号 ---- */
    if (ring_gyro_turn_sign == 0)
    {
        /* 确认外侧拐点后可能先直行/摆正一段：不算方向证据，**也不设超时** ——
         * 等到真转起来那一刻再锁。★ 2026-10-29 起视觉补充出口可以在这种情况下
         * 兜底（外侧边界 0 → >90 点直接切 FOUND）；否则一直锁不上符号会导致
         * 角度不涨、车留在 IN。 */
        if (rate < RING_GYRO_SIGN_MIN_DPS && rate > -RING_GYRO_SIGN_MIN_DPS)
            return;
        sample_sign = (rate > 0.0f) ? 1 : -1;
        if (sample_sign == ring_gyro_cand_sign)
            ring_gyro_sign_frames++;
        else
        {
            ring_gyro_cand_sign = sample_sign;
            ring_gyro_sign_frames = 1U;
        }
        if (ring_gyro_sign_frames >= RING_GYRO_SIGN_FRAMES)
            ring_gyro_turn_sign = sample_sign;
        return;
    }

    /* 积分：只累加锁定方向上的分量 —— 切换点附近车头可能反向摆，硬积进去会吃掉几十度 */
    directed = rate * (float)ring_gyro_turn_sign;
    if (directed < RING_GYRO_DEAD_DPS && directed > -RING_GYRO_DEAD_DPS)
        return;
    ring_gyro_angle_deg += directed * (float)elapsed * 0.00000001f;
    if (ring_gyro_angle_deg < 0.0f)
        ring_gyro_angle_deg = 0.0f;
    if (ring_gyro_angle_deg > RING_GYRO_ANGLE_MAX_DEG)
        ring_gyro_angle_deg = RING_GYRO_ANGLE_MAX_DEG;
}

/* force_normal_from_y_swing：Y 轴坡道锁定触发时强制回 NORMAL。
 * 丢弃 pending、环岛 / 十字内部状态、环岛角度和偏差滤波历史，
 * 本帧 phase1 直接按 NORMAL 搜线继续循迹。 */
static void force_normal_from_y_swing(void)
{
    TrackState_t prev = track_state;

    clear_pending_state();
    track_state = TRACK_STATE_NORMAL;
    reset_ring_state();
    ring_gyro_reset();
    cross_reset_flags();
    ring_detect_hold_cnt = 0;

    /* 从环岛 / 十字回来时，起点历史可能来自涂黑边框的搜线，
     * 按 NORMAL 重新建立；本来就在 NORMAL 时保留历史，避免额外抖动。 */
    if (prev != TRACK_STATE_NORMAL)
        search_reset_history();

    /* NORMAL 走时间滤波：本帧作为新目标重新起算，不沿用环岛阶段的旧偏差。 */
    dev_filter_have = 0;
    track_in_ring = 0;
}

/* all_init() 里调一次：打开 IMU660RA（自检在库里做）并取一次静止零偏 */
void ring_gyro_init(void)
{
    ring_gyro_reset();
    ring_gyro_bias      = 0;
    ring_gyro_bias_y    = 0;
    gyro_y_reset();
    ring_gyro_last_tick = system_getval();
    ring_gyro_ready     = (imu660ra_init() == 0U) ? 1U : 0U;
    if (ring_gyro_ready == 0U)
        return;                     /* 自检不过不读 IMU；角度判据不可用。 */
    ring_gyro_calibrate();
}

/* 取静止零偏：16 次求均值。车必须停着；阻塞约 32ms，用空转延时，不依赖中断 */
void ring_gyro_calibrate(void)
{
    int32 sum = 0;
    int32 sum_y = 0;
    int32 mean;
    int32 mean_y;
    uint8 i;

    ring_gyro_reset();
    gyro_y_reset();
    if (ring_gyro_ready == 0U)
        return;
    for (i = 0U; i < 16U; i++)
    {
        imu660ra_get_gyro();
        sum   += imu660ra_gyro_z;
        sum_y += imu660ra_gyro_y;
        system_delay_ms(2U);
    }
    mean = sum / 16;
    if (mean > RING_GYRO_BIAS_MAX_COUNTS || mean < -RING_GYRO_BIAS_MAX_COUNTS)
        return;                     /* 这次没停稳：零偏不动，用上一次的（Y 同样丢弃） */
    ring_gyro_bias = (int16)mean;

    /* Y 轴只在静止判定通过时一起更新，否则保留上一次的零偏。 */
    mean_y = sum_y / 16;
    if (mean_y <= RING_GYRO_BIAS_MAX_COUNTS && mean_y >= -RING_GYRO_BIAS_MAX_COUNTS)
        ring_gyro_bias_y = (int16)mean_y;
}

uint16 ring_gyro_angle(void)
{
    if (track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
        track_state == TRACK_STATE_ENTRY_RIGHT_RISE)
        return (uint16)((ring_gyro_rise_angle_deg < 0.0f)
                      ? -ring_gyro_rise_angle_deg : ring_gyro_rise_angle_deg);
    return (uint16)ring_gyro_angle_deg;
}

/* 1 = 陀螺仪这一圈没在干活（屏幕显示 VIS）。 */
uint8 ring_gyro_fallback(void)
{
    return (uint8)(ring_gyro_active() == 0U);
}

void track_begin_run(int16 cross_limit, int16 ring_limit)
{
    ring_entries_left = ring_limit;
    cross_entries_left = cross_limit;
    track_reset();
}

/* track_reset：把循线状态机拉回 NORMAL（停车放行 / 发车 / 切配置时调） */
void track_reset(void)
{
    clear_pending_state();
    track_state = TRACK_STATE_NORMAL;
    reset_ring_state();
    /* 放行首帧预开条纹复核窗口。菜单发车时由首条斑马线保护接管。 */
    zebra_preview_recent = 1;
    zebra_preview_hold = 0;
    /* 发车 / 放行时取消还没走完的 DETECT 静默期 */
    ring_detect_hold_cnt = 0;
    dev_filter_have = 0;
    search_reset_history();
    /* 放行后从 NORMAL 重新开始：偏差滤波 / 基速都回正常那一套 */
    track_in_ring = 0;

    /* ★ 陀螺仪辅助出环：发车 / 放行这一刻重取一次静止零偏（2026-10-15 加）。 */
    ring_gyro_calibrate();
}

/* 环岛赛道全宽标定表：下标 = 图像行号 - 首行，单位像素 */
#define RING_WIDTH_FIRST_ROW  4
#define RING_WIDTH_LAST_ROW   102

static const uint8 ring_track_width[RING_WIDTH_LAST_ROW - RING_WIDTH_FIRST_ROW + 1] =
{
     37,  38,  39,  41,  42,  43,  44,  45,  46,  48,  /* 4..13 */
     50,  52,  53,  55,  57,  57,  59,  60,  61,  62,  /* 14..23 */
     64,  66,  67,  68,  70,  70,  72,  73,  74,  76,  /* 24..33 */
     77,  78,  80,  81,  82,  84,  85,  86,  88,  89,  /* 34..43 */
     90,  92,  93,  95,  96,  97,  98, 100, 101, 102,  /* 44..53 */
    104, 106, 106, 108, 110, 111, 112, 114, 115, 116,  /* 54..63 */
    118, 119, 120, 121, 123, 124, 126, 127, 129, 130,  /* 64..73 */
    131, 132, 134, 134, 136, 138, 138, 140, 142, 143,  /* 74..83 */
    144, 146, 147, 148, 150, 150, 152, 152, 154, 155,  /* 84..93 */
    156, 158, 160, 161, 162, 164, 165, 166, 167        /* 94..102 */
};

/* RISE 固定半宽：38 个 94x60 处理像素。
 * RISE 用单边接角边 + 这个半宽合成中线；
 * IN 已改为双边寻线，不再消费这个值（本值仅保留给 track_width_for_row 的
 * RISE 分支）。 */
#define RING_RISE_IN_HALF_WIDTH  38

/* DETECT 宽度：左圆环用"真实左边界 + 补出的右边界"配对；
 * 右圆环镜像用"真实右边界 + 补出的左边界"配对。
 * 当前行没有可用配对就向最近的行找；都没有返回 -1，由调用方回退标定表。 */
static int16 detect_width_on_row(int16 r, uint8 right_ring)
{
    int16 l;
    int16 rr;
    int16 w;

    if (r < 0 || r > (int16)SEARCH_START_ROW) return -1;
    if (right_ring)
    {
        l  = left_any_line[r];   /* 左边界：真实或补出点（镜像） */
        rr = right_line[r];      /* 右边界：必须是真实点 */
    }
    else
    {
        l  = left_line[r];       /* 左边界：必须是真实点 */
        rr = right_any_line[r];  /* 右边界：真实或补出点 */
    }
    if (l < 0 || rr < 0) return -1;
    w = (int16)(rr - l);
    return (w > 0 && w < IMAGE_W) ? w : -1;
}

static int16 detect_width_from_sides(int16 row, uint8 right_ring)
{
    int16 d;
    int16 max_row = (int16)SEARCH_START_ROW;

    if (row < 0) row = 0;
    if (row > max_row) row = max_row;

    for (d = 0; d <= max_row; d++)
    {
        int16 w = detect_width_on_row((int16)(row + d), right_ring);
        if (w > 0) return w;
        if (d > 0)
        {
            w = detect_width_on_row((int16)(row - d), right_ring);
            if (w > 0) return w;
        }
    }
    return -1;
}

/* 标定表使用原始相机坐标。NORMAL 观察环岛时也需要这个透视宽度。 */
int16 calibrated_ring_width(int16 row)
{
    row = (int16)(row * IMAGE_SCALE);
    if (row < RING_WIDTH_FIRST_ROW) row = RING_WIDTH_FIRST_ROW;
    if (row > RING_WIDTH_LAST_ROW) row = RING_WIDTH_LAST_ROW;
    return (int16)((ring_track_width[row - RING_WIDTH_FIRST_ROW] + IMAGE_SCALE / 2) / IMAGE_SCALE);
}

/* track_width_for_row：这一行用的赛道全宽（补线 / 单边中线共用）。
 * DETECT / FOUND 的标定宽度直接用 ring_track_width 表；
 * 真实/补出点配对得到的宽度只用于 DETECT 入口宽度判断。 */
int16 track_width_for_row(int16 row)
{
    /* 读当前状态：track_in_ring 要到本帧偏差算完才更新。
     * ★ 入场静默期也按 NORMAL 走普通全宽（那几帧是双边循线，见 track.h 的
     *   RING_DETECT_HOLD_FRAMES）；静默期 fill_missing_bound() 本来就不跑，
     *   这里唯一的消费方是 search.c 里"单边边界推中线"。 */
    if (track_state == TRACK_STATE_NORMAL || track_state == TRACK_STATE_CROSS ||
        track_in_detect_hold())
        return (int16)(2 * half_track_width);

    switch (track_state)
    {
    case TRACK_STATE_ENTRY_LEFT_RISE:      /* rise：进环过程中 */
    case TRACK_STATE_ENTRY_RIGHT_RISE:
        /* RISE 中线 = 接角边 ± 固定半宽（38）。 */
        return (int16)(2 * RING_RISE_IN_HALF_WIDTH);
    case TRACK_STATE_LEFT_INSIDE:          /* in：环内 */
    case TRACK_STATE_RIGHT_INSIDE:
        /* IN 2026-11-16 起中线由双边合成，不再消费固定半宽；
         * 这里只为函数契约保留回退值。 */
        return (int16)(2 * RING_RISE_IN_HALF_WIDTH);

    default:                               /* DETECT / FOUND：查逐行标定表 */
        return calibrated_ring_width(row);
    }
}

/* 漏检入口的备用判据，距离均为 94x60 处理像素。 */
#define NORMAL_RING_ROW_STEP        8
#define NORMAL_RING_OPEN_COL        (IMAGE_W - 3)
#define NORMAL_RING_OPEN_FRAMES     2
#define NORMAL_RING_WINDOW_FRAMES  30
#define NORMAL_RING_OUTER_GAP_MAX   2
#define NORMAL_RING_MIN_WIDTHS      5
#define NORMAL_RING_WIDTH_DROP      6
#define NORMAL_RING_WIDTH_TOL       5
#define NORMAL_RING_FAR_EXPAND      8
#define NORMAL_RING_NEAR_OFFSET     6

/* 从本车道的真实外边沿同一段白区扫描。左右统一成向环侧增大，
 * 到画边只表示开口，不能拿来计算有效双边宽度。 */
static int16 normal_ring_inner_col(uint8 side_right, int16 row, int16 *width)
{
    int16 outer = side_right ? left_line[row] : right_line[row];
    int16 inner;
    if (outer < 0 || outer >= IMAGE_W) return -1;
    if (!side_right) outer = (int16)(IMAGE_W - 1 - outer);
    if (!turn_ring_white(side_right, row, outer)) return -1;
    inner = outer;
    while (outer > 0 && turn_ring_white(side_right, row, outer - 1)) outer--;
    if (outer <= 2) return -1;
    while (inner + 1 < IMAGE_W && turn_ring_white(side_right, row, inner + 1)) inner++;
    if (width != NULL) *width = (int16)(inner - outer);
    return inner;
}

/* 恢复双边的前三次有效宽度取最大值作起点。相邻两帧相差不超过
 * 2 像素才承认谷值，防止单帧反光造成假收窄和回升。 */
static uint8 normal_ring_width_recovered(NormalRingCandidate *candidate, int16 width)
{
    candidate->width_count++;
    if (candidate->width_count <= 3 && width > candidate->initial_width)
    {
        candidate->initial_width = width;
        candidate->min_width = IMAGE_W;
    }
    else if (candidate->prev_width > 0 && abs(width - candidate->prev_width) <= 2)
    {
        int16 low = width < candidate->prev_width ? width : candidate->prev_width;
        if (low < candidate->min_width) candidate->min_width = low;
    }
    candidate->prev_width = width;
    return (uint8)(candidate->width_count >= NORMAL_RING_MIN_WIDTHS &&
                   candidate->initial_width - candidate->min_width >= NORMAL_RING_WIDTH_DROP &&
                   abs(candidate->min_width - calibrated_ring_width(candidate->row)) <= NORMAL_RING_WIDTH_TOL &&
                   width - candidate->min_width >= RING_DETECT_WIDTH_RISE_MIN);
}

static uint8 normal_ring_rise_ready(uint8 side_right, int16 row, int16 left, int16 right)
{
    NormalRingCandidate *candidate = &normal_ring[side_right];
    const int16 *outer = side_right ? left_line : right_line;
    int16 width = (int16)(right - left);
    int16 scan_left, scan_width = -1;
    int16 mid_col, near_col, far_col;
    uint8 open, flare;

    if (candidate->row != row)
    {
        memset(candidate, 0, sizeof(*candidate));
        candidate->row = row;
    }
    /* 常规双边帧无需额外拟合或复查整条边。 */
    if (!candidate->frames_left && width > 0)
    {
        candidate->open_frames = 0;
        return 0;
    }
    mid_col = normal_ring_inner_col(side_right, row, &scan_width);
    near_col = normal_ring_inner_col(side_right, row + NORMAL_RING_ROW_STEP, NULL);
    open = (uint8)(width == 0 && mid_col >= NORMAL_RING_OPEN_COL && near_col >= NORMAL_RING_OPEN_COL);
    if (!open) candidate->open_frames = 0;
    if (!open && !candidate->frames_left) return 0;

    if ((side_right ? (left_fold_flag || left_cross_flag) : (right_fold_flag || right_cross_flag)) ||
        normal_edge_has_corner((uint8)!side_right))
    {
        memset(candidate, 0, sizeof(*candidate));
        return 0;
    }
    if (longest_real_edge_run(outer) < TURN_RING_OUTER_MIN_ROWS)
    {
        /* 只保留已打开的观察窗口。缺边帧消耗窗口，不计开口、宽度或展开，
         * 也不能与恢复帧拼成相邻两帧的谷值。 */
        if (!candidate->frames_left || ++candidate->outer_missing_frames > NORMAL_RING_OUTER_GAP_MAX)
        {
            memset(candidate, 0, sizeof(*candidate));
            return 0;
        }
        candidate->frames_left--;
        candidate->open_frames = 0;
        candidate->prev_width = 0;
        candidate->flare_history = (uint8)((candidate->flare_history << 1) & 7U);
        return 0;
    }
    candidate->outer_missing_frames = 0;
    if (!ring_entry_outer_is_straight(outer))
    {
        memset(candidate, 0, sizeof(*candidate));
        return 0;
    }
    if (open && ++candidate->open_frames >= NORMAL_RING_OPEN_FRAMES)
    {
        memset(candidate, 0, sizeof(*candidate));
        candidate->row = row;
        candidate->open_frames = NORMAL_RING_OPEN_FRAMES;
        candidate->frames_left = NORMAL_RING_WINDOW_FRAMES;
        return 0;
    }
    if (!candidate->frames_left) return 0;
    candidate->frames_left--;
    candidate->flare_history = (uint8)((candidate->flare_history << 1) & 7U);

    /* 回到原图坐标，核对两端和宽度，避免把相邻等宽白区当成本车道。 */
    scan_left = side_right ? (int16)(mid_col - scan_width) : (int16)(IMAGE_W - 1 - mid_col);
    if (width <= 0 || mid_col < 0 || mid_col >= NORMAL_RING_OPEN_COL ||
        abs(scan_left - left) > 2 || abs(scan_left + scan_width - right) > 2 ||
        abs(scan_width - width) > 2)
    {
        /* 双边恢复后允许中断一帧，连续两帧缺失则等待新的开口。 */
        if (candidate->width_count && !candidate->prev_width) candidate->frames_left = 0;
        candidate->prev_width = 0;
        return 0;
    }
    far_col = normal_ring_inner_col(side_right, row - NORMAL_RING_ROW_STEP, NULL);
    flare = (uint8)(near_col >= 0 && near_col < NORMAL_RING_OPEN_COL &&
                    far_col - mid_col >= NORMAL_RING_FAR_EXPAND &&
                    abs(near_col - mid_col) <= NORMAL_RING_NEAR_OFFSET);
    candidate->flare_history |= flare;
    /* 本帧远端展开、近端仍收拢，前两帧至少还有一帧同形。 */
    return (uint8)(normal_ring_width_recovered(candidate, width) && flare &&
                   (candidate->flare_history & 6U));
}

static int8 normal_ring_rise_side(void)
{
    int16 row = search_dev_servo_row();
    int16 left, right;
    if (image_use == NULL || row - NORMAL_RING_ROW_STEP < Boundary_search_end ||
        row + NORMAL_RING_ROW_STEP > SEARCH_START_ROW)
    {
        memset(normal_ring, 0, sizeof(normal_ring));
        return -1;
    }
    if (!search_row_real_bounds(row, &left, &right)) left = right = -1;
    if (normal_ring_rise_ready(0, row, left, right)) return 0;
    if (normal_ring_rise_ready(1, row, left, right)) return 1;
    return -1;
}

static void normal_check_ring_rise(void)
{
    int8 side;
    if (ring_entries_left == 0) return;
    side = normal_ring_rise_side();
    if (side >= 0) request_ring_rise((uint8)side);
}

/* 转弯时外侧边可能先出画，单侧近角会先进入 CROSS。外侧恢复后，
 * 若环侧连续开口且同帧有尖部、分流岛和外侧直线，趁开口仍在转入
 * DETECT。等到宽度回升才判，外侧边可能已再次出画，丢掉整段观测。 */
static TrackState_t cross_ring_target(void)
{
    int8 side = normal_ring_rise_side();
    if (side >= 0)
        return side ? TRACK_STATE_ENTRY_RIGHT_RISE : TRACK_STATE_ENTRY_LEFT_RISE;

    if (normal_ring[0].open_frames >= NORMAL_RING_OPEN_FRAMES && turn_ring_entry(0))
        return TRACK_STATE_ENTRY_LEFT_DETECT;
    if (normal_ring[1].open_frames >= NORMAL_RING_OPEN_FRAMES && turn_ring_entry(1))
        return TRACK_STATE_ENTRY_RIGHT_DETECT;
    return TRACK_STATE_CROSS;
}

/* RISE 统一按左环坐标生成右边界；右环在写入时镜像到左边界。 */
static void rise_fill_append(uint8 right_ring, int16 row, int16 col)
{
    if (!IN_BOUNDS(row, col)) return;
    if (right_ring)
    {
        if (L_edge_count >= MAX_EDGE_POINTS) return;
        col = (int16)(IMAGE_W - 1 - col);
        L_edge[L_edge_count].row = row;
        L_edge[L_edge_count].col = col;
        L_edge[L_edge_count++].flag = 2; /* 几何合成点，不冒充图像实线。 */
    }
    else
    {
        if (R_edge_count >= MAX_EDGE_POINTS) return;
        R_edge[R_edge_count].row = row;
        R_edge[R_edge_count].col = col;
        R_edge[R_edge_count++].flag = 2;
    }
}

/* 左环只补右边界：从固定起点直连接角，再沿原图边界向环内续爬。
 * 右环整体镜像。未检出目标时保留原来的竖线回退。 */
static uint8 fill_rise_bound(void)
{
    uint8 right_ring = (uint8)(track_state == TRACK_STATE_ENTRY_RIGHT_RISE);
    int16 target_row;
    int16 target_col;
    int16 start_col;
    int16 span;
    int16 dx;
    int16 row;
    uint8 target = search_rise_target(&target_row, &target_col);

    start_col = (int16)(IMAGE_W / 2 + RING_RISE_START_OFFSET);
    if (start_col >= IMAGE_W) start_col = IMAGE_W - 1;
    if (target && right_ring) target_col = (int16)(IMAGE_W - 1 - target_col);
    if (!target || !IN_BOUNDS(target_row, target_col) || target_row >= SEARCH_START_ROW)
    {
        target = 0;
        target_row = Boundary_search_end;
        target_col = start_col;
    }
    span = (int16)(SEARCH_START_ROW - target_row);
    dx = (int16)(target_col - start_col);

    /* 识别用的原轮廓不参与控制，只保留接角补线和环内续爬。 */
    L_edge_count = R_edge_count = 0;
    for (row = 0; row < IMAGE_H; row++)
        left_line[row] = right_line[row] = left_any_line[row] = right_any_line[row] = -1;

    for (row = SEARCH_START_ROW; row >= target_row; row--)
    {
        int32 delta = (int32)dx * (SEARCH_START_ROW - row);
        int16 col;
        delta += delta >= 0 ? span / 2 : -(span / 2);
        col = (int16)(start_col + delta / span);
        rise_fill_append(right_ring, row, col);
    }
    if (target) search_continue_rise_edge();
    return 1;
}

/* IN / FOUND 保持双边搜线。补线在逐行表上完成，不改真实轮廓点数，
 * 避免人工补线被下一步的“外侧丢失后恢复”判据当成真实边界。 */
uint8 track_ring_dual_edges(void)
{
    return (uint8)(track_state == TRACK_STATE_LEFT_INSIDE ||
                   track_state == TRACK_STATE_RIGHT_INSIDE ||
                   track_state == TRACK_STATE_EXIT_LEFT_FOUND ||
                   track_state == TRACK_STATE_EXIT_RIGHT_FOUND);
}

/* 左环坐标中插值，右环最后镜像，保证整数舍入也严格对称。 */
static int16 ring_bound_col(int16 near_row, int16 near_col,
                            int16 far_row, int16 far_col, int16 row)
{
    int16 span = (int16)(near_row - far_row);
    int32 delta = (int32)(far_col - near_col) * (near_row - row);
    delta += delta >= 0 ? span / 2 : -(span / 2);
    return (int16)(near_col + delta / span);
}

static void ring_fill_outer(int16 *outer, uint8 right_ring,
                            int16 near_row, int16 near_col, int16 far_row)
{
    int16 row;
    for (row = 0; row < near_row; row++) outer[row] = -1;
    /* 远端锚点：左圆环第 0 列（最左），右圆环第 IMAGE_W-1 列（最右）。 */
    for (row = near_row; row >= far_row; row--)
    {
        int16 col = ring_bound_col(near_row, near_col, far_row, 0, row);
        outer[row] = right_ring ? (int16)(IMAGE_W - 1 - col) : col;
    }
}

/* IN 专用：返回补线侧的位掩码（1=左，2=右，3=双边），不改真实边界数组及点数。
 * ★ 2026-11-21：拐点本帧仍可见时，外侧近端锚点用拐点本身，
 *   远端沿屏幕边缘连续白段找到 far_row，只补外侧（返回 1 / 2）。
 *   两侧控制边界都止于 far_row，近端内侧仍用本帧真实搜线结果。
 *   拐点消失后仍按原逻辑：内侧接屏幕边缘、外侧从起始行中列连到屏幕角，
 *   补出完整收敛双边（返回 3）。
 * FOUND 不走这里：search.c 用原图外侧 + 逐行标定宽度推中线，
 * 不合成内侧边界。 */
uint8 track_repair_ring_bounds(int16 *left, int16 *right)
{
    uint8 inside = (uint8)(track_state == TRACK_STATE_LEFT_INSIDE ||
                            track_state == TRACK_STATE_RIGHT_INSIDE);
    uint8 right_ring = (uint8)(track_state == TRACK_STATE_RIGHT_INSIDE ||
                               track_state == TRACK_STATE_EXIT_RIGHT_FOUND);
    int16 *inner = right_ring ? right : left;
    int16 *outer = right_ring ? left : right;
    int16 center = right_ring ? (int16)(IMAGE_W - 1 - IMAGE_W / 2)
                             : (int16)(IMAGE_W / 2);
    int16 near_row = SEARCH_START_ROW;
    int16 near_col = (int16)(center + RING_IN_LOST_START_WIDTH / 2);
    int16 inner_edge = right_ring ? (int16)(IMAGE_W - 1) : 0;
    int16 far_row;
    int16 row;

    if (!inside || image_use == NULL) return 0;
    /* IN 外侧拐点确认（left_follow_mode）后才开始补线。 */
    if (!left_follow_mode) return 0;

    /* ---- 拐点本帧仍可见：沿拐点连到屏幕边缘白段的 far_row ----
     * 近端锚点 = 本帧检出的外侧拐点；远端 = 屏幕边缘连续 3 行白段的最上一行。
     * 只补外侧；内侧保留到远端锚点为止，供后续合成中线。 */
    if (in_outer_corner_seen())
    {
        near_row = right_ring ? left_corner_row : right_corner_row;
        near_col = right_ring ? (int16)(IMAGE_W - 1 - left_corner_col)
                              : right_corner_col;
        if (!IN_BOUNDS(near_row, near_col) || near_row > SEARCH_START_ROW)
            return 0;

        /* 找不到白段时退化到屏幕最上角，保证外侧补线不断。 */
        far_row = 0;
        for (row = Boundary_search_end; row + 2 < near_row; row++)
        {
            int16 screen_col = right_ring ? IMAGE_W - 2 : 1;
            if (image_use[row][screen_col] == WHITE &&
                image_use[row + 1][screen_col] == WHITE &&
                image_use[row + 2][screen_col] == WHITE)
            {
                far_row = row;
                break;
            }
        }
        ring_fill_outer(outer, right_ring, near_row, near_col, far_row);
        /* 外侧已截断；同时清掉远点上方的内侧轨迹，避免单边推算又补出边线和中线。 */
        for (row = 0; row < far_row; row++) inner[row] = -1;
        return (uint8)(right_ring ? 1 : 2);
    }

    /* ---- 拐点已消失：保持原逻辑，补出完整收敛双边 ---- */
    for (row = 0; row < IMAGE_H; row++)
        inner[row] = outer[row] = -1;

    /* 内侧边线直接用屏幕边缘：左圆环最左列，右圆环最右列。 */
    for (row = near_row; row >= 0; row--)
        inner[row] = inner_edge;

    /* 外侧从固定起始行连到屏幕最上角：左圆环左上角，右圆环右上角。 */
    ring_fill_outer(outer, right_ring, near_row, near_col, 0);
    return 3;
}

/* 补线策略：按当前状态选不同的补线方式 */
static void fill_missing_bound(void)
{
    /* 本函数只补 RISE 的缺边；IN / FOUND 在逐行中线表里独立修边。
     * DETECT 不在这里补（2026-10-30 删除原左右环两段内侧合成）：
     * 它的控制边界与 FOUND 同口径，在 calculate_midline_deviation() 里由
     * 循侧（含 flag==2 占位点）± 标定宽度直接发布，不写回逐行表和边界数组。 */

    /* DETECT 静默期按 NORMAL 双边循线，这里不补。 */
    if (track_in_detect_hold())
        return;

    if ((track_state == TRACK_STATE_ENTRY_RIGHT_RISE ||
         track_state == TRACK_STATE_ENTRY_LEFT_RISE) && fill_rise_bound())
        return;

}

/* 状态名获取（调试 / 屏幕显示用） */
const char* get_track_state_name(void)
{
    switch (track_state)
    {
    case TRACK_STATE_NORMAL:           return "NORL  ";
    case TRACK_STATE_ENTRY_LEFT_DETECT:return "L_DET ";
    case TRACK_STATE_ENTRY_RIGHT_DETECT:return "R_DET";
    case TRACK_STATE_ENTRY_LEFT_RISE:  return "L-RING";
    case TRACK_STATE_ENTRY_RIGHT_RISE: return "R-RING";
    case TRACK_STATE_CROSS:            return "CROSS ";
    case TRACK_STATE_LEFT_INSIDE:      return "L_in  ";
    case TRACK_STATE_RIGHT_INSIDE:     return "R_in  ";
    case TRACK_STATE_EXIT_RIGHT_FOUND: return "FOUND ";
    case TRACK_STATE_EXIT_LEFT_FOUND:  return "LFOUND";
    default:                           return "UN    ";
    }
}

/* state_in_ring() 已删除（2026-09-20）：偏差改为全图逐行取平均后不再有区域概念 */

/* trackline() —— 完整图像与赛道状态处理（每帧一次，只由 CPU1 调用）。
 * 显示、控制和串口均由 CPU0 在确认 trackline 完成后消费。 */

/* 第一遍：二值化 + 起点搜索 + 边线 + 补线 + 拐点 #1 */
static TrackState_t track_frame_phase1(void)
{
    TrackState_t target = track_state;
    /* ---- 1. 按参考方法隔行隔列压缩，再对 94x60 灰度图二值化 ---- */
    compress_image(mt9v03x_image, gray_img);
    binarize_image(gray_img, binary_img);
    image_use = binary_img;
    search_begin_frame();

/* ---- 2. 边线寻找（按本帧入口状态二选一）---- */
    if (track_state == TRACK_STATE_CROSS)
    {
        int16 saved_corner[4] = { left_corner_row, left_corner_col,
                                  right_corner_row, right_corner_col };
        search_mode = SEARCH_MODE_MIDDLE;
        if (ring_entries_left != 0)
        {
            /* 先用独立历史观察原图，再恢复历史并完整执行既有十字搜线。 */
            search_begin_ring_probe();
            search_track_edges();
            build_row_arrays();
            detect_corner_by_edge();
            target = cross_ring_target();
            search_end_ring_probe();
            left_corner_row = saved_corner[0];
            left_corner_col = saved_corner[1];
            right_corner_row = saved_corner[2];
            right_corner_col = saved_corner[3];
        }

        search_track_edges();
        build_row_arrays();
        detect_corner_by_edge();
        start_row_width = start_row_gap();
        left_ok  = is_edge_valid(left_findflag,
                                 real_edge_count(L_edge, sizeof(LEFT_EDGE), L_edge_count));
        right_ok = is_edge_valid(right_findflag,
                                 real_edge_count(R_edge, sizeof(RIGHT_EDGE), R_edge_count));
        curr_left  = get_ref_bound_pos(0);
        curr_right = get_ref_bound_pos(1);
    }
    else
    {
        /* 2026-11-16：DETECT / RISE 改为按环侧单边搜一遍。
         * DETECT 不再切 CROSS，进入后只循外侧实线；帧首状态已经是 DETECT 时
         * 直接用单边模式搜，NORMAL→DETECT 的进入帧仍按 NORMAL 的 MIDDLE 搜。
         * RISE 的拐点在环侧边线上找：左环搜左边界、右环搜右边界；找到后
         * fill_rise_bound() 会在另一侧直连接角并续爬，所以第一遍就够。
         * 静默期保持 NORMAL 双边口径。 */
        if (!track_in_detect_hold() &&
            track_state == TRACK_STATE_ENTRY_LEFT_DETECT)
            search_mode = SEARCH_MODE_RIGHT;
        else if (!track_in_detect_hold() &&
                 track_state == TRACK_STATE_ENTRY_RIGHT_DETECT)
            search_mode = SEARCH_MODE_LEFT;
        else if (track_state == TRACK_STATE_ENTRY_LEFT_RISE)
            search_mode = SEARCH_MODE_LEFT;
        else if (track_state == TRACK_STATE_ENTRY_RIGHT_RISE)
            search_mode = SEARCH_MODE_RIGHT;
        else
            search_mode = SEARCH_MODE_MIDDLE;

        search_track_edges();
        build_row_arrays();
        detect_corner_by_edge();       /* 取补线前的真实边界点 */

/* 起始行的实时双边宽度，同样只读补线前的真实边界 —— 量到补线宽度就不能用于入环判据 */
        {
            int16 gap = start_row_gap();
            /* DETECT 单边搜线时入口侧可能量不到；保留进入 DETECT 那一帧
             * （NORMAL MIDDLE）量到的有效宽度，供诊断显示。 */
            if (gap > 0 ||
                (track_state != TRACK_STATE_ENTRY_LEFT_DETECT &&
                 track_state != TRACK_STATE_ENTRY_RIGHT_DETECT))
                start_row_width = gap;
        }

        /* 状态机只看补线前的真实点数；直线补边不能伪造对侧重新出现。 */
        left_ok  = is_edge_valid(left_findflag,
                                 real_edge_count(L_edge, sizeof(LEFT_EDGE), L_edge_count));
        right_ok = is_edge_valid(right_findflag,
                                 real_edge_count(R_edge, sizeof(RIGHT_EDGE), R_edge_count));

        fill_missing_bound();

        curr_left  = get_ref_bound_pos(0);
        curr_right = get_ref_bound_pos(1);
    }
    return target;
}

/* 第二遍：状态机选定 search_mode 后重新搜线 + 拐点 #2。
 * NORMAL / IN / FOUND / 稳定 RISE 在状态没有切换的帧上由 trackline() 直接
 * 复用第一遍结果，不调用本函数。DETECT 任何帧都不调用本函数。
 * DETECT→RISE / RISE→IN 已改为 pending，下一帧才切状态，因此这两个切换帧
 * 也只跑 phase1；本函数不再用于它们。
 * ★ 2026-11-21：CROSS 任何帧也不调用本函数。十字的中线 / 远角 / 退出全部由
 *   cross_follow() 自己扫，第二遍的边界结果没有消费方。 */
static void track_frame_phase2(void)
{
    clear_find_point();
    search_track_edges();
    build_row_arrays();

    /* 最终搜索模式下先量真实边界，供本帧屏幕拐点标注使用。
     * DETECT 不再进入这里；下面的排除保留作为防御，避免以后误把单边结果
     * 覆盖掉第一遍在入口侧检出的拐点标志。 */
    if (!stop_zebra_flag &&
        track_state != TRACK_STATE_ENTRY_LEFT_DETECT &&
        track_state != TRACK_STATE_ENTRY_RIGHT_DETECT)
        detect_corner_by_edge();

    fill_missing_bound();
}

/* CPU1 完整帧服务循环：每次只处理 CPU0 明确发布的一帧；CPU0 确认消费后才继续。 */
void track_cpu1_service(void)
{
    uint32 served = ipc.req_seq;

    for (;;)
    {
        /* 等 CPU0 发布完整帧。 */
        while (ipc.req_seq == served)
            ipc.cpu1_ticks++;

        __dsync();
        served = ipc.req_seq;
        {
            uint32 frame_start_tick = system_getval();
            trackline();
            /* system_getval() 每 tick 为 10 ns；无符号差值自然支持回绕。 */
            ipc.image_time_us = (system_getval() - frame_start_tick) / 100u;
            /* 该帧处理结束时的 Y 轴累计角，供本帧图传元数据使用。 */
            ipc.gyro_y_angle100 = (int32)(gyro_angle_y_deg * 100.0f);
        }
        __dsync();
        ipc.frame_count++;
        ipc.done_seq = served;

        /* 消费期间保持图像、边线和状态结果不变，避免串口/显示读取到混帧。 */
        while (ipc.ack_seq != served)
            ipc.cpu1_ticks++;
    }
}

/* CPU0 -> CPU1：发布一帧并等待完整图像处理完成。 */
uint32 track_frame_request(void)
{
    uint32 seq = ipc.req_seq + 1u;
    __dsync();
    ipc.req_seq = seq;
    while (ipc.done_seq != seq) { }
    __dsync();
    return seq;
}

/* CPU0 -> CPU1：结果已完成控制、显示和遥测消费。 */
void track_frame_release(uint32 seq)
{
    __dsync();
    ipc.ack_seq = seq;
    __dsync();
}

float *track_raw_deviation(void)
{
    /* 供控制侧读取本帧滤波前偏差；存储留在函数内，保留现有全局接口 */
    static float raw_deviation = 0.0f;
    return &raw_deviation;
}

/* 对外偏差只保留一位小数：不取整到像素，也不改内部滤波状态。
 * 正负都按"远离零"四舍五入到 0.1，避免 -0.04 变成 0.0 和 0.04 变成 0.0
 * 之外的不对称。 */
static float dev_round_1dp(float v)
{
    return (float)((int)(v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f))) * 0.1f;
}

/* 斑马线当帧直行：不调用含静止陀螺仪标定的 track_reset()。 */
static void track_zebra_straight(void)
{
    clear_pending_state();
    track_state = TRACK_STATE_NORMAL;
    track_in_ring = 0;
    reset_ring_state();
    ring_detect_hold_cnt = 0;
    ring_gyro_reset();
    cross_reset_flags();
    left_fold_flag = right_fold_flag = 0;
    left_cross_flag = right_cross_flag = 0;
    deviation = 0.0f;
    deviation_bias = 0.0f;
    *track_raw_deviation() = 0.0f;
    dev_filter_out = 0.0f;
    dev_filter_have = 1;
}

void trackline(void)
{
    if (stop_state == STOP_STATE_BOX) return;

    /* 本帧要加的环岛偏置（带符号，偏差口径像素） */
    float bias_to_apply;
    TrackState_t state_at_frame_start;
    GyroYPhase y_phase_at_frame_start;
    TrackState_t cross_target;
    uint16 frame_cnt_at_start;    /* 本帧中途被 track_reset() 清零时不再跳过 */

    /* 上一帧登记的状态切换在本帧开头生效：
     * 本帧 phase1 / 状态机 / 控制直接按新状态走，上一帧已经用旧状态跑完。 */
    apply_pending_state();
    /* IN 外侧拐点常规确认的锁存也在帧首生效：本帧 phase1、补线、偏置和 inkp
     * 统一按锁存后的口径走，补线从这一帧（切换帧）才开始出现。 */
    apply_pending_inside_latch();
    state_at_frame_start = track_state;
    frame_cnt_at_start = state_frame_cnt;

    /* ---- 陀螺仪辅助出环：每帧先更新累计转角（必须在状态机之前，否则慢一帧）---- */
    /* 按图像帧计数，最后一帧仍锁定，下一帧才恢复元素识别。 */
    if (gyro_y_phase == GYRO_Y_HOLD_NORMAL && track_state == TRACK_STATE_NORMAL)
    {
        if (gyro_y_hold_left == 0U)
            gyro_y_reset();
        else
            --gyro_y_hold_left;
    }
    y_phase_at_frame_start = gyro_y_phase;
    ring_gyro_update();

    /* 短窗抬头触发当帧立即切回 NORMAL，回弹稳定或超时后再保护 5 帧。 */
    if (y_phase_at_frame_start == GYRO_Y_WATCH && gyro_y_phase == GYRO_Y_WAIT_FALL)
    {
        force_normal_from_y_swing();
        /* 本帧剩余流程已按 NORMAL 走，phase2 跳过判据要用新的帧首状态。 */
        state_at_frame_start = track_state;
        frame_cnt_at_start = state_frame_cnt;
    }
    if (gyro_y_phase != GYRO_Y_WATCH)
        clear_pending_state();

/* ---- 0. DETECT 入场静默期倒计时（进 DETECT 那一帧由 NORMAL 分支装填）---- */
    if (ring_detect_hold_cnt)
        ring_detect_hold_cnt--;

    /* ---- 1. 图像前端（二值化 + 第一遍搜线 + 拐点 #1）---- */
    cross_target = track_frame_phase1();

    /* 2026-11-16：DETECT 改为单边单遍搜线，原 phase1_follow_count 点数判据
     * 已随 DETECT→CROSS 一起删除。 */

/* ---- 1.5 停车检测（斑马线扫线，见 stop.c）：横条会产生和十字一样的拐点，不能挪到状态机之后 ---- */
    stop_scan();

    /* ---- 出界保护（见 stop.h 的"出界保护"一节）：必须在起始点搜索之前 ---- */
    stop_scan_oob();

    /* 优先于环岛 / 十字状态机；后续第二遍按 NORMAL 搜线。
     * 斑马线反拖制动期间例外：保持正常循线（只算偏差、只打舵），
     * 不强制清零偏差，见 stop_zebra_braking()。 */
    if (stop_zebra_flag && !stop_zebra_braking())
        track_zebra_straight();

    /* ---- 3. 状态机 ---- */
    state_frame_cnt++;

    switch (track_state)
    {

    /* NORMAL —— 正常循迹 */
// 想写得更细可以试：找不到线时扫远端线，或测边线延伸方向（容易在弯道误判）
    case TRACK_STATE_NORMAL:
    {
        if (normal_zebra_blocks_entry())
        {
            /* 条纹会干扰开口和宽度测量，离开保护后重新积累证据。 */
            memset(normal_ring, 0, sizeof(normal_ring));
            break;
        }

        /* 持续更新参考位置 */
        if (right_ok && curr_right != -1)
            ref_right_pos = curr_right;
        if (left_ok && curr_left != -1)
            ref_left_pos = curr_left;

        /* 坡道锁定期间只走 NORMAL 循线，禁止进入环岛 / 十字 / RISE。 */
        if (gyro_y_phase != GYRO_Y_WATCH)
        {
            memset(normal_ring, 0, sizeof(normal_ring));
            break;
        }

        /* ---- 环岛入口检测：拐点预警（2026-10-23 提到十字判定之前）----
         * 参考工程左入口判据：拐点/十字拐点 + 另一侧（外侧）正常 + 另一侧没有拐点。
         * 右入口按同一判据镜像。
         * ★ 2026-11-06：另加拐点边点数上限——拐点所在边（左环为左边界、
         *   右环为右边界）本帧原始点数必须 <= RING_DETECT_FOLD_EDGE_MAX，
         *   点数过多（绕行过长 / 假钩头）本帧不进 DETECT。
         * ★ 2026-11-16：另一侧不仅看前瞻窗内的 fold/cross 标志，还要求
         *   **整条已搜边上没有任何拐点**（*_any_corner_wide）。这样图里已经有、
         *   但不在前瞻窗里的十字拐点也能挡住环岛入口。DETECT 从此不再切 CROSS，
         *   常规拐点入口在 NORMAL 区分环岛/十字，宽度回升兜底也在 CROSS 观察。
         *   无拐点不等于直线：对侧还须通过真实边线的直线判据，避免普通弯道误入环。 */
        if (ring_entries_left != 0)
        {
            if ((
                    left_fold_flag && right_ok && !(right_fold_flag || right_cross_flag) &&
                    !right_any_corner_wide &&
                    (L_edge_count <= RING_DETECT_FOLD_EDGE_MAX) &&
                    (R_edge_count > 40 && R_edge_count < 60) &&
                    (search_virtual_edge_count(1) < RING_OTHER_FILL_MAX) &&
                    !ring_corner_has_zebra(left_corner_row) &&
                    longest_real_edge_run(right_line) >= TURN_RING_OUTER_MIN_ROWS &&
                    ring_entry_outer_is_straight(right_line)
                ) || turn_ring_entry(0))
            {
                track_state = TRACK_STATE_ENTRY_LEFT_DETECT;
                reset_ring_state();
                ring_detect_hold_cnt = RING_DETECT_HOLD_FRAMES;
                left_lost_flag = 0;
                left_cross_flag = 0;
                break;
            }
            else if ((
                        right_fold_flag && left_ok && !(left_fold_flag || left_cross_flag) &&
                        !left_any_corner_wide &&
                        (R_edge_count <= RING_DETECT_FOLD_EDGE_MAX) &&
                        (L_edge_count > 40 && L_edge_count < 60) &&
                        (search_virtual_edge_count(0) < RING_OTHER_FILL_MAX) &&
                        !ring_corner_has_zebra(right_corner_row) &&
                        longest_real_edge_run(left_line) >= TURN_RING_OUTER_MIN_ROWS &&
                        ring_entry_outer_is_straight(left_line)
                     ) || turn_ring_entry(1))
            {
                track_state = TRACK_STATE_ENTRY_RIGHT_DETECT;
                reset_ring_state();
                ring_detect_hold_cnt = RING_DETECT_HOLD_FRAMES;
                right_lost_flag = 0;
                right_cross_flag = 0;
                break;
            }
        }

        /* 环岛几何已经优先处理；单侧近角在这一关才检查远端出口。 */
        if (cross_entries_left != 0 && normal_cross_entry())
        {
            NormalRingCandidate saved_ring[2];
            /* 切换帧也观察一次，开口和宽度序列跨 NORMAL / CROSS 连续累计。 */
            normal_check_ring_rise();
            memcpy(saved_ring, normal_ring, sizeof(saved_ring));
            track_state = TRACK_STATE_CROSS;
            if (cross_entries_left > 0) cross_entries_left--;
            reset_ring_state();
            memcpy(normal_ring, saved_ring, sizeof(normal_ring));
            cross_reset_flags();
            break;
        }

        /* 漏检时在 NORMAL 观察宽度与展开，进入 CROSS 后继续同一序列。 */
        normal_check_ring_rise();
        confidence_add(0);

        break;
    }

    /* ENTRY_DETECT —— 环岛入口 */
    case TRACK_STATE_ENTRY_LEFT_DETECT:
        {
            if(!left_ok)
            {
                left_lost_flag = 1;
            }
            /* 2026-11-16：DETECT 不再切 CROSS。环岛/十字的区分已经在
             * NORMAL 入口用"另一侧整条边无拐点"完成；这里只负责环岛入口 → RISE。 */

            /* 入场静默期：压住 DETECT → RISE */
            if (track_in_detect_hold())
                break;

            /* 前瞻行宽度 -1 → 双边 → 变窄 → 比本段最小值回升到门槛；
             * 保底：-1 之后见过有效双边、再出现 -1 也切；
             * 2026-11-26：没从 -1 开头，只要双边先变窄再回升到门槛、
             * 之后出现 -1 也切（如 100 → 90 → 96 → -1）。
             * 2026-11-16：RISE 切换延后到下一帧生效；本帧继续用 DETECT 控制，
             * 下一帧 phase1 直接按 RISE 单边找拐点/建接角边，避免同帧两遍。 */
            if (detect_width_pattern()) request_ring_rise(0);
            break;
        }
    case TRACK_STATE_ENTRY_RIGHT_DETECT:
        {
            if (!right_ok)
            {
                right_lost_flag = 1;
            }
            /* 2026-11-16：DETECT 不再切 CROSS（右入口镜像）。 */

            /* 入场静默期 —— 与左入口完全镜像 */
            if (track_in_detect_hold())
                break;

            /* 镜像左入口：同样 -1 → 双边 → 变窄 → 回升，或
             * -1 → 双边 → 再遇 -1 保底；RISE 切换延后一帧。 */
            if (detect_width_pattern()) request_ring_rise(1);
            break;
        }


/* ENTRY_RISE —— 进入 RISE 后累计转角，达到菜单 riang 后切 IN（下一帧生效）。 */
    case TRACK_STATE_ENTRY_LEFT_RISE:
    {
        if (ring_gyro_rise_reached())
        {
            /* 2026-11-16：IN 切换延后到下一帧；本帧继续用 RISE 控制，
             * 下一帧 phase1 直接按 IN 双边搜线。 */
            request_pending_state(TRACK_STATE_LEFT_INSIDE);
            right_lost_flag = 0;
        }

        break;
    }
    case TRACK_STATE_ENTRY_RIGHT_RISE:
        {
            if (ring_gyro_rise_reached())
            {
                request_pending_state(TRACK_STATE_RIGHT_INSIDE);
                left_lost_flag = 0;
            }
            break;
        }
/* LEFT_INSIDE —— 环岛内部（左环） */
    case TRACK_STATE_LEFT_INSIDE:
    {
        /* IN → FOUND 主判据（2026-10-27 改）：从首次确认外侧拐点时
         * 开始累计角度，攒够 ring_gyro_exit_angle 切 FOUND。
         * ★ 排在下面几条之前：切换之后角度还在继续累。
         * ★ 2026-10-29 另加视觉出口（下方）：外侧拐点已见后，右边界点数
         *   从 0 恢复到 IN_FOUND_EDGE_COUNT 以上，立即切 FOUND。
         * ★ 旧的视觉条件（left_follow_mode && right_lost_flag &&
         *   R_edge_count > 100）仍保持删除。 */
        if (ring_gyro_reached())
        {
            track_state = TRACK_STATE_EXIT_LEFT_FOUND;
            reset_ring_state();
            break;
        }
        update_inside_exit_latch();
        /* 视觉补充出口：外侧拐点已确认后，右边界先归 0、再恢复到 90 点以上。
         * 与陀螺仪出口并列，谁先满足谁生效。 */
        /*if (left_follow_mode)
        {
            if (R_edge_count == 0)
                in_outer_zero_seen = 1;
            else if (in_outer_zero_seen && R_edge_count > IN_FOUND_EDGE_COUNT)
            {
                track_state = TRACK_STATE_EXIT_LEFT_FOUND;
                reset_ring_state();
                break;
            }
        }*/
        confidence_add(0);
        break;
    }
    case TRACK_STATE_RIGHT_INSIDE:
        {
            /* IN → FOUND 主判据的右环镜像（2026-10-27 改）：记录起点同样在
             * 首次确认外侧拐点时，攒够角度才切 FOUND。
             * ★ 2026-10-29 另加视觉出口（下方）：外侧拐点已见后，左边界点数
             *   从 0 恢复到 IN_FOUND_EDGE_COUNT 以上，立即切 FOUND。 */
            if (ring_gyro_reached())
            {
                track_state = TRACK_STATE_EXIT_RIGHT_FOUND;
                reset_ring_state();
                break;
            }
            update_inside_exit_latch();
            /* 视觉补充出口的右环镜像：左边界先归 0、再恢复到 90 点以上。 */
            /*if (left_follow_mode)
            {
                if (L_edge_count == 0)
                    in_outer_zero_seen = 1;
                else if (in_outer_zero_seen && L_edge_count > IN_FOUND_EDGE_COUNT)
                {
                    track_state = TRACK_STATE_EXIT_RIGHT_FOUND;
                    reset_ring_state();
                    break;
                }
            }*/
            confidence_add(0);
            break;
        }
    case TRACK_STATE_EXIT_RIGHT_FOUND:
    case TRACK_STATE_EXIT_LEFT_FOUND:
        /* FOUND 按外侧边界 + 标定宽度循线；退出在本帧最终搜线后判断。 */
        break;
    /* CROSS —— 十字路口 */
    case TRACK_STATE_CROSS:
        if (normal_zebra_blocks_entry())
            memset(normal_ring, 0, sizeof(normal_ring));
        else if (cross_target == TRACK_STATE_ENTRY_LEFT_RISE ||
                 cross_target == TRACK_STATE_ENTRY_RIGHT_RISE)
            request_ring_rise((uint8)(cross_target == TRACK_STATE_ENTRY_RIGHT_RISE));
        else if (cross_target != TRACK_STATE_CROSS)
            request_pending_state(cross_target);
        /* 退出放在下面本帧 cross_follow() 之后，不能读取上一帧的退出标志。 */
        break;

    } /* switch (track_state) 结束 */

/* ---- 3.5 DETECT 入场静默期：按 NORMAL 双边循线 ----
 * 静默期内状态机已经在上面判过十字；DETECT 现在单边单遍搜线，phase1 在静默期
 * 仍用 SEARCH_MODE_MIDDLE，第 4 步不再跑 phase2。第 6 步不加偏置且
 * track_in_ring = 0，所以这几帧的基速 / PD / 时间滤波全部按 NORMAL 那一套走。
 * 唯一被静默期压住的是 DETECT → RISE（见上面两个 DETECT 分支）。 */

/* ---- 4. 边线寻找 + 偏差（按最终状态二选一）---- */
    if (track_state == TRACK_STATE_CROSS)
    {
        /* 2026-11-21：CROSS 不再重跑第二遍搜线。
         * phase1 已按本帧入口状态搜过边界；十字的控制中线、远角和退出全部由
         * cross_follow() 自己扫（临时填黑找远角 + 最长白列逐行循线），不读
         * L_edge / R_edge。第二遍只更新调试点数和起点历史，删掉后每帧少一次
         * 完整搜线 + 一次拐点检测。 */
        /* 旧最长白列策略循线，保留远角检测；
         * 远角到达前瞻行下方退出线，或远角连续消失保底成立，cross_break_flag=1，
         * 当帧退出。 */
        deviation = cross_follow();

        if (cross_break_flag && !pending_state_valid)
        {
            track_state = TRACK_STATE_NORMAL;
            cross_reset_flags();
            gyro_y_reset();
        }
    }
    else
    {
        /* 按最终状态选搜索模式（CROSS 已在上面单独处理，不会进这里） */
        uint8 mode2 = (uint8)SEARCH_MODE_MIDDLE;   /* 兜底；下面各状态全覆盖 */

        switch (track_state)
        {
        case TRACK_STATE_NORMAL:
        case TRACK_STATE_LEFT_INSIDE:
        case TRACK_STATE_RIGHT_INSIDE:
        case TRACK_STATE_EXIT_LEFT_FOUND:
        case TRACK_STATE_EXIT_RIGHT_FOUND:
            mode2 = (uint8)SEARCH_MODE_MIDDLE;
            break;

        case TRACK_STATE_ENTRY_RIGHT_RISE:
            mode2 = (uint8)SEARCH_MODE_RIGHT;
            break;

        case TRACK_STATE_ENTRY_LEFT_RISE:
            mode2 = (uint8)SEARCH_MODE_LEFT;
            break;

        /* 两个 DETECT 在**入场静默期**里按 NORMAL 走中线模式：那几帧不切单边循线，
         * 正常双边搜线（见 track.h 的 RING_DETECT_HOLD_FRAMES）。 */
        case TRACK_STATE_ENTRY_LEFT_DETECT:
            mode2 = (uint8)(track_in_detect_hold() ? SEARCH_MODE_MIDDLE
                                                   : SEARCH_MODE_RIGHT);
            break;

        case TRACK_STATE_ENTRY_RIGHT_DETECT:
            mode2 = (uint8)(track_in_detect_hold() ? SEARCH_MODE_MIDDLE
                                                   : SEARCH_MODE_LEFT);
            break;
        }

        /* 第二遍搜线 + 拐点 #2。
         * ★ 2026-11-15：NORMAL / IN / FOUND 在"状态机没有改状态"的帧上，最终
         *   search_mode 和 track_state 都与第一遍相同，第二遍只是把同一张图、
         *   同一套参数再算一遍。这几类帧直接复用第一遍的边界 / 逐行表 / 拐点，
         *   省掉一次完整搜线；状态发生切换的帧（NORMAL→DETECT、IN→FOUND 等）
         *   仍照常重搜（DETECT→RISE、RISE→IN 例外，见下面 2026-11-16 两条）。
         *   ★ 2026-11-21：CROSS 不再有第二遍搜线，已在上面单独走 cross_follow()。
         *   斑马线帧不省：track_zebra_straight() 会把任意状态强拉回 NORMAL，
         *   第一遍可能还是环岛 / 十字口径，必须按 NORMAL 重新搜。
         *   IN 跳过后拐点标志仍来自第一遍 MIDDLE 搜线；第二遍本来也是 MIDDLE，
         *   track_repair_ring_bounds() / 屏幕标注继续读这组标志。
         *   ★ 2026-11-21：IN 外侧拐点确认的锁存改为帧首 pending 生效，
         *   常规确认后 phase1 已按 left_follow_mode = 1 搜线。保底触发当帧
         *   直接用第一遍检出的外角补线，下一帧才切换搜线起始行。
         * ★ 2026-11-16：DETECT 改为单边单遍搜线，**无论状态是否刚切换都不跑
         *   phase2**。帧首已是 DETECT 时 phase1 已经按单边搜过；NORMAL→DETECT
         *   的进入帧 phase1 是 NORMAL MIDDLE，本帧直接复用它的循侧边算控制，
         *   下一帧起 phase1 才切单边。DETECT 不再切 CROSS，所以也不需要第二遍
         *   来刷新对侧拐点。
         * ★ 2026-11-16：稳定 RISE 帧也跳过 phase2。phase1 已按环侧单边找到
         *   拐点，fill_rise_bound() 已在同一遍里完成单边接角和环内续爬，
         *   第二遍只是重复。
         * ★ 2026-11-16：DETECT→RISE / RISE→IN 改为 pending，下一帧生效。
         *   切换帧本身仍停在旧状态（DETECT 或 RISE），因此分别命中上面两条
         *   跳过规则：本帧只跑 phase1，控制用旧状态；下一帧 apply_pending_state()
         *   切到新状态，phase1 再按新状态搜一遍。两个切换帧都不再跑 phase2。 */
        search_mode = (SearchMode_t)mode2;
        {
            /* state_frame_cnt 正常每帧 +1；中途被 reset_ring_state() 清零（如
             * stop_scan() 判到刚离开斑马线时调 track_reset()）说明状态机/搜索
             * 历史已被重置，这一帧不能复用第一遍，必须按最终状态重搜。 */
            uint8 repeat_same_state = (uint8)(state_at_frame_start == track_state &&
                                              !stop_zebra_flag &&
                                              state_frame_cnt ==
                                                  (uint16)(frame_cnt_at_start + 1u));
            /* DETECT 单边单遍：phase1 的结果就是本帧唯一一遍搜线。 */
            uint8 detect_single_pass =
                (uint8)(track_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
                        track_state == TRACK_STATE_ENTRY_RIGHT_DETECT);

            if (!(detect_single_pass ||
                  (repeat_same_state &&
                   (track_state == TRACK_STATE_NORMAL ||
                    track_state == TRACK_STATE_LEFT_INSIDE ||
                    track_state == TRACK_STATE_RIGHT_INSIDE ||
                    track_state == TRACK_STATE_EXIT_LEFT_FOUND ||
                    track_state == TRACK_STATE_EXIT_RIGHT_FOUND ||
                    track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
                    track_state == TRACK_STATE_ENTRY_RIGHT_RISE))))
            {
                track_frame_phase2();
            }
        }

        /* DETECT → RISE 的前瞻行宽度在状态机里（phase1 之后）已经算过；
         * DETECT 已单边单遍搜线，这里不再补算。 */

        /* fhold 后确认丢角或前瞻窗稳定可接管，才登记退出。
         * 本帧保留 FOUND 的控制及检测结果，下帧切换时再复位。 */
        if (track_state == TRACK_STATE_EXIT_LEFT_FOUND ||
            track_state == TRACK_STATE_EXIT_RIGHT_FOUND)
        {
            if (found_visual_exit_reached()) request_pending_state(TRACK_STATE_NORMAL);
        }

        /* 2026-11-16：DETECT 点数判据已删除。DETECT 不再切 CROSS，
         * 单边单遍搜线也不再产生可供"两种搜线方式同时为低"比较的 phase2 点数。 */

/* 这里拿到的是裸偏差：时间滤波统一放在 6.5 步 */
        deviation = calculate_midline_deviation();
    }

    /* Geometry uses 94x60 pixels; retain the original 188-width control units,
     * so saved PD gains, bias and speed thresholds remain usable. */
    deviation *= IMAGE_SCALE;

    /* ---- 6. 环岛偏置 ---- */
    bias_to_apply = 0.0f;

/* ---- 顺便定下"本帧在不在环岛上"（track_in_ring）---- */
    track_in_ring = 1;

    switch (track_state)
    {
    case TRACK_STATE_ENTRY_LEFT_DETECT:
        /* 入口检测：右偏，紧跟右边界。
         * ★ 入场静默期不加这条偏置、也不按环岛算（track_in_ring = 0）——
         *   那几帧是 NORMAL 双边循线，基速 / PD / 滤波都回正常那一套。 */
        if (track_in_detect_hold())
        {
            bias_to_apply = 0.0f;
            track_in_ring = 0;
        }
        else
        {
            bias_to_apply =  ring_bias_detect;
        }
        break;
    case TRACK_STATE_ENTRY_RIGHT_DETECT:
        /* 右环岛入口检测：同一套，左偏，紧跟左边界（静默期同上）。 */
        if (track_in_detect_hold())
        {
            bias_to_apply = 0.0f;
            track_in_ring = 0;
        }
        else
        {
            bias_to_apply = -ring_bias_detect;
        }
        break;
    case TRACK_STATE_ENTRY_LEFT_RISE:
        /* 环岛循线：走环道中线（偏置幅值 0 = 严格走中线） */
        bias_to_apply = -ring_bias_rise;
/* 本帧没找到左边界时再追加一条（菜单里的 riselst） */
        if (!left_ok)
        {
            bias_to_apply -= ring_bias_riselost;
        }
        break;
    case TRACK_STATE_ENTRY_RIGHT_RISE:
        /* 镜像 RISE：正常右偏，丢右边界时再追加 riselst */
        bias_to_apply = ring_bias_rise;
        if (!right_ok)
        {
            bias_to_apply += ring_bias_riselost;
        }
        break;
    case TRACK_STATE_LEFT_INSIDE:
        /* 环内 */
        bias_to_apply = -ring_bias_in;
        /* 外侧拐点已见后用 inif 偏置；双边循线方式保持不变。 */
        if (left_follow_mode)
        {
            bias_to_apply = -ring_bias_inif;
            /* 外侧补线阶段本帧没找到左边界的话，再追加 inlost */
            if (!left_ok)
            {
                bias_to_apply -= ring_bias_inlost;
            }
        }
        break;
    case TRACK_STATE_RIGHT_INSIDE:
        bias_to_apply = ring_bias_in;
        if (left_follow_mode)
        {
            bias_to_apply = ring_bias_inif;
            if (!right_ok)
            {
                bias_to_apply += ring_bias_inlost;
            }
        }
        break;
    case TRACK_STATE_EXIT_LEFT_FOUND:
        /* 出环左边界已找到：右偏，紧跟右边界 */
        bias_to_apply =  ring_bias_found;
        break;
    case TRACK_STATE_EXIT_RIGHT_FOUND:
        /* 镜像左出口：左偏，紧跟左边界 */
        bias_to_apply = -ring_bias_found;
        break;
    case TRACK_STATE_CROSS:
        /* 十字不加环岛偏置。 */
        bias_to_apply = 0;
        track_in_ring = 0;
        break;
    default:
        /* NORMAL（以及以后新增、没在上面 switch 里列出的状态）：不加偏置，回正常那套 */
        bias_to_apply = 0.0f;
        track_in_ring = 0;
        break;
    }

    /* ---- 偏置直接折进 deviation（环岛按正常循迹走）---- */
    deviation_bias = bias_to_apply;
    deviation = deviation + bias_to_apply;

    /* 留存时间滤波前目标；控制侧统一使用最终 deviation。 */
    *track_raw_deviation() = deviation;

/* NORMAL / CROSS / DETECT 静默期连续滤波；环岛状态直接发布供 P 和差速共用。 */
    if (!track_in_ring)
    {
        if (!dev_filter_have)
        {
            dev_filter_out = deviation;
            dev_filter_have = 1;
        }
        else
        {
            /* devfilt 是"上一帧占的百分比"，直接用浮点权重，不再缩成整数。 */
            float w = dev_filter_last_pct * 0.01f;
            dev_filter_out = w * dev_filter_out + (1.0f - w) * deviation;
        }
        deviation = dev_filter_out;
    }
    else
    {
        dev_filter_out = deviation;
        dev_filter_have = 1;
    }

    /* 对外只发布一位小数；内部 dev_filter_out 保留完整精度供下一帧滤波。 */
    deviation = dev_round_1dp(deviation);

    /* 图像补线和偏差滤波不能覆盖斑马线的零目标；离开时也从零历史恢复循迹。
     * 反拖制动期间例外：保留本帧正常算出的偏差，供 control.c 继续打舵。 */
    if (stop_zebra_flag && !stop_zebra_braking())
        track_zebra_straight();

    /* 达到 riang 的当帧已登记切 IN，即使显示仍是 RISE 也不再保持。 */
    track_rise_steer = TRACK_RISE_STEER_NONE;
    if (!stop_zebra_flag && !pending_state_valid && ring_gyro_rise_decides() &&
        (track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
         track_state == TRACK_STATE_ENTRY_RIGHT_RISE))
    {
        track_rise_steer = search_rise_target(NULL, NULL) ? TRACK_RISE_STEER_CORNER
                                                         : TRACK_RISE_STEER_HOLD;
    }
}

/* CPU0 图像区两个输出共用同一套绘制调用；不截取菜单或 dbg 文字。 */
#define TRACK_DRAW_TFT      1u
#define TRACK_DRAW_WIRELESS 2u
static uint8 s_draw_outputs;

void track_draw_point(uint16 x, uint16 y, uint16 color)
{
    if (s_draw_outputs & TRACK_DRAW_TFT) tft180_draw_point(x, y, color);
    if (s_draw_outputs & TRACK_DRAW_WIRELESS) imgtx_draw_point(x, y, color);
}

void track_draw_image_row(uint16 y, uint16 color)
{
    if (s_draw_outputs & TRACK_DRAW_TFT)
        tft180_draw_line(0, y, (uint16)(IMAGE_DISPLAY_W - 1), y, color);
    if (s_draw_outputs & TRACK_DRAW_WIRELESS) imgtx_draw_row(y, color);
}

/* CPU0 在 CPU1 点完帧之后、release 之前调用。img 和 imtx 可以单独开。 */
void track_draw_result(void)
{
    uint8 gray = menu_show_gray();
    const uint8 (*image)[IMAGE_W] = gray ? gray_img : binary_img;

    s_draw_outputs = menu_show_image() ? TRACK_DRAW_TFT : 0u;
    if (imgtx_capture_begin(image, gray)) s_draw_outputs |= TRACK_DRAW_WIRELESS;
    if (!s_draw_outputs) return;

    if (s_draw_outputs & TRACK_DRAW_TFT)
        tft180_show_gray_image(0, 0, image[0], IMAGE_W, IMAGE_H,
                              IMAGE_DISPLAY_W, IMAGE_DISPLAY_H, 0);

    if (track_state == TRACK_STATE_CROSS)
    {
        /* CROSS 画最长白列实测边界和远角标记，不画找远角的迷宫轨迹。 */
        draw_cross_lines();
    }
    else
    {
        int16 row, col;
        draw_edges();
        draw_detected_corners();
        if (search_rise_target(&row, &col) || search_found_target(&row, &col))
            draw_corner_marker(row, col, RGB565_YELLOW);
    }

    draw_center_line();
    draw_dev_row();
    /* stop_update 后的斑马线由 CPU0 主循环最后叠加。 */
}
