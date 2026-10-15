/* track.c */

#include "zf_common_headfile.h"
#include "search.h"
#include "track.h"
#include "stop.h"

/* ---- 全局变量 ---- */
int16 deviation;      /* 本帧交给控制侧的偏差（188 口径，正 = 偏右） */

int16 deviation_bias; /* 本帧环岛偏置（NORMAL / CROSS 为 0，环岛按阶段取值）；控制侧相减得到 D 项偏差 */
int8 dev_clamp_dir;   /* 本帧 rise / in 的方向钳位结果（6.2 步）：非 0 表示已落在这个环岛方向上 */



/* 环岛偏置 7 条本体（哪条管哪些状态见 track.h 的"环岛偏置"） */
float ring_bias_detect;
float ring_bias_rise;
float ring_bias_in;
float ring_bias_found;
float ring_bias_inif;
/* inlost：L_in 循左线模式且本帧没找到左边界时，额外左偏 */
float ring_bias_inlost;
/* riselst：ENTRY_LEFT_RISE 且本帧没找到左边界时，额外左偏
 * 配套改过状态机：RISE 丢左边界不再退回 DETECT（否则加的是 +detect 的右偏） */
float ring_bias_riselost;

/* 偏差时间滤波系数（devfilt，%）：上一帧占的比重。调到 0 偏差会永远停在旧值上 */
float dev_filter_last_pct;

/* 入环宽度门限（gap，像素）：起始行双边间距小于它才放行进 RISE。0 = 永远进不了环 */
float ring_entry_gap_max;

/* 陀螺仪辅助出环（IMU660RA）状态：对外说明见 track.h，规则见 ring_gyro_update() */
float ring_gyro_exit_angle;                     /* 菜单 ring 子页的 rang（度）：累计到它就判出环找到；初值由 menu_init() 填 */
float ring_gyro_rate_dps;                       /* 本帧扣零偏后的 Z 轴角速度（°/s），**只给跑车页读数看**，不参与任何判据 */
static float  ring_gyro_angle_deg     = 0.0f;   /* 本次 RISE 已累计的角度（0~540）：进 RISE 时天然从 0 起算 */
static int16  ring_gyro_bias          = 0;      /* 静止零偏（归一化前的原始值） */
static int8   ring_gyro_turn_sign     = 0;      /* 锁定的转向符号（±1），0 = 还没锁 */
static int8   ring_gyro_cand_sign     = 0;      /* 候选符号（连续同向才升级成锁定的） */
static uint8  ring_gyro_sign_frames   = 0U;     /* 候选符号连续同向的帧数 */
static uint8  ring_gyro_bad_frames    = 0U;     /* 连续无效采样的帧数 */
static uint8  ring_gyro_unlock_frames = 0U;     /* 进 RISE 后还没锁上符号的帧数 */
static uint8  ring_gyro_ready         = 0U;     /* 1 = imu660ra_init() 自检通过 */
static uint8  ring_gyro_fallback_flag = 0U;     /* 1 = 本圈放弃陀螺仪、退回纯视觉（对外口是 ring_gyro_fallback()） */
static uint32 ring_gyro_last_tick     = 0U;     /* 上一帧的 system_getval()，用来算真实帧间隔 */

/* 陀螺仪辅助出环的算法常数（不是菜单参数；现场只标定角度门槛 rang） */
#define RING_GYRO_MAX_TICK        10000000UL  /* 采样间隔上限（system_getval 是 10ns 一拍 ⇒ 0.1s） */
#define RING_GYRO_SIGN_MIN_DPS         25.0f  /* 判方向时的最小角速度：低于它不算"在转"，只是抖 */
#define RING_GYRO_DEAD_DPS              5.0f  /* 积分死区：直线段和抖动不计 */
#define RING_GYRO_SIGN_FRAMES            3U   /* 连续同向几帧才锁定转向符号 */
#define RING_GYRO_UNLOCK_FRAMES         60U   /* 进 RISE 后多少帧还锁不上符号就回退（约 1.2s） */
#define RING_GYRO_BAD_FRAMES             5U   /* 连续几帧采样无效就回退 */
#define RING_GYRO_ANGLE_MAX_DEG       540.0f  /* 累计量钳位上限（度）—— 一整圈半，再多也没意义 */
#define RING_GYRO_MIN_ON_DEG            1.0f  /* 菜单门槛小于它 = 关掉本功能（见 ring_gyro_decides()） */
/* 零偏上限（原始计数，164 ≈ 10°/s）：超了说明标定那一刻车在动，整份丢弃 */
#define RING_GYRO_BIAS_MAX_COUNTS      164

/* 起行（离车近那行，SEARCH_START_ROW = 103）的实时双边间距（像素） */
vint16 start_row_width = -1;
/* 本帧是不是环岛状态（1 = 是）：基速、PD 系数、补线宽度都看它 */
uint8 track_in_ring = 0;
uint8 binary_img[MT9V03X_H][MT9V03X_W];

volatile TrackState_t track_state = TRACK_STATE_NORMAL;

/* 核间协议寄存器本体（字段含义 / 发布顺序见 track.h 的"双核分工"） */
ipc_t ipc;

/* ---- 环岛状态机内部变量 ---- */
static uint16 state_frame_cnt = 0;       // 当前状态持续帧数
static uint8  conf_cnt = 0;              // 置信度累加器（0-255）
static int16  ref_right_pos = 0;         // 参考右边界位置（正常循迹时持续更新）
static int16  ref_left_pos = 0;          // 参考左边界位置

/* 逐行边界查找表 */
static int16 left_line[MT9V03X_H];
static int16 right_line[MT9V03X_H];
uint8 right_lost_flag = 0;
uint8 left_lost_flag = 0;
/* 拐点检测结果（每帧由 detect_corner_by_edge() 刷新） */
static vuint8 left_fold_flag  = 0;        // 左边界环岛拐点（近端第一象限、远端第三象限）
static vuint8 right_fold_flag = 0;        // 右边界环岛拐点（近端第二象限、远端第四象限）
static vuint8 left_cross_flag = 0;        // 左侧检测到十字拐点
static vuint8 right_cross_flag = 0;        // 右侧检测到十字拐点
/* 本帧拐点判到了十字（left/right_cross_flag 的归并结论位）：NORMAL 分支靠它决定进不进 CROSS */
static vuint8 cross_corner_flag = 0;
static vint16 left_corner_row  = 0;
static vint16 left_corner_col  = 0;
static vint16 right_corner_row = 0;
static vint16 right_corner_col = 0;

/* phase1（CPU1）量到的起行参考边界位罼 CPU0  NORMAL 分支更新 ref_*_pos */
static vint16 curr_left  = 0;
static vint16 curr_right = 0;
/* 刚出十字的重入锁存（帧数）：出 CROSS 那一刻置上，之后每帧 -1 */
static uint16 cross_reentry_lock = 0;
/* DETECT 入场静默期的剩余帧数（见 track.h 的 RING_DETECT_HOLD_FRAMES） */
static uint8 ring_detect_hold_cnt = 0;
/* devfilt 的滤波记忆：NORMAL / CROSS 切换当帧用新值重置 */
static int16 dev_filter_out = 0;
static uint8 dev_filter_have = 0;

vuint8 left_follow_mode = 0;       // 循左线模式标志（LEFT_INSIDE 里测到右边界拐点后置位）
/* 环岛补线和单边中线共用 track_width_for_row() 的标定宽度 */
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

/* edge_row_quadrant：另一条边在 [near_row, far_row] 上的向量象限（查逐行查找表） */
static uint8 edge_row_quadrant(const int16 *line, int16 near_row, int16 far_row)
{
    int16 near_col;
    int16 far_col;

    if (near_row < 0 || near_row >= MT9V03X_H) return 0;
    if (far_row  < 0 || far_row  >= MT9V03X_H) return 0;

    near_col = line[near_row];
    far_col  = line[far_row];
    if (near_col == -1 || far_col == -1) return 0;

    return quadrant_of(far_col - near_col, near_row - far_row);
}

/* detect_edge_corner：左右共用同一判据，side_right 决定镜像象限。返回 1 环岛回折 / 2 十字 / 0 无拐点 */
static uint8 detect_edge_corner(const void *edge, uint16 elem_size, uint8 count,
                                const int16 *other_rows, uint8 side_right,
                                int16 *corner_row, int16 *corner_col)
{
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

    /* 窗口可能只看到环岛钩头的上行：先暂存十字，继续找回折 */
    for (scale = 1; scale <= 4; scale++)
    {
        step = CORNER_VECTOR_STEP * scale;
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

            middle_index = start_index + step;
            end_index = middle_index + step;
            start = (const char *)edge + (uint32)start_index * elem_size;
            middle = (const char *)edge + (uint32)middle_index * elem_size;
            end = (const char *)edge + (uint32)end_index * elem_size;
            middle_row = *(const int16 *)middle;

            if (middle_row < IMAGE_H / 2)
                continue;
            near_quadrant = edge_vector_quadrant(edge, elem_size,
                                                 start_index, middle_index);
            far_quadrant = edge_vector_quadrant(edge, elem_size,
                                                middle_index, end_index);
            if (near_quadrant != near_expected ||
                (far_quadrant != fold_expected && far_quadrant != cross_expected))
                continue;
            if (edge_row_quadrant(other_rows, middle_row,
                                 *(const int16 *)end) == far_quadrant)
                continue;
            /* 先筛象限，通过之后才逐点查真实边界的连续性 */
            if (!edge_window_is_continuous(edge, elem_size, start_index, end_index))
                continue;

            start_row = *(const int16 *)start;
            end_row = *(const int16 *)end;
            if (far_quadrant == fold_expected)
            {
                /* 回折前后各至少两行，排除整点滤波或单行抖动造成的假折返 */
                if (start_row - middle_row < 2 || end_row - middle_row < 2)
                    continue;
                /* 同一钩头的长窗口可以覆盖十字候选；远处的另一处回折不能吞掉近处已测到的真十字 */
                if (cross_found &&
                    (middle_index > cross_index + CORNER_VECTOR_STEP * 2 ||
                     cross_index > middle_index + CORNER_VECTOR_STEP * 2))
                    continue;
                *corner_row = middle_row;
                *corner_col = *(const int16 *)(middle + sizeof(int16));
                return 1;
            }

            /* 真十字保留原窗口判据，长窗口只用于环岛回折 */
            if (scale == 1 && !cross_found)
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

/* detect_corner_by_edge：用真实边界检测拐点 */
void detect_corner_by_edge(void)
{
    uint16 i;
    uint8 corner_type;
    int16 corner_row;
    int16 corner_col;
    int16 real_left_by_row[MT9V03X_H];
    int16 real_right_by_row[MT9V03X_H];
    uint8 left_real_count = real_edge_count(L_edge, sizeof(LEFT_EDGE), L_edge_count);
    uint8 right_real_count = real_edge_count(R_edge, sizeof(RIGHT_EDGE), R_edge_count);
    /* 这里不能读 phase1 尚未更新的 left_ok / right_ok */
    uint8 left_current_ok = (uint8)(left_findflag && left_real_count >= 15);
    uint8 right_current_ok = (uint8)(right_findflag && right_real_count >= 15);

    /* 显示查找表保留占位线；几何判据查真实八邻域边界 */
    for (i = 0; i < MT9V03X_H; i++)
    {
        real_left_by_row[i] = -1;
        real_right_by_row[i] = -1;
    }
    for (i = 0; i < L_edge_count; i++)
    {
        if (L_edge[i].flag == 1 && L_edge[i].row >= 0 && L_edge[i].row < MT9V03X_H)
            real_left_by_row[L_edge[i].row] = L_edge[i].col;
    }
    for (i = 0; i < R_edge_count; i++)
    {
        if (R_edge[i].flag == 1 && R_edge[i].row >= 0 && R_edge[i].row < MT9V03X_H)
            real_right_by_row[R_edge[i].row] = R_edge[i].col;
    }

    left_fold_flag = 0;
    right_fold_flag = 0;
    left_cross_flag = 0;
    right_cross_flag = 0;
    cross_corner_flag = 0;

    if (left_real_count >= CORNER_VECTOR_MIN_PTS)
    {
        corner_type = detect_edge_corner(L_edge, sizeof(LEFT_EDGE), L_edge_count,
                                          real_right_by_row, 0, &corner_row, &corner_col);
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
                                          real_left_by_row, 1, &corner_row, &corner_col);
        if (corner_type != 0)
        {
            right_fold_flag = (uint8)(corner_type == 1);
            right_cross_flag = (uint8)(corner_type == 2);
            right_corner_row = corner_row;
            right_corner_col = corner_col;
        }
    }

    /* 沿用双边十字 / 单边十字且另一侧无效的规则；边界有效则取当前帧 */
    if (
            (left_cross_flag && right_cross_flag)   ||
            (left_cross_flag && !right_current_ok)  ||
            (right_cross_flag && !left_current_ok)  ||
            (left_cross_flag && right_fold_flag)    ||
            (right_cross_flag && left_fold_flag)
       )
    {
        cross_corner_flag = 1;
    }
}

/* 在两段向量的公共点画 5x5 色块：环岛绿色，十字品红色 */
static void draw_corner_marker(int16 row, int16 col, uint16 color)
{
    int16 center_x = (int16)((int32)col * (CAMERA_WIDTH / 2) / CAMERA_WIDTH);
    int16 center_y = (int16)((int32)row * (CAMERA_HEIGHT / 2) / CAMERA_HEIGHT);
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
                tft180_draw_point((uint16)x, (uint16)y, color);
        }
    }
}

static void draw_detected_corners(void)
{
    if(left_cross_flag == 1)
    {
        draw_corner_marker(left_corner_row, left_corner_col,RGB565_MAGENTA);
    }
    if(left_fold_flag == 1)
    {
        draw_corner_marker(left_corner_row, left_corner_col,RGB565_GREEN);
    }
    if(right_cross_flag == 1)
    {
        draw_corner_marker(right_corner_row, right_corner_col, RGB565_MAGENTA);
    }

    if(right_fold_flag == 1)
    {
        draw_corner_marker(right_corner_row, right_corner_col, RGB565_GREEN);
    }
}

/* build_row_arrays：把 L_edge[] / R_edge[] 展平成逐行查找表 */
static void build_row_arrays(void)
{
    uint16 row;
    uint8 i;

    for (row = 0; row < MT9V03X_H; row++)
    {
        left_line[row]  = -1;
        right_line[row] = -1;
    }

    for (i = 0; i < L_edge_count; i++)
    {
        if (L_edge[i].flag && L_edge[i].row >= 0 && L_edge[i].row < MT9V03X_H)
            left_line[L_edge[i].row] = L_edge[i].col;
    }
    for (i = 0; i < R_edge_count; i++)
    {
        if (R_edge[i].flag && R_edge[i].row >= 0 && R_edge[i].row < MT9V03X_H)
            right_line[R_edge[i].row] = R_edge[i].col;
    }
}

/* is_edge_valid：判断某侧边界是否有效 */
static uint8 is_edge_valid(uint8 findflag, uint8 edge_count)
{
    return (findflag && edge_count >= 15);
}

/* get_ref_bound_pos：取靠近车体（图像最底部）的边界列坐标 */
static int16 get_ref_bound_pos(uint8 side)
{
    int16 row;
    for (row = MT9V03X_H - 1; row >= 0; row--)
    {
        if (side == 0 && left_line[row] != -1)
            return left_line[row];
        if (side == 1 && right_line[row] != -1)
            return right_line[row];
    }
    return -1;
}

/* start_row_gap：起始行附近左右边界的实时间距（像素；-1 = 取不到双边）。
 * 往上找的行数必须留上限：越往高走透视越窄，量到的宽度就不是入环判据要的口径 */
static int16 start_row_gap(void)
{
    int16 row;
    uint16 i;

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

/* 环岛宽度：detect / found 查逐行标定表；rise / in 用固定半宽 */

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

/* reset_ring_state：重置所有环岛相关内部变量 */
static void reset_ring_state(void)
{
    conf_cnt = 0;
    state_frame_cnt = 0;
    left_follow_mode = 0;
    /* left_lost_flag / right_lost_flag 也在这里清（原来只在各转换点单独清，右环岛入口漏清） */
    left_lost_flag  = 0;
    right_lost_flag = 0;
}

/* ---- 陀螺仪辅助出环（IMU660RA）：从 DETECT 切进 RISE 起累计转角，到门槛判出环 ---- */

/* 清本圈的累计量 / 转向符号 / 回退标志 */
static void ring_gyro_reset(void)
{
    ring_gyro_angle_deg     = 0.0f;
    ring_gyro_turn_sign     = 0;
    ring_gyro_cand_sign     = 0;
    ring_gyro_sign_frames   = 0U;
    ring_gyro_bad_frames    = 0U;
    ring_gyro_unlock_frames = 0U;
    ring_gyro_fallback_flag      = 0U;
}

static uint8 ring_gyro_in_rise(void)
{
    return (uint8)(track_state == TRACK_STATE_ENTRY_LEFT_RISE
                || track_state == TRACK_STATE_ENTRY_RIGHT_RISE);
}

static uint8 ring_gyro_in_found(void)
{
    return (uint8)(track_state == TRACK_STATE_EXIT_LEFT_FOUND
                || track_state == TRACK_STATE_EXIT_RIGHT_FOUND);
}

/* 本圈陀螺仪还算不算数（自检过了、也没回退）。负责"攒角度"和屏幕读数。 */
static uint8 ring_gyro_active(void)
{
    return (uint8)((ring_gyro_ready != 0U) && (ring_gyro_fallback_flag == 0U));
}

/* 陀螺仪这一圈要不要**替状态机拿主意**：健康 && 菜单没把它关掉。 */
static uint8 ring_gyro_decides(void)
{
    return (uint8)((ring_gyro_active() != 0U)
                && (ring_gyro_exit_angle >= RING_GYRO_MIN_ON_DEG));
}

/* 角度门槛到了没有 —— RISE 里那个出口判据。 */
static uint8 ring_gyro_reached(void)
{
    return (uint8)((ring_gyro_decides() != 0U)
                && (ring_gyro_angle_deg >= ring_gyro_exit_angle));
}

/* 每帧一次，由 trackline() 开头调（必须在状态机之前：RISE 那一支本帧就要读它）。 */
static void ring_gyro_update(void)
{
    uint32 tick = system_getval();
    uint32 elapsed = tick - ring_gyro_last_tick;   /* 10ns 一拍 */
    float  rate;
    float  directed;
    int8   sample_sign;

    ring_gyro_last_tick = tick;

    /* 每帧都刷 r 读数（不在环里也刷）；传感器没就绪就一次都不读 */
    if (ring_gyro_ready != 0U)
    {
        imu660ra_get_gyro();
        ring_gyro_rate_dps = ((float)imu660ra_gyro_z - (float)ring_gyro_bias)
                           / imu660ra_transition_factor[1];   /* ±2000dps 档 ⇒ ÷16.4 得 °/s */
    }

    if (ring_gyro_in_rise() == 0U)
    {
        /* 出环确认那一段冻结（留给屏幕看），别的时候一律清零 */
        if (ring_gyro_in_found() == 0U)
            ring_gyro_reset();
        return;
    }
    if (ring_gyro_active() == 0U)
        return;

    rate = ring_gyro_rate_dps;

    /* ---- 采样有效性：帧间隔 0 < dt <= 0.1s、量程之内 ---- */
    if (elapsed == 0U || elapsed > RING_GYRO_MAX_TICK
        || rate <= -2000.0f || rate >= 2000.0f)
    {
        if (++ring_gyro_bad_frames >= RING_GYRO_BAD_FRAMES)
            ring_gyro_fallback_flag = 1U;
        return;
    }
    ring_gyro_bad_frames = 0U;

    /* ---- 方向自适应：连续同向才锁符号（见上面口径 1） ---- */
    if (ring_gyro_turn_sign == 0)
    {
        if (++ring_gyro_unlock_frames >= RING_GYRO_UNLOCK_FRAMES)
        {
            ring_gyro_fallback_flag = 1U;   /* 锁不上方向：这个轴根本没在转，别硬用 */
            return;
        }
        if (rate < RING_GYRO_SIGN_MIN_DPS && rate > -RING_GYRO_SIGN_MIN_DPS)
            return;                    /* 静止 / 抖动不算方向证据 */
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

    /* 积分：只累加锁定方向上的分量 —— 入口那一下车头会反向摆，硬积进去会吃掉几十度 */
    directed = rate * (float)ring_gyro_turn_sign;
    if (directed < RING_GYRO_DEAD_DPS && directed > -RING_GYRO_DEAD_DPS)
        return;
    ring_gyro_angle_deg += directed * (float)elapsed * 0.00000001f;
    if (ring_gyro_angle_deg < 0.0f)
        ring_gyro_angle_deg = 0.0f;
    if (ring_gyro_angle_deg > RING_GYRO_ANGLE_MAX_DEG)
        ring_gyro_angle_deg = RING_GYRO_ANGLE_MAX_DEG;
}

/* all_init() 里调一次：打开 IMU660RA（自检在库里做）并取一次静止零偏 */
void ring_gyro_init(void)
{
    ring_gyro_reset();
    ring_gyro_bias      = 0;
    ring_gyro_rate_dps  = 0.0f;
    ring_gyro_last_tick = system_getval();
    ring_gyro_ready     = (imu660ra_init() == 0U) ? 1U : 0U;
    if (ring_gyro_ready == 0U)
        return;                     /* 没接 / 接错 / 自检不过：以后一次都不读，整套走纯视觉 */
    ring_gyro_calibrate();
}

/* 取静止零偏：16 次求均值。车必须停着；阻塞约 32ms，用空转延时，不依赖中断 */
void ring_gyro_calibrate(void)
{
    int32 sum = 0;
    int32 mean;
    uint8 i;

    ring_gyro_reset();
    if (ring_gyro_ready == 0U)
        return;
    for (i = 0U; i < 16U; i++)
    {
        imu660ra_get_gyro();
        sum += imu660ra_gyro_z;
        system_delay_ms(2U);
    }
    mean = sum / 16;
    if (mean > RING_GYRO_BIAS_MAX_COUNTS || mean < -RING_GYRO_BIAS_MAX_COUNTS)
        return;                     /* 这次没停稳：零偏不动，用上一次的 */
    ring_gyro_bias = (int16)mean;
}

uint16 ring_gyro_angle(void)
{
    return (uint16)ring_gyro_angle_deg;
}

/* 1 = 陀螺仪这一圈没在干活（屏幕显示 VIS）。 */
uint8 ring_gyro_fallback(void)
{
    return (uint8)(ring_gyro_active() == 0U);
}

/* track_reset：把循线状态机拉回 NORMAL（停车放行 / 发车 / 切配置时调） */
void track_reset(void)
{
    track_state = TRACK_STATE_NORMAL;
    reset_ring_state();
    cross_reentry_lock = 0;
    dev_filter_have = 0;
    /* 回正常那套 PD：放行之后车是从 NORMAL 重新开始的，不能带着停车那一刻的环岛系数 */
    track_in_ring = 0;

    /* ★ 陀螺仪辅助出环：发车 / 放行这一刻重取一次静止零偏（2026-10-15 加）。 */
    ring_gyro_calibrate();
}

/* 环岛赛道全宽标定表：下标 = 图像行号 - 首行，单位像素 */
#define RING_WIDTH_FIRST_ROW  45
#define RING_WIDTH_LAST_ROW   102

static const uint8 ring_track_width[RING_WIDTH_LAST_ROW - RING_WIDTH_FIRST_ROW + 1] =
{
     49,  50,  51,  53,  53,  55,  57,  57,  59,  60,  /* 45..54 */
     61,  62,  64,  65,  66,  67,  69,  69,  71,  72,  /* 55..64 */
     73,  74,  76,  77,  79,  80,  81,  82,  84,  84,  /* 65..74 */
     86,  88,  88,  90,  91,  92,  94,  95,  96,  97,  /* 75..84 */
     99,  99, 101, 103, 104, 105, 106, 107, 109, 110,  /* 85..94 */
    111, 112, 114, 114, 116, 118, 119, 121              /* 95..102 */
};

/* rise / in 阶段补线用的固定半宽（×2 = 全宽，见 RING_RISE_IN_HALF_WIDTH） */
#define RING_RISE_IN_HALF_WIDTH  75

#define in_WIDTH_FIRST_ROW 55
#define in_WIDTH_LAST_ROW  102

static const uint8 in_track_width[in_WIDTH_LAST_ROW - in_WIDTH_FIRST_ROW + 1] =
{
     91,  91,  89,  87,  86,  86,  85,  85,  85,  85,  /* 55..64 */
     86,  86,  86,  87,  88,  88,  89,  90,  91,  92,  /* 65..74 */
     93,  94,  95,  96,  97,  98,  99,  99, 101, 102,  /* 75..84 */
    103, 104, 106, 106, 107, 108, 110, 111, 111, 113,  /* 85..94 */
    114, 114, 116, 117, 119, 119, 120, 121             /* 95..102 */
};

/* track_in_detect_hold：本帧是不是 DETECT 的入场静默期 */
uint8 track_in_detect_hold(void)
{
    return (uint8)((ring_detect_hold_cnt > 0) &&
                   (track_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
                    track_state == TRACK_STATE_ENTRY_RIGHT_DETECT));
}

/* track_width_for_row：这一行用的赛道全宽（补线 / 单边中线共用） */
int16 track_width_for_row(int16 row)
{
    const uint8 *table;
    int16        first_row;
    int16        last_row;

    /* 读当前状态：track_in_ring 要到本帧偏差算完才更新 */
    if (track_state == TRACK_STATE_NORMAL || track_state == TRACK_STATE_CROSS ||
        track_in_detect_hold())
        return (int16)(2 * half_track_width);

    switch (track_state)
    {
    case TRACK_STATE_ENTRY_LEFT_RISE:      /* rise：进环过程中，贴着内圈 */
    case TRACK_STATE_ENTRY_RIGHT_RISE:
    case TRACK_STATE_LEFT_INSIDE:          /* in：环内 */
    case TRACK_STATE_RIGHT_INSIDE:
        /* rise / in 用固定半宽 75（全宽 150），不再逐行查表 */
        return (int16)(2 * RING_RISE_IN_HALF_WIDTH);

    default:                               /* detect / found：查逐行标定表 */
        table     = ring_track_width;
        first_row = RING_WIDTH_FIRST_ROW;
        last_row  = RING_WIDTH_LAST_ROW;
        break;
    }

    if (row < first_row) row = first_row;
    if (row > last_row)  row = last_row;
    return (int16)table[row - first_row];
}

/* 补线策略：按当前状态选不同的补线方式 */
static void fill_missing_bound(void)
{
    int16 row;
    /* 两侧用同一套逐行全宽；环内循线锁存 left_follow_mode，方向由状态区分 */

/* DETECT 入场静默期不补线（那几帧按 NORMAL 循线，NORMAL 本来就不补） */
    if (track_in_detect_hold())
        return;

    switch (track_state)
    {
    /* 左入口 / 右环岛循右线 / 左出口：右边界可靠，据此推算缺失的左边界 */
    case TRACK_STATE_ENTRY_LEFT_DETECT:
    case TRACK_STATE_ENTRY_RIGHT_RISE:
    case TRACK_STATE_RIGHT_INSIDE:
    case TRACK_STATE_EXIT_LEFT_FOUND:
        if (track_state == TRACK_STATE_RIGHT_INSIDE && !left_follow_mode)
            break;
        for (row = MT9V03X_H - 1; row >= 0; row--)
        {
            if (left_line[row] == -1 && right_line[row] != -1)
            {
                left_line[row] = right_line[row] - track_width_for_row(row);
                if (left_line[row] < 0) left_line[row] = 0;
                if (L_edge_count < MAX_EDGE_POINTS)
                {
                    L_edge[L_edge_count].row  = row;
                    L_edge[L_edge_count].col  = left_line[row];
                    L_edge[L_edge_count].flag = 1;
                    L_edge_count++;
                }
            }
        }
        break;

    /* 右入口 / 左环岛循左线 / 右出口：左边界可靠，据此推算缺失的右边界 */
    case TRACK_STATE_ENTRY_RIGHT_DETECT:
    case TRACK_STATE_ENTRY_LEFT_RISE:
    case TRACK_STATE_LEFT_INSIDE:
    case TRACK_STATE_EXIT_RIGHT_FOUND:
        if (track_state == TRACK_STATE_LEFT_INSIDE && !left_follow_mode)
            break;
        for (row = MT9V03X_H - 1; row >= 0; row--)
        {
            if (right_line[row] == -1 && left_line[row] != -1)
            {
                right_line[row] = left_line[row] + track_width_for_row(row);
                if (right_line[row] >= IMAGE_W) right_line[row] = IMAGE_W - 1;
                if (R_edge_count < MAX_EDGE_POINTS)
                {
                    R_edge[R_edge_count].row  = row;
                    R_edge[R_edge_count].col  = right_line[row];
                    R_edge[R_edge_count].flag = 1;
                    R_edge_count++;
                }
            }
        }
        break;

    /* 正常和十字不补线（NORMAL 双边都真实才循线，CROSS 走最长白列） */
    case TRACK_STATE_NORMAL:
    case TRACK_STATE_CROSS:
    default:
        break;
    }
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

/* trackline() —— 主处理函数（每帧一次，由 cpu0_main.c 在帧就绪时调用） */
/* 双核分工：phase1 / phase2 跑在 CPU1，它们调到的每一行都不许出现 tft180_* / draw_* */

/* 第一遍：二值化 + 起点搜索 + 边线 + 补线 + 拐点 #1 */
static void track_frame_phase1(void)
{
    /* ---- 1. 二值化 ---- */
    binarize_image(mt9v03x_image, binary_img);
    image_use = binary_img;

/* ---- 2. 边线寻找（按本帧入口状态二选一）---- */
    if (track_state == TRACK_STATE_CROSS)
    {
        /* CROSS 里不跑八邻域，没有原图口径的边界，取不到参考位置 */
        curr_left  = -1;
        curr_right = -1;
/* 十字下没量到宽度：置 -1，别让屏幕和入环判据读到上一帧非 CROSS 的旧值 */
        start_row_width = -1;
    }
    else
    {
        search_mode = SEARCH_MODE_MIDDLE;
        find_start_point(image_use);
        search_neighborhood();
        build_row_arrays();
        detect_corner_by_edge();       /* 取补线前的真实边界点 */

/* 起始行的实时双边宽度，同样只读补线前的真实边界 —— 量到补线宽度就不能用于入环判据 */
        start_row_width = start_row_gap();

        fill_missing_bound();

        left_ok  = is_edge_valid(left_findflag,
                                real_edge_count(L_edge, sizeof(LEFT_EDGE), L_edge_count));
        right_ok = is_edge_valid(right_findflag,
                                real_edge_count(R_edge, sizeof(RIGHT_EDGE), R_edge_count));

        curr_left  = get_ref_bound_pos(0);
        curr_right = get_ref_bound_pos(1);
    }
}

/* 第二遍：CPU0 状态机选定 search_mode 后重新搜线 + 拐点 #2 */
static void track_frame_phase2(void)
{
    clear_find_point();
    find_start_point(image_use);
    search_neighborhood();
    build_row_arrays();

    /* 最终搜索模式下先量真实边界，供本帧屏幕拐点标注使用 */
    detect_corner_by_edge();

    fill_missing_bound();
}

#if TRACK_CPU1_ENABLE
/* 核间握手 —— CPU0 侧：严格乒乓、无锁。用 seq/ack 对号，过期 ack 认不到当前这条；
 * 加锁反而更危险：持锁的一方 trap 会把对方永久死锁 */
static void ipc_run(uint8 cmd, uint8 mode)
{
    uint32 seq;

    ipc.req_cmd  = cmd;
    ipc.req_mode = mode;
    __dsync();                      /* 载荷先于序号 */

    seq = ipc.req_seq + 1u;
    ipc.req_seq = seq;              /* 发布 */

    /* 无条件等（不做超时兜底）：永久卡住说明 CPU1 已 trap，靠屏幕 ipc.cpu1_ticks 还在不在变来分辨 */
    while (ipc.ack_seq != seq) { }

    __dsync();                      /* 结果晚于序号 */
}
#endif
/* 核间握手 —— CPU1 侧：核间服务循环 */
void track_cpu1_service(void)
{
    uint32 served = 0;

    ipc.ack_seq    = 0;             /* 清掉可能存在的过期 ack */
    ipc.phase1_cnt = 0;
    ipc.phase2_cnt = 0;
    ipc.err_seq    = 0;

    for (;;)
    {
        /* 等新命令。cpu1_ticks 写在 DSPR 上，不走 SRI，几乎零成本 */
        while (ipc.req_seq == served)
            ipc.cpu1_ticks++;

        __dsync();                  /* 内存屏障：先拿到新命令，再读载荷 */

        if (ipc.req_seq != served + 1u)
            ipc.err_seq++;          /* 序号不连续：记一笔，不改变流程 */

        if (ipc.req_cmd == IPC_CMD_PHASE1)
        {
            track_frame_phase1();
            ipc.phase1_cnt++;
        }
        else if (ipc.req_cmd == IPC_CMD_PHASE2)
        {
            if (ipc.req_mode != IPC_SEARCH_NONE)
            {
                search_mode = (SearchMode_t)ipc.req_mode;
                track_frame_phase2();
            }
            ipc.phase2_cnt++;
        }
        /* 其他命令：什么都不做，只为保持握手配平 */

        served++;
        ipc.ack_cmd = ipc.req_cmd;
        __dsync();                  /* 内存屏障：先写结果，再递增序号 */
        ipc.ack_seq = served;       /* 发布 */
    }
}

int16 *track_raw_deviation(void)
{
    /* 供控制侧读取本帧滤波前偏差；存储留在函数内，保留现有全局接口 */
    static int16 raw_deviation = 0;
    return &raw_deviation;
}

void trackline(void)
{
    /* 本帧要加的环岛偏置（带符号，偏差口径像素） */
    float bias_to_apply;
    TrackState_t state_at_frame_start = track_state;

    /* ---- 陀螺仪辅助出环：每帧先更新累计转角（必须在状态机之前，否则慢一帧）---- */
    ring_gyro_update();

/* ---- 0. DETECT 入场静默期倒计时 ---- */
    if (ring_detect_hold_cnt)
        ring_detect_hold_cnt--;

    /* ---- 1. 图像前端（二值化 + 第一遍搜线 + 拐点 #1）—— 跑在 CPU1 ---- */
#if TRACK_CPU1_ENABLE
    ipc_run(IPC_CMD_PHASE1, 0);
#else
    track_frame_phase1();
#endif

/* ---- 1.5 停车检测（斑马线扫线，见 stop.c）：横条会产生和十字一样的拐点，不能挪到状态机之后 ---- */
    stop_scan();

    /* ---- 出界保护（见 stop.h 的"出界保护"一节）：必须在起始点搜索之前 ---- */
    stop_scan_oob();

    /* ---- 3. 状态机 ---- */
    state_frame_cnt++;

    /* 十字重入锁存的计时（见 track.h 的 CROSS_REENTRY_LOCK_FRAMES） */
    if (cross_reentry_lock)
        cross_reentry_lock--;

    switch (track_state)
    {

    /* NORMAL —— 正常循迹 */
// 想写得更细可以试：找不到线时扫远端线，或测边线延伸方向（容易在弯道误判）
    case TRACK_STATE_NORMAL:
    {
        /* 持续更新参考位置 */
        if (right_ok && curr_right != -1)
            ref_right_pos = curr_right;
        if (left_ok && curr_left != -1)
            ref_left_pos = curr_left;

        /* 十字：必须排在环岛入口判定之前 —— 反了更危险：车已在正常赛道上、起始行永远有双边，
         * cross_flag 永远立不起来、cross_break_flag 也等不到，车会永久停在 CROSS */

        if (cross_corner_flag && cross_reentry_lock == 0)
        {
            if (stop_zebra_flag)
            {
                cross_corner_flag = 0;
                break;
            }

            track_state = TRACK_STATE_CROSS;
            reset_ring_state();
            cross_reset_flags();
            cross_corner_flag = 0;
            break;
        }

        /* ---- 环岛入口检测：拐点预警 ---- */
        if ((left_fold_flag) && right_ok && !(right_fold_flag || right_cross_flag))
        {
            track_state = TRACK_STATE_ENTRY_LEFT_DETECT;
            reset_ring_state();
            /* 入场静默期（见 track.h 的 RING_DETECT_HOLD_FRAMES）：头几帧什么都不做 */
            ring_detect_hold_cnt = RING_DETECT_HOLD_FRAMES;
            left_lost_flag = 0;
            left_cross_flag = 0;
            break;
        }
        else if ((right_fold_flag) && left_ok && !(left_fold_flag||left_cross_flag))
        {
            track_state = TRACK_STATE_ENTRY_RIGHT_DETECT;
            reset_ring_state();
            ring_detect_hold_cnt = RING_DETECT_HOLD_FRAMES;   /* 同左入口 */
            right_lost_flag = 0;
            right_cross_flag = 0;
            break;
        }
        else
        {
            confidence_add(0);
        }

        /* 十字判定已提到本分支前面，这里不再重复 cross_corner_flag */
        break;
    }

    /* ENTRY_DETECT —— 环岛入口 */
    case TRACK_STATE_ENTRY_LEFT_DETECT:
        {
            if(!left_ok)
            {
                left_lost_flag = 1;
            }
            /* 在循的那一侧出现拐点 → 当十字处理 */
            if(right_fold_flag || right_cross_flag)
            {
                track_state = TRACK_STATE_CROSS;
                reset_ring_state();
                cross_reset_flags();   /* 进 CROSS 就得清那两个标志位，理由同 NORMAL 分支 */
                left_lost_flag = 0;
                /* 这句 break 不能省：否则下面那道入环宽度判据会接着执行 */
                break;
            }
            /* 非丢边那一侧（左环岛 = 右边界）的点数太少 → 当十字处理 */
            if (R_edge_count <= 30)
            {
                track_state = TRACK_STATE_CROSS;
                reset_ring_state();
                cross_reset_flags();
                left_lost_flag = 0;
                break;
            }
            /* 入场静默期：头几帧什么都不做 */
            if (track_in_detect_hold())
                break;

            /* 左边界"消失过又重新出现"只说明车头压到了口子上，再叠一道宽度判据 */
            if (left_lost_flag && left_ok &&
                start_row_width > 0 && start_row_width < (int16)ring_entry_gap_max)
            {
                track_state = TRACK_STATE_ENTRY_LEFT_RISE;
                reset_ring_state();
                left_lost_flag = 0;
            }
            break;
        }
    case TRACK_STATE_ENTRY_RIGHT_DETECT:
            {
            /* 镜像左入口：记录右边界消失；在循的那一侧是左边界 */
            if (!right_ok)
            {
                right_lost_flag = 1;
            }
            if (left_fold_flag || left_cross_flag)
            {
                track_state = TRACK_STATE_CROSS;
                reset_ring_state();
                cross_reset_flags();
                right_lost_flag = 0;
                break;
            }
/* 在循的那一侧是左边界：点数太少 → 十字（阈值 30 的来历见左入口那一支） */
            if (L_edge_count <= 30)
            {
                track_state = TRACK_STATE_CROSS;
                reset_ring_state();
                cross_reset_flags();
                right_lost_flag = 0;
                break;
            }
/* 入场静默期 —— 与左入口完全镜像 */
            if (track_in_detect_hold())
                break;

            /* 右边界恢复且起始行间距收窄后，才进入循右线阶段 */
            if (right_lost_flag && right_ok &&
                start_row_width > 0 && start_row_width < (int16)ring_entry_gap_max)
            {
                track_state = TRACK_STATE_ENTRY_RIGHT_RISE;
                reset_ring_state();
                right_lost_flag = 0;
            }
            break;
        }


/* ENTRY_LEFT_RISE —— 环岛循左线阶段（合并了原 RISE + PEAK + INSIDE + EXIT） */
    case TRACK_STATE_ENTRY_LEFT_RISE:
    {
/* 陀螺仪辅助出环：从 DETECT 切进来那一帧起累计转角，到门槛直接判出环找到 */
        if (ring_gyro_reached())
        {
            track_state = TRACK_STATE_EXIT_LEFT_FOUND;
            reset_ring_state();
            right_lost_flag = 0;
            break;
        }
        /* ---- 超时保护 ---- */
        if (state_frame_cnt > (ring_gyro_decides() ? RING_TIMEOUT_RISE_GYRO : RING_TIMEOUT_RISE_FRAMES))   /* 失效时 210 帧，陀螺仪拿主意时 400 帧（见 track.h 的 RING_TIMEOUT_RISE_*） */
           {
               track_state = TRACK_STATE_NORMAL;   // 或回 DETECT（看策略）
               reset_ring_state();
               right_lost_flag = 0;
               break;
           }
        /* ---- 左边界丢失：留在 RISE 并减偏置。注意这一支没有 reset_ring_state()：
         * 清了会把超时兜底一起归零，丢线帧每来一次就重新计时，永远等不到 210 ---- */
        if (!left_ok)
            break;
        if(!right_ok || R_edge_count < 100)
        {
            right_lost_flag = 1;
        }
        /* 陀螺仪拿主意时不走这条视觉出口：否则 RISE 常常只转几十度就结束，角度门槛永远轮不到 */
        else if (ring_gyro_decides() == 0U && right_lost_flag && right_ok)
        {
            track_state = TRACK_STATE_LEFT_INSIDE;
            reset_ring_state();
            right_lost_flag = 0;
        }

        break;
    }
    case TRACK_STATE_ENTRY_RIGHT_RISE:
        {
            /* 陀螺仪辅助出环：左入口那一支的镜像，到门槛直接判出环找到 */
            if (ring_gyro_reached())
            {
                track_state = TRACK_STATE_EXIT_RIGHT_FOUND;
                reset_ring_state();
                left_lost_flag = 0;
                break;
            }
/* 超时口径同左入口：陀螺仪参与时放宽，传感器不可用时仍是 210 */
            if (state_frame_cnt > (ring_gyro_decides() ? RING_TIMEOUT_RISE_GYRO : RING_TIMEOUT_RISE_FRAMES))
            {
                track_state = TRACK_STATE_NORMAL;
                reset_ring_state();
                left_lost_flag = 0;
                break;
            }
            /* 右边界丢失时留在 RISE，帧计数继续走，由 riselst 追加右偏 */
            if (!right_ok)
                break;
            if (!left_ok || L_edge_count < 100)
            {
                left_lost_flag = 1;
            }
/* 同左入口：陀螺仪拿主意时不走这条视觉出口 */
            /*else if (ring_gyro_decides() == 0U && left_lost_flag && left_ok)
            {
                track_state = TRACK_STATE_RIGHT_INSIDE;
                reset_ring_state();
                left_lost_flag = 0;
            }*/
            break;
        }
/* LEFT_INSIDE —— 环岛内部（左环） */
    case TRACK_STATE_LEFT_INSIDE:
    {
        if (right_fold_flag || right_cross_flag)
        {
            left_follow_mode = 1;
            right_lost_flag = 0;
        }
        if (!right_ok)
        {
            right_lost_flag = 1;
        }
        /* ---- 前几帧保护：只保护下面的出环判定，不再拦上面的拐点 ---- */
        if (state_frame_cnt < 5)
        {
            break;
        }
        /* 出环条件：已进入循左线模式 + 右边界"曾经丢失过" + 现在恢复 */
        if (left_follow_mode && right_lost_flag && right_ok)
        {
            confidence_add(1);
            if (conf_cnt >= RING_CONF_EXIT_DONE)
            {
                 track_state = TRACK_STATE_EXIT_LEFT_FOUND;
                 reset_ring_state();
                 right_lost_flag = 0;
                 left_follow_mode = 0;
            }
        }
        else
        {
            confidence_add(0);
        }
        break;
    }
    case TRACK_STATE_RIGHT_INSIDE:
        {
            /* 复用现有循线锁存：右环岛里它表示循右线，状态复位时同样清零 */
            if (left_fold_flag || left_cross_flag)
            {
                left_follow_mode = 1;
                left_lost_flag = 0;
            }
            if (!left_ok)
            {
                left_lost_flag = 1;
            }
            /* 和左环岛一致：先记录拐点和丢线，前 5 帧只保护出环判定 */
            if (state_frame_cnt < 5)
            {
                break;
            }
            if (left_follow_mode && left_lost_flag && left_ok)
            {
                confidence_add(1);
                if (conf_cnt >= RING_CONF_EXIT_DONE)
                {
                    track_state = TRACK_STATE_EXIT_RIGHT_FOUND;
                    reset_ring_state();
                    left_lost_flag = 0;
                    left_follow_mode = 0;
                }
            }
            else
            {
                confidence_add(0);
            }
            break;
        }
    case TRACK_STATE_EXIT_RIGHT_FOUND:
    {
        /* 镜像左出口：右边界再次丢失后，双边恢复才回 NORMAL */
        if (!right_ok)
        {
            right_lost_flag = 1;
        }
        if (right_lost_flag && left_ok && right_ok)
        {
            track_state = TRACK_STATE_NORMAL;
            right_lost_flag = 0;
            reset_ring_state();
        }
        break;
    }
    case TRACK_STATE_EXIT_LEFT_FOUND:
        {
            if (!left_ok)
            {
                left_lost_flag = 1;
            }
            if(left_lost_flag && right_ok && left_ok)
            {
                track_state = TRACK_STATE_NORMAL;
                left_lost_flag = 0;
                reset_ring_state();
            }
            break;
        }
    /* CROSS —— 十字路口。出路口那几帧若又被拐点拉回 CROSS，cross_flag 就永远立不起来，车会永久停在里面 */
    case TRACK_STATE_CROSS:
    {
        if(cross_break_flag == 1)
        {
            track_state = TRACK_STATE_NORMAL;
            /* 这里必须 cross_reset_flags()，不能只把 cross_break_flag 清 0 */
            cross_reset_flags();
            cross_nearest_double_row = -1;
/* 压住重入，等路口的拐点从画面下半区走出去 */
            cross_reentry_lock = CROSS_REENTRY_LOCK_FRAMES;
        }
        break;
    }

    } /* switch (track_state) 结束 */

/* ---- 4. 边线寻找 + 偏差（按最终状态二选一）---- */
    if (track_state == TRACK_STATE_CROSS)
    {
/* 十字循线：最长白列扫线法一条龙做完（出界 + 丢线兜底 + 逐行 + 偏差） */
        deviation = cross_follow();

/* 这一帧没有第二遍搜线，但**仍然照发 PHASE2**（带 IPC_SEARCH_NONE）：省掉会让握手配平失效 */
#if TRACK_CPU1_ENABLE
        ipc_run(IPC_CMD_PHASE2, IPC_SEARCH_NONE);
#endif
    }
    else
    {
        /* 按最终状态选搜索模式 */
        uint8 mode2 = (uint8)SEARCH_MODE_MIDDLE;   /* 兜底；下面 10 个状态全覆盖 */

        switch (track_state)
        {
        case TRACK_STATE_NORMAL:
        case TRACK_STATE_CROSS:
            mode2 = (uint8)SEARCH_MODE_MIDDLE;
            break;

        case TRACK_STATE_LEFT_INSIDE:
            mode2 = (uint8)(left_follow_mode ? SEARCH_MODE_LEFT : SEARCH_MODE_MIDDLE);
            break;

        case TRACK_STATE_RIGHT_INSIDE:
            /* 锁存复用现有变量：右环岛按右边界循线 */
            mode2 = (uint8)(left_follow_mode ? SEARCH_MODE_RIGHT : SEARCH_MODE_MIDDLE);
            break;

        case TRACK_STATE_ENTRY_RIGHT_RISE:
        case TRACK_STATE_EXIT_LEFT_FOUND:
            mode2 = (uint8)SEARCH_MODE_RIGHT;
            break;

        case TRACK_STATE_ENTRY_LEFT_RISE:
        case TRACK_STATE_EXIT_RIGHT_FOUND:
            mode2 = (uint8)SEARCH_MODE_LEFT;
            break;

/* 两个 detect 的入场静默期里按 NORMAL 走中位模式：那几帧不切单边循线，正常双边搜线 */
        case TRACK_STATE_ENTRY_LEFT_DETECT:
            mode2 = (uint8)(track_in_detect_hold() ? SEARCH_MODE_MIDDLE
                                                   : SEARCH_MODE_RIGHT);
            break;

        case TRACK_STATE_ENTRY_RIGHT_DETECT:
            mode2 = (uint8)(track_in_detect_hold() ? SEARCH_MODE_MIDDLE
                                                   : SEARCH_MODE_LEFT);
            break;
        }

        /* 第二遍搜线 + 拐点 #2（跑 CPU1，track_frame_phase2()） */
#if TRACK_CPU1_ENABLE
        ipc_run(IPC_CMD_PHASE2, mode2);
#else
        search_mode = (SearchMode_t)mode2;
        track_frame_phase2();
#endif

/* 这里拿到的是裸偏差：时间滤波统一放在 6.5 步 */
        deviation = calculate_midline_deviation();
    }

    /* ---- 6. 环岛偏置 ---- */
    bias_to_apply = 0.0f;

/* ---- 顺便定下"本帧在不在环岛上"（track_in_ring）---- */
    track_in_ring = 1;

    switch (track_state)
    {
    case TRACK_STATE_ENTRY_LEFT_DETECT:
        /* 入口检测：右偏，紧跟右边界 */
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
        /* 右环岛入口检测：同一套，左偏，紧跟左边界（静默期同上） */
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
        /* 循线模式（右边界折了改循线）之后推翻上面的，额外左偏；幅度是菜单里的 inif */
        if(left_follow_mode)
        {
            bias_to_apply = -ring_bias_inif;
            /* 循左线模式里本帧没找到左边界的话，再追加 inlost */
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
        /* 十字：保留现有的 +5 偏置 */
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
    deviation_bias = (int16)bias_to_apply;
    deviation = (int16)((float)deviation + bias_to_apply);

    /* ---- 6.2 rise / in 阶段的方向一致钳位 ---- */
    dev_clamp_dir = 0;
    if ((track_state == TRACK_STATE_ENTRY_RIGHT_RISE ||
         track_state == TRACK_STATE_RIGHT_INSIDE) && deviation < 0)
    {
        deviation = 0;
        dev_clamp_dir = 1;      /* 右环岛钳位：本帧不左打 */
    }
    else if ((track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
              track_state == TRACK_STATE_LEFT_INSIDE) && deviation > 0)
    {
        deviation = 0;
        dev_clamp_dir = -1;     /* 左环岛钳位：本帧不右打 */
    }

    /* P 项使用本帧裸偏差；切换时不额外滤波或限速 */
    *track_raw_deviation() = deviation;

/* NORMAL / CROSS / 左右 DETECT 切换当帧重置原有 devfilt 记忆，避免旧偏差延续到下一帧。 */
    if (!track_in_ring)
    {
        if (!dev_filter_have ||
            (state_at_frame_start != track_state &&
             (state_at_frame_start == TRACK_STATE_NORMAL ||
              state_at_frame_start == TRACK_STATE_CROSS ||
              state_at_frame_start == TRACK_STATE_ENTRY_LEFT_DETECT ||
              state_at_frame_start == TRACK_STATE_ENTRY_RIGHT_DETECT) &&
             (track_state == TRACK_STATE_NORMAL ||
              track_state == TRACK_STATE_CROSS ||
              track_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
              track_state == TRACK_STATE_ENTRY_RIGHT_DETECT)))
        {
            dev_filter_out = deviation;
            dev_filter_have = 1;
        }
        else
        {
            int16 w = (int16)(dev_filter_last_pct + 0.5f);
            dev_filter_out = (int16)(((int32)w * dev_filter_out
                                      + (100 - w) * (int32)deviation
                                      + 50) / 100);
        }
        deviation = dev_filter_out;
    }
    else
    {
        dev_filter_out = deviation;
        dev_filter_have = 1;
    }
/* ---- 7. 屏幕显示（调试用）---- gate 管**整块**，不能只包其中几行 */
    if (menu_show_image())
    {
        /* 底图二选一：menu_show_gray() = 1 时画二值化前的原始灰度图 */
        tft180_show_gray_image(0, 0,
            (uint8*)(menu_show_gray() ? (void*)mt9v03x_image : (void*)binary_img),
            MT9V03X_W, MT9V03X_H,
            MT9V03X_W / 2, MT9V03X_H / 2, 0);

        if (track_state == TRACK_STATE_CROSS)
        {
            /* CROSS 画十字扫线自己的结果：红/蓝双边界 + 两条长白列 */
            draw_cross_lines();
        }
        else
        {
/* CROSS 不跑八邻域搜线，L_edge / R_edge 还是 NORMAL 的残留，别画 */
            draw_edges();
            draw_detected_corners();
        }

        draw_center_line();

        /* 前瞻行（菜单 devrow 选中的那行）：在图像上画出来 */
        draw_dev_row();
    }

    /* ---- 8. 蓝牙回传边界点（disp 子页 bt 开关）---- */
    bt_send_boundary();
}
