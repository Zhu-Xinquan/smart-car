/* search.c */
#include "search.h"
#include "track.h"          /* 环岛状态与逐行补线宽度 */
#include "zf_device_tft180.h"

// ==================== 全局变量 ====================
SearchMode_t search_mode = SEARCH_MODE_MIDDLE;  // 默认中线模式，可外部修改
LEFT_EDGE  L_edge[MAX_EDGE_POINTS];
RIGHT_EDGE R_edge[MAX_EDGE_POINTS];
uint8 L_edge_count = 0;
uint8 R_edge_count = 0;
/* NORMAL 本帧补线点数：flag==2 的屏幕边缘占位点，见 search.h 的声明。 */
uint16 normal_fill_left = 0;
uint16 normal_fill_right = 0;
uint16 normal_fill_total = 0;
uint8 dire_left = 0;
uint8 dire_right = 0;
uint8 L_search_amount = MAX_EDGE_POINTS;
uint8 R_search_amount = MAX_EDGE_POINTS;
uint8 left_findflag = 0;
uint8 right_findflag = 0;
/* 本帧退出标志：任一侧远角到达前瞻行下方退出线，或远角消失保底成立时置 1。 */
uint8 cross_break_flag = 0;
uint8 cross_flag = 0;
int16 L_start_x = 0;
int16 L_start_y = 0;
int16 R_start_x = 0;
int16 R_start_y = 0;
uint8 (*image_use)[IMAGE_W] = NULL;
uint8 last_threshold = 220;
/* 2026-11-22：改回整幅全局 Otsu。三项阈值永远相同，保留 top/bottom
 * 只是为了不破坏外部诊断读数；last_threshold = 本帧整幅实际使用的阈值。 */
uint8 last_threshold_top = 220;
uint8 last_threshold_bottom = 220;
int16 center_col;
int16 midline_by_row[IMAGE_H];
int half_track_width = TRACK_HALF_WIDTH;   // 普通循迹/十字固定半宽；环岛由 track_width_for_row() 按阶段取
int wide_flag;
int trend;
/* 每次搜线重置；仅 NORMAL 双起点缺失时允许偏差窗口跟随远端真实边线。 */
static uint8 normal_double_seed_missing = 0;
typedef struct {
    int16 first;
    int16 last;
    int16 center;
    int16 delta;
    uint8 valid;
    uint8 blocked;
} NormalLaneContext;

static uint8 normal_continue_lane(int16 row, NormalLaneContext *lane,
                                  int16 left_anchor, int16 right_anchor,
                                  int16 *first_out, int16 *last_out,
                                  uint8 *virtual_left, uint8 *virtual_right);
static int16 normal_white_anchor(int16 row, int16 col, int16 inward);
static uint8 normal_pixel_passable(uint8 (*img)[IMAGE_W], int16 row, int16 col);
static uint8 maze_trace_step(int16 *row, int16 *col, uint8 *direction,
                               uint8 side_right, int16 min_row, uint8 virtual_border);
/* 起点行的两个辅助函数定义在文件后半段，前面的起点搜索 / 补线先用声明。 */
static int16 dev_servo_row(void);
static int16 search_scan_start_row(void);
typedef struct {
    int16 row;
    int16 col;
    uint8 direction;
    uint8 valid;
} MazeTraceLoop;

/* 起步可能先原地转向，以首次移动后的完整状态识别闭环。 */
static uint8 maze_trace_closed(MazeTraceLoop *loop, int16 row, int16 col, uint8 direction)
{
    if (loop->valid)
        return (uint8)(loop->row == row && loop->col == col && loop->direction == direction);
    loop->row = row;
    loop->col = col;
    loop->direction = direction;
    loop->valid = 1;
    return 0;
}

/* 近端白区用于缺起点恢复及其他几何判据，与左右固定行起点分开保存。 */
static uint8 normal_seed_history_valid = 0;
static uint8 normal_seed_prepared = 0;
static int16 normal_seed_first = 0;
static int16 normal_seed_last = IMAGE_W - 1;
static int16 normal_seed_col = IMAGE_W / 2;
/* NORMAL 固定行参考：-1 表示在本侧屏幕边缘附近等待实边重入。
 * 同帧复用实测结果，不把上一遍补线起点当作上一帧测量。 */
static int16 normal_start_ref[2] = { -1, -1 };
static int16 normal_start_cols[2];
static uint8 normal_start_initialized = 0;
static uint8 normal_start_frame_ready = 0;
/* 上一遍搜线实际使用的起点行。起始行一变（RISE→IN 提行 / 拐点确认后恢复），
 * 近端白区历史就要清掉，在新行上重新找起点。 */
static int16 last_scan_start_row = SEARCH_START_ROW;
static uint8 ring_probe_active = 0;
static uint8 ring_probe_history_valid = 0;
typedef struct {
    uint8 seed_history_valid;
    uint8 seed_prepared;
    int16 seed_first;
    int16 seed_last;
    int16 seed_col;
    int16 start_ref[2];
    int16 start_cols[2];
    uint8 start_initialized;
    uint8 start_frame_ready;
    int16 scan_start_row;
    int16 start[4];
    uint8 find[2];
    uint8 direction[2];
    uint8 double_seed_missing;
} RingProbeHistory;
static RingProbeHistory ring_probe_history;
static RingProbeHistory ring_probe_saved_history;
static int16 ring_raw_left_by_row[IMAGE_H];
static int16 ring_raw_right_by_row[IMAGE_H];
/* FOUND 循侧（外侧）逐行选中的点是不是真实边界（flag==1）。
 * 0 = recover_missing_edge() 沿屏幕边缘补出的占位点；只用于发布 IsFind，
 * FOUND 的中线由最终外侧 ± 逐行标定宽度推出，不合成内侧。 */
static uint8 outer_left_real_by_row[IMAGE_H];
static uint8 outer_right_real_by_row[IMAGE_H];

static uint8 track_ring_found_state(void)
{
    return (uint8)(track_state == TRACK_STATE_EXIT_LEFT_FOUND ||
                   track_state == TRACK_STATE_EXIT_RIGHT_FOUND);
}

/* IN 按 NORMAL 双边寻线，但保留环内自己的几何补线和中线算法。
 * RISE 仍走单边接角边 + 固定半宽合成中线。 */
static uint8 inside_state(void)
{
    return (uint8)(track_state == TRACK_STATE_LEFT_INSIDE ||
                   track_state == TRACK_STATE_RIGHT_INSIDE);
}

static void save_ring_probe_history(RingProbeHistory *history)
{
    history->seed_history_valid = normal_seed_history_valid;
    history->seed_prepared = normal_seed_prepared;
    history->seed_first = normal_seed_first;
    history->seed_last = normal_seed_last;
    history->seed_col = normal_seed_col;
    memcpy(history->start_ref, normal_start_ref, sizeof(normal_start_ref));
    memcpy(history->start_cols, normal_start_cols, sizeof(normal_start_cols));
    history->start_initialized = normal_start_initialized;
    history->start_frame_ready = normal_start_frame_ready;
    history->scan_start_row = last_scan_start_row;
    history->start[0] = L_start_x;
    history->start[1] = L_start_y;
    history->start[2] = R_start_x;
    history->start[3] = R_start_y;
    history->find[0] = left_findflag;
    history->find[1] = right_findflag;
    history->direction[0] = dire_left;
    history->direction[1] = dire_right;
    history->double_seed_missing = normal_double_seed_missing;
}

static void restore_ring_probe_history(const RingProbeHistory *history)
{
    normal_seed_history_valid = history->seed_history_valid;
    normal_seed_prepared = history->seed_prepared;
    normal_seed_first = history->seed_first;
    normal_seed_last = history->seed_last;
    normal_seed_col = history->seed_col;
    memcpy(normal_start_ref, history->start_ref, sizeof(normal_start_ref));
    memcpy(normal_start_cols, history->start_cols, sizeof(normal_start_cols));
    normal_start_initialized = history->start_initialized;
    normal_start_frame_ready = history->start_frame_ready;
    last_scan_start_row = history->scan_start_row;
    L_start_x = history->start[0];
    L_start_y = history->start[1];
    R_start_x = history->start[2];
    R_start_y = history->start[3];
    left_findflag = history->find[0];
    right_findflag = history->find[1];
    dire_left = history->direction[0];
    dire_right = history->direction[1];
    normal_double_seed_missing = history->double_seed_missing;
}

/* 原图兜底观测使用独立历史；结束后由既有 CROSS phase1 覆盖临时边界。 */
void search_begin_ring_probe(void)
{
    save_ring_probe_history(&ring_probe_saved_history);
    if (ring_probe_history_valid)
        restore_ring_probe_history(&ring_probe_history);
    normal_start_frame_ready = 0;
    ring_probe_active = 1;
}

void search_end_ring_probe(void)
{
    save_ring_probe_history(&ring_probe_history);
    ring_probe_history_valid = 1;
    restore_ring_probe_history(&ring_probe_saved_history);
    ring_probe_active = 0;
}

uint8 search_in_ring_probe(void)
{
    return ring_probe_active;
}

static uint8 normal_tracks_start_points(void)
{
    return (uint8)((track_state == TRACK_STATE_NORMAL || ring_probe_active) &&
                   search_mode == SEARCH_MODE_MIDDLE);
}

static void reset_near_lane_history(void)
{
    normal_seed_history_valid = 0;
    normal_seed_prepared = 0;
    normal_seed_first = 0;
    normal_seed_last = IMAGE_W - 1;
    normal_seed_col = IMAGE_W / 2;
}

void search_begin_frame(void)
{
    normal_start_frame_ready = 0;
}

void search_reset_history(void)
{
    ring_probe_history_valid = 0;
    reset_near_lane_history();
    normal_start_ref[0] = normal_start_ref[1] = -1;
    normal_start_initialized = 0;
    search_begin_frame();
}

/* 目标由 CPU1 每遍搜线刷新，CPU0 在已有 phase 握手后读取。 */
static vuint8 rise_target_valid = 0;
static vint16 rise_target_row = -1;
static vint16 rise_target_col = -1;
static vint16 rise_target_border_col = -1; /* 与拐点同帧的环侧黑带内沿（归一化坐标） */
static volatile TrackState_t rise_target_state = TRACK_STATE_NORMAL;
/* 最近的有效角只用于下一次搜索，不作为丢角帧的补线目标。列坐标已镜像归一。 */
static int16 rise_last_target_row = -1;
static int16 rise_last_target_col;
/* RISE 的入口拐点（归一化坐标）给 FOUND 初次搜角作位置参考。
 * RISE→IN、IN→FOUND 保留，退出环岛或进入新一圈时清零。 */
static int16 rise_corner_row = -1;
static int16 rise_corner_col;
/* FOUND 先确认本帧拐点，再沿最近实际检出的位置跟踪；失配不沿用旧坐标。 */
static int16 found_last_target_row = -1;
static int16 found_last_target_col;
static vuint8 found_target_valid = 0;
static vint16 found_target_row = -1;
static vint16 found_target_col = -1;
static volatile TrackState_t found_target_state = TRACK_STATE_NORMAL;

void search_reset_rise_history(void)
{
    rise_last_target_row = -1;
    rise_target_valid = 0;
    found_last_target_row = -1;
    found_target_valid = 0;
    /* RISE→IN 和 IN→FOUND 要保留入口角参考；进入新一圈或退出时清空。 */
    if (track_state != TRACK_STATE_LEFT_INSIDE &&
        track_state != TRACK_STATE_RIGHT_INSIDE &&
        track_state != TRACK_STATE_EXIT_LEFT_FOUND &&
        track_state != TRACK_STATE_EXIT_RIGHT_FOUND)
        rise_corner_row = -1;
}

/* 起点扫描及迷宫寻线保留两列安全余量；补黑至少三列，内沿才在可爬范围内。
 * 这是访问邻域所需的余量，不能随图像尺寸直接减半。 */
#define RISE_BORDER_COLS       3
#define RISE_BORDER_MAX_COLS   (IMAGE_W / 8)
#define RISE_BORDER_MIN_ROWS   2
/* 黑带宽度判据（连续几列黑）单独保留 3 列，不跟拐点步长走：
 * 它判的是画面边缘黑块的宽度，和拐点向量取多长的采样臂是两件事。 */
#define RISE_BORDER_BLACK_WIDTH 3
/* RISE 用于补线的拐点向量步长单独定义（见 track.h 的 CORNER_VECTOR_STEP_RISE）；
 * 通用拐点检测用 CORNER_VECTOR_STEP，IN 阶段另用更短的 CORNER_VECTOR_STEP_IN。 */
#define RISE_CORNER_STEP       CORNER_VECTOR_STEP_RISE
#define RISE_CORNER_MAX_STEP   (3 * RISE_CORNER_STEP)
#define RISE_CORNER_MIN_STEP   2
#define RISE_CORNER_WINDOW     (2 * (RISE_CORNER_MAX_STEP + 1) + 1)
#define RISE_CORNER_MIN_IN     ((4 + IMAGE_SCALE - 1) / IMAGE_SCALE)
/* 向量叉积为面积量，按图像缩放倍数的平方换算：12 / 4 = 3。 */
#define RISE_CORNER_MIN_SCORE  ((12 + IMAGE_SCALE * IMAGE_SCALE - 1) / (IMAGE_SCALE * IMAGE_SCALE))
#define RISE_CORNER_JITTER_TOLERANCE 1 /* compressed-image pixels */
#define RING_TARGET_TRACE_END_ROW 1  /* 保留邻域访问余量，给画面顶部的拐点多留两行远臂 */
#define RISE_TARGET_MIN_FAR_UP 2
#define RISE_TARGET_MIN_FAR_IN 2
#define RISE_TARGET_MIN_ROW_GAP 3
#define RISE_TARGET_TRACK_ROWS 12   /* 94x60 图像，最近有效角上下各 12 行 */
#define RISE_TARGET_TRACK_COLS 18   /* 左右各 18 列 */
/* RISE 顶部白缝（94×60）：缝口窄，下一行可向下张开。 */
#define RISE_GAP_MAX_WIDTH      5
#define RISE_GAP_MAX_FLARE      8
#define RISE_GAP_TRACK_ROWS     4
#define RISE_GAP_TRACK_COLS     6
/* FOUND 初次以 RISE 入口角作参考，后续使用更小的局部窗口。 */
#define FOUND_TARGET_TRACK_ROWS 12  /* 94x60 图像，参考角上下各 12 行 */
#define FOUND_TARGET_TRACK_COLS 18  /* 左右各 18 列 */
/* 锁定后只在最近实测角附近续找，避免跳到另一条横臂。 */
#define FOUND_FOLLOW_ROWS        6
#define FOUND_FOLLOW_COLS        8
#define RISE_TRACE_MAX_STEPS    (4 * (IMAGE_W + IMAGE_H))
/* FOUND 仅在原几何找不到目标时使用短窗。距离均为 94x60 图像像素。 */
#define FOUND_CORNER_STEP       4
#define FOUND_CORNER_MIN_NEAR_IN 3  /* 至少 3 列横臂，避免接纳一两像素台阶 */
#define FOUND_CORNER_MAX_NEAR_UP 2
#define FOUND_CORNER_MIN_FAR_UP  2

/* ---- 前瞻行（舵机偏差计算行）：菜单 devrow 仍按“距原起始行上方多少行”显示；
 *      内部行号 = 固定基准 51 - devrow / IMAGE_SCALE，不随 SEARCH_START_ROW 变化。 ---- */
float dev_row_above;
/* 本帧舵机偏差实际取段行：CPU1 每帧在 dev_five_rows() 里写，CPU0 画前瞻行读。
 * 与菜单 devrow 算出的前瞻行一致。 */
static volatile int16 dev_steering_row = -1;
/* cross_reached_normal / cross_start_row_live / out_point（十字退出的三个状态量） */

/* 十字逐行边界与实测标志：补线参与中线，但不能冒充真实边界。 */
static int16 cross_row_left[IMAGE_H];
static int16 cross_row_right[IMAGE_H];
static uint8 cross_left_real[IMAGE_H];
static uint8 cross_right_real[IMAGE_H];
/* 从填黑图的同侧连续轮廓生成拐点profile，不要求画面中列始终为白色。 */
static int16 cross_profile_left[IMAGE_H];
static int16 cross_profile_right[IMAGE_H];
static uint8 cross_profile_left_real[IMAGE_H];
static uint8 cross_profile_right_real[IMAGE_H];
/* 逐行表只能保留一个交点，另存有序轮廓以保留横边和同一行的回折段。 */
typedef struct {
    uint8 row;
    uint8 col;
} CrossTracePoint;
static CrossTracePoint cross_trace_points[2][CROSS_TRACE_MAX_STEPS];
static uint16 cross_trace_count[2];
static uint8 cross_trace_visited[2][IMAGE_H];
/* 最长白列的候选与实际爬线分开保存，不能用候选改写原始边线点数。 */
static int16 cross_exit_edge[2][IMAGE_H];
static uint8 cross_exit_real[2][IMAGE_H];
static uint8 cross_exit_pair[IMAGE_H];
static int16 cross_white_col = -1;
static int16 cross_white_top = -1;
/* 旧扫线策略本帧最近的真实双边行；与远角退出历史分开。 */
int16 cross_nearest_double_row = -1;
typedef struct {
    int16 row;
    int16 col;
    uint8 valid;
} CrossCorner;
static uint8 cross_far_corner_supported(uint8 side, CrossCorner corner);
static CrossCorner cross_near_corner[2];
static CrossCorner cross_far_corner[2];
static CrossCorner cross_far_previous[2];
/* 2026-11-21：单侧近十字拐点入场确认（search_cross_far_corner）已经在本帧
 * 原图上跑过一次 cross_detect_far_corners()。把远角结果暂存下来，进入 CROSS
 * 后 cross_follow() 直接复用，不再在同一帧重扫一遍。
 * ★ 只在同一帧有效：每次 search_track_edges() 开头清 0；
 *   cross_reset_flags()（入场时调用）**不清**这组缓存。 */
static uint8 cross_far_prechecked = 0;
static CrossCorner cross_far_precheck[2];
/* 裁边出口是白通道，不是远角；单独缓存白列和支撑段，绝不伪造远角。 */
typedef struct {
    int16 col;
    int16 top;
    int16 row;
    uint8 side;
} CrossClippedExit;
#define CROSS_NO_CLIPPED_SIDE  2U
static CrossClippedExit cross_clipped_precheck;
static uint8 cross_clipped_side = CROSS_NO_CLIPPED_SIDE;
static uint8 cross_clipped_missing_frames = 0;
/* 裁边出口刚离开画面边缘时，用最近一次实测的远端白区匹配本帧通道。 */
typedef struct {
    int16 row;
    int16 first;
    int16 last;
} CrossClippedPassage;
static CrossClippedPassage cross_clipped_passage = { -1, -1, -1 };
/* 两核按现有 phase 握手串行访问：CROSS 填黑共用保存区，完成后恢复原图。 */
static uint8 cross_saved_border[2][IMAGE_H][CROSS_BORDER_MAX_COLS];
static int16 cross_live_border[2];
static void cross_pad_borders(int16 border[2]);
static void cross_restore_borders(const int16 border[2]);
static void cross_mark_border_points(void);
/* FOUND 的拐点几何直接复用十字远角的横沿/退台判据。 */
static uint8 cross_remote_tip(uint8 side, const int16 *edge, const uint8 *real,
                               int first, int last, CrossCorner *corner);
/* 远角行号只允许随车辆前进向近端增加，避免通过十字后把上方新道路
 * 的黑边重新当成当前十字远角。 */
static int16 cross_far_high_row[2] = { -1, -1 };
/* 保底退出用：已确认过远角后，连续多少帧两侧都检不到远角。 */
static uint8 cross_far_missing_frames = 0;

/* ==================== 爬线位置有效性 ==================== */

/* process_to_image_row() / process_to_image_col() 已删除（2026-09-20） */

/* 爬线位置有效性：四周各留 1~2 像素内缩。
 * 内缩保证这些邻居下标不越界，也避开最外圈最不可信的像素。 */
static uint8 process_search_position_valid(int16 row, int16 col)
{
    return (uint8)(row > 0 &&
                   row < IMAGE_H - 1 &&
                   col > 1 &&
                   col < IMAGE_W - 2);
}

/* 记一个爬线步进边界点数组（原图坐标，直接存）。 */
static void append_left_edge_point(int16 row, int16 col)
{
    if (row < 0 || row >= IMAGE_H || col < 0 || col >= IMAGE_W)
        return;
    if (L_edge_count >= MAX_EDGE_POINTS)
        return;
    if (L_edge_count > 0 &&
        L_edge[L_edge_count - 1].row == row &&
        L_edge[L_edge_count - 1].col == col)
        return;                     /* 同一个点不重复记 */

    L_edge[L_edge_count].row  = row;
    L_edge[L_edge_count].col  = col;
    L_edge[L_edge_count].flag = 1;
    L_edge_count++;
}

static void append_right_edge_point(int16 row, int16 col)
{
    if (row < 0 || row >= IMAGE_H || col < 0 || col >= IMAGE_W)
        return;
    if (R_edge_count >= MAX_EDGE_POINTS)
        return;
    if (R_edge_count > 0 &&
        R_edge[R_edge_count - 1].row == row &&
        R_edge[R_edge_count - 1].col == col)
        return;

    R_edge[R_edge_count].row  = row;
    R_edge[R_edge_count].col  = col;
    R_edge[R_edge_count].flag = 1;
    R_edge_count++;
}

/* ==================== 大津法（整幅压缩图） ==================== */
/* 每隔一行一列抽样（94x60 共 47*30 个样本）。保留原来的单精度概率、
 * 累加及方差公式，避免因代数改写或倒数乘法改变近似平局的阈值。
 * 只由 CPU1 顺序调用；直方图放静态区，不占用 CPU1 的小栈。 */
static uint16 otsu_threshold(const uint8 *data)
{
    static int pixel_count[256];
    int pixel_sum = 0;
    uint32 gray_sum = 0;
    float w0 = 0.0f, u0tmp = 0.0f;
    float delta_max = 0.0f;
    uint16 threshold = 0;
    int row, col, level;

    if (data == NULL)
        return 0;

    memset(pixel_count, 0, sizeof(pixel_count));
    for (row = 0; row < IMAGE_H; row += 2)
    {
        const uint8 *line = data + row * IMAGE_W;
        for (col = 0; col < IMAGE_W; col += 2)
        {
            uint8 gray = line[col];
            pixel_count[gray]++;
            gray_sum += gray;
        }
        pixel_sum += col / 2;  /* col 每取一个样本加 2，只在行末累计一次。 */
    }

    /* 保留运行时除数，避免快速浮点把常量除法换成近似倒数乘法。 */
    const float sample_count = (float)pixel_sum;
    const float gray_mean = (float)gray_sum / sample_count;
    for (level = 0; level < 256; level++)
    {
        float probability, w1, u0, u1, u1tmp, u, delta;
        int count = pixel_count[level];

        /* 空桶不改变 w0/u0tmp，方差与上一档相同，不会通过严格 >。 */
        if (count == 0)
            continue;
        probability = (float)count / sample_count;
        w0 += probability;
        u0tmp += (float)level * probability;
        w1 = 1.0f - w0;
        if (w0 <= 0.0f || w1 <= 0.0f)
            continue;

        u1tmp = gray_mean - u0tmp;
        u0 = u0tmp / w0;
        u1 = u1tmp / w1;
        u  = u0tmp + u1tmp;
        delta = w0 * (u0 - u) * (u0 - u) + w1 * (u1 - u) * (u1 - u);
        if (delta > delta_max)
        {
            delta_max = delta;
            threshold = (uint16)level;
        }
    }
    return threshold;
}

/* otsuThreshold：整幅图的 Otsu（对外接口保持不变；偏置在 binarize_image 里加）。 */
uint16 otsuThreshold(uint8 *image)
{
    return otsu_threshold(image);
}

void threshold_image(uint8 imageIn[IMAGE_H][IMAGE_W],
                     uint8 imageOut[IMAGE_H][IMAGE_W],
                     uint16 Threshold)
{
    int16 i, j;

    for (i = 0; i < IMAGE_H; i++)
    {
        for (j = 0; j < IMAGE_W; j++)
        {
            /* 与 22 的 Image_Binarization() 完全同口径：
             *   灰度 > 阈值 → 白（背景），否则 → 黑（赛道边线）。
             *   注意极性：暗 -> 边线(BLACK)，亮 -> 平坦区域(WHITE)；
             *   黑白反了就把这里的判断反过来。 */
            imageOut[i][j] = (imageIn[i][j] > Threshold) ? WHITE : BLACK;
        }
    }
}

/* ==================== 8 邻域形态学滤波 ==================== */
#define MORPH_WHITE_MAX      7
#define MORPH_WHITE_MIN      5

/* 进入主循环前，先保存前两行的横向三像素白点数。 */
static void morph_init_row_counts(const uint8 *line, uint8 *counts)
{
    int col;
    for (col = 1; col < IMAGE_W - 1; col++)
        counts[col] = (uint8)((line[col - 1] == WHITE) + (line[col] == WHITE) +
                              (line[col + 1] == WHITE));
}

/* 黑点的 8 个邻居全白才抹白，白点邻域中白点 <= 5 才填黑。
 * 只读滤波前的像素：前两行用缓存的横向计数，下一行尚未被写入。
 * 最外圈不改，但仍参与内圈的邻域计数。 */
void binary_img_Filter(uint8 img[IMAGE_H][IMAGE_W])
{
    static uint8 row_counts[2][IMAGE_W];
    uint8 *prev = row_counts[0];
    uint8 *curr = row_counts[1];
    int row, col;

    if (img == NULL)
        return;

    morph_init_row_counts(img[0], prev);
    morph_init_row_counts(img[1], curr);
    for (row = 1; row < IMAGE_H - 1; row++)
    {
        uint8 *dst = img[row];
        const uint8 *next = img[row + 1];
        int left_white = next[0] == WHITE;
        int center_white = next[1] == WHITE;
        uint8 *swap;

        for (col = 1; col < IMAGE_W - 1; col++)
        {
            int right_white = next[col + 1] == WHITE;
            int next_count = left_white + center_white + right_white;
            int total = prev[col] + curr[col] + next_count;

            /* 旧上一行的这一列用完了，原地存下一行的计数。 */
            prev[col] = (uint8)next_count;
            left_white = center_white;
            center_white = right_white;

            /* total 包含中心；中心是白色时，把它从判据中扣掉。 */
            if (total >= MORPH_WHITE_MAX && dst[col] == BLACK)
                dst[col] = WHITE;
            else if (total <= MORPH_WHITE_MIN + 1 && dst[col] == WHITE)
                dst[col] = BLACK;
        }

        swap = prev;
        prev = curr;
        curr = swap;
    }
}

/* 【函数】binary_img_filter_4
 * 4 邻域二值滤波（2026-10-28 加，逻辑同参考代码 Bin_Image_Filter）：
 *   · 黑点(0) 的四邻域里有 3 个以上白点 → 抹白（孤立黑噪点）；
 *   · 白点(255) 的四邻域里少于 2 个白点 → 填黑（孤立白噪点）。
 * ★ 参考代码是 0/1 二值、直接对邻域求和；本工程 WHITE=255，
 *   所以改成数"白邻居个数"，判据仍是 >2 / <2。
 * ★ 与参考代码一样原地处理：上、左邻点可能刚被本函数改过。
 *   这与上面的 binary_img_Filter() 用行缓存读原始值不同，
 *   是按参考代码的行为原样移植的。 */
void binary_img_filter_4(uint8 img[IMAGE_H][IMAGE_W])
{
    sint16 nr;
    sint16 nc;

    if (img == NULL)
        return;

    for (nr = 1; nr < IMAGE_H - 1; nr++)
    {
        for (nc = 1; nc < IMAGE_W - 1; nc++)
        {
            uint8 white_cnt = (uint8)((img[nr - 1][nc] == WHITE)
                                    + (img[nr + 1][nc] == WHITE)
                                    + (img[nr][nc + 1] == WHITE)
                                    + (img[nr][nc - 1] == WHITE));

            if (img[nr][nc] == BLACK && white_cnt > 2)
                img[nr][nc] = WHITE;
            else if (img[nr][nc] == WHITE && white_cnt < 2)
                img[nr][nc] = BLACK;
        }
    }
}

void filter_lines(int type, int strength)
{
    void *edge;
    uint16 elem_size = (uint16)sizeof(LEFT_EDGE);
    uint16 num;
    int half;
    uint16 first;
    static float tmp[MAX_EDGE_POINTS][2];
    if (strength < 3) strength = 3;
    if (strength % 2 == 0) strength++;
    half = strength / 2;
    if (type == 0) { edge = (void *)L_edge; num = L_edge_count; }
    else if (type == 1) { edge = (void *)R_edge; num = R_edge_count; }
    else return;
    if (num > MAX_EDGE_POINTS) num = MAX_EDGE_POINTS;
    if (num < 3) return;

    /* 只平滑 flag==1 的连续实线；flag==2 的屏幕边缘补点保留原坐标。 */
    first = 0;
    while (first < num)
    {
        uint16 end, i;
        const char *point = (const char *)edge + (uint32)first * elem_size;
        if (*(const uint8 *)(point + 2 * sizeof(int16)) != 1)
        {
            first++;
            continue;
        }
        end = first;
        while (end < num)
        {
            point = (const char *)edge + (uint32)end * elem_size;
            if (*(const uint8 *)(point + 2 * sizeof(int16)) != 1) break;
            end++;
        }
        if (end - first >= 3)
        {
            for (i = first; i < end; i++)
            {
                float sum_row = 0.0f, sum_col = 0.0f;
                int count = 0;
                int j;
                for (j = -half; j <= half; j++)
                {
                    int idx = (int)i + j;
                    if (idx >= first && idx < end)
                    {
                        point = (const char *)edge + (uint32)idx * elem_size;
                        sum_row += *(const int16 *)point;
                        sum_col += *(const int16 *)(point + sizeof(int16));
                        count++;
                    }
                }
                tmp[i][0] = sum_row / count;
                tmp[i][1] = sum_col / count;
            }
            for (i = first; i < end; i++)
            {
                char *output = (char *)edge + (uint32)i * elem_size;
                *(int16 *)output = (int16)tmp[i][0];
                *(int16 *)(output + sizeof(int16)) = (int16)tmp[i][1];
            }
        }
        first = end;
    }
}

/* Reference sampling compression: keep one pixel from each 2x2 block. */
void compress_image(uint8 source[CAMERA_HEIGHT][CAMERA_WIDTH],
                    uint8 target[IMAGE_H][IMAGE_W])
{
    uint16 row;
    uint16 col;
    for (row = 0; row < IMAGE_H; row++)
        for (col = 0; col < IMAGE_W; col++)
            target[row][col] = source[row * IMAGE_SCALE][col * IMAGE_SCALE];
}

void binarize_image(uint8 gray_img[IMAGE_H][IMAGE_W],
                    uint8 binary_img[IMAGE_H][IMAGE_W])
{
    int16 offset;
    int16 otsu_global;
    int16 th_global;

    if (gray_img == NULL || binary_img == NULL)
        return;

    offset = menu_get_otsu_offset();

    /* 2026-11-22：整幅图统一用一个全局 Otsu 阈值（由前瞻行上下分区改回）。 */
    otsu_global = (int16)otsuThreshold((uint8 *)gray_img);

    /* 加菜单偏置并夹到 0~255。 */
    th_global = (int16)(otsu_global + offset);
    if (th_global < 0)   th_global = 0;
    if (th_global > 255) th_global = 255;

    /* 三项诊断量都记同一个全局阈值。 */
    last_threshold        = (uint8)th_global;
    last_threshold_top    = (uint8)th_global;
    last_threshold_bottom = (uint8)th_global;

    threshold_image(gray_img, binary_img, (uint16)th_global);

    /* 4 邻域孤立点清理（参考代码 Bin_Image_Filter）。
     * 和下面 8 邻域形态学滤波是两套独立开关；2026-10-29 起关闭，
     * 去噪点统一走下面的形态学滤波。 */
#if ENABLE_BIN_FILTER_4
    binary_img_filter_4(binary_img);
#endif

    /* 相机最右列（col = IMAGE_W-1）可能是模块暗列/边缘无效列：
     * 灰度显示是隔列采样，只显示到 IMAGE_W-2，所以肉眼看不到它；
     * 但形态学滤波在处理 IMAGE_W-2 这一列时会把它当右邻点——
     * 它若是黑的，会把 IMAGE_W-2 的白点填黑，形成屏幕最右边那条假黑列。
     * 这里在滤波前把最右列复制成左邻列：
     *   · 左邻白 → 右列也白，最后可显示列不会被误填黑；
     *   · 左邻本来就是黑（真实边界）→ 右列保持黑，不影响。
     * 找起点本来就从 col=2 扫到 col<IMAGE_W-2，最外列不参与，无副作用。 */
#if ENABLE_MORPH_FILTER
    {
        int16 row;
        for (row = 0; row < IMAGE_H; row++)
            binary_img[row][IMAGE_W - 1] = binary_img[row][IMAGE_W - 2];
    }
    binary_img_Filter(binary_img);
#endif

    image_use = binary_img;
}

/* ==================== 寻找起始点（状态机控制） ==================== */
/* 直接在压缩后的 94x60 二值图上搜索，边线、拐点和逐行中线均使用处理坐标。 */
/* 黑侧相邻列或上方三邻域有黑色支撑，才不是孤立黑点。 */
static uint8 edge_seed_supported(uint8 (*img)[IMAGE_W], int16 row,
                                 int16 black_col, int16 outward)
{
    return (uint8)(img[row][black_col + outward] == BLACK ||
                   img[row - 1][black_col] == BLACK ||
                   img[row - 1][black_col - 1] == BLACK ||
                   img[row - 1][black_col + 1] == BLACK);
}

/* 保持原起点黑白跳变和孤立黑点判据，供初始化与逐行恢复共用。 */
static int16 find_edge_seed_from_col(uint8 (*img)[IMAGE_W], int16 row,
                                    uint8 side, int16 base_col)
{
    int16 col;
    if (img == NULL || row <= 0 || row >= IMAGE_H - 1) return -1;
    if (base_col <= 1 || base_col >= IMAGE_W - 2) return -1;
    if (side == 0)
    {
        for (col = base_col - 1; col > 1; col--)
        {
            if (img[row][col] == BLACK && img[row][col + 1] == WHITE)
            {
                if (!edge_seed_supported(img, row, col, -1)) return -1;
                return col + 1;
            }
        }
    }
    else
    {
        for (col = base_col + 1; col < IMAGE_W - 2; col++)
        {
            if (img[row][col] == BLACK && img[row][col - 1] == WHITE)
            {
                if (!edge_seed_supported(img, row, col, 1)) return -1;
                return col - 1;
            }
        }
    }
    return -1;
}

/* DETECT左环循右侧、右环循左侧；MIDDLE 与单边搜索共用
 * （DETECT 现在 phase1 直接单边，不再有第二遍）。 */
static int16 detect_recovery_side(void)
{
    if (track_state == TRACK_STATE_ENTRY_LEFT_DETECT &&
        (search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_RIGHT)) return 1;
    if (track_state == TRACK_STATE_ENTRY_RIGHT_DETECT &&
        (search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_LEFT)) return 0;
    return -1;
}

static int16 find_edge_seed_on_row(uint8 (*img)[IMAGE_W], int16 row, uint8 side)
{
    int16 base = IMAGE_W / 2;
    if ((((track_state == TRACK_STATE_NORMAL || track_state == TRACK_STATE_CROSS ||
         track_in_detect_hold() || track_ring_dual_edges()) &&
          search_mode == SEARCH_MODE_MIDDLE) || detect_recovery_side() >= 0) &&
        normal_seed_history_valid)
        base = normal_seed_col;
    return find_edge_seed_from_col(img, row, side, base);
}

/* search_row_real_bounds — 在指定行上按寻线起点搜索的黑白跳变判据取
 * 左右两边的真实边界（与 find_start_point() 用的 find_edge_seed_from_col() 同口径）。
 * 任意一侧没有真实边界时，该侧和返回值都按无效处理：
 *   *left_col / *right_col 置 -1，函数返回 0；两边都有且 left < right 才返回 1。 */
uint8 search_row_real_bounds(int16 row, int16 *left_col, int16 *right_col)
{
    int16 base = normal_seed_history_valid ? normal_seed_col : IMAGE_W / 2;
    int16 l;
    int16 r;

    if (image_use == NULL)
    {
        if (left_col)  *left_col  = -1;
        if (right_col) *right_col = -1;
        return 0;
    }

    l = find_edge_seed_from_col(image_use, row, 0, base);
    r = find_edge_seed_from_col(image_use, row, 1, base);
    if (left_col)  *left_col  = l;
    if (right_col) *right_col = r;
    return (uint8)(l >= 0 && r >= 0 && r > l);
}

/* Only a black pixel surrounded by eight WHITE pixels is traversable noise.
 * In particular, a one-pixel-wide connected separator is still a barrier. */
static uint8 normal_pixel_passable(uint8 (*img)[IMAGE_W], int16 row, int16 col)
{
    int16 dy, dx;
    if (img[row][col] == WHITE) return 1;
    if (row <= 0 || row >= IMAGE_H - 1 || col <= 0 || col >= IMAGE_W - 1)
        return 0;
    for (dy = -1; dy <= 1; dy++)
        for (dx = -1; dx <= 1; dx++)
            if ((dy != 0 || dx != 0) && img[row + dy][col + dx] != WHITE)
                return 0;
    return 1;
}

/* Choose a complete near white interval before looking for either border.
 * Starting the two scans on opposite sides of a black hook can pair two roads.
 * Prefer the interval that still owns the preceding near center; if that center
 * is black, require overlap and choose the closest center of a substantial run. */
static uint8 normal_select_seed(uint8 (*img)[IMAGE_W], int16 row)
{
    int16 col = 2;
    int16 best_first = -1, best_last = -1;
    int16 reference = normal_seed_history_valid ? normal_seed_col : IMAGE_W / 2;
    int best_score = 32767;
    int second_score = 32767;
    if (!normal_seed_history_valid && !normal_pixel_passable(img, row, reference))
        return 0; /* With no established road, a black center is ambiguous. */
    while (col < IMAGE_W - 2)
    {
        int16 first, last, middle;
        int score;
        while (col < IMAGE_W - 2 && !normal_pixel_passable(img, row, col)) col++;
        first = col;
        while (col < IMAGE_W - 2 && normal_pixel_passable(img, row, col)) col++;
        last = (int16)(col - 1);
        if (last - first + 1 < NORMAL_LANE_MIN_WIDTH) continue;
        if (normal_seed_history_valid &&
            (last < normal_seed_first || first > normal_seed_last)) continue;
        middle = (int16)((first + last) / 2);
        score = middle - reference;
        if (score < 0) score = -score;
        if (reference >= first && reference <= last) score -= IMAGE_W;
        if (score < best_score)
        {
            second_score = best_score;
            best_score = score;
            best_first = first;
            best_last = last;
        }
        else if (score < second_score)
            second_score = score;
    }
    if (best_first < 0) return 0;
    if (!normal_pixel_passable(img, row, reference) && second_score - best_score <= 2)
        return 0; /* A symmetric split through the old center has no safe owner. */
    /* Include the visible margin when a run reaches the scan limit. */
    while (best_first > 0 && normal_pixel_passable(img, row, (int16)(best_first - 1))) best_first--;
    while (best_last < IMAGE_W - 1 && normal_pixel_passable(img, row, (int16)(best_last + 1))) best_last++;
    if (normal_seed_history_valid &&
        best_last - best_first > normal_seed_last - normal_seed_first + NORMAL_LANE_WIDEN_STEP)
    {
        /* A junction opening cannot move the remembered near center into the
         * adjacent lane. Keep its already established footprint in that run. */
        int16 width = (int16)(normal_seed_last - normal_seed_first);
        int16 first = (int16)(normal_seed_col - width / 2);
        if (first < best_first) first = best_first;
        if (first + width > best_last) first = (int16)(best_last - width);
        best_first = first;
        best_last = (int16)(first + width);
    }
    normal_seed_first = best_first;
    normal_seed_last = best_last;
    normal_seed_col = (int16)((best_first + best_last) / 2);
    if (normal_seed_col < 2) normal_seed_col = 2;
    if (normal_seed_col > IMAGE_W - 3) normal_seed_col = IMAGE_W - 3;
    normal_seed_history_valid = 1;
    return 1;
}

/* 同列两点隔着至少三行连续黑色时，属于同一黑带的上下两面。
 * 普通左右边在尖端的一像素接触仍按相接处理，不能撤掉整段真实边界。
 * 只检查局部黑段，不能用整个黑色连通域归属（正常左右边也可能在远端相连）。 */
static uint8 points_share_black_edge(int16 row, int16 col, int16 other_row, int16 other_col)
{
    int16 first, last, sample, axis;
    if (image_use == NULL || !IN_BOUNDS(row, col) || !IN_BOUNDS(other_row, other_col)) return 0;
    if (abs(col - other_col) <= 1 && abs(row - other_row) >= 4)
    {
        first = row < other_row ? row : other_row;
        last = row > other_row ? row : other_row;
        for (axis = (col < other_col ? col : other_col);
             axis <= (col > other_col ? col : other_col); axis++)
        {
            for (sample = (int16)(first + 1); sample < last; sample++)
                if (image_use[sample][axis] != BLACK) break;
            if (sample == last) return 1;
        }
    }
    return 0;
}

/* 普通几何检测沿用原始坐标重合口径；补线专用接触规则见下方。 */
static uint8 point_on_other_edge(uint8 side, int16 row, int16 col)
{
    uint16 i;
    uint16 count = side ? L_edge_count : R_edge_count;
    for (i = 0; i < count; i++)
        if ((side ? L_edge[i].flag : R_edge[i].flag) &&
            (side ? L_edge[i].row : R_edge[i].row) == row &&
            (side ? L_edge[i].col : R_edge[i].col) == col)
            return 1;
    return 0;
}

/* 去程保留到最远的实测行（含同一行的连续横边）；没有实测点则保留占位点。 */
static uint8 edge_outbound_count(uint8 side)
{
    uint8 count = side ? R_edge_count : L_edge_count;
    uint8 end = count;
    int16 far_row = IMAGE_H;
    uint16 i;
    for (i = 0; i < count; i++)
    {
        int16 row = side ? R_edge[i].row : L_edge[i].row;
        uint8 flag = side ? R_edge[i].flag : L_edge[i].flag;
        if (flag == 1 && row >= 0 && row < far_row)
        {
            far_row = row;
            end = (uint8)(i + 1);
        }
    }
    while (end < count &&
           (side ? R_edge[end].row : L_edge[end].row) == far_row &&
           (side ? R_edge[end].flag : L_edge[end].flag) == 1)
        end++;
    return end;
}

/* NORMAL / FOUND 控制外侧仍只用去程，完整轮廓留给原有几何判断。 */
static uint8 forward_edge_count(uint8 side)
{
    uint8 found_outer = (uint8)(side ? track_state == TRACK_STATE_EXIT_LEFT_FOUND
                                    : track_state == TRACK_STATE_EXIT_RIGHT_FOUND);
    if (track_state == TRACK_STATE_NORMAL || ring_probe_active || found_outer)
        return edge_outbound_count(side);
    return side ? R_edge_count : L_edge_count;
}

uint8 search_found_inner_real_count(void)
{
    uint8 side = (uint8)(track_state == TRACK_STATE_EXIT_RIGHT_FOUND);
    uint8 count = 0;
    uint16 i, end;
    if (!track_ring_found_state()) return 0;

    /* 黑块背面回爬和占位补点都不能给退出保底凑点。 */
    end = edge_outbound_count(side);
    for (i = 0; i < end; i++)
        if ((side ? R_edge[i].flag : L_edge[i].flag) == 1) count++;
    return count;
}

/* 用 NORMAL 实际取偏差的完整行窗检验接管条件。逐行核对原图白区与
 * 两条实测轮廓，排除贴屏补点、横臂回折和跨车道的双边。 */
uint8 search_found_lane_ready(int16 look, uint8 seen, int16 *center, int16 *width)
{
    int16 prev_l = -1, prev_r = -1;
    int16 left[DEV_AVG_ROW_COUNT + FOUND_EXIT_NEAR_ROWS];
    int16 right[DEV_AVG_ROW_COUNT + FOUND_EXIT_NEAR_ROWS];
    int16 first = (int16)(look - DEV_AVG_ROW_SPAN);
    uint16 i, count;
    int16 max_extra = seen ? FOUND_EXIT_WIDTH_TOL : FOUND_EXIT_BEND_TOL;
    int16 last = (int16)(look + DEV_AVG_ROW_SPAN + FOUND_EXIT_NEAR_ROWS);
    int16 row;
    if (!track_ring_found_state() || first < 0 || first < Boundary_search_end ||
        look + DEV_AVG_ROW_SPAN > SEARCH_START_ROW) return 0;
    if (last > SEARCH_START_ROW) last = SEARCH_START_ROW;
    /* 普通行表可能被绕行回来的另一侧覆盖，只取去程，按 NORMAL 取最内点。 */
    for (row = first; row <= last; row++) left[row - first] = right[row - first] = -1;
    count = edge_outbound_count(0);
    for (i = 0; i < count; i++)
    {
        row = L_edge[i].row;
        if (L_edge[i].flag == 1 && row >= first && row <= last &&
            L_edge[i].col > left[row - first]) left[row - first] = L_edge[i].col;
    }
    count = edge_outbound_count(1);
    for (i = 0; i < count; i++)
    {
        row = R_edge[i].row;
        if (R_edge[i].flag == 1 && row >= first && row <= last &&
            (right[row - first] < 0 || R_edge[i].col < right[row - first]))
            right[row - first] = R_edge[i].col;
    }
    for (row = first; row <= last; row++)
    {
        int16 l, r, col;
        int16 expected = calibrated_ring_width(row);
        if (left[row - first] < 0 || right[row - first] < 0 ||
            !search_row_real_bounds(row, &l, &r) ||
            abs(l - left[row - first]) > 2 || abs(r - right[row - first]) > 2 ||
            r - l < expected - FOUND_EXIT_WIDTH_TOL || r - l > expected + max_extra)
            return 0;
        if (prev_l >= 0 && (abs(l - prev_l) > FOUND_EXIT_MAX_STEP ||
                            abs(r - prev_r) > FOUND_EXIT_MAX_STEP)) return 0;
        for (col = l; col <= r; col++)
            if (image_use[row][col] != WHITE) return 0;
        if (row == look)
        {
            *center = (int16)((l + r) / 2);
            *width = (int16)(r - l);
        }
        prev_l = l;
        prev_r = r;
    }
    return 1;
}

/* 缺侧只能接近已爬完的主边，不能越过主边再绕到黑带的另一面。
 * 左右手贴边走向不同，同一轮廓可能相差一个像素；人工补点不作为实边。 */
static uint8 recovery_edge_contact(uint8 side, int16 row, int16 col)
{
    uint16 i;
    uint8 hit = 0;
    uint8 separated = 0;
    uint16 count = forward_edge_count((uint8)!side);
    /* 同行确实隔着本车道白区时，两侧是合法边界。远端尖头横向绕到
     * 本侧后，同列纵向黑块仍可能相连，不能据此撤销整段弯道实边。 */
    if (track_state == TRACK_STATE_NORMAL || ring_probe_active)
        for (i = 0; i < count; i++)
        {
            int16 other_row = side ? L_edge[i].row : R_edge[i].row;
            int16 other_col = side ? L_edge[i].col : R_edge[i].col;
            uint8 flag = side ? L_edge[i].flag : R_edge[i].flag;
            int16 first, last, x;
            if (flag != 1 || other_row != row ||
                (side ? col <= other_col : col >= other_col)) continue;
            first = normal_white_anchor(row, side ? other_col : col, 1);
            last = normal_white_anchor(row, side ? col : other_col, -1);
            if (first < 0 || last < first) continue;
            for (x = first; x <= last; x++)
                if (!normal_pixel_passable(image_use, row, x)) break;
            if (x > last) { separated = 1; break; }
        }
    for (i = 0; i < count; i++)
    {
        int16 other_row = side ? L_edge[i].row : R_edge[i].row;
        int16 other_col = side ? L_edge[i].col : R_edge[i].col;
        uint8 flag = side ? L_edge[i].flag : R_edge[i].flag;
        if (flag != 1) continue;
        if (!separated && points_share_black_edge(row, col, other_row, other_col)) return 2;
        if (abs(other_row - row) <= 1 && abs(other_col - col) <= 1)
            hit = 1;
        if (other_row == row && (side ? col <= other_col : col >= other_col))
            hit = 1;
    }
    return hit;
}

/* 左手 / 右手迷宫共用一步进；左侧镜像到右手坐标，输出仍为原图白侧点。
 * 起点、点数容量、缺侧碰边和各状态的顶部截止口径沿用原接口。 */
static uint8 trace_edge(uint8 side, int16 start_row, int16 start_col,
                        uint8 stop_on_other, uint8 initial_direction)
{
    int16 row = start_row;
    int16 col = side ? start_col : IMAGE_W - 1 - start_col;
    uint8 *direction = side ? &dire_right : &dire_left;
    uint8 amount = side ? R_search_amount : L_search_amount;
    uint8 hit;
    MazeTraceLoop loop = { 0 };
    uint8 normal_search = (uint8)(track_state == TRACK_STATE_NORMAL || ring_probe_active);
    int16 min_row = normal_search ? Boundary_search_end : Boundary_search_end - 1;
    if (image_use == NULL || !IN_BOUNDS(start_row, start_col) ||
        image_use[start_row][start_col] != WHITE) return 0;
    hit = stop_on_other ? recovery_edge_contact(side, start_row, start_col) : 0;
    if (hit) return hit;
    if (side) append_right_edge_point(row, start_col);
    else append_left_edge_point(row, start_col);
    *direction = initial_direction;

    for (int i = 1; i < amount; i++)
    {
        int16 image_col;
        if ((side ? R_edge_count : L_edge_count) >= MAX_EDGE_POINTS ||
            (normal_search ? row <= Boundary_search_end : row + 1 < Boundary_search_end) ||
            !maze_trace_step(&row, &col, direction, side, min_row, 0))
            break;
        if (maze_trace_closed(&loop, row, col, *direction)) break;
        image_col = side ? col : IMAGE_W - 1 - col;
        hit = stop_on_other ? recovery_edge_contact(side, row, image_col) : 0;
        if (hit) return hit;
        if (side) append_right_edge_point(row, image_col);
        else append_left_edge_point(row, image_col);
    }
    return 0;
}

static uint8 trace_left_edge(int16 start_row, int16 start_col, uint8 stop_on_other)
{
    return trace_edge(0, start_row, start_col, stop_on_other, 0);
}

static uint8 trace_right_edge(int16 start_row, int16 start_col, uint8 stop_on_other)
{
    return trace_edge(1, start_row, start_col, stop_on_other, 0);
}

typedef struct {
    int16 seed_row;
    int16 seed_col;
    uint16 fill_count;
    uint8 seed_direction;
} EdgeRecoveryPlan;

static int16 screen_fill_column(uint8 side)
{
    return side ? IMAGE_W - 2 : 1;
}

/* 横断道路的黑带没有足够宽的白口，遇到时只保留补线。
 * 白口仅用于判断能否接续，不拿它的列作种子；允许迷宫从接触点沿横边转向。 */
static uint8 screen_contact_row_open(int16 row)
{
    uint8 width = 0;
    for (int16 col = 0; col < IMAGE_W; col++)
    {
        if (image_use[row][col] != WHITE) width = 0;
        else if (++width >= NORMAL_LANE_MIN_WIDTH) return 1;
    }
    return 0;
}

/* 无起点时只看补线列正上方，不再逐行从白区中心向外找黑点。
 * 两侧都缺时先分别探测补点数，补点较少且能接回实线的一侧先爬。 */
static EdgeRecoveryPlan plan_missing_edge(uint8 side)
{
    EdgeRecoveryPlan plan = { -1, -1, 0, 0 };
    int16 border_col = screen_fill_column(side);
    int16 inward = side ? -1 : 1;
    int16 first = border_col;
    int16 row = search_scan_start_row();
    int16 col;

    if (!normal_seed_prepared) return plan;
    /* 确认屏幕边缘的白区接到选中的近端车道，不跨黑线去另一段白区。
     * 若起始行的补线列已经是黑色，只沿贴边的连续黑段取内侧白点。 */
    while (first != normal_seed_col && image_use[row][first] == BLACK)
        first += inward;
    if (image_use[row][first] != WHITE) return plan;
    for (col = first; col != normal_seed_col; col += inward)
        if (!normal_pixel_passable(image_use, row, col)) return plan;
    if (first != border_col)
    {
        plan.seed_row = row;
        plan.seed_col = first;
        return plan;
    }

    while (row >= Boundary_search_end && image_use[row][border_col] == WHITE)
    {
        plan.fill_count++;
        row--;
    }
    if (row >= Boundary_search_end && screen_contact_row_open(row))
    {
        int16 next_row = (int16)(row + 1);
        int16 next_col = IMAGE_W - 2; /* 均用右手坐标，左侧镜像。 */
        uint8 direction = 0;
        /* 从最后一个补点朝上走一步：前方是黑点，迷宫向内转。
         * 只在这一步允许从补线列起步；实线从相邻的内侧白点开始。 */
        if (maze_trace_step(&next_row, &next_col, &direction, side, Boundary_search_end, 1) &&
            next_col == IMAGE_W - 3 && next_row <= row + 1)
        {
            plan.seed_row = next_row;
            plan.seed_col = side ? next_col : (int16)(IMAGE_W - 1 - next_col);
            plan.seed_direction = direction;
        }
    }
    return plan;
}

/* FOUND 只为退出判断恢复内侧实线，不写屏幕补点，仍沿近端白区找实边。 */
static EdgeRecoveryPlan plan_found_inner_edge(uint8 side)
{
    NormalLaneContext lane = { 0, 0, 0, 0, 0, 0 };
    EdgeRecoveryPlan plan = { -1, -1, 0, 0 };
    int16 row;

    if (!normal_seed_prepared) return plan;
    lane.first = normal_seed_first;
    lane.last = normal_seed_last;
    lane.center = normal_seed_col;
    lane.valid = 1;

    for (row = SEARCH_START_ROW; row >= Boundary_search_end; row--)
    {
        int16 first, last, center;
        int16 col;
        uint8 virtual_left, virtual_right;
        if (!normal_continue_lane(row, &lane, -1, -1, &first, &last,
                                  &virtual_left, &virtual_right))
            break;
        center = (int16)((first + last) / 2);
        lane.delta = (int16)(center - lane.center);
        if (lane.delta > 6) lane.delta = 6;
        if (lane.delta < -6) lane.delta = -6;
        lane.first = first;
        lane.last = last;
        lane.center = center;

        /* 宽度约束仅选定所属白区，起点仍要从原图的黑白跳变找。 */
        col = find_edge_seed_from_col(image_use, row, side, center);
        if (col >= 0)
        {
            plan.seed_row = row;
            plan.seed_col = col;
            break;
        }
    }
    return plan;
}

/* 主边已完整爬完后才执行次边计划；屏幕补点和恢复实线都在碰到主边时停止。 */
static void recover_edge_from_plan(uint8 side, const EdgeRecoveryPlan *plan,
                                   uint8 stop_on_other)
{
    uint16 i;
    uint8 prefix_count;
    uint8 hit;
    int16 saved_row = side ? R_start_y : L_start_y;
    int16 saved_col = side ? R_start_x : L_start_x;
    int16 start_row = search_scan_start_row();
    for (i = 0; i < plan->fill_count; i++)
    {
        int16 row = (int16)(start_row - i);
        int16 col = screen_fill_column(side);
        if ((side ? R_edge_count : L_edge_count) >= MAX_EDGE_POINTS) return;
        if (stop_on_other && recovery_edge_contact(side, row, col)) return;
        if (side == 0)
        {
            append_left_edge_point(row, col);
            L_edge[L_edge_count - 1].flag = 2;
        }
        else
        {
            append_right_edge_point(row, col);
            R_edge[R_edge_count - 1].flag = 2;
        }
    }
    if (plan->seed_row < 0 ||
        (stop_on_other && recovery_edge_contact(side, plan->seed_row, plan->seed_col))) return;
    prefix_count = side ? R_edge_count : L_edge_count;
    if (side == 0)
    {
        L_start_y = plan->seed_row;
        L_start_x = plan->seed_col;
        left_findflag = 1;
    }
    else
    {
        R_start_y = plan->seed_row;
        R_start_x = plan->seed_col;
        right_findflag = 1;
    }
    hit = trace_edge(side, plan->seed_row, plan->seed_col, stop_on_other, plan->seed_direction);
    /* 绕到主边所属黑带的另一面不算恢复了本侧实边，撤回这段假恢复。
     * 屏幕补边段保留；普通左右实边在远端相接（hit==1）仍只在接点停止。 */
    if (hit == 2)
    {
        if (side == 0)
        {
            L_edge_count = prefix_count;
            left_findflag = 0;
            L_start_y = saved_row; L_start_x = saved_col;
        }
        else
        {
            R_edge_count = prefix_count;
            right_findflag = 0;
            R_start_y = saved_row; R_start_x = saved_col;
        }
    }
}

/* 单侧起点缺失时，对侧原始迷宫寻线起点和完整轮廓优先。 */
static void recover_missing_edge(uint8 side)
{
    EdgeRecoveryPlan plan = plan_missing_edge(side);
    recover_edge_from_plan(side, &plan, 1);
}

/* 近端全白时，从与车头白区相连的最长白列向两侧找真实边界。
 * 2026-10-26 按 "3.0 -111 副本"：不再依赖 normal_seed_history，直接按列找。 */
static void recover_double_missing_edges(void)
{
    int16 base_col = -1;
    int16 best_length = 0;
    int16 best_distance = IMAGE_W;
    int16 col;
    uint8 pass;
    int16 start_row = search_scan_start_row();

    for (col = 2; col < IMAGE_W - 2; col++)
    {
        int16 row = start_row;
        int16 length = 0;
        int16 distance = col - IMAGE_W / 2;
        if (distance < 0) distance = -distance;
        while (row >= Boundary_search_end && image_use[row][col] == WHITE)
        {
            length++;
            row--;
        }
        if (length > best_length ||
            (length == best_length && length > 0 && distance < best_distance))
        {
            best_length = length;
            best_distance = distance;
            base_col = col;
        }
    }
    if (base_col < 0) return;

    /* 旧无白区回退不产生 flag==2 补点，两侧补点数均为零，按平局规则左侧先爬。
     * 右侧仍必须等左侧完成，碰到主边时停止，不能继续找更上方的另一条道路。 */
    for (pass = 0; pass < 2; pass++)
    {
        uint8 side = pass;
        int16 row;
        for (row = start_row;
             row >= Boundary_search_end && image_use[row][base_col] == WHITE;
             row--)
        {
            int16 seed = find_edge_seed_from_col(image_use, row, side, base_col);
            int16 top = row;
            uint16 i;
            uint8 count;
            if (seed < 0) continue;
            if (pass && recovery_edge_contact(side, row, seed)) break;

            uint8 hit = side == 0 ? trace_left_edge(row, seed, pass)
                                 : trace_right_edge(row, seed, pass);
            if (hit == 2)
            {
                if (side == 0) L_edge_count = 0;
                else           R_edge_count = 0;
                break;
            }
            count = (side == 0) ? L_edge_count : R_edge_count;
            for (i = 0; i < count; i++)
            {
                int16 edge_row = (side == 0) ? L_edge[i].row : R_edge[i].row;
                if (edge_row < top) top = edge_row;
            }
            /* 至少向上覆盖3行；一两个噪点和纯横向短线不作为恢复边界。 */
            if (row - top < NORMAL_RECOVERY_MIN_ROWS - 1)
            {
                if (side == 0) L_edge_count = 0;
                else           R_edge_count = 0;
                continue;
            }
            if (side == 0)
            {
                L_start_y = row;
                L_start_x = seed;
                left_findflag = 1;
            }
            else
            {
                R_start_y = row;
                R_start_x = seed;
                right_findflag = 1;
            }
            break;
        }
    }
}

/* 只在本侧参考列的窄窗内找起始行的最近跳变；等距优先外侧，左右对称。 */
static int16 normal_start_near(uint8 (*img)[IMAGE_W], uint8 side)
{
    int16 row = SEARCH_START_ROW;
    int16 ref = normal_start_ref[side];
    int16 outward = side ? 1 : -1;
    int16 radius = ref < 0 ? NORMAL_START_REENTRY_RANGE : NORMAL_START_RADIUS;
    int16 best = -1;
    int16 best_dist = radius + 1;
    int16 col;
    if (ref < 0) ref = screen_fill_column(side);
    for (col = ref - radius; col <= ref + radius; col++)
    {
        int16 black_col = col + outward;
        int16 dist = (int16)abs(col - ref);
        if (dist > best_dist || (dist == best_dist && !side)) continue;
        if (black_col <= 1 || black_col >= IMAGE_W - 2) continue;
        if (side ? col < normal_seed_col : col > normal_seed_col) continue;
        if (img[row][col] == WHITE && img[row][black_col] == BLACK &&
            edge_seed_supported(img, row, black_col, outward))
        {
            best = col;
            best_dist = dist;
        }
    }
    return best;
}

static void normal_sample_start_points(uint8 (*img)[IMAGE_W])
{
    uint8 side;
    if (normal_start_frame_ready) return;
    for (side = 0; side < 2; side++)
    {
        int16 col = -1;
        if (normal_seed_prepared)
            col = normal_start_initialized ? normal_start_near(img, side) :
                  find_edge_seed_from_col(img, SEARCH_START_ROW, side, IMAGE_W / 2);
        normal_start_cols[side] = col;
    }
    normal_start_initialized = 1;
    normal_start_frame_ready = 1;
}

/* 仅原图的 NORMAL 循线使用固定行起点历史；临时填黑的十字探测走原口径。 */
static void find_start_point_impl(uint8 (*binary_img)[IMAGE_W], uint8 track_normal_start)
{
    int16 col;
    int16 scan_row = search_scan_start_row();
    left_findflag = 0;
    right_findflag = 0;
    normal_seed_prepared = 0;
    if (binary_img == NULL) return;
    /* 起始行变了（RISE→IN 提行 / 拐点确认后恢复）就丢掉上一行的近端白区
     * 历史，在新行上重新找一遍起点。 */
    if (scan_row != last_scan_start_row)
    {
        reset_near_lane_history();
        last_scan_start_row = scan_row;
    }
    if (((track_state == TRACK_STATE_NORMAL || track_state == TRACK_STATE_CROSS ||
         track_in_detect_hold() || track_ring_dual_edges()) &&
         search_mode == SEARCH_MODE_MIDDLE) || detect_recovery_side() >= 0)
    {
        /* On total black/no compatible near road, keep the old interval only
         * as a recovery constraint. Never switch to a disconnected white run. */
        if (normal_select_seed(binary_img, scan_row))
            normal_seed_prepared = 1;
        else if (detect_recovery_side() < 0 && !track_normal_start)
            return;
    }
    else
        reset_near_lane_history();
    if (track_normal_start)
    {
        normal_sample_start_points(binary_img);
        if (!normal_seed_prepared) return;
    }
    if (search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_LEFT)
    {
        col = track_normal_start ? normal_start_cols[0] :
              find_edge_seed_on_row(binary_img, scan_row, 0);
        if (col >= 0)
        {
            L_start_x = col;
            L_start_y = scan_row;
            left_findflag = 1;
        }
    }
    if (search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_RIGHT)
    {
        col = track_normal_start ? normal_start_cols[1] :
              find_edge_seed_on_row(binary_img, scan_row, 1);
        if (col >= 0)
        {
            R_start_x = col;
            R_start_y = scan_row;
            right_findflag = 1;
        }
    }

    /* DETECT 单边循线模式：入口侧（左圆环的左边 / 右圆环的右边）如果重新
     * 出现起点，也用 NORMAL 循线接上；找不到也不写补线点进边界数组，
     * 中线发布时由循侧 ± ring_track_width 推出（见 calculate_midline_deviation）。 */
    if (!track_in_detect_hold())
    {
        if (track_state == TRACK_STATE_ENTRY_LEFT_DETECT &&
            !left_findflag && search_mode == SEARCH_MODE_RIGHT)
        {
            col = find_edge_seed_on_row(binary_img, scan_row, 0);
            if (col >= 0)
            {
                L_start_x = col;
                L_start_y = scan_row;
                left_findflag = 1;
            }
        }
        else if (track_state == TRACK_STATE_ENTRY_RIGHT_DETECT &&
                 !right_findflag && search_mode == SEARCH_MODE_LEFT)
        {
            col = find_edge_seed_on_row(binary_img, scan_row, 1);
            if (col >= 0)
            {
                R_start_x = col;
                R_start_y = scan_row;
                right_findflag = 1;
            }
        }
    }
}

void find_start_point(uint8 (*binary_img)[IMAGE_W])
{
    find_start_point_impl(binary_img, normal_tracks_start_points());
}

/* ==================== 迷宫法搜索（保留 search_neighborhood 调用接口） ==================== */
void search_neighborhood(void)
{
    uint8 left_missing = (uint8)!left_findflag;
    uint8 right_missing = (uint8)!right_findflag;
    L_edge_count = 0;
    R_edge_count = 0;
    normal_double_seed_missing = 0;
    if (image_use == NULL) return;

    if ((search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_LEFT) && left_findflag)
        trace_left_edge(L_start_y, L_start_x, 0);
    if ((search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_RIGHT) && right_findflag)
        trace_right_edge(R_start_y, R_start_x, 0);

    /* DETECT 单边循线模式：入口侧重新出现起点时，用 NORMAL 迷宫循线接上。
     * 找不到起点的那一侧不补进边界数组，中线由循侧 ± ring_track_width 推出。 */
    if (!track_in_detect_hold())
    {
        if (track_state == TRACK_STATE_ENTRY_LEFT_DETECT && left_findflag &&
            search_mode == SEARCH_MODE_RIGHT)
            trace_left_edge(L_start_y, L_start_x, 0);
        else if (track_state == TRACK_STATE_ENTRY_RIGHT_DETECT && right_findflag &&
                 search_mode == SEARCH_MODE_LEFT)
            trace_right_edge(R_start_y, R_start_x, 0);
    }

    /* 2026-10-26：NORMAL 缺侧改用 "3.0 -111 副本" 的逐行补线（占位点 flag=2 +
     * 找到起点后接回真实迷宫轮廓）。
     * 2026-11-16：IN 也走同一套双侧补线。它和 NORMAL 一样双边寻线，
     * 任意一侧起点缺失都沿屏幕边缘补占位点，直到补线列正上方碰黑再接回
     * 迷宫寻线；双边都缺失时按补点少的一侧先爬。
     * RISE 仍是环侧单边寻线 + 接角合成线，不走这里。
     * DETECT / FOUND 只补**循侧（锚点）**：
     *   左圆环循右线，右边界起点找不到时才用 NORMAL 补线找回右边；
     *   右圆环镜像，左边界起点找不到时才补左边。
     * DETECT / FOUND 的控制内侧都由循侧（含 flag==2 占位点）+ 标定宽度推算；
     * FOUND 另找内侧实线，只给退出判据计数。 */
    if ((track_state == TRACK_STATE_NORMAL || ring_probe_active || track_in_detect_hold() ||
         inside_state()) &&
        search_mode == SEARCH_MODE_MIDDLE)
    {
        if (left_missing && right_missing)
        {
            normal_double_seed_missing = 1;
            if (normal_seed_prepared)
            {
                EdgeRecoveryPlan plan[2];
                uint8 primary;
                plan[0] = plan_missing_edge(0);
                plan[1] = plan_missing_edge(1);
                /* 没有实线起点的一侧不能仅因提前遇到黑带、补点少而抢主边。
                 * 两侧都有起点时补点少者优先；相同则固定左侧优先。 */
                primary = (uint8)(plan[1].seed_row >= 0 &&
                    (plan[0].seed_row < 0 || plan[1].fill_count < plan[0].fill_count));
                recover_edge_from_plan(primary, &plan[primary], 0);
                recover_edge_from_plan((uint8)!primary, &plan[!primary], 1);
            }
            else
                recover_double_missing_edges();
        }
        else if (left_missing != right_missing)
            recover_missing_edge(left_missing ? 0 : 1);
    }
    /* FOUND 只有**循侧（外侧）**沿用 NORMAL 的起始点丢失恢复：
     * 左环循右边界、右环循左边界，起点找不到就沿屏幕边缘补占位点，
     * 能在上方重新找到实线起点时再接回迷宫寻线。
     * 内侧只恢复原图实线供退出计数，不补屏幕边缘占位点、不参与控制。 */
    else if (track_ring_found_state() && search_mode == SEARCH_MODE_MIDDLE)
    {
        uint8 outer_side = (uint8)(track_state == TRACK_STATE_EXIT_LEFT_FOUND);
        uint8 inner_side = (uint8)!outer_side;
        uint8 outer_missing = (uint8)(outer_side ? right_missing : left_missing);

        if (outer_missing)
        {
            /* 与 NORMAL 单侧丢起点同一条路：沿屏幕边缘补占位点，
             * 上方重新找到实线起点时再接回迷宫寻线。 */
            if (normal_seed_prepared)
                recover_missing_edge(outer_side);
            /* 近端整段没有可用白区时，与 NORMAL 双边丢起点一样按最长白列回退；
             * 内侧顺带爬出的点不参与 FOUND 中线（见 calculate_midline_deviation）。 */
            else if (left_missing && right_missing)
                recover_double_missing_edges();
        }
        if (!track_in_found_hold() && normal_seed_prepared &&
            !(inner_side ? right_findflag : left_findflag))
        {
            /* 内侧常在起始行出画、向上几行才进画。沿当前白区找回起点，
             * 只爬真实轮廓；外侧已搜完，接到对边即停止。 */
            EdgeRecoveryPlan plan = plan_found_inner_edge(inner_side);
            recover_edge_from_plan(inner_side, &plan, 1);
        }
    }
    /* DETECT 的原图循侧恢复与 FOUND 共用：
     * 左环循右边界、右环循左边界；起点找不到就沿屏幕边缘补占位点，
     * 能在上方重新找到实线起点时再接回迷宫寻线。
     * 内侧（被推出来的一侧）不在这里独立补线，交给 calculate_midline_deviation()
     * 用循侧 + ring_track_width 推出。 */
    else if (track_state == TRACK_STATE_ENTRY_LEFT_DETECT)
    {
        if (right_missing)
        {
            if (normal_seed_prepared)
                recover_missing_edge(1);
            /* 近端整段没有可用白区时，与 NORMAL 双边丢起点一样按最长白列回退。 */
            else if (left_missing && right_missing)
                recover_double_missing_edges();
        }
    }
    else if (track_state == TRACK_STATE_ENTRY_RIGHT_DETECT)
    {
        if (left_missing)
        {
            if (normal_seed_prepared)
                recover_missing_edge(0);
            else if (left_missing && right_missing)
                recover_double_missing_edges();
        }
    }

    if (track_state == TRACK_STATE_CROSS && !ring_probe_active)
        cross_mark_border_points();
    /*filter_lines(0, FILTER_STRENGTH);
    filter_lines(1, FILTER_STRENGTH);*/
}

/* 统一到右环坐标，左环只在像素读取和最终输出时镜像。 */
static uint8 rise_pixel(int16 row, int16 col, uint8 side_right)
{
    return image_use[row][side_right ? col : IMAGE_W - 1 - col];
}

/* NORMAL虚拟黑边仅影响本次读像素，不把人工边框写入原图。 */
static uint8 border_pixel(int16 row, int16 col, uint8 side_right, uint8 virtual_border)
{
    if (virtual_border && !IN_BOUNDS(row, col)) return BLACK;
    return rise_pixel(row, col, side_right);
}

/* 上方黑块与画面边缘可能隔着白缝：先在原图外侧窄带找它的外沿，
 * 再把该列及其外侧整列涂黑，不能只补黑块所在的几行。
 * 连续多行、每行至少一段黑块才采用，避免下方内圈或细线噪点拉动边框。 */
static int16 rise_border_column(uint8 side_right)
{
    int16 col, row, width;
    uint8 black_rows;

    if (!track_ring_found_state())
    {
        /* RISE 先看较远的连续黑块：近处黑块即使贴边，也不能抢占上方
         * 留白缝的黑块，否则临时黑边接不到真正的拐点轮廓。 */
        for (row = RING_TARGET_TRACE_END_ROW;
             row + RISE_BORDER_MIN_ROWS - 1 <= SEARCH_START_ROW / 2; row++)
            for (col = IMAGE_W - RISE_BORDER_COLS;
                 col >= IMAGE_W - RISE_BORDER_MAX_COLS; col--)
            {
                for (black_rows = 0; black_rows < RISE_BORDER_MIN_ROWS; black_rows++)
                {
                    for (width = 0; width < RISE_BORDER_BLACK_WIDTH; width++)
                        if (rise_pixel((int16)(row + black_rows), (int16)(col - width), side_right) != BLACK)
                            break;
                    if (width < RISE_BORDER_BLACK_WIDTH) break;
                }
                if (black_rows == RISE_BORDER_MIN_ROWS) return col;
            }
        return IMAGE_W - RISE_BORDER_COLS;
    }

    /* FOUND 的视觉退出仍沿用原来优先贴外列的选带规则。 */
    for (col = IMAGE_W - RISE_BORDER_COLS;
         col >= IMAGE_W - RISE_BORDER_MAX_COLS; col--)
    {
        black_rows = 0;
        for (row = RING_TARGET_TRACE_END_ROW; row <= SEARCH_START_ROW / 2; row++)
        {
            for (width = 0; width < RISE_BORDER_BLACK_WIDTH; width++)
                if (rise_pixel(row, (int16)(col - width), side_right) != BLACK)
                    break;
            if (width == RISE_BORDER_BLACK_WIDTH)
            {
                if (++black_rows >= RISE_BORDER_MIN_ROWS) return col;
            }
            else
                black_rows = 0;
        }
    }
    return IMAGE_W - RISE_BORDER_COLS;
}

/* 参考 16autop 上交大 imgproc.c 的右手迷宫，左侧通过镜像复用。
 * 朝向：0 上、1 右、2 下、3 左（均为归一化右侧坐标）。
 * 前黑则左转；前白且右前黑则直行；两者都白则走右前并右转。
 * 原地转向最多四次，只在实际移动后返回成功，避免向量窗口记入重复点。
 * 只读现有二值图，不移植参考工程的局部阈值。 */
static uint8 maze_trace_step(int16 *row, int16 *col, uint8 *direction,
                               uint8 side_right, int16 min_row, uint8 virtual_border)
{
    static const int8 front_row[4] = { -1, 0, 1, 0 };
    static const int8 front_col[4] = { 0, 1, 0, -1 };
    static const int8 right_row[4] = { -1, 1, 1, -1 };
    static const int8 right_col[4] = { 1, 1, -1, -1 };
    int16 r = *row;
    int16 c = *col;
    uint8 d = *direction;

    if (image_use == NULL || d >= 4) return 0;
    if (virtual_border)
    {
        if (r < min_row || r > SEARCH_START_ROW || c < 0 || c > IMAGE_W) return 0;
    }
    else if (!process_search_position_valid(r, c) || r < min_row)
        return 0;

    for (uint8 turn = 0; turn < 4; turn++)
    {
        if (border_pixel((int16)(r + front_row[d]), (int16)(c + front_col[d]),
                         side_right, virtual_border) == BLACK)
        {
            d = (uint8)((d + 3) % 4);
            continue;
        }
        if (border_pixel((int16)(r + right_row[d]), (int16)(c + right_col[d]),
                         side_right, virtual_border) == BLACK)
        {
            r = (int16)(r + front_row[d]);
            c = (int16)(c + front_col[d]);
        }
        else
        {
            r = (int16)(r + right_row[d]);
            c = (int16)(c + right_col[d]);
            d = (uint8)((d + 1) % 4);
        }
        *row = r;
        *col = c;
        *direction = d;
        return 1;
    }
    *direction = d;
    return 0;
}

uint8 search_corner_reference(uint8 side, const LEFT_EDGE **edge)
{
    /* 2026-10-26：NORMAL 补线改成直接进 L_edge/R_edge 后，缺侧的真实点已经
     * 在原始数组里；只有调用方传 other_count==0（对侧一点都没有）时才会走到
     * 这里，此时没有可用的真实参考，返回 0 即可。 */
    (void)side;
    *edge = NULL;
    return 0;
}

uint8 search_opposite_far_quadrant(uint8 side, int16 row, int16 col, uint16 step)
{
    uint16 count;
    uint8 opposite = (uint8)!side;
    uint8 direction = 0;
    int16 inward = side ? -1 : 1;
    int16 start_row = row;
    int16 start_col;
    int16 anchor;

    if (side > 1 || step == 0 || step > MAX_EDGE_POINTS || image_use == NULL ||
        row <= 0 || row >= IMAGE_H - 1 || col < 0 || col >= IMAGE_W)
        return 0;

    anchor = normal_white_anchor(row, col, inward);
    if (anchor < 0) return 0;
    /* 只跨候选点内侧所属的白区；第一条连续黑边就是对边，不能越过它找物体。 */
    col = anchor;
    while (col > 0 && col < IMAGE_W - 1 &&
           normal_pixel_passable(image_use, row, col))
        col += inward;
    if (col <= 0 || col >= IMAGE_W - 1) return 0; /* 图像边框不是真边界 */
    col -= inward;
    if ((col - anchor) * inward < 2) return 0;
    start_col = col;
    if (opposite == 0) col = IMAGE_W - 1 - col;

    /* 终点按对边自己的连续步进取，不绑定候选侧 end_row，也不依赖近端缓存。 */
    for (count = 1; count <= step * 4; count++)
    {
        int16 image_col;
        int16 white_col;
        int16 dx;
        int16 dy;
        if (!maze_trace_step(&row, &col, &direction, opposite, Boundary_search_end, 0)) return 0;
        image_col = opposite ? col : IMAGE_W - 1 - col;
        if (!IN_BOUNDS(row, image_col)) return 0;
        white_col = normal_white_anchor(row, image_col, opposite ? -1 : 1);
        if (white_col < 0 ||
            point_on_other_edge(opposite, row, image_col))
            return 0;
        if (count < step) continue;
        /* 起点是白侧交点，后续也用白侧；追踪可能记录黑边，不能凭空多出1像素横向量。 */
        dx = white_col - start_col;
        dy = start_row - row;
        /* 轴向短段延长后再判；首个非轴方向一经确定就返回。 */
        if (dx > 0 && dy > 0) return 1;
        if (dx < 0 && dy > 0) return 2;
        if (dx < 0 && dy < 0) return 3;
        if (dx > 0 && dy < 0) return 4;
    }
    return 0;
}

static int16 rise_median3(int16 a, int16 b, int16 c)
{
    if (a > b) { int16 t = a; a = b; b = t; }
    if (b > c) { int16 t = b; b = c; c = t; }
    if (a > b) b = a;
    return b;
}

/* Median-filter each traced coordinate over adjacent contour samples. The
 * extra two ring-buffer slots keep the smoothing window intact at both ends. */
static int16 rise_smooth_coord(const int16 *values, uint16 point, uint16 total)
{
    uint16 previous = point > 0 ? (uint16)(point - 1) : point;
    uint16 next = point + 1 < total ? (uint16)(point + 1) : point;
    return rise_median3(values[previous % RISE_CORNER_WINDOW],
                        values[point % RISE_CORNER_WINDOW],
                        values[next % RISE_CORNER_WINDOW]);
}

/* 近段只取真实横臂，不能向后跨进人工黑边的竖直轨迹。
 * 黑带内沿相邻的白占位起点也截断，同列真实黑色下沿仍保留。 */
static uint16 border_near_arm_steps(const int16 *rows, const int16 *cols, uint16 middle,
                                    uint16 limit, int16 border_col, uint8 side_right)
{
    uint16 max_step = middle < limit ? middle : limit;
    for (uint16 i = 1; i <= max_step; i++)
    {
        uint16 index = (middle - i) % RISE_CORNER_WINDOW;
        if (cols[index] >= border_col ||
            (cols[index] == border_col - 1 && rise_pixel(rows[index], cols[index], side_right) == WHITE))
            return (uint16)(i - 1);
    }
    return max_step;
}

/* 左环近端第四象限、远端第一象限；右环镜像。这里统一到右环，
 * in 为向画面内部的横向位移，up 为向上的位移：近端 up<0，远端 up>0。
 * 各先取 RISE_CORNER_STEP（= CORNER_VECTOR_STEP_RISE）步，只有轴向段才逐步延长，
 * 不能越过已明确的反向段。
 * 图像顶部及人工边框会截短可用段；不用最长窗口是否凑齐决定目标存在性。 */
static int16 rise_vector_score(const int16 *rows, const int16 *cols,
                               uint16 middle, uint16 total, int16 border_col,
                               uint8 side_right, uint8 found)
{
    uint16 center = middle % RISE_CORNER_WINDOW;
    uint16 near_max;
    uint16 far_max = (uint16)(total - middle - 1);
    uint16 near_step, far_step, i;
    int16 center_row, center_col;
    int16 near_in, near_up, far_in, far_up;
    int16 score;

    if (cols[center] >= border_col) return 0;
    center_row = rise_smooth_coord(rows, middle, total);
    center_col = rise_smooth_coord(cols, middle, total);
    if (far_max > RISE_CORNER_MAX_STEP) far_max = RISE_CORNER_MAX_STEP;
    near_max = border_near_arm_steps(rows, cols, middle, RISE_CORNER_MAX_STEP, border_col, side_right);
    if (near_max < RISE_CORNER_MIN_STEP || far_max < RISE_CORNER_MIN_STEP) return 0;
    near_step = near_max < RISE_CORNER_STEP ? near_max : RISE_CORNER_STEP;
    far_step = far_max < RISE_CORNER_STEP ? far_max : RISE_CORNER_STEP;

    for (;;)
    {
        near_in = (int16)(rise_smooth_coord(cols, (uint16)(middle - near_step), total) - center_col);
        near_up = (int16)(rise_smooth_coord(rows, (uint16)(middle - near_step), total) - center_row);
        if (near_in < -RISE_CORNER_JITTER_TOLERANCE ||
            near_up > RISE_CORNER_JITTER_TOLERANCE) return 0;
        if (near_in > RISE_CORNER_JITTER_TOLERANCE &&
            near_up < -RISE_CORNER_JITTER_TOLERANCE) break;
        if (near_step < near_max)
        {
            near_step++;
            continue;
        }
        /* Horizontal arms may stair-step by one pixel; short rising arcs still fail the span test. */
        if (near_in < RISE_CORNER_MIN_IN) return 0;
        for (i = 1; i <= near_step; i++)
            if (abs(rise_smooth_coord(rows, (uint16)(middle - i), total) - center_row) >
                RISE_CORNER_JITTER_TOLERANCE) return 0;
        break;
    }
    if (near_in < RISE_CORNER_MIN_IN) return 0;

    for (;;)
    {
        far_in = (int16)(center_col - rise_smooth_coord(cols, (uint16)(middle + far_step), total));
        far_up = (int16)(center_row - rise_smooth_coord(rows, (uint16)(middle + far_step), total));
        if (far_in < -RISE_CORNER_JITTER_TOLERANCE ||
            far_up < -RISE_CORNER_JITTER_TOLERANCE) return 0;
        /* RISE 的一格台阶也会产生两个正分量；继续沿已取得的轮廓取样，
         * 确认远臂不是单像素跳动。FOUND 的常规候选仍沿用原尺寸门槛。 */
        if (found ? (far_in > 0 && far_up > 0) :
                    (far_in >= RISE_TARGET_MIN_FAR_IN && far_up >= RISE_TARGET_MIN_FAR_UP)) break;
        if (far_step == far_max) return 0;
        far_step++;
    }
    score = (int16)(near_in * far_up - near_up * far_in);
    /* 叉积绝对值随取样臂变长而增大；用点积再约束转向幅度，排除近平行的缓弯。 */
    if (!found && 2 * score < abs(near_in * far_in + near_up * far_up)) return 0;
    return score >= RISE_CORNER_MIN_SCORE ? score : 0;
}

/* 出环时横臂可能略上斜，远臂可能近乎竖直。允许这两种短臂组合，
 * 但仍要有足够的横/竖跨度和明显转向，不能把缓弯或人工竖边当作出口。 */
static int16 found_short_arm_score(const int16 *rows, const int16 *cols,
                                    uint16 middle, uint16 total, int16 border_col,
                                    uint8 side_right)
{
    uint16 near_step;
    uint16 far_step = (uint16)(total - middle - 1);
    int center_row, center_col, near_in, near_up, far_in, far_up, score;

    if (cols[middle % RISE_CORNER_WINDOW] >= border_col || far_step < RISE_CORNER_MIN_STEP)
        return 0;
    near_step = border_near_arm_steps(rows, cols, middle, FOUND_CORNER_STEP, border_col, side_right);
    if (near_step < RISE_CORNER_MIN_STEP) return 0;
    if (far_step > FOUND_CORNER_STEP) far_step = FOUND_CORNER_STEP;

    center_row = rise_smooth_coord(rows, middle, total);
    center_col = rise_smooth_coord(cols, middle, total);
    near_in = rise_smooth_coord(cols, (uint16)(middle - near_step), total) - center_col;
    near_up = rise_smooth_coord(rows, (uint16)(middle - near_step), total) - center_row;
    far_in = center_col - rise_smooth_coord(cols, (uint16)(middle + far_step), total);
    far_up = center_row - rise_smooth_coord(rows, (uint16)(middle + far_step), total);
    if (near_in < FOUND_CORNER_MIN_NEAR_IN || near_up > FOUND_CORNER_MAX_NEAR_UP ||
        2 * near_up > near_in || far_in < -RISE_CORNER_JITTER_TOLERANCE ||
        far_up < FOUND_CORNER_MIN_FAR_UP)
        return 0;
    score = near_in * far_up - near_up * far_in;
    return (score >= RISE_CORNER_MIN_SCORE && 2 * score >= near_in * far_in + near_up * far_up)
        ? (int16)score : 0;
}

/* 归一化坐标下，从候选点向远处投影同侧实边，并在候选点下方实测白区
 * 是否连续通到临时黑边。十字远角判据同时需要这两段证据；不能把未测的行
 * 当作开口，也不能把临时竖边投进真实远臂。 */
static uint8 found_tip_corner(const int16 *rows, const int16 *cols,
                              uint16 middle, uint16 total, int16 border_col,
                              uint8 side_right, CrossCorner *tip)
{
    static int16 edge[IMAGE_H];
    static uint8 real[IMAGE_H];
    int16 last = rows[middle % RISE_CORNER_WINDOW];
    int16 first = last;
    int16 base = (int16)(border_col - 1);
    uint16 hi = (uint16)(middle + RISE_CORNER_MAX_STEP);
    uint16 i;

    if (last < 2 || last + CROSS_CORNER_MIN_GAP > SEARCH_START_ROW ||
        cols[middle % RISE_CORNER_WINDOW] >= base - CROSS_CORNER_INSET)
        return 0;
    if (hi >= total) hi = (uint16)(total - 1U);
    memset(real, 0, sizeof(real));
    for (i = middle; i <= hi; i++)
    {
        int16 row = rows[i % RISE_CORNER_WINDOW];
        int16 col = cols[i % RISE_CORNER_WINDOW];
        if (row < 0 || row > last || col >= base) continue;
        if (!real[row] || col < edge[row])
        {
            edge[row] = col;
            real[row] = 1;
        }
    }
    while (first > 0 && real[first - 1]) first--;
    if (last - first < 2) return 0;

    for (int16 row = (int16)(last + 1); row <= last + CROSS_CORNER_MIN_GAP; row++)
    {
        for (int16 col = edge[last]; col <= base; col++)
            if (rise_pixel(row, col, side_right) != WHITE) return 0;
        edge[row] = base;
    }
    return (uint8)(cross_remote_tip(1, edge, real, first, last, tip) &&
                   abs(tip->row - last) <= 1);
}

typedef struct
{
    int16 row, col, score;
    uint8 priority;
} BorderCorner;

static uint8 found_corner_near(int16 row, int16 col, int16 ref_row, int16 ref_col)
{
    return (uint8)(ref_row < 0 ||
                   (abs(row - ref_row) <= FOUND_TARGET_TRACK_ROWS &&
                    abs(col - ref_col) <= FOUND_TARGET_TRACK_COLS));
}

static uint8 found_in_follow_window(int16 row, int16 col)
{
    return (uint8)(abs(row - found_last_target_row) <= FOUND_FOLLOW_ROWS &&
                   abs(col - found_last_target_col) <= FOUND_FOLLOW_COLS);
}

/* FOUND：可靠几何优先，首次见角时窗口内候选优先，但不硬挡窗口外的实测转角。
 * 短臂初检仍受入口窗口限制；见角后两种判据都只跟踪最近检出的出环角。 */
static void consider_border_corner(const int16 *rows, const int16 *cols,
                                   uint16 middle, uint16 total, int16 border_col,
                                   uint8 side_right, uint8 found, int16 last_target_row,
                                   BorderCorner *best)
{
    uint16 index = middle % RISE_CORNER_WINDOW;
    int16 row = rows[index];
    int16 col = cols[index];
    int16 score;
    uint8 priority = 1;

    if (row > last_target_row) return;
    if (found)
    {
        CrossCorner tip = { 0 };
        uint8 tracking = (uint8)(found_last_target_row >= 0);
        if (tracking && !found_in_follow_window(row, col)) return;
        if (found_tip_corner(rows, cols, middle, total, border_col, side_right, &tip))
        {
            row = tip.row;
            col = tip.col;
            if (tracking && !found_in_follow_window(row, col)) return;
            score = 1;
            priority = (uint8)(2 + (found_last_target_row < 0 &&
                found_corner_near(row, col, rise_corner_row, rise_corner_col)));
        }
        else
        {
            if (best->priority > 1 ||
                (found_last_target_row < 0 &&
                 !found_corner_near(row, col, rise_corner_row, rise_corner_col)))
                return;
            score = found_short_arm_score(rows, cols, middle, total, border_col, side_right);
            /* 仅续跟允许用 RISE 的变步长向量补检。仍须有实测转向，不复用旧点。 */
            if (tracking && !score && !best->priority)
            {
                score = rise_vector_score(rows, cols, middle, total, border_col, side_right, 1);
                priority = 0;
            }
        }
    }
    else
    {
        if (rise_last_target_row >= 0 &&
            (abs(row - rise_last_target_row) > RISE_TARGET_TRACK_ROWS ||
             abs(col - rise_last_target_col) > RISE_TARGET_TRACK_COLS)) return;
        score = rise_vector_score(rows, cols, middle, total, border_col, side_right, 0);
    }
    if (score > 0 && (!best->score || priority > best->priority ||
        (priority == best->priority && (col < best->col ||
         (col == best->col && score > best->score)))))
    {
        best->row = row;
        best->col = col;
        best->score = score;
        best->priority = priority;
    }
}

/* 环侧黑块被反光分开时，原轮廓会沿白缝外壁走出图像顶部。
 * 顶部相邻两行都要有窄缝，且两侧有足够的原图黑像素，排除人工边框和宽开口。
 * 返回归一化坐标下紧贴内侧黑块的白点，供右手迷宫朝下起步。 */
static int16 rise_gap_seed(int16 top_col, int16 border_col, uint8 side_right)
{
    int16 seed = -1;
    int16 probe = top_col;
    for (int16 row = RING_TARGET_TRACE_END_ROW; row <= RING_TARGET_TRACE_END_ROW + 1; row++)
    {
        int16 first = probe;
        int16 last = probe;
        int16 limit = row == RING_TARGET_TRACE_END_ROW ? RISE_GAP_MAX_WIDTH : RISE_GAP_MAX_FLARE;
        if (rise_pixel(row, probe, side_right) != WHITE) return -1;
        while (first > 0 && rise_pixel(row, first - 1, side_right) == WHITE)
        {
            first--;
            if (last - first >= limit) return -1;
        }
        while (last + 1 < border_col && rise_pixel(row, last + 1, side_right) == WHITE)
        {
            last++;
            if (last - first >= limit) return -1;
        }
        if (first < RISE_BORDER_BLACK_WIDTH || last + RISE_BORDER_BLACK_WIDTH >= border_col)
            return -1;
        for (int16 i = 1; i <= RISE_BORDER_BLACK_WIDTH; i++)
            if (rise_pixel(row, first - i, side_right) != BLACK ||
                rise_pixel(row, last + i, side_right) != BLACK) return -1;
        if (row == RING_TARGET_TRACE_END_ROW)
        {
            seed = first;
            probe = (int16)((first + last) / 2);
        }
    }
    return seed;
}

/* 第一次接角没有历史位置可参考。归一化后，候选应在右半幅，角上方有
 * 连续黑块，角下方白区从车道中部通到缝口。跳过紧贴角点的一行，容许锯齿。 */
static uint8 rise_gap_entry_shape(int16 row, int16 col, int16 seed, uint8 side_right)
{
    if (row < 2 || row > RISE_TARGET_TRACK_ROWS || col < IMAGE_W / 2 ||
        seed - col < RISE_CORNER_STEP || seed - col > RISE_TARGET_TRACK_COLS) return 0;
    for (int16 x = col + 1; x <= col + RISE_CORNER_STEP; x++)
        if (rise_pixel(row - 1, x, side_right) != BLACK ||
            rise_pixel(row - 2, x, side_right) != BLACK) return 0;
    for (int16 x = IMAGE_W / 2; x <= seed; x++)
        if (rise_pixel(row + 2, x, side_right) != WHITE ||
            rise_pixel(row + 3, x, side_right) != WHITE) return 0;
    return 1;
}

/* 从缝的另一侧沿真实轮廓重找入口角。两段轮廓分开打分，避免跨缝组成假向量。
 * 复用首遍的坐标缓冲，最多再走一个窗口；历史坐标只限制范围，不直接补线。 */
static void recover_rise_gap_corner(int16 *rows, int16 *cols, int16 top_col,
                                    int16 border_col, uint8 side_right, BorderCorner *best)
{
    int16 row = RING_TARGET_TRACE_END_ROW;
    int16 seed;
    int16 col;
    uint8 tracking = (uint8)(rise_last_target_row >= 0);
    uint8 direction = 2;
    uint16 total = 0;
    MazeTraceLoop loop = { 0 };

    if (!tracking && best->score) return;
    if (tracking && (rise_target_state != track_state || rise_last_target_row > RISE_TARGET_TRACK_ROWS))
        return;
    seed = rise_gap_seed(top_col, border_col, side_right);
    if (seed < 0 || (best->score && best->col < seed)) return;
    if (tracking && (seed < rise_last_target_col + RISE_BORDER_BLACK_WIDTH ||
                     seed > rise_last_target_col + RISE_TARGET_TRACK_COLS)) return;
    col = seed;

    while (total < RISE_CORNER_WINDOW)
    {
        rows[total] = row;
        cols[total] = col;
        total++;
        if (!maze_trace_step(&row, &col, &direction, side_right, RING_TARGET_TRACE_END_ROW, 0) ||
            maze_trace_closed(&loop, row, col, direction)) break;
    }
    for (uint16 i = RISE_CORNER_MIN_STEP; i + RISE_CORNER_MIN_STEP < total; i++)
    {
        if (cols[i] > seed - RISE_BORDER_BLACK_WIDTH) continue;
        if (tracking)
        {
            if (abs(cols[i] - rise_last_target_col) > RISE_GAP_TRACK_COLS ||
                abs(rows[i] - rise_last_target_row) > RISE_GAP_TRACK_ROWS) continue;
        }
        else if (!rise_gap_entry_shape(rows[i], cols[i], seed, side_right))
            continue;
        consider_border_corner(rows, cols, i, total, border_col, side_right, 0,
                               SEARCH_START_ROW - RISE_TARGET_MIN_ROW_GAP, best);
    }
}

/* RISE / FOUND 沿环岛同侧轮廓寻找下行转上行的目标，近端平横臂单独兼容。
 * 独立步数不受 L/R_edge 的 180 点容量和普通拐点最远行限制。
 * FOUND 只发布退出目标，不改原图搜得的外侧边界及中线。 */
static void locate_border_target(uint8 side_right, int16 border_col,
                                  int16 start_row, int16 start_col)
{
    int16 rows[RISE_CORNER_WINDOW];
    int16 cols[RISE_CORNER_WINDOW];
    int16 row = start_row;
    int16 col = side_right ? start_col : IMAGE_W - 1 - start_col;
    int16 seed_row = row;
    BorderCorner best = { 0 };
    uint16 steps;
    uint16 total = 0;
    uint16 middle;
    uint8 direction = 0;
    uint8 found = track_ring_found_state();
    int16 last_target_row = (int16)(seed_row - (found ? 1 : RISE_TARGET_MIN_ROW_GAP));
    MazeTraceLoop loop = { 0 };

    if (!IN_BOUNDS(start_row, start_col)) return;

    for (steps = 0; steps < RISE_TRACE_MAX_STEPS; steps++)
    {
        rows[steps % RISE_CORNER_WINDOW] = row;
        cols[steps % RISE_CORNER_WINDOW] = col;
        total++;

        if (steps >= RISE_CORNER_MAX_STEP + RISE_CORNER_MIN_STEP)
        {
            middle = (uint16)(steps - RISE_CORNER_MAX_STEP);
            consider_border_corner(rows, cols, middle, total, border_col,
                                   side_right, found, last_target_row, &best);
        }

        if (!maze_trace_step(&row, &col, &direction, side_right, RING_TARGET_TRACE_END_ROW, 0))
            break;
        if (maze_trace_closed(&loop, row, col, direction)) break;
    }

    /* 末端不足 RISE_CORNER_MAX_STEP 步的候选仍用已有的真实向量判断，至少各两步。
     * 否则黑块靠近顶部时，会只因最长采样窗不完整而提前丢点。 */
    middle = total > RISE_CORNER_MAX_STEP ? (uint16)(total - RISE_CORNER_MAX_STEP) : RISE_CORNER_MIN_STEP;
    for (; middle + RISE_CORNER_MIN_STEP < total; middle++)
        consider_border_corner(rows, cols, middle, total, border_col,
                               side_right, found, last_target_row, &best);

    /* 只在 RISE 的原始轮廓从顶部出画时，尝试一次白缝另一侧的实测角。 */
    if (!found && total >= 2 &&
        rows[(total - 1) % RISE_CORNER_WINDOW] < RING_TARGET_TRACE_END_ROW)
    {
        int16 top_col = cols[(total - 2) % RISE_CORNER_WINDOW];
        recover_rise_gap_corner(rows, cols, top_col, border_col, side_right, &best);
    }

    if (best.score > 0)
    {
        if (found)
        {
            found_last_target_row = best.row;
            found_last_target_col = best.col;
            found_target_row = best.row;
            found_target_col = side_right ? best.col : IMAGE_W - 1 - best.col;
            found_target_state = track_state;
            found_target_valid = 1;
        }
        else
        {
            rise_last_target_row = best.row;
            rise_last_target_col = best.col;
            /* 保留入口角位置供 FOUND 初次搜角参考。 */
            rise_corner_row = best.row;
            rise_corner_col = best.col;
            rise_target_row = best.row;
            rise_target_col = side_right ? best.col : IMAGE_W - 1 - best.col;
            rise_target_border_col = border_col;
            rise_target_state = track_state;
            rise_target_valid = 1;
        }
    }
}

uint8 search_rise_target(int16 *row, int16 *col)
{
    if (!rise_target_valid || rise_target_state != track_state ||
        (track_state != TRACK_STATE_ENTRY_RIGHT_RISE &&
         track_state != TRACK_STATE_ENTRY_LEFT_RISE))
        return 0;
    if (row != NULL) *row = rise_target_row;
    if (col != NULL) *col = rise_target_col;
    return 1;
}

uint8 search_found_target(int16 *row, int16 *col)
{
    if (!found_target_valid || found_target_state != track_state ||
        !track_ring_found_state())
        return 0;
    if (row != NULL) *row = found_target_row;
    if (col != NULL) *col = found_target_col;
    return 1;
}

void search_continue_rise_edge(void)
{
    int16 row, col;
    uint8 right_ring = (uint8)(track_state == TRACK_STATE_ENTRY_RIGHT_RISE);
    uint8 first, count;
    int16 border_col;

    if (!search_rise_target(&row, &col)) return;
    border_col = rise_target_border_col;
    first = right_ring ? L_edge_count : R_edge_count;
    /* 原图已恢复。以补线侧贴边，从拐点朝环内起步（归一化方向 3），
     * 避免默认朝上时沿拐点的另一条臂折返。 */
    trace_edge((uint8)!right_ring, row, col, 0, 3);

    /* 接回原循侧外沿即结束，不能沿画面边缘的白缝绕到黑块背面。 */
    count = right_ring ? L_edge_count : R_edge_count;
    for (uint8 i = first; i < count; i++)
    {
        int16 continued_col = right_ring ? L_edge[i].col : IMAGE_W - 1 - R_edge[i].col;
        if (continued_col < border_col - 1) continue;
        if (right_ring) L_edge_count = (uint8)(i + 1);
        else            R_edge_count = (uint8)(i + 1);
        break;
    }
}

/* 只更新下帧固定行的参考，不限制本帧缺起点恢复。
 * 同行接回的真实点可以作参考；沿屏幕边缘补线只表示本侧开口，
 * 之后在贴边范围等重入，不把补点或上方接回点记作实测起点。 */
static void normal_remember_start_points(void)
{
    uint8 side;
    if (!normal_seed_prepared) return;
    for (side = 0; side < 2; side++)
    {
        if (normal_start_cols[side] >= 0)
        {
            normal_start_ref[side] = normal_start_cols[side];
        }
        else if ((side ? R_edge_count : L_edge_count) != 0 &&
                 (side ? R_edge[0].row : L_edge[0].row) == SEARCH_START_ROW)
        {
            uint8 flag = side ? R_edge[0].flag : L_edge[0].flag;
            if (flag == 1)
                normal_start_ref[side] = side ? R_edge[0].col : L_edge[0].col;
            else if (flag == 2)
                normal_start_ref[side] = -1;
        }
    }
}

void search_track_edges(void)
{
    /* 只由搜线核串行使用；扩大补黑带时不增加 CPU1 栈占用。 */
    static uint8 saved_border[IMAGE_H][RISE_BORDER_MAX_COLS];
    uint8 side_right = (uint8)(track_state == TRACK_STATE_ENTRY_RIGHT_RISE ||
                                track_state == TRACK_STATE_EXIT_RIGHT_FOUND);
    uint8 rise = (uint8)(track_state == TRACK_STATE_ENTRY_RIGHT_RISE ||
                         track_state == TRACK_STATE_ENTRY_LEFT_RISE);
    uint8 cross = (uint8)(track_state == TRACK_STATE_CROSS && !ring_probe_active);
    uint8 found = track_ring_found_state();
    uint8 remember_start = (uint8)(normal_tracks_start_points() && !normal_start_frame_ready);
    /* fhold 保护期内 FOUND 只做原有搜线，不填黑、不爬出环角。 */
    uint8 found_detect = (uint8)(found && !track_in_found_hold());
    int16 cross_border[2];
    int16 border_col = IMAGE_W - RISE_BORDER_COLS;
    int16 border_cols = RISE_BORDER_COLS;
    int16 row;
    int16 offset;

    /* 入场确认暂存的远角只对同一帧有效，重新搜线即作废。 */
    cross_far_prechecked = 0;
    rise_target_valid = 0;
    rise_target_row = rise_target_col = -1;
    found_target_valid = 0;
    found_target_row = found_target_col = -1;
    if (image_use == NULL)
    {
        find_start_point(image_use);
        search_neighborhood();
        return;
    }
    if (found)
    {
        /* 控制边界先按原图完成；后续填黑只供局部爬角，不重写起点或边界数组。 */
        find_start_point(image_use);
        search_neighborhood();
    }
    if (cross)
        cross_pad_borders(cross_border);
    else if (rise || found_detect)
    {
        border_col = rise_border_column(side_right);
        border_cols = (int16)(IMAGE_W - border_col);
        /* 同一组列从第 0 行一直补到最后一行，不随各行黑白变化中断。 */
        for (row = 0; row < IMAGE_H; row++)
            for (offset = 0; offset < border_cols; offset++)
            {
                int16 col = side_right ? IMAGE_W - 1 - offset : offset;
                saved_border[row][offset] = image_use[row][col];
                image_use[row][col] = BLACK;
            }
    }

    if (!found)
    {
        find_start_point(image_use);
        search_neighborhood();
        if (remember_start) normal_remember_start_points();
    }
    if (cross)
    {
        cross_restore_borders(cross_border);
    }
    else if (rise || found_detect)
    {
        if (found_detect)
        {
            /* 从原图选中的近端白区向内侧找角；不改控制搜线的起点和边界数组。 */
            int16 base = normal_seed_prepared ? normal_seed_col : IMAGE_W / 2;
            int16 seed = find_edge_seed_from_col(image_use, SEARCH_START_ROW, side_right, base);
            if (seed >= 0)
                locate_border_target(side_right, border_col, SEARCH_START_ROW, seed);
        }
        else if (side_right ? right_findflag : left_findflag)
        {
            locate_border_target(side_right, border_col,
                                  side_right ? R_start_y : L_start_y,
                                  side_right ? R_start_x : L_start_x);
        }
        /* 状态机可能切换阶段；先恢复，下一遍仍使用本帧原始二值图。 */
        for (row = 0; row < IMAGE_H; row++)
            for (offset = 0; offset < border_cols; offset++)
            {
                int16 col = side_right ? IMAGE_W - 1 - offset : offset;
                image_use[row][col] = saved_border[row][offset];
            }
    }
    /* FOUND 控制继续消费原图外侧边界及标定宽度；独立目标只用于视觉退出。 */
}

// ==================== 清除边界点 ==================== //
void clear_find_point(void)
{
    for (int i = 0; i < L_edge_count; i++)
    {
        L_edge[i].row = 0;
        L_edge[i].col = 0;
        L_edge[i].flag = 0;
    }
    for (int i = 0; i < R_edge_count; i++)
    {
        R_edge[i].row = 0;
        R_edge[i].col = 0;
        R_edge[i].flag = 0;
    }
    L_edge_count = 0;
    R_edge_count = 0;
}

/* 前瞻行的图像行基准：冻结为改动前的起始行 51。
 * 前瞻行公式保持 row = 基准 - devrow / IMAGE_SCALE 不变；
 * 以后改 SEARCH_START_ROW 不会再移动前瞻行，菜单 devrow 读数也保持原口径。 */
#define LOOKAHEAD_ROW_FIXED_BASE  51

/* dev_servo_row — 前瞻行 / 舵机偏差计算行（图像行号）
 * ★ 公式不变：LOOKAHEAD_ROW_FIXED_BASE - devrow / IMAGE_SCALE；
 *   这里不再引用 SEARCH_START_ROW。菜单 devrow 仍是“距原起始行上方多少行”。
 * ★ 行号仍夹到图像范围 —— row 是逐行数组下标，越界会读飞。 */
static int16 dev_servo_row(void)
{
    /* devrow 仍按原始相机行保存，菜单读数保持原口径。 */
    int row = LOOKAHEAD_ROW_FIXED_BASE - (int)(dev_row_above / IMAGE_SCALE);

    if (row < 0)
        row = 0;
    if (row > IMAGE_H - 1)
        row = IMAGE_H - 1;

    return (int16)row;
}

/* search_dev_servo_row — 对外暴露的前瞻行号（已夹到图像范围）。
 * 拐点检测的最远行按它现算，菜单里改 devrow 后拐点窗口自动跟着走。 */
int16 search_dev_servo_row(void)
{
    return dev_servo_row();
}

/* IN 阶段未确认外侧拐点前，寻线起点行提到前瞻行下方
 * 这么多行（压缩图行）；确认拐点（left_follow_mode = 1）后恢复
 * SEARCH_START_ROW。行号越大越靠近车，所以只允许上提，不能压到固定行以下。 */
#define IN_START_BELOW_LOOKAHEAD  20

static int16 search_scan_start_row(void)
{
    if (inside_state() && !left_follow_mode)
    {
        int16 row = (int16)(dev_servo_row() + IN_START_BELOW_LOOKAHEAD);
        if (row > SEARCH_START_ROW) row = SEARCH_START_ROW;
        if (row < Boundary_search_end) row = Boundary_search_end;
        return row;
    }
    return SEARCH_START_ROW;
}

/* dev_avg_value — 偏差求和 ÷ 行数，返回浮点平均。
 * 2026-10-26：不再四舍五入到整数像素；对外的一位小数在 track.c 的最终
 * 发布处统一量化，这里保留完整平均值。 */
static float dev_avg_value(int32 sum, int count)
{
    if (count <= 0) return 0.0f;
    return (float)sum / (float)count;
}

/* dev_avg_rows — [top, bot] 行内所有有效中线求等权平均，返回偏差；
 * valid_out 回传参与平均的行数（0 = 这个行窗里一条中线都没有）。 */
static float dev_avg_rows(const int16 *mid_by_row, int top, int bot, int *valid_out)
{
    int32 sum = 0;
    int   count = 0;

    if (top < 0) top = 0;
    if (bot > IMAGE_H - 1) bot = IMAGE_H - 1;
    if (top > bot) { int t = top; top = bot; bot = t; }

    for (int row = top; row <= bot; row++)
    {
        if (mid_by_row[row] == -1) continue;
        sum += (int32)(mid_by_row[row] - IMAGE_W / 2);
        count++;
    }

    *valid_out = count;
    return dev_avg_value(sum, count);
}

/* dev_five_rows — 前瞻窗口偏差取段（全状态统一，2026-11-16 起含 RISE / IN）
 * 正常情况：以菜单 devrow 算出的前瞻行为中心，向上、向下各取
 *   DEV_AVG_ROW_SPAN 行（默认 3，共 7 行）等权平均。
 * 窗口里有行没有有效中线时：整窗向车方向（行号增大）逐行滑动，直到窗口内
 *   所有行都有有效中线。**不再退回固定环岛行窗。**
 * 整幅图都凑不出连续有效窗口时，退一步按"前瞻行没有偏差就用下一行"：
 *   用滑动过程中第一个自身有效的行做窗口中心，窗口内仍按有效行平均。
 *   若前瞻行及以下全都没有有效中线，用滑动过程中有效行最多的窗口
 *   （并列时取离前瞻行最近的那个）。
 * 一行有效中线都找不到才返回 fallback_deviation。
 * 返回浮点平均；对外的一位小数在 track.c 最终发布处统一量化。 */
static float dev_five_rows(const int16 *mid_by_row, float fallback_deviation, int *valid_out)
{
    int   center = (int)dev_servo_row();
    int   last_center = IMAGE_H - 1 - DEV_AVG_ROW_SPAN;
    int   first_center;
    int   c;
    int   valid;
    int   best_valid = 0;
    float dev;
    float best_dev = 0.0f;

    /* 5 行窗口必须完整落在图像内，拐点不参与窗口选择。 */
    if (center < DEV_AVG_ROW_SPAN) center = DEV_AVG_ROW_SPAN;
    if (center > last_center) center = last_center;
    /* 屏幕前瞻行线跟着本帧实际取段窗口走。 */
    dev_steering_row = (int16)center;
    if (center > last_center)
    {
        *valid_out = 0;
        return fallback_deviation;
    }
    first_center = center;

    /* ---- 1. 整窗滑动：第一个 5 行都有效的窗口就是本帧取段 ---- */
    for (c = first_center; c <= last_center; c++)
    {
        dev = dev_avg_rows(mid_by_row, c - DEV_AVG_ROW_SPAN,
                                      c + DEV_AVG_ROW_SPAN, &valid);
        if (valid >= DEV_AVG_ROW_COUNT)
        {
            *valid_out = valid;
            return dev;
        }
        if (valid > best_valid)
        {
            best_valid = valid;
            best_dev = dev;
        }
    }

    /* ---- 2. 凑不出连续 5 行：前瞻行无效就取下一行（第一个自身有效的行）----
     * 窗口内仍按有效行平均；这条就是"下一行的偏差"。 */
    for (c = first_center; c <= last_center; c++)
    {
        if (mid_by_row[c] == -1)
            continue;
        dev = dev_avg_rows(mid_by_row, c - DEV_AVG_ROW_SPAN,
                                      c + DEV_AVG_ROW_SPAN, &valid);
        *valid_out = valid;
        return dev;
    }

    /* ---- 3. 前瞻行及以下都没有中线：用滑动过程中最满的窗口 ---- */
    if (best_valid > 0)
    {
        *valid_out = best_valid;
        return best_dev;
    }

    *valid_out = 0;
    return fallback_deviation;
}

/* dev_from_midline — 偏差取段（全工程唯一的偏差平均实现）
 * 2026-11-16 起全状态统一走 dev_five_rows() 的前瞻窗口，
 * RISE / IN 不再使用固定的环内第 21~51 行窗口。
 * 行缺失时向车方向滑动/取下一行，不再退回环岛行窗。
 * NORMAL / DETECT 静默期 / IN 双起点丢失时，若最终有效行仍不足
 *   NORMAL_RECOVERY_MIN_ROWS 行，则以最近可见中线行为中心重开同样长度的窗口，
 *   保证丢线时也能给出偏差。RISE 仍是单边接角边，不走双起点补救。
 * 返回浮点平均；对外的一位小数在 track.c 最终发布处统一量化。 */
static float dev_from_midline(const int16 *mid_by_row, float fallback_deviation)
{
    int   valid_rows;
    float dev;

    dev = dev_five_rows(mid_by_row, fallback_deviation, &valid_rows);

    /* NORMAL / DETECT 静默期 / IN 双起点丢失、且有效行不足 3 行：
     * 以最近有效行为中心重开窗口。 */
    if (valid_rows < NORMAL_RECOVERY_MIN_ROWS && normal_double_seed_missing &&
        (track_state == TRACK_STATE_NORMAL || track_in_detect_hold() ||
         inside_state()) &&
        search_mode == SEARCH_MODE_MIDDLE)
    {
        /* 从本帧循线起始行（IN 未确认拐点时是提升后的行）往上找最近的有效中线
         * （不是从窗口下边缘找：窗口和起始行之间那一段也属于"离车最近"的候选）。 */
        int scan_row = (int)search_scan_start_row();
        int nearest = scan_row;
        int rtop;
        int rbot;

        while (nearest >= Boundary_search_end && mid_by_row[nearest] == -1)
            nearest--;

        if (nearest >= Boundary_search_end)
        {
            /* 以最近有效行为中心重开同样长度的窗口（丢线时也能给出偏差）。 */
            rtop = nearest - DEV_AVG_ROW_SPAN;
            rbot = nearest + DEV_AVG_ROW_SPAN;
            if (rtop < Boundary_search_end - 1) rtop = Boundary_search_end - 1;
            if (rbot > scan_row)                rbot = scan_row;

            dev = dev_avg_rows(mid_by_row, rtop, rbot, &valid_rows);
            if (valid_rows == 0)
                dev = (float)(mid_by_row[nearest] - IMAGE_W / 2);
        }
    }

    return dev;
}

/* ImageDeal — 逐行结果表（2026-10-11 按参考工程移植） */
ImageDealDatatypedef ImageDeal[IMAGE_H];

/* 环岛等状态的基础结果：双边取中点，单边按当前状态的赛道宽度推算。
 * NORMAL / IN 在 publish_imagedeal_edges() 中另行处理；RISE 走专用分支。 */
static void fill_imagedeal_row(int16 row, int16 l, int16 r)
{
    /* 单边缺行时按当前状态的赛道全宽推算。FOUND 也走标定表：
     * 外侧由原图边界数组给出，不再先用普通全宽过渡。 */
    int16 width = track_width_for_row(row);

    if (l != -1 && r != -1)              /* 两边都真扫到：中点 */
    {
        ImageDeal[row].LeftBorder  = l;
        ImageDeal[row].RightBorder = r;
        ImageDeal[row].Center      = (int16)((l + r) / 2);
        ImageDeal[row].Wide        = (int16)(r - l);
        ImageDeal[row].IsLeftFind  = 'T';
        ImageDeal[row].IsRightFind = 'T';
    }
    else if (l != -1)                    /* 只有左边界：右边按**一整个赛道宽**推 */
    {
        ImageDeal[row].LeftBorder  = l;
        ImageDeal[row].RightBorder = (int16)(l + width);
        ImageDeal[row].Center      = (int16)((2 * l + width) / 2);
        ImageDeal[row].Wide        = width;
        ImageDeal[row].IsLeftFind  = 'T';
        ImageDeal[row].IsRightFind = 'F';
    }
    else if (r != -1)                    /* 只有右边界 */
    {
        ImageDeal[row].LeftBorder  = (int16)(r - width);
        ImageDeal[row].RightBorder = r;
        ImageDeal[row].Center      = (int16)((2 * r - width) / 2);
        ImageDeal[row].Wide        = width;
        ImageDeal[row].IsLeftFind  = 'F';
        ImageDeal[row].IsRightFind = 'T';
    }
    else                                 /* 两边都没扫到：整行无数据（见上面【二】） */
    {
        ImageDeal[row].LeftBorder  = -1;
        ImageDeal[row].RightBorder = -1;
        ImageDeal[row].Center      = -1;
        ImageDeal[row].Wide        = -1;
        ImageDeal[row].IsLeftFind  = 'F';
        ImageDeal[row].IsRightFind = 'F';
    }

    /* ★ 补出来的那一侧**不夹取**（可能落到 0~187 之外）：夹了 Center 就不再等于
     *   (Left+Right)/2，也就和旧 midline_by_row 对不上了。反正边界列现在没有消费方。 */
}

/* NORMAL 的边界点经平滑后可能向黑区偏 1~2 像素，只向赛道内侧找白点。 */
static int16 normal_white_anchor(int16 row, int16 col, int16 inward)
{
    int16 step;
    if (col < 0 || col >= IMAGE_W) return -1;
    for (step = 0; step <= 2; step++)
    {
        int16 x = (int16)(col + step * inward);
        if (x < 0 || x >= IMAGE_W) break;
        if (image_use[row][x] == WHITE) return x;
    }
    return -1;
}

/* 只忽略八个邻点全白的孤立黑噪点；连续黑线（包括单像素边线）不能跨越。 */
static uint8 normal_row_passable(int16 row, int16 col)
{
    return normal_pixel_passable(image_use, row, col);
}

/* Follow the visible near road upward, including rows omitted by contour
 * smoothing. A black separator must not be crossed to obtain a nicer pair of
 * edge points. At a split, prefer the branch nearest the preceding road's
 * direction; a short opening into a neighbor must not suddenly double width. */
static uint8 normal_continue_lane(int16 row, NormalLaneContext *lane,
                                  int16 left_anchor, int16 right_anchor,
                                  int16 *first_out, int16 *last_out,
                                  uint8 *virtual_left, uint8 *virtual_right)
{
    int16 col = 0;
    int16 best_first = -1, best_last = -1;
    int16 predict = (int16)(lane->center + lane->delta);
    int16 width = (int16)(lane->last - lane->first);
    int best_score = 32767;
    *virtual_left = *virtual_right = 0;
    if (left_anchor >= 0 && right_anchor >= 0 && left_anchor > right_anchor)
    {
        lane->blocked = 1;
        return 0;
    }
    while (col < IMAGE_W)
    {
        int16 first, last, middle;
        int distance, width_change, score;
        while (col < IMAGE_W && !normal_row_passable(row, col)) col++;
        first = col;
        while (col < IMAGE_W && normal_row_passable(row, col)) col++;
        last = (int16)(col - 1);
        if (last - first + 1 < NORMAL_LANE_MIN_WIDTH ||
            last < lane->first - 1 || first > lane->last + 1) continue;
        if ((left_anchor >= 0 &&
             (left_anchor < first || left_anchor > last)) ||
            (right_anchor >= 0 &&
             (right_anchor < first || right_anchor > last))) continue;
        middle = (int16)((first + last) / 2);
        distance = middle - predict;
        if (distance < 0) distance = -distance;
        width_change = last - first - width;
        if (width_change < 0) width_change = -width_change;
        score = 4 * distance + width_change;
        if (score < best_score)
        {
            best_score = score;
            best_first = first;
            best_last = last;
        }
    }
    if (best_first < 0)
    {
        lane->blocked = 1;
        return 0;
    }
    if (best_last - best_first > width + NORMAL_LANE_WIDEN_STEP)
    {
        int left_open = lane->first - best_first;
        int right_open = best_last - lane->last;
        if (right_open > NORMAL_LANE_WIDEN_STEP && left_open <= NORMAL_LANE_WIDEN_STEP)
        {
            best_last = (int16)(best_first + width);
            *virtual_right = 1;
        }
        else if (left_open > NORMAL_LANE_WIDEN_STEP && right_open <= NORMAL_LANE_WIDEN_STEP)
        {
            best_first = (int16)(best_last - width);
            *virtual_left = 1;
        }
        else
        {
            int16 left = (int16)(predict - width / 2);
            if (left < best_first) left = best_first;
            if (left + width > best_last) left = (int16)(best_last - width);
            best_first = left;
            best_last = (int16)(left + width);
            *virtual_left = *virtual_right = 1;
        }
    }
    *first_out = best_first;
    *last_out = best_last;
    return 1;
}

/* DETECT静默期 / FOUND沿用NORMAL白区配对。repaired表示调用方已提供可信补线：
 * 补线和实测线先配成几何车道，再走同一套双边中点/单边宽度计算。
 * 从本行真实轮廓出发时，只在同一段白区内配对边界。
 * 急弯内侧轮廓回折时，不能跨黑区把返回段与外侧边界配成中线；
 * 对侧轮廓因点数用尽/平滑缺行而缺失时，可恢复白区内实际可见的黑白边界。 */
static void fill_normal_imagedeal_row(int16 row, int16 l, int16 r,
                                     NormalLaneContext *lane, uint8 repaired)
{
    int16 left_anchor, right_anchor;
    int16 owner_left_anchor, owner_right_anchor;
    int16 first, last, mid;
    uint8 virtual_left = 0, virtual_right = 0;
    uint8 has_edge = (uint8)(l >= 0 || r >= 0);
    if (image_use == NULL || (lane->blocked && !repaired))
    {
        fill_imagedeal_row(row, -1, -1);
        return;
    }
    if (repaired)
    {
        /* 不能再从原图重搜并覆盖已连接的边：横向黑臂可以正好穿过补线。
         * 有可信补线时重新接通lane，后续普通行从本行几何继续追踪。 */
        if (!has_edge || (l >= 0 && r >= 0 && l >= r))
        {
            fill_imagedeal_row(row, -1, -1);
            return;
        }
        first = l >= 0 ? l : 0;
        last = r >= 0 ? r : IMAGE_W - 1;
        lane->blocked = 0;
    }
    else
    {
        left_anchor = normal_white_anchor(row, l, 1);
        right_anchor = normal_white_anchor(row, r, -1);
        if (!(l >= 0 && r >= 0) &&
            ((l >= 0 && left_anchor < 0) || (r >= 0 && right_anchor < 0) ||
             (left_anchor >= 0 && right_anchor >= 0 && left_anchor > right_anchor)))
        {
            lane->blocked = 1;
            fill_imagedeal_row(row, -1, -1);
            return;
        }
        owner_left_anchor = left_anchor;
        owner_right_anchor = right_anchor;
        /* With both contours present, the historical near-lane continuity score
         * remains authoritative because a returning contour can pair a neighbor. */
        if (l >= 0 && r >= 0)
            owner_left_anchor = owner_right_anchor = -1;
        if (lane->valid)
        {
            if (!normal_continue_lane(row, lane, owner_left_anchor, owner_right_anchor,
                                      &first, &last, &virtual_left, &virtual_right))
            {
                fill_imagedeal_row(row, -1, -1);
                return;
            }
        }
        else
        {
            if ((left_anchor < 0 && right_anchor < 0) ||
                (left_anchor >= 0 && right_anchor >= 0 && left_anchor > right_anchor))
            {
                fill_imagedeal_row(row, -1, -1);
                return;
            }

            first = last = (left_anchor >= 0) ? left_anchor : right_anchor;
            while (first > 0 && normal_row_passable(row, (int16)(first - 1))) first--;
            while (last < IMAGE_W - 1 && normal_row_passable(row, (int16)(last + 1))) last++;
            if (right_anchor >= 0 && (right_anchor < first || right_anchor > last))
            {
                fill_imagedeal_row(row, -1, -1);
                return;
            }
        }
    }

    mid = (int16)((first + last) / 2);
    lane->delta = lane->valid ? (int16)(mid - lane->center) : 0;
    if (lane->delta > 6) lane->delta = 6;
    if (lane->delta < -6) lane->delta = -6;
    lane->first = first;
    lane->last = last;
    lane->center = mid;
    lane->valid = 1;
    /* Connectivity survives omitted rows, but no contour evidence means no
     * published center. */
    if (!has_edge)
    {
        fill_imagedeal_row(row, -1, -1);
        return;
    }

    /* 白区触到画面边缘不代表找到了边界，仍走原单边半宽推算。 */
    if (!repaired)
    {
        l = (first > 0) ? first : -1;
        r = (last < IMAGE_W - 1) ? last : -1;
    }
    fill_imagedeal_row(row, l, r);
    if (virtual_left) ImageDeal[row].IsLeftFind = 'F';
    if (virtual_right) ImageDeal[row].IsRightFind = 'F';
    mid = ImageDeal[row].Center;
    if (l < 0 && r < 0) return;

    /* 单边固定半宽落到可见赛道之外时，用该白区的可见中点兜底。 */
    if (mid < first || mid > last)
    {
        if (l < 0) ImageDeal[row].LeftBorder = first;
        if (r < 0) ImageDeal[row].RightBorder = last;
        ImageDeal[row].Wide = (int16)(ImageDeal[row].RightBorder - ImageDeal[row].LeftBorder);
        mid = (int16)((first + last) / 2);
    }
    /* 中点恰好是已忽略的孤立噪点时，取旁边的白点。 */
    if (!repaired && image_use[row][mid] != WHITE)
    {
        if (mid < last && image_use[row][mid + 1] == WHITE) mid++;
        else if (mid > first && image_use[row][mid - 1] == WHITE) mid--;
    }
    ImageDeal[row].Center = mid;
}

/* IN 前瞻行上方只有单边时，用最近完整双边行的宽度补边；找不到返回 -1。 */
static int16 inside_nearest_lane_width(int row, const int16 *l_by_row,
                                       const int16 *r_by_row)
{
    int d;

    for (d = 1; d < IMAGE_H; d++)
    {
        int rr;

        /* 先看更远的上一行，再看更近的下一行；同距时取上一行。 */
        rr = row - d;
        if (rr >= 0 && l_by_row[rr] >= 0 && r_by_row[rr] >= 0 &&
            l_by_row[rr] < r_by_row[rr])
            return (int16)(r_by_row[rr] - l_by_row[rr]);

        rr = row + d;
        if (rr <= SEARCH_START_ROW && l_by_row[rr] >= 0 && r_by_row[rr] >= 0 &&
            l_by_row[rr] < r_by_row[rr])
            return (int16)(r_by_row[rr] - l_by_row[rr]);
    }

    return -1;
}

#define NORMAL_WEAK_MAX_ROWS      10  /* 弱侧最多约 1/5 个扫描区的实测行 */
#define NORMAL_GUIDE_ROWS          5  /* 排除短噪点和近水平的回折段 */
#define NORMAL_GUIDE_EXIT_GAP      8  /* 实边出画后最多跨到前瞻行的距离 */

/* NORMAL 开口处只修正控制中线。使用去程逐行实测标志，避免将贴屏补点或
 * 同一行的横向爬点计为有效行。左右镜像处理，拐点检测仍读原始轮廓。 */
static void normal_repair_open_center(void)
{
    int look = dev_servo_row();
    int anchor = look;
    int row, weak_rows = 0, last_repaired = -1;
    int16 edge, width, inward, fill_col;
    uint8 right;

    if (image_use == NULL || search_mode != SEARCH_MODE_MIDDLE || look > SEARCH_START_ROW)
        return;
    /* 两侧都只剩占位点时，向远处回找本帧最后一段实边。 */
    while (anchor >= 0 && ImageDeal[anchor].IsLeftFind != 'T' &&
           ImageDeal[anchor].IsRightFind != 'T')
        anchor--;
    if (anchor < NORMAL_GUIDE_ROWS - 1 || look - anchor > NORMAL_GUIDE_EXIT_GAP)
        return;
    if (ImageDeal[anchor].IsLeftFind == 'T' && ImageDeal[anchor].IsRightFind == 'T')
        return;
    right = (uint8)(ImageDeal[anchor].IsRightFind == 'T');
    inward = right ? -1 : 1;
    fill_col = screen_fill_column(right);
    edge = right ? ImageDeal[anchor].RightBorder : ImageDeal[anchor].LeftBorder;
    width = calibrated_ring_width((int16)look);
    /* 普通急弯的内侧也会出画，只有可见跨度明显大于标定全宽才纠偏。 */
    if ((right ? edge : IMAGE_W - 1 - edge) < width + width / 3) return;
    for (row = anchor; row > anchor - NORMAL_GUIDE_ROWS; row--)
    {
        const ImageDealDatatypedef *p = &ImageDeal[row];
        if ((right ? p->IsRightFind : p->IsLeftFind) != 'T' ||
            abs((right ? p->RightBorder : p->LeftBorder) - edge) >= NORMAL_GUIDE_ROWS)
            return;
    }
    /* 弱侧在前瞻附近恢复时沿用双边方案。向远处回找时还要排除近处已经换边。 */
    for (row = 0; row <= SEARCH_START_ROW; row++)
    {
        const ImageDealDatatypedef *p = &ImageDeal[row];
        if ((right ? p->IsLeftFind : p->IsRightFind) != 'T') continue;
        if (++weak_rows > NORMAL_WEAK_MAX_ROWS || abs(row - look) < NORMAL_GUIDE_ROWS ||
            (anchor < look && row > look)) return;
    }

    /* 只在同一白区内向内偏移半宽。实边到达画面边缘才允许沿相连的
     * 贴屏点短延伸，双实边、断线和交叉行保留原结果。 */
    for (row = 0; row <= SEARCH_START_ROW; row++)
    {
        ImageDealDatatypedef *p = &ImageDeal[row];
        int16 guide = right ? p->RightBorder : p->LeftBorder;
        int16 x, mid;
        if (guide < 0 || p->Center < 0 || (right ? p->IsLeftFind : p->IsRightFind) == 'T')
            continue;
        if ((right ? p->IsRightFind : p->IsLeftFind) != 'T' &&
            (row <= anchor || row > anchor + NORMAL_GUIDE_EXIT_GAP + DEV_AVG_ROW_SPAN ||
             row != last_repaired + 1 || guide != fill_col || abs(fill_col - edge) > 1))
            continue;
        width = calibrated_ring_width((int16)row);
        if ((right ? guide : IMAGE_W - 1 - guide) < width) continue;
        mid = (int16)(guide + inward * (width / 2));
        x = normal_white_anchor((int16)row, guide, inward);
        if (x < 0) continue;
        while ((mid - x) * inward > 0 && normal_row_passable((int16)row, x))
            x += inward;
        if (x != mid || image_use[row][mid] != WHITE) continue;
        p->Center = mid;
        last_repaired = row;
    }
}

/* NORMAL 先按最终绘制的逐行边界计算基础中线，实测标志发布后再修正单边大开口。
 * 只画一侧时以屏幕边缘作为对侧边界合成中点。
 * IN 保留原有补边逻辑；RISE 仍由 calculate_midline_deviation() 的专用分支发布。 */
static void publish_imagedeal_edges(const int16 *l_by_row, const int16 *r_by_row)
{
    int row;
    NormalLaneContext lane = { 0, 0, 0, 0, 0, 0 };
    uint8 normal_state = (uint8)(track_state == TRACK_STATE_NORMAL);
    uint8 inside = inside_state();
    int16 lookahead_row = inside ? dev_servo_row() : -1;
    /* DETECT静默期按NORMAL双边计算；非静默只用外侧实线，
     * 另一侧按逐行标定宽度推算。内侧回折钩不参与非静默DETECT目标。
     * FOUND 不走这里：calculate_midline_deviation() 直接用外侧行表
     * + 逐行标定宽度生成中线，不合成内侧。 */
    uint8 follow_lane = (uint8)(track_in_detect_hold() &&
                                search_mode == SEARCH_MODE_MIDDLE);

    if (follow_lane && normal_seed_prepared)
    {
        lane.first = normal_seed_first;
        lane.last = normal_seed_last;
        lane.center = normal_seed_col;
        lane.valid = 1;
    }

    for (row = IMAGE_H - 1; row >= 0; row--)
    {
        if (row > SEARCH_START_ROW)
        {
            /* 起点行以下迷宫寻线根本没扫到，整行记"无数据"。 */
            ImageDeal[row].LeftBorder  = -1;
            ImageDeal[row].RightBorder = -1;
            ImageDeal[row].Center      = -1;
            ImageDeal[row].Wide        = -1;
            ImageDeal[row].IsLeftFind  = 'F';
            ImageDeal[row].IsRightFind = 'F';
            continue;
        }

        if (normal_state || inside)
        {
            int16 l = l_by_row[row];
            int16 r = r_by_row[row];
            uint8 paired = (uint8)(l >= 0 && r >= 0 && l < r);
            /* 双边有效时直接取中点，不重配已找到的边线。
             * 双边相交仍视为无效，不退化成单边，否则会把返回段当作车道边界。 */
            ImageDeal[row].LeftBorder  = l;
            ImageDeal[row].RightBorder = r;
            ImageDeal[row].Wide        = paired ? (int16)(r - l) : -1;
            if (paired)
                ImageDeal[row].Center = (int16)((l + r) / 2);
            else if (row < lookahead_row && ((l >= 0) != (r >= 0)))
            {
                int16 edge = l >= 0 ? l : r;
                int16 inward = l >= 0 ? 1 : -1;
                int16 screen_edge = l >= 0 ? IMAGE_W - 1 : 0;
                int16 width = inside_nearest_lane_width(row, l_by_row, r_by_row);
                int16 mid = -1;

                if (width > 0)
                {
                    int16 derived = (int16)(edge + inward * width);
                    mid = (int16)((edge + derived) / 2);
                    if (mid >= 0 && mid < IMAGE_W)
                    {
                        if (derived >= 0 && derived < IMAGE_W)
                        {
                            if (l >= 0) ImageDeal[row].RightBorder = derived;
                            else        ImageDeal[row].LeftBorder  = derived;
                        }
                        ImageDeal[row].Wide = width;
                    }
                }
                ImageDeal[row].Center = (mid >= 0 && mid < IMAGE_W)
                    ? mid : (int16)((edge + screen_edge) / 2);
            }
            else if (l >= 0 && r < 0)
                ImageDeal[row].Center = (int16)((l + IMAGE_W - 1) / 2);
            else if (l < 0 && r >= 0)
                ImageDeal[row].Center = (int16)(r / 2);
            else
                ImageDeal[row].Center = -1;
            /* 实测标志在发布后由最终选中的 flag==1 点填写，补点仍为 F。 */
            ImageDeal[row].IsLeftFind  = 'F';
            ImageDeal[row].IsRightFind = 'F';
        }
        else if (follow_lane)
            fill_normal_imagedeal_row((int16)row, l_by_row[row], r_by_row[row], &lane, 0);
        else
            fill_imagedeal_row((int16)row, l_by_row[row], r_by_row[row]);
    }
}

/* 十字只补中线；边界仅发布最长白列实际扫到且通过筛选的部分。 */
static void publish_imagedeal_cross(void)
{
    int row;

    for (row = 0; row < IMAGE_H; row++)
    {
        int16 mid = midline_by_row[row];
        int16 l   = cross_row_left[row];
        int16 r   = cross_row_right[row];

        ImageDeal[row].LeftBorder  = l;
        ImageDeal[row].RightBorder = r;
        ImageDeal[row].Center      = mid;
        ImageDeal[row].Wide        = (l >= 0 && r >= 0) ? (int16)(r - l) : -1;
        ImageDeal[row].IsLeftFind  = (uint8)((l >= 0) ? 'T' : 'F');
        ImageDeal[row].IsRightFind = (uint8)((r >= 0) ? 'T' : 'F');
    }
}

/* search_virtual_edge_count — 当前数组里某一侧的补线点数（flag==2）。
 * 不依赖帧末统计刷新：phase1 搜完线、detect_corner_by_edge() 判拐点时
 * 读到的就是本帧当前值。side：0 = 左，1 = 右。 */
uint16 search_virtual_edge_count(uint8 side)
{
    uint16 i;
    uint16 count = 0;
    uint8 n = side ? R_edge_count : L_edge_count;

    for (i = 0; i < n; i++)
    {
        if ((side ? R_edge[i].flag : L_edge[i].flag) == 2)
            count++;
    }
    return count;
}

/* update_normal_fill_stats — 统计本帧 NORMAL 控制边界里的补线点。
 * 只数 flag==2：recover_missing_edge() 在缺侧时沿屏幕边缘补出来的占位点；
 * flag==1 的真实轮廓、flag==0 的空槽都不算。
 * NORMAL 帧每次发布边界后刷新一次；其它状态（含 CROSS）直接清零，
 * 调试读数表示本帧 NORMAL 搜线生成的占位点数量。 */
static void update_normal_fill_stats(uint8 normal_state)
{
    normal_fill_left  = 0;
    normal_fill_right = 0;

    if (normal_state)
    {
        normal_fill_left  = search_virtual_edge_count(0);
        normal_fill_right = search_virtual_edge_count(1);
    }

    normal_fill_total = (uint16)(normal_fill_left + normal_fill_right);
}

/* 偏差的取数口：ImageDeal[] → 逐行中线 → 交给 dev_from_midline()。 */
static float dev_from_deal(float fallback_deviation)
{
    static int16 deal_mid[IMAGE_H];
    int row;

    for (row = 0; row < IMAGE_H; row++)
        deal_mid[row] = ImageDeal[row].Center;

    return dev_from_midline(deal_mid, fallback_deviation);
}

float calculate_midline_deviation(void)
{
    int16 left_col_by_row[IMAGE_H];
    int16 right_col_by_row[IMAGE_H];
    /* DETECT静默期按NORMAL双边取线；非静默只用外侧实线，
     * 再按逐行标定宽度推算中线。 */
    uint8 detect_hold = track_in_detect_hold();
    uint8 ring_dual = track_ring_dual_edges();
    uint8 ring_found = (uint8)(ring_dual && track_ring_found_state());
    /* FOUND 的外侧必须由 NORMAL 结果独立提供：左环只循右边界，右环只循左边界。
     * 另一条边可能仍是 IN 阶段留下的内圈回折轮廓，不能让它参与 NORMAL 配对，
     * 否则后面的 ring_track_width 会建立在错误的外侧上。 */
    uint8 found_right_ring = (uint8)(track_state == TRACK_STATE_EXIT_RIGHT_FOUND);
    uint8 ring_repair_mask = 0;
    uint8 normal_state = (uint8)(track_state == TRACK_STATE_NORMAL);
    uint8 normal = (uint8)(normal_state ||
                           (detect_hold && search_mode == SEARCH_MODE_MIDDLE));
    /* 2026-11-16：IN 按 NORMAL 双边口径寻线，两侧都消费
     * NORMAL 补出的 flag==2 占位点；中线由双边中点合成，不再用单边 + 半宽。 */
    uint8 inside_dual = inside_state();
    uint8 detect_left = (uint8)(track_state == TRACK_STATE_ENTRY_LEFT_DETECT &&
                                !detect_hold);
    uint8 detect_right = (uint8)(track_state == TRACK_STATE_ENTRY_RIGHT_DETECT &&
                                 !detect_hold);
    uint8 rise_right = (uint8)(track_state == TRACK_STATE_ENTRY_RIGHT_RISE);
    uint8 rise_left = (uint8)(track_state == TRACK_STATE_ENTRY_LEFT_RISE);
    uint8 rise = (uint8)(rise_right || rise_left);
    uint8 left_count = forward_edge_count(0);
    uint8 right_count = forward_edge_count(1);

    /* 本帧 NORMAL 补线点数统计：此时 L_edge/R_edge 已由本帧最终一遍搜线写定。 */
    update_normal_fill_stats(normal_state);

    for(int i=0;i<IMAGE_H;i++)
    {
        left_col_by_row[i] = -1;
        right_col_by_row[i] = -1;
    }

    /* NORMAL / IN 同时消费真实点 flag==1 和补线点 flag==2，
     * 逐行边界即最终合成依据。
     * FOUND 的外侧、DETECT 的循侧也允许消费补点（recover_missing_edge() 沿屏幕
     * 边缘补出的 flag==2 占位点）。
     * RISE 只消费接角补点和同侧续爬的实线点；另一侧不参与中线。 */
    for(uint8 i=0;i<left_count;i++)
        if((L_edge[i].flag == 1 || ((normal_state || inside_dual) && L_edge[i].flag == 2) ||
            (ring_found && found_right_ring && L_edge[i].flag != 0) ||
            (detect_right && L_edge[i].flag != 0) ||
            (rise_right && L_edge[i].flag == 2)) &&
           IN_BOUNDS(L_edge[i].row, L_edge[i].col))
        {
            int16 row = L_edge[i].row;
            /* 左环 FOUND 的左边界是待补出的内侧，完全交给宽度表；
             * 右环 FOUND 则保留左边界作为 NORMAL 外侧（含 flag==2 补点）。 */
            if (ring_found && !found_right_ring) continue;
            if (rise_left) continue;
            if (rise_right)
            {
                /* 补线先于续爬写入，同一行只取首点。 */
                if (left_col_by_row[row] == -1)
                    left_col_by_row[row] = L_edge[i].col;
            }
            else if (left_col_by_row[row] == -1 ||
                (!normal && !ring_dual && !detect_right && !rise_left) ||
                left_col_by_row[row] < L_edge[i].col)
            {
                left_col_by_row[row] = L_edge[i].col;
                outer_left_real_by_row[row] = (uint8)(L_edge[i].flag == 1);
            }
        }

    for(uint8 i=0;i<right_count;i++)
        if((R_edge[i].flag == 1 || ((normal_state || inside_dual) && R_edge[i].flag == 2) ||
            (ring_found && !found_right_ring && R_edge[i].flag != 0) ||
            (detect_left && R_edge[i].flag != 0) ||
            (rise_left && R_edge[i].flag == 2)) &&
           IN_BOUNDS(R_edge[i].row, R_edge[i].col))
        {
            int16 row = R_edge[i].row;
            /* 右环 FOUND 的右边界是待补出的内侧；左环 FOUND 则保留右边界
             * 作为 NORMAL 外侧（含 flag==2 补点）。 */
            if (ring_found && found_right_ring) continue;
            if (rise_right) continue;
            if (rise_left)
            {
                if (right_col_by_row[row] == -1)
                    right_col_by_row[row] = R_edge[i].col;
            }
            else if (right_col_by_row[row] == -1 ||
                (!normal && !ring_dual && !detect_left && !rise_right) ||
                right_col_by_row[row] > R_edge[i].col)
            {
                right_col_by_row[row] = R_edge[i].col;
                outer_right_real_by_row[row] = (uint8)(R_edge[i].flag == 1);
            }
        }

    /* 非静默 DETECT 只用外侧实线；静默期按 NORMAL 双边循线（detect_left/right
     * 在上面已经被静默期清掉）。非静默 DETECT 的内侧点不能参与目标；外侧丢失时
     * 也不能改用内侧，避免两种中心来回切换。 */
    if (detect_left || detect_right)
    {
        for (int row = 0; row < IMAGE_H; row++)
        {
            if (detect_left) left_col_by_row[row] = -1;
            else right_col_by_row[row] = -1;
        }
    }

    /* IN 自己决定补线范围；FOUND 继续使用原图的 NORMAL 外侧边界。 */
    if (ring_dual && !ring_found)
    {
        memcpy(ring_raw_left_by_row, left_col_by_row, sizeof(ring_raw_left_by_row));
        memcpy(ring_raw_right_by_row, right_col_by_row, sizeof(ring_raw_right_by_row));
        ring_repair_mask = track_repair_ring_bounds(left_col_by_row,
                                                  right_col_by_row);
    }

    /* 逐行表 → ImageDeal
     * 在补线之后、偏差块之前）。偏差从此从 ImageDeal 取数，见 dev_from_deal()。 */
    /* RISE 用接角补线和续爬组成一侧边界，按固定半宽推算中线，不合成对边。
     * NORMAL 和 IN 的中线分别按本状态口径合成（见 publish_imagedeal_edges）。
     * FOUND / DETECT：左环只循右边界、右环只循左边界（循侧），
     * 内侧直接由循侧 ± track_width_for_row() 推出，不经过 NORMAL 白区配对。 */
    if (rise)
    {
        /* 中线从补线向车道内偏移半宽，不依赖另一侧边界。 */
        for (int row = 0; row < IMAGE_H; row++)
        {
            int16 guide = rise_right ? left_col_by_row[row] : right_col_by_row[row];
            int16 width;
            int16 mid;
            if (row > SEARCH_START_ROW || !IN_BOUNDS(row, guide))
            {
                fill_imagedeal_row((int16)row, -1, -1);
                continue;
            }
            width = track_width_for_row((int16)row);
            if (rise_right)
            {
                ImageDeal[row].LeftBorder = guide;
                ImageDeal[row].RightBorder = -1;
                mid = (int16)(guide + width / 2);
            }
            else
            {
                ImageDeal[row].LeftBorder = -1;
                ImageDeal[row].RightBorder = guide;
                mid = (int16)(guide - width / 2);
            }
            ImageDeal[row].Wide = width;
            ImageDeal[row].Center = (mid >= 0 && mid < IMAGE_W) ? mid : -1;
            ImageDeal[row].IsLeftFind = 'F';
            ImageDeal[row].IsRightFind = 'F';
        }
    }
    else if (ring_found || detect_left || detect_right)
    {
        uint8 right_ring = ring_found ? found_right_ring : detect_right;
        for (int row = 0; row < IMAGE_H; row++)
        {
            int16 outer = right_ring ? left_col_by_row[row] : right_col_by_row[row];
            uint8 outer_real = right_ring ? outer_left_real_by_row[row]
                                          : outer_right_real_by_row[row];
            int16 width;
            int16 inner;
            int16 mid;

            if (row > SEARCH_START_ROW || !IN_BOUNDS(row, outer))
            {
                fill_imagedeal_row((int16)row, -1, -1);
                continue;
            }
            width = track_width_for_row((int16)row);
            if (right_ring)
            {
                inner = (int16)(outer + width);
                ImageDeal[row].LeftBorder  = outer;
                ImageDeal[row].RightBorder = inner;
                ImageDeal[row].IsLeftFind  = (uint8)(outer_real ? 'T' : 'F');
                ImageDeal[row].IsRightFind = 'F';
            }
            else
            {
                inner = (int16)(outer - width);
                ImageDeal[row].LeftBorder  = inner;
                ImageDeal[row].RightBorder = outer;
                ImageDeal[row].IsLeftFind  = 'F';
                ImageDeal[row].IsRightFind = (uint8)(outer_real ? 'T' : 'F');
            }
            ImageDeal[row].Wide = width;
            mid = (int16)((outer + inner) / 2);
            ImageDeal[row].Center = (mid >= 0 && mid < IMAGE_W) ? mid : -1;
        }
    }
    else if (ring_dual && ring_repair_mask == 3u)
    {
        /* IN 丢角后的双边几何已经完整生成，直接发布。 */
        uint8 right_ring = (uint8)(track_state == TRACK_STATE_RIGHT_INSIDE);
        for (int row = 0; row < IMAGE_H; row++)
        {
            int16 l = left_col_by_row[row];
            int16 r = right_col_by_row[row];
            int16 outer = right_ring ? l : r;
            if (row > SEARCH_START_ROW || !IN_BOUNDS(row, outer))
            {
                fill_imagedeal_row((int16)row, -1, -1);
                continue;
            }
            ImageDeal[row].LeftBorder = l;
            ImageDeal[row].RightBorder = r;
            ImageDeal[row].Wide = (int16)(r - l);
            ImageDeal[row].Center = (int16)((l + r) / 2);
            ImageDeal[row].IsLeftFind = 'F';
            ImageDeal[row].IsRightFind = 'F';
            if (ImageDeal[row].Center < 0 || ImageDeal[row].Center >= IMAGE_W)
                ImageDeal[row].Center = -1;
        }
    }
    else
    {
        publish_imagedeal_edges(left_col_by_row, right_col_by_row);
        if (ring_dual && ring_repair_mask)
            for (int row = 0; row < IMAGE_H; row++)
            {
                if ((ring_repair_mask & 1u) && left_col_by_row[row] >= 0 &&
                    left_col_by_row[row] != ring_raw_left_by_row[row])
                    ImageDeal[row].IsLeftFind = 'F';
                if ((ring_repair_mask & 2u) && right_col_by_row[row] >= 0 &&
                    right_col_by_row[row] != ring_raw_right_by_row[row])
                    ImageDeal[row].IsRightFind = 'F';

                if (ring_repair_mask == 2u && left_col_by_row[row] >= 0 &&
                    right_col_by_row[row] >= 0 &&
                    left_col_by_row[row] >= right_col_by_row[row])
                {
                    /* 左环内侧钩线越过新外侧时，不发布交叉的内侧段。 */
                    ImageDeal[row].LeftBorder = -1;
                    ImageDeal[row].IsLeftFind = 'F';
                    ImageDeal[row].Wide = -1;
                    ImageDeal[row].Center = -1;
                }
                else if (ring_repair_mask == 1u && left_col_by_row[row] >= 0 &&
                         right_col_by_row[row] >= 0 &&
                         left_col_by_row[row] >= right_col_by_row[row])
                {
                    ImageDeal[row].RightBorder = -1;
                    ImageDeal[row].IsRightFind = 'F';
                    ImageDeal[row].Wide = -1;
                    ImageDeal[row].Center = -1;
                }
                else if (ImageDeal[row].Center < 0 || ImageDeal[row].Center >= IMAGE_W)
                {
                    ImageDeal[row].Wide = -1;
                    ImageDeal[row].Center = -1;
                }
            }
    }
    if (normal_state)
    {
        for (uint8 i = 0; i < left_count; i++)
            if (L_edge[i].flag == 1 && IN_BOUNDS(L_edge[i].row, L_edge[i].col) &&
                ImageDeal[L_edge[i].row].LeftBorder == L_edge[i].col)
                ImageDeal[L_edge[i].row].IsLeftFind = 'T';
        for (uint8 i = 0; i < right_count; i++)
            if (R_edge[i].flag == 1 && IN_BOUNDS(R_edge[i].row, R_edge[i].col) &&
                ImageDeal[R_edge[i].row].RightBorder == R_edge[i].col)
                ImageDeal[R_edge[i].row].IsRightFind = 'T';
        normal_repair_open_center();
    }
    /* 画线和转向偏差共用最终中线，避免两处各算一遍而结果不一致。 */
    for (int row = 0; row < IMAGE_H; row++)
        midline_by_row[row] = ImageDeal[row].Center;

    /* 偏差取段：所有状态（含 RISE / IN）统一取前瞻行上下各 DEV_AVG_ROW_SPAN 行 */
    float dev = dev_from_deal(0.0f);

    /* center_col 只用于显示/画线：偏差现在带一位小数，这里取最近的整数列。 */
    center_col = (int16)(midline + dev + (dev >= 0.0f ? 0.5f : -0.5f));
    return dev;
}

/* 进出十字都清除远角经历、位置历史、保底漏检计数和本次几何结果。 */
void cross_reset_flags(void)
{
    ring_probe_history_valid = 0;
    cross_flag = 0;
    cross_break_flag = 0;
    cross_far_missing_frames = 0;
    cross_clipped_side = CROSS_NO_CLIPPED_SIDE;
    cross_clipped_missing_frames = 0;
    cross_clipped_passage.row = -1;
    cross_white_col = cross_white_top = -1;
    cross_nearest_double_row = -1;
    for (int side = 0; side < 2; side++)
    {
        cross_near_corner[side].valid = 0;
        cross_far_corner[side].valid = 0;
        cross_far_previous[side].valid = 0;
        cross_far_high_row[side] = -1;
        cross_trace_count[side] = 0;
        memset(cross_trace_visited[side], 0, sizeof(cross_trace_visited[side]));
    }
    for (int row = 0; row < IMAGE_H; row++)
    {
        midline_by_row[row] = -1;
        cross_row_left[row] = cross_row_right[row] = -1;
        cross_left_real[row] = cross_right_real[row] = 0;
        cross_profile_left[row] = cross_profile_right[row] = -1;
        cross_profile_left_real[row] = cross_profile_right_real[row] = 0;
    }
}

/* 对齐上方黑块外沿，消除镜头更换后黑块与画面边缘之间的白缝。
 * CROSS 须让补黑内沿处于迷宫可爬范围。返回右侧镜像坐标。 */
static int16 cross_border_column(uint8 side_right)
{
    int16 first_col = (int16)(IMAGE_W - CROSS_BORDER_COLS);
    for (int col = first_col;
         col >= IMAGE_W - CROSS_BORDER_MAX_COLS; col--)
    {
        int support = 0;
        for (int row = CROSS_TRACE_END_ROW; row <= SEARCH_START_ROW / 2; row++)
        {
            int width;
            for (width = 0; width < CROSS_CORNER_STEP; width++)
                if (rise_pixel((int16)row, (int16)(col - width), side_right) != BLACK)
                    break;
            support = (width == CROSS_CORNER_STEP) ? support + 1 : 0;
            if (support >= CROSS_BORDER_SUPPORT_ROWS) return (int16)col;
        }
    }
    return first_col;
}

static void cross_pad_borders(int16 border[2])
{
    /* 两边宽度先从同一张原图计算，再一起修改，整列填满以接通白色缺口。 */
    border[0] = cross_border_column(0);
    border[1] = cross_border_column(1);
    cross_live_border[0] = border[0];
    cross_live_border[1] = border[1];
    for (int side = 0; side < 2; side++)
        for (int row = 0; row < IMAGE_H; row++)
            for (int offset = 0; offset < IMAGE_W - border[side]; offset++)
            {
                int col = side ? IMAGE_W - 1 - offset : offset;
                cross_saved_border[side][row][offset] = image_use[row][col];
                image_use[row][col] = BLACK;
            }
}

static void cross_restore_borders(const int16 border[2])
{
    for (int side = 0; side < 2; side++)
        for (int row = 0; row < IMAGE_H; row++)
            for (int offset = 0; offset < IMAGE_W - border[side]; offset++)
            {
                int col = side ? IMAGE_W - 1 - offset : offset;
                image_use[row][col] = cross_saved_border[side][row][offset];
            }
}

static void cross_mark_border_points(void)
{
    /* 平滑前分开人工点，避免边框与真实黑块交界被平均成假的实测边。
     * 2026-10-26：点数口径回到原始 L_edge_count/R_edge_count，这里只改 flag。 */
    for (uint16 i = 0; i < L_edge_count; i++)
        if (L_edge[i].col <= IMAGE_W - cross_live_border[0] && L_edge[i].flag == 1)
            L_edge[i].flag = 2;
    for (uint16 i = 0; i < R_edge_count; i++)
        if (R_edge[i].col >= cross_live_border[1] - 1 && R_edge[i].flag == 1)
            R_edge[i].flag = 2;
}

/* 迷宫白侧点直接使用；黑区候选仍只从当前连续黑区向车道内
 * 找第一个白点，只跨同一段黑区，不跨白缝寻找别的黑块。NORMAL保持原2像素口径。 */
static int16 cross_white_anchor(int16 row, int16 col, uint8 side)
{
    int inward = side ? -1 : 1;
    int limit = side ? IMAGE_W - cross_live_border[0] : cross_live_border[1] - 1;
    while (IN_BOUNDS(row, col) && (side ? col > limit : col < limit))
    {
        if (image_use[row][col] == WHITE) return col;
        col = (int16)(col + inward);
    }
    return -1;
}

static void cross_record_trace_point(uint8 side, int16 row, int16 col)
{
    uint16 count = cross_trace_count[side];
    if (count >= CROSS_TRACE_MAX_STEPS || !IN_BOUNDS(row, col)) return;
    if (count > 0 && cross_trace_points[side][count - 1].row == row &&
                     cross_trace_points[side][count - 1].col == col) return;
    cross_trace_points[side][count].row = (uint8)row;
    cross_trace_points[side][count].col = (uint8)col;
    cross_trace_count[side]++;
}

/* 在填黑图上按 NORMAL 起点迷宫追踪，沿人工边框越过白口继续找上方黑块。
 * 独立步数上限避免 180 点数组在近黑块和横边处耗尽，导致远处边线永远爬不到。
 * 人工边框只作为显示补边；实线保留到远角缺失的 NORMAL 回退中。 */
static void cross_trace_side(uint8 side, int16 border_col)
{
    int16 rows[2 * CROSS_CORNER_STEP + 1], cols[2 * CROSS_CORNER_STEP + 1];
    int16 *edge = side ? cross_row_right : cross_row_left;
    uint8 *real = side ? cross_right_real : cross_left_real;
    uint8 found = side ? right_findflag : left_findflag;
    int16 row = side ? R_start_y : L_start_y;
    int16 seed_col = side ? R_start_x : L_start_x;
    int16 col = side ? seed_col : IMAGE_W - 1 - seed_col;
    uint8 direction = 0;
    uint8 next = 0, count = 0, seen_real = 0, reached_border = 0;
    MazeTraceLoop loop = { 0 };
    int near_score = 0, near_col = IMAGE_W, near_first = -1, near_last = -1;
    int opposite_limit = IMAGE_W - cross_live_border[1 - side] + NORMAL_LANE_MIN_WIDTH - 1;

    cross_trace_count[side] = 0;
    memset(cross_trace_visited[side], 0, sizeof(cross_trace_visited[side]));
    for (int r = 0; r < IMAGE_H; r++)
    {
        edge[r] = r <= SEARCH_START_ROW ? (side ? IMAGE_W - 1 : 0) : -1;
        real[r] = 0;
    }
    if (!found) return;
    for (int steps = 0; steps < CROSS_TRACE_MAX_STEPS; steps++)
    {
        int16 image_col = side ? col : IMAGE_W - 1 - col;
        int16 previous_row = row;
        int16 anchor;
        /* 本侧轮廓允许越过中列，但不能绕到对侧人工外框。归属由起点和
         * 连续迷宫追踪确定，不能用固定半幅截掉偏置画面的真实远尖角。 */
        if (!IN_BOUNDS(row, image_col) || col <= opposite_limit) break;
        cross_record_trace_point(side, row, image_col);
        anchor = cross_white_anchor(row, image_col, side);
        if (anchor >= 0) cross_trace_visited[side][row] = 1;
        if (row <= SEARCH_START_ROW && anchor >= 0)
        {
            int normalized = side ? anchor : IMAGE_W - 1 - anchor;
            if (normalized > opposite_limit && normalized < border_col - 1 &&
                (!real[row] || (side ? anchor < edge[row] : anchor > edge[row])))
            {
                edge[row] = anchor;
                real[row] = 1;
            }
            if (!reached_border && normalized < border_col - CROSS_CORNER_INSET)
            {
                seen_real = 1;
                if (normalized < near_col)
                {
                    near_col = normalized;
                    near_first = near_last = row;
                }
                else if (normalized == near_col)
                {
                    if (row < near_first) near_first = row;
                    if (row > near_last) near_last = row;
                }
            }
        }
        if (seen_real && col >= border_col - 1) reached_border = 1;
        rows[next] = row;
        cols[next] = col;
        next = (uint8)((next + 1) % (2 * CROSS_CORNER_STEP + 1));
        if (count < 2 * CROSS_CORNER_STEP + 1) count++;
        if (!reached_border && count == 2 * CROSS_CORNER_STEP + 1)
        {
            int middle = (next + CROSS_CORNER_STEP) % (2 * CROSS_CORNER_STEP + 1);
            int end = (next + 2 * CROSS_CORNER_STEP) % (2 * CROSS_CORNER_STEP + 1);
            int near_in = cols[next] - cols[middle];
            int near_up = rows[next] - rows[middle];
            int far_in = cols[middle] - cols[end];
            int far_up = rows[middle] - rows[end];
            /* 近角必须独立于远角检测：从下方上行内收，随后沿横边向外退。
             * 距离阈值按压缩比例换算；3步采样不能再要求原图的4像素横移。
             * 即使本侧没有远角，另一侧仍可借这个近角侧的起点横移。 */
            if (near_up >= CROSS_CORNER_MIN_NEAR_UP && near_in >= -1 && near_up * 2 >= near_in &&
                -far_in >= CROSS_CORNER_MIN_FAR_IN && far_up >= -1 && far_up * 2 <= -far_in &&
                near_up - far_in > CROSS_CORNER_MIN_NEAR_UP + CROSS_CORNER_MIN_FAR_IN &&
                search_corner_has_turn(near_in, near_up, far_in, far_up))
                near_score = 1;
        }
        if (!maze_trace_step(&row, &col, &direction, side, CROSS_TRACE_END_ROW, 0)) break;
        /* 绕远黑块下沿后转向上沿时，保留被斜跳略过的同一黑块尖端。
         * 有序轨迹和逐行拐点因此都能到达真正的白侧极值。 */
        if (row < previous_row && anchor >= 0 && abs(anchor - image_col) > 1)
            cross_record_trace_point(side, previous_row, anchor);
        if (maze_trace_closed(&loop, row, col, direction)) break;
    }
    if (near_score && near_first >= 0)
    {
        cross_near_corner[side].row = (int16)((near_first + near_last) / 2);
        cross_near_corner[side].col = (int16)(side ? near_col : IMAGE_W - 1 - near_col);
        cross_near_corner[side].valid = 1;
    }
}


/* A remote corner ends in an outward, almost horizontal lip.  The remote
 * diagonal itself may start farther inward at the top of the image, so its
 * global inward extreme is not necessarily the corner.  Locate the strong
 * outward retreat, then move back to the beginning of that retreat. */
static uint8 cross_remote_tip(uint8 side, const int16 *edge, const uint8 *real,
                               int first, int last, CrossCorner *corner)
{
    int tail_first = last - 2 * CROSS_CORNER_STEP;
    int peak_row = -1;
    int peak_drop = 0;
    int row, tip, threshold, before, prior_drop, probe, retreat_end;

    /* A black/invalid row is not evidence of an open junction.  Require a
     * measured white opening that returns to the artificial outer border. */
    if (last + CROSS_CORNER_MIN_GAP > SEARCH_START_ROW) return 0;
    for (row = last + 1; row <= last + CROSS_CORNER_MIN_GAP; row++)
        if (edge[row] < 0 || real[row]) return 0;

    if (tail_first < first) tail_first = first;
    for (row = tail_first; row <= last; row++)
    {
        int drop = side ? edge[row + 1] - edge[row]
                        : edge[row] - edge[row + 1];
        if (drop > peak_drop)
        {
            peak_drop = drop;
            peak_row = row;
        }
    }
    if (peak_row < 0 || peak_drop < CROSS_CORNER_INSET) return 0;

    threshold = peak_drop / 8;
    if (threshold < 2) threshold = 2;
    probe = first + CROSS_CORNER_STEP;
    if (probe > peak_row) probe = peak_row;
    if (probe > first)
    {
        int diagonal_drop = side ? edge[probe] - edge[first]
                                 : edge[first] - edge[probe];
        int diagonal_step = diagonal_drop / (probe - first);
        if (threshold <= diagonal_step) threshold = diagonal_step + 1;
    }
    tip = peak_row;
    while (tip > tail_first)
    {
        int drop = side ? edge[tip] - edge[tip - 1]
                        : edge[tip - 1] - edge[tip];
        if (drop < threshold) break;
        tip--;
    }
    /* 横沿可分摊到相邻行，但一个孤立的两像素退台不够。 */
    retreat_end = peak_row + 1;
    while (retreat_end <= last && retreat_end - peak_row < CROSS_CORNER_STEP)
    {
        int drop = side ? edge[retreat_end + 1] - edge[retreat_end]
                        : edge[retreat_end] - edge[retreat_end + 1];
        if (drop < threshold) break;
        retreat_end++;
    }
    if (abs(edge[retreat_end] - edge[tip]) <= CROSS_CORNER_INSET) return 0;
    before = tip - CROSS_CORNER_STEP;
    if (before < first) before = first;
    if (tip - before < 2) return 0;
    prior_drop = side ? edge[tip] - edge[before]
                      : edge[before] - edge[tip];
    if (prior_drop < 0) prior_drop = 0;
    /* A constant-slope ordinary boundary has no such turn, even if it
     * eventually reaches the frame.  The retreat must be distinctly steeper
     * than the measured diagonal preceding it. */
    if (peak_drop * (tip - before) <
        2 * prior_drop + CROSS_CORNER_INSET * (tip - before)) return 0;
    if (!search_corner_has_turn(edge[tip] - edge[before], tip - before,
                               edge[retreat_end] - edge[tip], retreat_end - tip)) return 0;
    corner->row = (int16)tip;
    corner->col = edge[tip];
    corner->valid = 1;
    return 1;
}

/* 轮廓极值只有在局部两臂都离开尖端时才能作为拐点，段首/段尾或宽缓凸起不算。 */
static uint8 cross_profile_tip_has_turn(uint8 side, const int16 *edge,
                                       int first, int last, int row, int col)
{
    int before = row - CROSS_CORNER_STEP;
    int after = row + CROSS_CORNER_STEP;
    int inward = side ? -1 : 1;
    int near_in, far_in;

    if (before < first) before = first;
    if (after > last) after = last;
    if (before >= row || after <= row) return 0;
    near_in = (col - edge[before]) * inward;
    far_in = (edge[after] - col) * inward;
    return (uint8)(near_in >= CROSS_CORNER_INSET && -far_in >= CROSS_CORNER_INSET &&
                   search_corner_has_turn(near_in, row - before, far_in, after - row));
}

/* 从本侧连续爬线得到的逐行轮廓找两段真实黑块：
 *   上段向外急退前的转角 = 远拐点；下段的向内极值 = 近拐点。
 * 两段之间的白缝就是照片中需要连接的部分。该方法不把人工竖边的转角
 * 当成拐点，且左右两侧分别处理。 */
static uint8 cross_profile_side(uint8 side, int16 border_col)
{
    int16 *edge = side ? cross_profile_right : cross_profile_left;
    uint8 *real = side ? cross_profile_right_real : cross_profile_left_real;
    int base = side ? (int)border_col - 1 : (int)IMAGE_W - border_col;
    int run_start[8];
    int run_end[8];
    int run_count = 0;
    int active_start = -1;
    const int16 *traced = side ? cross_row_right : cross_row_left;
    const uint8 *traced_real = side ? cross_right_real : cross_left_real;

    for (int row = 0; row <= SEARCH_START_ROW; row++)
    {
        uint8 is_real = 0;
        if (cross_trace_visited[side][row])
        {
            edge[row] = traced_real[row] ? traced[row] : (int16)base;
            is_real = (uint8)(traced_real[row] &&
                (side ? edge[row] < base - CROSS_CORNER_INSET
                      : edge[row] > base + CROSS_CORNER_INSET));
        }
        else
            edge[row] = -1;
        real[row] = is_real;

        if (is_real)
        {
            if (active_start < 0) active_start = row;
        }
        else if (active_start >= 0)
        {
            if (row - active_start >= CROSS_BORDER_SUPPORT_ROWS && run_count < 8)
            {
                run_start[run_count] = active_start;
                run_end[run_count] = row - 1;
                run_count++;
            }
            active_start = -1;
        }
    }
    if (active_start >= 0 &&
        SEARCH_START_ROW + 1 - active_start >= CROSS_BORDER_SUPPORT_ROWS && run_count < 8)
    {
        run_start[run_count] = active_start;
        run_end[run_count] = SEARCH_START_ROW;
        run_count++;
    }

    /* 最上方和最下方的真实段分别对应远、近黑块；中间短段不抢端点。
     * 近处拐点离开画面后只剩上方远端黑块，此时仍必须保留远拐点，
     * 否则会把“近角消失”误当成“远角消失”，远角不再被跟踪，
     * 也就等不到它到达前瞻行下方的退出线。 */
    {
        int far_run = (run_count > 0) ? 0 : -1;
        int near_run = -1;

        if (far_run >= 0 && run_count == 1 &&
            run_end[far_run] > SEARCH_START_ROW - CROSS_CORNER_MIN_GAP)
        {
            /* 单段一直延续到起始行时，它更可能是近端黑块或普通边界；
             * 远拐点后方应至少留出一段回到人工外框的空白行。 */
            far_run = -1;
        }
        if (far_run >= 0 && run_count >= 2 &&
            run_start[run_count - 1] - run_end[far_run] >= CROSS_CORNER_MIN_GAP)
            near_run = run_count - 1;

        if (far_run >= 0)
        {
            CrossCorner candidate = { 0, 0, 0 };
            if (cross_remote_tip(side, edge, real, run_start[far_run],
                                  run_end[far_run], &candidate) &&
                cross_far_corner_supported(side, candidate) &&
                (cross_far_high_row[side] < 0 ||
                 candidate.row + CROSS_FAR_BACKTRACK_ALLOW >= cross_far_high_row[side]))
            {
                cross_far_corner[side] = candidate;
            }
        }
        if (near_run >= 0)
        {
            int near_row = run_start[near_run];
            int near_first = run_start[near_run];
            int near_last = run_end[near_run];
            int extreme_row_first = -1;
            int extreme_row_last = -1;
            int extreme_col = side ? IMAGE_W : -1;

            /* 近端黑块通常是三角形：run_start 只是它刚露出的上沿，
             * 真正的近拐点应取向车道中央凸出最深的边界。左侧 first
             * 越大越靠内，右侧 last 越小越靠内；极值平台取中间行，
             * 避免拐点固定落在平台的上端。 */
            for (int row = near_first; row <= near_last; row++)
            {
                int16 col = edge[row];
                if (col < 0) continue;
                if ((side == 0 && col > extreme_col) ||
                    (side != 0 && col < extreme_col))
                    extreme_col = col;
            }
            for (int row = near_first; row <= near_last; row++)
            {
                if (edge[row] == extreme_col)
                {
                    if (extreme_row_first < 0) extreme_row_first = row;
                    extreme_row_last = row;
                }
            }
            if (extreme_row_first >= 0)
            {
                near_row = (extreme_row_first + extreme_row_last) / 2;
                if (cross_profile_tip_has_turn(side, edge, near_first, near_last, near_row, extreme_col))
                {
                    cross_near_corner[side].row = (int16)near_row;
                    cross_near_corner[side].col = (int16)extreme_col;
                    cross_near_corner[side].valid = 1;
                }
            }
        }
    }
    return cross_far_corner[side].valid;
}

/* 拐点必须被本侧实际爬线到达；逐行扫描不能凭空跨过黑区接纳另一条道路。 */
static uint8 cross_corner_reached(uint8 side, CrossCorner corner)
{
    const int16 *edge = side ? cross_row_right : cross_row_left;
    const uint8 *real = side ? cross_right_real : cross_left_real;
    if (!corner.valid) return 0;
    for (int row = corner.row - 2; row <= corner.row + 2; row++)
        if (row >= 0 && row < IMAGE_H && real[row] &&
            abs(edge[row] - corner.col) <= 3) return 1;
    return 0;
}

/* 最长白列限于当前近端白区，平局取更靠屏幕中点的列；同一白列左右
 * 只取遇到的第一段黑边，不能越过黑块把两条道路拼成一对边界。 */
static void cross_scan_exit(void)
{
    int best_length = 0;
    int first = normal_seed_prepared ? normal_seed_first : 2;
    int last = normal_seed_prepared ? normal_seed_last : IMAGE_W - 3;
    int near_row = -1, far_row = -1, stable_count = 0;
    cross_white_col = cross_white_top = -1;
    memset(cross_exit_real, 0, sizeof(cross_exit_real));
    memset(cross_exit_pair, 0, sizeof(cross_exit_pair));
    for (int side = 0; side < 2; side++)
        for (int row = 0; row < IMAGE_H; row++) cross_exit_edge[side][row] = -1;
    if (first < 2) first = 2;
    if (last > IMAGE_W - 3) last = IMAGE_W - 3;
    for (int col = first; col <= last; col++)
    {
        int row = SEARCH_START_ROW;
        while (row >= CROSS_TRACE_END_ROW && image_use[row][col] == WHITE) row--;
        int length = SEARCH_START_ROW - row;
        if (length > best_length ||
            (length == best_length && length > 0 &&
             abs(col - IMAGE_W / 2) < abs(cross_white_col - IMAGE_W / 2)))
        {
            best_length = length;
            cross_white_col = (int16)col;
            cross_white_top = (int16)(row + 1);
        }
    }
    if (best_length < CROSS_EXIT_STABLE_ROWS)
    {
        cross_white_col = cross_white_top = -1;
        return;
    }
    for (int row = cross_white_top; row <= SEARCH_START_ROW; row++)
    {
        int left = cross_white_col, right = cross_white_col;
        while (left > 0 && image_use[row][left - 1] == WHITE) left--;
        while (right < IMAGE_W - 1 && image_use[row][right + 1] == WHITE) right++;
        cross_exit_edge[0][row] = (int16)left;
        cross_exit_edge[1][row] = (int16)right;
        cross_exit_real[0][row] = (uint8)(left > IMAGE_W - cross_live_border[0] + CROSS_CORNER_INSET &&
            left >= 2 && image_use[row][left - 2] == BLACK);
        cross_exit_real[1][row] = (uint8)(right < cross_live_border[1] - 1 - CROSS_CORNER_INSET &&
            right < IMAGE_W - 2 && image_use[row][right + 2] == BLACK);
        cross_exit_pair[row] = (uint8)(cross_exit_real[0][row] && cross_exit_real[1][row] &&
            right - left >= NORMAL_LANE_MIN_WIDTH - 1 && right - left <= CROSS_EXIT_MAX_WIDTH);
    }
    /* 沿用旧十字的稳定段和中间横臂位置保护，候选先过滤再参与远角选择。 */
    for (int row = SEARCH_START_ROW; row >= cross_white_top; )
    {
        int bottom, top;
        if (!cross_exit_pair[row]) { row--; continue; }
        bottom = row;
        while (row > cross_white_top && cross_exit_pair[row - 1] &&
            abs(cross_exit_edge[0][row] - cross_exit_edge[0][row - 1]) <= CROSS_EXIT_MAX_STEP &&
            abs(cross_exit_edge[1][row] - cross_exit_edge[1][row - 1]) <= CROSS_EXIT_MAX_STEP) row--;
        top = row;
        if (bottom - top + 1 >= CROSS_EXIT_STABLE_ROWS)
        {
            if (stable_count == 0) near_row = top;
            far_row = bottom;
            stable_count++;
        }
        else
            for (int sample = top; sample <= bottom; sample++) cross_exit_pair[sample] = 0;
        row = top - 1;
    }
    if (stable_count >= 3 && far_row < near_row)
    {
        int far_mid = (cross_exit_edge[0][far_row] + cross_exit_edge[1][far_row]) / 2;
        int near_mid = (cross_exit_edge[0][near_row] + cross_exit_edge[1][near_row]) / 2;
        for (int row = far_row + 1; row < near_row; row++)
        {
            int mid = (cross_exit_edge[0][row] + cross_exit_edge[1][row]) / 2;
            int expected = far_mid + (near_mid - far_mid) * (row - far_row) / (near_row - far_row);
            if (abs(mid - expected) > CROSS_EXIT_CENTER_TOL) cross_exit_pair[row] = 0;
        }
    }
}

/* 远端薄黑舌与外框可以有白缝。只接纳同白区双边稳定段支持、下方有
 * 十字白口的端点；从近向远选第一段，不让最顶端的另一条道路抢走远角。 */
static void cross_select_exit_corner(uint8 side)
{
    const int16 *edge = cross_exit_edge[side];
    const uint8 *real = cross_exit_real[side];
    int row = SEARCH_START_ROW;
    while (row >= cross_white_top && cross_white_top >= 0)
    {
        int first, last, support = 0;
        int extreme, extreme_first = -1, extreme_last = -1;
        CrossCorner candidate = { 0, 0, 0 };
        if (!real[row]) { row--; continue; }
        last = row;
        while (row > cross_white_top && real[row - 1]) row--;
        first = row;
        row--;
        if (last - first + 1 < CROSS_EXIT_STABLE_ROWS ||
            last + CROSS_CORNER_MIN_GAP > SEARCH_START_ROW) continue;
        /* 近块与远块必须分开；两角落在同一黑段时，先按白口几何判归属。 */
        if (cross_near_corner[side].valid &&
            cross_near_corner[side].row > last &&
            last >= cross_near_corner[side].row - CROSS_CORNER_MIN_GAP) continue;
        for (int sample = last + 1; sample <= last + CROSS_CORNER_MIN_GAP; sample++)
            if (edge[sample] < 0 || real[sample]) { support = -1; break; }
        if (support < 0) continue;
        for (int sample = first; sample <= last; sample++) support += cross_exit_pair[sample] != 0;
        if (support < CROSS_EXIT_STABLE_ROWS) continue;

        cross_remote_tip(side, edge, real, first, last, &candidate);
        extreme = edge[first];
        for (int sample = first; sample <= last; sample++)
            if (side ? edge[sample] < extreme : edge[sample] > extreme) extreme = edge[sample];
        for (int sample = first; sample <= last; sample++)
            if (abs(edge[sample] - extreme) <= 1)
            {
                if (extreme_first < 0) extreme_first = sample;
                extreme_last = sample;
            }
        /* 已找到的下沿转角不能被上沿/段首极值覆盖；仅在没有下沿候选且
         * 段内确实先内收再外退时回退到尖端，平台取中间行。 */
        if (!candidate.valid && extreme_first >= first + CROSS_CORNER_STEP &&
            extreme_last <= last - CROSS_CORNER_STEP &&
            abs(edge[first] - extreme) >= CROSS_CORNER_INSET &&
            abs(edge[last] - extreme) >= CROSS_CORNER_INSET &&
            cross_profile_tip_has_turn(side, edge, first, last,
                                       (extreme_first + extreme_last) / 2, extreme))
        {
            candidate.row = (int16)((extreme_first + extreme_last) / 2);
            candidate.col = (int16)extreme;
            candidate.valid = 1;
        }
        if (!candidate.valid || !cross_far_corner_supported(side, candidate) ||
            (cross_far_high_row[side] >= 0 &&
            candidate.row + CROSS_FAR_BACKTRACK_ALLOW < cross_far_high_row[side])) continue;
        support = 0;
        for (int sample = candidate.row - CROSS_CORNER_STEP;
             sample <= candidate.row + CROSS_CORNER_STEP; sample++)
            if (sample >= first && sample <= last && cross_exit_pair[sample]) support++;
        if (support < CROSS_EXIT_STABLE_ROWS) continue;
        if (cross_far_corner[side].valid && candidate.row < cross_far_corner[side].row - 2) continue;
        if (!cross_corner_reached(side, candidate))
        {
            /* 仅有两个稳定段时也不能让中岛与近处外边配成假出口。
             * 脱离本侧爬线的薄舌，必须落在对侧已确认远黑块的同一段内。 */
            CrossCorner opposite = cross_far_corner[1 - side];
            const uint8 *opposite_real = side ? cross_profile_left_real : cross_profile_right_real;
            int top = opposite.row, bottom = opposite.row;
            if (!opposite.valid || !opposite_real[opposite.row]) continue;
            while (top > 0 && opposite_real[top - 1]) top--;
            while (bottom < SEARCH_START_ROW && opposite_real[bottom + 1]) bottom++;
            if (candidate.row < top - CROSS_CORNER_STEP ||
                candidate.row > bottom + CROSS_CORNER_STEP) continue;
        }
        /* 候选两边来自同一白区，且不能占据对侧已确认的车道位置。 */
        if (cross_far_corner[1 - side].valid &&
            (side ? candidate.col - cross_far_corner[0].col
                  : cross_far_corner[1].col - candidate.col) < NORMAL_LANE_MIN_WIDTH - 1) continue;
        cross_far_corner[side] = candidate;
        if (cross_near_corner[side].valid && cross_near_corner[side].row >= first &&
            cross_near_corner[side].row <= last) cross_near_corner[side].valid = 0;
        return;
    }
}

/* 从同一白区向左右只取首条连续黑边，预检和 CROSS 正式扫线共用。
 * 只读原图，不写逐行表或控制结果；单个黑点沿用旧扫线的噪声口径。 */
static uint8 cross_measure_bounds(int16 row, int16 seed_col, int16 *left, int16 *right)
{
    int16 col;
    *left = *right = -1;
    if (!IN_BOUNDS(row, seed_col) || !CROSS_WHITE(row, seed_col)) return 0;
    for (col = seed_col; col > CROSS_X_MIN; col--)
    {
        if (!CROSS_WHITE(row, col) && !CROSS_WHITE(row, col - 1)) break;
        if (CROSS_WHITE(row, col) &&
            !CROSS_WHITE(row, col - 1) && !CROSS_WHITE(row, col - 2))
        { *left = col; break; }
    }
    for (col = seed_col; col < CROSS_X_MAX - 1; col++)
    {
        if (!CROSS_WHITE(row, col) && !CROSS_WHITE(row, col + 1)) break;
        if (CROSS_WHITE(row, col) &&
            !CROSS_WHITE(row, col + 1) && !CROSS_WHITE(row, col + 2))
        { *right = col; break; }
    }
    return (uint8)(*left >= 0 && *right > *left && *right - *left <= CROSS_MAX_WIDTH);
}

/* 新远角须是原图黑块下沿，且上方有同一出口的真实双边。
 * CROSS 内已确认的角允许对边短失，但自身下沿几何和帧间位置必须连续。
 * 人工外框、上沿极值、孤立黑舌不能建立新的远角历史。 */
static uint8 cross_far_corner_supported(uint8 side, CrossCorner corner)
{
    int inward = side ? -1 : 1;
    int16 previous_left = -1, previous_right = -1;
    int16 anchor_col = corner.col;
    uint8 stable = 0;
    int previous_opposite_step = 0;
    int top;
    if (!corner.valid || corner.row < CROSS_TRACE_END_ROW + 2 ||
        corner.row + CROSS_CORNER_MIN_GAP > SEARCH_START_ROW ||
        !IN_BOUNDS(corner.row, corner.col)) return 0;
    for (int row = corner.row - 2; row < corner.row; row++)
        for (int offset = 1; offset <= CROSS_CORNER_STEP; offset++)
        {
            int col = corner.col - inward * offset;
            if (!IN_BOUNDS(row, col) || image_use[row][col] != BLACK) return 0;
        }
    for (int row = corner.row + 1; row <= corner.row + CROSS_CORNER_MIN_GAP; row++)
        for (int offset = 0; offset < NORMAL_LANE_MIN_WIDTH; offset++)
        {
            int col = corner.col + inward * offset;
            if (!IN_BOUNDS(row, col) || image_use[row][col] != WHITE) return 0;
        }
    top = corner.row - 2 * CROSS_CORNER_STEP;
    if (top < CROSS_TRACE_END_ROW) top = CROSS_TRACE_END_ROW;
    for (int row = corner.row; row >= top; row--)
    {
        int16 left, right;
        int16 seed = normal_white_anchor((int16)row, anchor_col, (int16)inward);
        if (seed < 0 || !cross_measure_bounds((int16)row, seed, &left, &right) ||
            right - left < NORMAL_LANE_MIN_WIDTH - 1 ||
            left <= CROSS_BORDER_COLS || right >= IMAGE_W - CROSS_BORDER_COLS - 1)
        {
            stable = 0;
            previous_opposite_step = 0;
            anchor_col = corner.col;
            continue;
        }
        if (stable)
        {
            int own_move = side ? abs(right - previous_right) : abs(left - previous_left);
            int opposite_step = side ? left - previous_left : right - previous_right;
            int opposite_move = abs(opposite_step);
            /* 对侧斜边可比普通双边走得快，但须连续三行实测：本侧仍稳定，
             * 对侧两次移动同向且步长差不超过 1，单行突跳不计作斜边。 */
            if (own_move <= CROSS_EXIT_MAX_STEP && opposite_move <= 2 * CROSS_EXIT_MAX_STEP)
            {
                if (opposite_move > CROSS_EXIT_MAX_STEP &&
                    abs(opposite_step - previous_opposite_step) <= 1) return 1;
                previous_opposite_step = opposite_step;
            }
            else previous_opposite_step = 0;
            if (own_move > CROSS_EXIT_MAX_STEP || opposite_move > CROSS_EXIT_MAX_STEP)
                stable = 0;
        }
        previous_left = left;
        previous_right = right;
        /* 确认本行的真实双边后，下一行从这里找白点，避免固定角点列落进斜边。 */
        anchor_col = seed;
        if (++stable >= CROSS_EXIT_STABLE_ROWS) return 1;
    }
    return (uint8)((track_state == TRACK_STATE_CROSS) &&
                   cross_far_previous[side].valid &&
        corner.row + CROSS_FAR_BACKTRACK_ALLOW >= cross_far_previous[side].row &&
        abs(corner.row - cross_far_previous[side].row) <= CROSS_FAR_TRACK_MAX_STEP &&
        abs(corner.col - cross_far_previous[side].col) <= CROSS_FAR_TRACK_MAX_STEP);
}

/* 独立远黑块也可能构成出口边界：左远角取黑块右下沿，右侧镜像。
 * 候选必须有真实黑块支撑，下方白口须能直接连接本侧近角；进入 CROSS 后
 * 允许近角离开画面，改接当前近端白区，并沿已有远角行号继续跟踪。 */
static uint8 cross_detached_corner_supported(uint8 side, CrossCorner corner)
{
    CrossCorner near = cross_near_corner[side];
    int inward = side ? -1 : 1;
    int target_row, target_col;

    if (!cross_far_corner_supported(side, corner) ||
        (cross_far_high_row[side] >= 0 &&
         corner.row + CROSS_FAR_BACKTRACK_ALLOW < cross_far_high_row[side])) return 0;
    if (near.valid && corner.row + CROSS_CORNER_MIN_GAP <= near.row)
    {
        target_row = near.row;
        target_col = normal_white_anchor(near.row, near.col, (int16)inward);
    }
    else
    {
        if (track_state != TRACK_STATE_CROSS ||
            cross_far_high_row[side] < 0) return 0;
        target_row = SEARCH_START_ROW;
        target_col = normal_seed_col;
    }
    if (!IN_BOUNDS(target_row, target_col)) return 0;

    /* 检测点与近角/车头必须处于可直连的同一白区，不能穿过另一块黑线。 */
    for (int row = corner.row + 1; row <= target_row; row++)
    {
        int col = corner.col + (target_col - corner.col) *
                  (row - corner.row) / (target_row - corner.row);
        if (image_use[row][col] != WHITE) return 0;
    }
    return 1;
}

/* 每侧从近端白区的多列找第一块黑色，不跨过近处黑块。
 * 在同一幅原图、同一侧，行/列/朝向相同就有相同的后续爬线状态。 */
#define CROSS_DETACHED_WINDOW (2 * CROSS_CORNER_STEP + 1)
static CrossCorner cross_find_detached_corner(uint8 side, int first, int last)
{
    /* 每像素四位，分别对应四个朝向。两侧顺序使用，换侧或换帧时清空。 */
    static uint8 complete_tail[(IMAGE_H * IMAGE_W * 4 + 7) / 8];
    static uint16 prefix[CROSS_TRACE_MAX_STEPS];
    CrossCorner best = { 0, 0, 0 };

    memset(complete_tail, 0, sizeof(complete_tail));
    for (int seed = first; seed <= last; seed += 2)
    {
        int16 row = SEARCH_START_ROW;
        int16 col;
        int16 rows[CROSS_DETACHED_WINDOW], cols[CROSS_DETACHED_WINDOW];
        uint8 direction = 0;
        MazeTraceLoop loop = { 0 };
        int prefix_count = 0;
        int overlap_end = -1;
        uint8 complete = 0;

        while (row > CROSS_TRACE_END_ROW && image_use[row][seed] == WHITE) row--;
        if (row <= CROSS_TRACE_END_ROW || row + CROSS_CORNER_MIN_GAP > SEARCH_START_ROW)
            continue;
        row++;
        col = (int16)(side ? seed : IMAGE_W - 1 - seed);

        for (int step = 0; step < CROSS_TRACE_MAX_STEPS; step++)
        {
            int slot = step % CROSS_DETACHED_WINDOW;
            if (overlap_end < 0)
            {
                uint16 state = (uint16)(4 * (row * IMAGE_W + col) + direction);
                if (complete_tail[state >> 3] & (1U << (state & 7U)))
                {
                    /* 再读窗口长度减一的旧点，补齐跨过接合处的转角窗口。
                     * 整个窗口都在旧尾段时，候选已经计入本侧最优值。 */
                    if (step == 0) break;
                    overlap_end = step + CROSS_DETACHED_WINDOW - 2;
                }
                else prefix[prefix_count++] = state;
            }
            rows[slot] = row;
            cols[slot] = col;
            if (step >= CROSS_DETACHED_WINDOW - 1)
            {
                int a = (step - 2 * CROSS_CORNER_STEP) % CROSS_DETACHED_WINDOW;
                int b = (step - CROSS_CORNER_STEP) % CROSS_DETACHED_WINDOW;
                int near_in = cols[a] - cols[b], near_up = rows[a] - rows[b];
                int far_in = cols[b] - cols[slot], far_up = rows[b] - rows[slot];
                /* 下沿压缩后可有 1 像素向上台阶，仍须经过转折强度和原图支撑核验。 */
                if (near_in >= CROSS_CORNER_MIN_FAR_IN && near_up <= 1 &&
                    far_in >= CROSS_CORNER_MIN_FAR_IN && far_up >= CROSS_CORNER_MIN_NEAR_UP &&
                    near_in + far_up > CROSS_CORNER_MIN_FAR_IN + CROSS_CORNER_MIN_NEAR_UP &&
                    search_corner_has_turn(near_in, near_up, far_in, far_up))
                {
                    CrossCorner candidate;
                    candidate.row = rows[b];
                    candidate.col = normal_white_anchor(candidate.row,
                        (int16)(side ? cols[b] : IMAGE_W - 1 - cols[b]), side ? -1 : 1);
                    candidate.valid = (uint8)(candidate.col >= 0);
                    if (candidate.valid && cross_detached_corner_supported(side, candidate) &&
                        (!best.valid || candidate.row > best.row ||
                         (candidate.row == best.row &&
                          (side ? candidate.col < best.col : candidate.col > best.col))))
                        best = candidate;
                }
            }
            if (step == overlap_end ||
                !maze_trace_step(&row, &col, &direction, side, CROSS_TRACE_END_ROW, 0))
            {
                complete = 1;
                break;
            }
            if (maze_trace_closed(&loop, row, col, direction)) break;
        }

        /* 只有走到自然终点或补完接合处的窗口，才可复用这段路径。
         * 闭环和步数上限会截断窗口，不能据此跳过其他起点。 */
        if (complete)
            for (int i = 0; i < prefix_count; i++)
            {
                uint16 state = prefix[i];
                complete_tail[state >> 3] |= (uint8)(1U << (state & 7U));
            }
    }
    return best;
}

static void cross_detect_detached_corners(void)
{
    int first = normal_seed_prepared ? normal_seed_first : 2;
    int last = normal_seed_prepared ? normal_seed_last : IMAGE_W - 3;
    if (first < 2) first = 2;
    if (last > IMAGE_W - 3) last = IMAGE_W - 3;

    for (uint8 side = 0; side < 2; side++)
    {
        CrossCorner best;
        if (cross_far_corner[side].valid ||
            (!cross_near_corner[side].valid &&
             (track_state != TRACK_STATE_CROSS ||
              cross_far_high_row[side] < 0))) continue;

        best = cross_find_detached_corner(side, first, last);
        if (best.valid) cross_far_corner[side] = best;
    }
}

/* 两列近远两端都须属于同一道路，中间连续多行被黑隔断分开才算左右分流。
 * 左臂若在远端结束，没有隔断上方的共同白区，不能借此抢走右侧道路。 */
static uint8 cross_columns_split(int16 left, int16 right, int16 top)
{
    int16 row, col, black_run;
    uint8 separated_rows = 0;
    uint8 separated;
    uint8 far_connected = 0;

    black_run = 0;
    for (col = left; col <= right; col++)
    {
        black_run = CROSS_WHITE(CROSS_FIXED_START_ROW, col) ? 0 : black_run + 1;
        if (black_run >= 2) return 0;
    }
    for (row = top; row < CROSS_FIXED_START_ROW; row++)
    {
        black_run = 0;
        separated = 0;
        for (col = left + 1; col < right; col++)
        {
            black_run = CROSS_WHITE(row, col) ? 0 : black_run + 1;
            if (black_run >= 2) { separated = 1; break; }
        }
        if (!separated) far_connected = 1;
        separated_rows = (separated && far_connected) ? separated_rows + 1 : 0;
        if (separated_rows >= CROSS_PASSAGE_SUPPORT_ROWS) return 1;
    }
    return 0;
}

static int16 cross_longest_white_in_span(int16 first, int16 last, int16 center, int16 *length_out)
{
    int16 seed = -1;
    int16 longest = 0;
    for (int16 col = first; col <= last; col++)
    {
        int16 row = CROSS_FIXED_START_ROW;
        while (row >= CROSS_Y_TOP && CROSS_WHITE(row, col)) row--;
        int16 len = (int16)(CROSS_FIXED_START_ROW - row);
        if (len > longest || (len == longest && len > 0 &&
            abs(col - center) < abs(seed - center)))
        {
            longest = len;
            seed = col;
        }
    }
    *length_out = longest;
    return seed;
}

/* 有远角时，只在出口内侧逐列选最长白列：双角之间、左单角右侧、右单角左侧。
 * 无远角时沿用原分流规则；有角但区间为空或无白列时，不回退到区间外。 */
static int16 cross_select_white_column(int16 *length_out)
{
    int16 seed = CROSS_CENTER;
    int16 longest = 0;
    int16 side_best_col[2] = { -1, -1 };
    int16 side_best_len[2] = { 0, 0 };
    uint16 side_white_count[2] = { 0, 0 };

    if (cross_far_corner[0].valid || cross_far_corner[1].valid)
    {
        int16 first = CROSS_X_MIN;
        int16 last = CROSS_X_MAX;
        if (cross_far_corner[0].valid && cross_far_corner[0].col >= first)
            first = (int16)(cross_far_corner[0].col + 1);
        if (cross_far_corner[1].valid && cross_far_corner[1].col <= last)
            last = (int16)(cross_far_corner[1].col - 1);
        /* 窄出口也逐列搜索，避免原步长跳过唯一合法白列。 */
        return cross_longest_white_in_span(first, last, CROSS_CENTER, length_out);
    }

    for (int16 col = CROSS_X_MIN; col <= CROSS_X_MAX; col++)
    {
        int16 row = CROSS_FIXED_START_ROW;
        while (row >= CROSS_Y_TOP && CROSS_WHITE(row, col)) row--;
        int16 len = (int16)(CROSS_FIXED_START_ROW - row);
        if (len >= CROSS_BRANCH_MIN_LENGTH && col != CROSS_CENTER)
        {
            int side = (col < CROSS_CENTER) ? 0 : 1;
            side_white_count[side]++;
            if ((col - CROSS_X_MIN) % CROSS_WHITE_COL_STEP == 0 &&
                (len > side_best_len[side] ||
                 (len == side_best_len[side] &&
                  abs(col - CROSS_CENTER) < abs(side_best_col[side] - CROSS_CENTER))))
            {
                side_best_len[side] = len;
                side_best_col[side] = col;
            }
        }
        /* 非分流帧保持原搜索步长及并列规则。 */
        if ((col - CROSS_X_MIN) % CROSS_WHITE_COL_STEP == 0 &&
            (len > longest || (len == longest && len > 0 &&
             abs(col - CROSS_CENTER) < abs(seed - CROSS_CENTER))))
        {
            longest = len;
            seed = col;
        }
    }
    *length_out = longest;
    if (longest < CROSS_BRANCH_MIN_LENGTH) return seed;
    if (side_white_count[0] >= CROSS_BRANCH_MIN_WIDTH &&
        side_white_count[1] >= CROSS_BRANCH_MIN_WIDTH &&
        side_white_count[0] != side_white_count[1] &&
        side_best_col[0] >= 0 && side_best_col[1] >= 0)
    {
        int16 common_top = (int16)(IMAGE_H -
            (side_best_len[0] < side_best_len[1] ? side_best_len[0] : side_best_len[1]));
        if (cross_columns_split(side_best_col[0], side_best_col[1], common_top))
        {
            int side = (side_white_count[0] > side_white_count[1]) ? 0 : 1;
            *length_out = side_best_len[side];
            return side_best_col[side];
        }
    }
    return seed;
}

/* 单近角入场必须已有可用出口：检查正式 CROSS 将选中的原图最长白列，
 * 只认近角及已确认远角上方的连续三行实测双边，不把近端残边当远端出口。 */
static uint8 cross_entry_exit_ready(int16 near_row)
{
    int16 length = 0;
    int16 seed = cross_select_white_column(&length);
    int16 top = (int16)(IMAGE_H - length);
    int16 bottom = (int16)(near_row - CROSS_CORNER_MIN_GAP);
    int16 previous_left = -1, previous_right = -1;
    uint8 stable = 0;
    if (seed < 0 || length < CROSS_ENTRY_EXIT_ROWS) return 0;
    for (int side = 0; side < 2; side++)
        if (cross_far_corner[side].valid &&
            cross_far_corner[side].row < bottom)
            bottom = cross_far_corner[side].row;
    if (top < CROSS_TRACE_END_ROW) top = CROSS_TRACE_END_ROW;
    for (int16 row = bottom; row >= top; row--)
    {
        int16 left, right;
        if (!cross_measure_bounds(row, seed, &left, &right) ||
            right - left < NORMAL_LANE_MIN_WIDTH - 1 ||
            left <= CROSS_BORDER_COLS || right >= IMAGE_W - CROSS_BORDER_COLS - 1)
        { stable = 0; continue; }
        if (stable && (abs(left - previous_left) > CROSS_EXIT_MAX_STEP ||
                       abs(right - previous_right) > CROSS_EXIT_MAX_STEP)) stable = 0;
        previous_left = left;
        previous_right = right;
        if (++stable >= CROSS_ENTRY_EXIT_ROWS) return 1;
    }
    return 0;
}

/* 偏着进十字时远出口可贴到画面另一边，填黑会盖住裁边侧。只认原图上
 * 由真实黑边支撑、连接到底部白区，并在远端收窄、近端打开的通道。 */
#define CROSS_CLIPPED_EDGE_MARGIN   8
#define CROSS_CLIPPED_MIN_WIDTH     8
#define CROSS_CLIPPED_MAX_WIDTH     (IMAGE_W / 3)
#define CROSS_CLIPPED_STABLE_ROWS   4
#define CROSS_CLIPPED_MAX_STEP      3
#define CROSS_CLIPPED_MOUTH_ROWS    3
#define CROSS_CLIPPED_MOUTH_GAP     8
#define CROSS_CLIPPED_WIDEN         8
#define CROSS_CLIPPED_LOST_FRAMES   3

/* 镜像归一：近角侧为小列，出口裁边侧为大列。 */
static int cross_entry_col(uint8 side, int col)
{
    return side ? IMAGE_W - 1 - col : col;
}

static uint8 cross_clipped_white(uint8 side, int row, int col)
{
    return (uint8)CROSS_WHITE(row, cross_entry_col(side, col));
}

static uint8 cross_clipped_span(uint8 side, int row, int min_inner, int *inner, int *outer)
{
    int col = IMAGE_W - 1;
    while (col >= IMAGE_W - CROSS_CLIPPED_EDGE_MARGIN)
    {
        int right = col;
        if (!cross_clipped_white(side, row, col)) { col--; continue; }
        while (col > 0 && cross_clipped_white(side, row, col - 1)) col--;
        if (col < min_inner) return 0;
        if (right - col + 1 >= CROSS_CLIPPED_MIN_WIDTH &&
            right - col + 1 <= CROSS_CLIPPED_MAX_WIDTH &&
            !cross_clipped_white(side, row, col - 2) && !cross_clipped_white(side, row, col - 3))
        {
            *inner = col;
            *outer = right;
            return 1;
        }
        col--;
    }
    return 0;
}

static uint8 cross_clipped_mouth(uint8 side, int seed, int band_row, int band_inner, int last_row)
{
    int stable = 0;
    /* seed 已验证从支撑段到底部都是白点。检查侧向开口，而不是另一条孤立的白列。 */
    for (int row = band_row + 1; row <= last_row && row <= band_row + CROSS_CLIPPED_MOUTH_GAP; row++)
    {
        int inner = seed, outer = seed;
        while (inner > 0 && cross_clipped_white(side, row, inner - 1)) inner--;
        while (outer < IMAGE_W - 1 && cross_clipped_white(side, row, outer + 1)) outer++;
        if (band_inner - inner >= CROSS_CLIPPED_WIDEN && outer - inner + 1 >= IMAGE_W / 2)
        {
            if (++stable >= CROSS_CLIPPED_MOUTH_ROWS) return 1;
        }
        else stable = 0;
    }
    return 0;
}

static uint8 cross_find_clipped_exit(uint8 side, int min_inner, int last_row, CrossClippedExit *exit)
{
    int stable = 0, band_row = 0, band_inner = 0;
    int prev_inner = 0, prev_outer = 0, common_inner = 0, common_outer = 0;

    for (int row = last_row - CROSS_CLIPPED_MOUTH_ROWS; row >= 0; row--)
    {
        int inner, outer;
        if (!cross_clipped_span(side, row, min_inner, &inner, &outer))
        { stable = 0; continue; }
        if (abs(inner - prev_inner) > CROSS_CLIPPED_MAX_STEP ||
            abs(outer - prev_outer) > CROSS_CLIPPED_MAX_STEP ||
            outer < common_inner + 2 || inner > common_outer - 2)
            stable = 0;
        prev_inner = inner;
        prev_outer = outer;
        if (!stable)
        {
            band_row = row;
            band_inner = common_inner = inner;
            common_outer = outer;
        }
        else
        {
            if (inner > common_inner) common_inner = inner;
            if (outer < common_outer) common_outer = outer;
        }
        if (++stable == CROSS_CLIPPED_STABLE_ROWS)
        {
            /* 从公共白区中间向两边试，确保选中的列能实际循到图像底部。 */
            int center = (common_inner + common_outer) / 2;
            for (int step = 0; step < common_outer - common_inner - 1; step++)
            {
                int col = center + ((step & 1) ? (step + 1) / 2 : -step / 2);
                int sample = band_row + 1;
                int top = row;
                while (sample <= CROSS_FIXED_START_ROW && cross_clipped_white(side, sample, col)) sample++;
                if (sample <= CROSS_FIXED_START_ROW ||
                    !cross_clipped_mouth(side, col, band_row, band_inner, last_row)) continue;
                while (top > 0 && cross_clipped_white(side, top - 1, col)) top--;
                exit->col = (int16)cross_entry_col(side, col);
                exit->top = (int16)top;
                exit->row = (int16)band_row;
                exit->side = side;
                return 1;
            }
        }
    }
    return 0;
}

static void cross_white_span(int16 row, int16 col, int16 *first, int16 *last)
{
    *first = *last = col;
    while (*first > 0 && CROSS_WHITE(row, *first - 1)) (*first)--;
    while (*last < IMAGE_W - 1 && CROSS_WHITE(row, *last + 1)) (*last)++;
}

static void cross_remember_clipped_passage(const CrossClippedExit *exit)
{
    /* 取稳定支撑段最远的一行，避免在近端两路已合成的白区里匹配。 */
    int16 row = (int16)(exit->row - CROSS_CLIPPED_STABLE_ROWS + 1);
    cross_clipped_passage.row = row;
    cross_white_span(row, exit->col, &cross_clipped_passage.first, &cross_clipped_passage.last);
}

/* 只在裁边暂失且无真远角时使用：远端白区须与上次实测有足够重叠，且
 * 本帧有从底部贯通到支撑行的白列。匹配不算重新检出裁边，不改变退出计数。 */
static int16 cross_continue_clipped_passage(int16 *length_out)
{
    const CrossClippedPassage previous = cross_clipped_passage;
    CrossClippedPassage matched = { previous.row, -1, -1 };
    int16 seed = -1, length = 0;
    *length_out = 0;
    if (previous.row < 0) return -1;

    for (int16 col = previous.first; col <= previous.last; )
    {
        int16 first, last, overlap_first, overlap_last, candidate_len, candidate;
        if (!CROSS_WHITE(previous.row, col)) { col++; continue; }
        cross_white_span(previous.row, col, &first, &last);
        col = (int16)(last + 1);
        overlap_first = first > previous.first ? first : previous.first;
        overlap_last = last < previous.last ? last : previous.last;
        if (overlap_last - overlap_first + 1 < NORMAL_LANE_MIN_WIDTH ||
            last - first + 1 < CROSS_CLIPPED_MIN_WIDTH ||
            last - first + 1 > CROSS_CLIPPED_MAX_WIDTH) continue;

        /* 同一通道内重新选最长列，不复用旧列；并列时取靠近本帧白区中点的列。 */
        candidate = cross_longest_white_in_span(first < CROSS_X_MIN ? CROSS_X_MIN : first,
            last > CROSS_X_MAX ? CROSS_X_MAX : last, (int16)((first + last) / 2), &candidate_len);
        if (candidate_len < IMAGE_H - previous.row) continue;
        if (seed >= 0) return -1;  /* 同时匹配两条通道，不能仅凭历史判定。 */
        seed = candidate;
        length = candidate_len;
        matched.first = first;
        matched.last = last;
    }
    if (seed >= 0) cross_clipped_passage = matched;
    *length_out = length;
    return seed;
}

/* 窄通道外的黑段后仍有连续白区，说明是两条通道间的隔断，不能跨过去取中点。 */
static uint8 cross_parallel_white(int16 row, int16 border, int16 limit, int16 direction)
{
    int16 col = (int16)(border + direction);
    int16 black_count = 0;
    int16 white_count = 0;

    while (col >= 0 && col < IMAGE_W && (limit - col) * direction >= 0 &&
           !CROSS_WHITE(row, col))
    {
        black_count++;
        col += direction;
    }
    if (black_count < 2) return 0;
    while (col >= 0 && col < IMAGE_W && (limit - col) * direction >= 0 &&
           CROSS_WHITE(row, col))
    {
        white_count++;
        if (white_count >= CROSS_PASSAGE_SUPPORT_ROWS) return 1;
        col += direction;
    }
    return 0;
}

/* 从远到近遇到隔断末端，两通道突然合成宽区。该开口段不能成为绕黑块的
 * 连接点；保留原窄通道，近端再接到最长白列。后续独立近路及退出行不裁掉。 */
static uint8 cross_prune_merge(int16 stop_row)
{
    int16 row, sample, bottom, direction;
    int16 left_open, right_open;
    uint8 supported;
    uint8 passage = 0;

    for (row = (int16)(stop_row + CROSS_PASSAGE_SUPPORT_ROWS); row < IMAGE_H; row++)
    {
        if (cross_row_left[row] < 0 || cross_row_right[row] < 0 ||
            cross_row_left[row - 1] < 0 || cross_row_right[row - 1] < 0)
            continue;
        left_open = (int16)(cross_row_left[row - 1] - cross_row_left[row]);
        right_open = (int16)(cross_row_right[row] - cross_row_right[row - 1]);
        if (right_open > CROSS_PASSAGE_WIDEN_STEP && abs(left_open) <= CROSS_PASSAGE_EDGE_STEP)
            direction = 1;
        else if (left_open > CROSS_PASSAGE_WIDEN_STEP && abs(right_open) <= CROSS_PASSAGE_EDGE_STEP)
            direction = -1;
        else
            continue;

        supported = 1;
        for (sample = row - CROSS_PASSAGE_SUPPORT_ROWS; sample < row; sample++)
        {
            if (cross_row_left[sample] < 0 || cross_row_right[sample] < 0 ||
                (sample + 1 < row &&
                 (abs(cross_row_left[sample] - cross_row_left[sample + 1]) > CROSS_PASSAGE_EDGE_STEP ||
                  abs(cross_row_right[sample] - cross_row_right[sample + 1]) > CROSS_PASSAGE_EDGE_STEP)) ||
                !cross_parallel_white(sample,
                    direction > 0 ? cross_row_right[sample] : cross_row_left[sample],
                    direction > 0 ? cross_row_right[row] : cross_row_left[row], direction))
            {
                supported = 0;
                break;
            }
        }
        if (!supported) continue;

        bottom = row;
        while (bottom + 1 < IMAGE_H && cross_row_left[bottom + 1] >= 0 &&
               cross_row_right[bottom + 1] >= 0 &&
               abs(cross_row_left[bottom] - cross_row_left[bottom + 1]) <= CROSS_PASSAGE_EDGE_STEP &&
               abs(cross_row_right[bottom] - cross_row_right[bottom + 1]) <= CROSS_PASSAGE_EDGE_STEP)
            bottom++;
        /* 抵近的真实双边仍用于退出；不能将它当作远处的合流开口删掉。 */
        if (bottom >= CROSS_EXIT_ROW || bottom - row + 1 < CROSS_PASSAGE_SUPPORT_ROWS)
            continue;
        for (sample = row; sample <= bottom; sample++)
            cross_row_left[sample] = cross_row_right[sample] = -1;
        passage = 1;
        row = bottom;
    }
    return passage;
}

/* 十字横向白臂可能形成宽度合格、方向却错误的双边段。 */
static void cross_filter_segments(uint8 passage)
{
    int16 row;
    int16 bottom;
    int16 top;
    int16 sample;
    int16 near_row = -1;
    int16 far_row = -1;
    int16 near_mid;
    int16 far_mid;
    uint8 stable_count = 0;
    uint8 keep_segment;

    for (row = IMAGE_H - 1; row >= 0; )
    {
        if (cross_row_left[row] < 0 || cross_row_right[row] < 0)
        {
            row--;
            continue;
        }

        bottom = row;
        while (row > 0 &&
               cross_row_left[row - 1] >= 0 && cross_row_right[row - 1] >= 0 &&
               abs(cross_row_left[row] - cross_row_left[row - 1]) <= 4 &&
               abs(cross_row_right[row] - cross_row_right[row - 1]) <= 4)
        {
            row--;
        }
        top = row;

        if (bottom - top + 1 >= 3)
        {
            if (stable_count == 0)
                near_row = top;
            far_row = bottom;
            stable_count++;
        }
        else
        {
            for (sample = top; sample <= bottom; sample++)
            {
                cross_row_left[sample] = -1;
                cross_row_right[sample] = -1;
            }
        }
        row = top - 1;
    }

    /* 分流时保留绕黑块的弯部，不用近远直线将其剔除；单段/双段也保留实边。 */
    if (passage || stable_count < 3 || far_row >= near_row)
        return;

    near_mid = (int16)((cross_row_left[near_row] + cross_row_right[near_row]) / 2);
    far_mid = (int16)((cross_row_left[far_row] + cross_row_right[far_row]) / 2);

    for (row = near_row - 1; row > far_row; )
    {
        if (cross_row_left[row] < 0 || cross_row_right[row] < 0)
        {
            row--;
            continue;
        }

        bottom = row;
        while (row - 1 > far_row &&
               cross_row_left[row - 1] >= 0 && cross_row_right[row - 1] >= 0 &&
               abs(cross_row_left[row] - cross_row_left[row - 1]) <= 4 &&
               abs(cross_row_right[row] - cross_row_right[row - 1]) <= 4)
        {
            row--;
        }
        top = row;
        keep_segment = 1;
        for (sample = top; sample <= bottom; sample++)
        {
            int16 mid = (int16)((cross_row_left[sample] + cross_row_right[sample]) / 2);
            int16 expected = (int16)(far_mid +
                (int32)(near_mid - far_mid) * (sample - far_row) / (near_row - far_row));
            if (abs(mid - expected) > 6)
            {
                keep_segment = 0;
                break;
            }
        }

        if (!keep_segment)
        {
            for (sample = top; sample <= bottom; sample++)
            {
                cross_row_left[sample] = -1;
                cross_row_right[sample] = -1;
            }
        }
        row = top - 1;
    }
}

/* 分流帧的远端接白列顶点；逐行限制在 seed 所在的同一白区，补线不能穿黑块。 */
static void cross_complete_passage(int16 stop_row, int16 seed_col)
{
    int16 row, first_row, first_mid, left, right;
    for (first_row = stop_row; first_row < IMAGE_H; first_row++)
        if (midline_by_row[first_row] >= 0) break;
    if (first_row >= IMAGE_H) return;
    first_mid = midline_by_row[first_row];
    for (row = stop_row; row < first_row; row++)
        midline_by_row[row] = (int16)(seed_col +
            (int32)(first_mid - seed_col) * (row - stop_row) / (first_row - stop_row));

    for (row = stop_row; row < IMAGE_H; row++)
    {
        if (midline_by_row[row] < 0) continue;
        left = right = seed_col;
        while (left > 0 && CROSS_WHITE(row, left - 1)) left--;
        while (right + 1 < IMAGE_W && CROSS_WHITE(row, right + 1)) right++;
        if (midline_by_row[row] < left) midline_by_row[row] = left;
        if (midline_by_row[row] > right) midline_by_row[row] = right;
    }
}

/* CROSS 循线：最长白列 -> 同通道双边 -> A/B 补中线。 */
static float cross_follow_original(const CrossClippedExit *clipped)
{
    int16 row;
    int16 seed_col = CROSS_CENTER;      /* 最长白列的列号 —— 左右边界都从它出发往两边扫 */
    int16 seed_len = 0;                 /* 最长白列的连续白点数 */
    int16 stop_row;                     /* 搜索截止行（含） */
    int16 left;                         /* 本行左边界（-1 = 丢线） */
    int16 right;                        /* 本行右边界（-1 = 丢线） */
    int16 mid;                          /* 本行中线 */
    /* 补中线用（见第 4 步） */
    int16 prev_row;                     /* 从下往上遇到的上一有效行（规则 A） */
    int16 prev_mid;
    int16 near_row;                     /* 离固定起始行最近的那条有效中线（规则 B） */
    int16 near_mid;
    int16 gap;                          /* 要补的那一行 */
    float dev;                          /* 第 5 步的偏差（188 口径，正 = 中线偏右） */
    uint8 passage;                      /* 本帧确认从黑隔断一侧通过 */

    /* 真实连接行仅供本帧A/B补线；退出标志由外层按远角-前瞻行阈值更新。 */
    cross_nearest_double_row = -1;

    /* ---- 1. 真远角约束照旧；裁边暂失时先在原通道选最长白列。 ---- */
    if (clipped != NULL)
    {
        seed_col = clipped->col;
        seed_len = (int16)(IMAGE_H - clipped->top);
        cross_remember_clipped_passage(clipped);
    }
    else
    {
        if (cross_clipped_side != CROSS_NO_CLIPPED_SIDE)
            seed_col = cross_continue_clipped_passage(&seed_len);
        if (seed_len == 0) seed_col = cross_select_white_column(&seed_len);
    }

    /* 白列不足三行时没有稳定依据，与双边段的最小支持长度一致。 */
    if (seed_len < 3)
        seed_len = 0;

    /* ---- 2. 截止行取最后一个白点，不把其上方第一黑行当成中线锚点。 ---- */
    stop_row = (int16)(IMAGE_H - seed_len);
    if (stop_row < CROSS_Y_TOP)
        stop_row = CROSS_Y_TOP;
    cross_white_col = (seed_len > 0) ? seed_col : -1;
    cross_white_top = (seed_len > 0) ? stop_row : -1;

    for (row = 0; row < IMAGE_H; row++)
    {
        midline_by_row[row] = -1;
        cross_row_left[row] = -1;
        cross_row_right[row] = -1;
    }

    /* ---- 3. 逐行扫线 ---- */
    for (row = IMAGE_H - 1; row >= stop_row; row--)
    {
        left  = -1;
        right = -1;
        /* 扫线从真实白点出发，黑块保留为通道边界。 */
        if (!CROSS_WHITE(row, seed_col))
            continue;

        /* 先存真实候选边界；稳定段筛选通过后才允许成为中线锚点。 */
        if (cross_measure_bounds(row, seed_col, &left, &right))
        {
            cross_row_left[row] = left;
            cross_row_right[row] = right;
        }
    }

    passage = cross_prune_merge(stop_row);
    cross_filter_segments(passage);
    for (row = IMAGE_H - 1; row >= stop_row; row--)
    {
        if (cross_row_left[row] < 0 || cross_row_right[row] < 0)
            continue;
        if (cross_nearest_double_row < 0)
            cross_nearest_double_row = row;
        mid = (int16)((cross_row_left[row] + cross_row_right[row]) / 2);
        midline_by_row[row] = mid;
    }

    /* 裁边侧没有双边行时，用已确认的真实白通道作中线锚点，不发布假边线。 */
    if (clipped != NULL)
        for (row = stop_row; row <= clipped->row; row++)
            if (midline_by_row[row] < 0) midline_by_row[row] = seed_col;

    /* ---- 4. 补中线：断掉的地方直接连线补进 midline_by_row[] ---- */
    {
        /* ---- 规则 A：内部断口首尾直线相连 ---- */
        prev_row = -1;
        prev_mid = 0;

        for (row = IMAGE_H - 1; row >= 0; row--)
        {
            if (midline_by_row[row] < 0)
                continue;                       /* 空行先跳过，等下一个有效行来配对 */

            if (prev_row >= 0 && (prev_row - row) > 1)
            {
                /* 上一有效行 prev_row 和本行 row 之间断了：逐行插值填满
                 *   mid = m0 + (m1 - m0) × (gap - row) / (prev_row - row) */
                for (gap = row + 1; gap < prev_row; gap++)
                {
                    midline_by_row[gap] = (int16)(midline_by_row[row]
                        + (int32)(prev_mid - midline_by_row[row]) * (gap - row)
                          / (prev_row - row));
                }
            }

            prev_row = row;
            prev_mid = midline_by_row[row];
        }
    }

    /* ---- 规则 B：分流帧接最长白列的近端点，其余帧仍接屏幕中点 ---- */
    if (midline_by_row[CROSS_FIXED_START_ROW] < 0)
    {
        /* 直接使用本帧真实双边行；与退出判据共用，不能把插值行当成连接目标。 */
        near_row = cross_nearest_double_row;
        if (clipped != NULL && near_row < clipped->row) near_row = clipped->row;

        if (near_row >= 0)
        {
            near_mid = midline_by_row[near_row];

            for (row = near_row + 1; row <= CROSS_FIXED_START_ROW; row++)
            {
                midline_by_row[row] = (int16)(near_mid
                    + (int32)((passage ? seed_col : CROSS_CENTER) - near_mid) * (row - near_row)
                      / (CROSS_FIXED_START_ROW - near_row));
            }
        }
    }
    if (passage) cross_complete_passage(stop_row, seed_col);
    if (clipped != NULL)
        for (row = stop_row; row <= CROSS_FIXED_START_ROW; row++)
        {
            mid = midline_by_row[row];
            if (mid < 0 || mid >= IMAGE_W || !CROSS_WHITE(row, mid))
                midline_by_row[row] = seed_col;
        }

    /* ---- 5. 发布实测边界与A/B中线；补中线行的边界仍保持缺失。 ---- */
    publish_imagedeal_cross();

    /* ---- 6. 偏差：前瞻行（菜单 devrow 现算）上下各 DEV_AVG_ROW_SPAN 行 ---- */
    dev = dev_from_deal(0.0f);

    center_col = (int16)(IMAGE_W / 2 + dev + (dev >= 0.0f ? 0.5f : -0.5f));
    return dev;
}

/* 单拐点入场只认与十字近角同侧的远下角。 */
static uint8 cross_far_entry_ready(int16 near_row, uint8 side)
{
    return (uint8)(cross_far_corner[side].valid &&
        cross_far_corner[side].row <= near_row - CROSS_CORNER_MIN_GAP &&
        cross_entry_exit_ready(near_row));
}

/* 入十字确认和十字内跟踪共用真实远角检测，人工边框仅用于接通轮廓。
 * near_row < 0 时正在十字内跟踪。探测结束后恢复普通循线的起点和白区历史。 */
static uint8 cross_detect_far_corners(int16 near_row, int16 near_col, uint8 near_side)
{
    int16 border[2];
    uint8 entry_ready = 0;
    int16 saved_start[4] = { L_start_x, L_start_y, R_start_x, R_start_y };
    uint8 saved_find[2] = { left_findflag, right_findflag };
    uint8 saved_history_valid = normal_seed_history_valid;
    uint8 saved_prepared = normal_seed_prepared;
    int16 saved_first = normal_seed_first;
    int16 saved_last = normal_seed_last;
    int16 saved_col = normal_seed_col;
    SearchMode_t saved_mode = search_mode;

    for (int side = 0; side < 2; side++)
    {
        cross_near_corner[side].valid = 0;
        cross_far_corner[side].valid = 0;
        cross_trace_count[side] = 0;
        memset(cross_trace_visited[side], 0, sizeof(cross_trace_visited[side]));
    }
    for (int row = 0; row < IMAGE_H; row++)
    {
        cross_profile_left[row] = cross_profile_right[row] = -1;
        cross_profile_left_real[row] = cross_profile_right_real[row] = 0;
        cross_row_left[row] = cross_row_right[row] = -1;
        cross_left_real[row] = cross_right_real[row] = 0;
    }

    if (image_use != NULL)
    {
        search_mode = SEARCH_MODE_MIDDLE;
        find_start_point_impl(image_use, 0);
        cross_pad_borders(border);
        /* 选择同一条近端白区，再沿填黑后的边框爬过白口；不读写 NORMAL 起点历史。 */
        find_start_point_impl(image_use, 0);
        for (int side = 0; side < 2; side++)
        {
            cross_trace_side((uint8)side, border[side]);
            cross_profile_side((uint8)side, border[side]);
            cross_near_corner[side].valid = cross_corner_reached((uint8)side, cross_near_corner[side]);
            cross_far_corner[side].valid = cross_corner_reached((uint8)side, cross_far_corner[side]);
        }
        /* 薄舌远角同样要求真实轮廓或对侧已确认远黑块支持。 */
        cross_scan_exit();
        for (int side = 0; side < 2; side++) cross_select_exit_corner((uint8)side);

        /* 旧循线策略在原图上运行，人工黑框不能成为中线锚点。 */
        cross_restore_borders(border);
        /* 所有来源的候选都在恢复后的原图上核验，人工黑边不能冒充出口。 */
        for (uint8 side = 0; side < 2; side++)
            if (cross_far_corner[side].valid &&
                !cross_far_corner_supported(side, cross_far_corner[side]))
                cross_far_corner[side].valid = 0;
        if (near_row >= 0)
        {
            entry_ready = cross_far_entry_ready(near_row, near_side);
            /* 单近角入场优先采用常规远角或已证实的裁边通道。 */
            if (!entry_ready && IN_BOUNDS(near_row, near_col))
            {
                int min_inner = cross_entry_col(near_side, near_col) + CROSS_CLIPPED_WIDEN;
                if (min_inner < IMAGE_W / 2) min_inner = IMAGE_W / 2;
                entry_ready = cross_find_clipped_exit(near_side, min_inner,
                    near_row - CROSS_CORNER_MIN_GAP, &cross_clipped_precheck);
            }
        }
        if (!entry_ready)
        {
            /* 在原图上补找与外框脱开的真实远角。 */
            cross_detect_detached_corners();
            if (near_row >= 0) entry_ready = cross_far_entry_ready(near_row, near_side);
        }
    }

    L_start_x = saved_start[0]; L_start_y = saved_start[1];
    R_start_x = saved_start[2]; R_start_y = saved_start[3];
    left_findflag = saved_find[0]; right_findflag = saved_find[1];
    normal_seed_history_valid = saved_history_valid;
    normal_seed_prepared = saved_prepared;
    normal_seed_first = saved_first;
    normal_seed_last = saved_last;
    normal_seed_col = saved_col;
    search_mode = saved_mode;
    return entry_ready;
}

static uint8 cross_precheck_entry(int16 near_row, int16 near_col, uint8 side)
{
    uint8 entry_ready;
    cross_far_prechecked = 0;
    cross_clipped_precheck.col = -1;
    if (image_use == NULL || side > 1 || near_row < CROSS_CORNER_MIN_GAP ||
        near_row > SEARCH_START_ROW) return 0;
    /* 预确认只看本帧，上一处十字的远角行号不能限制新候选。 */
    cross_far_high_row[0] = cross_far_high_row[1] = -1;
    entry_ready = cross_detect_far_corners(near_row, near_col, side);
    /* 暂存本帧远角：若据此进入 CROSS，cross_follow() 直接复用这组结果，
     * 不再在同一帧重扫一遍。 */
    cross_far_precheck[0] = cross_far_corner[0];
    cross_far_precheck[1] = cross_far_corner[1];
    cross_far_prechecked = 1;
    return entry_ready;
}

uint8 search_cross_far_corner(int16 near_row, uint8 side)
{
    return cross_precheck_entry(near_row, -1, side);
}

uint8 search_cross_single_entry(int16 near_row, int16 near_col, uint8 side)
{
    return cross_precheck_entry(near_row, near_col, side);
}

/* 最长白列受当前远角限制，A/B中线策略保持原口径；进入前已确认近、远拐点。
 * 进入后继续独立跟踪远角，近角离开画面不会导致提前退出。
 * 退出（2026-11-01 改）：
 *   主判据：任一侧远角到达前瞻行下方 CROSS_EXIT_BELOW_LOOKAHEAD 行；
 *   保底  ：本次已确认过远角后，两侧连续 CROSS_FAR_LOST_FRAMES 帧都检不到
 *           远角（原退出逻辑保留）。
 *   任一成立都当帧返回 NORMAL。 */
float cross_follow(void)
{
    CrossClippedExit clipped = { -1, -1, -1, CROSS_NO_CLIPPED_SIDE };
    cross_break_flag = 0;
    /* CROSS 不走 NORMAL 边界，补线点数按 0 发布，避免沿用上一帧 NORMAL 的旧值。 */
    update_normal_fill_stats(0);
    for (int row = 0; row < IMAGE_H; row++) midline_by_row[row] = -1;
    if (cross_far_prechecked)
    {
        /* 单侧近十字入场帧：入场确认刚在本帧原图上找过远角，直接复用，
         * 不再重扫。cross_reset_flags() 不清这组缓存，其余历史照常已复位。 */
        cross_far_corner[0] = cross_far_precheck[0];
        cross_far_corner[1] = cross_far_precheck[1];
        cross_far_prechecked = 0;
        if (cross_clipped_precheck.col >= 0)
        {
            clipped = cross_clipped_precheck;
            cross_clipped_side = clipped.side;
        }
    }
    else if (image_use == NULL || cross_clipped_side == CROSS_NO_CLIPPED_SIDE ||
             !cross_find_clipped_exit(cross_clipped_side, IMAGE_W / 2, SEARCH_START_ROW, &clipped))
    {
        /* 已确认的裁边通道仍可见时，无须用临时黑边重扫。 */
        cross_detect_far_corners(-1, -1, 0);
    }

    if (clipped.col >= 0)
        cross_far_corner[0].valid = cross_far_corner[1].valid = 0;
    for (int side = 0; side < 2; side++)
    {
        if (cross_far_corner[side].valid)
        {
            if (cross_far_corner[side].row > cross_far_high_row[side])
                cross_far_high_row[side] = cross_far_corner[side].row;
        }
        /* 漏检侧立即失去连续跟踪资格，不能借多帧前的旧角接纳新黑块。 */
        cross_far_previous[side] = cross_far_corner[side];
    }

    if (image_use != NULL)
    {
        int16 lookahead_row = search_dev_servo_row();
        /* 行号越大越靠近车：远角行 >= 前瞻行 + CROSS_EXIT_BELOW_LOOKAHEAD
         * 即到达退出线。 */
        int16 exit_row = (int16)(lookahead_row + CROSS_EXIT_BELOW_LOOKAHEAD);
        /* 远角最靠车只检测到 SEARCH_START_ROW - CROSS_CORNER_MIN_GAP 行
         * （cross_select_exit_corner 的段底余量）。devrow 调小、前瞻行靠近图像
         * 底部时，退出线可能落在可检测范围之外；压到可检测的最靠车行，
         * 保证 CROSS 仍能退出，不会卡死。 */
        int16 corner_max_row = (int16)(SEARCH_START_ROW - CROSS_CORNER_MIN_GAP);

        if (exit_row > corner_max_row) exit_row = corner_max_row;

        if (cross_far_corner[0].valid || cross_far_corner[1].valid)
        {
            cross_flag = 1;
            cross_clipped_side = CROSS_NO_CLIPPED_SIDE;
            cross_clipped_passage.row = -1;
        }

        /* 裁边入场可能从未见过远角。通道支撑段到达退出线即可退出；
         * 黑边重新进入画面时接回原远角跟踪，否则连续丢失后也能退出。 */
        if (clipped.col >= 0)
        {
            cross_clipped_missing_frames = 0;
            if (clipped.row >= exit_row) cross_break_flag = 1;
        }
        else if (cross_clipped_side != CROSS_NO_CLIPPED_SIDE)
        {
            if (cross_clipped_missing_frames < CROSS_CLIPPED_LOST_FRAMES)
                cross_clipped_missing_frames++;
            if (cross_clipped_missing_frames >= CROSS_CLIPPED_LOST_FRAMES)
                cross_break_flag = 1;
        }

        for (int side = 0; side < 2; side++)
        {
            if (cross_far_corner[side].valid &&
                cross_far_corner[side].row >= exit_row)
            {
                cross_break_flag = 1;
                break;
            }
        }

        /* 保底（原退出逻辑）：本次已确认过远角后，两侧连续
         * CROSS_FAR_LOST_FRAMES 帧都检不到远角，也退出 CROSS。
         * 主判据没来得及触发时（远角在退出线之前就丢失）由这里兜底。 */
        if (cross_far_corner[0].valid || cross_far_corner[1].valid)
        {
            cross_far_missing_frames = 0;
        }
        else if (cross_far_high_row[0] >= 0 || cross_far_high_row[1] >= 0)
        {
            if (cross_far_missing_frames < CROSS_FAR_LOST_FRAMES)
                cross_far_missing_frames++;
            if (cross_far_missing_frames >= CROSS_FAR_LOST_FRAMES)
                cross_break_flag = 1;
        }
        else
        {
            cross_far_missing_frames = 0;
        }
    }

    if (image_use != NULL) return cross_follow_original(clipped.col >= 0 ? &clipped : NULL);
    cross_clipped_passage.row = -1;
    cross_white_col = cross_white_top = -1;
    cross_nearest_double_row = -1;
    publish_imagedeal_cross();
    center_col = IMAGE_W / 2;
    return 0.0f;
}

/* ==================== 绘制 ==================== */

// ==================== 绘制边界点 ==================== //
/* 在原图的半尺寸显示区连出相邻边界点，补点也完整画入。 */
static void draw_edge_segment(int16 x0, int16 y0, int16 x1, int16 y1, uint16 color)
{
    int16 dx, dy, sx, sy, err;
    x0 = (int16)((int32)x0 * IMAGE_DISPLAY_W / IMAGE_W);
    y0 = (int16)((int32)y0 * IMAGE_DISPLAY_H / IMAGE_H);
    x1 = (int16)((int32)x1 * IMAGE_DISPLAY_W / IMAGE_W);
    y1 = (int16)((int32)y1 * IMAGE_DISPLAY_H / IMAGE_H);
    dx = (int16)abs(x1 - x0);
    dy = (int16)-abs(y1 - y0);
    sx = (x0 < x1) ? 1 : -1;
    sy = (y0 < y1) ? 1 : -1;
    err = dx + dy;
    while (1)
    {
        int16 twice;
        if (x0 >= 0 && x0 < IMAGE_DISPLAY_W && x0 < tft180_width_max &&
            y0 >= 0 && y0 < IMAGE_DISPLAY_H && y0 < tft180_height_max)
            track_draw_point((uint16)x0, (uint16)y0, color);
        if (x0 == x1 && y0 == y1) break;
        twice = (int16)(2 * err);
        if (twice >= dy) { err += dy; x0 += sx; }
        if (twice <= dx) { err += dx; y0 += sy; }
    }
}

void draw_edges(void)
{
    uint8 side;

    if (track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
        track_state == TRACK_STATE_ENTRY_RIGHT_RISE)
    {
        uint8 right_edge = (uint8)(track_state == TRACK_STATE_ENTRY_LEFT_RISE);
        uint8 count = right_edge ? R_edge_count : L_edge_count;
        uint16 color = right_edge ? RGB565_BLUE : RGB565_RED;
        int16 previous_row = -1;
        int16 previous_col = -1;
        for (uint16 i = 0; i < count; i++)
        {
            int16 row = right_edge ? R_edge[i].row : L_edge[i].row;
            int16 col = right_edge ? R_edge[i].col : L_edge[i].col;
            uint8 flag = right_edge ? R_edge[i].flag : L_edge[i].flag;
            if (!flag || !IN_BOUNDS(row, col))
            {
                previous_row = -1;
                continue;
            }
            draw_edge_segment(previous_row >= 0 ? previous_col : col,
                              previous_row >= 0 ? previous_row : row,
                              col, row, color);
            previous_row = row;
            previous_col = col;
        }
        return;
    }

    /* NORMAL 与 IN/FOUND 都显示最终逐行边界。原始轮廓保留给拐点识别，
     * 其中绕黑块背面的返回段不能额外画成另一条控制边界。 */
    if (track_state == TRACK_STATE_NORMAL || track_ring_dual_edges())
    {
        for (side = 0; side < 2; side++)
        {
            int16 previous_row = -1;
            int16 previous_col = -1;
            uint16 color = side ? RGB565_BLUE : RGB565_RED;
            for (int row = 0; row < IMAGE_H; row++)
            {
                int16 col = side ? ImageDeal[row].RightBorder : ImageDeal[row].LeftBorder;
                if (!IN_BOUNDS(row, col))
                {
                    previous_row = -1;
                    continue;
                }
                draw_edge_segment(previous_row >= 0 ? previous_col : col,
                                  previous_row >= 0 ? previous_row : (int16)row,
                                  col, (int16)row, color);
                previous_row = (int16)row;
                previous_col = col;
            }
        }
        return;
    }

    /* 2026-10-26：NORMAL 补线点已经直接进 L_edge/R_edge（占位点 flag=2、
     * 真实轮廓 flag=1），这里按数组顺序统一画，不再单独画恢复缓存。 */
    for (side = 0; side < 2; side++)
    {
        uint16 i;
        uint8 have_previous = 0;
        int16 prev_row = 0, prev_col = 0;
        uint16 count = (side == 0) ? L_edge_count : R_edge_count;
        uint16 color = (side == 0) ? RGB565_RED : RGB565_BLUE;
        /* 非静默 DETECT 的入口侧本帧可能缺边或由宽度推算，不画该侧轮廓。 */
        if (!track_in_detect_hold() &&
            ((side == 0 && track_state == TRACK_STATE_ENTRY_LEFT_DETECT) ||
             (side == 1 && track_state == TRACK_STATE_ENTRY_RIGHT_DETECT)))
            continue;
        for (i = 0; i < count && i < MAX_EDGE_POINTS; i++)
        {
            int16 row = (side == 0) ? L_edge[i].row : R_edge[i].row;
            int16 col = (side == 0) ? L_edge[i].col : R_edge[i].col;
            uint8 flag = (side == 0) ? L_edge[i].flag : R_edge[i].flag;
            if (!flag || !IN_BOUNDS(row, col))
            {
                have_previous = 0;
                continue;
            }
            /* 半尺寸显示时 col=1 会落在 TFT 第0列，容易被屏幕边缘遮住。
             * 两侧占位线对称内缩一个显示像素，只调整绘制坐标。 */
            if (flag == 2)
                col = side ? IMAGE_W - 3 : 2;
            if (have_previous && (abs(row - prev_row) > 2 || abs(col - prev_col) > 2))
                have_previous = 0; /* 非相邻轮廓点不直接相连，避免补点到实线横穿黑区。 */
            draw_edge_segment(have_previous ? prev_col : col,
                              have_previous ? prev_row : row, col, row, color);
            prev_row = row;
            prev_col = col;
            have_previous = 1;
        }
    }
}

// ==================== 绘制十字实测边界与远拐点 ==================== //
/* 只画最长白列实测边界；缺行断开，不画远角检测用的迷宫轨迹。 */
void draw_cross_lines(void)
{
    for (int side = 0; side < 2; side++)
    {
        int16 previous_row = -1, previous_col = -1;
        uint16 color = side ? RGB565_BLUE : RGB565_RED;
        for (int row = 0; row < IMAGE_H; row++)
        {
            int16 col = side ? ImageDeal[row].RightBorder : ImageDeal[row].LeftBorder;
            uint8 found = side ? ImageDeal[row].IsRightFind : ImageDeal[row].IsLeftFind;
            if (found != 'T' || !IN_BOUNDS(row, col))
            {
                previous_row = -1;
                continue;
            }
            draw_edge_segment(previous_row >= 0 ? previous_col : col,
                              previous_row >= 0 ? previous_row : (int16)row,
                              col, (int16)row, color);
            previous_row = (int16)row;
            previous_col = col;
        }
        CrossCorner corner = cross_far_corner[side];
        if (!corner.valid) continue;
        for (int d = -2; d <= 2; d++)
        {
            int x = corner.col * IMAGE_DISPLAY_W / IMAGE_W + d;
            int y = corner.row * IMAGE_DISPLAY_H / IMAGE_H;
            if (x >= 0 && x < IMAGE_DISPLAY_W)
                track_draw_point((uint16)x, (uint16)y, RGB565_YELLOW);
            x = corner.col * IMAGE_DISPLAY_W / IMAGE_W;
            y = corner.row * IMAGE_DISPLAY_H / IMAGE_H + d;
            if (y >= 0 && y < IMAGE_DISPLAY_H)
                track_draw_point((uint16)x, (uint16)y, RGB565_YELLOW);
        }
    }
    if (cross_white_col >= 0)
        for (int row = cross_white_top; row < IMAGE_H; row++)
            track_draw_point((uint16)(cross_white_col * IMAGE_DISPLAY_W / IMAGE_W),
                              (uint16)(row * IMAGE_DISPLAY_H / IMAGE_H), RGB565_GREEN);
}

// ==================== 绘制中线 ==================== //
void draw_center_line(void)
{
    float scale_x = (float)IMAGE_DISPLAY_W / (float)IMAGE_W;
    float scale_y = (float)IMAGE_DISPLAY_H / (float)IMAGE_H;

    for (int row = 0; row < IMAGE_H; row++)
    {
        int16 mid_col = midline_by_row[row];
        if (mid_col >= 0 && mid_col < IMAGE_W)
        {
            uint16 x_disp = (uint16)(mid_col * scale_x);
            uint16 y_disp = (uint16)(row * scale_y);
            if (x_disp < tft180_width_max && y_disp < tft180_height_max)
                track_draw_point(x_disp, y_disp, RGB565_YELLOW);
        }
    }
}

// ==================== 绘制前瞻行 ==================== //
/* draw_dev_row — 把**前瞻行**（本帧实际取段行）在图像区里。
 * 就是菜单 devrow 选中的那一行（dev_steering_row）。 */
#define DEV_ROW_COLOR   RGB565_PINK   /* 目前没用过的颜色，见上面那条说明 */
void draw_dev_row(void)
{
    float  scale_y = (float)IMAGE_DISPLAY_H / (float)IMAGE_H;
    int16  row     = dev_steering_row;
    uint16 y_disp;

    /* 还没有处理过任何一帧（-1）时退回菜单前瞻行。 */
    if (row < 0)
        row = dev_servo_row();

    if (row < 0 || row >= IMAGE_H)
        return;

    y_disp = (uint16)(row * scale_y);
    if (y_disp >= tft180_height_max)
        return;

    track_draw_image_row(y_disp, DEV_ROW_COLOR);
}
