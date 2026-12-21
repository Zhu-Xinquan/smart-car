/* search.h */
#ifndef CODE_SEARCH_H_
#define CODE_SEARCH_H_

// ==================== 图像尺寸：原始采集 188x120，处理 94x60 ====================
#define IMAGE_SCALE       2
#define IMAGE_W           (MT9V03X_W / IMAGE_SCALE)
#define IMAGE_H           (MT9V03X_H / IMAGE_SCALE)
#define CAMERA_WIDTH      MT9V03X_W
#define CAMERA_HEIGHT     MT9V03X_H
#define IMAGE_DISPLAY_W   IMAGE_W
#define IMAGE_DISPLAY_H   IMAGE_H

/* 通用头会再次包含 search.h/track.h，尺寸宏必须先定义，供数组声明展开。 */
#include "zf_common_headfile.h"

// ==================== 搜索 / 滤波参数 ====================
/* 迷宫搜索终止行（图像顶部，原图口径）：爬到这一行就不再往上爬。
* ★ 上车先单独验它：跑环岛与弯道，看远端误判（无中生有的拐点）有没有变多
* 顶到就只是"远端这一段没爬完"（优雅截断），不会越界。 */
#define Boundary_search_end  3        // 压缩图顶部搜索终止行
#define BLACK                0        // 二值化后的黑色（赛道边线）
#define WHITE                255      // 二值化后的白色（背景）
#define MAX_EDGE_POINTS      180      // 边界点数组容量
/* 【SOBEL_THRESHOLD 已删除，2026-09-20】原来写死 60 的那个 sobel 固定阈值
 * 随 sobel() 一起删了：现在唯一决定黑白的是 otsuThreshold() 每帧现算的阈值。 */

// ==================== 二值化阈值口径（2026-10-28 改为 22 工程口径） ====================
/* otsuThreshold() 沿用 22_Smart_Car_Code-main 的 My_Adapt_Threshold() 采样与方差口径：
 *   · 输入是 94x60 压缩图，再按 i += 2 / j += 2 抽样（47x30 = 1410 个样本，
 *     等价于原图 4x4 抽样），与 22 的 My_Adapt_Threshold 同口径；
 *   · 逐个非空灰度桶计算概率，再用 w0/u0tmp 递推类间方差；
 *   · 按灰度递增取类间方差全局最大（2026-11-01 由 22 原式的"首次下降
 *     即 break"改为全扫描，避免噪声让曲线出现局部起伏时停在第一个局部极大）；
 *   · 不再做 3.0 原来的"双重 Otsu + 上下限夹取"。
 *   · 2026-11-04 起 Otsu 之后还加一个**菜单可调偏置**（disp 子页 thr_ofs，
 *     默认 +20 = 原来的写死值）；实际切图阈值 = Otsu + thr_ofs，夹到 0~255。
 * ★ 与 22 原版的差异：a) w0/w1 为 0 时跳过该灰度级，避免 0 除；
 *   b) 全扫描取全局最大。单峰正常图像上两者结果一致。 */

/* 形态学滤波开关（2026-10-11 按参考工程加；2026-10-28 按 22 的二值化关闭；
 * 2026-10-29 恢复启用，去噪点改回 8 邻域形态学滤波）。
 * 8 邻域：黑点周围 8 个邻居全白才抹白，白点周围白点 <= 5 填黑（见 binary_img_Filter）。 */
#define ENABLE_MORPH_FILTER     1

/* 4 邻域二值滤波开关（2026-10-28 加，按参考代码 Bin_Image_Filter）。
 * 2026-10-29 关闭：去噪点已改回上面的形态学滤波。
 * 两个开关相互独立；要改回 4 邻域去噪点，把这里改 1、形态学改 0 即可。 */
#define ENABLE_BIN_FILTER_4     0
/* 边线点滑动平均窗口（奇数、最小 3）。 */
#define FILTER_STRENGTH      3        // 边线点滑动平均窗口（奇数、最小 3）
#define IN_BOUNDS(row, col)  ((row) >= 0 && (row) < IMAGE_H && (col) >= 0 && (col) < IMAGE_W)

/* 普通循迹/十字固定半宽（94x60 处理坐标）；环岛宽度另由 track_width_for_row() 提供。 */
#define TRACK_HALF_WIDTH  30
extern int half_track_width;   // 恒为 TRACK_HALF_WIDTH，初始化后不再变化

// ==================== 扫线行号（94x60 处理坐标） ====================
/* 起点行：离车最近的那一行往上让开一段，避开镜头畸变最重的底部。
 * ★ 2026-12-12：IN 阶段在**未确认外侧拐点**前把实际起点行
 *   提到"前瞻行 + 20 行"，确认拐点（left_follow_mode=1）后恢复本行；
 *   见 search.c 的 search_scan_start_row()。本宏仍是其他状态 / 恢复后的口径。 */
#define SEARCH_START_ROW     51
/* NORMAL 固定起点行：有实测时每侧 ±5 列；边线出画时只在本侧边缘内 10 列等重入。 */
#define NORMAL_START_RADIUS           5
#define NORMAL_START_REENTRY_RANGE   10
/* NORMAL 双起点丢失：恢复边界至少向上覆盖的行数，排除短噪点。 */
#define NORMAL_RECOVERY_MIN_ROWS  2
/* 缺侧贴屏幕边缘上爬后，横边和回折也须完整保留，不能受180点实边数组截断。 */
/* NORMAL white intervals shorter than this are noise/slivers, not a road. */
#define NORMAL_LANE_MIN_WIDTH     3
/* A newly opened branch may not abruptly widen the tracked road in one row. */
#define NORMAL_LANE_WIDEN_STEP   6

// ==================== 偏差计算：前瞻行上下若干行等权（全状态统一，2026-11-16） ====================
/* 所有状态（含 RISE / IN）的偏差取段：
 * 以菜单 devrow 算出的前瞻行为中心，向上、向下各取 DEV_AVG_ROW_SPAN 行，
 * 共 2 * DEV_AVG_ROW_SPAN + 1 行等权平均。
 * ★ 2026-11-16：RISE / IN 不再使用固定的环内第 21~51 行窗口，改与 NORMAL 同口径。
 * ★ 前瞻行本身无有效中线时：
 *   整窗向车方向（行号增大）逐行滑动，直到窗口内都有有效中线；
 *   整幅图都凑不出连续有效窗口时，用第一个自身有效的行（前瞻行没有偏差就用
 *   下一行）做窗口中心，窗口内仍按有效行平均。有效零偏差不算丢线。 */

/* devrow 菜单/存储保持原始相机行单位；前瞻处理行 = 固定基准 51 - devrow/2。
 * 基准冻结为 51，不随 SEARCH_START_ROW 变化；菜单显示值保持原口径。 */
extern float dev_row_above;

/* 当前 devrow 对应的前瞻处理行号（0 = 图像最上；固定基准 51 对应 devrow=0；
 * 已夹到图像范围）。拐点检测的最远行按它现算，见 track.c 的 corner_detect_min_row()。 */
int16 search_dev_servo_row(void);

/* 前瞻行上下各取几行参与平均（2 → 共 5 行）。改成 1 = 3 行，改成 3 = 7 行。
 * 所有状态（含 RISE / IN）统一使用。 */
#define DEV_AVG_ROW_SPAN     1

/* 前瞻窗口的行数（上下跨度 + 1）。缺行时按这个数量凑满有效偏差。 */
#define DEV_AVG_ROW_COUNT    (2 * DEV_AVG_ROW_SPAN + 1)

/* 环内 / RISE 固定行窗（DEV_ROW_RING_ABOVE）已于 2026-11-16 删除：
 * RISE / IN 的偏差改为与 NORMAL 相同的前瞻窗口，见 dev_five_rows()。 */

/* undefined */
#define midline (IMAGE_W / 2)

// ==================== 十字旧循线策略 / 远拐点退出（94x60） ====================
/* 恢复旧最长白列循线、分流/合流保护及A/B中线插值。 */
#define CROSS_X_MIN                 1
#define CROSS_X_MAX                 (IMAGE_W - 2)
#define CROSS_Y_TOP                 0
#define CROSS_CENTER                (IMAGE_W / 2)
#define CROSS_FIXED_START_ROW       (IMAGE_H - 1)
#define CROSS_MAX_WIDTH             65
#define CROSS_WHITE_COL_STEP        2
#define CROSS_BRANCH_LEN_TOLERANCE  6
#define CROSS_BRANCH_MIN_LENGTH     (IMAGE_H / 2)
#define CROSS_BRANCH_MIN_WIDTH      3
#define CROSS_PASSAGE_SUPPORT_ROWS  2
#define CROSS_PASSAGE_EDGE_STEP     2
#define CROSS_PASSAGE_WIDEN_STEP    6
/* 仅供旧合流保护识别近端双边段；退出改由远角到达前瞻行下方退出线决定
 * （见下面的 CROSS_EXIT_BELOW_LOOKAHEAD），远角消失仅作保底。 */
#define CROSS_EXIT_ROW              (SEARCH_START_ROW - 4)
#define CROSS_WHITE(r, c)           (image_use[(r)][(c)] == WHITE)
/* 外侧白缝可随摄像头变化，先对齐连续黑块外沿，再临时填黑整列。
 * 追踪完成恢复原图，人工边框不作为真实边界或拐点。
 * 同侧真实轮廓可越过中列；通过连续追踪归属及左右顺序防串边。 */
/* 迷宫寻线保留 col > 1 且 col < IMAGE_W-2；三列黑边的内沿才可持续追踪。 */
#define CROSS_BORDER_COLS          3
#define CROSS_BORDER_MAX_COLS      (IMAGE_W / 8)
#define CROSS_BORDER_SUPPORT_ROWS  2
#define CROSS_CORNER_STEP          3
#define CROSS_CORNER_MIN_NEAR_UP   ((3 + IMAGE_SCALE - 1) / IMAGE_SCALE)
#define CROSS_CORNER_MIN_FAR_IN    ((4 + IMAGE_SCALE - 1) / IMAGE_SCALE)
#define CROSS_CORNER_INSET         2
#define CROSS_CORNER_MIN_GAP       3
/* 已确认的远角只允许小幅回退，避免过十字后重新接纳上方道路特征。 */
#define CROSS_FAR_BACKTRACK_ALLOW  CROSS_CORNER_STEP
/* 出口对边短暂丢失时，已确认远角只允许在上一帧附近连续跟踪。 */
#define CROSS_FAR_TRACK_MAX_STEP    (2 * CROSS_CORNER_STEP)
#define CROSS_TRACE_END_ROW        1
#define CROSS_TRACE_MAX_STEPS      (4 * (IMAGE_W + IMAGE_H))
/* 最长白列只为远角补充候选；双边段须连续稳定且不宽于正常出口。 */
#define CROSS_EXIT_MAX_WIDTH       65
#define CROSS_EXIT_STABLE_ROWS     2
#define CROSS_EXIT_MAX_STEP        2
#define CROSS_EXIT_CENTER_TOL      3
/* 常规单近角入场：同侧远角 + 原图最长白列有至少三行稳定远端双边。 */
#define CROSS_ENTRY_EXIT_ROWS      3
/* CROSS 退出主判据（2026-11-01 改）：远角到达"前瞻行以下 CROSS_EXIT_BELOW_LOOKAHEAD
 * 行"时返回 NORMAL。行号越大越靠近车；
 * 判据 = 远角行 >= search_dev_servo_row() + CROSS_EXIT_BELOW_LOOKAHEAD（当前 25）。
 * ★ 远角最靠车只检测到 SEARCH_START_ROW - CROSS_CORNER_MIN_GAP（默认 48）行；
 *   若 前瞻行 + 该值 超出这个范围，按该上限触发。
 * ★ 本车当前 devrow=62 → 前瞻行 20，退出线 45，在可检测范围内，按字面生效。
 *   （菜单默认 devrow=20 时前瞻行 41、退出线 66 不可达，会被压到 48。）
 * ★ 原来的"两侧远角连续消失即退出"保留为保底，见 CROSS_FAR_LOST_FRAMES。 */
#define CROSS_EXIT_BELOW_LOOKAHEAD   20
/* 保底退出：本次已确认过远角（cross_far_high_row >= 0）后，两侧连续
 * CROSS_FAR_LOST_FRAMES 帧都检不到远角也退出 CROSS。 */
#define CROSS_FAR_LOST_FRAMES        1

// ==================== 结构体定义 ====================
typedef struct {
    int16 row;
    int16 col;
    uint8 flag;
} LEFT_EDGE;

typedef struct {
    int16 row;
    int16 col;
    uint8 flag;
} RIGHT_EDGE;

typedef enum {
    SEARCH_MODE_MIDDLE = 0,   // 寻中线：同时使用左右边界
    SEARCH_MODE_LEFT,         // 寻左线：仅使用左边界推算中线
    SEARCH_MODE_RIGHT         // 寻右线：仅使用右边界推算中线
} SearchMode_t;

// ==================== 外部变量声明 ====================
extern LEFT_EDGE  L_edge[MAX_EDGE_POINTS];
extern RIGHT_EDGE R_edge[MAX_EDGE_POINTS];
/* 缺侧补屏幕边缘的点为 flag=2，接回同一赛道实线后为 flag=1，均计入 count。
 * 只有恢复到真实起点才置 findflag；原始起点存在的一侧先完整爬线。
 * NORMAL 双侧缺失时先探测补点数，补点少的一侧先爬，另一侧补到主边即停止。
 * DETECT / FOUND 只补循侧：左环补右侧、右环补左侧（2026-10-30 起两步同口径）；
 * 不再额外涂黑入口侧爬线。循侧补出的 flag==2 占位点参与中线，
 * 内侧都由循侧 + track_width_for_row() 推出。 */
extern uint8 L_edge_count;
extern uint8 R_edge_count;
/* NORMAL 本帧补线点数（2026-10-28 加，供调试读数 / 自行写日志）：
 * 只数 flag==2 的屏幕边缘占位点 —— 也就是 recover_missing_edge() 在缺侧时
 * 一行一行补出来的虚拟边界；flag==1 的真实轮廓不计。
 * 由 calculate_midline_deviation() 在 NORMAL 帧刷新，非 NORMAL 帧（含 CROSS）清零。 */
extern uint16 normal_fill_left;
extern uint16 normal_fill_right;
extern uint16 normal_fill_total;   /* = normal_fill_left + normal_fill_right */

/* 当前 L_edge / R_edge 里某一侧的补线点数（flag==2 的屏幕边缘占位点）。
 * side：0 = 左边界，1 = 右边界。
 * 每次调用都按当前数组现数，不依赖帧末的统计刷新，状态机判据可直接用。 */
uint16 search_virtual_edge_count(uint8 side);
/* 迷宫朝向：0 上、1 右、2 下、3 左；左侧按镜像后的右手坐标记录。 */
extern uint8 dire_left;
extern uint8 dire_right;
extern uint8 L_search_amount;
extern uint8 R_search_amount;
extern uint8 left_findflag;
extern uint8 right_findflag;
/* cross_flag：本次十字已找到至少一个远角。
 * cross_break_flag：有远角到达前瞻行下方退出线，或保底判据确认远角消失；
 * 每帧重算。 */
extern uint8 cross_break_flag;
extern uint8 cross_flag;
extern int16 L_start_x;
extern int16 L_start_y;
extern int16 R_start_x;
extern int16 R_start_y;
/* 唯一的处理二值图句柄：binarize_image() 指向已写好的 94x60 图像。 */
extern uint8 (*image_use)[IMAGE_W];
/* 二值化（2026-11-22 改回全局 Otsu）：
 * 每帧对整幅 94x60 压缩图求一个 Otsu 阈值（再 + 菜单 disp 子页的 thr_ofs，
 * 夹 0~255），整幅统一二值化。原先按前瞻行上下分区求两个阈值的做法已删除。
 * 单位：灰度级（0~255）。 */
/* 本帧二值化阈值（Otsu + 菜单 disp 子页 thr_ofs，已夹到 0~255）。
 * 整幅只有一个阈值，三项读数始终相同；top/bottom 保留只为不破坏外部诊断。 */
extern uint8 last_threshold;
extern uint8 last_threshold_top;     /* 与 last_threshold 相同 */
extern uint8 last_threshold_bottom;  /* 与 last_threshold 相同 */
extern int16 center_col;
extern int16 midline_by_row[IMAGE_H];    // 逐行中线列坐标，画线用
extern SearchMode_t search_mode;
extern int trend;
/* out_point / cross_start_row_live / cross_reached_normal 已删除（2026-09-23） */

// ==================== ImageDeal：逐行结果表（2026-10-11 按参考工程移植） ====================
/* NORMAL 按最终显示的逐行边界合成中线；缺侧估算只写 Center，不画新边线。 */
typedef struct {
    uint8 IsRightFind;    // 右边界找到标志：'T' = 这一行**真扫到**，'F' = 没扫到（补的不算）
    uint8 IsLeftFind;     // 左边界找到标志
    int16 Wide;           // 赛道宽度 = RightBorder - LeftBorder（-1 = 边界不完整）
    int16 LeftBorder;     // 左边界列坐标（-1 = 本行左边界缺失）
    int16 RightBorder;    // 右边界列坐标（-1 = 本行右边界缺失）
    int16 Center;         // NORMAL 默认取中点，单边大开口时从可信侧向内偏移逐行标定半宽
                          // 环岛按当前阶段计算（-1 = 无数据）
} ImageDealDatatypedef;

/* 整张图逐行的处理结果（94x60 坐标）。每帧由 calculate_midline_deviation() / */
extern ImageDealDatatypedef ImageDeal[IMAGE_H];

// ==================== 函数声明 ====================
uint16 otsuThreshold(uint8 *image);
void compress_image(uint8 source[CAMERA_HEIGHT][CAMERA_WIDTH], uint8 target[IMAGE_H][IMAGE_W]);
void binarize_image(uint8 gray_img[IMAGE_H][IMAGE_W], uint8 binary_img[IMAGE_H][IMAGE_W]);
void filter_lines(int type, int strength);      // 边线点滑动平均：type 0 = L_edge[]，1 = R_edge[]
/* 简单二值化（原 sobel 已删除）：使用压缩灰度图（94x60），逐像素 */
void threshold_image(uint8 imageIn[IMAGE_H][IMAGE_W],
                     uint8 imageOut[IMAGE_H][IMAGE_W],
                     uint16 Threshold);
/* 二值图形态学滤波（8 邻域，膨胀 + 腐蚀） */
void binary_img_Filter(uint8 img[IMAGE_H][IMAGE_W]);
/* 4 邻域二值滤波（参考代码 Bin_Image_Filter）：孤立黑点抹白 / 孤立白点填黑 */
void binary_img_filter_4(uint8 img[IMAGE_H][IMAGE_W]);
/* 固定行找白侧起点；缺侧贴屏幕边缘往上补，正上方碰黑才转入实线。 */
void find_start_point(uint8 (*binary_img)[IMAGE_W]);
/* 每张新二值图调用一次；同帧重搜不会重新取起点。 */
void search_begin_frame(void);
/* 发车、重新定位或状态机明确重置循线历史时调用。 */
void search_reset_history(void);
/* 沿用旧接口名，内部统一为左手 / 右手迷宫，只读取已有二值图。 */
void search_neighborhood(void);
/* 两向量均沿轮廓前进方向。拒绝近平行的缓弯和原路折返；保留横臂与钩头。 */
static inline uint8 search_corner_has_turn(int near_dx, int near_dy, int far_dx, int far_dy)
{
    int cross = near_dx * far_dy - near_dy * far_dx;
    int dot = near_dx * far_dx + near_dy * far_dy;
    if (cross < 0) cross = -cross;
    return (uint8)(cross != 0 && 2 * cross >= dot);
}
/* 每遍完整搜线；CROSS 双侧整列填黑；RISE 只补循侧。
 * DETECT 不再填黑屏幕边缘、不再爬角线，直接按原图搜线取边界。
 * FOUND 先按原图取控制边界；fhold 结束后才恢复内侧缺失实线、临时填黑独立找角。
 * 返回前恢复原图，避免人工黑边影响其他状态。 */
void search_track_edges(void);
/* CROSS 原图入环观测成对调用；结束后恢复搜线历史，再执行原 CROSS 搜线。 */
void search_begin_ring_probe(void);
void search_end_ring_probe(void);
uint8 search_in_ring_probe(void);
/* 在指定行按寻线起点搜索的黑白跳变判据取左右真实边界；
 * 任意一侧没有真实边界时两侧置 -1、返回 0。 */
uint8 search_row_real_bounds(int16 row, int16 *left_col, int16 *right_col);
/* 从候选拐点同行的同一白区定位对边，沿对边实际搜线方向取远端象限。
 * side 为候选侧（0 左 / 1 右）；0 表示没有可靠方向，不改点数或起点标志。 */
uint8 search_opposite_far_quadrant(uint8 side, int16 row, int16 col, uint16 step);
/* 同行对边在画外时，提供已确认属于本车道的缺侧远端轮廓作补充证据。 */
uint8 search_corner_reference(uint8 side, const LEFT_EDGE **edge);
/* 返回当前 RISE 方向、本遍搜线检出的目标，供状态判断、标记及 RISE 直线补边。 */
uint8 search_rise_target(int16 *row, int16 *col);
/* 状态切换或重置时清角点窗口；普通起点历史每帧重置不影响它。
 * RISE→IN / IN→FOUND 保留 RISE 入口角供 FOUND 初检参考，
 * FOUND 最近出环角每次状态复位都清空，避免跨圈沿用。 */
void search_reset_rise_history(void);
/* 直连接角之后，从拐点沿原图续爬到同一侧补边数组。 */
void search_continue_rise_edge(void);
/* FOUND 退出目标：左环看左侧、右环看右侧，初检用原几何，锁定后局部向量补检，不参与中线。 */
uint8 search_found_target(int16 *row, int16 *col);
/* FOUND 退出保底：只数内侧去程的原图实点，不数补点和返回段。 */
uint8 search_found_inner_real_count(void);
/* FOUND 接管检查仅用双方去程实边和原图；返回前瞻行中点与宽度。 */
uint8 search_found_lane_ready(int16 look, uint8 seen, int16 *center, int16 *width);
void clear_find_point(void);

/* 2026-10-26 起边界点数判据直接用原始 L_edge_count / R_edge_count；
 * NORMAL/DETECT 的补线点（占位点 flag=2、真实轮廓 flag=1）都在数组里，
 * 不再有 search_edge_count() 这层独立计数。 */

/* 中线偏差（94x60 处理像素，正 = 中线偏右；trackline 发布控制前乘2）：
 * 2026-11-16 起所有状态（含 RISE / IN）都用前瞻行上下 DEV_AVG_ROW_SPAN 行等权，
 * 行缺失时向车方向滑动补满有效偏差（见 dev_five_rows()）。
 * NORMAL 只使用轮廓到最远行的去程，远端回返段不参与控制和边界绘制；
 * FOUND 外侧同样按最远行截取去程：左环取右边线，右环镜像取左边线；
 * 原始点表保持完整，供拐点和退出目标判断使用。
 * 去程同行左取最右/右取最左，真实点和补点都参与；双边取中点，
 * 单边与对侧图像边缘取中点，两侧都缺失或交叉时无中线。
 * 普通循线不按拐点截断边界、中线或限制偏差取段；RISE/IN 保留专用拐点补线。 */
float calculate_midline_deviation(void);

/* 单侧近十字的常规预检：同侧真实远角 + 原图远端稳定双边。
 * side 为近角所在边（0 左 / 1 右）；返回前恢复原图、起点及白区历史。 */
uint8 search_cross_far_corner(int16 near_row, uint8 side);
/* NORMAL 单侧近角专用：先验证常规远角、与近端相连的裁边出口，再补找独立远角。
 * 成功后本帧 cross_follow() 复用预检；裁边出口不会发布为远角。 */
uint8 search_cross_single_entry(int16 near_row, int16 near_col, uint8 side);
/* 十字循线：真远角或裁边白通道约束最长白列；只补中线，不补边界，按远端证据退出。 */
float cross_follow(void);
/* 旧扫线本帧最近的真实双边行，不再用作退出判据。 */
extern int16 cross_nearest_double_row;

/* 把十字的两个标志位（cross_flag / cross_break_flag）一起清 0。 */
void cross_reset_flags(void);

/* 只画CROSS最长白列实测边界及远角标记，缺行不连线。 */
void draw_cross_lines(void);

/* NORMAL缺侧 / DETECT指定循侧显示屏幕补线及迷宫恢复轮廓，起始点存在时不补。 */
void draw_edges(void);
void draw_center_line(void);

/* 把**前瞻行**（菜单 devrow 选中的那一行，= dev_servo_row()）在图像区 */
void draw_dev_row(void);

#endif /* CODE_SEARCH_H_ 头文件保护结束 */
