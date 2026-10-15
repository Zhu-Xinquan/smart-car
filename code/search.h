/* search.h */
#ifndef CODE_SEARCH_H_
#define CODE_SEARCH_H_

#include "zf_common_headfile.h"

// ==================== 图像尺寸（188x120，不再压缩） ====================
/* 2026-09-20：流水线改成直接处理原图。 */
#define IMAGE_W           MT9V03X_W   // 图像宽（原图，188）
#define IMAGE_H           MT9V03X_H   // 图像高（原图，120）
#define CAMERA_WIDTH      MT9V03X_W
#define CAMERA_HEIGHT     MT9V03X_H

// ==================== 搜索 / 滤波参数 ====================
/* 八邻域搜索终止行（图像顶部，原图口径）：爬到这一行就不再往上爬。
* ★ 上车先单独验它：跑环岛与弯道，看远端误判（无中生有的拐点）有没有变多
* 顶到就只是"远端这一段没爬完"（优雅截断），不会越界。 */
#define Boundary_search_end  6        // 八邻域搜索终止行（图像顶部，原图口径；参考工程 3 × 2）
#define BLACK                0        // 二值化后的黑色（赛道边线）
#define WHITE                255      // 二值化后的白色（背景）
#define MAX_EDGE_POINTS      180      // 边界点数组容量
/* 【SOBEL_THRESHOLD 已删除，2026-09-20】原来写死 60 的那个 sobel 固定阈值
 * 随 sobel() 一起删了：现在唯一决定黑白的是 otsuThreshold() 每帧现算的阈值。 */

// ==================== 二值化阈值口径（2026-10-11 按参考工程改） ====================
/* otsuThreshold() 改成参考工程 Camera_OTSU_GetThreshold()（参考工程 code/search.c:66-127） */
#define OTSU_MIN        30        // 阈值下限（低光照保护）
#define OTSU_MAX        220       // 阈值上限（防整屏全白）
#define OTSU_BIAS       20        // 阈值偏置：最终 threshold = clamp(otsu) + OTSU_BIAS

/* 形态学滤波开关（2026-10-11 按参考工程加）。 */
#define ENABLE_MORPH_FILTER     1
/* 边线点滑动平均窗口（奇数、最小 3）。 */
#define FILTER_STRENGTH      3        // 边线点滑动平均窗口（奇数、最小 3）
#define IN_BOUNDS(row, col)  ((row) >= 0 && (row) < IMAGE_H && (col) >= 0 && (col) < IMAGE_W)

/* 普通循迹/十字固定半宽（像素，188 口径）；环岛补线和单边中线的宽度另由 */
#define TRACK_HALF_WIDTH  60
extern int half_track_width;   // 恒为 TRACK_HALF_WIDTH，初始化后不再变化

// ==================== 扫线行号（原图口径，不需要再换算） ====================
/* 起点行：离车最近的那一行往上让开一段，避开镜头畸变最重的底部。 */
#define SEARCH_START_ROW     103
/* NORMAL 双起点丢失：恢复边界至少向上覆盖的行数，排除短噪点。 */
#define NORMAL_RECOVERY_MIN_ROWS  3

// ==================== 偏差计算：前瞻行 → 循线起始行（三角权重，2026-10-12 改） ====================
/* 偏差不再"按屏幕高度取一段行窗平均"，也不再看"一个起点行往下固定几行"，而是
 * （车按当前朝向直走）。NORMAL 双起点丢失但远端已恢复真实边界时，若该段有 */

/* 前瞻行（舵机偏差计算行）= 起始行(103)往上多少行（= 菜单 normal 子页的 devrow），单位：行。 */
extern float dev_row_above;

/* 2026-10-12：原来这里的 DEV_SERVO_ROW_SPAN（前瞻行往下取几行）已删除 —— */

// ==================== 偏差计算：环岛取段（固定 40 行、等权，2026-10-13 加） ====================
/* 环岛状态（track_in_ring = 1）**不吃**上面那套 devrow + 三角权重，改走**固定的一段**
 * （固定半宽回退），取段要和环岛那套偏置 / PD / 基速**一起标定** —— 不能让 */
#define DEV_ROW_RING_ABOVE   40

// ==================== 十字（CROSS）扫线参数（原图 188x120 口径） ====================
/* 十字循线改成"最长白列扫线法"（见 search.c 的 cross_follow()）之后，这里只留 */

/* CROSS_SUM_ROW_START(55) / CROSS_SUM_ROW_END(75) —— 原十字专用的偏差行窗 */

#define CROSS_X_MIN           1                        // 左扫下界（col-2 才不越界）
#define CROSS_X_MAX           (IMAGE_W - 2)            // 右扫上界（186），也是右扫的起始列
#define CROSS_Y_TOP           0                        // 行循环下界
#define CROSS_CENTER          (IMAGE_W / 2)            // 屏幕中线那一列（94）：最长白列搜索失败时的基准列兜底值
/* 十字扫线的固定起始行 = 图像最下一行（离车最近那行），也就是"固定起始点"所在行。 */
#define CROSS_FIXED_START_ROW (IMAGE_H - 1)

/* undefined */
#define midline 100
/* 一行双边间距的上限：130 = 2 × 固定半宽 65。 */
#define CROSS_MAX_WIDTH       (130)

/* 找最长白列时的列步长 —— 原文的"隔两列搜一列"。 */
#define CROSS_WHITE_COL_STEP  3

/* 与 2.0 的 WHITE_PIXEL(r,c) 同义：白 = 赛道面（平坦区域），黑 = 边线/背景。
 * 读的是 image_use（指向 track.c 的 binary_img，原图 188x120）。 */
#define CROSS_WHITE(r, c)     (image_use[(r)][(c)] == WHITE)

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
extern uint8 L_edge_count;
extern uint8 R_edge_count;
extern uint8 dire_left;
extern uint8 dire_right;
extern uint8 L_search_amount;
extern uint8 R_search_amount;
extern uint8 left_findflag;
extern uint8 right_findflag;
/* 十字的两个标志位（cross_follow() 记账、track.c 的 CROSS 分支读） */
extern uint8 cross_break_flag;
extern uint8 cross_flag;
extern int16 L_start_x;
extern int16 L_start_y;
extern int16 R_start_x;
extern int16 R_start_y;
/* 唯一的二值图句柄：binarize_image() 里指向它自己写好的原图（188x120） */
extern uint8 (*image_use)[IMAGE_W];
/* 本帧实际用的二值化阈值 = otsuThreshold() 的返回值
 * 读数**：旧版那个"阈值跳出 (90,250) 就沿用上一帧"的滞回已经删掉，见上面 OTSU_* 那段）。 */
extern uint8 last_threshold;
extern int16 center_col;
extern int16 midline_by_row[IMAGE_H];    // 逐行中线列坐标，画线用
/* 离起始行（CROSS_FIXED_START_ROW，图像最下一行）最近的**双边行**行号 */
extern int16 cross_nearest_double_row;
extern SearchMode_t search_mode;
extern int trend;
/* out_point / cross_start_row_live / cross_reached_normal 已删除（2026-09-23） */

// ==================== ImageDeal：逐行结果表（2026-10-11 按参考工程移植） ====================
/* 字段抄参考工程的 ImageDealDatatypedef（它的 search.h:59-66），含义一致 */
typedef struct {
    uint8 IsRightFind;    // 右边界找到标志：'T' = 这一行**真扫到**，'F' = 没扫到（补的不算）
    uint8 IsLeftFind;     // 左边界找到标志
    int16 Wide;           // 赛道宽度 = RightBorder - LeftBorder（-1 = 本行无数据）
    int16 LeftBorder;     // 左边界列坐标（-1 = 本行无数据）
    int16 RightBorder;    // 右边界列坐标（-1 = 本行无数据）
    int16 Center;         // 赛道中线 = (LeftBorder + RightBorder)/2（-1 = 本行无数据）
} ImageDealDatatypedef;

/* 整张图逐行的处理结果（188 口径）。每帧由 calculate_midline_deviation() / */
extern ImageDealDatatypedef ImageDeal[IMAGE_H];

// ==================== 函数声明 ====================
uint8 otsuThreshold(uint8 *image);
void binarize_image(uint8 gray_img[CAMERA_HEIGHT][CAMERA_WIDTH],uint8 binary_img[CAMERA_HEIGHT][CAMERA_WIDTH]);
void filter_lines(int type, int strength);      // 边线点滑动平均：type 0 = L_edge[]，1 = R_edge[]
/* 简单二值化（原 sobel 已删除）：直接吃原图灰度（188x120），逐像素 */
void threshold_image(uint8 imageIn[IMAGE_H][IMAGE_W],
                     uint8 imageOut[IMAGE_H][IMAGE_W],
                     uint8 Threshold);
/* 二值图形态学滤波 */
void binary_img_Filter(uint8 img[IMAGE_H][IMAGE_W]);
/* 固定行找起点；NORMAL 双起点缺失由 search_neighborhood() 向上恢复真实边线。 */
void find_start_point(uint8 (*binary_img)[IMAGE_W]);
void search_neighborhood(void);
void clear_find_point(void);

/* 中线偏差（188 口径像素，正 = 中线偏右）：前瞻行 */
int16 calculate_midline_deviation(void);

/* 十字（CROSS）专用的**唯一**循线函数：最长白列扫线法，扫原图口径 */
int16 cross_follow(void);

/* 把十字的两个标志位（cross_flag / cross_break_flag）一起清 0。 */
void cross_reset_flags(void);

/* 画 CROSS 的扫线结果（只读 cross_follow() 留下的边界数组，自己不算） */
void draw_cross_lines(void);

void draw_edges(void);
void draw_center_line(void);

/* 把**前瞻行**（菜单 devrow 选中的那一行，= dev_servo_row()）在图像区 */
void draw_dev_row(void);

/* bt_send_boundary — 蓝牙回传「前瞻行以下」的边界点数组（2026-10-13 加）
* ★ **阻塞发送**：uart_write_buffer() 写满 8 字节 TX FIFO 后就等硬件发完 */
void bt_send_boundary(void);

/* bt_send_debug — 蓝牙回传「偏差 / 状态 / PD 输出」（2026-10-14 加）
 * ★ **阻塞发送**，别开着它跑车（同 bt_send_boundary()）。 */
void bt_send_debug(int16 deviation, const char *state, int16 pd_out);

#endif /* CODE_SEARCH_H_ 头文件保护结束 */
