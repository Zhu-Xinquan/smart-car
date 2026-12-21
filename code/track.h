/* track.h */

#ifndef CODE_TRACK_H_
#define CODE_TRACK_H_

#include "zf_common_headfile.h"
#include "search.h"

/* 环岛参数配置 */

/* 环岛偏置（按阶段分），**左右环岛共用一套**，方向在代码里给正负。
 * ★ 2026-10-28 起菜单允许填负值：负值 = 把**该阶段**偏置的方向反过来。
 *   例：L_RING 原本是 -rise，rise 填负数后实际变成右偏。 */
/* 偏置本体定义在 track.c；菜单存储布局保留原来的 7 项。 */
extern float ring_bias_detect;         /* detect 入口检测（L_DET / R_DET） */
extern float ring_bias_rise;           /* rise   回升阶段（L-RING / R-RING） */
extern float ring_bias_in;             /* in     环内（L_in / R_in） */
extern float ring_bias_found;          /* found  出环确认（LFOUND） */
extern float ring_bias_inif;           /* inif   IN 外侧拐点已见后的偏置 */
extern float ring_bias_inlost;         /* inlost 拐点补线阶段内侧边界丢失时的追加量 */
extern float ring_bias_riselost;       /* riselst L-RING 且左边界丢了
                                        *        —— 在 rise 上再减的追加量 */
extern volatile int w;   /* 前瞻行真实双边界宽度（-1 = 无真实双边） */
extern uint8 right_lost_flag;
extern uint8 left_lost_flag;
/* 几何检测阈值 */
#define RING_RIGHT_STABLE_THRESH    0     // 右边界稳定阈值（像素）
#define RING_WIDTH_EXPAND_MIN       0     // 最小扩宽量（像素）
#define RING_PEAK_FALL_THRESH       0     // 左边界从峰值回落阈值（像素）
#define RING_EXIT_WIDTH_RESTORE     0     // 出环时宽度恢复判断阈值
/* 旧 gap 参数仅用于保持菜单存储布局兼容，不再参与入环判断。 */
extern float ring_entry_gap_max;

/* DETECT → RISE：不再涂黑边缘、不再爬尖点，改用前瞻行左右真实边界宽度。
 * 每帧在前瞻行这一行上按八邻域起点搜索的黑白跳变判据找左右边界，
 * 任一侧没有真实边界时宽度记 -1。
 * 切换顺序：-1 → 有真实双边 → 变窄 → 比本段最小值回升 ≥ RING_DETECT_WIDTH_RISE_MIN。
 * 回升达到门槛的**当帧只登记 pending**，下一帧才切 RISE；1~3 像素的回升当噪声忽略；
 * 保底（2026-11-24）：见过第一个 -1、且中间出现过有效双边，之后再检测到 -1
 * 也直接切 RISE（连续 -1 不算）；
 * 跳过前置条件（2026-11-26）：没从 -1 开头也行 —— 有效双边先变窄、
 * 再从最小值回升到门槛、之后变为 -1 也直接切 RISE
 * （100 → 90 → 96 → -1 触发；100 → 90 → -1 不触发）；
 * 见 track.c 的 detect_width_pattern()。 */
#define RING_DETECT_WIDTH_RISE_MIN  5   /* 前瞻行宽度相对本段最小值的回升门槛（压缩像素） */

/* RISE → IN 的角度门槛（度，菜单 riang）：进入 RISE 时清零累计，
 * 净转角绝对值达到门槛的当帧只登记 pending，下一帧才切 IN，
 * 不再等待拐点或保护帧。 */
extern float ring_gyro_rise_angle;

/* 陀螺仪出环的角度门槛（度）—— 从 IN 状态首次确认外侧拐点时开始累计。
 * RISE 使用独立累计量；IN 首次确认外侧拐点之后一直累计出环角度，
 * 到门槛就切 EXIT_*_FOUND；判成 CROSS 则这一圈作废、清零。
 * ★ 2026-10-27 起这是 IN → FOUND 的主判据；2026-10-29 另加边界点数视觉出口
 *   （见下方 IN_FOUND_EDGE_COUNT）。
 * FOUND 控制外侧取原图/补点边界，内侧按逐行标定表向车道内偏移，
 * 不合成内侧边界。退出使用菜单 fhold（默认 25 帧）的见角 / 丢角机制。 */
extern float ring_gyro_exit_angle;
extern float  ring_gyro_angle_deg;
/* 量宽度时从起始行往上找的行数上限（行）。
* ★ 不能死认 SEARCH_START_ROW 那一行：八邻域的点表被 filter_lines()
 * 于是 left_line[103] / right_line[103] 永远是 -1，判据恒不成立。 */
#define RING_ENTRY_GAP_ROW_SPAN     2

/* RISE 接角边起点：左环为起始行中列 + 42，右环严格镜像。
 * 42 是固定的 94x60 处理像素，不使用 start_row_width，也不再缩放。 */
#define RING_RISE_START_OFFSET      42

/* FOUND 不再使用固定起点：外侧取原图/补点边界，内侧按逐行标定表
 * ring_track_width 推出（见 track_width_for_row 的 DETECT / FOUND 分支）。 */

/* IN 已见外侧拐点后丢角：原 188 像素口径的总宽 170，换算为压缩图像约 85 像素
 * （使用时再 /2，即中列两侧各约 42 像素）。 */
#define RING_IN_LOST_START_WIDTH  ((170 + IMAGE_SCALE / 2) / IMAGE_SCALE)

/* IN 补线远端锚点（屏幕边缘白段的 far_row）下降限幅（压缩图行/帧）。
 * 行号变大 = 锚点向车靠近 = 下降；行号变小 = 接到更远的白段 = 上升。
 * 远端白段消失或换段时，逐行扫描会一下子找到近得多的白段，补线远端点
 * 当帧就砸到近处；因此只限下降：上升当帧生效，下降每帧最多本值行。
 * 1 = 一帧只准往下走一行。 */
#define RING_IN_FAR_ROW_FALL_STEP   1

/* 补线宽度 —— 环岛按阶段取，普通循迹固定值 */

/* 置信度阈值 */
#define RING_CONF_ENTRY             3     // 入口确认帧数
#define RING_CONF_RISE_PEAK         4     // 峰值确认帧数
#define RING_CONF_PEAK_INSIDE       3     // 入环确认帧数
#define RING_CONF_EXIT_RIGHT        2     // 出环右边界确认帧数
#define RING_CONF_EXIT_DONE         5     // 出环完成确认帧数
/* RING_CONF_CROSS_EXIT 已删除（2026-09-19，随十字退出机制一起走的） */

/* IN → FOUND 的视觉补充出口（2026-10-29 加）：
 * 外侧拐点确认后，对侧（外侧）边界点数先归 0、再恢复到本值以上，直接切 FOUND，
 * 不必等陀螺仪角度。
 *   左环：LEFT_INSIDE 里 R_edge_count 从 0 → > IN_FOUND_EDGE_COUNT，
 *         切 EXIT_LEFT_FOUND；
 *   右环镜像：RIGHT_INSIDE 里 L_edge_count 从 0 → > IN_FOUND_EDGE_COUNT，
 *         切 EXIT_RIGHT_FOUND。
 * ★ 计数是压缩图点表口径（原始 L_edge_count / R_edge_count，含补点）：
 *   一条普通完整边约 48 点，环外沿横段多时会明显更长；90 为当前需求值，
 *   若 94x60 下一直达不到，可按实车日志调低。 */
#define IN_FOUND_EDGE_COUNT  45

/* IN 出口连续确认帧数。左环看右边界、右环看左边界。外角的近远臂和
 * 环内侧白区都符合出口几何才计数，丢失或不合格清零，跳点重新计数。
 * 达到本值当帧启动出环角度积分，下一帧锁存补线、偏置和 inkp。 */
#define IN_OUTER_CORNER_CONFIRM_FRAMES  2
/* 常规确认未通过时，连续检出外侧拐点达此帧数立即补线并起算角度。 */
#define IN_OUTER_CORNER_FALLBACK_FRAMES 10

/* FOUND → NORMAL：fhold 结束后才搜角。角点到达前瞻窗近端后，
 * 连续多帧实测双边可接管才提前退出。未见角时点数只作辅助条件。
 * 角点正常离开画面另用连续丢失确认。所有距离为 94×60 处理像素。 */
#define FOUND_EXIT_REAL_COUNT       35
#define FOUND_EXIT_STABLE_FRAMES     5
#define FOUND_EXIT_LOST_FRAMES       5
#define FOUND_EXIT_NEAR_ROWS         4  /* 窗口近端再确认 4 行，排除刚露头的内侧角 */
#define FOUND_EXIT_WIDTH_TOL         6
#define FOUND_EXIT_BEND_TOL         12  /* 保护期内已驶过目标时，弯道投影较宽 */
#define FOUND_EXIT_MAX_STEP          3
#define FOUND_EXIT_WIDTH_STEP        4

/* ENTRY_LEFT_DETECT 逃生口之一：右边界"真的丢了"的确认帧数（2026-09-26 加）。
 * 所以这里给的是"连续丢失的帧数"，单帧抖动（丢一帧马上又回来）不会触发。
 * 为什么不能用裸的 !right_ok：进环岛时右边界是一条连续直线，但在环岛口那几帧 */
#define RING_CONF_DETECT_RIGHT_LOST 5     // 入口检测里右边界持续丢失的确认帧数

/* 环岛入口：环岛拐点（fold）所在边的**另一侧**必须是真实边线（2026-10-31 加）。
 * 用 search_virtual_edge_count() 现数该侧 flag==2 的屏幕边缘占位补点：
 * 补点数 >= 本值说明对侧大半是补出来的，不能算"外侧正常"，本帧不允许进 DETECT。
 *   左环：看右边界；右环：看左边界。 */
#define RING_OTHER_FILL_MAX  18

/* 环岛入口 DETECT 的拐点边点数上限（2026-11-06 加）。
 * 拐点（fold）所在那条边界本帧的原始点数必须 <= 本值，才允许 NORMAL → DETECT：
 *   左环拐点在左边界 → 查 L_edge_count；右环拐点在右边界 → 查 R_edge_count。
 * 计数口径与同一条入口判据里的 R_edge_count / L_edge_count 一致：原始点表
 * （含 flag==2 补点，只数 search 本帧写进 L_edge/R_edge 的点）。
 * 点数超过本值说明该侧边界绕行过长（多为十字 / 普通弯道拼出来的假钩头，
 * 或钩头后面还接了很长一段轮廓），本帧不进 DETECT，交给下面的十字判据。 */
#define RING_DETECT_FOLD_EDGE_MAX  80

/* DETECT 入场静默帧数 —— 2026-10-29 取消，置 0。
 * 置 0 后 track_in_detect_hold() 恒为假：进入 DETECT 的第一帧起就按入口检测
 * 逻辑走（单边循线、detect 偏置、补线、DETECT → RISE 判据立即开始评估；
 * 判据成立后切换下一帧生效），不再有"先按 NORMAL 双边循线若干帧"的观察窗口。
 * 需要恢复静默期时把这里改回非 0 即可（原值 3，50 fps 下 60 ms），
 * 相关分支都还在：
 *   - 静默期内不加 detect 偏置、track_in_ring = 0，基速 / PD / 时间滤波都回正常；
 *   - phase1 用 SEARCH_MODE_MIDDLE，不切单边模式（DETECT 已无第二遍搜线）；
 *   - 不补线，宽度用普通全宽 2 * half_track_width；
 *   - search.c 里 NORMAL 专属的"起点丢边重找"和偏差窗口回退也照走。 */
#define RING_DETECT_HOLD_FRAMES     0

/* DETECT 点数判据（2026-11-16 起停用）。
 * DETECT 已改为单边单遍搜线，且不再从 DETECT 切 CROSS；环岛/十字的区分
 * 全部在 NORMAL 入口用"另一侧整条边无拐点"完成，因此不再存在
 * "phase1 MIDDLE 与 phase2 follow 侧单边同时为低"的点数证据。
 * 下面的阈值/确认帧数仅保留宏定义，代码中已无引用。 */
#define DETECT_EDGE_CNT_MAX             40
#define DETECT_EDGE_CNT_CONFIRM_FRAMES  2

/* 单近角十字：对侧连续达到此数的真实行，视作边界仍完整。
 * 一行内的横爬点和屏幕占位点不增加行数。 */
#define CROSS_SINGLE_OTHER_MIN_ROWS   25
/* 超时保护（帧数） */
#define RING_TIMEOUT_DETECT        50     // 入口检测超时
#define RING_TIMEOUT_PEAK          60     // 峰值阶段超时（未接线）
#define RING_TIMEOUT_INSIDE       500     // 环岛内部超时（未接线）
#define RING_TIMEOUT_EXIT_WAIT     50     // 出环等待超时（未接线）
#define RING_TIMEOUT_EXIT_FOUND    50     // 出环确认超时（未接线）
/* RING_TIMEOUT_CROSS 已删除（2026-09-19，随十字退出机制一起走的） */

/* 偏差时间滤波（一阶低通 / IIR，2026-09-28 加） */

/* 偏差时间滤波的系数（上一帧占比，单位 %）。
* 95 = 几乎不动 */
extern float dev_filter_last_pct;

/* 拐点检测参数 */
/* 环岛钩头还允许远段严格水平退回：连续最短窗口、横向至少 STEP 像素、
 * 远段所有采样点必须同行；对侧同样严格水平退回时排除共同转弯。
 * 非水平远段仍按象限判定，向下退回一行也可构成环岛回折。 */
#define CORNER_VECTOR_STEP       3
/* IN 阶段（LEFT_INSIDE / RIGHT_INSIDE）的拐点检测向量步长（2026-11-22）：
 * 比通用 4 更短，配合取消对侧反证，让 IN 更早、更容易检出外侧角。
 * 只影响 IN 的通用拐点检测；RISE 用 CORNER_VECTOR_STEP_RISE，
 * 其余状态仍用 CORNER_VECTOR_STEP。
 * ★ 误判变多时先改回 3，再不行改回 4。 */
#define CORNER_VECTOR_STEP_IN    3
/* RISE 阶段**用于补线**的拐点检测向量步长（search.c 的 RISE_CORNER_STEP）：
 * 与通用拐点检测步长分开，只影响 RISE 找目标拐点 / 补出接角线。
 * ★ 近端与远端向量共用这一个步长，两端始终等长。
 * ★ 2026-11-14：5 → 7。加大 RISE 拐点检测的步长：近端横臂和远端象限
 *   都要连续更长的一段才成立，压掉短噪声 / 锯齿造成的误判，避免补线接错位置。
 *   RISE → IN 已改用独立累计转角；很小或很靠图像顶部的真拐点
 *   可能晚 1~2 帧检出；若实车出现漏判，先回 6 试。 */
#define CORNER_VECTOR_STEP_RISE  6
#define CORNER_VECTOR_MIN_PTS    0
/* 拐点检测最远行（middle 行必须 >= 它）= 前瞻行 - CORNER_DETECT_AHEAD_ROWS。
 * 2026-10-29 改：检测窗放宽到**从边界点最近端（搜索起始行、图像底部方向）
 *   到前瞻行上方 15 行**，整段都能检到拐点（压缩图行，1 行 = 原图 2 行）。
 * 前瞻行由菜单 normal 子页的 devrow 现算（固定基准 51 - devrow/2，默认 41），所以：
 *   默认最远行 = 41 - 15 = 26；最近端就是 SEARCH_START_ROW，
 *   再往下的几行本来就不参与搜线（避开镜头底部畸变），不受本参数影响。
 * IN 已确认的外侧拐点继续检测到 Boundary_search_end，不因移出前瞻窗判消失；
 * 首次见角、IN 内侧及其他状态用本行窗。
 * devrow 改大/改小，拐点检测窗口会自动跟着走。
 * 调大 = 允许更远的拐点（窗口更大，远端噪声 / 透视压缩更容易误判）；
 * 调小 = 只看更近的拐点。 */
#define CORNER_DETECT_AHEAD_ROWS  8/* 状态枚举（保持兼容） */
typedef enum
{
    TRACK_STATE_NORMAL,              // 正常循迹
    TRACK_STATE_ENTRY_LEFT_DETECT,   // 检测到环岛入口（左边界丢失，右边界稳定）
    TRACK_STATE_ENTRY_RIGHT_DETECT,  // 检测到环岛入口（左边界丢失，右边界稳定）
    TRACK_STATE_ENTRY_LEFT_RISE,     // 左边界回升/外扩阶段
    TRACK_STATE_ENTRY_RIGHT_RISE,    // 右边界回升/外扩阶段
    TRACK_STATE_LEFT_INSIDE,         // 环岛内部
    TRACK_STATE_RIGHT_INSIDE,        // 环岛内部
    TRACK_STATE_EXIT_RIGHT_FOUND,    // 右环出环，稳定接管或确认丢角后回 NORMAL
    TRACK_STATE_EXIT_LEFT_FOUND,     // 左环出环，稳定接管或确认丢角后回 NORMAL
    TRACK_STATE_CROSS                // 十字路口直通状态
} TrackState_t;

/* CPU1 完帧后供 CPU0 控制读取。保持必须以实际应用过的同侧 CORNER 帧为前提。 */
typedef enum
{
    TRACK_RISE_STEER_NONE,
    TRACK_RISE_STEER_CORNER,
    TRACK_RISE_STEER_HOLD
} TrackRiseSteer_t;
extern volatile TrackRiseSteer_t track_rise_steer;

/* 外部变量 */
extern float deviation;          /* 中线偏差（188 口径，正 = 中线偏右），含环岛偏置；对外一位小数 */

/* 本帧实际加入的偏置分量：NORMAL / CROSS 为0，环岛按阶段取值。 */
extern float deviation_bias;
/* 起始处理行（SEARCH_START_ROW = 51）上左右边界的实时压缩像素间距。
 * 目前只供屏幕诊断；RISE 接角边起点已改为固定 RING_RISE_START_OFFSET。 */
extern vint16 start_row_width;
/* DETECT → RISE 用的前瞻行边界记录（2026-10-29 加）：
 * 每帧在前瞻行这一行上按起点搜索判据取一对真实左右边界，
 * 任一侧没有真实边界时三项都置 -1。 */
extern vint16 detect_dev_left_col;   /* 左边界列 */
extern vint16 detect_dev_right_col;  /* 右边界列 */
extern vint16 detect_dev_width;      /* 右-左宽度（压缩像素） */

/* track_in_ring — 本帧是不是环岛状态（2026-09-27 加）
 * 但**必须有确定的值**，不能让它在第一帧随机决定用哪套。 */
extern uint8 track_in_ring;

/* IMAGE_W/IMAGE_H/IMAGE_SCALE are defined centrally in search.h. */
extern uint8 gray_img[IMAGE_H][IMAGE_W];
extern uint8 binary_img[IMAGE_H][IMAGE_W];
/* ★ 双核：这几个都是**跨核**的，类型见各自的注释。 */
extern volatile TrackState_t track_state;
extern vuint8 left_ok;
extern vuint8 right_ok;
extern vuint8 left_follow_mode;  /* IN 常规确认后下一帧锁存，保底触发时当帧锁存。
                                  控制补线、偏置与 inkp。两种路径均在确认当帧起算角度。 */

/* 双核整帧交接：CPU0 发布完整图像帧；CPU1 完成图像/赛道处理后发布 done；
 * CPU0 完成控制、显示与遥测消费后发布 ack，之后才允许下一帧开始。 */
typedef struct
{
    volatile uint32 req_seq;        /* CPU0→CPU1：待处理的完整帧序号 */
    volatile uint32 done_seq;       /* CPU1→CPU0：trackline 完成序号 */
    volatile uint32 ack_seq;        /* CPU0→CPU1：控制/显示/遥测消费完成序号 */
    volatile uint8  cpu1_up;        /* CPU1 已到达启动屏障 */
    volatile uint32 cpu1_ticks;     /* CPU1 服务循环心跳 */
    volatile uint32 frame_count;    /* CPU1 完成的完整图像帧数 */
    volatile uint32 image_time_us;  /* CPU1 完成一帧图像/赛道处理耗时，单位 us */
    volatile int32  gyro_y_angle100; /* 坡道判据使用的局部 Y 轴角 ×100（0.01°） */
    volatile float  gyro_y_delta_deg; /* 本帧有效俯仰增量，供长直道独立累计 */
} ipc_t;

extern ipc_t ipc;

/* 函数声明 */
void trackline(void);
const char* get_track_state_name(void);
/* 当前状态的赛道全宽（像素）：DETECT / FOUND 查标定表；NORMAL / CROSS 用普通宽度。
 * RISE 用固定半宽 38 推出的环道全宽（76）；IN 2026-11-16 起改为双边寻线，
 * 中线不再消费这个固定环道宽，分支仅为函数契约保留。
 * FOUND 只取该全宽的一半生成中线，不合成内侧。 */
int16 track_width_for_row(int16 row);
/* 不随状态变化的逐行标定全宽，输入和输出均为处理图像坐标。 */
int16 calibrated_ring_width(int16 row);
/* IN / FOUND 均双边搜线。RISE 仍是环侧单边寻线 + 接角合成线，
 * 不经过本函数的逐行修边。
 * 逐行修边接口仅处理 IN，返回位掩码 1=左、2=右、3=双边：
 *   · 外侧拐点本帧仍可见：近端接拐点，远端接屏幕边缘白段的 far_row，
 *     只补外侧（返回 1 / 2）；内侧保留到 far_row，两侧都不向远点上方延伸；
 *   · 拐点消失：内侧接屏幕边缘、外侧从起始行中列连到屏幕角（返回 3）。
 * FOUND 在 search.c 用外侧原图/补点边界 + 逐行标定宽度推中线，不用 IN 端点。 */
uint8 track_ring_dual_edges(void);
uint8 track_repair_ring_bounds(int16 *left, int16 *right);

/* 本帧是不是 DETECT 的入场静默期（静默期内按 NORMAL 双边循线，只压住
 * DETECT → RISE；见上面 RING_DETECT_HOLD_FRAMES）。状态必须是 ENTRY_*_DETECT 且
 * 静默帧数还没走完。★ 2026-10-29 起静默帧数 = 0，本函数恒返回 0。 */
uint8 track_in_detect_hold(void);
/* FOUND 的出环搜角保护期；fhold=0 时不跳过搜角。 */
uint8 track_in_found_hold(void);

/* CPU1 完整图像处理服务循环 —— 由 user/cpu1_main.c 调用，不返回。 */
void track_cpu1_service(void);
uint32 track_frame_request(void);
void track_frame_release(uint32 seq);

/* CPU0 在已确认完成的帧上绘制调试图像；仅 CPU0 调用。 */
void track_draw_result(void);
/* 图像区叠加层：输出目标由本帧 track_draw_result() 设定，仅 CPU0。 */
void track_draw_point(uint16 x, uint16 y, uint16 color);
void track_draw_image_row(uint16 y, uint16 color);

/* 新发车分别设置十字和环岛次数（左右环共用，进入 IN 扣一次），负数不限，0 禁止。 */
void track_begin_run(int16 cross_limit, int16 ring_limit);
/* 把循线状态机拉回 NORMAL，保留本轮剩余十字和环岛次数。 */
void track_reset(void);

/* 陀螺仪辅助出环（IMU660RA，2026-10-15 加） */
void ring_gyro_init(void);       /* all_init()：imu660ra_init() + 静止零偏标定（车必须静止） */
void ring_gyro_calibrate(void);  /* 再取一次零偏 —— track_reset() 里调（发车 / 放行那一刻，车停着） */
uint16 ring_gyro_angle(void);    /* 整度读数：RISE 显示入环转角绝对值，其余显示 IN 出环累计角度 */
uint8 ring_gyro_fallback(void);  /* 1 = 陀螺仪这一圈没在干活（跑车页显示 VIS，不是 ang）——
                                  * 含"自检没过（没插 IMU）"和"本圈回退"两种 */
uint8 track_read_gyro_z(float *rate); /* 读取已扣零偏的 Z 轴角速度（°/s） */
extern float gyro_angle_y_deg;   /* Y 轴局部角（度）：待机取最近 120 ms 净变化，
                                  * 坡道锁定时固定参考点，退锁清零。IN / FOUND 冻结。 */
extern float *track_raw_deviation(void);
/* 唯一的拐点检测函数
 * right_fold_flag / cross_corner_flag 供状态机使用，必须在补线之前调用） */
void detect_corner_by_edge(void);

#endif /* CODE_TRACK_H_ 头文件保护结束 */


