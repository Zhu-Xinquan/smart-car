/* track.h */

#ifndef CODE_TRACK_H_
#define CODE_TRACK_H_

#include "zf_common_headfile.h"
#include "search.h"

/* 环岛参数配置 */

/* 环岛偏置 —— 6 条（按阶段分），**左右环岛共用一套**，方向在代码里给正负
 * 所以菜单里填的永远是"偏多少"（幅值，非负），不是"往哪偏"。 */
/* 7 个偏置本体（定义在 track.c；菜单那张调参表直接指向它们）。 */
extern float ring_bias_detect;         /* detect 入口检测（L_DET / R_DET） */
extern float ring_bias_rise;           /* rise   回升阶段（L-RING / R-RING） */
extern float ring_bias_in;             /* in     环内（L_in / R_in） */
extern float ring_bias_found;          /* found  出环确认（LFOUND） */
extern float ring_bias_inif;           /* inif   L_in + left_follow_mode */
extern float ring_bias_inlost;         /* inlost L_in + left_follow_mode 且左边界丢了
                                        *        —— 在 inif 上再减的追加量 */
extern float ring_bias_riselost;       /* riselst L-RING 且左边界丢了
                                        *        —— 在 rise 上再减的追加量 */
extern uint8 right_lost_flag;
extern uint8 left_lost_flag;
/* 几何检测阈值 */
#define RING_RIGHT_STABLE_THRESH    0     // 右边界稳定阈值（像素）
#define RING_WIDTH_EXPAND_MIN       0     // 最小扩宽量（像素）
#define RING_PEAK_FALL_THRESH       0     // 左边界从峰值回落阈值（像素）
#define RING_EXIT_WIDTH_RESTORE     0     // 出环时宽度恢复判断阈值

/* 入环宽度判据（像素）—— ENTRY_LEFT_DETECT → ENTRY_LEFT_RISE 的第二道门限。
* 左边界"消失过又重新出现"只说明车头压到了口子上，还不能确定是环岛还是别
 * 调大到 128/129 看会不会提前误入环。 */
extern float ring_entry_gap_max;

/* 陀螺仪辅助出环的角度门槛（度）—— ENTRY_*_RISE 里累计到这个角度就**直接判出环找到** */
extern float ring_gyro_exit_angle;

/* 量宽度时从起始行往上找的行数上限（行）。
* ★ 不能死认 SEARCH_START_ROW 那一行：八邻域的点表被 filter_lines()
 * 于是 left_line[103] / right_line[103] 永远是 -1，判据恒不成立。 */
#define RING_ENTRY_GAP_ROW_SPAN     4

/* 补线宽度 —— 环岛按阶段取，普通循迹固定值 */

/* 置信度阈值 */
#define RING_CONF_ENTRY             3     // 入口确认帧数
#define RING_CONF_RISE_PEAK         4     // 峰值确认帧数
#define RING_CONF_PEAK_INSIDE       3     // 入环确认帧数
#define RING_CONF_EXIT_RIGHT        2     // 出环右边界确认帧数
#define RING_CONF_EXIT_DONE         5     // 出环完成确认帧数
/* RING_CONF_CROSS_EXIT 已删除（2026-09-19，随十字退出机制一起走的） */

/* ENTRY_LEFT_DETECT 逃生口之一：右边界"真的丢了"的确认帧数（2026-09-26 加）。
 * 所以这里给的是"连续丢失的帧数"，单帧抖动（丢一帧马上又回来）不会触发。
 * 为什么不能用裸的 !right_ok：进环岛时右边界是一条连续直线，但在环岛口那几帧 */
#define RING_CONF_DETECT_RIGHT_LOST 5     // 入口检测里右边界持续丢失的确认帧数

/* 十字判定阈值 */
#define CROSS_OTHER_EDGE_MAX        60    // 单边拐点时另一侧循线点数的上限
#define CROSS_OTHER_EDGE_MIN        0    // 单边拐点时另一侧循线点数的上限
/* 超时保护（帧数） */
#define RING_TIMEOUT_DETECT        50     // 入口检测超时
#define RING_TIMEOUT_RISE         200     // 左边界回升超时（未接线，RISE 里用的是下面 RING_TIMEOUT_RISE_FRAMES）
#define RING_TIMEOUT_PEAK          60     // 峰值阶段超时（未接线）
#define RING_TIMEOUT_INSIDE       500     // 环岛内部超时（未接线）
#define RING_TIMEOUT_EXIT_WAIT     50     // 出环等待超时（未接线）
#define RING_TIMEOUT_EXIT_FOUND    50     // 出环确认超时（未接线）
/* RING_TIMEOUT_CROSS 已删除（2026-09-19，随十字退出机制一起走的） */

/* RISE 阶段的超时保护（帧数）—— 2026-10-15 从 track.c 里写死的 210 提上来。 */
#define RING_TIMEOUT_RISE_FRAMES     210  // RISE 超时（传感器不可用时用这条）
#define RING_TIMEOUT_RISE_GYRO       400  // RISE 超时（陀螺仪参与时放宽，约 8s）

/* DETECT 入场静默帧数（2026-10-14 加）
 * ★ 为什么要它：NORMAL 里那条入场判据（左右拐点）是**单帧**口径，误判时车会
 * 再表态 —— 误判就自然滑过去，真环岛也只是晚三帧进流程。 */
#define RING_DETECT_HOLD_FRAMES     2

/* 十字重入锁存（帧数）
 * 出 CROSS 之后压住这么多帧不许再进 CROSS（track.c 的 cross_reentry_lock）。
 * 起始行永远有双边 → cross_flag 永远立不起来 → cross_break_flag 永远等不到 */
#define CROSS_REENTRY_LOCK_FRAMES  20

/* 偏差时间滤波（一阶低通 / IIR，2026-09-28 加） */

/* 偏差时间滤波的系数（上一帧占比，单位 %）。
* 95 = 几乎不动 */
extern float dev_filter_last_pct;

/* 拐点检测参数 */
#define CORNER_VECTOR_STEP       3
#define CORNER_VECTOR_MIN_PTS    0

/* 状态枚举（保持兼容） */
typedef enum
{
    TRACK_STATE_NORMAL,              // 正常循迹
    TRACK_STATE_ENTRY_LEFT_DETECT,   // 检测到环岛入口（左边界丢失，右边界稳定）
    TRACK_STATE_ENTRY_RIGHT_DETECT,  // 检测到环岛入口（左边界丢失，右边界稳定）
    TRACK_STATE_ENTRY_LEFT_RISE,     // 左边界回升/外扩阶段
    TRACK_STATE_ENTRY_RIGHT_RISE,    // 右边界回升/外扩阶段
    TRACK_STATE_LEFT_INSIDE,         // 环岛内部
    TRACK_STATE_RIGHT_INSIDE,        // 环岛内部
    TRACK_STATE_EXIT_RIGHT_FOUND,    // 出环右边界已找到
    TRACK_STATE_EXIT_LEFT_FOUND,     // 出环左边界已找到
    TRACK_STATE_CROSS                // 十字路口直通状态
} TrackState_t;

/* 外部变量 */
extern int16 deviation;          /* 中线偏差（188 口径，正 = 中线偏右），**含环岛偏置** */

/* 本帧原始偏置分量：NORMAL / CROSS为0，环岛按阶段取值。 */
extern int16 deviation_bias;

/* 本帧 rise / in 的方向钳位（trackline() 第 6.2 步）落在哪个环岛方向
* +1 = 右环岛（本帧偏差被置 0，不许往左打）
* -1 = 左环岛（被置 0，不许往右打） */
extern int8 dev_clamp_dir;
/* 起始行（离车最近那行，SEARCH_START_ROW = 103）上左右边界的**实时**间距 */
extern vint16 start_row_width;

/* track_in_ring — 本帧是不是环岛状态（2026-09-27 加）
 * 但**必须有确定的值**，不能让它在第一帧随机决定用哪套。 */
extern uint8 track_in_ring;

extern uint8 binary_img[MT9V03X_H][MT9V03X_W];
/* ★ 双核：这几个都是**跨核**的，类型见各自的注释。 */
extern volatile TrackState_t track_state;
extern vuint8 left_ok;
extern vuint8 right_ok;
extern vuint8 left_follow_mode;

/* 双核分工与核间协议（2026-09-29）
 * 没有双缓冲、不排帧、不引入额外帧延迟（两核永远处理同一帧）。 */

/* ★ 调试/分步验证开关，**平时必须是 1**。 */
#define TRACK_CPU1_ENABLE           1

#define IPC_CMD_PHASE1              1u      /* CPU0→CPU1：二值化 + 第一遍搜线 + 拐点#1 */
#define IPC_CMD_PHASE2              2u      /* CPU0→CPU1：第二遍搜线 + 拐点#2 */
#define IPC_SEARCH_NONE             0xFFu   /* PHASE2 的空操作哨兵（CROSS 帧用；
                                             * 仍然照发，保持"一问一答"恒等式） */

/* 核间协议寄存器。
 * 重复的、过期的 ack 永远不会被误认成当前这一条。 */
typedef struct
{
    volatile uint32 req_seq;        /* CPU0→CPU1：命令序号，单调递增 1,2,3,… */
    volatile uint8  req_cmd;        /* CPU0→CPU1：IPC_CMD_PHASE1 / PHASE2 */
    volatile uint8  req_mode;       /* CPU0→CPU1：PHASE2 用的 search_mode */
    volatile uint32 ack_seq;        /* CPU1→CPU0：刚做完的命令序号 */
    volatile uint8  ack_cmd;        /* CPU1→CPU0：刚做完的命令 */

    /* ---- 以下只给屏幕看，不参与任何逻辑 ---- */
    volatile uint8  cpu1_up;        /* CPU1 已就绪（进服务循环之前置 1） */
    volatile uint32 cpu1_ticks;     /* CPU1 自旋心跳：用来分辨"CPU1 慢"和"CPU1 死" */
    volatile uint32 phase1_cnt;     /* CPU1 做完的 phase1 次数 */
    volatile uint32 phase2_cnt;     /* CPU1 做完的 phase2 次数 */
    volatile uint32 err_seq;        /* CPU1：收到的序号不连续次数（应为 0） */
} ipc_t;

extern ipc_t ipc;

/* 函数声明 */
void trackline(void);
const char* get_track_state_name(void);
/* 当前状态的赛道全宽（像素）：环岛按行查表，NORMAL / CROSS 用固定宽度。 */
int16 track_width_for_row(int16 row);

/* 本帧是不是在 DETECT 的入场静默期里 */
uint8 track_in_detect_hold(void);

/* CPU1 的核间服务循环 —— 由 user/cpu1_main.c 的 core1_main() 调用，正常情况不返回。
 * ★ 只能在 CPU1 上调用；在 CPU0 上调它会和主循环抢同一批共享变量。 */
void track_cpu1_service(void);

/* 把循线状态机拉回 NORMAL（正常循迹）。 */
void track_reset(void);

/* 陀螺仪辅助出环（IMU660RA，2026-10-15 加） */
void ring_gyro_init(void);       /* all_init()：imu660ra_init() + 静止零偏标定（车必须静止） */
void ring_gyro_calibrate(void);  /* 再取一次零偏 —— track_reset() 里调（发车 / 放行那一刻，车停着） */
uint16 ring_gyro_angle(void);    /* 本次 RISE 已累计的角度（整度，跑车页 ang 读数） */
uint8 ring_gyro_fallback(void);  /* 1 = 陀螺仪这一圈没在干活（跑车页显示 VIS，不是 ang）——
                                  * 含"自检没过（没插 IMU）"和"本圈回退"两种 */
extern float ring_gyro_rate_dps; /* 本帧扣零偏后的 Z 轴角速度（°/s），**只给跑车页读数看** */

/* 唯一的拐点检测函数
 * right_fold_flag / cross_corner_flag 供状态机使用，必须在补线之前调用） */
void detect_corner_by_edge(void);

#endif /* CODE_TRACK_H_ 头文件保护结束 */


