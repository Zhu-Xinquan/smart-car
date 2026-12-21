/* stop.h
 * 斑马线的横条会让八邻域在边线上"拐"出去、误判成十字，而本工程的 CROSS
* 上面那道抑制只管得住"本帧判到斑马线"的帧，条纹一出视野就失效；这条兜底接 */

#ifndef CODE_STOP_H_
#define CODE_STOP_H_

#include "zf_common_headfile.h"

/* 图像标定参数使用压缩后的 94x60 坐标。 */

/* 扫描列范围（含两端）。
 * 让开它就基本只扫赛道内部（STOP_X_MAX - 2 同时保证 col+2 不越界）。 */
#define STOP_X_MIN          15
#define STOP_X_MAX          79

/* 扫描行范围（含两端）：最下一行 ~ STOP_Y_TOP，只扫近处（默认最下 25 行）。
 * ★ 调小 STOP_Y_TOP（往上多扫）→ 判得更早、停得更远；调大 → 停得更贴近斑马线。 */
#define STOP_Y_BOTTOM       (IMAGE_H - 1)
#define STOP_Y_TOP          47

/* 一行的斑马线判据：「黑 → 白白」跳变点数 jump 满足 */
#define STOP_JUMP_MIN       4
#define STOP_JUMP_MAX       11

/* 整帧的斑马线判据：判成斑马线的行数 rows 满足 */
#define STOP_ROW_MIN        2
#define STOP_ROW_MAX        15

/* 连续判到 STOP_CONFIRM_FRAMES 帧才认（防抖：别让一帧噪声就去刹车）。 */
#define STOP_CONFIRM_FRAMES 1
/* 连续 STOP_CLEAR_FRAMES 帧没判到，才算"已经离开这条斑马线"（按条计数用）。 */
#define STOP_CLEAR_FRAMES   5

/* BOX 页 zstop 指定停车条数，发车线为第 1 条。
 * 斑马线停车先反拖 STOP_BRAKE_FRAMES 帧，反拖结束直接停稳（PARKED），
 * 不再自动进入盲盒 —— 按键盲盒只在菜单 BOX 页的 mtest 项触发。
 * 斑马线停车（STOP_REASON_ZEBRA）的反拖占空比 = 菜单左右轮基速分别取负
 * （-menu_get_left_base_speed() / -menu_get_right_base_speed()），
 * 和对应轮的行驶基速共用同一个值，改 lspeed / rspeed 制动强度自动跟着变；
 * 出界等其它停车原因仍用 STOP_BRAKE_DUTY。 */
#define STOP_BRAKE_FRAMES   25
#define STOP_BRAKE_DUTY     (-3000)

/* 出界保护（2026-10-28 按 22_Smart_Car_Code-main 的 Out_Of_Track_Detect() 重做）
 * 判据：图像最下面 STOP_OOB_ROWS 行（3 行 × 94 列 = 282 像素）里，
 *       黑像素数 > STOP_OOB_BLACK_PIXELS（275，保持原始1100/1128比例）算出界证据。
 *       · 黑 = BLACK(0) = 边线/背景，白 = WHITE(255) = 赛道面（与 search.h 同口径）；
 *       · 22 原版是 count>1100、连续 n>3 帧（= 第 4 帧）才置位；
 *         本工程用 STOP_OOB_CONFIRM_FRAMES=4 走同一套确认。
 * ★ 22 的 out_of_track_flag 是粘滞的，一旦置位只能菜单清；本工程仍走
 *   stop_update() 的 BRAKE/PARKED + stop_release() 放行，检测层只负责
 *   每帧给 stop_oob_flag，是否停车由状态机决定。 */
#define STOP_OOB_ROWS             3
#define STOP_OOB_BLACK_PIXELS     275
#define STOP_OOB_CONFIRM_FRAMES   4

/* 判断出界时用的二值图口径 —— 和 search.h 的 WHITE / BLACK 同一套。 */
#define STOP_OOB_BLACK(r, c)    (image_use[(r)][(c)] == BLACK)

/* 「黑点 / 白点」判据：白 = 赛道面（平坦区域），黑 = 边线/条纹/背景
 * 与 search.h 的 WHITE / BLACK 同一套口径（读的就是同一张二值图 image_use）。 */
#define STOP_WHITE(r, c)    (image_use[(r)][(c)] == WHITE)
#define STOP_BLACK(r, c)    (image_use[(r)][(c)] == BLACK)

/* 状态与接口 */
typedef enum
{
    STOP_STATE_RUN = 0,     /* 正常循迹：每帧查斑马线 / 出界等停车条件 */
    STOP_STATE_BRAKE,       /* 已有停车条件触发：反拖制动中（STOP_BRAKE_FRAMES 帧） */
    STOP_STATE_PARKED,      /* 停稳：电机恒 0，屏幕停在 PARK 页 */
    STOP_STATE_BOX          /* 菜单触发的按键盲盒：KEY_1 控制停 / 正转，KEY_2 反转，F5 退出回菜单 */
} StopState_t;

/* 盲盒按键任务的两轮输出状态。 */
typedef enum
{
    STOP_BOX_STATE_STOP = 0,    /* 停住，等待按键 */
    STOP_BOX_STATE_FORWARD,     /* 两轮正转 */
    STOP_BOX_STATE_REVERSE      /* 两轮反转 */
} StopBoxState_t;

extern volatile StopState_t stop_state;

/* 已经**跑过去**的斑马线条数（离开视野才 +1），屏幕读数 n */
extern uint8 stop_zebra_count;
/* 菜单发车后直到首条斑马线离线首帧结束，CPU1 只走 NORMAL。 */
extern volatile uint8 stop_launch_locked;
void stop_begin_run(void);
/* 本帧扫描结果：判成斑马线的行数（屏幕读数 r）*/
extern int16 stop_zebra_rows;
/* 本帧斑马线带的最上一行 / 最下一行（-1 = 本帧没有），屏幕画青色横线用 */
extern int16 stop_zebra_row_top;
extern int16 stop_zebra_row_bottom;
/* 本帧扫过的行里最大的跳变点数（屏幕读数 j，标定用）*/
extern int16 stop_jump_max;
/* 本帧是否判到斑马线（1 = 是）：强制 NORMAL、零偏差并按菜单 lspeed / rspeed 直行；
 * stop_update() 的制动 / 停车仍优先于行驶输出。 */
extern volatile uint8 stop_zebra_flag;

/* 本帧出界判据是否命中（1 = 是）：最下面 STOP_OOB_ROWS 行的黑像素
 * 超过 STOP_OOB_BLACK_PIXELS。连续 STOP_OOB_CONFIRM_FRAMES 帧命中才刹车。 */
extern uint8 stop_oob_flag;
/* 本帧最下面 STOP_OOB_ROWS 行里数到的黑像素个数（标定阈值用，最大 1128）。 */
extern int16 stop_oob_black_pixels;

/* ==================== 停车原因 / 统一停车入口 ==================== */
/* 本次停车的原因：PARK 页显示 + stop_release() 放行时的记账用
 * （斑马线停的要标记"当前这条已处理"，出界和其它原因不需要）。
 * ★ 以后新增停车条件时在枚举末尾追加；不要改前面已有的值。 */
typedef enum
{
    STOP_REASON_NONE = 0,   /* 没在停车 */
    STOP_REASON_ZEBRA,      /* 斑马线 */
    STOP_REASON_OOB,        /* 出界保护 */
    STOP_REASON_OTHER       /* 其它自定义条件（以后用） */
} StopReason_t;

extern volatile StopReason_t stop_reason;

/* stop_request — **所有停车条件的唯一停车出口**。
 * 返回 1 表示受理，0 表示忽略重复请求。斑马线停车反拖结束后直接进入
 * STOP_STATE_PARKED；按键盲盒（STOP_STATE_BOX）由菜单触发，期间忽略出界和重复请求。
 * ★ 以后加"某条件成立就停车"：在条件成立处调用
 *   stop_request(STOP_REASON_XXX) 即可，不要再直接改 stop_state / brake_cnt，
 *   也不要自己写电机。例：if (my_condition) stop_request(STOP_REASON_OTHER);
 * ★ 内建的斑马线、出界判据在 stop_update() 里确认后也是调用它。
 * ★ 本函数不检查放行后的重新武装（stop_armed）：那是 stop_update() 对内建
 *   判据的防抖。新条件若也需要"放行后先连续干净若干帧才能再停"，请在调用处
 *   自行计数后再调用。
 * ★ 如果条件是在 CPU1（trackline）里判的，建议先把条件发布成 volatile 标志，
 *   由 CPU0 的 stop_update() 调用本函数，避免跨核直接操作电机。 */
uint8 stop_request(StopReason_t reason);

/* 当前停车原因的文字（PARK 页显示用）。 */
const char *stop_reason_name(void);

/* 每帧扫一次二值图，判本帧有没有斑马线。★ 必须排在 binarize_image() 之后 */
void stop_scan(void);

/* 出界扫线：数图像最下面 STOP_OOB_ROWS 行的黑像素（按 22 的判据）。 */
void stop_scan_oob(void);

/* 放行：把停车状态机从 BRAKE / PARKED 拉回 RUN，让车继续跑。 */
void stop_release(void);

/* 停车状态机：每帧一次，负责斑马线/出界判据确认、放行后的重新武装，
 * 以及 BRAKE → PARKED 的逐帧推进。盲盒（STOP_STATE_BOX）由菜单触发，
 * 期间只按 KEY_1 / KEY_2 的按下事件切换两轮输出（停 / 正转 / 反转）。
 * 判据成立后统一调用 stop_request() 真正开始停车。
 * 返回 1 = 盲盒/制动中/已停 —— 此时 cpu0_main **不要**再调
 * diff_turn_control()（电机由本模块接管）；斑马线反拖期间舵机由
 * control.c 的 1ms 中断继续打舵。返回 0 = 正常跑，控制侧照旧。 */
uint8 stop_update(void);

/* 按键盲盒（只从菜单 BOX 页的 mtest 触发）：
 * stop_box_begin() 进入（两轮停、舵机回中，状态 STOP_STATE_BOX；返回 1 = 成功）；
 * stop_box_end() 退出（两轮停、回中，状态回 RUN；返回 1 = 确实退出）。 */
uint8 stop_box_begin(void);
uint8 stop_box_end(void);

/* 盲盒当前状态（STOP_BOX_STATE_*）和屏幕显示用的 6 字符状态名。 */
uint8 stop_box_state(void);
const char *stop_box_state_name(void);

/* 是否已经停稳（cpu0_main 用它决定要不要整段跳过 trackline()） */
uint8 stop_is_parked(void);

/* 是否正在斑马线反拖制动（BRAKE 且停车原因是 ZEBRA）：
 * 反拖期间仍保持正常循线 —— track.c 不清零偏差，control.c 只更新舵机，
 * 电机固定输出反拖占空比（不受舵机 / 差速影响）。 */
uint8 stop_zebra_braking(void);

/* 画斑马线带：把本帧斑马线带的最上/最下一行画成两条青色横线。 */
void stop_draw_zebra(void);

#endif /* CODE_STOP_H_ 头文件保护结束 */
