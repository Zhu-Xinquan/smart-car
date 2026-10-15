/* stop.h
 * 斑马线的横条会让八邻域在边线上"拐"出去、误判成十字，而本工程的 CROSS
* 上面那道抑制只管得住"本帧判到斑马线"的帧，条纹一出视野就失效；这条兜底接 */

#ifndef CODE_STOP_H_
#define CODE_STOP_H_

#include "zf_common_headfile.h"

/* 标定参数（原图 188x120 口径）—— 上车只改这一段 */

/* 扫描列范围（含两端）。
 * 让开它就基本只扫赛道内部（STOP_X_MAX - 2 同时保证 col+2 不越界）。 */
#define STOP_X_MIN          30
#define STOP_X_MAX          158

/* 扫描行范围（含两端）：最下一行 ~ STOP_Y_TOP，只扫近处（默认最下 25 行）。
 * ★ 调小 STOP_Y_TOP（往上多扫）→ 判得更早、停得更远；调大 → 停得更贴近斑马线。 */
#define STOP_Y_BOTTOM       (IMAGE_H - 1)
#define STOP_Y_TOP          95

/* 一行的斑马线判据：「黑 → 白白」跳变点数 jump 满足 */
#define STOP_JUMP_MIN       4
#define STOP_JUMP_MAX       11

/* 整帧的斑马线判据：判成斑马线的行数 rows 满足 */
#define STOP_ROW_MIN        4
#define STOP_ROW_MAX        30

/* 连续判到 STOP_CONFIRM_FRAMES 帧才认（防抖：别让一帧噪声就去刹车）。 */
#define STOP_CONFIRM_FRAMES 1
/* 连续 STOP_CLEAR_FRAMES 帧没判到，才算"已经离开这条斑马线"（按条计数用）。 */
#define STOP_CLEAR_FRAMES   5

/* 停在第几条斑马线： */
#define STOP_ZEBRA_TARGET   2

/* 停车动作（两段）：先反拖 STOP_BRAKE_FRAMES 帧、占空比 STOP_BRAKE_DUTY */
#define STOP_BRAKE_FRAMES   6
#define STOP_BRAKE_DUTY     (-800)

/* 出界保护（2026-09-25 加；2026-10-07 判据按参考工程重做；2026-10-11 加 10 帧确认）
 * ★★ 但**十字横线能骗过它**，而且那是结构性冲突、不是噪声问题 —— 见下面
* 两边一致的地方：只读二值图；都在补线/搜线**之前**扫 */

/* B 的近场窗口行数：锚点行往上共看这么多行（含锚点行本身，即 103 ~ 96）。 */
#define STOP_OOB_NEAR_ROWS       8

/* B 的中央窗口半宽：取正中 ± 这个数，默认 17 列（半宽 8）。 */
#define STOP_OOB_COL_HALF        8

/* B 的行门限：近场窗口里至少这么多行算"黑行"（锚点行必须是其中之一）。 */
#define STOP_OOB_BLACK_ROWS      7


#define STOP_OOB_CONFIRM_FRAMES  5

/* 判断出界时用的二值图口径 —— 和 search.h 的 WHITE / BLACK 同一套。 */
#define STOP_OOB_BLACK(r, c)    (image_use[(r)][(c)] == BLACK)

/* 「黑点 / 白点」判据：白 = 赛道面（平坦区域），黑 = 边线/条纹/背景
 * 与 search.h 的 WHITE / BLACK 同一套口径（读的就是同一张二值图 image_use）。 */
#define STOP_WHITE(r, c)    (image_use[(r)][(c)] == WHITE)
#define STOP_BLACK(r, c)    (image_use[(r)][(c)] == BLACK)

/* 状态与接口 */
typedef enum
{
    STOP_STATE_RUN = 0,     /* 正常循迹：每帧查斑马线 */
    STOP_STATE_BRAKE,       /* 已判到停车区：反拖制动中（STOP_BRAKE_FRAMES 帧） */
    STOP_STATE_PARKED       /* 停稳：电机恒 0，屏幕停在 PARK 页 */
} StopState_t;

extern StopState_t stop_state;

/* 已经**跑过去**的斑马线条数（离开视野才 +1），屏幕读数 n */
extern uint8 stop_zebra_count;
/* 本帧扫描结果：判成斑马线的行数（屏幕读数 r）*/
extern int16 stop_zebra_rows;
/* 本帧斑马线带的最上一行 / 最下一行（-1 = 本帧没有），屏幕画青色横线用 */
extern int16 stop_zebra_row_top;
extern int16 stop_zebra_row_bottom;
/* 本帧扫过的行里最大的跳变点数（屏幕读数 j，标定用）*/
extern int16 stop_jump_max;
/* 本帧是否判到斑马线（1 = 是）—— track.c 的十字抑制判据读它 */
extern uint8 stop_zebra_flag;

/* 本帧 A 判据是否命中（1 = 是）：锚点行全宽全黑。 */
extern uint8 stop_oob_flag;
/* 本帧 B 判据是否命中（1 = 是）：近场中央多行黑。
 * ★ 和 A 走的是同一道确认，见 stop_update()。 */
extern uint8 stop_oob_near_flag;
/* 本帧近场窗口里被判成"黑行"的行数
 * 标定 STOP_OOB_BLACK_ROWS 用） */
extern int16 stop_oob_rows_black;

/* 这次停车是被谁引起的：1 = 出界，0 = 斑马线。 */
extern uint8 stop_reason_oob;

/* 每帧扫一次二值图，判本帧有没有斑马线。★ 必须排在 binarize_image() 之后 */
void stop_scan(void);

/* 出界扫线：判本帧车头底下那一片（起始行正中小窗口）是不是全黑。 */
void stop_scan_oob(void);

/* 放行：把停车状态机从 BRAKE / PARKED 拉回 RUN，让车继续跑。 */
void stop_release(void);

/* 停车状态机：每帧一次。返回 1 = 制动中/已停 —— 此时 cpu0_main **不要**再调
 * diff_turn_control()，电机由本模块接管；返回 0 = 正常跑，控制侧照旧。 */
uint8 stop_update(void);

/* 是否已经停稳（cpu0_main 用它决定要不要整段跳过 trackline()） */
uint8 stop_is_parked(void);

/* 画斑马线带：把本帧斑马线带的最上/最下一行画成两条青色横线。 */
void stop_draw_zebra(void);

#endif /* CODE_STOP_H_ 头文件保护结束 */
