/* control.h —— 差速转向（舵机 PD + 后轮差速），实现见 control.c */

#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_

#include "zf_common_headfile.h"

/* ==================== 舵机 ==================== */
/* 2026-11-06：舵机频率 50Hz → 100Hz，占空比口径同步换算，保持脉宽不变。
 *   50Hz 时：周期 20ms，中值 500/10000 = 1.000ms，行程 ±80 = ±0.16ms（0.84~1.16ms）
 *   100Hz 时：周期 10ms，中值 1000/10000 = 1.000ms，行程 ±160 = ±0.16ms（0.84~1.16ms）
 * 所以中值 500→1000、单侧行程 80→160，物理脉宽完全不变。
 *
 * ★ 2026-11-18 起中值可由菜单 normal 子页的 scenter 调整（范围 800~1200）：
 *   运行中 control.c 统一读 menu_get_servo_center()，下面的 SERVO_CENTER
 *   只作为上电初始值 / 菜单默认值（pwm_init 那一下用）。 */
#define SERVO_CENTER   978.0f
#define SERVO_TRAVEL    160.0f
/* 50Hz → 100Hz 的 PD 输出换算系数：
 *   50Hz 时 1 个占空比计数 = 20ms/10000 = 2µs；
 *   100Hz 时 1 个占空比计数 = 10ms/10000 = 1µs。
 * 所以 PD 仍按原 50Hz 口径计算（限幅 ±80），算完取整后再 ×2 换成 100Hz
 * 占空比；菜单里的 kp / kd 数值可以原样沿用，不用重调。 */
#define SERVO_PD_SCALE   2.0f
/* PD 内部限幅（原 50Hz 口径）= 160 / 2 = 80。 */
#define SERVO_PD_TRAVEL  (SERVO_TRAVEL / SERVO_PD_SCALE)

/* 舵机 PD（2026-10-26 纯 PD）：
 *   · 死区 |偏差| <= dead_zone：舵机回中，P / D 都不出力；
 *   · 死区外 P 项从死区边界起算：Kp × (偏差 ∓ dead_zone)；
 *   · D 项 = Kd × (本帧偏差 − 上一帧偏差)；偏差已折进环岛偏置，P / D 共用；
 *     例外：NORMAL → DETECT / RISE、NORMAL → CROSS 的切换帧只对齐 D 基线（该帧 D=0），
 *     不把状态切换叠加的偏置 / 滤波直通 / 循线模式台阶算进 D
 *     （DETECT → RISE 2026-11-04 去掉；RISE → INSIDE 2026-11-05 去掉，见 control.c）；
 *   · 不做输出侧权重整形；
 *   · 环岛保留单独一套参数：track_in_ring 时用 kp_ring / kd_ring，
 *     环岛基速 rspd 在 DETECT / RISE 阶段由 cpu0_main 选用；
 *   · IN 补线阶段（LEFT/RIGHT_INSIDE 且 left_follow_mode=1）把 kp 再乘菜单
 *     系数 inkp（只影响 P 项，kd 不变）；
 *   · 最终输出限幅到舵机行程并转成整数；
 *   · kp / kd 沿用原 50Hz 参数，函数内部乘 SERVO_PD_SCALE(2) 换算到 100Hz
 *     占空比口径，物理打角不变。 */
/* 舵机 PD 死区（188 偏差口径）：|偏差| <= 它时舵机回中，P / D 都不出力，
 * 死区外 P 项从边界重新起算。 */
#define SERVO_DEAD_ZONE_PX   2

/* ==================== 差速转向参数结构体 ==================== */
typedef struct {
    float kp;               // 偏差比例系数（正常循迹：NORMAL / CROSS）
    float kd;               // 偏差微分系数（正常循迹）
    float kp_ring;          // 环岛单独的偏差比例系数（track_in_ring 时用）
    float kd_ring;          // 环岛单独的偏差微分系数
    /* IN 补线阶段（外侧拐点已确认、left_follow_mode=1）的 kp 系数（菜单 ring 子页 inkp）：
     * 只乘 P 项的 kp，kd 不变；1.00 = 不改变。 */
    float in_repair_kp_scale;
    float last_deviation;   // 上一帧偏差（D 项求差）
    uint8 have_last;        // 0 = 还没建立 D 基线（第一帧 D=0）
    int16 max_diff;         // 保留字段（当前差速逻辑不使用）
    int16 max_diff_ring;    // 保留字段（当前差速逻辑不使用）
    int16 dead_zone;        // 舵机 PD 死区（|deviation| <= dead_zone 回中）
} DiffTurn_t;

/* ==================== 对外全局变量 ==================== */
extern DiffTurn_t diff_turn;
extern int16 left;
extern int16 right;

/* 上一次 PD 求差速的输出（= diff_turn_get_diff() 的返回值，舵机占空比偏移量） */
extern int16 pd_turn_output;

/* ==================== 函数声明 ==================== */
/* 上电初始化：环岛那套 kp_ring / kd_ring / max_diff_ring 不在签名里，由 menu_init() 直接写进结构体 */
void diff_turn_init(float kp, float kd, int16 max_diff, int16 dead_zone);

/* deviation 是时间滤波后发布的最终偏差（一位小数，188 口径），已折进环岛偏置；
 * 舵机 P 与后轮差速共用。纯 PD；track_in_ring 时用
 * kp_ring / kd_ring。返回值是整数舵机偏移量。 */
int16 diff_turn_get_diff(float deviation);

/* 内轮降速（2026-10-11 仿参考工程 Control_Step 加回来）。两种口径由菜单
 * normal 子页的 dmode 选择，rwdiff 为总开关：
 *   dmode = 0（偏差降速）：内轮 = 基速 × (1 - (|偏差| - 1) / lidiv 或 ridiv)，
 *           偏差为负（左轮内轮）用 left，偏差为正（右轮内轮）用 right；
 *   dmode = 1（舵机打角降速）：内轮 = 基速 × (1 - sratio × |pd_turn_output| / SERVO_TRAVEL)，
 *           打角为正 → 右轮内轮，打角为负 → 左轮内轮。 */
/* 舵机打角→内轮降速比例（dmode = 1 时生效，0 ~ 1）。 */
extern float diff_steer_ratio;
/* 差速模式：0 = 偏差降速，1 = 舵机打角降速。 */
extern float diff_steer_mode;
/* lidiv / ridiv：dmode = 0 时生效的内轮降速分母。 */
extern float diff_inner_divisor_left;
extern float diff_inner_divisor_right;

void diff_turn_set_motor(int16 left_pwm, int16 right_pwm);
/* 按键盲盒的两轮 PWM 由 stop.c 直接调 diff_turn_write_motor() 写。 */
/* L_BASE_SPEED / R_BASE_SPEED 是左右轮基速。2026-12-14 起普通基速由菜单
 * normal 子页的 lspeed / rspeed 分别给出（环岛阶段仍用统一的 rspd），
 * cpu0_main 两轮分开传；内轮降速时各乘各的基速。 */
void diff_turn_control(float deviation, int16 L_BASE_SPEED, int16 R_BASE_SPEED);
void diff_turn_write_motor(int16 left_pwm, int16 right_pwm);

/* ==================== 长直道减速（2026-11-22 加，2026-12-14 改为参考 4.1 的阶梯减速） ====================
 * 判定条件：|deviation| < STR_CONFIRM_DEV_MAX（10），且确认期内 Y 轴累计角
 * 相对起点的变化不超过 STR_Y_CHANGE_MAX（车身没有明显俯仰变化）。
 * ★ 每次发车识别首条斑马线后，从离线首帧开始检测。
 *   ① control.c 按采集时间连续合格满 STR_CONFIRM_MS（100ms）才确认直道；
 *      中间出现不合格帧（|偏差| >= 10）、相邻合格帧间隔
 *      > STR_FRAME_GAP_MS（30ms），或者状态离开 NORMAL / 压斑马线，
 *      确认计时全部清零；
 *   ② 确认当帧开始按菜单 normal 子页的 lsint（默认 20ms）每隔一段时间把
 *      两轮基速再减 lsstep（默认 50），最低减到 lsmin（默认 3500）为止；
 *   ③ 退出直道判据不变：|deviation| > STR_EXIT_DEV_MAX（15）才退出，
 *      10 ~ 15 之间保持当前状态、不重新计时。
 * 退出直道（或不再是 NORMAL / 斑马线）后，之前减掉的量按参考工程规则
 * 每 STR_RESTORE_STEP_MS（20ms）回 1% 占空比 = STR_RESTORE_STEP_DUTY（100），
 * 直到回到原基速；恢复期间重新确认直道会从当前降幅继续往下减。
 * ★ 减速 / 恢复由 1ms PIT 推进并直接重算写电机占空比，不等下一帧；
 *   舵机 PD / D 历史仍只按相机帧更新，空闲节拍不碰舵机。
 * ★ 它只是叠加在循迹上的定时降速：track_state / search.c / track.c 的寻线、
 *   拐点、环岛/十字判据全部照常运行。 */
#define STR_RESTORE_STEP_MS              20u
#define STR_RESTORE_STEP_DUTY          100   /* 1% = 10000 / 100，同参考工程每 20ms 回 1 点 */
#define STR_CONFIRM_MS                 100u
#define STR_FRAME_GAP_MS                30u
/* 确认直道的偏差门槛：|dev| < 10 才算合格帧（2026-11-23 起改名为
 * STR_CONFIRM_DEV_MAX，原 STR_DEV_MAX）。 */
#define STR_CONFIRM_DEV_MAX            10.0f
/* 已确认后的退出门槛：|dev| > 15 才退出（2026-11-23 按实车要求加回差）：
 * 10 ~ 15 之间既不足以重新确认、也不会踢掉已确认的长直道状态。 */
#define STR_EXIT_DEV_MAX               15.0f
/* 确认期内 Y 轴累计角相对确认起点的变化上限（度）：
 * 超过说明车身在俯仰（坡道 / 颠簸），本轮不触发长直道。 */
#define STR_Y_CHANGE_MAX                2.0f
/* 长直道阶梯减速参数（lsint / lsstep / lsmin）由菜单 normal 子页给出，
 * 恢复速度见上面的 STR_RESTORE_STEP_MS / STR_RESTORE_STEP_DUTY。 */

/* 控制代码所在的 CPU0 CH0 PIT 周期（ms）。舵机 PD / 后轮差速由
 * control_pit_tick() 在这个中断里执行；每一帧应用一次控制帧，
 * 长直道阶梯减档 / 回速时在空闲节拍只重算电机（舵机保持上一帧输出）。 */
#define CONTROL_PIT_PERIOD_MS   1

/* CPU0 CH0 1 ms PIT frame handoff. A frame is controlled once when its
 * sequence is published; idle PIT ticks keep the last PWM output. */
extern volatile uint32 control_frame_seq;
extern volatile uint32 control_applied_seq;
void control_publish_frame(float deviation, int16 left_base_speed, int16 right_base_speed,
                           uint32 frame_seq, uint8 enable);
void control_pit_tick(void);

#endif /* CODE_CONTROL_H_ 头文件保护结束 */

