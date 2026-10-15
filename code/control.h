/* control.h —— 差速转向（舵机 PD + 后轮差速），实现见 control.c */

#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_

#include "zf_common_headfile.h"

/* ==================== 舵机 ==================== */
/* 舵机中值 PWM（车不转向时打在舵机上的占空比，也就是差速零输出那一档） */
#define SERVO_CENTER   500.0f

/* ==================== 差速转向参数结构体 ==================== */
typedef struct {
    float kp;               // 偏差比例系数（正常循迹：NORMAL / CROSS）
    float kd;               // 偏差微分系数**基准**（正常循迹；自适应 kd 以它为原点）
    float kp_ring;          // 偏差比例系数（环岛状态）
    float kd_ring;          // 偏差微分系数（环岛状态；不做自适应，原样出力）
    int16 last_deviation;   // 上一帧纯相机偏差（两套 PD 共用；NORMAL / CROSS / DETECT 切换时对齐）
    int16 max_diff;         // 最大差速限幅（正常循迹：NORMAL / CROSS）
    int16 max_diff_ring;    // 最大差速限幅（环岛状态）
    int16 dead_zone;        // 死区（|deviation| < dead_zone 不转向；两套共用）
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

/* deviation 是**已经折进环岛偏置**的偏差（track.c 第 6 步折的） */
int16 diff_turn_get_diff(int16 deviation);

/* 内轮降速（2026-10-11 仿参考工程 Control_Step 加回来） */
/* 分母 = 菜单 normal 子页 idiv，单位是偏差口径像素 */
extern float diff_inner_divisor;

void diff_turn_set_motor(int16 left_pwm, int16 right_pwm);
void diff_turn_control(int16 deviation, int16 L_BASE_SPEED, int16 R_BASE_SPEED);

/* 偏差的差分基准失效时调用（本帧 deviation 的产生方式变了） */
void diff_turn_resync_d(int16 deviation);

#endif /* CODE_CONTROL_H_ 头文件保护结束 */

