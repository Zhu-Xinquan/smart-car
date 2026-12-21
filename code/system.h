#ifndef CODE_SYSTEM_H_
#define CODE_SYSTEM_H_

#include "zf_common_headfile.h"


/* 22届培训板 CORE_TC264：电机 1 对应左轮，电机 2 对应右轮。 */
#define motor1_DIR                (P11_2)
#define motor1_PWM                (ATOM2_CH0_P13_3)
#define motor2_DIR                (P13_2)
#define motor2_PWM                (ATOM2_CH6_P13_1)
#define SERVO_PWM                (ATOM3_CH2_P11_3)
/* ==================== 初始化 ==================== */
void motor_init(void);
void time_init(void);
void all_init(void);

/* ==================== 中断 ==================== */
void pit0_isr(void);

#endif /* CODE_SYSTEM_H_ 头文件保护结束 */
