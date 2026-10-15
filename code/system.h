#ifndef CODE_SYSTEM_H_
#define CODE_SYSTEM_H_

#include "zf_common_headfile.h"


#define motor1_DIR                (P21_6)
#define motor1_PWM                 (ATOM0_CH1_P21_3)
#define motor2_DIR                (P21_5)
#define motor2_PWM                (ATOM0_CH2_P21_4)
/* ==================== 初始化 ==================== */
void motor_init(void);
void encoder_init(void);
void time_init(void);
void all_init(void);

/* ==================== 中断 ==================== */
void pit0_isr(void);

#endif /* CODE_SYSTEM_H_ 头文件保护结束 */
