#include "system.h"
#include "track.h"
#include "control.h"    /* 只为 SERVO_CENTER（舵机中值，全工程只此一处定义） */

void motor_init(void)
{
    gpio_init(P21_5, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(P21_3, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(ATOM1_CH4_P21_6, 17000, 0);
    pwm_init(ATOM1_CH2_P21_4, 17000, 0);
    /* 与源工程一致的初始化顺序；这一句补上 50Hz 舵机输出（初值 = 舵机中值 500） */
    pwm_init(ATOM0_CH1_P33_9, 50, 500);
}

void encoder_init(void)
{
    encoder_dir_init(TIM2_ENCODER,TIM2_ENCODER_CH1_P33_7,TIM2_ENCODER_CH2_P33_6);
    encoder_dir_init(TIM5_ENCODER,TIM5_ENCODER_CH1_P10_3,TIM5_ENCODER_CH2_P10_1);

    encoder_clear_count(TIM2_ENCODER);
    encoder_clear_count(TIM5_ENCODER);
}

void time_init(void)
{
    pit_ms_init(CCU60_CH0,1);
}

void all_init(void)
{
    IfxCpu_disableInterrupts();
    motor_init();
    encoder_init();
    /* 陀螺仪辅助出环：ring_gyro_init() 里含 imu660ra_init() + 静止零偏标定，
     * 所以这句**替换**原来的 imu660ra_init()、不能两句都留；且必须排在 motor_init() 之后（标定要求车停着） */
    ring_gyro_init();
    mt9v03x_init();
    tft180_init();
    /* 蓝牙回传（disp 子页 bt 开关）：UART2，TX = P10_5 / RX = P10_6，115200，只发不收 */
    uart_init(UART_2, 115200, UART2_TX_P10_5, UART2_RX_P10_6);
    /* 五键扫描（code/menu.h）：必须排在 time_init() 之前 —— 1ms PIT 里要调 key_scanner()，
     * 而扫描周期在 key_init() 之前是 0，上电按任何键都会除零 */
    key_init(MENU_KEY_SCAN_PERIOD_MS);

    time_init();
    IfxCpu_enableInterrupts();
}
