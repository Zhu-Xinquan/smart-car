#include "system.h"
#include "track.h"
#include "control.h"    /* SERVO_CENTER：上电初始舵机中值（运行中由菜单 scenter 覆盖） */

void motor_init(void)
{
    gpio_init(motor1_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(motor2_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(motor1_PWM, 17000, 0);
    pwm_init(motor2_PWM, 17000, 0);
    /* 2026-11-06：舵机 50Hz → 100Hz；占空比口径同步换算，
     * 中值 500→1000（两者都是 1.000ms 脉宽），行程 ±80→±160。 */
    pwm_init(SERVO_PWM, 100, (uint32)SERVO_CENTER);
}

void time_init(void)
{
    /* CH0 = 控制代码（舵机 PD + 后轮差速），1ms 一拍；CH1 = 按键扫描，1ms。 */
    pit_ms_init(CCU60_CH0, CONTROL_PIT_PERIOD_MS);
    pit_ms_init(CCU60_CH1,1);
}

void all_init(void)
{
    IfxCpu_disableInterrupts();
    motor_init();
    /* 本板原理图没有编码器接口；旧 TIM5 初始化会占用 IMU 的 P10_3 / P10_1。 */
    /* 陀螺仪辅助出环：ring_gyro_init() 里含 imu660ra_init() + 静止零偏标定，
     * 所以这句**替换**原来的 imu660ra_init()、不能两句都留；且必须排在 motor_init() 之后（标定要求车停着） */
    ring_gyro_init();
    mt9v03x_init();
    tft180_init();
    /* 五键扫描在 1ms CH1 PIT 中运行；扫描周期必须先于 time_init() 初始化。 */
    key_init(MENU_KEY_SCAN_PERIOD_MS);

    time_init();
    IfxCpu_enableInterrupts();
}
