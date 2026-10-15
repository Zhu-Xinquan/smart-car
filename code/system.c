#include "system.h"
#include "track.h"
#include "control.h"    /* 鍙负 SERVO_CENTER锛堣埖鏈轰腑鍊硷紝鍏ㄥ伐绋嬪彧姝や竴澶勫畾涔夛級 */

void motor_init(void)
{
    gpio_init(P21_5, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(P21_3, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(ATOM1_CH4_P21_6, 17000, 0);
    pwm_init(ATOM1_CH2_P21_4, 17000, 0);
    /* Same init call order; add the source projes 50 Hz servo output.
     * 鍒濆�� = 鑸垫満涓�� SERVO_CENTER锛坈ontrol.h 閲岄偅鍞竴涓�澶勫畾涔夛紝2026-10-11 璧�
     * 鏄� 500锛夆�斺�� 涓婄數鍏堝洖涓紝涔嬪悗鐢� diff_turn_*() 鎸夊亸宸墦鑸点�� */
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
    imu660ra_init();
    mt9v03x_init();
    tft180_init();
    /* 钃濈墮鍥炰紶锛坉isp 瀛愰〉鐨� bt 寮�鍏筹紝瑙� menu.h 鐨�"钃濈墮杈圭晫鐐瑰洖浼�"锛夛細UART2锛�
     * 鍗曠墖鏈� TX = P10_5 / RX = P10_6锛堜笌搴撶殑鏃犵嚎杞覆鍙ｆā鍧楅粯璁ゆ帴绾夸竴鑷达級锛�
     * 115200 鈥斺�� search.c 鐨� bt_send_boundary() 姣忓抚寰�杩欎笂闈㈠彂"鍓嶇灮琛屼互涓�"鐨�
     * 杈圭晫鐐规暟缁勩��
     * 鈽� 鐩存帴 uart_init()锛�**涓嶈蛋 wireless_uart 妯″潡**锛氶偅濂楄 RTS 寮曡剼锛圥10_2锛�
     *   鍜岃嚜鍔ㄦ尝鐗圭巼鎻℃墜锛岃�岃繖閲屽彧鏄竴璺崟鍚戠殑璋冭瘯鍙戦�侊紝鐢ㄤ笉鐫�瀹冧滑锛堜篃涓嶄緷璧�
     *   妯″潡鍦ㄤ笉鍦ㄧ嚎锛夈�傛病寮�鎺ユ敹涓柇 鈥斺�� 鏈伐绋嬩笉浠庤繖璺覆鍙ｈ涓滆タ銆�
     * 鈽� 鍒濆鍖栨帓鍦ㄨ繖閲岋紙tft180_init 涔嬪悗銆乲ey_init / time_init 涔嬪墠锛夛細閮借繕鍦�
     *   涓柇浣胯兘涔嬪墠锛屽拰鍒殑澶栬涓�涓綅缃�� */
    uart_init(UART_2, 115200, UART2_TX_P10_5, UART2_RX_P10_6);
    /* Five-key scanner (code/menu.h). MUST run before time_init(): the 1ms PIT
     * started there calls key_scanner(), which divides by the scan period, and
     * that period is 0 until key_init() has set it -- pressing any key at
     * power-up would then hit a divide-by-zero trap. */
    key_init(MENU_KEY_SCAN_PERIOD_MS);

    time_init();
    IfxCpu_enableInterrupts();
}
