/* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库 */

#include "zf_common_headfile.h"
#pragma section all "cpu1_dsram"
/* 将本语句与#pragma section all restore语句之间的全局变量都放在CPU1的RAM中 */

void core1_main(void)
{
    disable_Watchdog();                     // 关闭看门狗
    interrupt_global_enable(0);             /* 打开全局中断 */
    /* CPU1 is alive. Publish this BEFORE the rendezvous below, so CPU0 can
 * never get past cpu_wait_event_ready() into trackline() while CPU1 is */
    ipc.cpu1_up = 1;

    /* Unchanged rendezvous: returns once BOTH cores have reached it. */
    cpu_wait_event_ready();

    /* Never returns. Serves CPU0's PHASE1/PHASE2 requests for the rest of the */
    track_cpu1_service();
}
#pragma section all restore
// **************************** 代码区域 ****************************
