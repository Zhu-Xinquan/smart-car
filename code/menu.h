/* menu.h —— 参数表（表驱动）、两级菜单、DFLASH 存盘。怎么加参数见文件里的"怎么再加一个参数"一节 */

#ifndef CODE_MENU_H_
#define CODE_MENU_H_

#include "zf_common_headfile.h"

/* 按键扫描周期（ms） */
#define MENU_KEY_SCAN_PERIOD_MS     1

/* 按键分配（只改"哪个键干什么"改这里；改引脚改 zf_device_key.h 的 KEY_LIST） */
#define MENU_KEY_UP                 KEY_3       /* F1 = P22_0：选中上一项 */
#define MENU_KEY_DOWN               KEY_1       /* F3 = P32_4：选中下一项 */
#define MENU_KEY_PLUS               KEY_4       /* F4 = P23_1：选中项 + 一个步长 */
#define MENU_KEY_MINUS              KEY_2       /* F2 = P22_2：选中项 - 一个步长 */
#define MENU_KEY_ENTER              KEY_5       /* F5 = P22_1：进菜单 / 保存并返回
                                                 （preset 行上第一下例外：只回预设值） */

/* 调参步长（每按一次 F2 / F4 走多少） */
#define MENU_STEP_FINE              1.0f        /* kp / kd / rkp / rkd / 环岛偏置：按一次改 1 */
#define MENU_STEP_COARSE            100.0f      /* speed / mdiff：按一次改 100 */
/* devfilt（偏差时间滤波）**单独一个步长**：按一次改 5。 */
#define MENU_STEP_DEV_FILTER        5.0f

/* 各参数的默认值与范围 */
#define MENU_KP_DEFAULT             30.0f
#define MENU_KD_DEFAULT             22.0f
#define MENU_BASE_SPEED_DEFAULT     900.0f
#define MENU_MAX_DIFF_DEFAULT       4000.0f
/* 环岛那套限幅（ring 子页 rmdiff）的默认值：和上面那条**取同一个值**，理由同 */
#define MENU_MAX_DIFF_RING_DEFAULT  4000.0f

/* 环岛那套 PD（ring 子页的 rkp / rkd）的默认值 */
#define MENU_RKP_DEFAULT            30.0f
#define MENU_RKD_DEFAULT            22.0f

#define MENU_KP_MIN                 0.0f        /* 原 kp=13，后来默认值定成了 30 */
#define MENU_KP_MAX                 1000.0f       /* ★ 默认值现在就顶在这个上界，想再往上调先抬这里 */
#define MENU_KD_MIN                 0.0f        /* 原 kd=4 */
#define MENU_KD_MAX                 1000.0f
/* ★ 下面两个 MIN 都是 0，但 0 不是"安全值"，调到 0 车会失控 —— 现象和原因 */
#define MENU_BASE_SPEED_MIN         0.0f
#define MENU_BASE_SPEED_MAX         4000.0f
#define MENU_MAX_DIFF_MIN           0.0f
#define MENU_MAX_DIFF_MAX           10000.0f     /* ★ 默认值同样顶在这个上界 */

/* 两种基速（normal 子页的 speed / spd_big）与切换门限 dev_thr */
#define MENU_BASE_SPEED_BIG_DEFAULT 700.0f
#define MENU_DEV_THR_DEFAULT          5.0f
#define MENU_DEV_THR_MIN              0.0f
#define MENU_DEV_THR_MAX            200.0f

/* 偏差稳定加速：基速的附加量（normal 子页的 spd_add，2026-10-01 加） */
#define MENU_SPEED_BOOST_DEFAULT   200.0f
#define MENU_SPEED_BOOST_MIN         0.0f
#define MENU_SPEED_BOOST_MAX      1000.0f

/* 环岛整段的基速（ring 子页的 rspd，2026-10-01 加）
 * **没有"关闭"档**：这一条永远生效，想要"环岛和外面一样快"就把 rspd 调到 */
#define MENU_RING_SPEED_DEFAULT     700.0f

/* 前瞻行（normal 子页的 devrow，2026-10-11 加） */
#define MENU_DEV_ROW_DEFAULT        20.0f
#define MENU_DEV_ROW_MIN             4.0f
#define MENU_DEV_ROW_MAX            58.0f

/* 内轮降速的分母（normal 子页的 idiv，2026-10-11 加）
* 这一项管的是"偏差一大就把**内侧那个轮子**降多少速"（外侧永远保持基速） */
#define MENU_DIFF_DIV_DEFAULT       40.0f
#define MENU_DIFF_DIV_MIN            1.0f
#define MENU_DIFF_DIV_MAX          255.0f

/* 后轮差速总开关（normal 子页的 rwdiff，2026-10-12 加） */
#define MENU_DIFF_ENABLE_DEFAULT     1.0f

/* 偏差时间滤波的系数（normal 子页的 devfilt，2026-09-28 加）
 * ★ 范围 0 ~ 95，**上限卡在 95 而不是 100**：100 时本帧权值为 0，偏差会永远 */
#define MENU_DEV_FILTER_LAST_DEFAULT 70.0f
#define MENU_DEV_FILTER_LAST_MIN      0.0f
#define MENU_DEV_FILTER_LAST_MAX     95.0f

/* 环岛偏置（ring 子页那 7 条）的默认值与上下限 */
#define MENU_RING_DETECT_DEFAULT    28.0f
#define MENU_RING_RISE_DEFAULT       9.0f
#define MENU_RING_IN_DEFAULT         9.0f
#define MENU_RING_FOUND_DEFAULT     28.0f
#define MENU_RING_INIF_DEFAULT      15.0f
/* inlost（2026-09-27 加）：L_in 且循左线模式、**本帧没找到左边界**时，在 inif */
#define MENU_RING_INLOST_DEFAULT     0.0f
/* riselst（2026-10-05 加）：**L-RING（ENTRY_LEFT_RISE）且本帧没找到左边界** */
#define MENU_RING_RISELOST_DEFAULT   0.0f

#define MENU_RING_BIAS_MIN          0.0f
#define MENU_RING_BIAS_MAX          100.0f

/* 入环宽度门限（ring 子页的 gap，2026-09-28 加）
* 0    → 判据恒不成立，**永远进不了环**（车在 DETECT 里等满超时退回 NORMAL）
 * ≥130 → 等于"左边界丢过就进环"，正常跑时的丢线帧会让你误入环岛。 */
#define MENU_RING_ENTRY_GAP_DEFAULT 124.0f
#define MENU_RING_ENTRY_GAP_MIN       0.0f
#define MENU_RING_ENTRY_GAP_MAX     200.0f

/* 陀螺仪辅助出环的角度门槛（ring 子页的 rang，2026-10-15 加） */
#define MENU_RING_ANGLE_DEFAULT     300.0f
#define MENU_RING_ANGLE_MIN           0.0f
#define MENU_RING_ANGLE_MAX         540.0f
#define MENU_RING_ANGLE_STEP          5.0f

/* 屏幕显示（disp 子页的两个开关，2026-09-28 加） */
#define MENU_SHOW_IMAGE_DEFAULT      1.0f
#define MENU_SHOW_DEBUG_DEFAULT      1.0f
#define MENU_SHOW_GRAY_DEFAULT       0.0f
#define MENU_SHOW_MIN                0.0f
#define MENU_SHOW_MAX                1.0f

/* 曝光时间（disp 子页的 expo，2026-10-12 加） */
#define MENU_EXPOSURE_DEFAULT       200.0f
#define MENU_EXPOSURE_MIN            10.0f
#define MENU_EXPOSURE_MAX          1000.0f
#define MENU_EXPOSURE_STEP           10.0f

/* 蓝牙边界点回传（disp 子页的 bt，2026-10-13 加）
* ★ 默认 **0（关）**：UART 是**阻塞**发送 */
#define MENU_BT_SEND_DEFAULT         0.0f

/* 蓝牙调试回传（disp 子页的 btdbg，2026-10-14 加）
* ★ 默认 **0（关）**：同 bt，UART 是**阻塞**发送，开着跑会明显拖慢帧率 */
#define MENU_BT_DEBUG_DEFAULT        0.0f

/* 起跑抢速（剩下的唯一一个写死的基速偏移量，见本文件头的说明）
 * 调到上限 4000（+1000 = 5000）也只是饱和，不会回绕。 */
#define BASE_SPEED_START_FRAMES     40          /* 起跑抢速的帧数（2026-10-11 在车上调过） */
#define BASE_SPEED_START_RAISE      2000        /* 抢速上抬量（2026-10-11 在车上调过） */

/* DFLASH 存储位置 */
/* 用第 0 页（共 12 页，见 EEPROM_PAGE_NUM）。
 * 以后要再加持久化参数，换一页（1~11）就行，别和这里挤同一页。 */
#define MENU_FLASH_PAGE             0
/* 有效性标记：只有第 0 个字等于它才认为这页存过参数。 */
#define MENU_FLASH_MAGIC            0x50445432u

/* 函数声明 */

/* 上电初始化：从 DFLASH 读回上次存的参数 */
void menu_init(void);

/* 小偏差（直道）基速（= 菜单里 speed 那一项），与 188 偏差口径无关，是 PWM 基速 */
int16 menu_get_base_speed(void);

/* 大偏差（弯道）基速（= 菜单里 spd_big 那一项）。口径同上，是**绝对值**，不是 */
int16 menu_get_big_dev_speed(void);

/* 大小偏差的**降速斜坡宽度**（= 菜单里 dev_thr 那一项），单位是偏差口径像素。 */
int16 menu_get_dev_threshold(void);

/* 偏差稳定时**直接加在基速上**的那一段速度 */
int16 menu_get_speed_boost(void);

/* 环岛整段的基速（= 菜单里 rspd 那一项，2026-10-01 加）。口径同上，是**绝对值**。 */
int16 menu_get_ring_speed(void);

/* 屏幕显示的三个开关取值（0/1），见本文件"屏幕显示"那一节。 */
uint8 menu_show_image(void);
uint8 menu_show_debug(void);
uint8 menu_show_gray(void);

/* 蓝牙边界点回传开关（disp 子页的 bt，0/1），见本文件"蓝牙边界点回传"那一节。 */
uint8 menu_bt_send(void);

/* 蓝牙调试回传开关（disp 子页的 btdbg，0/1），见本文件"蓝牙调试回传"那一节。 */
uint8 menu_bt_debug(void);

/* 后轮差速总开关（normal 子页的 rwdiff，0/1），见本文件"后轮差速总开关"那一节。 */
uint8 menu_diff_enable(void);

/* 1 = 发车（驱动照常输出），0 = 仅图像 */
uint8 menu_motor_on(void);

/* 直接进菜单（不做"按一次 F5"这件事），上电流程用。等价于车跑着的时候按 F5 ——
 * 里面先把电机给 0。 */
void menu_enter(void);

/* 主循环每轮调一次（见本文件头的用法示例）。 */
uint8 menu_update(void);

/* 取走并消费 F5（MENU_KEY_ENTER）的按下事件：有 → 返回 1，没有 → 返回 0。 */
uint8 menu_take_enter_press(void);

/* 按键事件扫描 —— ★ 只能在 1ms PIT 中断里、紧跟 key_scanner() 调用。 */
void menu_key_scan(void);

#endif /* CODE_MENU_H_ 头文件保护结束 */
