/* menu.h —— 表驱动参数菜单与 DFLASH 存盘。 */

#ifndef CODE_MENU_H_
#define CODE_MENU_H_

#include "zf_common_headfile.h"

/* 按键扫描周期（ms） */
#define MENU_KEY_SCAN_PERIOD_MS     1

/* 长按加 / 减键的自动重复间隔（ms）。
 * key 驱动在按住 KEY_LONG_PRESS_PERIOD（1000ms）后进入 KEY_LONG_PRESS；
 * 本模块在 LONG_PRESS 期间每隔这么多毫秒补一个步进事件，
 * 所以按住不放时参数会一直加 / 减（2026-10-28 按 22 的 Menu_KeyEvent 逻辑加）。
 * 只作用于加 / 减两个键；上下选择键及确认键仍只在短按松手时触发一次。 */
#define MENU_KEY_REPEAT_MS          100

/* 按键分配（只改"哪个键干什么"改这里；改引脚改 zf_device_key.h 的 KEY_LIST） */
#define MENU_KEY_UP                 KEY_3       /* 选中上一项 */
#define MENU_KEY_DOWN               KEY_1       /* 选中下一项 */
#define MENU_KEY_PLUS               KEY_2       /* 选中项加一个步长 */
#define MENU_KEY_MINUS              KEY_4       /* 选中项减一个步长 */
#define MENU_KEY_ENTER              KEY_5       /* 进入 / 执行选中项 / 返回 */

/* params -> modify/read -> low/mid/high/higher/xhigh：
 * modify：将当前已调好的全部参数保存/覆盖到所选组。
 * read：读取所选组并立即应用，空组保留当前参数并提示。
 * 普通参数页返回和发车时，只自动保存当前参数，不覆盖五组存档。 */

/* ===================== 加一个参数时改这里 =====================
 * ① 在本文件下面对应分组里加默认值 / 上下限 / 步长宏；
 * ② menu.c 顶部加 static float 参数本体；
 * ③ menu.c 的 MENU_SLOT_COUNT 前加一个 MENU_SLOT_XXX（自动拿新槽号）；
 * ④ menu.c 的 menu_items[] 里加一行 MENU_PARAM(...)（PD 用 MENU_PARAM_PD）。
 * 需要给控制代码读：在 menu.c 的“对外接口”加一个 getter，并在本文件声明。
 * ============================================================= */

/* 调参步长（每按一次加 / 减键走多少） */
#define MENU_STEP_PD                0.01f       /* kp / kd / rkp / rkd：菜单内部按百分位整数 ±1（等价 0.01），此值仅保留表结构 */
#define MENU_STEP_FINE              1.0f        /* 环岛偏置 / devrow / lidiv / ridiv 等：按一次改 1 */
#define MENU_STEP_COARSE            100.0f      /* speed / mdiff：按一次改 100 */
/* devfilt（偏差时间滤波）**单独一个步长**：按一次改 5。 */
#define MENU_STEP_DEV_FILTER        5.0f

/* 各参数的默认值与范围 */
#define MENU_KP_DEFAULT             0.90f
#define MENU_KD_DEFAULT             0.60f
#define MENU_BASE_SPEED_DEFAULT     900.0f
/* 左右轮普通基速默认值：上电 / 旧存档没存过时两轮都用 900 */
#define MENU_LEFT_SPEED_DEFAULT     MENU_BASE_SPEED_DEFAULT
#define MENU_RIGHT_SPEED_DEFAULT    MENU_BASE_SPEED_DEFAULT
#define MENU_MAX_DIFF_DEFAULT       4000.0f
/* 环岛那套限幅（ring 子页 rmdiff）的默认值：和上面那条**取同一个值**，理由同 */
#define MENU_MAX_DIFF_RING_DEFAULT  4000.0f

/* 环岛那套 PD（ring 子页的 rkp / rkd）的默认值 */
#define MENU_RKP_DEFAULT            0.90f
#define MENU_RKD_DEFAULT            0.60f

/* IN 补线阶段 kp 系数（ring 子页 inkp）：
 * 仅 LEFT/RIGHT_INSIDE 且 left_follow_mode=1（IN 外侧拐点已确认、正在补线）
 * 时把舵机 P 项的 kp 乘这个系数，kd 不变。1.00 = 不改变。 */
#define MENU_RING_IN_KP_SCALE_DEFAULT 1.00f
#define MENU_RING_IN_KP_SCALE_MIN     0.00f
#define MENU_RING_IN_KP_SCALE_MAX     3.00f

#define MENU_KP_MIN                 0.0f        /* PD 起点 0.90，按 0.01 步长调 */
#define MENU_KP_MAX                 1000.0f     /* 范围留得大，现场按需往下调 */
#define MENU_KD_MIN                 0.0f        /* KD 基准起点 0.60（实际出力乘偏差衰减因子） */
#define MENU_KD_MAX                 1000.0f
/* ★ 下面两个 MIN 都是 0，但 0 不是"安全值"，调到 0 车会失控 —— 现象和原因 */
#define MENU_BASE_SPEED_MIN         0.0f
#define MENU_BASE_SPEED_MAX         4000.0f
#define MENU_MAX_DIFF_MIN           0.0f
#define MENU_MAX_DIFF_MAX           10000.0f     /* ★ 默认值同样顶在这个上界 */

/* 舵机中值（normal 子页的 scenter，2026-11-18 加）
 * 100Hz 口径的 PWM 占空比，默认 1000 = 1.000ms；舵机回中 / PD 叠加的基准点。
 * 与 control.h 的 SERVO_CENTER 同值（那边的宏只做上电初始值）。
 * 范围 800~1200、步长 1：够修正机械零位，又不会把脉宽推出舵机安全行程。 */
#define MENU_SERVO_CENTER_DEFAULT  1000.0f
#define MENU_SERVO_CENTER_MIN       800.0f
#define MENU_SERVO_CENTER_MAX      1200.0f

/* ★ 2026-11-07：弯道基速 spd_big 与门限 dev_thr 已删除 —— 不再按偏差把基速
 * 降向 spd_big，普通路段始终用 lspeed / rspeed（左右轮分开），环岛 DETECT / RISE 阶段用 rspd。
 * 下面几个宏只留给静态参数表 / DFLASH 槽位（11 / 12）做格式占位，运行菜单不再显示。 */
#define MENU_BASE_SPEED_BIG_DEFAULT 700.0f
#define MENU_DEV_THR_DEFAULT          5.0f
#define MENU_DEV_THR_MIN              0.0f
#define MENU_DEV_THR_MAX            200.0f

/* 偏差稳定加速：基速的附加量（normal 子页的 spd_add，2026-10-01 加） */
#define MENU_SPEED_BOOST_DEFAULT   200.0f
#define MENU_SPEED_BOOST_MIN         0.0f
#define MENU_SPEED_BOOST_MAX      1000.0f

/* 环岛基速（ring 子页的 rspd，2026-10-01 加）
 * ★ 2026-11-16 起**只在 DETECT（环岛入口检测）阶段生效**；2026-11-17 加回 RISE；
 *   IN / FOUND 与普通路段一样用 lspeed / rspeed。
 * **没有"关闭"档**：这一条永远生效，想要"环岛和外面一样快"就把 rspd 调到。
 * 左右轮共用这一个基速。 */
#define MENU_RING_SPEED_DEFAULT     700.0f

/* 前瞻行（normal 子页的 devrow，2026-10-11 加）
 * ★ 2026-10-25：不再限制成原来的 4~58 行，devrow 可以直接调到整幅图像的行范围；
 *   实际行号仍由 search.c 的 dev_servo_row() 夹到 0~IMAGE_H-1，保证数组下标不越界。 */
#define MENU_DEV_ROW_DEFAULT        20.0f
#define MENU_DEV_ROW_MIN             0.0f
#define MENU_DEV_ROW_MAX             (float)(MT9V03X_H - 1)

/* 内轮降速的分母（normal 子页的 lidiv / ridiv，2026-10-31 由原来的单 idiv 拆开）
 * dmode = 0（偏差降速）时生效。这一项管的是"偏差一大就把**内侧那个轮子**
 * 降多少速"（外侧永远保持基速）：
 *   偏差为正 → 右轮是内轮，用 ridiv；
 *   偏差为负 → 左轮是内轮，用 lidiv。 */
#define MENU_DIFF_DIV_LEFT_DEFAULT  40.0f
#define MENU_DIFF_DIV_RIGHT_DEFAULT 40.0f
#define MENU_DIFF_DIV_MIN            1.0f
#define MENU_DIFF_DIV_MAX          255.0f

/* 后轮差速总开关（normal 子页的 rwdiff，2026-10-12 加） */
#define MENU_DIFF_ENABLE_DEFAULT     1.0f

/* 差速模式（normal 子页的 dmode，2026-11-10 加）
 *   0 = 偏差降速（lidiv / ridiv 生效）
 *   1 = 舵机打角降速（sratio 生效）
 * 默认保持舵机打角降速。 */
#define MENU_DIFF_MODE_DEV           0.0f
#define MENU_DIFF_MODE_STEER         1.0f
#define MENU_DIFF_MODE_DEFAULT       MENU_DIFF_MODE_STEER

/* 舵机打角 → 内轮降速比例（normal 子页的 sratio，dmode = 1 时生效）
 * 内轮 = 基速 × (1 - sratio × |舵机打角| / 满舵行程)
 *   sratio = 1.0  → 满舵时内轮降到 0；
 *   sratio = 0.5  → 满舵时内轮降到 50%；
 *   sratio = 0    → 不做差速（两轮同速）。
 * ★ 这是**比例系数**，不是内轮下限：它按满舵行程缩放降速量。 */
#define MENU_DIFF_STEER_RATIO_DEFAULT  1.0f
#define MENU_DIFF_STEER_RATIO_MIN      0.0f
#define MENU_DIFF_STEER_RATIO_MAX      1.0f
/* 该比例的加减步长：按一次改 0.01。 */
#define MENU_STEP_RATIO                0.01f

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

/* ★ 2026-10-28 起偏置允许负值：track.c 里各阶段仍按左右镜像加正负号，
 *   把某一阶段调成负数就等于把**这一阶段**的偏置方向反过来（其余阶段不受影响）。
 *   下限与上限对称，DFLASH 按 int32 ×100 存，负数存储 / 读回都没问题。 */
#define MENU_RING_BIAS_MIN        (-100.0f)
#define MENU_RING_BIAS_MAX          100.0f

/* 旧入环宽度门限 gap：已退出运行菜单和入环判据。
 * 仅为保留静态参数表与 DFLASH 槽 16 的布局兼容性；DETECT 使用补线侧尖点先见后失。 */
#define MENU_RING_ENTRY_GAP_DEFAULT 124.0f
#define MENU_RING_ENTRY_GAP_MIN       0.0f
#define MENU_RING_ENTRY_GAP_MAX     200.0f

/* RISE → IN 的陀螺仪角度门槛（ring 子页的 riang，单位度）。
 * 进入 RISE 时从 0 开始累计，达到门槛的当帧直接切 IN。
 * 该累计量独立于 rang 使用的出环角度；最小值为 1 度，不设关闭档。 */
#define MENU_RING_RISE_ANGLE_DEFAULT 45.0f
#define MENU_RING_RISE_ANGLE_MIN      1.0f
#define MENU_RING_RISE_ANGLE_MAX    180.0f
#define MENU_RING_RISE_ANGLE_STEP     1.0f

/* 陀螺仪出环的角度门槛（ring 子页的 rang，2026-10-15 加；2026-10-26 改记录起点）
 * 从 IN 状态看到拐点、切换循线方式那一刻开始累计（与 riang 的 RISE 角度独立；
 * 判成 CROSS 则清零重来），累计到这个值就切 EXIT_*_FOUND。
 * ★ 2026-10-27 起这是 IN → FOUND 的**唯一**判据；0 = 关掉后 IN 不会自动切 FOUND
 * （角度照旧显示，但车会一直留在 IN）。默认 300 是按旧起点标的，
 * 改起点后要按实车新的 ang 读数重标。 */
#define MENU_RING_ANGLE_DEFAULT     300.0f
#define MENU_RING_ANGLE_MIN           0.0f
#define MENU_RING_ANGLE_MAX         540.0f
#define MENU_RING_ANGLE_STEP          5.0f

/* FOUND 出环保护帧数（ring 子页的 fhold，2026-11-19 加）
 * 保护期内保持原有循线并跳过出环搜角；期满后才开始找角并判断退出。
 * 调大 = 出环搜角更晚；0 = 不保护，进入 FOUND 当帧即可搜角、判断退出。
 * 单位是帧（50 fps 下 25 ≈ 0.5 s）；上限 200 ≈ 4 s，够覆盖最慢的出环确认。 */
#define MENU_RING_FOUND_HOLD_DEFAULT  25.0f
#define MENU_RING_FOUND_HOLD_MIN       0.0f
#define MENU_RING_FOUND_HOLD_MAX     200.0f
#define MENU_RING_FOUND_HOLD_STEP      1.0f

/* 长直道阶梯减速（normal 子页的 lsint / lsstep / lsmin，2026-12-14 按参考工程
 * camera_car_4.1 的长直道减速机制重做）
 * 确认进入长直道后按 1ms PIT 计时：
 *   每 lsint 毫秒把两轮基速再减 lsstep，最低减到 lsmin（占空比口径 0~10000）；
 *   基线本身 <= lsmin 时不减速；退出直道后每 20ms 回 1%（100），直到回到基速。
 * 默认：每 20ms 减一次，一次减 50，减速下限 3500。 */
#define MENU_LONG_STRAIGHT_INTERVAL_DEFAULT     20.0f
#define MENU_LONG_STRAIGHT_INTERVAL_MIN          1.0f
#define MENU_LONG_STRAIGHT_INTERVAL_MAX       2000.0f
#define MENU_LONG_STRAIGHT_INTERVAL_STEP         5.0f
#define MENU_LONG_STRAIGHT_STEP_DEFAULT         50.0f
#define MENU_LONG_STRAIGHT_STEP_MIN              0.0f
#define MENU_LONG_STRAIGHT_STEP_MAX          10000.0f
#define MENU_LONG_STRAIGHT_STEP_STEP            50.0f
#define MENU_LONG_STRAIGHT_MIN_PWM_DEFAULT    3500.0f
#define MENU_LONG_STRAIGHT_MIN_PWM_MIN           0.0f
#define MENU_LONG_STRAIGHT_MIN_PWM_MAX       10000.0f
#define MENU_LONG_STRAIGHT_MIN_PWM_STEP         100.0f

/* 已停用（2026-12-14）：旧方波减速参数 lsdec / lscyc。
 * 仅保留宏与 DFLASH 槽 46 / 48 占位，不复用；运行菜单不再显示。 */
#define MENU_LONG_STRAIGHT_DECEL_DUTY_DEFAULT  400.0f
#define MENU_LONG_STRAIGHT_DECEL_DUTY_MIN        0.0f
#define MENU_LONG_STRAIGHT_DECEL_DUTY_MAX     10000.0f
#define MENU_LONG_STRAIGHT_DECEL_DUTY_STEP     100.0f
#define MENU_LONG_STRAIGHT_CYCLE_MS_DEFAULT   600.0f
#define MENU_LONG_STRAIGHT_CYCLE_MS_MIN         5.0f
#define MENU_LONG_STRAIGHT_CYCLE_MS_MAX      2000.0f
#define MENU_LONG_STRAIGHT_CYCLE_MS_STEP        5.0f

/* 已停用：strms（原"直道确认后的降速等待时间"，2026-11-22 加）。
 * 菜单行与 getter 已删除，DFLASH 槽 47 保留占位，不复用。 */

/* 屏幕显示（disp 子页的两个开关，2026-09-28 加） */
#define MENU_SHOW_IMAGE_DEFAULT      1.0f
#define MENU_SHOW_DEBUG_DEFAULT      1.0f
#define MENU_SHOW_GRAY_DEFAULT       0.0f
#define MENU_SHOW_MIN                0.0f
#define MENU_SHOW_MAX                1.0f

/* 无线图传开关（disp 子页的 imtx，2026-11-25 加）
 * 1 = 打开 UART2（默认 921600），逐帧排队发送 TFT2 的 94x60 图像区。
 *     底图跟随 disp.gray，不依赖车屏的 disp.img；PC 打开本工程的 无线图传.html。
 * 0 = 关闭串口（上电默认）。 */
#define MENU_IMG_TX_DEFAULT          0.0f
#define MENU_IMG_TX_MIN              0.0f
#define MENU_IMG_TX_MAX              1.0f
uint8 menu_imgtx_on(void);

/* 曝光时间（disp 子页的 expo，2026-10-12 加） */
#define MENU_EXPOSURE_DEFAULT       200.0f
#define MENU_EXPOSURE_MIN            10.0f
#define MENU_EXPOSURE_MAX          1000.0f
#define MENU_EXPOSURE_STEP           10.0f

/* Otsu 阈值后的固定偏置（disp 子页的 thr_ofs，2026-11-04 加）
 * 二值化判据：灰度 > (大津阈值 + thr_ofs) → 白，否则 → 黑。
 * 默认 20 就是原来写死在 binarize_image() 里的 +20；调 0 = 直接按 Otsu 切。 */
#define MENU_OTSU_OFFSET_DEFAULT     20.0f
#define MENU_OTSU_OFFSET_MIN       (-100.0f)
#define MENU_OTSU_OFFSET_MAX        100.0f

/* BOX 盲盒任务（2026-12-20 起）：在菜单 BOX 页的 mtest 项触发（上电即可，
 * 不用先跑赛道 / 停车），按键控制两轮启停和正反转 —— KEY_1 第一次按下
 * 正转、再按停止，KEY_2 反转；速度取 rspd；F5 退回菜单。
 * 下面这组角度宏和 BOX 页原来的 enable / dir / angle 行已停用，只留隐藏行占槽位。 */
#define MENU_BOX_ANGLE_DEFAULT      360.0f
#define MENU_BOX_ANGLE_MIN            5.0f
#define MENU_BOX_ANGLE_MAX         1080.0f
#define MENU_BOX_ANGLE_STEP           5.0f
/* 发车线计为第 1 条，最早在下一条停车。 */
#define MENU_ZEBRA_STOP_DEFAULT     2.0f
#define MENU_ZEBRA_STOP_MIN         2.0f
#define MENU_ZEBRA_STOP_MAX        99.0f
#define MENU_ZEBRA_STOP_STEP        1.0f
#define MENU_RING_COUNT_DEFAULT         1.0f
#define MENU_RING_COUNT_MIN             0.0f
#define MENU_RING_COUNT_MAX            99.0f
#define MENU_RING_COUNT_STEP            1.0f
#define MENU_CROSS_COUNT_DEFAULT        1.0f
#define MENU_CROSS_COUNT_MIN            0.0f
#define MENU_CROSS_COUNT_MAX           99.0f
#define MENU_CROSS_COUNT_STEP           1.0f

/* 起跑抢速（剩下的唯一一个写死的基速偏移量，见本文件头的说明）
 * 调到上限 4000（+1000 = 5000）也只是饱和，不会回绕。 */
#define BASE_SPEED_START_FRAMES     40          /* 起跑抢速的帧数（2026-10-11 在车上调过） */
#define BASE_SPEED_START_RAISE      2000        /* 抢速上抬量（2026-10-11 在车上调过） */

/* DFLASH 存储位置 */
/* 第 0 页为上次使用的当前参数；第 1 ~ 5 页为 low / mid / high / higher / xhigh。
 * 共 12 页（见 EEPROM_PAGE_NUM），后续功能应使用第 6 页及以后。 */
#define MENU_FLASH_PAGE             0
#define MENU_FLASH_PROFILE_FIRST_PAGE 1u
/* 有效性标记：只有第 0 个字等于它才认为这页存过参数。
 * 2026-10-27 起格式改为全部 slot 存 int32 x100（参数值 ×100）。
 * 2026-11-09 槽位由 39 扩到 40（sratio 用槽 39）；2026-11-10 扩到 41
 * （dmode 用槽 40），sratio 恢复，由 dmode 选择偏差 / 舵机降速。
 * 2026-11-15 扩到 42，riang 使用新槽 41，旧记录该槽无值时采用默认 45 度。
 * 2026-11-18 扩到 44：scenter 使用新槽 43（舵机中值）。
 * 2026-11-19 扩到 45：fhold 使用新槽 44（FOUND 出环保护帧数）。
 * 2026-11-22 扩到 48：槽 45 为已停用的 lsratio 占位；
 *   lsdec 使用槽 46（慢速段占空比减量），strms 使用槽 47（确认后降速等待）。
 * 2026-11-23 扩到 49：lscyc 使用槽 48（长直道降速方波周期 ms）；
 *   同日起 strms 停用（确认后直接降速），槽 47 保留占位、不复用。
 * 2026-11-25 扩到 50：imtx 使用槽 49（无线图传开关）。
 * 2026-12-14 扩到 51：speed 拆为左右轮独立基速，槽 2（原 speed）继续存左轮 lspeed，
 *   新增槽 50 存右轮 rspeed；旧存档槽 50 无值时右轮沿用槽 2 的旧 speed。
 * 2026-12-14 扩到 54：长直道阶梯减速 lsint / lsstep / lsmin 使用新槽 51 / 52 / 53；
 *   旧 lsdec（槽 46）/ lscyc（槽 48）停用占位、不复用。
 * BOX 开关、方向、转角追加到槽 54～56，旧参数组默认关闭。
 * 2026-12-20 盲盒改为按键控制电机后，方向 / 角度两行隐藏（槽 55 / 56 保留占位）。
 * 同日稍晚盲盒改为纯菜单触发（BOX 页 mtest），原 enable 开关也隐藏（槽 54 保留占位）。
 * BOX 十字限制开关和次数使用槽 57、58，独立于终点转圈任务。
 * BOX 停车斑马线序号 zstop 使用槽 59，旧参数组默认第 2 条。
 * BOX 环岛限次开关 rlimit 和上限 rmax 使用槽 60、61，旧参数组默认关闭限制。
 * magic 不变，旧记录多读出的槽位是擦除态 0xFF..FF，按"没存过"用默认值处理。
 * 旧版 float 存档（magic 0x50445432 / 0x50445435）不再识别；
 * 升级后五组存档需要重新保存。 */
#define MENU_FLASH_MAGIC            0x50445436u

/* 函数声明 */

/* 上电初始化：从 DFLASH 读回上次存的参数 */
void menu_init(void);

/* 小偏差（直道）基速（= 菜单里 normal 子页的 lspeed / rspeed），左右轮分开设置；
 * 与 188 偏差口径无关，是 PWM 基速 */
int16 menu_get_left_base_speed(void);
int16 menu_get_right_base_speed(void);

/* ★ 2026-11-07 删除：弯道基速 spd_big 和门限 dev_thr。
 * 原 menu_get_big_dev_speed() / menu_get_dev_threshold() 一并删除。 */

/* Otsu 阈值后的固定偏置（= 菜单里 disp 子页的 thr_ofs 那一项）。
 * binarize_image() 每帧读一次，改完立即对这一帧生效。 */
int16 menu_get_otsu_offset(void);

/* 舵机中值（= normal 子页的 scenter 那一项）：100Hz 占空比 counts，
 * 1000 = 1.000ms。control.c 每次算舵机占空比都会读它，菜单里一改立即生效。 */
int16 menu_get_servo_center(void);

/* 偏差稳定时**直接加在基速上**的那一段速度 */
int16 menu_get_speed_boost(void);

/* 环岛基速（= 菜单里 rspd 那一项，2026-10-01 加；2026-11-17 起在
 * DETECT / RISE 阶段生效）。口径同上，是**绝对值**；左右轮共用这一个值。 */
int16 menu_get_ring_speed(void);

/* FOUND 出环保护帧数（= 菜单里 ring 子页的 fhold 那一项，2026-11-19 加）。
 * track_in_found_hold() 用它跳过早期出环搜角和退出判断；0 = 不保护。 */
uint16 menu_get_found_hold_frames(void);

/* 长直道阶梯减速（= normal 子页的 lsint / lsstep / lsmin，2026-12-14 加）：
 * interval_ms 每多少毫秒减一次；step 每次减多少占空比；min_pwm 减速下限。
 * control.c 的 1ms 节拍每拍读取，菜单里一改立即生效。 */
uint16 menu_get_long_straight_interval_ms(void);
int16 menu_get_long_straight_step(void);
int16 menu_get_long_straight_min_pwm(void);

/* 屏幕显示的三个开关取值（0/1），见本文件"屏幕显示"那一节。 */
uint8 menu_show_image(void);
uint8 menu_show_debug(void);
uint8 menu_show_gray(void);

/* 后轮差速总开关（normal 子页的 rwdiff，0/1），见本文件"后轮差速总开关"那一节。 */
uint8 menu_diff_enable(void);

/* 1 = 发车（驱动照常输出），0 = 仅图像 */
uint8 menu_motor_on(void);

/* BOX 子页：停车斑马线序号（盲盒改由 BOX 页的 mtest 动作触发，不再需要开关）。 */
uint8 menu_zebra_stop_target(void);

/* 直接进菜单（不做"按一次 F5"这件事），上电流程用。等价于车跑着的时候按 F5 ——
 * 里面先把电机给 0。 */
void menu_enter(void);

/* 从按键盲盒返回菜单：保留当前页 / 光标，清事件并重画菜单页。 */
void menu_resume(void);

/* 主循环每轮调一次（见本文件头的用法示例）。 */
uint8 menu_update(void);

/* 取走并消费 F5（MENU_KEY_ENTER）的按下事件：有 → 返回 1，没有 → 返回 0。 */
uint8 menu_take_enter_press(void);

/* 取走并消费任意按键（KEY_1 ~ KEY_5）的按下事件：有 → 返回 1，没有 → 返回 0。
 * 盲盒按键控制（stop.c）用：不受 menu_update() 的「不在菜单就清事件」影响。 */
uint8 menu_take_key_press(uint8 key);

/* 给菜单动作回调（menu.c 里的 MENU_ROW_ACTION 行）设置底行提示；传 NULL 清除。
 * 回调写法：uint8 my_action(void) { ...; menu_set_notice("done"); return 1; }
 * （返回 1 = 需要重绘）。 */
void menu_set_notice(const char *text);

/* 按键事件扫描 —— ★ 只能在 1ms PIT 中断里、紧跟 key_scanner() 调用。 */
void menu_key_scan(void);

#endif /* CODE_MENU_H_ 头文件保护结束 */
