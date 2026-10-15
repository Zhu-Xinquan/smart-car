/*
 * menu.c
 *
 *  五项按键参数菜单 —— 上下选项 / 加减改值 + 断电保存
 *  （用法、按键分配、参数表、基速曲线、接线方式全在 menu.h 里，本文件只放实现）
 *
 *  创建日期：2026年9月25日
 *  作者：22726
 */

#include "zf_common_headfile.h"
#include "menu.h"

/* ================================================================
 *  内部状态
 * ================================================================ */

/* 菜单状态：RUN = 不接管（照旧循迹）；EDIT = 接管（车停住、屏幕显示调参页） */
typedef enum
{
    MENU_STATE_RUN = 0,
    MENU_STATE_EDIT
} menu_state_enum;

static menu_state_enum menu_state = MENU_STATE_RUN;

/* ---- normal 子页那几个参数的本体 ----
 *
 * 上电时 menu_init() 先用默认值填，再被 DFLASH 里的值逐项覆盖。
 * ★ 都只在 F2/F4 / preset 里被改，**从 launch / dryrun 退出菜单**那一刻才交给运行中的车 ——
 *   见 menu.h。
 *
 * kp / kd / max_diff / kp_ring / kd_ring / max_diff_ring 在那时候写进
 * diff_turn 结构体；
 * 两条基速和切换门限 dev_thr 不在 diff_turn 里（原来就是 cpu0_main.c 的局部量），
 * 由 cpu0_main.c 每帧调 menu_get_base_speed() / menu_get_big_dev_speed() /
 * menu_get_dev_threshold() 取（再按偏差插值）；环岛整段另走
 * menu_get_ring_speed()（rspd，2026-10-01 加，见 cpu0_main.c 基速那段）。
 *
 * ★ ring 子页那 7 条环岛偏置**不在这里**：它们的本体是 track.c 里的
 *   ring_bias_*（声明见 track.h 的"环岛偏置"一节），菜单表 menu_items[] 直接
 *   指向那些变量，改的时候就已经写进去了。这里只有 normal 子页这几个。
 * ★ disp 子页那两个开关（menu_show_img / menu_show_dbg）也**不在这里**，
 *   理由同上：消费方每帧调 getter 现取，不需要"推给车"这一步。
 *
 * ---- ring 子页那两条环岛 PD（rkp / rkd，2026-09-27 加）----
 * 它们和 kp / kd 一样是**结构体里的字段**（diff_turn.kp_ring / kd_ring），
 * 所以走的是和 kp/kd 同一条路：先存在这两个 static 里，退出菜单时由
 * menu_apply_to_car() 一次性写进 diff_turn —— 不是像环岛偏置那样"直接改
 * 变量"。两套 PD 因此都用同一个生效时机（从 launch / dryrun 退出菜单那一刻），
 * 不会出现"正常那套等退出、环岛那套当场"这种不一致。 */
static float menu_kp         = MENU_KP_DEFAULT;
static float menu_kd         = MENU_KD_DEFAULT;
static float menu_base_speed = MENU_BASE_SPEED_DEFAULT;   /* 小偏差（直道）基速 */
static float menu_speed_big  = MENU_BASE_SPEED_BIG_DEFAULT;/* 大偏差（弯道）基速 */
static float menu_dev_thr    = MENU_DEV_THR_DEFAULT;      /* 大小偏差的分界（像素） */
/* 偏差稳定加速：最近 10 帧偏差都稳定地落在 5~15 里时**直接加在基速上**的一段
 * 速度（2026-10-01 加；单位是 PWM 基速，和 menu_base_speed 同一个口径）。
 * ★ 和上面几条一样，只是"内存里的值"：真正怎么用、判据是什么见 menu.h 的
 *   MENU_SPEED_BOOST_* 一节和 cpu0_main.c 的基速那一段 —— 这里不参与计算。 */
static float menu_speed_boost = MENU_SPEED_BOOST_DEFAULT;
static float menu_ring_speed = MENU_RING_SPEED_DEFAULT;   /* 环岛整段的基速（固定，不看偏差） */
static float menu_max_diff   = MENU_MAX_DIFF_DEFAULT;
static float menu_kp_ring    = MENU_RKP_DEFAULT;
static float menu_kd_ring    = MENU_RKD_DEFAULT;
static float menu_mdiff_ring = MENU_MAX_DIFF_RING_DEFAULT;

/* 屏幕显示（disp 子页）的两个开关，见 menu.h 的"屏幕显示"那一节。
 * ★ 变量名是 menu_show_img / menu_show_dbg（**不是** menu_show_image /
 *   menu_show_debug）—— 那两个名字留给 menu.h 里同名的 **getter 函数**。
 *   C 里同一个作用域内一个名字不能既是变量又是函数，同名会直接编译不过
 *   （"redeclared with a different type"），所以加了缩写后缀区分：
 *     变量 menu_show_img   ← 菜单表指向它、F2/F4 改它、DFLASH 存它
 *     函数 menu_show_image() ← 消费方（track.c / cpu0_main.c）每帧调它取值
 * ★ 和上面那几条不同：它们**不需要** menu_apply_to_car() —— 消费方每帧现取，
 *   改完下一帧就是新的，所以是"直接改变量"的模式（和环岛偏置一样）。 */
static float menu_show_img = MENU_SHOW_IMAGE_DEFAULT;   /* 图像区（图 + 叠加层） */
static float menu_show_dbg = MENU_SHOW_DEBUG_DEFAULT;   /* y=64/80/96/112 读数 */
static float menu_show_gry = MENU_SHOW_GRAY_DEFAULT;    /* 底图：1 = 二值化前的灰度图 */

/* 后轮差速总开关（normal 子页的 rwdiff，2026-10-12 加）：1 = 算差速、0 = 不算。
 * ★ 变量名是 menu_diff_en（**不是** menu_diff_enable）—— 那个名字留给 menu.h 里
 *   同名的 getter 函数，C 里一个名字不能既是变量又是函数（同 menu_show_img）。
 * ★ 和 img / dbg / gray 一样是"直接改变量"：消费方 diff_turn_control() 每帧调
 *   menu_diff_enable() 现取，不用 menu_apply_to_car()。见 menu.h 的那一节。 */
static float menu_diff_en = MENU_DIFF_ENABLE_DEFAULT;

/* 曝光时间（disp 子页的 expo，2026-10-12 加）：直接写摄像头的曝光时间。
 * ★ 它和别的"直接改变量"项（环岛偏置 / devrow / idiv / img/dbg）不同：值本身
 *   不是消费方每帧读的，而是**改完立刻调 mt9v03x_set_exposure_time() 写进摄像头**
 *   —— 由 menu_apply_exposure() 做，调用点在 F2/F4 改到这一行、preset、上电加载完。
 *   机制 / 范围 / 标定见 menu.h 的"曝光时间"一节。 */
static float menu_exposure = MENU_EXPOSURE_DEFAULT;

/* 蓝牙边界点回传开关（disp 子页的 bt，2026-10-13 加）：1 = trackline() 每帧把
 * 「前瞻行以下」的 L_edge / R_edge 用 UART2（P10_5 / P10_6，115200）以 ASCII
 * 文本发出去，0（默认）= 一个字节都不发。
 * ★ 变量名是 menu_bt_on（**不是** menu_bt_send）—— 那个名字留给 menu.h 里同名的
 *   getter 函数（同 menu_show_img / menu_diff_en 的命名约定）。
 * ★ 和 img / dbg / gray 一样是"直接改变量"：消费方 search.c 的 bt_send_boundary()
 *   每帧调 menu_bt_send() 现取，不用 menu_apply_to_car()。见 menu.h 的那一节。 */
static float menu_bt_on = MENU_BT_SEND_DEFAULT;

/* 蓝牙调试回传开关（disp 子页的 btdbg，2026-10-14 加）：1 = cpu0_main.c 每帧
 * 在 diff_turn_control() 之后把「本帧偏差 / 状态机状态 / PD 输出」用 UART2
 * （P10_5 / P10_6，115200）以 ASCII 文本发出去，0（默认）= 一个字节都不发。
 * ★ 变量名是 menu_bt_dbg_on（**不是** menu_bt_debug）—— 那个名字留给 menu.h 里
 *   同名的 getter 函数（同 menu_bt_on / menu_bt_send 的命名约定）。
 * ★ 和 img / dbg / gray / bt 一样是"直接改变量"：消费方 cpu0_main.c 每帧调
 *   menu_bt_debug() 现取，不用 menu_apply_to_car()。见 menu.h 的那一节。 */
static float menu_bt_dbg_on = MENU_BT_DEBUG_DEFAULT;

/* 1 = 发车，0 = 仅图像（dryrun）。★ 不落 DFLASH：这是"这一次怎么跑"，不是参数。 */
static uint8 menu_run_motor = 1;

/* ================================================================
 *  存盘槽位编号 —— **只增不改，也不许重用**
 * ================================================================
 *  每一项参数在 DFLASH 记录里占哪个槽，由下面这一组宏说了算（表里每行最后一
 *  个字段就是它）。**槽号与显示顺序解耦**：想在中间插一行参数，只要给它一个
 *  *没用过* 的槽号（往后排，别改老号），已经存过的值一个都不会错位 ——
 *  2026-09-27 之前是按下标紧凑编号的，所以那时新参数只能加在表尾。
 *
 *  ★ 规矩：
 *    1) **老号永远不许改、不许回收**：改一个号 = 那一项读回别人的值，
 *       而且是在"看着正常"的情况下错（错位的值往往也是合法 float）。
 *       要删参数就让它空着，别把号让给新参数。
 *    2) 行上的 page 顺序要求**没变**：同一页的行必须在表里连着
 *       （顶层在前，然后 normal / ring / disp 各一段），
 *       menu_draw 靠这个算"本层有哪几行"（menu_page_range）。
 *    3) 槽号必须 < MENU_ITEM_NUM（表的行数）—— value[] 是按表行数开的。
 *       现在槽号最大 22、表 31 行，还留着富余。
 *    4) DFLASH 只有一页（记录 = 2 个字头 + value[MENU_ITEM_NUM]），槽号别手滑
 *       写成几十。
 *
 *  ★ 号是怎么排过来的（改之前的历史，别去"整理"它，照着往下加就行）：
 *      0~3   kp / kd / speed / mdiff        —— 最早那一版就是这四个
 *      4~8   detect / rise / in / found / inif —— 加环岛偏置那一版
 *      9~10  rkp / rkd                      —— 2026-09-27 分两套 PD
 *      11~12 spd_big / dev_thr              —— 2026-09-27 大小偏差两种基速
 *      13    rmdiff                         —— 2026-09-27 环岛限幅也单独一条
 *      14    inlost                         —— 2026-09-27 循左线丢左边界再左偏
 *      15    devfilt                        —— 2026-09-28 偏差时间滤波的系数
 *      16    gap                            —— 2026-09-28 入环宽度门限（环岛子页）
 *      17/18 img / dbg                       —— 2026-09-28 屏幕显示的两个开关
 *                                              （disp 子页；这两个号在菜单改两级
 *                                              之前不存在，旧记录里没有它们的槽）
 *      19    （已作废）devwin                 —— 2026-09-30 ~ 10-11 偏差行窗占
 *                                              屏幕的百分比。2026-10-11 偏差算法
 *                                              改成"前瞻行起算"之后从菜单删掉，
 *                                              **这个槽不再复用** ——
 *                                              新参数 devrow 另拿 27，别把 19 捡
 *                                              回去用（捡回去 = 车上旧记录里的
 *                                              devwin 值会被当 devrow 读进来）
 *      20    rspd                            —— 2026-10-01 环岛整段的基速（环岛
 *                                              子页；加回 09-27 取消掉的环岛专属
 *                                              基速，见 menu.h 的 MENU_RING_SPEED_*）
 *      21    spd_add                         —— 2026-10-01 偏差稳定时**直接加在
 *                                              基速上**的一段速度（normal 子页；
 *                                              判据和用法见 menu.h 的
 *                                              MENU_SPEED_BOOST_*）。
 *                                              ★ 这个号原本是同一位置的
 *                                              "thr_add（加 dev_thr）"，那一版
 *                                              **从没编过、也没上过车**（同一天
 *                                              就改成直接加速了，没有记录流
 *                                              出去），所以直接沿用 21，没有
 *                                              作废槽位。要是哪天发现车上真存
 *                                              过 thr_add 那一版，把这一项在
 *                                              菜单里重设一次就行 —— 两边都是
 *                                              0~几百的数，读进来不会出事，只
 *                                              是含义不对。
 *      22    riselst                         —— 2026-10-05 L-RING（ENTRY_LEFT_RISE）
 *                                              丢左边界时，在 rise 那条上再减的
 *                                              一条（环岛子页；inlost 在入口
 *                                              回升阶段的对应物）
 *      27    devrow                          —— 2026-10-11 前瞻行距起始行
 *                                              上方多少行（normal 子页；偏差取
 *                                              这一行到循线起始行、三角加权）。
 *                                              ★ 拿 27 而不是接在 22 后面拿 23：
 *                                              23~26 原属 menu_runtime_items()
 *                                              里的驱动项（现在只剩 26 的
 *                                              kdadp），都别占。19 是**删掉的**
 *                                              devwin 的旧号，也不捡回来用。
 *      28    idiv                            —— 2026-10-11 内轮降速的分母（normal
 *                                              子页；照参考工程 Control_Step 的
 *                                              "内轮 = 基速 × (1 − (|偏差|−1)/分母)"
 *                                              加回来，见 menu.h 的 MENU_DIFF_DIV_*
 *                                              和 control.h 的「内轮降速」）。
 *                                              ★ 为什么是 28：23~26 归那四条驱动项、
 *                                              27 归 devrow、19 不许捡 —— 接在
 *                                              最大值 27 后面拿 28。
 *                                              ★ 这一项**没接在 22 后面拿 23**，
 *                                              别看着"23~26 里有三个已经不参与计算"
 *                                              就去回收它们的号：老号一改，车上
 *                                              DFLASH 里那些值就会读回别人身上。 */
#define MENU_SLOT_KP                0
#define MENU_SLOT_KD                1
#define MENU_SLOT_SPEED             2
#define MENU_SLOT_MDIFF             3
#define MENU_SLOT_RING_DETECT       4
#define MENU_SLOT_RING_RISE         5
#define MENU_SLOT_RING_IN           6
#define MENU_SLOT_RING_FOUND        7
#define MENU_SLOT_RING_INIF         8
#define MENU_SLOT_RKP               9
#define MENU_SLOT_RKD              10
#define MENU_SLOT_SPEED_BIG        11
#define MENU_SLOT_DEV_THR          12
#define MENU_SLOT_RMDIFF           13
#define MENU_SLOT_RING_INLOST      14
#define MENU_SLOT_DEV_FILT         15
#define MENU_SLOT_RING_ENTRY_GAP   16
#define MENU_SLOT_SHOW_IMAGE       17
#define MENU_SLOT_SHOW_DEBUG       18
#define MENU_SLOT_DEV_ROW          27
#define MENU_SLOT_DIFF_DIV         28
#define MENU_SLOT_RING_SPEED       20
#define MENU_SLOT_SPEED_BOOST      21
#define MENU_SLOT_RING_RISELOST    22
/* 29 = 已发布槽号的最大值 28 再加一（23~26 是 menu_runtime_items() 插的驱动项、
 * 27 / 28 是 devrow / idiv，都不许回收）。 */
#define MENU_SLOT_SHOW_GRAY        29
/* 30 = 已发布槽号的最大值 29 再加一（gray 拿的是 29）。后轮差速总开关（normal
 * 子页的 rwdiff，2026-10-12 加）拿这个新号。 */
#define MENU_SLOT_DIFF_ENABLE      30
/* 31 = rwdiff 的 30 再加一。曝光时间（disp 子页的 expo，2026-10-12 加）拿这个新号。 */
#define MENU_SLOT_EXPOSURE         31
/* 32 = expo 的 31 再加一。蓝牙边界点回传开关（disp 子页的 bt，2026-10-13 加）
 * 拿这个新号（老号一个都没动，见上面槽位那一节的规矩）。 */
#define MENU_SLOT_BT_SEND          32
/* 33 = bt 的 32 再加一。蓝牙调试回传开关（disp 子页的 btdbg，2026-10-14 加）
 * 拿这个新号（老号一个都没动，见上面槽位那一节的规矩）。 */
#define MENU_SLOT_BT_DEBUG         33

/* ================================================================
 *  参数表 —— 上下选择、加减、限幅、显示、DFLASH 读写全部作用在这张表上
 * ================================================================
 *  想加一个可调参数就在这个数组里加一行（见 menu.h 的"怎么再加一个参数"）：
 *  给它一个没用过的存盘槽号（上面那组 MENU_SLOT_*，加在最后）就行。
 *
 *  ★ 表里的行**按页排好序**（2026-09-28 两级改造后的顺序）：
 *      顶层 MENU（5 行）→ normal 子页 → 环岛子页 → 屏幕显示子页
 *    —— 菜单靠这个顺序算"本层有哪几行"（menu_page_range），别把不同层的行混着排。
 *    （**存盘槽号不受这个限制**：它就是为解决"想在中间插一行"才独立出来的，
 *      见上面那组宏。）
 *  ★ 一行有 11 个字段，其中 **page 是"住在哪一页"**（menu_page_range 靠它扫），
 *    **enter_page 是"按 F5 进哪一页"**（只有顶层 ENTER 行有意义）—— 两个别混。
 *  step 是**这一项自己的**步长：kp/kd/rkp/rkd/环岛偏置/偏差阈值/入环门限 gap/
 *  舵机偏差行 devrow 走 1，speed/mdiff（和两个基速）走 100，
 *  devfilt 走 5（0~95 的百分比，走 1 太慢）。
 *  ★ name / desc 有宽度上限：name ≤ 7 个字符（列宽 x=16~71），desc ≤ 20 个
 *    字符（整行宽），见下面的列宏。超了会盖到冒号/值或者跑到屏幕外。 */
typedef struct
{
    const char *name;       /* 屏幕上显示的名字（≤ 7 字符） */
    const char *desc;       /* 选中时屏幕最后一行整句说明（≤ 20 字符） */
    float      *value;      /* 指向参数本体；**preset 那一行是 NULL**（它没有值） */
    float       min;        /* 下限（两条特殊行不用） */
    float       max;        /* 上限（两条特殊行不用） */
    float       step;       /* F2/F4 每按一次改多少（两条特殊行不用） */
    float       dflt;       /* 预设值：DFLASH 没存过 / 存的值不合法 / 按 preset 恢复时用它 */
    uint8       page;       /* 这一行**住在哪一页**（menu_page_enum）——
                             * menu_page_range() 就是按它扫"本页有哪几行"，
                             * 所以它永远是这一行的**归属**，不是"要跳到哪"
                             * （要跳去哪看下面的 enter_page）。 */
    uint8       kind;       /* 这一行是什么种类（menu_row_enum） */
    /* 在 DFLASH 记录里的槽位（上面那组 MENU_SLOT_*）。
     * ★ 只有 kind == MENU_ROW_PARAM 的行读它；特殊行（preset / enter / back）
     *   不占槽，这里填 0 只是个占位，**没有任何地方会读它**（读写两头都用同一句
     *   `kind != MENU_ROW_PARAM` 跳过，改规则要两边一起改）。 */
    uint8       slot;
    /* 顶层入口（kind == MENU_ROW_ENTER）按 F5 要进哪一页。
     * ★ 只有 MENU_ROW_ENTER 的行读它；别的行填 0（= MENU_PAGE_TOP）占位。
     * ★ 为什么不把"要进的页"直接写进 page 字段：page 是**归属**，而
     *   menu_page_range(MENU_PAGE_TOP) 是靠 page 扫出顶层有哪几行的 ——
     *   入口行的 page 要是填成目标子页，顶层就会被扫成空的、菜单只剩子页。
     *   两个意思分开两个字段，才不会互相打架。 */
    uint8       enter_page;
} menu_item_t;

/* 菜单的层级。menu_items[] 的 page 字段用的就是这个，**层级和页是一一对应的**
 * （menu_level 就是"当前在哪一层"，直接拿它当 page 用，不另设一套编号）。
 *
 * ★ 2026-09-28 起是**两级**：顶层 MENU 两个放行口 + 三行入口 + preset，
 *   进去之后才是三个子页。见 menu.h 的"菜单结构"。
 * ★ MENU_PAGE_TOP **必须是 0**：表的行按页排好序，顶层那几行排在最前面，
 *   于是"刚进菜单时光标 = 0"天然就落在顶层的第一个入口上（menu_update 里
 *   menu_sel = 0）。 */
typedef enum
{
    MENU_PAGE_TOP = 0,      /* 顶层：launch / dryrun / normal / ring / disp / preset */
    MENU_PAGE_TUNE,         /* normal 子页：kp / kd / speed / spd_big / spd_add / dev_thr / devfilt / devrow / idiv / rwdiff / mdiff + back（屏幕上还会插进 kdadp 那一行驱动项）*/
    MENU_PAGE_RING,         /* 环岛子页：7 条偏置 + gap + rkp / rkd / rmdiff + rspd + back */
    MENU_PAGE_DISP          /* 屏幕显示子页：img / dbg / gray + back */
} menu_page_enum;

/* 一行的种类 —— 决定 F5 / F2F4 对它干什么、以及它占不占 DFLASH 槽位。
 * ★ 判"是不是普通参数"一律用 kind != MENU_ROW_PARAM，**别再拿 value == NULL
 *   当判据**：这个字段就是给"没有值的特殊行"留的分辨位（现在有 preset /
 *   enter / back 三种，以后再加特殊行还得靠它分辨）。 */
typedef enum
{
    MENU_ROW_PARAM = 0,     /* 普通参数：value 指向本体，F2/F4 改它 */
    MENU_ROW_PRESET,        /* preset（只在顶层）：F5 第一下恢复预设值、第二下存盘 */
    MENU_ROW_ENTER,         /* 顶层入口：value=NULL，page 填 MENU_PAGE_TOP（它住在
                             * 顶层），**要进的子页填在 enter_page 里** ——
                             * F5 进入那一页（光标落在该页第一行） */
    MENU_ROW_BACK,          /* 返回：value=NULL，F5 回上一层。**只剩子页末尾那一条**
                             * （顶层原来那一条 exit 已经删了，见 menu_items） */
    MENU_ROW_LAUNCH,        /* 发车（顶层）：F5 倒数几秒后退出菜单、驱动照常输出 */
    MENU_ROW_DRYRUN         /* 仅图像（顶层）：F5 立刻退出菜单，电机 / 舵机不动 */
} menu_row_enum;

/* 发车延时（秒）：给的是"人走开 / 把车摆正"的时间；dryrun 不倒数（车根本不动）。 */
#define MENU_LAUNCH_DELAY_S         3

/* 环岛偏置那几行的填法：上下限和步长都一样，写成宏免得每行各抄一遍抄错
 * （一行有 11 个字段，错一个很难看出来）。 */
#define MENU_RING_ITEM(name_, desc_, var_, slot_, dflt_)                     \
    { name_, desc_, &(var_), MENU_RING_BIAS_MIN, MENU_RING_BIAS_MAX,         \
      MENU_STEP_FINE, dflt_, MENU_PAGE_RING, MENU_ROW_PARAM, slot_, 0 }

/* 环岛子页那两条环岛 PD（rkp / rkd）的填法：上下限和步长走 kp / kd 那一对
 * （量纲、范围完全一样），页还是 RING —— 所以只是"换个上下限"的一行，
 * 单独开个宏免得把 MENU_RING_ITEM 的偏置口径（0~100）用错到 PD 上。 */
#define MENU_RING_PD_ITEM(name_, desc_, var_, lo_, hi_, slot_, dflt_)        \
    { name_, desc_, &(var_), lo_, hi_,                                       \
      MENU_STEP_FINE, dflt_, MENU_PAGE_RING, MENU_ROW_PARAM, slot_, 0 }

/* 环岛子页的环岛限幅（rmdiff）的填法：**步长走 COARSE**（和 normal 子页的
 * mdiff 一样，按一次 100 —— 限幅是 4000 量级，步长 1 要按 4000 下才调得动），
 * 上下限也和 normal 子页那条共用。单开一个宏就是为了不让步长串到 rkp / rkd 上。 */
#define MENU_RING_LIMIT_ITEM(name_, desc_, var_, lo_, hi_, slot_, dflt_)     \
    { name_, desc_, &(var_), lo_, hi_,                                       \
      MENU_STEP_COARSE, dflt_, MENU_PAGE_RING, MENU_ROW_PARAM, slot_, 0 }

static menu_item_t menu_items[] =
{
    /* ================================================================
     *  顶层 MENU —— 两个放行口 + 三个入口 + preset（2026-09-28 两级改造，
     *  2026-10-12 把 exit 换成 launch / dryrun）
     * ================================================================
     *  这六行就是"按 F5 进菜单看到的第一屏"：
     *    launch / dryrun      → F5 放行回跑车（launch 先倒数 3 秒）
     *    normal / ring / disp → F5 进对应子页（enter_page 字段说进哪一页）
     *    preset               → F5 第一下恢复全部预设值、第二下存盘（防误按）
     *  ★ ENTER 行的 **page 填 MENU_PAGE_TOP（它住在顶层）**、enter_page 才是
     *    目标子页 —— 两个字段别搞混（menu_page_range 靠 page 扫本层有哪几行，
     *    page 填错顶层就会被扫成空的）。
     *  ★ desc 列 = 选中时 y=96 显示的那句话，所以入口行写"里面有什么"、
     *    launch / dryrun 行写"按 F5 干什么"，不用进去/不用试就知道。 */
    /* ★ 顶层现在是 6 行（超一屏，跟着光标滚）：原来那行 exit 已经删掉，
     *   换成 launch / dryrun 两个放行口 —— 离开菜单只有这两条路。
     *   launch 排第一：进菜单时光标归零，正好停在它上面。 */
    { "launch", "F5 = run in 3s",    NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_LAUNCH, 0, 0 },
    { "dryrun", "img only, no motor", NULL, 0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_DRYRUN, 0, 0 },
    { "normal", "kp/kd/speed/mdiff", NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_ENTER,  0, MENU_PAGE_TUNE },
    { "ring",   "ring bias + PD",    NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_ENTER,  0, MENU_PAGE_RING },
    { "disp",   "image / readouts",  NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_ENTER,  0, MENU_PAGE_DISP },
    /* preset：表里**没有值**的行之一（value = NULL）。选中它按 F5：
     *   第一下   = 全部 25 个参数恢复预设值（只改内存，屏幕标 UNSAVED，留在顶层）；
     *   还停在这一行上再按一下 = 存 DFLASH（**留在顶层**，不退菜单）。
     * ★ 第二下不退菜单 —— 退出统一走顶层的 launch / dryrun。
     * 见 menu.h 的"preset 条目"。 */
    { "preset", "F5=presets, F5=save", NULL, 0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_PRESET, 0, 0 },

    /* ---------------- normal 子页：行车参数（preset 挪去顶层了） ----------------
     * 名字列只有 7 个字符宽，所以这一页的 11 条参数 = 环岛外用的那一整套
     * （kp / kd / speed / spd_big / spd_add / dev_thr / devfilt / devrow / idiv / rwdiff / mdiff）。 */
    { "kp",     "diff PD kp",        &menu_kp,         MENU_KP_MIN,         MENU_KP_MAX,         MENU_STEP_FINE,   MENU_KP_DEFAULT,         MENU_PAGE_TUNE, MENU_ROW_PARAM,  MENU_SLOT_KP,        0 },
    { "kd",     "diff PD kd",        &menu_kd,         MENU_KD_MIN,         MENU_KD_MAX,         MENU_STEP_FINE,   MENU_KD_DEFAULT,         MENU_PAGE_TUNE, MENU_ROW_PARAM,  MENU_SLOT_KD,        0 },
    /* speed = 小偏差（直道）基速，spd_big = 大偏差（弯道）基速。两条之间怎么切
     * 在 cpu0_main.c：|偏差| = 0 跑 speed，随偏差线性往 spd_big 掉，|偏差| >= dev_thr
     * 封顶在 spd_big —— 也就是按 |偏差| / dev_thr 线性插值的**斜坡**
     * （2026-10-13 起；10-11 ~ 10-13 中间那版是两档直接切，09-27 之前是一个 if 直接跳）。
     * **环岛内外同一条规则** —— 原来那句"环岛状态（track_in_ring）一律用
     * spd_big" 2026-09-27 已取消。原来是"speed 再减一个
     * 写死的 200"，默认值 900/700/5 就是按那个口径定下来的。
     * ★ 这两条的槽号是**新拿的**（11 / 12，接在 rkd 的 10 后面）：显示上插在
     *   speed 后面，但存盘槽位是独立的一列，所以现有参数的槽号一个都没挪
     *   （见上面槽位那一节 —— 这正是"能在表中间插一行"的用法示例）。 */
    { "speed",  "small-dev base spd", &menu_base_speed, MENU_BASE_SPEED_MIN, MENU_BASE_SPEED_MAX, MENU_STEP_COARSE, MENU_BASE_SPEED_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_SPEED,    0 },
    { "spd_big","big-dev base speed",&menu_speed_big,  MENU_BASE_SPEED_MIN, MENU_BASE_SPEED_MAX, MENU_STEP_COARSE, MENU_BASE_SPEED_BIG_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_SPEED_BIG, 0 },
    /* spd_add（2026-10-01 加）：**偏差稳定加速** —— 最近 10 帧的 |偏差| 都稳定地
     * 落在 5 ~ 15 里（每一帧 ≥ 5、≤ 15，且这 10 帧极差 ≤ 5）时，把这一帧算好的
     * 基速**整体抬一段**（不是改那条斜坡的形状：dev_thr / speed / spd_big 一个字不动）。
     * ★ 这一条**当前不生效**（menu_get_speed_boost() 恒返回 0，cpu0_main.c 也没再
     *   调它 —— 见下面那个函数的注释），菜单项只是留着占槽。
     * ★ 它是**速度**，单位是 PWM 基速（和上面两条一个口径，不是偏差口径像素），
     *   所以步长走 MENU_STEP_COARSE(100)、上下限单独一对（见 menu.h 的
     *   MENU_SPEED_BOOST_*：上界 1000 是照着 PWM 满占空比留余量定的）。
     * ★ 显示上紧跟 spd_big（三条基速摆在一起），存盘槽位是**新拿的 21**（接在
     *   rspd 的 20 后面）—— 现有参数的槽号一个都没挪，用户车上那 21 个已发布
     *   参数照旧读得回来（见槽位那一节）。
     * ★ 判据（10 帧 / 5~15 / 极差 5）和标定建议全写在 menu.h 的
     *   MENU_SPEED_BOOST_* 那一节，这里不重复；消费方只有 cpu0_main.c 一处，
     *   每帧通过 menu_get_speed_boost() 现取（和 menu_get_base_speed() 一个模式）。 */
    { "spd_add","add speed if stable",&menu_speed_boost, MENU_SPEED_BOOST_MIN, MENU_SPEED_BOOST_MAX, MENU_STEP_COARSE, MENU_SPEED_BOOST_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_SPEED_BOOST, 0 },
    { "dev_thr","big dev switch thr",&menu_dev_thr,   MENU_DEV_THR_MIN,    MENU_DEV_THR_MAX,    MENU_STEP_FINE,   MENU_DEV_THR_DEFAULT,    MENU_PAGE_TUNE, MENU_ROW_PARAM,  MENU_SLOT_DEV_THR,  0 },
    /* devfilt（2026-09-28 加）：偏差时间滤波 —— **上一帧占的比重（%）**，
     * 逐帧算 deviation = w × 上一帧 + (1-w) × 本帧裸值，默认 70 = 0.7/0.3。
     * ★ 它是表里**唯一指向 track.c 变量、且只管 NORMAL / CROSS 的参数**：
     *   环岛那几个状态不滤（判据是 track_in_ring，理由见 track.h 的
     *   "偏差时间滤波"）。★ 上限 95 不是 100 的原因见 menu.h 那一段。
     * ★ 槽号 15（接在 inlost 的 14 后面）：显示上插在 dev_thr 和 mdiff 之间，
     *   存盘槽位是独立的一列，现有参数的槽号一个都没挪（见上面槽位那一节）。 */
    { "devfilt","dev LPF last wt%",  &dev_filter_last_pct, MENU_DEV_FILTER_LAST_MIN, MENU_DEV_FILTER_LAST_MAX, MENU_STEP_DEV_FILTER, MENU_DEV_FILTER_LAST_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_DEV_FILT, 0 },
    /* devrow（2026-10-11 加，替换掉原来的 devwin）：**前瞻行距起始行多少行**
     * —— 行号 = 起始行 103 - devrow，偏差取**这一行到循线起始行(103)** 里每一行
     * 「中线 - 屏幕中线」按**三角权重**加权平均（峰在区间正中，除数是权重之和；
     * 2026-10-12 从"往下固定 5 行"一路改成"到循线起始行 + 三角权重"，见 search.h）。
     * 默认 20 → 行号 83（老行窗 60 ~ 103 的中点附近，上车标定起点）。
     * ★ 它指向 search.c 的 dev_row_above（和 devfilt / 环岛偏置一样是"直接改
     *   本体变量"：消费方 dev_from_midline() 每帧现取，不用等退出菜单才生效）。
     *   ★ 跨核提醒：消费方跑在 CPU1（track 的 phase2），写端是 CPU0 的菜单 ——
     *   菜单只在车停住时改（那一刻 trackline() 整段不跑），所以没有"跑着的时候
     *   行被改一半"的竞态，也不需要在 ipc 里传它。
     * ★ 上下限 4 ~ 58、标定方向、和 dev_thr / devfilt 的分工见 menu.h 的
     *   MENU_DEV_ROW_* 那一段。
     * ★ 槽号 27：**新拿的**（19 是删掉的 devwin 的旧号、23~26 是驱动项，都不能占，
     *   见上面槽位那一节）；显示顺序和存盘槽位是两回事，老号一个都没动。 */
    { "devrow", "servo dev row above", &dev_row_above, MENU_DEV_ROW_MIN, MENU_DEV_ROW_MAX, MENU_STEP_FINE, MENU_DEV_ROW_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_DEV_ROW, 0 },
    /* idiv（2026-10-11 加，槽号 28）：内轮降速的分母 —— 偏差一大就把内侧轮按
     * (|偏差|−1)/idiv 降速（外侧保持基速）。变量本体在 control.c，指过去就行。
     * ★ 下界是 1 不是 0（分母 0 = 差速拉满，见 menu.h 的 MENU_DIFF_DIV_*）；
     *   步长 1，预设 40。机制与标定见 control.h 的「内轮降速」。 */
    { "idiv",   "inner wheel divisor", &diff_inner_divisor, MENU_DIFF_DIV_MIN, MENU_DIFF_DIV_MAX, MENU_STEP_FINE, MENU_DIFF_DIV_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_DIFF_DIV, 0 },
    /* rwdiff（2026-10-12 加，槽号 30）：**后轮差速总开关** —— 1 = 按 idiv 降内轮速
     * （和加这条之前一字不差）、0 = 两个后轮都拿基速、整块差速不算。只关差速这一块，
     * 舵机照打。紧挨着 idiv 放（同属"后轮差速"这一摊）。变量本体是上面的 static
     * menu_diff_en，消费方是 control.c 的 diff_turn_control()（每帧现取）。
     * ★ 值只能取 0/1（范围 0~1、步长 1），默认 1 = 开。 */
    { "rwdiff", "rear diff on/off",  &menu_diff_en,    MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_DIFF_ENABLE_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_DIFF_ENABLE, 0 },
    { "mdiff",  "max diff limit",    &menu_max_diff,   MENU_MAX_DIFF_MIN,   MENU_MAX_DIFF_MAX,   MENU_STEP_COARSE, MENU_MAX_DIFF_DEFAULT,   MENU_PAGE_TUNE, MENU_ROW_PARAM,  MENU_SLOT_MDIFF,     0 },
    /* normal 子页的返回项：F5 → 存盘（改过才写）+ 回顶层。见 menu.h 的"菜单结构"。 */
    { "back",   "F5 = back to top",  NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TUNE, MENU_ROW_BACK, 0, 0 },

    /* ---------------- 环岛子页（7 条偏置 + 入环门限 + 基速 + 2 条 PD + 1 条限幅） --
     * **左右环岛共用一套**，方向不在菜单里分、由 track.c 第 6 步那个 switch
     * 用正负号区分（左环岛取负 = 左偏，右环岛取正 = 右偏），所以名字里没有
     * L / R；整句说明里写的是"哪些状态、各自往哪偏"，状态名就是屏幕 "state:"
     * 那行显示的名字（见 track.c 的 get_track_state_name()），拿到车上对得上。
     * 变量本体在 track.c，默认值和完整对照表在 track.h 的"环岛偏置"一节；
     * 这里只填菜单要用的：名字、整句说明、值指针、默认值。 */
    MENU_RING_ITEM("detect", "L_DET + / R_DET -",    ring_bias_detect, MENU_SLOT_RING_DETECT, MENU_RING_DETECT_DEFAULT),
    MENU_RING_ITEM("rise",   "L-RING - / R-RING +",  ring_bias_rise,   MENU_SLOT_RING_RISE,   MENU_RING_RISE_DEFAULT),
    MENU_RING_ITEM("in",     "L_in - / R_in +",      ring_bias_in,     MENU_SLOT_RING_IN,     MENU_RING_IN_DEFAULT),
    MENU_RING_ITEM("found",  "LFOUND +",             ring_bias_found,  MENU_SLOT_RING_FOUND,  MENU_RING_FOUND_DEFAULT),
    MENU_RING_ITEM("inif",   "L_in LF mode: -",      ring_bias_inif,   MENU_SLOT_RING_INIF,   MENU_RING_INIF_DEFAULT),
    /* inlost（2026-09-27 加）：它是上面的 inif 的**追加量** —— 只有循左线模式
     * 下**本帧没找到左边界**时才从 inif 上再减它（见 track.c 第 6 步 LEFT_INSIDE
     * 那一支）。所以它紧跟 inif 排在后面，两者一起看：
     *    左边界在   → -inif
     *    左边界丢了 → -inif - inlost
     * 默认 0 = 不额外偏，逐帧行为和加它之前一样。 */
    MENU_RING_ITEM("inlost", "L_in LF no left -",    ring_bias_inlost, MENU_SLOT_RING_INLOST, MENU_RING_INLOST_DEFAULT),
    /* riselst（2026-10-05 加）：上面 inlost 在**入口回升阶段**的对应物 ——
     * ENTRY_LEFT_RISE 下**本帧没找到左边界**时，从 rise 那条上再减它
     * （见 track.c 第 6 步 ENTRY_LEFT_RISE 那一支）。所以它紧跟 rise 语义、
     * 排在 inlost 后面（两条追加量相邻，一起看）：
     *    L-RING 左边界在   → -rise
     *    L-RING 左边界丢了 → -rise - riselst
     * ★ 显示名 7 个字符（riselst），正好卡在名字列宽度上（见上面"名字列只有
     *   7 个字符宽"）。
     * ★ 默认 0 = 这一条不加；但注意配套的状态机改动本身已经改了丢线帧的行为
     *   （原来丢线回 DETECT 加 +detect，现在留 RISE 加 -rise），见 menu.h 的
     *   MENU_RING_RISELOST_DEFAULT。 */
    MENU_RING_ITEM("riselst","L-RING no left -",     ring_bias_riselost, MENU_SLOT_RING_RISELOST, MENU_RING_RISELOST_DEFAULT),

    /* gap（2026-09-28 加）：入环宽度门限（像素）。环岛子页里**唯一一条不是偏置的
     * 参数** —— 它不产生偏差，而是决定 ENTRY_LEFT_DETECT 放不放车进环：起始行
     * 的左右边界间距 < 它才放行进 ENTRY_LEFT_RISE 循左线（判据本体在 track.c
     * 的 ENTRY_LEFT_DETECT 分支，变量本体是 track.c 的 ring_entry_gap_max）。
     * ★ 排在 7 条偏置之后、环岛那套 PD 之前：前 8 条都是"入环判据 + 各阶段往哪偏"，
     *   后三条是"环岛里怎么出力"，分界线正好在这。
     * ★ 上下限 / 默认值 / 两端的"禁用值"见 menu.h 的 MENU_RING_ENTRY_GAP_* 那一段。
     * ★ 槽号 16：接着 devfilt 的 15 往后拿（显示顺序和存盘槽位是两回事，见上面
     *   槽位那一节）；老号一个都没动。 */
    { "gap",    "ring entry width max", &ring_entry_gap_max, MENU_RING_ENTRY_GAP_MIN, MENU_RING_ENTRY_GAP_MAX, MENU_STEP_FINE, MENU_RING_ENTRY_GAP_DEFAULT, MENU_PAGE_RING, MENU_ROW_PARAM, MENU_SLOT_RING_ENTRY_GAP, 0 },

    /* rspd（2026-10-01 加）：环岛**整段**的基速。
     * 本帧在环岛上（判据 track.h 的 track_in_ring：入口检测 / 回升 / 环内 /
     * 出环确认整段，不只是 L_in / R_in）就直接用它，**不看偏差、也不走
     * speed / spd_big 那条斜坡** —— 把 2026-09-27 取消掉的"环岛专属基速"按可调
     * 参数的形式加回来，消费方在 cpu0_main.c 的基速那一段。
     * ★ 和 normal 子页的 speed / spd_big 共用上下限和步长（0~4000、走 100）：
     *   它就是同一量纲（PWM 基速）的第三条，只是作用域不同（环岛里 / 外）。
     * ★ 名字取 rspd 是为了和 normal 子页的 speed 在屏幕上**一眼分得开**
     *   （名字列只有 7 个字符宽，写不下 "ring_speed" 这种长的），和 rkp / rkd /
     *   rmdiff 同一套前缀。
     * ★ 默认 700 = 取消之前环岛里实际跑的那个速度（原 spd_big 的默认值）；
     *   值不改就一直是这条，**没有"关闭"档** —— 上下限、标定方向、为什么默认是
     *   700 见 menu.h 的 MENU_RING_SPEED_* 那一段。
     * ★ 槽号 20：接着 devwin 的 19 往后拿（显示顺序和存盘槽位是两回事，见上面
     *   槽位那一节）；老号一个都没动。 */
    { "rspd",   "ring base speed",   &menu_ring_speed, MENU_BASE_SPEED_MIN, MENU_BASE_SPEED_MAX, MENU_STEP_COARSE, MENU_RING_SPEED_DEFAULT, MENU_PAGE_RING, MENU_ROW_PARAM, MENU_SLOT_RING_SPEED, 0 },

    /* ---- ring 子页最后三条：环岛那一套 PD + 限幅（2026-09-27 加）----
     * 调的是 diff_turn 的 kp_ring / kd_ring / max_diff_ring，管"环岛那几个状态
     * 用多大的 kp/kd、差速最多给多少"（哪些状态算环岛见 track.h 的 track_in_ring）。
     * 和 normal 子页的 kp / kd / mdiff 是**各管一摊**：正常循迹改那一页那三条，
     * 环岛里改这三条，互不影响。
     * ★ 名字取 rkp / rkd / rmdiff 是为了和 normal 子页的 kp / kd / mdiff 在屏幕上
     *   **一眼分得开**（名字列只有 7 个字符宽，写不下 "kp_ring" 这种长的）。
     * ★ 上下限和默认值都和 normal 子页对应的那一条**完全一致**（kp/kd 走 MENU_KP_MIN/
     *   MAX、MENU_KD_MIN/MAX，限幅走 MENU_MAX_DIFF_MIN/MAX），所以拆开之后
     *   不调它们时逐帧行为一字不变。
     * ★ 槽号 9 / 10 / 13：前两个加的时候存盘还是"按下标紧凑编号"，只能接在
     *   5 条偏置（4~8）后面；rmdiff 是有了槽位列之后加的，接着往后拿 13。
     * ★ inlost 拿的是 14、riselst 拿的是 22（都是往后一个新号）—— 它们显示上
     *   插在相应偏置后面，存盘槽位却是独立的一列，所以 7 条偏置里只有这两条
     *   和别的偏置不连续，两边互不影响（见上面槽位那一节的规矩）。 */
    MENU_RING_PD_ITEM("rkp",   "ring PD kp",        menu_kp_ring,    MENU_KP_MIN, MENU_KP_MAX, MENU_SLOT_RKP,    MENU_RKP_DEFAULT),
    MENU_RING_PD_ITEM("rkd",   "ring PD kd",        menu_kd_ring,    MENU_KD_MIN, MENU_KD_MAX, MENU_SLOT_RKD,    MENU_RKD_DEFAULT),
    MENU_RING_LIMIT_ITEM("rmdiff","ring max diff",  menu_mdiff_ring, MENU_MAX_DIFF_MIN, MENU_MAX_DIFF_MAX, MENU_SLOT_RMDIFF, MENU_MAX_DIFF_RING_DEFAULT),
    /* 环岛子页的返回项 */
    { "back",   "F5 = back to top",  NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_RING, MENU_ROW_BACK, 0, 0 },

    /* ---------------- 屏幕显示子页（2026-09-28 加） ----------------
     * 两个 0/1 开关，管跑车页往屏幕上写的两组东西：
     *   img —— 图像区那一整块（二值图 + 压在它上面的边线/中线/拐点/斑马线带）
     *   dbg —— y=64/80/96/112 那四行调试读数
     * ★ 默认都是 1 = 现在的行为；两个都不调时逐帧画面一字不变。
     * ★ 取值口径、管的调用清单、以及"关掉之后为什么不会留残字"都在 menu.h 的
     *   "屏幕显示"那一节；消费方是 track.c 第 7 步和 cpu0_main.c 的读数行，
     *   两处都每帧调 menu_show_image() / menu_show_debug() 现取。
     * ★ 值只能取 0 或 1（范围 0~1、步长 1）—— 用 F2/F4 一按就翻。
     * ★ 槽号 17 / 18：接着 gap 的 16 往后拿。 */
    { "img",    "live image on/off", &menu_show_img, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_SHOW_IMAGE_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_SHOW_IMAGE, 0 },
    { "dbg",    "readouts on/off",   &menu_show_dbg, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_SHOW_DEBUG_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_SHOW_DEBUG, 0 },
    /* gray（2026-10-12 加）：底图换成**二值化前**的原始灰度图（mt9v03x_image），
     * 调曝光 / 看阈值切在哪条线上时用。img = 0 时它没意义（整块都不画）。 */
    { "gray",   "raw gray vs binary", &menu_show_gry, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_SHOW_GRAY_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_SHOW_GRAY, 0 },
    /* expo（2026-10-12 加，槽号 31）：**曝光时间** —— 值越大图像越亮，直接写摄像头
     * （mt9v03x_set_exposure_time()）。和上面三个 0/1 开关不同：它不是在屏幕上画什么，
     * 而是改摄像头的成像本身；改完**立刻**写（menu_apply_exposure()），不像别的参数
     * 等退出菜单。范围 10~1000、步长 10、默认 200（= 库里的 MT9V03X_EXP_TIME_DEF）。
     * 变量本体是上面的 static menu_exposure；机制 / 标定见 menu.h 的"曝光时间"一节。 */
    { "expo",   "camera exposure time", &menu_exposure, MENU_EXPOSURE_MIN, MENU_EXPOSURE_MAX, MENU_EXPOSURE_STEP, MENU_EXPOSURE_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_EXPOSURE, 0 },
    /* bt（2026-10-13 加，槽号 32）：**蓝牙边界点回传开关** —— 1 = trackline() 每帧
     * 把「前瞻行以下」的 L_edge / R_edge 用 UART2（P10_5 / P10_6，115200）以 ASCII
     * 文本发出去（给上位机画边线），0（默认）= 一个字节都不发。
     * ★ 和 img / dbg / gray 一样是 0/1 开关（F2/F4 一按就翻），变量本体是上面的
     *   static menu_bt_on；消费方是 search.c 的 bt_send_boundary()（每帧现取）。
     * ★ 默认 0：UART 阻塞发送会拖慢帧率，只在要看上位机时开（见 menu.h 的那一节）。 */
    { "bt",     "bt boundary on/off", &menu_bt_on, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_BT_SEND_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_BT_SEND, 0 },
    /* btdbg（2026-10-14 加，槽号 33）：**蓝牙调试回传开关** —— 1 = cpu0_main.c 每帧
     * 在 diff_turn_control() 之后把「本帧偏差 / 状态机状态 / PD 输出」用 UART2
     * （P10_5 / P10_6，115200）以 ASCII 文本发出去（一行 "D <dev> <STATE> <pd>"），
     * 0（默认）= 一个字节都不发。
     * ★ 和 bt 是**两个独立开关**（各占一路开关、各有自己的槽）：bt 发的是边界点数组、
     *   在 trackline() 里发；btdbg 发的是偏差/状态/PD 输出、在 cpu0_main.c 里、
     *   diff_turn_control() 之后发。两个都开时共用 UART2，行交替出现，按行首字符区分。
     * ★ 变量本体是上面的 static menu_bt_dbg_on；消费方是 cpu0_main.c（每帧现取）
     *   调 search.c 的 bt_send_debug()。
     * ★ 默认 0：UART 阻塞发送会拖慢帧率，只在要看上位机时开（见 menu.h 的那一节）。 */
    { "btdbg",  "bt dev/state/pd",   &menu_bt_dbg_on, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_BT_DEBUG_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_BT_DEBUG, 0 },
    /* 屏幕显示子页的返回项 */
    { "back",   "F5 = back to top",  NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_DISP, MENU_ROW_BACK, 0, 0 },
};

/* 静态表几行（现在 38：顶层 6 + normal 12 + 环岛 13 + 屏幕 7 —— 屏幕那页是
 * img / dbg / gray / expo / bt / btdbg / back）。
 * ★ 这里原来写的是"36 … 屏幕 5"，那是加 bt 之前（2026-10-13）的数，加 bt 那次
 *   忘了跟着改 —— 2026-10-14 加 btdbg 时按实际表数（数行得到 38）一并修正。
 * ★ **运行表**比它少 2 行（menu_runtime_items() 去掉 spd_add / mdiff / rmdiff、
 *   插进 kdadp）—— 那个数是 MENU_RUNTIME_NUM，遍历运行表一律用它。
 * 写成 sizeof 而不是硬编码：加一行参数这里自动跟着变，不会漏。
 * ★ 它同时是 DFLASH 记录里 value[] 的长度（见 menu_flash_t）—— 槽号必须小于
 *   它，所以加参数时这里是自动跟着长的，不会因为忘了改而出事。 */
#define MENU_ITEM_NUM               (sizeof(menu_items) / sizeof(menu_items[0]))

/* 运行表的行数 = menu_runtime_items() 真正填进来的行数
 * （静态表去掉 spd_add / mdiff / rmdiff 三行、插进 kdadp 一行 → 表行数 − 2）。
 * ★ **所有遍历运行表的地方都要用它**，不能用 MENU_ITEM_NUM：数组按 MENU_ITEM_NUM
 *   开，多遍历几格就会读到零初始化的尾巴 —— kind 是 0（== MENU_ROW_PARAM）、
 *   value 是 NULL，当场解引用空指针。
 * ★ 它同时是 DFLASH 记录里 rows 的当前值（见 menu_flash_save）。 */
#define MENU_RUNTIME_NUM            (MENU_ITEM_NUM - 2u)

/* 当前选中的是第几项（menu_items[] 的**全局下标**）。进菜单时归零 = 顶层的
 * 第一个入口（normal），因为表的行是按页排好序的、顶层排在最前面，见 menu_update()。
 * ★ 不变式：menu_sel 永远落在 menu_level 那一层里 —— 只有两个地方会改它，
 *   一处是"层内移动"（menu_item_next/prev），一处是"切层"（进子页 / 回顶层 /
 *   退出），两处都同时改 menu_level 和 menu_sel。 */
static uint8 menu_sel = 0;

/* 当前在哪一层（值就是 menu_page_enum）。顶层 = MENU_PAGE_TOP，进子页时改成
 * 该子页的页号。★ 它和"选中项住在哪一页"是同一个东西（menu_sel 那一行的
 * page 字段），所以 menu_draw() 直接用 menu_level 画页头、算本层行范围，
 * 不去读 menu_items[menu_sel].page —— 少一处可能对不上的地方。 */
static uint8 menu_level = MENU_PAGE_TOP;

/* 顶层光标的位置（menu_sel 在顶层时的值）。从子页按 back 回顶层时用它把光标
 * 放回"刚才进去的那一行"，不用重新从上往下找。 */
static uint8 menu_top_sel = 0;

/* 1 = 进菜单后改过值、还没写 DFLASH。除了屏幕上那个 UNSAVED，它还是
 * menu_save_if_dirty() 的判据（**没改过就不写**，省一次几十毫秒的擦写）。
 * ★ 上下移动选择**不算**改动，不碰这个标志；按 preset 恢复预设值**算**改动。
 * ★ 写盘成功那一刻清 0（在 menu_save_if_dirty() 里），所以屏幕上的
 *   UNSAVED → saved 就是"已经进 DFLASH 了"的可靠提示。 */
static uint8 menu_dirty = 0;

/* preset 那一行的"第几下"：0 = 还没按过（这一下 = 恢复预设值），
 * 1 = 这一趟停在 preset 上已经恢复过了（这一下 = 存盘，留在顶层）。
 * ★ 光标一离开 preset 行就清 0（转回来再按还是"第一下"），进菜单 / 切层时也清 0。 */
static uint8 menu_preset_done = 0;

/* 按下事件锁存表：中断里置 1（menu_key_scan），主循环消费后清 0。
 * ★ volatile：写端在 1ms 中断里，读端在主循环里，不写的话编译器可能把
 *   主循环里那个"看起来没被改过"的读缓存到寄存器里，事件就永远看不见了。 */
static volatile uint8 key_event[KEY_NUMBER];

/* ================================================================
 *  参数 → DFLASH
 * ================================================================ */

/* 存进 DFLASH 一条记录：第 0 个字是有效性标记，第 1 个字是**表行数**（槽位自检
 * 用），后面依次是**带值的参数**。用 union 而不是直接按字节摆：两个视图共用
 * 同一块内存，字数和结构体不可能对不上（成员都是 4 字节，没有填充）。
 *
 * 槽位**不是**按顺序推出来的，而是由每一项自己的 slot 字段**明确指定**
 * （表里倒数第二列，号在本文件上面那组 MENU_SLOT_* 里，只增不改）：
 * **跳过所有非参数行**（preset / enter / back，它们没有值），
 * value[菜单项->slot] 就是那一项的存盘位置。
 * ★ 这样设计是为了"能在表中间插一行而不动别人的存盘位置"（2026-09-27）：
 *   按下标紧凑编号时，插一行会把后面所有参数的槽号往后挤，旧记录里那些值
 *   就会被当成别的参数读进来。
 * ★ value[] 的长度按**表的行数**开，不是按参数个数：多出来的那几个槽
 *   （特殊行不占槽）永远不写（写的时候按 0xFF = NaN 填，见 menu_flash_save），
 *   所以只要槽号 < 行数就绝不会写到数组外面去。
 *
 * ★ 为什么还记着 rows：**光靠 magic 挡不住"参数个数/位置变过"** —— 加过参数
 *   之后，旧记录里同样是合法 float 的那几个字会被当成新参数读进来，屏幕上是
 *   "看着正常、其实是别的参数的值"，最难查（2026-09-26 就踩过一次：环岛偏置
 *   错位到空槽上，显示 0.0，而 0.0 在 [0,100] 里完全合法）。
 *   现在上电先比一次 rows：对不上就只认前 MENU_FLASH_LEGACY_SLOTS 个槽，其余
 *   一律回默认值。所以以后**加参数不用再记着换 magic 版本位**，布局一变 rows
 *   就变、旧记录自己会退默认值。 */
typedef union
{
    struct
    {
        uint32 magic;                   /* 必须等于 MENU_FLASH_MAGIC 才算有效 */
        uint32 rows;                    /* 记录里的表行数（= 当时的 MENU_RUNTIME_NUM） */
        float  value[MENU_ITEM_NUM];    /* 按各项的 slot 直接找位置，见上 */
    } field;
    uint32 word[2 + MENU_ITEM_NUM];
} menu_flash_t;

/* 记录占几个 uint32（= flash_read_page / flash_write_page 的 len）。
 * 写成 sizeof 而不是硬编码：表的行数变了这里自动跟着变，不会漏。 */
#define MENU_FLASH_WORDS            (sizeof(menu_flash_t) / sizeof(uint32))

/* 旧记录里，**槽号小于它的那些项可以照旧信任**。
 *
 *   0~2   kp / kd / speed      —— 从最早那一版起就是这几个号（speed 的**含义**
 *                                 2026-09-27 收窄成"小偏差基速"，值本身同源）
 *   3     mdiff
 *   4~8   detect / rise / in / found / inif（加环岛页那一版）
 *   9~10  rkp / rkd（2026-09-27 分两套 PD）
 *   11~14 spd_big / dev_thr / rmdiff / inlost
 *   15    devfilt（2026-09-28）
 *   16    gap（2026-09-28）
 *   17/18 img / dbg（2026-09-28 两级改造那一版）
 *   —— 号一个没挪过，所以 rows 对不上时，前 19 个槽按老规矩读、再往后的一律回
 *   默认值：既不会把错位的值当参数用，也不至于把之前调好的 kp/kd 和一条条
 *   标定出来的环岛偏置一起丢掉。
 *
 * ★ 这个数**跟着"已发布的槽号"往上加**，加的时候只要新参数的号在老号之后
 *   （现在新的是 17 / 18 / 19），老号的含义没变，就该一起放宽。历史上：
 *     4 → 9（2026-09-27 加 rkp/rkd：表行数 10 → 12）
 *     9 → 11（2026-09-27 加 spd_big/dev_thr：表行数 12 → 14）
 *     11 → 15（2026-09-28 加 devfilt 时把 11~14 —— spd_big / dev_thr /
 *              rmdiff / inlost —— 一起收了进来）：加 rmdiff(13) 和 inlost(14)
 *              的那两次都**忘了抬这个数**，于是它们一直落在"旧记录一律退默认值"
 *              那一档里。加 devfilt 会让表行数从 16 变成 17，**上一版固件在车上
 *              存下的记录**（槽 0~14 全是有效值）会因此 rows 对不上 —— 按老常数
 *              只认 0~10，现场调好的 spd_big / dev_thr / rmdiff / inlost 会被
 *              一起退回默认值。抬到 15 就不会：这几个号从加它们那一版起就没挪过，
 *              旧记录里读回来的一定是它们自己的值。
 *              （更老的记录 —— 那几个槽根本没被写过 —— 读出来是擦除态 0xFF
 *               → NaN → 照样退默认值，两种写法在那种记录上才是一致的。）
 *     15 → 16（2026-09-28 加 gap）：表行数 17 → 18，gap 拿新号 16 —— 旧记录里
 *              没有这个槽，它退默认值 124（= 改菜单之前那个宏的值），逐帧行为不变；
 *              0~15 那 16 个槽（含刚加的 devfilt）照旧读得回来。
 *     16 → 17（2026-09-28 加 img/dbg）：表行数 18 → **27**（两级改造：多了顶层
 *              5 行、三个 back 行，都不是参数、不占槽），新参数 img(17) / dbg(18)
 *              在旧记录里没有槽 → 退默认 1.0（= 现在的行为）。抬到 17 是让
 *              0~16 那 **17 个已发布参数的槽全部照旧读得回来** —— 用户车上那份
 *              记录里 kp/kd/speed/spd_big/dev_thr/devfilt/mdiff + 环岛偏置 +
 *              gap + rkp/rkd/rmdiff 一个都不能丢。
 *     17 → 19（2026-09-30 加 devwin）：表行数 27 → **28**，devwin 拿新号 19 ——
 *              旧记录里没有这个槽，它退默认 37.0（= 改菜单之前那个行窗 60~103，
 *              44/120 ≈ 37%），逐帧偏差不变。抬到 **19**（= 已发布槽号的最大值
 *              18 再加一）是为了让 img(17) / dbg(18) 也进"照旧读得回来"那一档：
 *              它们从上一版起就已经在车上存过了（用户特意关掉 dbg 的配置不能
 *              因为这次加参数被重置回 1），而更老的记录里那两个槽是 0xFF（空槽）
 *              → NaN → 照样退默认 1.0，两种记录都安全。
 *     19 → 20（2026-10-01 加 rspd）：表行数 28 → **29**，rspd 拿新号 20 ——
 *              旧记录里没有这个槽，它退默认 700.0（= 取消环岛专属基速之前
 *              环岛里实际跑的那个速度）。抬到 **20**（= 已发布槽号的最大值 19
 *              再加一）是为了让 devwin(19) 也进"照旧读得回来"那一档：它从
 *              2026-09-30 那一版起就已经在车上存过（用户标定好的行窗不能因为
 *              这次加参数被重置回 37），而更老的 27 行那一版记录里第 19 个槽
 *              是 0xFF（空槽）→ NaN → 照样退默认 37.0，两种记录都安全。
 *     20 → 21（2026-10-01 加 spd_add）：表行数 29 → **30**，spd_add 拿新号 21 ——
 *              旧记录里没有这个槽，它退默认 200.0。抬到 **21**（= 已发布槽号的
 *              最大值 20 再加一）是为了让 rspd(20) 也进"照旧读得回来"那一档：
 *              它从上一版起就已经在车上存过（用户按环岛手感标定好的那条基速
 *              不能因为这次加参数被重置回 700），而更老的 28 行那一版记录里
 *              第 20 个槽是 0xFF（空槽）→ NaN → 照样退默认 700.0，两种记录都安全。
 *     21 → 22（2026-10-05 加 riselst）：表行数 30 → **31**，riselst 拿新号 22 ——
 *              旧记录里没有这个槽，它退默认 0.0（= 这一条不加）。抬到 **22**
 *              （= 已发布槽号的最大值 21 再加一）是为了让 spd_add(21) 也进
 *              "照旧读得回来"那一档：它从上一版起就已经在车上存过（用户标定好
 *              的那段提速不能因为这次加参数被重置回默认），而更老的 29 行那一版
 *              记录里第 21 个槽是 0xFF（空槽）→ NaN → 照样退默认值，两种记录都安全。
 *   每次都是"新参数拿新号、老号不动"，所以旧记录里的值原样读得回来，
 *   只有新号那几个槽退默认值（读到的字是擦除态 0xFF → NaN → menu_pick 退默认值）。
 * ★ 要是哪天把**已有的号改了**（大忌，见上面槽位那一节），这个常数就不再成立，
 *   得连注释一起重写。
 * ★ 2026-10-13 加 bt(槽32) 时把它从 22 抬到 **32**（= 当时已发布槽号的最大值 31
 *   再加一），照 menu.h "怎么再加一个参数"那一条的规矩：让这次之前已发布的号
 *   （20 ~ 31）也留在"旧记录照旧读"那一档里。它只在 magic = 0x50445432 的**旧
 *   记录**上被用到（见 menu_flash_load 的那条自检），那些槽在旧记录里本来就是
 *   空槽 0xFF → NaN → 退默认，所以抬它**不改变任何实际取值**，只是保持
 *   "已发布的号都进这一档"这条不变式。
 * ★ 2026-10-14 加 btdbg(槽33) 时把它从 32 抬到 **33**（= 已发布槽号的最大值 32
 *   再加一），规矩和理由同上一段：让 bt(32) 也进"旧记录照旧读"那一档。 */
#define MENU_FLASH_LEGACY_SLOTS     33

/* 记录里"运行表行数"的**可接受历史值**：行数与当前表对不上的记录，只有 rows 等于
 * 下面几个数之一才照旧读回来（见 menu_flash_load 的那道槽位自检）。行数对不上又不在
 * 这一组里的记录，**整份**退默认值（不是逐项退）。
 *   35 = 加 btdbg(槽33) 之前那一版（运行表 35 行，2026-10-13 加完 bt 之后）
 *   34 = 加 bt(槽32) 之前那一版（运行表 34 行，2026-10-12 加完 rwdiff/expo 之后）
 * ★ 2026-10-14 加 btdbg(槽33) 把运行表从 35 抬到 **36** 行。车上的固件可能还停在
 *   35 / 34 这两版上 —— 只认一个的话另一种会整份退默认值，把用户标定好的
 *   kp/kd/环岛偏置/两条基速一次全丢。三版的槽号完全一样、新号 33 在旧记录里
 *   都是空槽（0xFF → NaN → 退默认），所以同时认它们是安全的。
 *   （按"只留最近两个上一版值"的老规矩：上一版 34 收掉、往前挪一格。） */
#define MENU_FLASH_ROWS_PREV        35u
#define MENU_FLASH_ROWS_PREV2       34u

/*
 * menu_clamp — 把值夹到 [lo, hi]
 *
 *   NaN 走不到这里：值要么来自表里的默认值，要么来自 menu_pick() —— 后者用
 *   **位判断**把 NaN 挡在门外（见下）。这里就按普通比较写。
 */
/* 函数内构造运行菜单，保留原全局表和头文件布局。旧差速项不再进入运行表。
 * ★ 2026-10-12：原来插在 normal 子页里的四条驱动项，mslow / mfast / mfloor 三条
 *   已经删掉（`diff_turn_control()` 改用 idiv 那套之后它们本来就没消费方了），
 *   只剩 kdadp。数量变了 → **MENU_RUNTIME_NUM 跟着变**（表行数 − 2）。 */
static menu_item_t *menu_runtime_items(void)
{
    static menu_item_t items[MENU_RUNTIME_NUM];
    static float drive_kd_adapt = 0.0f;
    static uint8 initialized = 0;
    uint32 i, n = 0;
    if (initialized)
        return items;

    for (i = 0; i < MENU_ITEM_NUM; i++)
    {
        menu_item_t item = menu_items[i];
        if (item.kind == MENU_ROW_PARAM &&
            (item.slot == MENU_SLOT_SPEED_BOOST ||
             item.slot == MENU_SLOT_MDIFF || item.slot == MENU_SLOT_RMDIFF))
            continue;

        if (item.page == MENU_PAGE_TUNE && item.kind == MENU_ROW_BACK)
        {
            /* 槽号 26 是它原来那个，**不许改**（老号一改，车上 DFLASH 里的值就
             * 读回别人身上）。23 / 24 / 25 原属 mslow / mfast / mfloor，随它们一起
             * 作废、不再回收。 */
            const menu_item_t control =
                { "kdadp", "kd adapt at dev_thr", &drive_kd_adapt, 0.0f, 15.0f, 0.1f, 0.0f, MENU_PAGE_TUNE, MENU_ROW_PARAM, 26, 0 };
            items[n++] = control;
        }

        if (item.kind == MENU_ROW_PARAM)
        {
            if (item.slot == MENU_SLOT_KP || item.slot == MENU_SLOT_RKP)
            {
                item.dflt = 0.9f;
                item.step = 0.1f;
                item.desc = "servo PD kp";
                if (item.slot == MENU_SLOT_KP) item.name = "skp";
            }
            else if (item.slot == MENU_SLOT_KD || item.slot == MENU_SLOT_RKD)
            {
                item.dflt = 0.6f;
                item.step = 0.1f;
                item.desc = "servo PD kd";
                if (item.slot == MENU_SLOT_KD) item.name = "skd";
            }
            else if (item.slot == MENU_SLOT_SPEED || item.slot == MENU_SLOT_SPEED_BIG ||
                     item.slot == MENU_SLOT_RING_SPEED)
                item.max = 10000.0f;
            else if (item.slot == MENU_SLOT_RING_FOUND)
                item.desc = "LFOUND + / RFOUND -";
            else if (item.slot == MENU_SLOT_RING_INIF)
                item.desc = "L_in LF- / R_in RF+";
            else if (item.slot == MENU_SLOT_RING_INLOST)
                item.desc = "inside lost L- / R+";
            else if (item.slot == MENU_SLOT_RING_RISELOST)
                item.desc = "rise lost L- / R+";
        }
        else if (item.page == MENU_PAGE_TOP && item.kind == MENU_ROW_ENTER &&
                 item.enter_page == MENU_PAGE_TUNE)
            item.desc = "servo + motor PD";
        items[n++] = item;
    }
    initialized = 1;
    return items;
}

float menu_get_drive_param(uint8 param)
{
    menu_item_t *items = menu_runtime_items();
    uint32 i;
    if (param >= 4) return 0.0f;
    for (i = 0; i < MENU_RUNTIME_NUM; i++)
        if (items[i].kind == MENU_ROW_PARAM && items[i].slot == (uint8)(23 + param))
            return *items[i].value;
    return 0.0f;
}

static float menu_clamp(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/*
 * menu_pick — 从 DFLASH 读出来的值里挑：合法就用它，不合法用默认值
 *
 *   不合法有两条：
 *     1) 非数（NaN）：空 DFLASH 读出来是全 0xFF，当 float 就是 NaN；写记录时
 *        留空的槽也是按 0xFF 写的，读回来同样走这条；
 *     2) 落在 [lo, hi] 之外：脏数据、被别的程序写过、或者 ±Inf
 *        （0x7F800000 / 0xFF800000，尾数全 0，被下面那条范围判断挡掉）。
 *
 *   ★ NaN 用**位判断**而不是 `v != v`、也不是靠浮点比较"遇 NaN 恒为假"：
 *     位判断不看浮点语义，编译器就算按 fast-math（假设没有 NaN）优化也动不了
 *     它。这条是"旧记录 / 空槽 / 断电写坏一半"不会把坏值带上车的最后一道闸，
 *     不该交给浮点比较去保证。
 *   ★ 是**逐项**退，坏了一项不影响其他项。
 */
static float menu_pick(float v, float lo, float hi, float fallback)
{
    union { float f; uint32 u; } bits;

    bits.f = v;

    /* 指数全 1 且尾数非 0 = NaN（尾数为 0 的是 ±Inf，交给下面的范围判断） */
    if ((bits.u & 0x7F800000u) == 0x7F800000u && (bits.u & 0x007FFFFFu) != 0u)
        return fallback;

    if (v < lo || v > hi)
        return fallback;

    return v;
}

/* 全部参数回到各自的**预设值**（= 表里的 dflt）。
 *
 *   三个地方调它：没存过记录 / magic 对不上（含旧格式）、槽位自检不过、
 *   以及**用户在菜单里按了 preset 条目**。
 *
 *   ★ 只有 kind == MENU_ROW_PARAM 的行才动，**非参数行（preset / enter / back）
 *     一律跳过** —— 下面三个函数（defaults / flash_load / flash_save）用的是
 *     **同一个跳过规则**，改规则要三处一起改（否则槽位编号会错开）。 */
static void menu_load_defaults(void)
{
uint32 i;

    for (i = 0; i < MENU_RUNTIME_NUM; i++)
    {
        if (menu_runtime_items()[i].kind != MENU_ROW_PARAM)   /* preset 行：没有值 */
            continue;

        *menu_runtime_items()[i].value = menu_runtime_items()[i].dflt;
    }
}

/*
 * menu_flash_load — 从 DFLASH 读回参数
 *
 *   返回 1 = 这一页存过本模块的记录（各项已逐项校验并填进内存）；
 *   返回 0 = 没存过 / 旧格式 / 被别的程序写过 —— 全部参数都已经回到默认值。
 *   两种情况调用方都不用再做什么，menu_init() 拿返回值为准只是为了日志好看。
 *
 *   ★ 逐项校验是按表走的：每一项各自落在自己的 [MIN, MAX] 里才认，坏的那一项
 *     单独退回默认值、不牵连其他项。
 *   ★ 再加一道**槽位自检**（见下面 rows）：记录里的行数和现在这张表对不上，
 *     说明这份记录是"参数个数/位置和现在不一样"的时候存的 —— 这时只有槽号
 *     小于 MENU_FLASH_LEGACY_SLOTS 的那些项（号从没挪过）照旧读，其余一律回
 *     默认值。光靠 [MIN,MAX] 校验挡不住这种错位：错位的值往往也是合法 float
 *     （最坏就是 0.0），读进来就是"看着正常、其实是错的"。
 *   ★ 每一项读的是 rec.field.value[menu_items[i].slot] —— 位置由那一行自己的
 *     槽号决定，不再按下标顺序推（所以表中间插一行不会挪动别人的值）。
 */
static uint8 menu_flash_load(void)
{
menu_flash_t rec;
    menu_item_t *items = menu_runtime_items();
    uint32 i;
    uint8 old_drive;
    for (i = 0; i < MENU_FLASH_WORDS; i++) rec.word[i] = 0;
    flash_read_page(0, MENU_FLASH_PAGE, rec.word, (uint16)MENU_FLASH_WORDS);
    if ((rec.field.magic != 0x50445435u && rec.field.magic != MENU_FLASH_MAGIC) ||
        (rec.field.magic == 0x50445435u &&
         rec.field.rows != (uint32)MENU_RUNTIME_NUM &&
         rec.field.rows != (uint32)MENU_FLASH_ROWS_PREV &&
         rec.field.rows != (uint32)MENU_FLASH_ROWS_PREV2))
    {
        menu_load_defaults();
        return 0;
    }
    /* 舵机与旧差速 PD 量纲不同；保留旧基速、偏置和图像参数，驱动项用新预设。 */
    old_drive = (rec.field.magic == MENU_FLASH_MAGIC);
    for (i = 0; i < MENU_RUNTIME_NUM; i++)
    {
        menu_item_t *item = &items[i];
        if (item->kind != MENU_ROW_PARAM) continue;
        if ((old_drive && (item->slot == MENU_SLOT_KP || item->slot == MENU_SLOT_KD ||
                           item->slot == MENU_SLOT_RKP || item->slot == MENU_SLOT_RKD ||
                           item->slot >= 23)) ||
            (old_drive && rec.field.rows != (uint32)MENU_ITEM_NUM &&
                          item->slot >= MENU_FLASH_LEGACY_SLOTS))
            *item->value = item->dflt;
        else
            *item->value = menu_pick(rec.field.value[item->slot], item->min, item->max, item->dflt);
    }
    return 1;
}

/*
 * menu_flash_save — 把当前参数写进 DFLASH
 *
 *   写 MENU_FLASH_WORDS 个字：标记 + 表行数 + value[MENU_ITEM_NUM]。
 *   其中被真正写到的只有 25 个参数槽（按各自的 slot 落位），剩下的是特殊行
 *   （preset / enter / back）留下的空槽、照旧填 0xFF。
 *   flash_write_page() 内部会先判这一页有没有数据、需要时先擦再写，所以这里
 *   不用自己调 flash_erase_page()，重复保存同一页也是安全的。
 *   ★ 全部参数一起存（三页不分家）：离开任何一页或退出菜单都写整份。
 *   ★ 期间要等 DFLASH 编程完成，几十毫秒量级 —— 只在按 F5 存盘那一下发生，
 *     不在主循环里反复写。
 */
static void menu_flash_save(void)
{
menu_flash_t rec;
    uint32 i;

    /* 整条先填 0xFF（当 float 读就是 NaN）。没被下面写到的槽（特殊行不占、
     * 以及空着的槽号）就留着 NaN —— ★ 特意**不填 0**：0.0 落在 [0,100]
     * 这种合法范围里，万一以后槽位再错位，读到 0 会当成"用户调成了 0"悄悄用
     * 下去；填 NaN 的话 menu_pick() 会判它不合法、退回预设值，屏幕上也看得出来。 */
    for (i = 0; i < MENU_FLASH_WORDS; i++)
        rec.word[i] = 0xFFFFFFFFu;

    rec.field.magic = 0x50445435u;
    rec.field.rows  = (uint32)MENU_RUNTIME_NUM;    /* 槽位自检用，见 menu_flash_load */

    for (i = 0; i < MENU_RUNTIME_NUM; i++)
    {
        if (menu_runtime_items()[i].kind != MENU_ROW_PARAM)   /* preset 行：不占槽位 */
            continue;

        /* 落位由这一行自己的槽号决定，和表里的先后顺序无关（见那组 MENU_SLOT_*）。
         * 同一个槽号被两项占用的话后写的赢 —— 那是表的错，见槽位那一节的规矩。 */
        rec.field.value[menu_runtime_items()[i].slot] = *menu_runtime_items()[i].value;
    }

    flash_write_page(0, MENU_FLASH_PAGE, rec.word, (uint16)MENU_FLASH_WORDS);
}

/* ================================================================
 *  选中项操作（F1 / F3 移选择，F2 / F4 改值）
 * ================================================================ */

/* menu_page_range() 的声明提到这里：下面的"层内环绕"要用它算本层的行范围，
 * 而它的定义在文件后面（"屏幕"那一节，和 menu_draw 放在一起）。 */
static void menu_page_range(uint8 page, uint8 *first, uint8 *count);

/*
 * menu_item_next / menu_item_prev — 在**本层里**换选中项（层内环绕）
 *
 *   移到最后一行再按就绕回本层第一行。两头都能绕 —— 只有几项参数时，来回绕
 *   比"顶头不动"更好按：不用去记哪一头按了没反应。
 *
 *   ★ 2026-09-28 两级改造前，这两个函数对**全表**取模环绕，绕到最后一行再按
 *     一下正好"翻到另一页"（那是当时唯一的翻页手段）。现在层与层之间是显式的
 *     —— 进子页、回顶层、退出都要按 F5 停在对应的行上 —— 所以这两个函数只管
 *     层内环绕，**不许跨层**（跨层绕过界面，会让人按着按着突然换了页都不知道）。
 *   ★ 绕的顺序是**表里的顺序**（= 屏幕上从上到下），和存盘槽号无关。
 *   ★ 层 = menu_level（= menu_page_enum），范围靠 menu_page_range 扫出来，
 *     所以以后往某一页里加一行，这里自动跟着对。
 */
static void menu_item_next(void)
{
uint8 first, count;

    menu_page_range(menu_level, &first, &count);
    if (count == 0)
        return;                     /* 不会发生：每层至少有一行 */

    menu_sel = (uint8)(first + ((menu_sel - first + 1) % count));
}

/* menu_item_prev — 选中本层上一行（到头绕回本层最后一行） */
static void menu_item_prev(void)
{
uint8 first, count;

    menu_page_range(menu_level, &first, &count);
    if (count == 0)
        return;

    menu_sel = (uint8)(first + ((menu_sel - first + count - 1) % count));
}

/*
 * menu_apply_exposure — 把当前曝光值写进摄像头（disp 子页的 expo，2026-10-12 加）
 *
 *   曝光是**唯一一项"值改了要立刻下发到设备"的参数**：别的项（kp / 基速 / 环岛
 *   偏置…）要么消费方每帧现取、要么退出菜单时由 menu_apply_to_car() 推，而曝光得
 *   真的走一次 mt9v03x_set_exposure_time()（串口/IIC 往返，毫秒级）摄像头才认。
 *   ★ 调用点只有三处、都不在每帧路径上：F2/F4 改到 expo 那一行、preset 恢复完、
 *     上电 menu_init() 加载完。**别**把它塞进主循环 —— 一次往返几毫秒，每帧写
 *     摄像头会拖垮帧率。
 *   ★ 值先过一遍菜单的 [MIN, MAX]（menu_clamp）：menu_pick() 已经把 DFLASH 里
 *     读回来的脏值挡在外面了，这里再夹一道只是防"以后有人从别处塞值进来"。
 */
static void menu_apply_exposure(void)
{
    uint16 light = (uint16)menu_clamp(menu_exposure, MENU_EXPOSURE_MIN, MENU_EXPOSURE_MAX);
    (void)mt9v03x_set_exposure_time(light);
}

/*
 * menu_item_step — 只改**当前选中**那一项的值
 *
 *   dir 取 +1（F4 加）或 -1（F2 减）；步长和上下限都取自表里那一行的
 *   step / min / max，所以每一项的行为互相独立（kp 走 1、speed 走 100）。
 *   顶到边界后继续按不越界，屏幕上的值原地不动。
 *
 *   返回 1 = 这一下确实作用在了一个参数上；0 = 光标停在**非参数行**上
 *   （preset / enter / back，这三种行的 value 都是 NULL）——
 *   ★ 这个返回值不能省：那三行没有值，直接解引用就飞了；
 *     而且按了没改到东西时也不该把屏幕标成 UNSAVED。
 *
 *   ★ 曝光那一项改完要**立刻写摄像头**（menu_apply_exposure()）—— 判据是
 *     item->value == &menu_exposure，和别的项区分开（它们不用下发）。
 */
static uint8 menu_item_step(int8 dir)
{
menu_item_t *item = &menu_runtime_items()[menu_sel];

    if (item->kind != MENU_ROW_PARAM)
        return 0;

    *item->value += dir * item->step;
    *item->value = menu_clamp(*item->value, item->min, item->max);

    if (item->value == &menu_exposure)
        menu_apply_exposure();

    return 1;
}

/* ================================================================
 *  按键事件
 * ================================================================ */

/*
 * menu_clear_events — 丢掉所有还没被消费的按下事件
 *
 *   RUN 状态下按键与循迹无关（本模块只有菜单一个用处），留着会在下次进菜单的
 *   第一帧集中爆发；F5 切换状态那一下也调它，免得同一次按键顺带触发别的动作。
 */
static void menu_clear_events(void)
{
    uint8 i;

    for (i = 0; i < KEY_NUMBER; i++)
        key_event[i] = 0;
}

/*
 * menu_key_scan — 见 menu.h。在 1ms PIT 中断里、紧跟 key_scanner() 之后调用。
 */
/*
 * menu_take_enter_press — 取走并消费 F5 的按下事件（见 menu.h）
 */
uint8 menu_take_enter_press(void)
{
    if (!key_event[MENU_KEY_ENTER])
        return 0;

    /* ★ 必须清掉：不清的话同一帧里 menu_update() 还会再看到一次，
     *   于是"按 F5 放行"会顺带把调参页也打开。 */
    key_event[MENU_KEY_ENTER] = 0;
    return 1;
}

void menu_key_scan(void)
{
    uint8 i;

    for (i = 0; i < KEY_NUMBER; i++)
    {
        /* key_scanner() 刚跑完，此刻的 KEY_SHORT_PRESS 就是"这一拍松开了一个短按"。
         * 下一拍它会变回 KEY_RELEASE，所以只能在这里锁存。 */
        if (key_get_state((key_index_enum)i) == KEY_SHORT_PRESS)
            key_event[i] = 1;
    }
}

/* ================================================================
 *  屏幕（TFT180 横屏 160x128，8x16 字体 → 20 字/行、8 行）
 * ================================================================
 *  四层长得一样，整屏 8 行的分配（改布局就改这一段）：
 *     y=0      页头：层名 + 本层第几行/共几行 + saved / UNSAVED
 *     y=16…    参数行 × MENU_PAGE_ROWS（本层不够 5 行就留空）
 *     y=96     选中项的整句说明（menu_items[].desc）
 *     y=112    **空着**（以后要再加一行信息就用它）
 *  ★ 页头 1 + 参数 5 + 说明 1 = 7 行，第 8 行（y=112）闲着：
 *    2026-09-26 原来那行是按键提示，为了给参数让位置删掉了。按键怎么用见
 *    menu.h 的文件头。 */

/* 参数区第一行（也是窗口第一行的）y。页头占 y=0 那一行。 */
#define MENU_LIST_TOP               16
/* 一行 16px（8x16 字体）。 */
#define MENU_LINE_H                 16
/* 每层显示几行。现在四层的行数是 5 / 9 / 12 / 3 —— 顶层和 disp 一屏装得下，
 * normal 和 ring 超了、会跟着选中项滚（窗口逻辑在 menu_draw 里）。 */
#define MENU_PAGE_ROWS              5
/* 选中项那一行整句说明的 y：紧跟在参数行下面。 */
#define MENU_DESC_Y                 96

/* 列位置：' ' 标记 / 参数名 / ':' / 数值。
 * 名字列 x=16~71（**最多 7 个字符**），冒号在 72，数值从 80 起。
 * 数值用 4 位整数（"4000.0" = 6 个字符 = 48px）→ 80~127，右边还有富余。 */
#define MENU_COL_MARK               0
#define MENU_COL_NAME               16
#define MENU_COL_COLON              72
#define MENU_COL_VALUE              80

/* 页头右半边：**光标在本层里的第几行 / 本层共几行** / saved 或 UNSAVED 的 x。
 * 页名（"MENU" / "NORL" / "RING" / "DISP"，都是 4 个字符 = 32px）从 x=0 起，
 * 到 x=31 就完了，所以 "3/8" 从 x=40 起（隔一个空格），和页名不会打架。
 * ★ 2026-09-28 两级改造前这里画的是"第几页 / 共几页"（那时两页平铺，页码有意义）。
 *   现在层与层靠 F5 走、层内是一串会滚的行，所以改成"本层内第几行 / 本层行数"：
 *   子页超过一屏（MENU_PAGE_ROWS = 5）时会滚，这个读数就是"还有几行没露出来"的
 *   唯一提示。 */
#define MENU_PAGE_NUM_X             40
#define MENU_PAGE_SLASH_X           48
#define MENU_PAGE_TOTAL_X           56
#define MENU_STATUS_X               96

/* 页名（页头左边）。**下标 = menu_page_enum**，顺序必须和枚举一一对应，
 * 4 项一个都不能少 —— 少了就是越界读野指针（tft180_show_string 直接解引用，
 * 一进那一页就死机）。
 * ★ 顶层用 "MENU"（它是菜单根，不叫 TOP）；normal 子页用 "NORL" —— 和屏幕
 *   "state:" 那行对 NORMAL 的叫法一致（见 track.c 的 get_track_state_name），
 *   一行里看到 NORL 就知道这一页管的是正常循迹那套参数。
 * ★ "NORL"/"MENU" 都控制在 4 个字符内：x=0 起画，4 字符 = 32px，正好不压到
 *   x=40 的 "n/m" 读数。
 * ★ 原来底行还有一句按键提示（menu_hint[]），2026-09-26 去掉了：屏幕只有 8 行，
 *   那一行让给参数。按键语义见 menu.h 的文件头。 */
static const char *menu_page_name[] = { "MENU", "NORL", "RING", "DISP" };

/* 数值显示的位数：4 位整数 + 1 位小数。
 * 必须给到 4 —— tft180_show_float() 的 num 是"保留低几位整数"，给 2 的话
 * speed=1000 会显示成 "00.0"。给 4 对 kp=13 也没影响（显示 "13.0"）。 */
#define MENU_VALUE_INT_DIGITS       4
#define MENU_VALUE_DECIMALS         1

/*
 * menu_page_range — 数出某一页在表里占哪几行
 *
 *   表是按页排好序的（见 menu_items[] 上面那段注释），扫一遍就够了：
 *   *first = 本页第一行在表里的下标，*count = 本页有几行。
 *   ★ 只在重画（按键才发生）时调用，几行的扫描不值得一提。
 */
static void menu_page_range(uint8 page, uint8 *first, uint8 *count)
{
uint32 i;

    *first = 0;
    *count = 0;

    for (i = 0; i < MENU_RUNTIME_NUM; i++)
    {
        if (menu_runtime_items()[i].page != page)
            continue;

        if (*count == 0)
            *first = (uint8)i;

        (*count)++;
    }
}

/*
 * menu_draw_item — 画参数表里的一行
 *
 *   选中的那一行在最左边画一个 '>'，其余画空格（反正每次整页重绘，
 *   空格顺带把上一帧的 '>' 抹掉）。
 *   值那一列：参数行画数值；**非参数行画"按 F5 会发生什么"** ——
 *   enter / go / no mtr / back / preset，一眼能看出这一行是入口、是放行、
 *   是返回还是恢复预设值，不用去读 y=96 那句说明。
 *   ★ 这几个词都在 7 个字符内，值列从 x=80 起、屏幕到 159，放得下。
 */
static void menu_draw_item(uint8 idx, uint16 y)
{
menu_item_t *item = &menu_runtime_items()[idx];

    tft180_show_string(MENU_COL_MARK,  y, (idx == menu_sel) ? ">" : " ");
    tft180_show_string(MENU_COL_NAME,  y, item->name);
    tft180_show_string(MENU_COL_COLON, y, ":");

    switch (item->kind)
    {
    case MENU_ROW_PARAM:
        tft180_show_float(MENU_COL_VALUE, y, *item->value,
                          MENU_VALUE_INT_DIGITS, MENU_VALUE_DECIMALS);
        break;

    case MENU_ROW_ENTER:
        tft180_show_string(MENU_COL_VALUE, y, "enter");
        break;

    case MENU_ROW_BACK:
        tft180_show_string(MENU_COL_VALUE, y, "back");
        break;

    case MENU_ROW_LAUNCH:
        tft180_show_string(MENU_COL_VALUE, y, "go");
        break;

    case MENU_ROW_DRYRUN:
        tft180_show_string(MENU_COL_VALUE, y, "no mtr");
        break;

    case MENU_ROW_PRESET:
    default:
        tft180_show_string(MENU_COL_VALUE, y, "preset");
        break;
    }
}

/*
 * menu_draw — 整页重绘
 *
 *   只在进菜单和界面有变化时调用（不是逐帧），所以直接 tft180_clear() 整页重画：
 *   tft180_show_float() 不补前导空格，值从 "1000.0" 变成 "900.0" 时短一截，
 *   不整页清的话右边会留下上一位数字的残影。清一次几十毫秒，按键才发生，可以接受。
 *
 *   画的顺序就是本文件上面"屏幕"那段的行分配：页头 → 参数行 → 说明。
 *
 *   ★ 参数行是个跟着选中项走的**窗口**：本层行数超过 MENU_PAGE_ROWS(5) 时
 *     窗口上下滑动，让选中项始终看得见。top 是窗口第一行在**本层内**的序号。
 *     现在四层的行数是 5 / 9 / 11 / 3 —— 顶层和 disp 一屏装得下（不滚），
 *     normal 和 ring 每次都在滚。
 *   ★ 页头那个 "n/m"（光标位置 / 本层行数）就是为了让"还在滚"这件事看得见。
 */
static void menu_draw(void)
{
uint8  page;
    uint8  first, count;        /* 本页第一行的表内下标 / 本页行数 */
    uint8  sel_row;             /* 选中项在本页里的行号（0 起） */
    uint8  top;                 /* 窗口第一行在本页里的行号 */
    uint8  row;                 /* 窗口里的第几行 */
    uint16 y;

    tft180_clear();

    tft180_set_color(RGB565_BLACK, RGB565_WHITE);

    page = menu_level;

    /* ★ 先把本层的行范围算出来：页头第二个读数要"本层共几行"、参数行窗口要
     *   first/count，两处都用它，所以在画页头**之前**就要有数。 */
    menu_page_range(page, &first, &count);
    sel_row = (uint8)(menu_sel - first);

    /* ---- 页头：层名 + 本层第几行/共几行 + saved / UNSAVED ---- */
    tft180_show_string(0, 0, menu_page_name[page]);
    tft180_show_int(MENU_PAGE_NUM_X, 0, (int32)(sel_row + 1), 2);
    tft180_show_string(MENU_PAGE_SLASH_X, 0, "/");
    tft180_show_int(MENU_PAGE_TOTAL_X, 0, (int32)count, 2);

    if (menu_dirty)
    {
        /* 改过还没保存：品红提醒一下 */
        tft180_set_color(RGB565_MAGENTA, RGB565_WHITE);
        tft180_show_string(MENU_STATUS_X, 0, "UNSAVED");
        tft180_set_color(RGB565_BLACK, RGB565_WHITE);
    }
    else
    {
        tft180_show_string(MENU_STATUS_X, 0, "saved");
    }

    /* ---- 参数行：本层 MENU_PAGE_ROWS(5) 行窗口，选中项一定落在窗口里 ----
     * ★ 本层行数（count）上面已经算好了：顶层 5 行正好一屏（不滚），
     *   normal 11 行 / ring 11 行会滚，disp 5 行不滚 —— 所以下面那个 if
     *   在 normal / ring 里是常态成立。 */
    top = 0;
    if (count > MENU_PAGE_ROWS)     /* 常态成立，见上 */
    {
        /* 选中项掉到窗口下面了 → 窗口跟着往下滑 */
        if (sel_row >= MENU_PAGE_ROWS)
            top = (uint8)(sel_row - (MENU_PAGE_ROWS - 1));

        /* 别滑过本页屁股：最后一行刚好停在窗口底 */
        if (top > (uint8)(count - MENU_PAGE_ROWS))
            top = (uint8)(count - MENU_PAGE_ROWS);
    }

    y = MENU_LIST_TOP;
    for (row = 0; row < MENU_PAGE_ROWS; row++)
    {
        if (top + row < count)
            menu_draw_item((uint8)(first + top + row), y);

        y += MENU_LINE_H;
    }

    /* ---- 选中项的整句说明（贴底那一行） ---- */
    tft180_show_string(0, MENU_DESC_Y, menu_runtime_items()[menu_sel].desc);
}

/* 退出菜单时把画笔颜色还原成库里默认的红字白底 —— 循迹页那些
 * tft180_show_string()（cpu0_main.c 的读数、state 名）用的是当前画笔色，
 * 不还原的话它们会变成菜单留下的黑字。 */
static void menu_restore_pen(void)
{
    tft180_set_color(TFT180_DEFAULT_PENCOLOR, TFT180_DEFAULT_BGCOLOR);
}

/*
 * menu_apply_to_car — 把内存里的参数交给运行中的车
 *
 *   kp / kd / max_diff / kp_ring / kd_ring / max_diff_ring 直接写进 diff_turn
 *   结构体，下一帧
 *   diff_turn_get_diff() 读到的就是新值（它按 track_in_ring 在两套里现选一套，
 *   见 diff-turn.h）；两条基速、偏差切换门限 dev_thr 都不在结构体里，由
 *   cpu0_main.c 每帧通过 menu_get_base_speed() / menu_get_big_dev_speed() /
 *   menu_get_dev_threshold() 取（|偏差| = 0 跑 speed，随偏差线性往 spd_big 掉、
 *   到 dev_thr 封顶；环岛整段那条走 menu_get_ring_speed()），不用在这里推。
 *   ★ 环岛偏置（ring 子页那 7 条）**不在这里推**：菜单表直接指向 track.c 里那几个
 *     变量，改的时候就已经写进去了（见 track.h 的"环岛偏置"）。菜单期间车停着、
 *     trackline() 不跑，所以"改的时候生效"和"这里再推一次"没有区别。
 *   ★ 环岛那套 PD（ring 子页的 rkp / rkd）**在这里推**，和 kp/kd 一样 —— 它们
 *     是结构体字段，不是直接指的变量，两套的生效时机因此是同一个。
 *
 *   ★ last_deviation 一起清掉：换了 kp/kd 等于换了一套 PD，D 项的历史基准不再
 *     对应，留着上一个参数下的旧值会在下一帧多算一笔假差速。
 *     （两套 PD 之间切换**不用**清它 —— 那是状态机自己切的，见 diff-turn.c。）
 *
 *   menu_init() 和"从 launch / dryrun 退出菜单"两处都调它 —— 上电和现场调参走的是同一条
 *   路径，不会出现"上电生效了但现场调完没生效"这种两套逻辑对不上的情况。
 *   ★ 离开子页（按 back）**不调**它：车停着，等退出菜单时推一次就够，见
 *     menu_save_if_dirty() 的说明。
 */
static void menu_apply_to_car(void)
{
diff_turn.kp = menu_kp;
    diff_turn.kd = menu_kd;
    diff_turn.kp_ring = menu_kp_ring;
    diff_turn.kd_ring = menu_kd_ring;
    /* 标定行程为中值两侧各 80；旧差速限幅不参与舵机算法。 */
    diff_turn.max_diff = 80;
    diff_turn.max_diff_ring = 80;
    diff_turn.dead_zone = 0;
    diff_turn.last_deviation = 32767;
}

/*
 * menu_save_if_dirty — "改过才写"的一次存盘（2026-09-28 两级改造加的）
 *
 *   2026-09-28 之前：存盘和退出是同一个动作（F5 按一下 = 写 DFLASH + 退出菜单），
 *   所以不存在"什么时候写"的问题。改成两级之后，离开一层、按 preset 第二下
 *   都不再退出菜单，写盘的地方就从一处变成了三处（子页 back / 顶层 launch /
 *   preset 第二下），于是把它单独抽出来：
 *
 *     !menu_dirty → **什么都不做**（没改过就不写：写一页要几十毫秒，白写既
 *                    卡手又无谓地消耗 DFLASH 擦写次数）；
 *     改过        → menu_flash_save() 写整份，然后清 menu_dirty
 *                    （屏幕上的 UNSAVED 因此自动变回 saved，"已进 DFLASH"
 *                     这件事在屏幕上一定看得见）。
 *
 *   ★ 只碰 DFLASH 和 menu_dirty：**不调 menu_apply_to_car()**。它是"把参数推给
 *     diff_turn"，只在退出菜单时做一次就够 —— 菜单期间车是停的、trackline()
 *     整段不跑，所以"离开子页就推"和"退出时才推"对车来说完全等价，没必要
 *     多推几次（还要多清几次 last_deviation）。
 *   ★ 写的是**整份参数**（三页不分家，见 menu_flash_save），所以只判一个
 *     menu_dirty 就够 —— 不需要记"哪一页改过没改过"。
 */
static void menu_save_if_dirty(void)
{
    if (!menu_dirty)
        return;

    menu_flash_save();
    menu_dirty = 0;
}

/* menu_launch_countdown — 发车前的倒数。这里是**阻塞**的，车已经停在
 * diff_turn_set_motor(0,0) 的中位上，这几秒主循环不转没关系（不进 trackline()
 * 就没有循迹 PWM 会盖上停车值）。 */
static void menu_launch_countdown(void)
{
    uint8 s;

    tft180_clear();
    tft180_set_color(RGB565_BLACK, RGB565_WHITE);
    tft180_show_string(0, 48, "LAUNCH in");

    /*for (s = MENU_LAUNCH_DELAY_S; s > 0; s--)
    {
        tft180_show_int(88, 48, (int32)s, 1);
        system_delay_ms(1000);
    }*/

    menu_restore_pen();
    tft180_clear();
}

/* ================================================================
 *  对外接口
 * ================================================================ */

void menu_init(void)
{
    menu_state = MENU_STATE_RUN;
    menu_dirty = 0;
    menu_sel   = 0;
    menu_preset_done = 0;
    menu_clear_events();

    /* 先摆默认值，再让 DFLASH 里的真值覆盖它 —— 读失败（没存过/旧格式/脏数据）
     * 就是默认值。menu_flash_load() 两条路径都会把表里带值的行全部填满
     * （逐项校验，坏的那一项退它自己的默认值），不会有没初始化的项。
     * ★ 环岛偏置也在这一句里被填好：它们的本体就是 track.c 里那 6 个变量，
     *   菜单表直接指向它们（见 track.h 的"环岛偏置"）。 */
    menu_load_defaults();
    (void)menu_flash_load();

    /* 立刻生效：上电就是上次调好的参数，不用先进一次菜单。 */
    menu_apply_to_car();

    /* 曝光得单独下一次（它不在 diff_turn 里，消费方也不是每帧读）：把 DFLASH /
     * 默认值里那一档曝光时间写进摄像头。★ 必须在 mt9v03x_init() 之后调 —— 本函数
     * 在 core0_main 里就排在摄像头初始化之后（见 cpu0_main.c 的 core0_main）。 */
    menu_apply_exposure();
}

int16 menu_get_base_speed(void)
{
    /* 步长是 100、范围也是整数，所以这里取整不会有意外的小数被截掉。
     * 万一以后把 MENU_STEP_COARSE 改成小数，这里要改成四舍五入。 */
    return (int16)menu_base_speed;
}

/* 屏幕显示的两个开关取值（0/1），见 menu.h 的"屏幕显示"那一节。
 * ★ 每帧被 track.c / cpu0_main.c 调用，所以只做一次比较、不做别的。
 * ★ 判据写 > 0.5 而不是 != 0：DFLASH 里万一读回来个小数（menu_pick 只挡
 *   [0,1] 区间和 NaN，不挡小数），0.5 这个界能让 0.4 当 0、0.6 当 1，不会
 *   出现"看着是 1 其实当 0 用"这种对不上的情况。默认值 1.0 / 0.0 都是整数，
 *   正常路径上两种写法结果一样。 */
uint8 menu_show_image(void)
{
    return (uint8)(menu_show_img > 0.5f);
}

uint8 menu_show_debug(void)
{
    return (uint8)(menu_show_dbg > 0.5f);
}

/* 底图选灰度图还是二值图（见 menu.h 的"屏幕显示"）。 */
uint8 menu_show_gray(void)
{
    return (uint8)(menu_show_gry > 0.5f);
}

/* 蓝牙边界点回传开关（disp 子页的 bt，见 menu.h 的"蓝牙边界点回传"）。
 * 判据写 > 0.5 的道理同上面几个开关（DFLASH 里读回小数时 0.4 当 0、0.6 当 1）。 */
uint8 menu_bt_send(void)
{
    return (uint8)(menu_bt_on > 0.5f);
}

/* 蓝牙调试回传开关（disp 子页的 btdbg，见 menu.h 的"蓝牙调试回传"）。
 * 判据写 > 0.5 的道理同上（DFLASH 里读回小数时 0.4 当 0、0.6 当 1）。 */
uint8 menu_bt_debug(void)
{
    return (uint8)(menu_bt_dbg_on > 0.5f);
}

/* 后轮差速总开关（见 menu.h 的"后轮差速总开关"）。判据写 > 0.5 的道理同上面
 * 那三个开关（DFLASH 里读回小数时 0.4 当 0、0.6 当 1）。 */
uint8 menu_diff_enable(void)
{
    return (uint8)(menu_diff_en > 0.5f);
}

/* 0 = 仅图像：cpu0_main 整帧不发 diff_turn_control()，stop.c 的反拖也压成 0。 */
uint8 menu_motor_on(void)
{
    return menu_run_motor;
}

/* 大偏差（弯道）基速 —— 和小偏差那条一个口径，见 menu.h 的 speed 一节。 */
int16 menu_get_big_dev_speed(void)
{
    return (int16)menu_speed_big;
}

/* 大小偏差的**降速斜坡宽度**（偏差口径像素）。步长 1、范围是整数，取整无损。
 * ★ 2026-10-13 起又回到"斜坡宽度"：cpu0_main.c 按 |偏差| / 它 在 speed 和
 *   spd_big 之间线性插值、到它就是 spd_big（10-11 ~ 10-13 那版是直接切）。
 *   数本身没变、量纲没变。
 *   ★ 另一路消费方是自适应 kd（diff_turn_get_diff()），那一路也是 0 → dev_thr
 *     的线性渐入，两边形状现在一致，见 menu.h 的 dev_thr 一节。 */
int16 menu_get_dev_threshold(void)
{
    return (int16)menu_dev_thr;
}

/* 偏差稳定时**直接加在基速上**的一段速度（2026-10-01 加）—— 和上面两条基速
 * 一个口径，是 PWM 基速、不是偏差像素。步长 100、范围也是整数，取整同样无损。
 * ★ **这一条现在已经不生效**（函数体只剩 `return 0`，稳定偏差加速已经删除）：
 *   原来消费方是 cpu0_main.c 一处，它判出"最近 10 帧偏差都稳定地落在 5~15 里"
 *   （DEV_STABLE_* 那套判据）才把这一段加到基速上；那套判据和调用点都已经去掉，
 *   菜单项留着只是为了不动表行数 / DFLASH 槽号（menu.h 的 MENU_SPEED_BOOST_* 一节）。
 * ★ 取 0 = 不加，等价于没有这个功能（旧记录里没有这个槽时读到的是默认 200，
 *   见 menu_flash_load）。 */
int16 menu_get_speed_boost(void)
{
return 0; /* 保留旧接口，稳定偏差加速已经删除。 */
}

/* 环岛整段的基速（2026-10-01 加）—— 和上面两条一个口径，也是绝对值。
 * ★ 消费方只有 cpu0_main.c 一处：本帧 track_in_ring = 1 时**直接拿它当基速**，
 *   不走 speed / spd_big 那条斜坡（见 cpu0_main.c 的基速那一段）。
 * ★ 步长也是 100、范围也是整数，取整同样无损。 */
int16 menu_get_ring_speed(void)
{
    return (int16)menu_ring_speed;
}

void menu_enter(void)
{
    /* ---- 进菜单：先把车停住（PWM 给 0，滑行停，不反拖）----
     * 之后主循环就不再调 trackline() 了，没有别人会去写电机，
     * 所以这里给一次 0 就够，不用每帧重申。 */
    diff_turn_set_motor(0, 0);

    /* 每次都从**顶层**开始（光标 = 表的第 0 行 = 顶层的 launch）。
     * ★ 表是按页排好序的、MENU_PAGE_TOP = 0 排在最前面，所以"归零"
     *   天然就是顶层第一行，不用另设一套"回到顶层"的代码。 */
    menu_level   = MENU_PAGE_TOP;
    menu_sel     = 0;
    menu_top_sel = 0;
    /* preset 的"第几下"也归零：新的一趟，按第一下还是恢复预设值 */
    menu_preset_done = 0;

    menu_state = MENU_STATE_EDIT;
    menu_draw();

    /* 进菜单的那一次按下不再顺带触发别的键 */
    menu_clear_events();
}

uint8 menu_update(void)
{
uint8 redraw = 0;

    /* ================================================================
     *  车在跑 —— F5 进菜单；不在菜单里按键与循迹无关，事件直接丢掉
     * ================================================================ */
    if (menu_state != MENU_STATE_EDIT)
    {
        if (key_event[MENU_KEY_ENTER])
        {
            key_event[MENU_KEY_ENTER] = 0;
            menu_enter();
            return 1;
        }

        menu_clear_events();
        return 0;
    }

    /* ================================================================
     *  菜单里
     * ================================================================ */

    /* ================================================================
     *  F5 —— 按**光标所在行的种类**分派（四级结构，2026-09-28）
     * ================================================================
     *    ENTER（只在顶层）→ 进它 enter_page 指的那一页，光标落该页第一行
     *    BACK            → 子页：存盘 + 回顶层（光标回到刚进去那一行）
     *                      顶层：存盘 + 生效 + 退出菜单回跑车
     *    PRESET（只在顶层）→ 第一下只恢复预设值（改内存、标 UNSAVED，让你先
     *                       看清改回来是哪些数）；**还停在这一行上再按一下**
     *                       才存盘（**留在顶层**；退出菜单走 launch / dryrun）
     *    PARAM           → **不动作**。值只由 F2/F4 改；参数行上按 F5 没有
     *                       别的含义，这样手滑按到也不会突然离开这一页。
     *
     * ★ 判据一律用 kind，别拿 value == NULL —— 那个只能说明"这行没有值"，
     *   现在有 preset / enter / back 三种没有值的行，分辨不出是哪一种。
     * ★ 这一支里只改状态、置 redraw，**不直接 menu_draw()**：下面 F1/F3/F2/F4
     *   那几支跑完统一画一次，免得同一帧里整页重绘两遍（一遍几十毫秒）。
     *   唯一的例外是"退出菜单"，它要清屏 + 还画笔，直接 return 0 走人。
     * ================================================================ */
    if (key_event[MENU_KEY_ENTER])
    {
        key_event[MENU_KEY_ENTER] = 0;

        switch (menu_runtime_items()[menu_sel].kind)
        {
        case MENU_ROW_ENTER:
        {
            uint8 first, count;

            /* 记住顶层光标：从子页回来时放回"刚才进去的那一行"，
             * 不用重新从上往下找 */
            menu_top_sel = menu_sel;

            /* 进子页：光标落该页第一行（menu_page_range 扫表得出） */
            menu_level = menu_runtime_items()[menu_sel].enter_page;
            menu_page_range(menu_level, &first, &count);
            menu_sel = first;

            menu_preset_done = 0;
            redraw = 1;
            break;
        }

        case MENU_ROW_LAUNCH:
        case MENU_ROW_DRYRUN:
            /* 顶层仅有的两个放行口（原来那行 exit 已经不在表里了）。
             * menu_apply_to_car() 要在车重新跑起来之前做完：它写 diff_turn 的
             * kp / kd / kp_ring / kd_ring。 */
            menu_save_if_dirty();
            menu_apply_to_car();

            menu_run_motor = (uint8)(menu_runtime_items()[menu_sel].kind == MENU_ROW_LAUNCH);
            menu_preset_done = 0;
            menu_state = MENU_STATE_RUN;

            /* 发车 = 重新开始：别带着"进菜单那一刻"的环岛状态接着跑
             * （停车的 F5 放行那条路同理）。 */
            track_reset();

            if (menu_run_motor)
                menu_launch_countdown();
            else
            {
                /* ★ 这句 tft180_clear() 不能去掉：菜单页在 y=96 写的说明行、
                 *   PARK 页在 y=72 写的字，循迹页都盖不到；而且 disp 子页把
                 *   img / dbg 关掉之后，屏幕上的空白就是靠这一下清出来的。 */
                menu_restore_pen();
                tft180_clear();
            }

            /* ★ 倒数期间按下的键全部丢掉：留着的话下一轮 RUN 那一支会把残留的
             *   F5 当成"再开一次菜单"，车刚起步就停住。 */
            menu_clear_events();

            return 0;

        case MENU_ROW_BACK:
            /* 只剩子页那一条 = 回顶层（光标回到进来时那一行）；先存后走。 */
            menu_save_if_dirty();

            menu_level = MENU_PAGE_TOP;
            menu_sel   = menu_top_sel;
            menu_preset_done = 0;
            redraw = 1;
            break;

        case MENU_ROW_PRESET:
            if (!menu_preset_done)
            {
                /* 第一下：全部 25 个参数回到预设值（= 表里的 dflt，
                 * 改预设值只改 menu.h 里那组 MENU_*_DEFAULT）。
                 * 只写内存：菜单期间车停着、trackline() 整段不跑，环岛偏置和
                 * img/dbg 虽然是"直接改变量"也影响不到正在跑的车；kp/kd/mdiff
                 * 等退出时由 menu_apply_to_car() 一次性推给 diff_turn。 */
                menu_load_defaults();

                /* 曝光那一项不靠 menu_apply_to_car()，preset 后要自己下一次
                 * （见 menu_apply_exposure 的说明）。 */
                menu_apply_exposure();

                /* 值变了但还没进 DFLASH：标 UNSAVED + 重画（让你看见改了哪些）。
                 * 记下"这一趟已经恢复过"，下一按 F5 就是存盘。 */
                menu_dirty = 1;
                menu_preset_done = 1;
            }
            else
            {
                /* 第二下：存盘（留在顶层；退出菜单走 launch / dryrun）。
                 * ★ menu_preset_done **保持 1**：再按第三下时又走这一支，
                 *   而 menu_dirty 已经是 0 → menu_save_if_dirty 不写盘，
                 *   等于"按多了什么也不会发生"（幂等）。
                 *   要是这里清成 0，第三下会退回"第一下"那一支：虽然值本来就
                 *   已经是预设值、不会真的改坏，但会把屏幕重新标成 UNSAVED，
                 *   看着像"刚存的东西又没了"。
                 *   想重新从"第一下"算起：光标移开这一行就行（F1/F3 或进/出
                 *   子页都会清 menu_preset_done）。 */
                menu_save_if_dirty();
            }
            redraw = 1;
            break;

        case MENU_ROW_PARAM:
        default:
            /* 参数行上 F5 不动作（见上面的说明） */
            break;
        }
    }

    /* ---- F1 / F3：移动选择。只换选中项，不算改动（不置 menu_dirty） ----
     * 光标一离开 preset 行就把"第几下"清掉：转回来再按，还是"第一下 = 恢复
     * 预设值"（不会一按就把刚调的东西存下去）。 */
    if (key_event[MENU_KEY_UP])
    {
        key_event[MENU_KEY_UP] = 0;
        menu_item_prev();
        menu_preset_done = 0;
        redraw = 1;
    }
    if (key_event[MENU_KEY_DOWN])
    {
        key_event[MENU_KEY_DOWN] = 0;
        menu_item_next();
        menu_preset_done = 0;
        redraw = 1;
    }

    /* ---- F2 / F4：改选中那一项的值，各按一次走一个步长 ----
     * 光标停在**非参数行**（preset / enter / back）时 menu_item_step() 原样
     * 返回 0：既不解引用空指针（那三行的 value 都是 NULL），也不把屏幕标成
     * UNSAVED（那一下什么都没改）。判据是 kind != MENU_ROW_PARAM，三种特殊行
     * 一起挡住。 */
    if (key_event[MENU_KEY_PLUS])
    {
        key_event[MENU_KEY_PLUS] = 0;
        if (menu_item_step(+1))
        {
            menu_dirty = 1;
            redraw = 1;
        }
    }
    if (key_event[MENU_KEY_MINUS])
    {
        key_event[MENU_KEY_MINUS] = 0;
        if (menu_item_step(-1))
        {
            menu_dirty = 1;
            redraw = 1;
        }
    }

    if (redraw)
        menu_draw();

    return 1;
}
