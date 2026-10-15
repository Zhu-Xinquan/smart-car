/* menu.c */

#include "zf_common_headfile.h"
#include "menu.h"

/* 内部状态 */

/* 菜单状态：RUN = 不接管（照旧循迹）；EDIT = 接管（车停住、屏幕显示调参页） */
typedef enum
{
    MENU_STATE_RUN = 0,
    MENU_STATE_EDIT
} menu_state_enum;

static menu_state_enum menu_state = MENU_STATE_RUN;

/* ---- normal 子页那几个参数的本体 ---- */
static float menu_kp         = MENU_KP_DEFAULT;
static float menu_kd         = MENU_KD_DEFAULT;
static float menu_base_speed = MENU_BASE_SPEED_DEFAULT;   /* 小偏差（直道）基速 */
static float menu_speed_big  = MENU_BASE_SPEED_BIG_DEFAULT;/* 大偏差（弯道）基速 */
static float menu_dev_thr    = MENU_DEV_THR_DEFAULT;      /* 大小偏差的分界（像素） */
/* 偏差稳定加速：最近 10 帧偏差都稳定地落在 5~15 里时**直接加在基速上**的一段 */
static float menu_speed_boost = MENU_SPEED_BOOST_DEFAULT;
static float menu_ring_speed = MENU_RING_SPEED_DEFAULT;   /* 环岛整段的基速（固定，不看偏差） */
static float menu_max_diff   = MENU_MAX_DIFF_DEFAULT;
static float menu_kp_ring    = MENU_RKP_DEFAULT;
static float menu_kd_ring    = MENU_RKD_DEFAULT;
static float menu_mdiff_ring = MENU_MAX_DIFF_RING_DEFAULT;

/* 屏幕显示（disp 子页）的两个开关，见 menu.h 的"屏幕显示"那一节。
 * C 里同一个作用域内一个名字不能既是变量又是函数，同名会直接编译不过 */
static float menu_show_img = MENU_SHOW_IMAGE_DEFAULT;   /* 图像区（图 + 叠加层） */
static float menu_show_dbg = MENU_SHOW_DEBUG_DEFAULT;   /* y=64/80/96/112 读数 */
static float menu_show_gry = MENU_SHOW_GRAY_DEFAULT;    /* 底图：1 = 二值化前的灰度图 */

/* 后轮差速总开关（normal 子页的 rwdiff，2026-10-12 加）：1 = 算差速、0 = 不算。
 * 同名的 getter 函数，C 里一个名字不能既是变量又是函数（同 menu_show_img）。 */
static float menu_diff_en = MENU_DIFF_ENABLE_DEFAULT;

/* 曝光时间（disp 子页的 expo，2026-10-12 加）：直接写摄像头的曝光时间。 */
static float menu_exposure = MENU_EXPOSURE_DEFAULT;

/* 蓝牙边界点回传开关（disp 子页的 bt，2026-10-13 加）：1 = trackline() 每帧把 */
static float menu_bt_on = MENU_BT_SEND_DEFAULT;

/* 蓝牙调试回传开关（disp 子页的 btdbg，2026-10-14 加）：1 = cpu0_main.c 每帧 */
static float menu_bt_dbg_on = MENU_BT_DEBUG_DEFAULT;

/* 1 = 发车，0 = 仅图像（dryrun）。★ 不落 DFLASH：这是"这一次怎么跑"，不是参数。 */
static uint8 menu_run_motor = 1;

/* 存盘槽位编号 —— **只增不改，也不许重用**
* 1) **老号永远不许改、不许回收**：改一个号 = 那一项读回别人的值
* 27 归 devrow、19 不许捡 —— 接 */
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
/* 29 = 已发布槽号的最大值 28 再加一
 * 27 / 28 是 devrow / idiv，都不许回收）。 */
#define MENU_SLOT_SHOW_GRAY        29
/* 30 = 已发布槽号的最大值 29 再加一（gray 拿的是 29）。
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
/* 34 = btdbg 的 33 再加一。陀螺仪辅助出环的角度门槛（ring 子页的 rang，2026-10-15 加） */
#define MENU_SLOT_RING_ANGLE       34

/* 参数表 —— 上下选择、加减、限幅、显示、DFLASH 读写全部作用在这张表上 */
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
 * 所以它永远是这一行的**归属**，不是"要跳到哪" */
    uint8       kind;       /* 这一行是什么种类（menu_row_enum） */
    /* 在 DFLASH 记录里的槽位（上面那组 MENU_SLOT_*）。 */
    uint8       slot;
    /* 顶层入口（kind == MENU_ROW_ENTER）按 F5 要进哪一页。 */
    uint8       enter_page;
} menu_item_t;

/* 菜单的层级。menu_items[] 的 page 字段用的就是这个，**层级和页是一一对应的** */
typedef enum
{
    MENU_PAGE_TOP = 0,      /* 顶层：launch / dryrun / normal / ring / disp / preset */
    MENU_PAGE_TUNE,         /* normal 子页：kp / kd / speed / spd_big / spd_add / dev_thr / devfilt / devrow / idiv / rwdiff / mdiff + back（屏幕上还会插进 kdadp 那一行驱动项）*/
    MENU_PAGE_RING,         /* 环岛子页：7 条偏置 + gap + rang + rkp / rkd / rmdiff + rspd + back */
    MENU_PAGE_DISP          /* 屏幕显示子页：img / dbg / gray + back */
} menu_page_enum;

/* 一行的种类 —— 决定 F5 / F2F4 对它干什么、以及它占不占 DFLASH 槽位。 */
typedef enum
{
    MENU_ROW_PARAM = 0,     /* 普通参数：value 指向本体，F2/F4 改它 */
    MENU_ROW_PRESET,        /* preset（只在顶层）：F5 第一下恢复预设值、第二下存盘 */
    MENU_ROW_ENTER,         /* 顶层入口：value=NULL，page 填 MENU_PAGE_TOP（它住在 */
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

/* 环岛子页那两条环岛 PD（rkp / rkd）的填法：上下限和步长走 kp / kd 那一对 */
#define MENU_RING_PD_ITEM(name_, desc_, var_, lo_, hi_, slot_, dflt_)        \
    { name_, desc_, &(var_), lo_, hi_,                                       \
      MENU_STEP_FINE, dflt_, MENU_PAGE_RING, MENU_ROW_PARAM, slot_, 0 }

/* 环岛子页的环岛限幅（rmdiff）的填法：**步长走 COARSE** */
#define MENU_RING_LIMIT_ITEM(name_, desc_, var_, lo_, hi_, slot_, dflt_)     \
    { name_, desc_, &(var_), lo_, hi_,                                       \
      MENU_STEP_COARSE, dflt_, MENU_PAGE_RING, MENU_ROW_PARAM, slot_, 0 }

static menu_item_t menu_items[] =
{
/* 顶层 MENU —— 两个放行口 + 三个入口 + preset */
/* ★ 顶层现在是 6 行（超一屏，跟着光标滚）：原来那行 exit 已经删掉 */
    { "launch", "F5 = run in 3s",    NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_LAUNCH, 0, 0 },
    { "dryrun", "img only, no motor", NULL, 0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_DRYRUN, 0, 0 },
    { "normal", "kp/kd/speed/mdiff", NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_ENTER,  0, MENU_PAGE_TUNE },
    { "ring",   "ring bias + PD",    NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_ENTER,  0, MENU_PAGE_RING },
    { "disp",   "image / readouts",  NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_ENTER,  0, MENU_PAGE_DISP },
/* preset：表里**没有值**的行之一（value = NULL）。 */
    { "preset", "F5=presets, F5=save", NULL, 0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TOP, MENU_ROW_PRESET, 0, 0 },

    /* ---------------- normal 子页：行车参数（preset 挪去顶层了） ---------------- */
    { "kp",     "diff PD kp",        &menu_kp,         MENU_KP_MIN,         MENU_KP_MAX,         MENU_STEP_FINE,   MENU_KP_DEFAULT,         MENU_PAGE_TUNE, MENU_ROW_PARAM,  MENU_SLOT_KP,        0 },
    { "kd",     "diff PD kd",        &menu_kd,         MENU_KD_MIN,         MENU_KD_MAX,         MENU_STEP_FINE,   MENU_KD_DEFAULT,         MENU_PAGE_TUNE, MENU_ROW_PARAM,  MENU_SLOT_KD,        0 },
    /* speed = 小偏差（直道）基速，spd_big = 大偏差（弯道）基速。两条之间怎么切 */
    { "speed",  "small-dev base spd", &menu_base_speed, MENU_BASE_SPEED_MIN, MENU_BASE_SPEED_MAX, MENU_STEP_COARSE, MENU_BASE_SPEED_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_SPEED,    0 },
    { "spd_big","big-dev base speed",&menu_speed_big,  MENU_BASE_SPEED_MIN, MENU_BASE_SPEED_MAX, MENU_STEP_COARSE, MENU_BASE_SPEED_BIG_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_SPEED_BIG, 0 },
    /* spd_add（2026-10-01 加）：**偏差稳定加速** —— 最近 10 帧的 |偏差| 都稳定地 */
    { "spd_add","add speed if stable",&menu_speed_boost, MENU_SPEED_BOOST_MIN, MENU_SPEED_BOOST_MAX, MENU_STEP_COARSE, MENU_SPEED_BOOST_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_SPEED_BOOST, 0 },
    { "dev_thr","big dev switch thr",&menu_dev_thr,   MENU_DEV_THR_MIN,    MENU_DEV_THR_MAX,    MENU_STEP_FINE,   MENU_DEV_THR_DEFAULT,    MENU_PAGE_TUNE, MENU_ROW_PARAM,  MENU_SLOT_DEV_THR,  0 },
/* devfilt（2026-09-28 加）：偏差时间滤波 —— **上一帧占的比重（%）** */
    { "devfilt","dev LPF last wt%",  &dev_filter_last_pct, MENU_DEV_FILTER_LAST_MIN, MENU_DEV_FILTER_LAST_MAX, MENU_STEP_DEV_FILTER, MENU_DEV_FILTER_LAST_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_DEV_FILT, 0 },
    /* devrow（2026-10-11 加，替换掉原来的 devwin）：**前瞻行距起始行多少行**
* ★ 槽号 27：**新拿的** */
    { "devrow", "servo dev row above", &dev_row_above, MENU_DEV_ROW_MIN, MENU_DEV_ROW_MAX, MENU_STEP_FINE, MENU_DEV_ROW_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_DEV_ROW, 0 },
    /* idiv（2026-10-11 加，槽号 28）：内轮降速的分母 —— 偏差一大就把内侧轮按 */
    { "idiv",   "inner wheel divisor", &diff_inner_divisor, MENU_DIFF_DIV_MIN, MENU_DIFF_DIV_MAX, MENU_STEP_FINE, MENU_DIFF_DIV_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_DIFF_DIV, 0 },
    /* rwdiff（2026-10-12 加，槽号 30）：**后轮差速总开关** —— 1 = 按 idiv 降内轮速 */
    { "rwdiff", "rear diff on/off",  &menu_diff_en,    MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_DIFF_ENABLE_DEFAULT, MENU_PAGE_TUNE, MENU_ROW_PARAM, MENU_SLOT_DIFF_ENABLE, 0 },
    { "mdiff",  "max diff limit",    &menu_max_diff,   MENU_MAX_DIFF_MIN,   MENU_MAX_DIFF_MAX,   MENU_STEP_COARSE, MENU_MAX_DIFF_DEFAULT,   MENU_PAGE_TUNE, MENU_ROW_PARAM,  MENU_SLOT_MDIFF,     0 },
    /* normal 子页的返回项：F5 → 存盘（改过才写）+ 回顶层。见 menu.h 的"菜单结构"。 */
    { "back",   "F5 = back to top",  NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_TUNE, MENU_ROW_BACK, 0, 0 },

/* ---------------- 环岛子页 ---- */
    MENU_RING_ITEM("detect", "L_DET + / R_DET -",    ring_bias_detect, MENU_SLOT_RING_DETECT, MENU_RING_DETECT_DEFAULT),
    MENU_RING_ITEM("rise",   "L-RING - / R-RING +",  ring_bias_rise,   MENU_SLOT_RING_RISE,   MENU_RING_RISE_DEFAULT),
    MENU_RING_ITEM("in",     "L_in - / R_in +",      ring_bias_in,     MENU_SLOT_RING_IN,     MENU_RING_IN_DEFAULT),
    MENU_RING_ITEM("found",  "LFOUND +",             ring_bias_found,  MENU_SLOT_RING_FOUND,  MENU_RING_FOUND_DEFAULT),
    MENU_RING_ITEM("inif",   "L_in LF mode: -",      ring_bias_inif,   MENU_SLOT_RING_INIF,   MENU_RING_INIF_DEFAULT),
    /* inlost（2026-09-27 加）：它是上面的 inif 的**追加量** —— 只有循左线模式 */
    MENU_RING_ITEM("inlost", "L_in LF no left -",    ring_bias_inlost, MENU_SLOT_RING_INLOST, MENU_RING_INLOST_DEFAULT),
    /* riselst（2026-10-05 加）：上面 inlost 在**入口回升阶段**的对应物 —— */
    MENU_RING_ITEM("riselst","L-RING no left -",     ring_bias_riselost, MENU_SLOT_RING_RISELOST, MENU_RING_RISELOST_DEFAULT),

/* gap（2026-09-28 加）：入环宽度门限（像素）。
 * ★ 上下限 / 默认值 / 两端的"禁用值"见 menu.h 的 MENU_RING_ENTRY_GAP_* 那一段。 */
    { "gap",    "ring entry width max", &ring_entry_gap_max, MENU_RING_ENTRY_GAP_MIN, MENU_RING_ENTRY_GAP_MAX, MENU_STEP_FINE, MENU_RING_ENTRY_GAP_DEFAULT, MENU_PAGE_RING, MENU_ROW_PARAM, MENU_SLOT_RING_ENTRY_GAP, 0 },

    /* rang（2026-10-15 加，槽号 34）：陀螺仪辅助出环的**角度门槛**（度）—— */
    { "rang",   "gyro exit angle",   &ring_gyro_exit_angle, MENU_RING_ANGLE_MIN, MENU_RING_ANGLE_MAX, MENU_RING_ANGLE_STEP, MENU_RING_ANGLE_DEFAULT, MENU_PAGE_RING, MENU_ROW_PARAM, MENU_SLOT_RING_ANGLE, 0 },

    /* rspd（2026-10-01 加）：环岛**整段**的基速。 */
    { "rspd",   "ring base speed",   &menu_ring_speed, MENU_BASE_SPEED_MIN, MENU_BASE_SPEED_MAX, MENU_STEP_COARSE, MENU_RING_SPEED_DEFAULT, MENU_PAGE_RING, MENU_ROW_PARAM, MENU_SLOT_RING_SPEED, 0 },

    /* ---- ring 子页最后三条：环岛那一套 PD + 限幅（2026-09-27 加）---- */
    MENU_RING_PD_ITEM("rkp",   "ring PD kp",        menu_kp_ring,    MENU_KP_MIN, MENU_KP_MAX, MENU_SLOT_RKP,    MENU_RKP_DEFAULT),
    MENU_RING_PD_ITEM("rkd",   "ring PD kd",        menu_kd_ring,    MENU_KD_MIN, MENU_KD_MAX, MENU_SLOT_RKD,    MENU_RKD_DEFAULT),
    MENU_RING_LIMIT_ITEM("rmdiff","ring max diff",  menu_mdiff_ring, MENU_MAX_DIFF_MIN, MENU_MAX_DIFF_MAX, MENU_SLOT_RMDIFF, MENU_MAX_DIFF_RING_DEFAULT),
    /* 环岛子页的返回项 */
    { "back",   "F5 = back to top",  NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_RING, MENU_ROW_BACK, 0, 0 },

    /* ---------------- 屏幕显示子页（2026-09-28 加） ---------------- */
    { "img",    "live image on/off", &menu_show_img, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_SHOW_IMAGE_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_SHOW_IMAGE, 0 },
    { "dbg",    "readouts on/off",   &menu_show_dbg, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_SHOW_DEBUG_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_SHOW_DEBUG, 0 },
/* gray（2026-10-12 加）：底图换成**二值化前**的原始灰度图（mt9v03x_image）
     * 调曝光 / 看阈值切在哪条线上时用。img = 0 时它没意义（整块都不画）。 */
    { "gray",   "raw gray vs binary", &menu_show_gry, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_SHOW_GRAY_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_SHOW_GRAY, 0 },
    /* expo（2026-10-12 加，槽号 31）：**曝光时间** —— 值越大图像越亮，直接写摄像头 */
    { "expo",   "camera exposure time", &menu_exposure, MENU_EXPOSURE_MIN, MENU_EXPOSURE_MAX, MENU_EXPOSURE_STEP, MENU_EXPOSURE_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_EXPOSURE, 0 },
    /* bt（2026-10-13 加，槽号 32）：**蓝牙边界点回传开关** —— 1 = trackline() 每帧
 * ★ 默认 0：UART 阻塞发送会拖慢帧率，只在要看上位机时开（见 menu.h 的那一节）。 */
    { "bt",     "bt boundary on/off", &menu_bt_on, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_BT_SEND_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_BT_SEND, 0 },
    /* btdbg（2026-10-14 加，槽号 33）：**蓝牙调试回传开关** —— 1 = cpu0_main.c 每帧
 * ★ 默认 0：UART 阻塞发送会拖慢帧率，只在要看上位机时开（见 menu.h 的那一节）。 */
    { "btdbg",  "bt dev/state/pd",   &menu_bt_dbg_on, MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE, MENU_BT_DEBUG_DEFAULT, MENU_PAGE_DISP, MENU_ROW_PARAM, MENU_SLOT_BT_DEBUG, 0 },
    /* 屏幕显示子页的返回项 */
    { "back",   "F5 = back to top",  NULL,  0.0f, 0.0f, 0.0f, 0.0f, MENU_PAGE_DISP, MENU_ROW_BACK, 0, 0 },
};

/* 静态表几行（现在 38：顶层 6 + normal 12 + 环岛 13 + 屏幕 7 —— 屏幕那页是 */
#define MENU_ITEM_NUM               (sizeof(menu_items) / sizeof(menu_items[0]))

/* 运行表的行数 = menu_runtime_items() 真正填进来的行数
 * ★ **所有遍历运行表的地方都要用它**，不能用 MENU_ITEM_NUM：数组按 MENU_ITEM_NUM */
#define MENU_RUNTIME_NUM            (MENU_ITEM_NUM - 2u)

/* 当前选中的是第几项（menu_items[] 的**全局下标**）。
* ★ 不变式：menu_sel 永远落在 menu_level 那一层里 —— 只有两个地方会改它 */
static uint8 menu_sel = 0;

/* 当前在哪一层（值就是 menu_page_enum）。顶层 = MENU_PAGE_TOP，进子页时改成 */
static uint8 menu_level = MENU_PAGE_TOP;

/* 顶层光标的位置（menu_sel 在顶层时的值）。从子页按 back 回顶层时用它把光标
 * 放回"刚才进去的那一行"，不用重新从上往下找。 */
static uint8 menu_top_sel = 0;

/* 1 = 进菜单后改过值、还没写 DFLASH。除了屏幕上那个 UNSAVED，它还是 */
static uint8 menu_dirty = 0;

/* preset 那一行的"第几下"：0 = 还没按过（这一下 = 恢复预设值） */
static uint8 menu_preset_done = 0;

/* 按下事件锁存表：中断里置 1（menu_key_scan），主循环消费后清 0。
 * 主循环里那个"看起来没被改过"的读缓存到寄存器里，事件就永远看不见了。 */
static volatile uint8 key_event[KEY_NUMBER];

/* 参数 → DFLASH */

/* 存进 DFLASH 一条记录：第 0 个字是有效性标记，第 1 个字是**表行数**
* （特殊行不占槽）永远不写（写的时候按 0xFF = NaN 填，见 menu_flash_save） */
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
 * gap + rkp/rkd/rmdiff 一个都不能丢。
* 它们从上一版起就已经在车上存过 */
#define MENU_FLASH_LEGACY_SLOTS     34

/* 记录里"运行表行数"的**可接受历史值**：行数与当前表对不上的记录，只有 rows 等于 */
/* ★ 2026-10-15 加 rang(槽34) 把运行表从 36 抬到 **37** 行，这两个数跟着往后挪 */
#define MENU_FLASH_ROWS_PREV        36u
#define MENU_FLASH_ROWS_PREV2       35u

/* menu_clamp — 把值夹到 [lo, hi] */
/* 函数内构造运行菜单，保留原全局表和头文件布局。旧差速项不再进入运行表。 */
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
/* 槽号 26 是它原来那个，**不许改** */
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

/* menu_pick — 从 DFLASH 读出来的值里挑：合法就用它，不合法用默认值 */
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

/* 全部参数回到各自的**预设值**（= 表里的 dflt）。 */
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

/* menu_flash_load — 从 DFLASH 读回参数 */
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

/* menu_flash_save — 把当前参数写进 DFLASH */
static void menu_flash_save(void)
{
menu_flash_t rec;
    uint32 i;

/* 整条先填 0xFF（当 float 读就是 NaN）。 */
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

/* 选中项操作（F1 / F3 移选择，F2 / F4 改值） */

/* menu_page_range() 的声明提到这里：下面的"层内环绕"要用它算本层的行范围
 * 而它的定义在文件后面（"屏幕"那一节，和 menu_draw 放在一起）。 */
static void menu_page_range(uint8 page, uint8 *first, uint8 *count);

/* menu_item_next / menu_item_prev — 在**本层里**换选中项（层内环绕）
 * 移到最后一行再按就绕回本层第一行。两头都能绕 —— 只有几项参数时，来回绕
 * 层内环绕，**不许跨层**（跨层绕过界面，会让人按着按着突然换了页都不知道）。 */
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

/* menu_apply_exposure — 把当前曝光值写进摄像头（disp 子页的 expo，2026-10-12 加） */
static void menu_apply_exposure(void)
{
    uint16 light = (uint16)menu_clamp(menu_exposure, MENU_EXPOSURE_MIN, MENU_EXPOSURE_MAX);
    (void)mt9v03x_set_exposure_time(light);
}

/* menu_item_step — 只改**当前选中**那一项的值
 * 顶到边界后继续按不越界，屏幕上的值原地不动。
* ★ 这个返回值不能省：那三行没有值，直接解引用就飞 */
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

/* 按键事件 */

/* menu_clear_events — 丢掉所有还没被消费的按下事件 */
static void menu_clear_events(void)
{
    uint8 i;

    for (i = 0; i < KEY_NUMBER; i++)
        key_event[i] = 0;
}

/* menu_key_scan — 见 menu.h。在 1ms PIT 中断里、紧跟 key_scanner() 之后调用。 */
/* menu_take_enter_press — 取走并消费 F5 的按下事件（见 menu.h） */
uint8 menu_take_enter_press(void)
{
    if (!key_event[MENU_KEY_ENTER])
        return 0;

/* ★ 必须清掉：不清的话同一帧里 menu_update() 还会再看到一次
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

/* 屏幕（TFT180 横屏 160x128，8x16 字体 → 20 字/行、8 行） */

/* 参数区第一行（也是窗口第一行的）y。页头占 y=0 那一行。 */
#define MENU_LIST_TOP               16
/* 一行 16px（8x16 字体）。 */
#define MENU_LINE_H                 16
/* 每层显示几行。
 * normal 和 ring 超了、会跟着选中项滚（窗口逻辑在 menu_draw 里）。 */
#define MENU_PAGE_ROWS              5
/* 选中项那一行整句说明的 y：紧跟在参数行下面。 */
#define MENU_DESC_Y                 96

/* 列位置：' ' 标记 / 参数名 / ':' / 数值。 */
#define MENU_COL_MARK               0
#define MENU_COL_NAME               16
#define MENU_COL_COLON              72
#define MENU_COL_VALUE              80

/* 页头右半边：**光标在本层里的第几行 / 本层共几行** / saved 或 UNSAVED 的 x。 */
#define MENU_PAGE_NUM_X             40
#define MENU_PAGE_SLASH_X           48
#define MENU_PAGE_TOTAL_X           56
#define MENU_STATUS_X               96

/* 页名（页头左边）。
* 4 项一个都不能少 —— 少了就是越界读野指针
 * 一进那一页就死机）。 */
static const char *menu_page_name[] = { "MENU", "NORL", "RING", "DISP" };

/* 数值显示的位数：4 位整数 + 1 位小数。 */
#define MENU_VALUE_INT_DIGITS       4
#define MENU_VALUE_DECIMALS         1

/* menu_page_range — 数出某一页在表里占哪几行 */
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

/* menu_draw_item — 画参数表里的一行 */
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

/* menu_draw — 整页重绘 */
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

    /* ---- 参数行：本层 MENU_PAGE_ROWS(5) 行窗口，选中项一定落在窗口里 ---- */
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

/* 退出菜单时把画笔颜色还原成库里默认的红字白底 —— 循迹页那些 */
static void menu_restore_pen(void)
{
    tft180_set_color(TFT180_DEFAULT_PENCOLOR, TFT180_DEFAULT_BGCOLOR);
}

/* menu_apply_to_car — 把内存里的参数交给运行中的车 */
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

/* menu_save_if_dirty — "改过才写"的一次存盘（2026-09-28 两级改造加的） */
static void menu_save_if_dirty(void)
{
    if (!menu_dirty)
        return;

    menu_flash_save();
    menu_dirty = 0;
}

/* menu_launch_countdown — 发车前的倒数。 */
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

/* 对外接口 */

void menu_init(void)
{
    menu_state = MENU_STATE_RUN;
    menu_dirty = 0;
    menu_sel   = 0;
    menu_preset_done = 0;
    menu_clear_events();

    /* 先摆默认值，再让 DFLASH 里的真值覆盖它 —— 读失败（没存过/旧格式/脏数据） */
    menu_load_defaults();
    (void)menu_flash_load();

    /* 立刻生效：上电就是上次调好的参数，不用先进一次菜单。 */
    menu_apply_to_car();

    /* 曝光得单独下一次（它不在 diff_turn 里，消费方也不是每帧读）：把 DFLASH / */
    menu_apply_exposure();
}

int16 menu_get_base_speed(void)
{
    /* 步长是 100、范围也是整数，所以这里取整不会有意外的小数被截掉。
     * 万一以后把 MENU_STEP_COARSE 改成小数，这里要改成四舍五入。 */
    return (int16)menu_base_speed;
}

/* 屏幕显示的两个开关取值（0/1），见 menu.h 的"屏幕显示"那一节。 */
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

/* 大小偏差的**降速斜坡宽度**（偏差口径像素）。步长 1、范围是整数，取整无损。 */
int16 menu_get_dev_threshold(void)
{
    return (int16)menu_dev_thr;
}

/* 偏差稳定时**直接加在基速上**的一段速度（2026-10-01 加）—— 和上面两条基速 */
int16 menu_get_speed_boost(void)
{
return 0; /* 保留旧接口，稳定偏差加速已经删除。 */
}

/* 环岛整段的基速（2026-10-01 加）—— 和上面两条一个口径，也是绝对值。 */
int16 menu_get_ring_speed(void)
{
    return (int16)menu_ring_speed;
}

void menu_enter(void)
{
    /* ---- 进菜单：先把车停住（PWM 给 0，滑行停，不反拖）---- */
    diff_turn_set_motor(0, 0);

    /* 每次都从**顶层**开始（光标 = 表的第 0 行 = 顶层的 launch）。 */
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

    /* 车在跑 —— F5 进菜单；不在菜单里按键与循迹无关，事件直接丢掉 */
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

    /* 菜单里 */

    /* F5 —— 按**光标所在行的种类**分派（四级结构，2026-09-28） */
    if (key_event[MENU_KEY_ENTER])
    {
        key_event[MENU_KEY_ENTER] = 0;

        switch (menu_runtime_items()[menu_sel].kind)
        {
        case MENU_ROW_ENTER:
        {
            uint8 first, count;

/* 记住顶层光标：从子页回来时放回"刚才进去的那一行"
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
            /* 顶层仅有的两个放行口（原来那行 exit 已经不在表里了）。 */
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
/* ★ 这句 tft180_clear() 不能去掉：菜单页在 y=96 写的说明行 */
                menu_restore_pen();
                tft180_clear();
            }

/* ★ 倒数期间按下的键全部丢掉：留着的话下一轮 RUN 那一支会把残留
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
/* 第一下：全部 25 个参数回到预设值 */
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
                /* 第二下：存盘（留在顶层；退出菜单走 launch / dryrun）。 */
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

    /* ---- F1 / F3：移动选择。只换选中项，不算改动（不置 menu_dirty） ---- */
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

    /* ---- F2 / F4：改选中那一项的值，各按一次走一个步长 ---- */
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
