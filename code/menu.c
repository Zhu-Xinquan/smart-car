/* menu.c —— 表驱动参数菜单
 *
 * ============================ 文件布局 ============================
 *   §1 参数本体（static float）          文件开头
 *   §2 DFLASH 槽位表（menu_slot_enum）    只增不改，新槽自动顺延
 *   §3 显示格式 / menu_item_t             一行由哪些字段组成
 *   §4 页面表（MENU_PAGE_LIST）           enum / 页名 / 父页光标表都由它生成
 *   §5 行种类 + 行宏 + menu_items[] 静态表 所有菜单行都写在这里
 *   §6 运行表（menu_runtime_items）       去掉隐藏行、按页排好序
 *   §7 DFLASH 读写
 *   §8 选中 / 改值 / 按键
 *   §9 屏幕绘制
 *   §10 对外接口（getter / init / update）
 *
 * ========================= 怎么加一个参数 =========================
 *   ① menu.h 里加默认值 / 上下限 / 步长宏，本文件 §1 加 static float 本体；
 *   ② §2 的 MENU_SLOT_COUNT 上面加一行 MENU_SLOT_XXX（**不写 = 号**，自动拿新号）；
 *   ③ §5 对应页的块里加一行 MENU_PARAM(...)，按下表选宏：
 *        MENU_PARAM        普通小数（1 位小数）
 *        MENU_PARAM_PD     PD / 比例（显示 n.nn，每次 ±0.01）
 *        MENU_PARAM_INT    整数（占空比之类）
 *        MENU_PARAM_ENUM   0/1/2... 显示成文字（传一张 NULL 结尾的字符串表）
 *      需要给控制代码读：在 §10 加一个 getter。
 *   ★ 行插在本页块的哪个位置都行 —— §6 的运行表会按页重新排序，
 *     不会打乱上下选择，也不用手工改任何“行数 / 隐藏项数”。
 *
 * ======================= 怎么加一个子页 ==========================
 *   ① §4 的 MENU_PAGE_LIST 加一行 X(MENU_PAGE_XXX, "NAME")；
 *   ② §5 里写该页的行，最后一行用 MENU_BACK_ROW(MENU_PAGE_XXX, 父页)；
 *   ③ 顶层加一行 MENU_ENTER_ROW(MENU_PAGE_TOP, "xxx", "说明", MENU_PAGE_XXX)。
 *
 * ======================= 怎么加一个功能 ==========================
 *   ① 写 uint8 fn(void)（返回 1 = 需要重绘，里面可用 menu_set_notice() 显示提示），
 *      在 §5 加一行 MENU_ACTION_ROW(页, "名字", "说明", fn)。
 *   ② 如果功能要持续跑（等时间、走状态机），不要在回调里 delay：
 *      回调只负责“启动”，再写一个 service() 在 menu_update() 里每轮调一次。
 * ================================================================= */

#include "zf_common_headfile.h"
#include "menu.h"
#include "stop.h"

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
static float menu_left_speed  = MENU_LEFT_SPEED_DEFAULT;  /* 小偏差（直道）左轮基速 */
static float menu_right_speed = MENU_RIGHT_SPEED_DEFAULT; /* 小偏差（直道）右轮基速 */
/* ★ 2026-11-07 删除弯道基速 spd_big / dev_thr：这两行只留给静态参数表与
 *   DFLASH 槽位 11 / 12 做格式占位，运行菜单里已隐藏，也不再参与速度计算。 */
static float menu_speed_big  = MENU_BASE_SPEED_BIG_DEFAULT;/* 已停用：弯道基速 */
static float menu_dev_thr    = MENU_DEV_THR_DEFAULT;      /* 已停用：大小偏差分界 */
/* 偏差稳定加速：最近 10 帧偏差都稳定地落在 5~15 里时**直接加在基速上**的一段 */
static float menu_speed_boost = MENU_SPEED_BOOST_DEFAULT;
static float menu_ring_speed = MENU_RING_SPEED_DEFAULT;   /* DETECT / RISE 基速，也是盲盒两轮正反转速度 */
static float menu_max_diff   = MENU_MAX_DIFF_DEFAULT;
static float menu_kp_ring    = MENU_RKP_DEFAULT;
static float menu_kd_ring    = MENU_RKD_DEFAULT;
static float menu_mdiff_ring = MENU_MAX_DIFF_RING_DEFAULT;
/* IN 补线阶段 kp 系数（ring 子页 inkp）：IN 外侧拐点已确认后乘到 P 项 kp 上 */
static float menu_ring_in_kp = MENU_RING_IN_KP_SCALE_DEFAULT;

/* FOUND 出环保护帧数（ring/fhold）：保护期内跳过出环搜角，
 * 到期才按“见角后消失”或内侧实线点数保底退出。 */
static float menu_found_hold = MENU_RING_FOUND_HOLD_DEFAULT;

/* 已停用（2026-12-14）：旧方波减速参数 lsdec / lscyc，只留给隐藏行占槽位 46 / 48。 */
static float menu_long_straight_decel = MENU_LONG_STRAIGHT_DECEL_DUTY_DEFAULT;
static float menu_long_straight_cycle_ms = MENU_LONG_STRAIGHT_CYCLE_MS_DEFAULT;

/* 长直道阶梯减速（normal 子页 lsint / lsstep / lsmin，2026-12-14 加）：
 * 确认长直道后每 lsint ms 把基速再减 lsstep，最低减到 lsmin。 */
static float menu_straight_interval_ms = MENU_LONG_STRAIGHT_INTERVAL_DEFAULT;
static float menu_straight_step        = MENU_LONG_STRAIGHT_STEP_DEFAULT;
static float menu_straight_min_pwm     = MENU_LONG_STRAIGHT_MIN_PWM_DEFAULT;

/* ---- PD / 比例参数怎么“精确步进” ----
 * 只保留 menu_kp / menu_kd / ... 这一份 float 本体（控制侧直接读它）。
 * F2 / F4 每按一次：先 menu_float_to_x100() 换成百分位整数，±1，再
 * menu_x100_to_float() 写回。既没有 float 累加误差，也不会出现
 * “整数本体 / float 镜像不同步”。显示同样走 x100（menu_show_pd_x100）。
 * DFLASH 从 2026-10-27 起也按 slot 存 int32 x100（旧 float 存档不再识别）。 */

/* 屏幕显示（disp 子页）的两个开关，见 menu.h 的"屏幕显示"那一节。
 * C 里同一个作用域内一个名字不能既是变量又是函数，同名会直接编译不过 */
static float menu_show_img = MENU_SHOW_IMAGE_DEFAULT;   /* 图像区（图 + 叠加层） */
static float menu_show_dbg = MENU_SHOW_DEBUG_DEFAULT;   /* y=64/80/96/112 读数 */
static float menu_show_gry = MENU_SHOW_GRAY_DEFAULT;    /* 底图：1 = 二值化前的灰度图 */
static float menu_img_tx   = MENU_IMG_TX_DEFAULT;       /* 无线图传开关（disp 子页 imtx） */

/* 后轮差速总开关（normal 子页的 rwdiff，2026-10-12 加）：1 = 算差速、0 = 不算。
 * 同名的 getter 函数，C 里一个名字不能既是变量又是函数（同 menu_show_img）。 */
static float menu_diff_en = MENU_DIFF_ENABLE_DEFAULT;

/* 曝光时间（disp 子页的 expo，2026-10-12 加）：直接写摄像头的曝光时间。 */
static float menu_exposure = MENU_EXPOSURE_DEFAULT;

/* Otsu 阈值后的固定偏置（disp 子页的 thr_ofs，2026-11-04 加）：
 * binarize_image() 每帧读取，取代原来写死的 +20。 */
static float menu_otsu_offset = MENU_OTSU_OFFSET_DEFAULT;

/* 舵机中值（normal 子页的 scenter，2026-11-18 加）：
 * 100Hz 占空比 counts（1000 = 1.000ms）。control.c 每次算舵机占空比都读它；
 * 菜单里 ± 一次就立刻把 PWM 写到新中值，方便对着机械零位调。 */
static float menu_servo_center = MENU_SERVO_CENTER_DEFAULT;

/* ↓↓↓ 新参数的本体加在这里 ↓↓↓
 * （同时要加 menu.h 的默认值 / 上下限宏、§2 的槽位、§5 的 MENU_PARAM 行） */

/* 终点盲盒任务（2026-12-20 起由按键控制两轮启停 / 正反转）。旧存档默认关闭；
 * 原满舵转圈的方向 / 角度已停用，只留给静态表的隐藏行占槽位 55 / 56。 */
static float menu_box_enable = 0.0f;
static float menu_box_direction = 0.0f;
static float menu_box_degrees = MENU_BOX_ANGLE_DEFAULT;
static float menu_zebra_stop = MENU_ZEBRA_STOP_DEFAULT;
static float menu_cross_limit = 0.0f;
static float menu_cross_max = MENU_CROSS_COUNT_DEFAULT;
static float menu_ring_limit = 0.0f;
static float menu_ring_max = MENU_RING_COUNT_DEFAULT;

/* 1 = 发车，0 = 仅图像（dryrun）。★ 不落 DFLASH：这是"这一次怎么跑"，不是参数。 */
static uint8 menu_run_motor = 1;

/* ---- DFLASH 参数槽位 ----
 * ★ 只增不改、不许重用：槽号就是存档里的“地址”，改一个号 = 那一项读回别人的值。
 *   停用的功能也必须把槽号留在表里占位（注释写明“已停用”），绝不能回收。
 *
 * 新参数：在 MENU_SLOT_COUNT 上面加一行 MENU_SLOT_XXX（**不写 = 号**），
 *         它会自动拿到下一个号，MENU_FLASH_SLOTS 也跟着自动变大。 */
typedef enum
{
    MENU_SLOT_KP                = 0,
    MENU_SLOT_KD                = 1,
    MENU_SLOT_SPEED             = 2,    /* 原统一 speed；现存左轮基速 lspeed */
    MENU_SLOT_MDIFF             = 3,
    MENU_SLOT_RING_DETECT       = 4,
    MENU_SLOT_RING_RISE         = 5,
    MENU_SLOT_RING_IN           = 6,
    MENU_SLOT_RING_FOUND        = 7,
    MENU_SLOT_RING_INIF         = 8,
    MENU_SLOT_RKP               = 9,
    MENU_SLOT_RKD               = 10,
    MENU_SLOT_SPEED_BIG         = 11,   /* 已停用：弯道基速（占位，不复用） */
    MENU_SLOT_DEV_THR           = 12,   /* 已停用：大小偏差分界（占位，不复用） */
    MENU_SLOT_RMDIFF            = 13,
    MENU_SLOT_RING_INLOST       = 14,
    MENU_SLOT_DEV_FILT          = 15,
    MENU_SLOT_RING_ENTRY_GAP    = 16,   /* 已停用：入环宽度 gap（占位，不复用） */
    MENU_SLOT_SHOW_IMAGE        = 17,
    MENU_SLOT_SHOW_DEBUG        = 18,
    /* 19 未使用（不许捡） */
    MENU_SLOT_RING_SPEED        = 20,
    MENU_SLOT_SPEED_BOOST       = 21,   /* 已停用：spd_add（占位，不复用） */
    MENU_SLOT_RING_RISELOST     = 22,
    /* 23 ~ 26 未使用 */
    MENU_SLOT_DEV_ROW           = 27,
    MENU_SLOT_DIFF_DIV          = 28,   /* 已停用：旧单 idiv（占位，不复用） */
    MENU_SLOT_SHOW_GRAY         = 29,
    MENU_SLOT_DIFF_ENABLE       = 30,
    MENU_SLOT_EXPOSURE          = 31,
    /* 32 / 33：原蓝牙回传槽位，功能已删（占位，不复用） */
    MENU_SLOT_RING_ANGLE        = 34,
    MENU_SLOT_DIFF_DIV_LEFT     = 35,   /* 左轮作内轮时的降速分母 lidiv */
    MENU_SLOT_DIFF_DIV_RIGHT    = 36,   /* 右轮作内轮时的降速分母 ridiv */
    MENU_SLOT_OTSU_OFFSET       = 37,   /* thr_ofs */
    /* 38：曾试过右轮基速，占用过就不再复用 */
    MENU_SLOT_DIFF_STEER_RATIO  = 39,   /* sratio */
    MENU_SLOT_DIFF_MODE         = 40,   /* dmode */

    /* ↓↓↓ 新参数的槽位加在这里（不写 = 号，自动顺延） ↓↓↓ */
    MENU_SLOT_RING_RISE_ANGLE,          /* riang：RISE → IN 累计角度 */
    MENU_SLOT_RING_IN_KP,               /* inkp：IN 补线阶段 kp 系数 */
    MENU_SLOT_SERVO_CENTER,             /* scenter：舵机中值（100Hz 占空比） */
    MENU_SLOT_RING_FOUND_HOLD,          /* fhold：FOUND 出环保护帧数 */
    MENU_SLOT_LONG_STRAIGHT_RATIO,      /* 已停用：旧 lsratio（占位，不复用） */
    MENU_SLOT_LONG_STRAIGHT_DECEL,      /* 已停用：旧 lsdec（占位，不复用） */
    MENU_SLOT_STR_TIME_MS,              /* 已停用：strms（占位，不复用） */
    MENU_SLOT_LONG_STRAIGHT_CYCLE,      /* 已停用：旧 lscyc（占位，不复用） */
    MENU_SLOT_IMG_TX,                   /* imtx：无线图传开关 */
    MENU_SLOT_RIGHT_SPEED,              /* rspeed：右轮普通基速（槽 50） */
    MENU_SLOT_STRAIGHT_INTERVAL,        /* lsint：长直道减速间隔 ms（槽 51） */
    MENU_SLOT_STRAIGHT_STEP,            /* lsstep：每次减速步长（槽 52） */
    MENU_SLOT_STRAIGHT_MIN_PWM,         /* lsmin：减速下限占空比（槽 53） */

    MENU_SLOT_BOX_ENABLE,
    MENU_SLOT_BOX_DIRECTION,
    MENU_SLOT_BOX_ANGLE,
    MENU_SLOT_CROSS_LIMIT,
    MENU_SLOT_CROSS_MAX,
    MENU_SLOT_ZEBRA_STOP,
    MENU_SLOT_RING_LIMIT,
    MENU_SLOT_RING_MAX,
    MENU_SLOT_COUNT                     /* 已占用槽位数 = 下一个可用号 */
} menu_slot_enum;

typedef enum
{
    MENU_FMT_FLOAT1 = 0,    /* 默认：4 位整数 + 1 位小数 */
    MENU_FMT_PD,            /* PD / 比例：x100 ±1 步进，显示 n.nn */
    MENU_FMT_INT,           /* 整数（电机占空比 0~10000 等） */
    MENU_FMT_ENUM           /* 用 labels[] 把 0/1/2... 显示成文字 */
} menu_fmt_enum;

/* flags 位 */
#define MENU_FLAG_HIDDEN        0x01u   /* 留在表里做 DFLASH / 结构占位，运行菜单不显示 */

/* 参数表 —— 上下选择、加减、限幅、显示、DFLASH 读写全部作用在这张表上。
 * 表里每一行都用下面的行宏写，不用记字段顺序。 */
typedef struct
{
    const char *name;       /* 屏幕上显示的名字（≤ 7 字符） */
    const char *desc;       /* 选中时屏幕最后一行整句说明（≤ 20 字符） */
    float      *value;      /* 指向参数本体；入口 / 动作行是 NULL */
    float       min;        /* 参数下限 */
    float       max;        /* 参数上限 */
    float       step;       /* 非 PD 参数 F2/F4 每按一次改多少 */
    float       dflt;       /* 默认值：DFLASH 没存过或不合法时使用 */
    uint8       page;       /* 这一行**住在哪一页**（menu_page_enum），不是“要跳到哪” */
    uint8       kind;       /* 行种类（menu_row_enum） */
    uint8       slot;       /* DFLASH 槽位；存取组行放 0~4 */
    uint8       enter_page; /* ENTER 的目标页 / BACK 的父页 */
    uint8       fmt;        /* 参数显示方式（menu_fmt_enum） */
    uint8       flags;      /* MENU_FLAG_* */
    const char *const *labels;  /* fmt = MENU_FMT_ENUM 时的文字表（NULL 结尾） */
    uint8     (*action)(void);  /* kind = MENU_ROW_ACTION 时 F5 调用，返回 1 = 重绘 */
} menu_item_t;

/* ---- 页面表 ----
 * 这张表同时生成：menu_page_enum、页头名字 menu_page_name[]、
 * 以及 menu_parent_sel[] 的长度（MENU_PAGE_COUNT）。加子页只改这里一处。
 * 第二列是页头左上角显示的名字，TFT 只有 4 个字符的位置。 */
/* TOP = launch / dryrun / 各子页入口；TUNE = 行车参数；RING = 环岛；
 * DISP = 图像 / 读数 / 曝光；PARAMS/STORE/READ = 参数组；BOX = 终点盲盒。 */
#define MENU_PAGE_LIST(X)                       \
    X(MENU_PAGE_TOP,    "MENU")                 \
    X(MENU_PAGE_TUNE,   "NORL")                 \
    X(MENU_PAGE_RING,   "RING")                 \
    X(MENU_PAGE_DISP,   "DISP")                 \
    X(MENU_PAGE_PARAMS, "PARM")                 \
    X(MENU_PAGE_STORE,  "SAVE")                 \
    X(MENU_PAGE_READ,   "READ")                 \
    X(MENU_PAGE_BOX,    "BOX")

typedef enum
{
#define MENU_PAGE_ENUM_ENTRY(id, label) id,
    MENU_PAGE_LIST(MENU_PAGE_ENUM_ENTRY)
#undef MENU_PAGE_ENUM_ENTRY
    MENU_PAGE_COUNT
} menu_page_enum;

/* 页头左边的页名，下标 = menu_page_enum。 */
static const char *const menu_page_name[MENU_PAGE_COUNT] =
{
#define MENU_PAGE_NAME_ENTRY(id, label) label,
    MENU_PAGE_LIST(MENU_PAGE_NAME_ENTRY)
#undef MENU_PAGE_NAME_ENTRY
};

/* 一行的种类 —— 决定 F5 / F2F4 对它干什么、以及它占不占 DFLASH 槽位。 */
typedef enum
{
    MENU_ROW_PARAM = 0,     /* 普通参数：value 指向本体，F2/F4 改它 */
    MENU_ROW_ENTER,         /* 入口：F5 进入 enter_page 指定的子页 */
    MENU_ROW_BACK,          /* 返回：F5 回 enter_page 指定的父页 */
    MENU_ROW_LAUNCH,        /* 发车（顶层）：F5 倒数几秒后退出菜单、驱动照常输出 */
    MENU_ROW_DRYRUN,        /* 仅图像（顶层）：F5 立刻退出菜单，电机 / 舵机不动 */
    MENU_ROW_STORE,         /* 将当前参数覆盖保存到 slot 指定的参数组 */
    MENU_ROW_READ,          /* 读取 slot 指定的参数组 */
    MENU_ROW_ACTION         /* 通用动作：F5 调 action 回调，返回 1 = 重绘 */
} menu_row_enum;

/* ======================= 行宏 =======================
 * 加行一律用这些宏，字段顺序不用记。第一页参数常用的是 MENU_PARAM /
 * MENU_PARAM_PD / MENU_PARAM_INT / MENU_PARAM_ENUM。 */

/* 完整参数行（其余参数宏最终都展开成它） */
#define MENU_PARAM_FMT(page_, name_, desc_, var_, lo_, hi_, step_, dflt_, slot_, fmt_, labels_, flags_) \
    { (name_), (desc_), &(var_), (lo_), (hi_), (step_), (dflt_),                 \
      (page_), MENU_ROW_PARAM, (slot_), 0u, (fmt_), (flags_), (labels_), 0 }

/* 普通参数：1 位小数，按 step 加减 */
#define MENU_PARAM(page_, name_, desc_, var_, lo_, hi_, step_, dflt_, slot_)     \
    MENU_PARAM_FMT(page_, name_, desc_, var_, lo_, hi_, step_, dflt_, slot_,     \
                   MENU_FMT_FLOAT1, NULL, 0u)

/* PD / 比例参数：显示 n.nn，每次 ±0.01（step 参数不参与运算） */
#define MENU_PARAM_PD(page_, name_, desc_, var_, lo_, hi_, dflt_, slot_)         \
    MENU_PARAM_FMT(page_, name_, desc_, var_, lo_, hi_, MENU_STEP_PD, dflt_,     \
                   slot_, MENU_FMT_PD, NULL, 0u)

/* 整数参数（电机占空比等） */
#define MENU_PARAM_INT(page_, name_, desc_, var_, lo_, hi_, step_, dflt_, slot_) \
    MENU_PARAM_FMT(page_, name_, desc_, var_, lo_, hi_, step_, dflt_, slot_,     \
                   MENU_FMT_INT, NULL, 0u)

/* 枚举参数：值 0/1/2... 显示成 labels[0]/labels[1]/...（字符串表以 NULL 结尾） */
#define MENU_PARAM_ENUM(page_, name_, desc_, var_, lo_, hi_, step_, dflt_, slot_, labels_) \
    MENU_PARAM_FMT(page_, name_, desc_, var_, lo_, hi_, step_, dflt_, slot_,     \
                   MENU_FMT_ENUM, (labels_), 0u)

/* 隐藏参数：留在表里占结构 / 槽位，运行菜单不显示、不参与上下选择 */
#define MENU_PARAM_HIDDEN(page_, name_, desc_, var_, lo_, hi_, step_, dflt_, slot_) \
    MENU_PARAM_FMT(page_, name_, desc_, var_, lo_, hi_, step_, dflt_, slot_,     \
                   MENU_FMT_FLOAT1, NULL, MENU_FLAG_HIDDEN)

/* 任意动作行：kind_ 决定 F5 做什么 */
#define MENU_ROW_PLAIN(page_, name_, desc_, kind_, enter_, slot_, fn_)           \
    { (name_), (desc_), NULL, 0.0f, 0.0f, 0.0f, 0.0f,                            \
      (page_), (kind_), (slot_), (enter_), MENU_FMT_FLOAT1, 0u, NULL, (fn_) }

/* 进入子页（没有回调：最后一个字段用 0，函数指针的空指针常量） */
#define MENU_ENTER_ROW(page_, name_, desc_, target_)                             \
    MENU_ROW_PLAIN(page_, name_, desc_, MENU_ROW_ENTER, (target_), 0u, 0)

/* 返回父页 */
#define MENU_BACK_ROW(page_, parent_)                                            \
    MENU_ROW_PLAIN(page_, "back", "F5 = back to top", MENU_ROW_BACK, (parent_), 0u, 0)
#define MENU_BACK_ROW_DESC(page_, parent_, desc_)                                \
    MENU_ROW_PLAIN(page_, "back", desc_, MENU_ROW_BACK, (parent_), 0u, 0)

/* low / mid / high / higher / xhigh 参数组行：idx_ = 0 / 1 / 2 / 3 / 4 */
#define MENU_PROFILE_ROW(page_, kind_, name_, desc_, idx_)                       \
    MENU_ROW_PLAIN(page_, name_, desc_, (kind_), 0u, (idx_), 0)

/* 通用动作：fn 返回 1 = 需要重绘；里面可用 menu_set_notice() 显示提示 */
#define MENU_ACTION_ROW(page_, name_, desc_, fn_)                                \
    MENU_ROW_PLAIN(page_, name_, desc_, MENU_ROW_ACTION, 0u, 0u, (fn_))

/* 发车延时（秒）：给的是"人走开 / 把车摆正"的时间；dryrun 不倒数（车根本不动）。 */
#define MENU_LAUNCH_DELAY_S         3

/* 基速类参数（lspeed / rspeed / rspd）在运行菜单里的上限：历史行为一直是 10000
 * （旧运行表把 max 覆写成 10000），比 menu.h 的 MENU_BASE_SPEED_MAX(4000) 宽。 */
#define MENU_SPEED_RUNTIME_MAX      10000.0f

/* 环岛偏置那几行的填法：上下限和步长都一样，写成宏免得每行各抄一遍抄错。
 * ★ 下限是负数（MENU_RING_BIAS_MIN）：每一阶段都能调成反向偏置。 */
#define MENU_RING_ITEM(name_, desc_, var_, slot_, dflt_)                         \
    MENU_PARAM(MENU_PAGE_RING, name_, desc_, var_,                               \
               MENU_RING_BIAS_MIN, MENU_RING_BIAS_MAX, MENU_STEP_FINE, dflt_, slot_)

/* 环岛子页那两条环岛 PD（rkp / rkd）的填法：上下限和步长走 kp / kd 那一对 */
#define MENU_RING_PD_ITEM(name_, desc_, var_, lo_, hi_, slot_, dflt_)            \
    MENU_PARAM_PD(MENU_PAGE_RING, name_, desc_, var_, lo_, hi_, dflt_, slot_)

/* 枚举参数的显示文字表（MENU_FMT_ENUM 用，必须 NULL 结尾）。
 * 值 0 → labels[0]，值 1 → labels[1]…… */
static const char *const menu_diff_mode_labels[] = { "dev", "steer", NULL };

static const char *const menu_box_enable_labels[] = { "OFF", "ON", NULL };

/* BOX 页 mtest 动作：菜单直接进入按键盲盒（函数定义在屏幕辅助函数之后）。 */
static uint8 menu_action_box_motor(void);

/* ======================= 菜单表 =======================
 * 每一行 = 一个菜单项。page 决定它住在哪一页；运行表会按页重新排序，
 * 所以同一页的行插在这张表的任何位置都不会打乱上下选择。
 *
 * 加参数就加一行 MENU_PARAM(...)（见文件头）；加功能用 MENU_ACTION_ROW。 */
static const menu_item_t menu_items[] =
{
    /* ---------------- 顶层 MENU ---------------- */
    MENU_ROW_PLAIN(MENU_PAGE_TOP, "launch", "F5 = run in 3s",    MENU_ROW_LAUNCH, 0u, 0u, 0),
    MENU_ROW_PLAIN(MENU_PAGE_TOP, "dryrun", "img only, no motor", MENU_ROW_DRYRUN, 0u, 0u, 0),
    MENU_ENTER_ROW(MENU_PAGE_TOP, "normal", "servo + motor PD",     MENU_PAGE_TUNE),
    MENU_ENTER_ROW(MENU_PAGE_TOP, "ring",   "ring bias + PD",       MENU_PAGE_RING),
    MENU_ENTER_ROW(MENU_PAGE_TOP, "disp",   "image / readouts",     MENU_PAGE_DISP),
    MENU_ENTER_ROW(MENU_PAGE_TOP, "box",    "key motor / limits",    MENU_PAGE_BOX),
    MENU_ENTER_ROW(MENU_PAGE_TOP, "params", "save / read profiles", MENU_PAGE_PARAMS),

    /* ---------------- normal 子页：行车参数 ---------------- */
    /* kp / kd 是舵机 PD；显示名 skp / skd，和环岛 rkp / rkd 区分 */
    MENU_PARAM_PD(MENU_PAGE_TUNE, "skp", "servo PD kp", menu_kp,
                  MENU_KP_MIN, MENU_KP_MAX, MENU_KP_DEFAULT, MENU_SLOT_KP),
    MENU_PARAM_PD(MENU_PAGE_TUNE, "skd", "servo PD kd", menu_kd,
                  MENU_KD_MIN, MENU_KD_MAX, MENU_KD_DEFAULT, MENU_SLOT_KD),
    /* scenter：舵机中值（100Hz 占空比 counts，默认 1000 = 1.000ms） */
    MENU_PARAM_INT(MENU_PAGE_TUNE, "scenter", "servo center duty", menu_servo_center,
                   MENU_SERVO_CENTER_MIN, MENU_SERVO_CENTER_MAX, MENU_STEP_FINE,
                   MENU_SERVO_CENTER_DEFAULT, MENU_SLOT_SERVO_CENTER),
    /* lspeed / rspeed = 左右轮普通（小偏差直道）基速，各自独立设置 */
    MENU_PARAM(MENU_PAGE_TUNE, "lspeed", "left base speed", menu_left_speed,
               MENU_BASE_SPEED_MIN, MENU_SPEED_RUNTIME_MAX, MENU_STEP_COARSE,
               MENU_LEFT_SPEED_DEFAULT, MENU_SLOT_SPEED),
    MENU_PARAM(MENU_PAGE_TUNE, "rspeed", "right base speed", menu_right_speed,
               MENU_BASE_SPEED_MIN, MENU_SPEED_RUNTIME_MAX, MENU_STEP_COARSE,
               MENU_RIGHT_SPEED_DEFAULT, MENU_SLOT_RIGHT_SPEED),
    /* 已停用（2026-12-14）：旧方波减速 lsdec / lscyc 只留槽位 46 / 48，运行菜单不再显示 */
    MENU_PARAM_HIDDEN(MENU_PAGE_TUNE, "lsdec", "retired decel duty", menu_long_straight_decel,
                      MENU_LONG_STRAIGHT_DECEL_DUTY_MIN, MENU_LONG_STRAIGHT_DECEL_DUTY_MAX,
                      MENU_LONG_STRAIGHT_DECEL_DUTY_STEP, MENU_LONG_STRAIGHT_DECEL_DUTY_DEFAULT,
                      MENU_SLOT_LONG_STRAIGHT_DECEL),
    MENU_PARAM_HIDDEN(MENU_PAGE_TUNE, "lscyc", "retired decel cycle", menu_long_straight_cycle_ms,
                      MENU_LONG_STRAIGHT_CYCLE_MS_MIN, MENU_LONG_STRAIGHT_CYCLE_MS_MAX,
                      MENU_LONG_STRAIGHT_CYCLE_MS_STEP, MENU_LONG_STRAIGHT_CYCLE_MS_DEFAULT,
                      MENU_SLOT_LONG_STRAIGHT_CYCLE),
    /* 已停用：strms 确认后等待（槽 47 保留占位，2026-11-23 起不再显示）。 */

    /* 长直道阶梯减速：lsint 每多少 ms 减一次、lsstep 每次减多少、lsmin 减速下限 */
    MENU_PARAM_INT(MENU_PAGE_TUNE, "lsint", "straight decel ms", menu_straight_interval_ms,
                   MENU_LONG_STRAIGHT_INTERVAL_MIN, MENU_LONG_STRAIGHT_INTERVAL_MAX,
                   MENU_LONG_STRAIGHT_INTERVAL_STEP, MENU_LONG_STRAIGHT_INTERVAL_DEFAULT,
                   MENU_SLOT_STRAIGHT_INTERVAL),
    MENU_PARAM_INT(MENU_PAGE_TUNE, "lsstep", "straight decel step", menu_straight_step,
                   MENU_LONG_STRAIGHT_STEP_MIN, MENU_LONG_STRAIGHT_STEP_MAX,
                   MENU_LONG_STRAIGHT_STEP_STEP, MENU_LONG_STRAIGHT_STEP_DEFAULT,
                   MENU_SLOT_STRAIGHT_STEP),
    MENU_PARAM_INT(MENU_PAGE_TUNE, "lsmin", "straight min pwm", menu_straight_min_pwm,
                   MENU_LONG_STRAIGHT_MIN_PWM_MIN, MENU_LONG_STRAIGHT_MIN_PWM_MAX,
                   MENU_LONG_STRAIGHT_MIN_PWM_STEP, MENU_LONG_STRAIGHT_MIN_PWM_DEFAULT,
                   MENU_SLOT_STRAIGHT_MIN_PWM),
    /* spd_add：偏差稳定加速。已停用，保留槽位 21 */
    MENU_PARAM_HIDDEN(MENU_PAGE_TUNE, "spd_add", "add speed if stable", menu_speed_boost,
                      MENU_SPEED_BOOST_MIN, MENU_SPEED_BOOST_MAX, MENU_STEP_COARSE,
                      MENU_SPEED_BOOST_DEFAULT, MENU_SLOT_SPEED_BOOST),
    /* devfilt：偏差时间滤波 —— 上一帧占的比重（%） */
    MENU_PARAM(MENU_PAGE_TUNE, "devfilt", "dev LPF last wt%", dev_filter_last_pct,
               MENU_DEV_FILTER_LAST_MIN, MENU_DEV_FILTER_LAST_MAX, MENU_STEP_DEV_FILTER,
               MENU_DEV_FILTER_LAST_DEFAULT, MENU_SLOT_DEV_FILT),
    /* devrow：前瞻行距起始行多少行（槽 27） */
    MENU_PARAM(MENU_PAGE_TUNE, "devrow", "servo dev row above", dev_row_above,
               MENU_DEV_ROW_MIN, MENU_DEV_ROW_MAX, MENU_STEP_FINE,
               MENU_DEV_ROW_DEFAULT, MENU_SLOT_DEV_ROW),
    /* lidiv / ridiv（槽 35 / 36）：偏差降速分母，dmode = 0 时生效。
     * 偏差为正 → 右轮是内轮，用 ridiv；为负 → 左轮是内轮，用 lidiv。 */
    MENU_PARAM(MENU_PAGE_TUNE, "lidiv", "left inner divisor", diff_inner_divisor_left,
               MENU_DIFF_DIV_MIN, MENU_DIFF_DIV_MAX, MENU_STEP_FINE,
               MENU_DIFF_DIV_LEFT_DEFAULT, MENU_SLOT_DIFF_DIV_LEFT),
    MENU_PARAM(MENU_PAGE_TUNE, "ridiv", "right inner divisor", diff_inner_divisor_right,
               MENU_DIFF_DIV_MIN, MENU_DIFF_DIV_MAX, MENU_STEP_FINE,
               MENU_DIFF_DIV_RIGHT_DEFAULT, MENU_SLOT_DIFF_DIV_RIGHT),
    /* rwdiff：后轮差速总开关，1 = 允许降内轮速 */
    MENU_PARAM(MENU_PAGE_TUNE, "rwdiff", "rear diff on/off", menu_diff_en,
               MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE,
               MENU_DIFF_ENABLE_DEFAULT, MENU_SLOT_DIFF_ENABLE),
    /* dmode：差速口径，0 = 偏差降速，1 = 舵机打角降速 */
    MENU_PARAM_ENUM(MENU_PAGE_TUNE, "dmode", "0=dev 1=steer", diff_steer_mode,
                    MENU_DIFF_MODE_DEV, MENU_DIFF_MODE_STEER, MENU_STEP_FINE,
                    MENU_DIFF_MODE_DEFAULT, MENU_SLOT_DIFF_MODE, menu_diff_mode_labels),
    /* sratio：舵机打角 → 内轮降速比例；1.0 = 满舵降到 0，dmode = 1 时生效 */
    MENU_PARAM_PD(MENU_PAGE_TUNE, "sratio", "steer diff ratio", diff_steer_ratio,
                  MENU_DIFF_STEER_RATIO_MIN, MENU_DIFF_STEER_RATIO_MAX,
                  MENU_DIFF_STEER_RATIO_DEFAULT, MENU_SLOT_DIFF_STEER_RATIO),
    /* 已停用：mdiff 差速限幅（保留槽位 3） */
    MENU_PARAM_HIDDEN(MENU_PAGE_TUNE, "mdiff", "max diff limit", menu_max_diff,
                      MENU_MAX_DIFF_MIN, MENU_MAX_DIFF_MAX, MENU_STEP_COARSE,
                      MENU_MAX_DIFF_DEFAULT, MENU_SLOT_MDIFF),
    /* 已停用：spd_big 弯道基速 / dev_thr 大小偏差分界（槽 11 / 12）。
     * 仅保留行与槽位，维持 DFLASH 布局；速度计算不再使用。 */
    MENU_PARAM_HIDDEN(MENU_PAGE_TUNE, "spd_big", "retired big-dev spd", menu_speed_big,
                      MENU_BASE_SPEED_MIN, MENU_SPEED_RUNTIME_MAX, MENU_STEP_COARSE,
                      MENU_BASE_SPEED_BIG_DEFAULT, MENU_SLOT_SPEED_BIG),
    MENU_PARAM_HIDDEN(MENU_PAGE_TUNE, "dev_thr", "retired big-dev thr", menu_dev_thr,
                      MENU_DEV_THR_MIN, MENU_DEV_THR_MAX, MENU_STEP_FINE,
                      MENU_DEV_THR_DEFAULT, MENU_SLOT_DEV_THR),
    MENU_BACK_ROW(MENU_PAGE_TUNE, MENU_PAGE_TOP),

    /* ---------------- 环岛子页 ---------------- */
    MENU_RING_ITEM("detect", "L_DET + / R_DET -",    ring_bias_detect, MENU_SLOT_RING_DETECT, MENU_RING_DETECT_DEFAULT),
    MENU_RING_ITEM("rise",   "L-RING - / R-RING +",  ring_bias_rise,   MENU_SLOT_RING_RISE,   MENU_RING_RISE_DEFAULT),
    MENU_RING_ITEM("in",     "L_in - / R_in +",      ring_bias_in,     MENU_SLOT_RING_IN,     MENU_RING_IN_DEFAULT),
    MENU_RING_ITEM("found",  "LFOUND + / RFOUND -",  ring_bias_found,  MENU_SLOT_RING_FOUND,  MENU_RING_FOUND_DEFAULT),
    MENU_RING_ITEM("inif",   "L_in LF- / R_in RF+",  ring_bias_inif,   MENU_SLOT_RING_INIF,   MENU_RING_INIF_DEFAULT),
    /* inlost：inif 的追加量 —— 只有循左线模式 */
    MENU_RING_ITEM("inlost", "inside lost L- / R+",  ring_bias_inlost, MENU_SLOT_RING_INLOST, MENU_RING_INLOST_DEFAULT),
    /* riselst：inlost 在入口回升阶段的对应物 */
    MENU_RING_ITEM("riselst","rise lost L- / R+",    ring_bias_riselost, MENU_SLOT_RING_RISELOST, MENU_RING_RISELOST_DEFAULT),
    /* 已停用：旧 gap 入环宽度（保留槽位 16，不进入运行菜单） */
    MENU_PARAM_HIDDEN(MENU_PAGE_RING, "gap", "ring entry width max", ring_entry_gap_max,
                      MENU_RING_ENTRY_GAP_MIN, MENU_RING_ENTRY_GAP_MAX, MENU_STEP_FINE,
                      MENU_RING_ENTRY_GAP_DEFAULT, MENU_SLOT_RING_ENTRY_GAP),
    /* riang：进入 RISE 后累计的转角，达到门槛直接切 IN（度）。 */
    MENU_PARAM_INT(MENU_PAGE_RING, "riang", "gyro rise-in angle", ring_gyro_rise_angle,
                   MENU_RING_RISE_ANGLE_MIN, MENU_RING_RISE_ANGLE_MAX,
                   MENU_RING_RISE_ANGLE_STEP, MENU_RING_RISE_ANGLE_DEFAULT,
                   MENU_SLOT_RING_RISE_ANGLE),
    /* rang：陀螺仪辅助出环的角度门槛（度） */
    MENU_PARAM(MENU_PAGE_RING, "rang", "gyro exit angle", ring_gyro_exit_angle,
               MENU_RING_ANGLE_MIN, MENU_RING_ANGLE_MAX, MENU_RING_ANGLE_STEP,
               MENU_RING_ANGLE_DEFAULT, MENU_SLOT_RING_ANGLE),
    /* fhold：FOUND 出环保护帧数（0 = 不保护） */
    MENU_PARAM_INT(MENU_PAGE_RING, "fhold", "FOUND hold frames", menu_found_hold,
                   MENU_RING_FOUND_HOLD_MIN, MENU_RING_FOUND_HOLD_MAX,
                   MENU_RING_FOUND_HOLD_STEP, MENU_RING_FOUND_HOLD_DEFAULT,
                   MENU_SLOT_RING_FOUND_HOLD),
    /* rspd：环岛基速，只在 DETECT（环岛入口检测）/ RISE 阶段使用 */
    MENU_PARAM(MENU_PAGE_RING, "rspd", "ring base speed", menu_ring_speed,
               MENU_BASE_SPEED_MIN, MENU_SPEED_RUNTIME_MAX, MENU_STEP_COARSE,
               MENU_RING_SPEED_DEFAULT, MENU_SLOT_RING_SPEED),
    MENU_RING_PD_ITEM("rkp", "ring PD kp", menu_kp_ring, MENU_KP_MIN, MENU_KP_MAX,
                      MENU_SLOT_RKP, MENU_RKP_DEFAULT),
    MENU_RING_PD_ITEM("rkd", "ring PD kd", menu_kd_ring, MENU_KD_MIN, MENU_KD_MAX,
                      MENU_SLOT_RKD, MENU_RKD_DEFAULT),
    /* inkp：IN 补线阶段（外侧拐点已确认）P 项 kp 的额外系数，1.00 = 不变 */
    MENU_RING_PD_ITEM("inkp", "IN fill kp scale", menu_ring_in_kp,
                      MENU_RING_IN_KP_SCALE_MIN, MENU_RING_IN_KP_SCALE_MAX,
                      MENU_SLOT_RING_IN_KP, MENU_RING_IN_KP_SCALE_DEFAULT),
    /* 已停用：环岛限幅 rmdiff（保留槽位 13） */
    MENU_PARAM_HIDDEN(MENU_PAGE_RING, "rmdiff", "ring max diff", menu_mdiff_ring,
                      MENU_MAX_DIFF_MIN, MENU_MAX_DIFF_MAX, MENU_STEP_COARSE,
                      MENU_MAX_DIFF_RING_DEFAULT, MENU_SLOT_RMDIFF),
    MENU_BACK_ROW(MENU_PAGE_RING, MENU_PAGE_TOP),

    /* ---------------- 屏幕显示子页 ---------------- */
    MENU_PARAM(MENU_PAGE_DISP, "img", "live image on/off", menu_show_img,
               MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE,
               MENU_SHOW_IMAGE_DEFAULT, MENU_SLOT_SHOW_IMAGE),
    MENU_PARAM(MENU_PAGE_DISP, "dbg", "readouts on/off", menu_show_dbg,
               MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE,
               MENU_SHOW_DEBUG_DEFAULT, MENU_SLOT_SHOW_DEBUG),
    /* gray：底图换成二值化前的原始灰度图；img = 0 时没意义 */
    MENU_PARAM(MENU_PAGE_DISP, "gray", "raw gray vs binary", menu_show_gry,
               MENU_SHOW_MIN, MENU_SHOW_MAX, MENU_STEP_FINE,
               MENU_SHOW_GRAY_DEFAULT, MENU_SLOT_SHOW_GRAY),
    /* imtx：无线图传开关（UART2 TFT4；PC 端用本工程的 无线图传.html） */
    MENU_PARAM(MENU_PAGE_DISP, "imtx", "wireless image TX", menu_img_tx,
               MENU_IMG_TX_MIN, MENU_IMG_TX_MAX, MENU_STEP_FINE,
               MENU_IMG_TX_DEFAULT, MENU_SLOT_IMG_TX),
    /* thr_ofs：Otsu 阈值后的固定偏置（灰度 > Otsu + thr_ofs → 白） */
    MENU_PARAM(MENU_PAGE_DISP, "thr_ofs", "otsu threshold bias", menu_otsu_offset,
               MENU_OTSU_OFFSET_MIN, MENU_OTSU_OFFSET_MAX, MENU_STEP_FINE,
               MENU_OTSU_OFFSET_DEFAULT, MENU_SLOT_OTSU_OFFSET),
    /* expo：曝光时间，值越大图像越亮，直接写摄像头 */
    MENU_PARAM(MENU_PAGE_DISP, "expo", "camera exposure time", menu_exposure,
               MENU_EXPOSURE_MIN, MENU_EXPOSURE_MAX, MENU_EXPOSURE_STEP,
               MENU_EXPOSURE_DEFAULT, MENU_SLOT_EXPOSURE),
    MENU_BACK_ROW(MENU_PAGE_DISP, MENU_PAGE_TOP),

    /* 菜单直接触发按键盲盒：上电 → box → mtest → F5，不用先跑赛道 / 停车。
     * KEY_1 启停 / 正转，KEY_2 反转，两轮同速，速度取 ring 页的 rspd。 */
    MENU_ACTION_ROW(MENU_PAGE_BOX, "mtest", "F1 fwd/stop F2 rev", menu_action_box_motor),
    /* 已停用（2026-12-20）：原「斑马线反拖后自动进盲盒」的 enable 开关，以及
     * 更早满舵转圈的 dir / angle，运行菜单都隐藏，只留槽位 54 / 55 / 56 占位。 */
    MENU_PARAM_HIDDEN(MENU_PAGE_BOX, "enable", "retired box enable", menu_box_enable,
                      0.0f, 1.0f, 1.0f, 0.0f, MENU_SLOT_BOX_ENABLE),
    MENU_PARAM_HIDDEN(MENU_PAGE_BOX, "dir", "retired box direction", menu_box_direction,
                      0.0f, 1.0f, 1.0f, 0.0f, MENU_SLOT_BOX_DIRECTION),
    MENU_PARAM_HIDDEN(MENU_PAGE_BOX, "angle", "retired turn degrees", menu_box_degrees,
                      MENU_BOX_ANGLE_MIN, MENU_BOX_ANGLE_MAX, MENU_BOX_ANGLE_STEP,
                      MENU_BOX_ANGLE_DEFAULT, MENU_SLOT_BOX_ANGLE),
    MENU_PARAM_ENUM(MENU_PAGE_BOX, "xlimit", "limit CROSS entries", menu_cross_limit,
                    0.0f, 1.0f, 1.0f, 0.0f, MENU_SLOT_CROSS_LIMIT, menu_box_enable_labels),
    MENU_PARAM_INT(MENU_PAGE_BOX, "xmax", "CROSS max per run", menu_cross_max,
                   MENU_CROSS_COUNT_MIN, MENU_CROSS_COUNT_MAX, MENU_CROSS_COUNT_STEP,
                   MENU_CROSS_COUNT_DEFAULT, MENU_SLOT_CROSS_MAX),
    MENU_PARAM_INT(MENU_PAGE_BOX, "zstop", "stop at zebra no.", menu_zebra_stop,
                   MENU_ZEBRA_STOP_MIN, MENU_ZEBRA_STOP_MAX, MENU_ZEBRA_STOP_STEP,
                   MENU_ZEBRA_STOP_DEFAULT, MENU_SLOT_ZEBRA_STOP),
    MENU_PARAM_ENUM(MENU_PAGE_BOX, "rlimit", "limit ring entries", menu_ring_limit,
                    0.0f, 1.0f, 1.0f, 0.0f, MENU_SLOT_RING_LIMIT, menu_box_enable_labels),
    MENU_PARAM_INT(MENU_PAGE_BOX, "rmax", "ring IN max per run", menu_ring_max,
                   MENU_RING_COUNT_MIN, MENU_RING_COUNT_MAX, MENU_RING_COUNT_STEP,
                   MENU_RING_COUNT_DEFAULT, MENU_SLOT_RING_MAX),
    MENU_BACK_ROW(MENU_PAGE_BOX, MENU_PAGE_TOP),

    /* ---------------- 参数组 ---------------- */
    /* 只有 modify -> 组名才覆盖三套存档；普通调参仍只保存当前参数。 */
    MENU_ENTER_ROW(MENU_PAGE_PARAMS, "modify", "save current to slot", MENU_PAGE_STORE),
    MENU_ENTER_ROW(MENU_PAGE_PARAMS, "read", "load saved profile", MENU_PAGE_READ),
    MENU_BACK_ROW(MENU_PAGE_PARAMS, MENU_PAGE_TOP),

    MENU_PROFILE_ROW(MENU_PAGE_STORE, MENU_ROW_STORE, "low",    "F5 = overwrite low",  0),
    MENU_PROFILE_ROW(MENU_PAGE_STORE, MENU_ROW_STORE, "mid",    "F5 = overwrite mid",  1),
    MENU_PROFILE_ROW(MENU_PAGE_STORE, MENU_ROW_STORE, "high",   "F5 = overwrite high", 2),
    /* 名称列只有 7 字符：extra high 显示为 xhigh */
    MENU_PROFILE_ROW(MENU_PAGE_STORE, MENU_ROW_STORE, "higher", "F5 = save higher",    3),
    MENU_PROFILE_ROW(MENU_PAGE_STORE, MENU_ROW_STORE, "xhigh",  "F5 = save xhigh",     4),
    MENU_BACK_ROW_DESC(MENU_PAGE_STORE, MENU_PAGE_PARAMS, "F5 = back to params"),

    MENU_PROFILE_ROW(MENU_PAGE_READ, MENU_ROW_READ, "low",    "F5 = load low",    0),
    MENU_PROFILE_ROW(MENU_PAGE_READ, MENU_ROW_READ, "mid",    "F5 = load mid",    1),
    MENU_PROFILE_ROW(MENU_PAGE_READ, MENU_ROW_READ, "high",   "F5 = load high",   2),
    MENU_PROFILE_ROW(MENU_PAGE_READ, MENU_ROW_READ, "higher", "F5 = load higher", 3),
    MENU_PROFILE_ROW(MENU_PAGE_READ, MENU_ROW_READ, "xhigh",  "F5 = load xhigh",  4),
    MENU_BACK_ROW_DESC(MENU_PAGE_READ, MENU_PAGE_PARAMS, "F5 = back to params"),
};

/* 静态表行数（含隐藏行）。运行表的行数由 menu_runtime_num() 现算，
 * 不再手写“总行数 - 隐藏几项”这类容易忘改的常数。 */
#define MENU_ITEM_NUM               (sizeof(menu_items) / sizeof(menu_items[0]))

/* 当前选中的是第几项（menu_items[] 的**全局下标**）。
* ★ 不变式：menu_sel 永远落在 menu_level 那一层里 —— 只有两个地方会改它 */
static uint8 menu_sel = 0;

/* 当前在哪一层（值就是 menu_page_enum）。顶层 = MENU_PAGE_TOP，进子页时改成 */
static uint8 menu_level = MENU_PAGE_TOP;

/* 1 = 进菜单后改过值、还没写 DFLASH。除了屏幕上那个 UNSAVED，它还是 */
static uint8 menu_dirty = 0;

/* 每个父页记录自己的入口位置，支持 params -> modify/read 的多层返回。
 * 长度 = MENU_PAGE_COUNT，加页不用改这里。 */
static uint8 menu_parent_sel[MENU_PAGE_COUNT];
static const char *menu_notice = NULL;

/* 按下事件锁存表：中断里置 1（menu_key_scan），主循环消费后清 0。
 * 主循环里那个"看起来没被改过"的读缓存到寄存器里，事件就永远看不见了。 */
static volatile uint8 key_event[KEY_NUMBER];
/* 长按加 / 减的重复计数（1ms 一拍）：LONG_PRESS 期间递减到 0 就补一个事件，
 * 再装回 MENU_KEY_REPEAT_MS。短按 / 松开时清 0。 */
static volatile uint16 key_repeat_count[KEY_NUMBER];

/* 参数 → DFLASH */

/* 固定槽布局，不能随新增菜单行数变化；特殊行不占槽。
 * 2026-10-27 起每个槽存 int32 x100（参数值 ×100），不再存 float 位。
 * 槽数 = MENU_SLOT_COUNT，加参数自动变长（旧记录多读出的槽是 0xFF..FF，
 * menu_pick() 会换成默认值）；rows 固定 35，只作格式标记，新旧格式由
 * MENU_FLASH_MAGIC 区分。 */
#define MENU_FLASH_SLOTS            MENU_SLOT_COUNT
#define MENU_FLASH_ROWS             35u
/* 页 0 为当前参数；页 1 ~ 5 分别为 low / mid / high / higher / xhigh。 */
#define MENU_PROFILE_COUNT          5u

typedef union
{
    struct
    {
        uint32 magic;                   /* 必须等于 MENU_FLASH_MAGIC 才算有效 */
        uint32 rows;                    /* 格式标记，固定 MENU_FLASH_ROWS */
        int32  value[MENU_FLASH_SLOTS]; /* 参数值 ×100，按各项的 slot 直接找位置 */
    } field;
    uint32 word[2 + MENU_FLASH_SLOTS];
} menu_flash_t;

/* 记录占几个 uint32（= flash_read_page / flash_write_page 的 len）。
 * 与导航表的行数无关。 */
#define MENU_FLASH_WORDS            (sizeof(menu_flash_t) / sizeof(uint32))

/* menu_clamp — 把值夹到 [lo, hi] */
static float menu_clamp(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* ---- 运行表 ----
 * 静态表 menu_items[] 是“源”；运行表做两件事：
 *   ① 剔掉带 MENU_FLAG_HIDDEN 的行（已停用的参数只留槽位，不进菜单）；
 *   ② 按页号排序，保证同一页的行在运行表里连续 ——
 *      menu_page_range() 和上下选择都依赖这个连续性。
 * 这样 menu_items[] 里可以按主题随便加行，不用管页的先后顺序，
 * 也不用手工维护“总行数减几”的常数。 */
static menu_item_t menu_runtime[MENU_ITEM_NUM];
static uint8 menu_runtime_count = 0u;
static uint8 menu_runtime_ready = 0u;

static const menu_item_t *menu_runtime_items(void)
{
    uint32 i;
    uint8  page;
    uint8  pass;
    uint8  n = 0u;

    if (!menu_runtime_ready)
    {
        for (page = 0u; page < MENU_PAGE_COUNT; page++)
        {
            /* 两趟：先普通行，再把 back 放最后。
             * 这样新参数即使插在 back 行后面，运行时也仍然排在返回项之前。 */
            for (pass = 0u; pass < 2u; pass++)
            {
                for (i = 0u; i < MENU_ITEM_NUM; i++)
                {
                    uint8 is_back;

                    if (menu_items[i].page != page ||
                        (menu_items[i].flags & MENU_FLAG_HIDDEN) != 0u)
                        continue;

                    is_back = (uint8)(menu_items[i].kind == MENU_ROW_BACK);
                    if (is_back != pass)
                        continue;

                    menu_runtime[n++] = menu_items[i];
                }
            }
        }

        menu_runtime_count = n;
        menu_runtime_ready = 1u;
    }

    return menu_runtime;
}

/* 运行表行数 —— 所有遍历运行表的地方都用它，不要用 MENU_ITEM_NUM。 */
static uint8 menu_runtime_num(void)
{
    (void)menu_runtime_items();
    return menu_runtime_count;
}

/* 百分位整数 ↔ float 本体。
 * 用除法而不是 *0.01f：100.0f 可精确表示，除法结果更贴近真正的 n/100。
 * PD 参数只有这一份 float 本体，x100 只在“按键步进 / 显示”时临时换算：
 * 一次 ±1 后立即写回，不会累积 float 误差。 */
static float menu_x100_to_float(int32 x100)
{
    return (float)x100 / 100.0f;
}

static int32 menu_float_to_x100(float v)
{
    return (int32)(v * 100.0f + (v >= 0.0f ? 0.5f : -0.5f));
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
    const menu_item_t *items = menu_runtime_items();
    uint8 i, n = menu_runtime_num();

    for (i = 0; i < n; i++)
    {
        if (items[i].kind != MENU_ROW_PARAM || items[i].value == NULL)
            continue;

        *items[i].value = items[i].dflt;
    }
}

/* menu_flash_load — 从 DFLASH 读回参数
 * 新格式（MENU_FLASH_MAGIC 0x50445436）：每个 slot 是 int32 x100。
 * 旧 float 存档直接判无效，不读取、不迁移；升级后需重新保存三套参数。 */
static uint8 menu_flash_load(uint8 page)
{
menu_flash_t rec;
    const menu_item_t *items = menu_runtime_items();
    uint8 i, n = menu_runtime_num();

    for (i = 0; i < MENU_FLASH_WORDS; i++) rec.word[i] = 0;
    flash_read_page(0, page, rec.word, (uint16)MENU_FLASH_WORDS);
    if (rec.field.magic != MENU_FLASH_MAGIC ||
        rec.field.rows != (uint32)MENU_FLASH_ROWS)
    {
        /* 空参数组或无效记录不改变当前值。上电默认值由 menu_init 先设置。 */
        return 0;
    }

    for (i = 0; i < n; i++)
    {
        const menu_item_t *item = &items[i];
        float v;
        float fallback;

        if (item->kind != MENU_ROW_PARAM || item->value == NULL ||
            item->slot >= MENU_FLASH_SLOTS)
            continue;

        v = menu_x100_to_float(rec.field.value[item->slot]);
        fallback = item->dflt;
        /* 开关和方向只接受精确的 0/1，异常存档不能误启用任务。 */
        if ((item->slot == MENU_SLOT_BOX_ENABLE || item->slot == MENU_SLOT_BOX_DIRECTION ||
             item->slot == MENU_SLOT_CROSS_LIMIT || item->slot == MENU_SLOT_RING_LIMIT) &&
            v != 0.0f && v != 1.0f)
            v = fallback;
        if ((item->slot == MENU_SLOT_CROSS_MAX || item->slot == MENU_SLOT_ZEBRA_STOP ||
             item->slot == MENU_SLOT_RING_MAX) &&
            rec.field.value[item->slot] % 100 != 0)
            v = fallback;

        /* thr_ofs 是 2026-11-04 新拿的槽 37，旧存档里这一格是 0xFF..FF
         * （按 int32 读 = -1，换算成 -0.01）。这个值永远是"没存过"的标记
         * ——合法值都是整数、x100 存的是 100 的倍数——不能当成 -0.01 收下，
         * 否则升级后偏置会从默认 +20 悄悄变成 0。 */
        if (item->slot == MENU_SLOT_OTSU_OFFSET &&
            rec.field.value[MENU_SLOT_OTSU_OFFSET] == -1)
            v = fallback;

        /* lidiv / ridiv 是 2026-10-31 从旧 idiv 拆出来的：旧存档的 35 / 36
         * 槽没有值，沿用旧 idiv（槽 28）的调参，避免升级后回到默认值。
         * 今后正常保存过的 35 / 36 有效时仍以新槽为准。 */
        if (item->slot == MENU_SLOT_DIFF_DIV_LEFT ||
            item->slot == MENU_SLOT_DIFF_DIV_RIGHT)
        {
            float old = menu_x100_to_float(rec.field.value[MENU_SLOT_DIFF_DIV]);
            if (old >= MENU_DIFF_DIV_MIN && old <= MENU_DIFF_DIV_MAX)
                fallback = old;
        }

        /* rspeed 是 2026-12-14 从统一 speed 拆出来的右轮基速（槽 50）。
         * 旧存档这一格是 0xFF..FF（按 int32 读 = -1），此时沿用原 speed
         * （槽 2）的值，避免升级后右轮悄悄回到默认 900。 */
        if (item->slot == MENU_SLOT_RIGHT_SPEED &&
            rec.field.value[MENU_SLOT_RIGHT_SPEED] == -1)
        {
            float old = menu_x100_to_float(rec.field.value[MENU_SLOT_SPEED]);
            if (old >= MENU_BASE_SPEED_MIN && old <= MENU_SPEED_RUNTIME_MAX)
                fallback = old;
        }

        *item->value = menu_pick(v, item->min, item->max, fallback);
    }

    return 1;
}

/* menu_flash_save — 把当前参数写进 DFLASH */
static void menu_flash_save(uint8 page)
{
menu_flash_t rec;
    const menu_item_t *items = menu_runtime_items();
    uint8 i, n = menu_runtime_num();

/* 整条先填 0xFF（当 int32 读是 -1，读回时会被 menu_pick 换成默认值）。 */
    for (i = 0; i < MENU_FLASH_WORDS; i++)
        rec.word[i] = 0xFFFFFFFFu;

    rec.field.magic = MENU_FLASH_MAGIC;
    rec.field.rows  = MENU_FLASH_ROWS;

    for (i = 0; i < n; i++)
    {
        if (items[i].kind != MENU_ROW_PARAM || items[i].value == NULL ||
            items[i].slot >= MENU_FLASH_SLOTS)
            continue;

        /* 落位由这一行自己的槽号决定，和表里的先后顺序无关（见 MENU_SLOT_*）。
         * 同一个槽号被两项占用的话后写的赢 —— 那是表的错。
         * 所有参数统一存 x100 整数。 */
        rec.field.value[items[i].slot] =
            menu_float_to_x100(*items[i].value);
    }

    flash_write_page(0, page, rec.word, (uint16)MENU_FLASH_WORDS);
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
 * ★ 返回值不能省：动作行没有 value，未判断就解引用会飞。
 * ★ 新增参数只要在行宏里选了 MENU_FMT_PD，这里自动按 0.01 精确步进。 */
static uint8 menu_item_step(int8 dir)
{
    const menu_item_t *item = &menu_runtime_items()[menu_sel];

    if (item->kind != MENU_ROW_PARAM || item->value == NULL)
        return 0;

    if (item->fmt == MENU_FMT_PD)
    {
        /* PD / 比例：x100 整数 ±1，不受 float 累加误差影响。 */
        int32 lo = menu_float_to_x100(item->min);
        int32 hi = menu_float_to_x100(item->max);
        int32 v  = menu_float_to_x100(*item->value) + dir;

        if (v < lo) v = lo;
        if (v > hi) v = hi;
        *item->value = menu_x100_to_float(v);
    }
    else
    {
        *item->value += (float)dir * item->step;
        *item->value = menu_clamp(*item->value, item->min, item->max);
    }

    if (item->value == &menu_exposure)
        menu_apply_exposure();

    /* 舵机中值改一下就立刻回中，方便在菜单里直接看机械零位。 */
    if (item->value == &menu_servo_center)
        pwm_set_duty(SERVO_PWM, (uint16)menu_servo_center);

    return 1;
}

/* 按键事件 */

/* menu_clear_events — 丢掉所有还没被消费的按下事件 */
static void menu_clear_events(void)
{
    uint8 i;

    for (i = 0; i < KEY_NUMBER; i++)
    {
        key_event[i] = 0;
        key_repeat_count[i] = 0;
    }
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

/* menu_take_key_press — 取走并消费任意一个按键（KEY_1 ~ KEY_5）的按下事件。
 * 盲盒按键控制用；返回 1 = 有事件且已清掉，0 = 没有。 */
uint8 menu_take_key_press(uint8 key)
{
    if (key >= (uint8)KEY_NUMBER || !key_event[key])
        return 0;

    key_event[key] = 0;
    return 1;
}

void menu_key_scan(void)
{
    uint8 i;

    for (i = 0; i < KEY_NUMBER; i++)
    {
        key_state_enum state = key_get_state((key_index_enum)i);

        /* key_scanner() 刚跑完，此刻的 KEY_SHORT_PRESS 就是"这一拍松开了一个短按"。
         * 下一拍它会变回 KEY_RELEASE，所以只能在这里锁存。 */
        if (state == KEY_SHORT_PRESS)
        {
            key_event[i] = 1;
            key_repeat_count[i] = 0;
        }
        /* 长按：只给加 / 减补重复事件，参数按住不放时一直加 / 减。
         * 22 的 Menu_KeyEvent 是 LONG_PRESS 也返回一次；本工程加 100ms 间隔，
         * 免得 1ms 中断直接把参数刷到底。 */
        else if (state == KEY_LONG_PRESS &&
                 (i == MENU_KEY_PLUS || i == MENU_KEY_MINUS))
        {
            if (key_repeat_count[i] == 0)
            {
                key_event[i] = 1;
                key_repeat_count[i] = MENU_KEY_REPEAT_MS;
            }
            else if (--key_repeat_count[i] == 0)
            {
                key_event[i] = 1;
                key_repeat_count[i] = MENU_KEY_REPEAT_MS;
            }
        }
        else
        {
            key_repeat_count[i] = 0;
        }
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

/* 数值显示的位数：4 位整数 + 1 位小数。 */
#define MENU_VALUE_INT_DIGITS       4
#define MENU_VALUE_DECIMALS         1

/* PD 值显示：直接按百分位整数拼 "n.nn"。
 * 不走 tft180_show_float()：它的 func_double_to_str() 对小数部分截断，
 * 会把 0.93f 显示成 0.92。宽度与 show_float(4,2) 的缓冲区一致（8 字符），
 * 末尾补空格覆盖上一次更长的读数。 */
static void menu_show_pd_x100(uint16 x, uint16 y, int32 x100)
{
    char buf[16];
    char tmp[12];
    uint8 neg = 0;
    int32 ip;
    int32 fp;
    uint8 n = 0;
    uint8 i = 0;

    if (x100 < 0)
    {
        neg = 1u;
        x100 = -x100;
    }

    ip = x100 / 100;
    fp = x100 % 100;

    do
    {
        if (i < (uint8)(sizeof(tmp) - 1u))
            tmp[i++] = (char)('0' + (ip % 10));
        ip /= 10;
    } while (ip != 0);

    if (neg)
        buf[n++] = '-';

    while (i != 0 && n < (uint8)(sizeof(buf) - 4u))
        buf[n++] = tmp[--i];

    buf[n++] = '.';
    buf[n++] = (char)('0' + (fp / 10));
    buf[n++] = (char)('0' + (fp % 10));

    /* 固定 8 字符宽（4 位整数 + '.' + 2 位小数），补空格盖掉旧读数 */
    while (n < (uint8)(MENU_VALUE_INT_DIGITS + 2U + 2U) &&
           n < (uint8)(sizeof(buf) - 1u))
        buf[n++] = ' ';

    buf[n] = '\0';
    tft180_show_string(x, y, buf);
}

/* menu_page_range — 数出某一页在运行表里占哪几行
 * 运行表按页排好序，所以同一页的行一定连续。 */
static void menu_page_range(uint8 page, uint8 *first, uint8 *count)
{
    const menu_item_t *items = menu_runtime_items();
    uint8 i, n = menu_runtime_num();

    *first = 0;
    *count = 0;

    for (i = 0; i < n; i++)
    {
        if (items[i].page != page)
            continue;

        if (*count == 0)
            *first = i;

        (*count)++;
    }
}

/* 枚举参数的文字：值四舍五入取整后查 labels[]；越界 / 没给表时显示 "?"。 */
static const char *menu_enum_label(const menu_item_t *item)
{
    int32 idx;
    uint8 i = 0;

    if (item->labels == NULL)
        return "?";

    idx = (int32)(*item->value + 0.5f);
    if (idx < 0)
        idx = 0;

    while (item->labels[i] != NULL)
    {
        if ((int32)i == idx)
            return item->labels[i];
        i++;
    }

    return "?";
}

/* menu_draw_item — 画参数表里的一行 */
static void menu_draw_item(uint8 idx, uint16 y)
{
    const menu_item_t *item = &menu_runtime_items()[idx];

    tft180_show_string(MENU_COL_MARK,  y, (idx == menu_sel) ? ">" : " ");
    tft180_show_string(MENU_COL_NAME,  y, item->name);
    tft180_show_string(MENU_COL_COLON, y, ":");

    switch (item->kind)
    {
    case MENU_ROW_PARAM:
        /* 怎么显示完全由 item->fmt 决定，加参数不用改这里。 */
        switch (item->fmt)
        {
        case MENU_FMT_PD:
            menu_show_pd_x100(MENU_COL_VALUE, y, menu_float_to_x100(*item->value));
            break;

        case MENU_FMT_INT:
            /* 占空比 10000 = 100%：show_float 只保留 4 位整数，会把 10000 截掉。 */
            tft180_show_int(MENU_COL_VALUE, y, (int32)(*item->value), 5);
            break;

        case MENU_FMT_ENUM:
            tft180_show_string(MENU_COL_VALUE, y, menu_enum_label(item));
            break;

        case MENU_FMT_FLOAT1:
        default:
            tft180_show_float(MENU_COL_VALUE, y, *item->value,
                              MENU_VALUE_INT_DIGITS, MENU_VALUE_DECIMALS);
            break;
        }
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

    case MENU_ROW_STORE:
        tft180_show_string(MENU_COL_VALUE, y, "save");
        break;

    case MENU_ROW_READ:
        tft180_show_string(MENU_COL_VALUE, y, "load");
        break;

    case MENU_ROW_ACTION:
        tft180_show_string(MENU_COL_VALUE, y, "run");
        break;

    default:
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
    if (menu_notice != NULL)
        tft180_show_string(0, 112, menu_notice);
}

/* 退出菜单时把画笔颜色还原成库里默认的红字白底 —— 循迹页那些 */
static void menu_restore_pen(void)
{
    tft180_set_color(TFT180_DEFAULT_PENCOLOR, TFT180_DEFAULT_BGCOLOR);
}

/* BOX 页 mtest 动作：一键进入按键盲盒（不用先跑赛道 / 停车）。
 * 返回 0 = 不重绘菜单（屏幕留给盲盒提示页）；进入失败返回 1 让提示显示。
 * 盲盒期间 cpu0_main 的 BOX 分支接管屏幕（state 值在 (80,64) 刷新），
 * F5 由主循环处理后回菜单（menu_resume()）。 */
static uint8 menu_action_box_motor(void)
{
    if (!stop_box_begin())
    {
        menu_set_notice("need rspd > 0");
        return 1u;
    }

    menu_clear_events();      /* 本次 F5 以外的残留事件不带进盲盒 */
    menu_restore_pen();
    tft180_clear();
    tft180_set_color(RGB565_BLACK, RGB565_WHITE);
    tft180_show_string(0, 0,  "BOX KEY MOTOR");
    tft180_show_string(0, 16, "F1: fwd / stop");
    tft180_show_string(0, 32, "F2: reverse");
    tft180_show_string(0, 48, "F5: back to menu");
    tft180_show_string(0, 64, "state:");
    tft180_show_string(80, 64, stop_box_state_name());
    return 0u;
}

/* menu_apply_to_car — 把内存里的参数交给运行中的车 */
static void menu_apply_to_car(void)
{
    diff_turn.kp = menu_kp;
    diff_turn.kd = menu_kd;
    diff_turn.kp_ring = menu_kp_ring;
    diff_turn.kd_ring = menu_kd_ring;
    diff_turn.in_repair_kp_scale = menu_ring_in_kp;
    /* 标定行程为中值两侧各 160（100Hz 口径，等同原 50Hz 的 ±80）；旧差速限幅不参与舵机算法。 */
    diff_turn.max_diff = (int16)SERVO_TRAVEL;
    diff_turn.max_diff_ring = (int16)SERVO_TRAVEL;
    /* 舵机 PD 死区：3.0 的 188 偏差口径固定 2（对应 "。。。" 的 ±1 压缩像素）。 */
    diff_turn.dead_zone = SERVO_DEAD_ZONE_PX;
    diff_turn.have_last = 0;   /* PD：下一帧只对齐 D 基线 */
    /* 舵机中值：上电加载参数 / 读档 / 发车前都把 PWM 拉到菜单里的中值 */
    pwm_set_duty(SERVO_PWM, (uint16)menu_servo_center);
}

/* menu_save_if_dirty — "改过才写"的一次存盘（2026-09-28 两级改造加的） */
static void menu_save_if_dirty(void)
{
    if (!menu_dirty)
        return;

    menu_flash_save(MENU_FLASH_PAGE);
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

/* 给 MENU_ROW_ACTION 回调用的底行提示：传 NULL 清除。
 * 提示只活到下一次按键 / 重绘（menu_update 会在 F5 开头清空它）。 */
void menu_set_notice(const char *text)
{
    menu_notice = text;
}

void menu_init(void)
{
    menu_state = MENU_STATE_RUN;
    menu_dirty = 0;
    menu_sel   = 0;
    menu_level = MENU_PAGE_TOP;
    menu_notice = NULL;
    menu_clear_events();

    /* 先摆默认值，再让 DFLASH 里的真值覆盖它 —— 读失败（没存过/旧格式/脏数据） */
    menu_load_defaults();
    (void)menu_flash_load(MENU_FLASH_PAGE);

    /* 立刻生效：上电就是上次调好的参数，不用先进一次菜单。 */
    menu_apply_to_car();

    /* 曝光得单独下一次（它不在 diff_turn 里，消费方也不是每帧读）：把 DFLASH / */
    menu_apply_exposure();
}

int16 menu_get_left_base_speed(void)
{
    /* 步长是 100、范围也是整数，所以这里取整不会有意外的小数被截掉。
     * 万一以后把 MENU_STEP_COARSE 改成小数，这里要改成四舍五入。 */
    return (int16)menu_left_speed;
}

int16 menu_get_right_base_speed(void)
{
    return (int16)menu_right_speed;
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

/* 无线图传开关（见 menu.h 的"无线图传开关"）。 */
uint8 menu_imgtx_on(void)
{
    return (uint8)(menu_img_tx > 0.5f);
}

/* 后轮差速总开关（见 menu.h 的"后轮差速总开关"）。判据写 > 0.5 的道理同上
 * （DFLASH 里读回小数时 0.4 当 0、0.6 当 1）。 */
uint8 menu_diff_enable(void)
{
    return (uint8)(menu_diff_en > 0.5f);
}

uint8 menu_zebra_stop_target(void)
{
    return (uint8)menu_zebra_stop;
}

/* dryrun 禁止循迹驱动（反拖等输出）；菜单触发的按键盲盒不受它限制。 */
uint8 menu_motor_on(void)
{
    return menu_run_motor;
}

/* ★ 2026-11-07 删除弯道基速：menu_get_big_dev_speed() / menu_get_dev_threshold()
 * 随之删除。速度不再按偏差向 spd_big 降，普通路段始终用 lspeed / rspeed。 */

/* Otsu 阈值后的固定偏置（disp 子页的 thr_ofs）。步长 1、范围是整数，取整无损。 */
int16 menu_get_otsu_offset(void)
{
    return (int16)menu_otsu_offset;
}

/* 舵机中值（normal 子页的 scenter）：100Hz 占空比，1000 = 1.000ms。
 * 步长 1、范围是整数，取整无损（与 menu_get_otsu_offset 同口径）。 */
int16 menu_get_servo_center(void)
{
    return (int16)menu_servo_center;
}

/* 偏差稳定时**直接加在基速上**的一段速度（2026-10-01 加）—— 和上面两条基速 */
int16 menu_get_speed_boost(void)
{
return 0; /* 保留旧接口，稳定偏差加速已经删除。 */
}

/* 环岛基速（2026-10-01 加；2026-11-17 起在 DETECT / RISE 阶段生效，
 * IN / FOUND 用普通基速）—— 和上面两条一个口径，也是绝对值。 */
int16 menu_get_ring_speed(void)
{
    return (int16)menu_ring_speed;
}

/* FOUND 出环保护帧数（= ring 子页的 fhold）。步长 1、范围是整数，取整无损；
 * DFLASH 脏数据读出负数时按 0（不保护）处理。 */
uint16 menu_get_found_hold_frames(void)
{
    if (menu_found_hold <= 0.0f) return 0U;
    return (uint16)(menu_found_hold + 0.5f);
}

/* 长直道阶梯减速（normal 子页 lsint / lsstep / lsmin）。 */
uint16 menu_get_long_straight_interval_ms(void)
{
    if (menu_straight_interval_ms < 1.0f) return 1U;
    return (uint16)(menu_straight_interval_ms + 0.5f);
}

int16 menu_get_long_straight_step(void)
{
    if (menu_straight_step <= 0.0f) return 0;
    return (int16)menu_straight_step;
}

int16 menu_get_long_straight_min_pwm(void)
{
    if (menu_straight_min_pwm < 0.0f) return 0;
    return (int16)menu_straight_min_pwm;
}

void menu_enter(void)
{
    /* ---- 进菜单：先把车停住（PWM 给 0，滑行停，不反拖）---- */
    if (stop_state == STOP_STATE_BOX) return;
    diff_turn_set_motor(0, 0);

    /* 每次都从**顶层**开始（光标 = 表的第 0 行 = 顶层的 launch）。 */
    menu_level   = MENU_PAGE_TOP;
    menu_sel     = 0;
    menu_notice = NULL;

    menu_state = MENU_STATE_EDIT;
    menu_draw();

    /* 进菜单的那一次按下不再顺带触发别的键 */
    menu_clear_events();
}

/* menu_resume — 从按键盲盒回到菜单：保留当前层和光标（仍停在 BOX 页 mtest 上），
 * 清掉按键事件并把菜单页重画出来。 */
void menu_resume(void)
{
    menu_notice = NULL;
    menu_state = MENU_STATE_EDIT;
    menu_clear_events();
    menu_draw();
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
        menu_notice = NULL;

        switch (menu_runtime_items()[menu_sel].kind)
        {
        case MENU_ROW_ENTER:
        {
            uint8 first, count;

            /* 记住本页光标，逐层返回时仍选中刚才的入口。 */
            menu_parent_sel[menu_level] = menu_sel;

            /* 进子页：光标落该页第一行（menu_page_range 扫表得出） */
            menu_level = menu_runtime_items()[menu_sel].enter_page;
            menu_page_range(menu_level, &first, &count);
            menu_sel = first;

            redraw = 1;
            break;
        }

        case MENU_ROW_LAUNCH:
        case MENU_ROW_DRYRUN:
            /* 顶层仅有的两个放行口（原来那行 exit 已经不在表里了）。 */
            menu_save_if_dirty();
            menu_apply_to_car();

            menu_run_motor = (uint8)(menu_runtime_items()[menu_sel].kind == MENU_ROW_LAUNCH);
            menu_state = MENU_STATE_RUN;

            /* launch 和 dryrun 都从首条斑马线前开始。 */
            stop_begin_run();
            track_begin_run(menu_cross_limit == 1.0f ? (int16)menu_cross_max : -1,
                            menu_ring_limit == 1.0f ? (int16)menu_ring_max : -1);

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
            /* 自动保存只更新当前参数，不覆盖五组存档。 */
            menu_save_if_dirty();

            menu_level = menu_runtime_items()[menu_sel].enter_page;
            menu_sel = menu_parent_sel[menu_level];
            redraw = 1;
            break;

        case MENU_ROW_STORE:
        {
            static const char *saved[] = { "low saved", "mid saved", "high saved",
                                           "higher saved", "xhigh saved" };
            uint8 profile = menu_runtime_items()[menu_sel].slot;
            if (profile < MENU_PROFILE_COUNT)
            {
                menu_flash_save((uint8)(MENU_FLASH_PROFILE_FIRST_PAGE + profile));
                menu_save_if_dirty();
                menu_notice = saved[profile];
            }
            redraw = 1;
            break;
        }

        case MENU_ROW_READ:
        {
            static const char *loaded[] = { "low loaded", "mid loaded", "high loaded",
                                            "higher loaded", "xhigh loaded" };
            static const char *empty[] = { "low empty/invalid", "mid empty/invalid",
                                           "high empty/invalid", "higher empty/invalid",
                                           "xhigh empty/invalid" };
            uint8 profile = menu_runtime_items()[menu_sel].slot;
            if (profile < MENU_PROFILE_COUNT)
            {
                if (menu_flash_load((uint8)(MENU_FLASH_PROFILE_FIRST_PAGE + profile)))
                {
                    menu_apply_to_car();
                    menu_apply_exposure();
                    /* 读取成功即成为当前参数，下次上电也沿用这套值。 */
                    menu_dirty = 1;
                    menu_save_if_dirty();
                    menu_notice = loaded[profile];
                }
                else
                    menu_notice = empty[profile];
            }
            redraw = 1;
            break;
        }

        case MENU_ROW_ACTION:
            /* 通用动作：回调返回 1 = 需要重绘；提示文字在回调里用
             * menu_set_notice() 设置。加新功能只需要写回调 + 一行 MENU_ACTION_ROW。 */
            if (menu_runtime_items()[menu_sel].action != NULL)
                redraw = menu_runtime_items()[menu_sel].action();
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
        menu_notice = NULL;
        redraw = 1;
    }
    if (key_event[MENU_KEY_DOWN])
    {
        key_event[MENU_KEY_DOWN] = 0;
        menu_item_next();
        menu_notice = NULL;
        redraw = 1;
    }

    /* ---- F2 / F4：改选中那一项的值，各按一次走一个步长 ---- */
    if (key_event[MENU_KEY_PLUS])
    {
        key_event[MENU_KEY_PLUS] = 0;
        if (menu_item_step(+1))
        {
            menu_dirty = 1;
            menu_notice = NULL;
            redraw = 1;
        }
    }
    if (key_event[MENU_KEY_MINUS])
    {
        key_event[MENU_KEY_MINUS] = 0;
        if (menu_item_step(-1))
        {
            menu_dirty = 1;
            menu_notice = NULL;
            redraw = 1;
        }
    }

    if (redraw)
        menu_draw();

    return 1;
}
