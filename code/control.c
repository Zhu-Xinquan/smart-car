#include <control.h>
#include "track.h"      /* 只为读 track_in_ring（本帧用哪一套 PD），见下 */
#include "menu.h"       /* 只为读 dev_thr（menu_get_dev_threshold），见"自适应 kd" */

DiffTurn_t diff_turn;
int16 left;
int16 right;

/* 上一次 PD 求差速的输出（= diff_turn_get_diff() 的返回值，舵机占空比偏移量，
 * 夹在 ±80）。2026-10-14 加，**只给串口调试回传读**（search.c 的 bt_send_debug()，
 * 由 cpu0_main.c 每帧调）—— 控制链路一个消费方都没有，别拿它当控制量。
 * ★ 在 diff_turn_get_diff() 返回值之前那一句写（夹幅之后的最终值）；
 *   没调用过它时是 0（上电初值），对调试没影响。 */
int16 pd_turn_output;

/* 只记录控制侧上次使用的状态，供 NORMAL / CROSS 切换当帧清除D项历史。 */
static TrackState_t turn_last_state = TRACK_STATE_NORMAL;
static uint8 turn_state_have = 0;

/* 自适应 kd 的**最大调整量**（加和减共用这一个数）：偏差走到 dev_thr（菜单
 * normal 子页那条 dev_thr，也就是基速由 speed 降到 spd_big 的那个斜坡宽度）时
 * kd 往上/往下动这么多，偏差为 0 时一点都不动，
 * 中间按 |偏差| / dev_thr 线性过渡（这里的"偏差"是**纯相机偏差**，不含环岛
 * bias —— 2026-10-13 起，见 diff_turn_get_diff 里 dev_pure 那段）。往哪边动由"偏差与偏差变化率是否同号"定
 * （同号加、异号减，下限夹到 0），见 diff_turn_get_diff()。
 * ★ 作用和范围（只作用于 **normal 循迹**的 kd、环岛那套 kd_ring 不套）见
 *   diff_turn_get_diff() 里的注释。量纲和 kd 一样（PWM / 偏差变化量），
 *   所以调菜单里的 kd 时不用跟着重标这个数。
 *
 * ★ **这个宏已经作废**：那个数现在来自菜单（normal 子页的 kdadp，运行时表
 *   第 3 项，经 menu_get_drive_param(3) 每帧现取；0 ~ 15 / 步长 0.1 / 默认 0）。
 *   diff_turn_get_diff() 里用的是变量 kd_adapt_gain，不是这个宏 —— 留在这里
 *   只是别再有人按"改这里就能调"去找它。 */
#define KD_ADAPT_GAIN  0.0f

/* 内轮降速的分母（菜单 normal 子页的 idiv，2026-10-11 加）。
 * ★ **定义时不写初值**：默认值归 menu.h 的 MENU_DIFF_DIV_DEFAULT 管，上电由
 *   menu_init() 从菜单表填进来（再被 DFLASH 存过的值覆盖）—— 和 devrow /
 *   devfilt / 环岛偏置那几条同一个套路，别在这里再补一份默认值。
 * ★ 消费方只有一处：本文件的 diff_turn_control()（它每帧现取，所以菜单里改完
 *   退出菜单、下一帧就生效，不用等存盘）。机制、量纲、怎么标定见 control.h 的
 *   「内轮降速」那一节。 */
float diff_inner_divisor;

static float *diff_turn_servo_duty(void)
{
    static float duty = SERVO_CENTER;
    return &duty;
}

void diff_turn_init(float kp, float kd, int16 max_diff, int16 dead_zone)
{
    diff_turn.kp = kp;
    diff_turn.kd = kd;
    diff_turn.kp_ring = kp;
    diff_turn.kd_ring = kd;
    /* 32767 is outside the camera range: first frame only aligns the D baseline. */
    diff_turn.last_deviation = 32767;
    turn_state_have = 0;
    diff_turn.max_diff = max_diff;
    diff_turn.max_diff_ring = max_diff;
    diff_turn.dead_zone = dead_zone;
    *diff_turn_servo_duty() = SERVO_CENTER;
    left = 0;
    right = 0;
}

/* diff_turn_get_diff — PD 求差速
 *
 * 入参只有 deviation 一个 —— 环岛偏置**已经折进它里面**（2026-10-12 改，见
 * track.c 第 6 步）：环岛那几个状态和正常循迹走**同一条路**，偏置不再是"单独
 * 一个参数、只经 kp 出力"的特殊信号，而是和相机偏差一起被 P 项处理 ——
 * 也就是环岛按**正常循迹**转向。
 *   ★ **D 项例外**（2026-10-13 改）：进函数第一件事就是把本帧那段偏置
 *     （track.c 的 deviation_bias）减掉，kd 微分的、以及自适应 kd 算幅度用的
 *     都是**纯相机偏差** —— 偏置进 P、不进 D，和参照工程（smart-car-main 的
 *     diff_turn_get_diff，入参 deviation + bias 分开传）同一个口径。
 *     理由：bias 是阶跃的（NORMAL(0) → L_DET(+28) → L-RING(-9) → …），进 D 项
 *     就会被 kd 在入环/换相/出环那一帧微分出一记假差速（kd=22 时约 22×37 ≈ 800
 *     PWM），正好砸在最要紧的时刻。旧版（~2026-10-11）是把 bias 整个分出去躲它，
 *     2026-10-12 折进来时接受了这一下，2026-10-13 改成"只让 kd 躲开、P 照旧带"。
 *
 * 合成方式（P 读**裸**偏差、D 微**滤过**偏差，这一层和 NORMAL 状态一字不差）：
 *     offset = kp × raw + kd_eff × Δdev_pure
 *   raw       = track_raw_deviation()，本帧**滤波前**的 deviation（含环岛偏置）
 *   deviation = 调用方给的（NORMAL / CROSS 下是滤过的）deviation，也含偏置
 *   dev_pure  = deviation - deviation_bias，**纯相机偏差**，只有它进 D 项
 *
 * ★ 自适应 kd（2026-10-05 加，**只在 normal 循迹起作用**；2026-10-06 改成"只加"；
 *   2026-10-07 改成现在的"同号加、异号减"）：
 *   上面的 kd_eff **不是**结构体里那个 kd，而是
 *       kd_eff = kd ± kd_adapt_gain × |dev_pure| / dev_thr
 *   （比例夹到不超过 1）。kd_adapt_gain 是**菜单里那一项**（normal 子页的 kdadp，
 *   经 menu_get_drive_param(3) 现取；上限 15、步长 0.1、**默认 0 = 这项关掉**，
 *   关掉时 kd_eff 恒等于 kd）。正负号按**偏差与偏差变化率的符号关系**取：
 *       同号（偏差还在往外走，P 项和 D 项出力同向）→ **加**，多给点阻尼把车拉住
 *       异号（偏差正在往回收，D 项正在当阻尼）      → **减**，别把回中线的过程压死
 *       偏差或 Δ偏差为 0                           → 不动，kd_eff = kd
 *   加减**共用同一个幅度比例**，所以偏差越大改得越多、偏差越小改得越少：
 *       |偏差| = 0        → kd_eff = kd                （一点都不动）
 *       |偏差| >= dev_thr → kd_eff = kd ± kd_adapt_gain（改满，幅度 = 菜单 kdadp）
 *   中间线性过渡。dev_thr 就是菜单 normal 子页那条 dev_thr，和基速**共用同一个数、
 *   同一段区间** —— 车走到"该降到 spd_big 了"的那个偏差上，kd 也正好改满，
 *   所以降速和这项调整是一起上来的，不会出现"速度已经压住了、参数还没动"。
 *   ★ 2026-10-11 ~ 10-13 基速那一侧一度取消过线性插值（|偏差| >= dev_thr 直接切
 *     spd_big），但**这一路没动**；2026-10-13 基速的斜坡又加回来了，两边**现在
 *     形状又是一致的**（都是 0 → dev_thr 的线性过渡，见 cpu0_main.c 的基速那一段）。
 *   ★ 减的方向**下限夹到 0**：负 kd 会让 D 项反过来放大偏差，直道上容易自激，
 *     所以最坏也就退化成纯 P 控制。加的方向上限由比例封顶自然给出（+20）。
 *   ★ 原始那一版（2026-10-05）是照参考工程 Kd × Δerr × (25−|err|)/25 做的
 *     **衰减**（偏差越大 kd 越小、到 80 像素归零）；中间那版（2026-10-06）是
 *     **只加不减**。两版都已经不要了，当前行为以上面这段为准。
 *   ★ 环岛那套（kd_ring）**不做自适应**、原样出力，原因见
 *     diff_turn_get_diff() 里的注释。
 *
 * last_deviation 存的是**纯相机偏差** dev_pure（= deviation - deviation_bias），
 * 和 D 项同一个口径 —— 存含偏置的那个值，下一帧的 d_dev 就会凭空多出偏置这一段。
 * ★ 死区与下面的最小差速表**不在这里**，它们是 diff_turn_control 里按进来的
 *   deviation（**含**环岛偏置）判的，和 P 项同口径 —— 别跟 D 项的纯偏差搞混。
 *
 * ★ 两套 PD（2026-09-27 加）：系数按 track_in_ring 现选 —— 环岛那几个状态用
 *   kp_ring / kd_ring，NORMAL / CROSS 用 kp / kd。合成方式一个字没变，只是换对
 *   系数，所以：
 *     · 两套系数共用 last_deviation；NORMAL / CROSS 换搜线算法时单独对齐基准；
 *     · 死区、最小差速表全都在选系数**之外**，口径与拆开前一致。
 *  ★ **限幅也分两套**（2026-09-27 加）：最后那道夹取用 max_diff_ring（环岛）
 *   或 max_diff（正常），和系数用**同一个 track_in_ring** 一起选，所以不会出现
 *   "系数换了、限幅没换"的错配。只有夹取分家，最小差速表（下限）两套共用。 */
int16 diff_turn_get_diff(int16 deviation)
{
    extern int16 *track_raw_deviation(void);
    extern float menu_get_drive_param(uint8 param);
    int16 raw = *track_raw_deviation();
    float kp = track_in_ring ? diff_turn.kp_ring : diff_turn.kp;
    float kd = track_in_ring ? diff_turn.kd_ring : diff_turn.kd;
    float kd_eff = kd;
    float kd_adapt_gain = menu_get_drive_param(3);
    TrackState_t turn_state = track_state;
    int16 dev_pure;
    int d_dev;
    float offset;

    /* ---- 把环岛偏置从 D 项里剔出去（2026-10-13）----
     * deviation 是**含偏置**的（track.c 第 6 步把 bias_to_apply 折了进去），P 项和
     * 基速门限要的就是它；但 D 项要的是**纯相机序列** —— bias 是阶跃的，一进 D 项
     * 就会在入环 / 换相 / 出环那一帧被 kd 微分出一记假差速（kd=22 时入环那帧约
     * 22×37 ≈ 800），正好砸在最要紧的时刻。所以这里减掉本帧那一段，之后的
     * d_dev、last_deviation、自适应 kd 的幅度全都只看纯相机偏差。
     * ★ P 项**不减**：raw 仍是含偏置的（偏置进 P、不进 D，和参照工程同口径）。
     * ★ NORMAL / CROSS 切换帧直接使用当前偏差并对齐D基准；P项仍读裸值。 */
    dev_pure = (int16)((int)deviation - (int)deviation_bias);

    if (turn_state_have &&
        ((turn_last_state == TRACK_STATE_NORMAL && turn_state == TRACK_STATE_CROSS) ||
         (turn_last_state == TRACK_STATE_CROSS && turn_state == TRACK_STATE_NORMAL)))
    {
        /* 仅消除换算法当帧的假差分：D项为0，下一帧恢复正常KD计算。
         * 不将last_deviation置0，否则当前偏差非0时反而会制造一次差分。 */
        diff_turn_resync_d(deviation);
    }
    turn_last_state = turn_state;
    turn_state_have = 1;

    if (diff_turn.last_deviation == 32767)
        diff_turn.last_deviation = dev_pure;
    d_dev = (int)dev_pure - (int)diff_turn.last_deviation;

    if (!track_in_ring)
    {
        int16 dev_thr = menu_get_dev_threshold();
        float ratio = (dev_thr > 0) ? (float)abs(dev_pure) / (float)dev_thr : 1.0f;
        if (ratio > 1.0f) ratio = 1.0f;
        if ((dev_pure > 0 && d_dev > 0) || (dev_pure < 0 && d_dev < 0))
            kd_eff += kd_adapt_gain * ratio;
        else if ((dev_pure > 0 && d_dev < 0) || (dev_pure < 0 && d_dev > 0))
        {
            kd_eff -= kd_adapt_gain * ratio;
            if (kd_eff < 0.0f) kd_eff = 0.0f;
        }
    }

    /* Source control.c: raw P, filtered frame difference D.
     * P 读裸偏差（含环岛偏置），D 微纯相机偏差（偏置已被上面减掉）。 */
    offset = kp * (float)raw + kd_eff * (float)d_dev;

    /* ---- DETECT -> RISE：总偏差同向后才允许入环转向 ----
     * 环岛不做时间滤波，raw 就是本帧 dev_total（含偏置，反向值已由
     * track.c 第 6.2 步置 0）。右 RISE 必须 raw > 0，左 RISE 必须 raw < 0；
     * 未同向时把完整 PD 输出置 0，让舵机保持中位，D 项也不能提前打舵。
     * 同向后仍限制最终输出的方向：换搜线侧 / 补线宽度时 D 项可能压过 P 项，
     * 即使 raw 已同向也不能反向打舵。后面的整形和限幅保持符号。
     * last_deviation 仍逐帧更新，等待期间不积攒差分。 */
    if (track_state == TRACK_STATE_ENTRY_RIGHT_RISE)
    {
        if (raw <= 0 || offset < 0.0f)
            offset = 0.0f;
    }
    else if (track_state == TRACK_STATE_ENTRY_LEFT_RISE)
    {
        if (raw >= 0 || offset > 0.0f)
            offset = 0.0f;
    }
    /* 环内沿用反向总偏差被钳位时的输出保护。 */
    else if (dev_clamp_dir > 0 && offset < 0.0f)
        offset = 0.0f;
    else if (dev_clamp_dir < 0 && offset > 0.0f)
        offset = 0.0f;

    diff_turn.last_deviation = dev_pure;
    if (offset < -1.0f)
        offset *= 1.25f * (1.0f + 0.5f * (-1.0f - offset) / 50.0f);
    else if (offset > 1.0f)
        offset *= 1.25f * (1.0f + 0.5f * (-1.0f + offset) / 50.0f);
    else
        offset *= 1.25f;

    /* 舵机中值 SERVO_CENTER(500)，行程 ±80（420 ~ 580）；这个返回值是**占空比
     * 偏移量**，不是占空比本身。 */
    if (offset > 80.0f) offset = 80.0f;
    if (offset < -80.0f) offset = -80.0f;
    *diff_turn_servo_duty() = SERVO_CENTER - offset;
    /* 串口调试回传读的那一份（见 pd_turn_output 的定义处）：存**夹幅后的最终值**，
     * 和 return 出去的是同一个数。 */
    pd_turn_output = (int16)offset;
    return (int16)offset;
}

/* diff_turn_resync_d — 把 D 项的差分基准对齐到本帧偏差
 *
 * 用在"本帧 deviation 换了产生方式"的那一帧。
 *
 * NORMAL / CROSS 双向切换时，由 diff_turn_get_diff() 在计算差分之前调用。
 * 偏差行窗的菜单修改仍由 menu_apply_to_car() 清除旧基准。 */
void diff_turn_resync_d(int16 deviation)
{
    /* ★ 基准存的必须是**纯相机偏差**（和 diff_turn_get_diff 里那条赋值同一口径，
     *   见那里的注释）：直接把含偏置的 deviation 存进去，下一帧的 d_dev 就会
     *   凭空多出这一段偏置 —— 正好是这条函数要避免的那记假差速。 */
    diff_turn.last_deviation = (int16)((int)deviation - (int)deviation_bias);
}

static void diff_turn_write_motor(int16 left_pwm, int16 right_pwm)
{
    if (left_pwm > PWM_DUTY_MAX) left_pwm = PWM_DUTY_MAX;
    if (left_pwm < -PWM_DUTY_MAX) left_pwm = -PWM_DUTY_MAX;
    if (right_pwm > PWM_DUTY_MAX) right_pwm = PWM_DUTY_MAX;
    if (right_pwm < -PWM_DUTY_MAX) right_pwm = -PWM_DUTY_MAX;

    left = left_pwm;
    right = right_pwm;
    if (left_pwm >= 0)
    {
        pwm_set_duty(ATOM1_CH4_P21_6, (uint32)left_pwm);
        gpio_set_level(P21_5, 0);
    }
    else
    {
        pwm_set_duty(ATOM1_CH4_P21_6, (uint32)(-left_pwm));
        gpio_set_level(P21_5, 1);
    }

    if (right_pwm >= 0)
    {
        pwm_set_duty(ATOM1_CH2_P21_4, (uint32)right_pwm);
        gpio_set_level(P21_3, 0);
    }
    else
    {
        pwm_set_duty(ATOM1_CH2_P21_4, (uint32)(-right_pwm));
        gpio_set_level(P21_3, 1);
    }
}

void diff_turn_set_motor(int16 left_pwm, int16 right_pwm)
{
    if (left_pwm == right_pwm && left_pwm <= 0)
    {
        /* All existing menu/stop/brake callers keep this interface. */
        *diff_turn_servo_duty() = SERVO_CENTER;
        pwm_set_duty(ATOM0_CH1_P33_9, (uint16)SERVO_CENTER);
        diff_turn.last_deviation = 32767;
        turn_state_have = 0;
    }

    diff_turn_write_motor(left_pwm, right_pwm);
}

void diff_turn_control(int16 deviation, int16 L_BASE_SPEED, int16 R_BASE_SPEED)
{
    float servo_duty;
    float left_pwm;
    float right_pwm;

    /* Source uses one base speed for both rear wheels. */
    (void)R_BASE_SPEED;

    /* ---- 舵机：PD 输出 ---- */
    (void)diff_turn_get_diff(deviation);
    servo_duty = *diff_turn_servo_duty();
    pwm_set_duty(ATOM0_CH1_P33_9, (uint16)servo_duty);

    /* ---- 内轮降速（2026-10-11 仿参考工程 Control_Step；分母是菜单项 idiv，
     *      机制见 control.h 的「内轮降速」一节，默认值/范围见 menu.h）----
     * 历史：改之前是"按舵机量降速"（内轮 = 基速 × (1 − |cmd| × mslow)，还要
     * mfloor 兜底、允许压到负）；那一版 2026-10-11 取消过，同一天又按参考工程的
     * 形状加回来 —— 两版的区别：
     *   · **用什么判**：参考工程用**偏差本身**（带 ±1 死区），不看舵机占空比；
     *   · **怎么算**：除以分母（|偏差|−1)/分母，而不是乘一个增益；
     *   · **夹到哪里**：内轮最低 **0**（不反转），不像 mfloor 那样能压到负。
     * 于是现在两个轮子：外侧恒 = 基速，内侧 = 基速 × (1 − (|偏差|−1)/40)。
     * ★ 判据里的"偏差"就是进来那个 deviation —— 它**已经含环岛偏置**（2026-10-12
     *   起偏置折进 deviation，和 P / D 的口径一致），所以环岛里 bias 那 9~28 像素
     *   一样会参与差速：一进环内轮就按 (bias−1)/40 先降掉一截（bias=28 → 内轮
     *   降到 33%）。参考工程那边也是把它的偏置折进 err 的，形状一致。
     *   ★ 参考工程用的是它那个**没有滤波**的 err；本工程这里用调用方给的滤波值
     *     （deviation_filt）。想跟 P 项一样用裸偏差，改成 `track_raw_deviation()`
     *     取即可（声明照 diff_turn_get_diff 里的写法加一行）。
     * ★ 菜单里 mslow / mfast / mfloor 三项**不再参与**（菜单表和 DFLASH 槽位一个
     *   字没动，免得动槽号）。 */
    left_pwm  = (float)L_BASE_SPEED;
    right_pwm = (float)L_BASE_SPEED;

    /* ---- 后轮差速总开关（菜单 normal 子页的 rwdiff，2026-10-12 加）----
     * menu_diff_enable() = 0 → 跳过整块内轮降速，两个后轮都拿基速（不算差速）；
     * = 1（默认）→ 照下面那块按偏差降内轮速，和加这一条之前一字不差。
     * ★ **只关后轮差速**：舵机输出在上面那两句已经打出去了，这个开关碰不到它。
     * ★ 每帧现取（和 img/dbg/gray 那几个开关一个模式），菜单里 F2/F4 一按就翻。 */
    if (menu_diff_enable())
    {
        float total_dev = (float)deviation;
        float abs_dev   = (total_dev < 0.0f) ? -total_dev : total_dev;
        float divisor   = diff_inner_divisor;   /* 菜单 idiv 现取 */

        /* 防呆：默认值还没被 menu_init() 填进来（0）、或者读到 NaN / 负数时，
         * 退回菜单默认值 —— 分母为 0 会算出 ±inf，内轮被夹成 0 就等于"差速拉满"，
         * 那不是"参数没设好"，别让它悄悄发生。用 `!(x >= lo)` 的写法一并挡掉 NaN
         * （同 menu_pick() 的口径）。 */
        if (!(divisor >= MENU_DIFF_DIV_MIN))
            divisor = MENU_DIFF_DIV_DEFAULT;

        if (total_dev >= 1.0f)          /* 偏差为正 → 右轮是内轮 */
        {
            right_pwm = (float)L_BASE_SPEED
                      * (1.0f - (abs_dev - 1.0f) / divisor);
        }
        else if (total_dev <= -1.0f)    /* 偏差为负 → 左轮是内轮 */
        {
            left_pwm  = (float)L_BASE_SPEED
                      * (1.0f - (abs_dev - 1.0f) / divisor);
        }
        /* |偏差| < 1 = 死区：两轮同速（和参考工程一样只留 ±1 的死区，
         * 不看 diff_turn.dead_zone 那个死区 —— 那个是舵机 PD 的） */

        if (left_pwm  < 0.0f) left_pwm  = 0.0f;   /* 内轮最低 0，不允许反转 */
        if (right_pwm < 0.0f) right_pwm = 0.0f;
    }

    /* Clamp floats before int16 conversion: high gains can exceed int16 range. */
    if (left_pwm > (float)PWM_DUTY_MAX) left_pwm = (float)PWM_DUTY_MAX;
    if (left_pwm < -(float)PWM_DUTY_MAX) left_pwm = -(float)PWM_DUTY_MAX;
    if (right_pwm > (float)PWM_DUTY_MAX) right_pwm = (float)PWM_DUTY_MAX;
    if (right_pwm < -(float)PWM_DUTY_MAX) right_pwm = -(float)PWM_DUTY_MAX;
    diff_turn_write_motor((int16)left_pwm, (int16)right_pwm);
}
