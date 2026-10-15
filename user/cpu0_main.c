#include "zf_common_headfile.h"
#include "stop.h"
#pragma section all "cpu0_dsram"

/* ================================================================
 *  偏差稳定判据：最近 DEV_STABLE_FRAMES 帧的偏差窗口（2026-10-01 加）
 * ================================================================
 *  逐帧记一帧"本帧偏差有多大"（|deviation|，和基速那个切换门限同一个
 *  口径），最近这 10 帧**全部满足**下面三条时，就**直接给基速加一段速度**：
 *      每一帧 ≥ 5   —— 最小值 ≥ DEV_STABLE_MIN；
 *      每一帧 ≤ 15  —— 最大值 ≤ DEV_STABLE_MAX；
 *      极差 ≤ 5     —— 最大值 - 最小值 ≤ DEV_STABLE_RANGE，即这 10 帧不抖
 *                      （不是正在变道 / 压线 / 过弯）。
 *  也就是"偏差一直稳定地落在 5~15 这一小段里"（188 口径半宽 ≈ 94，5~15 是
 *  贴着中线附近的那一圈）。满足时 base_speed 上直接加菜单里的 spd_add
 *  （见 menu.h 的 MENU_SPEED_BOOST_*）：这种稳当的路况下不必再被那十几像素的
 *  偏差压着速度 —— 加的是**实打实的一段 PWM 基速**，不动 dev_thr、也不动曲线
 *  形状（见下面基速那一段）。
 *
 *  ★ 它四个数（看几帧 / 下限 / 上限 / 极差）是**写死的算法常数**：现场只需
 *    标定"满足条件时加多少速度"（菜单 spd_add），不用去调"多稳才算稳"。
 *  ★ 判据里用的是**绝对值**，不是带符号的偏差：往左偏 12 和往右偏 12 都算
 *    "偏了 12"，都该进这个窗口。直接拿带符号的值去判的话，一串 -30（车一直
 *    往左偏着跑）会得到"极差 0"，还落在别的区间里，判据就不是"偏得稳"了。
 *  ★ 下限 5 是**必要条件**：偏差一直小于 5（几乎压在中线上）时**不补偿** ——
 *    这一条要的是"稳定地偏着一点点"，不是"正得不能再正"。
 *  ★ 环岛**不用特殊处理**：环岛里偏差带着环岛偏置、通常早就出 15 了；而且
 *    加的速度只加在**环岛外**那一支上（见下面基速那一段），环岛里基速走
 *    rspd，就算落进窗口也不起作用。
 *  ★ 记的是**每一帧**（含环岛里的帧）：窗口要一直是"最近 10 帧"，中间跳过几帧
 *    就不叫最近 10 帧了 —— 环岛里那几帧要是漏记，出环头几帧就会拿进环之前的
 *    老偏差去判。
 *  ★ 停车放行（F5）时清零（见下面 stop_release() 那一支）：停之前那 10 帧的
 *    偏差和放行后的路况无关，留着会拿旧路况判新车，而车上很可能已经被挪过位置。
 * ================================================================ */
#define DEV_STABLE_FRAMES      16   /* 看最近几帧 */
#define DEV_STABLE_MIN          5   /* 这 10 帧里最小那一帧的下限（含等于） */
#define DEV_STABLE_MAX         20    /* 这 10 帧里最大那一帧的上限（含等于） */
#define DEV_STABLE_RANGE        10   /* 这 10 帧的极差上限（最大值 - 最小值，含等于） */

static int16 dev_hist[DEV_STABLE_FRAMES];   /* 环形缓冲：最近几帧的 |偏差| */
static uint8 dev_hist_cnt = 0;              /* 里面有几帧已经有效（不足 10 帧时判不了） */
static uint8 dev_hist_pos = 0;              /* 下一帧写哪一格 */

int core0_main(void)
{
clock_init();
    debug_init();
    all_init();
    tft180_set_dir(TFT180_CROSSWISE);
    tft180_show_string(0, 0, "mt9v03x init.");

    while(1)
    {
        if(mt9v03x_init())
            tft180_show_string(0, 16, "mt9v03x reinit.");
        else
            break;

        system_delay_ms(1000);
    }

    tft180_show_string(0, 16, "init success.");
    /* 舵机 PD 起点；菜单随后加载同量纲的新参数和原有行车参数。 */
    diff_turn_init(0.9f, 0.6f, 80, 0);
    menu_init();
    cpu_wait_event_ready();

    /* ★ 双核：进主循环之前，把 image_use 先指到 binary_img。
     *   image_use（定义在 code/search.c）的静态初值是 NULL，而它现在由 CPU1 在
     *   track_frame_phase1() 的 binarize_image() 里每帧写成 binary_img。正常路径下
     *   CPU0 第一次解引用它（stop_scan() / stop_scan_oob()，都排在那条命令之后）
     *   时它已经是对的，所以这一行**是防御性的、不是在补一个已知的 bug**：
     *   它让"这个指针在上电后第一帧就有效"变成不依赖执行顺序的事实，
     *   代价只有一条赋值。值永远是同一个（binary_img），不留一致性问题。 */
    image_use = binary_img;

    /* ★ 2026-10-12 起上电直接进菜单停在主页：调完参数选 launch（倒数 3 秒后
     *   放行）或 dryrun（只跑图像/元素、电机不转）才开跑。见 menu.h。 */
    menu_enter();

    /* 注意这**不是**滤波：真正的偏差时间滤波在 trackline() 第 6.5 步里做完了
     * （系数是菜单 normal 子页的 devfilt，见 track.h 的"偏差时间滤波"），这里读到的
     * deviation 已经是滤过的值。这个名字是历史遗留的一份拷贝，下面基速那段
     * 用它只是为了让"减速用的是同一个值"这件事在代码里看得见。 */
    static int16 deviation_filt = 0;
    static int start_cnt = 0;
    /* 「PARK 页只画一次」的锁存 —— 原来在 stop.c 的 stop_draw_debug() 里，
     * 屏幕代码搬到本文件时一起搬过来了（画的人是谁，锁存就该归谁）。
     * 1 = 这一轮停车已经画过 PARK 页；放行（按 F5）时清 0，下次停车才会重新画。 */
    static uint8 parked_drawn = 0;


    while (1)
    {
        /* ---- 已停车（斑马线 / 出界，见 code/stop.c）：F5 放行回 NORMAL ----
         * ★ 必须排在 menu_update() **之前**：车停着的时候 F5 的含义是"放行"，
         *   不是"开调参页"。menu_take_enter_press() 把这次 F5 事件取走之后，
         *   menu_update() 那一帧就看不到它，不会顺手把菜单打开。
         * ★ 判据用 stop_is_parked()（已经真正停稳）而不是 stop_update() 的返回值
         *   —— 后者在反拖制动的那几帧也是 1，而那几帧还该归下面的正常流程管。 */
        if (stop_is_parked())
        {
            if (menu_take_enter_press())
            {
                stop_release();     /* 状态回 RUN，下一帧起照旧循迹 */

                /* ★ 循线状态机也要拉回 NORMAL，否则"放行"只是放开了电机：
                 *   停车期间 trackline() 整段不跑，track_state 冻在停车那一刻的
                 *   值上，而 CROSS 没有退出机制、环岛那几个状态单向下行 ——
                 *   不清的话放行后车会从半路接着走老路（CROSS 里一路直冲）。
                 *   见 track.h 的 track_reset()。 */
                track_reset();

                /* 放行 = 允许下次停车重新画 PARK 页（原来这句在 stop_release() 里，
                 * 锁存跟着屏幕代码一起搬过来了）。 */
                parked_drawn = 0;

                /* ★ 按下 F5 之后刷新一次屏幕。
                 * PARK 页是"清屏 + 只画一次"（stop.c 的 parked_drawn 锁存），
                 * 而下一帧的 trackline() 只重画图像区（0~93 × 0~59）和
                 * y=64/80/96/112 那几行调试读数 —— 盖不到 PARK 页在 y=72 写的
                 * "why: ZEBRA/OOB"，不刷的话那行字会一直留在屏幕上。
                 * 清完这一帧继续往下走，下一帧 trackline() 会把循迹页整个画回来
                 * （帧标志没清，通常下一轮循环就画上了，不会真的留白）。 */
                tft180_clear();

                continue;           /* 这一帧先不发 PWM，让电机松开 */
            }

            if (mt9v03x_finish_flag)
            {
                stop_update();      /* PARKED 分支：电机保持 0 */

                /* ---- PARK 页（原来在 stop.c 的 stop_draw_debug() 里）----
                 * 只在刚停稳那一刻画一次：停住之后整段跳过 trackline()，屏幕上
                 * 没有别的东西会覆盖它，每帧重画是白费。
                 * 放行那一支里把 parked_drawn 清 0，下次停车才会重新画。 */
                if (!parked_drawn)
                {
                    parked_drawn = 1;
                    tft180_clear();
                    tft180_show_string(0, 0,   "PARK");
                    tft180_show_string(0, 24,  "zebra cnt:");
                    tft180_show_int   (96, 24, stop_zebra_count, 2);
                    tft180_show_string(0, 48,  "state:");
                    tft180_show_string(80, 48, "BRAKE->0");
                    tft180_show_string(0, 72,  "why:");
                    tft180_show_string(80, 72, stop_reason_oob ? "OOB" : "ZEBRA");
                    tft180_show_string(0, 96,  "F5 = run again");
                }

                mt9v03x_finish_flag = 0;
            }
            continue;
        }

        /* ---- 五项按键菜单（见 code/menu.h）----
         * F5 按一下进菜单（车停住、这一轮起不循迹）。菜单是**两级**的：
         *   顶层 MENU：normal / ring / disp 三个入口 + preset + exit
         *   子页     ：normal = kp / kd / speed / spd_big / dev_thr /
         *              devfilt / devrow / idiv / rwdiff / mdiff；ring = 6 条环岛偏置 + gap +
         *              rkp / rkd / rmdiff + rspd；disp = img / dbg（图像 / 读数显不显示）
         *   每个子页最后一行是 back（回顶层），顶层最后一行是 exit（回跑车）。
         * ★ 选择：F1/F3 上下选，**只在本层里绕**（不再跨页）；F2 减 / F4 加
         *   （kp / kd / 环岛偏置 / dev_thr / gap 每次 1，devfilt 每次 5，img/dbg
         *   一提一按翻面，speed / spd_big / mdiff / rmdiff 每次 100）。
         * ★ F5 = **层级动作**，看光标停在哪一行：入口行 → 进子页；back 行 →
         *   回顶层；exit 行 → 存盘退出回跑车；preset 行 → 第一下恢复全部预设值、
         *   第二下存盘；**参数行上不动作**（值只由 F2/F4 改）。
         * ★ 保存：改过值（屏幕标 UNSAVED）之后，**离开这一页（back）或退出菜单
         *   （exit）时会写一次 DFLASH**，不用再单独按存盘键。
         * menu_update() 返回 1 = 菜单正接管，这一轮**不能**跑 trackline()：
         * 它会把整个屏幕刷成摄像头图像、还会给电机发循迹 PWM。
         * ★ 放在 mt9v03x_finish_flag 判断**之外**：进/出菜单要在帧与帧之间立刻响应，
         *   不能等下一帧图像（等的话按一下要等到 20ms 后才有反应）。 */
        if (menu_update())
        {
            mt9v03x_finish_flag = 0;    /* 菜单期间不处理图像：帧到了也丢掉 */
            continue;
        }

        if (mt9v03x_finish_flag)
        {
            /* 已停车那一支已经提到上面了（要在 menu_update() 之前，否则 F5
             * 会被菜单先吃掉）。走到这里说明车没停：正常跑。 */
            trackline();
            deviation_filt = deviation;
            int dev_total = deviation_filt;
            int abs_dev = (dev_total > 0) ? dev_total : -dev_total;

            /* 原有起跑抢速、环岛固定基速和普通路段偏差降速顺序保留。 */
            int base_speed = menu_get_base_speed();
            if (start_cnt < BASE_SPEED_START_FRAMES)
            {
                //base_speed += BASE_SPEED_START_RAISE;
                start_cnt++;
            }
            else if (track_in_ring)
            {
                base_speed = menu_get_ring_speed();
            }
            else
            {
                /* ---- 环岛外：speed → spd_big **线性降速**（2026-10-13 恢复斜坡）----
                 * 偏差一涨就一点一点往下掉，走到 dev_thr 正好落到 spd_big：
                 *     |偏差| = 0        →  speed（小偏差基速）
                 *     0 < |偏差| < dev_thr →  按 |偏差| / dev_thr 在两者之间线性插值
                 *     |偏差| >= dev_thr →  封顶在 spd_big，再偏也不往下
                 * 也就是 dev_thr 是**斜坡宽度**（09-28 ~ 10-11 那版的口径）：
                 * 09-27 ~ 09-28 是跳变点，10-11 ~ 10-13 掐成了两档（|偏差| >= dev_thr
                 * 直接切 spd_big），现在按同样的端点把中间那段斜坡加回来。
                 * ★ 参照工程一直就是这条斜坡（smart-car-main 的基速那一段），这次是
                 *   把 2.0 这一侧对回去，不是自己另起一版。
                 * ★ dev_thr <= 0 仍按"每帧都算大偏差"处理（直接给 spd_big）：
                 *   斜坡会除零，语义和菜单里 dev_thr 那一段的说明一致。
                 * ★ 判据用 |deviation| —— 环岛偏置已折在里面，量纲是偏差口径像素。 */
                int16 dev_thr = menu_get_dev_threshold();
                if (dev_thr > 0 && abs_dev < dev_thr)
                {
                    /* dev_thr > 0 上面已经判过，不会除零。用 int32 乘、先乘后除，
                     * 免得 (speed - spd_big) × 偏差在 int 上先截掉一半。 */
                    base_speed -= (int)(((int32)(base_speed - menu_get_big_dev_speed()) * abs_dev)
                                        / dev_thr);
                }
                else
                {
                    /* dev_thr = 0（会除零，语义仍是"每一帧都算大偏差"）或
                     * |偏差| >= dev_thr：封顶在 spd_big。 */
                    base_speed = menu_get_big_dev_speed();
                }
            }

            /* ---- 停车检测（斑马线，见 code/stop.c）----
             * 扫线在 trackline() 第 1.5 步已经做过了，这里只做判断和动作：
             * 返回 1 = 正在反拖制动 / 已经停稳 —— 这一帧起就不要再给循迹 PWM 了，
             * 否则会把 stop 模块的制动量盖掉（它直接调 diff_turn_set_motor）。
             * ★ 必须排在 diff_turn_control() 之前。 */
            if (stop_update())
            {
                /* 制动中：电机由 stop 模块接管，本轮不给循迹 PWM */
            }
            else if (menu_motor_on())
            {
                /* ★ menu_motor_on() 为 0 = 菜单里选的 dryrun（仅图像）：整帧不发，
                 *   电机 / 舵机就停在 diff_turn_set_motor(0,0) 写下的 0 / 中位上。 */
                diff_turn_control(deviation_filt, base_speed, base_speed);
            }

            /* ---- 蓝牙调试回传（disp 子页的 btdbg，2026-10-14 加）----
             * 打开时每帧把「本帧偏差 / 状态机状态 / PD 输出」用 UART2（P10_5 /
             * P10_6）以 ASCII 发一行（search.c 的 bt_send_debug()）。开关默认关，
             * 关着一个字节都不发。
             * ★ 必须排在 diff_turn_control() **之后**：pd_turn_output 是那一刻
             *   才算出来的（stop 制动那一支没跑 PD，此时发的是上一帧留下的值 ——
             *   车都在刹车了，这个偏差可以接受）。
             * ★ 阻塞发送（115200 下一行约 1.7ms），别开着它跑车 —— 见 menu.h 的
             *   "蓝牙调试回传"那一节。 */
            if (menu_bt_debug())
                bt_send_debug(deviation_filt, get_track_state_name(), pd_turn_output);
            /*tft180_show_string(0, 64, "center:");
            tft180_show_int(80, 64, center_col, 4);*/
            /*tft180_show_string(0, 64, "wd");
            tft180_show_int(80, 64, start_row_width, 3);*/
            tft180_show_int(0, 64, left_ok, 3);
            tft180_show_int(80, 64, left_lost_flag, 3);
            /* ---- 调试读数（y=64/80/96/112 那四行）----
             * ★ 整块归"屏幕显示"子页的 **dbg** 开关管（见 code/menu.h 的
             *   "屏幕显示"一节）：dbg = 0 时这几行都不画，屏幕下半部分留白，
             *   图像区（由菜单里的 img 管）照旧。
             * ★ 关掉不会留残字：dbg 只能在菜单里改，而退出菜单那一支会整屏
             *   tft180_clear()。
             * ★ 这些读数行都在 y>=64，和图像区（y 0..59）不重叠，所以两个开关
             *   互不影响。 */
            if (menu_show_debug())
            {
                /* y=80 这一行（重排后每格 num+1 = 4 字符、8px 一格）：
                 *   0..31 abs_dev ｜ 32..63 Lc ｜ 64..95 Rc ｜
                 *   96..127 左编码器脉冲 ｜ 128..159 右编码器脉冲
                 * （原来的 10 / 50 / 80 三个坐标和右边的 d 都动了，见本块下面
                 *   "★ 各行右边都要 ≤ 159" 那一段。） */
                tft180_show_int(0,  80, dev_total,3);
                tft180_show_int(32, 80, L_edge_count,3);
                tft180_show_int(64, 80, R_edge_count,3);

                /* ---- 编码器脉冲数（2026-10-02 加）----
                 * 96 / 128 两格显示左右轮编码器**从上电到现在一共输出了多少个
                 * 脉冲**：
                 *     96  = 左轮 TIM2_ENCODER（脉冲 P33_7 / 方向 P33_6，见 system.c）
                 *     128 = 右轮 TIM5_ENCODER（脉冲 P10_3 / 方向 P10_1）
                 * 直接读 encoder_get_count()：dir 模式下 encoder_mode = 1，函数里
                 * 那个 /4（四倍频那套，只有 quad 模式才做）**不会**执行，所以拿到的
                 * 就是 GPT12 T2/T5 计数器里的**原始脉冲数**。
                 * ★ 计数器在 encoder_init() 里清过零，之后由硬件自己数：正转加、
                 *   反转减，**不会自己清零** —— 所以这两个数就是"到目前为止一共走了
                 *   多少脉冲"。想看编码器通不通、方向对不对，加减速看它变不变就够了。
                 * ★ 只读不写：encoder_get_count() 只是把寄存器读出来，不清零、不动
                 *   方向，读多少次都不影响硬件计数，也不和别处抢。本工程现在跑的是
                 *   trackline() 的循迹 PWM（diff_turn_control），imu.c 里那套
                 *   encoder → PID 速度环（car_control()）**没有被调用**，所以这里
                 *   读计数没有任何冲突。
                 * ★ 显示的是 **num=3 的末 3 位** —— tft180_show_int() 里有
                 *   `dat %= 10^num`（见它的实现），大于 999 的会截掉高位，负数会带上
                 *   负号（-234 也是正好 4 格）。第80行一个字段就 4 格宽，放不下
                 *   ±32767 的全量程；要看准确值就把车停下单独看，或临时把别的读数
                 *   换成 num=5。
                 * ★ 计数器是 16 位的、encoder_get_count() 按 int16 返回：正转到
                 *   32767 会翻成负数继续往上走（反转同理）。那是硬件回绕，不是编码器
                 *   坏了；末 3 位显示下看不出回绕，属正常。
                 * ★ 归 menu_show_debug() 这块管，和其它读数一样受 dbg 开关控制。 */
               /* tft180_show_float(0,  80, L_encoder_speed, 2,3);
                tft180_show_float(80, 80, R_encoder_speed, 2,3);*/

                tft180_show_string(0, 96, "l/r");
                tft180_show_int(24, 96, left, 4);
                tft180_show_int(55, 96, right, 4);
                tft180_show_string(0, 112, "state:");
                tft180_show_string(80, 112, get_track_state_name());
                //tft180_show_string(104, 80,  "j   ");
                //tft180_show_int   (112, 80,  stop_jump_max,       3);
                //tft180_show_string(80, 96,  "r   ");
                //tft180_show_int   (90, 96,  stop_zebra_rows,     3);
                //tft180_show_string(104, 112, "n  ");
                tft180_show_int   (0, 64, stop_zebra_count,    2);

                /* ---- 双核握手读数（2026-09-29 加）----
                 *   p1（24,64） = CPU1 做完的 phase1 次数 —— **它就是帧计数**
                 *                  （每帧恰好一条 PHASE1），配合固定时间窗可算帧率。
                 *   p2（64,64） = CPU1 做完的 phase2 次数。CROSS 帧也照发一条
                 *                  空操作 PHASE2，所以它**也应当每帧 +1**；
                 *                  和 p1 对不上就说明有帧被静默漏掉了。
                 *   t （104,64）= CPU1 自旋心跳的低 12 位。★ **它必须一直在变**：
                 *                  若它冻住、同时 d 不为 0，说明 CPU1 是**死了**（trap），
                 *                  不是慢 —— "CPU0 无条件死等 CPU1"这个设计下，
                 *                  这是唯一能现场分辨"死在谁身上"的线索。
                 *   d （48, 112）= req_seq - ack_seq，即"发出去的命令还有几条
                 *                  没被 CPU1 应答"。**这一帧跑完时它必须是 0**
                 *                  （两条命令都等到 ack 才会走到这儿）。
                 *                  ★ 2026-10-02 从 (112, 80) 挪过来：y=80 那一行
                 *                    让给了两个编码器脉冲读数（见上面"编码器脉冲数"
                 *                    那一块），而 y=112 的 48..79 本来就是空的
                 *                    （"state:" 只占到 47、状态名从 80 起）。d 和 e
                 *                    都是核间握手读数，现在挤在同一行反而更成组。
                 *   e （128,112）= CPU1 收到的命令序号不连续次数（正常 0）。
                 *
                 * ★ 判据：p1 每帧 +1；p2 每帧 +1；e 与 d 恒为 0。
                 *   任意一条不成立 = 核间协议被破坏，别去调参数。
                 *
                 * ★★ 坐标必须按 **num + 1 个字符** 算，不是 num 个 ——
                 *    tft180_show_int() 里是先 `memset(data_buffer, ' ', num + 1)`
                 *    再把数字写在开头，而 func_int_to_str() **不写 '\0'** 收尾，
                 *    所以数字后面 memset 进去的那些空格全留在字符串里：
                 *    实际打印的是 **num + 1 个字符**（8x16 字体下一个字符 8px 宽）。
                 *    按 num 算会以为还剩一格、实际把最后一个字符顶出屏外，而
                 *    tft180_show_char() 里有 `zf_assert(x < tft180_width_max)`
                 *    —— 超了不是画不出来，是**直接断言死机**。
                 *    （2026-09-29 就在这儿踩过一次：x=136、num=3，第 4 个字符落在
                 *      x=160，正好等于 width_max(160)，assert 触发、刷机后起不来。
                 *      紧随其后那句被注释掉的 stop_oob 读数用的也是同一个 x=136，
                 *      大概就是这么被发现的。往后再加读数，先按 num+1 算宽度。）
                 *
                 * ★ 各行右边都要 ≤ 159。眼下这么排（每个数占 num+1 格）：
                 *     y=64 ：斑马线计数 0..23 ｜ p1 24..63 ｜ p2 64..103 ｜ t 104..143
                 *     y=80 ：abs_dev 0..31 ｜ Lc 32..63 ｜ Rc 64..95 ｜
                 *            左脉冲 96..127 ｜ 右脉冲 128..159
                 *     y=112：state: 0..47 ｜ d 48..79 ｜ 状态名 80..127 ｜ e 128..159
                 *   （相邻字段末尾那一个空格格会被后一个字段的开头覆盖掉 ——
                 *     那是清位用的空格，被覆盖掉没有影响，只是两段之间不留缝。）
                 *
                 * ★ y=80 这一行 2026-10-02 重排过一次，就是为了塞下两个编码器脉冲
                 *   读数：原来四个字段带着 10 / 8 / 16px 的缝（10..41、50..81、
                 *   80..111、112..143），缝收紧成"每个字段正好 num+1 格"之后空出
                 *   96..159 这两格，正好再放两个 num=3。d 搬到 y=112（见上面 d 那条）。
                 *   改坐标时**照上一条 num+1 的算法重算一遍**：五个 num=3 的字段
                 *   一个 4 格，5 × 4 × 8 = 160px，正好铺满，一个像素的富余都没有。
                 *
                 * ★ 取低 12 位是为了把字段卡在 num=4（0xFFF = 4095）以内，好让
                 *   三个数都挤进 y=64 那一行。这三个量都是"看变化/看比例"用的，
                 *   回绕无所谓。 */
                /*tft180_show_int(24,  64, (int32)(ipc.phase1_cnt & 0xFFF), 4);
                tft180_show_int(64,  64, (int32)(ipc.phase2_cnt & 0xFFF), 4);
                tft180_show_int(104, 64, (int32)(ipc.cpu1_ticks & 0xFFF), 4);*/
                /* d 和 e 是同一类核间握手读数，2026-10-02 起挤在同一行：
                 * y=112 的 48..79（d）本来是空的（"state:" 只占到 47）。 */
                tft180_show_int(48,  112, (int32)(ipc.req_seq - ipc.ack_seq), 3);
                tft180_show_int(128, 112, (int32)ipc.err_seq, 3);
                //tft180_show_string(128, 112, "o   ");
                //tft180_show_int   (136, 112, stop_oob_rows_black, 3);
            }

            /* ---- 画斑马线带（回收到 code/stop.c 的 stop_draw_zebra() 里了）----
             * 它画的是本帧斑马线带的最上/最下一行（两条青色横线，只画在图像显示区
             * 0~93 内）。必须排在前面 trackline() 的画图之后，否则会被图像盖掉。
             * ★ 归"屏幕显示"子页的 **img** 开关管：它画在图像区里，属于"图像
             *   那一块"的一部分（和 trackline() 第 7 步那几个 draw_* 同一类），
             *   所以 img = 0 时也不画。
             * ★ gate 放在**调用点**而不是 stop.c 内部：stop.c 只 include 了
             *   stop.h / track.h，拿不到菜单的接口；"画不画"的决定权本来就在
             *   调用方（见 stop.c 末尾那段"屏幕代码的归属"）。 */
            if (menu_show_image())
                stop_draw_zebra();

            /* ========= 停车模块的标定读数（原来在 stop.c 的 stop_draw_debug() 里）=========
             * 右下角四个读数：
             *   j = 本帧扫过的行里最大的跳变点数（没斑马线时通常 0~2）
             *   r = 本帧判成斑马线的行数（没斑马线时 0）
             *   n = 已经跑过去的斑马线条数
             *   o = 本帧从起始行往上连续全黑的行数（出界标定用，见 stop.h 那一节）
             * 数据源都是 code/stop.c 里的 stop_* 全局量，本文件只负责显示。
             *
             * ★ 每个读数的标签字符串后面都拖着几个空格（"j   " 这样）—— 那是**清位**用的，
             *   不是排版：tft180_show_int() 不补前导空格，数字从 3 位变 2 位时上一帧
             *   多写出来的那一位会赖在屏幕上（比如 12 → 3 会显示成 32）。先写"标签+空格"
             *   把整个数字字段抹一遍、再写数字，就没有残字了。别把那串空格删掉。 */


            mt9v03x_finish_flag = 0;
        }
    }
}
#pragma section all restore
