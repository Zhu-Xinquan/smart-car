#include "zf_common_headfile.h"
#include "stop.h"
#pragma section all "cpu0_dsram"

/* 偏差稳定判据：最近 DEV_STABLE_FRAMES 帧的偏差窗口（2026-10-01 加）
 * 这一条要的是"稳定地偏着一点点"，不是"正得不能再正"。 */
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
 * 代价只有一条赋值。值永远是同一个（binary_img），不留一致性问题。 */
    image_use = binary_img;

/* ★ 2026-10-12 起上电直接进菜单停在主页：调完参数选 launch
     *   放行）或 dryrun（只跑图像/元素、电机不转）才开跑。见 menu.h。 */
    menu_enter();

    /* 注意这**不是**滤波：真正的偏差时间滤波在 trackline() 第 6.5 步里做完了 */
    static int16 deviation_filt = 0;
    static int start_cnt = 0;
/* 「PARK 页只画一次」的锁存 —— 原来在 stop.c 的 stop_draw_debug() 里 */
    static uint8 parked_drawn = 0;


    while (1)
    {
        /* ---- 已停车（斑马线 / 出界，见 code/stop.c）：F5 放行回 NORMAL ---- */
        if (stop_is_parked())
        {
            if (menu_take_enter_press())
            {
                stop_release();     /* 状态回 RUN，下一帧起照旧循迹 */

/* ★ 循线状态机也要拉回 NORMAL，否则"放行"只是放开了电机 */
                track_reset();

/* 放行 = 允许下次停车重新画 PARK 页
                 * 锁存跟着屏幕代码一起搬过来了）。 */
                parked_drawn = 0;

                /* ★ 按下 F5 之后刷新一次屏幕。 */
                tft180_clear();

                continue;           /* 这一帧先不发 PWM，让电机松开 */
            }

            if (mt9v03x_finish_flag)
            {
                stop_update();      /* PARKED 分支：电机保持 0 */

                /* ---- PARK 页（原来在 stop.c 的 stop_draw_debug() 里）---- */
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
* menu_update() 返回 1 = 菜单正接管，这一轮**不能**跑 trackline()
 * 不能等下一帧图像（等的话按一下要等到 20ms 后才有反应）。 */
        if (menu_update())
        {
            mt9v03x_finish_flag = 0;    /* 菜单期间不处理图像：帧到了也丢掉 */
            continue;
        }

        if (mt9v03x_finish_flag)
        {
/* 已停车那一支已经提到上面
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
                /* ---- 环岛外：speed → spd_big **线性降速**（2026-10-13 恢复斜坡）---- */
                int16 dev_thr = menu_get_dev_threshold();
                if (dev_thr > 0 && abs_dev < dev_thr)
                {
/* dev_thr > 0 上面已经判过，不会除零。
                     * 免得 (speed - spd_big) × 偏差在 int 上先截掉一半。 */
                    base_speed -= (int)(((int32)(base_speed - menu_get_big_dev_speed()) * abs_dev)
                                        / dev_thr);
                }
                else
                {
/* dev_thr = 0（会除零，语义仍是"每一帧都算大偏差"）
                     * |偏差| >= dev_thr：封顶在 spd_big。 */
                    base_speed = menu_get_big_dev_speed();
                }
            }

            /* ---- 停车检测（斑马线，见 code/stop.c）---- */
            if (stop_update())
            {
                /* 制动中：电机由 stop 模块接管，本轮不给循迹 PWM */
            }
            else if (menu_motor_on())
            {
/* ★ menu_motor_on() 为 0 = 菜单里选的 dryrun（仅图像）：整帧不发
                 *   电机 / 舵机就停在 diff_turn_set_motor(0,0) 写下的 0 / 中位上。 */
                diff_turn_control(deviation_filt, base_speed, base_speed);
            }

            /* ---- 蓝牙调试回传（disp 子页的 btdbg，2026-10-14 加）----
* ★ 阻塞发送（115200 下一行约 1.7ms），别开着它跑车 —— 见 menu.h */
            if (menu_bt_debug())
                bt_send_debug(deviation_filt, get_track_state_name(), pd_turn_output);
            /*tft180_show_string(0, 64, "center:");
            tft180_show_int(80, 64, center_col, 4);*/
            /*tft180_show_string(0, 64, "wd");
            tft180_show_int(80, 64, start_row_width, 3);*/
            tft180_show_int(0, 64, left_ok, 3);
            tft180_show_int(80, 64, left_lost_flag, 3);
            /* ---- 调试读数（y=64/80/96/112 那四行）---- */
            if (menu_show_debug())
            {
/* y=80 这一行（每格 num+1 个字符、8px 一格） */
               // tft180_show_int(0,  80, dev_total,3);
                tft180_show_int(32, 80, L_edge_count,3);
                tft180_show_int(64, 80, R_edge_count,3);

                /* ---- 陀螺仪辅助出环的累计转角（2026-10-15 加）----
 * 按 num 算会顶出去，而 tft180_show_char() 里有 zf_assert(x < 160)
 * —— 超了不是画不出来，是**直接断言死机**。 */
                tft180_show_string(96, 80, ring_gyro_fallback() ? "VIS" : "ang");
                tft180_show_int(0, 80, (int32)ring_gyro_angle(), 3);

                /* ---- 编码器脉冲数（2026-10-02 加）----
 * 读计数没有任何冲突。
 * 32767 会翻成负数继续往上走（反转同理）。那是硬件回绕，不是编码器 */
               /* tft180_show_float(0,  80, L_encoder_speed, 2,3);
                tft180_show_float(80, 80, R_encoder_speed, 2,3);*/

                tft180_show_string(0, 96, "l/r");
                tft180_show_int(24, 96, left, 4);
                tft180_show_int(55, 96, right, 4);

                /* ---- 陀螺仪 Z 轴角速度（2026-10-15 加）---- */
                tft180_show_string(96, 96, "r");
                tft180_show_int(104, 96, (int32)ring_gyro_rate_dps, 4);
                tft180_show_string(0, 112, "state:");
                tft180_show_string(80, 112, get_track_state_name());
                //tft180_show_string(104, 80,  "j   ");
                //tft180_show_int   (112, 80,  stop_jump_max,       3);
                //tft180_show_string(80, 96,  "r   ");
                //tft180_show_int   (90, 96,  stop_zebra_rows,     3);
                //tft180_show_string(104, 112, "n  ");
                tft180_show_int   (0, 64, stop_zebra_count,    2);

                /* ---- 双核握手读数（2026-09-29 加）----
* 若它冻住、同时 d 不为 0，说明 CPU1 是**死了**（trap）
 * tft180_show_char() 里有 `zf_assert(x < tft180_width_max)` */
                /*tft180_show_int(24,  64, (int32)(ipc.phase1_cnt & 0xFFF), 4);
                tft180_show_int(64,  64, (int32)(ipc.phase2_cnt & 0xFFF), 4);
                tft180_show_int(104, 64, (int32)(ipc.cpu1_ticks & 0xFFF), 4);*/
/* d 和 e 是同一类核间握手读数，2026-10-02 起挤在同一行
                 * y=112 的 48..79（d）本来是空的（"state:" 只占到 47）。 */
                tft180_show_int(48,  112, (int32)(ipc.req_seq - ipc.ack_seq), 3);
                tft180_show_int(128, 112, (int32)ipc.err_seq, 3);
                //tft180_show_string(128, 112, "o   ");
                //tft180_show_int   (136, 112, stop_oob_rows_black, 3);
            }

            /* ---- 画斑马线带（回收到 code/stop.c 的 stop_draw_zebra() 里了）---- */
            if (menu_show_image())
                stop_draw_zebra();

            /* ========= 停车模块的标定读数（原来在 stop.c 的 stop_draw_debug() 里）========= */


            mt9v03x_finish_flag = 0;
        }
    }
}
#pragma section all restore
