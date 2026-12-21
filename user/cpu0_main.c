#include "zf_common_headfile.h"
#include "stop.h"
#include "control.h"
#include "imgtx.h"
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
    imgtx_init();           /* 无线图传：先保证 UART2 关闭，等菜单开关打开 */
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
    diff_turn_init(0.9f, 0.6f, (int16)SERVO_TRAVEL, SERVO_DEAD_ZONE_PX);
    menu_init();
    cpu_wait_event_ready();

    /* ★ 双核：进主循环之前，把 image_use 先指到 binary_img。
 * 代价只有一条赋值。值永远是同一个（binary_img），不留一致性问题。 */
    image_use = binary_img;

/* ★ 2026-10-12 起上电直接进菜单停在主页：调完参数选 launch
     *   放行）或 dryrun（只跑图像/元素、电机不转）才开跑。见 menu.h。 */
    menu_enter();

    /* 注意这**不是**滤波：真正的偏差时间滤波在 trackline() 第 6.5 步里做完了 */
    static float deviation_filt = 0.0f;
    static int start_cnt = 0;
/* 「PARK 页只画一次」的锁存 —— 原来在 stop.c 的 stop_draw_debug() 里 */
    static uint8 parked_drawn = 0;


    while (1)
    {
        /* 仅管理图传开关；UART2 中断独立发送，菜单/停车期间也能排空。 */
        imgtx_task();

        /* 按键盲盒（菜单 BOX 页 mtest 触发）期间不跑循迹帧：
         * KEY_1 / KEY_2 控制两轮，F5 停住两轮并回到 BOX 菜单页。 */
        if (stop_state == STOP_STATE_BOX)
        {
            static uint32 last_draw;

            if (menu_take_enter_press())
            {
                stop_box_end();     /* 两轮 0、舵机回中，状态回 RUN */
                menu_resume();      /* 回 BOX 菜单页，光标仍停在 mtest 上 */
                continue;
            }

            stop_update();      /* 消费 KEY_1 / KEY_2，切换两轮正转 / 反转 / 停止 */
            if (mt9v03x_finish_flag) mt9v03x_frame_discard();
            if (system_getval() - last_draw >= 5000000UL)
            {
                last_draw = system_getval();
                tft180_show_string(80, 64, stop_box_state_name());   /* STOP / FWD / REV */
            }
            continue;
        }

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

            /* ★ DMA 双缓冲：停车期间相机仍在往另一块缓冲采下一帧。
             * 这里取走一帧、只用它触发电机保持，处理完立即释放，不让采集停住。 */
            if (mt9v03x_finish_flag && mt9v03x_frame_take())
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
                    tft180_show_string(80, 48, "PARKED");
                    tft180_show_string(0, 72,  "why:");
                    tft180_show_string(80, 72, stop_reason_name());
                    tft180_show_string(0, 96,  "F5 = run again");
                }

                mt9v03x_frame_release();
            }
            continue;
        }

        /* ---- 五项按键菜单（见 code/menu.h）----
* menu_update() 返回 1 = 菜单正接管，这一轮**不能**跑 trackline()
 * 不能等下一帧图像（等的话按一下要等到 20ms 后才有反应）。 */
        if (menu_update())
        {
            /* 菜单期间不处理图像：丢掉待取帧，但采集继续轮换，
             * 退出菜单后不用等相机重新起帧。 */
            if (mt9v03x_finish_flag) mt9v03x_frame_discard();
            continue;
        }

        if (mt9v03x_finish_flag && mt9v03x_frame_take())
        {
/* 已停车那一支已经提到上面
             * 会被菜单先吃掉）。走到这里说明车没停：正常跑。 */
            uint32 frame_seq = track_frame_request();
            /* CPU1 已读完原始相机缓冲（trackline 第一遍的压缩），立刻把这块
             * 缓冲还给 DMA；后面 CPU0 的显示、控制和图传只读处理结果，
             * 由 track_frame_release() 保护。 */
            mt9v03x_frame_release();
            const uint32 image_time_us = ipc.image_time_us; /* 与 frame_seq 同一帧 */
            track_draw_result();
            deviation_filt = deviation;
            float dev_total = deviation_filt;

            /* 环岛基速生效范围：DETECT（环岛入口检测）+ RISE（接角回升）阶段。
             * ★ 2026-11-16：由"全程 DETECT→FOUND"收窄为 DETECT；
             * ★ 2026-11-17：在 DETECT 基础上加回 RISE；
             *   IN / FOUND 与 NORMAL / CROSS 一律用普通基速 lspeed / rspeed。
             *   DETECT 静默期（track_in_detect_hold，当前帧数 = 0）仍按
             *   NORMAL 那套走，不取环岛基速（静默期只存在于 DETECT，RISE 不受影响）。
             *   环岛 PD（rkp / rkd）仍由 track_in_ring 切换，不受此处影响。 */
            uint8 use_ring_speed = (uint8)(
                (track_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
                 track_state == TRACK_STATE_ENTRY_RIGHT_DETECT ||
                 track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
                 track_state == TRACK_STATE_ENTRY_RIGHT_RISE) &&
                !track_in_detect_hold());

            /* ★ 2026-11-07：弯道基速 spd_big / dev_thr 已删除 —— 普通路段不再按偏差
             *   降速，始终用 speed；只有 DETECT / RISE 阶段取 rspd。
             * ★ 2026-12-14：普通基速拆成左右轮独立参数 lspeed / rspeed，
             *   分别作为左轮 / 右轮基速传给控制；环岛阶段仍用统一的 rspd。 */
            int16 left_base_speed  = menu_get_left_base_speed();
            int16 right_base_speed = menu_get_right_base_speed();
            if (!stop_zebra_flag)
            {
                if (start_cnt < BASE_SPEED_START_FRAMES)
                {
                    //left_base_speed  += BASE_SPEED_START_RAISE;
                    //right_base_speed += BASE_SPEED_START_RAISE;
                    start_cnt++;
                }
                else if (use_ring_speed)
                {
                    /* 环岛基速（rspd）：只在 DETECT（环岛入口检测）/ RISE 阶段使用。 */
                    int16 ring_speed = menu_get_ring_speed();
                    left_base_speed  = ring_speed;
                    right_base_speed = ring_speed;
                }
            }

            /* 停车状态机仍按帧更新，但留在主循环，绝不从 1ms ISR 做标定或长操作。 */
            {
                uint8 stop_active = stop_update();
                control_publish_frame(deviation_filt,
                                      left_base_speed, right_base_speed,
                                      frame_seq,
                                      (uint8)(!stop_active && menu_motor_on()));
                /* 等 1ms 控制中断（CCU60_CH0）把本帧的舵机 / 电机输出写下去；
                 * 最长等一个控制节拍，保证主循环读到的是本帧应用完的状态。 */
                while (control_applied_seq != frame_seq) { }
                __dsync();
            }

            /*tft180_show_string(0, 64, "center:");
            tft180_show_int(80, 64, center_col, 4);*/
            /* 2026-11-12：img / dbg 彻底分开 —— img 只管图像区（y=0~59 的底图
             * 与叠加层，见 track_draw_result()），dbg 只管读数区（y=64 起）。
             * 关掉 img 只省掉最贵的整幅刷屏时间，dbg 单独开着照常刷新读数；
             * 两块都只在 CPU0 的发帧间隙执行、不进入 trackline()，
             * 所以开关它们都不会改变 ipc.image_time_us（一帧的处理耗时）。 */
            if (menu_show_debug())
            {
                /* y=64：CPU1 一帧的图像处理耗时（ms）*/
                tft180_show_string(0, 64, "ms");
                tft180_show_float(80, 64, (float)image_time_us / 1000.0f, 2, 2);
                //tft180_show_int(0, 64, abs_dev, 3);
                //tft180_show_int(80, 64, left_lost_flag, 3);
                /*tft180_show_string(0, 64, "wd");
                tft180_show_int(80, 64, w, 3);*/
                //tft180_show_int(80, 64, start_row_width, 3);
                /* ---- 调试读数（y=80/96/112 那三行）---- */
                /* y=80 这一行（每格 num+1 个字符、8px 一格） */
                tft180_show_float(0,  80, dev_total,2,3);
                /* NORMAL 本帧补线点数（flag==2 的屏幕边缘占位点，左+右）。
                 * 非 NORMAL 帧由 update_normal_fill_stats() 清零。 */
                /*tft180_show_int(36, 80, normal_fill_left, 3);
                tft180_show_int(72, 80, normal_fill_right, 3);*/
                /* 原始点数口径：NORMAL/DETECT 补线点也在 L_edge/R_edge 里。 */
                tft180_show_int(32, 80, L_edge_count,3);
                tft180_show_int(64, 80, R_edge_count,3);

                /* ---- 陀螺仪辅助出环的累计转角（2026-10-15 加）----
                 * 按 num 算会顶出去，而 tft180_show_char() 里有 zf_assert(x < 160)
                 * —— 超了不是画不出来，是**直接断言死机**。 */
                /* tft180_show_string(96, 80, ring_gyro_fallback() ? "VIS" : "ang");
                tft180_show_int(0, 80, (int32)ring_gyro_angle(), 3);*/

                /* ---- 编码器脉冲数（2026-10-02 加）----
                 * 读计数没有任何冲突。
                 * 32767 会翻成负数继续往上走（反转同理）。那是硬件回绕，不是编码器 */
                /* tft180_show_float(0,  80, L_encoder_speed, 2,3);
                tft180_show_float(80, 80, R_encoder_speed, 2,3);*/

                tft180_show_string(0, 96, "l/r");
                tft180_show_int(24, 96, left, 4);
                tft180_show_int(55, 96, right, 4);

                /* RISE 显示入环累计角度，其余显示 IN 外侧拐点后的出环累计角度。 */
                tft180_show_string(96, 96, "a");
                tft180_show_int(104, 96, ring_gyro_angle(), 4);
                tft180_show_string(0, 112, "state:");
                tft180_show_string(80, 112, stop_state == STOP_STATE_BOX ?
                                   stop_box_state_name() : get_track_state_name());
                //tft180_show_string(104, 80,  "j   ");
                //tft180_show_int   (112, 80,  stop_jump_max,       3);
                //tft180_show_string(80, 96,  "r   ");
                //tft180_show_int   (90, 96,  stop_zebra_rows,     3);
                //tft180_show_string(104, 112, "n  ");
                /*tft180_show_int   (0, 64, stop_zebra_count,    2);*/

                /* 整帧握手：消费时序号差为 1，CPU1 已完成帧数持续递增。 */
                tft180_show_int(48,  112, (int32)(ipc.done_seq - ipc.ack_seq), 3);
                tft180_show_int(128, 112, (int32)(ipc.frame_count & 0xFFF), 3);
                //tft180_show_string(128, 112, "o   ");
                //tft180_show_int   (136, 112, stop_oob_black_pixels, 3);
            }

            /* 斑马线在 stop_update() 之后叠加：车屏、图传共用同样的覆盖顺序。 */
            stop_draw_zebra();

            /* ========= 停车模块的标定读数（原来在 stop.c 的 stop_draw_debug() 里）========= */

            /* 续帧采集已放行；这里只提交完整快照，不等串口发送。 */
            imgtx_capture_finish(frame_seq, dev_total, image_time_us);
            track_frame_release(frame_seq);
        }
    }
}
#pragma section all restore
