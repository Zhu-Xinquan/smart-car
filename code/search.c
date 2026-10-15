/*
 * search.c
 *
 *  创建日期：2026年6月6日
 *  作者：22726
 */
#include "search.h"
#include "track.h"          /* 环岛行窗和逐行补线宽度 */
#include "zf_device_tft180.h"

// ==================== 全局变量 ====================
SearchMode_t search_mode = SEARCH_MODE_MIDDLE;  // 默认中线模式，可外部修改
LEFT_EDGE  L_edge[MAX_EDGE_POINTS];
RIGHT_EDGE R_edge[MAX_EDGE_POINTS];
uint8 L_edge_count = 0;
uint8 R_edge_count = 0;
uint8 dire_left = 0;
uint8 dire_right = 0;
uint8 L_search_amount = MAX_EDGE_POINTS;
uint8 R_search_amount = MAX_EDGE_POINTS;
uint8 left_findflag = 0;
uint8 right_findflag = 0;
/* ---- 十字的两个标志位：cross_follow() 自己记账，十字状态的进出判据靠它 ----
 * cross_flag       —— 这一趟十字**已经进过路口了**：cross_follow() 见过"离起始行最近
 *                     的双边行"不在最下一行。它只是下面那条的自锁前提，别处不读。
 * cross_break_flag —— **该出路口了**：进过路口（cross_flag = 1）＋ 本帧最近的双边行又
 *                     回到最下一行（== CROSS_FIXED_START_ROW，即车头底下重新看得见
 *                     左右边线）。track.c 的 TRACK_STATE_CROSS 分支读它，为 1 就把状态
 *                     切回 NORMAL —— 十字的退出判据就是这个，状态切换本身在 track.c。
 * ★ 这两个是 search.c 的**全局**，用来记账"这一趟十字走到哪一步了"。
 *   ★ 曾经的坑（2026-09-29 已拆）：track.c 里有个**同名**的文件级 static cross_flag，
 *     语义完全不同（"本帧拐点判到了十字"），把这里的全局遮蔽掉了 —— 两边都叫
 *     cross_flag 但互不相干，而且在 track.c 里写 `cross_flag = 0` 清的是它自己那个。
 *     那个 static 现在叫 cross_corner_flag。所以清这两个请一律调 cross_reset_flags()。 */
uint8 cross_break_flag = 0;
uint8 cross_flag = 0;
int16 L_start_x = 0;
int16 L_start_y = 0;
int16 R_start_x = 0;
int16 R_start_y = 0;
uint8 (*image_use)[IMAGE_W] = NULL;
uint8 last_threshold = 220;
int16 center_col;
int16 midline_by_row[IMAGE_H];
int half_track_width = TRACK_HALF_WIDTH;   // 普通循迹/十字固定半宽；环岛由 track_width_for_row() 按阶段取
int wide_flag;
int trend;
/* 每次搜线重置；仅 NORMAL 双起点缺失时允许偏差窗口跟随远端真实边线。 */
static uint8 normal_double_seed_missing = 0;

/* ---- 前瞻行（舵机偏差计算行）距起始行上方多少行（菜单 normal 子页的 devrow，2026-10-11）----
 * 行号 = SEARCH_START_ROW(103) - dev_row_above，本文件 dev_servo_row() 现算，
 * 偏差统计"**这一行 ~ 循线起始行(103)**"这一段里所有有中线的行、按三角权重平均
 * （见 dev_from_midline；2026-10-12 从"往下固定几行"先改到"图像最低端"、再改成
 * "到循线起始行 + 三角权重"）。
 * ★ **定义时不写初值**：默认值归 menu.h 的 MENU_DEV_ROW_DEFAULT 管，上电由
 *   menu_init() 从菜单表填进来（再被 DFLASH 里存过的值覆盖）—— 和环岛偏置 /
 *   devfilt 那几条同一个套路，别在这里再补一份默认值（两处写同一组数迟早对不上）。
 *   菜单表直接指向它，所以菜单里按 F2/F4 改的就是本体。
 * ★ 消费方只有一处：本文件的 dev_from_midline()，而且**只在环岛外**
 *   （track_in_ring = 0 时才取值）—— 环内的取段是写死的 40 行，见 search.h 的
 *   "偏差计算：环岛取段"。所以菜单里调 devrow 只影响环岛外。
 *   它跑在 CPU1 上（track 的
 *   phase2），写端是 CPU0 的菜单 —— 菜单只在车停住（MENU_STATE_EDIT）时改它，
 *   那一刻 trackline() 整段不跑，所以不存在"跑着的时候行被改一半"的竞态。 */
float dev_row_above;
/* cross_reached_normal / cross_start_row_live / out_point（十字退出的三个状态量）
 * 和 cross_mid_retain（原十字扫线的中线保留值）已删除（2026-09-23）：换成最长白列
 * 扫线法之后，十字循线只剩 cross_follow() 一个函数。
 * ★ 退出判据 2026-09-25 重新接上了，但**不在本文件**：cross_follow() 只负责置
 *   cross_break_flag（见上面那两个标志位的说明），状态怎么切由 track.c 的
 *   TRACK_STATE_CROSS 分支做。 */

/* ---- 十字扫线的边界数组（只给屏幕用，不参与偏差以外的任何计算） ----
 * cross_follow() 每帧填，draw_cross_lines() 画。
 * 只记**有效行**（左右都真实扫到、且双边间距 ≤ CROSS_MAX_WIDTH）的边界坐标，
 * 其余行（含只有单边的行）一律 -1：屏幕上红/蓝线的断口就是被路口切断（或双边过宽）的地方。
 * 中线不另存数组 —— cross_follow() 直接按同一套有效行规则铺进 midline_by_row[]。 */
static int16 cross_row_left[IMAGE_H];
static int16 cross_row_right[IMAGE_H];
/* 最长白列（整幅图只找一条）：列号 + 白点段的顶端行（-1 = 本帧没找到）。 */
static int16 cross_white_col = -1;
static int16 cross_white_top = -1;
/* ---- 离起始行最近的双边行（只给屏幕用，不参与偏差等任何计算） ----
 * cross_follow() 每帧填：从起始行（CROSS_FIXED_START_ROW，图像最下一行）往上数，
 * **左右都真实扫到的第一行**的行号；本帧一行都没有 = -1。
 * 「双边存在」只看左右都扫到，**不带** CROSS_MAX_WIDTH 那条宽度判据 ——
 * 所以它可能比 cross_row_left/right[] 里的第一个有效行更靠下（更近）。
 * 想改成只认有效行，把 cross_follow() 里那次赋值挪进下面那个 if 里即可。
 * draw_cross_lines() 在这一行画一条品红横线标出来；行号数值由 cpu0_main.c
 * 用 tft180_show_int() 显示。*/
int16 cross_nearest_double_row = -1;

/* ==================== 爬线位置有效性 ==================== */

/* process_to_image_row() / process_to_image_col() 已删除（2026-09-20）：
 * 直接处理后，爬线坐标本来就是原图坐标，这两个映射函数恒等，连同只用它们
 * 一次的 append_*_edge_point() 里的插值一起走了。 */

/* 爬线位置有效性：四周各留 1~2 像素内缩。爬线每一步都要读 curr_row±1 / curr_col±1，
 * 内缩保证这些邻居下标不越界，也避开最外圈最不可信的像素。 */
static uint8 process_search_position_valid(int16 row, int16 col)
{
    return (uint8)(row > 0 &&
                   row < IMAGE_H - 1 &&
                   col > 1 &&
                   col < IMAGE_W - 2);
}

/* 记一个爬线步进边界点数组（原图坐标，直接存）。
 *
 * 压缩版这里要把 90 口径的一步插值展开成 2~3 个原图像素点，好让
 * L/R_edge_count 保持原图搜索时的量级、兼容环岛状态机和拐点检测的窗口步长。
 * 直接处理后爬线坐标就是原图坐标、一步天然只差 1 像素，插值整段删掉，只留去重。
 *
 * 量级本身没变，下游的门限不用重标：压缩版一个处理行插出约 2.4 个点，
 * 现在一步一个点，而一步在原图上也是 2.4 像素 —— 满值仍在 67~70，
 * 拐点检测 CORNER_VECTOR_STEP=4 跨的仍然是 4 像素左右。 */
static void append_left_edge_point(int16 row, int16 col)
{
    if (row < 0 || row >= IMAGE_H || col < 0 || col >= IMAGE_W)
        return;
    if (L_edge_count >= MAX_EDGE_POINTS)
        return;
    if (L_edge_count > 0 &&
        L_edge[L_edge_count - 1].row == row &&
        L_edge[L_edge_count - 1].col == col)
        return;                     /* 同一个点不重复记 */

    L_edge[L_edge_count].row  = row;
    L_edge[L_edge_count].col  = col;
    L_edge[L_edge_count].flag = 1;
    L_edge_count++;
}

static void append_right_edge_point(int16 row, int16 col)
{
    if (row < 0 || row >= IMAGE_H || col < 0 || col >= IMAGE_W)
        return;
    if (R_edge_count >= MAX_EDGE_POINTS)
        return;
    if (R_edge_count > 0 &&
        R_edge[R_edge_count - 1].row == row &&
        R_edge[R_edge_count - 1].col == col)
        return;

    R_edge[R_edge_count].row  = row;
    R_edge[R_edge_count].col  = col;
    R_edge[R_edge_count].flag = 1;
    R_edge_count++;
}

// ==================== 大津法 ==================== //
//-------------------------------------------------------------------------------------------------------------------
//  @brief      大津法阈值（2026-10-11 按参考工程改：归一化 + clamp + 偏置）
//  @return     uint8  本帧二值化阈值（原图灰度口径，0~255）
//  @since      v1.2
//  @note       算法与参考工程 Camera_OTSU_GetThreshold()（参考工程 code/search.c:66-127）
//              一致，五步见下面函数体；和旧版比是三处改动：
//                · 多了「pmin/pmax 归一化」与「clamp + 偏置」；
//                · 去掉了"阈值落在 (90,250) 之外就沿用上一帧"的滞回；
//                · 类间方差全遍历，不再提前 break（旧版是"快速大津"）。
//              直方图仍按 2×2 抽样统计（参考工程是在 94×60 压缩图上算的，等价），
//              所以这个函数的 CPU 代价和旧版同量级。
//  Sample usage:   OTSU_Threshold = otsuThreshold(mt9v03x_image_dvp[0]);//大津法阈值
//-------------------------------------------------------------------------------------------------------------------
uint8 otsuThreshold(uint8 *image)   //注意计算阈值的一定要是原图像
{
#define GrayScale 256
    uint16 width  = MT9V03X_W;
    uint16 height = MT9V03X_H;
    int32  hist[GrayScale];
    int    i, j;
    /* 2×2 抽样后的总点数：宽高都是偶数（188/120），正好是整幅图 / 4 */
    uint32 total   = (uint32)(width / 2) * (uint32)(height / 2);
    uint8 *data = image;  //指向像素数据的指针
    uint8  pmin = 255, pmax = 0;
    uint8  range;
    uint32 t;
    uint32 total_sum = 0;     // Σ t * hist[t]（归一化口径）
    uint32 w0   = 0;          // 背景（暗）侧累计点数
    uint32 sum0 = 0;          // 背景侧累计灰度之和
    float  max_var  = 0.0f;
    uint8  best_thr = 128;    // 兜底：直方图全空时也不至于给 0

    for (i = 0; i < GrayScale; i++)
        hist[i] = 0;

    /* ---- 1. 第一遍：求本帧灰度极值（照参考工程，先 pmin/pmax 再决定要不要归一化）---- */
    for (i = 0; i < height; i += 2)
    {
        for (j = 0; j < width; j += 2)
        {
            uint8 v = data[i * width + j];
            if (v < pmin) pmin = v;
            if (v > pmax) pmax = v;
        }
    }
    range = (uint8)(pmax - pmin);

    /* ---- 2. 第二遍：建直方图。对比度够（range > 30）就用归一化灰度，否则用原值。
     *         归一化把整幅图拉到满量程，低对比度画面（逆光/进隧道）下 OTSU 不会
     *         退化成"随便挑一个中间值"。 ---- */
    if (range > 30)
    {
        for (i = 0; i < height; i += 2)
            for (j = 0; j < width; j += 2)
                hist[(uint8)(((uint16)(data[i * width + j] - pmin) * 255U) / range)]++;
    }
    else
    {
        for (i = 0; i < height; i += 2)
            for (j = 0; j < width; j += 2)
                hist[data[i * width + j]]++;
    }

    /* ---- 3. OTSU 核心：类间方差最大化。
     *         全遍历 0~254，取 var 最大处；w0 == total 就 break（剩下的都是背景，
     *         再往右 m1 的分母会变 0）。 ---- */
    for (t = 0; t < GrayScale; t++)
        total_sum += t * (uint32)hist[t];

    for (t = 0; t < GrayScale - 1; t++)
    {
        w0 += (uint32)hist[t];
        if (w0 == 0)     continue;
        if (w0 == total) break;
        sum0 += t * (uint32)hist[t];

        {
            float m0  = (float)sum0 / (float)w0;                        // 暗侧平均灰度
            float m1  = (float)(total_sum - sum0) / (float)(total - w0); // 亮侧平均灰度
            float var = (float)w0 * (float)(total - w0) * (m0 - m1) * (m0 - m1);

            if (var > max_var)
            {
                max_var  = var;
                best_thr = (uint8)t;
            }
        }
    }

    /* ---- 4. 归一化过的再反归一化回原灰度 ---- */
    if (range > 30)
        best_thr = (uint8)(pmin + ((uint16)best_thr * range) / 255U);

    /* ---- 5. clamp 到 [OTSU_MIN, OTSU_MAX]，最后加偏置（参考工程就是"先夹再偏"）---- */
    if (best_thr < OTSU_MIN) best_thr = OTSU_MIN;
    if (best_thr > OTSU_MAX) best_thr = OTSU_MAX;
    best_thr += OTSU_BIAS;

    /* 调试读数：本帧实际用了多少（滞回已删除，这里只记不判） */
    last_threshold = best_thr;

    return best_thr;
}

void threshold_image(uint8 imageIn[IMAGE_H][IMAGE_W],
                     uint8 imageOut[IMAGE_H][IMAGE_W],
                     uint8 Threshold)
{
    int16 i, j;

    for (i = 0; i < IMAGE_H; i++)
    {
        for (j = 0; j < IMAGE_W; j++)
        {
            /* ★ 极性开关：暗 -> 赛道边线(BLACK)，亮 -> 平坦区域(WHITE)。
             *   黑白反了就把它改成 '>'。 */
            imageOut[i][j] = (imageIn[i][j] < Threshold) ? BLACK : WHITE;
        }
    }
}

/* ==================== 形态学滤波（膨胀 + 腐蚀） ====================
 * 2026-09-21：整段换成 22 届培训代码里「形态学滤波.txt」的算法 —— 8 邻域，
 * 统计周围 8 个点的像素值之和，和太大说明这个黑点是悬空白噪点（抹白），
 * 和太小说明这个白点被黑边线包住了（填黑）。原文：
 *     #define threshold_max  255*5
 *     #define threshold_min  255*2
 *     if(num >= threshold_max && bin_image[i][j] == 0)   bin_image[i][j] = 255;
 *     if(num <= threshold_min && bin_image[i][j] == 255) bin_image[i][j] = 0;
 *
 * ★ 这里没照抄「和值」而是数「白邻居的个数」：本工程 WHITE=255 / BLACK=0，
 *   8 邻域的和值必然是 255 的整数倍，所以「和 ≥ 255*5」和「白邻居 ≥5 个」
 *   完全等价，数个数还顺手避开了上一版踩过的坑（拿 255 去和 2、3 比大小）。
 *   两个门限就是原文那两个参数，要调就调这两个（个数口径）：
 *     调大 MAX = 抹噪点更保守（更少黑点被抹）；调小 MIN = 填空洞更保守。 */
#define MORPH_WHITE_MAX      8
#define MORPH_WHITE_MIN      5

/*---------------------------------------------------------------
【函数】binary_img_Filter
【功能】形态学滤波：8 邻域去悬空白噪点、填边线内孤立白洞
【参数】img — 原图口径（188x120）的二值图，原地修改
【返回值】无
【注意事项】
    只处理第 1 ~ IMAGE_H-2 行、第 1 ~ IMAGE_W-2 列，最外一圈不动（同原文）。
    ★ 原文是边算边写（原地）的，这里读的是三行影子缓冲里的**原图**值。
      小改动但影响很大：原地版在黑线被抹白一个点后，旁边那个点的白邻居
      变多、跟着也被抹掉，一路级联下去 —— 实测 2 像素宽的边线会被整条吃光
      （180 个点剩 0），线内的白洞也永远填不上。影子缓冲版同样输入下
      2 像素边线还剩 176 个点。
----------------------------------------------------------------*/
void binary_img_Filter(uint8 img[IMAGE_H][IMAGE_W])
{
    static uint8 row_prev[IMAGE_W];   /* 原图的 nr-1 行 */
    static uint8 row_cur[IMAGE_W];    /* 原图的 nr   行 */
    static uint8 row_next[IMAGE_W];   /* 原图的 nr+1 行 */
    sint16 nr;
    sint16 nc;

    if (img == NULL)
        return;                       /* ★ 本工程保护：二值图句柄为空时直接不处理 */

    for (nc = 0; nc < IMAGE_W; nc++)
    {
        row_cur[nc]  = img[0][nc];
        row_next[nc] = img[1][nc];
    }

    for (nr = 1; nr < IMAGE_H - 1; nr++)
    {
        for (nc = 0; nc < IMAGE_W; nc++)
        {
            row_prev[nc] = row_cur[nc];          /* 上一轮的 nr 行 = 本轮的 nr-1 行 */
            row_cur[nc]  = row_next[nc];         /* 上一轮的 nr+1 行 = 本轮的 nr 行 */
            row_next[nc] = img[nr + 1][nc];      /* 下一行还没被本函数改过，就是原值 */
        }

        for (nc = 1; nc < IMAGE_W - 1; nc++)
        {
            /* 8 邻域里的白像素个数（上三 + 中二 + 下三） */
            uint8 white_cnt = (uint8)((row_prev[nc - 1] == WHITE)
                                    + (row_prev[nc]     == WHITE)
                                    + (row_prev[nc + 1] == WHITE)
                                    + (row_cur[nc - 1]  == WHITE)
                                    + (row_cur[nc + 1]  == WHITE)
                                    + (row_next[nc - 1] == WHITE)
                                    + (row_next[nc]     == WHITE)
                                    + (row_next[nc + 1] == WHITE));

            /* 周围几乎全是白 = 悬空的黑噪点，抹白 */
            if (row_cur[nc] == BLACK && white_cnt >= MORPH_WHITE_MAX)
            {
                img[nr][nc] = WHITE;
            }
            /* 周围几乎全是黑 = 边线里的孤立白洞，填黑 */
            else if (row_cur[nc] == WHITE && white_cnt <= MORPH_WHITE_MIN)
            {
                img[nr][nc] = BLACK;
            }
        }
    }
}

void filter_lines(int type, int strength)
{
    void *edge;
    uint16 elem_size = (uint16)sizeof(LEFT_EDGE);
    uint16 num;
    int half;
    uint16 first;
    static float tmp[MAX_EDGE_POINTS][2];
    if (strength < 3) strength = 3;
    if (strength % 2 == 0) strength++;
    half = strength / 2;
    if (type == 0) { edge = (void *)L_edge; num = L_edge_count; }
    else if (type == 1) { edge = (void *)R_edge; num = R_edge_count; }
    else return;
    if (num > MAX_EDGE_POINTS) num = MAX_EDGE_POINTS;
    if (num < 3) return;

    /* flag=2 是逐行补点：原坐标保留，真实边界只在各自连续段内平滑。 */
    first = 0;
    while (first < num)
    {
        uint16 end, i;
        const char *point = (const char *)edge + (uint32)first * elem_size;
        if (*(const uint8 *)(point + 2 * sizeof(int16)) != 1)
        {
            first++;
            continue;
        }
        end = first;
        while (end < num)
        {
            point = (const char *)edge + (uint32)end * elem_size;
            if (*(const uint8 *)(point + 2 * sizeof(int16)) != 1) break;
            end++;
        }
        if (end - first >= 3)
        {
            for (i = first; i < end; i++)
            {
                float sum_row = 0.0f, sum_col = 0.0f;
                int count = 0;
                int j;
                for (j = -half; j <= half; j++)
                {
                    int idx = (int)i + j;
                    if (idx >= first && idx < end)
                    {
                        point = (const char *)edge + (uint32)idx * elem_size;
                        sum_row += *(const int16 *)point;
                        sum_col += *(const int16 *)(point + sizeof(int16));
                        count++;
                    }
                }
                tmp[i][0] = sum_row / count;
                tmp[i][1] = sum_col / count;
            }
            for (i = first; i < end; i++)
            {
                char *output = (char *)edge + (uint32)i * elem_size;
                *(int16 *)output = (int16)tmp[i][0];
                *(int16 *)(output + sizeof(int16)) = (int16)tmp[i][1];
            }
        }
        first = end;
    }
}

void binarize_image(uint8 gray_img[CAMERA_HEIGHT][CAMERA_WIDTH],
                    uint8 binary_img[CAMERA_HEIGHT][CAMERA_WIDTH])
{
    uint8 threshold;

    if (gray_img == NULL || binary_img == NULL)
        return;

    threshold = otsuThreshold((uint8 *)gray_img);

    threshold_image(gray_img, binary_img, threshold);   /* 简单二值化 */

    /* 形态学滤波：8 邻域去悬空白噪点 / 填空洞。
     * ★ 2026-10-11 起归 search.h 的 ENABLE_MORPH_FILTER 管，本工程默认**开**；
     *   位置和参考工程一致（二值化之后、爬线之前）。 */
#if ENABLE_MORPH_FILTER
    binary_img_Filter(binary_img);
#endif

    image_use = binary_img;
}

/* ==================== 寻找起始点（状态机控制） ==================== */
/* 直接在原图（188x120）的二值图上找，起点坐标就是原图坐标 —— 原来那套
 * 「90 口径搜索 + process_to_image_*() 映射回原图」的换算已随压缩机制删除。 */
/* 保持原起点黑白跳变和孤立黑点判据，供固定行与逐行恢复共用。 */
static int16 find_edge_seed_from_col(uint8 (*img)[IMAGE_W], int16 row,
                                    uint8 side, int16 base_col)
{
    int16 col;
    if (img == NULL || row <= 0 || row >= IMAGE_H - 1) return -1;
    if (base_col <= 1 || base_col >= IMAGE_W - 2) return -1;
    if (side == 0)
    {
        for (col = base_col - 1; col > 1; col--)
        {
            if (img[row][col] == BLACK && img[row][col + 1] == WHITE)
            {
                uint8 run_two = (uint8)(img[row][col - 1] == BLACK);
                uint8 vertical = (uint8)(img[row - 1][col] == BLACK ||
                                        img[row - 1][col - 1] == BLACK ||
                                        img[row - 1][col + 1] == BLACK);
                if (!run_two && !vertical) return -1;
                return col + 1;
            }
        }
    }
    else
    {
        for (col = base_col + 1; col < IMAGE_W - 2; col++)
        {
            if (img[row][col] == BLACK && img[row][col - 1] == WHITE)
            {
                uint8 run_two = (uint8)(img[row][col + 1] == BLACK);
                uint8 vertical = (uint8)(img[row - 1][col] == BLACK ||
                                        img[row - 1][col - 1] == BLACK ||
                                        img[row - 1][col + 1] == BLACK);
                if (!run_two && !vertical) return -1;
                return col - 1;
            }
        }
    }
    return -1;
}

static int16 find_edge_seed_on_row(uint8 (*img)[IMAGE_W], int16 row, uint8 side)
{
    return find_edge_seed_from_col(img, row, side, IMAGE_W / 2);
}

/* 八邻域同一行可能记录多个点，停止条件逐点比较完整坐标。 */
static uint8 point_on_other_edge(uint8 side, int16 row, int16 col)
{
    uint16 i;
    if (side == 0)
    {
        for (i = 0; i < R_edge_count; i++)
            if (R_edge[i].flag && R_edge[i].row == row && R_edge[i].col == col)
                return 1;
    }
    else
    {
        for (i = 0; i < L_edge_count; i++)
            if (L_edge[i].flag && L_edge[i].row == row && L_edge[i].col == col)
                return 1;
    }
    return 0;
}

static void trace_left_edge(int16 start_row, int16 start_col, uint8 stop_on_other)
{
    int16 curr_row;
    int16 curr_col;
    if (stop_on_other && point_on_other_edge(0, start_row, start_col)) return;
    append_left_edge_point(start_row, start_col);
    curr_row = start_row;
    curr_col = start_col;
    dire_left = 0;
    for (int i = 1; i < L_search_amount; i++)
    {
        if (L_edge_count >= MAX_EDGE_POINTS ||
            curr_row + 1 < Boundary_search_end ||
            !process_search_position_valid(curr_row, curr_col))
            break;
    
        if (dire_left != 2 &&
            image_use[curr_row - 1][curr_col - 1] == BLACK &&
            image_use[curr_row - 1][curr_col] == WHITE)
        {
            curr_row--; curr_col--;
            dire_left = 7;
        }
        else if (dire_left != 3 &&
                 image_use[curr_row - 1][curr_col + 1] == BLACK &&
                 image_use[curr_row][curr_col + 1] == WHITE)
        {
            curr_row--; curr_col++;
            dire_left = 6;
        }
        else if (image_use[curr_row - 1][curr_col] == BLACK &&
                 image_use[curr_row - 1][curr_col + 1] == WHITE)
        {
            curr_row--;
            dire_left = 0;
        }
        else if (dire_left != 5 &&
                 image_use[curr_row][curr_col - 1] == BLACK &&
                 image_use[curr_row - 1][curr_col - 1] == WHITE)
        {
            curr_col--;
            dire_left = 4;
        }
        else if (dire_left != 4 &&
                 image_use[curr_row][curr_col + 1] == BLACK &&
                 image_use[curr_row + 1][curr_col + 1] == WHITE)
        {
            curr_col++;
            dire_left = 5;
        }
        else if (dire_left != 6 &&
                 image_use[curr_row + 1][curr_col - 1] == BLACK &&
                 image_use[curr_row][curr_col - 1] == WHITE)
        {
            curr_row++;
            curr_col--;
            dire_left = 3;
        }
        else if (dire_left != 7 &&
                 image_use[curr_row + 1][curr_col + 1] == BLACK &&
                 image_use[curr_row + 1][curr_col] == WHITE)
        {
            curr_row++;
            curr_col++;
            dire_left = 2;
        }
        else
            break;
    
        if (stop_on_other && point_on_other_edge(0, curr_row, curr_col)) break;
        append_left_edge_point(curr_row, curr_col);
    }
}

static void trace_right_edge(int16 start_row, int16 start_col, uint8 stop_on_other)
{
    int16 curr_row;
    int16 curr_col;
    if (stop_on_other && point_on_other_edge(1, start_row, start_col)) return;
    append_right_edge_point(start_row, start_col);
    curr_row = start_row;
    curr_col = start_col;
    dire_right = 0;
    
    for (int i = 1; i < R_search_amount; i++)
    {
        if (R_edge_count >= MAX_EDGE_POINTS ||
            curr_row + 1 < Boundary_search_end ||
            !process_search_position_valid(curr_row, curr_col))
            break;
    
        if (dire_right != 3 &&
            image_use[curr_row - 1][curr_col + 1] == BLACK &&
            image_use[curr_row - 1][curr_col] == WHITE)
        {
            curr_row--; curr_col++;
            dire_right = 6;
        }
        else if (dire_right != 2 &&
                 image_use[curr_row - 1][curr_col - 1] == BLACK &&
                 image_use[curr_row][curr_col - 1] == WHITE)
        {
            curr_row--; curr_col--;
            dire_right = 7;
        }
        else if (image_use[curr_row - 1][curr_col] == BLACK &&
                 image_use[curr_row - 1][curr_col - 1] == WHITE)
        {
            curr_row--;
            dire_right = 0;
        }
        else if (dire_right != 4 &&
                 image_use[curr_row][curr_col + 1] == BLACK &&
                 image_use[curr_row - 1][curr_col + 1] == WHITE)
        {
            curr_col++;
            dire_right = 5;
        }
        else if (dire_right != 5 &&
                 image_use[curr_row][curr_col - 1] == BLACK &&
                 image_use[curr_row + 1][curr_col - 1] == WHITE)
        {
            curr_col--;
            dire_right = 4;
        }
        else if (dire_right != 6 &&
                 image_use[curr_row + 1][curr_col - 1] == BLACK &&
                 image_use[curr_row + 1][curr_col] == WHITE)
        {
            curr_row++;
            curr_col--;
            dire_right = 3;
        }
        else if (dire_right != 7 &&
                 image_use[curr_row + 1][curr_col + 1] == BLACK &&
                 image_use[curr_row][curr_col + 1] == WHITE)
        {
            curr_row++;
            curr_col++;
            dire_right = 2;
        }
        else
            break;
    
        if (stop_on_other && point_on_other_edge(1, curr_row, curr_col)) break;
        append_right_edge_point(curr_row, curr_col);
    }
}

/* NORMAL 单侧起点缺失：逐行补屏幕边缘，恢复有效起点后接回八邻域。 */
static void recover_missing_edge(uint8 side)
{
    int16 row;
    for (row = SEARCH_START_ROW; row >= Boundary_search_end; row--)
    {
        int16 col;
        uint8 count = (side == 0) ? L_edge_count : R_edge_count;
        if (count >= MAX_EDGE_POINTS) break;
        col = find_edge_seed_on_row(image_use, row, side);
        if (col >= 0)
        {
            /* 碰到另一条已循出的边线，本行和更远行都不再更新缺失数组。 */
            if (point_on_other_edge(side, row, col)) break;
            if (side == 0)
            {
                L_start_y = row;
                L_start_x = col;
                left_findflag = 1;
                trace_left_edge(row, col, 1);
            }
            else
            {
                R_start_y = row;
                R_start_x = col;
                right_findflag = 1;
                trace_right_edge(row, col, 1);
            }
            break;
        }
        if (side == 0)
        {
            append_left_edge_point(row, 1);
            L_edge[L_edge_count - 1].flag = 2;
        }
        else
        {
            append_right_edge_point(row, IMAGE_W - 1);
            R_edge[R_edge_count - 1].flag = 2;
        }
    }
}

/* 近端全白时，从与车头白区相连的最长白列向两侧找真实边界。
 * 公共基准列可偏到任一半幅，急弯两条边都偏过屏幕中点时也能找回。
 * 不补两条屏幕边：它们的中点恒为94，会掩盖实际弯道方向。 */
static void recover_double_missing_edges(void)
{
    int16 base_col = -1;
    int16 best_length = 0;
    int16 best_distance = IMAGE_W;
    int16 col;
    uint8 side;

    for (col = 2; col < IMAGE_W - 2; col++)
    {
        int16 row = SEARCH_START_ROW;
        int16 length = 0;
        int16 distance = col - IMAGE_W / 2;
        if (distance < 0) distance = -distance;
        while (row >= Boundary_search_end && image_use[row][col] == WHITE)
        {
            length++;
            row--;
        }
        if (length > best_length ||
            (length == best_length && length > 0 && distance < best_distance))
        {
            best_length = length;
            best_distance = distance;
            base_col = col;
        }
    }
    if (base_col < 0) return;

    for (side = 0; side < 2; side++)
    {
        int16 row;
        for (row = SEARCH_START_ROW;
             row >= Boundary_search_end && image_use[row][base_col] == WHITE;
             row--)
        {
            int16 seed = find_edge_seed_from_col(image_use, row, side, base_col);
            int16 top = row;
            uint16 i;
            uint8 count;
            if (seed < 0 || point_on_other_edge(side, row, seed)) continue;

            if (side == 0) trace_left_edge(row, seed, 1);
            else           trace_right_edge(row, seed, 1);
            count = (side == 0) ? L_edge_count : R_edge_count;
            for (i = 0; i < count; i++)
            {
                int16 edge_row = (side == 0) ? L_edge[i].row : R_edge[i].row;
                if (edge_row < top) top = edge_row;
            }
            /* 至少向上覆盖3行；一两个噪点和纯横向短线不作为恢复边界。 */
            if (row - top < NORMAL_RECOVERY_MIN_ROWS - 1)
            {
                if (side == 0) L_edge_count = 0;
                else           R_edge_count = 0;
                continue;
            }
            if (side == 0)
            {
                L_start_y = row;
                L_start_x = seed;
                left_findflag = 1;
            }
            else
            {
                R_start_y = row;
                R_start_x = seed;
                right_findflag = 1;
            }
            break;
        }
    }
}

void find_start_point(uint8 (*binary_img)[IMAGE_W])
{
    int16 col;
    left_findflag = 0;
    right_findflag = 0;
    if (binary_img == NULL) return;
    if (search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_LEFT)
    {
        col = find_edge_seed_on_row(binary_img, SEARCH_START_ROW, 0);
        if (col >= 0)
        {
            L_start_x = col;
            L_start_y = SEARCH_START_ROW;
            left_findflag = 1;
        }
    }
    if (search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_RIGHT)
    {
        col = find_edge_seed_on_row(binary_img, SEARCH_START_ROW, 1);
        if (col >= 0)
        {
            R_start_x = col;
            R_start_y = SEARCH_START_ROW;
            right_findflag = 1;
        }
    }
}

/* ==================== 八邻域搜索（状态机控制） ==================== */
void search_neighborhood(void)
{
    uint8 left_missing = (uint8)!left_findflag;
    uint8 right_missing = (uint8)!right_findflag;
    L_edge_count = 0;
    R_edge_count = 0;
    normal_double_seed_missing = 0;
    if (image_use == NULL) return;

    if ((search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_LEFT) && left_findflag)
        trace_left_edge(L_start_y, L_start_x, 0);
    if ((search_mode == SEARCH_MODE_MIDDLE || search_mode == SEARCH_MODE_RIGHT) && right_findflag)
        trace_right_edge(R_start_y, R_start_x, 0);

    /* 单侧缺失保留原补边；双侧缺失独立寻找远端真实边界。
     * ★ track_in_detect_hold()：DETECT 的入场静默期也走这一支 —— 那几帧是按
     *   NORMAL 循线的（见 track.h 的 RING_DETECT_HOLD_FRAMES），两侧起点都丢时
     *   的"重找远端真实边界"自然也得跟着走。 */
    if ((track_state == TRACK_STATE_NORMAL || track_in_detect_hold()) &&
        search_mode == SEARCH_MODE_MIDDLE)
    {
        if (left_missing && right_missing)
        {
            normal_double_seed_missing = 1;
            recover_double_missing_edges();
        }
        else if (left_missing != right_missing)
            recover_missing_edge(left_missing ? 0 : 1);
    }

    filter_lines(0, FILTER_STRENGTH);
    filter_lines(1, FILTER_STRENGTH);
}

// ==================== 清除边界点 ==================== //
void clear_find_point(void)
{
    for (int i = 0; i < L_edge_count; i++)
    {
        L_edge[i].row = 0;
        L_edge[i].col = 0;
        L_edge[i].flag = 0;
    }
    for (int i = 0; i < R_edge_count; i++)
    {
        R_edge[i].row = 0;
        R_edge[i].col = 0;
        R_edge[i].flag = 0;
    }
    L_edge_count = 0;
    R_edge_count = 0;
}

/* ================================================================
 *  dev_servo_row — 前瞻行 / 舵机偏差计算行（行号），由菜单的 devrow 现算
 * ================================================================
 *  行号 = SEARCH_START_ROW(103) - devrow：从起始行（离车最近那行）往上数
 *  devrow 行那一行。偏差统计**这一行 ~ 循线起始行（SEARCH_START_ROW=103）**这一段里
 *  所有有中线的行、按三角权重平均，见 search.h 的"偏差计算：前瞻行 → 循线起始行"那一节。
 *
 *  ★ **环岛里不读它**：track_in_ring = 1 时取段固定是「起始行 → 上方 40 行」、等权
 *    （见 search.h 的"偏差计算：环岛取段"）—— dev_from_midline() 的环内那一支根本不调
 *    本函数。所以菜单里的 devrow 只管环岛外。
 *
 *  ★ 默认 devrow = 20 → 行号 83（老的那套行窗 60 ~ 103 的中点附近，上车标定的
 *    起点）。
 *  ★ 两头都夹住：行号至少 0、最多 IMAGE_H-1。菜单的上下限 4 ~ 58 已经保证行号
 *    落在八邻域搜线区间（45 ~ 103）里，这里的夹取是防"表里读到别处塞进来的数"
 *    ——和 menu_clamp 同一种兜底，不是主判据。
 *  ★ 逐帧算，三条整数运算而已；这样"菜单里改完就生效"，不用再记一份"当前行"
 *    的状态，也不必在退出菜单时同步一次。
 * ================================================================ */
static int16 dev_servo_row(void)
{
    int row = (int)SEARCH_START_ROW - (int)dev_row_above;

    if (row < 0)
        row = 0;
    if (row > IMAGE_H - 1)
        row = IMAGE_H - 1;

    return (int16)row;
}

/* ================================================================
 *  dev_tri_weight — 三角权重（前瞻行 ~ 循线起始行那一段）
 * ================================================================
 *  底边两端 top(前瞻行) ~ bot(循线起始行)，峰在 peak，两侧线性降到 0：
 *      row ≤ peak → w = (row - top) × (bot - peak)
 *      row >  peak → w = (bot - row) × (peak - top)
 *  返回**整数权重**。两段用的比例尺不同，但它们共用一个隐含的公共分母
 *  (peak - top) × (bot - peak)，加权平均时约掉，所以这里只要按比例给权重即可。
 *  ★ 整个函数只有乘法和减法、没有除法，所以 top/peak/bot 重合、三角退化成一条边
 *    时也不会除零 —— 别"优化"成 w / (peak - top) 那种带除法的写法。
 *  ★ peak 由调用方给（dev_from_midline() 现算区间中点），这里只管形状。
 * ================================================================ */
static int32 dev_tri_weight(int row, int top, int bot, int peak)
{
    if (row <= peak)
        return (int32)(row - top) * (bot - peak);
    return (int32)(bot - row) * (peak - top);
}

/* ================================================================
 *  dev_from_midline — 偏差取段的加权平均（全工程唯一的偏差平均实现，两套取段）
 * ================================================================
 *  【环外】NORMAL / CROSS：统计 **dev_servo_row()（前瞻行，菜单 devrow 现算）~
 *  SEARCH_START_ROW(103，循线起始行，离车最近那行)** 这一段里每一行的「中线列 - 屏幕
 *  中线」，按**三角权重**求加权平均；权重峰在**区间正中**，向两端（前瞻行、起始行）
 *  线性降到 0（形状见 dev_tri_weight()）。除数是**权重之和**不是行数。
 *  NORMAL 双起点丢失时，若原窗口有效行不足3行，则把窗口移到最近可见中线段；
 *  没有恢复到中线才返回0（车按当前朝向直走）。
 *
 *  【环内】track_in_ring = 1：**固定**取「起始行 → 起始行上方 40 行」= 行 63~103，
 *  **逐行等权**平均（除数是行数）。不吃 devrow、不用三角 —— 见下面 2026-10-13 那一段。
 *
 *  两条路共用的部分：该行没有中线（mid_by_row[row] == -1：两边都丢线、本帧根本没扫到，
 *  或者行号落到搜线区间之外）就跳过；四舍五入而不是截断。
 *
 *  ★ 2026-10-12 改（本次）：终点从"图像最低端 IMAGE_H-1(119)"收回到**循线起始行
 *    SEARCH_START_ROW(103)**，同时把"逐行等权"换成**三角加权**（峰在正中）。
 *    · 收回终点：103 以下（104~119）在八邻域那条路本来就没扫到（整段 -1）；
 *      在十字那条路是补线规则 B 朝屏幕中点收出来的合成线，不是真实中线 —— 拿它当
 *      偏差等于在测自己画的线。收到 103 之后两条路天然同口径（十字那段合成线也被
 *      排除在外）。校赛工程就是这条口径，见其 dev_from_midline 注释。
 *    · 三角加权：等权把"远处一行代表几十厘米、近处一行代表几厘米"同等看待；改成
 *      三角后，区间正中话语权最大、两头话语权趋近 0，过渡平滑，比"要么全要、要么
 *      全不要"的硬窗口稳。峰在正中 = 远、近对称。
 *
 *  四舍五入而不是整除截断：逐行偏差有正有负（单边推算出来的中线可能为负，
 *  right - 65），截断永远朝零取，会给偏差留下半个像素的系统性偏心。
 *
 *  ★ 2026-10-13 加**环岛那一套**（判据 track_in_ring）：环内不吃 devrow、也不用
 *    三角权重，改成**固定行窗 + 逐行等权** ——
 *        行窗 = [SEARCH_START_ROW - DEV_ROW_RING_ABOVE(40), SEARCH_START_ROW] = 63~103
 *        平均 = 该行有中线就计一行，**除数是行数**（不是权重之和）
 *    也就是"从起始点到起始点上方 40 行，把有偏差的行取平均"（口径见 search.h 的
 *    "偏差计算：环岛取段"）。环外（NORMAL / CROSS）仍然走上面那套 devrow + 三角权重。
 *    ★ 判据读的是 track_in_ring 的**上一帧**值（见 search.h 那一段的说明）。
 *    ★ 两条路的"跳行"判据一致（mid_by_row[row] == -1），四舍五入的写法也共用下面
 *      那一段 —— 环岛只是把 w 换成 1、把 top 换成写死的行号。
 *
 *  ★ calculate_midline_deviation() 与 cross_follow() 都调它 —— 八邻域和最长
 *    白列两条循线路径的中线都铺在各自的 midline_by_row[] 里，偏差口径靠这一份
 *    实现保证永远同量纲同符号（188 口径，正 = 中线偏右）。要改偏差公式、取哪一段、
 *    或权重形状只改这里（起点 dev_servo_row() / DEV_ROW_RING_ABOVE、终点
 *    SEARCH_START_ROW、权重 dev_tri_weight()）。
 * ================================================================ */
static int16 dev_from_midline(const int16 *mid_by_row)
{
    int32 sum_w  = 0;       /* 权重之和（环外）/ 行数（环内）—— 同一个除数 */
    int32 sum_wd = 0;       /* 权重 × 逐行偏差 之和 */
    int   valid_rows = 0;
    uint8 ring   = track_in_ring;           /* 1 = 环内：固定行窗 + 等权（见 search.h） */
    int   top    = ring ? ((int)SEARCH_START_ROW - DEV_ROW_RING_ABOVE)
                        : (int)dev_servo_row();   /* 环内写死 40 行；环外前瞻行（菜单 devrow 现算） */
    int   bot    = (int)SEARCH_START_ROW;   /* 循线起始行（离车最近那行） */
    int   peak   = 0;                       /* 三角峰（只有环外用得到） */

    /* 兜底：表里塞进怪数时也别让 top > bot（正常 devrow ∈ 4~58 → top ∈ 45~99 < 103；
     * 环内 top = 63 恒 < 103，这里走不到）。 */
    if (top > bot) { int t = top; top = bot; bot = t; }

    if (!ring)
        peak = (top + bot) / 2;             /* 三角峰在区间正中（远端 / 近端对称） */

    for (int row = top; row <= bot; row++)
    {
        int32 w;

        if (row < 0 || row >= IMAGE_H) continue;   /* 越界（夹取的兜底） */
        if (mid_by_row[row] == -1)     continue;   /* 该行没有中线，不参与平均 */

        if (ring)
        {
            w = 1;                          /* 环内逐行等权 */
        }
        else
        {
            w = dev_tri_weight(row, top, bot, peak);
            if (w <= 0)                    continue;   /* 三角两端权重正好是 0 */
        }

        sum_w  += w;
        sum_wd += w * (int32)(mid_by_row[row] - IMAGE_W/2);
        valid_rows++;
    }

    if (valid_rows < NORMAL_RECOVERY_MIN_ROWS && !ring && normal_double_seed_missing &&
        (track_state == TRACK_STATE_NORMAL || track_in_detect_hold()) &&
        search_mode == SEARCH_MODE_MIDDLE)
    {
        int nearest = bot;
        int span = bot - top;
        while (nearest >= Boundary_search_end && mid_by_row[nearest] == -1)
            nearest--;
        if (nearest >= Boundary_search_end)
        {
            /* 原窗口仅碰到恢复线端点时也移窗，避免1~2行的取整误差控制转向。
             * 最近有效行放在零权重端点以内，保持原窗口长度。 */
            sum_w = 0;
            sum_wd = 0;
            bot = nearest + 1;
            if (bot > SEARCH_START_ROW) bot = SEARCH_START_ROW;
            top = bot - span;
            if (top < Boundary_search_end - 1) top = Boundary_search_end - 1;
            peak = (top + bot) / 2;
            for (int row = top; row <= bot; row++)
            {
                int32 w;
                if (mid_by_row[row] == -1) continue;
                w = dev_tri_weight(row, top, bot, peak);
                if (w <= 0) continue;
                sum_w += w;
                sum_wd += w * (int32)(mid_by_row[row] - IMAGE_W / 2);
            }
            if (sum_w == 0)
                return (int16)(mid_by_row[nearest] - IMAGE_W / 2);
        }
    }
    if (sum_w == 0) return 0;

    return (int16)((sum_wd >= 0) ? (sum_wd + sum_w / 2) / sum_w
                                 : (sum_wd - sum_w / 2) / sum_w);
}

/* ================================================================
 *  ImageDeal — 逐行结果表（2026-10-11 按参考工程移植）
 * ================================================================
 *  参考工程用 ImageDeal[]（每行 Left/Right/Center/Wide + 找线标志）承载"这一帧逐行
 *  算出了什么"，由它的适配层 Publish_ImageDeal() 填（参考工程 code/search.c:1046-1206）。
 *  本工程把这张表和填充逻辑照样搬过来，常量按 188×120 换：
 *      LCDW/LCDH(94/60) → IMAGE_W/IMAGE_H(188/120)、
 *      ImageSensorMid(47) → IMAGE_W/2(94)、SEARCH_START_ROW(52) → 103。
 *
 *  ★★ 三处**故意**和参考工程不同（都是为了"偏差口径零变化"，用户 2026-10-11 要求
 *     保留 2.0 的 devrow + devfilt 那一套）：
 *
 *  【一】单边补线的宽度。参考工程 Set_ImageDeal_Row() 里"只有一侧"补的是
 *        `另一侧 = 找到的那条边 ∓ TRACK_HALF_WIDTH`，于是 Center = (l+r)/2 只离
 *        找到的那条边**半个半宽**。而它注释里说这一支"与参考的
 *        calculate_midline_deviation() 同法"—— 其实同法的是本工程这一支：
 *        找到哪条边，中线就从它往内挪**一整个半宽**（本文件 midline_by_row 的老口径，
 *        也就是"缺的那条边在一整个赛道宽之外"，宽度由 track_width_for_row() 提供）。
 *        参考工程的这一支在它自己那边几乎打不到（它的调用方总是传 carry 下来的
 *        上一行真实值），所以那半个半宽的差从来没被标定过。
 *        ImageDeal[row].Center 与 midline_by_row[row] 使用同一宽度和取整方式。
 *        ★ 想改成参考工程那种"carry 上一行真实值"的口径，就把 fill_imagedeal_row()
 *          的 l/r 换成"从下往上最近一次真实值" —— 代价是单边丢线那些行的偏差会变口径
 *          （转向手感跟着变），别当成无副作用的改动。
 *
 *  【二】没有数据的行。参考工程对"两边都没扫到"的行填**居中兜底**（Center = 屏幕中点），
 *        因为它后面还有 OFFLine 兜底分支和屏幕画线要读。本工程填 **-1**：2.0 的偏差
 *        口径是"这一行没有中线就跳过"，填中点等于把 0 偏差掺进平均里，会改掉转向手感。
 *        ★ ImageDeal 现在只有偏差一个消费方；以后要拿它画图 / 给 stop 用，再按参考
 *          工程补兜底值。
 *
 *  【三】八邻域那条路在起点行以下（104~119）不留值（参考工程把起点行整段抄下去）。
 *        理由和这一段的坑写在 publish_imagedeal_edges() 里。★ 2026-10-12 把偏差终点
 *        收回到 SEARCH_START_ROW(103) 之后，这一段本来就不再进偏差了；继续记"无数据"
 *        只是为了不凭起点行捏出一批假边框。十字那条路不挡 —— 它的补线规则 B 会真的往
 *        这一段写中线（屏幕要画；那段合成线也不进偏差，见 cross_follow() 第 6 步）。
 *
 *  另外参考工程的 ImageStatus（OFFLine / Miss_*_lines）**没有移植**：那几个字段只有
 *  它 cpu0_main 的偏差兜底分支在读，本工程的偏差口径里没有那一支。
 * ================================================================ */
ImageDealDatatypedef ImageDeal[IMAGE_H];

/* 填一行。Center 的口径与 midline_by_row（calculate_midline_deviation() 里那段）
 * 逐位相同，只是顺手把左右边界和宽度一起记下来（这两列现在没有消费方）。 */
static void fill_imagedeal_row(int16 row, int16 l, int16 r)
{
    int16 width = track_width_for_row(row);

    if (l != -1 && r != -1)              /* 两边都真扫到：中点 */
    {
        ImageDeal[row].LeftBorder  = l;
        ImageDeal[row].RightBorder = r;
        ImageDeal[row].Center      = (int16)((l + r) / 2);
        ImageDeal[row].Wide        = (int16)(r - l);
        ImageDeal[row].IsLeftFind  = 'T';
        ImageDeal[row].IsRightFind = 'T';
    }
    else if (l != -1)                    /* 只有左边界：右边按**一整个赛道宽**推 */
    {
        ImageDeal[row].LeftBorder  = l;
        ImageDeal[row].RightBorder = (int16)(l + width);
        ImageDeal[row].Center      = (int16)((2 * l + width) / 2);
        ImageDeal[row].Wide        = width;
        ImageDeal[row].IsLeftFind  = 'T';
        ImageDeal[row].IsRightFind = 'F';
    }
    else if (r != -1)                    /* 只有右边界 */
    {
        ImageDeal[row].LeftBorder  = (int16)(r - width);
        ImageDeal[row].RightBorder = r;
        ImageDeal[row].Center      = (int16)((2 * r - width) / 2);
        ImageDeal[row].Wide        = width;
        ImageDeal[row].IsLeftFind  = 'F';
        ImageDeal[row].IsRightFind = 'T';
    }
    else                                 /* 两边都没扫到：整行无数据（见上面【二】） */
    {
        ImageDeal[row].LeftBorder  = -1;
        ImageDeal[row].RightBorder = -1;
        ImageDeal[row].Center      = -1;
        ImageDeal[row].Wide        = -1;
        ImageDeal[row].IsLeftFind  = 'F';
        ImageDeal[row].IsRightFind = 'F';
    }

    /* ★ 补出来的那一侧**不夹取**（可能落到 0~187 之外）：夹了 Center 就不再等于
     *   (Left+Right)/2，也就和旧 midline_by_row 对不上了。反正边界列现在没有消费方。 */
}

/* 八邻域那条路：逐行查找表 → ImageDeal[]（对应参考工程的 Publish_ImageDeal(cross_mode=0)）。
 * 读的两张表就是 calculate_midline_deviation() 刚按 L_edge/R_edge 铺好的，和参考工程
 * 读它的 left_line/right_line 同源。 */
static void publish_imagedeal_edges(const int16 *l_by_row, const int16 *r_by_row)
{
    int row;

    for (row = 0; row < IMAGE_H; row++)
    {
        if (row > SEARCH_START_ROW)
        {
            /* 起点行以下（104~119）八邻域根本没扫到，整行记"无数据"。
             * ★ 参考工程在这里是把起点行整段抄下去（它抄 53~59 ← 52），但那是给**它的**
             *   stop.c 补线和屏幕画中线用的；本工程这两处都不读 ImageDeal，抄下来只会
             *   多出一批假数据。★ 2026-10-12 偏差终点收回到 SEARCH_START_ROW(103)，
             *   这一段本来就不再进偏差（被上面 row > SEARCH_START_ROW 这一支挡掉）。
             * ★ 十字那条路不同：它的补线规则 B 会真的往这一段写中线（屏幕要画；那段
             *   合成线同样不进偏差，见 cross_follow() 第 6 步），所以
             *   publish_imagedeal_cross() 照 midline_by_row[] 原样翻，不挡。 */
            ImageDeal[row].LeftBorder  = -1;
            ImageDeal[row].RightBorder = -1;
            ImageDeal[row].Center      = -1;
            ImageDeal[row].Wide        = -1;
            ImageDeal[row].IsLeftFind  = 'F';
            ImageDeal[row].IsRightFind = 'F';
            continue;
        }

        fill_imagedeal_row((int16)row, l_by_row[row], r_by_row[row]);
    }
}

/* 十字那条路：中线是 cross_follow() 铺进 midline_by_row[] 的（含 A/B 两条补线规则补出来
 * 的点），边界数组只记有效行 —— 缺的地方按"中线 ± 半宽"反推（与八邻域那条路的单边
 * 回退同口径），对应参考工程的 Publish_ImageDeal(cross_mode ≠ 0)。
 * ★ Center 用**中线本体**、不按 (l+r)/2 重算：十字的中点就是 cross_follow() 给的那个，
 *   这样偏差读到的值和改动前逐位相同。 */
static void publish_imagedeal_cross(void)
{
    int row;

    for (row = 0; row < IMAGE_H; row++)
    {
        int16 mid = midline_by_row[row];
        int16 l   = cross_row_left[row];
        int16 r   = cross_row_right[row];

        if (mid < 0)                     /* 这一行没有中线（含补线规则没覆盖到的行） */
        {
            ImageDeal[row].LeftBorder  = -1;
            ImageDeal[row].RightBorder = -1;
            ImageDeal[row].Center      = -1;
            ImageDeal[row].Wide        = -1;
            ImageDeal[row].IsLeftFind  = 'F';
            ImageDeal[row].IsRightFind = 'F';
            continue;
        }

        if (l < 0) l = (int16)(mid - half_track_width);
        if (r < 0) r = (int16)(mid + half_track_width);

        ImageDeal[row].LeftBorder  = l;
        ImageDeal[row].RightBorder = r;
        ImageDeal[row].Center      = mid;
        ImageDeal[row].Wide        = (int16)(r - l);
        ImageDeal[row].IsLeftFind  = (uint8)((cross_row_left[row]  >= 0) ? 'T' : 'F');
        ImageDeal[row].IsRightFind = (uint8)((cross_row_right[row] >= 0) ? 'T' : 'F');
    }
}

/* 偏差的取数口：ImageDeal[] → 逐行中线 → 交给 dev_from_midline()。
 * ★ 为什么不把 dev_from_midline() 本身改成读 ImageDeal：它的取段（菜单 devrow 现算）、
 *   跳行、四舍五入口径是 2.0 标定过的，本次要**一字不改**，只换"值从哪来"。
 *   跳行判据同样是 Center == -1（这一行没有真数据），与旧 midline_by_row 的 -1 同义。
 * ★ 于是本函数与改动前逐位等价（Center 由 fill_imagedeal_row() 按 2.0 老口径算出）。 */
static int16 dev_from_deal(void)
{
    static int16 deal_mid[IMAGE_H];
    int row;

    for (row = 0; row < IMAGE_H; row++)
        deal_mid[row] = ImageDeal[row].Center;

    return dev_from_midline(deal_mid);
}

int16 calculate_midline_deviation(void)
{
    int16 left_col_by_row[IMAGE_H];
    int16 right_col_by_row[IMAGE_H];

    for(int i=0;i<IMAGE_H;i++)
    {
        left_col_by_row[i] = -1;
        right_col_by_row[i] = -1;
    }

    for(uint8 i=0;i<L_edge_count;i++)
        if(L_edge[i].flag && L_edge[i].row >= 0 && L_edge[i].row < IMAGE_H)
            left_col_by_row[L_edge[i].row] = L_edge[i].col;

    for(uint8 i=0;i<R_edge_count;i++)
        if(R_edge[i].flag && R_edge[i].row >= 0 && R_edge[i].row < IMAGE_H)
            right_col_by_row[R_edge[i].row] = R_edge[i].col;
    // 先根据有效边界补全中线点
    for(int row = 0; row < IMAGE_H; row++)
    {
        int16 l = left_col_by_row[row];
        int16 r = right_col_by_row[row];
        if(l != -1 && r != -1)
        {
            midline_by_row[row] = (l + r) / 2;
        }
        else if(l != -1)
        {
            midline_by_row[row] = (2 * l + track_width_for_row((int16)row)) / 2;
        }
        else if(r != -1)
        {
            midline_by_row[row] = (2 * r - track_width_for_row((int16)row)) / 2;
        }
        else
            midline_by_row[row] = -1;
    }

    /* 逐行表 → ImageDeal（2026-10-11 加，位置对应参考工程的 Publish_ImageDeal：
     * 在补线之后、偏差块之前）。偏差从此从 ImageDeal 取数，见 dev_from_deal()。 */
    publish_imagedeal_edges(left_col_by_row, right_col_by_row);

    /* 逐行偏差平均：环岛外统计前瞻行（菜单 devrow 现算的那一行）到**循线起始行**
     * （SEARCH_START_ROW=103）、按**三角权重**（2026-10-12 从"往下固定几行/等权"先改到
     * 等权取到图像最低端、再改成"到循线起始行 + 三角权重"）；**环岛里**（track_in_ring）
     * 改走「起始行 → 上方 40 行」的**逐行等权**（2026-10-13 加，口径见 search.h 的
     * "偏差计算：环岛取段"）。两条路的丢线行都跳过、四舍五入都共用。
     * 与 cross_follow() 共用 dev_from_midline()，两条路径同一段、同一个公式。
     * 原窗口有效行不足3行时，NORMAL 双起点恢复使用可见段；完全无数据才返回0。
     * ★ 注意上面这段补中线仍然是**整张图**都补（midline_by_row[] 要画到屏幕上），
     *   变的只是"哪些行进偏差"的开区间，屏幕上的黄线不受影响。 */
    int16 dev = dev_from_deal();

    center_col = (int16)(midline + dev);
    return dev;
}

/* ================================================================
 *  cross_reset_flags — 十字的两个标志位一起归零（见 search.h）
 * ================================================================
 *  track.c 的两个切换点都要调：
 *    · 进 CROSS 时（NORMAL 分支里 track_state = TRACK_STATE_CROSS 那一下）；
 *    · 出 CROSS 时（CROSS 分支里读 cross_break_flag 判到的那一下）。
 *
 *  ★ 第三个调用点（2026-09-26 加）：stop.c 的 stop_update() 在「跑过一条斑马线」
 *    （stop_zebra_count 加一）那一下，紧挨着 track_reset() 也调一次 —— 口径和上面
 *    说的 F5 放行完全相同：那一刻状态机被拉回 NORMAL，十字这两个标志必须一起归零，
 *    不然残留的 cross_flag = 1 会让下一趟进路口的第一帧就被当成"已经出路口"。
 *
 *  ★ 进十字也要清，是因为"这一趟"必须从零开始记账：上一趟收尾时车可能停在
 *    路口里（斑马线 / 出界停车，trackline() 整段不跑），或者被 F5 放行时
 *    track_reset() 直接拉回 NORMAL —— 这两种情况下两个标志都可能残留着 1。
 *    带着残留进十字，第一帧 cross_follow() 就会立刻把 cross_break_flag 置起来，
 *    车刚进路口又被踢出来，十字直通等于没有。
 *  ★ 出十字也要清，是为了 cpu0_main.c 那个屏幕读数在正常循迹时能回到 0，
 *    下一趟也有干净的初值。
 * ================================================================ */
void cross_reset_flags(void)
{
    cross_flag       = 0;
    cross_break_flag = 0;
}

/*
 * 十字横向白臂可能形成宽度合格、方向却错误的双边段。
 * 边界逐行变化不超过 4 像素、且至少连续 3 行的段才作为中线锚点。
 * 近、远稳定段保留；中间独立段偏离两端直通趋势超过 6 像素时整段舍弃。
 */
static void cross_filter_segments(void)
{
    int16 row;
    int16 bottom;
    int16 top;
    int16 sample;
    int16 near_row = -1;
    int16 far_row = -1;
    int16 near_mid;
    int16 far_mid;
    uint8 stable_count = 0;
    uint8 keep_segment;

    for (row = IMAGE_H - 1; row >= 0; )
    {
        if (cross_row_left[row] < 0 || cross_row_right[row] < 0)
        {
            row--;
            continue;
        }

        bottom = row;
        while (row > 0 &&
               cross_row_left[row - 1] >= 0 && cross_row_right[row - 1] >= 0 &&
               abs(cross_row_left[row] - cross_row_left[row - 1]) <= 4 &&
               abs(cross_row_right[row] - cross_row_right[row - 1]) <= 4)
        {
            row--;
        }
        top = row;

        if (bottom - top + 1 >= 3)
        {
            if (stable_count == 0)
                near_row = top;
            far_row = bottom;
            stable_count++;
        }
        else
        {
            for (sample = top; sample <= bottom; sample++)
            {
                cross_row_left[sample] = -1;
                cross_row_right[sample] = -1;
            }
        }
        row = top - 1;
    }

    /* 单段/双段时直接保留真实数据，不强制出口居中。 */
    if (stable_count < 3 || far_row >= near_row)
        return;

    near_mid = (int16)((cross_row_left[near_row] + cross_row_right[near_row]) / 2);
    far_mid = (int16)((cross_row_left[far_row] + cross_row_right[far_row]) / 2);

    for (row = near_row - 1; row > far_row; )
    {
        if (cross_row_left[row] < 0 || cross_row_right[row] < 0)
        {
            row--;
            continue;
        }

        bottom = row;
        while (row - 1 > far_row &&
               cross_row_left[row - 1] >= 0 && cross_row_right[row - 1] >= 0 &&
               abs(cross_row_left[row] - cross_row_left[row - 1]) <= 4 &&
               abs(cross_row_right[row] - cross_row_right[row - 1]) <= 4)
        {
            row--;
        }
        top = row;
        keep_segment = 1;
        for (sample = top; sample <= bottom; sample++)
        {
            int16 mid = (int16)((cross_row_left[sample] + cross_row_right[sample]) / 2);
            int16 expected = (int16)(far_mid +
                (int32)(near_mid - far_mid) * (sample - far_row) / (near_row - far_row));
            if (abs(mid - expected) > 6)
            {
                keep_segment = 0;
                break;
            }
        }

        if (!keep_segment)
        {
            for (sample = top; sample <= bottom; sample++)
            {
                cross_row_left[sample] = -1;
                cross_row_right[sample] = -1;
            }
        }
        row = top - 1;
    }
}

/*
 * CROSS 循线：最长白列 -> 逐行双边候选 -> 稳定段校验 -> 原有 A/B 插值补中线。
 * 只把真实白段内、宽度合格且有连续支持的双边作为锚点，排除横向白臂假中点。
 * 偏差仍由 publish_imagedeal_cross / dev_from_deal 按当前菜单前瞻设置计算。
 */
int16 cross_follow(void)
{
    int16 col;
    int16 row;
    int16 len;
    int16 seed_col = CROSS_CENTER;      /* 最长白列的列号 —— 左右边界都从它出发往两边扫 */
    int16 seed_len = 0;                 /* 最长白列的连续白点数 */
    int16 stop_row;                     /* 搜索截止行（含） */
    int16 left;                         /* 本行左边界（-1 = 丢线） */
    int16 right;                        /* 本行右边界（-1 = 丢线） */
    int16 mid;                          /* 本行中线 */
    /* 补中线用（见第 4 步） */
    int16 prev_row;                     /* 从下往上遇到的上一有效行（规则 A） */
    int16 prev_mid;
    int16 near_row;                     /* 离固定起始行最近的那条有效中线（规则 B） */
    int16 near_mid;
    int16 gap;                          /* 要补的那一行 */
    int16 dev;                          /* 第 5 步的偏差（188 口径，正 = 中线偏右） */

    /* 本帧的「离起始行最近的双边行」：每帧重找，具体赋值在第 3 步逐行扫线里 */
    cross_nearest_double_row = -1;

    /* ---- 1. 最长白列：并列时选更靠近画面中心的列，避免固定向左偏。 ---- */
    for (col = CROSS_X_MIN; col <= CROSS_X_MAX; col += CROSS_WHITE_COL_STEP)
    {
        len = 0;
        for (row = IMAGE_H - 1; row >= CROSS_Y_TOP; row--)
        {
            if (!CROSS_WHITE(row, col))
                break;
            len++;
        }
        if (len > seed_len ||
            (len == seed_len && len > 0 &&
             abs(col - CROSS_CENTER) < abs(seed_col - CROSS_CENTER)))
        {
            seed_len = len;
            seed_col = col;
        }
    }

    /* 白列不足三行时没有稳定依据，与双边段的最小支持长度一致。 */
    if (seed_len < 3)
        seed_len = 0;

    /* ---- 2. 截止行取最后一个白点，不把其上方第一黑行当成中线锚点。 ---- */
    stop_row = (int16)(IMAGE_H - seed_len);
    if (stop_row < CROSS_Y_TOP)
        stop_row = CROSS_Y_TOP;
    cross_white_col = (seed_len > 0) ? seed_col : -1;
    cross_white_top = (seed_len > 0) ? stop_row : -1;

    for (row = 0; row < IMAGE_H; row++)
    {
        midline_by_row[row] = -1;
        cross_row_left[row] = -1;
        cross_row_right[row] = -1;
    }

    /* ---- 3. 逐行扫线 ---- */
    for (row = IMAGE_H - 1; row >= stop_row; row--)
    {
        left  = -1;
        right = -1;
        /* 扫线只能从真实白色赛道出发，不能跨黑区拼接两块白斑。 */
        if (!CROSS_WHITE(row, seed_col))
            continue;

        /* 左边界：「白黑黑」—— col 是白点，col-1 / col-2 是黑线（黑线 ≥2px 才认，
         * 挡掉 1px 的噪点；这也是原文判据的等价写法）。col 最小取到 2，col-2
         * 不会越界。 */
        for (col = seed_col; col > CROSS_X_MIN; col--)
        {
            /* 单黑点仍按原规则当噪声；连续黑点是边界，不能越过。 */
            if (!CROSS_WHITE(row, col) && !CROSS_WHITE(row, col - 1))
                break;
            if (CROSS_WHITE(row, col) &&
                !CROSS_WHITE(row, col - 1) && !CROSS_WHITE(row, col - 2))
            {
                left = col;
                break;
            }
        }

        /* 右边界：「黑黑白」—— col 是白点，col+1 / col+2 是黑线 */
        for (col = seed_col; col < CROSS_X_MAX - 1; col++)
        {
            if (!CROSS_WHITE(row, col) && !CROSS_WHITE(row, col + 1))
                break;
            if (CROSS_WHITE(row, col) &&
                !CROSS_WHITE(row, col + 1) && !CROSS_WHITE(row, col + 2))
            {
                right = col;
                break;
            }
        }

        /* 先存真实候选边界；稳定段筛选通过后才允许成为中线锚点。 */
        if (left >= 0 && right > left && (right - left) <= CROSS_MAX_WIDTH)
        {
            cross_row_left[row] = left;
            cross_row_right[row] = right;
        }
    }

    cross_filter_segments();
    for (row = IMAGE_H - 1; row >= stop_row; row--)
    {
        if (cross_row_left[row] < 0 || cross_row_right[row] < 0)
            continue;
        if (cross_nearest_double_row < 0)
            cross_nearest_double_row = row;
        mid = (int16)((cross_row_left[row] + cross_row_right[row]) / 2);
        midline_by_row[row] = mid;
    }

    /*
     * 整帧扫描完成后才更新进出标志，避免循环中的临时 -1 或 101..118 行
     * 让同一帧同时置进入、退出。近端双边退到 100 行或更远才确认进入路口；
     * 连续白列至少 3 行但无可信双边也算路口内部，全黑/孤立白点不锁存进入。
     */
    if ((cross_nearest_double_row >= 0 && cross_nearest_double_row <= 100) ||
        (cross_nearest_double_row < 0 && seed_len >= 3))
    {
        cross_flag = 1;
    }
    else if (cross_flag && cross_nearest_double_row > 100)
    {
        cross_break_flag = 1;
    }

    /* ---- 4. 补中线：断掉的地方直接连线补进 midline_by_row[] ----
     *
     *  第 3 步只把"有效行"写回数组，中间作废的行还是 -1，屏幕上黄线是一段一段的。
     *  这里按两条规则把它们连起来（都只补**有依据**的段，视野之外的行不补）：
     *
     *  规则 A —— 内部断口：从下往上走一遍，遇到两个有效行之间夹着 -1，就把断掉的
     *  那一段首尾两点直接用直线连起来填进去（行号是天然的插值参数）。
     *
     *  规则 B —— 固定起始行（图像最下一行）没有中线：从"离它最近的那条有效中线"
     *  直接画一条线连到**这条起始行的屏幕中点** (CROSS_FIXED_START_ROW, CROSS_CENTER)，
     *  途经的行全部补上。也就是车底下这一段没有扫到东西时，让中线朝着屏幕正中收，
     *  给车一个"朝着画面中心走"的近处参考。一行有效中线都没有时两条规则都不动手。
     */
    {
        /* ---- 规则 A：内部断口首尾直线相连 ---- */
        prev_row = -1;
        prev_mid = 0;

        for (row = IMAGE_H - 1; row >= 0; row--)
        {
            if (midline_by_row[row] < 0)
                continue;                       /* 空行先跳过，等下一个有效行来配对 */

            if (prev_row >= 0 && (prev_row - row) > 1)
            {
                /* 上一有效行 prev_row 和本行 row 之间断了：逐行插值填满
                 *   mid = m0 + (m1 - m0) × (gap - row) / (prev_row - row) */
                for (gap = row + 1; gap < prev_row; gap++)
                {
                    midline_by_row[gap] = (int16)(midline_by_row[row]
                        + (int32)(prev_mid - midline_by_row[row]) * (gap - row)
                          / (prev_row - row));
                }
            }

            prev_row = row;
            prev_mid = midline_by_row[row];
        }
    }

    /* ---- 规则 B：固定起始行没有中线 → 连到它的屏幕中点 ---- */
    if (midline_by_row[CROSS_FIXED_START_ROW] < 0)
    {
        /* 从下往上找离起始行最近的那条有效中线 */
        near_row = -1;
        for (row = CROSS_FIXED_START_ROW - 1; row >= 0; row--)
        {
            if (midline_by_row[row] >= 0)
            {
                near_row = row;
                break;
            }
        }

        if (near_row >= 0)
        {
            near_mid = midline_by_row[near_row];

            for (row = near_row + 1; row <= CROSS_FIXED_START_ROW; row++)
            {
                /* 终点就是起始行的屏幕中点：row == CROSS_FIXED_START_ROW 时正好等于
                 * CROSS_CENTER，中间的行按同一比例过渡 */
                midline_by_row[row] = (int16)(near_mid
                    + (int32)(CROSS_CENTER - near_mid) * (row - near_row)
                      / (CROSS_FIXED_START_ROW - near_row));
            }
        }
    }

    /* ---- 5. 逐行表 → ImageDeal（2026-10-11 加，对应参考工程 Publish_ImageDeal
     *         的十字分支：中线 ± 半宽反推边界），偏差改从 ImageDeal 取数 ---- */
    publish_imagedeal_cross();

    /* ---- 6. 偏差：前瞻行（菜单 devrow 现算）→ 循线起始行(103)，逐行
     *         「中线 - 屏幕中线」的**三角加权**平均（含第 4 步补出来的点） ----
     * 和 calculate_midline_deviation() 共用 dev_from_midline()，同一个公式 ——
     * 八邻域和最长白列两条循线路径的偏差口径**完全一致**（终点都收在 103，
     * 十字那边规则 B 补出来的 104~119 也被排除在外，见第 6 步上面那段）。
     * 前瞻行以上（更远处）、循线起始行以下（104~119）的行都不参与；这一段里中线
     * 仍然为 -1 的行跳过；一行都没有则返回 0、车按当前朝向直走。
     * 注：midline_by_row[] 本身仍是整张图都铺满的，屏幕上黄线照画不误。 */
    dev = dev_from_deal();

    center_col = (int16)(IMAGE_W / 2 + dev);
    return dev;
}

/* ==================== 绘制 ==================== */

// ==================== 绘制边界点 ==================== //
/* 在原图的半尺寸显示区连出相邻边界点，补点也完整画入。 */
static void draw_edge_segment(int16 x0, int16 y0, int16 x1, int16 y1, uint16 color)
{
    int16 dx, dy, sx, sy, err;
    x0 /= 2; y0 /= 2; x1 /= 2; y1 /= 2;
    dx = (int16)abs(x1 - x0);
    dy = (int16)-abs(y1 - y0);
    sx = (x0 < x1) ? 1 : -1;
    sy = (y0 < y1) ? 1 : -1;
    err = dx + dy;
    while (1)
    {
        int16 twice;
        if (x0 >= 0 && x0 < CAMERA_WIDTH / 2 && x0 < tft180_width_max &&
            y0 >= 0 && y0 < CAMERA_HEIGHT / 2 && y0 < tft180_height_max)
            tft180_draw_point((uint16)x0, (uint16)y0, color);
        if (x0 == x1 && y0 == y1) break;
        twice = (int16)(2 * err);
        if (twice >= dy) { err += dy; x0 += sx; }
        if (twice <= dx) { err += dx; y0 += sy; }
    }
}

void draw_edges(void)
{
    uint8 side;
    for (side = 0; side < 2; side++)
    {
        uint16 i;
        uint8 have_previous = 0;
        int16 prev_row = 0, prev_col = 0;
        uint16 count = (side == 0) ? L_edge_count : R_edge_count;
        uint16 color = (side == 0) ? RGB565_RED : RGB565_BLUE;
        for (i = 0; i < count && i < MAX_EDGE_POINTS; i++)
        {
            int16 row = (side == 0) ? L_edge[i].row : R_edge[i].row;
            int16 col = (side == 0) ? L_edge[i].col : R_edge[i].col;
            uint8 flag = (side == 0) ? L_edge[i].flag : R_edge[i].flag;
            if (!flag || !IN_BOUNDS(row, col))
            {
                have_previous = 0;
                continue;
            }
            if (have_previous && abs(row - prev_row) > 2)
                have_previous = 0; /* 环岛补线追加时可能跳回近端，不跨段连线。 */
            draw_edge_segment(have_previous ? prev_col : col,
                              have_previous ? prev_row : row, col, row, color);
            prev_row = row;
            prev_col = col;
            have_previous = 1;
        }
    }
}

// ==================== 绘制十字扫线结果 ==================== //
/* draw_cross_lines — 画 CROSS 状态下 cross_follow() 的扫线结果（只读边界数组，不计算）：
 *     红 = 左边界、蓝 = 右边界 —— 只画**有效行**（左右都扫到 且 双边间距 ≤
 *          CROSS_MAX_WIDTH）。单边行、双边过宽的行都不进数组，所以红/蓝线的
 *          断口就是两侧边线被路口切断（或宽度明显不正常）的地方，正好是十字特征。
 *     绿 = 最长白列（整幅图只有一条）：从图像最下一行画到它自己白点段的顶端行，
 *          左右边界的扫线基准列就是它
 *     品红 = 离起始行最近的双边行：cross_nearest_double_row 那一行画一条横线，
 *          横线横跨整个屏幕（0 ~ tft180_width_max-1，比图像区 94 宽），
 *          所以它是唯一一条越出图像区的线，一眼能认出来。
 *     黄 = 中线，不在这里画 —— cross_follow() 写进 midline_by_row[]，由
 *          draw_center_line() 统一画。断掉的那几段已经被补线规则（内部断口首尾
 *          相连、起始行朝屏幕中点收）填上了，所以黄线是连续的一条；
 *          只有视野之外（截止行以上）仍然是空的。
 * 坐标是原图口径（188x120），屏幕上 1/2 缩放（x 0..93 / y 0..59），
 * 与 draw_edges() / draw_center_line() 同一套缩放系数。 */
void draw_cross_lines(void)
{
    float scale_x = (float)(CAMERA_WIDTH / 2) / (float)IMAGE_W;
    float scale_y = (float)(CAMERA_HEIGHT / 2) / (float)IMAGE_H;
    int16 row;
    uint16 x_disp;
    uint16 y_disp;

    /* ---- 离起始行最近的双边行：这一行上横着画一条品红标线 ----
     * 行号是 cross_follow() 第 3 步扫线时记下的（左右都真实扫到的第一行），
     * 这里只读不算。横线画满整个屏幕宽，越过图像区（94）的那一段正好把它和
     * 红/蓝边界点区分开。
     * ★ 先画横线、再画红/蓝点：这一行上的两个边界点不会被横线盖住。
     * ★ 行号数值不在这里显示 —— cpu0_main.c 用 tft180_show_int 显示
     *   cross_nearest_double_row。 */
    /*if (cross_nearest_double_row >= 0)
    {
        y_disp = (uint16)(cross_nearest_double_row * scale_y);
        if (y_disp < tft180_height_max)
            tft180_draw_line(0, y_disp, tft180_width_max - 1, y_disp, RGB565_MAGENTA);
    }*/

    /* ---- 逐行的左右边界 ---- */
    for (row = 0; row < IMAGE_H; row++)
    {
        y_disp = (uint16)(row * scale_y);
        if (y_disp >= tft180_height_max)
            continue;

        if (cross_row_left[row] >= 0)
        {
            x_disp = (uint16)(cross_row_left[row] * scale_x);
            if (x_disp < tft180_width_max)
                tft180_draw_point(x_disp, y_disp, RGB565_RED);
        }
        if (cross_row_right[row] >= 0)
        {
            x_disp = (uint16)(cross_row_right[row] * scale_x);
            if (x_disp < tft180_width_max)
                tft180_draw_point(x_disp, y_disp, RGB565_BLUE);
        }
    }

    /* ---- 最长白列（竖着画满它自己的白点段） ---- */
    if (cross_white_col >= 0)
    {
        x_disp = (uint16)(cross_white_col * scale_x);
        for (row = IMAGE_H - 1; row >= cross_white_top; row--)
        {
            y_disp = (uint16)(row * scale_y);
            if (x_disp < tft180_width_max && y_disp < tft180_height_max)
                tft180_draw_point(x_disp, y_disp, RGB565_GREEN);
        }
    }
}

// ==================== 绘制中线 ==================== //
void draw_center_line(void)
{
    float scale_x = (float)(CAMERA_WIDTH / 2) / (float)CAMERA_WIDTH;
    float scale_y = (float)(CAMERA_HEIGHT / 2) / (float)CAMERA_HEIGHT;

    for (int row = 0; row < IMAGE_H; row++)
    {
        int16 mid_col = midline_by_row[row];
        if (mid_col >= 0 && mid_col < IMAGE_W)
        {
            uint16 x_disp = (uint16)(mid_col * scale_x);
            uint16 y_disp = (uint16)(row * scale_y);
            if (x_disp < tft180_width_max && y_disp < tft180_height_max)
                tft180_draw_point(x_disp, y_disp, RGB565_YELLOW);
        }
    }
}

// ==================== 绘制前瞻行 ==================== //
/* draw_dev_row — 把**前瞻行**（菜单 devrow 选中的那一行）在图像区里
 * 画成一条横线（2026-10-11 加）。
 *
 *  行号由 dev_servo_row() 现算 —— 和偏差算的是同一个函数、同一行，不会对不上。
 *  横线横着画满图像区宽度（0 ~ CAMERA_WIDTH/2 - 1，和二值图显示区同宽），
 *  一眼就能看出"偏差取的是哪条前瞻行"到底落在哪（偏差取这一行到循线起始行(103)
 *  这一段、按三角权重，见 search.h）。
 *
 *  ★ 颜色用**目前别处都没用过的一种**（下面的 DEV_ROW_COLOR），免得和别的叠加层
 *    混：红/蓝 = 左右边界、绿 = 十字最长白列、黄 = 中线、青 = 斑马线带、
 *    品红 = 拐点标注 / 十字的双边行标线（后者已注释掉）。
 *    ★ PINK(0xFE19) 和品红 MAGENTA(0xF81F) 是**两个不同的常量、两种不同的色调**
 *      （PINK 更亮更偏白），而且这里画的是一条横贯整宽的**直线**，和拐点的
 *      "十字"标记形状也不同 —— 屏幕上不会认错。要换颜色只改这个宏。
 *  ★ 归"屏幕显示"子页的 img 开关管（调用点在 track.c 第 7 步的
 *    if (menu_show_image()) 里），和别的叠加层一样只画在图像区（0..93 × 0..59），
 *    不碰下面的读数行。
 *  ★ 行号取不到 / 落在屏幕外就什么都不画（dev_servo_row() 已经把行号夹在
 *    0 ~ IMAGE_H-1，这里再挡一道 tft180_height_max）。 */
#define DEV_ROW_COLOR   RGB565_PINK   /* 目前没用过的颜色，见上面那条说明 */
void draw_dev_row(void)
{
    float  scale_y = (float)(CAMERA_HEIGHT / 2) / (float)IMAGE_H;
    int16  row     = dev_servo_row();
    uint16 y_disp;

    if (row < 0 || row >= IMAGE_H)
        return;

    y_disp = (uint16)(row * scale_y);
    if (y_disp >= tft180_height_max)
        return;

    tft180_draw_line(0, y_disp,
                     (uint16)(CAMERA_WIDTH / 2 - 1), y_disp,
                     DEV_ROW_COLOR);
}

/* ================================================================
 *  bt_send_boundary — 蓝牙回传「前瞻行以下」的边界点数组（2026-10-13 加）
 * ================================================================
 *  由 trackline() 每帧末尾调一次（排在屏幕显示那一块**之外**）—— 接口和线上格式
 *  的完整说明写在 search.h 的声明处，这里只说实现要点：
 *
 *  · 开关是菜单 disp 子页的 bt（menu_bt_send()，默认关）：关着时直接返回，
 *    一个字节都不发 —— 逐帧行为和没加这个函数之前一字不差。
 *  · 发的是 L_edge[] / R_edge[] 里 **row ≥ 前瞻行**（dev_servo_row()，和偏差
 *    同源的那一行）的点；前瞻行以上的远端点不发（省带宽）。
 *  · 线上格式三行：帧头 "F nL nR"，再左边界一行 "L r,c r,c …"，再右边界一行。
 *    帧头的 nL / nR 是**实际发出去的**点数（下面先数一遍），所以上位机按帧头
 *    取点绝不会等缺失的点。
 *  · 每侧封顶 BT_SEND_MAX_PTS 个点（超了截断）—— 一行一行地发，缓冲只要放得下
 *    一行（BT_SEND_BUF_SIZE），不用按最大点数开缓冲。
 *  · ★ **阻塞**：uart_write_buffer() 写满 8 字节 TX FIFO 就等硬件发完，115200 下
 *    约 87us/字节。所以这个开关**别开着跑车**（同上，见 menu.h）。
 *  · ★ CROSS 下直接返回：此时八邻域那一遍没跑，L_edge / R_edge 里是上一帧 NORMAL
 *    的残值（见 track.c 第 7 步的说明），发出去是过期数据。
 *  ================================================================ */
#define BT_SEND_UART_INDEX   UART_2
#define BT_SEND_MAX_PTS      60            /* 每侧最多发几个点（超出截断） */
/* 行缓冲：一个点最多 8 个字符（" rrr,ccc"，行号/列号都 ≤ 3 位），再加行首字符和
 * 行尾 '\n'。按 BT_SEND_MAX_PTS 现算，改了点数上限缓冲自动跟着长，不会写越界。 */
#define BT_SEND_BUF_SIZE     (BT_SEND_MAX_PTS * 8 + 8)
#define BT_SEND_LINE_TAIL    4             /* 行尾留给分隔符 / '\n' 的余量 */

/* 把 int16（行列号，非负）按十进制追加进 buf，返回新的写位置；越界只截不写。 */
static uint16 bt_append_uint(char *buf, uint16 pos, uint16 cap, int16 v)
{
    char   tmp[6];
    uint8  n = 0;
    uint16 u = (v < 0) ? 0u : (uint16)v;   /* 行列号不会为负；真来了个负值按 0 发 */

    if (u == 0u)
    {
        if (pos < cap) buf[pos++] = '0';
        return pos;
    }
    while (u > 0u && n < (uint8)sizeof(tmp))
    {
        tmp[n++] = (char)('0' + (u % 10u));
        u /= 10u;
    }
    while (n > 0u && pos < cap)
        buf[pos++] = tmp[--n];

    return pos;
}

void bt_send_boundary(void)
{
    static char line[BT_SEND_BUF_SIZE];
    uint16 pos;
    uint16 i;
    uint16 nL = 0;
    uint16 nR = 0;
    int16  look_row;

    if (!menu_bt_send())
        return;                            /* 开关关着：一帧都不发 */

    if (track_state == TRACK_STATE_CROSS)
        return;                            /* CROSS 里八邻域那两张表是残值，不发 */

    look_row = dev_servo_row();            /* 前瞻行：>= 这一行的点才发 */

    /* ---- 第一遍：数出本帧实际要发几个点（每侧封顶 BT_SEND_MAX_PTS）----
     * 先数是为了把个数写进帧头 —— 帧头的个数 = 下面真正发出去的个数，
     * 上位机按它取点，就不会为被截断的那几个点干等。 */
    for (i = 0; i < L_edge_count && nL < BT_SEND_MAX_PTS; i++)
        if (L_edge[i].flag && L_edge[i].row >= look_row)
            nL++;
    for (i = 0; i < R_edge_count && nR < BT_SEND_MAX_PTS; i++)
        if (R_edge[i].flag && R_edge[i].row >= look_row)
            nR++;

    /* ---- 帧头：F <nL> <nR> ---- */
    pos = 0;
    line[pos++] = 'F';
    line[pos++] = ' ';
    pos = bt_append_uint(line, pos, (uint16)(BT_SEND_BUF_SIZE - BT_SEND_LINE_TAIL), (int16)nL);
    line[pos++] = ' ';
    pos = bt_append_uint(line, pos, (uint16)(BT_SEND_BUF_SIZE - BT_SEND_LINE_TAIL), (int16)nR);
    line[pos++] = '\n';
    uart_write_buffer(BT_SEND_UART_INDEX, (const uint8 *)line, pos);

    /* ---- 左边界一行：L r,c r,c … ---- */
    pos = 0;
    line[pos++] = 'L';
    for (i = 0, nL = 0; i < L_edge_count && nL < BT_SEND_MAX_PTS; i++)
    {
        if (!L_edge[i].flag || L_edge[i].row < look_row)
            continue;
        line[pos++] = ' ';
        pos = bt_append_uint(line, pos, (uint16)(BT_SEND_BUF_SIZE - BT_SEND_LINE_TAIL), L_edge[i].row);
        line[pos++] = ',';
        pos = bt_append_uint(line, pos, (uint16)(BT_SEND_BUF_SIZE - BT_SEND_LINE_TAIL), L_edge[i].col);
        nL++;
    }
    line[pos++] = '\n';
    uart_write_buffer(BT_SEND_UART_INDEX, (const uint8 *)line, pos);

    /* ---- 右边界一行：R r,c r,c … ---- */
    pos = 0;
    line[pos++] = 'R';
    for (i = 0, nR = 0; i < R_edge_count && nR < BT_SEND_MAX_PTS; i++)
    {
        if (!R_edge[i].flag || R_edge[i].row < look_row)
            continue;
        line[pos++] = ' ';
        pos = bt_append_uint(line, pos, (uint16)(BT_SEND_BUF_SIZE - BT_SEND_LINE_TAIL), R_edge[i].row);
        line[pos++] = ',';
        pos = bt_append_uint(line, pos, (uint16)(BT_SEND_BUF_SIZE - BT_SEND_LINE_TAIL), R_edge[i].col);
        nR++;
    }
    line[pos++] = '\n';
    uart_write_buffer(BT_SEND_UART_INDEX, (const uint8 *)line, pos);
}

/* ================================================================
 *  bt_send_debug — 蓝牙回传「偏差 / 状态 / PD 输出」一行（2026-10-14 加）
 * ================================================================
 *  由 cpu0_main.c 每帧调一次（排在 diff_turn_control() **之后** —— PD 输出那
 *  一刻才有）。开关是菜单 disp 子页的 btdbg（menu_bt_debug()），默认关。
 *
 *  线上格式（一帧一行、'\n' 结尾、字段之间一个空格）：
 *      D <deviation> <STATE> <pd_out>\n
 *    deviation —— 本帧交给控制侧的中线偏差（track.c 的 deviation，188 口径，
 *                 正 = 中线偏右 = 右拐；含环岛偏置，环岛状态不滤）；
 *    STATE     —— 状态机状态名，就是 get_track_state_name() 那 6 个字符
 *                 （如 NORL / L_DET / L-RING / L_in / CROSS …，可能带尾空格）；
 *    pd_out    —— PD 求差速的输出（control.c 的 pd_turn_output，= 舵机占空比
 *                 偏移量，夹在 ±80。打舵 = SERVO_CENTER − pd_out）。
 *  例：D -37 L-RING 12
 *
 *  端口与 bt_send_boundary() 同一路：UART2，TX P10_5 / RX P10_6，115200。
 *  ★ **阻塞发送**：uart_write_buffer() 写满 8 字节 TX FIFO 就等硬件发完
 *    （115200 下约 87us/字节），一行 20 来字节 ≈ 1.7ms —— 别开着它跑车。
 *  ★ 和 bt_send_boundary() 共用这一路：两个开关同时开时两家的行会交替出现，
 *    按行首字符（'D' / 'F' / 'L' / 'R'）区分即可。
 * ================================================================ */
#define BT_DEBUG_BUF_SIZE    32
/* 数值 / 状态名写完后留给 " <pd_out>\n" 的位置（最多 8 个字符），一并不让
 * 状态名的循环把行尾挤掉。 */
#define BT_DEBUG_NUM_CAP     (BT_DEBUG_BUF_SIZE - 8)

/* 有符号版：负数先落 '-' 再按十进制追加绝对值（偏差 / PD 输出都可能为负，
 * bt_append_uint 会把负数按 0 发，不能用于这两项）。 */
static uint16 bt_append_int(char *buf, uint16 pos, uint16 cap, int16 v)
{
    if (v < 0)
    {
        if (pos < cap) buf[pos++] = '-';
        /* -(-32768) 在 int16 里会溢出：先在 int 里取绝对值再缩回来（本工程这两个
         * 数远到不了 -32768，只是别让极端值撞上 UB）。 */
        return bt_append_uint(buf, pos, cap, (int16)(-(int)v));
    }
    return bt_append_uint(buf, pos, cap, v);
}

void bt_send_debug(int16 deviation, const char *state, int16 pd_out)
{
    static char line[BT_DEBUG_BUF_SIZE];
    uint16 pos = 0;
    const char *p;

    line[pos++] = 'D';
    line[pos++] = ' ';
    pos = bt_append_int(line, pos, BT_DEBUG_NUM_CAP, deviation);
    line[pos++] = ' ';

    /* 状态名原样发（get_track_state_name() 是 6 字符定宽，可能带尾空格）。 */
    if (state != NULL)
    {
        for (p = state; *p != '\0' && pos < BT_DEBUG_NUM_CAP; p++)
            line[pos++] = *p;
    }

    line[pos++] = ' ';
    pos = bt_append_int(line, pos, BT_DEBUG_NUM_CAP, pd_out);
    line[pos++] = '\n';

    uart_write_buffer(BT_SEND_UART_INDEX, (const uint8 *)line, pos);
}
