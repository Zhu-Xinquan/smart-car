/* search.c */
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
/* ---- 十字的两个标志位：cross_follow() 自己记账，十字状态的进出判据靠它 ---- */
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

/* ---- 前瞻行（舵机偏差计算行）距起始行上方多少行（菜单 normal 子页的 devrow，2026-10-11）---- */
float dev_row_above;
/* cross_reached_normal / cross_start_row_live / out_point（十字退出的三个状态量） */

/* ---- 十字扫线的边界数组（只给屏幕用，不参与偏差以外的任何计算） ---- */
static int16 cross_row_left[IMAGE_H];
static int16 cross_row_right[IMAGE_H];
/* 最长白列（整幅图只找一条）：列号 + 白点段的顶端行（-1 = 本帧没找到）。 */
static int16 cross_white_col = -1;
static int16 cross_white_top = -1;
/* ---- 离起始行最近的双边行（只给屏幕用，不参与偏差等任何计算） ---- */
int16 cross_nearest_double_row = -1;

/* ==================== 爬线位置有效性 ==================== */

/* process_to_image_row() / process_to_image_col() 已删除（2026-09-20） */

/* 爬线位置有效性：四周各留 1~2 像素内缩。
 * 内缩保证这些邻居下标不越界，也避开最外圈最不可信的像素。 */
static uint8 process_search_position_valid(int16 row, int16 col)
{
    return (uint8)(row > 0 &&
                   row < IMAGE_H - 1 &&
                   col > 1 &&
                   col < IMAGE_W - 2);
}

/* 记一个爬线步进边界点数组（原图坐标，直接存）。 */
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

/* ==================== 大津法 ==================== // */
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

    /* ---- 2. 第二遍：建直方图。对比度够（range > 30）就用归一化灰度，否则用原值。 */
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

    /* ---- 3. OTSU 核心：类间方差最大化。 */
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

/* ==================== 形态学滤波（膨胀 + 腐蚀） ==================== */
#define MORPH_WHITE_MAX      8
#define MORPH_WHITE_MIN      5

/* 【函数】binary_img_Filter
 * （180 个点剩 0），线内的白洞也永远填不上。影子缓冲版同样输入下 */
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

    /* 形态学滤波：8 邻域去悬空白噪点 / 填空洞。 */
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

/* 近端全白时，从与车头白区相连的最长白列向两侧找真实边界。 */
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

    /* 单侧缺失保留原补边；双侧缺失独立寻找远端真实边界。 */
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

/* dev_servo_row — 前瞻行 / 舵机偏差计算行（行号），由菜单的 devrow 现算 */
static int16 dev_servo_row(void)
{
    int row = (int)SEARCH_START_ROW - (int)dev_row_above;

    if (row < 0)
        row = 0;
    if (row > IMAGE_H - 1)
        row = IMAGE_H - 1;

    return (int16)row;
}

/* dev_tri_weight — 三角权重（前瞻行 ~ 循线起始行那一段） */
static int32 dev_tri_weight(int row, int top, int bot, int peak)
{
    if (row <= peak)
        return (int32)(row - top) * (bot - peak);
    return (int32)(bot - row) * (peak - top);
}

/* dev_from_midline — 偏差取段的加权平均（全工程唯一的偏差平均实现，两套取段）
* NORMAL 双起点丢失时，若原窗口有效行不足3行，则把窗口移到最近可见中线段
 * right - 65），截断永远朝零取，会给偏差留下半个像素的系统性偏心。 */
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

/* 兜底：表里塞进怪数时也别让 top > bot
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

/* ImageDeal — 逐行结果表（2026-10-11 按参考工程移植） */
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

/* 八邻域那条路：逐行查找表 → ImageDeal[]（对应参考工程的 Publish_ImageDeal(cross_mode=0)）。 */
static void publish_imagedeal_edges(const int16 *l_by_row, const int16 *r_by_row)
{
    int row;

    for (row = 0; row < IMAGE_H; row++)
    {
        if (row > SEARCH_START_ROW)
        {
            /* 起点行以下（104~119）八邻域根本没扫到，整行记"无数据"。 */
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

/* 十字那条路：中线是 cross_follow() 铺进 midline_by_row[] */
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

/* 偏差的取数口：ImageDeal[] → 逐行中线 → 交给 dev_from_midline()。 */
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

/* 逐行表 → ImageDeal
     * 在补线之后、偏差块之前）。偏差从此从 ImageDeal 取数，见 dev_from_deal()。 */
    publish_imagedeal_edges(left_col_by_row, right_col_by_row);

    /* 逐行偏差平均：环岛外统计前瞻行（菜单 devrow 现算的那一行）到**循线起始行** */
    int16 dev = dev_from_deal();

    center_col = (int16)(midline + dev);
    return dev;
}

/* cross_reset_flags — 十字的两个标志位一起归零（见 search.h） */
void cross_reset_flags(void)
{
    cross_flag       = 0;
    cross_break_flag = 0;
}

/* 十字横向白臂可能形成宽度合格、方向却错误的双边段。 */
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

/* CROSS 循线：最长白列 -> 逐行双边候选 -> 稳定段校验 -> 原有 A/B 插值补中线。 */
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

/* 左边界：「白黑黑」—— col 是白点，col-1 / col-2 是黑线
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

    /* 整帧扫描完成后才更新进出标志，避免循环中的临时 -1 或 101..118 行 */
    if ((cross_nearest_double_row >= 0 && cross_nearest_double_row <= 100) ||
        (cross_nearest_double_row < 0 && seed_len >= 3))
    {
        cross_flag = 1;
    }
    else if (cross_flag && cross_nearest_double_row > 100)
    {
        cross_break_flag = 1;
    }

    /* ---- 4. 补中线：断掉的地方直接连线补进 midline_by_row[] ---- */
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

/* ---- 5. 逐行表 → ImageDeal ----
     *         的十字分支：中线 ± 半宽反推边界），偏差改从 ImageDeal 取数 ---- */
    publish_imagedeal_cross();

    /* ---- 6. 偏差：前瞻行（菜单 devrow 现算）→ 循线起始行(103)，逐行 */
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
/* draw_cross_lines — 画 CROSS 状态下 cross_follow() 的扫线结果（只读边界数组，不计算） */
void draw_cross_lines(void)
{
    float scale_x = (float)(CAMERA_WIDTH / 2) / (float)IMAGE_W;
    float scale_y = (float)(CAMERA_HEIGHT / 2) / (float)IMAGE_H;
    int16 row;
    uint16 x_disp;
    uint16 y_disp;

    /* ---- 离起始行最近的双边行：这一行上横着画一条品红标线 ---- */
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
/* draw_dev_row — 把**前瞻行**（菜单 devrow 选中的那一行）在图像区里 */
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

/* bt_send_boundary — 蓝牙回传「前瞻行以下」的边界点数组（2026-10-13 加）
 * · ★ **阻塞**：uart_write_buffer() 写满 8 字节 TX FIFO 就等硬件发完，115200 下 */
#define BT_SEND_UART_INDEX   UART_2
#define BT_SEND_MAX_PTS      60            /* 每侧最多发几个点（超出截断） */
/* 行缓冲：一个点最多 8 个字符（" rrr,ccc"，行号/列号都 ≤ 3 位），再加行首字符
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

    /* ---- 第一遍：数出本帧实际要发几个点（每侧封顶 BT_SEND_MAX_PTS）---- */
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

/* bt_send_debug — 蓝牙回传「偏差 / 状态 / PD 输出」一行（2026-10-14 加）
 * ★ **阻塞发送**：uart_write_buffer() 写满 8 字节 TX FIFO 就等硬件发完 */
#define BT_DEBUG_BUF_SIZE    32
/* 数值 / 状态名写完后留给 " <pd_out>\n" 的位置（最多 8 个字符），一并不让
 * 状态名的循环把行尾挤掉。 */
#define BT_DEBUG_NUM_CAP     (BT_DEBUG_BUF_SIZE - 8)

/* 有符号版：负数先落 '-' 再按十进制追加绝对值
 * bt_append_uint 会把负数按 0 发，不能用于这两项）。 */
static uint16 bt_append_int(char *buf, uint16 pos, uint16 cap, int16 v)
{
    if (v < 0)
    {
        if (pos < cap) buf[pos++] = '-';
/* -(-32768) 在 int16 里会溢出：先在 int 里取绝对值再缩回来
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
