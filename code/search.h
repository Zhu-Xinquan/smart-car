/*
 * search.h
 *
 *  创建日期：2026年6月6日
 *  作者：22726
 */
#ifndef CODE_SEARCH_H_
#define CODE_SEARCH_H_

#include "zf_common_headfile.h"

// ==================== 图像尺寸（188x120，不再压缩） ====================
/* 2026-09-20：流水线改成直接处理原图。
 * 原来的「压缩 90x50 → 处理 → 放大回 188x120」三步（compressimage()、
 * Image_use_zip、expand_process_image()）整体删除：二值化直接吃原图灰度，
 * 出来的二值图就是 188x120 的处理图本身 —— 全工程只剩这一套尺寸。
 * （sobel 也在 2026-09-20 删掉，改成了 threshold_image() 简单二值化，见下。）
 * ★ 附带效果：原来 Image_use(90x50) + Image_use_zip(90x50) 两个缓冲区
 *   （约 9KB）不再需要，二值图只有 track.c 的 binary_img 一份。 */
#define IMAGE_W           MT9V03X_W   // 图像宽（原图，188）
#define IMAGE_H           MT9V03X_H   // 图像高（原图，120）
#define CAMERA_WIDTH      MT9V03X_W
#define CAMERA_HEIGHT     MT9V03X_H

// ==================== 搜索 / 滤波参数 ====================
/* 八邻域搜索终止行（图像顶部，原图口径）：爬到这一行就不再往上爬。
 * 【2026-10-11 按参考工程改：45 → 6】参考工程的 3（它那边是 94×60 口径，行号 ×2
 *   就是 6）—— 也就是几乎爬到画面顶端；本工程原来只爬到 45（半幅图）。
 *   ★ 这是本次"按参考工程改图像处理"里**唯一会改手感**的一个常量，所以单独列出来：
 *     搜线覆盖到 6 之后，拐点象限/连续性判据会看到多出约 40 行的远端边线，
 *     环岛进入/十字判据的触发时机可能跟着变（判据本身没动）。
 *   ★ 上车先单独验它：跑环岛与弯道，看远端误判（无中生有的拐点）有没有变多；
 *     变多就改回 45（这一行），别的都不用动。
 *   ★ 两侧影响已核对：
 *     · 菜单的 devrow 上限 58（行号 ≥ 45）**不受影响** —— 搜得更高只会覆盖更多行，
 *       前瞻行起算的那一段照样有数据；上限 58 现在偏保守，不用改。
 *     · MAX_EDGE_POINTS(180) 会更容易顶到：爬 97 行、若每行落 2 个点就是 194 > 180，
 *       顶到就只是"远端这一段没爬完"（优雅截断），不会越界。真发现远端边线断在半空，
 *       先把这里调大（或把 180 一起调大）。 */
#define Boundary_search_end  6        // 八邻域搜索终止行（图像顶部，原图口径；参考工程 3 × 2）
#define BLACK                0        // 二值化后的黑色（赛道边线）
#define WHITE                255      // 二值化后的白色（背景）
#define MAX_EDGE_POINTS      180      // 边界点数组容量
/* 【SOBEL_THRESHOLD 已删除，2026-09-20】原来写死 60 的那个 sobel 固定阈值
 * 随 sobel() 一起删了：现在唯一决定黑白的是 otsuThreshold() 每帧现算的阈值。 */

// ==================== 二值化阈值口径（2026-10-11 按参考工程改） ====================
/* otsuThreshold() 改成参考工程 Camera_OTSU_GetThreshold()（参考工程 code/search.c:66-127）
 * 那一套，比原来多两步「归一化」和「偏置」：
 *   1) 先扫一遍求本帧灰度的 pmin/pmax；range = pmax - pmin > 30 时把灰度线性
 *      归一化到 0~255 再统计直方图（低对比度画面下的自保），否则直接用原值；
 *   2) 在直方图上求类间方差最大的阈值 —— **全遍历 0~254**，不再提前 break；
 *   3) 归一化算出来的再反归一化回原灰度：thr = pmin + thr*range/255；
 *   4) clamp 到 [OTSU_MIN, OTSU_MAX]，**最后再加** OTSU_BIAS。
 * ★ 旧版是"算出来的阈值落在 (90, 250) 之外就沿用上一帧的 last_threshold"的滞回，
 *   这段滞回随本次改动**删除**（参考工程没有它）：现在每帧的阈值只由本帧决定，
 *   last_threshold 降级成"本帧实际用了多少"的调试读数（见 search.c）。
 * ★ 量纲是原图灰度（0~255），极性仍是 `px < thr → BLACK`（见 threshold_image()）。
 *   参考工程写的是 `px > thr ? 白 : 黑`，两者同义，只是黑白取值的表示不同
 *   （那边 0/1，本工程 0/255）。阈值要调就调这三个宏。 */
#define OTSU_MIN        30        // 阈值下限（低光照保护）
#define OTSU_MAX        220       // 阈值上限（防整屏全白）
#define OTSU_BIAS       20        // 阈值偏置：最终 threshold = clamp(otsu) + OTSU_BIAS

/* 形态学滤波开关（2026-10-11 按参考工程加）。
 * 参考工程把 binary_img_Filter() 放在这个开关后面、且**默认关**
 * （它的 search.h 里 ENABLE_MORPH_FILTER = 0）。
 * ★ 本工程用 **1（开）** —— 这是**刻意和参考工程不一样**：参考工程跑的是 94×60
 *   压缩图（2×2 抽样本身已经吃掉一部分高频噪点），本工程是不压缩的 188×120 原图
 *   直处理，噪点更多 —— 形态学这一道能把悬空的黑噪点抹白、把边线里的孤立白洞填黑，
 *   爬线串点/断线明显少。所以 2.0 原来就是固定开着的，现在只是把它收进这个开关。
 * ★ 关掉（改 0）就没有这一道：边线会毛一些、细线容易被噪点打断，代价是省掉
 *   每帧对整张二值图的 8 邻域统计。两个门限见 search.c 的 MORPH_WHITE_MAX/MIN。
 * ★ 调用点在 binarize_image()，位置和参考工程一致（二值化之后、爬线之前）。 */
#define ENABLE_MORPH_FILTER     1
/* 边线点滑动平均窗口（奇数、最小 3）。
 * ★ 生效的**物理宽度**跟着口径变了：压缩版相邻两点相差约 2.4 个原图像素，
 *   3 点窗口实际平滑掉约 7 像素；直接处理后相邻两点就是 1 个像素，
 *   同一个 3 只剩 3 像素的平滑量 —— 相当于滤波被悄悄调弱了一半多。
 *   想让边线平滑程度和压缩版一致，把这里改成 7；想保持现在的手感就不动。 */
#define FILTER_STRENGTH      3        // 边线点滑动平均窗口（奇数、最小 3）
#define IN_BOUNDS(row, col)  ((row) >= 0 && (row) < IMAGE_H && (col) >= 0 && (col) < IMAGE_W)

/* 普通循迹/十字固定半宽（像素，188 口径）；环岛补线和单边中线的宽度另由
 * track.c 的 track_width_for_row() 按环岛阶段取（detect/found 查逐行标定表，
 * rise/in 用固定 75），不用这里的值。 */
#define TRACK_HALF_WIDTH  60
extern int half_track_width;   // 恒为 TRACK_HALF_WIDTH，初始化后不再变化

// ==================== 扫线行号（原图口径，不需要再换算） ====================
/* 起点行：离车最近的那一行往上让开一段，避开镜头畸变最重的底部。
 * 压缩版是 PROCESS_START_ROW = 43（90 口径），它映射回原图正好落在 103 行
 * （(43*120+25)/50 = 103），这里直接写等价行号，起点位置和压缩版逐像素对齐。
 * 八邻域搜索的终止行用上面的 Boundary_search_end —— 它本来就是原图口径，
 * 压缩版每次还要乘 50/120 缩到 15 行才用。（这个值 2026-10-11 从 45 改成 6，
 * 见上面那个宏里的说明。） */
#define SEARCH_START_ROW     103
/* NORMAL 双起点丢失：恢复边界至少向上覆盖的行数，排除短噪点。 */
#define NORMAL_RECOVERY_MIN_ROWS  3

// ==================== 偏差计算：前瞻行 → 循线起始行（三角权重，2026-10-12 改） ====================
/* 偏差不再"按屏幕高度取一段行窗平均"，也不再看"一个起点行往下固定几行"，而是
 * **从前瞻行到循线起始行取一段，按三角权重加权平均**：
 *
 *     【前瞻行】dev_servo_row()   ← 菜单 normal 子页的 devrow 现算
 *          行号 = SEARCH_START_ROW(103) - devrow     （devrow = 距起始行上方几行）
 *              ⋮  行号小（远）⇢ 大（近）
 *     【循线起始行】SEARCH_START_ROW（= 103，离车最近那行、八邻域开始搜线那行）
 *
 *    权重：三角，**峰在区间正中**（远、近对称），向两端线性降到 0：
 *          row ≤ peak → (row - 前瞻行) × (起始行 - peak)
 *          row >  peak → (起始行 - row) × (peak - 前瞻行)
 *
 * 偏差 = 这一段里每一行「中线列 - 屏幕中线」按上面权重求**加权平均**：该行没有
 * 中线（midline_by_row[row] == -1：两边都丢线、本帧根本没扫到，或者行号落到搜线
 * 区间之外）就跳过，**除数是权重之和**；整段一个都没有 / 权重全为 0 → 返回 0
 * （车按当前朝向直走）。NORMAL 双起点丢失但远端已恢复真实边界时，若该段有
 * 正权重的有效行不足3行，则把三角窗口移到最近可见中线段，避免端点取整误差。
 *
 * ★ 2026-10-12 为什么这么改（两步走，见下）：
 *   ① 终点：从"往下固定 DEV_SERVO_ROW_SPAN 行"(10-11) → "图像最低端 IMAGE_H-1"
 *      （同一天前一次改）→ 本次收回**循线起始行 SEARCH_START_ROW(103)**。
 *      103 以下（104~119）在八邻域那条路本来就没扫到（整段 -1）；在十字那条路是
 *      规则 B 朝屏幕中点收出来的**合成线**，不是真实中线 —— 拿它当偏差等于在测
 *      自己画的线。收到 103 之后两条路天然同口径。校赛工程就是这条终点。
 *   ② 权重：从"逐行等权"改成**三角**。等权把"远处一行代表几十厘米、近处一行代表
 *      几厘米"同等看待；三角让区间正中话语权最大、两端（前瞻行 / 起始行）趋近 0，
 *      过渡平滑，比"要么全要、要么全不要"的硬窗口稳。
 *   ★ 丢线的行既不进和也不进权重：不会因为近处几行丢线就把平均值往 0（屏幕中点）拉。
 *   ★ 峰的取法：本工程**固定取区间正中**（不另设菜单项）。校赛工程那版把峰做成菜单项
 *     devpeak（默认也在正中）；本工程这次只留"正中"这一种，要改成"前瞻优先 / 近处
 *     优先"再把峰开放进菜单即可（改 dev_from_midline 里那一行 peak = ...）。
 * ★ devrow 的量纲是**行**（不是 %），范围 4 ~ 58（见 menu.h 的 MENU_DEV_ROW_*）：
 *   上界 58 是按旧"八邻域搜线顶端 = Boundary_search_end"算的（2026-10-11 顶端已从
 *   45 改成 6，所以这条上界现在偏保守 —— 真按 6 算 devrow 到 97 都还有边界点）。
 *   菜单里的 58 先不动；改它之前只要记住：前瞻行越靠上，取到的这一段越长、三角底边越宽。
 *
 * 这一整段由全工程唯一的偏差平均实现 dev_from_midline()（search.c）执行 ——
 * calculate_midline_deviation() 和 cross_follow() 两条循线路径共用它，量纲和
 * 符号仍然完全一致（188 口径，正 = 中线偏右）。
 * ★ 参数**逐帧现算**（读 search.c 的 dev_row_above）：菜单里改完退出菜单，下一帧
 *   的偏差口径就跟着变。菜单期间车停着、trackline() 整段不跑，所以不会出现
 *   "跑着跑着行被换了半截"的中间态（这也是它不必像 kp/kd 那样等 exit 才生效的
 *   原因）。
 * ★ **只在环岛外**：环岛里（track_in_ring = 1）的取段是写死的「起始行 → 上方 40 行、
 *   逐行等权」，见下面"偏差计算：环岛取段"那一节，devrow 在那儿不生效。
 * ★ D 项基准（diff_turn.last_deviation）不会因此留下旧基准：退出菜单时
 *   menu_apply_to_car() 本来就会把它清 0。
 *
 * 更早的两套已被本次改动取代/删除："起始行往上 devwin% 屏幕"的行窗
 * （dev_window_pct / dev_row_start() / DEV_ROW_END，2026-10-11 删）、"前瞻行往下
 * DEV_SERVO_ROW_SPAN 行"的固定跨度（DEV_SERVO_ROW_SPAN 宏已移除），以及 2026-10-12
 * 当天短暂用过的"前瞻行 → 图像最低端等权"。新算法只有"一个三角 + 两个端点"。
 * ================================================================ */

/* 前瞻行（舵机偏差计算行）= 起始行(103)往上多少行（= 菜单 normal 子页的 devrow），单位：行。
 * 本体在 search.c（dev_row_above），**定义时不写初值** —— 默认值归 menu.h 的
 * MENU_DEV_ROW_DEFAULT 管，上电由 menu_init() 从菜单表填进去（再被 DFLASH 里存过
 * 的值覆盖），和环岛偏置 / devfilt 那几条同一个套路。
 * ★ 消费方只有一处：search.c 的 dev_from_midline()（它每帧调同文件的 static
 *   函数 dev_servo_row() 现算行号）。别在别处再按这个数算一遍行号，不然就又多出
 *   一份"前瞻行"的口径。 */
extern float dev_row_above;

/* 2026-10-12：原来这里的 DEV_SERVO_ROW_SPAN（前瞻行往下取几行）已删除 ——
 * 偏差改走"前瞻行 → 循线起始行 + 三角权重"，不再有"向下跨度"这个可调项
 * （三角底边由 devrow 和 SEARCH_START_ROW 两端自动定）。 */

// ==================== 偏差计算：环岛取段（固定 40 行、等权，2026-10-13 加） ====================
/* 环岛状态（track_in_ring = 1）**不吃**上面那套 devrow + 三角权重，改走**固定的一段**：
 *     行窗 = [SEARCH_START_ROW - DEV_ROW_RING_ABOVE, SEARCH_START_ROW] = 63 ~ 103
 *            （起始行 → 起始行上方 40 行）
 *     平均 = **逐行等权**（该行没有中线就跳过，**除数是行数**、不是权重之和）
 * 也就是「从起始点到起始点上方 40 行，把这一整段里**有中线（有偏差）的行**取平均」。
 *
 * ★ 为什么环内要单独一套：环岛里只有一条边界可信，中线是**补线推算**出来的
 *   （固定半宽回退），取段要和环岛那套偏置 / PD / 基速**一起标定** —— 不能让
 *   normal 子页调 devrow 时顺手把环岛里的取段带偏。所以这里写死，**不进菜单**。
 * ★ 口径来自参照工程（smart-car-main 的 search.h / search.c：环内固定取
 *   DEV_WINDOW_RING_PCT(40%) 的行窗、等权平均）。差别只在"多长"：那边是屏幕高度的
 *   百分比（40% × 120 = 48 行），本工程按现场要求取**写死的 40 行**。
 * ★ 判据是 track_in_ring（"哪些状态算环岛"的唯一列表，见 track.h）。
 *   ★ 读的是**上一帧**的值：偏差在 trackline() 第 4 步算、track_in_ring 在第 6 步
 *     才更新，所以入环头一帧、出环头一帧仍按另一套取段 —— 参照工程是同一种排法
 *     （它的 dev_from_midline() 也这么读），不是本工程独有的偏差。
 * ★ 消费方与上面那套相同：唯一实现在 search.c 的 dev_from_midline()。 */
#define DEV_ROW_RING_ABOVE   40

// ==================== 十字（CROSS）扫线参数（原图 188x120 口径） ====================
/* 十字循线改成"最长白列扫线法"（见 search.c 的 cross_follow()）之后，这里只留
 * 新算法还在用的宏。原来那套 2.0 逐行扫线的参数全部删掉了：
 *   CROSS_FIXED_START_ROW  —— 起始行判定（新算法没有"起始行"这个概念）
 *   CROSS_HALF_WIDTH       —— 逐行 ± 半宽单边补线（新算法按原文用屏幕边界兜底）
 *   CROSS_LOST_L / _R      —— cross_left[] / cross_right[] 的丢线哨兵（表已删）
 *   CROSS_EXIT_ROW         —— 退出判据的参考行（退出机制整段删除）
 * 和 NORMAL 一样直接扫原图，没有 90 → 188 的换算。 */

/* CROSS_SUM_ROW_START(55) / CROSS_SUM_ROW_END(75) —— 原十字专用的偏差行窗，
 * 已删除（2026-09-23）。cross_follow() 的偏差现在和 calculate_midline_deviation()
 * 完全同源：同走 dev_from_midline()、同用「前瞻行（菜单 devrow 现算）→ 循线起始行(103)」
 * 这一段 + 三角权重（2026-10-12 改；在那之前是"起始行 103 往上数 devwin% 屏幕"的行窗），
 * 不再有十字专属的行号。 */

#define CROSS_X_MIN           1                        // 左扫下界（col-2 才不越界）
#define CROSS_X_MAX           (IMAGE_W - 2)            // 右扫上界（186），也是右扫的起始列
#define CROSS_Y_TOP           0                        // 行循环下界
#define CROSS_CENTER          (IMAGE_W / 2)            // 屏幕中线那一列（94）：最长白列搜索失败时的基准列兜底值
/* 十字扫线的固定起始行 = 图像最下一行（离车最近那行），也就是"固定起始点"所在行。
 * 这一行没有中线时，cross_follow() 的规则 B 会把线补到这一行的屏幕中点
 * （CROSS_FIXED_START_ROW, CROSS_CENTER）。 */
#define CROSS_FIXED_START_ROW (IMAGE_H - 1)

/*
 *
 */
#define midline 100
/* 一行双边间距的上限：130 = 2 × 固定半宽 65。
 * 一行要算数，必须左右都扫到、且「右 - 左」≤ 这个数；超过它就是扫到路口里别的
 * 东西了（路口比正常赛道宽），整行作废 —— 见 cross_follow() 的有效性判据。
 * ★ 透视下图像下部的赛道本来就宽：如果发现近处的行成片被这条判据否掉，
 *   把这个值放大。偏差取"前瞻行（菜单 devrow）→ 循线起始行(103)"这一段 + 三角权重
 *   （2026-10-12 起），作废的行不进加权和也不进权重和，所以单行作废不会再像旧的固定
 *   几行那样"一条就把平均带偏一大截"；但作废的行多半正是**三角权重最大**的正中那几行，
 *   一旦成片被否掉，偏差就只剩两端（权重小）那半段在说话，仍要盯紧。 */
#define CROSS_MAX_WIDTH       (130)

/* 找最长白列时的列步长 —— 原文的"隔两列搜一列"。
 * 这一步只用来挑一条贴着边界的基准列、量出搜索截止行，差一两列不影响结果，
 * 取 3 把整幅图的白点统计压到 1/3；要绝对准就改成 1。 */
#define CROSS_WHITE_COL_STEP  3

/* 与 2.0 的 WHITE_PIXEL(r,c) 同义：白 = 赛道面（平坦区域），黑 = 边线/背景。
 * 读的是 image_use（指向 track.c 的 binary_img，原图 188x120）。 */
#define CROSS_WHITE(r, c)     (image_use[(r)][(c)] == WHITE)

// ==================== 结构体定义 ====================
typedef struct {
    int16 row;
    int16 col;
    uint8 flag;
} LEFT_EDGE;

typedef struct {
    int16 row;
    int16 col;
    uint8 flag;
} RIGHT_EDGE;

typedef enum {
    SEARCH_MODE_MIDDLE = 0,   // 寻中线：同时使用左右边界
    SEARCH_MODE_LEFT,         // 寻左线：仅使用左边界推算中线
    SEARCH_MODE_RIGHT         // 寻右线：仅使用右边界推算中线
} SearchMode_t;

// ==================== 外部变量声明 ====================
extern LEFT_EDGE  L_edge[MAX_EDGE_POINTS];
extern RIGHT_EDGE R_edge[MAX_EDGE_POINTS];
extern uint8 L_edge_count;
extern uint8 R_edge_count;
extern uint8 dire_left;
extern uint8 dire_right;
extern uint8 L_search_amount;
extern uint8 R_search_amount;
extern uint8 left_findflag;
extern uint8 right_findflag;
/* 十字的两个标志位（cross_follow() 记账、track.c 的 CROSS 分支读）：
 *   cross_flag       = 这一趟已经进过路口了；cross_break_flag = 该出路口了。
 * 语义和判据细节写在 search.c 的定义处，退出判据怎么用写在 track.c 的 CROSS 分支。
 * ★ 要清就调 cross_reset_flags() —— 别在别处直接写 `cross_flag = 0`。
 *   （track.c 里曾有个**同名**的文件级 static，清的不是这一个；那个已在 2026-09-29
 *    改名为 cross_corner_flag，但"清标志一律走本函数"这条规矩照旧。） */
extern uint8 cross_break_flag;
extern uint8 cross_flag;
extern int16 L_start_x;
extern int16 L_start_y;
extern int16 R_start_x;
extern int16 R_start_y;
/* 唯一的二值图句柄：binarize_image() 里指向它自己写好的原图（188x120）
 * 二值图（就是 track.c 的 binary_img）。原来的 Image_use / Image_use_zip
 * 两个 90x50 缓冲区已随压缩机制一起删除，本工程只剩这一个名字。
 * ★ 调用约定：任何读 image_use 的函数（find_start_point / search_neighborhood /
 *   CROSS 扫线 / Bin_Image_Filter）都必须排在 binarize_image() 之后。 */
extern uint8 (*image_use)[IMAGE_W];
/* 本帧实际用的二值化阈值 = otsuThreshold() 的返回值（2026-10-11 起它降级成**调试
 * 读数**：旧版那个"阈值跳出 (90,250) 就沿用上一帧"的滞回已经删掉，见上面 OTSU_* 那段）。 */
extern uint8 last_threshold;
extern int16 center_col;
extern int16 midline_by_row[IMAGE_H];    // 逐行中线列坐标，画线用
/* 离起始行（CROSS_FIXED_START_ROW，图像最下一行）最近的**双边行**行号：
 * cross_follow() 每帧扫线时填 —— 左右都真实扫到的第一行的行号，-1 = 本帧没有。
 * 只看"双边存在"，不带 CROSS_MAX_WIDTH 宽度判据。只给屏幕用，不参与偏差：
 * draw_cross_lines() 在这一行画一条品红横线，数值可以在 cpu0_main.c 里显示。 */
extern int16 cross_nearest_double_row;
extern SearchMode_t search_mode;
extern int trend;
/* out_point / cross_start_row_live / cross_reached_normal 已删除（2026-09-23）：
 * 前两个是原十字扫线的起始行判据，第三个是十字退出标志，随退出机制一起走。
 * cpu0_main.c 里原来显示 cross_start_row_live 的那个数字现在显示 center_col。 */

// ==================== ImageDeal：逐行结果表（2026-10-11 按参考工程移植） ====================
/* 字段抄参考工程的 ImageDealDatatypedef（它的 search.h:59-66），含义一致；
 * 只是它的 Wide/LeftBorder/RightBorder/Center 是 int，这里用 int16 —— 列号最多 187，
 * int16 够用，120 行能省下一半 RAM。
 * ★ 填充与消费口径见 search.c 的「ImageDeal — 逐行结果表」那一节，三处故意和参考工程
 *   不同（单边补线补"一整个赛道宽"、没数据的行记 -1、八邻域那条路在起点行以下不留值），
 *   理由都写在那边。 */
typedef struct {
    uint8 IsRightFind;    // 右边界找到标志：'T' = 这一行**真扫到**，'F' = 没扫到（补的不算）
    uint8 IsLeftFind;     // 左边界找到标志
    int16 Wide;           // 赛道宽度 = RightBorder - LeftBorder（-1 = 本行无数据）
    int16 LeftBorder;     // 左边界列坐标（-1 = 本行无数据）
    int16 RightBorder;    // 右边界列坐标（-1 = 本行无数据）
    int16 Center;         // 赛道中线 = (LeftBorder + RightBorder)/2（-1 = 本行无数据）
} ImageDealDatatypedef;

/* 整张图逐行的处理结果（188 口径）。每帧由 calculate_midline_deviation() /
 * cross_follow() 在算偏差之前填一次，只覆盖本帧 —— 没有跨帧状态。
 * ★ 现在**唯一的消费方是偏差**（dev_from_deal()）。屏幕上的黄线画的是
 *   midline_by_row[]，不是这张表；两张表同源但各留各的（参考工程只留这张）。 */
extern ImageDealDatatypedef ImageDeal[IMAGE_H];

// ==================== 函数声明 ====================
uint8 otsuThreshold(uint8 *image);
void binarize_image(uint8 gray_img[CAMERA_HEIGHT][CAMERA_WIDTH],uint8 binary_img[CAMERA_HEIGHT][CAMERA_WIDTH]);
void filter_lines(int type, int strength);      // 边线点滑动平均：type 0 = L_edge[]，1 = R_edge[]
/* 简单二值化（原 sobel 已删除）：直接吃原图灰度（188x120），逐像素
 * 「灰度 < 阈值 → BLACK(赛道边线) / 否则 WHITE(平坦区域)」，输出原图口径的二值图。
 * 阈值的来源是大津法（otsuThreshold 的返回值），不再是固定值。 */
void threshold_image(uint8 imageIn[IMAGE_H][IMAGE_W],
                     uint8 imageOut[IMAGE_H][IMAGE_W],
                     uint8 Threshold);
/* 二值图形态学滤波（8 邻域，2026-09-21 换成 22 届「形态学滤波.txt」的算法；
 * ★ 要不要在二值化之后用它，由上面的 ENABLE_MORPH_FILTER 管（本工程默认**开**），
 * 原地改传入的图：黑边线点的 8 邻域里白邻居 ≥MORPH_WHITE_MAX → 抹成白（悬空噪点）；
 * 白点的 8 邻域里白邻居 ≤MORPH_WHITE_MIN → 填成黑（边线内的孤立白洞）。
 * 两个门限在 search.c 里定义（个数口径，原文是 255*5 / 255*2）。
 * ★ 原文边算边写会级联，本实现读三行影子缓冲里的原图值，见 search.c 的说明。
 * ★ 只处理第 1 ~ IMAGE_H-2 行、第 1 ~ IMAGE_W-2 列，最外一圈不动。
 * ★ 8 邻域比 4 邻域狠：1 像素宽的细线（8 邻域里 6 个白）会被整条抹掉，
 *   2 像素宽的才活得下来 —— 上车先看一眼边线还剩多粗。 */
void binary_img_Filter(uint8 img[IMAGE_H][IMAGE_W]);
/* 固定行找起点；NORMAL 双起点缺失由 search_neighborhood() 向上恢复真实边线。 */
void find_start_point(uint8 (*binary_img)[IMAGE_W]);
void search_neighborhood(void);
void clear_find_point(void);

/* 中线偏差（188 口径像素，正 = 中线偏右）：前瞻行（菜单 devrow 现算的那一行，
 * 见上面"偏差计算：前瞻行 → 循线起始行"）到循线起始行 SEARCH_START_ROW(103) 逐行
 * 「中线 - 屏幕中线」按**三角权重**加权平均（峰在区间正中），除数是权重之和。
 * NORMAL 双起点缺失且原窗口有效行不足3行时移到恢复段；环内取固定40行等权。
 * 行窗和权重统一由 dev_from_midline() 实现。 */
int16 calculate_midline_deviation(void);

/* 十字（CROSS）专用的**唯一**循线函数：最长白列扫线法，扫原图口径的
 * image_use（188x120），只在 TRACK_STATE_CROSS 中使用。
 * 整幅图只找**一条**最长白列，它既是左右边界扫线的公共基准列，也决定搜索截止行；
 * 扫线、行有效性判据、逐行中线、偏差平均全在它一个函数里做完，返回 188 口径、
 * 与 calculate_midline_deviation() 同量纲同符号的偏差（正 = 中线偏右）。
 * 有效行（左右都扫到 且 双边间距 ≤ CROSS_MAX_WIDTH）：边界记进内部边界数组、
 * 中线写进 midline_by_row[]；作废的行（含只有单边的行）先留 -1，再由两条补线规则填上：
 *   A. 内部断口 —— 两个有效行之间的空行按首尾两点直接连线补满；
 *   B. 固定起始行没中线 —— 从最近的那条有效中线连到该行的屏幕中点。
 * 偏差 = 前瞻行（菜单 devrow 现算）→ 循线起始行(103) 逐行「中线 - 屏幕中线」
 *        按三角权重加权平均（含补出来的点，峰在区间正中），除数是权重之和，
 * 与 calculate_midline_deviation() 共用 search.c 里的 dev_from_midline()。
 * 扫线时顺带记下 cross_nearest_double_row（离起始行最近的双边行号，只给屏幕用）。
 * 原实现拆出来的 cross_scan_2p0() / cross_turn_2p0() / cross_fill_midline()
 * 三个函数，以及十字专用的 draw_cross_edges() / draw_cross_start_row()，
 * 已随最长白列法一起删除。 */
int16 cross_follow(void);

/* 把十字的两个标志位（cross_flag / cross_break_flag）一起清 0。
 * ★ track.c 的两个切换点都要调：进 CROSS（NORMAL 分支）和出 CROSS（CROSS 分支）。
 *   两边都清的完整理由写在 search.c 的函数头 —— 简单说就是"进十字要干净初值、
 *   出十字要让读数归零"，漏一边都会出现"刚进路口就被判出去"。
 * ★ 存在的意义：track.c 里另有一个"进十字的拐点标志"（那个 static 已在 2026-09-29
 *   从 cross_flag 改名为 cross_corner_flag），和这里的全局是两个不同的量 ——
 *   在 track.c 里直接写 `cross_flag = 0` 清掉的**不是**这里这个。
 *   所以清这两个一律调本函数，别在别处直接赋值。 */
void cross_reset_flags(void);

/* 画 CROSS 的扫线结果（只读 cross_follow() 留下的边界数组，自己不算）：
 * 红 = 左边界、蓝 = 右边界（都只画有效行，断口就是被路口切断/宽度不正常的地方）、
 * 绿 = 那一条最长白列、
 * 品红 = 离起始行最近的双边行（cross_nearest_double_row 那一行横着画一条线，
 *        横线横跨整个屏幕，比图像区宽，一眼能认出来）。
 * 中线不在这里画 —— 由 draw_center_line() 读 midline_by_row[]
 * 画成黄线（cross_follow() 已经用补线规则连成连续的一条，只有视野之外是空的）。
 * 只在 TRACK_STATE_CROSS 下调用，排在 draw_center_line() 之前。 */
void draw_cross_lines(void);

void draw_edges(void);
void draw_center_line(void);

/* 把**前瞻行**（菜单 devrow 选中的那一行，= dev_servo_row()）在图像区
 * 里画成一条横线（2026-10-11 加）—— 用的颜色是别处没用过的 DEV_ROW_COLOR。
 * 归"屏幕显示"子页的 img 开关管，和别的叠加层一样只画在图像区（0..93 × 0..59）。
 * 颜色 / 行号来源 / 边界细节写在 search.c 的实现处。 */
void draw_dev_row(void);

/* ================================================================
 *  bt_send_boundary — 蓝牙回传「前瞻行以下」的边界点数组（2026-10-13 加）
 * ================================================================
 *  由 trackline() 每帧末尾调一次（**排在屏幕显示那一块之外**）。开关是菜单
 *  disp 子页的 bt（menu_bt_send()），默认关 —— 关着一个字节都不发。
 *
 *  发什么：L_edge[] / R_edge[] 里 **row ≥ 前瞻行**（dev_servo_row()，菜单 devrow
 *  现算的那一行）的点 —— 也就是"离车更近的那一段"。前瞻行以上的远端边线不发。
 *  每侧最多 BT_SEND_MAX_PTS 个（超了截断，帧头里的个数是**实际发出去的**）。
 *  线上格式（一帧三行、每行 '\n' 结尾，点与点之间一个空格）：
 *      F <nL> <nR>\n         帧头 = 本帧左/右各发了几个点（就是下面两行的点数）
 *      L <row>,<col> ...\n   左边界点
 *      R <row>,<col> ...\n   右边界点
 *  端口：UART2，TX P10_5 / RX P10_6，115200（初始化在 system.c 的 all_init()）。
 *
 *  ★ **阻塞发送**：uart_write_buffer() 写满 8 字节 TX FIFO 后就等硬件发完，
 *    115200 下约 87us/字节 —— 所以别开着它跑车（见 menu.h 的"蓝牙边界点回传"）。
 *  ★ CROSS 下直接返回：那时八邻域没跑，L_edge / R_edge 是上一帧 NORMAL 的残值，
 *    发出去就是过期数据。 */
void bt_send_boundary(void);

/* ================================================================
 *  bt_send_debug — 蓝牙回传「偏差 / 状态 / PD 输出」（2026-10-14 加）
 * ================================================================
 *  由 cpu0_main.c 每帧调一次（**排在 diff_turn_control() 之后** —— pd_out 要
 *  那一刻才算出来）。开关是菜单 disp 子页的 btdbg（menu_bt_debug()），默认关。
 *
 *  线上格式（一帧一行、'\n' 结尾、字段间一个空格）：
 *      D <deviation> <STATE> <pd_out>\n      例：D -37 L-RING 12
 *  三个字段的含义（deviation / 状态名 / PD 输出）写在 search.c 的实现处。
 *  端口：UART2，TX P10_5 / RX P10_6，115200（和 bt_send_boundary() 同一路）。
 *  ★ **阻塞发送**，别开着它跑车（同 bt_send_boundary()）。 */
void bt_send_debug(int16 deviation, const char *state, int16 pd_out);

#endif /* CODE_SEARCH_H_ 头文件保护结束 */
