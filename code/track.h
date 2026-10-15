/*
 * track.h
 *
 *  环岛（圆环）状态机 — 完全重写版
 *
 *  核心改进：
 *  1. 置信度累加器替代固定帧数超时 — 抗干扰能力大幅提升
 *  2. 几何验证确保状态转换可靠 — 利用赛道宽度、边界位置、趋势等多维特征
 *  3. 分阶段搜索策略 — 每个阶段只搜索可靠的边界
 *  4. 环岛内中线 — 基于可见边界 + 逐行标定赛道宽度推算，车体保持在环道中线上
 *  5. 平滑退环 — 偏差锁存 + 渐进恢复
 *
 *  创建日期：2026年6月6日
 *  作者：22726
 *  重写日期：2026年6月24日
 */

#ifndef CODE_TRACK_H_
#define CODE_TRACK_H_

#include "zf_common_headfile.h"
#include "search.h"

/* ================================================================
 *  环岛参数配置
 * ================================================================ */

/* ================================================================
 *  环岛偏置 —— 6 条（按阶段分），**左右环岛共用一套**，方向在代码里给正负
 * ================================================================
 *  ★ 2026-09-26 起这些偏置不再是写死的宏，而是 6 个**运行时的变量**
 *    （声明在本节末尾，定义在 track.c），菜单的 ring 子页逐条改、存 DFLASH
 *    （见 code/menu.h）—— 上车调环岛不用再改代码重编。
 *
 *  ★ 分法是**按阶段**（入口检测 / 回升 / 环内 / 出环确认 / 环内循左线模式 /
 *    环内循左线且丢左边界），不是按左右：左右环岛共用同一套值，
 *    正负号写在 track.c 第 6 步那个 switch
 *    里（左环岛取负 = 左偏，右环岛取正 = 右偏）—— 和改菜单之前一样。
 *    所以菜单里填的永远是"偏多少"（幅值，非负），不是"往哪偏"。
 *
 *    菜单名   管哪些状态（= 屏幕 "state:" 那行的名字）            方向      默认
 *    detect   L_DET（右偏）                                      左+ 右-     28
 *             R_DET（左偏）
 *    rise     L-RING（左偏）                                     左- 右+      9
 *             R-RING（右偏）
 *    in       L_in（左偏）                                       左- 右+      9
 *             R_in（右偏）
 *    found    LFOUND（右偏）                                     左+         28
 *             —— 右边那个（EXIT_RIGHT_FOUND）本来就没有偏置，一直是 0
 *    inif     L_in 且 left_follow_mode 置位 —— 推翻 in，额外左偏   左偏        15
 *    inlost   L_in + left_follow_mode 且**本帧没找到左边界**——
 *             在 inif 那条上**再减**一条（追加量，不是替换）          左偏         0
 *    riselst  L-RING 且**本帧没找到左边界**——
 *             在 rise 那条上**再减**一条（追加量，不是替换）          左偏         0
 *
 *  ★ 上表"默认"那一列的值**不在本文件里**：它们是菜单那边的
 *    MENU_RING_*_DEFAULT（menu.h），上电由 menu_init() 写进这 7 个变量。
 *    值 = 改菜单之前**实际生效**的值，逐帧行为一个字没变：
 *      detect 28 / rise 9 / in 9 / found 28 / inif 15 / inlost 0 / riselst 0
 *    前四个就是原来那两个宏的值（RING_ENTRY_BIAS_DETECT 28 —— 入口检测和
 *    出环确认当时共用的就是它；RING_FOLLOW_BIAS 9 —— 回升和环内共用的就是它），
 *    现在按阶段拆开、各自可调；inif 的 15 原来是写死在 track.c 里的 -15
 *    （left_follow_mode 那一支），现在也拿出来当一条能调的。
 *    ★ inlost 是 2026-09-27 新加的：循左线模式下左边界丢了的时候再往下压一点
 *      （车此时循的是补线推出来的假中线，容易来回摆）。默认 **0** = 不调它时
 *      逐帧行为和加它之前一字不差 —— 上车标定再往上加，见 track.c 第 6 步
 *      LEFT_INSIDE 那一支的解释。
 *    ★ riselst 是 2026-10-05 新加的，是 inlost 在**入口回升阶段**的对应物：
 *      ENTRY_LEFT_RISE 本来也"以左边界为唯一依据"（第 4 步走 SEARCH_MODE_LEFT），
 *      左边界一丢，中线就成了补线推出来的假中线、甚至整段没有中线（偏差回 0）。
 *      ★ 它配套改了一处状态机：ENTRY_LEFT_RISE 丢左边界**不再立刻退回
 *        ENTRY_LEFT_DETECT**（原来那一支会把状态改成 DETECT，第 6 步加的是
 *        +detect 的**右偏** —— 车在环道里左线一丢就往右打）。现在丢线留在
 *        RISE、由这条 -riselst 往里压，等左边界回来；一直不回来还有
 *        state_frame_cnt > 210 的超时兜底（回 NORMAL）。见 track.c 第 3 步
 *        ENTRY_LEFT_RISE 和第 6 步同一状态那两支。
 *      ★ 默认 **0**（和 inlost 一样是纯追加量）。但注意：**默认 0 ≠ 行为不变** ——
 *        状态机那一改本身就换了行为（丢线时原来加 +detect、现在加 -rise）。
 *        这一条只是在此之上再加一段可调的量。
 *
 *  ★ 幅值定多大（原 RING_FOLLOW_BIAS 那段标定经验，留着别丢）：
 *      0  = 车体走环道中线（循左线时中线由左边界和该行标定宽度推算）
 *      >0 = 额外往内圈贴，数值越大越贴内边界
 *    原实现固定按 -inside_dyn_bias（8~25 像素）左偏，而差速 kp=15 时
 *    25 像素 ≈ 375 的差速（满舵 800 的 47%），车体会被一直压在内圈一侧、
 *    明显不在环道中线上。所以"贴内圈"要节制：要保边界可见给 5~10 就够。
 *    差速出力 = kp × 偏置（kp 默认 30，见 menu.h）—— 一个像素就是 30 PWM，
 *    二十几个像素基本就是靠偏置在打舵，正常标定用不到那么大。
 *    ★ 偏置只走 **P 项**：它折进 deviation 之后被 kp 按上面的关系换成差速，
 *      但不进 D 项（kd 微分的是纯相机偏差，2026-10-13 起，见 deviation_bias）——
 *      所以调偏置时别指望它带来"提前回打"的效果。
 *
 *  ★ 菜单是**直接改这 7 个变量**（不像 kp/kd 那样退出时才写进结构体）：
 *    菜单期间车是停的、trackline() 整段不跑，"当场生效"和"退出时生效"
 *    没有区别，省掉一层拷贝。上电时 menu_init() 会用 DFLASH 里存过的值
 *    覆盖它们。
 *
 *  ★ 2026-09-27 起菜单的 ring 子页还多了两条**环岛那套 PD**（rkp / rkd，调的是
 *    diff_turn 的 kp_ring / kd_ring）—— 它们和这里 7 条偏置是两回事：
 *    偏置是"往哪边多走几像素"，PD 是"这个偏差换算成多少差速"。哪几个状态用
 *    环岛那套 PD，判据就是本文件下面那个 track_in_ring（和这些偏置**同一处**
 *    列举，见它自己的说明）。
 * ================================================================ */
/* 7 个偏置本体（定义在 track.c；菜单那张调参表直接指向它们）。
 * ★ **初值不由 track.c 给**：这 7 个变量定义时不写初值，上电全靠 menu_init()
 *   填 —— 先由 menu_load_defaults() 把菜单里的默认值（menu.h 的
 *   MENU_RING_*_DEFAULT）写进来，再由 menu_flash_load() 用 DFLASH 里存过的值
 *   覆盖（没存过 / 哪一项不合法就留默认值）。menu_init() 在 cpu0_main.c 里、
 *   排在主循环之前，而 trackline() 只可能在主循环里跑 —— 不存在"还没初始化
 *   就被读"的窗口。★ 别在这里、也别在本文件里再补一份默认值：默认值只有
 *   menu.h 那一处，两处写同一组数就是下一个"改了一边忘了另一边"。
 * ★ 类型是 float 而不是 int16：菜单的表（menu.c 的 menu_items[]）统一用
 *   float* 指过来，改值、限幅、显示都不用再做类型转换。进偏差时在 track.c
 *   里一次性取整 —— 值是整数、步长是 1，取整没有精度损失。 */
extern float ring_bias_detect;         /* detect 入口检测（L_DET / R_DET） */
extern float ring_bias_rise;           /* rise   回升阶段（L-RING / R-RING） */
extern float ring_bias_in;             /* in     环内（L_in / R_in） */
extern float ring_bias_found;          /* found  出环确认（LFOUND） */
extern float ring_bias_inif;           /* inif   L_in + left_follow_mode */
extern float ring_bias_inlost;         /* inlost L_in + left_follow_mode 且左边界丢了
                                        *        —— 在 inif 上再减的追加量 */
extern float ring_bias_riselost;       /* riselst L-RING 且左边界丢了
                                        *        —— 在 rise 上再减的追加量 */
extern uint8 right_lost_flag;
extern uint8 left_lost_flag;
/* 几何检测阈值 */
#define RING_RIGHT_STABLE_THRESH    0     // 右边界稳定阈值（像素）
#define RING_WIDTH_EXPAND_MIN       0     // 最小扩宽量（像素）
#define RING_PEAK_FALL_THRESH       0     // 左边界从峰值回落阈值（像素）
#define RING_EXIT_WIDTH_RESTORE     0     // 出环时宽度恢复判断阈值

/* 入环宽度判据（像素）—— ENTRY_LEFT_DETECT → ENTRY_LEFT_RISE 的第二道门限。
 *
 * ★ 2026-09-28 起它**不是宏**，而是运行时的变量 ring_entry_gap_max（菜单 ring 子页
 *   的 gap，按一次改 1），上车标定不用再改代码重编。默认值 =
 *   menu.h 的 MENU_RING_ENTRY_GAP_DEFAULT(124) = 改菜单之前那个宏的值，所以
 *   不调它时逐帧行为与以前一字不差。变量本体在 track.c，初值由 menu_init() 填
 *   （先写默认值、再由 DFLASH 里存过的值覆盖），和环岛偏置 / devfilt 同一套规矩。
 *
 * 左边界"消失过又重新出现"只说明车头压到了口子上，还不能确定是环岛还是别的
 * 什么把边线切断了。这里再实时量一次**起始行**（离车最近那行，SEARCH_START_ROW
 * = 103）上左右边界的间距，小于这个值才放行进 ENTRY_LEFT_RISE 循左线。
 *
 *   130 = 2 × 固定半宽 TRACK_HALF_WIDTH(65) 是正常赛道全宽；
 *   124 = 比标准窄 6 像素（车头底下那段赛道被人为收窄了）。
 *
 * ★ 标定（默认 124 是按固定半宽推出来的，上车要实测）：进环岛那一刻看屏幕量
 *   一下起始行的左右边界间距（draw_edges() 画的红/蓝点），或者把菜单里这条
 *   调大到 128/129 看会不会提前误入环。
 * ★ 量不到双边（该行任一侧是 -1）时判据不成立，车继续留在 DETECT 等 ——
 *   这个值不宜收得太紧，否则丢线帧一多就进不去 RISE。
 * ★ 两端都是"功能关掉"的值，别当正常档位用：
 *     调到 0      → 判据恒不成立（起始行间距不可能 < 0），**永远进不了环**，
 *                   车会在 DETECT 里等满 RING_TIMEOUT_DETECT 帧再退回 NORMAL；
 *     调到 ≥ 130  → 等于"只要左边界丢过就进环"（正常赛道全宽 130 也小于它），
 *                   正常跑时的丢线帧就会把车判进环岛，必然误入。 */
extern float ring_entry_gap_max;

/* 量宽度时从起始行往上找的行数上限（行）。
 *
 * ★ 不能死认 SEARCH_START_ROW 那一行：八邻域的点表被 filter_lines() 的
 *   3 点滑动平均过一遍（row 也一起平均），**最下面那个点**（原始行号正好
 *   103）只有两个邻居，(103+102)/2 = 102.5 → 截断成 102，一行一个点，
 *   于是 left_line[103] / right_line[103] 永远是 -1，判据恒不成立。
 *   往上找一行（102）就够；留 4 行是给丢线帧一点余量。
 * ★ 上限不能大：画面越高透视越窄，跑到 90 行去量就变成"远处的赛道宽度"，
 *   和 ring_entry_gap_max（默认 124）的标定口径完全对不上。 */
#define RING_ENTRY_GAP_ROW_SPAN     4

/* ================================================================
 *  补线宽度 —— 环岛按阶段取，普通循迹固定值
 * ================================================================
 *  （NORMAL / CROSS 的）补线和中线单边回退，以及环岛各阶段的补线，都从
 *  track.c 的 track_width_for_row() 取全宽 —— 全工程就这一个取宽度的口。
 *
 *  ★ 2026-10-14 起按环岛阶段取（选表 / 取值在 track_width_for_row()）：
 *    · detect（ENTRY_*_DETECT）/ found（EXIT_*_FOUND）—— 查 ring_track_width
 *      逐行标定表，覆盖 45~102 行（表由蓝牙样本的右边界列减左边界列得到；
 *      未采样行沿用最近端点的宽度，远端 49、近端 121，不是实测值）；
 *    · rise（ENTRY_*_RISE）/ in（*_INSIDE）—— **固定半宽 75**，全宽 150
 *      （track.c 的 RING_RISE_IN_HALF_WIDTH），不再逐行查表 —— 和参考工程 /
 *      2.0 改逐行表之前的旧口径一致。in_track_width 那张表因此暂时空着，
 *      定义还在 track.c，以后要改回来接上即可。
 *
 *  NORMAL / CROSS 仍用 2 * half_track_width（= TRACK_HALF_WIDTH 60）的固定全宽。
 *  环内只有一条边界可信，所以用预先标定 / 固定的宽度，不在环内实时估计。
 *
 *  ★ 哪些状态真的补线（fill_missing_bound 的 switch，2026-10-14 起）：
 *    ENTRY_*_DETECT / ENTRY_*_RISE / *_INSIDE / **EXIT_*_FOUND** 都补 ——
 *    出口确认那两个状态以前不补，2026-10-14 起按循线侧补出缺失的那一侧，
 *    再用真边界 + 补出的边界取中点算中线（退出机制不受影响，见 track.c 的实现处）。
 *    NORMAL / CROSS 不补。 */

/* 置信度阈值 */
#define RING_CONF_ENTRY             3     // 入口确认帧数
#define RING_CONF_RISE_PEAK         4     // 峰值确认帧数
#define RING_CONF_PEAK_INSIDE       3     // 入环确认帧数
#define RING_CONF_EXIT_RIGHT        2     // 出环右边界确认帧数
#define RING_CONF_EXIT_DONE         5     // 出环完成确认帧数
/* RING_CONF_CROSS_EXIT 已删除（2026-09-19，随十字退出机制一起走的） */

/* ENTRY_LEFT_DETECT 逃生口之一：右边界"真的丢了"的确认帧数（2026-09-26 加）。
 *
 * 走的是 track.c 里现成的 confidence_add() 累加器（丢一帧 +1、好一帧 -1），
 * 所以这里给的是"连续丢失的帧数"，单帧抖动（丢一帧马上又回来）不会触发。
 * 为什么不能用裸的 !right_ok：进环岛时右边界是一条连续直线，但在环岛口那几帧
 * 它本来就会抖一下（紧跟其后的 ENTRY_LEFT_RISE 阶段就靠"右边界丢了又回来"
 * 才切进 LEFT_INSIDE）—— 裸判据会把车在环岛口提前踢回 NORMAL，反而进不了环。
 * 5 帧是不抖动的下限，一般不用动；要动的话往上加。 */
#define RING_CONF_DETECT_RIGHT_LOST 5     // 入口检测里右边界持续丢失的确认帧数

/* ================================================================
 *  十字判定阈值
 *
 *  判据（见 track.c 的 detect_corner_by_edge() 尾部）：
 *    左右都有拐点                                 -> 十字
 *    单边有拐点，且另一侧的循线点数 <= 此阈值      -> 十字
 *
 *  这里读的 L_edge_count / R_edge_count 是补线之前的真实边界点数。
 *
 *  ⚠ 65 这个值偏高、需要实测标定：八邻域搜索跑 SEARCH_START_ROW(103) 到
 *    Boundary_search_end，一步一个边界点，所以一条完全可见、基本竖直的边界
 *    大约只有 67~70 个点。（点数≈行数：老口径 35 时是 68 行；2026-10-11 起顶端
 *    改成 6，行数涨到约 97 —— 上面的 MAX_EDGE_POINTS(180) 够用，但门限 30/65
 *    这类"按点数"的判据要重新对一眼。）
 *    （2026-09-20 压缩机制删除前后这个量级没变：原来是 29 个处理行 ×
 *    append_*_edge_point() 每行插出的约 2.4 个点，同样是 67~70 —— 门限不用重标。）
 *    取 65 意味着"另一侧只缺 2~5 个点"就算十字，实际会非常容易命中
 *    （正常帧里该侧稍有缺口就会触发）。上车时看屏幕上的 L_edge_count /
 *    R_edge_count 读数再定；参考：现有右环岛入口判据把 30 当作"被切断"。 */
#define CROSS_OTHER_EDGE_MAX        60    // 单边拐点时另一侧循线点数的上限
#define CROSS_OTHER_EDGE_MIN        0    // 单边拐点时另一侧循线点数的上限
/* 超时保护（帧数）
 *
 * ★ 2026-09-26 起真正被代码引用的只有两条：
 *     · RING_TIMEOUT_DETECT —— ENTRY_LEFT_DETECT 的逃生口（track.c，新加的）；
 *     · ENTRY_*_RISE 里那个 210 —— **它不是这里的宏**（track.c 两个 RISE 分支里
 *       写死的，旁边标着"可调：180~250"，要改用把这里改成宏）。
 *   其余几个（RISE / PEAK / INSIDE / EXIT_WAIT / EXIT_FOUND）目前**一处都没引用**：
 *   LEFT_INSIDE / RIGHT_INSIDE / EXIT_*_FOUND 这些单向下行的状态没有出口，
 *   一旦从半路进去就得靠停车按 F5 的 track_reset() 才出得来。要用就把宏接到
 *   对应 case 的 state_frame_cnt 上（各状态的 state_frame_cnt 每帧都在加）。 */
#define RING_TIMEOUT_DETECT        50     // 入口检测超时
#define RING_TIMEOUT_RISE         200     // 左边界回升超时（未接线，RISE 里用的是写死的 210）
#define RING_TIMEOUT_PEAK          60     // 峰值阶段超时（未接线）
#define RING_TIMEOUT_INSIDE       500     // 环岛内部超时（未接线）
#define RING_TIMEOUT_EXIT_WAIT     50     // 出环等待超时（未接线）
#define RING_TIMEOUT_EXIT_FOUND    50     // 出环确认超时（未接线）
/* RING_TIMEOUT_CROSS 已删除（2026-09-19，随十字退出机制一起走的） */

/* ================================================================
 *  DETECT 入场静默帧数（2026-10-14 加）
 * ================================================================
 *  进 ENTRY_*_DETECT 的头这么多帧**什么都不做、按 NORMAL 循线**，之后才继续
 *  走环岛入口那套流程（实现是 track.c 的 ring_detect_hold_cnt）。
 *
 *  静默期里下面这几样全部按 NORMAL 走（判据统一是 track_in_detect_hold()）：
 *    · 不加环岛偏置（+detect 那条），且 track_in_ring = 0 —— 基速、PD 系数、
 *      偏差时间滤波都自动跟着回正常那一套；
 *    · 第 4 步第二遍搜线用 SEARCH_MODE_MIDDLE，不切成单边模式；
 *    · 不补线、宽度用普通全宽 2 * half_track_width（不查环形标定表）；
 *    · search.c 里 NORMAL 专属的"起点丢边重找"那两条也照走。
 *  名义状态仍是 L_DET / R_DET（屏幕上照旧显示这两个名字）。
 *
 *  ★ **唯一例外**：DETECT → CROSS 的两条判据（循线那一侧出现拐点、循线那一侧
 *    点数 ≤ 30，见 track.c 第 3 步那两支）在静默期里**照常生效** —— 静默只推迟
 *    "继续往环岛流程走"（→ RISE），不推迟"发现这其实是个十字"。
 *  ★ 帧数怎么数：进 DETECT 的**那一帧**就按 NORMAL 走（那一帧的状态机在
 *    NORMAL 分支里，第 4 / 6 步读到的已经是 DETECT，所以它也算在内），
 *    所以 3 = 那一帧 + 之后两帧，第 4 帧起恢复正常流程。
 *  ★ 为什么要它：NORMAL 里那条入场判据（左右拐点）是**单帧**口径，误判时车会
 *    立刻被 +detect 的右偏和单边循线拽一下。静默几帧让车先用正常循线走一小段
 *    再表态 —— 误判就自然滑过去，真环岛也只是晚三帧进流程。
 *  ★ 标定：屏幕上 state 行是 L_DET / R_DET 时，前几帧就是静默期；要改帧数改这个
 *    宏（**0 = 关掉本机制**，回到原来逐帧进流程的行为）。
 * ================================================================ */
#define RING_DETECT_HOLD_FRAMES     2

/* ================================================================
 *  十字重入锁存（帧数）
 * ================================================================
 *  出 CROSS 之后压住这么多帧不许再进 CROSS（track.c 的 cross_reentry_lock）。
 *
 *  为什么需要：CROSS 只有 cross_break_flag 一个出口，而它成立的前提是
 *  "这一趟已经进过路口了" —— cross_follow() 的 cross_flag，靠"某一帧起始行
 *  看不到双边"（车头在路口里）才立得起来。出路口那一下，路口那几个拐点常常
 *  还在画面下半区（detect_corner_by_edge() 只看 IMAGE_H/2 以下的窗口），
 *  下一个 NORMAL 帧拐点判据就把车再拉回 CROSS；可这时车已经在正常赛道上、
 *  起始行永远有双边 → cross_flag 永远立不起来 → cross_break_flag 永远等不到
 *  → **车永久停在 CROSS**。而环岛只能从 NORMAL 进，跟着一起报废。
 *
 *  ★ 标定：出十字时盯着屏幕 state 行，若它又跳回 "CROSS " 且不再出来，
 *    把这个值加大；加得太大只是"紧接着的下一个十字进得晚一点"。
 *    车停下按 F5 放行（track_reset()）会把这个锁存清 0。
 *  ★ 20 帧 @ 50fps ≈ 0.4s：按 2~3m/s 算车已走出 1m 上下，足够路口的拐点
 *    退出画面下半区。 */
#define CROSS_REENTRY_LOCK_FRAMES  20

/* ================================================================
 *  偏差时间滤波（一阶低通 / IIR，2026-09-28 加）
 * ================================================================
 *  NORMAL / CROSS 状态下，trackline() 第 4 步算出来的**裸偏差**会再过一道
 *  一阶低通才交给控制侧（cpu0_main.c 和 diff_turn 读到的都是滤过的值）：
 *
 *      deviation = w × 上一帧（滤波后的） + (1 - w) × 本帧裸值
 *
 *  w 就是菜单 normal 子页的 devfilt —— **上一帧占的比重，单位 %**，默认
 *  MENU_DEV_FILTER_LAST_DEFAULT = 70，也就是 0.7 × last + 0.3 × current。
 *  作用：压住单帧抖动（边界点偶发跳一行、补线在中线附近来回挑、丢线帧兜底
 *  换了一条线），kd 不再去微分那一堆假的变化量 —— 直线段不再小幅来回摆。
 *  代价：滤波后的值总慢本帧一点，真实拐弯的响应也跟着慢一点点（嫌车发钝就
 *  把菜单里这条往小调，别去改 track.c 第 6.5 步的结构）。
 *
 *  ★ **只作用在非环岛状态**（NORMAL / CROSS），判据是 track_in_ring（见它自己
 *    的说明）：环岛那几个状态的偏差由补线推算，加滞后只会把入环 / 环内的时机
 *    整体往后挪，而那几个时机是现场一条条标出来的。十字是直路，滤了只有好处。
 *  ★ 实现和逐帧细节在 track.c 的 trackline() 第 6.5 步（编号不是笔误：它物理
 *    上要排在第 6 步之后，因为判据要读第 6 步刚算好的 track_in_ring）。
 *  ★ 参数本体是 track.c 的 dev_filter_last_pct，**初值不由 track.c 给** ——
 *    上电由 menu_init() 用菜单默认值（menu.h 的 MENU_DEV_FILTER_LAST_DEFAULT）
 *    填、再被 DFLASH 里存过的值覆盖，和环岛偏置同一套规矩。
 *  ★ 与此有关的历史：原先那一版**按状态切换**的一阶低通系数（DEV_FILTER_*）
 *    和"入弯突变快速响应"（DEV_FAST_STEP / DEV_FILTER_*_FAST）都已删除。
 *    现在只有这一条全局的、按"环岛 / 非环岛"两分。 */

/* 偏差时间滤波的系数（上一帧占比，单位 %）。定义在 track.c；菜单 normal 子页的
 * devfilt 那一行直接指向它，存 DFLASH 槽 15（见 menu.c 那组 MENU_SLOT_*）。
 * 范围 0 ~ 95、**步长 5**（MENU_STEP_DEV_FILTER）、默认 70 —— 0 = 不滤波，
 * 95 = 几乎不动（100 是禁用值，本帧权值为 0 会让偏差永远停在第一帧的数上，
 * 所以上限卡在 95，见 track.c）。 */
extern float dev_filter_last_pct;

/* ================================================================
 *  拐点检测参数
 *
 *  唯一的实现是 track.c 里的 detect_corner_by_edge()。
 *  在图像下半区沿边界滑动窗口，使用点 i -> 点 i+STEP 与
 *  点 i+STEP -> 点 i+2*STEP 两段向量的象限区分环岛和十字拐点。
 * ================================================================ */
#define CORNER_VECTOR_STEP       3
#define CORNER_VECTOR_MIN_PTS    0

/* ================================================================
 *  状态枚举（保持兼容）
 * ================================================================ */
typedef enum
{
    TRACK_STATE_NORMAL,              // 正常循迹
    TRACK_STATE_ENTRY_LEFT_DETECT,   // 检测到环岛入口（左边界丢失，右边界稳定）
    TRACK_STATE_ENTRY_RIGHT_DETECT,  // 检测到环岛入口（左边界丢失，右边界稳定）
    TRACK_STATE_ENTRY_LEFT_RISE,     // 左边界回升/外扩阶段
    TRACK_STATE_ENTRY_RIGHT_RISE,    // 右边界回升/外扩阶段
    TRACK_STATE_LEFT_INSIDE,         // 环岛内部
    TRACK_STATE_RIGHT_INSIDE,        // 环岛内部
    TRACK_STATE_EXIT_RIGHT_FOUND,    // 出环右边界已找到
    TRACK_STATE_EXIT_LEFT_FOUND,     // 出环左边界已找到
    TRACK_STATE_CROSS                // 十字路口直通状态
} TrackState_t;

/* ================================================================
 *  外部变量
 * ================================================================ */
extern int16 deviation;          /* 中线偏差（188 口径，正 = 中线偏右），**含环岛偏置**
                                  * （2026-10-12 起偏置折进它）。它喂 PD 的 P 项（裸值）、
                                  *   也喂 cpu0_main.c 的基速门限和后轮差速判据。
                                  * ★ **D 项（kd）用的不是它本身**：控制侧会把下面那份
                                  *   deviation_bias 减掉，kd 微分的是纯相机偏差
                                  *   （2026-10-13 起，见 control.c 的 diff_turn_get_diff）。
                                  * ★ NORMAL / CROSS 下它是**滤过**的（见下面"偏差时间
                                  *   滤波"），环岛状态是裸值 —— 口径混着，别当原始测量用。 */

/* 本帧原始偏置分量：NORMAL / CROSS为0，环岛按阶段取值。
 * D项使用 deviation - deviation_bias；NORMAL / CROSS切换当帧不滤波，
 * 并将D项历史对齐到当前值，只消除该帧因换算法产生的假差分。 */
extern int16 deviation_bias;

/* 本帧 rise / in 的方向钳位（trackline() 第 6.2 步）落在哪个环岛方向：
 *   +1 = 右环岛（本帧偏差被置 0，不许往左打）；
 *   -1 = 左环岛（被置 0，不许往右打）；
 *    0 = 本帧没钳位（正常情况，也是上电初值）。
 *
 * ★ 控制侧（control.c 的 diff_turn_get_diff）用它挡掉"置 0 之后 D 项自己顶出来的
 *   那一记反向打舵"：置 0 只让 P 项读到 0，D 项微分的 dev_pure 却会因为钳位
 *   变成常量而跳一下。详见 track.c 那颗变量的注释。
 * ★ 只在钳位那一帧非 0；每帧第 6.2 步先清 0 再判。CPU0 内部量，不跨核。 */
extern int8 dev_clamp_dir;
/* 起始行（离车最近那行，SEARCH_START_ROW = 103）上左右边界的**实时**间距
 * （像素；-1 = 该行取不到双边）。每帧在 trackline() 第 2 步、**补线之前**
 * 由 start_row_gap() 量出来，既喂入环判据（ring_entry_gap_max），也上屏幕
 * （cpu0_main.c 第 64 行）供现场标定。
 * 只读真实扫到的边界，不参与补线、不影响中线/偏差 —— 全工程唯一还把"宽度"
 * 当实时量来看的地方（half_track_width 那个 65 仍然是固定常量）。
 * ★ 双核后它是**跨核变量**：由 CPU1 在 phase1 里写（start_row_gap()），
 *   由 CPU0 的状态机（入环判据）和屏幕读。所以类型改成 vint16（volatile）。 */
extern vint16 start_row_width;

/* ================================================================
 *  track_in_ring — 本帧是不是环岛状态（2026-09-27 加）
 * ================================================================
 *    1 = 本帧是环岛状态（L_DET/R_DET、L-RING/R-RING、L_in/R_in、出环确认）
 *    0 = NORMAL / CROSS
 *
 *  ★ **消费方现在有三处**：
 *      1) diff-turn.c 的 diff_turn_get_diff() —— 选哪套 PD 系数和限幅
 *         （1 → kp_ring / kd_ring / max_diff_ring，菜单 ring 子页
 *         rkp / rkd / rmdiff；0 → kp / kd / max_diff）。
 *      2) cpu0_main.c 的基速那一段 —— 1 就直接取**环岛基速 rspd**（菜单 ring
 *         子页；不看偏差、不走 speed / spd_big 那条斜坡），0 才走那条斜坡。
 *         ★ 这一条 2026-09-27 曾取消过（当时改成"环岛内外同一条曲线"），
 *           2026-10-01 按"单独一条可调基速"加回来 —— 别再把它当成"说好了
 *           基速不看 track_in_ring"的违规。
 *      3) search.c 的 dev_from_midline()（2026-10-13 加的第三个消费方）—— 挑
 *         偏差**取段**：1 → 固定「起始行 → 上方 40 行、逐行等权」，0 → 菜单 devrow
 *         + 三角权重（见 search.h 的"偏差计算：环岛取段"）。
 *         ★ 它读的是**上一帧**的 track_in_ring（偏差在 trackline() 第 4 步算、
 *           这一位在第 6 步才更新），所以入环 / 出环各有一帧按另一套取段。
 *    ★ 注意前两个消费方都**不吃偏差滤波那一套**（track_in_ring = 1 时不滤，
 *      见上面"偏差时间滤波"），而基速这一路在环岛里干脆不看偏差。
 *    这位的语义就是"这一帧在环岛上"；以后再加"环岛里要用环岛那一套 XX"也用它，
 *    别自己再判一次 track_state。
 *
 *  ★ **哪些状态算环岛只有一处列表**：就是 trackline() 第 6 步那个"按状态给偏置"
 *    的 switch —— 它本来就逐条列举环岛状态、default 正好是 NORMAL / CROSS。
 *    这一位就是在那里顺手定的（进 switch 前置 1，default 那支置 0），
 *    另加一个 case 给 EXIT_RIGHT_FOUND（它没有偏置、但仍是环岛状态）。
 *    所以别在别处再抄一份状态名单，两处对不上就是"改了环岛定义只改了一边"。
 *  ★ 2026-10-14 加：**DETECT 那两个 case 还要看入场静默期** —— 静默期里它们也
 *    显式置 0（判据 track_in_detect_hold()，见上面 RING_DETECT_HOLD_FRAMES）。
 *    那几帧是 NORMAL 循线，基速 / PD / 偏差滤波都得按非环岛那一套。
 *
 *  ★ 上电初值 0（正常那套）：第一帧 trackline() 之前车还没动，用哪套都无所谓，
 *    但**必须有确定的值**，不能让它在第一帧随机决定用哪套。
 *  ★ 停车期间（trackline() 整段不跑）它冻在停车那一刻的值上；放行时
 *    track_reset() 会把它清 0，和别的跨状态变量一起回到"刚上电"。 */
extern uint8 track_in_ring;

extern uint8 binary_img[MT9V03X_H][MT9V03X_W];
/* ★ 双核：这几个都是**跨核**的，类型见各自的注释。
 *   track_state    —— CPU0 状态机写，CPU1 的 fill_missing_bound() 读；
 *   left_ok/right_ok —— CPU1 的 phase1 写，CPU0 状态机读；
 *   left_follow_mode —— CPU0 状态机写，CPU1 的 fill_missing_bound() 读。
 *   binary_img 本身**不加 volatile**：它在紧循环里逐像素访问，加了会把每个像素
 *   变成一次内存读。它靠核间协议的严格一问一答保护（同一时刻只有一方在碰它）。 */
extern volatile TrackState_t track_state;
extern vuint8 left_ok;
extern vuint8 right_ok;
extern vuint8 left_follow_mode;

/* ================================================================
 *  双核分工与核间协议（2026-09-29）
 * ================================================================
 *  谁跑在哪：
 *    CPU1 —— 全部基础图像运算：二值化 + 两遍八邻域搜线 + 两遍拐点检测。
 *    CPU0 —— 显示、菜单、环岛状态机、偏差 / 环岛偏置 / 时间滤波、电机控制。
 *
 *    为什么值得这么分（不只是"分工好看"）：
 *    LSL 里 LCF_DEFAULT_HOST = LCF_CPU1，而 code 目录中的 C 文件都没有 #pragma section，
 *    所以 binary_img / mt9v03x_image / L_edge / R_edge / midline_by_row 这些
 *    大缓冲区**本来就在 CPU1 的 dsram1 里**（见 Debug 目录中的 map 文件）。改之前是 CPU0
 *    在跨 SRI 总线访问它们，每帧几十万次；改之后这些访问变成 CPU1 的核内本地
 *    访问。这是这个改动的**主要收益**。
 *
 *    但要如实知道：两核是**串行接力，不是并行**。trackline() 的帧内数据依赖是
 *    「二值化→第一遍搜线→拐点#1→【状态机】→第二遍搜线→拐点#2→偏差→显示」，
 *    第二遍搜线的 search_mode 由状态机决定 —— 所以两次搜索被状态机劈开，
 *    每帧必须一问一答两次。CPU1 干活时 CPU0 在等，反之亦然，总耗时 ≈ 两者相加。
 *    没有双缓冲、不排帧、不引入额外帧延迟（两核永远处理同一帧）。
 * ================================================================ */

/* ★ 调试/分步验证开关，**平时必须是 1**。
 *
 *   0 = 两个 phase 都留在 CPU0 本机执行（CPU1 只是空转）——
 *       行为与单核一字不差，用来单独验证"把 trackline() 拆成两段"这个
 *       纯机械重构有没有改坏东西。**先编 0 跑一遍，再改成 1。**
 *   1 = 正常双核：phase1/phase2 由 CPU1 执行。
 *
 *   注意它不是"运行时兜底"：它是编译期的，不会在 CPU1 挂掉时自动降级。
 *   按需求，运行时 CPU0 对 CPU1 是**无条件死等**，没有超时保护。 */
#define TRACK_CPU1_ENABLE           1

#define IPC_CMD_PHASE1              1u      /* CPU0→CPU1：二值化 + 第一遍搜线 + 拐点#1 */
#define IPC_CMD_PHASE2              2u      /* CPU0→CPU1：第二遍搜线 + 拐点#2 */
#define IPC_SEARCH_NONE             0xFFu   /* PHASE2 的空操作哨兵（CROSS 帧用；
                                             * 仍然照发，保持"一问一答"恒等式） */

/* 核间协议寄存器。定义在 track.c（那里没有 #pragma section，
 * 所以落在 .bss → dsram1，和已被证明可跨核的 cpu_init_finish 同类）。
 *
 * ★ 全部 volatile：两个核都读写，而拆分之后两个 half 落在**同一个编译单元**
 *   里，编译器有能力把共享量缓存在寄存器里跨过自旋 —— 这是新引入的真风险
 *   （改之前 cpu0_main.c 是跨不可内联的调用去读 L_edge_count 的，缓存不了）。
 * ★ 发布顺序：先写载荷 → __dsync() → **最后**写序号。序号是唯一的事件。
 *   32 位单字读写是原子的，不会撕裂；而 ack_seq 用 == 比对单调递增的号，
 *   重复的、过期的 ack 永远不会被误认成当前这一条。 */
typedef struct
{
    volatile uint32 req_seq;        /* CPU0→CPU1：命令序号，单调递增 1,2,3,… */
    volatile uint8  req_cmd;        /* CPU0→CPU1：IPC_CMD_PHASE1 / PHASE2 */
    volatile uint8  req_mode;       /* CPU0→CPU1：PHASE2 用的 search_mode */
    volatile uint32 ack_seq;        /* CPU1→CPU0：刚做完的命令序号 */
    volatile uint8  ack_cmd;        /* CPU1→CPU0：刚做完的命令 */

    /* ---- 以下只给屏幕看，不参与任何逻辑 ---- */
    volatile uint8  cpu1_up;        /* CPU1 已就绪（进服务循环之前置 1） */
    volatile uint32 cpu1_ticks;     /* CPU1 自旋心跳：用来分辨"CPU1 慢"和"CPU1 死" */
    volatile uint32 phase1_cnt;     /* CPU1 做完的 phase1 次数 */
    volatile uint32 phase2_cnt;     /* CPU1 做完的 phase2 次数 */
    volatile uint32 err_seq;        /* CPU1：收到的序号不连续次数（应为 0） */
} ipc_t;

extern ipc_t ipc;

/* ================================================================
 *  函数声明
 * ================================================================ */
void trackline(void);
const char* get_track_state_name(void);
/* 当前状态的赛道全宽（像素）：环岛按行查表，NORMAL / CROSS 用固定宽度。 */
int16 track_width_for_row(int16 row);

/* 本帧是不是在 DETECT 的入场静默期里（头 RING_DETECT_HOLD_FRAMES 帧按 NORMAL
 * 循线，见那个宏那一节；实现是 track.c 的 ring_detect_hold_cnt）。
 * ★ 这是"静默期里 DETECT 当 NORMAL 用"的**唯一**判据，track.c 和 search.c 里
 *   凡是区分 NORMAL / DETECT 的循线分支都问它。状态机**不**拿它当"状态是不是
 *   NORMAL"用 —— 静默期里 track_state 就是 ENTRY_*_DETECT（屏幕上也要显示它）。 */
uint8 track_in_detect_hold(void);

/* CPU1 的核间服务循环 —— 由 user/cpu1_main.c 的 core1_main() 调用，正常情况不返回。
 * ★ 只能在 CPU1 上调用；在 CPU0 上调它会和主循环抢同一批共享变量。 */
void track_cpu1_service(void);

/* 把循线状态机拉回 NORMAL（正常循迹）。
 * cpu0_main.c 在「已停车 + 按下 F5 放行」那一支里调一次，紧挨着
 * stop.h 的 stop_release()。
 *
 * ★ 为什么放行必须调它：停车期间 cpu0_main.c 整段跳过 trackline()，
 *   track_state 冻在停车那一刻的值上。而 CROSS 只剩 cross_break_flag 一个出口、
 *   环岛那几个状态也是单向下行的 —— 不清的话放行后车会从半路接着走
 *   那条老路（在 CROSS 里就一直出不来）。
 *   清掉 = 回到"刚上电"：NORMAL + 环岛计数器归零（同 reset_ring_state()，
 *   含 left_lost_flag / right_lost_flag）+ 十字重入锁存归零
 *   （CROSS_REENTRY_LOCK_FRAMES）。
 * ★ 只在放行时调。正常跑的时候调它会把正在走的环岛/十字流程打断。 */
void track_reset(void);

/* 唯一的拐点检测函数（结果通过 track.c 内部的 left_fold_flag /
 * right_fold_flag / cross_corner_flag 供状态机使用，必须在补线之前调用） */
void detect_corner_by_edge(void);

#endif /* CODE_TRACK_H_ 头文件保护结束 */


