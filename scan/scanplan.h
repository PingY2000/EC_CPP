/*
 * scan/scanplan.h —— 扫描的纯逻辑: 参数 / 校验 / 网格 / 蛇形点列 / 单位换算 / CSV 格式。
 * 刻意不 include 任何 Qt (只用 std 与 int32_t), 不碰总线也不碰文件 I/O (落盘读盘在
 * scanlog 里), 要能单独编出来验: 坐标算错是静默错 —— 扫描照跑、数据照出, 整片区域偏了。
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace scan {

/* 一个网格点, 三种表示都带着 —— 显示用单位, 下发给驱动器用脉冲, 续扫认索引。 */
struct Point
{
   int     ix = 0;          /* X 网格索引 0..nx-1 */
   int     iy = 0;          /* Y 网格索引 0..ny-1 */
   double  x_unit = 0.0;
   double  y_unit = 0.0;
   int32_t x_pul  = 0;
   int32_t y_pul  = 0;
};

/* 走法 (2026-10-11)。**这是"这一趟怎么走"的唯一定义处** —— 界面那个「扫描方式」下拉、
 * 点列的排法、预览画不画、一轮会不会自己结束, 全从这里推。
 *
 * 前两种是按行走的**几何式**走法 (每步只动一根轴, 时间是常数); 中间两种是随机抽点,
 * 每一步都是一个随机跳, 所以时间估算那一项另算; 最后两种 (2026-10-29) 是由外向内剥矩形环,
 * 每步只动一根轴, 但"段"是直线段而不是行 (见 buildSpiralLegs)。
 * 数值即界面下拉的下标, 也是 ini 与 CSV 表头里记的那个数 —— **别改这几个数**。 */
enum class ScanMode
{
   Serpentine   = 0,   /* 逐行往返 (蛇形, 缺省) */
   SameDir      = 1,   /* 每行同向 */
   RandomOnce   = 2,   /* 随机 (不重复): 整片网格洗成一个随机顺序走一遍, 走完即止 */
   RandomRepeat = 3,   /* 随机 (可重复): 走完一遍再洗一遍接着走, 永远不结束 */
   SpiralCW     = 4,   /* 由外向内 (顺时针): 从左上角沿上边向右起绕 */
   SpiralCCW    = 5,   /* 由外向内 (逆时针): 从右上角沿上边向左起绕 */
};

/* 六个下拉项文案的**唯一来源** (界面循环建项, 自检钉着这几个字) */
constexpr int kScanModeCount = 6;
const char *modeText(ScanMode m);

/* 下标 (界面下拉 / ini 里那个数) → 模式。越界一律回落 Serpentine, 不做别的解释 */
ScanMode modeFromIndex(int i);

/* 两种随机共用的一条: 开扫时要重排点列, 画布上不画预览折线 */
bool modeRandom(ScanMode m);

/* 只有「随机 (可重复)」为真: 这一轮永远到不了 Done, 只有暂停 / 中止能停 */
bool modeEndless(ScanMode m);

/* 两种由外向内 (2026-10-29): 点列按矩形环剥向中心, 段是**直线段**而不是行 */
bool modeSpiral(ScanMode m);

/* 按行走的那两种 (逐行往返 / 每行同向)。**只给「起始方向」那道门用** —— 随机与环形
 * 都不吃 start_positive, 界面在它们下面把这个框灰掉 */
bool modeRow(ScanMode m);

struct Params
{
   double area_x_unit = 27.0;
   double area_y_unit = 27.0;

   /* 每根轴取几个点 (2026-10-27)。**点数是几何的唯一来源**: 分辨率由点数与区域算出
    * (resX / resY), 不再是操作员直接输入的第三个数。两端都取 —— 首尾点正好落在区域边界上,
    * 点数 55 / 区域 27 mm 时分辨率恰为 0.5 mm, 与旧缺省完全一致。 */
   int    nx = 55;
   int    ny = 55;

   double pulses_per_unit = 50000.0;

   uint32_t speed_pul_s        = 20000;   /* 会被 EcatThread 夹在 1000..100000 */
   int      dwell_ms           = 200;     /* 到点稳定后再停这么久才采样 */
   int      settle_ms          = 100;     /* 到位判据要连续成立这么久 */
   /* >1 = 到点后连采几次取平均; 每点多 n 倍读数时间, 不在停留期内 */
   int      samples_per_point  = 1;
   int      meter_timeout_ms   = 2000;
   /* 连续读数那一路的**采样间隔**。2026-09-29 起一个点的值就是"读取时间段里到齐的采样的
    * 平均", 而采样是按这个间隔到齐的 —— 于是它既是"一个点要多久"的时间尺度 (见
    * estimatePerPointMs 与 ScanController::beginReading 的读取预算), 也是扫描节奏本身。
    * **界面那个「间隔」旋钮是它唯一的来源** (scanwindow 的 currentParams), 这里没有第二个
    * 写点 —— 同一个数两份实现正是本文件开头 VEL_MIN/VEL_MAX 那段在防的坑。 */
   int      meter_interval_ms  = 200;

   ScanMode mode          = ScanMode::Serpentine;   /* 这一趟怎么走 (见上面那个 enum) */
   bool     start_positive = true;        /* 第一行的 X 往 +X 还是 -X 走; 只对前两种走法有意义 */

   int32_t  range_pul = 0;                /* 0 = 按区域自动算, 见 autoRangePul() */
};

/* 网格点数的硬上限, 也是一道资源闸: 建网格要 nx*ny 个 Point, 热力图是一张 nx*ny 的 QImage。
 * validate() 报的是它, rebuildPlan() 拦的也是它。 */
constexpr long long kMaxPlanPoints = 200000;

/* 参数栏那四个几何输入框的可设范围 (2026-09-29)。**界面按这四个数 setRange, 判据也按它们判**
 * (见 csvAlignParams) —— 两处各写一份的话, "CSV 里的值设得进面板吗"这件事迟早跟界面对不上。
 *
 * 为什么要有这条判据: QDoubleSpinBox::setValue 会把超范围的值**静默夹进来** (600 变成 500),
 * 于是"照 CSV 对齐"会悄悄对齐成另一个值, 而续扫那边一句"几何不一致"说得人不明不白。 */
constexpr double kGeomAreaMin = 0.1,   kGeomAreaMax = 500.0;     /* mm */
constexpr double kGeomPpuMin  = 100.0, kGeomPpuMax  = 1000000.0; /* pul/mm */

/* 点数输入框的量程 (2026-10-27)。**界面按这两个数 setRange, 判据也按它们判** —— 两处各写
 * 一份的话, "CSV 里的值设得进面板吗"这件事迟早跟界面对不上 (与上面那三个 kGeom* 同一条)。
 *
 * 上限就是总点数上限: 另一根轴至少 2 点, 所以任何一根轴超过 kMaxPlanPoints 时总数必然超限,
 * 不必再有一个更大的轴上限。下限 2 —— 1 点网格没有"分辨率"可言, axisCoordsByCount 也没有
 * 可除的 (n-1)。 */
constexpr int kGeomCountMin = 2;
constexpr int kGeomCountMax = (int)kMaxPlanPoints;
static_assert(kGeomCountMax == 200000, "kGeomCountMax 与 kMaxPlanPoints 必须同步");

/* 派生的分辨率下限 (mm): 再小步长就落到位置噪声底以下 (0.001 mm × 50000 = 50 pul)。 */
constexpr double kGeomResMin = 0.001;

/* Params::meter_interval_ms 的量程。**与 MeterLog::kMinIntervalMs / kMaxIntervalMs 必须
 * 逐字一致** (那一头夹的是连续读数真的用的间隔, 这一头夹的是同一件事的估计与预算)。
 * 本文件刻意不依赖 Qt (见开头 VEL_MIN 那段), 所以只能照抄一份 —— 但这次**钉住了**:
 * scan/selftest.cpp 里有一条 checkEq 比对它与 MeterLog 那两个常量 (VEL_MIN 那两个至今
 * 只有一句注释, 是没钉的)。 */
constexpr int kMeterIntervalMinMs = 20;
constexpr int kMeterIntervalMaxMs = 60000;

/* 连续行进 (2026-10-29, docs/scan_sweep.md §54): 「单点停留」= 0 就自动进入。
 *
 * **入口只此一处** —— 不新增触发方式、不加复选框: 用户定的口径是"把单点时间设为 0 时候自动
 * 触发, 此时每点只采样一次"。随机那两种走法**永远为假**: 它们每一步都是一个随机跳, 没有
 * 直的一段可以连续走, 仍然逐点停 + 取平均。两种环形走法 (2026-10-29) 为真 —— 它们虽然不是
 * 按行走的, 但每段是一条直线, 走法与行模式同一套 (段怎么切见 buildSpiralLegs)。
 *
 * 判据只看 Params, 因为它是"这一趟怎么走"的一部分; 控制器在 armRun 里调一次并**冻结**
 * (运行中改 dwell 不切换走法)。 */
bool onFly(const Params &p);

/* 参数体检 (自洽性)。返回空串 = 通过, 否则是一句给操作员看的中文。不做自动修正。
 *
 * **它只管"这份参数本身立不立得住"** (区域/点数/量程/各项量程)。"这一趟能不能连续走"
 * 那一条 (采样间距 ≤ 格宽) 不在这里 —— 见 continuousRunError 那段。 */
std::string validate(const Params &p);

/* 连续行进的可运行性 (2026-10-29, §54.5)。返回空串 = 这一趟走得起来。
 *
 * **刻意不在 validate() 里** (2026-10-29 从那里搬出来的): validate() 的另外三个调用方
 * 都**不跑扫描** —— 打开 CSV 时对齐几何 (csvAlignParams)、打开 CSV 时读参数
 * (loadResume 里那句 paramsError)、以及存 scan.ini (prefsMergeParams)。把它们也按这条拦,
 * 会出现"参数栏停在 停留 0 + 高速、于是这份 CSV 打不开", 而"打开看一眼"与"跑这一趟"
 * 本来就是两件事 (§52)。
 *
 * 判据只与 Params 有关: 间距 = 速度 × (间隔 + 50) / 1000 / 每单位脉冲, 必须 ≤ 格宽。
 * 行那两种只动 X, 格宽取 resX; 两种环形横边竖边都在走, 取 min(resX, resY) —— 只看 X 会把
 * 竖边上"一格一笔都采不到"放过去。相等放行。`+ 50` 是往返占位, 与 estimatePerPointMs
 * 那一笔同一个口径。 */
std::string continuousRunError(const Params &p);

/* 由点数与区域算出的分辨率 (mm), **几何的派生量, 不是输入**:
 *   resX = area_x / (nx - 1),  resY = area_y / (ny - 1)
 * 两端都取 —— 首尾点正好在区域边界上。点数不足 2 时返回 0 (由 validate 拒绝)。 */
double resX(const Params &p);
double resY(const Params &p);

/* ---- 总功率 (功率密度积分) ----
 *
 * 探头的有效受光面按**圆形孔径**处理, 界面让操作员填直径 (mm)。把每个测点的读数先
 * 还原成功率密度 (P / 孔径面积), 再乘它代表的格子面积求和, 得到扫描区域上的总功率:
 *
 *   总功率 = Σ [ P(i,j) / A_ap × (res_x × res_y) × wx(i) × wy(j) ]
 *
 * A_ap = π × (d / 2)² (mm²)。边界点只代表半格 (wx 或 wy = 1/2), 角点只代表四分之一格
 * (1/4) —— 网格两端点在区域边界上, 这就是矩形上的梯形积分权重; 一行/一列都按这条算,
 * 所以 nx = 2 时两点的 wx 都是 1/2。**只计 have != 0 的格** (没采到/失败的点不进和)。
 *
 * 纯逻辑, 放这里是为了自检能直接钉住权重与单位。 */
constexpr double kApertureDMin = 0.0;      /* 0 = 未设置 (界面缺省, 不计算) */
constexpr double kApertureDMax = 500.0;    /* mm, 与扫描区域上限同量级 */

double apertureAreaMm2(double diameter_mm);  /* d <= 0 / 非有限 -> 0 */
bool totalPowerWatts(const std::vector<char> &have, const std::vector<double> &watts,
                     int nx, int ny, double res_x, double res_y,
                     double aperture_d_mm, double *out);

/* 一根轴上的点数: floor(area/res) + 1。闭区间两端都取。
 *
 * **2026-10-27 起只给旧 CSV / 旧 ini 把 `res_unit=` 折算回点数用**, 以及既有的自检 ——
 * 界面与扫描本身一律用 Params::nx/ny。浮点容差不能省: 旧表头用 6 位小数写 res, 27/0.5 这种
 * 恰好整除的值也可能被压到整数下方一丁点。 */
int  axisCount(double area_unit, double res_unit);

/* 一根轴上的坐标, 居中: span = (n-1)*res 可能略小于 area, 于是网格落在区域内。
 * **只给旧格式折算与自检用** (新网格见 axisCoordsByCount)。 */
std::vector<double> axisCoords(double area_unit, double res_unit);

/* 按点数生成坐标 (2026-10-27): 间距 span/(n-1), 首尾正好落在 ±span/2。
 * n < 2 返回空 (没有意义, 也除不了)。 */
std::vector<double> axisCoordsByCount(double span_unit, int n);

/* 完整点列, 已经按扫描顺序排好。随机那两种在这里出的是**基准网格** (每行同向那个顺序),
 * 真正的随机顺序由调用方再洗一次 —— 见 shufflePlan() 与 ScanController::start()。
 * 两种环形 (2026-10-29) 在这里就直接排成由外向内的顺序。 */
std::vector<Point> buildPlan(const Params &p);

/* 把点列洗成随机顺序 (随机那两种走法用)。
 *
 * seed **由调用方给**而不是在这里现抽: 自检要能钉住"同一个 seed 给出同一份点列",
 * 而界面每次开扫给一个新的。行模式不调用它 —— 它们的顺序是算出来的, 不是抽出来的。 */
void shufflePlan(std::vector<Point> *pts, uint32_t seed);

/* 由外向内两种走法的**段** (2026-10-29，见 docs/scan_sweep.md §55): 把 order 切成"同轴
 * 同向"的直线段, 每段是一串 plan 下标。拐角格归前一段的末格, 新段从拐角之后那一格起 ——
 * 于是段首那一次 startPoint 是真实的一格移动, 拐角不会被两段各采一遍。斜步 (换了轴) 断段;
 * 同轴同向但跨过续扫空洞的一步**不断段** —— 走过去中间那格不停, 与行那两种隔着已采格照样
 * 算同一行同理。行那两种**不用**它, 它们按 iy 分组。 */
std::vector<std::vector<int>> buildSpiralLegs(const std::vector<Point> &plan,
                                             const std::vector<int> &order);

/* 环形路径的步数与段数。只按圈数算, 不建点列 —— 估算每拍都要算, 而点数上限是 200000。
 * h_steps / v_steps 是"沿 X / 沿 Y 走一格"的步数, legs 是 buildSpiralLegs 的段数。
 * 恒有 h_steps + v_steps == nx*ny - 1 (自检钉着)。两种方向同一组数。 */
struct SpiralStats
{
   long long h_steps = 0;
   long long v_steps = 0;
   int       legs    = 0;
};
SpiralStats spiralStats(int nx, int ny);

/* 单位 <-> 脉冲。用 llround, 不做截断 —— 截断会让 27/2*50000 少一个脉冲。 */
int32_t pulseOf(double unit, double pulses_per_unit);
double  unitOf(int32_t pul,  double pulses_per_unit);

/* 画布视野的半宽, 单位与 Params 的长度量**同一种** (mm)。
 *
 * 它同时是软量程的**下限**(见 autoRangePul), 这是 2026-09-22 特意加上的一条耦合:
 * 面板上看得见的地方必须点得到。原来只有"区域半宽 + 1 单位"那一条下限, 于是一个 3 mm 的
 * 区域只放行 ±2.5 mm 的手动定位, 而画布仍然画到 ±16 —— Shift+左键点面板边缘会被
 * EcatThread::setTarget / interpolate 悄悄夹回来, 界面上完全看不出"我要的是 16, 实际只走到 2.5"。
 *
 * 16 而不是 15: 标尺画到 ±15, 多出的 1 单位是边距, 而画布本来就**接受** |x| ≤ 16 的点击
 * (超出才丢)。取 16 才真的没有够不到的一圈。
 *
 * **只有这一份**: mapcanvas.cpp 换算像素、判点击都读它, 不许再抄一个数 —— 两个数"必须一致"
 * 正是这个文件开头 VEL_MIN/VEL_MAX 那段已经在防的坑。 */
constexpr double kCanvasHalfUnits = 16.0;

/* 软量程 (脉冲) = max(区域半宽 + 1 单位余量, kCanvasHalfUnits); 给 EcatThread::postRange() 用 */
int32_t autoRangePul(const Params &p);

/* 到位容差 (脉冲) = 步长/20, 夹在 [50, 步长/4]; 由步长推出, 不暴露给操作员 */
int32_t posTolPul(const Params &p);

/* 自环: 扫描是否会走出量程之外 (会被 EcatThread 夹掉, 于是永远扫不到边)。
 *
 * **2026-09-22 起在界面这条路上它恒为真**: currentParams() 总是把 range_pul 设成
 * autoRangePul(), 而后者按构造就大于网格最远点。留着它是因为它仍是"有人显式塞了一个
 * range_pul"时的唯一那道闸 —— 自检里就有这样两处 (显式设 100000 / setRange(1000)),
 * 那是现在唯一走得到假分支的路径。别删。 */
bool fitsRange(const Params &p, std::string *why);

/* 几何是否一致 (区域 X/Y、分辨率、每单位脉冲数)。这四项一改, CSV 里的 (ix,iy) 与现在的
 * 点列就不是同一个地方了; 速度/停留/采样次数不影响几何。 */
bool sameGeom(const Params &a, const Params &b);

/* 按参数估一个每点耗时 (ms), 用于开始之前报出总时长。线性估计, 实际一定更长。
 * 随机那两种走法每一步是一个随机跳, "移动"那一项按**平均跳距**估, 不按分辨率 (见 .cpp)。
 * 连续行进的环形按**整条路径**估 (spiralStats 的步数与段数), 不按"一行平均"。 */
int64_t estimatePerPointMs(const Params &p);

/* CSV 表头与行格式。表头两行 `#` 注释带全部参数, 续扫靠它做兼容性判定; 列名一律 ASCII,
 * 数值用 C locale 格式化 (中文列名会被 Excel 按 GBK 打开成乱码)。 */
std::string csvMetaLines(const Params &p, const std::string &started_iso, int zero_epoch);
std::string csvColumnHeader();

/* 从扫描 CSV 的表头里取 `# meter_unit=` 的值 (powermeter.cpp 的 meterMetaLines 写的那一行)。
 * 老文件没有这一行、或写的是 `unknown` -> 空串 (单位不明)。总功率那一路用它:**打开 CSV
 * 离线查看**时功率计没开着, 实时源报不出单位, 而数据自己是带单位的。 */
std::string csvMeterUnit(const std::string &text);

struct Row
{
   int      index   = 0;
   Point    pt;
   double   watts   = 0.0;
   bool     ok      = false;      /* false = 这一点没采到 (超时/失败), watts 无意义 */
   /* ok=false 时写原因; 重测写 "retest"; 连续行进写 "onfly" (ok=1 也写 —— 见 §54.7,
    * 它是**不表示失败**的第一种 flags)。多个记号用 `|` 连起来 */
   std::string flags;
   int32_t  pos_x_pul = 0;        /* 采样那一刻的实测位置, 采不到也要记 */
   int32_t  pos_y_pul = 0;
   int32_t  spread_x_pul = 0;     /* 稳定窗口内 pos 的极差 —— 振没振, 在这儿看得见 */
   int32_t  spread_y_pul = 0;
   int64_t  unix_ms  = 0;
   int64_t  elapsed_ms = 0;       /* 自本轮扫描开始 */
   /* 人能看的那一列 (2026-09-30): `yyyy-MM-ddTHH:mm:ss`, 与表头 `# started=` 同一个格式,
    * **本机本地时间、不带时区后缀** (所以它不能当 UTC 用 —— 与 `# started=` 同一个性质)。
    *
    * 它**由调用方填**, 不在这里从 unix_ms 推: 本文件是纯 C++ (不含 Qt), 推本地时间得走
    * localtime_r, 而那与 controllers 那边 isoNow() 用的 QDateTime 不是同一套规则 —— 两边
    * 一旦对不上, 这一列与 `# started=` 会**差着时区而没人看得出来**。同一个来源才安全。
    * 空串照写 (那一格是个空字段), 列数保持齐整。 */
   std::string time_local;
};

std::string csvRowLine(const Row &r);

/* 解析 CSV: 认表头里的几何参数与每行的 (index, ix, iy), 用于断点续扫; done[iy*nx+ix]
 * 置位 = 这一点已有数据。返回空串 = 兼容; 非空 = 差异说明 (几何不一致或文件损坏都走这里)。 */
std::string csvParseForResume(const std::string &text, const Params &p,
                              std::vector<char> *done, int *max_index,
                              std::string *started_iso, int *zero_epoch);

/* 续扫前: 该不该把面板对齐到这份 CSV 的几何 (2026-09-29)。
 *
 * 返回空串 = 可以, *out 就是拿去设进那四个控件的那一份 (**在 cur 的基础上改那四项几何**,
 * 别的字段一个都不动 —— 所以它整份交给 validate() 也是对的)。唯一的例外是 range_pul:
 * 它本来就是"由区域算出来的"数 (见 autoRangePul), 这里跟着新几何重算一遍 —— 不重算的话
 * validate() 会拿旧量程去量新区域, 一个正常的 CSV 会被误判成"几何不合法";
 * 非空 = 一句给操作员看的理由, 调用方**一个数都不许设进面板**。
 *
 * 与 csvParseForResume 分工不同, 两边都不动对方那一个: 那一个的活是"比出差异"(它照旧一个字
 * 不改, 现在退居兜底 —— 手改过的 CSV、以及任何不走界面的调用方), 这一个的活是"把值取出来,
 * 并且先确认它真的设得进面板" (范围见上面 kGeom*; 手改坏的几何过不了 validate() 也在这一关
 * 拦掉 —— 不拦的话面板会停在一份连 prefsSave 都不采纳的参数上, 盘上屏幕上就分成两份了)。 */
std::string csvAlignParams(const std::string &text, const Params &cur, Params *out);

/* 把数值读回网格, 用于续扫之后重画热力图。一格多行时取最后一行;
 * 列的位置从列名行按名字找, 不写死下标。 */
void csvLoadGrid(const std::string &text, const Params &p,
                 std::vector<char> *have, std::vector<double> *watts);

}   /* namespace scan */
