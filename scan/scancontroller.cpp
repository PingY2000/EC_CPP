#include "scancontroller.h"

#include <QDateTime>
#include <QRandomGenerator>

#include <algorithm>
#include <cmath>
#include <numeric>

namespace scan {

/* `# started=` 与每一行的 `time_local` 共用的**同一个**格式串 (2026-09-30)。
 * 两处必须逐字相同: 一个是"这趟几点开始的", 另一个是"这一点几点采的", 格式不一样就得对表。
 * 都是 QDateTime::currentDateTime() 来的**本机本地时间、不带时区后缀**。 */
static QString isoFmt()
{
   return QStringLiteral("yyyy-MM-ddTHH:mm:ss");
}

static QString isoOf(const QDateTime &t)
{
   return t.toString(isoFmt());
}

static QString isoNow()
{
   return isoOf(QDateTime::currentDateTime());
}

static bool fail(QString *err, const QString &msg)
{
   if (err != nullptr)
      *err = msg;
   return false;
}

/* 连续行进滞后补偿的初始格子延迟 (ms)。第一段还没量到年龄时先用它; 之后 noteLag()
 * 只把 m_lag_ms 往上调 (多等不丢数据, 少等才会把一格提前收掉)。 */
static const int64_t kLagDefaultMs = 300;

static QString fromStd(const std::string &s)
{
   return QString::fromStdString(s);
}

/* 下发值可能被 EcatThread::setTarget 按量程夹过, 比较要用夹过的值 */
static int32_t asClamped(int32_t want, int32_t range)
{
   if (range <= 0)
      return want;
   if (want >  range) return  range;
   if (want < -range) return -range;
   return want;
}

static ArrivalObs obsOf(const BusTelem &t, int i)
{
   ArrivalObs o;
   o.in_op     = t.in_op;
   o.valid     = t.ax[i].valid;
   o.mirror_ok = t.ax[i].mirror_ok;
   o.enabled   = t.ax[i].enabled;
   o.fault     = t.fault || t.ax[i].fault;
   o.at_target = t.ax[i].at_target;
   o.pos       = t.ax[i].pos;
   return o;
}

ScanController::ScanController(BusView *bus, PowerMeter *meter, QObject *parent)
   : QObject(parent), m_bus(bus), m_meter(meter)
{
   /* 没有 connect: 本类不再向功率计发请求, 收数走 feedMeterSample()
    * (那条线由窗口把 MeterLog::sampled 接过来 —— 2026-09-29, 见头文件) */

   rebuildPlan();
}

void ScanController::setParams(const Params &p)
{
   m_p = p;
   rebuildPlan();
}

QString ScanController::paramsError() const
{
   return fromStd(validate(m_p));
}

QString ScanController::runError() const
{
   /* 两条分开报, 不拼在一起: 参数本身不合法时那一句更根本, 先报它 (与原来一模一样的
    * 那句话); 过了它才轮到"这一趟走得起来吗" */
   const QString pe = paramsError();
   if (!pe.isEmpty())
      return pe;

   /* continuousRunError() 自己判 onFly —— 随机 + 停留 0 仍是逐点停, 不该被这条拦 */
   return fromStd(continuousRunError(m_p));
}

void ScanController::setLimitLines(const limitguard::LimitAxis *ax)
{
   /* 整份换掉, 不是逐条改 —— 推过来的那一份永远比这里的新 (界面是主)。传 nullptr 就是
    * "一条都没有", 与那时候的操作员意图 (刚回过零) 一致。 */
   for (int i = 0; i < 2; i++)
      m_lim[i] = (ax != nullptr) ? ax[i] : limitguard::LimitAxis();
}

/* 开扫前把点列按**这次的走法**重排一次 (2026-10-11)。start() 与 loadResume() 各调一次。
 *
 * rebuildPlan() 只在**几何**变了时重建点列, 走法变了它只重排不重建 (见它开头那一支) ——
 * 于是到这里手里那份点列是"按这种走法"的基准顺序, 但**不是随机的那个顺序**: 随机那两种
 * 每轮得现洗一遍, 而且**每次开扫换一个新种子** (同一片区域连着跑两轮, 顺序本来就该不一样,
 * 这正是用户要的"每次随机一个点")。
 *
 * 洗的是 m_plan 本身, 不动 m_nx/m_ny 与三个结果数组: 热力图按 (ix, iy) 索引, 与顺序无关,
 * 而"上一轮图上还留着格子"是既有的、与本轮无关的行为 (§45 末尾那条), 这里不顺手改它。
 * 按行的两种一个字都不做 —— 它们的顺序是算出来的, 洗它没有意义。 */
void ScanController::prepareRunPlan()
{
   if (!modeRandom(m_p.mode) || m_plan.empty())
      return;

   m_seed   = QRandomGenerator::global()->generate();
   m_plan   = buildPlan(m_p);
   shufflePlan(&m_plan, m_seed++);      /* ++ : 第一遍循环里再洗时用的是另一个子种子 */
   m_plan_p = m_p;
}

void ScanController::rebuildPlan()
{
   /* 几何没变就什么都别动: 网格还是那个网格, 已有结果还是对的 */
   if (m_nx > 0 && !m_plan.empty() && sameGeom(m_p, m_plan_p))
   {
      /* 但**走法**变了要把点列重排一次 (2026-10-11)。几何不变就整段跳过的话, 屏幕上写着
       * 「逐行往返」而点列还是上一轮随机那个顺序 —— 画布上那条预览折线当场就露馅。
       * 重排**只换顺序**: 网格尺寸与三个结果数组一个都不动, 于是"上一轮跑完了图上还留着
       * 上一轮的格子"这条既有行为原样保留 (它有自己的账, 见 docs/scan_sweep.md §45)。
       *
       * 「起始方向」不在这里比 —— 它也是"走法"的一部分, 但它改了之后要不要重排是 §45 末尾
       * 那条既有取舍, 本轮不顺手改 (本轮的账: 只有 mode)。 */
      if (m_p.mode != m_plan_p.mode)
      {
         m_plan   = buildPlan(m_p);
         m_plan_p = m_p;
      }
      return;
   }

   /* 2026-10-27: 网格尺寸直接就是点数额 (分辨率由它推出), 不再从区域/分辨率折算 */
   const int nx = m_p.nx;
   const int ny = m_p.ny;
   const long long total = (long long)nx * (long long)ny;

   /* 点数上限的闸在这里 (不是 validate() 那句提示): 参数是边输边算的, 超过上限时一个
    * Point 都不能建, 否则分配几 GB 把界面卡死。网格当成 0×0 并把三个结果数组一起清掉 ——
    * 它们按 nx*ny 索引 (cellDone 那条 m_done[iy*m_nx+ix]), 长度对不上就是越界读。
    * 下限 2: 1 点网格没有间距, resX/resY 与 axisCoordsByCount 都没有可除的 (n-1)。 */
   if (nx < 2 || ny < 2 || total > kMaxPlanPoints)
   {
      m_nx = m_ny = 0;
      m_plan.clear();
      m_plan_p = m_p;
      m_done.clear();
      m_have.clear();
      m_watts.clear();
      return;
   }

   m_nx   = nx;
   m_ny   = ny;
   m_plan = buildPlan(m_p);
   m_plan_p = m_p;

   const size_t n = (size_t)m_nx * (size_t)m_ny;
   m_done.assign(n, 0);
   m_have.assign(n, 0);
   m_watts.assign(n, 0.0);
}

/* 一轮 (m_plan 一个来回) 的估计。**「随机 (可重复)」下它仍然只是"一轮"**: 那一轮不会
 * 自己结束, 所以界面那一行写的是「全程: 不限」, 不拿它当整轮耗时用 (scanwindow.cpp)。 */
int64_t ScanController::estimateTotalMs() const
{
   return (int64_t)m_plan.size() * estimatePerPointMs(m_p);
}

int ScanController::completedPoints() const
{
   return (int)std::count(m_done.begin(), m_done.end(), (char)1);
}

bool ScanController::running() const
{
   return m_st == State::Moving || m_st == State::Dwelling
       || m_st == State::Reading || m_st == State::Traversing
       || m_st == State::Paused;
}

/* 为什么 Loaded **不在** running() 里 (2026-09-29)。
 *
 * 它是"归族"问题, 不是"少改几处": 装载态**没有扫描循环**, 与 Idle 同类 —— 手动那条路
 * (回零 / 使能 / 画布点动) 在装载态本来就是活的, 与空闲态一模一样。塞进 running() 会立刻
 * 长出两处错: tick() 开始跑 healthProblem() (驱动器报一个限位位就自动中止一次**根本没跑过**
 * 的扫描), pause()/abort() 的语义变成"暂停/中止了一轮不存在的扫描"。
 *
 * 代价是"装载态"这件事要在各判据处**显式点名** (窗口那几处按钮、refreshEditability、
 * refreshMeterPanel、stateText 与 tick 的两个 switch)。换来的是 tick/pause/resumeRun/abort
 * 那几条路一个字都不用动。 */

void ScanController::clearResults()
{
   /* 尺寸不变 (m_done.size() 就是 nx*ny): cellDone() 是按 m_nx 索引进来的, clear() 会让
    * 一个本该为假的判断变成越界读 */
   m_done.assign(m_done.size(), 0);
   m_have.assign(m_have.size(), 0);
   m_watts.assign(m_watts.size(), 0.0);
}

/* 把"当前这一轮"整个收掉。两个调用方: abortInternal 的装载那一支与 newFile()。
 * 不碰状态 (enter(Idle) 由调用方来), 也不碰 m_plan / m_nx / m_ny —— 网格尺寸要留着,
 * clearResults() 那一份注释说了为什么。 */
void ScanController::resetRunState()
{
   m_log.close();
   m_order.clear();

   /* 这三行是"让不可能变成不可能", 不是顺手 (2026-09-30): pendingPoints() 是
    * m_order.size() - m_ord_i, m_order 空了而 m_ord_i 不是 0 就是**负数** —— 而从这一轮起
    * 它成了「继续」与「重测选中点」两个按钮的判据 (见 scanwindow.cpp 的 refresh)。
    * 装载那一支从前没重置它们, 当时没事 (loadResume 刚清零过), 但那靠的是调用顺序。 */
   m_ord_i      = 0;
   m_run_ms     = -1;
   m_load_epoch = -1;

   m_cur       = -1;
   m_is_retest = false;
   m_endless   = false;      /* 这一轮收掉了, endless() 不许对着一轮过去的事点头 (见 advance) */

   /* 连续行进那几样 (2026-10-29): 放开这一轮之后它们一个都不该留着 —— onTheFly() 还报
    * true 的话, 界面会把「每点采样」灰掉, 而此刻面板改参数是真生效的 */
   m_onfly = false;
   m_legs.clear();
   m_leg_i = 0;
   m_leg_slot = m_leg_slot0 = 0;
   clearOfCands();
   m_of_started = m_of_at_end = m_of_stop_wait = false;
   m_flush_deadline_ms = 0;

   m_lag_on = false;
   m_lag_ms = 0;
   m_lag_hist.clear();
   m_pos_hist.clear();

   clearResults();
   m_data_unit.clear();

   /* 当前那份文件已经不再是要写的目标了 —— 窗口那个路径框得换名, 否则下一次「开始扫描」
    * 会把它截断 (见 takeStaleCsvName) */
   m_stale_csv_name = true;
}

bool ScanController::newFile(QString *err)
{
   if (running())
      return fail(err, QStringLiteral("扫描进行中, 请先「中止」。"));

   /* **不复用 abortInternal**: 它的第三个分支 (中止一轮) 刻意不关文件 —— 那是为了让中止之后
    * 还能单点重测; 而"新建"要的恰恰是把那份文件放掉, 否则新建之后重测还能往上一份文件追加。
    * 装载 / Done / Aborted / Idle 四种来路在这里走的是**同一条**。 */
   resetRunState();
   enter(State::Idle);
   return true;
}

bool ScanController::saveAs(const QString &new_path, bool *copied, QString *err)
{
   if (copied != nullptr)
      *copied = false;

   /* 运行中 (含暂停) 路径本来就是锁着的; 这里是第二道 —— 文件正被追加, 复制到的会是
    * 那一刻的快照, 而且切换句柄会与正在走的点抢 */
   if (running())
      return fail(err, QStringLiteral("扫描进行中, 无法另存。"));

   /* 没有当前文件: 全新一份, 或者按过「新建测试」(它 close() 了句柄, 但 path() 还留着
    * 上一次那个字符串)。判据用 isOpen(), 不是 path().isEmpty()。窗口只需换路径 */
   if (!m_log.isOpen())
      return true;

   QString e;
   if (!m_log.copyTo(new_path, &e))
      return fail(err, e);

   if (copied != nullptr)
      *copied = true;

   /* 名字是用户明确选的, 不该被"跑完一轮自动换名"那条路再改掉 */
   m_stale_csv_name = false;
   return true;
}

bool ScanController::takeStaleCsvName()
{
   const bool v = m_stale_csv_name;
   m_stale_csv_name = false;
   return v;
}

const Point *ScanController::currentPoint() const
{
   if (m_cur < 0 || (size_t)m_cur >= m_plan.size())
      return nullptr;
   return &m_plan[(size_t)m_cur];
}

const Point *ScanController::pointAt(int k) const
{
   if (k < 0 || (size_t)k >= m_plan.size())
      return nullptr;
   return &m_plan[(size_t)k];
}

bool ScanController::settlingNow() const
{
   return m_st == State::Moving
       && (m_judge[0].windowOpen() || m_judge[1].windowOpen());
}

QString ScanController::stateText() const
{
   switch (m_st)
   {
   case State::Idle:     return QStringLiteral("空闲, 参数可改");
   /* 两支 (2026-09-30): 待补的点在不在, 决定操作员此刻能做的是"继续补点"还是"重测单点" ——
    * 而这两件事在屏幕上是两个不同的按钮。字数上限 ~15 (这一句同时进画布 HUD, 那个框单行
    * 不换行直接裁, 而画布能被拖窄), 所以只说最要紧的那半句 */
   case State::Loaded:   return m_order.empty()
                                ? QStringLiteral("已打开 CSV (此文件已采完)")
                                : QStringLiteral("已打开 CSV (未启动)");
   /* 「稳定窗口」2026-10-29 从界面移除, 到位 = 进容差即算, 于是这里不再分两句 */
   case State::Moving:   return QStringLiteral("移动中");
   case State::Dwelling: return QStringLiteral("停留 (等待机械余振衰减)");
   case State::Reading:  return QStringLiteral("读功率计…");
   /* 连续行进 (2026-10-29, §54)。这一句进画布 HUD, 与上面那几条同一个字数上限 */
   case State::Traversing: return QStringLiteral("连续行进中");
   case State::Paused:   return QStringLiteral("已暂停 (目标冻结, 保持力矩)");
   /* 中止之后还剩多少点是**当场排好的** (stageResumeAfterAbort), 于是这一行能直接告诉人
    * "还能接着扫" —— 不然「继续」那一颗按钮亮着是没有解释的 (2026-10-29) */
   case State::Aborted:  return m_order.empty()
                                ? QStringLiteral("已中止")
                                : QStringLiteral("已中止 (剩 %1 点, 可继续)")
                                     .arg(pendingPoints());
   case State::Done:     return QStringLiteral("本轮结束");
   }
   return QString();
}

bool ScanController::cellDone(int ix, int iy) const
{
   if (ix < 0 || iy < 0 || ix >= m_nx || iy >= m_ny)
      return false;
   return m_done[(size_t)iy * (size_t)m_nx + (size_t)ix] != 0;
}

bool ScanController::cellHasValue(int ix, int iy) const
{
   if (ix < 0 || iy < 0 || ix >= m_nx || iy >= m_ny)
      return false;
   return m_have[(size_t)iy * (size_t)m_nx + (size_t)ix] != 0;
}

double ScanController::cellValue(int ix, int iy) const
{
   if (!cellHasValue(ix, iy))
      return 0.0;
   return m_watts[(size_t)iy * (size_t)m_nx + (size_t)ix];
}

bool ScanController::wattsRange(double *lo, double *hi) const
{
   bool any = false;
   double a = 0.0, b = 0.0;

   for (size_t i = 0; i < m_have.size(); i++)
   {
      if (!m_have[i])
         continue;
      double v = m_watts[i];
      if (!any) { a = b = v; any = true; }
      else      { if (v < a) a = v; if (v > b) b = v; }
   }

   if (!any)
      return false;
   if (lo != nullptr) *lo = a;
   if (hi != nullptr) *hi = b;
   return true;
}

bool ScanController::totalPower(double aperture_d_mm, double *out) const
{
   /* 用 m_plan_p 而不是 m_p: 结果网格 (m_have / m_watts 与 m_nx / m_ny) 是按
    * m_plan_p 那份几何建出来的, 两者只在 pushParams() 的瞬间会短暂不同 */
   return totalPowerWatts(m_have, m_watts, m_nx, m_ny,
                          resX(m_plan_p), resY(m_plan_p), aperture_d_mm, out);
}

void ScanController::enter(State s)
{
   if (m_st == s)
      return;
   m_st       = s;
   m_state_ms = m_now_ms;
   emit stateChanged();
}

void ScanController::stopMotion()
{
   m_bus->postStop();
   /* 丢掉手上那半份采样: 到齐的那两笔是**停之前**的位置上采的, 留着会与重走这一点之后的
    * 数混成一个平均值 —— 而它在 CSV 里和别的行长得一模一样。
    * 采集那边没有"我们的请求"要撤 (请求是 MeterLog 发的), 所以只清这一对计数器 */
   m_nsamp = 0;
   m_acc   = 0.0;
}

bool ScanController::armRun(QString *err)
{
   const BusTelem t = m_bus->telemetry();

   if (!t.connected)
      return fail(err, QStringLiteral("未连接总线"));
   if (!t.in_op)
      return fail(err, QStringLiteral("总线不在 OP 状态"));

   /* 回零把轴留在使能 + HM: 自动中止判据抓不到它, 插补也不推进 (总线线程阻塞在 em_home
    * 里), 状态机会以为点到了而滑台没动 */
   if (t.homing)
      return fail(err, QStringLiteral("总线正在回零, 请等回零结束后再启动扫描。"));

   /* 这一条留在控制器里 (没搬去界面): 源没开 = MeterLog 起不来 = 这条流上**一笔采样都不会
    * 到**, 每个点都得空等到期限才收尾成 ok=false —— 那趟扫描能走完, 却是一份全失败的 CSV。
    * 起点拦掉比走完再解释便宜得多, 文案照旧 */
   if (m_meter == nullptr || !m_meter->isOpen())
      return fail(err, QStringLiteral("功率计未打开, 扫描无法采集数据。"));

   if (m_order.empty())
      return fail(err, QStringLiteral("网格中没有要扫的点。"));

   /* 这里是"真的要开动"的那一道, 所以用 runError() (参数自洽 + 连续行进走得起来)。
    * 打开 CSV 的那条路 (loadResume) 只查 paramsError() —— 它不跑扫描 */
   QString pe = runError();
   if (!pe.isEmpty())
      return fail(err, pe);

   /* 轴数: 必须正好两根。扫描的语义就是 X=轴0 / Y=轴1, 少一根多的那根没意义 */
   if (t.naxis != 2)
      return fail(err, QStringLiteral("总线报告 %1 根轴, 扫描需要正好两根 (轴0 = X, 轴1 = Y)。")
                            .arg(t.naxis));

   for (int i = 0; i < 2; i++)
   {
      const AxisTelem &a = t.ax[i];

      if (!a.valid || !a.mirror_ok)
         return fail(err, QStringLiteral("轴%1 未收到完整过程数据帧, 位置不可信。").arg(i));
      if (!a.enabled)
         return fail(err, QStringLiteral(
            "轴%1 未使能。请先「使能」或「回零」。").arg(i));
      if (a.fault || t.fault)
         return fail(err, QStringLiteral("轴%1 有故障位 (6041h bit3), 请先「故障复位」。").arg(i));
      if (a.limit_active)
         return fail(err, QStringLiteral(
            "%1。\n"
            "%2。\n"
            "%3。\n"
            /* 收尾只讲后果: 扫描期间限位成立就自动中止, 所以现在拒绝。
             * 不许说"会撞上去" —— %3 里有一种成因正是那限位根本不存在 (极性配反) */
            "扫描期间限位成立即自动中止, 本次扫描未启动。")
               .arg(QString::fromUtf8(ecatcmd::limit_hit_headline(t.di_invert)).arg(i))
               .arg(QString::fromUtf8(ecatcmd::limit_switch_text(
                       a.dig_known, a.dig_pos, a.dig_neg, t.di_invert)))
               .arg(QString::fromUtf8(ecatcmd::limit_hit_advice(
                       a.dig_known, a.dig_pos, a.dig_neg, a.dig_home, t.di_invert))));
   }

   if (t.expected_wkc > 0 && t.wkc < t.expected_wkc)
      return fail(err, QStringLiteral("工作计数器不足 (%1/%2), 过程数据不完整, 扫描未启动。")
                            .arg(t.wkc).arg(t.expected_wkc));

   /* 量程用 telemetry 里的**真值**, 不用参数算的 —— 这里防的是"遥测里的量程还没跟上参数"
    * 那个时间差 (量程是每次参数一变就重投的, 但投过去要等工作线程转一圈), 这个窗口很窄但
    * 真的存在: 刚把区域放大、立刻按开始, 最外圈的点就会被静默夹掉。 */
   int32_t far = 0;
   /* 逐轴的 [最小, 最大] (脉冲)。与 far 同一趟算出来 —— 那道量程闸要的是"最远多少",
    * 限位那道闸要的是"每一侧最远到哪"; 分两趟走容易有一趟忘了跟着改。 */
   int32_t lo[2] = {INT32_MAX, INT32_MAX};
   int32_t hi[2] = {INT32_MIN, INT32_MIN};
   for (size_t k = 0; k < m_order.size(); k++)
   {
      const Point &p = m_plan[(size_t)m_order[k]];
      const int32_t xy[2] = {p.x_pul, p.y_pul};
      for (int i = 0; i < 2; i++)
      {
         lo[i] = std::min(lo[i], xy[i]);
         hi[i] = std::max(hi[i], xy[i]);
      }

      far = std::max(far, std::abs(p.x_pul));
      far = std::max(far, std::abs(p.y_pul));
   }
   if (t.range > 0 && far > t.range)
      return fail(err, QStringLiteral(
         "最远的网格点是 %1 pul, 当前量程只有 ±%2。\n"
         "超出量程的目标会被静默夹掉: 那几条边采不到, 且不报错。\n"
         "参数刚改过时量程要等工作线程转一圈才跟上, 此时启扫会撞上这一条; \n"
         "持续出现请把区域改小。")
         .arg(far).arg(t.range));

   /* 限位记录那道闸 (2026-09-29, 见 scan/limitguard.h)。**排在量程之后**: 量程是既有的
    * 判据, 两条都中时先报那一条, 不多说一句。
    *
    * 拦在**起点**而不是走到那一格才停: 走一半停会留下一张缺了一角的图, 而那个缺口还得
    * 靠人看出来 —— 起扫前一句话说清楚便宜得多。理由的措辞在 limitguard.h 里 (那句要与
    * 界面上的提示同源, 所以它是个纯函数, 自检钉得住)。 */
   {
      const std::string lw = limitguard::limitPlanWhy(m_lim, lo, hi);
      if (!lw.empty())
         return fail(err, QString::fromStdString(lw));
   }

   m_run_p   = m_p;
   m_bad_wkc = 0;
   m_ord_i   = 0;

   /* 连续行进 (2026-10-29, §54): 走法在**这一刻**定死。运行中把「单点停留」改成 0
    * 不会切换 —— 那个框运行中仍可改 (用户定的), 所以必须按 m_run_p 留一份结果。
    *
    * 段的切法按走法分两支 (2026-10-29 加第二支):
    *   行那两种: 段 = 同一行里**待扫**的格子。m_order 本来就是行主序 (buildPlan 按 iy 外层
    *     循环, 蛇形只在行内反向), 续扫滤掉已采点之后仍然按行连续 —— 于是"iy 相同且相邻"
    *     就是一行。中间的已采格不进段, 走过去不停。
    *   两种环形: 段 = 一条边上同轴同向的连续格 (buildSpiralLegs), 拐角处断段。
    *
    * 逐点停的一轮也要清: 上一轮留下的段不许漏进来 (m_onfly 为假时下面全不参与)。 */
   /* 单点重测**永远逐点停** (用户 2026-10-29 定): 重测是把这一格认真再量一遍, 照「每点采样」
    * 取平均那一套走, 不跟「单点停留」= 0 去连续行进 —— 否则重测值与扫描那一轮还不是同一个
    * 口径 (一个是一笔, 一个是 N 笔平均), 拿去比对反而分不清差在哪。
    * m_is_retest 必须在**这一句之前**置位: retest() 就是这么排的。 */
   m_onfly = onFly(m_run_p) && !m_is_retest;
   /* 滞后补偿只对连续行进 + 能报设备时间戳的源开。模拟源退回原来的"到齐时刻"逻辑;
    * 开跑前把历史清空 —— 上一轮的采样/位置不许混进来。 */
   m_lag_on = m_onfly && m_meter != nullptr && m_meter->hasSampleAge();
   m_lag_ms = m_lag_on ? kLagDefaultMs : 0;
   m_lag_hist.clear();
   m_pos_hist.clear();
   m_of_cand.clear();
   m_legs.clear();
   if (m_onfly)
   {
      if (modeSpiral(m_run_p.mode))
      {
         /* 环形: 段是**直线段** (同一条边上同轴同向的连续格), 拐角处断 (2026-10-29)。
          * 不能沿用下面按 iy 分组那一套: 竖边上 iy 每格都在变, 那样切出来每格都是独立一段,
          * 连续行进就退化成逐点停了。 */
         m_legs = buildSpiralLegs(m_plan, m_order);
      }
      else
      {
         /* 行那两种原样保留 (一行不动): 一行中间隔着已采格也不断段, 走到那里不停 */
         for (size_t k = 0; k < m_order.size(); k++)
         {
            const int iy = m_plan[(size_t)m_order[k]].iy;
            if (m_legs.empty() || m_plan[(size_t)m_legs.back().back()].iy != iy)
               m_legs.push_back(std::vector<int>());
            m_legs.back().push_back(m_order[k]);
         }
      }
   }
   m_leg_i = 0;
   m_leg_slot = m_leg_slot0 = 0;
   m_of_started = m_of_at_end = m_of_stop_wait = false;
   clearOfCands();
   m_flush_deadline_ms = 0;

   /* 速度只在这里设一次: 一轮扫描从头到尾一个速度 */
   m_bus->setSpeed(0, m_p.speed_pul_s);
   m_bus->setSpeed(1, m_p.speed_pul_s);

   startPoint(m_order[0]);
   return true;
}

void ScanController::startPoint(int plan_index)
{
   const Point &pt = m_plan[(size_t)plan_index];
   const BusTelem t = m_bus->telemetry();

   m_cur      = plan_index;
   m_issued[0] = pt.x_pul;
   m_issued[1] = pt.y_pul;
   m_issued_ms[0] = m_issued_ms[1] = m_now_ms;
   m_want_ok[0] = m_want_ok[1] = false;
   m_nsamp    = 0;
   m_acc      = 0.0;
   m_spread[0] = m_spread[1] = 0;

   m_bus->setTarget(0, pt.x_pul);
   m_bus->setTarget(1, pt.y_pul);

   const int32_t tol = posTolPul(m_p);
   m_judge[0].begin(pt.x_pul, tol, m_p.settle_ms, m_now_ms);
   m_judge[1].begin(pt.y_pul, tol, m_p.settle_ms, m_now_ms);

   /* 走不到就中止的最后期限 (目标被夹 / 卡住 / 跟不上时到位判据永远不成立);
    * 距离按当前位置量, 折返的那一格也算得对 */
   int64_t dx = std::abs((int64_t)pt.x_pul - (int64_t)t.ax[0].pos);
   int64_t dy = std::abs((int64_t)pt.y_pul - (int64_t)t.ax[1].pos);
   int64_t d  = std::max(dx, dy);
   int64_t ms = (m_p.speed_pul_s > 0) ? (d * 1000 / (int64_t)m_p.speed_pul_s) : 0;

   /* 连续行进的段间换行**可能是一整行** (「每行同向」要从行尾整行走回下一行行首),
    * 而下面那条 3 倍 + 120 s 上限是按"一步一个格"的逐点停放定的 —— 慢速下一整行超过
    * 120 s, 就会被误判"未到位" (2026-10-29)。分段用与 issueTraverseTarget 同一条更宽的
    * 公式: 实际行程 + 60 s 余量, 下限 30 s, **不设上限**。 */
   if (m_onfly)
   {
      ms += 60000;
      if (ms < 30000)
         ms = 30000;
   }
   else
   {
      ms = ms * 3 + 3000;
      if (ms <  5000)   ms =  5000;
      if (ms > 120000)  ms = 120000;
   }
   m_move_deadline_ms = m_now_ms + ms;

   if (m_run_ms < 0)
      m_run_ms = m_now_ms;

   enter(State::Moving);
}

bool ScanController::start(const QString &csv_path, QString *err)
{
   if (running())
      return fail(err, QStringLiteral("扫描进行中, 请先「中止」。"));

   /* 打开态下"新建一轮"没有意义 —— 一份打开的文件正等着补点或重测, 而这一按会把它的
    * 上半场与待补集合一起丢掉。界面那边「开始扫描」是灰的, 这一句是照 armRun 那个体例
    * 留的第二道。出路写「中止」而不写「新建 CSV」: 两个都能出去, 而「中止」在任何状态下
    * 都在 (「新建 CSV」是这一轮新加的, 不指望读这句话的人已经知道它) */
   if (loaded())
      return fail(err, QStringLiteral("已打开一份 CSV, 请先「中止」。"));

   /* 目标是**当前正开着的那份文件**: 下面 beginNew 会 Truncate, 把已有数据当场清掉。
    * 界面的正常路径靠"跑完/中止之后自动换时间戳名"避开这一下; 而「选择保存文件」在
    * 有数据时故意把路径留在新名字上 (另存为), 所以这一道必须有 —— 不然用户按「开始扫描」
    * 就会把刚复制出来的那份截断。要接着写请走「继续」, 要新开一份请另选文件名。 */
   if (m_log.isCurrent(csv_path))
      return fail(err, QStringLiteral("当前文件已有数据, 请另选文件名。"));

   /* 用 runError() 而不是 paramsError(): 这一按就是要开动, 连续行进走得起来才能建文件
    * (查在 m_log.close()/beginNew 之前, 被拒时不截断已有文件) */
   QString pe = runError();
   if (!pe.isEmpty())
      return fail(err, pe);

   rebuildPlan();
   if (m_plan.empty())
      return fail(err, QStringLiteral("网格为空。"));

   /* 按这次的走法重排一次点列 (见 prepareRunPlan)。新一轮没有任何格子采过, 所以 m_order
    * 一律是整片网格 —— 「随机 (可重复)」那个"永远整片"的池子在这里也就自动成立了 */
   prepareRunPlan();
   m_endless = modeEndless(m_p.mode);

   m_log.close();

   m_order.resize(m_plan.size());
   std::iota(m_order.begin(), m_order.end(), 0);
   m_is_retest = false;
   m_cur       = -1;
   m_run_ms    = -1;

   /* 新一轮 = 新的零点世代 (零点就是此刻的物理位置) */
   if (m_zero_epoch < 0)
      m_zero_epoch = 0;

   /* extra_meta: 这趟是哪台仪器、什么探头/波长/量程/模式采的 (powermeter.h 的
    * meterMetaLines)。CSV 里那一列叫 watts, 而真机报的可能不是 W —— 这一句就是答案 */
   if (!m_log.beginNew(csv_path, m_p, isoNow(), m_zero_epoch, meterMetaLines(m_meter), err))
      return false;

   if (!armRun(err))
   {
      m_log.close();
      return false;
   }

   /* 与写进表头的是同一个来源 (meterMetaLines 拿的 m_meter->unit()), 只记下来给总功率那一路
    * 判断 "这一列是不是 W" */
   m_data_unit = (m_meter != nullptr) ? m_meter->unit() : QString();
   return true;
}

/* 「打开 CSV」第一步: 把那份 CSV 读进来 (2026-09-29 与"开跑"拆开)。
 *
 * 今天打开的路径只到这里为止 —— 上半场画在画布上、要补的点算好、句柄按追加开着, 而滑台
 * **一步没走**。开始走是 beginLoadedRun() 的事, 由操作员按「继续」触发。
 *
 * **可重入 (2026-09-30, §49.9)**: 打开态下再打开一份 = **换一份** —— 界面那边「打开 CSV」
 * 在打开态是亮的, 用户原话是"打开 csv 的时候不要只有一个中止按钮"。这条路从前是不通的
 * (一句 `if (loaded()) return fail(...)`), 理由是它的后半段**破坏性**: 清 m_order / 覆写
 * m_done / 关旧句柄开新句柄, 而新旧句柄之间没有退路 —— 新的没开成, 旧的就回不来, 留下一个
 * "状态写着装载态、数据没了、句柄关着"的撕裂态。把这条路堵掉是最省事的做法, 代价是"想换
 * 一份"只剩「中止」这一条路。
 *
 * 现在它通, 靠的是**把顺序反过来**: 凡是可能失败的都排在前面 (读文件 / 解析 / 世代比对),
 * 换句柄是唯一不可逆的一步, 于是给它配一条回滚 (关掉新开的、把旧的装回去 —— 重开一次是
 * 幂等的); 换成功之后剩下的**全是内存里的赋值**, 一步都失败不了。 */
bool ScanController::loadResume(const QString &csv_path, bool accept_zero_epoch_change,
                                QString *err, QString *why)
{
   if (running())
      return fail(err, QStringLiteral("扫描进行中, 请先「中止」。"));

   if (why != nullptr) why->clear();

   /* 参数先自洽, 否则读回来的网格索引无处可比 */
   QString pe = paramsError();
   if (!pe.isEmpty())
      return fail(err, pe);

   rebuildPlan();

   std::string text;
   if (!readCsvText(csv_path, &text, err))
      return false;

   std::vector<char> mask;
   int         max_index = -1;
   std::string diff;
   std::string started_iso;
   int         csv_epoch = -1;

   diff = csvParseForResume(text, m_p, &mask, &max_index, &started_iso, &csv_epoch);

   if (!diff.empty())
      return fail(why != nullptr ? why : err, fromStd(diff));

   /* 零点世代对不上 = 中间零点被搬过 (回零 / 「设为区域中心」), 不静默继续。比法刻意不对称:
    * 文件里写了世代 (>=0) 且与现在不同才拦, 自己这边 -1 也算不同; 没写世代的老文件不拦。
    * **连接不算搬零点**了 (2026-09-22 起 scan 跨重连沿用零点), 所以那句报错里不再提连接。 */
   if (csv_epoch >= 0 && csv_epoch != m_zero_epoch && !accept_zero_epoch_change)
   {
      /* 一句「现象 + 出路」, 五行压成一行 (2026-09-30, §49.11)。
       *
       * 从前这里是**五段** —— 它落到屏幕上就是一条五行的红横幅, 压在画布顶上, 把刚打开
       * 的那半场数据整个盖住。而中间那三段是**成因**(回零与「设为区域中心」会搬零点、同一个
       * 坐标可能指向别处), 按 §26.3 那套本来就该住在 docs/scan_messages.md §8.2 里, 不在
       * 屏幕上。出路也只剩一条, 就是操作员下一步真会按的那个键 (按「继续」之前先看一眼滑台
       * 在不在原处)。 */
      return fail(why != nullptr ? why : err,
         QStringLiteral("该 CSV 采于另一次零点 (第 %1 次 → 第 %2 次)。"
                        "请确认滑台还在上次确立零点时的位置, 再按「继续」。")
            .arg(csv_epoch).arg(m_zero_epoch));
   }

   /* 只补没采过的点 (2026-09-30: **空也照装**)。
    *
    * 从前 m_order 为空这里就 fail 了, 于是"打开一份已经采完的 CSV"只有一个红横幅。而用户要的
    * 是**打开来看 / 拿来重测单点** —— 那是两份不同的用途, 采完的文件完全配得上一个能用的
    * "打开"。所以这里不再拒, 后面照旧往下走: m_done 由 mask 铺满、csvLoadGrid 把值填上,
    * 于是画布上是一整张图, 而 pendingPoints() == 0。
    *
    * 它的代价落在两处判据上, 都在下面各自的地方: beginLoadedRun() 空 order 拒绝 (那份文案
    * 从前住在这里), retest() 反过来**只在有待补的点时才拒**。 */

   /* ---- 到这儿为止一个字节都没动。下面是**唯一不可逆的一步**: 换写出句柄 ---------
    *
    * ScanLog 只有一个句柄 (换一份就是换它), 而它一失败就没有回头路 —— 所以先把旧的那份
    * 记下来, 新句柄没开成就把旧的**装回去**。重开一次是幂等的: 那半行残行早被 trimTail
    * 切过, 而每一次 append 都写满行。于是"换一份"没换成就等于什么都没发生 —— 屏幕上还是
    * 原来那一份, 画布上还是它那半场图。 */
   const QString old_path = m_log.path();
   const bool    old_open = m_log.isOpen();

   if (!m_log.beginAppend(csv_path, err))
   {
      QString back_err;
      if (old_open && !old_path.isEmpty())
         m_log.beginAppend(old_path, &back_err);
      return false;
   }

   /* ---- 句柄已经换好了, 下面全是内存里的赋值, 一步都失败不了 ------------------- */

   /* 已有进度连数值一起装进结果网格, 续扫一开始图上就有上半场。
    * 装进两个临时数组再换进来: csvLoadGrid 本来就是"整份覆写" (它先 assign 再填), 用临时
    * 数组只是让"哪一段会失败、哪一段不会"在代码上看得见。 */
   std::vector<char>   have;
   std::vector<double> watts;
   csvLoadGrid(text, m_p, &have, &watts);

   /* 走法在这里也重排一次: 补点该按这次选的走法走 (随机那两种还会洗一遍) */
   prepareRunPlan();
   m_endless = modeEndless(m_p.mode);

   m_order.clear();
   if (m_endless)
   {
      /* 「随机 (可重复)」的池子**永远是整片网格** —— 不管扫没扫过都进池子, 所以这里刻意
       * 不按 mask 过滤 (那是别的走法的"只补没采过的点")。残留数据照旧画在图上, 由上面的
       * m_done 重铺决定。 */
      m_order.resize(m_plan.size());
      std::iota(m_order.begin(), m_order.end(), 0);
   }
   else
   {
      /* **点列下标不是网格下标** (2026-10-11 修): mask 是按网格 `iy*m_nx+ix` 排的, 而 m_plan
       * 的下标是"走的第几个点" —— 蛇形在行内是反的 (row1 的第一个点是 ix=54), 随机那两种更
       * 是一整个置换。以前这里直接拿 `mask[i]` 配 `m_plan[i]`, 只在"整行整行地采过"时才恰好
       * 对得上 (行内是一个集合内的对折); 文件停在一行中间时它就会**重采已经采过的格、漏掉
       * 没采过的格**。走 (ix, iy) 换算一下才是那一格真正的下标。 */
      for (size_t i = 0; i < m_plan.size(); i++)
      {
         const Point &q = m_plan[i];
         const size_t cell = (size_t)q.iy * (size_t)m_nx + (size_t)q.ix;
         if (cell < mask.size() && !mask[cell])
            m_order.push_back((int)i);
      }
   }

   /* m_done **整份重铺**, 不是"把采过的格子贴上去" (2026-09-30): 打开态下换一份时, 新文件里
    * 没有的格子必须**变回未采** —— 留着上一份的值就是把两份数据的图拼在一起。mask 与 m_done
    * 同尺寸 (都是 nx*ny), 所以逐格赋值就是整份覆写。 */
   m_done.assign(m_done.size(), 0);
   for (size_t i = 0; i < mask.size() && i < m_done.size(); i++)
      m_done[i] = mask[i];
   m_have  = std::move(have);
   m_watts = std::move(watts);

   m_is_retest = false;
   m_cur       = -1;
   m_run_ms    = -1;      /* elapsed_ms 从这次接上的那一刻算起 */

   /* 这三行原本在 armRun 的收尾里 (与"走起来"同一口气), 装载时必须自己来 ——
    * 尤其 m_ord_i: pendingPoints() 是 m_order.size() - m_ord_i, 而它唯一被清零的地方就是
    * armRun 那一行。漏掉的话装载完"待补点数"会从上一轮的下标上接着算, 出负数 (画布左上角
    * 那行「N / M 点, 剩 K」是无条件读它的)。 */
   m_run_p   = m_p;       /* 装载这一份几何 = 后面两道重查的基线 */
   m_bad_wkc = 0;
   m_ord_i   = 0;
   m_load_epoch = m_zero_epoch;   /* 零点世代基线, beginLoadedRun 重查 */
   /* 这份文件的读数单位: 从表头读, 不看此刻开着的功率计 —— 离线看一份 CSV 时功率计可能
    * 根本没开, 而且用户之后改测量模式也不该改写这份旧数据的单位 */
   m_data_unit = QString::fromStdString(csvMeterUnit(text));

   enter(State::Loaded);
   return true;
}

/* 「打开 CSV」第二步: 操作员按了「继续」。
 *
 * 开工之前把**装载那一刻的两条前提**重查一遍。这两件事都能在"装载好、还没按继续"那段
 * 时间里变掉, 而 m_order 里那些 (ix, iy) 绑的就是它们:
 *   1. 几何 —— 界面那几项是锁着的, 这一道是控制器侧的兜底 (armRun 只查 runError(),
 *      **不查 m_order 的下标还对不对得上 m_plan**; runError = paramsError + 连续行进那条闸);
 *   2. 零点世代 —— 界面锁不住这个: 工作线程自己会在"沿用不了只好重取"那条路上搬零点,
 *      而零点一搬, 补的点就整体平移到别的物理位置, 却与上半场拼进同一张图。
 * 拦下时留在装载态 (一个字节不动), 接好线 / 重开一份再按一次就行。 */
bool ScanController::beginLoadedRun(QString *err)
{
   /* 两个来源 (2026-10-29): 打开一份 CSV 停在装载态, 或者上一轮被中止 (Aborted)。
    * 后者由 stageResumeAfterAbort 把 m_order 排成"没采过的点", 其余前提一字不差 ——
    * 所以这里**不分成两条路**, 只有下面那几句文案要分 (对着屏幕的人看到的是两件事)。 */
   const bool after_abort = (m_st == State::Aborted);

   if (m_st != State::Loaded && !after_abort)
      return fail(err, QStringLiteral("还没打开一份 CSV, 请先「打开 CSV」。"));

   /* **排在 sameGeom 与 armRun 前面** (2026-09-30): armRun 里同样有一句空 order 的拒绝,
    * 但它排在"未连接总线 / 不在 OP / 正在回零 / 功率计未打开"**之后** —— 打开一份采完的文件
    * 又恰好掉过线时, 屏幕上先看到的会是「未连接总线」, 一句与现象毫不相干的话。 */
   if (m_order.empty())
      return fail(err, after_abort
         ? QStringLiteral("这一轮的点已全部跑完, 没有可继续的点。请改用「重测选中点」。")
         : QStringLiteral("这份 CSV 的点已全部采完, 没有要补的点。请改用「重测选中点」。"));

   if (!sameGeom(m_run_p, m_p))
      return fail(err, after_abort
         ? QStringLiteral("中止之后几何被改过, 这一轮接不上了。请用「打开 CSV」补点。")
         : QStringLiteral("打开时那份几何已被改过, 请「中止」后重新打开这份 CSV。"));

   if (m_zero_epoch != m_load_epoch)
      return fail(err, after_abort
         ? QStringLiteral("中止之后零点被搬动过 (第 %1 次 → 第 %2 次), 这一轮接不上了。"
                          "请用「打开 CSV」补点。")
              .arg(m_load_epoch).arg(m_zero_epoch)
         : QStringLiteral("打开之后零点被搬动过 (第 %1 次 → 第 %2 次)。"
                          "请「中止」后重新打开这份 CSV。")
              .arg(m_load_epoch).arg(m_zero_epoch));

   return armRun(err);   /* 成功时 armRun 已经 startPoint → enter(Moving) */
}

bool ScanController::retest(int ix, int iy, QString *err)
{
   if (running())
      return fail(err, QStringLiteral("扫描进行中, 单点重测需等扫描停止。"));

   /* 打开一份 CSV 之后重测会把 m_order 换成那一个点 —— **"要补哪些点"当场没了, 一声不响**。
    * 而这里**特别容易漏**: 下面那句 !m_log.isOpen() 在装载态恰好**不成立** (追加句柄正开着),
    * 所以它不是这道闸。界面那边「重测选中点」是灰的。
    *
    * 判据是**有没有待补的点**, 不是"在不在装载态" (2026-09-30): 采完的文件里 m_order 本来就
    * 是空的, 没有集合可顶 —— 而那正是"打开一份旧数据、挑几格重测"这条用途 (用户原话:
    * 「扫完了可以重扫单点并把数据加在最后」)。界面那一侧的判据是同一个算式。 */
   if (loaded() && pendingPoints() > 0)
      return fail(err, QStringLiteral("已打开一份 CSV, 还有 %1 个点待补, 请先「继续」或「中止」。")
                            .arg(pendingPoints()));

   if (!m_log.isOpen())
      return fail(err, QStringLiteral(
         "当前没有进行中的一轮, 单点重测需要已打开的 CSV 文件, 无文件可追加。\n"
         "请先「开始扫描」或「打开 CSV」。"));

   if (!sameGeom(m_run_p, m_p))
      return fail(err, QStringLiteral(
         "区域 / 点数 / 每 mm 脉冲数已改动, 当前 (ix, iy) 已不是 CSV 中的那一点,\n"
         "追加会在一份文件里混入两个坐标。请把参数改回, 或另开一轮。"));

   if (ix < 0 || iy < 0 || ix >= m_nx || iy >= m_ny)
      return fail(err, QStringLiteral("格子 (%1, %2) 超出 %3×%4 的网格。")
                            .arg(ix).arg(iy).arg(m_nx).arg(m_ny));

   int k = -1;
   for (size_t i = 0; i < m_plan.size(); i++)
   {
      if (m_plan[i].ix == ix && m_plan[i].iy == iy)
      {
         k = (int)i;
         break;
      }
   }
   if (k < 0)
      return fail(err, QStringLiteral("网格中找不到 (%1, %2)。参数可能刚被改动。")
                            .arg(ix).arg(iy));

   m_order.assign(1, k);
   m_is_retest = true;

   if (!armRun(err))
   {
      m_is_retest = false;
      return false;
   }
   return true;
}

void ScanController::pause()
{
   if (!running() || m_st == State::Paused)
      return;

   stopMotion();

   /* 连续行进 (2026-10-29, §54): 当前格那半份候选丢掉 —— 它是在"停之前"的位置上采的,
    * 留着会与重走这一格之后的那一笔混成一格 (一格只出一行)。已写出的行不动。
    * m_cur 此刻就是当前格 (beginTraverse/syncOnFlyCell 一直维持着), 所以 resumeRun 那句
    * startPoint(m_cur) 不用改; 这里只记住"从这一格接着走"。 */
   if (m_onfly)
   {
      /* 候选整段丢掉: 停之前采的那些值, 与重走这一段之后采到的候选混在一格,
       * 分母/位置都对不上。已写出的行不动。 */
      clearOfCands();
      m_of_started = m_of_at_end = m_of_stop_wait = false;
      m_flush_deadline_ms = 0;
      m_leg_slot0  = m_leg_slot;
   }

   enter(State::Paused);
}

void ScanController::resumeRun()
{
   if (m_st != State::Paused)
      return;

   if (m_cur < 0)
   {
      enter(State::Done);
      emit runFinished(false);
      return;
   }

   /* 重新走完当前点并重新采样: 从半截接着采会写进位置还没停稳的数 */
   startPoint(m_cur);
}

void ScanController::abort(const QString &why)
{
   abortInternal(why, false);
}

void ScanController::abortInternal(const QString &why, bool automatic)
{
   /* 装载态 = **放弃这次打开**, 不是"中止一轮" (2026-09-29)。一个点都没跑过, 所以:
    * 关掉追加句柄、丢掉要补的点、把结果数组清干净 (否则「放弃打开 → 开始扫描」之后,
    * 图上这一轮还没测过的格子画的是那份被放弃文件里的值 —— rebuildPlan 几何没变就提前
    * return, start() 只重排 m_order, 那三个数组谁都不会替它清), 回到 Idle。
    * **不发 runFinished**: 那一路的槽会弹「扫描已结束 (未完成)」, 而这里没有"结束"可言。
    * 2026-09-30 起这一段搬进 resetRunState() (与 newFile() 共用), 做的还是这几件事。 */
   if (m_st == State::Loaded)
   {
      resetRunState();
      enter(State::Idle);
      return;
   }

   if (!running())
   {
      if (automatic && !why.isEmpty())
         emit autoAborted(why);
      return;
   }

   stopMotion();

   /* 连续行进那一路的段与候选一起扔掉: 中止之后这一轮不会再走了 (重测 / 下一轮 armRun
    * 会重填)。m_cur 照旧在下一行归 -1, 这里只清"还剩几段、手上有哪一笔" */
   m_onfly = false;
   m_legs.clear();
   m_leg_i = 0;
   m_leg_slot = m_leg_slot0 = 0;
   clearOfCands();
   m_of_started = m_of_at_end = m_of_stop_wait = false;
   m_flush_deadline_ms = 0;
   /* 滞后统计**留着**: 中止之后界面上还能看到这一次的滞后; 下一轮 armRun 清。
    * m_lag_on 也不在这里关 —— onTheFly() 已经为假, 状态栏那一句不会显示。 */

   m_cur = -1;

   /* 中止之后**留下接着扫的路** (2026-10-29, 用户原话「出现中止后让我可以直接点击继续」):
    * 把没采过的点排成一份清单, 文件句柄与三个结果数组一个都不动。**只预备, 不启动** ——
    * 滑台一步都不许因为"中止"而自己动起来, 开动是操作员按「继续」的事。 */
   stageResumeAfterAbort();
   enter(State::Aborted);

   /* 不关文件: 中止之后常要单点重测, 而重测就是往这个文件里追加 (每行都已 flush)。
    * 「重测」走的是 m_log 手上那个句柄, 与路径框写着什么无关 —— 所以下面那件事安全。 */
   m_stale_csv_name = true;   /* 见 takeStaleCsvName() */

   if (automatic && !why.isEmpty())
      emit autoAborted(why);
   emit runFinished(false);
}

/* 中止之后把"还剩哪些点"排好 (2026-10-29)。
 *
 * 口径与 loadResume 的后半段**逐字一致**: 那边是从 CSV 里读回一张 mask 再按 m_plan 顺序
 * 挑出 mask 为 0 的格; 这里手上就有那张 mask —— 它就是 m_done (走过 = 写过一行, 两者
 * 由 logAndMark 一处同时更新)。于是「打开一份 CSV 接着补」与「中止之后接着扫」在控制器
 * 里是**同一件事**, 走同一个 beginLoadedRun, 没有第二条无人看守的旁路。
 *
 * ★ 下标必须是 **m_plan 的下标**, 网格下标只用来查 m_done。两者在蛇形与随机那几种里
 *   根本不是一个东西 (2026-10-11 那次修的就是拿 mask[i] 配 m_plan[i])。
 * ★ 中止那一刻正在走的那一格**不在 m_done 里** —— logAndMark 没跑过, CSV 里也没有它 ——
 *   所以它自然落在这份清单里, 接着扫会把它整个重走一遍 (半份采样已在 stopMotion 里丢了)。
 */
void ScanController::stageResumeAfterAbort()
{
   m_ord_i      = 0;
   m_run_ms     = -1;          /* CSV 的 elapsed_ms 从接上的那一刻重算 (与 loadResume 同) */
   m_bad_wkc    = 0;
   m_load_epoch = m_zero_epoch;

   if (m_is_retest)
   {
      /* 单点重测: m_order 本来就是那一个点, 而它没写进 CSV —— 接着把它走完就是「继续」。
       * 这一支**不能**按 m_done 重排: 重测的往往正是早就采过的那一格, m_done 已经是 1。 */
      return;
   }

   if (m_endless)
   {
      /* 「随机 (可重复)」的池子永远是整片网格 (与 loadResume 同一个理由: 那一轮没有
       * "采完了"这回事, 按 m_done 过滤会把池子越扫越小) */
      m_order.resize(m_plan.size());
      std::iota(m_order.begin(), m_order.end(), 0);
      return;
   }

   m_order.clear();
   for (size_t i = 0; i < m_plan.size(); i++)
   {
      const Point &q    = m_plan[i];
      const size_t cell = (size_t)q.iy * (size_t)m_nx + (size_t)q.ix;
      if (cell < m_done.size() && !m_done[cell])
         m_order.push_back((int)i);
   }
}

void ScanController::beginReading()
{
   m_nsamp = 0;
   m_acc   = 0.0;

   /* 这一个点的收尾期限。采样按连续读数那个「间隔」一笔笔到齐, N 笔至少要 N 个间隔,
    * 再给一整笔的余量 (第一笔可能要等下一次排拍) —— 加上 meter_timeout_ms 那一段,
    * 于是"一笔都没到齐"与"到齐了但源卡住"两种情况都等得起。
    * 这个数是**算出来的**: 它跟着「间隔」走, 而「间隔」是界面上那个旋钮 (见 Params) */
   m_read_budget_ms = (int64_t)m_p.meter_timeout_ms
                    + (int64_t)std::max(1, m_p.samples_per_point) * (int64_t)m_p.meter_interval_ms;
   m_deadline_ms = m_now_ms + m_read_budget_ms;

   enter(State::Reading);
}

void ScanController::feedMeterSample(int64_t ms, double watts, bool ok)
{
   /* 连续行进 (2026-10-29, §54; 滞后补偿 2026-12-01): 一格只留**离格中心最近**的那一笔。
    *
    * 位置: 源能报设备时间戳时 (Ophir), ms 是**测量时刻**, 从位置历史里查那一刻的轴位置;
    * 否则 (模拟源) 仍取"到齐那一刻"的遥测 —— 原来的行为。
    *
    * 候选按**补偿后的位置属于哪一格**存, 而不是"当前格": 滞后意味着这一笔的测量点在
    * 指针后面, 指针要晚 m_lag_ms 才走到它; 段内每格一份候选 (m_of_cand), 指针走到时再收。
    *
    * ok = false 的一笔直接丢: 那一格没有候选, 收尾时写 ok=false (与逐点停同一个口径)。 */
   if (m_st == State::Traversing)
   {
      if (!ok)
         return;

      int32_t px = 0, py = 0;
      int64_t wall_ms = 0;
      bool have_pos = false;
      if (m_lag_on && ms > 0)
         have_pos = posAt(ms, &px, &py, &wall_ms);
      if (!have_pos)
      {
         const BusTelem t = m_bus->telemetry();
         px = t.ax[0].pos;
         py = t.ax[1].pos;
         wall_ms = QDateTime::currentMSecsSinceEpoch();
      }

      /* 观测到的总年龄: 到齐 (本拍) - 测量时刻. 格子指针的延迟只增 */
      if (m_lag_on && ms > 0)
         noteLag(m_now_ms - ms);

      /* 指针也按延迟位置推进 (tick 顶部已做一次; 这里补一次, 采样可能刚跨过格界) */
      syncOnFlyCellDelayed(m_bus->telemetry());

      /* **不能加 `!m_of_started` 这道条件**: 行首那一笔正是在 m_of_started 之前到的,
       * 它既是第 0 格的候选, 也是"可以下发段尾目标了"的信号 (见 tick) */
      if (m_leg_i >= m_legs.size() || m_leg_slot >= m_legs[m_leg_i].size())
         return;

      const std::vector<int> &leg = m_legs[m_leg_i];
      const int slot = ofSlotForPos(leg, px, py);
      if (slot < 0 || (size_t)slot < m_leg_slot || m_of_cand.size() != leg.size())
         return;                 /* 不属于本段 / 这一格已经收掉了 */

      const Point &pt = m_plan[(size_t)leg[(size_t)slot]];

      /* 中心窗口已由 ofSlotForPos 查过 (两轴都查, 距离取较大者); 这里只算候选距离。
       * 窗口防的是续扫留下的空洞格 —— 两个待补格之间隔着已采格时, 那一笔按中点分界
       * "属于"待补格, 但实际值取自隔壁半格之外。 */
      const int64_t dx = std::abs((int64_t)px - (int64_t)pt.x_pul);
      const int64_t dy = std::abs((int64_t)py - (int64_t)pt.y_pul);
      const int64_t d  = std::max(dx, dy);

      OfCand &c = m_of_cand[(size_t)slot];
      if (!c.have || d < c.dist)
      {
         c.have     = true;
         c.watts    = watts;
         c.dist     = d;
         c.pos[0]   = px;
         c.pos[1]   = py;
         c.unix_ms  = wall_ms;
         /* 与 finishPoint 同一条: 两个时间字段从同一个时刻来 */
         c.time     = isoOf(QDateTime::fromMSecsSinceEpoch(wall_ms)).toStdString();
      }

      /* 段尾那次"停稳之后再等一笔": 只认**最后一格**那一笔. 指针在位滞后,
       * "当前格"可能还在最后一格后面 —— 拿它清这一面旗会让段尾提前收. */
      if ((size_t)slot + 1 == leg.size())
         m_of_stop_wait = false;
      return;
   }

   /* 不在读数期间到齐的采样 (移动/停留/暂停/收尾之后) 属于曲线上那条流, 不属于任何一个点。
    * 这一道守卫是"上一个点的数混进下一个点"的唯一防线 —— 少了它, 停止/暂停之前手上那半份
    * 会被算进重走的那一点, 而且不报错 */
   if (m_st != State::Reading)
      return;

   /* 没要回来的那一笔: 不算进平均, 也不当场判死 —— 期限到了自然收尾成 ok=false */
   if (!ok)
      return;

   m_acc += watts;
   m_nsamp++;

   if (m_nsamp < m_p.samples_per_point)
      return;

   m_acc /= (double)m_nsamp;
   finishPoint(true, std::string());
}

void ScanController::finishPoint(bool ok, const std::string &flags)
{
   if (m_cur < 0 || (size_t)m_cur >= m_plan.size())
   {
      abortInternal(QStringLiteral("内部错误: 收尾时当前点下标越界。"), true);
      return;
   }

   const Point &pt   = m_plan[(size_t)m_cur];
   const BusTelem t  = m_bus->telemetry();

   Row r;
   r.index        = m_cur;
   r.pt           = pt;
   r.watts        = ok ? m_acc : 0.0;
   r.ok           = ok;
   r.flags        = flags;
   r.pos_x_pul    = t.ax[0].pos;
   r.pos_y_pul    = t.ax[1].pos;
   r.spread_x_pul = m_spread[0];
   r.spread_y_pul = m_spread[1];
   /* 两个时间字段从**同一个** QDateTime 来 (2026-09-30): 分两次 currentDateTime() 会跨秒 ——
    * unix_ms 落在 …:29.998 而 time_local 落在 …:30, 于是那一行自己跟自己对不上 */
   const QDateTime now = QDateTime::currentDateTime();
   r.unix_ms      = now.toMSecsSinceEpoch();
   r.time_local   = isoOf(now).toStdString();
   r.elapsed_ms   = (m_run_ms >= 0) ? (m_now_ms - m_run_ms) : 0;

   if (!logAndMark(r))
      return;

   advance();
}

/* finishPoint / finishOnFlyCell 共用的那一段 (2026-10-29)。**两处必须同源**: 一行怎么落盘、
 * 怎么写进三个结果数组、怎么通知画布, 只有这一份 —— 分成两套的话, 连续行进那一路迟早漏掉
 * 其中一个 (那正是"图上这一格没变色、CSV 里却有"这类静默错的来源)。
 *
 * 返回 false = 写失败且已经 abort; 调用方**必须当场 return**, 不许接着 advance()。 */
bool ScanController::logAndMark(Row &r)
{
   if (m_is_retest)
      r.flags = r.flags.empty() ? std::string("retest") : (r.flags + "|retest");

   if (!m_log.isOpen() || !m_log.append(r))
   {
      abortInternal(QStringLiteral("CSV 写入失败, 已自动中止 (此后数据丢失): %1")
                       .arg(m_log.lastError()), true);
      return false;
   }

   const size_t cell = (size_t)r.pt.iy * (size_t)m_nx + (size_t)r.pt.ix;
   if (cell < m_done.size())
   {
      m_done[cell] = 1;
      if (r.ok)
      {
         m_have[cell]  = 1;
         m_watts[cell] = r.watts;
      }
   }

   emit pointLogged(r.pt.ix, r.pt.iy, r.ok);
   return true;
}

void ScanController::advance()
{
   m_cur = -1;

   if (!m_is_retest)
   {
      m_ord_i++;

      if (m_ord_i < m_order.size())
      {
         startPoint(m_order[m_ord_i]);
         return;
      }
   }

   /* 「随机 (可重复)」: 这一遍点列走完**不判 Done**, 把点列重洗一遍接着走 —— 这一轮永远
    * 到不了头, 只有「暂停」「中止」能停 (用户要的"不管扫没扫过都进随机池子, 不停歇地扫")。
    * 洗的是 m_plan 本身, 而 m_order 是它的下标全集, 于是新顺序自动覆盖整片网格。此刻
    * m_cur 还是 -1 (函数第一行), 不在任何点上, 换顺序不会让谁指错格子。
    *
    * **它必须住在这儿, 不能搬到上面那句 `m_ord_i++` 之后**: 那样就成了"每走完一个点就重洗、
    * 再从 m_order[0] 起步", 也就是**每次独立抽一个点** —— 那不是用户选的 (他要的是"洗一遍
    * 走一遍, 走完再洗"), 而且集齐整片网格要多花近四倍的点 (25 格 ≈ 95 次抽取)。
    * 自检里"走完第一遍恰好 25 个点"那一条钉的就是这个位置。
    *
    * `!m_is_retest` 不能省: 单点重测走完也落到这儿, 而它是**一个点**, 不该把整轮重开。
    * (重测之前可能刚跑过一轮可重复, 那时 m_endless 还是 true。) */
   if (m_endless && !m_is_retest)
   {
      shufflePlan(&m_plan, m_seed++);
      m_ord_i = 0;
      startPoint(m_order[0]);
      return;
   }

   /* 走完了 (整轮或单点重测)。收尾那一段与连续行进的 advanceLeg 共用 */
   finishRun();
}

/* advance() 与 advanceLeg() 的收尾 (2026-10-29)。这一轮结束: 关的是"要写的那一份"这个概念,
 * **文件句柄不关** —— 重测还要往同一个文件追加 (那一句见下面)。 */
void ScanController::finishRun()
{
   m_cur       = -1;
   m_is_retest = false;
   m_endless   = false;      /* 这一轮已经收掉, endless() 不许对着一轮过去的事点头 */

   /* 连续行进那几个指针一起清: 下一轮 armRun 会重填, 但"这一轮还剩几段"不许留在成员里
    * 让人误读 (界面那边 onTheFly() 在下一轮开扫前报的还是旧值也一样是假线索) */
   m_onfly = false;
   m_legs.clear();
   m_leg_i = 0;
   m_leg_slot = m_leg_slot0 = 0;
   clearOfCands();
   m_of_started = m_of_at_end = m_of_stop_wait = false;
   m_flush_deadline_ms = 0;
   /* 滞后统计留到下一轮 armRun 再清: 跑完之后界面/自检还要读这一次的估计值 */

   /* 点列清掉 (2026-09-30)。单点重测走完之后 m_order 是 {k} 而 m_ord_i 是 0 (重测那一路
    * 跳过上面那句 m_ord_i++), 于是 pendingPoints() 报 **1** —— 画布左上角那行「N / M 点,
    * 剩 K」是无条件读它的, 每次重测之后都会多出一句"剩 1 个点"。而这一轮起它还成了
    * 「继续」与「重测」两个按钮的判据, 留着一个假的数会给下一个人假的线索。
    * start() 与 retest() 都会重填 m_order, 所以清掉安全。 */
   m_order.clear();
   m_ord_i = 0;

   /* 本轮那份文件不再是"要写的目标"了 —— 窗口那个路径框得换成新的时间戳名, 否则再按
    * 「开始扫描」会把它截断 (见 takeStaleCsvName) */
   m_stale_csv_name = true;

   enter(State::Done);
   emit runFinished(true);
}

/* ================= 连续行进 (2026-10-29, docs/scan_sweep.md §54) =================
 *
 * 一套"段" (leg): 待扫的格子按扫描顺序排成一条**直线**。行那两种里一段就是一行, 两种环形
 * 里一段是矩形的一条边 (同轴同向, 拐角断段, 见 buildSpiralLegs)。状态机在段里只做三件事:
 *   1. 段首停在中心, 等一笔采样 (段首本来就要停, 不多一次停车);
 *   2. 下发段尾目标, 整段不停车地走; 采样照常到齐, 每格只留离中心最近的那一笔;
 *   3. 段尾停在中心, 再等一笔"停稳之后到齐"的采样, 然后换段。
 *
 * 为什么段首/段末要等一笔: 那两处滑台本来就停着, 而"最近的一笔"在没有停住的时候只能取到
 * 半个采样间隔以内的近似 —— 停住之后到齐的那一笔位置就是中心, 不用白不用。
 */

void ScanController::beginTraverse()
{
   /* 兜一道: 调用方 (tick 的 Moving 分支) 只看 m_onfly。段是空的说明 armRun 与这里对不上,
    * 按逐点停的老路走, 总比在 GUI 线程里越界读好 */
   if (!m_onfly || m_leg_i >= m_legs.size() || m_legs[m_leg_i].empty())
   {
      enter(State::Dwelling);
      m_deadline_ms = m_now_ms + m_p.dwell_ms;
      if (m_now_ms >= m_deadline_ms)
         beginReading();
      return;
   }

   m_leg_slot = m_leg_slot0;
   m_cur      = m_legs[m_leg_i][m_leg_slot];

   /* 这一段每格一份候选 (滞后补偿后, 采样可能属于后面的格) */
   m_of_cand.assign(m_legs[m_leg_i].size(), OfCand{});

   m_of_started   = false;
   m_of_at_end    = false;
   m_of_stop_wait = false;

   /* 行首等第一笔的期限: 与「读一个点」的预算同一个口径 (超时 + 一个间隔)。到不了也不卡死,
    * 照旧下发段尾目标 —— 那一格会以"没有采样"收尾 (ok=0) */
   m_flush_deadline_ms = m_now_ms + (int64_t)m_p.meter_timeout_ms
                       + (int64_t)m_p.meter_interval_ms;

   enter(State::Traversing);
}

void ScanController::issueTraverseTarget()
{
   const std::vector<int> &leg = m_legs[m_leg_i];
   const Point &last = m_plan[(size_t)leg.back()];
   const BusTelem t  = m_bus->telemetry();

   m_issued[0] = last.x_pul;
   m_issued[1] = last.y_pul;
   m_issued_ms[0] = m_issued_ms[1] = m_now_ms;
   m_want_ok[0] = m_want_ok[1] = false;

   m_bus->setTarget(0, last.x_pul);
   m_bus->setTarget(1, last.y_pul);

   /* 段尾不需要稳定窗口: 到位即收 (0)。at_target 在整行移动期间一直是 false,
    * ArrivalJudge 那个"先看到一次 false"的开窗条件已经满足 */
   const int32_t tol = posTolPul(m_p);
   m_judge[0].begin(last.x_pul, tol, 0, m_now_ms);
   m_judge[1].begin(last.y_pul, tol, 0, m_now_ms);

   /* 走不到就中止的最后期限。**比 startPoint 那条宽**: 一段可能是一整行 (几十上百毫米),
    * 而那条只有 120 s 的上限。多给的 60 s 是行末减速与调度抖动的余量 */
   int64_t dx = std::abs((int64_t)last.x_pul - (int64_t)t.ax[0].pos);
   int64_t dy = std::abs((int64_t)last.y_pul - (int64_t)t.ax[1].pos);
   int64_t d  = std::max(dx, dy);
   int64_t ms = (m_p.speed_pul_s > 0) ? (d * 1000 / (int64_t)m_p.speed_pul_s) : 0;
   ms += 60000;
   if (ms < 30000)
      ms = 30000;
   m_move_deadline_ms = m_now_ms + ms;

   m_flush_deadline_ms = 0;
   m_of_started        = true;
}

int ScanController::legAxis(const std::vector<int> &leg) const
{
   /* 段的轴由**头两格**定: buildSpiralLegs 建段时就是拿这一对定下方向的, 段内其余各步
    * 必须与它同轴同向 (不同就断段了)。行那两种同理 —— 一行之内 iy 不变, 差的一定是 ix。 */
   if (leg.size() < 2)
      return -1;
   const int a = leg[0];
   const int b = leg[1];
   if (a < 0 || b < 0 || (size_t)a >= m_plan.size() || (size_t)b >= m_plan.size())
      return -1;

   const Point &pa = m_plan[(size_t)a];
   const Point &pb = m_plan[(size_t)b];
   if (pa.iy == pb.iy && pa.ix != pb.ix)
      return 0;
   if (pa.ix == pb.ix && pa.iy != pb.iy)
      return 1;
   return -1;                     /* 同格 / 斜步: 判不出, 不猜 */
}

void ScanController::syncOnFlyCell(const BusTelem &t)
{
   if (!m_onfly || m_leg_i >= m_legs.size())
      return;

   const std::vector<int> &leg = m_legs[m_leg_i];
   const int ax = legAxis(leg);
   if (ax < 0)                    /* 单格段: 没有"走到下一格"可言, 段尾那笔照旧收尾 */
      return;

   const int32_t pos = t.ax[ax].pos;

   /* 判据写成**离谁更近**, 不写"坐标大于中点": 蛇形与同向都有从右往左走的那一行,
    * 环形还有往上 / 往左走的竖边横边, 按坐标大小判会永远不前进。槽位只许往前走
    * (滑台不会倒着扫)。
    *
    * 收尾会写 CSV —— finishOnFlyCell 写失败时内部已经 abort, 这里当场 return,
    * 后面的槽位不再动 */
   while (m_leg_slot + 1 < leg.size())
   {
      const Point &cur = m_plan[(size_t)leg[m_leg_slot]];
      const Point &nxt = m_plan[(size_t)leg[m_leg_slot + 1]];

      const int64_t c = (ax == 0) ? (int64_t)cur.x_pul : (int64_t)cur.y_pul;
      const int64_t n = (ax == 0) ? (int64_t)nxt.x_pul : (int64_t)nxt.y_pul;

      const int64_t dc = std::abs((int64_t)pos - c);
      const int64_t dn = std::abs((int64_t)pos - n);
      if (dn >= dc)
         break;

      static const OfCand kEmpty;
      const OfCand &cand = (m_leg_slot < m_of_cand.size()) ? m_of_cand[m_leg_slot] : kEmpty;
      if (!finishOnFlyCell(leg[m_leg_slot], cand))
         return;

      m_leg_slot++;
      m_cur       = leg[m_leg_slot];
      m_of_stop_wait = false;
   }
}

void ScanController::syncOnFlyCellDelayed(const BusTelem &t)
{
   if (!m_onfly || !m_lag_on || m_lag_ms <= 0)
   {
      syncOnFlyCell(t);
      return;
   }

   int32_t x = 0, y = 0;
   int64_t wall = 0;
   if (!posAt(m_now_ms - m_lag_ms, &x, &y, &wall))
   {
      syncOnFlyCell(t);
      return;
   }

   BusTelem td = t;
   td.ax[0].pos = x;
   td.ax[1].pos = y;
   syncOnFlyCell(td);
}

int ScanController::ofSlotForPos(const std::vector<int> &leg, int32_t px, int32_t py) const
{
   if (leg.empty())
      return -1;

   const int64_t halfx = (int64_t)std::llround(resX(m_p) * m_p.pulses_per_unit / 2.0);
   const int64_t halfy = (int64_t)std::llround(resY(m_p) * m_p.pulses_per_unit / 2.0);
   const int64_t tol   = (int64_t)posTolPul(m_p);

   int     best  = -1;
   int64_t bestd = 0;
   for (size_t k = 0; k < leg.size(); k++)
   {
      const Point &pt = m_plan[(size_t)leg[k]];
      const int64_t dx = std::abs((int64_t)px - (int64_t)pt.x_pul);
      const int64_t dy = std::abs((int64_t)py - (int64_t)pt.y_pul);
      if (dx > halfx + tol || dy > halfy + tol)
         continue;

      const int64_t d = std::max(dx, dy);
      if (best < 0 || d < bestd)
      {
         best  = (int)k;
         bestd = d;
      }
   }
   return best;
}

bool ScanController::finishOnFlyCell(int cell, const OfCand &c)
{
   if (cell < 0 || (size_t)cell >= m_plan.size())
   {
      abortInternal(QStringLiteral("内部错误: 连续行进收尾时格子下标越界。"), true);
      return false;
   }

   const Point &pt = m_plan[(size_t)cell];

   Row r;
   r.index        = cell;
   r.pt           = pt;
   r.ok           = c.have;
   r.watts        = c.have ? c.watts : 0.0;
   /* flags 记下"这一行是连续行进采的" —— ok=1 的行从前一律留空, 于是它是唯一能区分
    * "停下采的"与"走过采的"的记号。失败时多一句原因 (不含逗号, 它就是 CSV 的一列) */
   r.flags        = c.have ? std::string("onfly")
                           : std::string("onfly|连续行进未采到");
   r.spread_x_pul = 0;      /* 没有稳定窗口可量 —— 连续行进不停车, 极差没有意义 */
   r.spread_y_pul = 0;
   r.elapsed_ms   = (m_run_ms >= 0) ? (m_now_ms - m_run_ms) : 0;

   if (c.have)
   {
      /* 位置与时刻都取**那一笔采样** (补偿后是测量时刻/位置), 不是收尾这一刻 */
      r.pos_x_pul = c.pos[0];
      r.pos_y_pul = c.pos[1];
      r.unix_ms   = c.unix_ms;
      r.time_local = c.time;
   }
   else
   {
      /* Row 的约定: 采不到也要记位置。用收尾这一刻的遥测, 时间同一个 QDateTime */
      const BusTelem t = m_bus->telemetry();
      r.pos_x_pul = t.ax[0].pos;
      r.pos_y_pul = t.ax[1].pos;
      const QDateTime now = QDateTime::currentDateTime();
      r.unix_ms    = now.toMSecsSinceEpoch();
      r.time_local = isoOf(now).toStdString();
   }

   if (!logAndMark(r))
      return false;

   /* 进度与 pendingPoints() 靠它 (连续模式不走 advance(), 那句 m_ord_i++ 在那里)。
    * 单点重测不数 —— 与 advance() 的守卫同一条 */
   if (!m_is_retest)
      m_ord_i++;

   return true;
}

void ScanController::recordPos(int64_t ms, const BusTelem &t)
{
   PosHist h;
   h.ms      = ms;
   h.wall_ms = QDateTime::currentMSecsSinceEpoch();
   h.x       = t.ax[0].pos;
   h.y       = t.ax[1].pos;

   if (!m_pos_hist.empty() && m_pos_hist.back().ms == ms)
      m_pos_hist.back() = h;
   else
      m_pos_hist.push_back(h);

   while (m_pos_hist.size() > kPosHistMax)
      m_pos_hist.pop_front();
}

bool ScanController::posAt(int64_t ms, int32_t *x, int32_t *y, int64_t *wall_ms) const
{
   if (m_pos_hist.empty())
      return false;

   const PosHist &f = m_pos_hist.front();
   const PosHist &b = m_pos_hist.back();
   if (ms <= f.ms)
   {
      *x = f.x; *y = f.y; if (wall_ms) *wall_ms = f.wall_ms;
      return true;
   }
   if (ms >= b.ms)
   {
      *x = b.x; *y = b.y; if (wall_ms) *wall_ms = b.wall_ms;
      return true;
   }

   size_t lo = 0, hi = m_pos_hist.size() - 1;
   while (lo + 1 < hi)
   {
      const size_t mid = (lo + hi) / 2;
      if (m_pos_hist[mid].ms <= ms) lo = mid;
      else                           hi = mid;
   }

   const PosHist &a = m_pos_hist[lo];
   const PosHist &c = m_pos_hist[hi];
   if (c.ms == a.ms)
   {
      *x = a.x; *y = a.y; if (wall_ms) *wall_ms = a.wall_ms;
      return true;
   }

   const double f01 = (double)(ms - a.ms) / (double)(c.ms - a.ms);
   *x = a.x + (int32_t)std::llround(f01 * (double)(c.x - a.x));
   *y = a.y + (int32_t)std::llround(f01 * (double)(c.y - a.y));
   if (wall_ms != nullptr)
      *wall_ms = a.wall_ms + (int64_t)std::llround(f01 * (double)(c.wall_ms - a.wall_ms));
   return true;
}

void ScanController::noteLag(int64_t lag_ms)
{
   if (lag_ms < 0)    lag_ms = 0;
   if (lag_ms > 2000) lag_ms = 2000;

   m_lag_hist.push_back(lag_ms);
   while (m_lag_hist.size() > kLagHistMax)
      m_lag_hist.pop_front();

   /* 格子指针的延迟只增不减: 多等只是慢一点, 少等会把格提前收掉、丢掉还在路上的采样 */
   const int64_t want = lag_ms + 50;
   if (want > m_lag_ms)
      m_lag_ms = std::min<int64_t>(500, want);
}

int ScanController::lagEstimateMs() const
{
   const size_t n = m_lag_hist.size();
   if (n == 0)
      return 0;

   std::vector<int64_t> v(m_lag_hist.begin(), m_lag_hist.end());
   std::sort(v.begin(), v.end());

   /* p90 (下标 0..n-1); n 已经单独查过 0, 编译器不必再猜 v 的大小 */
   const size_t idx = (n - 1) * 9 / 10;
   return (int)v[idx];
}

void ScanController::clearOfCands()
{
   m_of_cand.clear();
}

void ScanController::advanceLeg()
{
   clearOfCands();
   m_of_started   = false;
   m_of_at_end    = false;
   m_of_stop_wait = false;
   m_flush_deadline_ms = 0;

   /* 三个指针一起归零: 段间那一次 startPoint 也会走 Moving, 中途暂停时 m_cur 就是新段
    * 第 0 格 —— 保持一致, resumeRun() 才不用另开一条路 */
   m_leg_slot = m_leg_slot0 = 0;
   m_leg_i++;

   if (m_leg_i < m_legs.size() && !m_legs[m_leg_i].empty())
   {
      startPoint(m_legs[m_leg_i][0]);   /* 回 Moving; 到位后 beginTraverse 接上 */
      return;
   }

   finishRun();
}

void ScanController::tick(int64_t now_ms)
{
   m_now_ms = now_ms;

   if (!running())
      return;

   /* 安全检查每个 tick 都跑, 包括暂停中 —— 暂停时驱动器仍可能报故障或撞限位 */
   const BusTelem t = m_bus->telemetry();
   recordPos(now_ms, t);   /* 连续行进的滞后补偿要用: 测量时刻 -> 那一刻的轴位置 */

   const QString bad = healthProblem(t);
   if (!bad.isEmpty())
   {
      abortInternal(bad, true);
      return;
   }

   switch (m_st)
   {
   case State::Paused:
      return;

   case State::Moving:
   {
      bool all = true;
      for (int i = 0; i < 2; i++)
      {
         std::string why;
         const ArrivalJudge::Verdict v = m_judge[i].feed(obsOf(t, i), m_now_ms, &why);
         if (v == ArrivalJudge::Verdict::Faulted)
         {
            abortInternal(fromStd(why), true);
            return;
         }
         if (v != ArrivalJudge::Verdict::Arrived)
            all = false;
         m_spread[i] = m_judge[i].spread();
      }

      if (m_now_ms > m_move_deadline_ms)
      {
         abortInternal(QStringLiteral(
            "未到位: 下发目标 (%1, %2) 已等待 %3 s, 实测位置 (%4, %5) 始终未进入容差 ±%6。\n"
            "可能原因: 机械卡住 / 被限位挡住 / 目标被量程夹掉。")
            .arg(m_issued[0]).arg(m_issued[1])
            .arg(m_state_ms >= 0 ? (m_now_ms - m_state_ms) / 1000 : 0)
            .arg(t.ax[0].pos).arg(t.ax[1].pos).arg(posTolPul(m_p)), true);
         return;
      }

      if (!all)
         return;

      /* 连续行进 (2026-10-29, §54): 到了行首就换一条路, 不再逐点停 —— 这一等
       * (settle_ms) 照旧算数, 它保证第一格采到的是机械站稳之后的中心那一笔 */
      if (m_onfly)
      {
         beginTraverse();
         return;
      }

      enter(State::Dwelling);
      m_deadline_ms = m_now_ms + m_p.dwell_ms;
      if (m_now_ms >= m_deadline_ms)          /* dwell = 0 时直接过 */
         beginReading();
      return;
   }

   case State::Dwelling:
      if (m_now_ms < m_deadline_ms)
         return;
      beginReading();
      return;

   case State::Reading:
      /* 手上"欠"的是采样笔数, 不是未决请求 —— 一笔都没到齐就一直等, 等到期限 */
      if (m_now_ms < m_deadline_ms)
         return;

      /* 记下到了几笔: 0 笔 = 这条流根本没在跑 (源没开 / 被 hold 住), 那是最常见的一种;
       * 报出来比只报一个时限有用。两处都不用逗号 (它要进 CSV 的 flags 列) */
      finishPoint(false, "功率计超时 " + std::to_string(m_read_budget_ms) + " ms (到 "
                         + std::to_string(m_nsamp) + "/"
                         + std::to_string(std::max(1, m_p.samples_per_point)) + " 笔采样)");
      return;

   case State::Traversing:
   {
      /* 位置的账先算: 跨过的格子当场收掉 (那一笔候选已经定了), 槽位只往前走。
       * 开了滞后补偿时用 "now - m_lag_ms" 的位置推进, 让指针晚一点收格 ——
       * 采样是测量时刻的位置, 指针追上之前那一格还要为它开着。 */
      syncOnFlyCellDelayed(t);
      if (m_leg_i >= m_legs.size() || m_legs[m_leg_i].empty())
         return;

      /* 行首: 停在中心等第一笔。等到 (或超期) 才下发段尾目标 —— 行内从此不停车 */
      if (!m_of_started)
      {
         const bool have0 = (m_leg_slot < m_of_cand.size() && m_of_cand[m_leg_slot].have);
         if (have0 || m_now_ms >= m_flush_deadline_ms)
            issueTraverseTarget();
         return;
      }

      bool all = true;
      for (int i = 0; i < 2; i++)
      {
         std::string why;
         const ArrivalJudge::Verdict v = m_judge[i].feed(obsOf(t, i), m_now_ms, &why);
         if (v == ArrivalJudge::Verdict::Faulted)
         {
            abortInternal(fromStd(why), true);
            return;
         }
         if (v != ArrivalJudge::Verdict::Arrived)
            all = false;
      }

      if (!all)
      {
         /* 期限从**下发段尾目标**那一刻算 (m_issued_ms), 不是从进 Traversing 算 ——
          * 后者还含着行首等采样那一段 */
         if (m_now_ms > m_move_deadline_ms)
         {
            abortInternal(QStringLiteral(
               "未到位: 下发目标 (%1, %2) 已等待 %3 s, 实测位置 (%4, %5) 始终未进入容差 ±%6。\n"
               "可能原因: 机械卡住 / 被限位挡住 / 目标被量程夹掉。")
               .arg(m_issued[0]).arg(m_issued[1])
               .arg((m_now_ms - m_issued_ms[0]) / 1000)
               .arg(t.ax[0].pos).arg(t.ax[1].pos).arg(posTolPul(m_p)), true);
         }
         return;
      }

      /* 段尾也停在中心: 再等一笔"停稳之后到齐"的采样 (有上限, 与行首同一条理由)。
       * 开了滞后补偿时把期限再放宽 m_lag_ms: 段尾那一笔也要等指针追上来。
       * m_of_at_end 防每拍重入 —— 不然每拍都把期限往后推, 永远等不到 */
      if (!m_of_at_end)
      {
         m_of_at_end    = true;
         m_of_stop_wait = true;
         m_flush_deadline_ms = m_now_ms + (int64_t)m_p.meter_timeout_ms
                             + (int64_t)m_p.meter_interval_ms
                             + (m_lag_on ? m_lag_ms : 0);
      }

      const std::vector<int> &leg = m_legs[m_leg_i];
      const bool at_last = (m_leg_slot + 1 >= leg.size());

      /* 延迟指针还没追到最后一格: 只要期限没到就继续等, 别提前把段收掉 */
      if (!at_last && m_now_ms < m_flush_deadline_ms)
         return;

      /* 最后一格还没有候选 (它那一笔可能还在滞后路上): 等它到, 或等期限.
       * 不能只看 m_of_stop_wait —— 行进途中当前格的采样会把它清掉, 而最后一格的值
       * 还没来; 那样段尾会以一格 ok=0 收尾 (2026-12-01 自检抓到的正是这个). */
      const bool last_have = (m_leg_slot < m_of_cand.size() && m_of_cand.back().have);
      if ((m_of_stop_wait || !last_have) && m_now_ms < m_flush_deadline_ms)
         return;

      /* 期限到仍没追到: 用实际段尾位置把指针推到最后 (中间格用它们自己的候选) */
      if (!at_last)
      {
         BusTelem te = t;
         syncOnFlyCell(te);
      }

      /* 把剩下的格逐格收掉. 正常只剩最后一格; 期限到而指针没追上时, 中间格也在这里收. */
      while (m_leg_slot < leg.size())
      {
         static const OfCand kEmpty;
         const OfCand &c = (m_leg_slot < m_of_cand.size()) ? m_of_cand[m_leg_slot] : kEmpty;
         if (!finishOnFlyCell(leg[m_leg_slot], c))
            return;               /* 写失败, 已经 abort */
         m_leg_slot++;
      }
      advanceLeg();
      return;
   }

   case State::Idle:
   case State::Aborted:
   case State::Done:
   /* Loaded 到不了这儿: 上面那句 if (!running()) 已经 return 了 —— 装载态没有扫描循环,
    * 安全检查归 armRun (按「继续」时把每一条重查一遍)。列在这里是让 switch 保持穷尽 */
   case State::Loaded:
      return;
   }
}

bool ScanController::externalWantChanged(const BusTelem &t, int axis, int32_t *seen)
{
   if (m_cur < 0)
      return false;

   /* 暂停时目标本来就不是下发值 (postStop 把 want := tgt), 必须放行, 否则一按
    * 暂停就被判成有人从旁路改了目标而自动中止 */
   if (m_st == State::Paused)
      return false;

   const int32_t w = t.ax[axis].want;
   if (seen != nullptr)
      *seen = w;

   const int32_t want = asClamped(m_issued[axis], t.range);

   /* 下发到 publish 之间差一个 2ms 周期, 先等自己的值登上去再比, 否则会把自己当成外部
    * 干预。等待必须有上限 (WANT_CONFIRM_MS): 没上限的话, 下发与登上去之间被人改了目标
    * 就永远认不出来 */
   if (!m_want_ok[axis])
   {
      if (w == want)
      {
         m_want_ok[axis] = true;
         return false;
      }
      return m_now_ms - m_issued_ms[axis] > WANT_CONFIRM_MS;
   }

   return w != want;
}

QString ScanController::healthProblem(const BusTelem &t)
{
   if (!t.connected)
      return QStringLiteral("总线已断开, 扫描自动中止。");

   if (!t.in_op)
      return QStringLiteral("已退出 OP 状态, 过程数据不可信, 扫描自动中止。");

   if (t.fault)
   {
      /* 6041h bit3 只说"有故障"; **说清是哪一个靠 603Fh** (ecatcmd::faulted_axes_text)。
       * 读不回来时那一句自己会说"还没读到 / 读不到", 不会编一个码出来 ——
       * 但这句自动中止是当场弹的, 那一刻码通常还没到, 所以中止窗口里那份"还没读到"
       * 是常态, 不是异常; 后面红横幅上会补上。 */
      const QString codes = ecatcmd::faulted_axes_text(t);

      return QStringLiteral("驱动器自报故障 (6041h bit3), 目标已冻结, 扫描自动中止%1")
                .arg(codes.isEmpty() ? QString()
                                     : QStringLiteral("。故障码: ") + codes);
   }

   /* WKC 不足 = 拔网线 / 掉了供电; 单帧抖动不值得中止, 连续 10 帧 (30Hz 下约 1/3 秒) 才认 */
   if (t.expected_wkc > 0 && t.wkc < t.expected_wkc)
   {
      m_bad_wkc++;
      if (m_bad_wkc >= 10)
         return QStringLiteral("工作计数器连续 %1 帧不足 (%2/%3), 过程数据不完整, 扫描自动中止。")
                   .arg(m_bad_wkc).arg(t.wkc).arg(t.expected_wkc);
   }
   else
   {
      m_bad_wkc = 0;
   }

   for (int i = 0; i < 2; i++)
   {
      const AxisTelem &a = t.ax[i];

      if (!a.valid || !a.mirror_ok)
         return QStringLiteral("轴%1 丢失过程数据帧, 位置为陈旧值, 扫描自动中止。").arg(i);

      if (!a.enabled)
         return QStringLiteral("轴%1 掉使能 (6041h bit2), 扫描自动中止。").arg(i);

      /* 这一条最可能真触发。后两句是现场诊断: bit11 报的是硬件限位信号有效, 未必真有
       * 个开关触发 (见 ecatworker.h) */
      if (a.limit_active)
         return QStringLiteral(
            "%1。\n"
            "%2。\n"
            "%3。\n"
            "扫描已自动中止, 已采的点不会重采。")
               .arg(QString::fromUtf8(ecatcmd::limit_hit_headline(t.di_invert)).arg(i))
               .arg(QString::fromUtf8(ecatcmd::limit_switch_text(
                       a.dig_known, a.dig_pos, a.dig_neg, t.di_invert)))
               .arg(QString::fromUtf8(ecatcmd::limit_hit_advice(
                       a.dig_known, a.dig_pos, a.dig_neg, a.dig_home, t.di_invert)));

      int32_t seen = 0;
      if (externalWantChanged(t, i, &seen))
         return QStringLiteral(
            "轴%1 的目标被外部改动 (当前 %2, 当前目标应为 %3)。\n"
            "扫描期间不允许手动干预, 已自动中止。")
            .arg(i).arg(seen).arg(asClamped(m_issued[i], t.range));
   }

   return QString();
}

}   /* namespace scan */
