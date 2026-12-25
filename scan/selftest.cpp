/*
 * scan/selftest.cpp —— 不需要硬件、不需要界面, 直接把扫描逻辑跑一遍
 *
 * 覆盖的到位的时序、暂停后从哪儿接、外部改目标、续扫补哪些点、撞限位停不停, 全是时序问题,
 * 跟总线没关系, 所以在 FakeBus 上能验。
 *
 * 时钟是手拨的: 状态机的 tick(now_ms) 由这个文件喂, 不是 QTimer, 于是那些"等 60ms 稳定
 * 窗口"的断言是确定的, 不受机器快慢影响。
 * 输出的组名与断言说明是中文 (按 UTF-8 打)。**"哪一条断言失败了"必须看得见** ——
 * 所以失败那一行除了断言说明, 还会把当时的参数原文一起打出来 (见 check 的 extra 参数),
 * 那才是回去查问题用的东西。
 *
 * 它不链 SOEM 也不链 Qt Widgets, 只有 Qt6::Core。
 */
#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QIODevice>
#include <QRegularExpression>   /* runlog 的行格式用正则钉住, 不靠肉眼 */
#include <QSettings>          /* 限位记录那几个键的**字面量**要钉住, 所以直接读一次盘 */
#include <QString>
#include <QTemporaryDir>
#include <QTimer>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "editgate.h"
#include "limitguard.h"
#include "meterlog.h"
#include "runlog.h"
#include "scanarrive.h"
#include "scancontroller.h"
#include "scanlog.h"
#include "scanplan.h"
#include "scanprefs.h"
#include "powermeter.h"

/* ecatcmd::BusRunStat 与那一族字段拼接函数住在 ecatworker.h 里 —— **本文件不编
 * ecatworker.cpp** (它不在 SCAN_COMMON_SRC 里), 所以那几条判据只有摆在头文件里才验得到。
 * 这是加这些函数时把它们放头文件的唯一理由 (与 unitFromDeviceInfo 同一条规矩)。
 * busview.h 其实已经把它带进来了, 这里显式再写一次: 用谁就 include 谁 */
#include "ecatworker.h"

/* test_ophir 那条腿要用 COM。这只是个头文件, 没有把 SOEM/Widgets 拖进来 ——
 * 本文件"不链 SOEM 也不链 Qt Widgets"那条不变量没破 */
#ifndef WIN32_LEAN_AND_MEAN
#  define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#  define NOMINMAX
#endif
#include <windows.h>
#include <objbase.h>

#include "ophircom.h"
#include "ophirmeter.h"

using namespace scan;

/* ---------------------------------------------------------------- 断言 */

static int g_fail = 0;
static int g_pass = 0;
static int g_skip = 0;
static const char *g_case = "";

/* 「这条没验」和「这条验失败了」是两回事, 报出来的数必须分开数。
 * 用在需要外部东西的那几条上 (目前只有真机功率计那条, 要这台机器装了 Ophir 的 StarLab):
 * 没装就标成 SKIP —— 它不是失败的, 但也不能算通过。 */
static void skipCase(const char *why)
{
   g_skip++;
   std::printf("  SKIP [%s] %s\n", g_case, why);
}

static void check(bool ok, const char *what, const std::string &extra = std::string())
{
   if (ok)
   {
      g_pass++;
      return;
   }
   g_fail++;
   std::printf("  FAIL [%s] %s", g_case, what);
   if (!extra.empty())
      std::printf("   -- %s", extra.c_str());
   std::printf("\n");
}

static void checkEq(long long got, long long want, const char *what)
{
   char buf[128];
   std::snprintf(buf, sizeof(buf), "got %lld, want %lld", got, want);
   check(got == want, what, buf);
}

static void checkNear(double got, double want, const char *what)
{
   char buf[160];
   std::snprintf(buf, sizeof(buf), "got %.9g, want %.9g", got, want);
   check(std::fabs(got - want) < 1e-6, what, buf);
}

static void caseBegin(const char *name)
{
   g_case = name;
   std::printf("%s\n", name);
}

/* ---------------------------------------------------------------- 假总线 */

/* 自己按速度往前推位置: pos 是跟出来的, 不是 setTarget 的瞬间就等于目标。 */
class FakeBus : public BusView
{
public:
   FakeBus()
   {
      t_.connected    = true;
      t_.in_op        = true;
      t_.naxis        = 2;
      t_.range        = 4000000;      /* 够大, 免得量程夹取混进别的断言 */
      t_.wkc          = 2;
      t_.expected_wkc = 2;
      for (int i = 0; i < 2; i++)
      {
         t_.ax[i].valid     = true;
         t_.ax[i].mirror_ok = true;
         t_.ax[i].enabled   = true;
         t_.ax[i].at_target = true;
         t_.ax[i].vel       = 20000;
         t_.ax[i].sw        = 0x0027;   /* 使能且无故障的常见位型 */
      }
   }

   BusTelem telemetry() const override { return t_; }

   void setTarget(int a, int32_t w) override
   {
      ntarget++;
      if (t_.range > 0)
      {
         if (w >  t_.range) w =  t_.range;
         if (w < -t_.range) w = -t_.range;
      }
      t_.ax[a].want = w;
      t_.ax[a].at_target = (t_.ax[a].want == t_.ax[a].tgt);
   }

   /* 只数下发次数: "一格都没走"最硬的一句是 nspeed == 0 —— armRun 在 startPoint() 之前
    * 就 setSpeed 两次, 所以"速度一次都没设过"等价于"压根没进 armRun"。单看 want 有歧义
    * (want 初值就是 0, 而 postStop() 也写 want) */
   void setSpeed(int a, uint32_t v) override { nspeed++; t_.ax[a].vel = v; }

   /* 与 EcatThread::doStop 同义: 目标就地冻住, **保持使能** */
   void postStop() override
   {
      for (int i = 0; i < 2; i++)
      {
         t_.ax[i].tgt = t_.ax[i].pos;
         t_.ax[i].want = t_.ax[i].tgt;
         t_.ax[i].at_target = true;
      }
   }

   /* 时间流逝 dt 毫秒 */
   void step(int dt_ms)
   {
      if (freeze_)
         return;

      for (int i = 0; i < 2; i++)
      {
         AxisTelem &a = t_.ax[i];

         /* 插值目标按速度追 want */
         if (a.want != a.tgt)
         {
            int64_t d = (int64_t)a.want - (int64_t)a.tgt;
            int64_t s = (int64_t)a.vel * dt_ms / 1000;
            if (s < 1)
               s = 1;

            if (d > 0) a.tgt += (int32_t)std::min<int64_t>(d, s);
            else       a.tgt -= (int32_t)std::min<int64_t>(-d, s);
         }

         /* 实际位置再追插值目标 —— 插值目标停了它也还得追。pos_lag 越大追得越慢。 */
         const int64_t div = (pos_lag_ms_ > 0) ? pos_lag_ms_ : 1;
         int64_t pd = (int64_t)a.tgt - (int64_t)a.pos;
         int64_t ps = (int64_t)a.vel * dt_ms / (1000 * div);
         if (ps < 1) ps = 1;

         if (pd > 0)      a.pos += (int32_t)std::min<int64_t>(pd, ps);
         else if (pd < 0) a.pos -= (int32_t)std::min<int64_t>(-pd, ps);

         a.at_target = (a.want == a.tgt);
      }
   }

   /* ---- 注入 ---- */
   void setFault(int i)        { t_.ax[i].fault = true; t_.fault = true; }

   /* 603Fh。**单独一个注入点**: 真实的码是故障沿之后一拍才到的, 所以"故障起来了但码还没到"
    * (UNREAD) 是常态 —— 测试要能各造出这三种状态 */
   void setFaultCode(int i, int code) { t_.ax[i].fault_code = code; }
   void setEnabled(int i, bool e) { t_.ax[i].enabled = e; }

   /* 撞限位。limit_active 走真判据 ecatcmd::limit_hit(), 与 publish() 同一条函数 —— 照抄一个
    * true 会把"sw 与 dig 谁说了算相反"那种不一致在测试里抹平, 而那正是该测的。 */
   void setLimit(int i, bool on)
   {
      if (on) t_.ax[i].sw |= EM_SW_INTLIMIT;
      else    t_.ax[i].sw &= (uint16_t)~EM_SW_INTLIMIT;
      recomputeLimit(i);
   }

   /* 「上位机侧取反」。总线级: 一次改全部轴。 */
   void setDiInvert(bool on)
   {
      t_.di_invert = on;
      for (int i = 0; i < EM_MAX_AXES; i++)
         recomputeLimit(i);
   }

   /* 三个限位开关本身 (60FDh)。dig_known 单独一个开关: 读不到时那三位也是 false。
    * 默认 unknown —— 真机上生效的 1A00h 里没有 60FDh。注入口给的是驱动器原始读数,
    * 与 publish() 一样先反相再存。 */
   void setDigKnown(int i, bool k) { t_.ax[i].dig_known = k; recomputeLimit(i); }
   void setDig(int i, bool home, bool pos, bool neg)
   {
      t_.ax[i].dig_known = true;
      t_.ax[i].dig_home  = t_.di_invert ? !home : home;
      t_.ax[i].dig_pos   = t_.di_invert ? !pos  : pos;
      t_.ax[i].dig_neg   = t_.di_invert ? !neg  : neg;
      recomputeLimit(i);
   }
   void setDropFrames(int i, bool d) { t_.ax[i].mirror_ok = !d; }
   void setWkc(int w)          { t_.wkc = w; }
   void setInOp(bool v)        { t_.in_op = v; }
   /* 总线正在回零 —— **只置会话那一位** (ScanController 那道闸读的就是它)。
    *
    * 逐轴的"是哪一根 / 什么方式"请用下面那个两参形式: 这里不替调用方挑一根, 因为挑哪一根
    * 是个有含义的选择, 而**"会话在跑"与"这一根在跑"是两件事** —— 这个形式故意只说出前者。
    * (真机上两者同源: publish() 从 m_homing / m_homing_mask 一处来。) */
   void setHoming(bool v)      { t_.homing = v; }

   /* 一根在回零 (会话 + 逐轴旗标一次置齐)。两根就在返回后调两次 —— 真机上"哪几根在回零"
    * 只有一个来源 (m_homing_mask), 所以这里也不给"分两次置出一个中间态"的机会。 */
   void setHoming(int axis, int method)
   {
      if (axis < 0 || axis >= EM_MAX_AXES)
         return;

      t_.homing                 = true;
      t_.ax[axis].homing        = true;
      t_.ax[axis].homing_method = method;
   }
   void freezeMotion(bool f)   { freeze_ = f; }
   void setPosLag(int ms)      { pos_lag_ms_ = ms; }
   void setRange(int32_t r)    { t_.range = r; }
   int32_t want(int i) const   { return t_.ax[i].want; }
   int32_t tgt(int i) const    { return t_.ax[i].tgt; }
   int32_t pos(int i) const    { return t_.ax[i].pos; }

   /* 下发计数器 (2026-09-29 加): 只给"装载了到底走没走"这一条用, 不参与假动力学 */
   int     ntarget = 0;
   int     nspeed  = 0;

private:
   /* 唯一一处把 sw / dig / 反转合成 limit_active 的地方 —— 与 publish() 同一个函数 */
   void recomputeLimit(int i)
   {
      const AxisTelem &a = t_.ax[i];
      t_.ax[i].limit_active = ecatcmd::limit_hit(a.sw, a.dig_known, a.dig_pos,
                                                 a.dig_neg, t_.di_invert);
   }

   BusTelem t_;
   bool     freeze_ = false;
   int      pos_lag_ms_ = 0;
};

/* ---------------------------------------------------------------- 假功率计 */

/* 回包不由 requestReading() 触发, 而由测试喂的时钟触发 —— 本文件没有事件循环, 时间是被手拨的:
 * 这里记下"该什么时候回", 由 rig 在拨表时放出来, 等价于一个几百毫秒延迟的真串口功率计。 */
class FakeMeter : public PowerMeter
{
public:
   QString kind() const override { return QStringLiteral("fake"); }
   /* tag() 是纯虚的 (powermeter.h): 进 CSV 的那个标识, 纯 ASCII */
   QString tag()  const override { return QStringLiteral("fake"); }
   bool open(QString *) override { m_open = true; return true; }
   void close() override         { m_open = false; }

   void requestReading() override
   {
      if (!m_open)
      {
         emit readingFailed(QStringLiteral("没开"));
         return;
      }
      /* 上一个还没回就又来一个 —— 这正是 powermeter.h 那条"同一时刻只允许一个未决请求"
       * 禁止的事。记下来: 测试靠它判"仲裁漏了一拍", 因为别的症状全是静默的
       * (真机上这一下会让一份回话分给两个调用方, 或者一边白等到超时) */
      if (armed_)
         overlaps_++;

      requests_++;
      armed_ = true;
      fails_ = fail_all_ || fail_next_;
      fail_next_ = false;
      due_   = now_ + latency_ms_;
   }

   void setNow(int64_t ms) { now_ = ms; }
   void setLatency(int ms) { latency_ms_ = ms; }
   void setValue(double v) { value_ = v; }
   void failNext()         { fail_next_ = true; }
   /* 整轮都失败 (源开着, 但每次回的都是失败)。连续行进那几条用它验"行首/行末等不到采样
    * 也不卡死" —— 与 failNext (只失败一次) 是两件事 */
   void setFailAll(bool f) { fail_all_ = f; }
   /* 每一笔成功读数在基值上再加 n × ramp (n = 第几笔)。缺省 0 = 常数, 既有用例全按常数写;
    * 连续行进那条用它把"每一笔"区分开, 才能断言"一格取的是某一笔, 不是几笔的平均" */
   void setRamp(double r)  { ramp_ = r; }
   /* 连续行进滞后补偿: 让这一笔假装是 age 毫秒之前量的。>0 时 hasSampleAge() 为真,
    * MeterLog 会把 sampled() 的 ms 推到"到齐 - age"; 模拟 Ophir 的设备时间戳。 */
   void setSampleAge(qint64 age) { age_on_ = true; age_ms_ = age; }
   bool   hasSampleAge() const override { return age_on_; }
   qint64 lastSampleAgeMs() const override { return age_on_ ? age_ms_ : -1; }

   /* 把到期的回包放出去。由 rig 在每个 tick 之后调用 */
   void pump(int64_t now)
   {
      now_ = now;
      if (!armed_ || now < due_)
         return;

      armed_ = false;
      if (fails_)
      {
         fails_ = false;
         emit readingFailed(QStringLiteral("模拟失败"));
         return;
      }

      readings_++;
      emit readingReady(value_ + ramp_ * (double)readings_);
   }

   int readings() const { return readings_; }
   /* 收到过几个请求 (与 readings 不同: 发了但还没回的那些只算在这里) */
   int requests() const { return requests_; }
   /* 上一个未决请求还没回, 就又收到了一个请求的次数。**正常必须恒为 0** */
   int overlaps() const { return overlaps_; }

private:
   double  value_      = 1.0;
   int64_t now_        = 0;
   int64_t due_        = 0;
   int     latency_ms_ = 60;
   int     readings_   = 0;
   int     requests_   = 0;
   int     overlaps_   = 0;
   bool    armed_      = false;
   bool    fails_      = false;
   bool    fail_next_  = false;
   bool    fail_all_   = false;
   double  ramp_       = 0.0;
   bool    age_on_     = false;
   qint64  age_ms_     = 0;
};

/* ---------------------------------------------------------------- 台架 */

struct Rig
{
   FakeBus        bus;
   FakeMeter      meter;
   MeterLog       mlog;
   ScanController ctrl { &bus, &meter };
   int64_t        now = 1000;

   /* 采样按"到齐那一刻状态机在哪个状态"分桶。**只有 fed_read 里的采样能进一个点** ——
    * 另外几桶全是"这一个不属于任何一个点"的证据 (见 ScanController::feedMeterSample) */
   int fed_move  = 0;
   int fed_read  = 0;
   int fed_pause = 0;
   int fed_trav  = 0;
   int fed_other = 0;

   /* 每一笔喂进状态机的采样都记一笔 (时刻 / 值 / 那一刻的位置 / 状态)。
    * 连续行进那条断言要用它: "这一格的值是**某一笔**采样, 且那一笔发生在它写下的位置上"
    * —— 只看 cellValue 分不出"取了一笔"与"几笔的平均" */
   struct FedSample
   {
      int64_t ms;
      double  w;
      int32_t pos0;
      int32_t pos1;
      ScanController::State st;
   };
   std::vector<FedSample> fed_hist;

   Rig()
   {
      meter.setNow(now);
      meter.setLatency(60);
      meter.open(nullptr);

      /* 连续读数那一路。2026-09-29 起它是**唯一**向功率计发请求的人 (功率计"同一时刻只有
       * 一个未决请求"那条约束现在只剩一个发起方), 而扫描点从这条流里取数 */
      mlog.tick(now);            /* 先把钟对齐, 再挂源 (与 MeterRig 构造同一个理由) */
      mlog.setSource(&meter);
      QString e;
      mlog.start(MeterLog::kDefaultIntervalMs, &e);

      /* 记桶与喂数写在**同一个 lambda 里**, 顺序就写在脸上: 先按此刻的状态记一笔, 再交给
       * 状态机。分成两个 connect 的话, 谁先谁后靠连接顺序, 那是看不见的约定 */
      QObject::connect(&mlog, &MeterLog::sampled,
                       [this](int64_t ms, double w, bool ok) {
                          const BusTelem t = bus.telemetry();
                          fed_hist.push_back(FedSample { ms, w, t.ax[0].pos,
                                                         t.ax[1].pos, ctrl.state() });
                          switch (ctrl.state())
                          {
                          case ScanController::State::Reading:    fed_read++;  break;
                          case ScanController::State::Traversing: fed_trav++;  break;
                          case ScanController::State::Moving:
                          case ScanController::State::Dwelling:   fed_move++;  break;
                          case ScanController::State::Paused:     fed_pause++; break;
                          default:                                fed_other++; break;
                          }
                          ctrl.feedMeterSample(ms, w, ok);
                       });

      ctrl.tick(now);            /* 让状态机的钟和这里的钟对齐, 再开始 */
   }

   /* 拨一格表: 机械走 → 连续读数那一拍 → 状态机看一眼。
    * 顺序是这一轮的意思所在: 采样**先**到 (可能正落在读数期间), 状态机再看一眼 */
   void stepOnce(int dt = 20)
   {
      bus.step(dt);
      meter.setNow(now);
      mlog.tick(now);
      meter.pump(now);
      ctrl.tick(now);
      now += dt;
   }

   /* 这三个都要先对齐时钟 —— 状态机记的是**最近一次 tick 的时刻**,
    * 而 start/resume/retest 都会拿它算期限 (见 scancontroller.cpp 的 startPoint) */
   bool startScan(const QString &csv, QString *err)
   {
      ctrl.tick(now);
      return ctrl.start(csv, err);
   }

   /* 2026-09-29 起续扫拆成两步, 这个助理走的是**老路**的一口气 (读入 + 立刻开跑),
    * 既有用例钉的就是"读入 + 启动"这条语义, 所以这里合成一行, 断言一个字不用改。
    * 只读入不开跑那一条路见下面的 loadOnlyScan() */
   bool resumeScan(const QString &csv, bool accept, QString *err, QString *why)
   {
      ctrl.tick(now);
      if (!ctrl.loadResume(csv, accept, err, why))
         return false;
      return ctrl.beginLoadedRun(err);
   }

   /* 只装载: 选完文件把数据读进来, 一步不走 (State::Loaded) */
   bool loadOnlyScan(const QString &csv, QString *err, QString *why = nullptr)
   {
      ctrl.tick(now);
      return ctrl.loadResume(csv, false, err, why);
   }

   bool beginLoadedRun(QString *err)
   {
      ctrl.tick(now);
      return ctrl.beginLoadedRun(err);
   }

   bool retestAt(int ix, int iy, QString *err)
   {
      ctrl.tick(now);
      return ctrl.retest(ix, iy, err);
   }

   /* 一直拨到条件成立, 或超时。返回是否成立 */
   bool runUntil(const std::function<bool()> &done, int64_t max_ms = 60000, int dt = 20)
   {
      const int64_t stop = now + max_ms;
      while (now < stop)
      {
         stepOnce(dt);
         if (done())
            return true;
      }
      return done();
   }

   bool runToIdle(int64_t max_ms = 120000)
   {
      return runUntil([this] { return ctrl.state() == ScanController::State::Done
                                   || ctrl.state() == ScanController::State::Aborted; }, max_ms);
   }

   /* 小网格, 跑得快: 2×2 单位 @ 5 点 → 分辨率 0.5 → 5×5 = 25 点 */
   static Params smallParams()
   {
      Params p;
      p.area_x_unit = 2.0;
      p.area_y_unit = 2.0;
      p.nx = 5;
      p.ny = 5;
      p.speed_pul_s = 100000;   /* 上限, 于是 0.5 单位 = 25000 pul 只要 0.25s */
      p.dwell_ms    = 40;
      p.settle_ms   = 60;
      p.samples_per_point = 1;
      return p;
   }

   /* 连续行进那几条的缺省参数 (2026-10-29): 同一个 2×2 单位 / 5×5 网格, 停留 0 就是开关。
    * 速度取 50000 而不是 smallParams 的 100000 —— 采样间距 = 50000 × 250 µs = 0.25 mm,
    * 稳稳小于 0.5 mm 的格宽 (速度闸那条判据要的是这个不等式成立); 100000 时间距 = 格宽,
    * 也能过, 但每一步 2000 pul 已经接近半格的 1/6, 断言会变得依赖步长。 */
   static Params onFlyParams()
   {
      Params p = smallParams();
      p.speed_pul_s = 50000;
      p.dwell_ms    = 0;
      p.settle_ms   = 60;
      p.meter_interval_ms = 200;
      return p;
   }
};

/* ---------------------------------------------------------------- 用例 */

static void test_grid()
{
   caseBegin("grid: 27x27, 55x55 点 → 0.5 mm");

   Params p;
   checkEq(p.nx, 55, "default nx");
   checkEq(p.ny, 55, "default ny");
   checkNear(resX(p), 0.5, "resX = 27/(55-1)");
   checkNear(resY(p), 0.5, "resY = 27/(55-1)");

   /* 旧函数仍在 (只给旧 CSV/旧 ini 折算点数用) —— 27/0.5 折算回来还是 55 */
   checkEq(axisCount(p.area_x_unit, 0.5), 55, "legacy axisCount nx");
   checkEq(axisCount(p.area_y_unit, 0.5), 55, "legacy axisCount ny");

   std::vector<Point> plan = buildPlan(p);
   checkEq((long long)plan.size(), 3025, "point count");

   std::vector<double> xs = axisCoords(27.0, 0.5);
   checkNear(xs.front(), -13.5, "legacy axisCoords first coord");
   checkNear(xs.back(),   13.5, "legacy axisCoords last coord");

   /* 新网格: 两端都取, 首尾正好在 ±区域/2 —— 差一个 ulp 都不行 (那是扫描范围的边) */
   std::vector<double> xc = axisCoordsByCount(27.0, 55);
   checkEq((long long)xc.size(), 55, "axisCoordsByCount size");
   check(xc.front() == -13.5, "端点在区域边界上 (front)");
   check(xc.back()  ==  13.5, "端点在区域边界上 (back)");
   checkNear(xc[1] - xc[0], 0.5, "间距 = 区域/(n-1)");

   /* 不对称点数 (2026-10-27): 两轴分辨率可以不同, 网格是长方形 */
   {
      Params q;
      q.area_x_unit = 8.0;
      q.area_y_unit = 6.0;
      q.nx = 5;                    /* 8 / 4 = 2 */
      q.ny = 3;                    /* 6 / 2 = 3 */
      checkNear(resX(q), 2.0, "asymmetric resX");
      checkNear(resY(q), 3.0, "asymmetric resY");
      check(resX(q) != resY(q), "两轴分辨率不同");

      std::vector<Point> qp = buildPlan(q);
      checkEq((long long)qp.size(), 15, "asymmetric point count");
      checkNear(qp.front().x_unit, -4.0, "asymmetric first x");
      checkNear(qp.front().y_unit, -3.0, "asymmetric first y");
      checkNear(qp.back().x_unit, 4.0, "asymmetric last x (row 2 forward)");
      checkNear(qp.back().y_unit, 3.0, "asymmetric last y");
   }

   /* 蛇形: 第 0 行正向, 第 1 行反向 */
   checkEq(plan[0].ix, 0,  "row0 first ix");
   checkEq(plan[54].ix, 54, "row0 last ix");
   checkEq(plan[55].ix, 54, "row1 first ix (serpentine)");
   checkEq(plan[109].ix, 0, "row1 last ix (serpentine)");
   checkEq(plan[54].iy, 0,  "row0 iy");
   checkEq(plan[55].iy, 1,  "row1 iy");

   /* 每一步只动一根轴 —— 这是蛇形的意义所在, 也是时间估算成立的依据 */
   int diag = 0;
   for (size_t i = 1; i < plan.size(); i++)
   {
      if (plan[i].ix != plan[i - 1].ix && plan[i].iy != plan[i - 1].iy)
         diag++;
   }
   checkEq(diag, 0, "no diagonal steps in a serpentine path");

   /* 除不尽时网格居中且不越界 */
   std::vector<double> odd = axisCoords(10.0, 3.0);   /* n = 4, span = 9 < 10 */
   checkEq((long long)odd.size(), 4, "10/3 → 4 points");
   checkNear(odd.front(), -4.5, "10/3 first");
   checkNear(odd.back(),   4.5, "10/3 last");
   check(std::fabs(odd.back()) <= 5.0, "grid stays inside the area");

   caseBegin("grid: 单位换算与量程");
   checkEq(pulseOf(-13.5, 50000.0), -675000, "pulseOf(-13.5)");
   checkNear(unitOf(-675000, 50000.0), -13.5, "unitOf(round trip)");
   /* 缺省 27 mm 区域: 区域那条下限是 14.5, 画布那条是 16 —— 取大的, 所以是 16 * 50000。
    * (2026-09-22 之前是 14.5 * 50000 = 725000) */
   checkEq(autoRangePul(p), 800000, "auto range = max(13.5 + 1, 16) * 50000");

   /* ---- 软量程的两条下限: 全域不变式 + 两个方向各钉一条 (2026-09-22) ----
    * 不变式把"面板上看得见的地方必须点得到"这条耦合变成机械的: 软量程永远不许小于
    * 画布半宽 × 脉冲当量 (点击那一路传进去的数就是它)。形状照 home_vel_slow 那个全域循环。
    * 少了这条, 一个 3 mm 的区域只放行 ±2.5 mm, 而画布仍然画到 ±16 —— 点面板边缘会被
    * setTarget / interpolate 悄悄夹回来, 界面上完全看不出。 */
   {
      static const double kPpu[] = { 100.0, 1000.0, 50000.0, 123456.0, 1000000.0 };
      static const double kArea[] = { 0.5, 3.0, 27.0, 32.0, 40.0, 200.0 };
      bool ok = true;
      for (size_t a = 0; a < sizeof(kArea) / sizeof(kArea[0]); a++)
         for (size_t u = 0; u < sizeof(kPpu) / sizeof(kPpu[0]); u++)
         {
            Params q = p;
            q.area_x_unit = kArea[a];
            q.area_y_unit = kArea[a];
            q.pulses_per_unit = kPpu[u];
            /* 用 (long long) 比, 免得 ceil 那一步在 double 上抖 */
            const long long rng = (long long)autoRangePul(q);
            const long long lom = (long long)std::ceil(kCanvasHalfUnits * kPpu[u]);
            ok = ok && rng >= lom;
         }
      check(ok, "autoRangePul >= ceil(kCanvasHalfUnits * ppu) 全域成立");
   }

   /* 「取两者大的那个」两个方向各一条: 区域小的时候是画布说了算, 区域大的时候是区域说了算 */
   {
      Params small = p;
      small.area_x_unit = small.area_y_unit = 3.0;    /* 区域那条只有 2.5, 画布那条 16 */
      checkEq(autoRangePul(small), 800000, "3 mm 区域 → 画布下限说了算 (16 * 50000)");

      Params big = p;
      big.area_x_unit = big.area_y_unit = 40.0;       /* 区域那条 21 > 画布那条 16 */
      checkEq(autoRangePul(big), 1050000, "40 mm 区域 → 区域说了算 (21 * 50000)");
   }

   checkEq(posTolPul(p), 1250, "pos tol = step/20");

   /* 小步长时容差不该大到"允许偏一整个格子" */
   Params tiny = p;
   tiny.area_x_unit = tiny.area_y_unit = 2.0;
   tiny.nx = tiny.ny = 1001;                           /* 2/1000 = 0.002 → 步长 100 pul */
   int32_t tt = posTolPul(tiny);
   check(tt >= 1 && tt <= 100 / 4 + 1, "pos tol stays below a quarter step");
   /* 一根标量容差守住两轴时取**小**的那个分辨率 (2026-10-27) */
   tiny.area_x_unit = 2.0;  tiny.nx = 1001;            /* 0.002 → 100 pul */
   tiny.area_y_unit = 20.0; tiny.ny = 1001;            /* 0.02  → 1000 pul */
   check(posTolPul(tiny) <= 100 / 4 + 1, "两轴分辨率不同时按较细那根算");

   caseBegin("grid: 参数校验");
   Params bad = p;
   bad.nx = 0;
   check(!validate(bad).empty() && validate(bad).find("点数") != std::string::npos,
         "nx = 0 rejected");

   bad = p;
   bad.ny = 1;
   check(!validate(bad).empty(), "ny = 1 (网格没有间距) rejected");

   bad = p;
   bad.nx = bad.ny = 500;                               /* 250000 > 200000 */
   check(!validate(bad).empty(), "too many points rejected");

   bad = p;
   bad.speed_pul_s = 10;
   check(!validate(bad).empty(), "speed out of range rejected");

   check(validate(p).empty(), "the default parameters pass", validate(p));

   /* fitsRange: 界面这条路上它现在**恒真** (currentParams 总把 range_pul 设成 autoRangePul),
    * 所以下面那个显式塞 range_pul 的假分支是**唯一**走得到的一条 —— 那也正是留着它的理由。 */
   std::string why;
   check(fitsRange(p, &why), "默认参数在量程之内 (界面路径)", why);

   std::string why2;
   Params narrow = p;
   narrow.range_pul = 100000;                            /* 只有 ±2 单位 */
   check(!fitsRange(narrow, &why2), "area outside the range rejected", why2);

   /* ---- 连续读数那个「间隔」(2026-09-29) ----
    * 它是 Params 里第二个"界面上没有、只在 validate 里管"的字段 (第一个是 meter_timeout_ms),
    * 也是「预计全程」与 ScanController 的读取预算共用的那一个数。 */
   caseBegin("grid: 「间隔」进了参数 —— 量程、量程边界与估计时长");

   /* 本文件 (scanplan) 刻意不依赖 Qt, 于是它只能照抄一份 MeterLog 的夹取范围。照抄的东西
    * 会漂 —— 所以这两条把它钉住 (VEL_MIN/VEL_MAX 那两个至今只有一句注释, 是没钉的) */
   checkEq(kMeterIntervalMinMs, MeterLog::kMinIntervalMs,
           "kMeterIntervalMinMs 与 MeterLog::kMinIntervalMs 逐字一致");
   checkEq(kMeterIntervalMaxMs, MeterLog::kMaxIntervalMs,
           "kMeterIntervalMaxMs 与 MeterLog::kMaxIntervalMs 逐字一致");

   bad = p;
   bad.meter_interval_ms = kMeterIntervalMinMs - 1;
   check(!validate(bad).empty(), "19 ms 越界被拒");
   check(validate(bad).find("20..60000") != std::string::npos,
         "拒绝的话里写着量程 (两个数都是常量拼的)", validate(bad));

   bad = p;
   bad.meter_interval_ms = kMeterIntervalMinMs;
   check(validate(bad).empty(), "20 ms 刚好放行", validate(bad));

   bad = p;
   bad.meter_interval_ms = kMeterIntervalMaxMs;
   check(validate(bad).empty(), "60000 ms 刚好放行", validate(bad));

   bad = p;
   bad.meter_interval_ms = kMeterIntervalMaxMs + 1;
   check(!validate(bad).empty(), "60001 ms 越界被拒");

   /* 「预计全程」逐字算一遍 (缺省那份参数):
    *   步长 0.5 mm × 50000 pul/mm = 25000 pul, 速度 20000 pul/s
    *   移动 = 25000 / 20000 * 1000 = 1250 ms, 进近段按 30% 粗加成 1625
    *   稳定 100 + 停留 200                                        → 1925
    *   采样: 一个点一次, 一次要等一个间隔 (200) 加一次往返 (50)      → 250
    *   合计 2175 ms/点
    * 这一条钉的是"那个 50 是往返、间隔要另加" —— 少了它「预计全程」会少报好几倍 */
   checkEq(estimatePerPointMs(p), 2175, "缺省参数每点 2175 ms (不是 1975)");
   checkEq(estimatePerPointMs(p) * (long long)buildPlan(p).size(), 6579375,
           "3025 点 ≈ 110 分钟");

   /* 间隔改了, 估计跟着走; 每点采样次数也照乘 */
   Params fast = p;
   fast.meter_interval_ms = 20;
   checkEq(estimatePerPointMs(fast), 1925 + 70, "间隔 20 ms → 每点只多了 70 ms 的等待");

   Params four = p;
   four.samples_per_point = 4;
   checkEq(estimatePerPointMs(four), 1925 + 250 * 4, "4 次采样 = 4 份 (间隔 + 往返)");

   /* 那个数进不了 CSV 表头 —— 它不是几何, 也不是续扫要比的东西 */
   check(csvMetaLines(p, "2026-09-29T00:00:00", 0).find("meter_interval") == std::string::npos,
         "「间隔」不写进 CSV 表头 (格式一个字节没动)");
}

/* ---------------------------------------------------------------- 随机那两种走法 */

/* 「随机 (不重复)」与「随机 (可重复)」都是"每次随机一个点, 然后扫它", 区别在**池子**:
 *   不重复 = 只在还没扫过的点里抽 (等价于把整片网格洗成一个随机顺序走一遍, 走完即止);
 *   可重复 = 不管扫没扫过都进池子, 走完一遍再洗一遍接着走, **永远不结束**。
 *
 * 六个下拉项的文案与三条真值表钉在这儿 —— 它们同时是 scan.ini 与 CSV 表头里那个数
 * 说出来的东西 (与仓库里钉 6041h bit3 / 轴X / 0xFF02 那些是同一个理由)。 */
static void test_totalpower()
{
   const double kPi = 3.14159265358979323846;

   caseBegin("总功率: 圆形孔径面积 = π × (d/2)²");
   {
      checkNear(apertureAreaMm2(0.0), 0.0, "直径 0 (未设置) -> 0");
      checkNear(apertureAreaMm2(-2.0), 0.0, "负直径 -> 0");
      checkNear(apertureAreaMm2(2.0), kPi, "d = 2 mm -> π mm²");
      checkNear(apertureAreaMm2(10.0), 25.0 * kPi, "d = 10 mm -> 25π mm²");
   }

   caseBegin("总功率: 权重 (内点 1 / 边 1/2 / 角 1/4) 与 孔径面积 折算");
   {
      const double d1 = 2.0 / std::sqrt(kPi);      /* 面积正好 1 mm² */
      std::vector<char>   have(9, 0);
      std::vector<double> w(9, 0.0);
      double total = 0.0;

      check(!totalPowerWatts(have, w, 3, 3, 0.5, 0.5, d1, &total),
            "一个带读数的格都没有 -> false (0 W 与没有数是两回事)");

      have[4] = 1; w[4] = 1.0;
      check(totalPowerWatts(have, w, 3, 3, 0.5, 0.5, d1, &total), "内点可算");
      checkNear(total, 0.25, "内点: 1 W × 1 × 0.25 mm² / 1 mm² = 0.25 W");

      have[4] = 0; w[4] = 0.0; have[1] = 1; w[1] = 1.0;
      check(totalPowerWatts(have, w, 3, 3, 0.5, 0.5, d1, &total), "边界点可算");
      checkNear(total, 0.125, "边界点: 只有半格");

      have[1] = 0; w[1] = 0.0; have[0] = 1; w[0] = 1.0;
      check(totalPowerWatts(have, w, 3, 3, 0.5, 0.5, d1, &total), "角点可算");
      checkNear(total, 0.0625, "角点: 只有四分之一格");

      /* 3×3 全 1 W, 孔径面积 1 mm², 格面积 0.25: 权重和 = (3-1)(3-1) = 4 -> 0.25 × 4 = 1 W */
      have.assign(9, 1);
      w.assign(9, 1.0);
      check(totalPowerWatts(have, w, 3, 3, 0.5, 0.5, d1, &total), "满格可算");
      checkNear(total, 1.0, "均匀 1 W/格 + 孔径 1 mm² -> 总功率 1 W");
   }

   caseBegin("总功率: 2×2 网格 / 两轴分辨率不同 / 只计有读数的格");
   {
      const double d1 = 2.0 / std::sqrt(kPi);
      std::vector<char>   have(4, 1);
      std::vector<double> w(4, 1.0);
      double total = 0.0;

      check(totalPowerWatts(have, w, 2, 2, 1.0, 1.0, d1, &total), "2×2 可算");
      checkNear(total, 1.0, "2×2 四点都是角点, 权重和 1 -> 1 W");

      std::vector<char>   have32(6, 1);
      std::vector<double> w32(6, 1.0);
      check(totalPowerWatts(have32, w32, 3, 2, 0.5, 2.0, d1, &total), "3×2 可算");
      checkNear(total, 2.0, "res 0.5×2.0: 格面积 1, 权重和 2 -> 2 W");

      have32[0] = 0; w32[0] = 0.0;
      check(totalPowerWatts(have32, w32, 3, 2, 0.5, 2.0, d1, &total), "缺一格照算");
      checkNear(total, 2.0 - 0.25 * 1.0 * 1.0, "缺的是角点: 少 1/4 格");
   }

   caseBegin("总功率: 孔径 d = 2 mm (面积 π) 与非法输入");
   {
      std::vector<char>   have(1, 1);      /* 1×1 只为撑尺寸, 下面按 3×3 测用 */
      have.assign(9, 0);
      std::vector<double> w(9, 0.0);
      have[4] = 1; w[4] = kPi;             /* 内点 P = π W, 格 1×1, A_ap = π -> 1 W */
      double total = 0.0;
      check(totalPowerWatts(have, w, 3, 3, 1.0, 1.0, 2.0, &total), "d = 2 可算");
      checkNear(total, 1.0, "P = π W, 格 1 mm², A_ap = π mm² -> 1 W");

      check(!totalPowerWatts(have, w, 3, 3, 1.0, 1.0, 0.0, &total), "孔径 0 -> false");
      check(!totalPowerWatts(have, w, 3, 3, 1.0, 1.0, -1.0, &total), "负孔径 -> false");
      check(!totalPowerWatts(have, w, 3, 3, 1.0, 1.0, 2.0, nullptr), "out 为空 -> false");
      check(!totalPowerWatts(have, w, 1, 9, 1.0, 1.0, 2.0, &total), "nx < 2 -> false");
      check(!totalPowerWatts(have, w, 3, 3, 0.0, 1.0, 2.0, &total), "res 0 -> false");
      std::vector<char>   bad(5, 1);
      std::vector<double> badw(5, 1.0);
      check(!totalPowerWatts(bad, badw, 3, 3, 1.0, 1.0, 2.0, &total),
            "数组尺寸与 nx×ny 不匹配 -> false");
   }
}

static void test_randommode()
{
   caseBegin("random: 六个走法的文案与三条真值表");
   {
      /* 文案是**逐字**钉的: 下拉项、ini 里那个数、CSV 表头里的 mode= 指的都是它 */
      check(std::string(modeText(ScanMode::Serpentine)) == "逐行往返",
            "modeText(0) = 逐行往返", modeText(ScanMode::Serpentine));
      check(std::string(modeText(ScanMode::SameDir)) == "每行同向",
            "modeText(1) = 每行同向", modeText(ScanMode::SameDir));
      check(std::string(modeText(ScanMode::RandomOnce)) == "随机 (不重复)",
            "modeText(2) = 随机 (不重复)", modeText(ScanMode::RandomOnce));
      check(std::string(modeText(ScanMode::RandomRepeat)) == "随机 (可重复)",
            "modeText(3) = 随机 (可重复)", modeText(ScanMode::RandomRepeat));
      check(std::string(modeText(ScanMode::SpiralCW)) == "由外向内 (顺时针)",
            "modeText(4) = 由外向内 (顺时针)", modeText(ScanMode::SpiralCW));
      check(std::string(modeText(ScanMode::SpiralCCW)) == "由外向内 (逆时针)",
            "modeText(5) = 由外向内 (逆时针)", modeText(ScanMode::SpiralCCW));
      checkEq(kScanModeCount, 6, "下拉一共六项");

      check(!modeRandom(ScanMode::Serpentine) && !modeRandom(ScanMode::SameDir),
            "行那两种不是随机的");
      check(modeRandom(ScanMode::RandomOnce) && modeRandom(ScanMode::RandomRepeat),
            "随机那两种是随机的 (预览不画 / 开扫要洗牌, 都认这一条)");
      check(!modeRandom(ScanMode::SpiralCW) && !modeRandom(ScanMode::SpiralCCW),
            "两种环形不是随机的 (预览照画, 开扫不洗牌)");

      check(!modeEndless(ScanMode::Serpentine) && !modeEndless(ScanMode::SameDir)
               && !modeEndless(ScanMode::RandomOnce),
            "只有「可重复」到不了 Done");
      check(modeEndless(ScanMode::RandomRepeat), "「可重复」到不了 Done");
      check(!modeEndless(ScanMode::SpiralCW) && !modeEndless(ScanMode::SpiralCCW),
            "环形走完一遍就 Done (与「可重复」那条并列)");

      /* 「起始方向」的门控只认行那两种 (2026-10-29): 环形从哪一角起绕由走法本身定 */
      check(modeRow(ScanMode::Serpentine) && modeRow(ScanMode::SameDir),
            "modeRow: 行那两种为真");
      check(!modeRow(ScanMode::RandomOnce) && !modeRow(ScanMode::RandomRepeat)
               && !modeRow(ScanMode::SpiralCW) && !modeRow(ScanMode::SpiralCCW),
            "modeRow: 随机与环形都为假 (「起始方向」在这四种下灰掉)");

      check(modeSpiral(ScanMode::SpiralCW) && modeSpiral(ScanMode::SpiralCCW),
            "modeSpiral: 两种环形为真");
      check(!modeSpiral(ScanMode::Serpentine) && !modeSpiral(ScanMode::SameDir)
               && !modeSpiral(ScanMode::RandomOnce) && !modeSpiral(ScanMode::RandomRepeat),
            "modeSpiral: 其余四种为假");

      /* 下标是一张来回票 (界面拿到的是 currentIndex, 存盘写的是 (int)mode) */
      bool rt = true;
      for (int i = 0; i < kScanModeCount; i++)
         rt = rt && ((int)modeFromIndex(i) == i);
      check(rt, "modeFromIndex 与 enum 的数值同号");
      check(modeFromIndex(4) == ScanMode::SpiralCW && modeFromIndex(5) == ScanMode::SpiralCCW,
            "4/5 是两个新走法 (追加, 0..3 的历史含义不动)");
      check(modeFromIndex(-1) == ScanMode::Serpentine && modeFromIndex(6) == ScanMode::Serpentine,
            "越界的下标回落「逐行往返」(手改坏的 ini 走这一条)");
   }

   caseBegin("random: 洗出来的点列 = 整片网格, 不重不漏");
   {
      Params p;
      p.mode = ScanMode::RandomOnce;

      const std::vector<Point> base = buildPlan(p);
      checkEq((long long)base.size(), 3025, "点数还是 3025 (随机不改几何)");

      /* 同一个 seed 必须给出同一份点列 —— 这是"自检钉得住"的前提, 也是出问题时能复现的前提 */
      std::vector<Point> a = base, b = base;
      shufflePlan(&a, 12345u);
      shufflePlan(&b, 12345u);
      bool same = (a.size() == b.size());
      for (size_t i = 0; same && i < a.size(); i++)
         same = (a[i].ix == b[i].ix && a[i].iy == b[i].iy);
      check(same, "同一个 seed → 同一份点列");

      std::vector<Point> c = base;
      shufflePlan(&c, 999u);
      size_t diff = 0;
      for (size_t i = 0; i < a.size(); i++)
         if (a[i].ix != c[i].ix || a[i].iy != c[i].iy)
            diff++;
      char dbuf[96];
      std::snprintf(dbuf, sizeof(dbuf), "3025 个位置里有 %llu 个不一样", (unsigned long long)diff);
      check(diff > 2500, "另一个 seed → 另一个顺序", dbuf);

      /* 不重不漏 —— 这才叫"每个点扫一次"。热力图那三个数组按 (ix, iy) 索引, 顺序怎样都不影响,
       * 所以这条钉的是**遍历本身**, 不是画面 */
      std::vector<int> seen((size_t)55 * 55, 0);
      for (const Point &q : a)
         seen[(size_t)q.iy * 55 + (size_t)q.ix]++;
      size_t dup = 0, miss = 0;
      for (int v : seen)
      {
         if (v > 1)
            dup++;
         if (v == 0)
            miss++;
      }
      checkEq((long long)dup, 0, "洗过之后一个点都没重复");
      checkEq((long long)miss, 0, "洗过之后一个点都没漏");
   }

   caseBegin("random: 洗一个点 / 洗空表 = 空动作 (不越界)");
   {
      std::vector<Point> one(1);
      one[0].ix = 3;
      one[0].iy = 7;
      shufflePlan(&one, 1u);
      checkEq((long long)one.size(), 1, "一个点洗完还是一个点");
      check(one[0].ix == 3 && one[0].iy == 7, "而且动都没动");

      std::vector<Point> none;
      shufflePlan(&none, 2u);
      checkEq((long long)none.size(), 0, "空表洗完还是空");

      shufflePlan(nullptr, 3u);      /* 真调了不该崩 (这条只证明它没崩) */
      check(true, "nullptr 是空动作");
   }

   caseBegin("random: 每点估计按平均跳距算, 不按分辨率");
   {
      /* 一行一行走时每一步只动一根轴、只走一个 res; 随机那一跳是区域里两个随机点的距离。
       * 正方形上那个平均距离 = 0.5214·S (闭式解), 长方形照正方形那个系数取 max(区域X, 区域Y)。
       * 缺省那份参数逐字算一遍:
       *   平均跳距 0.5214 × 27 = 14.0778 mm → × 50000 = 703890 pul
       *   移动 703890 / 20000 × 1000 = 35194.5 ms, 进近段按 30% 粗加成 45752.85
       *   稳定 100 + 停留 200                                    → 46052.85
       *   采样一次: 间隔 200 + 往返 50                            → 46302.85
       *   (int64_t) 截断                                        → 46302
       * 这一条钉的是"随机那一项**不再**按 res 算" —— 按 res 算出来是 2175, 少报二十倍 */
      Params r;
      r.mode = ScanMode::RandomOnce;
      checkEq(estimatePerPointMs(r), 46302, "「不重复」每点 46302 ms");

      Params s;
      s.mode = ScanMode::RandomRepeat;
      checkEq(estimatePerPointMs(s), 46302, "「可重复」同一个数 (几何一样, 快慢无关)");

      check(estimatePerPointMs(r) > estimatePerPointMs(Params()) * 10,
            "比按行走的每点 (2175) 大一个量级 —— 随机那一跳是全区域宽");
   }

   caseBegin("random: CSV 表头把走法记下来 (mode=0/2/3/4/5)");
   {
      /* 老那栏 `serp=` 换成了 `mode=`。**没有任何代码解析它** (续扫只比四项几何), 所以这不是
       * 格式破坏, 只是"一行一行走"和"随机走"出来的数据不是一回事, 读文件的人该看得出来 */
      Params a;
      a.mode = ScanMode::RandomOnce;
      const std::string m2 = csvMetaLines(a, "2026-10-11T00:00:00", 0);
      check(m2.find("mode=2") != std::string::npos, "「不重复」写 mode=2", m2);
      check(m2.find("serp=") == std::string::npos, "老那栏 serp= 没了");

      Params b;
      b.mode = ScanMode::RandomRepeat;
      check(csvMetaLines(b, "2026-10-11T00:00:00", 0).find("mode=3") != std::string::npos,
            "「可重复」写 mode=3");

      Params sc;
      sc.mode = ScanMode::SpiralCW;
      check(csvMetaLines(sc, "2026-10-11T00:00:00", 0).find("mode=4") != std::string::npos,
            "由外向内 (顺时针) 写 mode=4");
      sc.mode = ScanMode::SpiralCCW;
      check(csvMetaLines(sc, "2026-10-11T00:00:00", 0).find("mode=5") != std::string::npos,
            "由外向内 (逆时针) 写 mode=5");

      check(csvMetaLines(Params(), "2026-10-11T00:00:00", 0).find("mode=0") != std::string::npos,
            "缺省 (逐行往返) 写 mode=0");
   }

   /* 控制器那一条, 用现成的 FakeBus 台架 (25 点的小网格: 2 单位 @ 0.5)*/
   caseBegin("random: 「不重复」恰好 N 个点收尾, 状态落到 Done");
   {
      Rig r;
      Params p = Rig::smallParams();
      p.mode = ScanMode::RandomOnce;
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);

      QTemporaryDir dir;
      check(dir.isValid(), "temp dir");
      QString err;
      check(r.startScan(dir.filePath(QStringLiteral("once.csv")), &err),
            "开扫", err.toStdString());
      check(!r.ctrl.endless(), "「不重复」不是不设终点的那种");

      /* 每一步下发的目标都得是网格里那 25 个点之一 —— 洗牌不许把点洗丢或洗出格子外 */
      bool in_grid = true;
      int  seen_pts = 0;
      while (r.ctrl.state() != ScanController::State::Done && r.now < 1000 + 120000)
      {
         r.stepOnce();
         const Point *q = r.ctrl.currentPoint();
         if (q != nullptr)
         {
            seen_pts++;
            if (q->ix < 0 || q->ix >= 5 || q->iy < 0 || q->iy >= 5)
               in_grid = false;
         }
      }
      check(r.ctrl.state() == ScanController::State::Done, "走完就是 Done");
      check(in_grid, "每一步的目标都在网格里");
      check(seen_pts > 0, "确实走过点");
      checkEq(r.ctrl.completedPoints(), 25, "25 个格子全采到");
      checkEq(r.ctrl.pendingPoints(), 0, "待补点数归零");

      r.ctrl.abort(QStringLiteral("收尾"));
   }

   caseBegin("random: 「可重复」走完一轮接着走, 永远到不了 Done");
   {
      Rig r;
      Params p = Rig::smallParams();
      p.mode = ScanMode::RandomRepeat;
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);

      QTemporaryDir dir;
      check(dir.isValid(), "temp dir");
      QString err;
      check(r.startScan(dir.filePath(QStringLiteral("repeat.csv")), &err),
            "开扫", err.toStdString());
      check(r.ctrl.endless(), "控制器知道这一轮不设终点");

      /* 数**一共走完过几个点** (用它钉"洗一遍走一遍", 见下面那条断言)。
       * 状态机每收一个点喊一次这个信号, 与 completedPoints() 那种"格子有没有数"是两回事 */
      int logged = 0;
      QObject::connect(&r.ctrl, &ScanController::pointLogged,
                       [&logged](int, int, bool) { logged++; });

      /* **不复用 runToIdle** —— 它认 Done, 而这一条的断言恰恰是"永远等不到 Done", 用它就得
       * 先给一个超时, 那就分不清"没到"和"断错了"。
       *
       * 拍数**跟着一轮的长度走**, 不写死: 一轮要多久是小网格 + 假总线的速度定的, 写死一个数
       * 就是在猜它 (与机器快慢无关 —— 这里的钟是手拨的)。于是拨到"采满一轮之后又跑了一轮多"
       * 为止, 上限 30000 拍只是防跑飞 */
      bool in_grid     = true;
      int  ticks       = 0;
      int  t_full      = -1;    /* 第一次采满 25 格是在第几拍上 */
      int  pts_at_full = -1;    /* 那一刻一共走完过几个点 */
      while (ticks < 30000)
      {
         r.stepOnce();
         ticks++;
         if (t_full < 0 && r.ctrl.completedPoints() >= 25)
         {
            t_full      = ticks;
            pts_at_full = logged;
         }
         const Point *q = r.ctrl.currentPoint();
         if (q != nullptr && (q->ix < 0 || q->ix >= 5 || q->iy < 0 || q->iy >= 5))
            in_grid = false;
         if (r.ctrl.state() == ScanController::State::Done)
            break;
         if (t_full > 0 && ticks > t_full * 2)
            break;
      }
      check(t_full > 0, "走满一轮确实发生过 (25 格都采到了)");
      check(r.ctrl.state() != ScanController::State::Done, "拨到底还是没 Done");
      check(r.ctrl.running(), "还在跑 (只有「暂停」「中止」能停)");
      check(in_grid, "每一步的目标都在网格里");

      /* **"洗一遍走一遍"钉的就是这一条**。反例实测过一次 (2026-10-11): 把重洗那一段搬到
       * `m_ord_i++` 之后 = 每收一个点就重洗、再从 m_order[0] 起步, 于是退化成"每次独立抽一个
       * 点" —— 那种实现下采满 25 格已经走了 95 个点上下, 而**"永远到不了 Done"那几条照样是绿
       * 的**, 只有这一条会红。集齐 25 格的独立抽取约需 25·H(25) ≈ 95 次; 洗一遍走一遍恰好 25 */
      checkEq(pts_at_full, 25, "走完第一遍恰好 25 个点 (每点每轮只到一次)");

      /* 这一条才是"不停歇"的正面证据: 采满一整轮之后又跑了**不止一轮**的时间, 而它还在走 ——
       * 说明池子没有把已采的点滤掉 (滤掉的话采满那一刻就收尾了) */
      char ebuf[128];
      std::snprintf(ebuf, sizeof(ebuf), "一轮 %d 拍 / %d 个点, 之后又跑了 %d 拍",
                    t_full, pts_at_full, ticks - t_full);
      check(t_full > 0 && ticks > t_full * 2, "采满一轮之后又跑了一轮多, 仍在跑", ebuf);

      /* 格子数停在 25 上: 重复采到已采的点是覆盖, 不是多一个点 (与单点重测同一条) */
      checkEq(r.ctrl.completedPoints(), 25, "25 个格子都在, 一个没多");
      check(logged > 25, "而走完的点数早就超过 25 了 (第二遍起是在重采)", ebuf);

      r.ctrl.abort(QStringLiteral("收尾"));
      check(r.ctrl.state() == ScanController::State::Aborted, "中止才停得下来");
   }
}

/* ---------------------------------------------------------------- 连续行进: 纯逻辑 */

/* 「单点停留」= 0 就进入连续行进 (2026-10-29, docs/scan_sweep.md §54)。这一组只跑纯函数
 * (判据 / 速度闸 / 时长估算 / flags); 跑状态机的那一组在 test_onfly_run()。 */
static void test_onfly_pure()
{
   caseBegin("onfly: 判据 = 非随机的走法 + 「单点停留」= 0");

   Params p;                                /* 缺省: 逐行往返, 停留 200 */
   check(!onFly(p), "缺省参数不是连续行进");
   p.dwell_ms = 0;
   check(onFly(p), "逐行往返 + 停留 0 → 连续行进");
   p.mode = ScanMode::SameDir;
   check(onFly(p), "每行同向 + 停留 0 → 连续行进");
   p.mode = ScanMode::RandomOnce;
   check(!onFly(p), "随机 (不重复) + 停留 0 → 仍逐点停");
   p.mode = ScanMode::RandomRepeat;
   check(!onFly(p), "随机 (可重复) + 停留 0 → 仍逐点停");
   p.mode = ScanMode::SpiralCW;
   check(onFly(p), "由外向内 (顺时针) + 停留 0 → 连续行进");
   p.mode = ScanMode::SpiralCCW;
   check(onFly(p), "由外向内 (逆时针) + 停留 0 → 连续行进");
   p.dwell_ms = 200;
   check(!onFly(p), "环形 + 停留 200 → 逐点停 (与行那两种同一条判据)");
   p.mode = ScanMode::Serpentine;
   p.dwell_ms = 1;
   check(!onFly(p), "停留 1 ms 就回到逐点停 (判据是 == 0, 不是某个阈值)");

   /* 速度闸。2 单位 / 5 点 → 格宽 0.5 mm = 25000 pul;
    *   间距 = 速度 × (间隔 + 50) / 1000 / 每单位脉冲
    *   100000 × 250 / 1000 / 50000 = 0.50 mm  → 恰好等于格宽, **放行** (判据是 >, 不是 >=)
    *   100000 × 260 / 1000 / 50000 = 0.52 mm  → 超过, 拒绝
    *
    * 闸在 continuousRunError(), **不在 validate()** (2026-10-29 拆开): validate() 还被
    * "读入 CSV / 对齐参数 / 存参数" 那几条不跑机器的路用着, 把只在开跑时才成立的闸塞进去,
    * 读一份停留 0 的 CSV 会被当成"这份 CSV 的几何不合法"。 */
   caseBegin("onfly: 速度闸 —— 采样间距不许超过格宽");
   Params q = Rig::smallParams();
   q.dwell_ms = 0;
   q.speed_pul_s = 100000;
   q.meter_interval_ms = 200;
   check(continuousRunError(q).empty(), "间距 = 格宽 → 放行", continuousRunError(q));

   q.meter_interval_ms = 210;
   const std::string why = continuousRunError(q);
   check(!why.empty(), "间距 > 格宽 → 拒绝", why);
   check(why.find("采样间距") != std::string::npos, "拒绝的话点明是采样间距", why);
   check(why.find("请降低扫描速度") != std::string::npos, "并且给出出路", why);
   check(why.find("「间隔」") != std::string::npos, "出路里连「间隔」一起说 (另一条出路)", why);
   check(why.find(',') == std::string::npos || why.find(", ") != std::string::npos,
         "标点用半角逗号 + 空格", why);

   /* 同一份参数 validate() 必须**不吭声**: 读入停留 0 的 CSV、保存参数都还得放行。
    * 这条是回归闸 —— 闸要是漏回 validate(), 这里先红 */
   check(validate(q).empty(), "validate() 不管这条闸 (读 CSV / 存参数照常)", validate(q));

   /* 随机那两种不走连续行进, 于是同一条间距**不该**拦它 —— 它们是逐点停, 采样在停车时到齐 */
   q.mode = ScanMode::RandomOnce;
   check(continuousRunError(q).empty(), "随机 + 停留 0 不套这条闸", continuousRunError(q));

   /* 起扫那一刻必须真拦下来, 而且**不建文件** —— 半截 CSV 比没有文件难收拾 */
   caseBegin("onfly: 速度闸拦在起扫, 文件不建");
   {
      QTemporaryDir dir;
      const QString csv = dir.filePath("gate.csv");
      Rig r;
      Params g = Rig::smallParams();
      g.dwell_ms = 0;
      g.speed_pul_s = 100000;
      g.meter_interval_ms = 210;
      r.ctrl.setParams(g);
      check(r.ctrl.paramsError().isEmpty(), "参数体检本身是过的",
            r.ctrl.paramsError().toStdString());
      check(!r.ctrl.runError().isEmpty(), "runError() 才把这条说出来");
      QString err;
      check(!r.startScan(csv, &err), "起扫被拒");
      check(err.contains(QStringLiteral("采样间距")), "理由是采样间距", err.toStdString());
      check(!QFileInfo::exists(csv), "被拒时一个字节都没写");
      check(r.ctrl.state() == ScanController::State::Idle, "状态还停在 Idle");
   }

   /* 时长估算 (2026-10-29): 连续行进一个"点"是**一行的平均**, 不再是"一步 + 停 + 读"。
    * 缺省参数逐字算一遍 (0.5 mm 格, 20000 pul/s):
    *   rx = ry = 25000 pul
    *   蛇形: 一行 = 25000×54 + 25000 (换行) = 1375000 pul → 68750 ms
    *         + 稳定 100 + 行首行末余量 600 + 2×(200 + 50)  → 69950 ms
    *   除以 55 点 → 1271 ms/点 (整数截断)
    *   同向: 还要整行返程 (+1350000 pul = 67500 ms) → 2499 ms/点 */
   caseBegin("onfly: 「预计全程」按一行摊到每点, 不再是逐点停那一套");
   Params of;                                /* 缺省参数, 停留 0 */
   of.dwell_ms = 0;
   check(onFly(of), "这一份确实是连续行进的参数");
   checkEq(estimatePerPointMs(of), 1271, "蛇形 1271 ms/点");
   Params same = of;
   same.mode = ScanMode::SameDir;
   checkEq(estimatePerPointMs(same), 2499, "同向 2499 ms/点 (多一次整行返程)");

   /* 同几何的逐点停 (停留 200) 是 2175 ms/点 —— 连续行进必须**更短**, 否则「预计全程」
    * 那个数就没反映出"不停车"这件事。
    * **没有"停留 0 的逐点停"这个对照组**: 行那两种走法停留 0 就是连续行进 (onFly 本身就是
    * 那条判据), 于是它不再是"逐点停" —— 这个估算函数里根本没有那样一条路 */
   Params stop = of;                       /* of 仍是蛇形 (上面那个同向是副本) */
   stop.dwell_ms = 200;
   check(!onFly(stop), "对照组是逐点停");
   checkEq(estimatePerPointMs(stop), 2175, "逐点停仍是 2175 ms/点");
   check(estimatePerPointMs(of) < estimatePerPointMs(stop),
         "连续行进比同几何的逐点停短 (这是它存在的理由)");

   /* 连续行进那一行在 CSV 里靠 flags=onfly 认。表头**一个字节都不动** —— 那条旧账
    * (2026-09-29: 「间隔」不进表头) 不为新功能翻 */
   caseBegin("onfly: CSV 里 flags=onfly, 表头不动");
   Row row;
   row.flags = "onfly";
   check(csvRowLine(row).find(",onfly") != std::string::npos,
         "ok 的行也能有 flags —— 那是「走过采的」的记号", csvRowLine(row));
   check(csvColumnHeader().find("onfly") == std::string::npos,
         "列名一个都没加");
   check(csvMetaLines(Params(), "2026-10-29T00:00:00", 0).find("dwell") != std::string::npos,
         "dwell 本来就在表头里 —— 连续行进由 dwell=0 推出来, 不用另加一列");
}

static void test_csv()
{
   caseBegin("csv: meta + rows round trip");

   Params p;
   std::string text = csvMetaLines(p, "2026-09-17T10:00:00", 3);
   text += csvColumnHeader();
   text += "\n";

   std::vector<Point> plan = buildPlan(p);
   for (size_t i = 0; i < 10; i++)
   {
      Row r;
      r.index = (int)i;
      r.pt    = plan[i];
      r.watts = 1.0 + (double)i * 0.5;
      r.ok    = true;
      r.unix_ms = 1000 + (int64_t)i;
      r.elapsed_ms = (int64_t)i * 100;
      text += csvRowLine(r);
   }

   /* 掉电那一刻的现场: 最后一行写了一半, 连换行都没有。
    * 单独留一份 —— 后面那些"读回数值"的断言要在完整文件上做 */
   const std::string half = text + "11,1";

   std::vector<char> mask;
   int max_index = -1;
   std::string iso;
   int epoch = -1;
   std::string diff = csvParseForResume(half, p, &mask, &max_index, &iso, &epoch);

   check(diff.empty(), "same geometry parses clean", diff);
   checkEq(max_index, 9, "max_index");            /* 残行不算数 */
   checkEq(epoch, 3, "zero_epoch survives the round trip");
   check(iso == "2026-09-17T10:00:00", "started survives");
   checkEq((long long)mask.size(), 3025, "mask size");
   checkEq(mask[0], 1, "cell 0 marked");
   checkEq(mask[1], 1, "cell 1 marked");

   /* 末尾残行也不该把数值读乱 */
   std::vector<char>   have;
   std::vector<double> watts;
   csvLoadGrid(half, p, &have, &watts);
   checkNear(watts[0], 1.0, "a half-written tail does not disturb the values");

   caseBegin("csv: 几何一变就拒绝续扫, 而且指名道姓");
   Params moved = p;
   moved.nx = moved.ny = 109;          /* 27 / 108 = 0.25 mm, 与文件的 0.5 不同 */
   std::string d2 = csvParseForResume(half, moved, nullptr, nullptr, nullptr, nullptr);
   check(!d2.empty(), "different resolution rejected");
   check(d2.find("0.5") != std::string::npos || d2.find("分辨率") != std::string::npos,
         "the message says which parameter changed", d2);

   Params moved2 = p;
   moved2.pulses_per_unit = 10000.0;
   check(!csvParseForResume(half, moved2, nullptr, nullptr, nullptr, nullptr).empty(),
         "different pulses-per-unit rejected");

   caseBegin("csv: 数值读回, 重测取最后一行");

   csvLoadGrid(text, p, &have, &watts);
   checkEq((long long)have.size(), 3025, "grid size");
   checkEq(have[0], 1, "cell 0 has a value");
   checkNear(watts[0], 1.0, "cell 0 value");
   checkNear(watts[9], 5.5, "cell 9 value");
   checkEq(have[100], 0, "untouched cell is empty");

   /* 同一格再来一行 = 单点重测, 图上要的是后一行 */
   Row rt;
   rt.pt = plan[0];
   rt.watts = 42.0;
   rt.ok = true;
   rt.flags = "retest";
   text += csvRowLine(rt);

   csvLoadGrid(text, p, &have, &watts);
   checkNear(watts[0], 42.0, "retest overwrites the value");

   /* 采失败的点 (功率列空) 不该算"有值" */
   Row bad;
   bad.pt = plan[3];
   bad.ok = false;
   bad.flags = "timeout";
   text += csvRowLine(bad);

   csvLoadGrid(text, p, &have, &watts);
   checkEq(have[3], 0, "a failed point has no value");

   caseBegin("csv: 真损坏要报出来");
   std::string broken = csvMetaLines(p, "x", 1) + csvColumnHeader() + "\n";
   broken += "0,0,0,-13.5,-13.5,-675000,-675000,1,1,,0,0,0,0,0,0\n";
   broken += "1,0\n";                                    /* 中间出现残行 */
   broken += "2,1,0,-13,-13.5,-650000,-675000,1,1,,0,0,0,0,0,0\n";
   check(!csvParseForResume(broken, p, nullptr, nullptr, nullptr, nullptr).empty(),
         "a truncated middle line is corruption, not a partial write");

   std::string outside = csvMetaLines(p, "x", 1) + csvColumnHeader() + "\n";
   outside += "0,99,0,0,0,0,0,1,1,,0,0,0,0,0,0\n";       /* ix 超出 55 */
   check(!csvParseForResume(outside, p, nullptr, nullptr, nullptr, nullptr).empty(),
         "an out-of-grid index rejected");

   /* ---- 2026-09-30 (§49.6): 每行末尾多一列人能看的时间 ----
    *
    * 加列这件事**只有一个兼容性风险点**: 老文件里没有这一列。所以下面的判据要拿一份
    * **手写的、16 列的老格式文本**去跑, 而且那份文本是写死的 —— 不许从新代码生成
    * (生成出来的东西当然跟新代码一致, 那就不叫兼容性判据了)。 */
   caseBegin("csv: 每行多一个 time_local 列, 读回一个字不变");
   {
      /* 表头只许往**末尾**追加 —— csvLoadGrid 按列名找列, 找不到才退回默认下标 1/2/7/8,
       * 而那一套默认值是给"没有列名行的老文件"用的。插在中间就是静默错位 */
      const std::string head = csvColumnHeader();
      check(head.size() > 10 && head.compare(head.size() - 10, 10, "time_local") == 0,
            "time_local 是最后一列", head);

      /* 列数: 表头与数据行必须一样 —— 差一列 Excel 打开就是歪的 */
      Row a;
      a.pt = plan[0];
      a.ok = true;
      a.watts = 2.0;
      a.time_local = "2026-09-30T14:25:30";
      Row b = a;
      b.time_local.clear();          /* 老文件那一格是空的 */

      const std::string la = csvRowLine(a);
      const std::string lb = csvRowLine(b);
      auto commas = [](const std::string &s) {
         int n = 0;
         for (char c : s)
            if (c == ',') n++;
         return n;
      };
      checkEq(commas(la), commas(lb), "有没有时间, 逗号个数一样 (列数没变)");
      int hc = 0;
      for (char c : head)
         if (c == ',') hc++;
      checkEq(commas(la), hc, "数据行与表头的列数一致");
      check(la.size() > lb.size(), "带上时间那一行更长 (多出来的就是那一列)",
            la);
      check(lb.find("2026-09-30") == std::string::npos, "空那一格不许凭空编一个时间", lb);

      /* 同一份点列, 一份带时间一份不带: 两个读函数**逐项相同** */
      std::string with_t = csvMetaLines(p, "2026-09-30T10:00:00", 1) + head + "\n";
      std::string no_t   = with_t;
      for (int i = 0; i < 6; i++)
      {
         Row r;
         r.index = i;
         r.pt    = plan[(size_t)i];
         r.watts = 1.0 + (double)i;
         r.ok    = true;
         with_t += csvRowLine(r);
         r.time_local.clear();
         no_t += csvRowLine(r);
      }

      std::vector<char>   h1, h2;
      std::vector<double> w1, w2;
      csvLoadGrid(with_t, p, &h1, &w1);
      csvLoadGrid(no_t,   p, &h2, &w2);
      checkEq((long long)h1.size(), (long long)h2.size(), "两个网格一样大");
      int diffs = 0;
      for (size_t i = 0; i < h1.size() && i < h2.size(); i++)
         if (h1[i] != h2[i] || w1[i] != w2[i])
            diffs++;
      checkEq(diffs, 0, "带时间与不带时间读回来逐项相同");

      std::vector<char> m1, m2;
      int mi1 = 0, mi2 = 0;
      const std::string d1 = csvParseForResume(with_t, p, &m1, &mi1, nullptr, nullptr);
      const std::string d2b = csvParseForResume(no_t,   p, &m2, &mi2, nullptr, nullptr);
      check(d1.empty() && d2b.empty(), "两份都能续", d1 + " | " + d2b);
      checkEq(mi1, mi2, "max_index 相同");
      checkEq((long long)m1.size(), (long long)m2.size(), "mask 一样大");
      check(m1 == m2, "mask 逐项相同");

      /* **老格式 (16 列, 连列名都没有 time_local)**: 这一条是这次加列唯一的风险点。
       * 字符串是写死的, 一个字节都不从新代码生成 */
      caseBegin("csv: 一份手写的老格式文件 (16 列) 照旧读得回来");
      const std::string old_file =
         "# area_x_unit=27\n"
         "# area_y_unit=27\n"
         "# res_unit=0.5\n"
         "# pulses_per_unit=50000\n"
         "# started=2026-09-17T10:00:00\n"
         "# zero_epoch=1\n"
         "index,ix,iy,x_unit,y_unit,x_pul,y_pul,watts,ok,flags,"
         "pos_x_pul,pos_y_pul,spread_x_pul,spread_y_pul,unix_ms,elapsed_ms\n"
         "0,0,0,-13.5,-13.5,-675000,-675000,1.5,1,,0,0,0,0,1000,0\n"
         "1,1,0,-13,-13.5,-650000,-675000,2.5,1,,0,0,0,0,1100,100\n";

      std::vector<char>   mo;
      std::vector<double> wo;
      csvLoadGrid(old_file, p, &mo, &wo);
      checkEq(mo[0], 1, "老文件第 0 格有值");
      checkNear(wo[0], 1.5, "老文件第 0 格的值");
      checkNear(wo[1], 2.5, "老文件第 1 格的值 (列下标没被新列顶歪)");
      checkEq(mo[2], 0, "老文件第 2 格是空的");

      std::vector<char> mo2;
      int mio = -1;
      std::string isoo;
      int epo = -1;
      const std::string d3 = csvParseForResume(old_file, p, &mo2, &mio, &isoo, &epo);
      check(d3.empty(), "老文件照旧续得上", d3);
      checkEq(mio, 1, "max_index = 1");
      checkEq(epo, 1, "zero_epoch 读得回来");
      check(isoo == "2026-09-17T10:00:00", "started 读得回来");

      /* 旧表头除不尽 (10 / 3 → 4 点, 旧网格居中留白): 折算出的点数照样要认, 而且
       * **按点数比而不是按文件里那个 res 比** —— 否则刚对齐完的旧文件会被自己拒掉
       * (2026-10-27) */
      {
         const std::string odd_file =
            "# area_x_unit=10\n"
            "# area_y_unit=10\n"
            "# res_unit=3\n"
            "# pulses_per_unit=50000\n"
            "index,ix,iy,x_unit,y_unit,x_pul,y_pul,watts,ok,flags,"
            "pos_x_pul,pos_y_pul,spread_x_pul,spread_y_pul,unix_ms,elapsed_ms\n"
            "0,0,0,-4.5,-4.5,-225000,-225000,1.5,1,,0,0,0,0,1000,0\n";
         Params q;
         q.area_x_unit = 10.0;
         q.area_y_unit = 10.0;
         q.nx = q.ny = 4;            /* axisCount(10, 3) = 4 */
         const std::string d4 = csvParseForResume(odd_file, q, nullptr, nullptr, nullptr, nullptr);
         check(d4.empty(), "除不尽的旧网格按点数折算后仍然续得上", d4);

         q.nx = q.ny = 5;            /* 多一个点就是另一片网格 */
         const std::string d5 = csvParseForResume(odd_file, q, nullptr, nullptr, nullptr, nullptr);
         check(!d5.empty() && d5.find("分辨率") != std::string::npos,
               "点数不同仍然被拒", d5);
      }

      /* 新表头往返: csvMetaLines 写出去的 nx/ny 原样读得回来 */
      {
         Params q = p;
         q.nx = 7;
         q.ny = 9;
         const std::string text = csvMetaLines(q, "2026-10-27T10:00:00", 0) + csvColumnHeader();
         check(csvParseForResume(text, q, nullptr, nullptr, nullptr, nullptr).empty(),
               "新表头往返一致");
      }
   }
}

/* 续扫前把面板对齐到 CSV 的几何 (2026-09-29, docs/scan_sweep.md §44)。
 *
 * 这一支是**纯判据**: "能不能按这份 CSV 对齐"。界面那一步 (把结论设进那几个控件 / 最终没成
 * 时退回去) 在 scanwindow.cpp 里, 自检够不着 —— 所以这里把每一种情形钉死, 屏幕前只需要看
 * "那几个数有没有真的跟着变" (报告时这两半要分开说)。 */
static void test_csvalign()
{
   caseBegin("csvalign: 四项照单全收, 别的字段一个都不动");

   const Params csv_p;        /* 27×27 mm / 0.5 mm / 50000 pul per mm —— 表头照它写 */
   Params cur = csv_p;
   cur.area_x_unit     = 30.0;
   cur.area_y_unit     = 30.0;
   cur.nx              = 121;          /* 30 / 120 = 0.25 mm */
   cur.ny              = 121;
   cur.pulses_per_unit = 10000.0;
   /* 那四项之外的都设成与缺省不同的值: 对齐不许碰它们 */
   cur.speed_pul_s       = 5000;
   cur.dwell_ms          = 50;
   cur.settle_ms         = 20;
   cur.samples_per_point = 3;
   cur.mode              = ScanMode::SameDir;
   cur.start_positive    = false;
   cur.meter_interval_ms = 500;
   cur.range_pul         = autoRangePul(cur);

   const std::string head = csvMetaLines(csv_p, "2026-09-29T10:00:00", 1);

   Params out;
   const std::string r = csvAlignParams(head, cur, &out);
   check(r.empty(), "一份正常的表头照收", r);
   checkNear(out.area_x_unit, 27.0, "区域X 按 CSV");
   checkNear(out.area_y_unit, 27.0, "区域Y 按 CSV");
   checkEq(out.nx, 55, "点数X 按 CSV");
   checkEq(out.ny, 55, "点数Y 按 CSV");
   checkNear(resX(out), 0.5, "分辨率由点数与区域算出");
   checkNear(out.pulses_per_unit, 50000.0, "每 mm 脉冲数按 CSV");
   checkEq(out.speed_pul_s, 5000, "扫描速度不许被动");
   checkEq(out.dwell_ms, 50, "停留不许被动");
   checkEq(out.settle_ms, 20, "稳定不许被动");
   checkEq(out.samples_per_point, 3, "采样次数不许被动");
   check(out.mode == ScanMode::SameDir, "扫描方式不许被动");
   check(!out.start_positive, "起始方向不许被动");
   checkEq(out.meter_interval_ms, 500, "功率计间隔不许被动");
   /* 量程是"由区域算出来的"(autoRangePul), 所以它**要**跟着变 —— 这是"别的字段一个都不动"
    * 的唯一例外, 理由见 csvAlignParams 里那段 (不重算会拿旧量程量新区域) */
   checkEq(out.range_pul, autoRangePul(out), "量程按新几何重算");
   checkEq((long long)out.range_pul, (long long)autoRangePul(csv_p), "而且就是那份几何的量程");

   caseBegin("csvalign: 本来就一样就一个字都不说");
   Params same;
   const std::string r2 = csvAlignParams(head, csv_p, &same);
   check(r2.empty(), "表头与当前一致时也是空串", r2);
   check(same.speed_pul_s == csv_p.speed_pul_s && same.dwell_ms == csv_p.dwell_ms
            && same.settle_ms == csv_p.settle_ms
            && same.samples_per_point == csv_p.samples_per_point
            && same.mode == csv_p.mode
            && same.start_positive == csv_p.start_positive
            && same.meter_interval_ms == csv_p.meter_interval_ms,
         "而且整份逐项等于原来那一份");
   /* range_pul 是唯一的例外: 它由区域算出来。csv_p 里那个 0 是"还没算过"的写法
    * (UI 那条路上 currentParams() 从来不留 0), 出来的是算好的那一份 */
   checkEq((long long)same.range_pul, (long long)autoRangePul(csv_p), "量程归一成算好的那一份");

   caseBegin("csvalign: 表头不全就拒绝, 而且一个数都不许写出去");
   /* out 里先放哨兵: 拒绝时**连一项都不许被写过** —— 界面那一侧就是"一个控件都不动" */
   Params sent;
   sent.area_x_unit = -7; sent.area_y_unit = -8; sent.nx = -9; sent.ny = -9;
   sent.pulses_per_unit = -10;
   const std::string r3 = csvAlignParams(csvColumnHeader(), csv_p, &sent);
   check(!r3.empty() && r3.find("表头不完整") != std::string::npos, "连表头都没有", r3);
   checkNear(sent.area_x_unit, -7, "拒绝时不许写 out");

   /* 缺一项 (这里缺 pulses_per_unit): 本程序写出来的表头永远俱全 (csvMetaLines),
    * 少一项只可能是手改/截断的文件 */
   std::string three =
      "# scan v1\n# area_x_unit=27.000000 area_y_unit=27.000000 res_unit=0.500000\n";
   three += csvColumnHeader();
   const std::string r4 = csvAlignParams(three, csv_p, &sent);
   check(!r4.empty() && r4.find("表头不完整") != std::string::npos, "缺一项也算表头不完整", r4);

   caseBegin("csvalign: 值超出面板可设的范围就拒绝 (setValue 会静默把它夹小)");
   {
      Params big = csv_p;
      big.area_x_unit = 600.0;
      const std::string r5 = csvAlignParams(csvMetaLines(big, "x", 1), csv_p, &sent);
      check(!r5.empty() && r5.find("区域X(mm)") != std::string::npos
               && r5.find("600") != std::string::npos,
            "区域 600 mm 超出上限, 说出是哪一项", r5);

      /* 新表头的点数超出可设范围 (2026-10-27) */
      Params huge = csv_p;
      huge.nx = kGeomCountMax + 1;
      const std::string r6 = csvAlignParams(csvMetaLines(huge, "x", 1), csv_p, &sent);
      check(!r6.empty() && r6.find("点数X") != std::string::npos, "点数 200001 超出上限", r6);
      /* ★ 那句话里的数必须**原样**印出来: 按 3 位小数印就成了 0.000, 恰好把要说的那个数藏掉 */
      check(r6.find("200001") != std::string::npos, "而且原样印出读到的是多少", r6);

      /* 旧表头 (只有 res_unit) 折算不出可用的点数: 拒绝, 而且原样印出那个分辨率 */
      std::string old_tiny =
         "# scan v1\n"
         "# area_x_unit=27 area_y_unit=27 res_unit=0.0001 pulses_per_unit=50000\n";
      old_tiny += csvColumnHeader();
      const std::string r6b = csvAlignParams(old_tiny, csv_p, &sent);
      check(!r6b.empty() && r6b.find("res_unit") != std::string::npos,
            "旧表的极小分辨率折算失败", r6b);
      check(r6b.find("0.0001") != std::string::npos, "旧表也原样印出", r6b);

      Params ppu = csv_p;
      ppu.pulses_per_unit = 50.0;
      const std::string r7 = csvAlignParams(csvMetaLines(ppu, "x", 1), csv_p, &sent);
      check(!r7.empty() && r7.find("每 mm 脉冲数") != std::string::npos,
            "每 mm 脉冲数 50 低于下限", r7);
   }

   caseBegin("csvalign: 那份几何自己就不合法也拒绝");
   {
      Params bad = csv_p;
      bad.area_x_unit = 0.1;         /* 0.1 / 109 = 0.000917 mm, 低于 0.001 的下限 */
      bad.nx          = 110;
      const std::string r8 = csvAlignParams(csvMetaLines(bad, "x", 1), csv_p, &sent);
      check(!r8.empty() && r8.find("不合法") != std::string::npos, "派生分辨率低于下限", r8);
   }

   caseBegin("csvalign: 区域变大不许被旧量程误判 (range_pul 是算出来的, 不是一条参数)");
   {
      /* 当前是很小的一片: 量程被 kCanvasHalfUnits 托到 16 mm = 800000 pul。
       * CSV 是 40×40 mm -> 最远点 20 mm = 1000000 pul, 比那个量程还远 ——
       * 不重算 range_pul 的话 validate() 会拿旧量程量新区域, 一个完全正常的 CSV 被拒。 */
      Params small = csv_p;
      small.area_x_unit = 3.0;
      small.area_y_unit = 3.0;
      small.range_pul   = autoRangePul(small);

      Params wide = csv_p;
      wide.area_x_unit = 40.0;
      wide.area_y_unit = 40.0;

      Params out2;
      const std::string r9 = csvAlignParams(csvMetaLines(wide, "x", 1), small, &out2);
      check(r9.empty(), "40×40 的 CSV 对齐得进去, 不该被旧量程拦下", r9);
      checkNear(out2.area_x_unit, 40.0, "区域X 按 CSV");
      checkEq((long long)out2.range_pul, (long long)autoRangePul(wide), "量程重算成新几何那一份");
   }

   caseBegin("csvalign: 老的兜底一个字没变 (对齐之外那条路还在)");
   {
      /* csvParseForResume 照旧比差异、照旧拒绝 —— 它现在管的是手改过的 CSV 与不走界面的调用方 */
      Params other = csv_p;
      other.nx = other.ny = 109;       /* 27 / 108 = 0.25 */
      const std::string d = csvParseForResume(head, other, nullptr, nullptr, nullptr, nullptr);
      check(!d.empty(), "几何不同仍然给差异句", d);
      check(d.find("分辨率") != std::string::npos, "而且照旧指名道姓", d);
   }
}

/* ---------------------------------------------------------------- 续扫装载 */

/* 做一份"没采完"的 CSV: 跑够 npoints 个点就中止。返回文件里已经采完的点数 (-1 = 起不来) */
static int makePartialCsv(const QString &csv, const Params &p, int npoints)
{
   Rig r;
   r.ctrl.setParams(p);
   r.ctrl.rebuildPlan();
   r.meter.setValue(3.0);

   QString err;
   if (!r.startScan(csv, &err))
      return -1;

   r.runUntil([&] { return r.ctrl.completedPoints() >= npoints; });
   r.ctrl.abort(QStringLiteral("操作员按了中止"));
   return r.ctrl.completedPoints();
}

static bool writeTextFile(const QString &path, const QString &text)
{
   QFile f(path);
   if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate))
      return false;
   const QByteArray b = text.toUtf8();
   f.write(b);
   f.close();
   return true;
}

/* 一格一格数 doneMask 里为真的格子 —— 画布上那半张图的直接证据 */
static int countDoneCells(const ScanController &c)
{
   int n = 0;
   for (int ix = 0; ix < c.gridNx(); ix++)
      for (int iy = 0; iy < c.gridNy(); iy++)
         if (c.cellDone(ix, iy))
            n++;
   return n;
}

/* 续扫拆成两步 (2026-09-29): 打开一份 CSV **只读入**, 按「继续」才开始补点。
 *
 * 这个函数钉的就是"拆开"这件事本身 —— 装载完一步不走 / 「继续」才走 / 拦下时留在装载态 /
 * 那两条前提在「继续」那一刻重查 / 装载失败不留痕 / 「中止」放弃装载 / 装载态不许新建。
 * 老的一口气那条路 (resumeScan = 读入 + 立刻开跑) 照旧在 test_run 里钉着。 */
static void test_resumeload()
{
   QTemporaryDir dir;

   caseBegin("resumeload: 打开 CSV 只读入, 滑台一步不走");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);      /* 窗口在「连接 / 设为区域中心」时做的事 */

      const QString csv = dir.filePath("loaded.csv");
      const int in_file = makePartialCsv(csv, p, 3);
      checkEq(in_file, 3, "先做一份只采了 3 个点的文件");

      QString err, why;
      check(r.loadOnlyScan(csv, &err, &why), "装载", (err + " | " + why).toStdString());
      check(why.isEmpty(), "世代一致, 没有要确认的差异", why.toStdString());

      check(r.ctrl.state() == ScanController::State::Loaded, "状态是 Loaded");
      check(!r.ctrl.running(), "Loaded 不算 running");

      /* **"一步没走"最硬的两句**: armRun 在 startPoint() 之前就 setSpeed 两次, 所以
       * "一次速度都没设过"等价于"压根没进 armRun"。单看 want 有歧义 —— 它初值就是 0,
       * 而 postStop() 也写 want */
      checkEq(r.bus.nspeed, 0, "一次速度都没设过 (armRun 没被走到)");
      checkEq(r.bus.ntarget, 0, "一个目标都没下发");

      checkEq(r.ctrl.pendingPoints(), 25 - in_file, "待补点数 = 总点数 - 文件里已有的");
      checkEq(r.ctrl.completedPoints(), in_file, "上半场读进结果网格");
      checkEq(countDoneCells(r.ctrl), in_file, "上半场那几格在 doneMask 里为真 (画布会画出来)");
      check(r.ctrl.csvPath().endsWith(QStringLiteral("loaded.csv")),
            "追加句柄开着的是这份文件", r.ctrl.csvPath().toStdString());

      /* 拨 50 拍: 状态机一个字节都不该动。**不能用 runToIdle()** —— 它只认 Done/Aborted,
       * 装载态会让它空转满 120 s 才失败, 看起来像卡死 */
      const ScanController::State st0 = r.ctrl.state();
      const int32_t px0 = r.bus.pos(0), py0 = r.bus.pos(1);
      const int32_t wx0 = r.bus.want(0), wy0 = r.bus.want(1);
      for (int k = 0; k < 50; k++)
         r.stepOnce();
      check(r.ctrl.state() == st0, "拨 50 拍之后状态没变");
      checkEq(r.bus.pos(0), px0, "拨 50 拍之后 X 位置没动");
      checkEq(r.bus.pos(1), py0, "拨 50 拍之后 Y 位置没动");
      checkEq(r.bus.want(0), wx0, "拨 50 拍之后 X 目标没动");
      checkEq(r.bus.want(1), wy0, "拨 50 拍之后 Y 目标没动");
      checkEq(r.bus.ntarget, 0, "拨 50 拍之后还是一个目标都没下发");
      checkEq(r.bus.nspeed, 0, "拨 50 拍之后还是一次速度都没设过");
      checkEq(r.ctrl.completedPoints(), in_file, "拨 50 拍之后已采点数没变");

      /* ---- 按「继续」才开始走 ---- */
      caseBegin("resumeload: 按「继续」才开始补点, 补的是待补集合里第一个");

      const std::vector<Point> plan = buildPlan(p);
      int first_pending = -1;
      for (size_t i = 0; i < plan.size(); i++)
      {
         if (!r.ctrl.cellDone(plan[i].ix, plan[i].iy))
         {
            first_pending = (int)i;
            break;
         }
      }
      checkEq(first_pending, in_file, "待补集合的第一个 = 点列里第 in_file 个 (不是第 0 个)");

      err.clear();
      check(r.beginLoadedRun(&err), "按「继续」", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Moving, "这才走到 Moving");
      checkEq(r.bus.nspeed, 2, "armRun 在 startPoint 之前设了两次速度");
      checkEq(r.ctrl.index(), first_pending, "第一个补的是待补集合里的第一个 (按点列顺序)");

      check(r.runToIdle(), "补完这一轮");
      checkEq(r.ctrl.completedPoints(), 25, "补完全部 25 格");
      checkEq(r.ctrl.pendingPoints(), 0, "待补点数归零");

      /* 「继续」只在装载态算数: 跑完之后再按一次, 不该把整张网格重跑一遍 */
      err.clear();
      check(!r.beginLoadedRun(&err), "一轮跑完之后再按「继续」不成");
      check(r.ctrl.state() == ScanController::State::Done, "而且没把状态搅乱");
   }

   /* 装载时那句 m_ord_i = 0 是硬需求, 而**只有"这个控制器刚跑过一轮"才看得出来**:
    * pendingPoints() 就是 m_order.size() - m_ord_i, 而 m_ord_i 唯一被清零的地方是 armRun。
    * 漏掉它, 装载完之后它还是上一轮跑到的下标 —— 画布左上角那行「N / M 点, 剩 K」是**无条件**
    * 读 pendingPoints() 的, 于是屏幕上印一个负数, 而那个位置 scanwindow.cpp 根本管不着 */
   caseBegin("resumeload: 装载前刚跑过一轮 → 待补点数不能从上一轮的下标接着算");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      QString err, why;

      check(r.startScan(dir.filePath("first_round.csv"), &err), "先跑完一整轮", err.toStdString());
      check(r.runToIdle(), "跑完");
      checkEq(r.ctrl.pendingPoints(), 0, "跑完之后是 0 (m_ord_i 停在 25 上)");

      const QString csv = dir.filePath("after_round.csv");
      const int in_file = makePartialCsv(csv, p, 3);
      checkEq(in_file, 3, "只采了 3 个点的文件");

      check(r.loadOnlyScan(csv, &err, &why), "装载", err.toStdString());
      checkEq(r.ctrl.pendingPoints(), 25 - in_file,
              "待补点数 = 25 - 文件里已有的 (不是 22 - 25 那个负数)");
   }

   caseBegin("resumeload: 按「继续」被拦下时留在装载态, 装载不丢");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString csv = dir.filePath("cont.csv");
      const int in_file = makePartialCsv(csv, p, 3);
      checkEq(in_file, 3, "只采了 3 个点的文件");

      QString err, why;
      check(r.loadOnlyScan(csv, &err, &why), "装载", err.toStdString());
      const int pend = r.ctrl.pendingPoints();
      checkEq(pend, 25 - in_file, "要补的点 = 总点数 - 文件里已有的");

      r.bus.setInOp(false);
      err.clear();
      check(!r.beginLoadedRun(&err), "总线不在 OP 时「继续」被拦下");
      check(err.contains(QStringLiteral("OP")), "那句话点名 OP", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Loaded, "仍然停在装载态");
      checkEq(r.ctrl.pendingPoints(), pend, "要补的点一个没丢");
      checkEq(r.bus.ntarget, 0, "还是一步没走");

      r.bus.setInOp(true);
      err.clear();
      check(r.beginLoadedRun(&err), "接好之后按一次就成", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Moving, "走起来了");
      r.ctrl.abort(QStringLiteral("收尾"));
   }

   /* 装载与「继续」之间多了一段"人看着屏幕"的时间, 而这段时间里**工作线程自己会搬零点**
    * (掉线重连时沿用不了就重取)。界面锁得住按钮, 锁不住工作线程 —— 所以那两问只能落在
    * 控制器里。下面两条各钉一道 */
   caseBegin("resumeload: 装载之后搬过零点 → 「继续」被拦下");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString csv = dir.filePath("epoch.csv");
      checkEq(makePartialCsv(csv, p, 3), 3, "只采了 3 个点的文件");

      QString err, why;
      check(r.loadOnlyScan(csv, &err, &why), "装载", err.toStdString());

      r.ctrl.setZeroEpoch(r.ctrl.zeroEpoch() + 1);   /* 回零 / 设中心 / 重连时重取 */
      err.clear();
      check(!r.beginLoadedRun(&err), "零点世代变了 → 拦下");
      check(err.contains(QStringLiteral("零点")), "那句话点名零点", err.toStdString());
      check(err.contains(QStringLiteral("中止")), "而且说了出路", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Loaded, "留在装载态");
      checkEq(r.bus.ntarget, 0, "一个目标都没下发");

      r.ctrl.abort(QStringLiteral("收尾"));
   }

   caseBegin("resumeload: 装载之后改了几何 → 「继续」被拦下");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString csv = dir.filePath("geom.csv");
      checkEq(makePartialCsv(csv, p, 3), 3, "只采了 3 个点的文件");

      QString err, why;
      check(r.loadOnlyScan(csv, &err, &why), "装载", err.toStdString());

      /* 绕过界面那道锁直接改 (界面上那四项是灰的) —— armRun 只查 paramsError(),
       * **不查 m_order 的下标还对不对得上 m_plan**, 所以这一道非有不可 */
      Params q = p;
      q.nx = q.ny = 9;                 /* 2 / 8 = 0.25 */
      r.ctrl.setParams(q);
      checkEq(r.ctrl.totalPoints(), 81, "点列真的换了 (9×9), 老下标已经对不上");

      err.clear();
      check(!r.beginLoadedRun(&err), "几何变了 → 拦下");
      check(err.contains(QStringLiteral("几何")), "那句话点名几何", err.toStdString());
      check(err.contains(QStringLiteral("中止")), "而且说了出路", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Loaded, "留在装载态");

      r.ctrl.abort(QStringLiteral("收尾"));
   }

   caseBegin("resumeload: 拒绝都排在动状态之前 (采完的文件 2026-09-30 起不再拒绝)");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      QString err;

      /* (a) 点已经采完 —— **装得进来** (2026-09-30, §49.4)。
       *
       * 这一组在 2026-09-29 钉的是反过来的那句话 (「采完的文件装不进来」), 这一轮判据反了:
       * 打开一份旧数据、挑几格重测是「打开 CSV」与"补点"并列的第二条用途 (用户原话:
       * 「扫完了可以重扫单点并把数据加在最后」)。**"不留痕"这个意思换一条判据承着** ——
       * 它本来要防的是"拒绝之后在控制器里留下半截状态", 现在的判据是"装进来之后画布上就是
       * 那 25 格"。
       *
       * **用一套自己的 Rig** (下面 (b) 还要拿干净的 r 去拒绝): 装载是"进得去"的, 装在同一个
       * 控制器上会让 (b) 撞上"已打开一份 CSV, 请先「中止」"而不是它要量的那句几何差异。 */
      {
         const QString full = dir.filePath("full.csv");
         Rig ra;
         ra.ctrl.setParams(p);
         ra.ctrl.rebuildPlan();
         ra.meter.setValue(3.0);
         check(ra.startScan(full, &err), "先跑完一整轮", err.toStdString());
         check(ra.runToIdle(), "跑完");

         err.clear();
         check(ra.loadOnlyScan(full, &err), "采完的文件装得进来", err.toStdString());
         check(ra.ctrl.state() == ScanController::State::Loaded, "进了装载态");
         checkEq(ra.ctrl.pendingPoints(), 0, "一个待补的点都没有");
         checkEq(countDoneCells(ra.ctrl), 25, "画布上是那份文件里的一整张图");
      }

      /* (b) 几何对不上 (手写一份别的分辨率的 CSV, 不走界面那次对齐) */
      {
         Params other = p;
         other.nx = other.ny = 9;      /* 2 / 8 = 0.25 */
         std::string text = csvMetaLines(other, "2026-09-17T10:00:00", 0);
         text += csvColumnHeader();
         text += "\n";

         const QString bad = dir.filePath("other_geom.csv");
         check(writeTextFile(bad, QString::fromStdString(text)), "写一份几何不同的 CSV");

         err.clear();
         check(!r.loadOnlyScan(bad, &err), "几何不同的装不进来");
         check(err.contains(QStringLiteral("分辨率")), "那句话照旧指名道姓", err.toStdString());
         check(r.ctrl.state() != ScanController::State::Loaded, "没进装载态");
      }
   }

   caseBegin("resumeload: 「中止」放弃装载 (回未装载, 画布上那半张图一起清掉)");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString csv = dir.filePath("discard.csv");
      const int in_file = makePartialCsv(csv, p, 3);
      checkEq(in_file, 3, "只采了 3 个点的文件");

      QString err, why;
      check(r.loadOnlyScan(csv, &err, &why), "装载", err.toStdString());

      /* 一个点都没跑过 → 不该有"扫描结束"这回事 */
      int finished = 0;
      QObject::connect(&r.ctrl, &ScanController::runFinished,
                       [&finished](bool) { finished++; });

      checkEq(r.ctrl.pendingPoints(), 25 - in_file, "装载着, 有待补的点");
      checkEq(countDoneCells(r.ctrl), in_file, "画布上有上半场");

      r.ctrl.abort(QStringLiteral("操作员放弃装载"));

      check(r.ctrl.state() == ScanController::State::Idle, "回到未装载 (Idle)");
      check(!r.ctrl.running(), "本来就也没在跑");
      checkEq(r.ctrl.pendingPoints(), 0, "待补点数清零");
      checkEq(finished, 0, "没有发 runFinished");
      /* 句柄真的关了 —— 单点重测那条路的判据就是 !m_log.isOpen(), 关着它才拒
       * (csvPath() 不能当证据: ScanLog::close() 刻意不清 m_path) */
      err.clear();
      check(!r.retestAt(0, 0, &err), "装载丢掉之后单点重测也拒 (无文件可追加 = 句柄确实关了)");
      check(err.contains(QStringLiteral("无文件可追加")), "而且拒的理由就是这一条",
            err.toStdString());
      /* 清掉那半张图不是"顺手": 那三个结果数组从文件里读进来之后**谁都不会替它清**
       * (rebuildPlan 几何没变就提前 return, start 只重排 m_order)。不清的话,
       * "中止装载 → 开始扫描"之后图上画的是被放弃的那份文件的值 */
      checkEq(countDoneCells(r.ctrl), 0, "画布上那份上半场也清掉了");
      checkEq(r.ctrl.completedPoints(), 0, "已采点数归零");

      /* 用户答复里明说的那条出路: 放弃之后能按「开始扫描」新建一轮 */
      err.clear();
      check(r.startScan(dir.filePath("after_abort.csv"), &err),
            "放弃装载之后能新建一轮", err.toStdString());
      r.ctrl.abort(QStringLiteral("收尾"));
   }

   caseBegin("resumeload: 装载态下不许新建一轮 / 不许单点重测");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString csv = dir.filePath("blocked.csv");
      checkEq(makePartialCsv(csv, p, 3), 3, "只采了 3 个点的文件");

      QString err, why;
      check(r.loadOnlyScan(csv, &err, &why), "装载", err.toStdString());
      const int pend = r.ctrl.pendingPoints();

      err.clear();
      check(!r.startScan(dir.filePath("never.csv"), &err), "装载态下 start 被拒");
      check(err.contains(QStringLiteral("中止")), "那句话说了出路", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Loaded, "还在装载态");
      checkEq(r.ctrl.pendingPoints(), pend, "要补的点没被动过");

      /* 这一句**特别容易漏**: retest 下面那句 !m_log.isOpen() 在装载态恰好不成立
       * (追加句柄正开着), 所以它不是这道闸 —— 放开的话 m_order 会被换成那一个点,
       * "要补哪些点"当场没了, 一声不响。
       *
       * 判据 2026-09-30 改成**"有待补的点"才拒** (§49.4): 这一组装的是一份 3/25 的文件,
       * pendingPoints() == 25-3 > 0, 所以结论一个字不变 —— 变的只是理由。判据从"在不在
       * 装载态"挪到"那个集合里还有没有东西", 因为采完的文件里 m_order 本来就是空的,
       * 没有集合可顶 (那正是"打开旧数据挑几格重测"这条用途) */
      err.clear();
      check(!r.retestAt(0, 0, &err), "装载态下 retest 被拒");
      check(err.contains(QStringLiteral("中止")), "那句话也说了出路", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Loaded, "还在装载态");
      checkEq(r.ctrl.pendingPoints(), pend, "要补的点集合没被动过");

      r.ctrl.abort(QStringLiteral("收尾"));
   }

   caseBegin("resumeload: 老路 (读入 + 立刻开跑) 一个字没变");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString csv = dir.filePath("old_path.csv");
      checkEq(makePartialCsv(csv, p, 3), 3, "只采了 3 个点的文件");

      QString err, why;
      check(r.resumeScan(csv, false, &err, &why),
            "老路照旧接受", (err + " | " + why).toStdString());
      check(r.ctrl.state() == ScanController::State::Moving, "而且当场就在走 (中间没停过)");
      check(!r.ctrl.loaded(), "不是装载态");

      check(r.runToIdle(), "跑完");
      checkEq(r.ctrl.completedPoints(), 25, "补齐 25 格");
   }

   /* ================================================================
    * 2026-09-30 (§49): 「打开一份采完的 CSV」+ 「新建 CSV」那两条路
    * ================================================================ */

   caseBegin("resumeload: 采完的文件也能打开 (待补点数为 0)");
   {
      const Params p = Rig::smallParams();

      /* 先跑一份**完整**的: 用一个临时 Rig 写完就丢掉 —— 主角是下面那个"打开它"的控制器 */
      const QString full = dir.filePath("complete.csv");
      {
         Rig w;
         w.ctrl.setParams(p);
         w.ctrl.rebuildPlan();
         w.meter.setValue(3.0);
         QString err;
         check(w.startScan(full, &err), "先跑完一整轮", err.toStdString());
         check(w.runToIdle(), "跑完");
         checkEq(w.ctrl.completedPoints(), 25, "文件里是 25 个点");
      }

      Rig r;
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      QString err, why;
      check(r.loadOnlyScan(full, &err, &why), "采完的文件装得进来", (err + " | " + why).toStdString());
      check(r.ctrl.state() == ScanController::State::Loaded, "状态是 Loaded");
      checkEq(r.ctrl.pendingPoints(), 0, "一个待补的点都没有");
      checkEq(r.ctrl.completedPoints(), 25, "已采点数 = 25 (整份都读回来了)");
      checkEq(countDoneCells(r.ctrl), 25, "画布上是完整一张图");
      checkEq(r.bus.nspeed, 0, "装载这一路一次速度都没设过 (armRun 没被走到)");
      checkEq(r.bus.ntarget, 0, "一个目标都没下发");

      /* 拨 50 拍, 一个字节都不该动 —— 与"打开一份没采完的"同一条 (上面那一组钉的) */
      for (int k = 0; k < 50; k++)
         r.stepOnce();
      check(r.ctrl.state() == ScanController::State::Loaded, "拨 50 拍之后还在装载态");
      checkEq(r.bus.ntarget, 0, "拨 50 拍之后还是一个目标都没下发");

      /* ---- 按「继续」被拒, **而且留在装载态** ---- */
      caseBegin("resumeload: 采完的文件按「继续」被拒, 且留在装载态");
      err.clear();
      check(!r.beginLoadedRun(&err), "没有要补的点 → 拒");
      check(err.contains(QStringLiteral("已全部采完")), "那句话点名了现象", err.toStdString());
      check(err.contains(QStringLiteral("重测选中点")), "而且给了唯一的出路", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Loaded, "留在装载态 (接好线 / 换一份再按一次就行)");
      checkEq(r.bus.ntarget, 0, "拒了就是一步没走");

      /* 这一句必须是**这道闸**给的, 不是 armRun 里那句「网格中没有要扫的点。」
       * —— 那一条排在"未连接 / 不在 OP / 正在回零 / 功率计未打开"**之后**, 掉过线时
       * 屏幕上先看到的就是一句与现象毫不相干的话 */
      check(!err.contains(QStringLiteral("网格中没有要扫的点")),
            "走的是 beginLoadedRun 那道闸, 不是 armRun 那句兜底", err.toStdString());

      /* ---- 单点重测: 这才是这份文件能做的事 ---- */
      caseBegin("resumeload: 采完的文件可以单点重测 (值换成新的, 格数不变)");
      const int done_before = countDoneCells(r.ctrl);
      checkEq(done_before, 25, "重测之前是满的");
      r.meter.setValue(7.0);          /* 换一个值, 才看得出"这一格被重测了" */

      err.clear();
      check(r.retestAt(0, 0, &err), "有待补点才拒, 采完的反而放行", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Moving, "当场就走 (armRun 那一路)");
      check(r.runToIdle(), "走完这一个点");
      checkNear(r.ctrl.cellValue(0, 0), 7.0, "那一格的值换成了重测的这一次");
      checkEq(countDoneCells(r.ctrl), done_before, "格数不变 (重测是覆盖, 不是多一个点)");
      check(r.ctrl.state() == ScanController::State::Done, "单点重测走完 = 本轮结束");
      checkEq(r.ctrl.pendingPoints(), 0, "待补点数归零 (点列收掉了, 见 advance())");

      r.ctrl.abort(QStringLiteral("收尾"));
   }

   caseBegin("resumeload: 有待补的点时单点重测仍被拒 (与采完的那份正相反)");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString csv = dir.filePath("pending_retest.csv");
      checkEq(makePartialCsv(csv, p, 3), 3, "只采了 3 个点的文件");

      QString err, why;
      check(r.loadOnlyScan(csv, &err, &why), "装载", err.toStdString());
      const int pend = r.ctrl.pendingPoints();
      checkEq(pend, 22, "3/25 → 22 个待补");

      err.clear();
      check(!r.retestAt(0, 0, &err), "有待补的点 → 拒 (顶掉那个集合就一声不响了)");
      check(err.contains(QStringLiteral("中止")), "那句话说了出路", err.toStdString());
      check(err.contains(QStringLiteral("22")), "而且把待补点数报出来", err.toStdString());
      checkEq(r.ctrl.pendingPoints(), pend, "要补的点集合没被动过");
      check(r.ctrl.state() == ScanController::State::Loaded, "还在装载态");

      r.ctrl.abort(QStringLiteral("收尾"));
   }

   /* 「打开态下再打开一份」= 换一份 (2026-09-30, docs/scan_sweep.md §49.9)。
    *
    * 用户原话是「打开 csv 的时候不要只有一个中止按钮」: 从前进这一条路直接是一句
    * `if (loaded()) return fail(...)`, 于是"想看看/接着另一份"只剩「中止」—— 而「中止」在
    * 屏幕上说的是"把这一轮的扫描停下", 用它来"换一份"是两件事。 */
   caseBegin("resumeload: 打开态下再打开一份 = 换一份 (画面整张重铺, 不留上一份的格子)");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      /* 两份文件采的是**同一张网格的前若干个点**, 但采的数量不同 (3 与 7)。
       * 这样"格数"本身就是判据: 整份覆写的结论是 7, 而"把新的贴上去"会得到 7 也一样 ——
       * 所以下面还反过来再换回 3 的那一份, 靠第二次的 3 把"只加不减"钉死。 */
      const QString a = dir.filePath("swap_a.csv");
      const QString b = dir.filePath("swap_b.csv");
      checkEq(makePartialCsv(a, p, 3), 3, "A 采了 3 个点");
      checkEq(makePartialCsv(b, p, 7), 7, "B 采了 7 个点");

      QString err, why;
      check(r.loadOnlyScan(a, &err, &why), "先打开 A", err.toStdString());
      checkEq(countDoneCells(r.ctrl), 3, "画布上是 A 的 3 格");
      checkEq(r.ctrl.pendingPoints(), 22, "A 有 22 个待补");

      /* 换一份: 打开态下 loadResume 照收 —— 这一句就是本轮新开的那条路 */
      err.clear(); why.clear();
      check(r.loadOnlyScan(b, &err, &why), "打开态下直接打开 B (不用先「中止」)", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Loaded, "还是在打开态");
      checkEq(countDoneCells(r.ctrl), 7, "画布换成 B 的 7 格");
      checkEq(r.ctrl.pendingPoints(), 18, "待补点数跟着换成 B 的");

      /* 再换回去: 3 < 7, 所以这一条把"只贴不减"排掉 */
      err.clear(); why.clear();
      check(r.loadOnlyScan(a, &err, &why), "再换回 A", err.toStdString());
      checkEq(countDoneCells(r.ctrl), 3, "B 多出来的那 4 格变回未采 (整份重铺, 不是叠加)");
      checkEq(r.ctrl.pendingPoints(), 22, "待补点数回到 22");

      r.ctrl.abort(QStringLiteral("收尾"));
   }

   caseBegin("resumeload: 换一份没换成 → 手里那一份一个字节都没动");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString a = dir.filePath("keep_a.csv");
      checkEq(makePartialCsv(a, p, 3), 3, "A 采了 3 个点");

      QString err, why;
      check(r.loadOnlyScan(a, &err, &why), "先打开 A", err.toStdString());

      /* 手写一份几何不同的 (不走界面那次对齐 —— 它就是用来当场被拒的) */
      Params other = p;
      other.nx = other.ny = 9;         /* 2 / 8 = 0.25 */
      std::string text = csvMetaLines(other, "2026-09-17T10:00:00", 0);
      text += csvColumnHeader();
      text += "\n";
      const QString bad = dir.filePath("swap_bad.csv");
      check(writeTextFile(bad, QString::fromStdString(text)), "写一份几何不同的 CSV");

      /* 不传 why (与上面那组 (b) 同一个理由): 几何差异那句走的是"why 非空就写 why"那条路,
       * 传了 why 它就不在 err 里, 而这一句要钉的是"指名道姓" */
      err.clear();
      check(!r.loadOnlyScan(bad, &err), "几何不同 → 换不成");
      check(err.contains(QStringLiteral("分辨率")), "那句话照旧指名道姓", err.toStdString());

      check(r.ctrl.state() == ScanController::State::Loaded, "还留在打开态");
      checkEq(countDoneCells(r.ctrl), 3, "画布上还是 A 的那 3 格");
      checkEq(r.ctrl.pendingPoints(), 22, "要补的点还是 A 那一份");

      /* 句柄也还是 A 的 —— 换失败时控制器把旧的**装了回去** (csvPath() 读的就是 m_log 手上
       * 那个句柄)。这一句钉的是那条回滚: 少了它, 屏幕上"看着没变"而下一行会写进一份
       * 根本没打开成的文件里 */
      check(r.ctrl.csvPath() == a, "写出句柄还是 A");

      err.clear();
      check(r.beginLoadedRun(&err), "A 照旧能接着补", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Moving, "走起来了");

      r.ctrl.abort(QStringLiteral("收尾"));
   }

   caseBegin("newfile: 新建清掉上一轮的结果与句柄");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      QString err;
      check(r.startScan(dir.filePath("tobediscarded.csv"), &err), "先跑一轮", err.toStdString());
      check(r.runToIdle(), "跑完");
      checkEq(countDoneCells(r.ctrl), 25, "跑完之后画布是满的");

      err.clear();
      check(r.ctrl.newFile(&err), "新建", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Idle, "回到 Idle");
      check(!r.ctrl.running(), "也没在跑");
      check(!r.ctrl.loaded(), "也不是装载态");
      checkEq(countDoneCells(r.ctrl), 0, "画布清空了");
      checkEq(r.ctrl.completedPoints(), 0, "已采点数归零");
      checkEq(r.ctrl.pendingPoints(), 0, "待补点数归零");

      /* 句柄真的关了 —— 单点重测那条路的判据就是 !m_log.isOpen()
       * (csvPath() 不能当证据: ScanLog::close() 刻意不清 m_path) */
      err.clear();
      check(!r.retestAt(0, 0, &err), "新建之后单点重测也拒 (没有可追加的文件)");
      check(err.contains(QStringLiteral("无文件可追加")), "而且拒的理由就是这一条",
            err.toStdString());
   }

   caseBegin("newfile: 装载态新建 = 放弃这次打开 (画布与句柄一起收掉)");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString csv = dir.filePath("discard_by_new.csv");
      checkEq(makePartialCsv(csv, p, 3), 3, "只采了 3 个点的文件");

      QString err, why;
      check(r.loadOnlyScan(csv, &err, &why), "装载", err.toStdString());
      checkEq(countDoneCells(r.ctrl), 3, "画布上有上半场");

      err.clear();
      check(r.ctrl.newFile(&err), "装载态下新建也成", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Idle, "回到 Idle (几何随之解锁)");
      checkEq(countDoneCells(r.ctrl), 0, "那半张图也清掉了");

      /* 那三个结果数组从文件里读进来之后**谁都不会替它清** (rebuildPlan 几何没变就提前
       * return, start 只重排 m_order) —— 不清的话 "新建 → 开始扫描" 之后图上画的是那份
       * 被放弃文件的值。上面的 countDoneCells 是这一条的直接证据 */

      /* 用户答复里明说的那条出路: 新建之后能按「开始扫描」 */
      err.clear();
      check(r.startScan(dir.filePath("after_new.csv"), &err), "新建之后能起一轮",
            err.toStdString());
      check(r.runToIdle(), "跑完");
      checkEq(r.ctrl.completedPoints(), 25, "新文件名下是干净的 25 格");
   }

   caseBegin("newfile: 运行中新建被拒");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      QString err;
      check(r.startScan(dir.filePath("running_new.csv"), &err), "起一轮", err.toStdString());
      check(r.ctrl.running(), "正在跑");

      err.clear();
      check(!r.ctrl.newFile(&err), "运行中 → 拒");
      check(err.contains(QStringLiteral("中止")), "那句话说了出路", err.toStdString());
      check(r.ctrl.running(), "拒了就是还在跑");
      check(r.ctrl.state() == ScanController::State::Moving, "状态没被动过");

      r.ctrl.abort(QStringLiteral("收尾"));
   }

   caseBegin("newfile: 路径框作废标志恰好置一次 (跑完 / 放弃打开 置, 打开成功不置)");
   {
      const Params p = Rig::smallParams();

      const QString full = dir.filePath("stale_full.csv");

      Rig r;
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      /* (1) 跑完一轮 → 置一次, 取走即清。**这一轮得由 r 自己跑** —— 拿另一个控制器跑完
       *     再来问 r 的标志, 量的是"新建过的那个控制器" (它当然没置) */
      QString err;
      check(r.startScan(full, &err), "先跑完一整轮", err.toStdString());
      check(r.runToIdle(), "跑完");
      check(r.ctrl.takeStaleCsvName(), "跑完一轮之后标志置着");
      check(!r.ctrl.takeStaleCsvName(), "取一次就清了 (名字只该换一次)");

      /* (2) 打开成功那一步**不置** —— 那之后要写的正是刚打开的那份文件,
       *     换名就等于把"接着往下补"变成"另起一份", 两半数据分家 */
      QString why;
      check(r.loadOnlyScan(full, &err, &why), "打开一份采完的", err.toStdString());
      check(!r.ctrl.takeStaleCsvName(), "打开成功不置 (这份文件就是接下来要写的)");

      /* (3) 放弃打开 → 置一次 (那份文件已经不再是要写的目标了) */
      r.ctrl.abort(QStringLiteral("操作员放弃打开"));
      check(r.ctrl.state() == ScanController::State::Idle, "放弃打开回 Idle");
      check(r.ctrl.takeStaleCsvName(), "放弃打开之后也置");
      check(!r.ctrl.takeStaleCsvName(), "同样只置一次");

      /* (4) 中止一轮也置 —— 中止那份文件还在盘上(句柄都还开着, 重测要用),
       *     而它已经不是"下一次「开始扫描」要写的文件"了。不置的话那一次就是 Truncate,
       *     静默清空刚中止下来的半份数据 ("已采数据保留在 CSV 中"这句话就成假的) */
      Rig r2;
      r2.ctrl.setParams(p);
      r2.ctrl.rebuildPlan();
      r2.meter.setValue(3.0);
      r2.ctrl.setZeroEpoch(0);
      QString e2;
      check(r2.startScan(dir.filePath("aborted_stale.csv"), &e2), "起一轮", e2.toStdString());
      /* 起一轮那一步**不置** (armRun 不碰这个标志) —— 先取干净, 下面量的是"中止"那一下 */
      while (r2.ctrl.takeStaleCsvName())
         ;
      r2.ctrl.abort(QStringLiteral("操作员中止"));
      check(r2.ctrl.state() == ScanController::State::Aborted, "中止了");
      check(r2.ctrl.takeStaleCsvName(), "中止一轮也置");
   }

   caseBegin("csv: 真跑一轮写出来的 time_local 与 # started= 同格式");
   {
      Rig r;
      const Params p = Rig::smallParams();
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);
      r.ctrl.setZeroEpoch(0);

      const QString csv = dir.filePath("timed.csv");
      QString err;
      check(r.startScan(csv, &err), "起一轮", err.toStdString());
      check(r.runToIdle(), "跑完");

      QFile f(csv);
      check(f.open(QIODevice::ReadOnly | QIODevice::Text), "读回那份 CSV", csv.toStdString());
      const QStringList lines = QString::fromUtf8(f.readAll())
                                   .split(QLatin1Char('\n'), Qt::SkipEmptyParts);
      f.close();

      QString started, last_row;
      for (const QString &l0 : lines)
      {
         const QString l = l0.trimmed();
         if (l.startsWith(QStringLiteral("# started=")))
            started = l.mid(10);
         else if (!l.startsWith(QLatin1Char('#')) && !l.startsWith(QStringLiteral("index,")))
            last_row = l;
      }

      /* 表头那一份 (起点) 与最后一行那一列 (每个点各一份) 必须是**同一种写法** ——
       * 两处一旦不同源, 屏幕上/表格里没人看得出来 */
      check(started.size() == 19, "started 是 19 个字符", started.toStdString());
      check(!last_row.isEmpty(), "有数据行");

      const QStringList flds = last_row.split(QLatin1Char(','));
      check(flds.size() >= 17, "最后一行至少 17 个字段", last_row.toStdString());
      const QString t = flds.last();
      checkEq(t.size(), 19, "time_local 是 19 个字符");
      check(t[10] == QLatin1Char('T'), "第 11 位是 T (日期与时间之间)", t.toStdString());
      check(t[4] == QLatin1Char('-') && t[7] == QLatin1Char('-'), "4 / 7 位是 -", t.toStdString());
      check(t[13] == QLatin1Char(':') && t[16] == QLatin1Char(':'),
            "13 / 16 位是 :", t.toStdString());
      check(t.left(10) == started.left(10), "日期那一段与 started 同一天",
            (t + " vs " + started).toStdString());
      /* 本机本地时间、**不带时区后缀** —— 与 # started= 同一个性质 (不能当 UTC 用) */
      check(!t.contains(QLatin1Char('Z')) && !t.contains(QLatin1Char('+')),
            "不带时区后缀", t.toStdString());
   }

   /* 2026-10-11: 补点必须按**网格下标**去比 mask, 不能拿点列下标当网格下标。
   *
   * 这一段是那个既有 bug 唯一的一处证据 —— 上面那一族用例**一条都抓不到它**: 它们手上的
   * 文件是"从头采到第 3 个点"的, 而蛇形里"采过的点在点列开头"与"在网格里就是那几格"
   * 碰巧是一回事 (行内是对折, 一行采满时 mask[i] 与 mask[cell] 逐点相同)。于是要**手写
   * 一份"采过的点散在中间"的 CSV** 才照得出来: 3 个点分别取在点列的第 6/13/21 位
   * (6 号是 row1 的第二个点 = 第 8 格, 下标与格号**不相等**, 这就是破那个巧合的地方)。
   *
   * 判据不数"待补几个" (两种写法算出来都是 22 —— 补集的大小一样, 错的只是**哪几个**),
   * 而是逐格看值: 文件里采过的那三格**不许被重采**, 没采过的 22 格**一格都不许漏**。 */
   caseBegin("resumeload: 采过的点散在中间时, 补的就是「没采过的那些」 (按下标配 mask 会重采 + 漏采)");
   {
      const Params p = Rig::smallParams();
      const std::vector<Point> plan = buildPlan(p);

      const int    pick[3] = {6, 13, 21};
      const double val[3]  = {11.0, 22.0, 33.0};

      bool idx_ne_cell = false;
      for (int k = 0; k < 3; k++)
         if (pick[k] != plan[pick[k]].iy * 5 + plan[pick[k]].ix)
            idx_ne_cell = true;
      check(idx_ne_cell, "挑的点里有点列下标 ≠ 网格下标 (否则这一条钉不住任何东西)");

      std::string text = csvMetaLines(p, "2026-10-11T10:00:00", 0);
      text += csvColumnHeader();
      text += "\n";
      for (int k = 0; k < 3; k++)
      {
         Row row;
         row.index = pick[k];
         row.pt    = plan[pick[k]];
         row.watts = val[k];
         row.ok    = true;
         text += csvRowLine(row);
      }

      QTemporaryDir dir;
      check(dir.isValid(), "temp dir");
      const QString csv = dir.filePath(QStringLiteral("scattered.csv"));
      check(writeTextFile(csv, QString::fromStdString(text)), "写一份采过的点散在中间的 CSV");

      Rig r;
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(9.0);
      r.ctrl.setZeroEpoch(0);

      QString err, why;
      check(r.loadOnlyScan(csv, &err, &why), "装载", (err + " | " + why).toStdString());
      checkEq(r.ctrl.pendingPoints(), 22, "3/25 → 22 个待补");

      check(r.beginLoadedRun(&err), "按「继续」", err.toStdString());
      check(r.runToIdle(), "补完这一轮");

      /* 采过的那三格一格都不许被重采 —— 值还是文件里那个数 */
      bool kept = true;
      std::string kept_why;
      for (int k = 0; k < 3; k++)
      {
         const double got = r.ctrl.cellValue(plan[pick[k]].ix, plan[pick[k]].iy);
         if (std::fabs(got - val[k]) > 1e-9)
         {
            kept = false;
            char b[96];
            std::snprintf(b, sizeof(b), "格 %d,%d = %.1f, 应为 %.1f",
                          plan[pick[k]].ix, plan[pick[k]].iy, got, val[k]);
            kept_why = b;
         }
      }
      check(kept, "文件里采过的那三格没被重采", kept_why);

      /* 剩下 22 格**逐格**看: 只要不是那三格, 值就必须是这次采的 9.0。
       * **不能只数"有几格是 9.0"** —— 两种写法都恰好扫了 22 个点, 数出来一模一样; 差的是
       * **哪 22 个** (漏了一格、同时多扫了一格, 数目是抵消的) */
      int missed = 0;
      int first_missed = -1;
      for (const Point &q : plan)
      {
         bool is_file_cell = false;
         for (int k = 0; k < 3; k++)
            if (q.ix == plan[pick[k]].ix && q.iy == plan[pick[k]].iy)
               is_file_cell = true;
         if (is_file_cell)
            continue;
         if (std::fabs(r.ctrl.cellValue(q.ix, q.iy) - 9.0) > 1e-9)
         {
            missed++;
            if (first_missed < 0)
               first_missed = q.iy * 5 + q.ix;
         }
      }
      char mbuf[128];
      std::snprintf(mbuf, sizeof(mbuf), "%d 格没拿到这次的值 (第一格 = %d)", missed, first_missed);
      check(missed == 0, "除那三格之外, 22 格全都拿到了这次采的值", mbuf);

      r.ctrl.abort(QStringLiteral("收尾"));
   }
}

static void test_meter_meta()
{
   caseBegin("meter: 读数单位由设备自己的字判, 判不出来就不猜");
   {
      /* 探头类型与测量模式名, 两个来源任一说得清就说得清 */
      check(unitFromDeviceInfo(QStringLiteral("pyroelectric"), QStringLiteral("Energy"))
               == QStringLiteral("J"),
            "热释电 + Energy → J");
      check(unitFromDeviceInfo(QStringLiteral("thermopile"), QStringLiteral("Power"))
               == QStringLiteral("W"),
            "热电堆 + Power → W");
      check(unitFromDeviceInfo(QStringLiteral("photodiode"), QStringLiteral("Power"))
               == QStringLiteral("W"),
            "光电二极管 + Power → W");

      /* 模式名优先于探头类型: 同一只探头在 Energy 模式下报的是 J */
      check(unitFromDeviceInfo(QStringLiteral("thermopile"), QStringLiteral("Energy"))
               == QStringLiteral("J"),
            "模式名说了算");

      /* **认不出来返回空**, 一个字符都不许编 */
      check(unitFromDeviceInfo(QString(), QString()).isEmpty(), "两个都空 → 空");
      check(unitFromDeviceInfo(QStringLiteral("pyroelectric"), QStringLiteral("dBm")).isEmpty(),
            "dBm 算认不出来 —— 外面判不出那份数组到底是 dBm 还是 W");
      check(unitFromDeviceInfo(QStringLiteral("unknown-type"), QStringLiteral("Power"))
               == QStringLiteral("W"),
            "模式名认得出来就够 (不需要探头也认得)");
   }

   caseBegin("meter: 波长选项串 -> nm (加波长写进去的那个值, 读回来要靠它认)");
   {
      /* 格式由设备定, 这里只认"最前面那一串数字" —— 认法只有一条, 界面从不假设格式 */
      checkEq(wavelengthNm(QStringLiteral("1064nm")),     1064, "\"1064nm\"");
      checkEq(wavelengthNm(QStringLiteral("1064 nm")),    1064, "\"1064 nm\"");
      checkEq(wavelengthNm(QStringLiteral("532")),         532, "\"532\"");
      checkEq(wavelengthNm(QStringLiteral("1064NM")),     1064, "大小写无关 (取数字, 不看单位)");
      checkEq(wavelengthNm(QStringLiteral("  330 nm")),    330, "前面有空格");
      checkEq(wavelengthNm(QStringLiteral("--")),           -1, "一个数字都没有 → -1");
      checkEq(wavelengthNm(QString()),                      -1, "空串 → -1");
      /* 7 位以上那一串不当波长: 别把一个纯数字的设备状态串读成"波长" */
      checkEq(wavelengthNm(QStringLiteral("20260928")),     -1, "太长的一串数字不算");
   }

   caseBegin("meter: 「设备」下拉里那一项怎么写字 (探头在前、表头在后)");
   {
      /* 现场要的读法: 先认探头 (量程与波长是它定的), 表头跟在后面 */
      check(deviceLabel(QStringLiteral("Juno"),   QStringLiteral("754170"),
                        QStringLiteral("PD300R"), QStringLiteral("3216298"))
               == QStringLiteral("PD300R (s/n: 3216298) · Juno (s/n: 754170)"),
            "两样都知道 → 探头在前、表头在后",
            deviceLabel(QStringLiteral("Juno"), QStringLiteral("754170"),
                        QStringLiteral("PD300R"), QStringLiteral("3216298")).toStdString());

      /* 表头读到了、探头那一路没读到 (通道上没探头 / 读信息失败): 只剩表头那半段 */
      check(deviceLabel(QStringLiteral("Juno"), QStringLiteral("754170"), QString(), QString())
               == QStringLiteral("Juno (s/n: 754170)"),
            "没有探头信息 → 只剩表头那半段",
            deviceLabel(QStringLiteral("Juno"), QStringLiteral("754170"), QString(), QString())
               .toStdString());

      /* 设备没报名字 (只报了序列号): 括号里那一半是判据, 不许丢 */
      check(deviceLabel(QString(), QStringLiteral("754170"), QString(), QString())
               == QStringLiteral("(s/n: 754170)"),
            "只有序列号时也要把 s/n 写出来",
            deviceLabel(QString(), QStringLiteral("754170"), QString(), QString()).toStdString());

      /* 名字有、序列号没有: 不写一个空括号 */
      check(deviceLabel(QStringLiteral("Juno+"), QString(), QString(), QString())
               == QStringLiteral("Juno+"),
            "没序列号时不留空括号",
            deviceLabel(QStringLiteral("Juno+"), QString(), QString(), QString()).toStdString());

      /* 什么都不知道 -> 空串。界面那时退回显示序列号 (认设备用的始终是序列号) */
      check(deviceLabel(QString(), QString(), QString(), QString()).isEmpty(),
            "全空 → 空串 (界面退回显示序列号)",
            deviceLabel(QString(), QString(), QString(), QString()).toStdString());
   }

   caseBegin("meter: 自定义波长的允许范围 (界面旋钮与工作线程的越界拒绝读同一份)");
   {
      checkEq(k_wl_min_nm,  330, "下限");
      checkEq(k_wl_max_nm, 1100, "上限");
      /* 写进去的那个值必须落在范围内 —— 界面旋钮把范围钉住了, 这是那条规则的单一出处 */
      check(k_wl_min_nm < k_wl_max_nm, "下限严格小于上限");
   }

   caseBegin("meter: 滤片状态变化那个码 —— 通知, 不是错误");
   {
      /* 0x040001 是**唯一**一个要另作处置的通知: 设备自己拨了滤片, 工作线程收到它就重读一次
       * GetFilter 并发 filterChanged (界面那一格跟着走)。码与话都钉在这儿 ——
       * 改那个码或改那句话, 自检先红。纯函数, 不碰设备 (test_ophir 那条腿才需要真表头) */
      check(OphirCom::statusText(0x040001) == QStringLiteral("滤片状态变化"),
            "0x040001 的原文", OphirCom::statusText(0x040001).toStdString());

      /* ★ 这一条才是要害: 它在 isNotificationStatus 那张表里, 所以工作线程收到滤片状态变化时
       * **不会**把它判成一笔不可用的读数 (判错的话操作员每拨一下滤片就挨一条红横幅)。
       * 下面那一对是同一条判据的反面 —— 过热告警要停下来, 不许混进这张表 */
      check(isNotificationStatus(0x040001), "0x040001 是通知");
      check(!isNotificationStatus(0x000001), "过量程不是通知 (要报错)");
      check(!isNotificationStatus(0x200000), "过热告警不是通知 (要停下来)");
      check(!isNotificationStatus(0), "0 也不在这张表里 —— 它由更早的那条 st == 0 分支接走");
   }

   caseBegin("meter: 两份 CSV 的 meta 行 —— 谁采的 / 什么单位 / 什么配置");
   {
      QTemporaryDir dir;
      check(dir.isValid(), "temp dir");

      Params p;
      const QString path = dir.filePath(QStringLiteral("s.csv"));

      ScanLog log;
      QString err;

      /* 界面推过来的是 meterMetaLines() 的产出 (纯 ASCII), 这里原样摆几行 */
      checkEq((long long)meterMetaLines(nullptr).size(), 0, "没有源 → 一行都不加");

      QStringList extra = meterMetaLines(nullptr);
      extra << QStringLiteral("meter_source=ophir")
            << QStringLiteral("meter_unit=J")
            << QStringLiteral("meter_mode=Energy")
            << QStringLiteral("meter_filter=OUT");   /* 设备原话就是光秃秃的 OUT / IN */

      check(log.beginNew(path, p, QStringLiteral("2026-09-17T10:00:00"), 3, extra, &err),
            "beginNew with extra meta", err.toStdString());

      QFile f(path);
      check(f.open(QIODevice::ReadOnly | QIODevice::Text), "read it back");
      const QString text = QString::fromUtf8(f.readAll());
      f.close();

      check(text.contains(QStringLiteral("# meter_unit=J\n")), "单位那一行在文件里");
      check(text.contains(QStringLiteral("# meter_source=ophir\n")), "来源那一行在文件里");
      /* 滤片档位也是"这份数据怎么来的"的一部分 (滤片在光路里会衰减) ——
       * 键名钉在这儿: 界面上那一行叫 Filter, 文件里那一行叫 meter_filter */
      check(text.contains(QStringLiteral("# meter_filter=OUT\n")),
            "滤片那一行在文件里");

      /* 位置: 夹在几何那几行与列表头之间 —— 头几行永远是"这份文件是怎么来的" */
      const int at_meta = text.indexOf(QStringLiteral("# meter_source="));
      const int at_head = text.indexOf(QStringLiteral("index,ix,iy"));
      check(at_meta > 0 && at_head > at_meta, "在列表头之前",
            text.left(300).toStdString());
      check(text.indexOf(QStringLiteral("# started=")) < at_meta, "几何那几行照旧在前面");

      /* 关键的一条: 头里多了几行, **续扫的兼容性判定一个字都没变** ——
       * 读回时只认那几个几何 key (scanplan.cpp 的 metaGet), 多的行没人看 */
      std::vector<char> mask;
      int max_index = -1;
      std::string iso;
      int epoch = -1;
      const std::string diff =
         csvParseForResume(text.toStdString(), p, &mask, &max_index, &iso, &epoch);
      check(diff.empty(), "带 meter 行的文件照样能续扫", diff);
      checkEq(max_index, -1, "一个点都还没采");
      checkEq(epoch, 3, "zero_epoch 照旧读得回来");
      check(iso == "2026-09-17T10:00:00", "started 照旧读得回来", iso);
   }

   caseBegin("meter: 从 CSV 表头读回 meter_unit (离线打开 CSV 时总功率靠它判单位)");
   {
      check(csvMeterUnit("# scan v1\n# meter_unit=W\n# started=x\nindex\n") == "W",
            "读到 W");
      check(csvMeterUnit("# meter_unit=J") == "J", "没有换行也认");
      check(csvMeterUnit("# meter_unit=W other=1\n") == "W", "值到空白为止");
      check(csvMeterUnit("# meter_unit=unknown\n").empty(), "unknown → 空 (单位不明)");
      check(csvMeterUnit("# scan v1\nindex\n").empty(), "老文件没有那一行 → 空");
      check(csvMeterUnit("").empty(), "空文本 → 空");
      check(csvMeterUnit("# meter_unit=W\r\n").empty() == false
            && csvMeterUnit("# meter_unit=W\r\n") == "W", "CRLF 也认");
   }
}

/* 「选择保存文件」在有已采数据时的那一步 (ScanLog 层): 复制旧文件、把写出句柄切到新文件,
 * 旧文件一个字节不动。控制器的"运行中拒绝 / 没有当前文件"两条另测。 */
static void test_scanlog_saveas()
{
   caseBegin("scanlog: 另存为 —— 旧文件不动, 之后写新文件");

   QTemporaryDir dir;
   check(dir.isValid(), "temp dir");

   const QString old_path = dir.filePath(QStringLiteral("old.csv"));
   const QString new_path = dir.filePath(QStringLiteral("sub/new.csv"));

   Params p;
   ScanLog log;
   QString err;
   check(log.beginNew(old_path, p, QStringLiteral("2026-09-17T10:00:00"), 3,
                      QStringList(), &err), "beginNew", err.toStdString());

   const std::vector<Point> plan = buildPlan(p);
   for (int i = 0; i < 3; i++)
   {
      Row r;
      r.index      = i;
      r.pt         = plan[(size_t)i];
      r.watts      = 1.0 + (double)i;
      r.ok         = true;
      r.unix_ms    = 1000 + i;
      r.elapsed_ms = i * 100;
      check(log.append(r), "append", log.lastError().toStdString());
   }

   auto slurp = [](const QString &path, QByteArray *out) {
      QFile f(path);
      if (!f.open(QIODevice::ReadOnly))
         return false;
      *out = f.readAll();
      return true;
   };

   QByteArray before;
   check(slurp(old_path, &before), "read old before");

   /* 复制这一刻源句柄**开着** (真机上就是如此) */
   check(log.copyTo(new_path, &err), "copyTo", err.toStdString());
   check(log.path() == new_path, "写出路径切到新文件", log.path().toStdString());
   check(log.isOpen(), "新文件的句柄是开着的");

   QByteArray copy;
   check(slurp(new_path, &copy), "read new");
   check(copy == before, "新文件是旧的逐字节复制 (表头 + 数据行)");

   /* 之后追加的行走到新文件; 旧文件一个字节都不变 */
   Row r;
   r.index      = 3;
   r.pt         = plan[3];
   r.watts      = 4.0;
   r.ok         = true;
   r.unix_ms    = 1003;
   r.elapsed_ms = 300;
   check(log.append(r), "append after copy", log.lastError().toStdString());
   log.close();

   QByteArray old_after, new_after;
   check(slurp(old_path, &old_after), "read old after");
   check(slurp(new_path, &new_after), "read new after");
   check(old_after == before, "旧文件一个字节没动");
   check(new_after.startsWith(copy), "新文件保留复制过来的前缀");
   check(new_after.size() > copy.size(), "新文件多了刚追加的那一行");

   /* 同一个路径是空动作: 不复制、不重开, 文件也不变 */
   ScanLog same;
   check(same.beginAppend(new_path, &err), "reopen new", err.toStdString());
   QByteArray same_before;
   check(slurp(new_path, &same_before), "read before same-path");
   check(same.copyTo(new_path, &err), "same path accepted", err.toStdString());
   check(same.isOpen(), "same path 不关句柄");
   QByteArray same_after;
   check(slurp(new_path, &same_after), "read after same-path");
   check(same_after == same_before, "same path 不动文件");

   /* 目标已存在时覆盖成完整副本 (QSaveFile 提交), 不是追加也不是留半份 */
   const QString overwrite = dir.filePath(QStringLiteral("overwrite.csv"));
   QFile seed(overwrite);
   check(seed.open(QIODevice::WriteOnly), "seed overwrite target");
   seed.write("junk");
   seed.close();
   check(same.copyTo(overwrite, &err), "overwrite existing target", err.toStdString());
   QByteArray ow, now;
   check(slurp(overwrite, &ow), "read overwrite");
   check(slurp(new_path, &now), "read new after overwrite");
   check(ow == now, "目标已存在时被完整覆盖");

   /* 没有已打开的文件: 明确拒绝, 不是静默成功 */
   ScanLog empty;
   check(!empty.copyTo(dir.filePath(QStringLiteral("x.csv")), &err),
         "没有当前文件 -> 拒绝");
   check(!err.isEmpty(), "而且带一句原因");
}

static void test_arrive()
{
   caseBegin("arrive: 到位判据");

   ArrivalJudge j;
   std::string why;

   ArrivalObs o;
   o.in_op = o.valid = o.mirror_ok = o.enabled = true;

   j.begin(1000, 50, 100, 0);

   /* 头一帧: 机械还没动, at_target 已经是真 (下发之前的状态) —— 不能算到位 */
   o.at_target = true;
   o.pos = 0;
   check(j.feed(o, 0, &why) == ArrivalJudge::Verdict::Waiting,
         "must not arrive before we have seen it move");

   o.at_target = false;                                  /* 门开 */
   j.feed(o, 20, &why);

   /* 在容差外 */
   o.at_target = true;
   o.pos = 900;
   check(j.feed(o, 40, &why) == ArrivalJudge::Verdict::Waiting,
         "outside the tolerance is not arrival");

   /* 进容差, 但只持续了一帧 */
   o.pos = 1000;
   check(j.feed(o, 60, &why) == ArrivalJudge::Verdict::Waiting,
         "one frame inside is not enough");
   check(j.windowOpen(), "window is open");

   check(j.feed(o, 120, &why) == ArrivalJudge::Verdict::Waiting,
         "still short of the settle window");

   check(j.feed(o, 170, &why) == ArrivalJudge::Verdict::Arrived,
         "arrived once the window has held long enough");

   caseBegin("arrive: 窗口被打破就要重新计时");
   j.begin(1000, 50, 100, 0);
   o.at_target = false; o.pos = 0;
   j.feed(o, 0, &why);
   o.at_target = true;  o.pos = 1000;
   j.feed(o, 20, &why);
   o.at_target = false;                                  /* 抖了一下 */
   j.feed(o, 40, &why);
   o.at_target = true;
   check(j.feed(o, 100, &why) == ArrivalJudge::Verdict::Waiting,
         "the clock restarts after a break");
   check(j.feed(o, 160, &why) == ArrivalJudge::Verdict::Waiting,
         "and it is not done yet");

   caseBegin("arrive: 该报错的要报错, 而不是一直等");
   j.begin(1000, 50, 100, 0);
   o.at_target = false; o.pos = 0;
   j.feed(o, 0, &why);

   ArrivalObs off = o;
   off.enabled = false;
   check(j.feed(off, 20, &why) == ArrivalJudge::Verdict::Faulted,
         "a mid-scan disable is a fault, not a wait", why);

   ArrivalObs flt = o;
   flt.fault = true;
   j.begin(1000, 50, 100, 0);
   j.feed(o, 0, &why);
   check(j.feed(flt, 20, &why) == ArrivalJudge::Verdict::Faulted, "a drive fault aborts");

   ArrivalObs noop = o;
   noop.in_op = false;
   j.begin(1000, 50, 100, 0);
   j.feed(o, 0, &why);
   check(j.feed(noop, 20, &why) == ArrivalJudge::Verdict::Faulted, "leaving OP aborts");

   ArrivalObs stale = o;
   stale.mirror_ok = false;
   j.begin(1000, 50, 100, 0);
   j.feed(o, 0, &why);
   check(j.feed(stale, 20, &why) == ArrivalJudge::Verdict::Waiting,
         "a dropped frame is just a wait (the position is stale, not wrong)");

   caseBegin("arrive: 位置没到但 at_target 已经为真 (doStop 的陷阱)");
   j.begin(1000, 50, 100, 0);
   o.at_target = false; o.pos = 0;
   j.feed(o, 0, &why);
   o.at_target = true; o.pos = 400;                      /* 停止之后惯性还在滑 */
   j.feed(o, 20, &why);
   check(j.feed(o, 200, &why) == ArrivalJudge::Verdict::Waiting,
         "at_target alone does not mean it stopped");
   o.pos = 1000;
   j.feed(o, 220, &why);                                 /* 窗口在这里开 */
   check(j.feed(o, 280, &why) == ArrivalJudge::Verdict::Waiting,
         "the settle window counts from when it actually got there");
   check(j.feed(o, 330, &why) == ArrivalJudge::Verdict::Arrived,
         "arrives once the position really is there");
}

/* CSV 的数据行拆成字段表, 列名那一行单独收着。csvParseForResume 只回答"哪些格子有数据",
 * 而连续行进那几条要问"那一行写了什么" (x 位置 / ok / flags) —— 所以另有一个拆表的小工具。
 * 按**列名**取下标, 不写死列序 (与 csvLoadGrid 同一条规矩)。 */
struct CsvTable
{
   std::vector<std::string>              names;
   std::vector<std::vector<std::string>> rows;

   int col(const char *name) const
   {
      for (size_t i = 0; i < names.size(); i++)
         if (names[i] == name)
            return (int)i;
      return -1;
   }

   const std::string &cell(size_t row, const char *name) const
   {
      static const std::string empty;
      const int c = col(name);
      if (c < 0 || (size_t)c >= rows[row].size())
         return empty;
      return rows[row][(size_t)c];
   }
};

static CsvTable parseCsvTable(const std::string &text)
{
   CsvTable t;
   size_t pos = 0;
   while (pos < text.size())
   {
      size_t e = text.find('\n', pos);
      if (e == std::string::npos)
         e = text.size();
      std::string line = text.substr(pos, e - pos);
      pos = e + 1;
      if (!line.empty() && line.back() == '\r')
         line.pop_back();
      if (line.empty() || line[0] == '#')
         continue;

      std::vector<std::string> f;
      size_t s = 0;
      while (true)
      {
         const size_t c = line.find(',', s);
         f.push_back(line.substr(s, c == std::string::npos ? std::string::npos : c - s));
         if (c == std::string::npos)
            break;
         s = c + 1;
      }
      if (t.names.empty())
         t.names = f;
      else
         t.rows.push_back(f);
   }
   return t;
}

/* 出现次数 (只看子串, 足够数 flags 那一列) */
static int countSub(const std::string &hay, const std::string &needle)
{
   int n = 0;
   for (size_t p = hay.find(needle); p != std::string::npos;
        p = hay.find(needle, p + needle.size()))
      n++;
   return n;
}

static void test_run()
{
   caseBegin("run: 一整轮扫完 (FakeBus + FakeMeter)");

   QTemporaryDir dir;
   check(dir.isValid(), "temp dir");
   const QString csv = dir.filePath("run.csv");

   Rig rig;
   rig.ctrl.setParams(Rig::smallParams());
   rig.ctrl.rebuildPlan();
   checkEq(rig.ctrl.totalPoints(), 25, "5x5 = 25 points");

   rig.meter.setLatency(60);
   rig.meter.setValue(2.5);

   QString err;
   check(rig.startScan(csv, &err), "start accepted", err.toStdString());

   bool done = rig.runToIdle();
   check(done, "the run reaches Done");
   check(rig.ctrl.state() == ScanController::State::Done, "state is Done");
   checkEq(rig.ctrl.completedPoints(), 25, "25 cells completed");
   /* 这一点**恰好**消耗一笔采样 (samples_per_point = 1)。原来的判据是 meter.readings()
    * == 25 (那时候一个点 = 控制器自己发一次请求), 2026-09-29 起扫描不发请求了 —— 同一层
    * 的说法改成"到齐的采样里落进读数期间的正好 25 笔", 钉的还是"不多不少一个点一笔" */
   checkEq(rig.fed_read, 25, "25 samples landed while a point was reading");
   checkEq(rig.fed_other, 0, "没有一个采样落在 Idle/Done 里 (扫描之外它也不进任何点)");
   check(rig.fed_move > 0,
         "移动/停留期间也到齐过采样 —— 它们一个都没进点 (这才是那句话的意思)");

   /* 每个格子都该有数, 且都在正确的位置上 */
   int valued = 0;
   for (int iy = 0; iy < 5; iy++)
      for (int ix = 0; ix < 5; ix++)
         if (rig.ctrl.cellHasValue(ix, iy))
            valued++;
   checkEq(valued, 25, "every cell has a value");

   checkNear(rig.ctrl.cellValue(0, 0), 2.5, "the value landed in the grid");

   double lo = 0, hi = 0;
   check(rig.ctrl.wattsRange(&lo, &hi), "watts range available");
   checkNear(lo, 2.5, "min");
   checkNear(hi, 2.5, "max");

   /* 扫完之后滑台应该停在最后一个点上, 而且是真的到了 */
   const Point *last = rig.ctrl.pointAt(24);
   check(last != nullptr, "last point exists");
   if (last != nullptr)
   {
      checkNear((double)rig.bus.pos(0), (double)last->x_pul, "axis 0 parked on the last point");
      checkNear((double)rig.bus.pos(1), (double)last->y_pul, "axis 1 parked on the last point");
   }

   /* CSV: 表头 + 25 行 */
   std::string text;
   check(readCsvText(csv, &text, &err), "csv readable", err.toStdString());
   int lines = 0;
   for (char c : text)
      if (c == '\n')
         lines++;
   check(lines >= 30, "csv has the header and 25 rows");

   std::vector<char> mask;
   std::string diff = csvParseForResume(text, rig.ctrl.params(), &mask, nullptr, nullptr, nullptr);
   check(diff.empty(), "the file we just wrote parses back clean", diff);

   int marked = 0;
   for (char c : mask)
      if (c)
         marked++;
   checkEq(marked, 25, "all 25 cells are marked done in the file");

   caseBegin("run: 暂停冻在原地, 继续会重走当前点");

   Rig r2;
   r2.ctrl.setParams(Rig::smallParams());
   r2.ctrl.rebuildPlan();
   r2.meter.setValue(7.0);
   check(r2.startScan(dir.filePath("pause.csv"), &err), "start", err.toStdString());

   /* 跑到第三个点 */
   r2.runUntil([&] { return r2.ctrl.completedPoints() >= 3; });
   checkEq(r2.ctrl.completedPoints() >= 3, 1, "at least 3 points done");

   r2.ctrl.pause();
   check(r2.ctrl.state() == ScanController::State::Paused, "paused");

   const int32_t px = r2.bus.pos(0), py = r2.bus.pos(1);
   for (int k = 0; k < 20; k++)
      r2.stepOnce();
   checkEq(r2.bus.pos(0), px, "axis 0 frozen while paused");
   checkEq(r2.bus.pos(1), py, "axis 1 frozen while paused");
   checkEq(r2.bus.want(0), r2.bus.tgt(0), "axis 0 target frozen at the interpolated point");
   check(r2.bus.telemetry().ax[0].enabled, "still enabled (holding torque) while paused");

   const int done_at_pause = r2.ctrl.completedPoints();
   /* 暂停期间连续读数照旧在采 (曲线一直在长), 而那些采样**一个都不属于任何一个点** ——
    * 收下它们就等于把一个跨了暂停的平均值写进下一行 */
   check(r2.fed_pause > 0, "暂停期间到齐过采样, 它们一个都没进点");

   r2.ctrl.resumeRun();
   check(r2.ctrl.state() == ScanController::State::Moving, "back to Moving");
   check(r2.runToIdle(), "finishes after resuming");
   checkEq(r2.ctrl.completedPoints(), 25, "all 25 done after resume");
   check(r2.ctrl.completedPoints() > done_at_pause, "made progress after resuming");

   caseBegin("run: 中止 = 停住 + 不写半点");

   Rig r3;
   r3.ctrl.setParams(Rig::smallParams());
   r3.ctrl.rebuildPlan();
   const QString csv3 = dir.filePath("abort.csv");
   check(r3.startScan(csv3, &err), "start", err.toStdString());
   r3.runUntil([&] { return r3.ctrl.completedPoints() >= 2; });

   r3.ctrl.abort(QStringLiteral("操作员按了中止"));
   check(r3.ctrl.state() == ScanController::State::Aborted, "aborted");

   const int32_t ax = r3.bus.pos(0), ay = r3.bus.pos(1);
   for (int k = 0; k < 20; k++)
      r3.stepOnce();
   checkEq(r3.bus.pos(0), ax, "axis 0 stopped");
   checkEq(r3.bus.pos(1), ay, "axis 1 stopped");

   std::string t3;
   readCsvText(csv3, &t3, nullptr);
   int rows3 = 0;
   for (char c : t3)
      if (c == '\n')
         rows3++;
   check(rows3 < 30, "the abort left a partial file (that is the point)");

   caseBegin("run: 续扫只补没采过的点");

   std::vector<char>   m4;
   std::vector<double> w4;
   Params p4 = Rig::smallParams();
   std::string diff4 = csvParseForResume(t3, p4, &m4, nullptr, nullptr, nullptr);
   check(diff4.empty(), "the partial file is resumable", diff4);

   Rig r4;
   r4.ctrl.setParams(p4);
   r4.ctrl.rebuildPlan();
   r4.meter.setValue(3.0);
   r4.ctrl.setZeroEpoch(0);      /* 窗口在「连接 / 设为区域中心」时做的事 */

   QString why;
   check(r4.resumeScan(csv3, false, &err, &why), "resume accepted",
         (err + " | " + why).toStdString());
   checkEq(r4.ctrl.completedPoints(), r3.ctrl.completedPoints(),
           "already-done points are loaded as progress");

   check(r4.runToIdle(), "the resume finishes");
   checkEq(r4.ctrl.completedPoints(), 25, "and the grid ends up complete");

   std::string t4;
   readCsvText(csv3, &t4, nullptr);
   int rows4 = 0;
   for (char c : t4)
      if (c == '\n')
         rows4++;
   check(rows4 > rows3, "appended to the same file rather than starting a new one");

   /* ---- 扫描取数改成"从连续读数那条流里取"之后 (2026-09-29) 的那几条判据 ----
    * 台架把 MeterLog::sampled 一路接到 ScanController::feedMeterSample, 所以下面几条跑的是
    * 真机那条链路, 不是直接戳状态机 */
   caseBegin("run: 一个点要 N 笔采样都到齐 (samples_per_point = 4)");
   {
      Rig r;
      Params p = Rig::smallParams();
      p.samples_per_point = 4;
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(3.0);

      QString err;
      check(r.startScan(dir.filePath("n4.csv"), &err), "start", err.toStdString());
      check(r.runToIdle(), "the run reaches Done");
      checkEq(r.ctrl.completedPoints(), 25, "all 25 cells completed");
      checkNear(r.ctrl.cellValue(0, 0), 3.0, "the average of 4 identical samples");
      /* 差一笔都不行: 少一笔它就还停在 Reading 上等 (而不是拿 3 笔凑一个平均) */
      checkEq(r.fed_read, 25 * 4, "每点恰好消耗 4 笔采样");
   }

   caseBegin("run: 没读到的那些采样不算进平均, 也不当场判死");
   {
      Rig r;
      Params p = Rig::smallParams();
      p.samples_per_point = 3;
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(6.0);

      QString err;
      check(r.startScan(dir.filePath("failsamp.csv"), &err), "start", err.toStdString());

      /* 走到"正在读这一个点"上, 手动塞一笔 ok=false 的进去 (真机上是"这次没要回来") */
      check(r.runUntil([&] { return r.ctrl.state() == ScanController::State::Reading; }, 20000),
            "进到读数状态");
      r.ctrl.feedMeterSample(r.now, 0.0, false);
      check(r.ctrl.state() == ScanController::State::Reading,
            "一笔没读到不会当场判死这个点 (它只是不算数)");

      check(r.runToIdle(), "这一轮照旧跑完");
      checkEq(r.ctrl.completedPoints(), 25, "25 点全走过");
      checkNear(r.ctrl.cellValue(0, 0), 6.0,
                "平均值里没有那一笔 0 —— 它是丢掉的, 不是记成 0 W");
      checkEq(r.fed_read, 25 * 3, "喂进去的那一笔失败不算数, 每点仍然是 3 笔");
   }

   caseBegin("run: 一笔采样都到不了 → 期限一到就收尾 (报的是这次给的预算)");
   {
      Rig r;
      Params p = Rig::smallParams();
      p.samples_per_point = 4;                 /* 预算 = 2000 + 4 × 200 = 2800 ms */
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.mlog.stop();                           /* 这条流不喂了 (源没开 / 被 hold 住就是这种情形) */

      const QString csv = dir.filePath("nofeed.csv");
      QString err;
      check(r.startScan(csv, &err), "start", err.toStdString());
      check(r.runUntil([&] { return r.ctrl.completedPoints() >= 1; }, 20000),
            "第一个点收尾了 (没等成死等)");
      check(!r.ctrl.cellHasValue(0, 0), "没采到数: 记的是 ok=false, 不是 0 W");

      std::string text;
      check(readCsvText(csv, &text, &err), "read it back", err.toStdString());
      const std::string want = "功率计超时 2800 ms (到 0/4 笔采样)";
      check(text.find(want) != std::string::npos,
            "超时那一行写的是**这次给的预算** (2000 + 4×200), 不是 meter_timeout_ms", want);
      /* flags 要进 CSV 的一列, 逗号会把列数撑开 */
      check(want.find(',') == std::string::npos, "那句 flags 里没有逗号");
   }
}

/* 控制器那一层: 运行中拒绝; 没有当前文件时只回"窗口换路径即可"; 中止之后复制并切句柄。 */
static void test_saveas_controller()
{
   caseBegin("saveas: 运行中拒绝, 没有当前文件只换路径, 中止后可复制");

   QTemporaryDir dir;
   check(dir.isValid(), "temp dir");

   Rig rig;
   rig.ctrl.setParams(Rig::smallParams());
   rig.ctrl.rebuildPlan();

   QString err;
   const QString csv = dir.filePath(QStringLiteral("run.csv"));
   check(rig.startScan(csv, &err), "start", err.toStdString());

   bool copied = true;
   check(!rig.ctrl.saveAs(dir.filePath(QStringLiteral("while_running.csv")), &copied, &err),
         "运行中拒绝");
   check(!copied, "运行中不复制");
   check(rig.ctrl.csvPath() == csv, "运行中路径不变");
   check(!QFile::exists(dir.filePath(QStringLiteral("while_running.csv"))),
         "运行中一个新文件都没建");

   rig.ctrl.abort(QStringLiteral("测试"));
   check(!rig.ctrl.running(), "中止之后不再运行");

   copied = false;
   const QString copy = dir.filePath(QStringLiteral("copy.csv"));
   check(rig.ctrl.saveAs(copy, &copied, &err), "中止后另存", err.toStdString());
   check(copied, "确实复制了");
   check(rig.ctrl.csvPath() == copy, "当前文件切到新名字");

   /* 目标是当前文件时, 「开始扫描」必须被拒: 否则 beginNew 会把它刚复制出来的内容截断 */
   QFile cf(copy);
   check(cf.open(QIODevice::ReadOnly), "read copy");
   const QByteArray copy_before = cf.readAll();
   cf.close();

   check(!rig.startScan(copy, &err), "目标是当前文件 -> 拒绝");
   check(err.contains(QStringLiteral("另选")), "理由指向另选文件名", err.toStdString());

   QFile cf2(copy);
   check(cf2.open(QIODevice::ReadOnly), "read copy after refusal");
   check(cf2.readAll() == copy_before, "拒绝之后文件一个字节没动");
   cf2.close();

   /* 按「新建测试」把当前文件放掉之后, 再按这个按钮只是"换下一轮的路径" */
   check(rig.ctrl.newFile(&err), "newFile", err.toStdString());
   copied = true;
   check(rig.ctrl.saveAs(dir.filePath(QStringLiteral("next.csv")), &copied, &err),
         "没有当前文件也算成功");
   check(!copied, "但没有东西可复制");
}

/* ---------------------------------------------------------------- 连续行进: 跑状态机 */

/* 「单点停留」= 0 → 一段行内不停车, 每格取经过中心最近的一笔 (docs/scan_sweep.md §54)。
 * 这一组验的是时序: 行内真的不停 (`ntarget`)、每格恰好一行一笔、暂停/继续/中止/续扫/重测
 * 各走一趟、采不到也不卡死。纯函数那几条在 test_onfly_pure()。 */
static void test_onfly_run()
{
   QTemporaryDir dir;
   check(dir.isValid(), "temp dir");

   caseBegin("onfly: 5×5 一行不停车地扫完, 每格一行、一笔");

   const QString csv = dir.filePath("onfly.csv");
   Rig rig;
   rig.ctrl.setParams(Rig::onFlyParams());
   rig.ctrl.rebuildPlan();
   checkEq(rig.ctrl.totalPoints(), 25, "5x5 = 25 点");
   rig.meter.setValue(2.5);
   /* 每一笔读数都不同 (3.5, 4.5, …): 这样"这一格的值"能唯一对上"某一笔采样"。
    * 常数的话"取了一笔"与"几笔平均"在屏幕上长得一模一样 */
   rig.meter.setRamp(1.0);

   QString err;
   check(rig.startScan(csv, &err), "start accepted", err.toStdString());
   check(rig.ctrl.onTheFly(), "控制器把这一轮认作连续行进");

   check(rig.runToIdle(), "the run reaches Done");
   check(rig.ctrl.state() == ScanController::State::Done, "state is Done");
   checkEq(rig.ctrl.completedPoints(), 25, "25 cells completed");
   checkEq(rig.ctrl.pendingPoints(), 0, "待补点数归零");

   /* 采样照旧在走, 只是它们落在 Traversing 里; Reading 那一路一次都没进 (不停车取平均) */
   check(rig.fed_trav > 25, "行进期间确实在收采样 (比 25 多 —— 每格不止到一笔)");
   checkEq(rig.fed_read, 0, "一次都没走「停下取平均」那一路");
   checkEq(rig.fed_other, 0, "也没有采样落在扫描之外");

   /* **行内不停**: 每段最多 4 次轴下发 (行首 startPoint 两次 + 行末目标两次),
    * 5 行 ≤ 22 次。逐点停是 2×25 = 50 次 —— 这两个数差的就是"停不停车" */
   check(rig.bus.ntarget <= 4 * 5 + 2,
         "一行只下发几次目标 (行内不停车)");
   check(rig.bus.ntarget < 50, "明显少于逐点停的 2 × 25 次");

   std::string text;
   check(readCsvText(csv, &text, &err), "csv readable", err.toStdString());
   const CsvTable tb = parseCsvTable(text);
   checkEq((long long)tb.rows.size(), 25, "CSV 里恰好 25 个数据行 (一格一行)");
   check(tb.col("flags") >= 0 && tb.col("pos_x_pul") >= 0, "列名都在");

   const int64_t half = 12500;             /* resX 0.5 mm × 50000 pul/mm / 2 */
   int ok_rows = 0, onfly_rows = 0, in_window = 0, from_a_sample = 0;
   for (size_t i = 0; i < tb.rows.size(); i++)
   {
      if (tb.cell(i, "ok") == "1")
         ok_rows++;
      if (tb.cell(i, "flags") == "onfly")
         onfly_rows++;

      const int64_t x    = std::atoll(tb.cell(i, "x_pul").c_str());
      const int64_t posx = std::atoll(tb.cell(i, "pos_x_pul").c_str());
      int64_t d = posx - x;
      if (d < 0)
         d = -d;
      if (d <= half)
         in_window++;

      /* 值必须能在采样流水里找到**同一笔** (值 + 那一刻的位置都对得上) ——
       * "取的是某一笔"与"取的是几笔平均"只有这一条能分开 */
      const double w = std::atof(tb.cell(i, "watts").c_str());
      for (const Rig::FedSample &f : rig.fed_hist)
      {
         if (f.st == ScanController::State::Traversing && f.pos0 == (int32_t)posx
             && std::fabs(f.w - w) < 1e-6)
         {
            from_a_sample++;
            break;
         }
      }
   }
   checkEq(ok_rows, 25, "每格都采到了 (ok=1)");
   checkEq(onfly_rows, 25, "每行的 flags 都是 onfly");
   checkEq(in_window, 25, "每一笔的位置都在格中心 ±半格以内");
   checkEq(from_a_sample, 25,
           "每一格的值都来自某一笔采样 (值与那一刻的位置都能对上), 不是平均");
   checkEq(countSub(text, "onfly"), 25, "onfly 只出现在数据行里, 一行一次");

   /* 行首/行末那两格是**停着采**的 (等一笔到齐再走 / 到站再等一笔), 于是位置恰好是格中心。
    * 这是"中心读数"这个名字唯一能在自检里钉住的证据 —— 行进途中那几笔只能近似到采样间隔 */
   int rows_total = 0, centered_ends = 0;
   for (size_t i = 0; i < tb.rows.size();)
   {
      size_t j = i;
      while (j < tb.rows.size() && tb.cell(j, "iy") == tb.cell(i, "iy"))
         j++;
      if (tb.cell(i, "pos_x_pul") == tb.cell(i, "x_pul"))
         centered_ends++;
      if (tb.cell(j - 1, "pos_x_pul") == tb.cell(j - 1, "x_pul"))
         centered_ends++;
      rows_total++;
      i = j;
   }
   checkEq(rows_total, 5, "5 行");
   checkEq(centered_ends, 10, "每行首尾两格采在正中心 (那两处是停着等来的)");

   caseBegin("onfly: 行中途暂停 —— 当前格没写, 继续后补齐, 一格仍只有一行");
   {
      Rig r;
      r.ctrl.setParams(Rig::onFlyParams());
      r.ctrl.rebuildPlan();
      r.meter.setValue(4.0);

      const QString c = dir.filePath("onfly_pause.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.runUntil([&] { return r.ctrl.completedPoints() >= 7; }, 60000),
            "走到第二行中途");
      r.ctrl.pause();
      check(r.ctrl.state() == ScanController::State::Paused, "paused");

      const int done_at_pause = r.ctrl.completedPoints();
      for (int k = 0; k < 20; k++)
         r.stepOnce();
      checkEq(r.ctrl.completedPoints(), done_at_pause, "暂停期间没有新行写出");

      r.ctrl.resumeRun();
      check(r.ctrl.state() == ScanController::State::Moving, "back to Moving");
      check(r.ctrl.onTheFly(), "继续之后仍是连续行进");
      check(r.runToIdle(), "finishes after resuming");
      checkEq(r.ctrl.completedPoints(), 25, "all 25 done after resume");

      std::string t;
      check(readCsvText(c, &t, &err), "read back", err.toStdString());
      const CsvTable pt = parseCsvTable(t);
      int dup = 0;
      for (size_t i = 0; i < pt.rows.size(); i++)
         for (size_t k = i + 1; k < pt.rows.size(); k++)
            if (pt.cell(i, "ix") == pt.cell(k, "ix")
                && pt.cell(i, "iy") == pt.cell(k, "iy"))
               dup++;
      checkEq((long long)pt.rows.size(), 25, "暂停/继续之后仍是 25 行");
      checkEq(dup, 0, "没有哪一格被写了两行 (暂停时丢掉的那半份没混进来)");
   }

   caseBegin("onfly: 中止 —— 已写的保留, 当前格不留半行");
   {
      Rig r;
      r.ctrl.setParams(Rig::onFlyParams());
      r.ctrl.rebuildPlan();
      r.meter.setValue(5.0);

      const QString c = dir.filePath("onfly_abort.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.runUntil([&] { return r.ctrl.completedPoints() >= 9; }, 60000), "走完一行多");
      r.ctrl.abort(QStringLiteral("操作员按了中止"));
      check(r.ctrl.state() == ScanController::State::Aborted, "aborted");

      std::string t;
      check(readCsvText(c, &t, &err), "read back", err.toStdString());
      const CsvTable at = parseCsvTable(t);
      check((int)at.rows.size() >= 9, "已写出的行都在");
      check((int)at.rows.size() <= 10, "中止之后一行都没再多写");

      /* 续扫: 只补没采的格, 补出来的行同样是 onfly */
      Rig r2;
      r2.ctrl.setParams(Rig::onFlyParams());
      r2.ctrl.rebuildPlan();
      r2.ctrl.setZeroEpoch(0);
      r2.meter.setValue(6.0);

      QString why;
      check(r2.resumeScan(c, false, &err, &why), "resume accepted",
            (err + " | " + why).toStdString());
      check(r2.ctrl.onTheFly(), "续扫的这条路也自动是连续行进");
      checkEq(r2.ctrl.completedPoints(), (long long)at.rows.size(),
              "文件里已有的格子算作进度");
      checkEq(r2.ctrl.pendingPoints(), 25 - (int)at.rows.size(),
              "待补的只有没采的那几格");

      check(r2.runToIdle(), "the resume finishes");
      checkEq(r2.ctrl.completedPoints(), 25, "补完就是 25 格");

      std::string t2;
      check(readCsvText(c, &t2, &err), "read back", err.toStdString());
      const CsvTable ft = parseCsvTable(t2);
      int dup2 = 0, bad_flags = 0, bad_ok = 0;
      for (size_t i = 0; i < ft.rows.size(); i++)
      {
         if (ft.cell(i, "flags").find("onfly") == std::string::npos)
            bad_flags++;
         if (ft.cell(i, "ok") != "1")
            bad_ok++;
         for (size_t k = i + 1; k < ft.rows.size(); k++)
            if (ft.cell(i, "ix") == ft.cell(k, "ix")
                && ft.cell(i, "iy") == ft.cell(k, "iy"))
               dup2++;
      }
      checkEq((long long)ft.rows.size(), 25, "续扫之后总共 25 行");
      checkEq(dup2, 0, "没有一个格子被重采两行");
      checkEq(bad_flags, 0, "两段 (中止前 / 续扫) 写下的都是 onfly");
      checkEq(bad_ok, 0, "全部采到了");
   }

   caseBegin("onfly: 一笔采样都等不到 —— 每格 ok=0, 等满期限后照常结束");
   {
      Rig r;
      r.ctrl.setParams(Rig::onFlyParams());
      r.ctrl.rebuildPlan();
      r.meter.setFailAll(true);            /* 源开着, 但每次回的都是失败 */

      const QString c = dir.filePath("onfly_fail.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.runToIdle(180000), "跑到底了 (行首/行末的等待各有期限, 不会卡死)");
      checkEq(r.ctrl.completedPoints(), 25, "25 格都走过了 (只是都没数)");
      checkEq(r.ctrl.cellHasValue(0, 0), 0, "没采到: 记的是 ok=false, 不是 0 W");

      std::string t;
      check(readCsvText(c, &t, &err), "read back", err.toStdString());
      const CsvTable ft = parseCsvTable(t);
      int ok_rows = 0, want_flags = 0;
      for (size_t i = 0; i < ft.rows.size(); i++)
      {
         if (ft.cell(i, "ok") == "1")
            ok_rows++;
         if (ft.cell(i, "flags") == "onfly|连续行进未采到")
            want_flags++;
      }
      checkEq((long long)ft.rows.size(), 25, "仍然是一格一行");
      checkEq(ok_rows, 0, "一行都没有值");
      checkEq(want_flags, 25, "每行的 flags 都写着「连续行进未采到」");
   }

   caseBegin("onfly: 单点重测永远逐点停 (停留 0 也一样), flags 只有 retest");
   {
      Rig r;
      r.ctrl.setParams(Rig::onFlyParams());
      r.ctrl.rebuildPlan();
      r.meter.setValue(1.0);

      const QString c = dir.filePath("onfly_retest.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.runToIdle(), "first pass finishes");

      std::string before;
      check(readCsvText(c, &before, &err), "read back", err.toStdString());
      const int rows_before = countSub(before, "\n");

      /* 重测照「每点采样」取平均 (用户 2026-10-29 定): 它不跟停留 0 走连续行进 ——
       * 重测是把这一格认真再量一遍, 与"走过采一笔"不是同一个用途 */
      Params p = r.ctrl.params();
      p.samples_per_point = 3;
      r.ctrl.setParams(p);
      r.meter.setValue(99.0);
      const int read_before = r.fed_read;
      const int trav_before = r.fed_trav;

      check(r.retestAt(2, 3, &err), "retest accepted", err.toStdString());
      check(!r.ctrl.onTheFly(), "停留 0 也不把重测判成连续行进");
      check(r.runToIdle(), "retest finishes");
      checkNear(r.ctrl.cellValue(2, 3), 99.0, "重测那一格取了新值");
      checkNear(r.ctrl.cellValue(0, 0), 1.0, "别格不动");
      checkEq(r.fed_read - read_before, 3, "照「每点采样」补 3 笔 (停着取平均)");
      checkEq(r.fed_trav, trav_before, "一笔都没落进 Traversing");

      std::string after;
      check(readCsvText(c, &after, &err), "read back", err.toStdString());
      checkEq(countSub(after, "\n"), rows_before + 1, "恰好追加一行");
      const CsvTable ft = parseCsvTable(after);
      const std::string &fl = ft.cell(ft.rows.size() - 1, "flags");
      check(fl.find("retest") != std::string::npos, "那一行标着 retest", fl);
      check(fl.find("onfly") == std::string::npos, "没有 onfly (重测是停下采的)", fl);
   }

   /* 段间换行可能是一整行 (「每行同向」要从行尾走回下一行行首)。那条移动期限若还沿用逐点停
    * 的「距离 × 3 封顶 120 s」(2026-10-29 之前的样子), 慢速下一整行越过 120 s 就会被判
    * 「未到位」中止 —— 而扫描本身是好的。这里让一次整行返程要 150 s, 跑完一整轮证明不误判。
    * 3 mm × 2 mm / 2 × 3 点: 格宽 3 mm, 一行来回 6 mm, 1000 pul/s → 每行 300 s */
   caseBegin("onfly: 每行同向 + 慢速 —— 整行返程超过 120 s 也不误判未到位");
   {
      Rig r;
      Params p = Rig::onFlyParams();
      p.mode = ScanMode::SameDir;
      p.area_x_unit = 3.0;
      p.area_y_unit = 2.0;
      p.nx = 2;
      p.ny = 3;
      p.speed_pul_s = 1000;               /* 速度下限: 3 mm = 150000 pul → 150 s */
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      checkEq(r.ctrl.totalPoints(), 6, "2 × 3 = 6 点");
      check(continuousRunError(p).empty(), "速度这么低, 采样间距反而更小, 不拦",
            continuousRunError(p));

      const QString c = dir.filePath("onfly_slow_samedir.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.runToIdle(2000000), "跑到底 (一次整行返程 150 s, 超过旧上限 120 s)");
      check(r.ctrl.state() == ScanController::State::Done,
            "是 Done, 不是被「未到位」中止的 Aborted");
      checkEq(r.ctrl.completedPoints(), 6, "6 格都采到了");
   }

   caseBegin("onfly: 随机那两种仍逐点停 (停留 0 也不例外)");
   {
      Rig r;
      Params p = Rig::smallParams();
      p.mode = ScanMode::RandomOnce;
      p.dwell_ms = 0;
      p.samples_per_point = 3;
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();
      r.meter.setValue(6.0);

      const QString c = dir.filePath("onfly_random.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(!r.ctrl.onTheFly(), "控制器说这一轮不是连续行进");
      check(r.runToIdle(), "跑到底");
      checkEq(r.ctrl.completedPoints(), 25, "25 格全采到");
      checkEq(r.fed_trav, 0, "一次都没进过 Traversing");
      checkEq(r.fed_read, 75, "25 点 × 3 笔全落在读数期间 (仍是取平均)");
      checkEq(r.bus.ntarget, 50, "每点两轴各一次 = 逐点停的写法");
      checkNear(r.ctrl.cellValue(0, 0), 6.0, "值仍是平均 (3 笔常数一样)");
   }
}

/* ---------------------------------------------------------------- 由外向内 (环形) */

/* 连续行进的滞后补偿 (2026-12-01): FakeMeter 假装每一笔是 200 ms 之前量的, 于是
 * MeterLog 把 sampled() 的时刻推到"到齐 - 200"; ScanController 应:
 *   - 用位置历史把那笔归到**测量时刻**的位置 (CSV pos 在到齐位置的后方);
 *   - 把格子指针延迟 m_lag_ms, 不提前收格。
 * 这一步不能只在真机上验: 用 ramp 让每笔值唯一, 再从 CSV 里按值找回原始的到齐位置。 */
static void test_onfly_lag()
{
   caseBegin("onfly: 滞后补偿 —— 采样归到测量时刻, 格子指针延迟");

   QTemporaryDir dir;
   check(dir.isValid(), "temp dir");
   const QString csv = dir.filePath(QStringLiteral("onfly_lag.csv"));

   Rig rig;
   rig.ctrl.setParams(Rig::onFlyParams());
   rig.ctrl.rebuildPlan();
   rig.meter.setValue(1.0);
   rig.meter.setRamp(0.01);       /* 每笔值唯一: 1.01 / 1.02 / … */
   rig.meter.setSampleAge(200);   /* 假装 200 ms 之前量的 */

   QString err;
   check(rig.startScan(csv, &err), "start", err.toStdString());
   check(rig.ctrl.lagCompEnabled(), "源报了年龄 -> 补偿开启");

   check(rig.runToIdle(), "run reaches Done");
   check(rig.ctrl.state() == ScanController::State::Done, "state is Done");
   checkEq(rig.ctrl.completedPoints(), 25, "25 cells completed");
   check(rig.ctrl.lagEstimateMs() > 0, "观测到正的滞后");
   check(rig.ctrl.lagDelayMs() >= 200, "格子延迟覆盖这个年龄");
   check(rig.ctrl.lagDelayMs() <= 500, "格子延迟有上限");

   QFile f(csv);
   check(f.open(QIODevice::ReadOnly | QIODevice::Text), "read csv");
   const QStringList lines = QString::fromUtf8(f.readAll()).split(QLatin1Char('\n'));
   f.close();

   int rows = 0, matched = 0, behind = 0;
   for (const QString &raw : lines)
   {
      QString line = raw;
      if (line.endsWith(QLatin1Char('\r')))
         line.chop(1);
      if (line.isEmpty() || line.startsWith(QLatin1Char('#'))
          || line.startsWith(QStringLiteral("index,")))
         continue;

      const QStringList c = line.split(QLatin1Char(','));
      if (c.size() < 11)
         continue;
      const int iy    = c[2].toInt();
      const double w  = c[7].toDouble();
      const int ok    = c[8].toInt();
      const int32_t px = (int32_t)c[10].toLongLong();
      if (ok != 1)
         continue;
      rows++;

      /* 按值找回那一笔在**到齐那一刻**的位置 (fed_hist 记的是到齐位置) */
      int32_t arrival_x = 0;
      bool found = false;
      for (const Rig::FedSample &s : rig.fed_hist)
      {
         if (s.st == ScanController::State::Traversing && std::fabs(s.w - w) < 1e-6)
         {
            arrival_x = s.pos0;
            found = true;
            break;
         }
      }
      if (!found)
         continue;
      matched++;

      /* 偶数行 +X: 测量在到齐**之前**, x 更小; 奇数行 -X 反之. 只要求方向对,
       * 不钉具体差多少 (历史/步长决定它) */
      if ((iy % 2 == 0) ? (px < arrival_x) : (px > arrival_x))
         behind++;
   }

   check(rows == 25, "CSV 里 25 行 ok=1");
   check(matched >= 20, "大多数行能按值找回原始采样");
   check(behind >= matched * 4 / 5, "补偿后的位置在到齐位置的后方 (行进方向)");
}

/* 两种环形走法 (2026-10-29, docs/scan_sweep.md §55)。三处口径必须逐字一致: buildPlan 的点列、
 * buildSpiralLegs 的切段、spiralStats 的步数/段数。前两者逐格走, 后者按圈数算 —— 这里拿
 * 前两者反过来钉住后者 (test_spiral_stats 的朴素比对)。
 *
 * 屏幕坐标: 画布 `row = ny-1-iy`, 所以 **iy 大 = 屏幕上方**。顺时针 = 从左下角看是顺时针,
 * 于是从左上角沿上边向右起绕; 逆时针镜像。 */

struct SpiralDim
{
   int nx, ny;
};

static void test_spiral_plan()
{
   caseBegin("spiral: 点列 —— 不重不漏、相邻、转向同号、与「起始方向」无关");

   const SpiralDim dims[] = {{5, 5}, {5, 4}, {3, 4}, {4, 3}, {3, 5},
                             {2, 5}, {4, 4}, {2, 2}, {7, 3}, {3, 7}};

   for (int cw = 0; cw < 2; cw++)
   {
      const ScanMode mode = cw ? ScanMode::SpiralCW : ScanMode::SpiralCCW;
      const char    *dir  = cw ? "顺时针" : "逆时针";

      for (const SpiralDim &d : dims)
      {
         Params p;
         p.area_x_unit = 2.0;
         p.area_y_unit = 2.0;
         p.nx = d.nx;
         p.ny = d.ny;
         p.mode = mode;
         p.start_positive = true;

         const std::vector<Point> plan = buildPlan(p);

         std::string bad;
         auto want = [&](bool ok, const char *m)
         {
            if (!ok && bad.empty())
               bad = m;
         };

         want((int)plan.size() == d.nx * d.ny, "点数不是 nx*ny");

         /* 不重不漏 + 全部在界内 */
         std::vector<int> seen((size_t)d.nx * (size_t)d.ny, 0);
         for (const Point &pt : plan)
         {
            if (pt.ix < 0 || pt.ix >= d.nx || pt.iy < 0 || pt.iy >= d.ny)
               want(false, "有点出界");
            else if (seen[(size_t)pt.iy * (size_t)d.nx + (size_t)pt.ix]++)
               want(false, "同一格走了两次");
         }
         for (int v : seen)
            if (v == 0)
               want(false, "有格子没走到");

         /* 相邻两步只差一格 (正好一格, 不会有斜跳) */
         for (size_t i = 1; i < plan.size(); i++)
         {
            const int dx = plan[i].ix - plan[i - 1].ix;
            const int dy = plan[i].iy - plan[i - 1].iy;
            if (std::abs(dx) + std::abs(dy) != 1)
               want(false, "相邻两步不是一格");
         }

         /* 转向叉积同号: 顺时针恒为右转 (-1), 逆时针恒为左转 (+1) */
         for (size_t i = 1; i + 1 < plan.size(); i++)
         {
            const int ax = plan[i].ix - plan[i - 1].ix;
            const int ay = plan[i].iy - plan[i - 1].iy;
            const int bx = plan[i + 1].ix - plan[i].ix;
            const int by = plan[i + 1].iy - plan[i].iy;
            const long long cross = (long long)ax * (long long)by
                                  - (long long)ay * (long long)bx;
            if (cw && cross > 0)
               want(false, "顺时针里出现了一次左转");
            if (!cw && cross < 0)
               want(false, "逆时针里出现了一次右转");
         }

         /* 起点与第一步 */
         if (!plan.empty())
         {
            const int fx = cw ? 0 : d.nx - 1;
            if (plan[0].ix != fx || plan[0].iy != d.ny - 1)
               want(false, "起点不是那一角");
            if (plan.size() > 1)
            {
               const int sx = plan[1].ix - plan[0].ix;
               const int sy = plan[1].iy - plan[0].iy;
               if (cw && (sx != 1 || sy != 0))
                  want(false, "顺时针第一步不是 +X");
               if (!cw && (sx != -1 || sy != 0))
                  want(false, "逆时针第一步不是 -X");
            }
         }

         /* 「起始方向」与环形的绕向无关: buildPlan 必须在翻向**之前**分流 */
         Params q = p;
         q.start_positive = false;
         const std::vector<Point> plan2 = buildPlan(q);
         bool same = plan.size() == plan2.size();
         if (same)
            for (size_t i = 0; i < plan.size(); i++)
               if (plan[i].ix != plan2[i].ix || plan[i].iy != plan2[i].iy)
                  same = false;
         want(same, "「起始方向」把环形翻成了反的");

         const std::string label = std::string(dir) + " " + std::to_string(d.nx) + "x"
                                 + std::to_string(d.ny);
         check(bad.empty(), label.c_str(), bad);
      }
   }
}

static void test_spiral_legs()
{
   caseBegin("spiral: 切段 = 同轴同向的直线段, 拐角归前一段");

   struct Expect
   {
      int              nx, ny;
      std::vector<int> sizes;     /* 手算值, 两种方向一样 (镜像不改段数) */
   };

   const Expect ex[] = {
      {5, 5, {5, 4, 4, 3, 3, 2, 2, 2}},
      {5, 4, {5, 3, 4, 2, 3, 3}},
      {3, 4, {3, 3, 2, 2, 2}},
      {4, 3, {4, 2, 3, 3}},
      {3, 5, {3, 4, 2, 3, 3}},
      {2, 5, {2, 4, 4}},
      {4, 4, {4, 3, 3, 2, 2, 2}},
      {2, 2, {2, 2}},
   };

   for (const Expect &e : ex)
   {
      for (int cw = 0; cw < 2; cw++)
      {
         Params p;
         p.area_x_unit = 2.0;
         p.area_y_unit = 2.0;
         p.nx = e.nx;
         p.ny = e.ny;
         p.mode = cw ? ScanMode::SpiralCW : ScanMode::SpiralCCW;

         const std::vector<Point> plan = buildPlan(p);
         std::vector<int> order(plan.size());
         for (size_t i = 0; i < order.size(); i++)
            order[i] = (int)i;

         const std::vector<std::vector<int>> legs = buildSpiralLegs(plan, order);

         std::string bad;
         auto want = [&](bool ok, const char *m)
         {
            if (!ok && bad.empty())
               bad = m;
         };

         std::vector<int> sizes;
         std::vector<int> flat;
         for (const std::vector<int> &l : legs)
         {
            sizes.push_back((int)l.size());
            for (int k : l)
               flat.push_back(k);

            /* 段 [0]→[1] 定轴, 其余各步必须同轴 (相邻已由"一格一步"保证, 同轴即同向) */
            if (l.size() < 2)
               continue;
            const Point &a = plan[(size_t)l[0]];
            const Point &b = plan[(size_t)l[1]];
            const bool   x_axis = (a.iy == b.iy);
            for (size_t k = 2; k < l.size(); k++)
            {
               const Point &u = plan[(size_t)l[k - 1]];
               const Point &v = plan[(size_t)l[k]];
               const int dx = v.ix - u.ix;
               const int dy = v.iy - u.iy;
               if (std::abs(dx) + std::abs(dy) != 1)
                  want(false, "段内出现了一次跨格");
               if (x_axis ? (dy != 0 || dx == 0) : (dx != 0 || dy == 0))
                  want(false, "段内换了轴 (本该在拐角断段)");
            }
         }

         want(sizes == e.sizes, "段长与手算值不一样");
         want(flat == order, "各段拼起来不等于原顺序 (漏格 / 重格)");

         const std::string label = std::string(cw ? "顺时针 " : "逆时针 ")
                                 + std::to_string(e.nx) + "x" + std::to_string(e.ny);
         check(bad.empty(), label.c_str(), bad);
      }
   }

   /* 续扫留下的洞: 跨不过去就断段。直边中间挖一格 → 那一段被切成两段;
    * 拐角挖一格 → 前后两条边各留一段, 段数不变 */
   caseBegin("spiral: 续扫的洞 —— 跨不过去就断段");
   {
      Params p;
      p.area_x_unit = 2.0;
      p.area_y_unit = 2.0;
      p.nx = 5;
      p.ny = 5;
      p.mode = ScanMode::SpiralCW;

      const std::vector<Point> plan = buildPlan(p);
      std::vector<int> order(plan.size());
      for (size_t i = 0; i < order.size(); i++)
         order[i] = (int)i;

      /* 下标 2 = (2,4), 上边正中: 剩下的 order 是 0,1,3,4,5,…。跨过去的那一步仍是"只动
       * 一根轴", 所以**不断段** —— 走过去中间那格不停, 与行模式隔着已采格照样算同一行同理 */
      std::vector<int> hole_edge = order;
      hole_edge.erase(hole_edge.begin() + 2);
      std::vector<int> got;
      for (const std::vector<int> &l : buildSpiralLegs(plan, hole_edge))
         got.push_back((int)l.size());
      const std::vector<int> want_edge = {4, 4, 4, 3, 3, 2, 2, 2};
      check(got == want_edge, "直边的洞不断段 (只是那一段少一格, 跨过去仍然同轴同向)");

      /* 下标 4 = (4,4), 上边右端那个拐角: 剩下的 order 是 0,1,2,3,5,6,… */
      std::vector<int> hole_corner = order;
      hole_corner.erase(hole_corner.begin() + 4);
      got.clear();
      for (const std::vector<int> &l : buildSpiralLegs(plan, hole_corner))
         got.push_back((int)l.size());
      const std::vector<int> want_corner = {4, 4, 4, 3, 3, 2, 2, 2};
      check(got == want_corner, "拐角的洞只是让前一段少一格 (4), 段数不变");
   }
}

static void test_spiral_stats()
{
   caseBegin("spiral: 步数 / 段数 —— 手算值");
   {
      struct Expect
      {
         int       nx, ny;
         long long h, v;
         int       legs;
      };
      const Expect ex[] = {
         {5, 5, 14, 10, 8}, {5, 4, 13, 6, 6}, {3, 4, 5, 6, 5}, {4, 3, 8, 3, 4},
         {3, 5, 5, 9, 5},   {2, 5, 2, 7, 3},  {4, 4, 9, 6, 6}, {2, 2, 2, 1, 2},
      };

      for (const Expect &e : ex)
      {
         const SpiralStats st = spiralStats(e.nx, e.ny);
         const std::string label = std::to_string(e.nx) + "x" + std::to_string(e.ny);
         checkEq(st.h_steps, e.h, (std::string(label) + " 横向步数").c_str());
         checkEq(st.v_steps, e.v, (std::string(label) + " 纵向步数").c_str());
         checkEq(st.legs, e.legs, (std::string(label) + " 段数").c_str());
      }

      /* 缺省网格 55×55 单钉一组 (docs/scan_sweep.md §4 引的就是这几个数):
       * 27 圈, 每圈 4 段 (圈内三条边各一段, 第四条边与跨环那一步并成一段)。
       * h = 2·(54+52+…+2) + 27 次跨环 = 1512 + 27 = 1539; v = 2·(55+53+…+3) - 3·27 = 1485 */
      const SpiralStats def = spiralStats(55, 55);
      checkEq(def.h_steps, 1539, "55x55 横向步数");
      checkEq(def.v_steps, 1485, "55x55 纵向步数");
      checkEq(def.legs, 108, "55x55 段数");
      checkEq(def.h_steps + def.v_steps, 55LL * 55 - 1, "55x55 步数总和 = nx*ny-1");
   }

   /* 朴素比对: 逐格走一遍点列, 自己数 h/v, 再拿 buildSpiralLegs 的段数对 spiralStats。
    * **这条是"估算 / 切段 / 点列"三处不走样的唯一保险** —— 那个函数按圈数算, 一旦圈里的
    * 边界条件与 spiralPlan 差一格, 屏幕上只会看到「预计全程」慢慢偏。 */
   caseBegin("spiral: 按圈数算的统计 == 逐格走出来的");
   {
      const SpiralDim many[] = {{2, 2}, {2, 3}, {3, 2}, {2, 7}, {7, 2}, {3, 3}, {4, 5},
                                {5, 4}, {6, 9}, {9, 6}, {13, 5}, {5, 13}, {40, 3},
                                {3, 40}, {11, 11}, {2, 20}, {20, 2}, {7, 9}, {9, 7},
                                {12, 5}, {55, 55}};

      for (const SpiralDim &d : many)
      {
         for (int cw = 0; cw < 2; cw++)
         {
            Params p;
            p.area_x_unit = 2.0;
            p.area_y_unit = 2.0;
            p.nx = d.nx;
            p.ny = d.ny;
            p.mode = cw ? ScanMode::SpiralCW : ScanMode::SpiralCCW;

            const std::vector<Point> plan = buildPlan(p);
            std::vector<int> order(plan.size());
            for (size_t i = 0; i < order.size(); i++)
               order[i] = (int)i;

            long long h = 0, v = 0;
            for (size_t i = 1; i < plan.size(); i++)
            {
               if (plan[i].ix != plan[i - 1].ix)
                  h++;
               else
                  v++;
            }

            const SpiralStats st = spiralStats(d.nx, d.ny);
            const int legs = (int)buildSpiralLegs(plan, order).size();

            std::string bad;
            auto want = [&](bool ok, const char *m)
            {
               if (!ok && bad.empty())
                  bad = m;
            };
            want(st.h_steps == h, "横向步数对不上");
            want(st.v_steps == v, "纵向步数对不上");
            want(st.legs == legs, "段数对不上");
            want(h + v == (long long)d.nx * (long long)d.ny - 1, "h+v != nx*ny-1");

            const std::string label = std::string(cw ? "顺时针 " : "逆时针 ")
                                    + std::to_string(d.nx) + "x" + std::to_string(d.ny);
            check(bad.empty(), label.c_str(), bad);
         }
      }
   }
}

static void test_spiral_estimate()
{
   /* 连续行进的环形不再有"一行", 按**整条路径**摊到每点:
    *   travel = h_steps × resX × ppu + v_steps × resY × ppu
    *   total  = travel / 速度 × 1000 + 段数 × (稳定 + 600 + 2 × (间隔 + 50))
    * 2 单位 / 5×5 / 50000 pul/s: rx = ry = 25000, h = 14, v = 10, 8 段
    *   travel = 24 × 25000 = 600000 pul → 12000 ms
    *   每段 = 60 + 600 + 2 × 250 = 1160 → 9280 ms
    *   (12000 + 9280) / 25 = 851.2 → 851 ms/点 */
   caseBegin("spiral: 「预计全程」按整条路径摊到每点");
   Params p = Rig::onFlyParams();
   p.mode = ScanMode::SpiralCW;
   check(onFly(p), "停留 0 的环形就是连续行进");
   checkEq(estimatePerPointMs(p), 851, "顺时针 851 ms/点");

   Params ccw = p;
   ccw.mode = ScanMode::SpiralCCW;
   checkEq(estimatePerPointMs(ccw), 851, "逆时针同一个数 (步数与段数一样)");

   Params row = p;
   row.mode = ScanMode::Serpentine;
   checkEq(estimatePerPointMs(row), 732, "逐行往返 732 ms/点 (走的确实是另一个分支)");

   /* 逐点停的环形落回「每一步一个 max(resX, resY)」那条老公式:
    *   0.5 × 50000 = 25000 pul → 500 ms; ×1.3 = 650; + 稳定 60 + 停留 40
    *   + 间隔 200 + 50 = 1000 */
   Params slow = p;
   slow.dwell_ms = 40;
   check(!onFly(slow), "停留 40 不是连续行进");
   checkEq(estimatePerPointMs(slow), 1000, "逐点停的环形仍走老公式");
}

static void test_spiral_gate()
{
   /* 两种环形横边竖边都在走, 格宽取 min(resX, resY) (行那两种**不能**这么取: 竖轴细的
    * 网格上会把它们误拒)。2 × 1 单位 / 3 × 3 点 → resX = 1.0, resY = 0.5;
    * 间距 = 速度 × (间隔 + 50) / 1000 / 每单位脉冲 = 50000 × (间隔 + 50) / 1000 / 50000
    *      = (间隔 + 50) / 1000 mm */
   caseBegin("spiral: 速度闸按 min(resX, resY) 判");
   Params p;
   p.area_x_unit = 2.0;
   p.area_y_unit = 1.0;
   p.nx = 3;
   p.ny = 3;
   p.dwell_ms = 0;
   p.speed_pul_s = 50000;
   p.meter_interval_ms = 700;               /* 间距 0.75 mm */

   p.mode = ScanMode::Serpentine;
   check(continuousRunError(p).empty(), "逐行往返只看 resX = 1.00, 0.75 放行",
         continuousRunError(p));

   p.mode = ScanMode::SpiralCW;
   const std::string why = continuousRunError(p);
   check(!why.empty(), "环形按 resY = 0.50 判, 0.75 被拒", why);
   check(why.find("0.75") != std::string::npos, "报文里有实际间距", why);
   check(why.find("0.50") != std::string::npos, "报文里有判据格宽 (min 那一根)", why);
   check(why.find("请降低扫描速度") != std::string::npos, "仍然给那一句出路", why);

   p.mode = ScanMode::SpiralCCW;
   check(continuousRunError(p) == why, "两种环形同一句话");

   p.meter_interval_ms = 450;               /* 间距 0.50 mm */
   p.mode = ScanMode::SpiralCW;
   check(continuousRunError(p).empty(), "恰好等于 min 格宽 → 放行 (判据是 >, 不是 >=)");
   check(validate(p).empty(), "validate() 不管这条闸 (读 CSV / 存参数照常)");

   /* 起扫那一刻必须真拦下来, 而且**不建文件** */
   caseBegin("spiral: 速度闸拦在起扫, 文件不建");
   {
      QTemporaryDir dir;
      const QString csv = dir.filePath("spiral_gate.csv");
      Rig r;
      Params g = p;
      g.meter_interval_ms = 700;
      r.ctrl.setParams(g);
      check(r.ctrl.paramsError().isEmpty(), "参数体检本身是过的",
            r.ctrl.paramsError().toStdString());
      check(!r.ctrl.runError().isEmpty(), "runError() 才把这条说出来");
      QString err;
      check(!r.startScan(csv, &err), "起扫被拒");
      check(err.contains(QStringLiteral("采样间距")), "理由是采样间距", err.toStdString());
      check(!QFileInfo::exists(csv), "被拒时一个字节都没写");
      check(r.ctrl.state() == ScanController::State::Idle, "状态还停在 Idle");
   }
}

static void test_spiral_run()
{
   QTemporaryDir dir;
   check(dir.isValid(), "temp dir");

   /* 5×5 顺时针, 连续行进跑到底。8 段 (手算 5,4,4,3,3,2,2,2), 每格一行、一笔 */
   caseBegin("spiral: 5×5 顺时针不停车跑完, 每格一行一笔");
   const QString csv = dir.filePath("spiral_cw.csv");
   Rig rig;
   Params p = Rig::onFlyParams();
   p.mode = ScanMode::SpiralCW;
   rig.ctrl.setParams(p);
   rig.ctrl.rebuildPlan();
   checkEq(rig.ctrl.totalPoints(), 25, "5x5 = 25 点");
   rig.meter.setValue(2.5);
   rig.meter.setRamp(1.0);          /* 每笔不同: 一格的值能唯一对上某一笔 */

   QString err;
   check(rig.startScan(csv, &err), "start accepted", err.toStdString());
   check(rig.ctrl.onTheFly(), "控制器把这一轮认作连续行进");
   check(rig.runToIdle(), "the run reaches Done");
   check(rig.ctrl.state() == ScanController::State::Done, "state is Done");
   checkEq(rig.ctrl.completedPoints(), 25, "25 cells completed");
   checkEq(rig.ctrl.pendingPoints(), 0, "待补点数归零");

   check(rig.fed_trav > 25, "行进期间确实在收采样");
   checkEq(rig.fed_read, 0, "一次都没走「停下取平均」那一路");
   checkEq(rig.fed_other, 0, "也没有采样落在扫描之外");

   /* 8 段 × 每段最多 4 次下发 (段首 startPoint 两次 + 段尾两次); 逐点停是 50 次 */
   check(rig.bus.ntarget <= 4 * 8 + 2, "一段只下发几次目标 (段内不停车)");
   check(rig.bus.ntarget < 50, "明显少于逐点停的 2 × 25 次");

   std::string text;
   check(readCsvText(csv, &text, &err), "csv readable", err.toStdString());
   const CsvTable tb = parseCsvTable(text);
   checkEq((long long)tb.rows.size(), 25, "CSV 里恰好 25 个数据行 (一格一行)");
   check(text.find("mode=4") != std::string::npos, "表头写 mode=4 (顺时针)");
   check(tb.col("flags") >= 0 && tb.col("pos_y_pul") >= 0, "列名都在");

   /* 行序 == buildPlan 的顺序 (螺旋就是扫描顺序), 且起点在左上角 */
   const std::vector<Point> plan = buildPlan(p);
   int order_bad = 0;
   for (size_t i = 0; i < tb.rows.size() && i < plan.size(); i++)
      if (tb.cell(i, "ix") != std::to_string(plan[i].ix)
          || tb.cell(i, "iy") != std::to_string(plan[i].iy))
         order_bad++;
   checkEq(order_bad, 0, "CSV 行序与点列顺序一致");
   check(tb.cell(0, "ix") == "0" && tb.cell(0, "iy") == "4", "第一格是左上角 (0,4)");
   check(tb.cell(24, "ix") == "2" && tb.cell(24, "iy") == "2", "最后一格是中心 (2,2)");

   const int64_t halfx = 12500;            /* 0.5 mm × 50000 / 2 */
   const int64_t halfy = 12500;
   int ok_rows = 0, onfly_rows = 0, in_window = 0, from_a_sample = 0;
   for (size_t i = 0; i < tb.rows.size(); i++)
   {
      if (tb.cell(i, "ok") == "1")
         ok_rows++;
      if (tb.cell(i, "flags") == "onfly")
         onfly_rows++;

      const int64_t x     = std::atoll(tb.cell(i, "x_pul").c_str());
      const int64_t y     = std::atoll(tb.cell(i, "y_pul").c_str());
      const int64_t posx  = std::atoll(tb.cell(i, "pos_x_pul").c_str());
      const int64_t posy  = std::atoll(tb.cell(i, "pos_y_pul").c_str());
      if (std::llabs(posx - x) <= halfx && std::llabs(posy - y) <= halfy)
         in_window++;

      /* 值必须能在采样流水里找到**同一笔** (值 + 那一刻两轴的位置都对得上) */
      const double w = std::atof(tb.cell(i, "watts").c_str());
      for (const Rig::FedSample &f : rig.fed_hist)
      {
         if (f.st == ScanController::State::Traversing && f.pos0 == (int32_t)posx
             && f.pos1 == (int32_t)posy && std::fabs(f.w - w) < 1e-6)
         {
            from_a_sample++;
            break;
         }
      }
   }
   checkEq(ok_rows, 25, "每格都采到了 (ok=1)");
   checkEq(onfly_rows, 25, "每行的 flags 都是 onfly");
   checkEq(in_window, 25, "每一笔的两轴位置都在格中心 ±半格以内");
   checkEq(from_a_sample, 25, "每一格的值都来自某一笔采样, 不是平均");

   /* 段首 / 段末那两格是**停着采**的 → 两轴都正好落在格中心。8 段 × 2 = 16 格 */
   const int leg_sizes[] = {5, 4, 4, 3, 3, 2, 2, 2};
   int centered_ends = 0;
   size_t at = 0;
   for (int sz : leg_sizes)
   {
      if (at + (size_t)sz > tb.rows.size())
         break;
      const size_t a = at;
      const size_t b = at + (size_t)sz - 1;
      if (tb.cell(a, "pos_x_pul") == tb.cell(a, "x_pul")
          && tb.cell(a, "pos_y_pul") == tb.cell(a, "y_pul"))
         centered_ends++;
      if (tb.cell(b, "pos_x_pul") == tb.cell(b, "x_pul")
          && tb.cell(b, "pos_y_pul") == tb.cell(b, "y_pul"))
         centered_ends++;
      at += (size_t)sz;
   }
   checkEq(centered_ends, 16, "每段首尾两格采在正中心 (那两处是停着等来的)");

   /* 5×4 顺时针: 竖边比横边长 (resY = 2/3 > resX = 0.5)。**每行的 pos_y 都在格中心半格
    * 之内**才是"竖段上的采样也跟着 Y 走"的直接证据 —— X 那根在竖段上恒等于格中心,
    * 只看它的老写法在这里什么也证明不了 */
   caseBegin("spiral: 5×4 顺时针 —— 竖段上的读数也落在格中心的半格内");
   {
      Rig r;
      Params q = Rig::onFlyParams();
      q.mode = ScanMode::SpiralCW;
      q.ny = 4;
      r.ctrl.setParams(q);
      r.ctrl.rebuildPlan();
      checkEq(r.ctrl.totalPoints(), 20, "5x4 = 20 点");
      r.meter.setValue(3.0);

      const QString c = dir.filePath("spiral_cw_5x4.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.runToIdle(), "跑到底");
      checkEq(r.ctrl.completedPoints(), 20, "20 格全采到");

      std::string t;
      check(readCsvText(c, &t, &err), "read back", err.toStdString());
      const CsvTable tt = parseCsvTable(t);
      const int64_t hx = (int64_t)std::llround(resX(q) * q.pulses_per_unit / 2.0);
      const int64_t hy = (int64_t)std::llround(resY(q) * q.pulses_per_unit / 2.0);
      int wx = 0, wy = 0;
      for (size_t i = 0; i < tt.rows.size(); i++)
      {
         const int64_t x    = std::atoll(tt.cell(i, "x_pul").c_str());
         const int64_t y    = std::atoll(tt.cell(i, "y_pul").c_str());
         const int64_t posx = std::atoll(tt.cell(i, "pos_x_pul").c_str());
         const int64_t posy = std::atoll(tt.cell(i, "pos_y_pul").c_str());
         if (std::llabs(posx - x) <= hx)
            wx++;
         if (std::llabs(posy - y) <= hy)
            wy++;
      }
      checkEq((long long)tt.rows.size(), 20, "恰好 20 行");
      checkEq(wx, 20, "X 都在格中心 ±半格以内");
      checkEq(wy, 20, "Y 都在格中心 ±半格以内 (竖段上真正起作用的是这一条)");
      check(t.find("mode=4") != std::string::npos, "表头写 mode=4");
   }

   /* 逆时针: 表头写 mode=5, 第一格在右上角 */
   caseBegin("spiral: 逆时针 —— 从右上角起绕, 表头 mode=5");
   {
      Rig r;
      Params q = Rig::onFlyParams();
      q.mode = ScanMode::SpiralCCW;
      r.ctrl.setParams(q);
      r.ctrl.rebuildPlan();
      r.meter.setValue(1.5);

      const QString c = dir.filePath("spiral_ccw.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.ctrl.onTheFly(), "也是连续行进");
      check(r.runToIdle(), "跑到底");
      checkEq(r.ctrl.completedPoints(), 25, "25 格全采到");

      std::string t;
      check(readCsvText(c, &t, &err), "read back", err.toStdString());
      check(t.find("mode=5") != std::string::npos, "表头写 mode=5 (逆时针)");
      const CsvTable tt = parseCsvTable(t);
      checkEq((long long)tt.rows.size(), 25, "25 行");
      check(tt.cell(0, "ix") == "4" && tt.cell(0, "iy") == "4", "第一格是右上角 (4,4)");
      check(tt.cell(1, "ix") == "3" && tt.cell(1, "iy") == "4", "第二步沿上边往左");
      check(tt.cell(23, "ix") == "3" && tt.cell(23, "iy") == "2",
            "倒数第二格是中心右边一格 (3,2), 最后一格才是中心");
   }

   /* 逐点停的环形: 停留 40 —— 与行模式同一条路 (Dwelling → Reading → 平均) */
   caseBegin("spiral: 停留 40 的环形仍是逐点停");
   {
      Rig r;
      Params q = Rig::smallParams();
      q.mode = ScanMode::SpiralCW;
      r.ctrl.setParams(q);
      r.ctrl.rebuildPlan();
      r.meter.setValue(7.0);

      const QString c = dir.filePath("spiral_slow.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(!r.ctrl.onTheFly(), "不是连续行进");
      check(r.runToIdle(), "跑到底");
      checkEq(r.ctrl.completedPoints(), 25, "25 格全采到");
      checkEq(r.fed_trav, 0, "一次都没进过 Traversing");
      checkEq(r.bus.ntarget, 50, "每点两轴各一次 = 逐点停的写法");

      std::string t;
      check(readCsvText(c, &t, &err), "read back", err.toStdString());
      const CsvTable tt = parseCsvTable(t);
      int bad_flags = 0;
      for (size_t i = 0; i < tt.rows.size(); i++)
         if (!tt.cell(i, "flags").empty())
            bad_flags++;
      checkEq(bad_flags, 0, "ok 行的 flags 一律留空 (没有 onfly)");
   }

   /* 暂停 → 继续: 跑到竖边中间停一下, 已写的行不动, 继续后补齐且不重采 */
   caseBegin("spiral: 竖段中途暂停 —— 当前格不留半行, 继续后补齐");
   {
      Rig r;
      Params q = Rig::onFlyParams();
      q.mode = ScanMode::SpiralCCW;
      r.ctrl.setParams(q);
      r.ctrl.rebuildPlan();
      r.meter.setValue(4.0);

      const QString c = dir.filePath("spiral_pause.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.runUntil([&] { return r.ctrl.completedPoints() >= 7; }, 60000),
            "走到左边那条竖边的中途");
      r.ctrl.pause();
      check(r.ctrl.state() == ScanController::State::Paused, "paused");

      const int done_at_pause = r.ctrl.completedPoints();
      for (int k = 0; k < 20; k++)
         r.stepOnce();
      checkEq(r.ctrl.completedPoints(), done_at_pause, "暂停期间没有新行写出");

      r.ctrl.resumeRun();
      check(r.ctrl.state() == ScanController::State::Moving, "back to Moving");
      check(r.ctrl.onTheFly(), "继续之后仍是连续行进");
      check(r.runToIdle(), "finishes after resuming");
      checkEq(r.ctrl.completedPoints(), 25, "all 25 done after resume");

      std::string t;
      check(readCsvText(c, &t, &err), "read back", err.toStdString());
      const CsvTable pt = parseCsvTable(t);
      int dup = 0;
      for (size_t i = 0; i < pt.rows.size(); i++)
         for (size_t k = i + 1; k < pt.rows.size(); k++)
            if (pt.cell(i, "ix") == pt.cell(k, "ix")
                && pt.cell(i, "iy") == pt.cell(k, "iy"))
               dup++;
      checkEq((long long)pt.rows.size(), 25, "暂停/继续之后仍是 25 行");
      checkEq(dup, 0, "没有哪一格被写了两行");
   }

   /* 中止 → 续扫: 洞会断段, 但补出来的行仍是一格一行、都标 onfly */
   caseBegin("spiral: 中止后从 CSV 续扫 —— 补满 25 格, 每格一行");
   {
      Rig r;
      Params q = Rig::onFlyParams();
      q.mode = ScanMode::SpiralCW;
      r.ctrl.setParams(q);
      r.ctrl.rebuildPlan();
      r.meter.setValue(5.0);

      const QString c = dir.filePath("spiral_abort.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.runUntil([&] { return r.ctrl.completedPoints() >= 9; }, 60000), "走完一圈多");
      r.ctrl.abort(QStringLiteral("操作员按了中止"));
      check(r.ctrl.state() == ScanController::State::Aborted, "aborted");

      std::string t;
      check(readCsvText(c, &t, &err), "read back", err.toStdString());
      const CsvTable at = parseCsvTable(t);
      check((int)at.rows.size() >= 9, "已写出的行都在");

      Rig r2;
      r2.ctrl.setParams(q);
      r2.ctrl.rebuildPlan();
      r2.ctrl.setZeroEpoch(0);
      r2.meter.setValue(6.0);

      QString why;
      check(r2.resumeScan(c, false, &err, &why), "resume accepted",
            (err + " | " + why).toStdString());
      check(r2.ctrl.onTheFly(), "续扫的这条路也自动是连续行进");
      checkEq(r2.ctrl.completedPoints(), (long long)at.rows.size(), "文件里已有的格子算作进度");
      checkEq(r2.ctrl.pendingPoints(), 25 - (int)at.rows.size(), "待补的只有没采的那几格");

      check(r2.runToIdle(), "the resume finishes");
      checkEq(r2.ctrl.completedPoints(), 25, "补完就是 25 格");

      std::string t2;
      check(readCsvText(c, &t2, &err), "read back", err.toStdString());
      const CsvTable ft = parseCsvTable(t2);
      int dup = 0, bad_flags = 0, bad_ok = 0;
      for (size_t i = 0; i < ft.rows.size(); i++)
      {
         if (ft.cell(i, "flags").find("onfly") == std::string::npos)
            bad_flags++;
         if (ft.cell(i, "ok") != "1")
            bad_ok++;
         for (size_t k = i + 1; k < ft.rows.size(); k++)
            if (ft.cell(i, "ix") == ft.cell(k, "ix")
                && ft.cell(i, "iy") == ft.cell(k, "iy"))
               dup++;
      }
      checkEq((long long)ft.rows.size(), 25, "续扫之后总共 25 行");
      checkEq(dup, 0, "没有一个格子被重采两行");
      checkEq(bad_flags, 0, "两段写下的都是 onfly");
      checkEq(bad_ok, 0, "全部采到了");
   }

   /* 单点重测: 永远逐点停 (停留 0 也一样), flags 只有 retest */
   caseBegin("spiral: 单点重测永远逐点停");
   {
      Rig r;
      Params q = Rig::onFlyParams();
      q.mode = ScanMode::SpiralCW;
      r.ctrl.setParams(q);
      r.ctrl.rebuildPlan();
      r.meter.setValue(1.0);

      const QString c = dir.filePath("spiral_retest.csv");
      check(r.startScan(c, &err), "start", err.toStdString());
      check(r.runToIdle(), "first pass finishes");

      std::string before;
      check(readCsvText(c, &before, &err), "read back", err.toStdString());
      const int rows_before = countSub(before, "\n");

      r.meter.setValue(99.0);
      const int read_before = r.fed_read;
      const int trav_before = r.fed_trav;

      check(r.retestAt(2, 3, &err), "retest accepted", err.toStdString());
      check(!r.ctrl.onTheFly(), "停留 0 也不把重测判成连续行进");
      check(r.runToIdle(), "retest finishes");
      checkNear(r.ctrl.cellValue(2, 3), 99.0, "重测那一格取了新值");
      checkNear(r.ctrl.cellValue(0, 4), 1.0, "别格不动");
      checkEq(r.fed_read - read_before, 1, "照「每点采样」停在中心采 (缺省 1 笔)");
      checkEq(r.fed_trav, trav_before, "一笔都没落进 Traversing");

      std::string after;
      check(readCsvText(c, &after, &err), "read back", err.toStdString());
      checkEq(countSub(after, "\n"), rows_before + 1, "恰好追加一行");
      const CsvTable ft = parseCsvTable(after);
      const std::string &fl = ft.cell(ft.rows.size() - 1, "flags");
      check(fl.find("retest") != std::string::npos, "那一行标着 retest", fl);
      check(fl.find("onfly") == std::string::npos, "没有 onfly (重测是停下采的)", fl);
   }
}

static void test_aborts()
{
   caseBegin("abort: 撞硬件限位 → 自动中止");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_limit.csv", &err), "start", err.toStdString());

      bool fired = false;
      QString what;
      QObject::connect(&r.ctrl, &ScanController::autoAborted,
                       [&](const QString &s) { fired = true; what = s; });

      r.runUntil([&] { return r.ctrl.completedPoints() >= 1; });
      r.bus.setLimit(1, true);              /* 轴1 撞上负限位 */
      r.runUntil([&] { return r.ctrl.state() == ScanController::State::Aborted; }, 5000);

      check(fired, "autoAborted fired");
      check(what.contains(QStringLiteral("bit11")) || what.contains(QStringLiteral("限位")),
            "the message names the limit switch", what.toStdString());
   }

   caseBegin("abort: 驱动器故障 (中止那一句要带上 603Fh 故障码)");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_fault.csv", &err), "start", err.toStdString());
      r.runUntil([&] { return r.ctrl.completedPoints() >= 1; });

      bool fired = false;
      QString why;

      /* **先接好再注入** —— autoAborted 只在源那一帧发一次, 接晚了就永远收不到 */
      QObject::connect(&r.ctrl, &ScanController::autoAborted,
                       [&](const QString &s) { fired = true; why = s; });

      r.bus.setFault(0);
      /* 过压。**与过流的处置办法完全不搭界** (一个查供电, 一个查机械) ——
       * 这一句是无人值守时唯一的现场记录, 说错码就是把人支到错的地方去 */
      r.bus.setFaultCode(0, 0xFF02);
      r.runUntil([&] { return r.ctrl.state() == ScanController::State::Aborted; }, 5000);

      check(fired, "a drive fault aborts the scan");
      check(why.contains(QStringLiteral("6041h bit3")), "说清是哪个位", why.toStdString());
      check(why.contains(QStringLiteral("0xFF02")), "中止理由里带上了故障码", why.toStdString());
      check(why.contains(QStringLiteral("过压")), "还带上了码的意思", why.toStdString());
      check(why.contains(QStringLiteral("轴X")), "说清是哪一根轴", why.toStdString());
      /* 另一根没报故障, 不许被一起点名 —— 点错了人就跑去查那根好的 */
      check(!why.contains(QStringLiteral("轴Y")), "没故障的轴不许被点名", why.toStdString());
   }

   caseBegin("abort: 驱动器故障 — 码还没到那一拍也要读得通");
   {
      /* 真实时序: 码是故障沿**之后**一拍才读回来的 (SDO 在下一圈的圈顶做),
       * 所以自动中止那一刻 fault_code 多半还是 UNREAD。那一句在这种缺的情况下
       * 也必须完整 —— 界面上不许留半个 "603Fh = "。 */
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_fault_unread.csv", &err), "start",
            err.toStdString());
      r.runUntil([&] { return r.ctrl.completedPoints() >= 1; });

      QString why;
      QObject::connect(&r.ctrl, &ScanController::autoAborted, [&](const QString &s) { why = s; });

      r.bus.setFault(0);                 /* 码刻意不设 -> 停在 UNREAD, 就是故障沿那一拍 */
      r.runUntil([&] { return r.ctrl.state() == ScanController::State::Aborted; }, 5000);

      check(why.contains(QStringLiteral("603Fh")), "把 603Fh 这块牌子举起来", why.toStdString());
      check(why.contains(QStringLiteral("还没读到")), "照实说还没读到, 不编一个码",
            why.toStdString());
      check(!why.contains(QStringLiteral("0x")), "没有码就不许出现十六进制数",
            why.toStdString());
   }

   caseBegin("abort: 掉使能");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_dis.csv", &err), "start", err.toStdString());
      r.runUntil([&] { return r.ctrl.completedPoints() >= 1; });

      r.bus.setEnabled(1, false);
      r.runUntil([&] { return r.ctrl.state() == ScanController::State::Aborted; }, 5000);
      check(r.ctrl.state() == ScanController::State::Aborted, "losing an enable aborts");
   }

   caseBegin("abort: 中止之后「继续」接着扫没采过的点 (2026-10-29)");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_continue.csv", &err), "start", err.toStdString());
      const int total = r.ctrl.totalPoints();

      r.runUntil([&] { return r.ctrl.completedPoints() >= 3; });

      r.bus.setEnabled(1, false);                /* 掉使能 → 自动中止 */
      check(r.runUntil([&] { return r.ctrl.state() == ScanController::State::Aborted; }, 5000),
            "aborted");

      /* 中止那一刻就把"还剩哪些点"排好了: 总数 - 已采。中止时手上那一格没写进 CSV,
       * 于是它落在这份清单里, 接着扫会整个重走一遍 */
      const int done = r.ctrl.completedPoints();
      checkEq(r.ctrl.pendingPoints(), total - done, "剩的点数 = 总数 - 已采");

      /* 使能回来之后按「继续」。界面那一按会先补使能, 这里直接补 */
      r.bus.setEnabled(1, true);
      check(r.beginLoadedRun(&err), "continue from Aborted", err.toStdString());
      check(r.ctrl.state() == ScanController::State::Moving
               || r.ctrl.state() == ScanController::State::Traversing,
            "continue really moves (它不是只把状态改回去)");
      check(r.runToIdle(120000), "the rest finishes");
      check(r.ctrl.state() == ScanController::State::Done, "done");
      checkEq(r.ctrl.completedPoints(), total, "整片网格采完");
   }

   caseBegin("abort: 中止之后改了几何就接不上 (那一份清单的下标已经不作数)");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_continue_geom.csv", &err),
            "start", err.toStdString());
      r.runUntil([&] { return r.ctrl.completedPoints() >= 1; });
      r.ctrl.abort(QStringLiteral("测试"));

      Params p = Rig::smallParams();
      p.nx = 4;
      p.ny = 4;
      r.ctrl.setParams(p);
      r.ctrl.rebuildPlan();

      check(!r.beginLoadedRun(&err), "refused after the geometry changed");
      check(err.contains(QStringLiteral("几何")), "那句话说清了是几何", err.toStdString());
   }

   caseBegin("abort: 拔网线 (WKC 连续不足)");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_wkc.csv", &err), "start", err.toStdString());
      r.runUntil([&] { return r.ctrl.completedPoints() >= 1; });

      r.bus.setWkc(0);
      /* 单帧抖动不该中止 —— 要连续 10 帧 */
      r.stepOnce();
      check(r.ctrl.state() != ScanController::State::Aborted, "one bad frame is not enough");
      r.runUntil([&] { return r.ctrl.state() == ScanController::State::Aborted; }, 5000);
      check(r.ctrl.state() == ScanController::State::Aborted, "a sustained shortfall aborts");
   }

   caseBegin("abort: 有人从旁路改了目标");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_ext.csv", &err), "start", err.toStdString());

      r.runUntil([&] { return r.ctrl.completedPoints() >= 1; });

      bool fired = false;
      QObject::connect(&r.ctrl, &ScanController::autoAborted, [&](const QString &) { fired = true; });
      r.bus.setTarget(0, 123456);           /* 画布点击/回中 走的就是这条路 */
      r.runUntil([&] { return fired; }, 5000);
      check(fired, "an external target change aborts the scan");
   }

   caseBegin("abort: 走不到就中止, 而不是一声不响地等下去");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_stuck.csv", &err), "start", err.toStdString());

      r.bus.freezeMotion(true);             /* 机械卡住 */
      bool fired = false;
      QString what;
      QObject::connect(&r.ctrl, &ScanController::autoAborted,
                       [&](const QString &s) { fired = true; what = s; });
      r.runUntil([&] { return fired; }, 30000);
      check(fired, "a stuck axis aborts instead of hanging", what.toStdString());
   }

   caseBegin("abort: 到位判据要的是实测位置, 不只是插补走完");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;

      /* 位置滞后于插值目标 —— 真实滑台就是这样, 而 at_target 会提前为真 */
      r.bus.setPosLag(4);
      check(r.startScan(QDir::tempPath() + "/scan_lag.csv", &err), "start", err.toStdString());
      check(r.runToIdle(120000), "still finishes with position lag");

      /* 采数那一刻, 实测位置必须真的在目标上 —— 这就是 pos_tol 那道判据的意义 */
      check(r.ctrl.state() == ScanController::State::Done, "completed");
      checkEq(r.ctrl.completedPoints(), 25, "25 points despite the lag");
   }
}

static void test_retest()
{
   caseBegin("retest: 单点重测追加一行, 且不改动别的格子");

   QTemporaryDir dir;
   const QString csv = dir.filePath("retest.csv");

   Rig rig;
   rig.ctrl.setParams(Rig::smallParams());
   rig.ctrl.rebuildPlan();
   rig.meter.setValue(1.0);

   QString err;
   check(rig.startScan(csv, &err), "start", err.toStdString());
   check(rig.runToIdle(), "first pass finishes");

   std::string before;
   check(readCsvText(csv, &before, &err), "read back", err.toStdString());
   int rows_before = 0;
   for (char c : before)
      if (c == '\n')
         rows_before++;

   /* 重测 (2,3) */
   rig.meter.setValue(99.0);
   check(rig.retestAt(2, 3, &err), "retest accepted", err.toStdString());
   check(rig.runToIdle(), "retest finishes");

   checkNear(rig.ctrl.cellValue(2, 3), 99.0, "the retested cell took the new value");
   checkNear(rig.ctrl.cellValue(0, 0), 1.0, "other cells untouched");

   std::string after;
   check(readCsvText(csv, &after, &err), "read back", err.toStdString());
   int rows_after = 0;
   for (char c : after)
      if (c == '\n')
         rows_after++;

   checkEq(rows_after, rows_before + 1, "exactly one row appended");
   check(after.find("retest") != std::string::npos, "the row is flagged as a retest");

   /* 参数改过之后不许重测 —— 坐标系已经对不上了 */
   Params moved = rig.ctrl.params();
   moved.nx += 1;                      /* 几何一变, 坐标就不再是文件里那一点 */
   rig.ctrl.setParams(moved);
   check(!rig.retestAt(0, 0, &err), "retest refused after the geometry changed");

   /* 没有在跑的一轮就没有文件可追加 */
   Rig fresh;
   fresh.ctrl.setParams(Rig::smallParams());
   check(!fresh.ctrl.retest(0, 0, &err), "retest refused with no run in progress");
}

static void test_preflight()
{
   caseBegin("preflight: 缺一条都不许动");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      QString err;

      r.bus.setEnabled(0, false);
      check(!r.startScan(QDir::tempPath() + "/pf1.csv", &err), "not enabled → refused");
      check(err.contains(QStringLiteral("使能")), "the reason says so", err.toStdString());

      r.bus.setEnabled(0, true);
      r.meter.close();
      check(!r.startScan(QDir::tempPath() + "/pf2.csv", &err), "no meter → refused");
      /* 那个源在界面上有两个名字: 设备本身是功率计, 而参数栏里那个下拉叫「取样源」。
       * 这一句与 scanwindow 那句「取样源未打开」说的是同一件事, 所以钉的是"必须点名那个源",
       * 不钉它用哪个名字。 */
      check(err.contains(QStringLiteral("功率计")) || err.contains(QStringLiteral("取样源")),
            "the reason mentions the meter", err.toStdString());

      r.meter.open(nullptr);
      r.bus.setLimit(1, true);
      check(!r.startScan(QDir::tempPath() + "/pf3.csv", &err),
            "already sitting on a limit switch → refused");
      check(err.contains(QStringLiteral("bit11")), "the reason mentions bit11", err.toStdString());

      r.bus.setLimit(1, false);
      r.bus.setInOp(false);
      check(!r.startScan(QDir::tempPath() + "/pf4.csv", &err), "not in OP → refused");

      /* 一切正常时**必须放行** —— 只会拒绝的 Preflight 跟没写一样 */
      r.bus.setInOp(true);
      check(r.startScan(QDir::tempPath() + "/pf5.csv", &err), "healthy → accepted", err.toStdString());
      r.ctrl.abort(QString());
   }

   caseBegin("preflight: 量程装不下区域就拒绝 (边缘被静默夹掉是最坏的一类 bug)");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      QString err;
      r.bus.setRange(1000);                  /* 量程比网格小得多 */
      check(!r.startScan(QDir::tempPath() + "/pf6.csv", &err), "refused");
      check(err.contains(QStringLiteral("量程")), "the reason mentions the range", err.toStdString());
   }

   /* 限位记录那道闸 (2026-09-29)。**拦在起点**: 走到那一格才停会留下一张缺了角的图,
    * 而那个缺口还得靠人看出来。理由那句由 limitguard::limitPlanWhy 一处出 (它的措辞在
    * test_limitguard 里逐条钉着), 这里只钉"这道闸真的接上了、且不误伤"。 */
   caseBegin("preflight: 网格越过记下的限位线就拒绝, 线在网格外则放行");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());   /* 2×2 单位 @ 50000 pul/单位 = 网格 ±50000 pul */
      QString err;

      /* 先证明这份网格真的到得了那儿 —— 否则下面两条是空验 */
      checkEq(r.ctrl.totalPoints(), 25, "the grid is really built");

      limitguard::LimitAxis ax[2];
      ax[0].pos.known   = true;
      ax[0].pos.has_pos = true;
      ax[0].pos.pos     = 25000;              /* 网格要到 +50000, 线记在 +25000 */

      r.ctrl.setLimitLines(ax);
      check(!r.startScan(QDir::tempPath() + "/lm1.csv", &err), "越线 → refused");
      check(err.contains(QStringLiteral("限位")), "the reason mentions the limit line", err.toStdString());
      check(err.contains(QStringLiteral("请把区域改小")), "and says the way out", err.toStdString());

      /* 线挪到网格之外: 同一个控制器上必须立刻放行 —— 这道闸是"看线在哪", 不是"看有没有线" */
      ax[0].pos.pos = 200000;
      r.ctrl.setLimitLines(ax);
      check(r.startScan(QDir::tempPath() + "/lm2.csv", &err),
            "线在网格外 → accepted (这道闸不许误伤)", err.toStdString());
      r.ctrl.abort(QString());

      /* 传 nullptr = 一条都没有 (回零之后界面上就是这个状态) */
      r.ctrl.setLimitLines(nullptr);
      check(r.startScan(QDir::tempPath() + "/lm3.csv", &err),
            "一条记录都没有 → accepted", err.toStdString());
      r.ctrl.abort(QString());
   }
}

/* ------------------------------------------------- 点数上限 (一道资源闸) */

/* setParams 里的 buildPlan 会给 floor(区域/分辨率)+1 的平方个 Point 开空间 —— 区域 500 × 分辨率
 * 0.001 是 2.5e11 个点, 界面在这期间一帧都刷不出来。断言: 超上限时一个 Point 都不建 (网格按
 * 0×0 报, validate 照样拦); "正好卡在上限上"必须建得出来 —— 闸太紧会误伤合法的大网格。 */
static void test_plancap()
{
   caseBegin("plan cap: 太大就不建网格 (卡死的根子)");
   {
      Rig r;
      Params p = Rig::smallParams();
      p.area_x_unit = 500.0;
      p.area_y_unit = 500.0;
      p.nx = p.ny = 500001;            /* 500 / 500000 = 0.001 mm */

      /* 先确认这份参数**真的**是超大的那份 —— 否则下面几条是空验 */
      checkEq(p.nx, 500001, "the requested grid is huge");
      checkEq((long long)500001 * 500001, 250001000001LL, "and its point count is astronomic");

      r.ctrl.setParams(p);

      check(!r.ctrl.paramsError().isEmpty(), "validate rejects it");
      checkEq(r.ctrl.totalPoints(), 0, "no plan was built");
      checkEq(r.ctrl.gridNx(), 0, "grid reported empty (nx)");
      checkEq(r.ctrl.gridNy(), 0, "grid reported empty (ny)");
      check(!r.ctrl.cellDone(0, 0), "cellDone on an empty grid answers false");
      check(!r.ctrl.cellHasValue(0, 0), "cellHasValue on an empty grid answers false");
      checkNear(r.ctrl.cellValue(0, 0), 0.0, "cellValue on an empty grid answers 0");
      checkEq(r.ctrl.estimateTotalMs(), 0, "estimate is 0, not an overflow");

      QString err;
      check(!r.startScan(QDir::tempPath() + "/cap1.csv", &err), "start is refused");
      check(err.contains(QStringLiteral("点数")), "the reason is the point count",
            err.toStdString());
   }

   caseBegin("plan cap: 正好到上限必须建得出来, 退回去必须能恢复");
   {
      Rig r;

      /* 400 × 500 = 200000, 正好是上限 */
      Params p = Rig::smallParams();
      p.nx = 400;
      p.ny = 500;
      p.area_x_unit = 199.5;                 /* 199.5 / 399 = 0.5 mm */
      p.area_y_unit = 249.5;                 /* 249.5 / 499 = 0.5 mm */
      checkEq(p.nx, 400, "nx at the limit");
      checkEq(p.ny, 500, "ny at the limit");
      checkNear(resX(p), 0.5, "limiting grid keeps the 0.5 mm step");

      r.ctrl.setParams(p);
      check(r.ctrl.paramsError().isEmpty(), "exactly at the limit is legal");
      checkEq(r.ctrl.gridNx(), 400, "grid built (nx)");
      checkEq(r.ctrl.gridNy(), 500, "grid built (ny)");
      checkEq(r.ctrl.totalPoints(), 200000, "grid built (points)");

      /* 多一格就拒 */
      Params q = p;
      q.nx = 401;                            /* 401 × 500 = 200500 点 */
      r.ctrl.setParams(q);
      check(!r.ctrl.paramsError().isEmpty(), "one column over the limit is refused");
      checkEq(r.ctrl.totalPoints(), 0, "and its plan is gone, not half-built");

      /* 退回来必须重建 —— 否则"改坏了再改回来"就永远回不到能扫的状态 */
      r.ctrl.setParams(Rig::smallParams());
      checkEq(r.ctrl.totalPoints(), 25, "back to a small grid rebuilds the plan");
      checkEq(r.ctrl.gridNx(), 5, "back to a small grid (nx)");

      QString err;
      check(r.startScan(QDir::tempPath() + "/cap2.csv", &err), "and it scans again",
            err.toStdString());
      r.ctrl.abort(QString());
   }
}

/* ------------------------------------------------- 限位守卫 (limitguard.h) */

/* 撞到限位之后: 那一侧记一条线, 从此不许再点过去。三条判据全是纯函数, 所以这里能一条条钉
 * —— 而界面那一半 (ScanWindow::updateLimitGuard / 画布那条线) **不在这里**(scanwindow.cpp
 * 与 mapcanvas.cpp 都不进 SCAN_COMMON_SRC), 只能靠人在屏幕前看。
 *
 * **不许把"只许往外"与"绝不产生往里的运动"这两条删掉**: 前者防的是反复贴线试把线一寸寸
 * 啃进来, 后者防的是"点了没反应"变成"滑台自己往里走"。两条都是安全事故不是体验问题。
 *
 * **例外**: 画布上那两处限位**文字**"什么时候才写"这一条 (2026-09-30) 就住在这里, 由最后那一组
 * 钉着 —— 它本来要写在 mapcanvas.cpp 里, 而那个文件一个断言也够不着。 */
static void test_limitguard()
{
   auto has = [](const std::string &s, const char *w) {
      return s.find(w) != std::string::npos;
   };

   caseBegin("limitguard: 没记过线也没压着 → 目标原样过去");
   {
      limitguard::LimitAxis a;      /* known / has_pos / pressed 全是缺省 false */
      checkEq(limitguard::limitClampManual(a, 0, 12345), 12345, "恒等变换 (这才是没撞过的机器)");
      checkEq(limitguard::limitClampManual(a, -7000, -1), -1, "负方向也一样");
   }

   caseBegin("limitguard: 记过线 → 那一侧夹到线上, 反方向照走");
   {
      limitguard::LimitAxis a;
      a.pos.known   = true;
      a.pos.has_pos = true;
      a.pos.pos     = 1000;

      checkEq(limitguard::limitClampManual(a, 0, 5000), 1000, "往正方向点过线 → 夹到线上");
      checkEq(limitguard::limitClampManual(a, 0, 1000), 1000,
              "正好点在线上的**不夹** (边界: 线本身是走得到的)");
      checkEq(limitguard::limitClampManual(a, 0, 999), 999, "线里侧的点一点不动");
      checkEq(limitguard::limitClampManual(a, 0, -3000), -3000, "反方向一律照走 (只能往回)");
   }

   caseBegin("limitguard: 开关此刻还压着 → 界就是当前位置 (一刻都不许再往外)");
   {
      limitguard::LimitAxis a;
      a.pos.known   = true;
      a.pos.has_pos = true;
      a.pos.pos     = 900;      /* 记在 900 */
      a.pos.pressed = true;     /* 但此刻停在 1000 上 */

      checkEq(limitguard::limitClampManual(a, 1000, 1500), 1000,
              "还压着时目标就是当前位置, 不是那条线");
   }

   caseBegin("limitguard: 位置已经在线外侧 → 夹到当前位置, 绝不产生往里的运动");
   {
      limitguard::LimitAxis a;
      a.pos.known   = true;
      a.pos.has_pos = true;
      a.pos.pos     = 800;      /* 老 ini 那条线比现在的位置还靠里 */

      checkEq(limitguard::limitClampManual(a, 1000, 1500), 1000,
              "界 = 当前位置 (不是 800) —— 800 会把滑台往里拽一下, 而那没人点过");
      checkEq(limitguard::limitClampManual(a, 1000, 900), 900, "往回点仍照走");
   }

   caseBegin("limitguard: 60FDh 读不到就不夹 (什么都不知道时只敢说'停')");
   {
      limitguard::LimitAxis a;
      a.pos.has_pos = true;     /* 记过线 */
      a.pos.pos     = 1000;
      a.pos.known   = false;    /* 但这一拍读不到 60FDh */

      checkEq(limitguard::limitClampManual(a, 0, 5000), 5000, "读不到就不夹 (不拿猜的判据拦运动)");
   }

   caseBegin("limitguard: 两侧各记一条 → 两个方向各自夹, 中间照走");
   {
      limitguard::LimitAxis a;
      a.pos.known = true;  a.pos.has_pos = true;  a.pos.pos = 1000;
      a.neg.known = true;  a.neg.has_pos = true;  a.neg.pos = -2000;

      checkEq(limitguard::limitClampManual(a, 0, 9000), 1000, "正方向夹到正限位线");
      checkEq(limitguard::limitClampManual(a, 0, -9000), -2000, "负方向夹到负限位线");
      checkEq(limitguard::limitClampManual(a, 0, 500), 500, "两条线之间照走");
   }

   caseBegin("limitguard: 记账只许往外");
   {
      limitguard::LimitSide s;
      limitguard::limitNote(+1, s, 700);
      check(s.has_pos, "第一次记: 无条件写上");
      checkEq(s.pos, 700, "记的就是当时那个位置");

      limitguard::limitNote(+1, s, 500);
      checkEq(s.pos, 700, "往里的一次**不许**把线挪进来 (否则反复贴线试会一寸寸啃进来)");
      limitguard::limitNote(+1, s, 1200);
      checkEq(s.pos, 1200, "往外的一次要更新");

      limitguard::LimitSide n;
      limitguard::limitNote(-1, n, -700);
      limitguard::limitNote(-1, n, -500);
      checkEq(n.pos, -700, "负侧的'往里'是往正方向 (方向是反的)");
      limitguard::limitNote(-1, n, -900);
      checkEq(n.pos, -900, "负侧往外 = 更负");

      limitguard::LimitSide u;
      limitguard::limitNote(0, u, 700);
      check(!u.has_pos, "说不出是哪一侧时**一个字节都不记** (记了就是把一侧钉在另一侧的位置上)");
   }

   caseBegin("limitguard: 网格越线那一句 —— 只有越了才说, 只说第一条");
   {
      const int32_t lo[2] = {-50000, -50000};
      const int32_t hi[2] = { 50000,  50000};

      limitguard::LimitAxis none[2];
      check(limitguard::limitPlanWhy(none, lo, hi).empty(), "一条线都没有 → 不报");

      limitguard::LimitAxis x[2];
      x[0].pos.known = true;  x[0].pos.has_pos = true;  x[0].pos.pos = 25000;
      {
         const std::string w = limitguard::limitPlanWhy(x, lo, hi);
         check(!w.empty(), "网格要到 +50000 而线在 +25000 → 报");
         check(has(w, "X 轴正限位"), "点明哪一根轴的哪一侧", w);
         check(has(w, "25000"), "把线记在哪写出来", w);
         check(has(w, "50000"), "把网格最远要到哪写出来", w);
         check(has(w, "请把区域改小"), "说得出路 (现象 + 出路, 不写步骤)", w);
      }

      /* 正好到线上不算越过 —— 与 limitClampSide 那条边界同一条: 线本身是走得到的 */
      x[0].pos.pos = 50000;
      check(limitguard::limitPlanWhy(x, lo, hi).empty(), "正好压在线上的网格点不算越线");

      /* 没记过的那一侧越了也不报: 报的判据是"记过没有", 不是"网格到哪" */
      limitguard::LimitAxis un[2];
      un[0].pos.known = true;  un[0].pos.pos = 25000;   /* has_pos 仍是 false */
      check(limitguard::limitPlanWhy(un, lo, hi).empty(), "没记过线的一侧不报");

      limitguard::LimitAxis y[2];
      y[1].neg.known = true;  y[1].neg.has_pos = true;  y[1].neg.pos = -20000;
      {
         const int32_t l2[2] = {-50000, -40000};
         const int32_t h2[2] = { 50000,  50000};
         const std::string w = limitguard::limitPlanWhy(y, l2, h2);
         check(has(w, "Y 轴负限位"), "负侧越线报的是负限位", w);
      }

      /* 两根轴都越了: 只报第一条 (这是提示不是清单), 且 X 排在 Y 前面 */
      {
         limitguard::LimitAxis both[2];
         both[0].pos.known = true;  both[0].pos.has_pos = true;  both[0].pos.pos = 25000;
         both[1].neg.known = true;  both[1].neg.has_pos = true;  both[1].neg.pos = -20000;
         const int32_t l3[2] = {-50000, -40000};
         const std::string w = limitguard::limitPlanWhy(both, l3, hi);
         check(has(w, "X 轴正限位") && !has(w, "Y 轴"), "只报第一条 (X 在前)", w);
      }
   }

   /* 2026-09-30: 画布上那两处限位**文字**离得远就不写。判据搬进 limitguard.h 就是为了这一
    * 组断言 —— 它本来住在 mapcanvas.cpp 里, 而那个文件不进 SCAN_COMMON_SRC, 屏幕前才能看。
    * **两条不许删**: 「2 mm 之外一个字不写」(那是用户这一轮要的) 与「位置不知道就不写」
    * (少了它, 断线之后屏幕上会照旧写着一句拿陈值算出来的"接近")。 */
   caseBegin("limitguard: 限位那两句字只在离得够近时才写");
   {
      check(limitguard::limitTextNear(0.0, 0.0, true), "正压在这条线上: 写");
      check(limitguard::limitTextNear(1.999, 0.0, true), "差不到 2 mm: 写");
      check(limitguard::limitTextNear(0.0, -1.999, true), "线在负侧也一样 (比的是差的绝对值)");
      check(limitguard::limitTextNear(2.0, 0.0, true), "正好 2 mm: 还写 (上限本身算在内)");
      check(!limitguard::limitTextNear(2.001, 0.0, true), "过了 2 mm: 一个字都不写");
      check(!limitguard::limitTextNear(-30.0, 12.0, true), "隔着几十毫米: 不写");
      check(!limitguard::limitTextNear(0.0, 0.0, false),
            "位置不知道 (没连接 / 没帧) → 不写: 说不出滑台在哪, 就说不出一句'接近'");
      check(!limitguard::limitTextNear(1.0, 0.0, false),
            "**看着像接近也压不过 known**: 位置是陈的那会儿, 1 mm 这个数本身就不作数");
      checkNear(limitguard::kLimitTextNearUnit, 2.0, "阈值就是用户说的那 2 mm");
   }
}

/* ------------------------------------------------- 参数记忆 (scan.ini) */

/* 键名错一个字母不报错, 只是那一项永远记不住。网卡名 (Npcap 的 \Device\NPF_{GUID}) 是这条路上
 * 唯一的坑: INI 是有转义字符的格式, 反斜杠写进去再读回来会不会变样, 只有真跑一遍才知道。 */
static void test_prefs()
{
   caseBegin("prefs: 文件不存在时给缺省 (第一次运行与读了个半截的 ini 是同一条路)");
   {
      QTemporaryDir dir;
      check(dir.isValid(), "temp dir");
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      const Prefs none = prefsLoad(ini);
      checkNear(none.params.area_x_unit, 27.0, "default area_x");
      checkEq(none.params.nx, 55, "default nx");
      checkEq(none.params.ny, 55, "default ny");
      checkNear(resX(none.params), 0.5, "default res (derived)");
      checkEq((long long)none.params.speed_pul_s, 20000, "default speed");
      checkEq(none.params.samples_per_point, 1, "default samples");
      check(none.params.mode == ScanMode::Serpentine, "default mode = 逐行往返");
      checkEq(none.manual_speed, -1, "manual speed unset");
      check(none.nic.isEmpty(), "no nic yet");
      checkEq(none.params.range_pul, 0, "range is never remembered");
   }

   caseBegin("prefs: 存进去再读回来, 逐项相等");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      Prefs p;
      p.params.area_x_unit      = 12.5;
      p.params.area_y_unit      = 7.25;
      p.params.nx               = 101;      /* 12.5 / 100 = 0.125 */
      p.params.ny               = 59;       /* 7.25 / 58 = 0.125 */
      p.params.pulses_per_unit  = 4096.0;
      p.params.speed_pul_s      = 33333;
      p.params.dwell_ms         = 150;
      p.params.settle_ms        = 80;
      p.params.samples_per_point = 4;
      p.params.mode             = ScanMode::RandomRepeat;   /* 非缺省, 也非"另一个 bool" */
      p.params.start_positive   = false;
      /* 功率计那一族: 间隔与**曲线时长窗**都是"这台机器怎么看数", 与网卡名同一类 */
      p.meter_interval_ms = 1234;
      p.meter_window_min  = 37;
      p.aperture_d_mm     = 12.5;
      p.nic = QStringLiteral("\\Device\\NPF_{9A3C1E7B-4D2F-4A18-9C55-6B0E2F7A1D43}");
      p.manual_speed = 12345;

      prefsSave(ini, p);
      const Prefs b = prefsLoad(ini);

      checkNear(b.params.area_x_unit, 12.5, "area_x");
      checkNear(b.params.area_y_unit, 7.25, "area_y");
      checkEq(b.params.nx, 101, "nx");
      checkEq(b.params.ny, 59, "ny");
      checkNear(b.params.pulses_per_unit, 4096.0, "pulses_per_unit");
      checkEq((long long)b.params.speed_pul_s, 33333, "speed");
      checkEq(b.params.dwell_ms, 150, "dwell");
      checkEq(b.params.settle_ms, 80, "settle");
      checkEq(b.params.samples_per_point, 4, "samples");
      check(b.params.mode == ScanMode::RandomRepeat, "mode 存进去读回来还是它");
      check(!b.params.start_positive, "start_positive=false survives");
      checkEq(b.manual_speed, 12345, "manual speed");
      checkEq(b.meter_interval_ms, 1234, "功率计间隔");
      checkEq(b.meter_window_min, 37, "曲线时长窗 (分钟)");
      checkNear(b.aperture_d_mm, 12.5, "孔径直径 (mm) 存进去读回来还是它");
      check(b.nic == p.nic, "the Npcap device path survives INI escaping",
            b.nic.toStdString());
   }

   caseBegin("prefs: 孔径直径手改坏了夹回 [0, kApertureDMax], 缺项是未设置 0");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      checkNear(prefsLoad(ini).aperture_d_mm, 0.0, "缺项 -> 0 (未设置)");

      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("meter/aperture_d_mm"), -5.0);
         s.sync();
      }
      checkNear(prefsLoad(ini).aperture_d_mm, 0.0, "负数 -> 0");

      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("meter/aperture_d_mm"), 99999.0);
         s.sync();
      }
      checkNear(prefsLoad(ini).aperture_d_mm, kApertureDMax, "超过上限 -> 夹到上限");

      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("meter/aperture_d_mm"), QStringLiteral("abc"));
         s.sync();
      }
      checkNear(prefsLoad(ini).aperture_d_mm, 0.0, "不是数 -> 0");
   }

   caseBegin("prefs: 「扫描方式」缺项给缺省, 手改越界夹回来");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      /* 老 ini 里那个 `serp` 键 (bool) **不再读了** —— 键名从 scan/serpentine 换成 scan/mode
       * 的代价, docs/scan_sweep.md §50。缺项就是缺项的待遇, 不做迁移: 老用户手上那个
       * 「每行同向」会被忘掉一次, 回到缺省「逐行往返」。这一条钉的就是"没有迁移代码" */
      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("scan/serpentine"), false);
         s.sync();
      }
      check(prefsLoad(ini).params.mode == ScanMode::Serpentine, "老键 serp 不当数, 回缺省");

      /* 手改成一个越界的数: 走 modeFromIndex 夹回缺省。**不许直接强转** —— 界面拿到的
       * 是"六个下拉项里的第几个", 越界的下标会让 setCurrentIndex 拿到 -1, 下拉变空白 */
      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("scan/mode"), 99);
         s.sync();
      }
      check(prefsLoad(ini).params.mode == ScanMode::Serpentine, "99 → 回落缺省");

      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("scan/mode"), -3);
         s.sync();
      }
      check(prefsLoad(ini).params.mode == ScanMode::Serpentine, "-3 → 回落缺省");

      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("scan/mode"), (int)ScanMode::RandomRepeat);
         s.sync();
      }
      check(prefsLoad(ini).params.mode == ScanMode::RandomRepeat, "3 照读 = 随机 (可重复)");

      /* 两个环形走法存回来还是 4/5 (追加的那两个, 0..3 的历史含义不动) */
      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("scan/mode"), (int)ScanMode::SpiralCW);
         s.sync();
      }
      check(prefsLoad(ini).params.mode == ScanMode::SpiralCW, "4 照读 = 由外向内 (顺时针)");

      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("scan/mode"), (int)ScanMode::SpiralCCW);
         s.sync();
      }
      check(prefsLoad(ini).params.mode == ScanMode::SpiralCCW, "5 照读 = 由外向内 (逆时针)");
   }

   caseBegin("prefs: 旧 ini 的 res_unit 折算成点数, 新键优先, 保存时删旧键");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));
      {
         /* 老程序写下的那份: 只有 scan/res_unit, 没有 scan/nx / scan/ny */
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("scan/area_x_unit"), 26.0);
         s.setValue(QStringLiteral("scan/area_y_unit"), 18.0);
         s.setValue(QStringLiteral("scan/res_unit"),    0.5);
         s.setValue(QStringLiteral("scan/pulses_per_unit"), 50000.0);
         s.sync();
      }
      const Prefs a = prefsLoad(ini);
      checkEq(a.params.nx, 53, "26 / 0.5 折算为 53 点");
      checkEq(a.params.ny, 37, "18 / 0.5 折算为 37 点");
      checkNear(resX(a.params), 0.5, "折算回来的分辨率还是 0.5");

      /* 两个新键都在就用它们, 旧键即使还留在盘上也不认 */
      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("scan/nx"), 11);
         s.setValue(QStringLiteral("scan/ny"), 7);
         s.sync();
      }
      const Prefs b = prefsLoad(ini);
      checkEq(b.params.nx, 11, "新键优先 (nx)");
      checkEq(b.params.ny, 7, "新键优先 (ny)");

      /* 保存时必须把旧键删掉: 读-改-写的 QSettings 不会替我们删 */
      prefsSave(ini, b);
      {
         QSettings s(ini, QSettings::IniFormat);
         check(!s.contains(QStringLiteral("scan/res_unit")), "保存时删掉旧键");
         checkEq(s.value(QStringLiteral("scan/nx")).toInt(), 11, "新键写进盘里");
      }

      /* 手改坏的新键 (写成 0) 不采纳; 盘上若还有旧键, 就按旧键折算 (扫描 26/18 mm,
       * res 1.0 → 27 × 19 点) */
      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("scan/nx"), 0);
         s.setValue(QStringLiteral("scan/ny"), 0);
         s.setValue(QStringLiteral("scan/res_unit"), 1.0);
         s.sync();
      }
      const Prefs c = prefsLoad(ini);
      checkEq(c.params.nx, 27, "坏值不采纳, 退回旧键折算 (nx)");
      checkEq(c.params.ny, 19, "坏值不采纳, 退回旧键折算 (ny)");
   }

   caseBegin("prefs: 曲线时长窗缺项 / 手改坏 —— 都落到 MeterLog 的缺省与量程上");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      /* 老 ini (没有这个键): 缺省就是 5 分钟, 不是 0 —— 0 会让 MeterLog 夹到 1 分钟,
       * 于是"没记过"表现成"上次设过 1 分钟" */
      checkEq(prefsLoad(ini).meter_window_min, 5, "没有那个键时给 5 分钟");

      /* 手改成垃圾: toInt() 给 0 -> MeterLog 夹到 1; 一千万也夹到 120。
       * 这一段钉的是"控件夹得住、这里也夹得住" —— 曲线不该用一个没验过的窗口 */
      Prefs p;
      p.meter_window_min = 0;
      MeterLog log;
      log.setWindowMinutes(p.meter_window_min);
      checkEq(log.windowMinutes(), MeterLog::kMinWindowMinutes, "0 -> 1 分钟");

      p.meter_window_min = 10000000;
      log.setWindowMinutes(p.meter_window_min);
      checkEq(log.windowMinutes(), MeterLog::kMaxWindowMinutes, "一千万 -> 120 分钟");

      p.meter_window_min = 5;
      log.setWindowMinutes(p.meter_window_min);
      checkEq(log.windowMinutes(), 5, "正常的照记");
   }

   caseBegin("prefs: 不能扫的参数盖不掉上一次能用的那份");
   {
      Prefs store;
      const Params good = Rig::smallParams();
      prefsMergeParams(&store, good);
      checkNear(store.params.area_x_unit, 2.0, "a scannable set is remembered");

      /* 手滑: 点数多打一位 —— 这份过不了 validate */
      Params bad = Rig::smallParams();
      bad.nx = bad.ny = 500;
      check(!validate(bad).empty(), "the slipped set really is illegal");
      prefsMergeParams(&store, bad);
      checkEq(store.params.nx, 5, "the illegal set did NOT overwrite the old one");
      checkNear(store.params.area_x_unit, 2.0, "and the rest of the old set is intact");

      /* 量程一律归零 —— 它是算出来的 */
      Params withr = Rig::smallParams();
      withr.range_pul = 725000;
      prefsMergeParams(&store, withr);
      checkEq(store.params.range_pul, 0, "range is dropped, not remembered");
   }

   /* 限位记录 (2026-09-29)。三个键名在这里**故意写死**: 它们是文件格式的一部分 (手改 ini
    * 是这一族唯一的出路), 存与读两头都用同一个常量生成, 于是"改了个名"这种错自检抓不到 ——
    * 只有把字面量钉在这里才抓得到。 */
   caseBegin("prefs: 限位记录存进去再读回来 (逐轴逐侧 + 世代)");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      Prefs p;
      p.zero_naxis = 2;
      p.zero_origin[0] = -1000;
      p.zero_origin[1] =  2000;
      p.zero_epoch = 3;
      p.lim_have[0][0] = true;  p.lim_pos[0][0] = 130000;   /* X 正 */
      p.lim_have[0][1] = true;  p.lim_pos[0][1] = -45000;   /* X 负 */
      p.lim_have[1][0] = true;  p.lim_pos[1][0] = 0;        /* Y 正: **正好在 0 点上** */
      p.lim_have[1][1] = true;  p.lim_pos[1][1] = -77000;   /* Y 负 */
      p.lim_epoch = 3;                                      /* 与 zero_epoch 同一代 */
      prefsSave(ini, p);

      const Prefs b = prefsLoad(ini);
      check(b.lim_have[0][0] && b.lim_pos[0][0] == 130000, "X 正限位记在 130000");
      check(b.lim_have[0][1] && b.lim_pos[0][1] == -45000, "X 负限位记在 -45000 (负数是合法坐标)");
      check(b.lim_have[1][1] && b.lim_pos[1][1] == -77000, "Y 负限位记在 -77000");
      /* ★ 这一条是"有没有"必须由 lim_have 说的证据: 拿 0 当哨兵 (或者拿任何值当哨兵)
       *   的实现会把它读成"没记过", 而那是一条**已经在用的**限位线 */
      check(b.lim_have[1][0] && b.lim_pos[1][0] == 0,
            "记在 0 点上的那一条照样读得回来 (0 是合法坐标, 不是'没记过')");

      QSettings s(ini, QSettings::IniFormat);
      check(s.contains(QStringLiteral("limit/pos_1p")),
            "键名就是 limit/pos_1p (1 起编号 + p 正 / n 负)");
      checkEq(s.value(QStringLiteral("limit/epoch")).toInt(), 3, "limit/epoch 也写下去了");
   }

   caseBegin("prefs: 限位记录与那份零点不是同一代 → 整份不采纳");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      Prefs p;
      p.zero_naxis = 2;
      p.zero_epoch = 4;
      p.lim_have[0][0] = true;  p.lim_pos[0][0] = 130000;
      p.lim_have[0][1] = true;  p.lim_pos[0][1] = -45000;
      p.lim_epoch = 3;                       /* 上一位操作员回过零之后的世代 */
      prefsSave(ini, p);

      const Prefs b = prefsLoad(ini);
      check(!b.lim_have[0][0] && !b.lim_have[0][1],
            "世代对不上时**一条都不采纳** (那些位置在新坐标系里是错的, 留着只会拦下一次"
            "没人要求过的运动)");
   }

   caseBegin("prefs: 限位记录手改坏 / 缺项 → 当没记过, 不许变成'记在 0 点上'");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      Prefs p;
      p.zero_naxis = 2;
      p.zero_origin[0] = -1000;
      p.zero_origin[1] =  2000;
      p.zero_epoch = 3;
      p.lim_have[0][0] = true;  p.lim_pos[0][0] = 130000;
      p.lim_have[0][1] = true;  p.lim_pos[0][1] = -45000;
      p.lim_epoch = 3;
      prefsSave(ini, p);

      /* 手改成垃圾。**不能用 QVariant::toInt() 读** —— 它对 "abc" 给 0, 而 0 是合法坐标 */
      {
         QSettings s(ini, QSettings::IniFormat);
         s.setValue(QStringLiteral("limit/pos_1p"), QStringLiteral("abc"));
         s.sync();
      }

      const Prefs b = prefsLoad(ini);
      check(!b.lim_have[0][0], "写着 abc 的那一条当没记过 (不许读成 0)");
      /* 坏的那一条只作废它自己 —— **与那份零点值相反, 这是刻意的**: 这一族是疏的, 只记撞过
       * 的那几侧, "没有记录"就是它的空值 (不像 0 那样是个合法的坐标), 所以缺项的正确含义
       * 只有一种。把好的那一条也一起丢掉, 换来的只是少一道护栏, 什么也防不住 */
      check(b.lim_have[0][1] && b.lim_pos[0][1] == -45000,
            "坏的那一条只作废它自己, 好着的那一条照旧采纳");

      /* 缺项同理: 一个键都不在的 ini (老版本) 读出来是"一条都没记过" */
      Prefs none;
      prefsSave(dir.filePath(QStringLiteral("clean.ini")), none);
      const Prefs c = prefsLoad(dir.filePath(QStringLiteral("clean.ini")));
      check(!c.lim_have[0][0] && !c.lim_have[0][1], "一个键都没有 → 一条都没记过");
   }

   caseBegin("prefs: 一条记录都没有时, 那 5 个键一个都不写");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      /* 先写一份有的, 再写一份没有的 —— 验的是"清掉之后陈的键自己消失" (prefsSave 整份重写) */
      Prefs p;
      p.zero_naxis = 2;
      p.zero_origin[0] = -1000;
      p.zero_origin[1] =  2000;
      p.zero_epoch = 3;
      p.lim_have[0][0] = true;  p.lim_pos[0][0] = 130000;
      p.lim_epoch = 3;
      prefsSave(ini, p);

      Prefs q = p;                            /* 回零了: 记录整份作废, 零点那份照旧 */
      q.lim_have[0][0] = false;
      q.lim_pos[0][0]  = 0;
      q.lim_epoch      = 4;
      q.zero_epoch     = 4;
      prefsSave(ini, q);

      QSettings s(ini, QSettings::IniFormat);
      check(!s.contains(QStringLiteral("limit/pos_1p")) && !s.contains(QStringLiteral("limit/epoch")),
            "清掉之后盘上不留一个 limit/ 的键 (写一个 0 进去 = 把一条线钉在坐标原点)");
      checkEq(s.value(QStringLiteral("zero/epoch")).toInt(), 4, "而那份零点照旧写着");
   }
}

/* ---------------------------------------------------------------- 编辑门控 */

/* 状态机本身没有 Qt 依赖, 但下面每条判据对应的都是界面上看得见的行为 */
static void test_editgate()
{
   /* 本地小工具: 判"这句话里有这个词" */
   auto has = [](const char *p, const char *w) {
      return p != nullptr && std::string(p).find(w) != std::string::npos;
   };

   caseBegin("editgate: 不在编辑态 — 没有标记, 也点不脏");
   {
      editgate::Gate g;
      check(!g.editing, "新框不在编辑态");
      check(std::string(editgate::titleMark(g)).empty(), "标题不拼任何后缀");

      editgate::markDirty(&g);   /* 载入 ini / 恢复默认时顺手碰控件 */
      check(!g.dirty, "非编辑态下 markDirty 无效");
      check(std::string(editgate::titleMark(g)).empty(), "于是标记也没冒出来");
   }

   caseBegin("editgate: 进了编辑态但没改 → 有编辑权, 没有未保存的东西");
   {
      editgate::Gate g;
      check(editgate::begin(&g), "第一次 begin 成功");
      check(!editgate::begin(&g), "重复点「编辑」是 no-op (绝不重拍快照)");
      check(std::string(editgate::titleMark(g)).empty(), "没改过就不说「未保存」");

      editgate::markDirty(&g);
      check(has(editgate::titleMark(g), "未保存"), "改一下就出现「未保存」");
   }

   caseBegin("editgate: 改回原值 → 标记自己消失");
   {
      editgate::Gate g;
      editgate::begin(&g);
      editgate::markDirty(&g);
      check(has(editgate::titleMark(g), "未保存"), "改一下就有标记");

      editgate::undirty(&g);
      check(!g.dirty, "界面侧逐项比对发现与快照一致 → 标记落下");
      check(std::string(editgate::titleMark(g)).empty(), "标题回到干净的那一份");
      check(g.editing, "但还在编辑态: 清标记不等于退出编辑");

      editgate::save(&g);
      g.dirty = true;      /* 直接置位, 绕过 markDirty 的编辑态守卫 */
      editgate::undirty(&g);
      check(g.dirty, "非编辑态下 undirty 不动手 —— 标记只在编辑态里有意义");
      check(!g.editing && !g.discarded, "别的标志一个不动");
   }

   caseBegin("editgate: 保存与取消都清干净");
   {
      editgate::Gate g;
      editgate::begin(&g);
      editgate::markDirty(&g);
      editgate::save(&g);
      check(!g.editing && !g.dirty && !g.discarded, "save 之后三个标志全清");
      check(std::string(editgate::titleMark(g)).empty(), "标记也清掉");

      editgate::begin(&g);
      editgate::markDirty(&g);
      editgate::cancel(&g);
      check(!g.editing && !g.dirty && !g.discarded,
            "cancel 与 save 的区别只在调用方要不要回滚控件");
   }

   caseBegin("editgate: 静默丢弃 — 真有改动才留痕");
   {
      editgate::Gate g;
      editgate::begin(&g);
      check(!editgate::drop(&g), "进了编辑态又没改 → 调用方什么都不用做");
      check(!has(editgate::titleMark(g), "已丢弃"), "没改过就不留「已丢弃」");

      editgate::begin(&g);
      editgate::markDirty(&g);
      check(editgate::drop(&g), "有改动 → 调用方必须回滚控件并重新下推");
      check(!g.editing, "丢弃也退出编辑态");
      check(has(editgate::titleMark(g), "未保存"), "痕迹说清「未保存」");
      check(has(editgate::titleMark(g), "已丢弃"), "并说清它已经被丢掉");

      editgate::begin(&g);
      check(!has(editgate::titleMark(g), "已丢弃"),
            "「已丢弃」留到这块框下次进编辑态为止");
   }

   caseBegin("editgate: 双反相警告 — 不是「等于没反」, 是判据恒成立");
   {
      check(editgate::doubleInvertWarning(true,  false) == nullptr, "只勾写驱动器: 无事");
      check(editgate::doubleInvertWarning(false, true)  == nullptr, "只勾上位机侧取反: 无事");
      check(editgate::doubleInvertWarning(false, false) == nullptr, "两个都不勾: 无事");

      const char *w = editgate::doubleInvertWarning(true, true);
      check(w != nullptr, "两个都勾 → 必须给警告");
      check(has(w, "恒成立"), "措辞必须点明判据恒成立", w ? w : "");
      check(has(w, "上位机侧取反"), "并指出该关掉哪一个", w ? w : "");
   }

   caseBegin("editgate: 2300h 的掩码比较 — 高几位无关");
   {
      check(!EM_DI_LOGIC_EQ(0x0000u, EM_DI_LOGIC_NPN), "常开 → 要写");
      check( EM_DI_LOGIC_EQ(0x0007u, EM_DI_LOGIC_NPN), "已经是 NPN → 一个字节都不写");
      check( EM_DI_LOGIC_EQ(0xF007u, EM_DI_LOGIC_NPN), "高位有别的位不关这三位的事");
      check(!EM_DI_LOGIC_EQ(0x0006u, EM_DI_LOGIC_NPN), "只对两位 → 还要写");
      check( EM_DI_LOGIC_EQ(EM_DI_LOGIC_MASK, EM_DI_LOGIC_NPN), "掩码就是 0x0007");
   }
}

/* ------------------------------------------------------------ 高级选项的记忆 */

static void test_advprefs()
{
   caseBegin("advprefs: 缺省就是「开 / 开 / 关」");
   {
      const Prefs p;
      check(p.want_dig_in,      "默认让 60FDh 进 TxPDO");
      check(p.npn_write_drive,  "默认写驱动器 2300h");
      check(!p.npn_sw_invert,   "上位机侧取反默认关");
      checkEq(p.home_vel, -1,   "回零速度: 还没记过");

      QTemporaryDir dir;
      const Prefs fresh = prefsLoad(dir.filePath(QStringLiteral("scan.ini")));
      check(fresh.want_dig_in && fresh.npn_write_drive && !fresh.npn_sw_invert,
            "文件压根不存在时也走同一份缺省");
   }

   caseBegin("advprefs: 旧 ini (没有这三个键) 读回来仍是开 / 开 / 关");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      QFile f(ini);
      check(f.open(QIODevice::WriteOnly | QIODevice::Text), "手写一份只有老键的 ini");
      f.write("[scan]\narea_x_unit=12.5\nspeed_pul_s=33333\n"
              "[ui]\nmanual_speed=12345\n");
      f.close();

      const Prefs p = prefsLoad(ini);
      checkNear(p.params.area_x_unit, 12.5, "老键照旧读回来");
      checkEq(p.manual_speed, 12345, "老键照旧读回来 (2)");

      /* 本用例的正题: QSettings 对缺项给的是无效 QVariant, toBool() 一律 false ——
       * 不显式带缺省的话, 升级前的 ini 会把"默认开"静默读成"用户把它关了" */
      check(p.want_dig_in,     "缺 adv/want_dig_in 必须回落到默认开");
      check(p.npn_write_drive, "缺 adv/npn_write_drive 必须回落到默认开");
      check(!p.npn_sw_invert,  "缺 adv/npn_sw_invert 回落到默认关");
      checkEq(p.home_vel, -1,  "缺 ui/home_vel 回落到「没记过」");
      /* 现存那个 scan.ini 就是这么一份"老 ini" —— 缺项 → -1 → HMI_HOME_TMO_DEF_S = 120,
       * 正是要的缺省, 所以这次改动**不需要迁移任何文件** */
      checkEq(p.home_tmo_s, -1, "缺 ui/home_tmo_s 回落到「没记过」(= 120 s)");
   }

   caseBegin("advprefs: 四项反着设, 存进去再读回来逐项相等");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      Prefs p;
      p.want_dig_in     = false;
      p.npn_write_drive = false;
      p.npn_sw_invert   = true;
      p.home_vel        = 30000;
      p.home_tmo_s      = 300;
      prefsSave(ini, p);

      const Prefs b = prefsLoad(ini);
      check(!b.want_dig_in,     "want_dig_in=false 存得住");
      check(!b.npn_write_drive, "npn_write_drive=false 存得住");
      check(b.npn_sw_invert,    "npn_sw_invert=true 存得住");
      checkEq(b.home_vel, 30000, "回零速度存得住");
      checkEq(b.home_tmo_s, 300, "回零超时存得住");
   }

   /* 「色标上下限不记, 但『是不是自动跟随』要记」—— 前者是一个数 (套到下一趟数据上就是错的),
    * 后者是一个模式 (记不住就得每次开程序重新勾一遍)。上下限压根不在 Prefs 里, 所以这里只钉
    * 得住模式那一半。 */
   caseBegin("advprefs: 色标「自动跟随数据」是个模式 —— 缺省关、缺项回落到关、存得住");
   {
      const Prefs p;
      check(!p.shade_auto, "缺省关 (锁定的色标才是能拿两张图对比的那一种)");

      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));
      check(!prefsLoad(ini).shade_auto, "文件压根不存在时也走同一份缺省");

      /* 手写一份老 ini: 没有 shade/auto_fit 这一节。QSettings 对缺项给无效 QVariant,
       * toBool() 一律 false —— 不显式带缺省的话, 升级前的 ini 会把"默认关"读成别的 */
      QFile f(ini);
      check(f.open(QIODevice::WriteOnly | QIODevice::Text), "手写一份只有老键的 ini");
      f.write("[scan]\narea_x_unit=12.5\n");
      f.close();
      const Prefs old = prefsLoad(ini);
      check(!old.shade_auto, "缺 shade/auto_fit 回落到默认关");
      checkNear(old.params.area_x_unit, 12.5, "老键照旧读回来");

      Prefs q;
      q.shade_auto = true;
      prefsSave(ini, q);
      const Prefs b = prefsLoad(ini);
      check(b.shade_auto, "shade_auto=true 存得住");
   }

   /* 色标单位 (2026-09-29)。它与上面那条同型 —— 是个**模式**, 所以记。它同时决定缺省那对
    * 上下限是什么 (界面上那对是"0 … 1 个当前单位"), 但上下限本身照旧一个字节都不存。 */
   caseBegin("advprefs: 色标单位 —— 缺省 mW、缺项回落 mW、坏值回落 mW、四个都存得住");
   {
      const Prefs p;
      checkEq(p.shade_unit, SHADE_UNIT_MW, "缺省 mW (那对缺省上下限就是 0 … 1 mW)");

      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));
      checkEq(prefsLoad(ini).shade_unit, SHADE_UNIT_MW, "文件压根不存在时也走同一份缺省");

      /* 老 ini: 没有 shade/unit 这一项。QSettings 给的是空串, 而空串就是缺省 —— 不做迁移,
       * 也不该让升级前那份 ini 把 mW 读成别的 */
      QFile f(ini);
      check(f.open(QIODevice::WriteOnly | QIODevice::Text), "手写一份只有老键的 ini");
      f.write("[scan]\narea_x_unit=12.5\n");
      f.close();
      checkEq(prefsLoad(ini).shade_unit, SHADE_UNIT_MW, "缺 shade/unit 回落到 mW (老 ini 不迁移)");

      for (int m = SHADE_UNIT_FOLLOW; m <= SHADE_UNIT_UV; m++)
      {
         Prefs q;
         q.shade_unit = m;
         prefsSave(ini, q);
         checkEq(prefsLoad(ini).shade_unit, m, "四个模式各存得住");
      }

      /* 手改成垃圾 -> 缺省, **不是 FOLLOW**: 坏值按"全新 ini 的待遇"办 */
      {
         QFile g(ini);
         check(g.open(QIODevice::WriteOnly | QIODevice::Text), "手写一份 shade/unit 坏掉的 ini");
         g.write("[shade]\nunit=abc\n");
         g.close();
      }
      checkEq(prefsLoad(ini).shade_unit, SHADE_UNIT_MW, "shade/unit=abc -> 缺省 mW");
   }

   caseBegin("advprefs: 被手改坏的 ini 不许直接把速度拿去用");
   {
      checkEq(ecatcmd::home_vel_from_pref(-1), HMI_HOME_VEL_DEF,
              "-1 = 没记过 → 用驱动器实测值");
      checkEq(ecatcmd::home_vel_from_pref(0),  HMI_HOME_VEL_DEF, "0 也算没记过");
      checkEq(ecatcmd::home_vel_from_pref(30000), 30000, "正常值原样用");
      checkEq(ecatcmd::home_vel_from_pref(1), HMI_HOME_VEL_MIN, "太小 → 夹到下限");
      checkEq(ecatcmd::home_vel_from_pref(999999999), HMI_HOME_VEL_MAX, "太大 → 夹到上限");
   }

   caseBegin("advprefs: 回零超时 (2026-09-22)");
   {
      const Prefs p;
      checkEq(p.home_tmo_s, -1, "回零超时: 还没记过");

      /* 存进去的与读回来的都得是**秒** —— 单位在 ini/界面/Cmd 里一律秒, 只在 doHome() 里
       * 乘一次 1000。这一条钉的就是"换算点只有那一处" */
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));
      Prefs q;
      q.home_tmo_s = 300;
      prefsSave(ini, q);
      checkEq(prefsLoad(ini).home_tmo_s, 300, "回零超时往返 (秒)");
   }

   caseBegin("advprefs: 被手改坏的超时不许直接拿去用");
   {
      checkEq(ecatcmd::home_tmo_s_from_pref(-1), HMI_HOME_TMO_DEF_S, "-1 = 没记过 → 缺省");
      checkEq(ecatcmd::home_tmo_s_from_pref(0),  HMI_HOME_TMO_DEF_S, "0 也算没记过");
      checkEq(ecatcmd::home_tmo_s_from_pref(300), 300, "正常值原样用");
      checkEq(ecatcmd::home_tmo_s_from_pref(1), HMI_HOME_TMO_MIN_S, "太小 → 夹到下限");
      checkEq(ecatcmd::home_tmo_s_from_pref(999999999), HMI_HOME_TMO_MAX_S, "太大 → 夹到上限");
   }

   /* ---- 回零偏移 (2026-09-28; 2026-10-28 起负数也合法) ----------- */
   caseBegin("advprefs: 回零偏移 —— 0 与负数都是**合法值**, 不是「没记过」");
   {
      const Prefs p;
      checkEq(p.home_off_x, scan::kHomeOffUnset, "回零偏移X: 还没记过");
      checkEq(p.home_off_y, scan::kHomeOffUnset, "回零偏移Y: 还没记过");

      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));
      Prefs q;
      q.home_off_x = 0;          /* ★ 这一条是这一组的全部意义: 0 必须存得住也读得回 0 —— */
      q.home_off_y = -75000;     /* ★ 负数同理 (2026-10-28): 读成缺省就是一次静默的零点搬家 */
      prefsSave(ini, q);
      const Prefs b = prefsLoad(ini);
      checkEq(b.home_off_x, 0,      "存下的 0 读回来还是 0");
      checkEq(b.home_off_y, -75000, "存下的负偏移读回来还是负的");

      /* 老 ini (2026-10-28 之前) 里"没记过"写的就是 -1 —— 现在它是一个合法的
       * -1 pul 偏移, 必须原样往返。把它再当哨兵读成 75000 才是那个要防的 bug (§53) */
      q.home_off_x = -1;
      q.home_off_y = 75000;
      prefsSave(ini, q);
      const Prefs c = prefsLoad(ini);
      checkEq(c.home_off_x, -1,    "-1 原样往返 (不再是哨兵)");
      checkEq(c.home_off_y, 75000, "另一个轴原样往返 (正数路径没被改坏)");

      /* 文件不存在 / 旧 ini 没有这两个键 —— 都是哨兵 (交给 home_off_from_pref 落到 75000) */
      const Prefs fresh = prefsLoad(dir.filePath(QStringLiteral("scan2.ini")));
      checkEq(fresh.home_off_x, scan::kHomeOffUnset, "文件不存在 → 哨兵");
      checkEq(fresh.home_off_y, scan::kHomeOffUnset, "文件不存在 → 哨兵 (另一根)");
   }

   caseBegin("advprefs: 被手改坏的偏移 —— 哨兵落在 [MIN, MAX] 之外, 负数照用");
   {
      /* ★ 两处抄的同一个哨兵: 改一边不改另一边必须红 (scanprefs.h 不 include
       * ecatworker.h 是故意的, 所以那里只能存一份副本) */
      checkEq(HMI_HOME_OFF_UNSET, scan::kHomeOffUnset, "两个哨兵逐位相同");
      checkEq(ecatcmd::home_off_from_pref(HMI_HOME_OFF_UNSET), HMI_HOME_OFF_DEF,
              "哨兵 = 没记过 → 缺省");
      /* ★ 这几条与哨兵那条是**对着**的: 照 home_vel_from_pref 的 `<= 0` 抄的话,
       * 它们会变成 EXPECT 75000 —— 那正是要防的那个 bug */
      checkEq(ecatcmd::home_off_from_pref(0),       0,        "0 原样用 (落点即零点)");
      checkEq(ecatcmd::home_off_from_pref(-1),      -1,       "-1 是一个合法的负偏移");
      checkEq(ecatcmd::home_off_from_pref(-75000),  -75000,   "负偏移原样用 (零点在另一侧)");
      checkEq(ecatcmd::home_off_from_pref(75000),   75000,    "正常值原样用");
      checkEq(ecatcmd::home_off_from_pref(999999999),  HMI_HOME_OFF_MAX, "太大 → 夹到上限");
      checkEq(ecatcmd::home_off_from_pref(-999999999), HMI_HOME_OFF_MIN, "太小 → 夹到下限");
   }

   /* ---- 软件零点 (2026-09-29) ------------------------------------
    * 「零点跨程序重启」这一整套里**只有 ini 这一段测得到**: 种进工作线程、连接时那道
    * origin_keep_ok 闸、世代 +1, 三样都住在 ecatworker.cpp 里, 而 scan_selftest 不编那个
    * 文件 (见 CMakeLists)。所以下面钉的是"存进去的与读回来的是同一份", 以及**读不回来时
    * 绝不许编一份出来**。 */
   caseBegin("advprefs: 软件零点 —— 0 与负数都是**合法坐标**, 「有没有」只能由轴数说");
   {
      const Prefs p;
      checkEq(p.zero_naxis, 0, "缺省: 没记过");
      checkEq(p.zero_epoch, 0, "缺省: 第 0 代");

      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      Prefs q;
      q.zero_naxis    = 2;
      q.zero_origin[0] = 0;        /* ★ 这一条是这一组的全部意义: 0 是坐标, 不是"没记过" */
      q.zero_origin[1] = -75000;   /* ★ 负数也是坐标 (回零偏移 75000 的落点就读这个数) */
      q.zero_epoch     = 4;
      prefsSave(ini, q);

      const Prefs b = prefsLoad(ini);
      checkEq(b.zero_naxis, 2,         "轴数往返");
      checkEq(b.zero_origin[0], 0,     "★ 存下的 0 读回来还是 0");
      checkEq(b.zero_origin[1], -75000, "★ 负数原样往返");
      checkEq(b.zero_epoch, 4,         "世代往返");

      /* 从没记过 (文件不存在) 与"记过一份全 0 的"必须分得开 */
      const Prefs fresh = prefsLoad(dir.filePath(QStringLiteral("scan2.ini")));
      checkEq(fresh.zero_naxis, 0, "文件不存在 → 0 = 没记过 (什么都没有)");
   }

   /* ★ **这一条是"没连过就关窗"那条路的钉子**: 关窗时若手里没有一份可用的记录,
    * zero_naxis 是 0, 而 prefsSave 那时**一个键都不许写** —— 写一个 0 进去就是擦掉一个
    * 坐标系, 而那不该是关窗的副作用 (与"网卡清单还没到就别把记住的抹掉"同一条规矩)。 */
   caseBegin("advprefs: 软件零点 —— 没有记录时落盘不许把盘上那份擦掉");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      Prefs q;
      q.zero_naxis     = 2;
      q.zero_origin[0] = 111;
      q.zero_origin[1] = -75000;
      q.zero_epoch     = 7;
      prefsSave(ini, q);

      Prefs empty;                 /* zero_naxis 还是 0 —— 没连过、也没种过任何一份 */
      prefsSave(ini, empty);

      const Prefs c = prefsLoad(ini);
      checkEq(c.zero_naxis, 2,          "盘上那份**没被擦掉** (轴数还在)");
      checkEq(c.zero_origin[0], 111,    "值也还在");
      checkEq(c.zero_origin[1], -75000, "负值也还在");
      checkEq(c.zero_epoch, 7,          "世代也还在");
   }

   caseBegin("advprefs: 被手改坏的零点 —— 整份不采纳, 但世代照读");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      /* 一项不是整数字面量: 半份记录比没有更危险 —— 缺的那项会按 0 进来, 而 0 是合法坐标,
       * 于是一根轴悄悄跑到 6064h 的 0 点上, 屏幕上看不出任何异常 */
      QFile f(ini);
      check(f.open(QIODevice::WriteOnly | QIODevice::Text), "手写一份零点坏掉的 ini");
      f.write("[zero]\nnaxis=2\nepoch=5\norigin_1=abc\norigin_2=-75000\n");
      f.close();

      const Prefs p = prefsLoad(ini);
      checkEq(p.zero_naxis, 0, "一项不是整数字面量 → 整份都不采纳");
      checkEq(p.zero_origin[0], 0, "  没有半份记录被读进来");
      /* ★ 世代**独立**读: 它是计数器, 不是那份值的属性 —— 值读坏了不该让世代一起丢,
       * 丢了之后落盘那道"只许往前"的闸会让零点再也写不回来 (§39.3) */
      checkEq(p.zero_epoch, 5, "★ 但世代照读 (它与那份值分开判)");

      /* 轴数越界: 少写一项也走同一条路 (上面那个循环一项为假就整份不采纳) */
      QFile g(ini);
      check(g.open(QIODevice::WriteOnly | QIODevice::Text), "再写一份轴数越界的");
      g.write("[zero]\nnaxis=9\nepoch=1\norigin_1=0\n");
      g.close();
      const Prefs big = prefsLoad(ini);
      checkEq(big.zero_naxis, 0, "轴数 9 > EM_MAX_AXES → 不采纳");
      checkEq(big.zero_epoch, 1, "  世代照读");

      QFile h(ini);
      check(h.open(QIODevice::WriteOnly | QIODevice::Text), "再写一份轴数为负的");
      h.write("[zero]\nnaxis=-1\nepoch=2\norigin_1=0\n");
      h.close();
      const Prefs neg = prefsLoad(ini);
      checkEq(neg.zero_naxis, 0, "轴数 -1 → 不采纳");
      checkEq(neg.zero_epoch, 2, "  世代照读");

      /* 缺一项 (值写了两个轴数、却只有一项) 也是整份不采纳 —— 缺项时 value() 给空串 */
      QFile i2(ini);
      check(i2.open(QIODevice::WriteOnly | QIODevice::Text), "再写一份缺一项的");
      i2.write("[zero]\nnaxis=2\nepoch=3\norigin_1=0\n");
      i2.close();
      const Prefs miss = prefsLoad(ini);
      checkEq(miss.zero_naxis, 0, "缺 origin_2 → 整份不采纳");
      checkEq(miss.zero_epoch, 3, "  世代照读");
   }

   caseBegin("advprefs: 老 ini (没有 zero/*) —— 不迁移, 也不编一份零点出来");
   {
      QTemporaryDir dir;
      const QString ini = dir.filePath(QStringLiteral("scan.ini"));

      QFile f(ini);
      check(f.open(QIODevice::WriteOnly | QIODevice::Text), "手写一份只有老键的 ini");
      f.write("[scan]\narea_x_unit=12.5\n[ui]\nhome_off_x=75000\n");
      f.close();

      const Prefs p = prefsLoad(ini);
      checkEq(p.zero_naxis, 0, "缺 zero/naxis → 0 = 没记过 (工作线程那边什么都不种)");
      checkEq(p.zero_epoch, 0, "缺 zero/epoch → 0 = 第一代");
      checkEq(p.zero_origin[0], 0, "值那一格也不编");
      checkNear(p.params.area_x_unit, 12.5, "老键照旧读回来");
   }
}

/* ------------------------------------------------- 故障复位 (6040h bit7 上升沿) */

/* 这些判据全在 ecatcmd 里 (头文件, inline) —— 故意放在头文件: scan_selftest 不编
 * ecatworker.cpp, 逻辑写在 .cpp 里就等于永远验不到, 而下面第一条恰好是这个程序里最不能错
 * 的一行。 */
static void test_faultreset()
{
   using namespace ecatcmd;

   auto hasq = [](const QString &s, const char *w) {
      return s.contains(QString::fromUtf8(w));
   };

   /* 「该不该复位这根轴」= 全部安全性所在。em_fault_reset() 先写 6040h = 0x0000 (卸力) 打十帧,
    * 再抬 bit7 (上升沿触发, 不先压 0 构不成沿), 而它到末尾才报告"本来就没有故障" —— 对一根健康
    * 的保持轴做这件事会真的松开保持力矩, 竖直滑台会掉下来。这道闸必须在调用之前。 */
   caseBegin("faultreset: 只有「可信 + 有故障」才许碰");
   check(!axis_needs_reset(false, true,  true),  "invalid axis is skipped");
   check(!axis_needs_reset(false, false, true),  "invalid + unknown is skipped");
   check(!axis_needs_reset(true,  false, true),  "unknown (mirror_ok=false) is skipped, not guessed");
   check(!axis_needs_reset(true,  true,  false), "healthy axis is never written to");
   check(!axis_needs_reset(true,  false, false), "unknown + healthy is skipped");
   check( axis_needs_reset(true,  true,  true),  "trusted + faulted → reset");

   /* ---- 从一份遥测里挑出该复位的轴 ---- */
   caseBegin("faultreset: 挑轴 — 挑不到就一个字节都不写");
   {
      BusTelem t;
      t.naxis = 2;
      for (int i = 0; i < 2; i++)
      {
         t.ax[i].valid     = true;
         t.ax[i].mirror_ok = true;
      }

      int out[EM_MAX_AXES];

      /* 一根都没故障 —— 这是最要紧的一种情况: 返回 0 = 一个字节都不该写 */
      checkEq(pick_faulted_axes(t, out, EM_MAX_AXES), 0, "no fault → nothing to do");

      /* 两根都故障 */
      t.ax[0].fault = t.ax[1].fault = true;
      checkEq(pick_faulted_axes(t, out, EM_MAX_AXES), 2, "both faulted");
      checkEq(out[0], 0, "first is axis 0");
      checkEq(out[1], 1, "second is axis 1");

      /* 轴0 有故障、轴1 状态未知 —— **未知的跳过, 不猜**。猜错 = 对它卸力 */
      t.ax[1].fault     = true;
      t.ax[1].mirror_ok = false;
      checkEq(pick_faulted_axes(t, out, EM_MAX_AXES), 1, "an unknown axis is skipped");
      checkEq(out[0], 0, "and only the trusted one is left");

      /* 状态未知的轴线上一根都不碰 */
      t.ax[0].mirror_ok = false;
      checkEq(pick_faulted_axes(t, out, EM_MAX_AXES), 0, "all unknown → nothing");

      /* valid=false 同理 */
      t.ax[0].mirror_ok = true;
      t.ax[0].valid     = false;
      checkEq(pick_faulted_axes(t, out, EM_MAX_AXES), 0, "invalid → nothing");

      /* 没有轴 */
      BusTelem none;
      none.naxis = 0;
      checkEq(pick_faulted_axes(none, out, EM_MAX_AXES), 0, "no axes → nothing");

      /* out 装不下时**仍返回真实条数**: 调用方靠这个数决定该说什么 */
      t.ax[0].valid = true;
      t.ax[0].fault = t.ax[1].fault = true;
      t.ax[1].mirror_ok = true; t.ax[1].valid = true;
      checkEq(pick_faulted_axes(t, out, 1), 2, "max is respected but the count is honest");
      checkEq(out[0], 0, "and the first one is still reported");

      /* out = nullptr: 只要个数 */
      checkEq(pick_faulted_axes(t, nullptr, 0), 2, "count only");
   }

   /* ---- reset_gate 与 axis_needs_reset 必须**永远一致** ----
    * 现场那一次的错话就是从这里来的: 判据 (axis_needs_reset) 返回 false, 而解释那句话
    * 把它一律说成"没有轴报故障" (数据其实是陈旧的)。现在解释改用 reset_gate, 两者各走
    * 各的就会重演同一个错 —— 所以把"等价"钉死在这八种输入上。
    * 判据一个字节都不许放宽: RESET_DO 必须**恰好**等于 axis_needs_reset 为真的那一格。 */
   caseBegin("faultreset: reset_gate 三支与旧判据逐个输入等价 (解释那条路不许另立判据)");
   for (int b = 0; b < 8; b++)
   {
      const bool valid     = (b & 1) != 0;
      const bool mirror_ok = (b & 2) != 0;
      const bool fault     = (b & 4) != 0;

      const bool     do_   = axis_needs_reset(valid, mirror_ok, fault);
      const ResetGate g    = reset_gate(valid, mirror_ok, fault);

      checkEq(g == RESET_DO, do_, "RESET_DO 恰好就是 axis_needs_reset 为真的那一格");

      /* 「判不了」只能出现在"这根轴存在、而且它的 6041h 是陈旧值"这一格 ——
       * 不许把"没有这根轴"或"数据新鲜"也说成判不了 (那会把话说糊, 且与旧判据脱钩)。 */
      checkEq(g == RESET_UNKNOWN, valid && !mirror_ok && !do_,
              "RESET_UNKNOWN 只在「轴存在 + 帧陈旧 + 不该写」这一格");
   }

   /* 现场那两句的**关键字**. 判据对而话说错, 与判据错一样会把人支到错的地方。 */
   caseBegin("faultreset: 两句文案各说各的事 (陈旧值那一路不许说成「bit3 均为 0」)");
   {
      const QString unk = reset_unknown_text(QStringLiteral("轴X"));
      const QString nof = reset_nofault_text();

      check(hasq(unk, "轴X"),   "陈旧那一路要点名是哪根轴");
      check(hasq(unk, "陈旧"),  "并且把「6041h 是陈旧的」说出来 —— 这是它唯一的理由");
      check(hasq(unk, "一个字节都没写"), "并保证没写过驱动器");
      /* **这一条是本轮修复的核心**: 陈旧值不等于"没有故障", 两句话不许互相打脸 */
      check(!hasq(unk, "bit3"), "陈旧那一路不许说 bit3 (那个读数不可信, 说它就是冒充读数)");
      check(!hasq(unk, "无轴报故障"), "更不许说成「无轴报故障」");

      check(hasq(nof, "bit3"), "新鲜且无故障那一路才说 bit3");
      check(hasq(nof, "未写入驱动器"), "并保证没写过驱动器");
      check(hasq(nof, "卸力"), "并把「复位会先卸力」这个理由说出来");
      check(!hasq(nof, "陈旧"), "它不该说陈旧 (数据是新鲜的)");

      /* 两族措辞不许混: 陈旧那一路的处置是通讯 (B 家族), 不许指向驱动器参数 */
      check(!hasq(unk, "驱动器参数"), "(B) 不许借 (A) 的处置办法");

      /* 使能那条前置闸同理: 真因是通讯, 就必须**明说它与故障位/限位无关** —— 否则操作员
       * 还是会被上一版那句话支去查 6041h 与限位开关。 */
      const QString en = enable_stale_text(QStringLiteral("轴X、轴Y"));
      check(hasq(en, "轴X") && hasq(en, "轴Y"), "使能那条要点名出问题的轴");
      check(hasq(en, "陈旧"), "使能那条要说 6041h/6064h 是陈旧的");
      check(hasq(en, "无关"), "并**明说**与驱动器的故障位、限位无关");
      check(hasq(en, "拒绝使能"), "并说明拒绝了");
      check(!hasq(en, "限位状"), "不许再把人往「确认限位状态」上支");
   }
}

/* ------------------------------------------------- 三个限位开关 (60FDh) */

/* 撞限位的判定只有一处 (ecatcmd::limit_hit)。规则写成带参数的函数, 三条分支 (含反转那条) 在
 * 同一次构建里都跑得到 —— 否则"要改一个 #define 重编一次才能验另一条"。 */
static void test_limitsw()
{
   using namespace ecatcmd;

   const uint16_t LIM = EM_SW_INTLIMIT;

   caseBegin("limitsw: 今天的判定 = bit11 单独, 一个比特没变");
   check( limit_hit(LIM, false, false, false, false), "bit11 + nothing known → still hit");
   check( limit_hit(LIM, true,  false, false, false), "bit11 + both switches released → still hit");
   check( limit_hit(LIM, true,  true,  false, false), "bit11 + positive switch");
   check( limit_hit(LIM, true,  false, true,  false), "bit11 + negative switch");
   check(!limit_hit(0,   true,  true,  true,  false), "no bit11 → never a hit");
   check(!limit_hit(0,   false, false, false, false), "no bit11, nothing known");

   /* 「原点不算」在类型上就成立: limit_hit 的参数里没有原点那一位, 它不可能影响中止判定。
    * 故"只压住原点"长的就是 (pos=false, neg=false) 这一组。 */
   caseBegin("limitsw: 精判据 (开关关着的那条分支)");
   check(!limit_hit_rule(LIM, true,  false, false, LIMIT_RULE_REFINED),
         "bit11 + only the home switch pressed (pos/neg both released) → NOT a hit");
   check( limit_hit_rule(LIM, true,  true,  false, LIMIT_RULE_REFINED), "bit11 + positive switch → hit");
   check( limit_hit_rule(LIM, true,  false, true,  LIMIT_RULE_REFINED), "bit11 + negative switch → hit");
   check( limit_hit_rule(LIM, true,  true,  true,  LIMIT_RULE_REFINED), "bit11 + both → hit");
   /* **这一条是"不弱化"的保证**: 不知道 60FDh 就退回旧判据, 保护一点不减 */
   check( limit_hit_rule(LIM, false, false, false, LIMIT_RULE_REFINED),
         "bit11 + unknown 60FDh → falls back to bit11 alone");
   check(!limit_hit_rule(0,   true,  false, false, LIMIT_RULE_REFINED), "no bit11 → still no hit");

   /* ---- 第三条判据: 输入反转 (NPN) ----
    * 反转的语义是用开关的真实状态替掉驱动器的意见, bit11 必须整个退场 —— 故不复用 REFINED:
    * 哪天 2300h 改对而反转忘了关, bit11 变 0 会把 `bit11 && ...` 恒置为 false, 保护静悄悄地全没。 */
   caseBegin("limitsw: 反转那条判据 —— bit11 不参与, 保护压在开关上");
   check(!limit_hit_rule(LIM, true,  false, false, LIMIT_RULE_INVERT),
         "bit11 set but both switches released → NOT a hit (bit11 is stuck-1 here)");
   check( limit_hit_rule(LIM, true,  true,  false, LIMIT_RULE_INVERT),
         "inverted: positive switch pressed → hit");
   check( limit_hit_rule(LIM, true,  false, true,  LIMIT_RULE_INVERT),
         "inverted: negative switch pressed → hit");
   /* 反转开着时 bit11 不参与判据, 置不置起结果一样 */
   check( limit_hit_rule(0,   true,  true,  false, LIMIT_RULE_INVERT)
       == limit_hit_rule(LIM, true,  true,  false, LIMIT_RULE_INVERT),
         "inverted: bit11 makes no difference at all");
   /* 三条判据里只有这条把「未知」判成中止: bit11 不用了, 开关又读不到, 退无可退。 */
   check( limit_hit_rule(0,   false, false, false, LIMIT_RULE_INVERT),
         "inverted + unknown 60FDh → abort, because there is no judge left");

   caseBegin("limitsw: 哪个开关选哪条判据 —— 只此一处 (limit_rule_for)");
   checkEq((int)limit_rule_for(false),
           (int)(kRefineLimitWithDigIn != 0 ? LIMIT_RULE_REFINED : LIMIT_RULE_BIT11),
           "反转关着 → 由 kRefineLimitWithDigIn 那个编译期开关决定");
   checkEq((int)limit_rule_for(true), (int)LIMIT_RULE_INVERT,
           "反转开着 → 一定是 INVERT, 与那个编译期开关无关");
   /* 端到端那一条: 同一份输入, 反转一开一关必须得到**相反**的结论 —— 否则这个开关没接上 */
   check( limit_hit(LIM, true, false, false, false)
       && !limit_hit(LIM, true, false, false, true),
         "bit11 + switches released: hit without invert, NOT a hit with invert");

   caseBegin("limitsw: 现场诊断那句话不许把「不知道」说成「都没触发」");
   {
      const char *unk = limit_switch_text(false, false, false, false);
      check(std::strstr(unk, "无从得知") != nullptr,
            "unknown is reported as unknown, not as 'nothing pressed'", unk);
      /* 取反开着而读不到 60FDh: 比"不知道"还严重一层, 那句话得说出来 */
      const char *unk_inv = limit_switch_text(false, false, false, true);
      check(std::strstr(unk_inv, "取反") != nullptr,
            "unknown + invert is called out as one judge short", unk_inv);
      check(std::strcmp(unk, unk_inv) != 0, "…and it is not the same sentence");

      const char *none_p = limit_switch_text(true, false, false, false);
      check(std::strstr(none_p, "都没触发") != nullptr, "known + released says so", none_p);
      const char *pos = limit_switch_text(true, true, false, false);
      check(std::strstr(pos, "正限位") != nullptr, "positive limit is named", pos);
      const char *neg = limit_switch_text(true, false, true, false);
      check(std::strstr(neg, "负限位") != nullptr, "negative limit is named", neg);

      /* 反转开着时每一条都要说明"这是反相之后的值" —— 不然那个值没有来处 */
      check(std::strstr(limit_switch_text(true, true, false, true), "反相") != nullptr,
            "inverted: the value is labelled as post-inversion",
            limit_switch_text(true, true, false, true));
   }

   /* 真机那条: X0~X3 接 NPN 传感器而 2300h 按常开配, 两个限位输入常年读成"触发"、bit11 恒置起,
    * 而文案只说"先手动走离限位" —— 把人支去追一个不存在的限位。正负限位同时触发物理上不成立。
    * 成因与排查表按本轮决定移进 docs/scan_messages.md, 界面上只留"现在是什么状况";
    * 因此这里钉的是**状态句只说状态** (两侧都点名、不许夹带出路), 不再是"必须出现 2300h"。 */
   caseBegin("limitsw: 正负限位同时触发 = 不可能, 状态句只报状态");
   {
      const char *both = limit_switch_text(true, true, true, false);
      check(std::strstr(both, "同时") != nullptr, "it says the two are simultaneous", both);
      check(std::strstr(both, "正限位") != nullptr && std::strstr(both, "负限位") != nullptr,
            "both switches are named, so the sentence is not vague about which", both);
      /* 出路 (那句「请…」) 属于 advice 那一支, 不许渗进状态句 */
      check(std::strstr(both, "请") == nullptr,
            "the status sentence carries no course of action — that is the advice's job", both);

      const char *adv = limit_hit_advice(true, true, true, false, false);
      check(std::strstr(adv, "2300h") != nullptr, "the advice names 2300h too", adv);
      /* 这一句是这次要根治的东西: 不许再叫人去走离一个不存在的限位 */
      check(std::strstr(adv, "先手动把它走离") == nullptr,
            "and it does NOT tell the operator to walk off a limit that is not there", adv);
      /* 取反这个新出路也要点一下, 但必须连带说清它只治软件那一侧 */
      check(std::strstr(adv, "上位机侧取反") != nullptr, "the advice mentions the new way out",
            adv);
      check(std::strstr(adv, "只作用于本程序") != nullptr,
            "…and says plainly that it only fixes this side", adv);

      /* 真正的单边触发 —— 那句"移离限位"在**这一支**上仍然是对的 */
      const char *one = limit_hit_advice(true, true, false, false, false);
      check(std::strstr(one, "移离") != nullptr, "a real single limit still says walk off it",
            one);

      /* 三种情形的建议必须彼此不同 —— 同一条建议套在四种成因上就是原来那个毛病 */
      const char *a1 = limit_hit_advice(false, false, false, false, false);
      const char *a2 = limit_hit_advice(true, false, false, false, false);
      const char *a3 = limit_hit_advice(true, false, false, true, false);
      check(std::strcmp(a1, a2) != 0 && std::strcmp(a2, a3) != 0 && std::strcmp(a1, a3) != 0,
            "unknown / neither-pressed / home-only each get their own advice");
      check(std::strstr(a2, "607Dh") != nullptr, "neither pressed → look at the soft limits",
            a2);
      check(std::strstr(a3, "原点") != nullptr, "home only → says it is the home switch", a3);
   }

   /* ---- 反转开着时, 上面那几句的意思全变了, 必须是另外几句话 ----
    * dig_* 已是反相之后的值, 两路还同时为真与 2300h 无关 (极性错只会两边一起反相, 反相完就该
    * 松开), 所以那几句里不许再出现指向 2300h 的话。 */
   caseBegin("limitsw: 反转开着时「同时触发」换了个意思, 文案必须跟着换");
   {
      const char *t_off = limit_switch_text(true, true, true, false);
      const char *t_on  = limit_switch_text(true, true, true, true);
      check(std::strcmp(t_off, t_on) != 0, "same input, two different sentences");
      check(std::strstr(t_on, "2300h") == nullptr,
            "with invert on it must NOT send you to 2300h — polarity is already handled",
            t_on);
      check(std::strstr(t_on, "反相") != nullptr, "it says the values are post-inversion", t_on);

      const char *a_on = limit_hit_advice(true, true, true, false, true);
      check(std::strstr(a_on, "2300h") == nullptr,
            "nor does the advice: that lever is already pulled", a_on);
      check(std::strstr(a_on, "供电") != nullptr,
            "it points at wiring / sensor power instead", a_on);

      /* 反转开着时单边触发反而是可信的 —— 判定用的就是它, 措辞该更强 */
      const char *one_on  = limit_hit_advice(true, true, false, false, true);
      const char *one_off = limit_hit_advice(true, true, false, false, false);
      check(std::strcmp(one_on, one_off) != 0, "single limit: invert changes the wording");
      check(std::strstr(one_on, "可信") != nullptr,
            "with invert on the reading is stated as trustworthy, not as a guess", one_on);

      /* 反转开着而读不到 60FDh: 必然开不了扫描, 不是"可能有问题"。措辞里必须有那两条出路 */
      const char *u_on  = limit_hit_advice(false, false, false, false, true);
      const char *u_off = limit_hit_advice(false, false, false, false, false);
      check(std::strcmp(u_on, u_off) != 0, "unknown 60FDh: invert changes the advice");
      check(std::strstr(u_on, "无法启动") != nullptr,
            "with invert on, unknown 60FDh means the scan can never start", u_on);
      check(std::strstr(u_on, "关闭") != nullptr, "and one way out is to turn the invert off",
            u_on);

      /* 开场白也要跟着判据换: 反转开着时 limit_active 与 bit11 无关, 还说"bit11 置起"就是把人
       * 支去查一个决定不了任何事的位。钉的不是"不许出现这个词", 而是不许说它置起。 */
      const char *h_off = limit_hit_headline(false);
      const char *h_on  = limit_hit_headline(true);
      check(std::strstr(h_off, "bit11") != nullptr
            && std::strstr(h_off, "置起") != nullptr,
            "invert off: the headline says bit11 is set", h_off);
      check(std::strstr(h_on, "置起") == nullptr,
            "invert on: the headline must NOT claim bit11 is set — it is not the judge",
            h_on);

      /* 措辞必须落在信号上, 不能落到"撞上了"。ykd 手册 V2.4: 6041h bit11 = 「硬件限位信号有效时
       * 置 1」, 是那路信号此刻的电平, 不是已经发生的碰撞 (回零时它本来就该是 1)。 */
      check(std::strstr(h_off, "硬件限位信号有效") != nullptr,
            "the headline uses the manual's own wording for bit11", h_off);
      check(std::strstr(h_off, "撞") == nullptr,
            "and it does not say the axis crashed into a limit — bit11 is a level, "
            "not a collision", h_off);
      check(std::strstr(h_off, "驱动器认为") == nullptr,
            "…nor that the drive 'thinks' anything: nothing here is a verdict", h_off);
      check(std::strstr(h_on, "无关") != nullptr,
            "…and it answers the obvious question by saying bit11 is unrelated", h_on);
      check(std::strcmp(h_off, h_on) != 0, "two headlines, not one");
   }

   /* ---- 新灯不参与任何中止判据 ----
    * 只有原点开关压着时扫描必须一路跑到 Done。扫描区域本来就可能停在一个开关上, 用监视量去
    * 触发会白中止一趟一小时的活。 */
   caseBegin("limitsw: 只压住原点开关 → 扫描照跑, 一次都不中止");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();

      r.bus.setDig(1, /*home=*/true, /*pos=*/false, /*neg=*/false);
      r.bus.setDig(0, /*home=*/true, /*pos=*/false, /*neg=*/false);

      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_home.csv", &err), "start", err.toStdString());

      bool fired = false;
      QString what;
      QObject::connect(&r.ctrl, &ScanController::autoAborted,
                       [&](const QString &s) { fired = true; what = s; });

      check(r.runToIdle(120000), "runs to the end");
      check(!fired, "the home switch never aborts a scan", what.toStdString());
      checkEq(r.ctrl.completedPoints(), 25, "all 25 points collected");
      check(r.ctrl.state() == ScanController::State::Done, "Done, not Aborted");
   }

   /* ---- 反转打开之后, 扫描必须真的能开起来 ----
    * 现场原样: 2300h 配反了 —— 60FDh 说正负限位同时压着, bit11 恒为 1。钉三件事: 反转关着时
    * 拦得住; 拦的时候话里指向 2300h; 打开后放得行。少了第三条, 上面那些断言全过而功能没用。 */
   caseBegin("limitsw: NPN 那台机器 —— 反转打开后, bit11 恒置起也不再挡启扫");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();

      /* 驱动器原样: bit11 置起; 60FDh 原始读数说两个限位都压着 (高电平被当成触发) */
      r.bus.setLimit(0, true); r.bus.setDig(0, false, true, true);
      r.bus.setLimit(1, true); r.bus.setDig(1, false, true, true);

      QString err;
      check(!r.startScan(QDir::tempPath() + "/scan_npn_off.csv", &err),
            "反转关着 → 拒绝启扫 (拦得住, 这是对的)", err.toStdString());
      {
         const QByteArray eb = err.toUtf8();
         check(std::strstr(eb.constData(), "2300h") != nullptr,
               "拒绝的话里指向 2300h", err.toStdString());
      }

      /* 打开反转。setDig 要再叫一次: 它注入的是 60FDh 的原始读数, 而 setDiInvert 只重算
       * limit_active, 不会回头去翻已经摆好的那三位 (和 publish() 里"先读原始值、再统一反相"
       * 是同一个顺序)。 */
      r.bus.setDiInvert(true);
      r.bus.setDig(0, false, true, true);
      r.bus.setDig(1, false, true, true);

      err.clear();
      check(r.startScan(QDir::tempPath() + "/scan_npn_on.csv", &err),
            "反转打开 → 能启扫 (这才是这台机器要的)", err.toStdString());
   }

   /* ---- 旧判据没退化 ----
    * 60FDh 读不到的机器 (本机的常态: 生效的 1A00h 里没有它) 上, bit11 置起照样中止。这一条
    * 与上面那条是一对: 把原点排除掉, 不等于把保护削弱。 */
   caseBegin("limitsw: bit11 置起而 60FDh 未知 → 照样中止 (旧判据没退化)");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_noDig.csv", &err), "start", err.toStdString());

      bool fired = false;
      QString what;
      QObject::connect(&r.ctrl, &ScanController::autoAborted,
                       [&](const QString &s) { fired = true; what = s; });

      r.runUntil([&] { return r.ctrl.completedPoints() >= 1; });
      r.bus.setDigKnown(1, false);
      r.bus.setLimit(1, true);
      r.runUntil([&] { return r.ctrl.state() == ScanController::State::Aborted; }, 5000);

      check(fired, "still aborts");
      check(what.contains(QStringLiteral("bit11")), "names bit11", what.toStdString());
      check(what.contains(QStringLiteral("无从得知")),
            "and says the switch state is unknown instead of pretending it is known",
            what.toStdString());
   }

   /* ---- 文案与开关状态对得上 ----
    * 中止那行字是操作员事后唯一还能看到的东西 (面板灯早就过去了), 所以它必须说出到底是哪个
    * 开关压着。 */
   caseBegin("limitsw: 中止文案点名压住的那个开关");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      r.ctrl.rebuildPlan();
      QString err;
      check(r.startScan(QDir::tempPath() + "/scan_named.csv", &err), "start", err.toStdString());

      r.runUntil([&] { return r.ctrl.completedPoints() >= 1; });

      QString what;
      QObject::connect(&r.ctrl, &ScanController::autoAborted,
                       [&](const QString &s) { what = s; });

      r.bus.setDig(1, /*home=*/false, /*pos=*/false, /*neg=*/true);
      r.bus.setLimit(1, true);
      r.runUntil([&] { return r.ctrl.state() == ScanController::State::Aborted; }, 5000);

      check(what.contains(QStringLiteral("负限位")), "names the negative limit", what.toStdString());
   }
}

/* ---------------------------------------------------------------- 回零 (HM) */

/* 回零是唯一一个软件兜不住的动作: 一旦发起, 朝哪走、什么时候停、撞不撞开关, 全由驱动器按
 * 6098h 自己决定。所以这里钉的是发起之前那道闸与收尾之后那句话 (纯判据, 也是操作员唯一能
 * 依赖的东西); 真正的 em_home() 调用链要 em_bus_t 和网卡才能验。 */
static void test_homing()
{
   /* 本地小工具: 判"这句话里有这个词"。判据是**给人看的话**, 所以措辞也是被测的东西 */
   auto has = [](const char *p, const char *w) {
      return p != nullptr && std::string(p).find(w) != std::string::npos;
   };

   /* ---- 方向 ---------------------------------------------------- */
   caseBegin("回零: 正/反向 → 6098h（24 / 29）");
   {
      checkEq(ecatcmd::home_method_for(false), 24, "正向 = 方式 24");
      checkEq(ecatcmd::home_method_for(true),  29, "反向 = 方式 29");

      check(std::string(ecatcmd::home_dir_text(false)) == "正向", "正向的叫法");
      check(std::string(ecatcmd::home_dir_text(true))  == "反向", "反向的叫法");

      /* 范围守卫。上面两条只钉住"这个数没变", 钉不住"这个数是对的" —— 将来有人把
       * 29 打成 30 或者 4, 那两条照样过。35 是"以当前位置为机械原点", 它**不去找**,
       * 不是这两个按钮的意思 (见 docs/ykd2205pe_ci402.md 那张表) */
      for (int neg = 0; neg < 2; neg++)
      {
         const int m = ecatcmd::home_method_for(neg != 0);
         check(m >= 4 && m <= 30 && m != 35, "方式号落在手册的 HM 表里, 且不是 35");
      }
   }

   /* ---- 找限位: 方式号与白名单 ---------------------------------- */
   caseBegin("找限位: 正/负 → 6098h（18 / 17）, 以及四方式的白名单");
   {
      checkEq(ecatcmd::home_lim_method_for(false), 18, "正限位 = 方式 18");
      checkEq(ecatcmd::home_lim_method_for(true),  17, "负限位 = 方式 17");

      /* 找限位与找原点**必须是四个不同的数** —— 17/18 里任意一个与 24/29 撞上, 就是
       * "按找限位结果去找了原点开关", 而这个错误在界面上看不出来 (两边都叫"回零") */
      const int lim[2] = { ecatcmd::home_lim_method_for(false),
                           ecatcmd::home_lim_method_for(true) };
      for (int i = 0; i < 2; i++)
      {
         check(lim[i] != ecatcmd::home_method_for(false) &&
               lim[i] != ecatcmd::home_method_for(true),
               "找限位的方式号不与找原点的方式号重合");
      }
      check(lim[0] != lim[1], "正/负限位是两个不同的方式号");

      /* 白名单 = 恰好这四个。**多一个都不许** —— 白名单宽一格, 就是一个"没验过的
       * 回零方式能被发起"的口子, 而回零是软件唯一兜不住的动作 */
      check(ecatcmd::home_method_allowed(24), "24 放行");
      check(ecatcmd::home_method_allowed(29), "29 放行");
      check(ecatcmd::home_method_allowed(18), "18 放行");
      check(ecatcmd::home_method_allowed(17), "17 放行");
      check(!ecatcmd::home_method_allowed(35),
            "35 不放行 —— 它是「以当前位置为机械原点」, 根本不去找");
      check(!ecatcmd::home_method_allowed(0),  "0 不放行");
      check(!ecatcmd::home_method_allowed(19), "19 不放行");
      check(!ecatcmd::home_method_allowed(30), "30 不放行");

      /* 白名单与两个构造函数**对得上**: 这四个数必须正好是那两条函数能算出来的全集。
       * 否则会出现"界面给得出、worker 不认"或者反过来的死格 */
      int n_allowed = 0;
      for (int m = 0; m <= 40; m++)
         if (ecatcmd::home_method_allowed(m))
            n_allowed++;
      checkEq(n_allowed, 4, "0..40 里放行的恰好四个");

      check(ecatcmd::home_method_is_limit(17), "17 是找限位");
      check(ecatcmd::home_method_is_limit(18), "18 是找限位");
      check(!ecatcmd::home_method_is_limit(24), "24 不是找限位");
      check(!ecatcmd::home_method_is_limit(29), "29 不是找限位");
      check(!ecatcmd::home_method_is_limit(0),  "0 不是找限位");

      check(std::string(ecatcmd::home_method_short(18)) == "找正限位", "18 的叫法");
      check(std::string(ecatcmd::home_method_short(17)) == "找负限位", "17 的叫法");
      check(std::string(ecatcmd::home_method_short(24)) == "找原点",   "24 的叫法");
      check(std::string(ecatcmd::home_method_short(29)) == "找原点",   "29 的叫法");

      /* **动作**的名字与**开关**的名字是两样东西: "找正限位" / "正限位", 差一个"找"字。
       * 横幅要用后者 ("正限位信号此刻有效"), 而拿前者 .mid(1) 去切是看不见地依赖那个字的
       * 长度 —— 哪天动作名改成"回零到正限位", 切出来就成了"零到正限位"。 */
      check(std::string(ecatcmd::home_lim_switch_name(18)) == "正限位", "18 的开关名");
      check(std::string(ecatcmd::home_lim_switch_name(17)) == "负限位", "17 的开关名");
      check(std::string(ecatcmd::home_lim_switch_name(18)) !=
               std::string(ecatcmd::home_method_short(18)),
            "开关名与动作名不是同一个字符串");
   }

   /* ---- 找限位: 首段方向 (手册 V2.4 p46~p48 的 a)/b) 两条分支) ---- */
   caseBegin("找限位: 首段方向真值表（a) 没压着 / b) 已压着）");
   {
      /* 手册原文那四条:
       *   17 a) 反向高速 → 遇上升沿减速停止 → 正向低速 → 遇下降沿后停机
       *   17 b) 正向低速运行, 遇下降沿后停机
       *   18 a) 正向高速 → 遇上升沿减速停止 → 反向低速 → 遇下降沿后停机
       *   18 b) 反向低速运行, 遇下降沿后停机
       * **17 与 18 的首段方向是反的, 而 a) 与 b) 之间又各反一次** —— 这一格单独看
       * 任何一条都说得通, 只有摆成整张表才看得出哪条是错的。 */
      check(has(ecatcmd::home_method_first_dir(18, false), "正"), "18(a) 首段正向高速");
      check(has(ecatcmd::home_method_first_dir(18, true),  "反"), "18(b) 首段反向低速");
      check(has(ecatcmd::home_method_first_dir(17, false), "反"), "17(a) 首段反向高速");
      check(has(ecatcmd::home_method_first_dir(17, true),  "正"), "17(b) 首段正向低速");

      /* a) 与 b) 的方向**必须相反**: b) 的全部意义就是"从压着的开关上退开", 方向与
       * "朝它去"相反。哪天有人把 b) 也写成朝开关走, 那条路会一直顶着开关跑到超时 */
      check(std::string(ecatcmd::home_method_first_dir(18, false)) !=
               std::string(ecatcmd::home_method_first_dir(18, true)),
            "18 的 a) 与 b) 方向相反");
      check(std::string(ecatcmd::home_method_first_dir(17, false)) !=
               std::string(ecatcmd::home_method_first_dir(17, true)),
            "17 的 a) 与 b) 方向相反");

      /* 找原点这两条与 tgt_active 无关 (24/29 只有一条分支, 手册没给它写 b) ——
       * 原点开关在启动时压着不改变它的走法)。**挡住"顺手把 17/18 那套套到 24/29 上"** */
      check(std::string(ecatcmd::home_method_first_dir(24, false)) ==
            std::string(ecatcmd::home_method_first_dir(24, true)),
            "24 的方向不随「启动时压着」变");
      check(std::string(ecatcmd::home_method_first_dir(29, false)) ==
            std::string(ecatcmd::home_method_first_dir(29, true)),
            "29 的方向不随「启动时压着」变");

      /* 与老那两条对得上: 24 就是 home_dir_text(false), 29 就是 home_dir_text(true) */
      for (int neg = 0; neg < 2; neg++)
      {
         const int m = ecatcmd::home_method_for(neg != 0);
         check(std::string(ecatcmd::home_method_first_dir(m, false)) ==
               std::string(ecatcmd::home_dir_text(neg != 0)),
               "24/29 的首段方向与 home_dir_text 一致（不许出现两套说法）");
      }

      /* 四个方式**每个都得有名有姓**, 不许落到那个 "?" 兜底里 —— 兜底是给非法方式号的 */
      const int all[4] = { 24, 29, 18, 17 };
      for (int i = 0; i < 4; i++)
      {
         check(std::string(ecatcmd::home_method_first_dir(all[i], false)) != "?",
               "合法方式号都有首段方向");
         check(std::string(ecatcmd::home_method_first_dir(all[i], true)) != "?",
               "合法方式号都有首段方向（含 b) 那一格）");
      }
   }

   /* ---- 找限位: 目标/另一侧是哪两位 ----------------------------- */
   caseBegin("找限位: 目标开关 → 60FDh 的哪一位（只此一处）");
   {
      /* 这两条是"哪一位是目标"的唯一定义。允否、分支预告、横幅都读它, 所以它错了
       * 就是三处一起错, 而且**方向会正好反过来** */
      check(ecatcmd::home_lim_target_active(18, true, false),  "18 看正限位位");
      check(!ecatcmd::home_lim_target_active(18, false, true), "18 不看负限位位");
      check(ecatcmd::home_lim_target_active(17, false, true),  "17 看负限位位");
      check(!ecatcmd::home_lim_target_active(17, true, false), "17 不看正限位位");

      check(ecatcmd::home_lim_other_active(18, false, true),   "18 的另一侧是负限位");
      check(ecatcmd::home_lim_other_active(17, true, false),   "17 的另一侧是正限位");

      /* 上面四条是逐格举的例子, 容易被"恰好举到那两格"蒙过去。这一组把**两位的四种
       * 组合全走一遍**, 钉的是"哪一位进哪个角色"本身 —— 写反 (18 去看 dig_neg) 在单看
       * 一格时说得通 (都叫"限位位"), 只有三个组合一起看才认得出。 */
      for (int p = 0; p < 2; p++)
      {
         for (int n = 0; n < 2; n++)
         {
            const bool pos = (p != 0), neg = (n != 0);
            check(ecatcmd::home_lim_target_active(18, pos, neg) == pos,
                  "18 的目标就是正限位位本身");
            check(ecatcmd::home_lim_other_active(18, pos, neg) == neg,
                  "18 的另一侧就是负限位位本身");
            check(ecatcmd::home_lim_target_active(17, pos, neg) == neg,
                  "17 的目标就是负限位位本身");
            check(ecatcmd::home_lim_other_active(17, pos, neg) == pos,
                  "17 的另一侧就是正限位位本身");
         }
      }

      /* 两位**同时**压着 = 那道否决要拦的形状, 此时两者确实同时为真 —— 写死下来,
       * 免得哪天有人把"互斥"当成不变式, 顺手把这道否决的条件改成恒假 */
      check(ecatcmd::home_lim_target_active(18, true, true) &&
            ecatcmd::home_lim_other_active(18, true, true),
            "两位都压着时 18 的目标与另一侧同时为真（这正是被拦的那种形状）");

      /* 24/29 没有"目标限位" —— 它们的基准是原点开关 X0。这里是挡住"顺手也给它算一个" */
      check(!ecatcmd::home_lim_target_active(24, true, true), "24 没有目标限位");
      check(!ecatcmd::home_lim_other_active(24, true, true),  "24 没有另一侧限位");
   }

   /* ---- 找限位: 两道否决 ---------------------------------------- */
   caseBegin("找限位闸: 只否决「60FDh 读不到」与「两侧同时有效」");
   {
      check(ecatcmd::home_lim_refusal(true, false, false) == nullptr,
            "读得到 + 两侧都没压着 → 放行 (a) 分支)");
      check(ecatcmd::home_lim_refusal(true, true, false) == nullptr,
            "读得到 + 目标压着 → 放行 (b) 分支) —— b) 是正规做法, 不是要拦的情形");
      check(ecatcmd::home_lim_refusal(true, false, true) == nullptr,
            "读得到 + 另一侧压着 → 放行 (朝目标去正好是远离那一侧)");

      const char *r = ecatcmd::home_lim_refusal(false, false, false);
      check(r != nullptr, "60FDh 读不到 → 不放行");
      check(has(r, "60FDh"), "说清楚是 60FDh 的事");
      check(has(r, "TxPDO"), "指到「让 60FDh 进 TxPDO」这条路");
      check(has(r, "拒绝"), "必须有「拒绝」两个字 —— 界面横幅就是照它上红色的");

      r = ecatcmd::home_lim_refusal(true, true, true);
      check(r != nullptr, "两侧同时有效 → 不放行");
      check(has(r, "2300h"), "指到 2300h（极性配反是本机实测过的那个原因）");
      check(has(r, "同时"), "说清楚「同时」才是问题");
      check(has(r, "拒绝"), "必须有「拒绝」两个字");

      /* 读不到与两侧同时有效**是两句不同的话**。同一句话会让操作员去查错的东西:
       * 前者是"没打开一个勾", 后者是"接线/极性与读数不符" */
      check(std::string(ecatcmd::home_lim_refusal(false, false, false)) !=
               std::string(ecatcmd::home_lim_refusal(true, true, true)),
            "两道否决不是同一句话");

      /* 两条否决的文案都要点名「拒绝找限位」—— 让人一眼看出拦的是哪一个动作 */
      check(has(r, "拒绝找限位"), "否决文案点名「拒绝找限位」");
      check(has(ecatcmd::home_lim_refusal(false, false, false), "拒绝找限位"),
            "读不到那一条也点名「拒绝找限位」");
   }

   /* ---- 找限位: 发起前的分支预告 -------------------------------- */
   caseBegin("找限位预告: 说清这一趟走 a) 还是 b), 且方向与快慢都对得上");
   {
      /* 四句话两两不同 —— 四格必须可分辨。都在说"正在回零"就等于没说 */
      const char *txt[4] = {
         ecatcmd::home_lim_branch_text(18, false),
         ecatcmd::home_lim_branch_text(18, true),
         ecatcmd::home_lim_branch_text(17, false),
         ecatcmd::home_lim_branch_text(17, true),
      };
      for (int i = 0; i < 4; i++)
         for (int j = i + 1; j < 4; j++)
            check(std::string(txt[i]) != std::string(txt[j]), "四格预告两两不同");

      /* 逐格对手册: 方向 + 快慢 + 走哪条分支, 三样缺一不可 */
      check(has(txt[0], "a)") && has(txt[0], "正向高速"), "18(a): a) + 正向高速");
      check(has(txt[1], "b)") && has(txt[1], "反向低速"), "18(b): b) + 反向低速");
      check(has(txt[2], "a)") && has(txt[2], "反向高速"), "17(a): a) + 反向高速");
      check(has(txt[3], "b)") && has(txt[3], "正向低速"), "17(b): b) + 正向低速");

      /* 预告里的**方向与快慢分开说** —— 光说"反向"不够: b) 是"反向**低速**退开",
       * 而 a) 的第二段也是反向低速, 操作员要靠"低速"认出现在是退开那一段 */
      for (int i = 0; i < 4; i++)
      {
         check(has(txt[i], "高速") || has(txt[i], "低速"), "每格都写了快慢");
         check(has(txt[i], "释放点"),
               "每格都写明落点 = 开关的释放点 —— 那就是这趟结束之后坐标 0 的位置, "
               "不写清楚, 操作员会以为 0 在开关的中心上");
      }

      /* 预告的方向与真值表**同源**: 谁要是改了 home_method_first_dir 而没改文案,
       * 这一条会响。这是这组断言里最值钱的一条 —— 两处说法不一致比说错更难查 */
      const int ms[4] = { 18, 18, 17, 17 };
      const bool tas[4] = { false, true, false, true };
      for (int i = 0; i < 4; i++)
      {
         const std::string d = ecatcmd::home_method_first_dir(ms[i], tas[i]);
         check(std::string(txt[i]).find(d) != std::string::npos,
               "预告里的首段方向与 home_method_first_dir 一致");
      }

      /* 找原点那两格不走这条预告 (doHome 只对 17/18 调它), 但函数得是**全的** ——
       * 调用点写错时不许打出半句话 */
      check(has(ecatcmd::home_lim_branch_text(24, false), "找原点"),
            "24 落到兜底那句上, 而且不是半句话");
   }

   /* ---- 返回速度派生 -------------------------------------------- */
   caseBegin("回零: 6099h:02 = 6099h:01 / 4（下限 1）");
   {
      checkEq(ecatcmd::home_vel_slow(2000), 500, "2000 → 500");
      checkEq(ecatcmd::home_vel_slow(1000), 250, "1000 → 250");
      checkEq(ecatcmd::home_vel_slow(4),      1, "4 → 1");
      checkEq(ecatcmd::home_vel_slow(3),      1, "3 → 整除到 0, 由下限救回 1");
      checkEq(ecatcmd::home_vel_slow(0),      1, "0 → 1（写 0 是什么语义手册没写, 而"
                                                "「返回速度是 0」绝不该是它的意思）");

      /* 全域不变式, 比逐个例子管用: 返回速度永远 >= 1 (绝不许发 0 出去), 且 <= 找原点
       * 速度 (返回段是"慢慢回到那个点", 比找段还快没有道理) */
      bool inv = true;
      for (uint32_t v = 1; v <= 4000 && inv; v++)
      {
         const uint32_t s = ecatcmd::home_vel_slow(v);
         if (s < 1u || s > v)
            inv = false;
      }
      check(inv, "1..4000 全域: 1 <= 返回速度 <= 找原点速度");
   }

   /* ---- 夹取 ---------------------------------------------------- */
   caseBegin("回零: 速度夹取与输入框的上下限是同一个宏");
   {
      checkEq(ecatcmd::home_vel_clamp(0),         HMI_HOME_VEL_MIN, "0 → 下限");
      checkEq(ecatcmd::home_vel_clamp(99),        HMI_HOME_VEL_MIN, "99 → 下限");
      /* **比上限高一点点**, 不写一个具体的数 —— 上一个版本这里写的是 2001, 而 2001
       * 在上限从 2000 提到 100000 之后就成了一个**合法值**, 这条断言会从"验夹取"
       * 变成"验上限还是 2000"。夹取测的是边界关系, 不是某一个数 */
      checkEq(ecatcmd::home_vel_clamp((int32_t)HMI_HOME_VEL_MAX + 1), HMI_HOME_VEL_MAX,
              "MAX + 1 → 上限");
      checkEq(ecatcmd::home_vel_clamp(2147483647), HMI_HOME_VEL_MAX, "INT32_MAX → 上限");
      checkEq(ecatcmd::home_vel_clamp(HMI_HOME_VEL_DEF), HMI_HOME_VEL_DEF, "缺省值原样通过");

      /* 这一条锁的是"**界面上显示的数就是线上发的数**": 输入框的 range 与这道夹取读的
       * 是同一对宏。哪天有人只放宽一边 (比如把 range 开到 5000 好"跑快点"), 这条会响 */
      checkEq(ecatcmd::home_vel_clamp(HMI_HOME_VEL_MAX), HMI_HOME_VEL_MAX,
              "clamp(MAX) == MAX —— range 与夹取没有漂移");
      checkEq(ecatcmd::home_vel_clamp(HMI_HOME_VEL_MIN), HMI_HOME_VEL_MIN, "clamp(MIN) == MIN");

      /* 回零速度的头上**不许高于程序里别的运动** —— 「手动速度」+ 点画布本来就能以
       * HMI_VEL_MAX 朝同一个开关走, 回零比它快没有任何理由, 而慢是白慢 (见 §18) */
      check(HMI_HOME_VEL_MAX <= HMI_VEL_MAX, "回零速度的上限不超过 HMI_VEL_MAX");
      check(HMI_HOME_VEL_DEF >= HMI_HOME_VEL_MIN && HMI_HOME_VEL_DEF <= HMI_HOME_VEL_MAX,
            "缺省值落在上下限之内");
   }

   /* ---- 回零超时 (2026-09-22) ------------------------------------ */
   caseBegin("回零: 超时的夹取, 与那条产品决定的钉子");
   {
      /* 夹取测的是**边界关系**, 不是某一个数 (上面那条注解同样适用) */
      checkEq(ecatcmd::home_tmo_s_clamp(HMI_HOME_TMO_MIN_S - 1), HMI_HOME_TMO_MIN_S, "MIN-1 → 下限");
      checkEq(ecatcmd::home_tmo_s_clamp(0),                      HMI_HOME_TMO_MIN_S, "0 → 下限");
      checkEq(ecatcmd::home_tmo_s_clamp((int)HMI_HOME_TMO_MAX_S + 1), HMI_HOME_TMO_MAX_S,
              "MAX + 1 → 上限");
      checkEq(ecatcmd::home_tmo_s_clamp(2147483647), HMI_HOME_TMO_MAX_S, "INT32_MAX → 上限");

      /* "界面上显示的数就是线上发的数": spin box 的 setRange 与这道夹取读的是同一对宏 */
      checkEq(ecatcmd::home_tmo_s_clamp(HMI_HOME_TMO_MAX_S), HMI_HOME_TMO_MAX_S,
              "clamp(MAX) == MAX —— range 与夹取没有漂移");
      checkEq(ecatcmd::home_tmo_s_clamp(HMI_HOME_TMO_MIN_S), HMI_HOME_TMO_MIN_S, "clamp(MIN) == MIN");

      /* 产品决定: 缺省 120 秒。**这条唯一的作用就是让"缺省值被悄悄改掉"当场响** */
      checkEq(HMI_HOME_TMO_DEF_S, 120, "缺省回零超时 = 120 s (产品决定, 2026-09-22)");
      check(HMI_HOME_TMO_DEF_S >= HMI_HOME_TMO_MIN_S && HMI_HOME_TMO_DEF_S <= HMI_HOME_TMO_MAX_S,
            "缺省值落在上下限之内");
      /* doHome() 里那一次 * 1000 不许溢出: uint32 装得下 MAX_S 秒对应的毫秒数 */
      check((long long)HMI_HOME_TMO_MAX_S * 1000LL <= 2147483647LL,
            "MAX_S * 1000 装得进 int32");
   }

   /* ---- 回零偏移 (2026-09-28) ------------------------------------
    * 现场要的零点不在原点开关的落点上 (离落点 1.5 mm), 这个偏移让找原点收尾时把显示坐标 0
    * 放到落点正方向 off 个脉冲处。下面四组按"从外到里"排: 夹取 → 装不装得下 → 谁配得上它 →
    * 最后是那一步真正写进 m_origin/m_tgt 的算术。 */
   caseBegin("回零偏移: 夹取与输入框的上下限是同一个宏");
   {
      checkEq(ecatcmd::home_off_clamp(-1), -1, "-1 是合法值, 原样通过 (2026-10-28 起)");
      checkEq(ecatcmd::home_off_clamp(HMI_HOME_OFF_MIN - 1), HMI_HOME_OFF_MIN, "MIN - 1 → 下限");
      checkEq(ecatcmd::home_off_clamp(HMI_HOME_OFF_MIN), HMI_HOME_OFF_MIN, "MIN → 原样");
      checkEq(ecatcmd::home_off_clamp((int32_t)HMI_HOME_OFF_MAX + 1), HMI_HOME_OFF_MAX,
              "MAX + 1 → 上限");
      checkEq(ecatcmd::home_off_clamp(2147483647), HMI_HOME_OFF_MAX, "INT32_MAX → 上限");
      checkEq(ecatcmd::home_off_clamp(-2147483647 - 1), HMI_HOME_OFF_MIN, "INT32_MIN → 下限");
      checkEq(ecatcmd::home_off_clamp(0), 0, "0 是合法值, 原样通过");
      /* 上下限关于 0 对称: home_off_fits 判的是 |off|, 不对称的话"正方向装得下、
       * 负方向装不下"这种怪事就会出现在同一个绝对值上 */
      checkEq(HMI_HOME_OFF_MIN, -HMI_HOME_OFF_MAX, "上下限对称 (MIN == -MAX)");

      /* "界面上显示的数就是线上发的数": spin box 的 setRange 与这道夹取读的是同一组宏 */
      checkEq(ecatcmd::home_off_clamp(HMI_HOME_OFF_MAX), HMI_HOME_OFF_MAX,
              "clamp(MAX) == MAX —— range 与夹取没有漂移");
      checkEq(ecatcmd::home_off_clamp(HMI_HOME_OFF_MIN), HMI_HOME_OFF_MIN, "clamp(MIN) == MIN");

      /* 产品决定: 缺省 1.5 mm。**这条唯一的作用就是让"缺省被悄悄改掉"当场响** */
      checkEq(HMI_HOME_OFF_DEF, 75000, "缺省回零偏移 = 75000 pul (产品决定, 2026-09-28)");
      check(HMI_HOME_OFF_DEF >= HMI_HOME_OFF_MIN && HMI_HOME_OFF_DEF <= HMI_HOME_OFF_MAX,
            "缺省值落在上下限之内");
      /* 界面上限不许超过软量程缺省值: 超过它的数永远过不了 home_off_fits */
      check(HMI_HOME_OFF_MAX <= HMI_RANGE, "偏移上限不超过 HMI_RANGE");
   }

   caseBegin("回零偏移: 装不装得下当前量程 (与 origin_keep_ok 同一条界)");
   {
      check(ecatcmd::home_off_fits(75000, 800000),  "量程比偏移宽 → 装得下");
      check(ecatcmd::home_off_fits(75000, 75000),   "正好相等 → 装得下 (闭区间)");
      check(!ecatcmd::home_off_fits(75001, 75000),  "刚过一根脉冲 → 装不下");
      check(!ecatcmd::home_off_fits(75000, 0),      "量程未知 (0) → 不搬: 不知道就别赌");
      check(!ecatcmd::home_off_fits(75000, -1),     "量程是负的 → 不搬");
      /* 量程未知时**连 off = 0 也说装不下** —— 它不改变行为 (off = 0 那一档 eff 本来就是 0,
       * 压根不搬零点), 但它让这一条与 origin_keep_ok 是**同一条界**: `range > 0` 是两者的
       * 第一句。给它开一个 off == 0 的特例, 下面那条"判据焊在算法上"的断言就松了。 */
      check(!ecatcmd::home_off_fits(0, 0),          "量程未知 (0) 时连 off = 0 也说装不下");
      /* 2026-10-28 起负数也合法: 判的是 |off|, 与 origin_keep_ok 关心的 |pos - origin|
       * 是同一个量 (负偏移时 tgt = -off > 0, 落点读出 +|off|) */
      check(ecatcmd::home_off_fits(-75000, 800000), "负偏移: 量程更宽 → 装得下");
      check(ecatcmd::home_off_fits(-75000, 75000),  "负偏移: 正好相等 → 装得下 (闭区间)");
      check(!ecatcmd::home_off_fits(-75001, 75000), "负偏移: 刚过一根脉冲 → 装不下");
      check(ecatcmd::home_off_fits(-1, 800000),     "负偏移 -1 也照常判, 不再一律拒绝");

      /* ★ **判据与算法焊在一起**: 「装得下」必须恰好等于「收尾那一对数里的 tgt 在量程内」。
       * 两条判据各写一遍的话, 迟早有一条松一档 —— 而松的那一档 = 收尾时 tgt 被
       * interpolate() 夹掉 = 一次没人按过的运动。负偏移那一列同样在里面。 */
      bool welded = true;
      for (int32_t range : { 0, -1, 1, 75000, 800000 })
         for (int32_t off : { 0, 1, 75000, HMI_HOME_OFF_MAX, -1, -75000, HMI_HOME_OFF_MIN })
         {
            const int32_t tgt = ecatcmd::home_anchor(0, off).tgt;
            const bool in_range = (range > 0) && ((int64_t)tgt <= (int64_t)range)
                                  && ((int64_t)tgt >= -(int64_t)range);
            if (ecatcmd::home_off_fits(off, range) != in_range)
               welded = false;
         }
      check(welded, "home_off_fits == 「tgt 落在 ±range 内」 (全域)");
   }

   caseBegin("回零偏移: 哪一趟配得上一个非零的 eff");
   {
      /* 找原点 (24/29) + 量程够 → 原样生效 */
      const ecatcmd::HomeOff o = ecatcmd::home_off_decide(75000, false, 800000);
      checkEq(o.req, 75000, "req 记的是界面那个数");
      checkEq(o.eff, 75000, "找原点: 生效");
      checkEq(o.range, 800000, "range 也记下来 (结论句要说清为什么没生效)");
      check(!o.is_limit, "没被当成找限位");

      /* 找限位 (17/18) + 界面填了 75000 → 一律不搬, 但 req 留着 (结论句要说清这件事) */
      const ecatcmd::HomeOff l = ecatcmd::home_off_decide(75000, true, 800000);
      checkEq(l.eff, 0,      "找限位: 不叠加偏移");
      checkEq(l.req, 75000,  "但界面那个数留着 —— 结论句要说清这一趟没用它");
      check(l.is_limit,      "并且记得这一趟是找限位");

      /* 装不下 → eff = 0, req 留着 (结论句那一档就是靠这两个数分出来的) */
      const ecatcmd::HomeOff s = ecatcmd::home_off_decide(75000, false, 1600);
      checkEq(s.eff, 0,     "装不下: 这一趟不搬零点");
      checkEq(s.req, 75000, "req 留着");
      checkEq(s.range, 1600, "range 也留着 (结论句里的 ±1600 就是它)");

      /* 界面那个数本身越界 → 先夹 (夹取在 decide 里面, 调用方不必再夹一次) */
      checkEq(ecatcmd::home_off_decide(999999999, false, HMI_RANGE).eff, HMI_HOME_OFF_MAX,
              "界面给的数越界 → 先夹再用");
      checkEq(ecatcmd::home_off_decide(-999999999, false, HMI_RANGE).eff, HMI_HOME_OFF_MIN,
              "界面给的负数越界 → 夹到下限再用");

      /* 负偏移 (2026-10-28): 与正偏移走完全相同的三档, 唯一的不同是屏幕读数的符号 */
      const ecatcmd::HomeOff n = ecatcmd::home_off_decide(-75000, false, 800000);
      checkEq(n.req, -75000, "负偏移: req 原样记下");
      checkEq(n.eff, -75000, "负偏移: 找原点时生效 (零点在落点另一侧)");
      checkEq(ecatcmd::home_off_decide(-75000, true,  800000).eff, 0,
              "负偏移 + 找限位 → 同样不搬");
      checkEq(ecatcmd::home_off_decide(-75000, false, 74999).eff, 0,
              "负偏移装不下 → 这一趟不搬");
      checkEq(ecatcmd::home_off_decide(-75000, false, 75000).eff, -75000,
              "负偏移正好等于量程 → 装得下 (闭区间, 与正偏移同一条界)");

      /* 0 = 今天的行为: 三档里都该给出"什么都不搬" */
      checkEq(ecatcmd::home_off_decide(0, false, 800000).eff, 0, "0 → 不搬");
      checkEq(ecatcmd::home_off_decide(0, true,  800000).eff, 0, "0 + 找限位 → 不搬");
      checkEq(ecatcmd::home_off_decide(0, false, 0).eff,      0, "0 + 量程未知 → 不搬");
   }

   caseBegin("回零偏移: 落点重锚的不变式 origin + tgt == 落点");
   {
      /* ★ **这一组是"不许再有一次没人按过的移动"的唯一自动证据**。
       * 收尾那一步要同时写 m_origin 与 m_tgt: 只改 origin 而把 m_tgt 留成 0, 等于命令驱动器
       * 从 origin+0 走到落点 —— off 个脉冲的全速移动 (缺省 75000). */

      /* off == 0 时逐字退回改造前那两行 —— 现有那条逐字节钉死的结论句因此仍然成立 */
      const ecatcmd::HomeAnchor z = ecatcmd::home_anchor(123456, 0);
      checkEq(z.origin, 123456, "off = 0: origin = 落点 (与改造前一样)");
      checkEq(z.tgt,    0,      "off = 0: tgt = 0 (与改造前一样)");
      check(!z.degraded,        "off = 0 不是什么退档");

      const int32_t landings[] = { 0, 1, -1, 123456, -123456, 2147483000, -2147483000 };
      const int32_t offs[]     = { 0, 1, 75000, HMI_HOME_OFF_MAX,
                                   -1, -75000, HMI_HOME_OFF_MIN };

      bool inv = true, sign = true, read = true;
      for (int32_t L : landings)
         for (int32_t off : offs)
         {
            const ecatcmd::HomeAnchor a = ecatcmd::home_anchor(L, off);
            if (a.degraded)                       /* 溢出那一档单独在下面验 */
               continue;

            /* 物理目标一步不动 */
            if ((int64_t)a.origin + (int64_t)a.tgt != (int64_t)L)
               inv = false;
            /* 落点处屏幕读到的就是 -off (正偏移时读 -75000, 负偏移时读 +75000 —— 同一个式子) */
            if ((int64_t)L - (int64_t)a.origin != -(int64_t)off)
               read = false;
            /* tgt 就是 -off: 上面那条不变式一旦成立, 这一条把"搬错了方向"挡在外面 */
            if (a.tgt != -off)
               sign = false;
         }
      check(inv,  "全域: origin + tgt == 落点 (物理目标不动)");
      check(read, "全域: 落点处的显示坐标 == -off (屏幕读 -75000)");
      check(sign, "全域: tgt == -off");

      /* 溢出: 落点贴着 int32 边界时退回 off = 0 那一对, 并置 degraded
       * (有符号溢出是 UB; 而"离边界 21 亿个脉冲还能回零"这件事本就没有意义) */
      const ecatcmd::HomeAnchor ov = ecatcmd::home_anchor(2147483000, HMI_HOME_OFF_MAX);
      check(ov.degraded,         "贴边界 + 大偏移 → 认账 (degraded)");
      checkEq(ov.origin, 2147483000, "退回落点本身");
      checkEq(ov.tgt,    0,          "退回 tgt = 0 (不搬零点那一档)");
      check(!ecatcmd::home_anchor(2147483000, 0).degraded, "同一落点 + off = 0 → 不认账");
      check(!ecatcmd::home_anchor(-2147483000, HMI_HOME_OFF_MAX).degraded,
            "负边界 + 正偏移: 离得远, 不许误判");

      /* 2026-10-28 起负偏移也走这条路: 负边界那一侧现在是**向下**溢出 */
      const ecatcmd::HomeAnchor un = ecatcmd::home_anchor(-2147483000, HMI_HOME_OFF_MIN);
      check(un.degraded,             "负边界 + 负偏移 → 认账 (向下溢出)");
      checkEq(un.origin, -2147483000, "退回落点本身");
      checkEq(un.tgt,    0,           "退回 tgt = 0");
      /* 取负那一路的溢出: off == INT32_MIN 时 origin 还在界内, 但 tgt = +2147483648 越界 */
      check(ecatcmd::home_anchor(0, -2147483647 - 1).degraded,
            "off == INT32_MIN (量程外) → 取负溢出 → 退档, 不是 UB");
   }

   /* ---- 加减速 -------------------------------------------------- */
   caseBegin("回零: 609Ah 由速度派生 —— 斜坡时间 0.1 s, 加速度封顶");
   {
      /* 驱动器自己那一对实测值: 6099h:01 = 50000, 609Ah = 500000。这一条钉的是
       * "斜坡时间 = 0.1 秒"这个约定的源头 —— 它一变, 这行就该响 */
      checkEq(ecatcmd::home_accel_for(50000), HMI_HOME_ACC_MAX,
              "驱动器自己那一对 (50000 / 500000) 原样复现");

      /* 在 50000 及以下: 斜坡时间恒为 0.1 秒 (acc == v * 10)。
       * **这是这组测试里最要紧的一条** —— 没有它, 一个"加速度写死"的回归
       * (比如又改回 5000) 会让低速那几条断言照样全过 */
      bool ramp = true;
      for (uint32_t v = HMI_HOME_VEL_MIN; v <= HMI_HOME_ACC_MAX / 10u; v++)
         if (ecatcmd::home_accel_for(v) != v * 10u)
            ramp = false;
      check(ramp, "下限..50000 全域: 斜坡时间恒为 0.1 s (acc == v * 10)");

      /* 封顶: 一个很高的速度**不许**换来一个比机器自己配的还硬的加速度 */
      checkEq(ecatcmd::home_accel_for(50001), HMI_HOME_ACC_MAX, "刚过 50000 → 封顶");
      checkEq(ecatcmd::home_accel_for(HMI_HOME_VEL_MAX), HMI_HOME_ACC_MAX,
              "上限速度 → 还是封顶 (斜坡变长到 0.2 s, 而不是加速度翻倍)");
      /* 没有那个除法守卫的话 v * 10 会回绕, 于是"很大的速度"算出"很小的加速度" */
      checkEq(ecatcmd::home_accel_for(4294967295u), HMI_HOME_ACC_MAX,
              "UINT32_MAX → 封顶, 不回绕");

      bool mono = true, cap = true;
      for (uint32_t v = HMI_HOME_VEL_MIN; v <= HMI_HOME_VEL_MAX; v++)
      {
         if (ecatcmd::home_accel_for(v) > HMI_HOME_ACC_MAX)
            cap = false;
         if (v > HMI_HOME_VEL_MIN && ecatcmd::home_accel_for(v) < ecatcmd::home_accel_for(v - 1))
            mono = false;
      }
      check(cap,  "下限..上限 全域: 加速度不超过 HMI_HOME_ACC_MAX");
      check(mono, "下限..上限 全域: 加速度随速度单调不减");
   }

   /* ---- 闸 ------------------------------------------------------ */
   caseBegin("回零闸: 分支, 以及分支的顺序");
   {
      check(ecatcmd::home_refusal(true, true, true, false, false) == nullptr,
            "全清 → 放行 (nullptr)");

      check(has(ecatcmd::home_refusal(false, true, true, false, false), "总线"),
            "没连上 → 说总线");
      check(has(ecatcmd::home_refusal(false, true, true, true, false), "总线"),
            "没连上 + 有故障 → 还是先说总线: 那时连状态字都没有, 说故障是在猜");

      check(has(ecatcmd::home_refusal(true, false, true, false, false), "位置"),
            "一笔 6064h 都没取到 → 说位置未知");

      /* **顺序的要害**: 一个从没收到过的状态字里的 bit3 不是信息。这一条与
       * axis_needs_reset 编码的是同一条规矩 */
      const char *r = ecatcmd::home_refusal(true, true, false, true, false);
      check(has(r, "未知"), "丢帧 + 有故障 → 说「状态未知」");
      check(!has(r, "bit3"), "丢帧时不许拿一个没收到过的状态字里的 bit3 说事");

      r = ecatcmd::home_refusal(true, true, true, true, false);
      check(has(r, "bit3") && has(r, "故障复位"), "有故障 → 点名 bit3, 并指到「故障复位」");

      r = ecatcmd::home_refusal(true, true, true, false, true);
      check(has(r, "停止"), "还有轴在走 → 让人先按「停止」");
      /* 「为什么这算一条门槛」属于成因, 按本轮决定移进 docs/scan_messages.md。
       * 界面上只留"现在是什么状况 + 一句请…", 所以这里钉的是那句出路本身。 */
      check(has(r, "请"), "而且出路写成一句「请…」, 不再是解释");
   }

   /* ---- 收尾结局 ------------------------------------------------ */
   caseBegin("回零收尾: 结局由实测状态定, 不由返回码排列组合");
   {
      check(ecatcmd::home_end_state(false, false, true,  0) == ecatcmd::HOME_END_NEVER_STARTED,
            "没发起过就是没发起过");
      check(ecatcmd::home_end_state(false, true,  true, -1) == ecatcmd::HOME_END_NEVER_STARTED,
            "闸拦下时哪怕现场有故障, 也不是「这次回零把它搞坏了」");

      check(ecatcmd::home_end_state(true, true, false, 0) == ecatcmd::HOME_END_FAULTED,
            "bit3 还在 → 故障");
      /* 按 CiA402 这两条不该同时成立; 万一真同时读到, 该报的是**故障** —— 那才是要人
       * 动手的那一件事。反过来说成"保持中"就是漏掉一个真故障 */
      check(ecatcmd::home_end_state(true, true, true, 0) == ecatcmd::HOME_END_FAULTED,
            "故障与使能同时读到 → 报故障");

      check(ecatcmd::home_end_state(true, false, false, 0) == ecatcmd::HOME_END_STRANDED,
            "没使能也没故障 → 状态不明");
      /* 这一格是这道函数存在的**主要理由**: 轴可能确实带电, 但驱动器不按 CSP 解释
       * 607Ah, 而 interpolate() 每周期都在往 607Ah 里写 —— "带力矩停着"和
       * "带电但模式不对"是两件事, 说成 HOLDING 就是撒谎 */
      check(ecatcmd::home_end_state(true, false, true, -1) == ecatcmd::HOME_END_STRANDED,
            "已使能但没切回 CSP → 不能说 HOLDING");
      check(ecatcmd::home_end_state(true, false, false, -1) == ecatcmd::HOME_END_STRANDED,
            "两样都不成立");

      check(ecatcmd::home_end_state(true, false, true, 0) == ecatcmd::HOME_END_HOLDING,
            "已使能 + 已是 CSP → 保持中 (用户要的那一档)");
   }

   /* ---- 措辞 ---------------------------------------------------- */
   caseBegin("回零措辞: 每一种结局说的话都对得上");
   {
      check(has(ecatcmd::home_end_text(ecatcmd::HOME_END_STRANDED), "可能仍带电"),
            "STRANDED 必须把「可能仍带电」说出来");
      check(has(ecatcmd::home_end_text(ecatcmd::HOME_END_FAULTED), "故障复位"),
            "FAULTED 要指到「故障复位」 —— 而不是让人去拉总闸");
      check(!has(ecatcmd::home_end_text(ecatcmd::HOME_END_HOLDING), "可能仍带电"),
            "HOLDING 不许说带电不明: 那会让人白跑一趟动力电源");
      check(has(ecatcmd::home_end_text(ecatcmd::HOME_END_HOLDING), "保持"),
            "HOLDING 要明说「带保持力矩」 —— 用户就是照这句决定敢不敢松手");

      check(has(ecatcmd::home_cause_text(0), "到位"), "rc = 0 → 到位");
      check(has(ecatcmd::home_cause_text(1), "停止"), "rc = 1 点名「停止」");
      /* **被「停止」中止不是失败。** 那是人让它停的, 说成失败会让人去找一个不存在
       * 的毛病 (这条路径本来就是本功能的半个需求) */
      check(!has(ecatcmd::home_cause_text(1), "失败"), "被「停止」中止不许说成失败");
      /* 失败那一格混着至少五种原因 (方式越界 / 参数写不进 / 驱动器没接受 HM 模式 /
       * 等 bit12 超时 / bit3 或 bit13)。**它们是同一句话就必须告诉人上哪去分开** ——
       * 否则操作员只会照着"方向不对"反复换按钮, 而真正的原因是"驱动器压根没进 HM"。
       * 按本轮决定, 那五种原因各自的样子与处置进 docs/scan_messages.md, 界面上不再替人
       * 猜方向, 所以这里钉的是"必须把人指到控制台去分开", 不是"必须出现方向二字"。 */
      check(!has(ecatcmd::home_cause_text(-1), "硬顶"),
            "失败那句不再夹带行动建议 —— 出路只有「看控制台」这一条");
      check(has(ecatcmd::home_cause_text(-1), "控制台"),
            "失败那一格必须点明具体原因在控制台里 (五种原因在这里是同一句话)");
      check(has(ecatcmd::home_cause_text(-1), "6061h"),
            "失败那一格点名 6061h —— 「驱动器没接受 HM 模式」是它最常见的那个原因");
   }

   /* ---- 6061h (实际运行模式) 的说人话 ---------------------------- */
   caseBegin("6061h: 数字说成人话（含「没读过」与「读失败」两件不同的事）");
   {
      /* 手册 §3.7 / 6060h 那张表给出的全部取值 */
      check(std::string(ecatcmd::mode_text(0)) == "未定义",       "0 未定义");
      check(has(ecatcmd::mode_text(1), "PP"),                    "1 位置模式");
      check(has(ecatcmd::mode_text(3), "PV"),                    "3 速度模式");
      check(has(ecatcmd::mode_text(6), "HM"),                    "6 回原点 —— 回零那一刻要看到的");
      check(has(ecatcmd::mode_text(8), "CSP"),                   "8 循环同步位置 —— 收尾后要看到的");

      /* 两个负数**必须分开**: HMI_MODE_DISP_UNREAD 是"工作线程还没读过",
       * em_get_mode() 读失败时返回的 -1 是"读了但读不到"。界面上它们要是同一句话,
       * 一次掉线就会被看成一个从没读过 6061h 的轴。 */
      check(std::string(ecatcmd::mode_text(HMI_MODE_DISP_UNREAD)) == "还没读过",
            "没读过");
      check(has(ecatcmd::mode_text(-1), "读失败"), "读失败");
      check(std::string(ecatcmd::mode_text(-1)) !=
               std::string(ecatcmd::mode_text(HMI_MODE_DISP_UNREAD)),
            "「没读过」与「读失败」不能是同一句话");

      /* 手册之外的模式号照实说不认识。**猜一个名字比说不知道坏得多** ——
       * 2 在别的厂家是 VL (速度模式), 本驱动器手册里没有它。 */
      check(has(ecatcmd::mode_text(2), "手册"),  "2 不在手册里 → 不许猜");
      check(has(ecatcmd::mode_text(9), "手册"),  "9 不在手册里 → 不许猜");
      check(has(ecatcmd::mode_text(-3), "手册"), "-3 不在手册里 → 不许猜");
   }

   /* ---- 6061h 那个哨兵值本身 ------------------------------------ */
   caseBegin("6061h: 哨兵值不与任何合法模式号相撞");
   {
      check(HMI_MODE_DISP_UNREAD < 0, "哨兵是负数");
      check(HMI_MODE_DISP_UNREAD != -1,
            "哨兵不许是 -1 —— 那是 em_get_mode() 读失败的返回值");
      check(!has(ecatcmd::mode_text(HMI_MODE_DISP_UNREAD), "读失败"),
            "「没读过」不许说成「读失败」");
   }

   /* ---- 603Fh (驱动器故障码) ------------------------------------ */
   /* 上面那个 has 收 const char*, 而 603Fh 这几个 helper 返回 QString (要拼轴号与码) */
   auto hasq = [](const QString &s, const char *w) {
      return s.contains(QString::fromUtf8(w));
   };

   caseBegin("603Fh: 手册那张表逐条 (过流与过压处置办法不搭界, 认错一个就是白查半天)");
   {
      /* 表在 docs/ykd2205pe_ci402.md §报警与指示灯 (与 1003h 低 16 位同源)。
       * **逐条钉住**, 不许写成"非空即通过": 报错码是这台设备上唯一能分开这几种故障的东西。 */
      check(hasq(ecatcmd::fault_code_text(0x0000), "无错误"), "0000 无错误");
      check(hasq(ecatcmd::fault_code_text(0xFF01), "过流"),   "FF01 过流");
      check(hasq(ecatcmd::fault_code_text(0xFF02), "过压"),   "FF02 过压");
      check(hasq(ecatcmd::fault_code_text(0xFF03), "欠压"),   "FF03 欠压");
      check(hasq(ecatcmd::fault_code_text(0xFF04), "动力线"), "FF04 动力线报警");
      check(hasq(ecatcmd::fault_code_text(0xFF06), "通讯"),   "FF06 通讯报警");
      check(hasq(ecatcmd::fault_code_text(0xFF08), "传感器"), "FF08 传感器告警");

      /* 十六进制也要在: 操作员拿它去对驱动器面板, 而"过压"两个字对不了面板 */
      check(hasq(ecatcmd::fault_code_text(0xFF02), "FF02"), "码本身照实写出来");
      check(hasq(ecatcmd::fault_code_text(0x0000), "0000"), "0 要写成 0000, 不是 0");
      check(!hasq(ecatcmd::fault_code_text(0xFF02), "FF01"), "相邻的码不许抄串");

      /* 手册之外的码照实报十六进制。**猜一个名字比说不知道坏得多** */
      check(hasq(ecatcmd::fault_code_text(0x1234), "手册"), "1234 不在手册里 → 不许猜");
      check(hasq(ecatcmd::fault_code_text(0x1234), "1234"), "但码要照实写出来");

      /* 每一个手册里的码都要有一句"下一步查哪儿" —— 这张表少一条, 红横幅上就少半句,
       * 而那半句正是操作员唯一能照着做的东西 */
      const uint16_t known[7] = { 0x0000, 0xFF01, 0xFF02, 0xFF03, 0xFF04, 0xFF06, 0xFF08 };

      for (int k = 0; k < 7; k++)
         check(ecatcmd::fault_code_action(known[k]) != nullptr,
               "手册里的每个码都有处置办法");

      /* 反过来: 手册之外的码**不给**建议 —— 没有依据的建议比没有建议坏 */
      check(ecatcmd::fault_code_action(0x1234) == nullptr, "手册之外的码不编处置办法");
   }

   caseBegin("603Fh: 哨兵值 —— 「还没读到」「读不到」「0x0000 无错误」是三件事");
   {
      check(HMI_FAULT_CODE_UNREAD < 0, "哨兵是负数");
      check(HMI_FAULT_CODE_UNREAD != HMI_FAULT_CODE_FAIL, "两个哨兵不是一个值");
      check(HMI_FAULT_CODE_UNREAD != 0x0000 && HMI_FAULT_CODE_FAIL != 0x0000,
            "哨兵不许是 0 —— 0x0000 是「无错误」这个真实读数");

      const QString u = ecatcmd::fault_code_text(HMI_FAULT_CODE_UNREAD);
      const QString f = ecatcmd::fault_code_text(HMI_FAULT_CODE_FAIL);
      const QString z = ecatcmd::fault_code_text(0x0000);

      check(hasq(u, "还没读到"), "没读到的说法");
      check(hasq(f, "读不到"),   "读不到的说法");
      /* 与 6061h 那个坑同一个: 两句话要是一样, 一次掉线就会被看成一个从没读过 603Fh 的轴 */
      check(u != f,      "「还没读到」与「读不到」不能是同一句话");
      check(u != z && f != z, "「没读到」不许说成「无错误」");
      check(!hasq(f, "无错误"), "读不到不等于没故障 —— bit3 还立着");
   }

   caseBegin("603Fh: 拼进「轴X 603Fh = ……」之后仍然通顺");
   {
      /* 这几句是拼出来的: "轴X 603Fh = " + fault_code_text()。值那一段要是自带索引
       * (写成"正在读 603Fh…"), 整句就成了 "轴X 603Fh = 正在读 603Fh…" ——
       * 所以拼完那一句里 "603Fh" 只能出现一次。 */
      auto countOf = [](const QString &s) {
         int n = 0;
         for (int at = s.indexOf(QStringLiteral("603Fh")); at >= 0;
              at = s.indexOf(QStringLiteral("603Fh"), at + 1))
            n++;
         return n;
      };

      const int codes[3] = { 0xFF02, HMI_FAULT_CODE_UNREAD, HMI_FAULT_CODE_FAIL };

      for (int k = 0; k < 3; k++)
         checkEq(countOf(ecatcmd::fault_axis_text(0, codes[k])), 1,
                 "603Fh 在整句里只出现一次");

      check(hasq(ecatcmd::fault_axis_text(0, 0xFF02), "轴X"), "轴号说成人话");
      check(hasq(ecatcmd::fault_axis_text(1, 0xFF02), "轴Y"), "另一根也对");
   }

   caseBegin("603Fh: 横幅上每一根报故障的轴各自的码都要说到");
   {
      BusTelem t;
      t.connected = true;
      t.in_op     = true;
      t.naxis     = 2;
      for (int i = 0; i < 2; i++)
      {
         t.ax[i].valid     = true;
         t.ax[i].mirror_ok = true;
      }

      /* 没故障: 这一句不许自己编出个码来。**判据是"有没有十六进制码"而不是"提没提 603Fh"**:
       * 横幅的标题现在固定写着"6041h bit3 或 603Fh" (报警可能只有码、bit3 没立), 拿
       * 关键词当判据会把标题一起判掉 */
      check(ecatcmd::faulted_axes_text(t).isEmpty(), "没故障 → 不提码");
      check(!hasq(ecatcmd::fault_banner_text(t), "0x"), "没故障 → 横幅里一个码都不许有");
      check(!hasq(ecatcmd::fault_banner_text(t), "轴X"), "没故障 → 不提任何一根轴");

      /* 只有轴Y 报故障: 码只许说那一根 —— 说成两根会把操作员支到健康的那根上 */
      t.ax[1].fault      = true;
      t.ax[1].fault_code = 0xFF01;
      check(hasq(ecatcmd::faulted_axes_text(t), "轴Y"), "带上了轴Y");
      check(hasq(ecatcmd::faulted_axes_text(t), "过流"), "带上了码的意思");
      check(!hasq(ecatcmd::faulted_axes_text(t), "轴X"), "不许把没故障的轴X 也一起说");

      /* 码还没到 (UNREAD) 与读不到 (FAIL): 两拍都照实说, 都不许编 */
      t.ax[1].fault_code = HMI_FAULT_CODE_UNREAD;
      check(hasq(ecatcmd::fault_banner_text(t), "还没读到"), "第一拍: 照实说还没读到");
      t.ax[1].fault_code = HMI_FAULT_CODE_FAIL;
      check(hasq(ecatcmd::fault_banner_text(t), "读不到"), "读不到也照实说");

      t.ax[1].fault_code = 0xFF01;

      const QString b = ecatcmd::fault_banner_text(t);
      check(hasq(b, "6041h bit3"), "横幅说清是哪个位");
      check(hasq(b, "0xFF01"),    "横幅给出码");
      check(hasq(b, "过流"),      "横幅给出码的意思");
      check(hasq(b, "机械"),      "横幅给出下一步查哪儿 —— 处置办法随码走");

      /* 两根一起报: 各自的码都要在, 不能只留后一根 (那正是"故障码"这件事最容易被写丢的地方) */
      t.ax[0].fault      = true;
      t.ax[0].fault_code = 0xFF03;

      const QString both = ecatcmd::faulted_axes_text(t);
      check(hasq(both, "轴X") && hasq(both, "轴Y"), "两根都在");
      check(hasq(both, "欠压") && hasq(both, "过流"), "两根各自的码都在");
   }

   /* ---- 控制器那道闸 -------------------------------------------- */
   caseBegin("回零中不起扫 (armRun), 回零结束立刻能起扫");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());
      QString err;

      r.bus.setHoming(true);
      check(!r.startScan(QDir::tempPath() + "/hm1.csv", &err), "回零中 → 拒绝起扫");
      check(err.contains(QStringLiteral("回零")), "理由说的是回零", err.toStdString());

      /* 这道闸是"等一下", 不是"这份数据坏了" —— 回零做完必须马上能接着扫。
       * 只会拒绝的闸跟没写一样 (同 preflight 那条的规矩) */
      r.bus.setHoming(false);
      check(r.startScan(QDir::tempPath() + "/hm2.csv", &err), "回零结束 → 放行",
            err.toStdString());
      r.ctrl.abort(QString());
   }

   /* ==================================================== 两轴并行回零 (docs/scan_sweep.md §33)
    *
    * 这些判据全是 `ecatcmd::` 里的纯函数 —— **这一节是 §33 唯一能被自动验证的部分**。
    * 会话本身 (serviceHoming / 逐周期步进 / 收尾阶梯) 不在这里, 也不在任何自检里:
    * scan_selftest 既不编 ecatworker.cpp 也不编 motor_api/, 那部分只有真机能验 (§33.7)。
    *
    * S3a 写完时这些函数**还没有调用方** —— 断言先立起来, 接线在 S3b。 */

   /* ---- 步进结局说人话 ------------------------------------------ */
   caseBegin("两轴回零: 八个结局八句话, 两两不同");
   {
      const int codes[8] = { EM_HM_ATTAINED, EM_HM_ABORTED, EM_HM_PEER, EM_HM_FAULT,
                             EM_HM_HM_ERROR, EM_HM_TIMEOUT, EM_HM_NO_FRAMES, EM_HM_SETUP };

      for (int i = 0; i < 8; i++)
      {
         const char *a = ecatcmd::home_step_rc_text(codes[i]);
         check(a != nullptr && a[0] != '\0', "每一档都得有话",
               "code=" + std::to_string(codes[i]));

         for (int j = i + 1; j < 8; j++)
         {
            const char *b = ecatcmd::home_step_rc_text(codes[j]);
            check(std::strcmp(a, b) != 0, "两两不同 —— 屏幕上分不出的两档等于没有这一档",
                  std::to_string(codes[i]) + " vs " + std::to_string(codes[j]));
         }
      }

      /* 这两句**刻意不许互换**: 一个是"上位机不知道驱动器怎么了", 一个是"知道, 它就是没
       * 及时到位"。写反了等于把"去查总线"和"去调参数"指反。 */
      check(has(ecatcmd::home_step_rc_text(EM_HM_NO_FRAMES), "未知"),
            "一笔完整 6041h 都没取到 → 必须说「状态未知」");
      check(!has(ecatcmd::home_step_rc_text(EM_HM_TIMEOUT), "未知"),
            "超时那一档期间取到过完整帧 → 状态是已知的, 不许说「未知」");

      checkEq(ecatcmd::home_step_rc_legacy(EM_HM_ATTAINED), 0, "到位 → 0");
      checkEq(ecatcmd::home_step_rc_legacy(EM_HM_ABORTED),  1, "被停止 → 1");
      checkEq(ecatcmd::home_step_rc_legacy(EM_HM_PEER),     1, "被带停 → 1 (不算失败)");
      checkEq(ecatcmd::home_step_rc_legacy(EM_HM_FAULT),   -1, "故障 → 负");
      checkEq(ecatcmd::home_step_rc_legacy(EM_HM_TIMEOUT), -1, "超时 → 负");
   }

   /* ---- 批级结局 + 元凶 ------------------------------------------ */
   caseBegin("两轴回零: 一半成功自成一档, 而且要点名到元凶");
   {
      const unsigned both = 0x3u;
      int            rc[2] = { 0, 0 };

      rc[0] = EM_HM_ATTAINED; rc[1] = EM_HM_ATTAINED;
      checkEq(ecatcmd::home_batch_end(rc, both), ecatcmd::HOME_BATCH_SUCCESS, "都到位 → 成功");
      checkEq(ecatcmd::home_batch_blame(rc, both), -1, "都到位 → 没有元凶");

      /* **本组最要紧的一条**: 一根到位一根没到位, 不许并进"成功" */
      rc[0] = EM_HM_ATTAINED; rc[1] = EM_HM_FAULT;
      checkEq(ecatcmd::home_batch_end(rc, both), ecatcmd::HOME_BATCH_PARTIAL,
              "一根到位一根故障 → PARTIAL 自成一档 (说成成功就是把一半失败藏起来)");
      checkEq(ecatcmd::home_batch_blame(rc, both), 1, "被点名的是故障那一根");

      /* PEER 的定义就是"被别人带停的", 它不背锅 */
      rc[0] = EM_HM_ATTAINED; rc[1] = EM_HM_PEER;
      checkEq(ecatcmd::home_batch_end(rc, both), ecatcmd::HOME_BATCH_PARTIAL,
              "到位 + 被带停 → 也是 PARTIAL");
      checkEq(ecatcmd::home_batch_blame(rc, both), 0,
              "被带停的那根不背锅 → 元凶是没出事的那根");

      rc[0] = EM_HM_FAULT; rc[1] = EM_HM_PEER;
      checkEq(ecatcmd::home_batch_blame(rc, both), 0,
              "故障优先于被带停 → 元凶是故障那根");

      /* 操作员自己按的「停止」不是任何一根的错 */
      rc[0] = EM_HM_ABORTED; rc[1] = EM_HM_ABORTED;
      checkEq(ecatcmd::home_batch_end(rc, both), ecatcmd::HOME_BATCH_STOPPED,
              "都被停止 → 自成一档, 不叫失败");
      checkEq(ecatcmd::home_batch_blame(rc, both), -1, "被停止不算谁的错");

      rc[0] = EM_HM_ABORTED; rc[1] = EM_HM_FAULT;
      checkEq(ecatcmd::home_batch_blame(rc, both), 1, "被停止的那根不背锅");

      rc[0] = EM_HM_TIMEOUT; rc[1] = EM_HM_FAULT;
      checkEq(ecatcmd::home_batch_end(rc, both), ecatcmd::HOME_BATCH_FAILED, "都没到位 → 失败");
      checkEq(ecatcmd::home_batch_blame(rc, both), 0, "两根都失败 → 报第一根");

      rc[0] = EM_HM_ATTAINED; rc[1] = EM_HM_ATTAINED;
      checkEq(ecatcmd::home_batch_end(rc, 0u), ecatcmd::HOME_BATCH_NONE, "掩码里没有轴");
      checkEq(ecatcmd::home_batch_blame(rc, 0u), -1, "掩码里没有轴 → 没有元凶");
   }

   /* ---- 批级起手闸: 一根不动 ------------------------------------ */
   caseBegin("两轴回零闸: 一根不合格就整体不动, 而且**两根都点名**");
   {
      const unsigned both  = 0x3u;
      bool           mok[2] = { true, true };
      bool           flt[2] = { false, false };

      ecatcmd::HomeGate g = ecatcmd::home_batch_refusal(true, true, false, both, mok, flt);
      check(g.reason == nullptr, "全清 → 放行");
      checkEq(g.ok_mask, both, "放行的是全部两根");
      checkEq(g.bad_mask, 0u, "没有不合格的轴");

      /* 总线级那三道**必须与 home_refusal 说的是同一份字** —— 复制一份字符串就是给它们
       * 开了第二个不设防的副本, 而这几句被上面那组断言钉着 */
      g = ecatcmd::home_batch_refusal(false, true, false, both, mok, flt);
      checkEq(g.ok_mask, 0u, "没连上 → 整体不动");
      check(g.reason != nullptr &&
               std::strcmp(g.reason, ecatcmd::home_refusal(false, true, true, false, false)) == 0,
            "没连上那句与 home_refusal 逐字相同");

      g = ecatcmd::home_batch_refusal(true, false, false, both, mok, flt);
      checkEq(g.ok_mask, 0u, "位置未知 → 整体不动");
      check(g.reason != nullptr &&
               std::strcmp(g.reason, ecatcmd::home_refusal(true, false, true, false, false)) == 0,
            "位置未知那句与 home_refusal 逐字相同");

      g = ecatcmd::home_batch_refusal(true, true, true, both, mok, flt);
      checkEq(g.ok_mask, 0u, "还有轴在走 → 整体不动");
      check(g.reason != nullptr &&
               std::strcmp(g.reason, ecatcmd::home_refusal(true, true, true, false, true)) == 0,
            "「还有轴在走」那句与 home_refusal 逐字相同");

      /* 一根故障一根健康 */
      flt[1] = true;
      g = ecatcmd::home_batch_refusal(true, true, false, both, mok, flt);
      checkEq(g.ok_mask, 0u, "一根不合格 → 整体不动 (用户选的语义)");
      checkEq(g.bad_mask, 2u, "点名的是故障那一根 (轴Y), 不是第一根");
      check(g.reason != nullptr &&
               std::strcmp(g.reason, ecatcmd::home_refusal(true, true, true, true, false)) == 0,
            "逐轴那一句与 home_refusal 逐字相同");

      /* **两根都不合格 → 两根都被点名**: 只说第一根, 操作员修完再撞一次才轮到第二根 */
      flt[0] = true;
      g = ecatcmd::home_batch_refusal(true, true, false, both, mok, flt);
      checkEq(g.bad_mask, both, "两根都不合格 → 两根都被点名");

      /* 逐轴那两道也要守住 home_refusal 的**内部顺序**: 一个从没收到过的状态字里的
       * bit3 不是信息 (同上面「回零闸: 分支, 以及分支的顺序」那一组) */
      {
         bool mok2[2] = { false, true };
         flt[0] = true; flt[1] = false;
         g = ecatcmd::home_batch_refusal(true, true, false, both, mok2, flt);
         check(g.reason != nullptr && has(g.reason, "未知"),
               "丢帧 + 有故障 → 说「状态未知」");
         check(g.reason != nullptr && !has(g.reason, "bit3"),
               "丢帧时不许拿一个没收到过的状态字里的 bit3 说事");
         checkEq(g.bad_mask, 1u, "不合格的是丢帧那一根");
      }

      /* 掩码外的轴不合格, 不该拦住这一趟 */
      flt[0] = false; flt[1] = true;
      g = ecatcmd::home_batch_refusal(true, true, false, 0x1u, mok, flt);
      checkEq(g.ok_mask, 0x1u, "掩码外那根不合格, 不拦这一趟");
      check(g.reason == nullptr, "而且不报它");

      g = ecatcmd::home_batch_refusal(true, true, false, 0u, mok, flt);
      checkEq(g.ok_mask, 0u, "空掩码 → 一根都不放行");
      check(g.reason != nullptr, "空掩码也要给一句话, 不能静默返回");
   }

   /* ---- 横幅 ---------------------------------------------------- */
   caseBegin("两轴回零横幅: 单轴逐字不变, 两轴两根都点名");
   {
      ecatcmd::HomeBannerIn b[2];

      b[0].axis = 0; b[0].method = EM_HOME_MODE_ORIGIN_POS;
      const QString s1 = ecatcmd::home_batch_banner(b, 1);
      check(s1 == QStringLiteral("轴X 正在回零 (方式 24, 先向正向高速寻找), 按「停止」可立即中止。"),
            "n == 1 (找原点) 与 scanwindow 里改造前那一句逐字相同", s1.toStdString());

      b[0].method    = EM_HOME_MODE_LIMIT_POS;
      b[0].dig_known = true; b[0].dig_pos = true; b[0].dig_neg = false;
      const QString s2 = ecatcmd::home_batch_banner(b, 1);
      check(s2 == QStringLiteral(
               "轴X 正在找正限位 (方式 18), 按「停止」可立即中止。 [正限位信号有效]"),
            "n == 1 (找限位 + 目标已触发) 逐字相同 (含那两个方括号后缀)", s2.toStdString());

      b[0].dig_pos = false;
      const QString s3 = ecatcmd::home_batch_banner(b, 1);
      check(s3 == QStringLiteral("轴X 正在找正限位 (方式 18), 按「停止」可立即中止。"),
            "n == 1 (找限位 + 未触发) 逐字相同", s3.toStdString());

      /* 两轴 */
      b[0].axis = 0; b[0].method = EM_HOME_MODE_ORIGIN_POS; b[0].dig_known = false;
      b[1].axis = 1; b[1].method = EM_HOME_MODE_ORIGIN_POS;
      const QString s4 = ecatcmd::home_batch_banner(b, 2);
      check(hasq(s4, "轴X") && hasq(s4, "轴Y"),
            "两轴: **两根轴名都在** (两根同时动而横幅只说一根是最不该出的错)");
      check(hasq(s4, "24"), "两轴同方式 → 方式号在");
      check(hasq(s4, "按「停止」可立即中止"), "两轴: 那句出路还在");
      check(s4.size() <= 40, "两轴横幅不超 40 字 (CLAUDE.md §1.4 横幅上限)",
            s4.toStdString());

      b[1].method = EM_HOME_MODE_LIMIT_NEG;
      const QString s5 = ecatcmd::home_batch_banner(b, 2);
      check(hasq(s5, "24") && hasq(s5, "17"), "两轴方式不同 → 两个方式号都在");
      check(hasq(s5, "轴X") && hasq(s5, "轴Y"), "两轴方式不同 → 两根轴名也都在");
      check(hasq(s5, "按「停止」可立即中止"), "那一句出路仍在");
      check(s5.size() <= 40, "方式不同时也不超 40 字", s5.toStdString());

      check(ecatcmd::home_batch_banner(b, 0).isEmpty(), "零根 → 空串, 不报一句空横幅");

      check(has(ecatcmd::home_stop_hint_text(2), "两根"),
            "「停止」那句在两根时必须说两根");
      check(!has(ecatcmd::home_stop_hint_text(2), "6040h"),
            "而且不许把「撤掉 6040h bit4」那类机制写进屏幕 (那是成因, 见 CLAUDE.md §1.5)");
   }

   /* ---- 结论句 -------------------------------------------------- */
   caseBegin("两轴回零结论: n == 1 时逐字不变");
   {
      ecatcmd::HomeReport r;
      r.axis       = 0;
      r.method     = EM_HOME_MODE_ORIGIN_POS;
      r.rc_home    = 0;
      r.end        = ecatcmd::HOME_END_HOLDING;
      r.rc_disable = 0; r.rc_mode = 0; r.rc_enable = 0;
      r.mode_disp  = EM_MODE_CSP;
      r.vel_fast   = 50000; r.vel_slow = 12500; r.acc = 500000;
      r.tmo_s      = 120;

      /* **这一整句是从改造前的 doHome() 里抄下来的** —— 逐字相同是"重构没改行为"
       * 唯一能自动验证的证据 (§33.8)。这个字面量就是基准, 改它等于改判据。 */
      const QString want = QStringLiteral(
         "轴X 正向找原点 (方式 24): 到位 (rc = 0)。\n"
         "已切回 CSP 并保持使能, 停在落点带保持力矩 (显示坐标已把这里定为 0)"
         " [6061h = 8 (CSP 位置同步)]"
         " [6099h:01 = 50000, :02 = 12500 pul/s, 609Ah = 500000, 上限 120 s]");

      const QString got = ecatcmd::home_batch_note(&r, 1);
      check(got == want, "n == 1 的整句与改造前逐字相同", got.toStdString());

      /* 没到位那一路要带上收尾那三个返回码 —— 那是"收尾做到哪一步"的唯一显示器 */
      r.end = ecatcmd::HOME_END_STRANDED;
      r.rc_disable = 0; r.rc_mode = 0; r.rc_enable = -1;
      const QString got2 = ecatcmd::home_batch_note(&r, 1);
      check(hasq(got2, "[收尾: 失能 0 / 切 CSP 0 / 使能 -1]"),
            "没停在保持力矩 → 收尾那三个返回码必须写出来", got2.toStdString());
      check(!hasq(got2, "显示坐标已把这里定为 0"),
            "而「已把这里定为 0」只属于 HOLDING 那一档", got2.toStdString());

      /* 两根: 每根一行, 内容各是各的 */
      ecatcmd::HomeReport two[2];
      two[0] = r;
      two[0].axis = 0; two[0].method = EM_HOME_MODE_ORIGIN_POS; two[0].rc_home = 0;
      two[0].end = ecatcmd::HOME_END_HOLDING;
      two[1] = two[0];
      two[1].axis = 1; two[1].method = EM_HOME_MODE_LIMIT_NEG;
      two[1].rc_home = -1; two[1].end = ecatcmd::HOME_END_FAULTED;

      const QString bothn = ecatcmd::home_batch_note(two, 2);
      check(hasq(bothn, "轴X") && hasq(bothn, "轴Y"), "两根各自的结论都在");
      check(hasq(bothn, "正向找原点") && hasq(bothn, "找负限位"),
            "两根的动作名各是各的 (找原点要补方向, 找限位自带宽窄)");
      /* 每根那一句**自己就占两行** (上面那个 `\n` 是改造前就有的: 前半句是结局, 后半句是
       * 收尾状态), 所以两根 = 2 × 2 行 = 3 个换行。**不是 2** —— 这里要钉的是"两根之间没
       * 挤在一起", 用 3 而不是"大于 1"是因为多一个换行就是格式改了, 也该有人看见。 */
      check(bothn.count(QChar('\n')) == 3, "两根各占两行, 中间没有挤在一起",
            std::to_string(bothn.count(QChar('\n'))));
   }

   /* ---- 回零偏移那一句 (2026-09-28) ------------------------------ */
   caseBegin("回零偏移: 结论句尾巴那一个方括号的四档");
   {
      /* 上一条整句里的 `want` 一字未动 —— 它的 r.off 是缺省的 {0,0,0,false}, 走的正是
       * 下面第 1 档。★ 下面每一条都与它对着: 那一档**逐字**是改造前那一句, 而四档
       * 判断的顺序 (is_limit 排在 req 前面) 是靠第 4 条钉住的 */
      const char *today = " (显示坐标已把这里定为 0)";

      /* 1. 偏移 0 (req == eff == 0) → 今天那一句 */
      check(ecatcmd::home_off_clause(ecatcmd::HomeOff()) == QString::fromUtf8(today),
            "偏移 0 → 与改造前逐字相同");

      /* 2. 生效: 屏幕上要能读出"零点在落点的正方向多少个脉冲处" */
      ecatcmd::HomeOff on;
      on.req = on.eff = 75000; on.range = 800000;
      const QString c2 = ecatcmd::home_off_clause(on);
      check(hasq(c2, "显示坐标 0 在落点正方向 75000 pul 处"), "生效那一档报出偏移量");
      check(!hasq(c2, "已把这里定为 0"), "而且不许与「已把这里定为 0」同时出现 (互斥)");
      check(!hasq(c2, "未生效"), "也不许说未生效");

      /* 2b. 负偏移 (2026-10-28): 方向词取「负」, 数值取绝对值 —— 屏幕上不许出现
       * 「正方向 -75000 pul」这种自相矛盾的句子 */
      ecatcmd::HomeOff neg;
      neg.req = neg.eff = -75000; neg.range = 800000;
      const QString c2n = ecatcmd::home_off_clause(neg);
      check(hasq(c2n, "显示坐标 0 在落点负方向 75000 pul 处"),
            "负偏移: 方向词与数值分开写", c2n.toStdString());
      check(!hasq(c2n, "-75000"), "而且数值里不带负号 (负号已经在方向词上)");

      /* 装不下那一档照旧报**界面那个数**, 负号留着 —— 操作员要能对着框里的数找 */
      ecatcmd::HomeOff no2;
      no2.req = -75000; no2.eff = 0; no2.range = 1600;
      check(hasq(ecatcmd::home_off_clause(no2), "回零偏移 -75000 pul 未生效"),
            "负偏移装不下: 报的数与框里看到的一致 (带负号)");

      /* 3. 装不下: 现象 + 当时量程 (操作员要能一眼看出该去改哪个数) */
      ecatcmd::HomeOff no;
      no.req = 75000; no.eff = 0; no.range = 1600;
      const QString c3 = ecatcmd::home_off_clause(no);
      check(hasq(c3, "回零偏移 75000 pul 未生效"), "装不下那一档要说未生效并报出那个数");
      check(hasq(c3, "±1600 pul"), "并把当时的量程报出来");
      check(!hasq(c3, "已把这里定为 0"), "这一档不搬零点, 但话要说「未生效」而不是含糊过去");

      /* 4. ★ 找限位 + 界面填了 75000: req 非 0 而 eff 为 0, **顺序反了会误报「未生效」**。
       * 这一趟本来就不叠加偏移, 而它的零点确实在释放点上 —— 所以必须仍是今天那一句。 */
      ecatcmd::HomeOff lim;
      lim.req = 75000; lim.eff = 0; lim.range = 800000; lim.is_limit = true;
      check(ecatcmd::home_off_clause(lim) == QString::fromUtf8(today),
            "找限位 + 界面填了偏移 → 仍是「已把这里定为 0」(顺序: is_limit 在 req 前面)");

      /* 5. 非 HOLDING 的整句里那一句一句都不许出现 —— 那是 home_axis_note 的位置决定的 */
      ecatcmd::HomeReport rs;
      rs.axis = 0; rs.method = EM_HOME_MODE_ORIGIN_POS; rs.rc_home = 1;
      rs.end = ecatcmd::HOME_END_STRANDED;
      rs.mode_disp = EM_MODE_CSP;
      rs.off.eff = rs.off.req = 75000; rs.off.range = 800000;
      check(!hasq(ecatcmd::home_axis_note(rs), "落点正方向"),
            "没停在保持力矩 → 偏移那一句不出现 (它只属于 HOLDING 档)");
   }

   /* ---- 可能仍带电 --------------------------------------------- */
   caseBegin("两轴回零收尾: 任一根 STRANDED 就要动动力电源告警");
   {
      const unsigned both = 0x3u;
      ecatcmd::HomeEnd e[2] = { ecatcmd::HOME_END_HOLDING, ecatcmd::HOME_END_HOLDING };

      check(!ecatcmd::home_batch_maybe_live(e, both), "两根都停在保持力矩 → 不动告警");

      e[1] = ecatcmd::HOME_END_STRANDED;
      check(ecatcmd::home_batch_maybe_live(e, both), "任一根 STRANDED → 动告警");
      check(!ecatcmd::home_batch_maybe_live(e, 0x1u), "掩码外那一根不算");

      e[0] = ecatcmd::HOME_END_FAULTED; e[1] = ecatcmd::HOME_END_HOLDING;
      check(!ecatcmd::home_batch_maybe_live(e, both),
            "故障那根停在未使能 → 不是 STRANDED, 不动告警 (它有自己的那条出路)");
   }

   /* ---- 批结论那一句 -------------------------------------------- */
   caseBegin("两轴回零批结论: 每一根都念一遍, 并点出元凶");
   {
      const unsigned both = 0x3u;
      int            rc[2] = { 0, 0 };

      /* **单轴那一趟不许有这一句** —— n <= 1 → 空串。这条是"改造前后单轴逐字节一致"的
       * 一部分: 多一句就算改了行为 (§33.7 第 7 条)。 */
      rc[0] = EM_HM_ATTAINED;
      check(ecatcmd::home_batch_summary(rc, 0x1u).isEmpty(), "单轴 → 不发这一句");
      check(ecatcmd::home_batch_summary(rc, 0u).isEmpty(), "一根都没有 → 不发这一句");

      /* 到位 + 未到位: 两根的名字与各自的结局词都要在, 元凶要点名 */
      rc[0] = EM_HM_ATTAINED; rc[1] = EM_HM_FAULT;
      {
         const QString s = ecatcmd::home_batch_summary(rc, both);
         check(hasq(s, "轴X") && hasq(s, "轴Y"), "两根轴名都在");
         check(hasq(s, "到位") && hasq(s, "未到位"), "两根各自的结局都在");
         check(hasq(s, "请查 轴Y"), "点名的出路指向出问题的那一根");
         check(!hasq(s, "请查 轴X"), "没出问题的那一根不被点名");
         /* 横幅那一档的上限是 40 字, 这一句是"现象 + 出路"那一档 (50 字) */
         check(s.length() <= 50, "长度在上限内", std::to_string(s.length()));
      }

      /* 元凶是**没出事的那根**时, 出路必须跟着换人 (PEER 不背锅这条要在屏幕上兑现) */
      rc[0] = EM_HM_ATTAINED; rc[1] = EM_HM_PEER;
      {
         const QString s = ecatcmd::home_batch_summary(rc, both);
         check(hasq(s, "请查 轴X"), "被带停的那根不背锅 → 出路指向另一根");
         check(!hasq(s, "请查 轴Y"), "被带停的那根不被点名");
      }

      /* 都到位 / 都被停止: **不点元凶** —— 那两个情形里没有人出错, 点名等于凭空怪罪一根好轴 */
      rc[0] = EM_HM_ATTAINED; rc[1] = EM_HM_ATTAINED;
      {
         const QString s = ecatcmd::home_batch_summary(rc, both);
         check(!hasq(s, "请查"), "都到位 → 不提「请查」");
         check(hasq(s, "轴X 到位, 轴Y 到位"), "都到位 → 两根都念一遍");
      }

      rc[0] = EM_HM_ABORTED; rc[1] = EM_HM_ABORTED;
      {
         const QString s = ecatcmd::home_batch_summary(rc, both);
         check(!hasq(s, "请查"), "都被停止 → 不提「请查」");
         check(hasq(s, "已停止"), "都被停止 → 说的是「已停止」, 不是「未到位」");
         check(!hasq(s, "未到位"), "被停止不许说成未到位 (那会让人去查一个不存在的故障)");
      }

      /* 三个结果词两两不同 —— 屏幕上分不出的两档等于没有这一档 */
      const std::string w_ok   = ecatcmd::home_step_result_text(EM_HM_ATTAINED);
      const std::string w_stop = ecatcmd::home_step_result_text(EM_HM_ABORTED);
      const std::string w_bad  = ecatcmd::home_step_result_text(EM_HM_FAULT);

      check(w_ok != w_stop && w_stop != w_bad && w_ok != w_bad,
            "三个词两两不同 (屏幕上分不出的两档等于没有这一档)");

      /* 「未到位」那一格必须**收得住**剩下所有的码 —— 少一个就漏出一个没名字的结局 */
      const int all_bad[] = { EM_HM_PEER, EM_HM_HM_ERROR, EM_HM_TIMEOUT,
                              EM_HM_NO_FRAMES, EM_HM_SETUP, EM_HM_RUNNING };
      for (size_t k = 0; k < sizeof(all_bad) / sizeof(all_bad[0]); k++)
         check(ecatcmd::home_step_result_text(all_bad[k]) == w_bad,
               "除「到位」「已停止」之外的每一个码都是「未到位」",
               std::string("rc = ") + std::to_string(all_bad[k]));
   }

   /* ---- PEER 那根在结论句里说真话 -------------------------------- */
   caseBegin("两轴回零结论: 被带停的那根不许说成「操作员按了停止」");
   {
      /* rc_home 那张三值表把 EM_HM_PEER 与 EM_HM_ABORTED **挤在同一格** (都是 1),
       * 只说得出「被「停止」中止」—— 而"没人按过停止"与"操作员按了停止"要人做的事完全
       * 不同 (一个是查驱动器, 一个是重新发起)。step_rc 就是为了分开这一格才存在的:
       * serviceHoming 里那条"被拉停"的话在**收尾之前**, 而收尾会把它覆盖掉, 所以只在
       * 控制台上说不够, 结论句自己必须说对。 */
      ecatcmd::HomeReport r;
      r.axis = 1;
      r.method = 24;
      r.rc_home = ecatcmd::home_step_rc_legacy(EM_HM_PEER);
      r.end = ecatcmd::HOME_END_HOLDING;

      checkEq(r.rc_home, 1, "PEER 在老那张三值表里确实是 1 (所以光看它分不出来)");

      r.step_rc = EM_HM_ABORTED;
      check(hasq(ecatcmd::home_axis_note(r), "被「停止」中止"),
            "真的是被停止 → 照旧说被「停止」中止");

      r.step_rc = EM_HM_PEER;
      check(hasq(ecatcmd::home_axis_note(r), "被另一根轴带停"),
            "被对侧带停 → 说被另一根轴带停");
      check(!hasq(ecatcmd::home_axis_note(r), "被「停止」中止"),
            "被对侧带停 → **不许**说成操作员按了停止");

      /* 措辞必须与 home_step_rc_text 那一档**同一份** —— 同一件事在屏幕上只许有一种说法 */
      check(ecatcmd::home_step_result_text(EM_HM_ABORTED) == std::string("已停止"),
            "批结论那一档的词仍是「已停止」 (它说的是操作员按的)");
   }

   /* ---- 拒绝理由前面那个点名 ------------------------------------ */
   caseBegin("两轴回零点名: 单轴逐字不变, 两轴两个名字都在");
   {
      /* 单轴这一条**必须逐字等于**改造前 `axis_label(axis)` 那一个串 —— 拒绝理由那句是
       * "%1 回零未发起, 驱动器未写入。%2", 换了名字就等于换了屏幕上的字 */
      check(ecatcmd::home_axis_prefix(0x1u) == QStringLiteral("轴X"),
            "单轴 (X) → 与 fromUtf8(axis_label(0)) 逐字相同");
      check(ecatcmd::home_axis_prefix(0x2u) == QStringLiteral("轴Y"), "单轴 (Y) → 逐字相同");
      check(ecatcmd::home_axis_prefix(0x3u) == QStringLiteral("轴X 轴Y"),
            "两轴 → 两个名字都在, 中间一个空格 (不写「与」: 后面紧跟「回零未发起」)");
      check(ecatcmd::home_axis_prefix(0u).isEmpty(), "空掩码 → 空串");

      /* 总线级那几道不指向任何一根 (bad_mask = 0), 这时调用方退回用 mask —— 于是
       * 单轴那条路的名字与改造前一致 (见 startHoming 里那一段) */
      check(ecatcmd::home_axis_prefix(0u != 0 ? 0u : 0x1u) == QStringLiteral("轴X"),
            "bad_mask 为 0 时退回 mask → 单轴仍是「轴X」");
   }

   /* ---- FakeBus 的两轴回零注入 ---------------------------------- */
   caseBegin("两轴回零注入: 会话旗标与逐轴旗标一次置齐");
   {
      Rig r;
      r.ctrl.setParams(Rig::smallParams());

      r.bus.setHoming(0, 24);
      BusTelem t = r.bus.telemetry();
      check(t.homing, "逐轴那条路也会置上会话旗标");
      check(t.ax[0].homing, "轴X 在回零");
      checkEq(t.ax[0].homing_method, 24, "轴X 的方式号");
      check(!t.ax[1].homing, "轴Y 没被连坐");

      /* 两根: 调两次。**会话旗标只有一个来源** —— 真机上它是 m_homing / m_homing_mask,
       * 所以这里也不给"置出一半"的机会 */
      r.bus.setHoming(1, 29);
      t = r.bus.telemetry();
      check(t.homing && t.ax[0].homing && t.ax[1].homing, "两根都在回零");
      checkEq(t.ax[1].homing_method, 29, "轴Y 的方式号");
      checkEq(t.ax[0].homing_method, 24, "轴X 的方式号没被后一次覆盖");
   }

   /* ---- 「停止」打断了起手: 谁都不许被点名 ------------------------ */
   caseBegin("两轴回零被停止打断: 全部记「已停止」, 不点任何一根的名");
   {
      /* 起手两段之间按下「停止」是**够得着**的: 第二根的 em_home_start 会看见那个请求并
       * 返回 1, 而这时第一根已经举着 bit4 在找原点了。
       *
       * 这正是 `startHoming` 里那条 `if (rc == 1)` 单独成一支的理由 —— 若把"已启动的那几根"
       * 记成 EM_HM_PEER, 批结论就会**点错人**: `home_batch_blame()` 的兜底前提是"非 PEER 的
       * 那一根出了事", 而这里非 PEER 的那一根正是被停止请求拦住的那一根, 它没出事。 */
      const unsigned both = 0x3u;
      int            rc[2] = { EM_HM_ABORTED, EM_HM_ABORTED };

      checkEq(ecatcmd::home_batch_end(rc, both), ecatcmd::HOME_BATCH_STOPPED,
              "全部记「已停止」→ 自成一档, 不叫失败");
      checkEq(ecatcmd::home_batch_blame(rc, both), -1, "没有元凶");

      const QString s = ecatcmd::home_batch_summary(rc, both);
      check(!hasq(s, "请查"), "不提「请查」—— 操作员按的停止不是任何一根的故障");
      check(hasq(s, "轴X 已停止") && hasq(s, "轴Y 已停止"), "两根都说「已停止」");

      /* 反面: 真把它记成 PEER 会点错人 —— 这一条钉的正是"不许那么记" */
      rc[0] = EM_HM_ABORTED; rc[1] = EM_HM_PEER;
      checkEq(ecatcmd::home_batch_blame(rc, both), 0,
              "若记成 PEER, 兜底就会去点名**被停止拦住的那一根** —— 所以 startHoming 不许那么记");
   }
}

/* ------------------------------------------------- 测量原点宽度 (2026-09-28) */

/* 这一族全是纯判据 (`ecatcmd::span_*`), 住在 ecatworker.h 里。**会话那一半只有真机能验**
 * —— 每圈步进、60FDh 采样、转段时 mask 的重臂、teardown 的清理全在 ecatworker.cpp 里, 而
 * scan_selftest 既不编那个文件也不编 motor_api。这里钉的是: 子态怎么迁移、每圈走多远、
 * 失败先报哪一条、以及每一句话的字 (含"不许说触发/未触发"那条与"不许两个星号"那条)。 */
static void test_span()
{
   auto hasq = [](const QString &s, const char *w) {
      return s.contains(QString::fromUtf8(w));
   };
   /* 本仓库复发次数最多的那条: 注释里的 `**` 是强调, 字符串里的 `**` 是 bug —— 屏幕上
    * 显示的就是字面的两个星号。新加的每一句都要过一遍。 */
   auto no_stars = [](const QString &s) {
      return s.indexOf(QStringLiteral("**")) < 0 && s.indexOf(QStringLiteral("->")) < 0;
   };

   /* ---- 子态迁移 ------------------------------------------------ */
   caseBegin("原点宽度: 子态迁移 (退避 -> 找边沿 -> 穿过去 -> 量到)");
   {
      /* 这个真值表就是"怎么量"的全部内容, 每一档的两个输入都钉住 */
      checkEq(ecatcmd::span_next(ecatcmd::SPAN_BACKOFF, true),  ecatcmd::SPAN_BACKOFF,
              "退避中信号还在 -> 继续退");
      checkEq(ecatcmd::span_next(ecatcmd::SPAN_BACKOFF, false), ecatcmd::SPAN_SEEK,
              "退出信号 -> 近侧边沿到手, 转去找");
      checkEq(ecatcmd::span_next(ecatcmd::SPAN_SEEK, false),    ecatcmd::SPAN_SEEK,
              "还没进信号 -> 继续找");
      checkEq(ecatcmd::span_next(ecatcmd::SPAN_SEEK, true),     ecatcmd::SPAN_CROSS,
              "进信号 -> 记下近侧边沿, 转去等它退出");
      checkEq(ecatcmd::span_next(ecatcmd::SPAN_CROSS, true),    ecatcmd::SPAN_CROSS,
              "还在信号里 -> 继续走");
      checkEq(ecatcmd::span_next(ecatcmd::SPAN_CROSS, false),   ecatcmd::SPAN_DONE,
              "退出信号 -> 另一个边沿到手, 量到了");

      /* DONE / IDLE 不再迁移: 会话**每圈**都会调一次, 重复调用把它推回中间态就等于又要走一遍 */
      for (int d = 0; d < 2; d++)
      {
         checkEq(ecatcmd::span_next(ecatcmd::SPAN_DONE, d != 0), ecatcmd::SPAN_DONE,
                 "量到之后不再迁移");
         checkEq(ecatcmd::span_next(ecatcmd::SPAN_IDLE, d != 0), ecatcmd::SPAN_IDLE,
                 "不在这一趟里就一直是 IDLE");
      }

      /* 只有退避那一段是负向 —— 写反了就是朝信号外面走, 永远量不到 */
      checkEq(ecatcmd::span_dir(ecatcmd::SPAN_BACKOFF), -1, "退避 = 负向");
      checkEq(ecatcmd::span_dir(ecatcmd::SPAN_SEEK),     1, "找边沿 = 正向");
      checkEq(ecatcmd::span_dir(ecatcmd::SPAN_CROSS),    1, "穿过去 = 正向 (走到一半掉头就量不到了)");
   }

   /* ---- 每圈走多远 ---------------------------------------------- */
   caseBegin("原点宽度: 每圈的步长 (至少 1 脉冲, dt 按 100 ms 封顶)");
   {
      for (uint32_t v = 0; v <= 210; v += 10)
         check(ecatcmd::span_step_pul(v, 2) >= 1,
               "多慢的速度都得至少走 1 脉冲 (一步不走 = 原地等到超时)",
               std::string("vel = ") + std::to_string(v));
      check(ecatcmd::span_step_pul(0, 2) >= 1, "速度是 0 也一样");

      checkEq(ecatcmd::span_step_pul(12500, 2),    25,   "12500 pul/s × 2 ms = 25 脉冲");
      checkEq(ecatcmd::span_step_pul(12500, 100),  1250, "dt 到 100 ms 就是 1250 脉冲");
      /* 一次卡顿不该变成一次跳步 —— 跳过去就等于漏采一个边沿 */
      checkEq(ecatcmd::span_step_pul(12500, 5000), 1250, "dt 超过 100 ms 一律按 100 ms 算");
      checkEq(ecatcmd::span_step_pul(12500, 0),    25,   "dt <= 0 用 HMI_LOOP_MS 兜底");
      checkEq(ecatcmd::span_step_pul(12500, -3),   25,   "dt 是负数也一样兜底");
   }

   /* ---- 行程上限 ------------------------------------------------ */
   caseBegin("原点宽度: 行程上限与量程取小 (会话一结束插补器就恢复并夹取)");
   {
      /* 上限若比量程大, 落点会在会话结束那一拍被 interpolate() 夹回量程内 ——
       * 那就是一次没人按过按钮的回调运动。所以这里是"取小", 不是"取常量"。 */
      checkEq(ecatcmd::span_travel_cap(800000),  HMI_SPAN_MAX_PUL,
              "量程比常量宽 -> 用常量");
      checkEq(ecatcmd::span_travel_cap(300000),  300000,
              "量程比常量窄 -> 用量程 (否则落点会被夹回去)");
      checkEq(ecatcmd::span_travel_cap(-300000), 300000, "量程是负的也照取绝对值");
      checkEq(ecatcmd::span_travel_cap(0),       HMI_SPAN_MAX_PUL,
              "量程未知 -> 用常量 (行程总得有个头)");
      check(ecatcmd::span_travel_cap(4000000) > 0, "永远是个正数");
      checkEq(ecatcmd::span_travel_cap(1000),    1000, "量程很小时上限就是那个小量程");

      /* 退避那一段自己那道更紧的上限。**它比行程上限紧** —— 退避是整个段 2 里唯一朝负向走
       * 的一段, 而负向那一侧有什么没人知道 (段 1 刚把这一根带到原点开关上)。 */
      check(HMI_SPAN_BACKOFF_PUL < HMI_SPAN_MAX_PUL,
            "退避上限必须比行程上限紧 (否则它等于不存在)");
      check(HMI_SPAN_BACKOFF_PUL > 0, "但它得是个正数");
      /* 默认量程 10 万脉冲下它该落在量程里 —— 拿 50 万去退避就是把负限位当终点 */
      check(HMI_SPAN_BACKOFF_PUL < HMI_RANGE, "退避上限要比默认量程小得多");
   }

   /* ---- 每圈推多远 ---------------------------------------------- */
   caseBegin("原点宽度: 目标夹在「实际位置 + lead」以内 (驱动器停住时目标不再往前跑)");
   {
      const int32_t LEAD = 2000;

      /* 1. 跟得上的正常情况: 一步就是一步, 夹取不生效 —— 多一步不许有, 少一步也不许
       *    (少走一步 = 永远追不上, 多走一步 = 攒欠账) */
      {
         const ecatcmd::SpanAdvance a = ecatcmd::span_advance(100, 100, 25, LEAD, 1);
         checkEq(a.tgt,     125, "正向: 跟得上就是 100 + 25");
         check(!a.limited,       "这一圈不算没跟上");
      }
      {
         const ecatcmd::SpanAdvance a = ecatcmd::span_advance(-100, -100, 25, LEAD, -1);
         checkEq(a.tgt,     -125, "负向: 跟得上就是 100 - 25");
         check(!a.limited,        "这一圈不算没跟上");
      }

      /* 2. 驱动器停住 (位置不动): 目标最多跑到 pos + lead 就不再往前 —— 这才是要防的那件事:
       *    目标要是照着一路加下去, 攒下几千脉冲的欠账, 等驱动器动起来就是一次冲刺, 而
       *    冲刺正是一次漏采边沿的机会。 */
      {
         ecatcmd::SpanAdvance a = ecatcmd::span_advance(LEAD - 10, 0, 25, LEAD, 1);
         checkEq(a.tgt,     LEAD, "再推一步就顶到 pos + lead 上");
         check(!a.limited,       "顶到上限那一圈仍不算没跟上 (目标是动的)");

         a = ecatcmd::span_advance(LEAD, 0, 25, LEAD, 1);
         checkEq(a.tgt,     LEAD, "已经到上限 -> 目标钉住不动");
         check(a.limited,        "**目标一点都不动** = 这一根没跟上");
      }
      {
         ecatcmd::SpanAdvance a = ecatcmd::span_advance(-LEAD, 0, 25, LEAD, -1);
         checkEq(a.tgt,     -LEAD, "负向同理: 顶在 pos - lead 上");
         check(a.limited,         "负向顶住 = 没跟上");
      }

      /* 3. 一整张表扫一遍: 新目标**永远落在 [旧目标, 旧目标 + 一步] 里** (正向), 一件例外都
       *    不许有 —— 这就是"夹取只可能让这一步走得更短, 不可能让它更长、更不可能掉头"。
       *    扫的是位置从"远远落后"到"远远领先"、目标从正到负。 */
      for (int32_t pos = -5000; pos <= 5000; pos += 500)
         for (int32_t t = -5000; t <= 5000; t += 500)
         {
            const ecatcmd::SpanAdvance a = ecatcmd::span_advance(t, pos, 25, LEAD, 1);

            check(a.tgt >= t && a.tgt <= t + 25,
                  "正向: 新目标落在 [旧目标, 旧目标 + 一步] 里",
                  std::string("pos = ") + std::to_string(pos) + ", tgt = " + std::to_string(t)
                     + " -> " + std::to_string(a.tgt));

            const ecatcmd::SpanAdvance b = ecatcmd::span_advance(t, pos, 25, LEAD, -1);

            check(b.tgt <= t && b.tgt >= t - 25,
                  "负向: 新目标落在 [旧目标 - 一步, 旧目标] 里",
                  std::string("pos = ") + std::to_string(pos) + ", tgt = " + std::to_string(t)
                     + " -> " + std::to_string(b.tgt));
         }

      /* 4. 实际位置落在**目标后方**很远时 (上一趟攒下的欠账), 边界会落在目标的反侧 ——
       *    那一下要是照夹, 目标会朝反方向跳一步, 正是要防的那种"没人按过的运动"。
       *    这一条也是**不跟随**的一种: 追了 5 万脉冲还没追上。 */
      {
         const ecatcmd::SpanAdvance a = ecatcmd::span_advance(100000, 0, 25, LEAD, 1);
         checkEq(a.tgt,    100000, "边界在目标反侧 -> 目标原地不动, 绝不倒退");
         check(a.limited,         "而且这就是没跟上");
      }
      {
         const ecatcmd::SpanAdvance a = ecatcmd::span_advance(-100000, 0, 25, LEAD, -1);
         checkEq(a.tgt,    -100000, "负向同理: 不许朝正向跳一步");
         check(a.limited,          "也是没跟上");
      }

      /* 5. 步长写错 (0 / 负数) 也永远至少推 1 脉冲 —— 一步不走就是原地等到超时 */
      checkEq(ecatcmd::span_advance(0, 0, 0, LEAD, 1).tgt,  1, "步长 0 兜底成 1");
      checkEq(ecatcmd::span_advance(0, 0, -5, LEAD, 1).tgt, 1, "步长是负数也一样兜底");

      /* 6. lead <= 0 = 不做夹取 (调用方保证 lead > 0; 这条只为"参数写错时别把轴钉死在原地") */
      checkEq(ecatcmd::span_advance(100, 0, 25, 0, 1).tgt,  125, "lead = 0 -> 不加夹取");
      checkEq(ecatcmd::span_advance(100, 0, 25, -5, 1).tgt, 125, "lead 是负数 -> 也不加夹取");

      /* 7. 一整趟走下来: 目标与实际位置的距离**永远不超过 lead** —— 这是上面每一条合起来的
       *    结论, 也是段 2 不会攒欠账的全部保证。位置按"每圈跟一步"推, 中途插一次卡住。 */
      {
         int32_t tgt = 0, pos = 0;
         int     worst = 0, stuck_run = 0, seen_stuck = 0;

         for (int k = 0; k < 400; k++)
         {
            const ecatcmd::SpanAdvance a = ecatcmd::span_advance(tgt, pos, 25, LEAD, 1);

            tgt = a.tgt;
            if (a.limited)
            {
               stuck_run++;
               if (stuck_run > seen_stuck)
                  seen_stuck = stuck_run;
            }
            else
            {
               stuck_run = 0;
            }

            if (a.limited)
               continue;

            /* 前 100 圈跟得上, 之后停住不走 (模拟撞上什么) */
            if (k < 100)
               pos = tgt;

            const int gap = (tgt > pos) ? (tgt - pos) : (pos - tgt);
            if (gap > worst)
               worst = gap;
         }

         check(worst <= LEAD, "全程目标与实际位置的距离不超过 lead",
               std::string("最大 ") + std::to_string(worst));

         /* 卡住之后必须**报得出来**: 连续受限的圈数要到得了那条线, 否则"不跟随"这条判据
          * 永远不触发, 轴会一直杵在那里等到超时。 */
         check(seen_stuck >= HMI_SPAN_STUCK_CYCLES,
               "卡住之后连续受限的圈数到得了 HMI_SPAN_STUCK_CYCLES",
               std::string("最长 ") + std::to_string(seen_stuck) + " 圈");
      }
   }

   /* ---- 失败原因: 一档一句 -------------------------------------- */
   caseBegin("原点宽度: 每一档失败都有自己的现象, 而且不许说「触发」");
   {
      const ecatcmd::SpanWhy all[] = {
         ecatcmd::SPAN_WHY_NO_EDGE, ecatcmd::SPAN_WHY_NO_EXIT, ecatcmd::SPAN_WHY_STOPPED,
         ecatcmd::SPAN_WHY_TIMEOUT, ecatcmd::SPAN_WHY_FAULT,   ecatcmd::SPAN_WHY_DISABLED,
         ecatcmd::SPAN_WHY_NO_DIG,  ecatcmd::SPAN_WHY_STUCK,   ecatcmd::SPAN_WHY_NO_BUS,
         ecatcmd::SPAN_WHY_PEER,    ecatcmd::SPAN_WHY_NO_TARGET
      };
      const int n = (int)(sizeof(all) / sizeof(all[0]));

      for (int k = 0; k < n; k++)
      {
         const std::string t = ecatcmd::span_why_text(all[k]);
         check(!t.empty(), "每一档都要有一句现象", std::to_string(all[k]));

         /* 这一族刻意**不说「触发 / 未触发」**: 看的是驱动器 60FDh 的原始位, 而屏幕上那盏灯
          * 是「上位机侧取反」之后的值 —— 同一台机器上两者正好相反, 说触发会与灯打脸。 */
         check(t.find("触发") == std::string::npos,
               "现象里不许出现「触发」(界面那盏灯可能就是反的)", t);
         check(t.find("压着") == std::string::npos, "也不许说「压着」(术语表: 触发 / 未触发)", t);
         check(t.find("松开") == std::string::npos, "也不许说「松开」", t);
         /* 成因分析搬进 docs/scan_messages.md, 屏幕上只说现象 */
         check(t.find("可能") == std::string::npos, "不许在屏幕上猜成因", t);

         /* 出路: nullptr, 或**恰好一条**「请……」 */
         const char *a = ecatcmd::span_why_action(all[k]);
         if (a != nullptr)
         {
            const std::string s(a);
            const QString    q = QString::fromUtf8(a);

            check(s.compare(0, 3, "请") == 0, "出路只许以「请」开头", s);
            check(q.endsWith(QStringLiteral("。")), "……并且以句号收尾", s);
            check(s.find("触发") == std::string::npos, "出路里也不许出现「触发」", s);
            check(s.find("；") == std::string::npos && s.find("然后") == std::string::npos
                     && s.find("第一步") == std::string::npos,
                  "出路不许写成两步 (CLAUDE.md §1.5: 不是操作步骤)", s);
            check(no_stars(q), "出路里也不许有两个星号", s);
         }
      }

      /* 两两不同 —— 屏幕上分不出的两档等于没有这一档 */
      for (int k = 0; k < n; k++)
         for (int j = k + 1; j < n; j++)
            check(std::string(ecatcmd::span_why_text(all[k]))
                     != std::string(ecatcmd::span_why_text(all[j])),
                  "两档现象不许是同一句话",
                  std::string(ecatcmd::span_why_text(all[k])) + " / "
                     + ecatcmd::span_why_text(all[j]));

      /* 操作员自己按的「停止」不给人指路 (那是他刚做过的动作); PEER 的出路在对侧那一根身上 */
      check(ecatcmd::span_why_action(ecatcmd::SPAN_WHY_STOPPED) == nullptr,
            "被「停止」中止之后没有出路可指");
      check(ecatcmd::span_why_action(ecatcmd::SPAN_WHY_PEER) == nullptr,
            "被带停的那一根不指路 (要查的是另一根)");
      check(std::string(ecatcmd::span_why_text(ecatcmd::SPAN_WHY_NONE)).empty(),
            "没失败就没有现象可说");
      check(ecatcmd::span_why_action(ecatcmd::SPAN_WHY_NONE) == nullptr,
            "没失败就没有出路可指");

      /* 同一个成因只许有**一种**说法 —— 这两句与既有那两句逐字对齐, 否则同一件事在屏幕上
       * 会有两种讲法, 而操作员会以为它们是两件事 */
      check(std::string(ecatcmd::span_why_text(ecatcmd::SPAN_WHY_FAULT))
               == std::string("6041h bit3 = Fault"),
            "bit3 那一句与 home_refusal 里那份逐字相同");
      check(std::string(ecatcmd::span_why_action(ecatcmd::SPAN_WHY_FAULT)).find("「故障复位」")
               != std::string::npos,
            "bit3 的出路也指着同一个按钮");
      const std::string dg_act =
         std::string(ecatcmd::span_why_action(ecatcmd::SPAN_WHY_NO_DIG));
      const char *lim_refuse = ecatcmd::home_lim_refusal(false, false, false);
      check(lim_refuse != nullptr
               && dg_act.find("让 60FDh 进 TxPDO") != std::string::npos
               && std::string(lim_refuse).find("让 60FDh 进 TxPDO") != std::string::npos,
            "两族指的都是界面上同一个勾的名字 (指错勾等于没指路)");
   }

   /* ---- 失败包络: 先报哪一条 ------------------------------------ */
   caseBegin("原点宽度: 失败包络的顺序 (事实压过推断, 操作员的动作压过一切)");
   {
      ecatcmd::SpanEnv ok;
      ok.bus_ready = ok.enabled = true;
      ok.dig_known = true;
      ok.csp_wrote = true;
      checkEq(ecatcmd::span_fail_why(ok), ecatcmd::SPAN_WHY_NONE, "全都正常 -> 继续走");

      ecatcmd::SpanEnv e = ok;
      e.stop_req = true;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_STOPPED, "「停止」压过一切");

      e = ok; e.bus_gone = true;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_NO_BUS,
              "总线没了先报这个 (那之后所有读数都不作数)");
      e = ok; e.bus_ready = false;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_NO_BUS, "掉出 OP 同上");

      e = ok; e.fault = true;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_FAULT, "bit3 -> 报故障");
      e = ok; e.enabled = false;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_DISABLED, "掉使能");
      e = ok; e.dig_known = false;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_NO_DIG, "60FDh 读不到了");
      e = ok; e.csp_wrote = false;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_NO_TARGET, "目标位置写不进去");

      /* 「没跟上」是**推断**出来的, 排在事实后面 */
      e = ok; e.fault = true; e.stuck = true;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_FAULT,
              "bit3 与「没跟上」同时成立 -> 报事实");
      e = ok; e.stuck = true;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_STUCK, "只有推断 -> 报没跟上");

      /* 「到行程上限」报哪一句由"进没进过信号"定: 同一件事的两种现象, 处置不同 */
      e = ok; e.over_travel = true; e.in_signal = false;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_NO_EDGE,
              "没进过信号就到上限 -> 没等到边沿");
      e = ok; e.over_travel = true; e.in_signal = true;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_NO_EXIT, "进去过就再没出来");

      /* 上限比超时更具体 —— 两个同时成立时报上限那一条 */
      e = ok; e.over_travel = true; e.over_time = true; e.in_signal = false;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_NO_EDGE, "上限压过超时");
      e = ok; e.over_time = true;
      checkEq(ecatcmd::span_fail_why(e), ecatcmd::SPAN_WHY_TIMEOUT, "只超时 -> 报超时");
   }

   /* ---- 60FDh 那道新闸 ------------------------------------------ */
   caseBegin("原点宽度闸: 60FDh 读不到的那几根点名拒绝");
   {
      const bool known_ok[EM_MAX_AXES]   = { true,  true  };
      const bool known_x[EM_MAX_AXES]    = { false, true  };
      const bool known_y[EM_MAX_AXES]    = { true,  false };
      const bool known_none[EM_MAX_AXES] = { false, false };
      unsigned   bad = 0xFFFFu;

      check(ecatcmd::span_dig_refusal(0x3u, known_ok, bad) == nullptr, "两根都读得到 -> 放行");
      checkEq(bad, 0, "放行时 bad_mask 清成 0");

      check(ecatcmd::span_dig_refusal(0x3u, known_x, bad) != nullptr, "X 读不到 -> 拒绝");
      checkEq(bad, 0x1u, "点名只点 X 这一根");

      check(ecatcmd::span_dig_refusal(0x3u, known_none, bad) != nullptr, "两根都读不到 -> 拒绝");
      checkEq(bad, 0x3u, "两根都点名");

      check(ecatcmd::span_dig_refusal(0x1u, known_y, bad) == nullptr,
            "只要 X 而 Y 读不到 -> 放行 (掩码外那一根不算)");
      checkEq(bad, 0, "那时 bad_mask 是 0");

      /* 那句话要带上出路, 而且用的是界面上那个勾的名字 (与找限位那道同一份说法) */
      const char *why = ecatcmd::span_dig_refusal(0x3u, known_none, bad);
      const std::string ws = (why != nullptr) ? std::string(why) : std::string();
      check(ws.find("60FDh") != std::string::npos, "点名 60FDh");
      check(ws.find("拒绝") != std::string::npos, "说清是拒绝发起 (界面据此着红)");
      check(ws.find("让 60FDh 进 TxPDO") != std::string::npos,
            "出路指的是界面上那个勾");
      check(ws.find("->") == std::string::npos, "禁用的箭头写法");
   }

   /* ---- 结论句 / 读数 / 横幅 ------------------------------------ */
   caseBegin("原点宽度: 结论句、读数、横幅 (四态各一句, 单位与标点都要对)");
   {
      ecatcmd::SpanReport r;
      r.axis = 1; r.ok = true; r.width = 12345; r.end_pos = 12370;

      const QString okn = ecatcmd::span_axis_note(r);
      check(hasq(okn, "轴Y"), "点名这一根");
      check(hasq(okn, "12345 pul"), "把量到的脉冲数写出来 (单位是英文符号, 与数值之间一个空格)");
      check(hasq(okn, "停在远端边沿"),
            "说清停在哪儿 (段 2 不重锚零点, 停下时的显示坐标不回到落点)");
      check(no_stars(okn), "字符串里不许出现两个星号 (本仓库复发最多的那条)");

      r.ok = false; r.width = HMI_SPAN_NONE; r.why = ecatcmd::SPAN_WHY_NO_EDGE;
      const QString badn = ecatcmd::span_axis_note(r);
      check(hasq(badn, "轴Y"), "失败也要点名");
      check(hasq(badn, "未测得"), "跑过但没量到 = 未测得");
      check(hasq(badn, "一路走完都没等到原点信号"), "现象照实说");
      check(hasq(badn, "请检查原点开关的接线与位置"), "并且带上那一条出路");
      check(no_stars(badn), "失败句里也不许有两个星号");

      /* 两根各念一遍, 长度守着"现象 + 出路"那一档 (50 字) */
      ecatcmd::SpanReport two[2];
      two[0].axis = 0; two[0].ok = true; two[0].width = 12345;
      two[1].axis = 1; two[1].why = ecatcmd::SPAN_WHY_NO_EDGE;
      const QString sum = ecatcmd::span_summary(two, 2);
      check(hasq(sum, "轴X 12345 pul") && hasq(sum, "轴Y 未测得"), "两根各自念一遍");
      check(sum.length() <= 50, "长度在上限内", std::to_string(sum.length()));
      check(no_stars(sum), "批结论里也不许有两个星号");

      /* ---- 读数: 四态两两不同 ---- */
      auto read1 = [](int state) {
         ecatcmd::SpanReadIn x;
         x.axis = 0;
         if (state == 1) x.spanning = true;                    /* 测量中 */
         if (state == 2) x.why = ecatcmd::SPAN_WHY_TIMEOUT;     /* 未测得 */
         if (state == 3) x.width = 7;                          /* 有数 */
         return ecatcmd::span_readout(&x, 1);
      };
      const QString t0 = read1(0), t1 = read1(1), t2 = read1(2), t3 = read1(3);
      check(hasq(t0, "未测量"), "没跑过 = 未测量 (要人按一下按钮)");
      check(hasq(t1, "测量中"), "正在跑 = 测量中");
      check(hasq(t2, "未测得"), "跑过没量到 = 未测得 (要人去查开关)");
      check(hasq(t3, "7 pul"), "量到了就报数");
      check(t0 != t1 && t1 != t2 && t2 != t3 && t0 != t2 && t0 != t3 && t1 != t3,
            "四态两两不同 (屏幕上分不出的两档等于没有这一档)");
      check(no_stars(t0) && no_stars(t1) && no_stars(t2) && no_stars(t3),
            "读数里也不许有两个星号");

      /* 一根量完了、另一根还在量: 这一行要能同时说出这两件事 */
      ecatcmd::SpanReadIn ri[2];
      ri[0].axis = 0; ri[0].spanning = true; ri[0].width = 500;
      ri[1].axis = 1; ri[1].spanning = true;
      const QString both = ecatcmd::span_readout(ri, 2);
      check(hasq(both, "轴X 500 pul") && hasq(both, "轴Y 测量中"),
            "一根有数、一根还在量, 两件事都在");
      check(hasq(both, "轴X") && hasq(both, "轴Y"), "两根轴名都在");

      /* ---- 横幅 ---- */
      const int axes2[2] = { 0, 1 };
      const QString b2 = ecatcmd::span_banner(axes2, 2);
      check(hasq(b2, "轴X") && hasq(b2, "轴Y"),
            "两根轴名都要在 (只说一根是这次改造最不该出的错)");
      check(hasq(b2, "正在测量原点宽度"), "说的是测量这件事, 不是回零");
      check(hasq(b2, "按「停止」可立即中止"), "那句出路还在");
      check(b2.length() <= 40, "1 句 / 40 字 (CLAUDE.md §1.4 横幅上限)",
            std::to_string(b2.length()));
      check(no_stars(b2), "横幅里也不许有两个星号");

      const int axes1[1] = { 1 };
      const QString b1 = ecatcmd::span_banner(axes1, 1);
      check(hasq(b1, "轴Y"), "单轴也说轴名");
      check(b1.length() <= 40, "单轴也在上限内", std::to_string(b1.length()));

      check(ecatcmd::span_banner(nullptr, 2).isEmpty(), "没有轴 -> 空串, 不报一句空横幅");
      check(ecatcmd::span_banner(axes2, 0).isEmpty(), "零根 -> 空串");
   }
}

/* ------------------------------------------------- 零点跨重连保留 (2026-09-22) */

/* 这两条判据是这次改动里**唯一**测得到的部分。保留/重取那个决定、世代计数、doEnable 的重钉,
 * 三样都住在 ecatworker.cpp 里, 而 scan_selftest 不编那个文件 (见 CMakeLists), FakeBus 里也
 * 没有 origin 的概念 —— 那三样只有硬件能验。所以判据必须写成纯函数, 见 ecatworker.h。 */
static void test_origin()
{
   /* 「沿用上一份零点安不安全」。**它存在的原因是两条互相反着的写法撞在一起**:
    * interpolate() 每周期把 m_tgt 夹进 ±m_range, 而 doEnable() 的重钉写的是
    * `em_pos - m_origin` 且**不夹** —— 零点离当前位置越远, 这一撞就是一次没人按过按钮的
    * 全速运动。所以"只在与量程相容时才沿用"是硬条件, 不是优化。 */
   caseBegin("origin: 沿用上一份零点的前置条件");
   {
      const int32_t R = 800000;

      check(ecatcmd::origin_keep_ok(0, 0, R),          "位置就在零点上");
      check(ecatcmd::origin_keep_ok(R, 0, R),          "正侧正好到量程 (边界**含**)");
      check(ecatcmd::origin_keep_ok(-R, 0, R),         "负侧正好到量程");
      check(ecatcmd::origin_keep_ok(R + 5, 5, R),      "零点不在原处时看的是差值, 不是绝对值");
      check(ecatcmd::origin_keep_ok(-R - 5, -5, R),    "负侧同理");

      check(!ecatcmd::origin_keep_ok(R + 1, 0, R),     "正侧超出量程 1 个脉冲 → 不沿用");
      check(!ecatcmd::origin_keep_ok(-R - 1, 0, R),    "负侧超出 1 个脉冲 → 不沿用");

      /* 量程未知一律不沿用: 不知道就别赌 */
      check(!ecatcmd::origin_keep_ok(0, 0, 0),         "量程 = 0 → 不沿用");
      check(!ecatcmd::origin_keep_ok(0, 0, -1),        "量程 < 0 → 不沿用");

      /* **不许回绕**: 差值是 int64 算的。改成 int32 相减的话, 这一对会算出一个"在量程内"
       * 的小正数, 于是滑台在最远的那一头反而被判定成"可以沿用" —— 正好反过来。 */
      check(!ecatcmd::origin_keep_ok(2147483647, -2147483647 - 1, R),
            "INT32_MAX vs INT32_MIN → 假 (int64 差值不回绕)");
      check(!ecatcmd::origin_keep_ok(-2147483647 - 1, 2147483647, R),
            "反着来也是假");
   }

   /* 「只许往前」。倒回去等于给下一次续扫发一张**假的**"世代对不上"红横幅 ——
    * 那个横幅是用来拦"两份坐标拼在一张图上"的, 报假警报多了就没人看了。 */
   caseBegin("origin: 界面侧的世代只许往前");
   {
      checkEq(ecatcmd::origin_epoch_sync(0, 1), 1, "界面 0 / 线程 1 → 1 (第一次取零点)");
      checkEq(ecatcmd::origin_epoch_sync(5, 5), 5, "相等 → 不动");
      checkEq(ecatcmd::origin_epoch_sync(5, 7), 7, "线程在前 → 跟上");
      checkEq(ecatcmd::origin_epoch_sync(5, 0), 5, "线程归零了 → **不倒退**, 守住 5");
      checkEq(ecatcmd::origin_epoch_sync(5, 4), 5, "线程落后一格 → 还是守住 5");
   }

   /* 新电文的世代从 0 起 —— 窗口那侧的 m_epoch 也从 0 起, 两者必须同一个起点 */
   caseBegin("origin: BusTelem 的世代与那份零点");
   {
      const BusTelem t;
      checkEq(t.origin_gen, 0, "BusTelem{}.origin_gen == 0");
      /* 零点那两个字段: 默认必须说"没有一份可用的记录"。**它不是 m_origin_ready** ——
       * 那个在断开与进 OP 时都被清掉, 而断开之后恰恰是这份零点最该还在的时候 (§39.2) */
      checkEq(t.origin_naxis, 0, "BusTelem{}.origin_naxis == 0 (没有记录)");
      checkEq(t.origin[0], 0, "  值那一格也是 0");
   }

   /* ---- 软件零点记进 ini (2026-09-29) ------------------------------------ */

   /* ★ **这一条是「世代为什么要种进工作线程」的钉子** (走查见 docs/scan_sweep.md §39.5)。
    * 顺下来是这样: 盘上世代 3 → 种下去 → 线程 gen = 3 → 连接时那份零点没沿用上、重取 →
    * gen = 4 → 界面 origin_epoch_sync(3, 4) = 4 > 3 → 同一份 CSV 里那个 zero_epoch=3
    * 对不上, 该弹的"零点世代对不上"弹得出来。
    * ★ 少了"种下去"那一步, 线程的 gen 从 0 起, 重取只到 1 → sync(3, 1) = 3 → **一点变化都
    * 没有**: 新零点顶着旧世代, 续扫一声不响地把点接到一份坐标系已经不对的 CSV 上。
    * 这里能钉的只有这两个纯判据串起来的那一半 —— "种"与"重取"本身在 ecatworker.cpp 里,
    * 那个文件不在自检里 (见 CMakeLists)。 */
   caseBegin("origin: 种下盘上的世代之后, 一次重取必须越过它");
   {
      const int from_disk = ecatcmd::origin_epoch_from_pref(3);
      checkEq(from_disk, 3, "盘上世代 3 → 种下去还是 3");

      /* 沿用: m_origin[] 一个字节都不动, 世代也不该变 */
      checkEq(ecatcmd::origin_epoch_sync(3, from_disk), 3, "沿用 → 守在 3, 不报世代变化");

      /* 重取: 工作线程在种下去的那个数上 +1 */
      const int retaken = from_disk + 1;
      checkEq(retaken, 4, "重取 → 线程的 gen 到 4");
      checkEq(ecatcmd::origin_epoch_sync(3, retaken), 4,
              "★ 重取 → 界面跟到 4 (> 3) → 续扫那份 CSV 该被拦下");

      /* 反面: 不种世代 (线程从 0 起) 那条路上, 重取只到 1 —— 界面守在 3, 一点变化都没有。
       * 把它钉在这里, 免得有人把"种世代"那一步当成多余的 (§39.3 的坑 D) */
      checkEq(ecatcmd::origin_epoch_sync(3, 1), 3,
              "不种世代的那条路: 重取只到 1, 界面仍是 3 → 静默 (这正是要避免的)");
   }

   caseBegin("origin: scan.ini 里的世代 —— 只有负数算「没记过」");
   {
      checkEq(ecatcmd::origin_epoch_from_pref(-1), 0, "-1 = 没记过 → 0");
      checkEq(ecatcmd::origin_epoch_from_pref(-2147483647 - 1), 0, "INT32_MIN → 当没记过");
      /* ★ 0 是合法的第一代: 拿 `<= 0` 当"没记过"(与 home_vel/tmo 那样抄)会把一份存着第 0 代
       * 的 ini 读成从没记过 —— 与 home_off_from_pref 那条是同一个坑 */
      checkEq(ecatcmd::origin_epoch_from_pref(0), 0, "★ 0 原样用 (第一代也是记过)");
      checkEq(ecatcmd::origin_epoch_from_pref(1), 1, "第 1 代原样");
      checkEq(ecatcmd::origin_epoch_from_pref(999), 999, "正常值原样");
      checkEq(ecatcmd::origin_epoch_from_pref(HMI_ORIGIN_EPOCH_MAX), HMI_ORIGIN_EPOCH_MAX,
              "上限本身仍然接受");
      checkEq(ecatcmd::origin_epoch_from_pref(HMI_ORIGIN_EPOCH_MAX + 1), 0,
              "超上限 → 当没记过 (贴上界时 m_origin_gen++ 会**有符号溢出**, 那是 UB)");
      checkEq(ecatcmd::origin_epoch_from_pref(2147483647), 0, "INT32_MAX → 当没记过");
   }

   caseBegin("origin: scan.ini 里记了几根轴");
   {
      check( ecatcmd::origin_naxis_usable(1),   "1 根 = 一份可用的记录");
      check( ecatcmd::origin_naxis_usable(2),   "2 根 (本机两轴)");
      check( ecatcmd::origin_naxis_usable(EM_MAX_AXES), "正好到上限");
      check(!ecatcmd::origin_naxis_usable(0),   "0 = 没记过");
      check(!ecatcmd::origin_naxis_usable(-1),  "负数");
      check(!ecatcmd::origin_naxis_usable(EM_MAX_AXES + 1),
            "越上限 → 整份不采纳 (照它写数组会越界)");
   }

   /* 「读回来的是不是一个数」。**不许用 QVariant::toInt()** —— 它对 "abc" 给 0, 而 0 是
    * **合法**的坐标值: "读成了 0"与"本来就是 0" 必须分得开, 否则一份手改坏的 ini 会静默
    * 变成一份看起来完全正常的零点。 */
   caseBegin("origin: scan.ini 里那串零点文本");
   {
      int32_t v = 0;

      check(originFromText(QStringLiteral("0"), &v), "单一个 0 是**有效**的一份零点");
      checkEq(v, 0, "  读出来的就是 0");
      check(originFromText(QStringLiteral("-75000"), &v) && v == -75000,
            "负数也是合法坐标 (回零偏移 75000 的落点读这个数)");
      check(originFromText(QStringLiteral("  75000  "), &v) && v == 75000, "首尾空白收下");
      check(originFromText(QStringLiteral("+7"), &v) && v == 7, "正号也收");
      check(originFromText(QStringLiteral("2147483647"), &v) && v == 2147483647, "INT32_MAX 收");
      check(originFromText(QStringLiteral("-2147483648"), &v) && v == -2147483648, "INT32_MIN 收");

      v = 999;
      check(!originFromText(QString(), &v), "空串 → 假 (缺项走的就是这条路)");
      checkEq(v, 999, "  而且**一个字节都没写进去**");
      check(!originFromText(QStringLiteral("abc"), &v), "abc → 假");
      check(!originFromText(QStringLiteral("7.5"), &v), "7.5 → 假 (不认小数)");
      check(!originFromText(QStringLiteral("0x10"), &v), "0x10 → 假 (只认十进制)");
      check(!originFromText(QStringLiteral("2147483648"), &v), "溢出 int32 → 假");
      check(!originFromText(QStringLiteral("1"), nullptr), "out 传空 → 假 (什么都不写)");
      checkEq(v, 999, "  走到这里那份值也没被动过");
   }
}

/* ---------------------------------------------------------------- 三个模拟源 */

/* 「读一次」按钮四个源都能点, 这里钉的正是那条按钮的闸门所依赖的一件事: 一次请求恰好回一次
 * (readingReady 或 readingFailed, 不多不少)。某个源改成回两次 (或一次都不回), 出错的是扫描的
 * CSV 里悄悄少一个点或者错一个点, 不报任何错。
 * 回话全是 QTimer::singleShot 投递的, 每个请求自己起一个 QEventLoop: 复用同一个的话, 上一次
 * 那个超时定时器会在下一次 exec() 里提前把它按停。 */

/* 一次请求的回话 */
struct Reply
{
   int     ready  = 0;
   int     failed = 0;
   double  watts  = 0.0;
   QString err;
};

/* 发一个请求, 把事件循环转到有回话 (或超时) 为止。
 * connect 的 context 必须传 &loop: 不传的话宿主是信号发送方, lambda 里按引用捕获的 loop 早就
 * 析构了, 上一次留下的那个 lambda 会被叫起来, 碰的正是那个已经没了的 QEventLoop。 */
static Reply ask(PowerMeter *m, int timeout_ms = 2000)
{
   Reply r;
   QEventLoop loop;
   QObject::connect(m, &PowerMeter::readingReady, &loop, [&](double w) {
      r.ready++; r.watts = w; loop.quit();
   });
   QObject::connect(m, &PowerMeter::readingFailed, &loop, [&](const QString &e) {
      r.failed++; r.err = e; loop.quit();
   });
   m->requestReading();

   /* 已经回了就不再进循环: 有的源是同步回话的 (没打开时直接 emit readingFailed), 那时上面两个
    * lambda 已经跑过; 而 loop.quit() 在 exec() 之前调是没有用的, 会白等到超时。 */
   if (r.ready == 0 && r.failed == 0)
   {
      QTimer::singleShot(timeout_ms, &loop, &QEventLoop::quit);
      loop.exec();
   }
   return r;
}

static void test_meter_sources()
{
   caseBegin("meter: 手动源 —— 一次请求一个数, 没打开就恰好回一次失败");
   {
      ManualMeter man;
      man.setValue(0.25);

      /* 没打开: 请求必须得到**恰好一次** readingFailed (不是 0 次, 也不是 2 次) */
      const Reply shut = ask(&man);
      check(shut.ready == 0 && shut.failed == 1,
            "closed → exactly one failure, no reading", shut.err.toStdString());
      check(!man.isOpen(), "and it stays closed");

      QString e;
      check(man.open(&e), "open()", e.toStdString());

      const Reply r = ask(&man);
      checkEq(r.ready, 1, "open → exactly one reading");
      checkNear(r.watts, 0.25, "and it is the value that was set");
   }

   caseBegin("meter: 随机源 —— 回话在 基值±噪声 之内");
   {
      RandomMeter rnd;
      rnd.setBase(2.0);
      rnd.setNoise(0.1);
      rnd.setDelayMs(1);

      QString e;
      check(rnd.open(&e), "open()", e.toStdString());

      /* 跑十次: 每一次都只许回一个数, 而且必须落在 ±噪声 的范围内。
       * 这里不用 checkNear —— 它是随机的, 该验的是**界**, 不是某个具体值 */
      int    bad_n = 0, out_of_band = 0;
      double lo = 1e9, hi = -1e9;
      for (int k = 0; k < 10; k++)
      {
         const Reply r = ask(&rnd);
         if (r.ready != 1)
            bad_n++;
         if (r.watts < 2.0 - 0.1 - 1e-9 || r.watts > 2.0 + 0.1 + 1e-9)
            out_of_band++;
         lo = std::min(lo, r.watts);
         hi = std::max(hi, r.watts);
      }

      char buf[160];
      std::snprintf(buf, sizeof(buf), "10 次里 %d 次回话数不对, %d 次出了 [1.9,2.1]",
                    bad_n, out_of_band);
      check(bad_n == 0, "every request answers exactly once", buf);
      check(out_of_band == 0, "every reading is inside base±noise", buf);
      /* 十次全都撞在同一个数上 = 噪声坏了 (setNoise 没接上), 那热力图就没得看了 */
      check(hi - lo > 0.0, "the noise actually varies between readings", buf);
   }

   caseBegin("meter: 脚本源 —— 按行取, 取完一轮从头, 游标对得上");
   {
      QTemporaryDir dir;
      const QString f = dir.filePath(QStringLiteral("vals.txt"));
      {
         QFile w(f);
         check(w.open(QIODevice::WriteOnly | QIODevice::Text), "write the script file");
         /* 夹一行 # 注释和一个空行 —— 两种都该被跳过 (见 setPath) */
         w.write("# 注释行\n1.5\n\n2.5\n3.5\n");
      }

      ScriptMeter scr;
      scr.setDelayMs(1);
      QString e;
      check(scr.setPath(f, &e), "setPath reads the file", e.toStdString());
      checkEq(scr.count(), 3, "three values, comment and blank line skipped");
      check(scr.open(&e), "open()", e.toStdString());

      const double want[4] = {1.5, 2.5, 3.5, 1.5};   /* 第 4 次绕回第一行 */
      for (int k = 0; k < 4; k++)
      {
         const Reply r = ask(&scr);
         char buf[96];
         std::snprintf(buf, sizeof(buf), "第 %d 次: got %.9g, want %.9g",
                       k + 1, r.watts, want[k]);
         check(r.ready == 1 && std::fabs(r.watts - want[k]) < 1e-9,
               "reads the next line, then wraps around", buf);
      }
      checkEq(scr.cursor(), 1, "cursor is one past the wrap-around value");
   }

   /* 这条不是在验某个源的行为, 是在验那条约定本身 —— 也就是界面上那个按钮为什么必须在扫描
    * 期间禁用: 两个请求撞在一起时, 源会老老实实回两次, 谁也不知道哪个数属于哪一次。真机那条
    * (Ophir) 更狠: 它按时间戳只认严格更新的采样, 于是其中一边白等到超时。 */
   caseBegin("meter: 两个未决请求撞在一起 → 源回两次, 所以闸门必须由调用方把");
   {
      ManualMeter man;
      man.setValue(1.0);
      QString e;
      man.open(&e);

      int n = 0;
      QObject::connect(&man, &PowerMeter::readingReady, [&](double) { n++; });

      man.requestReading();
      man.requestReading();          /* 调用方违约 —— 这里就是要看它会发生什么 */
      {
         QEventLoop loop;
         QTimer::singleShot(200, &loop, &QEventLoop::quit);
         loop.exec();
      }

      checkEq(n, 2, "two overlapping requests → two readings, unresolvable by the caller");
   }

   /* 这就是那个闸门要挡的东西 —— 而闸门在界面上 (ScanWindow::refresh 里那条 setEnabled),
    * 那层要 Qt Widgets, 本文件按约定不链。所以这条约定靠上面这条测试说明为什么必须挡。 */

   /* ---------------------------------------------------------------- 屏幕上的量级换算 */
   caseBegin("meter: 量级换算 (W / mW / μW) —— 只换屏幕, 且只对确实是 W 的换");
   {
      /* ---- 单个数 ---- */
      {
         const PowerText a = scalePower(1.5, QStringLiteral("W"));
         check(a.label == QStringLiteral("W"), "1.5 W 就是 W", a.label.toStdString());
         checkNear(a.value, 1.5, "1.5 W 数值不动");

         const PowerText b = scalePower(0.0015, QStringLiteral("W"));
         check(b.label == QStringLiteral("mW"), "0.0015 W -> mW", b.label.toStdString());
         checkNear(b.value, 1.5, "0.0015 W -> 1.5 mW");

         const PowerText c = scalePower(3.5e-4, QStringLiteral("W"));
         check(c.label == QStringLiteral("μW"), "3.5e-4 W -> μW", c.label.toStdString());
         checkNear(c.value, 350.0, "3.5e-4 W -> 350 μW");

         /* 0 归 W: 屏幕上写 "0 W", 不写 "0.00 μW" —— 一个没有量级的数不该被安一个前缀 */
         const PowerText z = scalePower(0.0, QStringLiteral("W"));
         check(z.label == QStringLiteral("W"), "0 W 不给前缀", z.label.toStdString());
         checkNear(z.value, 0.0, "0 W 还是 0");

         /* 负值按 |v| 选档, 符号留着 (反转的探头也会报负数) */
         const PowerText n = scalePower(-0.0015, QStringLiteral("W"));
         check(n.label == QStringLiteral("mW"), "-0.0015 也走 mW", n.label.toStdString());
         checkNear(n.value, -1.5, "负号保留");

         /* 边界: 1.0 归 W, 1e-3 归 mW (两个界都用 1 的幂 —— 同一量级里口径一致) */
         check(scalePower(1.0, QStringLiteral("W")).label == QStringLiteral("W"), "1.0 是 W");
         check(scalePower(0.999, QStringLiteral("W")).label == QStringLiteral("mW"), "0.999 是 mW");
         check(scalePower(1e-3, QStringLiteral("W")).label == QStringLiteral("mW"), "1e-3 是 mW");
         check(scalePower(9.99e-4, QStringLiteral("W")).label == QStringLiteral("μW"),
               "9.99e-4 是 μW");
      }

      /* ---- 不是 W 的一律原样。**除 1000 会把 0 dBm 变成 −30 —— 那是错的** ---- */
      {
         const PowerText j = scalePower(2.5e-4, QStringLiteral("J"));
         check(j.label == QStringLiteral("J") && std::fabs(j.value - 2.5e-4) < 1e-15,
               "J (能量) 不换: 同一个探头换个模式就不是功率", j.label.toStdString());

         const PowerText d = scalePower(0.0, QStringLiteral("dBm"));
         check(d.label == QStringLiteral("dBm") && std::fabs(d.value) < 1e-15,
               "dBm 是对数, 不许乘除", d.label.toStdString());

         const PowerText u = scalePower(3.5e-4, QString());
         check(u.label.isEmpty() && std::fabs(u.value - 3.5e-4) < 1e-15,
               "单位不明: 数值一个字节不动");
      }

      /* ---- 一个数 + 单位, 一次拼好 ---- */
      {
         const QString t1 = powerText(1.5, QStringLiteral("W"));
         check(t1 == QStringLiteral("1.5 W"), "1.5 W", t1.toStdString());
         const QString t2 = powerText(3.5e-4, QStringLiteral("W"));
         check(t2 == QStringLiteral("350 μW"), "350 μW", t2.toStdString());
         /* 判不出来照旧是「单位不明」那一句, 数值原样 —— 与 unitLabel() 同一句话 */
         const QString t3 = powerText(3.5e-4, QString());
         check(t3 == QStringLiteral("3.5000e-04 单位不明"), "单位不明 + 原值", t3.toStdString());
         const QString t4 = powerText(0.0, QString());
         check(t4 == QStringLiteral("0 单位不明"), "0 + 单位不明", t4.toStdString());
         /* 屏幕上真出现过的那个写法: 挡住光时大字读数就是 0 —— "0.0000e+00 W" 不好读 */
         const QString t5 = powerText(0.0, QStringLiteral("W"));
         check(t5 == QStringLiteral("0 W"), "0 W 就是 0 W", t5.toStdString());
      }

      /* ---- 一整行共用一个前缀 (统计那四个数) ---- */
      {
         double div = 0.0;
         const QString u1 = scaleFor(1.5, QStringLiteral("W"), &div);
         check(u1 == QStringLiteral("W") && std::fabs(div - 1.0) < 1e-15,
               "一行到 1.5 W -> 整行用 W");

         const QString u2 = scaleFor(0.0015, QStringLiteral("W"), &div);
         check(u2 == QStringLiteral("mW") && std::fabs(div - 1e-3) < 1e-18,
               "一行最大 1.5 mW -> 整行用 mW (最小值也就跟着是这个前缀)");
         checkNear(0.0015 / div, 1.5, "divisor 是**除数**: 0.0015 W 除掉它得 1.5 mW");

         /* 判不出来时: 除数必须是 1 —— 忘了置 1 的话调用方会拿上一次的除数去除 */
         const QString u3 = scaleFor(0.0015, QString(), &div);
         check(u3.isEmpty() && std::fabs(div - 1.0) < 1e-15, "单位不明: 除数归 1, 单位字照旧空");
         const QString u4 = scaleFor(0.0015, QStringLiteral("J"), &div);
         check(u4 == QStringLiteral("J") && std::fabs(div - 1.0) < 1e-15, "J: 除数归 1");
         /* 传 nullptr 也不能崩 (调用方只想要单位字) */
         const QString u5 = scaleFor(2.0, QStringLiteral("W"), nullptr);
         check(u5 == QStringLiteral("W"), "divisor 可以不接");
      }

      /* ---- 只有数字, 不带单位 ---- */
      {
         check(formatReading(1.5) == QStringLiteral("1.5"), "1.5",
               formatReading(1.5).toStdString());
         /* 小于 1e-3 走 'e' —— Qt 的 precision 是**小数点后**的位数, 所以是 4 位小数 */
         check(formatReading(3.5e-4) == QStringLiteral("3.5000e-04"), "小到那个程度就走科学计数",
               formatReading(3.5e-4).toStdString());
         check(formatReading(0.0) == QStringLiteral("0"), "0 就是 0 (零没有量级, 不走科学计数)",
               formatReading(0.0).toStdString());
         /* -0.0 也是 0: 探头的零点漂移可能给出负零, 那一下不该写成 "-0.0000e+00" */
         check(formatReading(-0.0) == QStringLiteral("0"), "-0.0 也写成 0",
               formatReading(-0.0).toStdString());
      }

      /* ------------------------------------------------------------ 色标那一框的单位 */
      caseBegin("meter: 色标单位 —— ini 记号 / 除数 / 屏幕字 / 那一行只读字");
      {
         /* ini 那个记号 -> 模式。**认不出来一律给缺省 mW** —— 坏值按"全新 ini 的待遇"办,
          * 而且**不给 FOLLOW**: 那会让一个手改坏的字悄悄变成另一套显示 */
         checkEq(shadeUnitFromText(QString()), SHADE_UNIT_MW, "空串 (键不在) -> 缺省 mW");
         checkEq(shadeUnitFromText(QStringLiteral("abc")), SHADE_UNIT_MW, "认不出来的字 -> 缺省 mW");
         checkEq(shadeUnitFromText(QStringLiteral(" MW ")), SHADE_UNIT_MW,
                 "两头空白与大小写都不计较");
         checkEq(shadeUnitFromText(QStringLiteral("follow")), SHADE_UNIT_FOLLOW, "follow");
         checkEq(shadeUnitFromText(QStringLiteral("随取样源")), SHADE_UNIT_FOLLOW,
                 "中文那一个也认");
         checkEq(shadeUnitFromText(QStringLiteral("W")),  SHADE_UNIT_W,  "W");
         checkEq(shadeUnitFromText(QStringLiteral("uW")), SHADE_UNIT_UV, "uW (ASCII 记号)");
         checkEq(shadeUnitFromText(QStringLiteral("μW")), SHADE_UNIT_UV, "μW 也认 (手写友好)");

         /* 模式 -> 记号: 存进 ini 的必须是**纯 ASCII** (QSettings 会把非 ASCII 转义成 \xXXXX,
          * 那个键就没法手改了) */
         check(shadeUnitToText(SHADE_UNIT_FOLLOW) == QStringLiteral("follow"), "FOLLOW 的记号",
               shadeUnitToText(SHADE_UNIT_FOLLOW).toStdString());
         check(shadeUnitToText(SHADE_UNIT_UV) == QStringLiteral("uW"),
               "μW 存进 ini 时写成 ASCII 的 uW", shadeUnitToText(SHADE_UNIT_UV).toStdString());
         for (int m = SHADE_UNIT_FOLLOW; m <= SHADE_UNIT_UV; m++)
            checkEq(shadeUnitFromText(shadeUnitToText(m)), m, "记号与模式一一往返");

         /* 除数。**它 <= 0 会把刻度写成 inf**, 所以越界一律按缺省算 —— 与上面那个 default
          * 分支是同一条, 钉住它是为了两边不会各说各话 */
         checkNear(shadeUnitDivisor(SHADE_UNIT_FOLLOW), 1.0, "随取样源: 一个数都不除");
         checkNear(shadeUnitDivisor(SHADE_UNIT_W), 1.0, "W: 原样");
         checkNear(shadeUnitDivisor(SHADE_UNIT_MW), 1e-3, "mW: 除 1e-3");
         checkNear(shadeUnitDivisor(SHADE_UNIT_UV), 1e-6, "μW: 除 1e-6");
         checkNear(shadeUnitDivisor(-1), shadeUnitDivisor(SHADE_UNIT_MW),
                   "越界的模式号按缺省算 (写坏成 0 会把刻度写成 inf)");
         checkNear(shadeUnitDivisor(99), shadeUnitDivisor(SHADE_UNIT_MW), "同上, 另一头也一样");

         /* 屏幕上的字 / 画布那句标题要的那个字 —— **两者不是一回事** */
         check(shadeUnitName(SHADE_UNIT_MW) == QStringLiteral("mW"), "屏幕上写 mW",
               shadeUnitName(SHADE_UNIT_MW).toStdString());
         check(shadeUnitName(SHADE_UNIT_UV) == QStringLiteral("μW"),
               "屏幕上写 μW (不是 ini 里那个 uW)", shadeUnitName(SHADE_UNIT_UV).toStdString());
         check(shadeUnitWord(SHADE_UNIT_FOLLOW, QStringLiteral("J")) == QStringLiteral("J"),
               "随取样源: 画布那个字就是源自己报的",
               shadeUnitWord(SHADE_UNIT_FOLLOW, QStringLiteral("J")).toStdString());
         check(shadeUnitWord(SHADE_UNIT_FOLLOW, QString()) == QStringLiteral("单位不明"),
               "源没报时画布那个字照旧说「单位不明」, 不许替它挑一个",
               shadeUnitWord(SHADE_UNIT_FOLLOW, QString()).toStdString());
         check(shadeUnitWord(SHADE_UNIT_MW, QStringLiteral("J")) == QStringLiteral("mW"),
               "手选时画布那个字与源无关",
               shadeUnitWord(SHADE_UNIT_MW, QStringLiteral("J")).toStdString());

         /* 只读那一行。**前两档是 2026-09-29 之前那两句, 一个字都不许变** */
         check(shadeUnitLabel(SHADE_UNIT_FOLLOW, QStringLiteral("W"))
                  == QStringLiteral("单位: W (随取样源)"),
               "随取样源 + 源报了单位 (原话)",
               shadeUnitLabel(SHADE_UNIT_FOLLOW, QStringLiteral("W")).toStdString());
         check(shadeUnitLabel(SHADE_UNIT_FOLLOW, QString())
                  == QStringLiteral("单位不明 (随取样源)"),
               "随取样源 + 源没报 (原话)",
               shadeUnitLabel(SHADE_UNIT_FOLLOW, QString()).toStdString());
         check(shadeUnitLabel(SHADE_UNIT_MW, QStringLiteral("W")) == QStringLiteral("单位: mW"),
               "手选 + 源报 W: 不多说一句",
               shadeUnitLabel(SHADE_UNIT_MW, QStringLiteral("W")).toStdString());
         check(shadeUnitLabel(SHADE_UNIT_MW, QString()) == QStringLiteral("单位: mW"),
               "手选 + 源没报: 也不多说",
               shadeUnitLabel(SHADE_UNIT_MW, QString()).toStdString());
         check(shadeUnitLabel(SHADE_UNIT_MW, QStringLiteral("J"))
                  == QStringLiteral("单位: mW (取样源报 J)"),
               "手选的前缀与源报的不是一回事时**点名说出来**",
               shadeUnitLabel(SHADE_UNIT_MW, QStringLiteral("J")).toStdString());
      }
   }
}

/* ---------------------------------------------------------------- 真机功率计 */

/* PD300R + Juno+ 这条路 (见 ophircom.h 顶部)。这条腿不插表头也能跑 —— 验的是上半截: COM 对象
 * 注册了没有、绕开注册表的 typelib 加载走不走得通、没插设备时会不会干净地报错 (不是崩, 也不是
 * 卡住)。下半截 (真读到功率) 只在表头插着时跑。这台机器没装 StarLab -> SKIP, 不是 FAIL。 */
static void test_ophir()
{
   caseBegin("ophir: COM object, no device attached");

   if (!OphirCom::isRegistered())
   {
      skipCase("StarLab COM object not registered on this machine "
               "(install Ophir StarLab to run this case)");
      return;
   }

   /* 主线自己的 COM 环境。**跟 OphirMeter 的工作线程无关** —— 那边是它自己在
    * runSession() 里起的 (服务端是 Apartment, 谁用谁初始化) */
   if (FAILED(CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED)))
   {
      skipCase("CoInitializeEx(APARTMENTTHREADED) failed on this thread");
      return;
   }

   OphirCom com;
   QString  err;

   const bool created = com.create(&err);
   check(created, "create the COM object", err.toStdString());
   if (!created)
   {
      CoUninitialize();
      return;
   }

   /* GetVersion 这一条是整条路的关键证据: 这台机器上 IDispatch::GetIDsOfNames / GetTypeInfo /
    * Invoke 全返回 0x8002801D (注册表里 typelib 的版本号是字面量 "a.a"), 而 oPhirCom 绕开注册表,
    * 直接从 dll 资源里 LoadTypeLibEx 再走 ITypeInfo::Invoke —— 拿到数证明的是那套绕法成立。 */
   long ver = 0;
   check(com.getVersion(&ver, &err) && ver != 0, "GetVersion via the DLL-resource typelib",
         err.toStdString());

   /* 枚举 USB: **成功**是硬性的, 设备个数不是 */
   QStringList serials;
   const bool scanned = com.scanUsb(&serials, &err);
   check(scanned, "ScanUSB returns without error", err.toStdString());

   if (!scanned)
   {
      com.destroy();
      CoUninitialize();
      return;
   }

   std::printf("  INFO [%s] ScanUSB found %d device(s)\n", g_case, (int)serials.size());

   if (!serials.isEmpty())
   {
      /* 表头真插着 —— 但外圈那套要自成一趟, 别在这儿把设备先占住 */
      std::printf("  INFO [%s] a head is attached; the real read path is exercised below\n",
                  g_case);
      com.destroy();
      CoUninitialize();

      caseBegin("ophir: live reading through OphirMeter");
      {
         OphirMeter meter;
         check(meter.kind().contains(QStringLiteral("Ophir")), "kind() names the device");

         /* 一趟完整的「打开 -> 要一次读数 -> 关上」。**要跑两趟** —— 第一趟跑得再好也照不出
          * 下面这个 bug, 它只在第二趟上出现。
          *
          * ★ **2026-09-29 的「重试」缺陷就在这里**: close() 把 quit 置 1, 而 open() 早先不清它。
          * 于是新线程报完"打开成功"、界面写着已连接, 一进 while (!quit) 就跳过整个取数循环
          * 收摊退场 —— 读数永远不来, 只能重启程序 (唯一能让 quit 变回 0 的路)。
          * 「切换设备」是同一条路 (它先 close() 再 open())。
          * 这根钉子**必须插在真表头上**: 没有设备时第二趟 open() 是直接失败的, 走不到这条路上。 */
         auto session = [&meter](int round) {
            QString e;
            check(meter.open(&e),
                  round == 1 ? "open() with a head attached"
                             : "open() after close() (重试 / 切换设备那条路)", e.toStdString());
            if (!meter.isOpen())
               return;

            const OphirInfo i = meter.info();
            check(i.valid, "info() is valid after open");
            check(!i.sensor_name.isEmpty() || !i.device_name.isEmpty(),
                  "info() names the head and the sensor", i.summary.toStdString());

            /* 滤片那一项**只报不断言**: 有的探头装可调滤片 (光电二极管), 有的一格都没有,
             * 两种都对 —— 下断言会把"这台探头没有这一项"判成失败。打出来是给跑自检的人看的:
             * 它一眼能看出手上这台到底有没有这一项 (有的话界面第四行就会亮起来)。
             * 与上面 `ScanUSB found N device(s)` 那两行同一个用途 */
            const QString flt = i.filters.isEmpty()
                                   ? QStringLiteral("这台探头没有可调滤片 (界面那一格空着且不放开)")
                                   : i.filters.join(QStringLiteral(" / "));
            std::printf("  INFO [%s] filter: %s (index %d)\n", g_case,
                        flt.toUtf8().constData(), i.filter_index);

            /* 异步请求 -> 事件循环里等它回来 (跨线程是排队投递的) */
            double     got = -1.0;
            QString    fail;
            int        ready = 0, failed = 0;
            QEventLoop loop;
            /* 两个 lambda 各挂一个**本趟的**上下文对象: 它一析构连接就断 (连着队列里还没送到的
             * 那几个也一起作废)。不挂的话第一趟那两个会活到第二趟, 而它们捕获的 ready/got/loop
             * 早就随栈没了 —— 第二趟的信号打上去就是悬垂引用 (症状是"第 2 趟: 2 ready")。 */
            QObject scope;
            QObject::connect(&meter, &PowerMeter::readingReady, &scope, [&](double w) {
               ready++; got = w; loop.quit();
            });
            QObject::connect(&meter, &PowerMeter::readingFailed, &scope, [&](const QString &m) {
               failed++; fail = m; loop.quit();
            });
            QTimer::singleShot(5000, &loop, &QEventLoop::quit);

            meter.requestReading();
            loop.exec();

            char buf[200];
            std::snprintf(buf, sizeof(buf), "第 %d 趟: %d ready, %d failed, %s", round, ready,
                          failed, fail.isEmpty() ? "-" : fail.toUtf8().constData());
            /* 「连接上了但读不到数」在这两条上现形: ready 是 0 (而 open() 刚报过成功) */
            check(ready == 1, "exactly one reading came back", buf);
            check(!std::isnan(got) && got >= -1e-12, "the reading is a plausible wattage", buf);

            meter.close();
            check(!meter.isOpen(), "close() leaves it closed");
         };

         session(1);
         session(2);
      }
      return;
   }

   /* ---- 没插表头: 该报错的地方必须报错, 而且必须快 ---- */
   com.destroy();
   CoUninitialize();

   caseBegin("ophir: no device attached -- fails cleanly, does not hang");
   {
      OphirMeter meter;
      check(meter.kind().contains(QStringLiteral("Ophir")), "kind() names the device");
      check(!meter.isOpen(), "not open before open()");

      /* 没打开就请求读数: 接口约定是**恰好回一次**, 不能一个都不回 */
      int     failed = 0;
      QString fail;
      QObject::connect(&meter, &PowerMeter::readingFailed, [&](const QString &m) {
         failed++; fail = m;
      });
      meter.requestReading();
      check(failed == 1, "requestReading() while closed answers exactly once",
            fail.toStdString());

      QElapsedTimer t;
      t.start();
      QString err2;
      const bool opened = meter.open(&err2);
      const qint64 ms = t.elapsed();

      if (opened)
      {
         /* 跑到这儿说明表头其实插着 (上面那趟和这趟之间插上的), 不算失败 */
         std::printf("  INFO [%s] a head appeared mid-run; skipping the absent-device checks\n",
                     g_case);
         meter.close();
         return;
      }

      check(!err2.isEmpty(), "open() said why it failed");
      check(!meter.isOpen(), "isOpen() stays false after a failed open");

      /* 12s 是 open() 自己的天花板。没设备时它是**立刻**失败的, 不该真等那么久 ——
       * 这一条挡的是"没设备变成了等超时", 那样每次都白搭 12 秒 */
      char buf[128];
      std::snprintf(buf, sizeof(buf), "took %lld ms", (long long)ms);
      check(ms < 4000, "the failure came back promptly, not on the 12s cap", buf);

      /* 失败之后线程有没有收干净 —— 收不干净的话第二次就起不来了 */
      QString err3;
      const bool again = meter.open(&err3);
      check(!again && !meter.isOpen(), "a second open() also fails cleanly (thread reaped)",
            err3.toStdString());

      meter.close();      /* 没收干净的话这里会卡 5 秒再走那条"放手"的路 */
   }
}

/* ---------------------------------------------------------------- 连续读数 */

/* 独立功率计窗口那个「连续读数」的台架: 一个 MeterLog + 一个 FakeMeter, 时钟手拨。
 * 顺序与 Rig::stepOnce 一致 —— 先让采集器看一眼表 (决定发不发), 再放回包 (等价于"硬件"回话)。 */
struct MeterRig
{
   FakeMeter meter;
   MeterLog  log;
   int64_t   now = 5000;

   explicit MeterRig(int latency_ms = 60)
   {
      meter.setLatency(latency_ms);
      meter.open(nullptr);
      log.tick(now);              /* 先把钟对齐, 再挂源 (与 Rig 构造同一个理由) */
      log.setSource(&meter);
   }

   void step(int dt = 20)
   {
      meter.setNow(now);
      log.tick(now);
      meter.pump(now);
      now += dt;
   }

   void run(int64_t ms, int dt = 20)
   {
      const int64_t stop = now + ms;
      while (now < stop)
         step(dt);
   }
};

static void test_meterlog()
{
   caseBegin("meterlog: 到点才发 —— 一个间隔一个请求, 不等就是不发");
   {
      MeterRig r;              /* 往返 60 */
      QString e;
      r.log.setInterval(200);
      check(r.log.start(200, &e), "start()", e.toStdString());
      checkEq(r.log.intervalMs(), 200, "interval kept");

      /* 按下去那一刻就发第一个 (不空等一个间隔), 但**下一拍不许再发** */
      r.step(60);
      checkEq(r.meter.requests(), 1, "第一个请求发出去了");
      checkEq(r.meter.readings(), 0, "回话还没到 (往返 60)");
      check(r.log.pending(), "有一个未决请求在飞");

      r.step(60);
      checkEq(r.meter.readings(), 1, "回话到了");
      checkEq(r.log.count(), 1, "记下第一笔");

      /* 回话驱动排下一次: 两笔之间的间隔 = 间隔 + 往返 (再算上钟的粒度 60)。
       * **绝不是每拍一笔** —— 那正是一个未决请求的约束下不能做的事 */
      r.run(3000);
      const int n = r.log.count();
      check(n >= 8, "采到了一串");

      int too_close = 0, too_far = 0;
      for (int i = 1; i < n; i++)
      {
         const int64_t d = r.log.samples()[i].ms - r.log.samples()[i - 1].ms;
         if (d < 200)
            too_close++;
         if (d > 200 + 2 * 60)
            too_far++;
      }
      checkEq(too_close, 0, "没有哪两笔挤得比间隔还近");
      checkEq(too_far, 0, "也没有哪两笔隔得超出 间隔 + 往返 + 一拍钟");
      checkEq(r.meter.overlaps(), 0, "从不有两个未决请求同时压在一个源上");
   }

   caseBegin("meterlog: 未决期间再拨多少拍也不发第二个 (往返比间隔长也一样)");
   {
      /* 往返 500 > 间隔 20: 固定节拍的做法会在这里堆出一串请求 */
      MeterRig r(500);
      QString e;
      r.log.setInterval(20);
      r.log.start(20, &e);

      r.run(2000, 20);
      check(r.log.count() >= 3, "还是采到了数 (节奏里有往返时间, 这是诚实的记法)");
      checkEq(r.meter.overlaps(), 0, "没有因为间隔短就堆请求");
      check(r.log.count() <= 5, "2000ms / (500+20) 大约就是这么多笔, 不是 100 笔");
   }

   caseBegin("meterlog: 换源 —— 旧源迟到的回话被丢掉, 缓冲清空");
   {
      MeterRig r(500);
      QString e;
      r.log.setInterval(200);
      check(r.log.start(200, &e), "start()", e.toStdString());
      r.step(20);                                 /* 发出第一个, 500ms 后才回 */

      checkEq(r.meter.requests(), 1, "旧源那儿有一个在飞");
      const int64_t handed_over_at = r.now;

      FakeMeter other;                            /* 新源, 快得多 */
      other.setLatency(1);
      other.open(nullptr);

      r.log.setSource(&other);
      checkEq(r.log.count(), 0, "缓冲清空 (一条曲线只画一个源)");
      check(!r.log.pending(), "那一个未决请求作废了");

      /* 旧源那一份现在才回来。**必须被丢掉**: 它是另一个东西采的数 */
      r.meter.pump(handed_over_at + 1000);
      checkEq(r.meter.readings(), 1, "旧源确实回了一份 (所以下面这一条才有意义)");
      checkEq(r.log.count(), 0, "旧源迟到的回话被丢掉 (sender() 不是当前源)");

      /* 新源照常喂数。这一步得自己拨 —— 台架里 pump 的是老那一个 */
      for (int k = 0; k < 20; k++)
      {
         other.setNow(r.now);
         r.log.tick(r.now);
         other.pump(r.now);
         r.now += 20;
      }
      check(r.log.count() > 0, "新源在喂数");
      check(r.log.source() == &other, "当前源就是新的那一个");
   }

   caseBegin("meterlog: 环形缓冲 —— 到容量丢最旧的那个");
   {
      MeterRig r(1);
      QString e;
      /* 窗口放到最大: 采满 20000 笔要模拟 10 分钟, 而缺省窗口只有 5 分钟 —— 不放大的话
       * 先到的是窗口, 这一条测的就成了别的东西 (窗口那一条在下面另有一个用例) */
      r.log.setWindowMinutes(MeterLog::kMaxWindowMinutes);
      r.log.setInterval(MeterLog::kMinIntervalMs);
      r.log.start(MeterLog::kMinIntervalMs, &e);
      check(!r.log.full(), "刚打开的时候没满");

      /* 记下每一笔的 ms, 于是"第一个该丢的是谁"是算出来的, 不是猜的 */
      QVector<int64_t> seen;
      QObject::connect(&r.log, &MeterLog::sampleAdded, [&] {
         if (!r.log.samples().isEmpty())
            seen.append(r.log.samples().last().ms);
      });

      const int want = MeterLog::kCapacity + 50;
      int guard = 0;
      while (seen.size() < want && guard++ < want * 4)
         r.step(30);

      check(seen.size() >= want, "确实采够了那么多个 (采 20050 个, 缓冲只有 20000)");
      checkEq(r.log.count(), MeterLog::kCapacity, "缓冲停在容量上, 不是无限涨");
      /* 满了这件事**必须能问出来**: 屏幕上那条曲线在丢数的时候看着照旧很健康 */
      check(r.log.full(), "full() 说得出'现在满了, 再采就要丢最旧的'");
      checkEq((long long)r.log.samples().first().ms, (long long)seen[50],
              "留在最前面的正是第 51 笔 —— 丢的只能是最旧的");
      checkEq((long long)r.log.samples().last().ms, (long long)seen.last(),
              "最后一笔就是刚采到的那个");
   }

   caseBegin("meterlog: 平均 —— 一笔采样要 N 个读数, 少一个都不算数");
   {
      MeterRig r(20);
      QString e;

      checkEq(r.log.average(), 1, "缺省是每次都要 (1)");
      r.log.setAverage(4);
      checkEq(r.log.average(), 4, "setAverage 记住了");
      r.log.setAverage(0);
      checkEq(r.log.average(), 1, "0 夹到 1");
      r.log.setAverage(100000);
      checkEq(r.log.average(), MeterLog::kMaxAverage, "太大夹到 kMaxAverage");
      r.log.setAverage(4);

      r.log.setInterval(200);
      check(r.log.start(200, &e), "start()", e.toStdString());

      /* 四个**不同的**数: 求平均与"只留最后一个"在同一个数上看不出区别 */
      const double v[4] = { 1.0, 2.0, 3.0, 4.0 };
      for (int i = 0; i < 4; i++)
      {
         r.step();                       /* 这一拍把第 i+1 个子读数发出去 */
         r.meter.setValue(v[i]);         /* 它回来的就是这个数 */
         r.step();                       /* 回话到, 累加进手上这一批 */
      }

      checkEq(r.meter.requests(), 4, "一笔采样发了 4 个请求");
      checkEq(r.log.count(), 1, "4 个读数只记成一笔");
      checkEq(r.log.stats().n, 1, "这一笔是 ok 的");
      checkNear(r.log.stats().last, 2.5, "记的是那 4 个的平均 (1+2+3+4)/4");

      /* N 次里有一次没读回来 -> **这一笔作废** (与扫描那个点读不到时同一个口径:
       * 拿半边的数求平均是编出来的, 而它在曲线上和别的点长得一模一样)。
       * 两条都得验: 第一个子读数就失败, 与攒到一半才失败 */
      MeterRig f(20);
      f.log.setAverage(4);
      f.log.setInterval(200);
      f.log.start(200, &e);
      checkEq(f.log.count(), 0, "刚开始一笔都没有");
      f.meter.failNext();                  /* 第 1 个子读数就让它失败 */
      f.run(100);
      checkEq(f.log.count(), 1, "失败也算一笔 (ok=false), 不是不记");
      checkEq(f.log.stats().n, 0, "没读回来的不算进统计");
      check(!f.log.samples().last().ok, "这一笔是 ok=false");

      MeterRig g(20);
      g.log.setAverage(4);
      g.log.setInterval(200);
      g.log.start(200, &e);
      g.step();                            /* 发第 1 个子读数 */
      g.step();                            /* 回来了, 攒进 1 个 (还差 3 个) */
      checkEq(g.log.count(), 0, "没凑够 N 个, 一笔都不记");
      g.meter.failNext();                  /* 第 2 个让它失败 */
      g.step();                            /* 发第 2 个 */
      g.step();                            /* 失败回来了 */
      checkEq(g.log.count(), 1, "攒到一半失败 → 这一笔作废 (ok=false)");
      checkEq(g.log.stats().n, 0, "攒着的那半份一起丢掉, 没有混进统计");
      check(!g.log.samples().last().ok, "这一笔是 ok=false");
      checkEq(g.meter.overlaps(), 0, "全程没有重叠请求");
   }

   caseBegin("meterlog: 文件头那几行 —— 是谁采的 / 什么单位 / 什么配置");
   {
      /* 一个"单位认不出来"的源: 真机判不出来时就是空 (powermeter.h 的 unit()) */
      struct Unitless : FakeMeter
      {
         QString unit() const override { return QString(); }
         QStringList configLines() const override
         {
            return QStringList{} << QStringLiteral("meter_mode=Unknown")
                                 << QStringLiteral("meter_wavelength=1064");
         }
      };

      Unitless src;
      src.open(nullptr);

      const QStringList ml = meterMetaLines(&src);
      checkEq((long long)ml.size(), 4, "来源 + 单位 + 它自己报的那两行");
      check(ml[0] == QStringLiteral("meter_source=fake"), "来源那个键", ml[0].toStdString());
      check(ml[1] == QStringLiteral("meter_unit=unknown"),
            "认不出来就写 unknown —— 不许替它写一个 W", ml[1].toStdString());
      check(unitLabel(&src) == QStringLiteral("单位不明"), "界面上那一句",
            unitLabel(&src).toStdString());
      check(unitLabel(nullptr) == QStringLiteral("单位不明"), "没有源也是这一句");
      check((long long)meterMetaLines(nullptr).size() == 0, "没有源就一行都不写");

      /* 缺省单位是 W: 三个模拟源按定义就是 (CSV 那一列本来就叫 watts) */
      FakeMeter plain;
      check(meterMetaLines(&plain).at(1) == QStringLiteral("meter_unit=W"),
            "模拟源照旧是 W", meterMetaLines(&plain).at(1).toStdString());
      check(unitLabel(&plain) == QStringLiteral("W"), "unitLabel 就是那个字");

      QTemporaryDir dir;
      check(dir.isValid(), "temp dir");
      const QString csv = dir.filePath(QStringLiteral("meta.csv"));

      MeterRig r(20);
      r.log.setMeta(QStringList{} << QStringLiteral("meter_source=fake")
                                 << QStringLiteral("meter_unit=W")
                                 << QStringLiteral("meter_interval_ms=200")
                                 << QStringLiteral("meter_avg=1"));
      QString err;
      check(r.log.beginRecord(csv, &err), "beginRecord", err.toStdString());
      r.log.start(200, &err);
      r.run(600);
      r.log.stop();
      r.log.endRecord();

      QFile f(csv);
      check(f.open(QIODevice::ReadOnly | QIODevice::Text), "read it back");
      const QString text = QString::fromUtf8(f.readAll());
      f.close();

      const QStringList lines = text.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
      check(lines.first() == QStringLiteral("# meter_source=fake"),
            "第一行就是 meta (在表头之前)", lines.first().toStdString());
      check(text.contains(QStringLiteral("# meter_avg=1\n")), "每一行都带 `# `");
      checkEq((long long)lines.size(), 5 + r.log.count(), "行数 = 4 行 meta + 表头 + 样本");
      check(lines.at(4) == QStringLiteral("unix_ms,elapsed_ms,watts,ok"),
            "列表头照旧逐字没动, 单位改记在上面那几行里", lines.at(4).toStdString());

      /* 导出那份**也要**带: 它是个独立文件, 换个地方打开时上面那些字一个都不能少 */
      const QString dump = dir.filePath(QStringLiteral("meta_dump.csv"));
      check(r.log.saveBuffer(dump, &err), "saveBuffer", err.toStdString());
      QFile d(dump);
      check(d.open(QIODevice::ReadOnly | QIODevice::Text), "read the dump");
      check(QString::fromUtf8(d.readAll()).contains(QStringLiteral("# meter_unit=W\n")),
            "导出那份头上也有");
   }

   caseBegin("meterlog: 统计 —— ok 的那些才算, 标准差是样本标准差");
   {
      MeterRig r;
      /* 直接喂已知数 (跟随模式那条路), 统计是纯算术, 不掺时序 */
      for (double v : {1.0, 2.0, 3.0, 4.0})
         r.log.addFollowSample(1000 + (int64_t)v, v);

      const MeterLog::Stats s = r.log.stats();
      checkEq(s.n, 4, "n");
      checkNear(s.min, 1.0, "min");
      checkNear(s.max, 4.0, "max");
      checkNear(s.last, 4.0, "last");
      checkNear(s.mean, 2.5, "mean");
      /* 1,2,3,4 -> 样本方差 = (2.25+0.25+0.25+2.25)/3 = 5/3 */
      checkNear(s.sd, std::sqrt(5.0 / 3.0), "sample sd (除以 n-1)");

      /* 一个 ok=false 不许进统计, 也不许把 last 改掉 */
      MeterLog::Sample bad;
      bad.ms = 9999;
      bad.ok = false;
      r.log.addFollowSample(bad.ms, 0.0);      /* addFollowSample 一律算 ok, 这里另走超时那条路 */
      const MeterLog::Stats s2 = r.log.stats();
      checkEq(s2.n, 5, "跟随点全都算 ok (addFollowSample 的语义)");

      /* 单笔的 sd 是 0, 不是 NaN —— NaN 会一路糊到界面上 */
      MeterLog empty;
      checkNear(empty.stats().sd, 0.0, "没有样本时 sd = 0");
      checkEq(empty.stats().n, 0, "没有样本时 n = 0");
   }

   caseBegin("meterlog: 看门狗 —— 超时记一笔 ok=false, 并且停在那儿等");
   {
      /* 往返长过一个数量级: 永远回不来 */
      MeterRig r(60000);
      r.log.setInterval(200);

      QString err;
      int     failed_n = 0;
      QObject::connect(&r.log, &MeterLog::failed, [&](const QString &) { failed_n++; });

      r.log.start(200, &err);
      r.run(4000);        /* 跨过 kTimeoutMs */

      checkEq(r.log.count(), 1, "一笔: 那一个超时的空档");
      check(!r.log.samples().isEmpty() && !r.log.samples().first().ok,
            "那一笔记成 ok=false (与扫描 CSV 的 ok 列同口径)");
      checkEq(failed_n, 1, "报了一次 —— 不是每拍都喊");
      check(r.log.timedOut(), "状态是'卡住了'");
      checkEq(r.meter.requests(), 1, "没有再发第二个请求: 那一个还在源手上");
      checkEq(r.meter.overlaps(), 0, "所以也不会有两个未决请求同时压着");

      r.run(4000);
      checkEq(r.log.count(), 1, "还是那一笔: 采集真的停着, 不是继续往前冲");
      checkEq(r.meter.requests(), 1, "仍然没有第二个请求 (跑了 8 s 也没有)");

      /* 迟到的那一份回来了: 收下它, 并且重新走起来 */
      r.meter.setLatency(1);
      r.meter.setNow(r.now);
      r.meter.pump(r.now + 100000);
      checkEq(r.log.count(), 2, "迟到的回话收下了 —— 那是个真读数");
      check(r.log.samples().last().ok, "记成 ok");
      check(!r.log.timedOut(), "卡住的状态解开了");
      checkEq(r.meter.overlaps(), 0, "全程没有两个未决请求同时存在");

      r.run(1000);
      check(r.log.count() > 2, "之后照常续采");

      /* 「停止」是另一条出路: 卡住时按停止, 再开始就能重新发 */
      MeterRig w(60000);
      w.log.setInterval(200);
      w.log.start(200, &err);
      w.run(4000);
      check(w.log.timedOut(), "第二个台架也卡住了");
      w.log.stop();
      check(!w.log.timedOut() && !w.log.pending(), "「停止」解开了那个未决请求");
      w.meter.setLatency(1);
      w.log.start(200, &err);
      w.meter.setNow(w.now);
      w.run(600);
      check(w.log.count() > 1, "重新「开始」之后又能采了");
   }

   caseBegin("meterlog: setHold —— 停发, 放开之后从当时重排 (不补采欠下的)");
   {
      MeterRig r(20);
      r.log.setInterval(200);
      QString e;
      r.log.start(200, &e);

      r.run(600);
      const int before = r.log.count();
      /* 数"发出去几个"而不是"收回来几个": 让位那一刻可能正好有一个在飞, 它的回话
       * 到了也不算违规 —— 违规的是**又发**一个 */
      const int req_before = r.meter.requests();
      check(before >= 2, "先采到几个数");

      r.log.setHold(true);
      check(r.log.running(), "hold 期间 running() 照旧是 true (还在采, 只是让位)");
      check(!r.log.issuing(), "issuing() 才是'真的在发' —— 扫描那条闸看的是它");
      r.run(2000);
      checkEq(r.meter.requests(), req_before, "hold 期间一个请求都不发");
      check(r.log.count() <= before + 1, "计数也不再涨 (最多是让位那一刻已经在飞的那一个)");

      const int held_ms = r.log.count();
      r.log.setHold(false);
      r.step();
      checkEq(r.log.count(), held_ms, "放开之后第一拍就发, 不是又空等一个间隔");

      r.run(2000);
      /* 不补采: 2000ms 的 hold 里"欠下"的十个间隔, 放开之后只按正常节奏走 */
      check(r.log.count() - held_ms <= 12,
            "欠下的那些没有被补采回来 (补出来的是编的)");
      checkEq(r.meter.overlaps(), 0, "全程没有重叠请求");
   }

   caseBegin("meterlog: CSV —— 表头逐字固定, 行数与样本数一致, 追加不覆盖");
   {
      QTemporaryDir dir;
      check(dir.isValid(), "temp dir");
      const QString csv = dir.filePath(QStringLiteral("m.csv"));

      /* 行格式逐字比 —— 列宽与顺序是这个文件对外的全部约定 */
      MeterLog::Sample s;
      s.ms = 1234;
      s.watts = 1.5;
      s.ok = true;
      check(MeterLog::csvHeaderLine() == QStringLiteral("unix_ms,elapsed_ms,watts,ok\n"),
            "表头逐字固定");
      check(MeterLog::csvRowLine(s, 1000) == QStringLiteral("1234,234,1.5,1\n"),
            "一行 = unix_ms,elapsed_ms,watts,ok", MeterLog::csvRowLine(s, 1000).toStdString());

      MeterLog::Sample bad;
      bad.ms = 1234;
      bad.ok = false;
      check(MeterLog::csvRowLine(bad, 1000) == QStringLiteral("1234,234,,0\n"),
            "没读到的那些 watts 列是空的, ok=0 (不是 0 W)",
            MeterLog::csvRowLine(bad, 1000).toStdString());

      MeterRig r(20);
      r.log.setInterval(200);
      QString err;
      check(r.log.beginRecord(csv, &err), "beginRecord", err.toStdString());
      check(r.log.recording(), "recording()");

      r.log.start(200, &err);
      r.run(1200);
      const int n1 = r.log.count();
      check(n1 >= 3, "采到几个数");
      checkEq(r.log.written(), n1, "每一笔都落盘了");
      r.log.stop();
      r.log.endRecord();
      check(!r.log.recording(), "endRecord 之后不再写");

      {
         QFile f(csv);
         check(f.open(QIODevice::ReadOnly | QIODevice::Text), "read it back");
         const QString text = QString::fromUtf8(f.readAll());
         const QStringList lines = text.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
         checkEq(lines.size(), n1 + 1, "行数 = 表头 + 样本数");
         check(lines.first() == QStringLiteral("unix_ms,elapsed_ms,watts,ok"),
               "第一行是表头", lines.first().toStdString());
         /* 表头只许出现一次 */
         check(text.count(QStringLiteral("unix_ms")) == 1, "表头只有一个");
      }

      /* 同一个路径再按一次「开始」: **接着写**, 不覆盖 (覆盖是没法撤销的) */
      check(r.log.beginRecord(csv, &err), "beginRecord again on the same path", err.toStdString());
      r.log.start(200, &err);
      r.run(600);
      r.log.stop();
      r.log.endRecord();

      {
         QFile f(csv);
         check(f.open(QIODevice::ReadOnly | QIODevice::Text), "read it back again");
         const QString text = QString::fromUtf8(f.readAll());
         const QStringList lines = text.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
         check(text.count(QStringLiteral("unix_ms")) == 1, "第二段没有再写一个表头");
         checkEq(lines.size(), n1 + 1 + r.log.count() - n1, "第二段的数接着写在同一份后面");
         check(lines.size() > n1 + 1, "文件确实变长了, 而不是被截断重来");
      }

      /* 写不进去: 父目录是个文件 -> false + 原因, 且不抛 */
      const QString blocker = dir.filePath(QStringLiteral("blocker"));
      {
         QFile b(blocker);
         check(b.open(QIODevice::WriteOnly), "make a file to block the path");
         b.write("x");
      }
      QString why;
      check(!r.log.beginRecord(blocker + QStringLiteral("/no.csv"), &why),
            "路径写不进去 → beginRecord 返回 false");
      check(!why.isEmpty(), "并且给了一句原因", why.toStdString());
      check(!r.log.recording(), "失败之后没有半开的文件");

      /* saveBuffer: 整份导出, 不动正在记录的那份文件 */
      check(r.log.beginRecord(csv, &err), "record into csv again");
      const QString dump = dir.filePath(QStringLiteral("dump.csv"));
      check(r.log.saveBuffer(dump, &err), "saveBuffer", err.toStdString());
      check(r.log.recording(), "saveBuffer 没有把正在记录的那份关掉");

      QFile d(dump);
      check(d.open(QIODevice::ReadOnly | QIODevice::Text), "read the dump");
      const QStringList dl = QString::fromUtf8(d.readAll()).split(QLatin1Char('\n'),
                                                                Qt::SkipEmptyParts);
      checkEq(dl.size(), r.log.count() + 1, "导出 = 表头 + 缓冲里全部的点");
   }

   caseBegin("meterlog: 源没打开 / 没给文件名 —— 都是 false + 原因, 不是半开的状态");
   {
      MeterLog log;
      FakeMeter shut;                    /* 没 open() */

      log.setSource(&shut);
      QString err;
      check(!log.start(200, &err), "源没打开 → start 拒绝");
      check(!err.isEmpty(), "给了原因", err.toStdString());
      check(!log.running(), "没有半开着");

      /* 一个请求都没发出去 —— 拒绝必须是"什么都没干", 不是"发了一半才发现" */
      checkEq(shut.readings(), 0, "被拒绝时一个请求都没发");

      check(!log.beginRecord(QString(), &err), "空路径 → false");
      check(!err.isEmpty(), "也给了原因", err.toStdString());
   }

   /* ------------------------------------------------- 曲线时长窗 (2026-09-29) */

   caseBegin("meterlog: 曲线时长 —— 缺省 5 分钟, 越界夹回量程");
   {
      MeterLog log;
      checkEq(log.windowMinutes(), MeterLog::kDefaultWindowMinutes, "缺省就是 5 分钟");
      checkEq(log.windowMinutes(), 5, "缺省那个数是 5 (与屏幕上写的那个一致)");

      log.setWindowMinutes(0);
      checkEq(log.windowMinutes(), 1, "0 夹到最小 (没有'不限'这一档)");
      log.setWindowMinutes(999);
      checkEq(log.windowMinutes(), 120, "太大夹到最大");
      log.setWindowMinutes(-7);
      checkEq(log.windowMinutes(), 1, "负数也夹到最小");
      log.setWindowMinutes(7);
      checkEq(log.windowMinutes(), 7, "量程内照记");
      checkEq(log.count(), 0, "空缓冲上改窗口不出事");
   }

   caseBegin("meterlog: 时间窗 —— 到点就丢最旧的 (该留谁是一笔一笔算出来的)");
   {
      MeterLog log;
      log.setWindowMinutes(1);                     /* 60000 ms */
      checkEq((long long)log.windowMinutes(), 1, "窗口 1 分钟");

      /* 记在 **sampled** 上, 不是 sampleAdded: 后者裁一次窗也要喊一次, 那样记下来的笔数
       * 会比真采到的多 (这个用例里就多一笔), 于是"该留谁"的算式整个偏一格 */
      QVector<int64_t> seen;
      QObject::connect(&log, &MeterLog::sampled,
                       [&](int64_t ms, double, bool) { seen.append(ms); });

      const int64_t t0 = 100000;
      const int     n  = 500;                      /* 每 200 ms 一笔 = 100 s 的历史 */
      for (int i = 0; i < n; i++)
         log.addFollowSample(t0 + (int64_t)i * 200, 1.0 + (double)i);

      checkEq(seen.size(), n, "每一笔都进去过 (窗口只丢旧的, 不吞新的)");

      /* "最早那一笔该留到哪儿"是**算出来的**, 与容量那一条同一个手法 */
      int keep = 0;
      while (keep < seen.size() && seen.last() - seen[keep] > 60000)
         keep++;

      check(keep > 0, "确实裁掉了一段 (不然这一条测的是别的东西)");
      checkEq((long long)log.count(), (long long)(seen.size() - keep), "留下来的笔数");
      checkEq((long long)log.samples().first().ms, (long long)seen[keep],
              "最前面那一笔正是算出来的那一个");
      checkEq((long long)log.samples().last().ms, (long long)seen.last(),
              "最后一笔就是刚采到的");
      check(!log.full(), "裁它的是时间窗, 不是容量");
      checkEq(log.stats().n, log.count(), "统计只数窗内的 —— 它就跟着成了窗内统计");

      /* 改回大窗口: **已经丢掉的回不来** (内存里真的没了), 这是有意的取舍 */
      log.setWindowMinutes(2);
      checkEq((long long)log.count(), (long long)(seen.size() - keep),
              "改大窗口并不会把丢掉的那些找回来");
   }

   caseBegin("meterlog: 时间窗比容量先到 —— 缺省参数下裁它的是窗不是容量");
   {
      MeterRig r(20);
      QString e;
      r.log.setInterval(200);
      check(r.log.start(200, &e), "start()", e.toStdString());

      r.run(400000, 20);                        /* 模拟 400 s ≈ 6.7 分钟 > 缺省窗口 5 分钟 */

      check(r.log.count() > 0, "采到了数");
      check(r.log.count() < MeterLog::kCapacity, "离容量远着 (5 分钟 × 200 ms 只有 1500 笔)");
      check(!r.log.full(), "full() 是假的 —— 裁它的是时间窗");

      /* 缺省占的是 5 分钟那一档 (这一条跑的就是它) */
      const int64_t win  = (int64_t)MeterLog::kDefaultWindowMinutes * 60000;
      const int64_t span = r.log.samples().last().ms - r.log.samples().first().ms;
      check(span <= win, "留下来的不超过窗口那么多");
      check(span > win - 1000, "而且是真的铺满了那个窗口 (不是早早就停了)");
   }

   caseBegin("meterlog: 裁窗写在 append 之后 —— 超窗的那些当帧就没了, 基准也不动");
   {
      QTemporaryDir dir;
      check(dir.isValid(), "temp dir");
      const QString csv = dir.filePath(QStringLiteral("mt0.csv"));

      MeterRig r(20);
      QString e;
      r.log.setWindowMinutes(1);
      r.log.setInterval(200);
      check(r.log.beginRecord(csv, &e), "beginRecord", e.toStdString());
      check(r.log.start(200, &e), "start()", e.toStdString());

      r.step();                                  /* 发第一个 */
      r.step();                                  /* 回话到: 第一笔落进缓冲与文件 */
      checkEq(r.log.count(), 1, "第一笔到了");
      const int64_t first_ms = r.log.samples().first().ms;

      /* 一次拨两分钟。真机上这就是"表头拔了 / 采集停了一阵" */
      r.step(120000);
      r.step();                                  /* 这一拍的 tick 才看得见新时刻, 于是发出下一笔 */
      r.step();                                  /* 它回来 */

      /* 超窗的那些**在这一笔到齐的那一刻**就该没了, 不是等到下一笔 —— 裁在 append 之前的话
       * 基准是上一笔, 这一整批旧数会多留一拍 (屏幕上还在画、统计里还在数) */
      checkEq(r.log.count(), 1, "超窗的那些当帧就丢了");
      check((long long)r.log.samples().first().ms > (long long)first_ms,
            "留下的只有刚到的这一笔");

      const int64_t last_ms = r.log.samples().last().ms;
      r.log.stop();
      r.log.endRecord();

      std::string text;
      QString err;
      check(readCsvText(csv, &text, &err), "read it back", err.toStdString());

      /* 文件里那些行是一笔一 flush 写下的, 所以基准被搬过的话, 后一行会当场从新基准重算 */
      const QStringList lines = QString::fromUtf8(text.c_str())
                                   .split(QLatin1Char('\n'), Qt::SkipEmptyParts);
      check(lines.size() >= 3, "表头 + 两行数据", text.substr(0, 200));

      const QStringList first_cols = lines.value(1).split(QLatin1Char(','));
      checkEq(first_cols.value(1).toLongLong(), 0, "第一行数据行的 elapsed 是 0");

      const QStringList last_cols = lines.last().split(QLatin1Char(','));
      checkEq(last_cols.value(1).toLongLong(), last_ms - first_ms,
              "最后一行的 elapsed 仍然从**第一笔**算起 (断了一大段也没把 m_t0 搬走)");
   }

   caseBegin("meterlog: sampled 只在真有新采样时喊 (清空与裁窗都不算)");
   {
      MeterLog log;
      log.setWindowMinutes(1);

      int fired = 0;
      int added = 0;
      QObject::connect(&log, &MeterLog::sampled,
                       [&](int64_t, double, bool) { fired++; });
      QObject::connect(&log, &MeterLog::sampleAdded, [&] { added++; });

      log.addFollowSample(1000, 1.0);
      checkEq(fired, 1, "塞一笔 → 喊一次 sampled");
      log.addFollowSample(2000, 1.0);
      checkEq(fired, 2, "再塞一笔 → 再喊一次");

      log.clear();
      checkEq(fired, 2, "clear() 不喊 sampled (那不是一个新到的采样)");
      checkEq((long long)log.count(), 0, "clear 之后缓冲是空的");
      check(added >= 3, "但 clear 照旧喊 sampleAdded (屏幕要立刻变空)");

      log.addFollowSample(3000, 1.0);
      checkEq(fired, 3, "清空之后再塞一笔照旧喊");

      /* 裁窗也一样。**这一条最要紧**: 拿一批旧样本 (还都带着 ok=true) 去凑一个扫描点,
       * 是安静地出一个错的数 */
      log.setWindowMinutes(2);                   /* 先把窗口放大, 让下面那 400 笔一笔不丢 */
      for (int i = 0; i < 400; i++)
         log.addFollowSample(10000 + (int64_t)i * 200, 1.0);

      const int before_fired = fired;
      const int before_added = added;
      const int before_count = log.count();

      log.setWindowMinutes(1);                   /* 立刻裁掉一大段 */
      check(log.count() < before_count, "确实裁掉了");
      checkEq(fired, before_fired, "裁窗不喊 sampled");
      check(added > before_added, "但它照旧喊 sampleAdded (曲线当帧就跟着缩)");
   }
}

/* ------------------------------------------------- 通讯健康 (2026-09-22) */

/* 这一组测的是**上位机自己看到的东西**: 帧够不够 (comm_bad_from)、AL 码怎么念 (al_code_text)、
 * 报警码从哪一路来 (err_code_from), 以及两族措辞不许混。
 *
 * 与 test_origin 同一个处境: 真正把这些数**算出来**的地方 (em__cycle 的短帧降级、TxPDO 追加、
 * em_al_status 的取值、帧间隔统计) 全在 motor_api 的 .c 与 ecatworker.cpp 里, 而 scan_selftest
 * 一个都不编 —— 这里能钉住的只有"给定这些数, 结论对不对"。哪一半只有硬件能验, 见
 * docs/scan_sweep.md §30。 */
static void test_bushealth()
{
   auto hasq = [](const QString &s, const char *w) {
      return s.contains(QString::fromUtf8(w));
   };

   caseBegin("通讯: 帧够不够 (边界逐条钉住, 一个 >= 写成 > 就是永远不报警或一直报警)");
   {
      const int L = HMI_BAD_WKC_LIMIT;

      /* 好帧: 不管累计了多少坏帧, 只要这一帧够就不是 comm_bad */
      check(!ecatcmd::comm_bad_from(7, 7, 0, L),  "刚好够");
      check(!ecatcmd::comm_bad_from(8, 7, 99, L), "够帧时坏帧计数不作数 (计数本身就该归零)");

      /* 坏帧: 差一帧不算, 到限额才算 */
      check(!ecatcmd::comm_bad_from(6, 7, L - 1, L), "限额减一 → 还不够");
      check(ecatcmd::comm_bad_from(6, 7, L, L),      "正好到限额 → 报警 (边界**含**)");
      check(ecatcmd::comm_bad_from(6, 7, L + 1, L),  "超过限额 → 报警");

      /* expected <= 0 = SOEM 还没算出期望值 (没进 OP / 没建映射)。
       * 这时 wkc 恒为 0, 拿它判会把**每一次连接**都记成一串坏帧 */
      check(!ecatcmd::comm_bad_from(0, 0, 999, L),  "期望值未知 → 不报警");
      check(!ecatcmd::comm_bad_from(0, -1, 999, L), "期望值是负数 → 也不报警");

      /* 阈值 <= 0 是个非法值, 不是"永不报警"以外的任何意思 —— 但不能返回真 */
      check(!ecatcmd::comm_bad_from(0, 7, 999, 0),  "阈值 0 → 不报警");
      check(!ecatcmd::comm_bad_from(0, 7, 999, -5), "负阈值 → 不报警");
   }

   caseBegin("通讯: AL 状态码说人话 (0x001B 是「主站喂帧超时」, 认错就查错方向)");
   {
      check(hasq(ecatcmd::al_code_text(8, 0x001B), "看门狗"), "0x001B 点名看门狗");
      check(hasq(ecatcmd::al_code_text(8, 0x001B), "帧"),     "并把「喂帧」这件事说出来");
      check(hasq(ecatcmd::al_code_text(8, 0x001E), "输入配置"), "0x001E");
      check(hasq(ecatcmd::al_code_text(4, 0x0030), "DC"),     "0x0030 提到 DC");

      /* 码要照实写出来 (操作员拿它去对 SOEM 的打印), 且与相邻的码不许抄串 */
      check(hasq(ecatcmd::al_code_text(8, 0x001B), "001B"), "十六进制照写");
      check(!hasq(ecatcmd::al_code_text(8, 0x001B), "001E"), "相邻的码不许抄串");

      /* 表外的码不许猜成"未知故障": 照实报十六进制 */
      check(hasq(ecatcmd::al_code_text(8, 0x00AB), "00AB"), "表外码照实写");
      check(!hasq(ecatcmd::al_code_text(8, 0x00AB), "看门狗"), "表外码不许借用别人的名字");

      /* AL 状态名: 8 = OP。**state <= 0 是"没读到"**, 不许说成 INIT (0 不是合法 AL 状态) */
      check(hasq(ecatcmd::al_code_text(8, 0), "OP"),       "8 = OP");
      check(hasq(ecatcmd::al_code_text(4, 0), "SAFE-OP"),  "4 = SAFE-OP");
      check(hasq(ecatcmd::al_code_text(0, 0), "没读到"),   "0 = 没读到");
      check(!hasq(ecatcmd::al_code_text(0, 0), "INIT"),    "不许把「没读到」说成 INIT");

      /* 码是 0 (无错) 时那一截不出现: 状态栏常态不该挂着 "0x0000 (无错)" */
      check(!hasq(ecatcmd::al_code_text(8, 0), "0x0000"), "无错时不报码");
   }

   caseBegin("603Fh: 两条路挑哪一条 (err_code_from 是唯一一处规则)");
   {
      /* ① 603Fh 在生效 TxPDO 里 (默认就是) -> 那一帧的读数说了算, 与 bit3 同帧到达。
       *    **0x0000 是真实读数**, 不许被当成"没读到" */
      checkEq(ecatcmd::err_code_from(true, 0x0000, HMI_FAULT_CODE_UNREAD, false), 0x0000,
              "映射里读到 0000 = 驱动器说无错");
      checkEq(ecatcmd::err_code_from(true, 0xFF06, HMI_FAULT_CODE_UNREAD, false), 0xFF06,
              "映射里读到 FF06");
      /* 映射里有时 bit3 说什么都不作数 —— 它本来就可能不立 */
      checkEq(ecatcmd::err_code_from(true, 0xFF06, 0xFF02, false), 0xFF06,
              "映射里的读数优先于 SDO 的陈值");

      /* ② 不在映射里 -> 只剩 SDO 那条路, 而它**只在 bit3 立起时才走** */
      checkEq(ecatcmd::err_code_from(false, 0, 0xFF02, true), 0xFF02,
              "不在映射里 + bit3 立着 -> 用 SDO 读到的");
      checkEq(ecatcmd::err_code_from(false, 0, HMI_FAULT_CODE_UNREAD, true),
              HMI_FAULT_CODE_UNREAD, "还没读回来 -> 照实说还没读到");
      checkEq(ecatcmd::err_code_from(false, 0, HMI_FAULT_CODE_FAIL, true),
              HMI_FAULT_CODE_FAIL, "读不到 -> 照实说读不到");

      /* ③ bit3 = 0 且不在映射里: **不许**把 SDO 的陈值放出去 ——
       *    那多半是上一次故障留下的, 显示出来就是"已经清掉的故障还在报" */
      checkEq(ecatcmd::err_code_from(false, 0, 0xFF02, false), HMI_FAULT_CODE_UNREAD,
              "故障位没了 -> 陈值必须作废");
      check(!(ecatcmd::err_code_from(false, 0, 0xFF02, false) > 0),
            "作废之后不许再是个正数 (正数 = 会被 axis_alarm 当成报警)");
   }

   caseBegin("报警判据: 只有码、bit3 没立起来的那一种也必须算报警");
   {
      /* 现场报的正是这一条: 驱动器面板亮着, 界面上什么都不亮。
       * 若 0xFF06 不把 bit3 立起来, 只看 bit3 的灯就永远不会亮 */
      check(ecatcmd::axis_alarm(true, 0xFF06),  "bit3 立着 → 报警");
      check(ecatcmd::axis_alarm(false, 0xFF06), "只有码、bit3 没立 → **也算**报警");
      check(ecatcmd::axis_alarm(true, 0x0000),  "bit3 立着而码是 0000 → 仍算 (故障位本身就是事)");

      /* 0x0000 是"无错误"这个真实读数, 不是报警 */
      check(!ecatcmd::axis_alarm(false, 0x0000), "无错 → 不报警");
      /* 两个哨兵是"不知道", 不许被当成报警 (bit3 会自己说那一拍) */
      check(!ecatcmd::axis_alarm(false, HMI_FAULT_CODE_UNREAD), "还没读到 → 不报警");
      check(!ecatcmd::axis_alarm(false, HMI_FAULT_CODE_FAIL),   "读不到 → 不报警");
   }

   caseBegin("两族措辞不许混: (A) 驱动器自报 vs (B) 上位机自己的帧不够");
   {
      /* 这两件事处置完全不同 —— (A) 查驱动器设置与干扰, (B) 查网线/网卡/本机负载。
       * 混起来就是把人支到错的地方, 而这是两个不同的函数, 很容易在改一处时抄到另一处 */
      BusTelem t;
      t.connected = true;
      t.in_op     = true;
      t.naxis     = 2;
      for (int i = 0; i < 2; i++)
      {
         t.ax[i].valid     = true;
         t.ax[i].mirror_ok = true;
      }

      const QString a = ecatcmd::fault_banner_text(t);      /* (A) */
      const QString b = ecatcmd::comm_banner_text(0, 7, 12, 300, 4, 0, 0);   /* (B) */

      check(!a.isEmpty() && !b.isEmpty(), "两条都出得来");
      check(a != b, "两条横幅不是同一句话");

      /* (A) 说的是驱动器的自报, 要指向驱动器那一侧 */
      check(hasq(a, "6041h"), "(A) 指向驱动器的状态字/故障位");
      /* (B) 说的是本机的帧, 要指向本机与线路那一侧 */
      check(hasq(b, "工作计数器") || hasq(b, "帧"), "(B) 说的是帧");
      check(hasq(b, "300"), "(B) 把最长多久没发帧这个数说出来 —— 它是唯一能对账的数");
      /* (B) 不许借 (A) 的处置办法说话: "查通讯线、干扰源与站号配置" 那句的前提是
       * 驱动器**自报**通讯报警, 而 (B) 讲的是主站自己没发出去 */
      check(!hasq(b, "站号"), "(B) 不许抄 (A) 那句「查站号配置」");

      /* (B) 的措辞要随帧数变 —— 写成常量就没有诊断价值了 */
      const QString b2 = ecatcmd::comm_banner_text(1, 7, 12, 300, 4, 0, 0);
      check(b != b2, "帧数变了, 句子跟着变");

      /* 没量到帧间隔时 (max_gap_ms = 0) 那一截不出现: 不许编一个 0 ms 出来 */
      const QString b3 = ecatcmd::comm_banner_text(0, 7, 12, 0, 0, 0, 0);
      check(!hasq(b3, "0 ms"), "没量到就不提这个数");
   }

   caseBegin("两根轴同一个码: 处置那句只说一遍 (实机见过同一句连着出现两遍)");
   {
      BusTelem t;
      t.connected = true;
      t.in_op     = true;
      t.naxis     = 2;
      for (int i = 0; i < 2; i++)
      {
         t.ax[i].valid      = true;
         t.ax[i].mirror_ok  = true;
         t.ax[i].fault      = true;     /* bit3 立着 */
         t.ax[i].fault_code = 0x0000;   /* 码是好的, 只是故障位还没清 —— 现场报的就是这一拍 */
      }

      const QString s   = ecatcmd::fault_banner_text(t);
      const QString one = QString::fromUtf8(ecatcmd::fault_code_action(0x0000));

      check(!one.isEmpty(), "0x0000 有处置那句话");
      check(s.count(one) == 1, "两根轴同码 → 处置那句只出现一次");

      /* dedupe 只该去掉重复的处置, **不许把"是哪些轴"也吃掉** */
      check(hasq(s, "轴X"), "轴X 要点名");
      check(hasq(s, "轴Y"), "轴Y 要点名");
      check(s.count(QStringLiteral("603Fh")) >= 2, "每根轴各报一次自己的 603Fh");

      /* 两根轴**不同**码时两句都要留下 (dedupe 不能退化成"只说第一根轴的") */
      t.ax[1].fault_code = 0xFF02;
      const QString s2    = ecatcmd::fault_banner_text(t);
      const QString other = QString::fromUtf8(ecatcmd::fault_code_action(0xFF02));

      check(!other.isEmpty(), "0xFF02 有处置那句话");
      check(s2.count(one) == 1 && s2.count(other) == 1, "不同码 → 两句各一次");
   }

   caseBegin("通讯: 节拍那把尺 —— 平均帧周期 (2026-09-24 那条断连反馈)");
   {
      /* 这一组钉的是"整条节拍多快"与"最长一次停了多久"是**两个数**。那一趟里帧是**均匀地**
       * 每 15.9 ms 才发一次 (应为 2.5 ms), 而 max_gap_ms 报不出这件事、屏幕上一个字都没有。
       * 所以 cadence_slow 判的是另一个量, 并且**不许并进 comm_bad_from**: 那条线会去写从站
       * 的 AL 寄存器, 而"本机节拍慢"还不到该动寄存器的程度 —— 它只该让人看见。 */
      check(!ecatcmd::cadence_slow(0), "没量到 (0) → 不报警");
      check(!ecatcmd::cadence_slow(3), "实测的正常 (2.5 ms) → 不报警");
      check(!ecatcmd::cadence_slow(HMI_PERIOD_WARN_MS), "正好压在上限 → 还算正常 (边界含)");
      check(ecatcmd::cadence_slow(HMI_PERIOD_WARN_MS + 1), "过上限 1 ms → 报警");
      check(ecatcmd::cadence_slow(16), "实测的病态 (15.9 ms) → 报警");

      /* 上限跟着圈期走, 不是写死一个数; 而且必须夹在实测的那两个数中间 —— 离哪边太近
       * 都会变成"常在报警"或"永远不报警" */
      check(!ecatcmd::cadence_slow(HMI_LOOP_MS * 3), "上限就是 3 倍圈期");
      check(HMI_PERIOD_WARN_MS > 3 && HMI_PERIOD_WARN_MS < 16,
            "上限落在实测的「正常 2.5」与「病态 15.9」之间");

      /* 措辞: 没量到与正常都**一个字都不出**。与 max_gap_ms 那条同一个规矩 ——
       * 常态不许在屏幕上多出噪声, 也不许编一个 0 ms 出来 */
      check(ecatcmd::cadence_text(0).isEmpty(), "没量到 → 一个字都不出");
      check(ecatcmd::cadence_text(3).isEmpty(), "正常 → 不说");

      const QString slow  = ecatcmd::cadence_text(16);
      const QString limit = QString::number(HMI_PERIOD_WARN_MS);
      check(!slow.isEmpty(), "慢了才出字");
      check(hasq(slow, "16"), "把量到的数说出来");
      check(hasq(slow, limit.toUtf8().constData()), "把上限也说出来 —— 不然这个数没法对账");
      check(hasq(slow, "ms"), "单位带出来");
      check(!hasq(slow, "**"), "字符串里不许出现 **");
      check(!hasq(slow, "Sleep") && !hasq(slow, "节流"),
            "成因不许写进屏幕上的字 (那是 docs/scan_messages.md 的事)");

      /* 电文那一句: 节拍慢要**另起一句**, 不许挤进"本程序最长多久没发帧"那一句里 ——
       * 那个数报不出"每一帧都迟到", 借它的数说话就是说了一句假的 */
      const QString b_slow = ecatcmd::comm_banner_text(0, 6, 12, 8, 0, 0, 16);
      check(hasq(b_slow, "帧周期") && hasq(b_slow, "16"), "节拍慢要单独说出来");
      const QString b_ok = ecatcmd::comm_banner_text(0, 6, 12, 8, 0, 0, 3);
      check(!hasq(b_ok, "帧周期"), "节拍正常就不提这一句");
   }
}

/* ------------------------------------------------- 自动重请求 OP (2026-09-23) */

/* 与 test_bushealth 同一个处境: 真正**动手**的那一段 (em_recover_op) 在 motor_api 的 .c 里
 * 且要链 SOEM, scan_selftest 编不了 —— 这里能钉住的只有"给定这几个数, 该不该动手、该说什么"。
 * 哪一半只有硬件能验, 见 docs/scan_sweep.md §31。 */
static void test_autorecover()
{
   using namespace ecatcmd;

   auto hasq = [](const QString &s, const char *w) {
      return s.contains(QString::fromUtf8(w));
   };

   const int LIM = HMI_GAP_WARN_MS;
   const int ARM = HMI_RECOVER_ARM_FRAMES;
   const int MAXT = HMI_RECOVER_MAX_TRIES;

   /* 三个宏被改成 0 就等于**功能静默消失**: 症状与"从来没写过这个功能"一模一样
    * (永不触发), 而日志里什么都不会说。先钉住它们是正数。 */
   caseBegin("自动恢复: 三个宏不许被改成 0 (改成 0 = 功能静默消失, 与没写一模一样)");
   check(HMI_RECOVER_ARM_FRAMES  > 0, "arm_frames > 0");
   check(HMI_RECOVER_COOLDOWN_MS > 0, "cooldown > 0");
   check(HMI_RECOVER_MAX_TRIES   > 0, "max_tries > 0");
   check(HMI_RECOVER_COOLDOWN_MS > 1000, "冷却要比一轮恢复 (1~3s) 长得多, 否则会连着拉 OP");
   check(HMI_RECOVER_ARM_FRAMES  > HMI_BAD_WKC_LIMIT,
         "arming 必须比「该不该报警」那个 10 帧保守得多 (它要写从站的 AL 寄存器)");

   /* 判据的**次序**是内容: 先报"本机现在就在卡"这条最要紧的结论, 再报"试满了"。 */
   caseBegin("自动恢复: 该不该动手 (顺序 = 内容: MASTER 必须压过 GIVEUP)");
   {
      checkEq(recover_verdict(LIM, LIM, ARM, ARM, 0, MAXT, false), RECOVER_TRY,
              "刚好到阈值 (50) → 不算「本机在卡」, 且本机已经稳够 → 动手");
      checkEq(recover_verdict(LIM + 1, LIM, ARM, ARM, 0, MAXT, false), RECOVER_MASTER,
              "超过阈值一毫秒 (51) → 本机在卡, 不许动从站");

      /* **两条同时成立**: 本机在卡 **且** 本会话已试满 —— 必须先说前者 (根因), 而不是
       * "试满了" (那只是个结果)。写反了操作员会去点重连, 而真正该查的是这台 PC。 */
      checkEq(recover_verdict(LIM + 500, LIM, ARM, ARM, MAXT, MAXT, false), RECOVER_MASTER,
              "本机在卡 + 已试满 → 先说「本机在卡」");
      checkEq(recover_verdict(LIM, LIM, ARM, ARM, MAXT, MAXT, false), RECOVER_GIVEUP,
              "本机不卡但已试满 → 只剩「重连总线」");

      /* 本机按时发帧还没跑够 ARM 帧 → 那一段停顿**还不能算过去了**: 从站可能正被
       * SM 看门狗踢出来, 这时候请求 OP 是白费一次机会 (而且它会消耗掉冷却与次数) */
      checkEq(recover_verdict(2, LIM, 0, ARM, 0, MAXT, false), RECOVER_NO, "刚缓过来一帧 → 不动手");
      checkEq(recover_verdict(2, LIM, ARM - 1, ARM, 0, MAXT, false), RECOVER_NO,
              "差一帧到 arming → 不动手 (边界**不含**右边)");
      checkEq(recover_verdict(2, LIM, ARM, ARM, 0, MAXT, false), RECOVER_TRY,
              "正好到 arming → 动手 (边界**含**右边)");

      /* 阈值参数非法 (`<= 0`) 一律 RECOVER_NO —— 被改成 0 是个非法阈值, 不是"永不触发"
       * 以外的任何意思, 尤其不许变成"一帧都没按时发也动手"。与 comm_bad_from 同一套写法。 */
      checkEq(recover_verdict(0, 0,    ARM, ARM,  0, MAXT, false), RECOVER_NO, "阈值 0 → 不动手");
      checkEq(recover_verdict(0, -5,   ARM, ARM,  0, MAXT, false), RECOVER_NO, "负阈值 → 不动手");
      checkEq(recover_verdict(0, LIM,  ARM, 0,    0, MAXT, false), RECOVER_NO, "arming 为 0 → 不动手");
      checkEq(recover_verdict(0, LIM,  ARM, -1,   0, MAXT, false), RECOVER_NO, "负 arming → 不动手");
      checkEq(recover_verdict(0, LIM,  ARM, ARM,  0, 0,    false), RECOVER_NO, "上限为 0 → 不动手");
      checkEq(recover_verdict(0, LIM,  ARM, ARM,  0, -3,   false), RECOVER_NO, "负上限 → 不动手");

      /* 参数顺序写反 (把 arm 帧数当阈值传) 是这一族函数最容易犯的错, 这里钉一个不对称的
       * 输入: 阈值 1000 而 ok_run 只有 50 → 必须是 NO 而不是 TRY/MASTER。 */
      checkEq(recover_verdict(50, ARM, 50, ARM, 0, MAXT, false), RECOVER_NO,
              "阈值被误写成 1000 时不许动手 (防参数传串)");
   }

   /* 自家造成的静默 (复位/使能/回零期间 SOEM 的 SDO 事务一帧都不发) **不构成"这台 PC 在卡"
    * 的证据** —— 2026-10-16 那一趟每次「使能」之后 2 ms 就出一条
    * `recover_master | last_gap=1628`, 而屏幕上那句把人支去查电源计划与网卡节能。
    *
    * 钉两件事: ① 同一个 51 ms 的间隔, 归因一改成"自家造成"就不再是 MASTER;
    * ② **它不是"一律 RECOVER_NO"** —— 摘掉的只有 MASTER 那一支, "试满了"与 arming 那两支
    * 照常说话。写反成 `self_caused → NO` 就等于给自家命令发了一张免检通行证, 而总线真坏着
    * 的那一次也照样有它自己的判据 (recover_bus_broken) 要过 —— 归因不许替它免检。 */
   caseBegin("自动恢复: 自家的静默不算「本机在卡」(只摘 MASTER 一支, 不是一律 NO)");
   {
      checkEq(recover_verdict(LIM + 1, LIM, ARM, ARM, 0, MAXT, true), RECOVER_TRY,
              "同一个 51 ms 改成自家造成 → 不再报 MASTER, 按「本机稳不够稳」往下判");
      checkEq(recover_verdict(LIM + 1, LIM, ARM - 1, ARM, 0, MAXT, true), RECOVER_NO,
              "自家造成 + 本机还没稳够 → 不动手 (不是 TRY)");
      checkEq(recover_verdict(LIM + 1, LIM, ARM, ARM, MAXT, MAXT, true), RECOVER_GIVEUP,
              "自家造成也照样报「试满了」—— 摘的只有 MASTER 那一支");
      checkEq(recover_verdict(LIM + 500, LIM, 0, ARM, 0, MAXT, true), RECOVER_NO,
              "自家造成 + 刚缓过来一帧 → 不动手");
      /* 非法阈值压过归因: 归因不许把"阈值被改成 0"救成一次动手 */
      checkEq(recover_verdict(LIM + 1, 0, ARM, ARM, 0, MAXT, true), RECOVER_NO,
              "阈值非法时, 归因填哪个都是不动手");
   }

   /* 冷却: 两个反直觉的边界都在这里 —— **第一次动手不受限**, 而"cd <= 0"不是"过了"。 */
   caseBegin("自动恢复: 冷却 (第一次不受限; cd<=0 不是「冷却已过」而是时钟回绕)");
   {
      check(recover_cooldown_ok(HMI_RECOVER_COOLDOWN_MS, HMI_RECOVER_COOLDOWN_MS),
            "正好到冷却 → 放行 (边界含)");
      check(!recover_cooldown_ok(HMI_RECOVER_COOLDOWN_MS - 1, HMI_RECOVER_COOLDOWN_MS),
            "差 1ms → 不放行");
      check(!recover_cooldown_ok(0, HMI_RECOVER_COOLDOWN_MS),  "cd = 0 → 不放行");
      check(!recover_cooldown_ok(-1000, HMI_RECOVER_COOLDOWN_MS), "cd < 0 → 不放行");
      check(!recover_cooldown_ok(999999, 0),  "冷却为 0 是非法阈值, 不许放行");
      check(!recover_cooldown_ok(999999, -1), "负冷却同理");
   }

   /* 2026-09-23 实跑: 少了这道闸, 一条**健康**的总线在连上约 2 秒后就被点着 ——
    * 第一趟自己紧接着报「所有从站的 AL 都在 OP」, 而**触发前那句**却说"从站仍不在 OP"。
    * 所以这里钉两件事: 坏帧不够久不许动手; 以及非法阈值不许变成"一帧没坏也动手"。 */
   caseBegin("自动恢复: 「总线确实坏着」这道闸 (少了它, 健康的总线也会被点着)");
   {
      check(recover_bus_broken(HMI_RECOVER_ARM_FRAMES, HMI_RECOVER_ARM_FRAMES),
            "正好够久 → 坏着 (边界含)");
      check(!recover_bus_broken(HMI_RECOVER_ARM_FRAMES - 1, HMI_RECOVER_ARM_FRAMES),
            "差一帧 → 还不算坏着");
      check(recover_bus_broken(1000000, HMI_RECOVER_ARM_FRAMES), "一直坏 → 坏着");
      /* 一条健康的总线: 好帧归零那个计数, 所以这里是 0 —— 正是要拦下的那一种 */
      check(!recover_bus_broken(0, HMI_RECOVER_ARM_FRAMES),
            "**总线好着 → 不许动手** (这是本闸的全部意义)");
      check(!recover_bus_broken(999999, 0),  "arm_frames=0 是非法阈值, 不是「永不触发」");
      check(!recover_bus_broken(999999, -1), "负阈值同理");
   }

   caseBegin("自动恢复: 结局那句话 (六条分支各说各的事)");
   {
      RecoverReport r;
      r.max_gap_ms = 1657;

      /* ① 不该执行的那两种: 一个字节都没写, 而且要给出去处 */
      r = RecoverReport(); r.gone = 1;
      {
         const QString s = recover_done_text(r);
         check(hasq(s, "一个字节都没写"), "有从站没答话 → 明确说没写过驱动器");
         check(hasq(s, "线缆"),           "并把「查线缆与供电」这条唯一的结论给出来");
         check(hasq(s, "重连总线"),       "并指出出处 (重连总线)");
      }

      r = RecoverReport(); r.nofit = 1;
      {
         const QString s = recover_done_text(r);
         check(hasq(s, "一个字节都没写"), "停在 INIT/BOOT → 同样没写过");
         check(hasq(s, "INIT"),           "并把「停在 INIT/BOOT」这个事实说出来");
      }

      /* ② 混合局面: **故意**不自动处理, 交给人 —— 这句话必须让人看出"是我不想动" */
      r = RecoverReport(); r.mixed = true;
      {
         const QString s = recover_done_text(r);
         check(hasq(s, "一个字节都没写"), "混合局面 → 没写过驱动器");
         check(hasq(s, "力矩"),           "并说清为什么 (有轴可能带着保持力矩)");
         check(hasq(s, "人工"),           "并要求人工确认机械安全");
      }

      /* ③ need == 0: AL 层没问题 —— 那就**不许**说"已恢复", 要把人支去查本机 */
      r = RecoverReport(); r.need = 0; r.max_gap_ms = 1657;
      {
         const QString s = recover_done_text(r);
         check(hasq(s, "都在 OP"), "AL 都在 OP → 照实说");
         check(hasq(s, "PC"),      "并指出病在上位机侧 (要单独查 —— 一个 AL 字节都没碰)");
         check(hasq(s, "1657"),    "并把最长停顿那个数说出来 —— 它是唯一能对账的量");
         check(!hasq(s, "成功"),   "不许说「成功」 (它什么都没做)");
      }

      /* ④ 救回来了: **必须**同时说"各轴未使能" —— 恢复只管过程数据, 一句话盖过从站状态
       * 就是让人以为电机已经带电/可以动了。 */
      r = RecoverReport(); r.need = 2; r.ok = 2; r.max_gap_ms = 1657;
      {
         const QString s = recover_done_text(r);
         check(hasq(s, "成功"),   "救回来了 → 说成功");
         check(hasq(s, "未使能"), "**并且**说各轴停在未使能");
         check(hasq(s, "使能"),   "并指出下一步是人工使能");
         check(hasq(s, "不会自己带电"), "并把「不会自己带电」说清楚");
      }

      /* ⑤ 没救全: 这是最危险的一档 (一半 OP 一半不在, WKC 持续偏短) —— 必须**劝停** */
      r = RecoverReport(); r.need = 2; r.ok = 1; r.fail = 1; r.max_gap_ms = 1657;
      {
         const QString s = recover_done_text(r);
         check(hasq(s, "还有 1 台没回来") || hasq(s, "没回来"), "要点名还有几台没回来");
         check(hasq(s, "不要在这个状态下继续走轴"), "并且劝停 —— 这是最危险的一档");
         check(hasq(s, "重连总线"), "并指出唯一的出处");
         check(!hasq(s, "成功"), "不许说成功");
      }

      /* ⑥ 中途停止: 已动过的轴不会自动撤回 —— 必须说出来, 否则操作员以为一切照旧 */
      r = RecoverReport(); r.stop = true; r.ok = 1; r.need = 2;
      {
         const QString s = recover_done_text(r);
         check(hasq(s, "中止"), "中止 → 说中止");
         check(hasq(s, "不会自动撤回"), "并说清已动过的轴不会自动撤回");
         check(hasq(s, "使能"), "并给出恢复出力的办法");
      }

      /* ⑦ 库在**读到任何从站状态之前**就拒绝了: 这一支什么都不知道, 所以
       * **一句关于从站的话都不许说** —— 尤其不许说"所有从站的 AL 都在 OP"。
       * 那正是本轮要修的那一类错误 (拿一个没读过的值当结论)。 */
      r = RecoverReport(); r.refused = true;
      {
         const QString s = recover_done_text(r);
         check(hasq(s, "没有执行"), "拒绝了 → 照实说没执行");
         check(hasq(s, "未知"),     "并说清从站状态未知");
         check(!hasq(s, "都在 OP"), "**不许**说「AL 都在 OP」—— 它根本没读过 AL");
         check(!hasq(s, "成功"),    "更不许说成功");
         check(hasq(s, "重连总线"), "并把唯一的出处给出来");
      }

      /* 各分支互不串味: 混合那一句不许跑到"救回来了"那一支里去 */
      r = RecoverReport(); r.need = 2; r.ok = 2;
      check(!hasq(recover_done_text(r), "混合"), "救回来了就不许再提混合局面");
   }
}

/* ================================================================ 长时间稳定性日志 */

/* 把整个文件读回来 (逐行)。**不剥 `#` 内务行** —— 裁剪标记与格式说明也是要被断言的 */
static QStringList readAllLines(const QString &path)
{
   QFile f(path);
   if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
      return QStringList();
   QStringList out;
   while (!f.atEnd())
   {
      QString l = QString::fromUtf8(f.readLine());
      while (l.endsWith(QLatin1Char('\n')) || l.endsWith(QLatin1Char('\r')))
         l.chop(1);
      out << l;
   }
   return out;
}

static void test_runlog_write_parse()
{
   caseBegin("runlog: 写进去再拆回来, 三段与字段表逐一相等");
   {
      QTemporaryDir dir;
      check(dir.isValid(), "temp dir");
      const QString path = dir.filePath(QStringLiteral("run.log"));

      RunLog log;
      QString err;
      check(log.open(path, QStringList{ QStringLiteral("exe=scan.exe") }, &err),
            "打开成功", err.toStdString());
      check(log.isOpen(), "打开之后 isOpen");

      log.line(QStringLiteral("LIFE"),  QStringLiteral("start | - | 进程启动"));
      log.line(QStringLiteral("ECAT"),  QStringLiteral("connect_ok | naxis=2 exp=4"));
      /* **自由文本里故意带一个 `|` 与一个换行**, 而且**由调用方**过 runlogSafe ——
       * 它们要是没被折掉, 前四段的结构就散了, 那就是这个格式唯一的硬要求。
       * (line() 自己折不了: 它拿到的是整条 body, 而 body 里那两个 ` | ` 正是结构本身。) */
      log.line(QStringLiteral("METER"),
               QStringLiteral("meter_stale | n=0 wm=88421.0 kind=empty | ")
                  + runlogSafe(QStringLiteral("竖线|换行\n在此")));

      /* runlogSafe 这个纯件单独钉一遍 —— 上面那一条整行的断言其实全靠它 */
      check(runlogSafe(QStringLiteral("a|b\nc\rd")) == QLatin1String("a/b c d"),
            "runlogSafe 把 `|` 与换行回车都折成 `/` 与空格",
            runlogSafe(QStringLiteral("a|b\nc\rd")).toStdString());
      check(runlogSafe(QString()).isEmpty(), "空串还是空串");
      check(runlogSafe(QStringLiteral("没有特殊字符")) == QStringLiteral("没有特殊字符"),
            "中文原样留着 (日志里要看得懂)");

      checkEq(log.drain(&err), 3, "drain 写出 3 行");
      check(log.pendingBytes() == 0, "排空之后队列是空的");
      checkEq(log.dropped(), 0, "没有丢行");
      log.close();

      const QStringList lines = readAllLines(path);
      check(lines.size() >= 6, "文件里有格式说明 + 启动分隔 + 三条日志", "");

      /* 只挑真正的日志行 (splitRunLogLine 自己会跳过 `#`), 逐行拆回来 */
      QStringList rows;
      for (const QString &l : lines)
         if (splitRunLogLine(l, nullptr, nullptr, nullptr, nullptr, nullptr))
            rows << l;
      checkEq(rows.size(), 3, "拆回来还是 3 行");

      /* 整行的形状: 定宽时间戳 | TAG | event | … —— TAG 只许是那三种 */
      const QRegularExpression re(
         QStringLiteral("^\\d{4}-\\d\\d-\\d\\d \\d\\d:\\d\\d:\\d\\d\\.\\d{3} \\| (LIFE|ECAT|METER) \\| \\w+ \\| "));
      for (const QString &r : rows)
         check(re.match(r).hasMatch(), "行首形状 (时间戳 | TAG | event | )", r.toStdString());

      QMap<QString, QString> f;
      QString ts, tag, ev, free;
      check(splitRunLogLine(rows.at(1), &ts, &tag, &ev, &f, &free), "第 2 行拆得开");
      check(tag == QLatin1String("ECAT"), "TAG = ECAT", tag.toStdString());
      check(ev == QLatin1String("connect_ok"), "event = connect_ok", ev.toStdString());
      check(f.value(QStringLiteral("naxis")) == QLatin1String("2"), "naxis=2 回来了");
      check(f.value(QStringLiteral("exp")) == QLatin1String("4"), "exp=4 回来了");
      check(free.isEmpty(), "没有自由文本段时 free 是空");

      check(splitRunLogLine(rows.at(2), &ts, &tag, &ev, &f, &free), "第 3 行拆得开");
      check(tag == QLatin1String("METER"), "TAG = METER");
      check(ev == QLatin1String("meter_stale"), "event = meter_stale");
      check(f.value(QStringLiteral("kind")) == QLatin1String("empty"), "kind=empty 回来了");
      /* 自由文本里的那个 `|` 与换行必须已经被折成 `/` 与空格 —— 否则它会被当成第 5 个分隔符 */
      check(free.indexOf(QLatin1Char('|')) < 0, "自由文本里不许再有 `|`", free.toStdString());
      check(free.indexOf(QLatin1Char('\n')) < 0, "自由文本里不许再有换行");
      check(free.contains(QStringLiteral("竖线/换行 在此")), "折出来的原话还在", free.toStdString());

      /* 整个字段表也拆得开: 每一项都是 k=v (没有 '=' 的项会被丢掉) */
      checkEq(f.size(), 3, "meter_stale 那三个字段一个不多一个不少");
   }

   caseBegin("runlog: 字段区是 `-` 或空时拆出一张空表, 不是一项叫 \"-\" 的怪东西");
   {
      QMap<QString, QString> f;
      QString ts, tag, ev;
      check(splitRunLogLine(QStringLiteral("2026-10-15 14:00:00.000 | LIFE | start | -"),
                            &ts, &tag, &ev, &f, nullptr), "拆得开");
      checkEq(f.size(), 0, "字段区是 `-` -> 空表");
      check(tag == QLatin1String("LIFE") && ev == QLatin1String("start"), "TAG 与 event 照旧");

      /* `#` 与空行都不是日志行 */
      check(!splitRunLogLine(QStringLiteral("# ===== 启动 ====="), nullptr, nullptr, nullptr, nullptr, nullptr),
            "`#` 内务行不是日志行");
      check(!splitRunLogLine(QString(), nullptr, nullptr, nullptr, nullptr, nullptr),
            "空行不是日志行");
   }

   caseBegin("runlog: 每次 open 清空重写 (同一个文件开两次, 只剩后一趟)");
   {
      QTemporaryDir dir;
      const QString path = dir.filePath(QStringLiteral("app.log"));
      QString err;

      {
         RunLog a;
         a.open(path, QStringList{ QStringLiteral("exe=scan.exe") }, &err);
         a.line(QStringLiteral("LIFE"), QStringLiteral("start | - | 第一趟"));
         a.close();
      }
      {
         RunLog b;
         b.open(path, QStringList{ QStringLiteral("exe=scan.exe") }, &err);
         b.line(QStringLiteral("LIFE"), QStringLiteral("start | - | 第二趟"));
         b.close();
      }

      const QStringList lines = readAllLines(path);
      int starts = 0, seps = 0, heads = 0, first_run = 0, stale_word = 0;
      for (const QString &l : lines)
      {
         if (l.contains(QStringLiteral("| start |")))
            starts++;
         if (l.startsWith(QStringLiteral("# ===== ")))
         {
            seps++;
            /* 分隔行里那个 `(追加)` 2026-10-15 跟着行为一起去掉了 —— 留着它就是一句谎 */
            if (l.contains(QStringLiteral("追加")))
               stale_word++;
         }
         if (l.startsWith(QStringLiteral("# scan 异常日志")))
            heads++;
         if (l.contains(QStringLiteral("第一趟")))
            first_run++;
      }
      checkEq(starts, 1, "只剩后一趟的 start (前一趟被清掉了)");
      checkEq(seps, 1, "只剩一条启动分隔行");
      checkEq(first_run, 0, "前一趟那一行已经不在了");
      checkEq(stale_word, 0, "启动分隔行不再写「追加」");
      /* 格式说明**每趟都写**: 文件每次都被截断, 所以每一趟都是"新的那一份" */
      checkEq(heads, 1, "格式说明照样在 (现在是每趟写一遍, 不再是只写一次)");
   }

   caseBegin("runlog: 没打开时 line() 不崩, 只计数");
   {
      RunLog log;
      log.line(QStringLiteral("LIFE"), QStringLiteral("start | - | 文件还没开"));
      checkEq(log.dropped(), 1, "丢了一行");
      checkEq(log.drain(), 0, "drain 是个空动作");
      check(!log.isOpen(), "没打开");
      log.close();    /* 再 close 一次也不许崩 */
   }
}

static void test_runlog_backpressure()
{
   caseBegin("runlog: 队列有界, 压满了丢最旧的整行而不是阻塞");
   {
      QTemporaryDir dir;
      const QString path = dir.filePath(QStringLiteral("bp.log"));
      QString err;

      RunLog log;
      check(log.open(path, QStringList(), &err), "打开成功", err.toStdString());

      /* 一直不 drain, 压到远超上限 —— 生产者不许阻塞、内存不许涨爆 */
      const QString big = QString(200, QLatin1Char('x'));   /* 一行 200 字节左右 */
      const int n = kRunLogMaxPendingBytes / 200 + 500;
      for (int i = 0; i < n; i++)
         log.line(QStringLiteral("ECAT"), QStringLiteral("flood | i=%1 pad=%2").arg(i).arg(big));

      check(log.pendingBytes() <= kRunLogMaxPendingBytes, "队列长度封在上限之内");
      check(log.dropped() > 0, "确实丢了行 (而且计数看得见)");

      /* 丢的是**最旧**的那些: 最后写进去的那一行必须还在 */
      const int drained = log.drain(&err);
      check(drained > 0, "排空之后写出去了一些");
      log.close();

      const QStringList lines = readAllLines(path);
      bool last_kept = false;
      for (const QString &l : lines)
         if (l.contains(QStringLiteral("i=%1 ").arg(n - 1)))
            last_kept = true;
      check(last_kept, "最后写进去的那一行还在 (丢的是最旧的)");
   }
}

static void test_runlog_trim()
{
   caseBegin("runlog: 超上限时裁头保尾, 文件名不变、行边界对齐、留裁剪标记");
   {
      QTemporaryDir dir;
      const QString path = dir.filePath(QStringLiteral("trim.log"));
      QString err;

      /* 小尺寸: 上限 4 KB / 保留 2 KB。**必须 keep < max**, 否则裁完还是超 */
      const qint64 kMax = 4096, kKeep = 2048;

      QFile f(path);
      check(f.open(QIODevice::WriteOnly | QIODevice::Text), "先造一个超限的文件");
      QString big;
      for (int i = 0; i < 400; i++)
         big += QStringLiteral("2026-10-15 14:00:00.000 | ECAT | row | i=%1\n").arg(i);
      f.write(big.toUtf8());
      f.close();
      check(QFileInfo(path).size() > kMax, "造出来的确实超了上限");

      check(runlogTrimHead(path, kMax, kKeep, &err), "裁剪成功", err.toStdString());

      const qint64 sz = QFileInfo(path).size();
      check(sz <= kMax, "裁完在上限之内");

      const QStringList lines = readAllLines(path);
      check(!lines.isEmpty(), "文件还在而且不是空的");
      check(lines.first().startsWith(QStringLiteral("# trimmed ")),
            "第一行是裁剪标记 (丢过历史这件事看得见)", lines.value(0).toStdString());

      /* 裁出来的每一行都必须**结构完整** —— 半行留在头上最典型的症状就是第一行对不上 */
      int parsed = 0;
      for (int i = 1; i < lines.size(); i++)
      {
         QString tag, ev;
         if (splitRunLogLine(lines.at(i), nullptr, &tag, &ev, nullptr, nullptr))
            parsed++;
      }
      checkEq(parsed, lines.size() - 1, "裁剪之后每一行都还拆得开 (行边界对齐)");

      /* 保留的是**尾部**: 最后那一行还在 */
      check(lines.last().contains(QStringLiteral("i=399")), "最后一行还在 (保的是尾部)",
            lines.last().toStdString());

      /* 没超上限就是个空动作, 而且**不许把文件弄坏** */
      check(runlogTrimHead(path, kMax, kKeep, &err), "再裁一次是空动作");
      check(QFileInfo(path).size() <= kMax, "还是在上限之内");

      /* keep >= max 这种配错了的参数当"不用裁", 不许报错 —— 一个配置写错不该把日志弄丢 */
      check(runlogTrimHead(path, 100, 200, &err), "keep >= max 时当空动作, 不报错");
      check(QFileInfo(path).size() > 0, "文件还在");
   }

   caseBegin("runlog: 裁剪之后还能接着追加 (RunLog 自己串起整条路)");
   {
      QTemporaryDir dir;
      const QString path = dir.filePath(QStringLiteral("trim2.log"));
      QString err;

      RunLog log;
      check(log.open(path, QStringList(), &err), "打开成功");

      /* 直接把文件灌到超过 kRunLogMaxBytes 不现实 (64 MiB), 所以改用 runlogTrimHead
       * 那一条路已经在上面验过了; 这里验的是 drain() 末尾那次裁剪之后**对象还能用**:
       * 关掉再开、再写再读, 一切照旧 */
      log.line(QStringLiteral("METER"), QStringLiteral("meter_stop | up_s=1"));
      log.drain(&err);
      log.close();

      check(log.open(path, QStringList(), &err), "同一个对象可以再打开");
      log.line(QStringLiteral("METER"), QStringLiteral("meter_stop | up_s=2"));
      checkEq(log.drain(&err), 1, "再写再排空照常");
      log.close();
   }
}

static void test_stale_kind()
{
   caseBegin("stale_kind: 把「设备停流」与「水位线卡住」分开 (边界 tsmax==wm 必须是 all_old)");
   {
      /* 空数组 = 设备手上一个数都没有 */
      check(staleKind(0, -1.0, 100.0) == STALE_EMPTY, "n=0 -> empty");
      check(staleKind(0, 500.0, 100.0) == STALE_EMPTY, "n=0 时哪怕 tsmax 更大也是 empty");
      check(staleKind(-3, 0.0, 0.0) == STALE_EMPTY, "n<0 也当 empty (不许拿它当 fresh)");

      /* 有数, 但一条都不比水位线新 */
      check(staleKind(5, 99.0, 100.0) == STALE_ALL_OLD, "tsmax < wm -> all_old");
      /* ★ **边界**: 过滤那一条写的是 `<=`, 相等就是"不比它新"、就是要被丢掉的那一条。
       * 这里要是判成 fresh, 屏幕上明明没出数而日志说"有新的", 那就把整个调查带偏了 */
      check(staleKind(5, 100.0, 100.0) == STALE_ALL_OLD, "tsmax == wm -> all_old (与 <= 同源)");

      /* 真的有比水位线新的 */
      check(staleKind(5, 100.001, 100.0) == STALE_FRESH, "tsmax > wm -> fresh");

      /* 水位线还没建立 (-1): 任何一条都比它新 */
      check(staleKind(1, 0.0, -1.0) == STALE_FRESH, "wm=-1 时第一条就是新的");
      check(staleKind(0, 0.0, -1.0) == STALE_EMPTY, "但数组空还是 empty");

      check(staleKindText(STALE_EMPTY)   == QLatin1String("empty"),   "empty 那个字");
      check(staleKindText(STALE_ALL_OLD) == QLatin1String("all_old"), "all_old 那个字");
      check(staleKindText(STALE_FRESH)   == QLatin1String("fresh"),   "fresh 那个字");
      /* 落到日志里的那个字是**纯 ASCII 无空格**的, 否则字段表会被撑破 */
      check(!staleKindText(STALE_ALL_OLD).contains(QLatin1Char(' ')), "不带空格");
   }
}

static void test_bus_runstat()
{
   caseBegin("BusRunStat: 帧是要数的, 但连接期与不在 OP 的帧一个都不许算进来");
   {
      ecatcmd::BusRunStat s;
      checkEq((long long)s.frames, 0, "起手是 0");
      checkNear(s.badPct(), -1.0, "一帧都没数到 -> -1 (没量到就别说, 不许编一个 0)");

      /* 不在 OP: publish(0) 与连接期的帧走这一支 */
      s.onFrame(false, true, true);
      checkEq((long long)s.frames, 0, "不在 OP -> 不数");
      checkEq((long long)s.frames_bad, 0, "不在 OP -> 也不记坏");

      /* 在 OP 且 SOEM 算出了期望值: 这一帧才算可比 */
      s.onFrame(true, true, false);
      s.onFrame(true, true, true);
      checkEq((long long)s.frames, 2, "在 OP -> 数");
      checkEq((long long)s.frames_bad, 1, "wkc 不足那一帧记成坏帧");
      checkNear(s.badPct(), 50.0, "坏帧占比");

      /* 期望值没算出来 (expected_wkc == 0): **不可比**, 那一帧不算坏帧 ——
       * 与 publish() 里数 m_bad_wkc_run 的那两条判据逐条一致 */
      s.onFrame(true, false, true);
      checkEq((long long)s.frames, 3, "还是数进总数");
      checkEq((long long)s.frames_bad, 1, "但不算坏帧 (不可比)");

      /* ★ 一帧都没数到就是 **-1 (不知道)**, 不是 0 (没有坏帧) —— 那两个数在屏幕上
       * 长得一样, 在结论上正好相反 */
      ecatcmd::BusRunStat z;
      checkNear(z.badPct(), -1.0, "没数到帧 -> -1, 不许编一个 0 出来");
      z.frames = 10;
      checkNear(z.badPct(), 0.0, "数到了 10 帧、一个坏的都没有 -> 真的是 0");
   }

   caseBegin("BusRunStat: 拼出来的字段能被 runlog 的解析器拆开");
   {
      ecatcmd::BusRunStat s;
      s.onFrame(true, true, false);
      s.onFrame(true, true, true);
      s.cbad_events   = 3;
      s.fault_events  = 1;
      s.recover_total = 2;
      s.connects      = 4;
      /* 卡顿次数**由真正的记账函数喂出来, 不手赋** —— 这一处原先写的是 `s.gaps_over_total = 7`,
       * 于是「格式对了、数不存在」这件事在自检里永远是绿的: 2026-10-15 首跑 82 分钟里有两次
       * >50 ms 的停顿 (601 ms / 1643 ms), 而 492 条摘要全是 gaps_over=0。 */
      for (int i = 0; i < 5; i++)
         ecatcmd::busNoteGap(s, 601, HMI_GAP_WARN_MS, false);
      for (int i = 0; i < 2; i++)
         ecatcmd::busNoteGap(s, 700, HMI_GAP_WARN_MS, true);

      BusTelem t;
      t.naxis        = 2;
      t.wkc          = 6;
      t.expected_wkc = 6;
      t.bad_wkc_run  = 0;
      t.period_avg_ms = 2.6;
      t.max_gap_ms   = 812;
      t.max_gap_self_ms = 0;
      t.ax[0].fault      = true;
      t.ax[0].fault_code = 0xFF02;
      t.ax[0].mirror_ok  = true;
      t.ax[1].fault      = false;
      /* 哨兵: **还没读到**的故障码不许印成一个看着很真的 0xFFFE */
      t.ax[1].fault_code = HMI_FAULT_CODE_UNREAD;
      t.ax[1].mirror_ok  = false;

      const QString row = QStringLiteral("2026-10-15 14:03:25.900 | ECAT | summary | ")
                          + ecatcmd::busSummaryFields(s, t, 3612, 37, 601);

      QMap<QString, QString> f;
      QString ts, tag, ev;
      check(splitRunLogLine(row, &ts, &tag, &ev, &f, nullptr), "整行拆得开", row.toStdString());
      check(tag == QLatin1String("ECAT") && ev == QLatin1String("summary"), "TAG 与 event");
      /* 10 (摘要自己那几项) + 9 (累计量) + 2 根轴 × 3 (fault/code/mirror) = 25 */
      checkEq(f.size(), 25, "字段一个不多一个不少");

      checkEq(f.value(QStringLiteral("up_s")).toLongLong(), 3612, "up_s");
      checkEq(f.value(QStringLiteral("wkc")).toLongLong(), 6, "wkc");
      checkEq(f.value(QStringLiteral("gap_max")).toLongLong(), 812, "gap_max");
      /* ★ 会话最大值 812 与窗口里的 601 **同时出现**, 而且不许相等 ——
       * 只有一个数的时候, 那 601 就会被 812 吃掉 (2026-10-15 首跑就是这样: 601 那次停顿
       * 在 492 条摘要上一条也没留下, 因为 gap_max 早被启动那一下 1643 ms 钉死了) */
      checkEq(f.value(QStringLiteral("last_gap")).toLongLong(), 37, "last_gap");
      checkEq(f.value(QStringLiteral("gap_win")).toLongLong(), 601, "gap_win 是窗口里的最大值");
      checkEq(f.value(QStringLiteral("frames")).toLongLong(), 2, "frames");
      checkEq(f.value(QStringLiteral("badf")).toLongLong(), 1, "badf");
      checkEq(f.value(QStringLiteral("cbad")).toLongLong(), 3, "cbad");
      checkEq(f.value(QStringLiteral("conn")).toLongLong(), 4, "conn");
      checkEq(f.value(QStringLiteral("gaps_over")).toLongLong(), 7, "gaps_over");
      checkEq(f.value(QStringLiteral("gaps_over_self")).toLongLong(), 2,
              "自家造成的那 2 次分开记 (合起来这个数就只反映按了几次按钮)");
      check(f.value(QStringLiteral("a0_fault")) == QLatin1String("1"), "a0_fault=1");
      check(f.value(QStringLiteral("a0_code")) == QLatin1String("0xff02"), "a0_code=0xff02");
      check(f.value(QStringLiteral("a1_fault")) == QLatin1String("0"), "a1_fault=0");
      check(f.value(QStringLiteral("a1_code")) == QLatin1String("-"),
            "没读到的码写 `-`, 不写一个看着很真的 0xFFFE",
            f.value(QStringLiteral("a1_code")).toStdString());
      check(f.value(QStringLiteral("a1_mirror")) == QLatin1String("0"), "a1_mirror=0");

      /* 只有 naxis 根: 第三格不许凭空出现 (轴数少的总线上写了就是假数据) */
      check(!f.contains(QStringLiteral("a2_fault")), "naxis=2 时没有 a2_* 那一格");

      /* 十六进制那个小件单独钉一遍 */
      check(ecatcmd::busLogHex(0xFF02) == QLatin1String("0xff02"), "0xFF02 四位小写");
      check(ecatcmd::busLogHex(0) == QLatin1String("0x0000"), "0 补足四位");
      check(ecatcmd::busLogHex(-1) == QLatin1String("-"), "FAIL 哨兵 -> `-`");
      check(ecatcmd::busLogHex(-2) == QLatin1String("-"), "UNREAD 哨兵 -> `-`");
   }

   caseBegin("busNoteGap: 卡顿次数**真的会涨** (这一条就是首跑漏掉的那种断言)");
   {
      /* 2026-10-15 首跑的教训在 BusRunStat 的注释里: 字段声明了、摘要里也打了, 但没有任何
       * 一处 ++, 于是 82 分钟两次 >50 ms 的停顿在 492 条摘要上全是 0。当时自检只验格式
       * (手赋 `= 7`), 所以一直是绿的。**计数器的断言必须落在"它有没有数"上。** */
      const int W = HMI_GAP_WARN_MS;

      ecatcmd::BusRunStat s;
      ecatcmd::busNoteGap(s, W, W, false);
      checkEq((long long)s.gaps_over_total, 0,
              "正好压在告警线上不算 —— publish() 里写的是 `gap > HMI_GAP_WARN_MS`");

      ecatcmd::busNoteGap(s, 1, W, false);
      checkEq((long long)s.gaps_over_total, 0, "2 ms 的圈期抖动不算卡顿");

      ecatcmd::busNoteGap(s, W + 1, W, false);
      checkEq((long long)s.gaps_over_total, 1, "★ 越过一次线就要涨一次");

      /* 首跑真出现过的那两个数, 各喂一次 */
      ecatcmd::busNoteGap(s, 601,  W, false);
      ecatcmd::busNoteGap(s, 1643, W, false);
      checkEq((long long)s.gaps_over_total, 3, "601 / 1643 各算一次");
      checkEq((long long)s.gaps_over_self_total, 0, "都不是自家造成的");

      /* 自家造成的 (复位/使能/回零的 SDO 静默) 走子集, 不许另开一份总数 */
      ecatcmd::busNoteGap(s, 700, W, true);
      checkEq((long long)s.gaps_over_self_total, 1, "自家那一次进 self");
      checkEq((long long)s.gaps_over_total, 4, "总数**同时**涨 —— self 是子集, 不是并列的一份");

      /* 同一个纯函数喂给两个独立的 stat, 互不串 */
      ecatcmd::BusRunStat s2;
      checkEq((long long)s2.gaps_over_total, 0, "另一份起手还是 0");
   }

   caseBegin("busCommBadFields: 突发现场那一串也能拆开, 而且带累计量");
   {
      ecatcmd::BusRunStat s;
      s.connects = 1;
      const QString row = QStringLiteral("2026-10-15 14:03:22.123 | ECAT | comm_bad_begin | ")
                          + ecatcmd::busCommBadFields(s, 5, 6, 14, 812, 0, 2, 0x04, 0x001B, true);

      QMap<QString, QString> f;
      check(splitRunLogLine(row, nullptr, nullptr, nullptr, &f, nullptr), "拆得开", row.toStdString());
      checkEq(f.value(QStringLiteral("wkc")).toLongLong(), 5, "wkc");
      checkEq(f.value(QStringLiteral("exp")).toLongLong(), 6, "exp");
      checkEq(f.value(QStringLiteral("badrun")).toLongLong(), 14, "badrun");
      check(f.value(QStringLiteral("al_state")) == QLatin1String("0x0004"), "al_state 补足四位");
      check(f.value(QStringLiteral("al_code"))  == QLatin1String("0x001b"), "al_code 四位");
      check(f.value(QStringLiteral("al_ok"))    == QLatin1String("1"), "al_ok");
      check(f.contains(QStringLiteral("frames")), "累计量跟着一起来 (这一笔是第几帧处发生的)");
   }

   caseBegin("cmd_begin / cmd_end: 命令现场那一串 (第 6 趟那三个 gap_self 说不出是谁按的)");
   {
      ecatcmd::BusRunStat s;
      s.connects            = 1;
      s.gaps_over_total     = 3;
      s.gaps_over_self_total = 3;

      const QString beg = ecatcmd::cmdBeginFields(QStringLiteral("home"), 0, 0x3u, s);
      const QString row = QStringLiteral("2026-10-15 23:28:08.100 | ECAT | cmd_begin | ") + beg;

      QMap<QString, QString> f;
      check(splitRunLogLine(row, nullptr, nullptr, nullptr, &f, nullptr), "拆得开", row.toStdString());
      check(f.value(QStringLiteral("name")) == QLatin1String("home"), "name");
      checkEq(f.value(QStringLiteral("ax")).toLongLong(), 0, "ax");
      check(f.value(QStringLiteral("mask")) == QLatin1String("0x3"), "mask 是十六进制");
      checkEq(f.value(QStringLiteral("gaps_over_self")).toLongLong(), 3,
              "累计量跟着一起来 —— 这是第几次自家阻塞");
      check(!f.contains(QStringLiteral("dur_ms")), "起手那一行**没有** dur_ms (那一刻它还没回来)");

      /* 没有轴 / 没有掩码 -> `-`。不许写 0、不许写空: 0 轴与"不分轴"是两件事 */
      const QString noax = ecatcmd::cmdBeginFields(QStringLiteral("list"), -1, 0u, s);
      check(noax.contains(QStringLiteral("ax=-")), "没有轴就写 `-`", noax.toStdString());
      check(noax.contains(QStringLiteral("mask=-")), "没有掩码就写 `-`", noax.toStdString());

      /* 字段区自身的两条铁律 (见 runlog.h): 不许有 `|`, 值是纯 ASCII 无空格 */
      check(!beg.contains(QLatin1Char('|')), "字段区里不许出现 `|` (它会把结构撑破)");
      check(!beg.contains(QStringLiteral("  ")), "不许有连着两个空格 (空格是字段分隔符)",
            beg.toStdString());

      /* 收尾那一行: dur_ms 就是"这一次把主循环挡住多久" */
      const QString endf = ecatcmd::cmdEndFields(QStringLiteral("home"), 0, 0x3u, 3662, s);
      check(endf.startsWith(QStringLiteral("name=home ax=0 mask=0x3 dur_ms=3662")),
            "收尾那一行的键序固定", endf.toStdString());

      QMap<QString, QString> f2;
      const QString row2 = QStringLiteral("2026-10-15 23:28:11.700 | ECAT | cmd_end | ") + endf;
      check(splitRunLogLine(row2, nullptr, nullptr, nullptr, &f2, nullptr), "收尾那行也拆得开");
      checkEq(f2.value(QStringLiteral("dur_ms")).toLongLong(), 3662, "dur_ms");
      check(f2.value(QStringLiteral("name")) == QLatin1String("home"), "name 两头一致");
   }
}

static void test_meter_summary_fields()
{
   caseBegin("MeterRunStat: 三种坏法分开记, 合计与连续次数都对得上");
   {
      MeterRunStat s;
      checkEq((long long)s.failTotal(), 0, "起手 0");

      s.onOk();
      s.onOk();
      checkEq((long long)s.ok, 2, "两次数成功");
      checkEq(s.consec_fail, 0, "成功之后连续失败归零");
      checkEq(s.consec_max, 0, "峰值也还是 0");

      /* 连续失败: 中间夹一次成功就把计数断开 */
      s.getdata_fail++; s.onFail();
      s.stale_empty++;  s.onFail();
      checkEq(s.consec_fail, 2, "连着两次");
      checkEq(s.consec_max, 2, "峰值 2");
      s.onOk();
      s.status_bad++;   s.onFail();
      checkEq(s.consec_fail, 1, "被那次成功断开了, 从头数");
      checkEq(s.consec_max, 2, "峰值留在 2");

      s.stale_old++;    s.onFail();
      s.stale_old++;    s.onFail();
      checkEq(s.consec_fail, 3, "现在是三次");
      checkEq(s.consec_max, 3, "峰值跟着涨到 3");

      checkEq((long long)s.failTotal(), 1 + 1 + 1 + 2, "四种坏法合起来是 5");

      /* 通知**不算失败**: 操作员拨一下滤片不该被记成一次故障 */
      s.notif++;
      checkEq((long long)s.failTotal(), 5, "通知不计入失败");
      checkEq(s.consec_fail, 3, "通知也不打断连续失败计数");

      const QString row = QStringLiteral("2026-10-15 14:05:11.004 | METER | meter_summary | ")
                          + meterStatFields(s);
      QMap<QString, QString> f;
      QString ts, tag, ev;
      check(splitRunLogLine(row, &ts, &tag, &ev, &f, nullptr), "整行拆得开", row.toStdString());
      check(tag == QLatin1String("METER") && ev == QLatin1String("meter_summary"), "TAG 与 event");
      checkEq(f.size(), 9, "字段一个不多一个不少");
      checkEq(f.value(QStringLiteral("ok")).toLongLong(), 3, "ok=3");
      checkEq(f.value(QStringLiteral("getdata_fail")).toLongLong(), 1, "getdata_fail");
      checkEq(f.value(QStringLiteral("status_bad")).toLongLong(), 1, "status_bad");
      checkEq(f.value(QStringLiteral("notif")).toLongLong(), 1, "notif");
      checkEq(f.value(QStringLiteral("stale_empty")).toLongLong(), 1, "stale_empty");
      checkEq(f.value(QStringLiteral("stale_old")).toLongLong(), 2, "stale_old");
      checkEq(f.value(QStringLiteral("fail")).toLongLong(), 5, "fail 是四种之和");
      checkEq(f.value(QStringLiteral("consec")).toLongLong(), 3, "consec");
      checkEq(f.value(QStringLiteral("consec_max")).toLongLong(), 3, "consec_max");
   }
}

int main(int argc, char **argv)
{
   QCoreApplication app(argc, argv);

   std::printf("scan selftest -- no hardware, no GUI, hand-driven clock\n\n");

   test_grid();
   test_totalpower();
   test_randommode();
   test_onfly_pure();
   test_csv();
   test_csvalign();
   test_resumeload();
   test_arrive();
   test_run();
   test_saveas_controller();
   test_onfly_run();
   test_onfly_lag();
   test_spiral_plan();
   test_spiral_legs();
   test_spiral_stats();
   test_spiral_estimate();
   test_spiral_gate();
   test_spiral_run();
   test_aborts();
   test_retest();
   test_preflight();
   test_plancap();
   test_limitguard();
   test_prefs();
   test_editgate();
   test_advprefs();
   test_faultreset();
   test_limitsw();
   test_homing();
   test_span();
   test_origin();
   test_bushealth();
   test_autorecover();
   test_meter_sources();
   test_meter_meta();
   test_scanlog_saveas();
   test_meterlog();
   test_ophir();
   test_runlog_write_parse();
   test_runlog_backpressure();
   test_runlog_trim();
   test_stale_kind();
   test_bus_runstat();
   test_meter_summary_fields();

   std::printf("\n%d passed, %d failed, %d skipped\n", g_pass, g_fail, g_skip);
   return g_fail == 0 ? 0 : 1;
}
