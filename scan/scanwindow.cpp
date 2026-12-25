#include "scanwindow.h"

#include "ophircom.h"

#include "mapcanvas.h"
#include "metercurve.h"
#include "meterlog.h"
#include "runlog.h"
#include "scanstyle.h"

#include <QAbstractSpinBox>
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QFont>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QResizeEvent>
#include <QScrollArea>
#include <QScrollBar>
#include <QSet>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QStandardItemModel>
#include <QSplitter>
#include <QStringList>
#include <QStatusBar>
#include <QStyle>
#include <QStyleOptionSpinBox>
#include <QThread>
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <cmath>
#include <cstdio>

namespace scan {

static const char *kBannerWarn =
   "QLabel#banner { background:#4a3a12; color:#ffd479; padding:6px; border-radius:4px; }";
static const char *kBannerFault =
   "QLabel#banner { background:#5a1f1f; color:#ffb3b3; padding:6px; border-radius:4px; }";
static const char *kBannerInfo =
   "QLabel#banner { background:#1d3346; color:#a9cfe8; padding:6px; border-radius:4px; }";

/* 横幅浮在画布顶上时离画布左边/上边留的空。贴着边也行, 但画布那圈边框会把它的圆角吃掉。
 * 画布顶上本身已经空出一条带子给它了 (MapCanvas::kBannerBand, 40px) —— 这个数说的是
 * 横幅**在那条带子里**再缩进多少, 两个数合起来才是"HUD 不会被压住"。 */
static const int kBannerInset = 6;

/* 「打开 CSV」那一族横幅的自灭时间 (2026-09-30, §49.11)。5 秒, 而且是**故障也灭**。
 *
 * 别的红横幅不自动消失, 理由是"无人值守的一趟扫下来, 一闪而过的提示等于没提示"; 这一族
 * 恰好相反 —— 它们全都是操作员刚点完「打开 CSV」的回音, 人就坐在屏幕前, 而这条横幅压在
 * 画布顶上, 赖着不走只会挡住刚打开的那半场数据。 */
static const int kBannerOpenMs = 5000;

/* 默认 CSV 目录的名字 —— **exe 旁边**那个 scan_out, 与 scan.ini / scan.qss 同一个目录。
 *
 * **2026-10-08 起不再是"相对当前工作目录"**。这条是打包发出去之后才显形的: 工作目录跟着
 * **启动方式**走, 不跟着程序走 —— 双击是 exe 所在目录, 快捷方式看「起始位置」, 而
 * **以管理员身份运行**时 Windows 给的是 C:\Windows\System32 (开 Npcap 网卡常要管理员)。
 * 于是同一份程序在不同机器上会把数据静默落到三个不同的地方, 而屏幕上只有路径框那一行字
 * 是线索。scanprefs.cpp 的 prefsPath 与 scanstyle.cpp 的 stylePath 从一开始取的就是
 * applicationDirPath (那儿写着"从哪儿双击启动都找得到"), CSV 这一族漏了同一条规矩。
 *
 * **目录由 outDirPath() 保证存在** (见下面的 ensureOutDir), 于是路径框里显示的那个目录
 * 去资源管理器里一定找得到。从前它要到按下「开始扫描」、走到 ScanLog::beginNew 才被建
 * 出来 (那是全仓库唯一一处 mkpath), 于是"打开程序, 照框里那行字去看"看到的是空的 ——
 * 打包现场报的就是这个现象。 */
static const char *kOutDir = "scan_out";

/* 默认输出目录 (绝对路径)。**只算路径, 不建目录** —— 建目录是 ensureOutDir 的事,
 * 而它只在"这个目录里马上要落一个文件"的两处被叫 (两个 apply*DefaultName)。
 * 两个"文件对话框从哪儿开"的调用点不该顺手在盘上建东西。 */
static QString outDirPath()
{
   return QDir(QCoreApplication::applicationDirPath()).filePath(QString::fromLatin1(kOutDir));
}

/* 把默认输出目录建出来 (已经有了就是个空动作)。
 *
 * 失败**不在这里报**: 这一处只负责"让人看得见它", 真正写不下去的时候
 * ScanLog::beginNew 自己会报一句「新建目录失败: <路径>」, 而那才是该出红横幅的地方 ——
 * 在这里再报一次只会让同一件事出两句文案。 */
static void ensureOutDir()
{
   const QString d = outDirPath();
   if (!QDir(d).exists())
      QDir().mkpath(d);
}

/* 横幅里报路径一律只留文件名 (2026-09-30, §49.11)。
 *
 * 横幅浮在画布顶上, 宽度就是画布的宽度, 一行大约放得下 40 个汉字。而一条
 * `C:\Users\...\EC_CPP\scan_out\scan_20260930_120000.csv` 自己就有 60 多个字符 ——
 * 带上它, 整条横幅非折成两行不可, 而画布顶上只留了一条 40px 的带子 (MapCanvas::
 * kBannerBand), 折出来的第二行就直接压住网格了。
 *
 * 目录并没有丢: 参数栏那个「CSV 输出」框一直写着数据落到哪个目录, 选择文件对话框也是从
 * 那儿开的; 文件名里那串时间戳才是"这是哪一份"的唯一凭据。 */
static QString shortPath(const QString &p)
{
   return QDir::toNativeSeparators(QFileInfo(p).fileName());
}

/* 读数的显示格式 (量级从 nW 到 W 那一带, 不固定小数位) 已经搬到 powermeter.cpp 的
 * formatReading(): 「最近读数」与「统计」那四个数共用它, 而单位换算 (powerText / scaleFor)
 * 也要用它 —— 三处各写一遍的话, 迟早一处改了另两处没改。那里在 SCAN_COMMON_SRC 里,
 * 自检直接测得到 */

/* ---------------------------------------------------------------- 参数框: 项表 + [保存][取消] */

/* 框号。**顺序就是 buildUi 里 addPanel 的顺序**, 一块框只在这里出现一次。
 *
 * 「色标 (功率)」也在这张表里, 虽然它是纯显示设置 —— 它里面有一个要记进 ini 的模式
 * (「自动跟随」) 和一个要等手动模式的按钮 (「按数据定标」), 那两条判据也得有个住处,
 * 而"哪一块框的控件归哪一处管"最好一眼能数清楚。
 *
 * 「功率计」**不在这张表里** (2026-09-22 起): 那一整块框的判据是"当前选了哪个取样源"决定
 * 的, 一个框里还带条件露不露的行, 用一张静态表反而说不清。它走 refreshMeterPanel() ——
 * 仍然只有一处写 (见那儿)。 */
enum PanelIdx
{
   PI_PARAM = 0,   /* 扫描参数 */
   PI_HOME,        /* 回零 */
   PI_ADV,         /* 高级选项 */
   PI_SHADE,       /* 色标 (功率) */
   PI_N
};


/* 控件的值 <-> QVariant。按钮没有"值" (它触发动作, 不回退), 返回无效 QVariant ——
 * 于是两个按钮永远不会让一框变"未保存" (见 panelDiffers) */
static QVariant gateValue(const QWidget *w)
{
   if (const auto *s = qobject_cast<const QSpinBox *>(w))
      return s->value();
   if (const auto *d = qobject_cast<const QDoubleSpinBox *>(w))
      return d->value();
   if (const auto *c = qobject_cast<const QComboBox *>(w))
      return c->currentIndex();
   if (const auto *b = qobject_cast<const QCheckBox *>(w))
      return b->isChecked();
   if (const auto *e = qobject_cast<const QLineEdit *>(w))
      return e->text();
   return QVariant();
}

/* 回退一个控件(← 基线)。**刻意不挂 QSignalBlocker**: 值改完要重新下推给控制器与参数, 靠的
 * 就是 valueChanged / currentIndexChanged; 拦了信号就成了"界面回到旧值, 控制器还拿着新值"。 */
static void gateSetValue(QWidget *w, const QVariant &v)
{
   if (!v.isValid())
      return;
   if (auto *s = qobject_cast<QSpinBox *>(w))
      s->setValue(v.toInt());
   else if (auto *d = qobject_cast<QDoubleSpinBox *>(w))
      d->setValue(v.toDouble());
   else if (auto *c = qobject_cast<QComboBox *>(w))
      c->setCurrentIndex(v.toInt());
   else if (auto *b = qobject_cast<QCheckBox *>(w))
      b->setChecked(v.toBool());
   else if (auto *e = qobject_cast<QLineEdit *>(w))
      e->setText(v.toString());
}

void ScanWindow::addPanel(int pi, QGroupBox *box, const QList<GateItem> &items)
{
   if (pi < 0 || pi >= m_panels.size())
      return;
   PanelItems &p = m_panels[pi];
   p.box        = box;
   p.items      = items;
   p.title_base = box->title();
   /* 这一框的值随时都能改 —— 没有「编辑」这个动作了, 于是"在不在编辑态"这个变数消失。
    * 状态机照旧用着 (标记的措辞只此一处, 自检钉着它) */
   editgate::begin(&p.gate);
   /* [保存][取消] 那一行要等这里才有 box 可用 (panelBar 先造出来, 位置在这儿才摆)
    * —— 四块框的调用顺序都是 panelBar 紧接着 addPanel */
   placePanelBar(pi);
}

/* [保存][取消] 那一行。**它是框的孩子, 不进框的布局** —— 要跟标题排在同一行, 就只能自己
 * 摆: 框标题不在任何布局里, 它是样式画出来的。
 *
 * 摆法见 placePanelBar()。这里只把那一行造出来, 尺寸按自己的 sizeHint (两个按钮 + 间距),
 * 不 stretched 满宽 —— 满宽的那块空白会盖住左边标题那一带的命中区。 */
QWidget *ScanWindow::panelBar(int pi, QGroupBox *box)
{
   PanelItems &p = m_panels[pi];
   QWidget *bar = new QWidget(box);
   QHBoxLayout *h = new QHBoxLayout(bar);
   h->setContentsMargins(0, 0, 0, 0);
   h->setSpacing(6);

   p.btnSave   = new QPushButton(QStringLiteral("保存"), bar);
   p.btnCancel = new QPushButton(QStringLiteral("取消"), bar);
   for (QPushButton *b : { p.btnSave, p.btnCancel })
      /* **不设固定高**, 让它按自己的 sizeHint 走 —— 但**必须先把这个 objectName 挂上**:
       * main.cpp 那条 QPushButton 规则上的 padding 是按框里的大按钮定的 (上下各 5px), 照那个
       * 算出来的自然高度是 28px, 硬压成标题那一行的高度就会把字挤成一条缝。样式表里
       * QPushButton#panelbar 那条把内边距压掉了, 自然高度就成了"字高 + 边框" */
      b->setObjectName(QStringLiteral("panelbar"));
   p.btnSave->setToolTip(QStringLiteral("把本组各项写入 scan.ini。"));
   p.btnCancel->setToolTip(QStringLiteral("恢复为上次保存的值并下发控制器。"));

   connect(p.btnSave,   &QPushButton::clicked, this, [this, pi] { onPanelSave(pi); });
   connect(p.btnCancel, &QPushButton::clicked, this, [this, pi] { onPanelCancel(pi); });

   h->addWidget(p.btnSave);
   h->addWidget(p.btnCancel);

   /* 灰不灰只由 refreshEditability 一处改; 这里先摆成"没有改动"的样子 (两个都灰) */
   p.btnSave->setEnabled(false);
   p.btnCancel->setEnabled(false);

   p.bar = bar;
   /* 框一变宽就得重摆 (它不在布局里, 不会自己跟): 窗口缩放、分隔条拖动、参数栏出滚动条
    * 都会改框宽, 而**最后那个不会给 ScanWindow 发 resizeEvent** —— 只能挂在框自己身上。
    * 位置由 addPanel() 摆 (那时 p.box 才填上) */
   box->installEventFilter(this);
   return bar;
}

/* 那一行摆到框标题的右端, 与标题同一行。
 *
 * 标题那一行的下沿就是 contentsRect().top() —— 样式按标题字高在框顶上留出这么一条, 框里
 * 的布局从它下面开始 (本程序带了样式表, 量出来是 18px, 与标题字齐平)。所以不需要去问样式
 * 要几何, 也不需要改框的边距。
 *
 * **高度取那一行自己的 sizeHint**, 不从外面塞一个数进来: 它 = "字高 + 上下边框", 也就是
 * QPushButton#panelbar 那条规则算出来的自然高度。字体被调大时它自己跟着长, 框也会跟着变高
 * (框的标题那一行是按字高留的), 不会把字挤掉。 */
void ScanWindow::placePanelBar(int pi)
{
   const PanelItems &p = m_panels[pi];
   if (p.bar == nullptr || p.box == nullptr)
      return;

   const int w = p.bar->sizeHint().width();
   p.bar->setGeometry(p.box->contentsRect().right() - w + 1, 0, w, p.bar->sizeHint().height());
   /* 它跟框里的控件是兄弟: 后建的默认压在它上面。这一条是保险 (两边本来不重叠) */
   p.bar->raise();
}

void ScanWindow::placePanelBars()
{
   for (int pi = 0; pi < m_panels.size(); pi++)
      placePanelBar(pi);
}

bool ScanWindow::eventFilter(QObject *o, QEvent *e)
{
   if (e->type() == QEvent::Resize)
      for (int pi = 0; pi < m_panels.size(); pi++)
         if (m_panels[pi].box == o)
         {
            placePanelBar(pi);
            break;
         }
   return QMainWindow::eventFilter(o, e);
}

/* F5: 把 exe 旁边那个 scan.qss 重新读一遍 (见 scanstyle.h)。外观调一次编一次太慢, 这条是
 * 给"改文件 -> 按一下 -> 看"用的。
 *
 * 换完样式**要重摆 [保存][取消] 那一行**: 它的高度 (以及框标题那一行的高度) 都是样式算出来
 * 的, 改了 padding 或字号就变了。立刻摆一次, 再等这一拍的 polish 走完补一次 —— 框自己因此
 * 收到的 Resize 也会走 eventFilter, 三条路随便哪条先到都不吃亏。 */
void ScanWindow::reloadStyle()
{
   qApp->setStyleSheet(styleLoad());
   placePanelBars();
   QTimer::singleShot(0, this, [this] { placePanelBars(); });

   /* 说一句做了什么: 这个键不弹窗、也没有菜单项, 不给回话就分不出"读到了"和"没反应" */
   hint(QStringLiteral("已重新载入界面样式: %1。").arg(shortPath(stylePath())), false);
}

void ScanWindow::panelCapture(int pi)
{
   PanelItems &p = m_panels[pi];
   p.baseline.clear();
   for (const GateItem &it : p.items)
      p.baseline.append(gateValue(it.w));
}

/* "有没有改动"= **逐项与基线比对**算出来的, 不是一个"改过没有"的布尔标记 —— 程序自己也会改
 * 控件值 (按数据定标 / 真机三项 / CSV 缺省名), 布尔标记分不出是谁改的, 而且改回原值也不会
 * 自己消失。比对是幂等的: 改回原值, 标记自己落下去。 */
bool ScanWindow::panelDiffers(int pi) const
{
   const PanelItems &p = m_panels[pi];
   for (int i = 0; i < p.items.size() && i < p.baseline.size(); i++)
      if (gateValue(p.items[i].w) != p.baseline[i])
         return true;
   return false;
}

/* 回灌 = 控件 ← 基线, 并且**不拦信号** —— 这一框的值下推给控制器/画布靠的正是那些
 * valueChanged / currentIndexChanged。 */
void ScanWindow::panelRevert(int pi)
{
   const PanelItems &p = m_panels[pi];
   m_panelRevert = true;      /* 见 m_panelRevert 那条注 */
   for (int i = 0; i < p.items.size() && i < p.baseline.size(); i++)
      gateSetValue(p.items[i].w, p.baseline[i]);
   m_panelRevert = false;

   /* 色标那一对**在回灌途中是被让开的** (见 onShadeLoChanged): lo 先落地时 hi 还是旧值,
    * 那一瞬的区间是反的。两个都退完了在这里补一次, 画布拿到的才是最后那对。
    *
    * ★ **这一句是色标回灌唯一的画布下推点** (两条槽都被 m_panelRevert 挡住了), 而框里那两个数
    * 是**显示值** —— 所以必须自己乘除数, 不然「取消」之后画布与框里的数会差 d 倍。
    * 除数取的是**已经退回去之后**的那个单位 (单位那一项也在 items 里, 上面那个循环已经把它
    * 退回去了): 单位与两个数是一起退的, 于是重算出来的原始值与基线逐字相同。 */
   if (pi == PI_SHADE && m_edShadeLo != nullptr && m_edShadeHi != nullptr)
   {
      const double d = shadeUnitDivisor(shadeUnitMode());
      m_canvas->setShadeRange(m_edShadeLo->value() * d, m_edShadeHi->value() * d);
      /* 单位那一项也在 items 里, 所以它上面已经跟着退回去了 —— 而**它退的那一下是让开的**
       * (onShadeUnitChanged 看 m_panelRevert), 画布还顶着换之前那个单位。这里补一次,
       * 否则「取消」之后色标条上的数与两个框会差 d 倍 */
      applyShadeUnitUi();
   }
}

/* 「单点停留」框在值为 0 时显示什么 (2026-10-29, §54.8)。
 *
 * 只有**非随机的走法**的 0 是连续行进 —— 行那两种各是一行, 两种环形各是一条边; 随机那两种的
 * 0 仍然逐点停 (onFly 判据里那条 modeRandom), 这时显示「连续行进」是在说假话, 让回 0 ms。
 * 判据读控件自己此刻的选中项, 与 need_row_mode 那条同一个体例 —— 不另记状态。改动只在文本
 * 真的不一样时落下去, 所以从 refresh() 每拍调也不会每拍重排一次。 */
void ScanWindow::syncDwellSpecialText()
{
   if (m_edDwell == nullptr)
      return;
   const bool continuous =
      !modeRandom(modeFromIndex(m_cbMode != nullptr ? m_cbMode->currentIndex() : 0));
   const QString want = continuous ? QStringLiteral("连续行进") : QString();
   if (m_edDwell->specialValueText() != want)
      m_edDwell->setSpecialValueText(want);
}

static bool isAutoRangeText(const QString &text)
{
   return text.contains(QStringLiteral("AUTO"), Qt::CaseInsensitive)
       || text.contains(QStringLiteral("自动"));
}

/* 把设备给的那一项量程字 ("30.0mW" / "300uW" / "3.00 mW") 折成 W; 认不出 -> < 0。
 * 用来在连续行进默认固定量程时挑**满量程最大**的那一档 —— 先保证不饱和。 */
static double rangeScaleW(const QString &text)
{
   const QString s = text.trimmed();
   int i = 0;
   while (i < s.size() && (s.at(i).isDigit() || s.at(i) == QLatin1Char('.')
                           || s.at(i) == QLatin1Char(',')))
      i++;
   if (i <= 0)
      return -1.0;

   QString num = s.left(i);
   num.replace(QLatin1Char(','), QLatin1Char('.'));
   bool ok = false;
   const double v = num.toDouble(&ok);
   if (!ok || v <= 0.0)
      return -1.0;

   const QString u = s.mid(i).trimmed().toLower();
   if (u.startsWith(QStringLiteral("mw"))) return v * 1e-3;
   if (u.startsWith(QStringLiteral("uw"))) return v * 1e-6;
   if (u.startsWith(QString(QChar(0x03BC)) + QLatin1Char('w'))) return v * 1e-6; /* µW */
   if (u.startsWith(QString(QChar(0x00B5)) + QLatin1Char('w'))) return v * 1e-6; /* µW */
   if (u.startsWith(QStringLiteral("nw"))) return v * 1e-9;
   if (u == QStringLiteral("w") || u.startsWith(QStringLiteral("w "))) return v;
   return -1.0;
}

void ScanWindow::maybeApplyContinuousRange()
{
   const bool cont = m_edDwell != nullptr && m_edDwell->value() == 0
      && !modeRandom(modeFromIndex(m_cbMode != nullptr ? m_cbMode->currentIndex() : 0));

   /* 离开连续: 下一次进入时重新给默认档 */
   if (!cont)
   {
      m_contRangeApplied = false;
      return;
   }
   if (m_contRangeApplied)
      return;

   /* 运行中/装载态不动设备 (换量程会停流重开); 等下一次 refresh 再说 */
   if (m_ctl->running() || m_ctl->loaded())
      return;

   /* 只有真机有量程下拉; 没打开就没有选项表 */
   if (m_meter != m_ophir || m_ophir == nullptr || !m_ophir->isOpen())
      return;
   if (m_cbRange == nullptr || m_cbRange->count() == 0)
      return;

   /* 用户已经自己选了固定档: 尊重它, 不再换 */
   if (!isAutoRangeText(m_cbRange->currentText()))
   {
      m_contRangeApplied = true;
      return;
   }

   /* 选项表由设备给; 挑**满量程最大**的固定档 —— 先保不饱和。选项顺序不假设
    * (认不出来的项退回"第一个非 AUTO")。 */
   int    idx   = -1;
   int    first = -1;
   double best  = -1.0;
   for (int i = 0; i < m_cbRange->count(); i++)
   {
      if (isAutoRangeText(m_cbRange->itemText(i)))
         continue;
      if (first < 0)
         first = i;
      const double w = rangeScaleW(m_cbRange->itemText(i));
      if (w > best)
      {
         best = w;
         idx  = i;
      }
   }
   if (idx < 0)
      idx = first;
   if (idx < 0)
   {
      m_contRangeApplied = true;   /* 设备只有 AUTO, 没有可换的档 */
      return;
   }

   const QString old = m_cbRange->currentText();
   const QString txt = m_cbRange->itemText(idx);
   m_cbRange->setCurrentIndex(idx);   /* 触发 onMtrRangeChanged: 停流 -> 改 -> 重开 */
   m_contRangeApplied = true;
   hint(QStringLiteral("连续扫描已把量程从 %1 改为 %2。").arg(old, txt), false);
}

/* 全部参数控件 setEnabled 的**唯一写点**。由 refresh() 每拍调用。
 * 每拍顺手把"有没有改动"重算一遍 (比对是幂等的, 每拍重算比在信号里点灯更难写错)。 */
void ScanWindow::refreshEditability()
{
   /* 勾选框/ini 那几条路可能改了扫描方式而没走 currentIndexChanged 的那条连接;
    * 这里每拍对一次 (文本没变就什么都不做) */
   syncDwellSpecialText();
   /* 连续行进默认固定量程: 只在"进入连续"那一刻做一次, 用户之后选 AUTO 不再强改 */
   maybeApplyContinuousRange();

   const bool running = m_ctl->running();
   /* 装载态锁的是 Running 那一批里"这一趟怎么走 / 往哪写"的那些 (GateItem.lock_loaded),
    * 不是整批复用 —— 速度那两项在装载态是**真改得动**的 (按「继续」时才读), 锁它们是错的 */
   const bool loaded = m_ctl->loaded();

   for (int pi = 0; pi < m_panels.size(); pi++)
   {
      PanelItems &p = m_panels[pi];
      bool any_locked = false;

      for (const GateItem &it : p.items)
      {
         const bool lock = (running && it.lock_running) || (loaded && it.lock_loaded);
         bool ok = !lock;
         any_locked = any_locked || lock;
         /* 空的下拉框打不开: 真机那三项在设备没报这一项时是空的 */
         if (ok)
            if (const auto *cb = qobject_cast<const QComboBox *>(it.w))
               ok = cb->count() > 0;
         /* 「按数据定标」在自动跟随时是多余的 (它做的事每帧都在做), 灰掉。
          * 判据跟勾选框的状态走而不是"模式", 所以它跟着勾一起变, 不用另外记一份 */
         if (ok && it.need_manual)
            ok = (m_cbShadeAuto == nullptr) || !m_cbShadeAuto->isChecked();
         /* 「起始方向」只在**按行走的那两种**下有用: 随机那两种每步都是随机跳; 两种环形
          * 从哪一角起绕由走法本身定, start_positive 根本不参与 (buildPlan 在翻向之前就分流了)。
          * 判据读**控件自己**当前选中的那一项, 与 need_manual 那条同一个体例: 它跟着模式一起变,
          * 不另记状态 */
         if (ok && it.need_row_mode)
            ok = modeRow(modeFromIndex(m_cbMode != nullptr ? m_cbMode->currentIndex() : 0));
         /* 「每点采样」在连续行进里一个数都不读 (每格只取一笔, 2026-10-29 §54)。
          * **运行中读控制器的冻结值**: 逐点停那一轮里把「单点停留」改成 0 不会切走法,
          * 那几格读的仍是平均 —— 这时它必须继续亮着。没在跑时按面板此刻的值算 (与
          * need_row_mode 同一条: 跟着控件自己变, 不另记状态) */
         if (ok && it.need_stop_mode)
         {
            const bool of = running ? m_ctl->onTheFly()
                                    : (m_edDwell != nullptr && m_edDwell->value() == 0
                                       && !modeRandom(modeFromIndex(
                                             m_cbMode != nullptr ? m_cbMode->currentIndex()
                                                                 : 0)));
            ok = !of;
         }
         it.w->setEnabled(ok);
      }

      const bool dirty = panelDiffers(pi);
      if (dirty)
         editgate::markDirty(&p.gate);
      else
         editgate::undirty(&p.gate);

      /* 标题只在不同的时候重设: 每拍 setTitle 就是每拍重排一次版面 */
      const QString t = p.title_base + QString::fromUtf8(editgate::titleMark(p.gate));
      if (p.box != nullptr && p.box->title() != t)
         p.box->setTitle(t);

      /* 这一框没改动时两个都按不动: 「保存」写下去的就是盘上已经有的那一份, 「取消」要退的
       * 就是此刻屏幕上的这一份 —— 两个都是空动作, 亮着只会让人以为还有事没做完。
       * 「取消」另有一条: 运行中且这一框有锁住的项时也按不动 —— 那几项正是"跑到一半不能动"
       * 的几何, 回退会把它们改掉, 而这个按钮不是给"绕过锁"用的。 */
      if (p.btnSave != nullptr)
         p.btnSave->setEnabled(dirty);
      if (p.btnCancel != nullptr)
         p.btnCancel->setEnabled(dirty && !any_locked);
   }

   /* 不是参数、但也只能在运行外按的动作按钮 (原先是跟着那张"扫描中锁住"的表走的)。
    *
    * **打开态下也亮** (2026-09-30, §49.9): 按它就是**换一份** —— 用户原话是"打开 csv 的时候
    * 不要只有一个中止按钮", 也就是说"想看看/接着另一份"不该先按「中止」放弃手里这一份。
    * 从前它在这里是灰的, 理由是"再打开一份"的后半段破坏性、新句柄没开成会留下撕裂的装载态
    * —— 那件事现在由控制器那边解决 (loadResume 失败时一个字节都不动, 见它的注释),
    * 这里是那条判据的另一半。
    *
    * **没连接也亮** (2026-10-28): 读一份 CSV 一个总线帧都不发, 而它从这一轮起有了一个
    * **不需要总线**的用途 —— 离线查看 (用户原话: 「我要没有连接的时候也能读取csv展示结果」)。
    * 装载完之后「继续」「重测选中点」照旧是灰的 (那两个要发新动作, 见 refresh() 里那两处),
    * 但屏幕上不是"一张谁也动不了的图": 「中止」放弃这次打开、「新建 CSV」回到新建、
    * 这个按钮自己换一份, 三条路都按得动。**「中止」不在此列**的原话: 它是"退出去"的那一个,
    * 断了线正得靠它退出装载态 (见 refresh() 里那一行)。
    *
    * 2026-09-30 §47.2 曾经在这里加过 `&& m_connected`, 理由是"装载完能做的只有「继续」"。
    * 那条理由现在被"离线查看"取代 —— 取舍与代价见 docs/scan_sweep.md §52。 */
   if (m_btnOpen != nullptr)
      m_btnOpen->setEnabled(!running);

   /* 「新建 CSV」的判据**只有 !running** (2026-09-30, §49.3) —— 与「中止」同族, 与「打开」
    * 那条刻意不同: 它不发任何总线帧, 也不依赖"装载完之后能不能干活"。反过来, 在**装载态 +
    * 断线**这个组合下它和「中止」都是能退出来的口子: 一份采完的文件上「继续」是灰的、几何
    * 那几项与参数框的 [取消] 全按不动 —— 两条退路各管一种意图 (原地放弃 / 换一份新的)。 */
   if (m_btnNew != nullptr)
      m_btnNew->setEnabled(!running);

   /* 「功率计」那一整块框。它不在上面那张表里, 判据全在 refreshMeterPanel() 里 —— 从这一处
    * 转过去, 于是"可用性只有一处写"这条规矩在这一块上也成立 */
   refreshMeterPanel();
}

/*
 * 「功率计」那一框的**全部判据**: 灰不灰 + 哪几样露出来。只由 refreshEditability() 调
 * (即 30Hz 的 refresh() 末尾), 与其余控件同一条规矩 —— **每拍重算, 不缓存**。
 *
 * 这一框不在可用性表里, 因为它里面没有"参数", 只有一台随时可以接上/断开的仪器; 而它的用处
 * 恰恰是"还没连总线, 先把真机打开" —— 归到那张表里就得先过一个门, 那正是当初要解决的问题。
 *
 * 四条判据:
 *   ① 真机没打开     -> 只有「重试」能按 ("装没装 StarLab"与"表头插没插"都要能自己出来)
 *   ② 扫描正在跑     -> 设备三项不给改 (那三项 = 停流 → 改 → 重开流, 手册要求不能与采集并行)。
 *                       2026-09-29 §41.4 之前这里还写着"记录也开不了 (跟随的点直接写在扫描那份
 *                       CSV 里)" —— 跟随那条路撤掉之后, 扫描期间记录下来的就是曲线上那些数,
 *                       没有"记了个空文件"这回事, 那一条判据去掉了。
 *                       **同一条判据也管"已装载续扫"** (§45): 续扫那份 CSV 的表头是**上次**
 *                       beginNew 写的 meterMetaLines (哪台仪器 / 什么探头 / 什么波长), 追加时
 *                       不重写 —— 装载期间换掉, 按「继续」补出来的行与表头说的不是一台仪器,
 *                       而**文件里看不出来**。这一点在"已中止"态也有, 只是装载态把这个窗口
 *                       从几秒拉长到可以停几个小时
 *   ③ 正在记录       -> 那一个按钮改名「停止记录」, 并且**永远可按** (停写文件不需要前提)
 *   ④ 正在改设备配置 -> 设备三项自己锁住 (工作线程里是 停流 → 改 → 重开流)
 *
 * **`m_mlog->running()` 在这个函数里已经没有用了**: 2026-09-28 起采集常开, 它恒为真。
 * 凡是拿它当灰化判据的地方都必须改指向 `recording()` —— 漏一处就是"那个控件永久灰着",
 * 不报错、不崩、自检也照旧全绿 (这一块框进不了自检, 见 docs/scan_sweep.md §36)。
 */
void ScanWindow::refreshMeterPanel()
{
   const bool running   = m_ctl->running();
   const bool loaded    = m_ctl->loaded();   /* 装载态: 判据②的同一条, 理由见上面那段 */
   const bool open      = (m_meter != nullptr && m_meter->isOpen());
   const bool recording = (m_mlog != nullptr && m_mlog->recording());
   const bool cfgBusy   = m_cfgBusy;
   const bool isOphir   = (m_meter != nullptr && m_meter == m_ophir);

   /* ---- 哪几样露出来 ---- */

   /* 「重试」两个时机: 打开失败, 或**采集卡死** (发了请求没人回, MeterLog 刻意停在那儿等)。
    * 后者原来靠换源与「停止」→「开始」出去, 那两个入口随面板简化一起没了 */
   if (m_btnMtrRetry != nullptr)
   {
      const bool stuck = (m_mlog != nullptr && m_mlog->timedOut());
      m_btnMtrRetry->setVisible(!m_mtrOpening && ((m_mtrTried && !open) || stuck));
      m_btnMtrRetry->setEnabled(!m_mtrOpening);
   }

   /* 真机那一块 (波长/量程/模式/Filter + 设备信息)。设备没开就没有选项表可填 */
   if (m_devBox != nullptr)
      m_devBox->setVisible(open && isOphir);

   /* 「设备」那一行**常驻** (它不在 m_devBox 里): 打不开的时候正是最需要它的时候 ——
    * 那台换一台再按「重试」就是它的用处。灰只有两个理由: 枚举结果还没到 (空表), 或正在打开。
    *
    * **扫描中不给换**: 换设备会清缓冲 + 重开, 而扫描每一个点的读数都从这条路上来 ——
    * 半途换一台就是让同一份 CSV 里混两台探头的数据。这与那三个配置框的判据是同一条
    * (**装载状态也锁**, 理由见上面判据②那段)。
    * 旁边那个「重试」**不锁** —— armRun 要求功率计打开, 装载着却打不开表的时候,
    * 那正是唯一的出路 */
   if (m_cbMtrDev != nullptr)
      m_cbMtrDev->setEnabled(m_cbMtrDev->count() > 0 && !m_mtrOpening && !running && !loaded);

   /* 真机那几项: 设备开着才可改, 扫描中不给改 (那几项会重开流), 空选项表也不放开
    * (探头没有这一项, 放开就是个假控件 —— Filter 在光电二极管之外的探头上就是这一种)。
    * 原来这里判的是 `!rec`, 意思是"别在采着的时候改配置" —— 采集常开之后那个意思由 cfgBusy
    * 承担 (它由工作线程的 infoChanged / configFailed 关掉) */
   for (QComboBox *cb : { m_cbWl, m_cbRange, m_cbMeasMode, m_cbFilter })
      if (cb != nullptr)
         cb->setEnabled(open && isOphir && cb->count() > 0 && !running && !loaded && !cfgBusy);

   /* 「添加波长」与那三项同一格: 它也是"停流 → 改 → 重开"的一段 (而且它还要写设备),
    * 所以扫描中与 cfgBusy 期间都不放开。**它不判 count()>0**: 波长表空着的时候添加正是
    * 唯一的出路。
    * **这一行的控件 2026-09-28 晚起是藏着的** (§37.12): 下面这两句照旧算, 只是没人看得见 ——
    * 留着是为了"恢复显示"那一刻不用再想可用性怎么写 (藏 ≠ 删) */
   if (m_btnWlAdd != nullptr)
      m_btnWlAdd->setEnabled(open && isOphir && !running && !loaded && !cfgBusy);
   if (m_sbWlAdd != nullptr)
      m_sbWlAdd->setEnabled(open && isOphir && !running && !loaded && !cfgBusy);

   /* ---- 间隔 ----
    * **永远可改**: setInterval 只把"下一次"按新值重排, 不打断已经在飞的那一个请求。
    * 2026-09-29 §41.3 起它**也是扫描的节奏** —— 一个点的 N 笔采样要等这条流喂够, 于是扫描中
    * 改它, 下一个点的读期限与「预计全程」都跟着变 (手上那个点照旧按它开始时的预算) */
   if (m_edMtrInterval != nullptr)
      m_edMtrInterval->setEnabled(true);

   /* ---- 记录那**一个**按钮 (开与关共用, 见 §37.10) ----
    * 字与可用性都在这里定, 别处不再碰它。开着的时候**永远可按** —— 停写文件不需要任何前提;
    * 没开的时候把理由写出来 (灰按钮本身不会说话)。
    * **"扫描中"那一条 2026-09-29 §41.4 去掉了**: 它原来写的是「跟随的点写入扫描那份 CSV」,
    * 而跟随那条路已经撤掉, 扫描的点就是连续读数那条流 —— 扫描期间记录下来的正是曲线上那些
    * 数, 没有"记了个空文件"这回事。剩下的唯一前提是表开着。
    * 按钮本身自 §41.1 起**是藏着的**, 这一段照旧每拍算 (§37.12 那个"藏 ≠ 删"的写法);
    * 两个字都**先比再写**: 这是 30 Hz 那条路上的一格, 每拍无条件 setText 会让按钮每拍重绘一次 */
   if (m_btnMtrRec != nullptr)
   {
      const QString want = recording ? QStringLiteral("停止记录") : QStringLiteral("开始记录");
      if (m_btnMtrRec->text() != want)
         m_btnMtrRec->setText(want);

      if (recording)
      {
         m_btnMtrRec->setEnabled(true);
         if (m_btnMtrRec->toolTip() != QStringLiteral("只停写文件; 采集与曲线照旧。"))
            m_btnMtrRec->setToolTip(QStringLiteral("只停写文件; 采集与曲线照旧。"));
      }
      else
      {
         const QString why = !open ? QStringLiteral("功率计未打开") : QString();
         m_btnMtrRec->setEnabled(why.isEmpty());
         const QString tip = why.isEmpty()
            ? QStringLiteral("按上方路径开始写 CSV; 文件为空时写表头, 已有内容则追加。\n"
                             "采集与曲线常开, 本按钮只管文件。")
            : QStringLiteral("不可用: ") + why + QStringLiteral("。");
         if (m_btnMtrRec->toolTip() != tip)
            m_btnMtrRec->setToolTip(tip);
      }
   }
   if (m_btnMtrClear != nullptr)
      m_btnMtrClear->setEnabled(m_mlog != nullptr && m_mlog->count() > 0);
   /* 边记边导是允许的: saveBuffer() 是 const, 不碰正在写的那个文件句柄 */
   if (m_btnMtrExport != nullptr)
      m_btnMtrExport->setEnabled(m_mlog != nullptr && m_mlog->count() > 0);

   /* **下面这一族自 2026-09-29 §41.1 起是藏着的** (m_csvBox 与记录那个按钮各有一句
    * setVisible(false)): 照旧每拍算, 只是没人看得见 (§37.12 那个"藏 ≠ 删"的写法 —— 恢复显示
    * 那一刻不用再回来想可用性该怎么写)。代价是每帧几毫秒的白算, 与 §37.12 同一个取舍 */
   /* 输出路径: 正在写文件时锁住 (改了就写进另一个文件, 而界面上还显示着这一个) */
   const bool writing = (m_mlog != nullptr && m_mlog->recording());
   if (m_edMtrCsv != nullptr)
      m_edMtrCsv->setEnabled(!writing);
   if (m_btnMtrCsv != nullptr)
      m_btnMtrCsv->setEnabled(!writing);
}

/* ---------------------------------------------------------------- 功率计的打开 */

/* 真机打不开那两句原因。**只查注册表与 dll 资源, 不建 COM 对象、不碰 USB** —— 所以它随时
 * 可以调, 而 open() 一调就冻住界面。两道闸都是 open() 后面必然会撞上的那两道
 * (ophircom.cpp 的 create() 起手就是 progIdToClsid / serverPathOf / LoadTypeLibEx),
 * 提前问一遍只是为了**别让界面白冻 12 秒**再报同一件事。
 *
 * **这是预检, 不是判据**: 查得出来不等于打得开 —— 表头没插、通道 0 上没探头、别的程序占着,
 * 那几种 create() 都过得去, 失败从 open() 自己那句话里出来 (见 m_mtrWhy) */
QString ScanWindow::ophirOpenWhy()
{
   if (!OphirCom::isRegistered())
      return QStringLiteral("未找到 OphirLMMeasurement COM 对象。请安装 Ophir StarLab。");
   if (!OphirCom::isAvailable())
      return QStringLiteral("功率计组件注册不完整。请重装 Ophir StarLab。");
   return QString();
}

/* 打开功率计。**全仓库唯一的打开入口**: 构造函数那一次与「重试」都走它 —— 两条路各写一遍
 * 的话, 迟早一条改了另一条没改 (重试不清那个卡住的未决请求, 或者忘了 repaint)。
 *
 * 它做三件事: 两道不阻塞的预检 → open() (阻塞) → 按成败摆状态。
 *
 * 打开成功之后**这里不 start() 采集**: 采集是"源开着就该在采"的每拍不变量, 写在 refresh()
 * 那一处 (全仓库唯一写点)。下面那句 m_mlog->stop() 只是**把卡死解开** —— MeterLog 超时
 * 之后是刻意停在原地等的 (见 meterlog.h), 而 setSource(同一个指针) 会早退
 * (meterlog.cpp:44), 只有 stop() 能作废那个未决请求。stop 完不必 start: 下一拍 refresh()
 * 会把它拉起来 */
void ScanWindow::openMeter()
{
   if (m_mtrOpening)
      return;              /* 防重入: open() 里跑嵌套事件循环, 重试按钮可能被按第二下 */

   /* 新设备/重试: 连续行进的默认量程要重新给一次 */
   m_contRangeApplied = false;

   /* 打开之前先记一下"它本来就是开着的" —— 卡死时按「重试」走的就是这一支:
    * OphirMeter::open() 对已打开的源直接返回 true (ophirmeter.cpp:255), 一趟 COM 都不走,
    * 真正救回来的是下面那句 m_mlog->stop()。两句话不能混成一句 */
   const bool was_open = (m_meter != nullptr && m_meter->isOpen());

   m_mtrOpening = true;
   m_mtrTried   = true;
   m_mtrWhy.clear();

   refreshMeterPanel();
   refreshMeterReadout();
   /* open() 阻塞 (COM 同步开 USB 设备), 正常几百 ms、表头不在时最长 12 s。不先 repaint 的话
    * 那句「正在打开…」要等 open 回来才画得出来 —— 屏幕上是打开前的旧字, 看起来像没反应 */
   if (m_lMeter != nullptr)
      m_lMeter->repaint();

   QString why = (m_meter == m_ophir) ? ophirOpenWhy() : QString();

   if (why.isEmpty())
   {
      /* 模拟源 (那个编译开关打开时) 不走预检, open() 恒成功 */
      if (m_meter == nullptr)
         why = QStringLiteral("没有取样源");
      else if (!m_meter->open(&why) && why.isEmpty())
         why = QStringLiteral("打开失败");
   }

   m_mtrOpening = false;
   m_mtrWhy     = why;

   if (why.isEmpty())
   {
      if (m_mlog != nullptr)
         m_mlog->stop();
      hint(was_open ? QStringLiteral("采集已重新开始。")
                    : QStringLiteral("功率计已连接, 开始采集。"), false);
   }
   else
      hint(QStringLiteral("功率计打开失败, 请按「重试」。"), true);

   refresh();
}

/*
 * 「功率计」那一框每拍要跟新的字。与可用性分开: 那些归 refreshMeterPanel(), 这里只管显示。
 *
 * 曲线不在这条路上盯着 MeterLog 的信号重画, 而是**跟 30Hz 这一拍一起刷** —— 一条读数最多晚
 * 33ms 出现在屏幕上, 而少接一条信号就少一处"什么时候该重画"的判断。
 */
void ScanWindow::refreshMeterReadout()
{
   /* ---- 状态行 ----
    * **只在"还没打开"的时候出现**: 正在打开… / 未打开 · <原因>。
    * 打开着的时候**整行不显示** (2026-09-28 用户报的那一条: 那一行另一半原本把真机接的东西
    * 摆出来 —— 表头/探头型号序列号 + 波长/量程/模式 + 单位 —— 而那些字屏幕上别处全都有:
    * 波长那三项就在它下面那三个下拉框里, 型号与序列号在设备信息那一行, 源的名字在曲线左上角
    * (m_curve->setSourceName), 单位在大字读数与统计那一行。同样的话说两遍, 而这一行占的是
    * 最显眼的位置。见 docs/scan_sweep.md §37.8)
    *
    * **剩下这一半一句都不能少**: 它是"打开失败的原因"**唯一的落点** —— 不弹对话框 (表头没插时
    * 每按一次弹一个), 而横幅只放得下那句 16 字的短句。真机那两句精简过的原因见 ophirOpenWhy();
    * open() 自己回的那几句还很长 (ophirmeter.cpp 那一片), 会原样落到这儿 —— 精简不在这里做。
    *
    * OphirInfo::summary 还在拼、自检也还钉着 (selftest.cpp:4031 要求它点出表头与探头), 只是
    * 界面不再拿它显示 —— 与「MeterLog::setAverage() 保留但不露」同一个处理 (§36.11) */
   if (m_lMeter != nullptr && m_meter != nullptr)
   {
      const bool open_ok = (m_meter->isOpen() && !m_mtrOpening);

      if (!open_ok)
      {
         QString s = m_meter->kind();

         if (m_mtrOpening)
            s += QStringLiteral(" · 正在打开…");
         else
         {
            s += QStringLiteral(" · 未打开");
            if (!m_mtrWhy.isEmpty())
               s += QStringLiteral(" · ") + m_mtrWhy;
         }
         m_lMeter->setText(s);
      }

      /* 只在**状态真的换了**时才动它: 这一拍要跑 30 次。
       * 用 isHidden() 判而不是 isVisible(): 后者在父窗口还没显示时恒为 false, 分不出
       * "我藏了它"与"它还没被显示过" */
      if (m_lMeter->isHidden() != open_ok)
         m_lMeter->setVisible(!open_ok);
   }

   if (m_mlog == nullptr)
      return;

   /* ---- 状态那一行 (原来叫"计数行") ----
    * 2026-09-28 §37.11 起它**只说有事才说的话**, 三件:
    *   - 「请求无响应, 采集等待中。」—— 超时那一个是**停着等**的, 不是继续采 (见 meterlog.h),
    *     计数不涨这一点必须在界面上有个说法, 否则看起来就像程序死了;
    *   - 「改设备配置中, 采集暂停。」—— 这一两秒里 setHold 压着, 计数不涨; 2026-09-29 §41.4
    *     之前这里写的是「跟随扫描中。」, 那是**一句假话**: 扫描期间连续读数照旧在采 (扫描的
    *     每个点取的就是它), 真正让采集停下的只有"改设备配置"这一件事;
    *   - 「已写入 N 行」—— **只在记录中出**: 停了之后那个数已经由「已停止记录 (本次写入 N 行)」
    *     那句横幅交代过了, 常驻在屏幕上反而是过期的。
    * **原来那两个前缀没有了**: 「采集中 ·」是常开的、永远为真的一句话 (与"每次 N 个读数取平均"
    * 那条同一条理由), 而「缓冲 N 点」挪进了下面统计行 —— 它在那儿本来就是 `n=<同一个数>`,
    * 一个数说两遍。三件都没有 (不记录、也没卡) 时**整行不显示**, 不留一个空行
    * (先比 isHidden 再 setVisible, 与 §37.8 同一个写法) */
   if (m_lMtrCount != nullptr)
   {
      const bool wedged = m_mlog->timedOut();

      /* 缓冲满了要说出来: 屏幕上那条曲线看着照旧很健康, 只是**最旧的正在被丢掉**, 它已经
       * 不是全部了。要留全的只有一个办法 —— 让 CSV 记着 (那一份不设上限)。
       *
       * 2026-09-28 起采集常开, 缓冲**长期是满的** (那是正常的滚动显示); 于是这句只在
       * **正在记录**时才出 —— 那时它给的才是可执行的那一半意思 ("这一份文件别停") */
      const bool full = (m_mlog->full() && m_mlog->recording());

      QString t;
      if (wedged)
         t = QStringLiteral("请求无响应, 采集等待中。");
      else if (m_mlog->running() && m_mlog->held())
         t = QStringLiteral("改设备配置中, 采集暂停。");

      if (m_mlog->recording())
      {
         const QString w = QStringLiteral("已写入 %1 行").arg(m_mlog->written());
         t = t.isEmpty() ? w : t + QStringLiteral("   ") + w;
      }
      if (full)
      {
         const QString note =
            QStringLiteral("(缓冲已满, 最早的数据正在被丢弃; CSV 记录不受影响)");
         t = t.isEmpty() ? note : t + QStringLiteral("   ") + note;
      }

      m_lMtrCount->setText(t);
      m_lMtrCount->setStyleSheet(wedged ? QStringLiteral("color:#ffb020; font-weight:bold;")
                                        : full ? QStringLiteral("color:#ffb020;")
                                               : QStringLiteral("color:#7b8391;"));
      if (m_lMtrCount->isHidden() != t.isEmpty())
         m_lMtrCount->setVisible(!t.isEmpty());
   }

   /* ---- 最近一次读数 (大字号) ----
    * 取的是**最后那个样本**, 不是统计里的 last: 一次失败也该让人看见"这一次没数" */
   if (m_lMtrLast != nullptr)
   {
      const QVector<MeterLog::Sample> &v = m_mlog->samples();
      if (v.isEmpty())
      {
         m_lMtrLast->setText(QStringLiteral("—"));
         m_lMtrLast->setStyleSheet(QString());
      }
      else if (v.last().ok)
      {
         /* 数值与单位一起给 (powerText): 单位跟源头走 (模拟源是 W, 真机是设备自己报的 W/J,
          * 认不出来写「单位不明」—— 这里**不许**硬写一个 W), 而**确实是 W 时**按量级换成
          * mW / μW 显示 (0.00035 W 这种大字读起来费劲)。
          *
          * **只有屏幕换, CSV 不换**: 文件里照旧是原始值 + `# meter_unit=W`,
          * 所以屏幕上的单位可能与文件里的不同 —— 这是定下来的口径 (§37) */
         m_lMtrLast->setText(powerText(v.last().watts, unitLabel(m_meter)));
         m_lMtrLast->setStyleSheet(QString());
      }
      else
      {
         m_lMtrLast->setText(QStringLiteral("— 本次无响应"));
         m_lMtrLast->setStyleSheet(QStringLiteral("color:#ff9a9a;"));
      }
   }

   /* ---- 统计与曲线共用同一个量级 ----
    * 剩下那两个数 (最小 / 最大) **共用一个前缀**, 按这一段里最大的那个 |值| 选 (scaleFor):
    * 否则会出现 "最小 0.5 mW  最大 1.5 mW" 这种一行两个单位的读法, 比固定用 W 还难对。
    * 曲线的纵轴拿的是**同一个**前缀 —— 那一行字与那根轴说的是同一段数据, 两处换出不同的
    * 单位就是自相矛盾。
    *
    * 单位字也从 scaleFor 出, **不能再写 unitLabel()**: 数已经除过了, 单位字还写 W 的话
    * "最小 0.5 最大 1.5 (W)" 就是一句错话。空单位照旧说「单位不明」 */
   const MeterLog::Stats st = m_mlog->stats();
   const double  maxAbs  = (st.n > 0) ? std::fabs(st.max) : 0.0;
   double        scale   = 1.0;
   const QString shownUnit = scaleFor(maxAbs, m_meter != nullptr ? m_meter->unit() : QString(),
                                      &scale);
   const QString shownLabel = shownUnit.isEmpty() ? QStringLiteral("单位不明") : shownUnit;

   if (m_lMtrStats != nullptr)
   {
      /* 2026-09-28 §37.11: 这一行开头那个 `n=<样本数>` 换成「缓冲 N 点」(用户原话:
       * "缓冲 284点 替换 n= 原有位置"), 并且**平均 与 标准差 两个数去掉** —— 那一行原来
       * 两行高, 现在一行。
       *
       * **两个数不是同一个数, 是刻意取的**: `n` 数的是**能用的**样本 (ok=true), 而缓冲
       * 点数是**全部** (含失败的)。这一行现在报的是后者 —— 它就是"这一段曲线有多长",
       * 与「导出当前缓冲」导出多少、缓冲满没满直接对得上, 而统计那三个数只在 ok 的样本上算。
       * 要 n 的话它已经隐含在 `暂无可用读数` 那一支里了 (n=0 才出)。
       *
       * 平均/标准差仍然在 MeterLog 里照算 (自检在测它俩, 见 meterlog.h 的 Stats), 只是
       * 界面不再显示 —— 与"setAverage 保留但不露"同一个处理 */
      m_lMtrStats->setText(st.n == 0
         ? QStringLiteral("暂无可用读数")
         : QStringLiteral("缓冲 %1 点   最小 %2   最大 %3 (%4)")
              .arg(m_mlog->count())
              .arg(formatReading(st.min / scale), formatReading(st.max / scale), shownLabel));
      /* 这里原来还有一行"每次 N 个读数取平均"的后缀。2026-09-28 起界面上没有平均次数
       * 那个旋钮了 (MeterLog::setAverage 留着, 自检在测), 一句永远为真的说明不写 */
   }

   /* ---- 曲线 ----
    * 纵轴跟统计那一行用**同一个**前缀与除数 (上面算好的 shownUnit / scale): 刻度上印的是
    * 换过的数, 单位字也换过, 两者一起才对得上。
    * **空单位照传** —— 图那边画一个 "?" 并把理由放进 tooltip, 而不是自己挑一个 W 画上 */
   if (m_curve != nullptr)
   {
      m_curve->setSourceName(m_meter != nullptr ? m_meter->kind() : QString());
      m_curve->setUnit(shownUnit, scale);
      m_curve->update();
   }

   /* ---- 色标的单位 (2026-09-29 起由「单位」那一项定, 也可以仍随取样源) ----
    * 放在这儿是因为这一条**每拍都跑**: 选「随取样源」时那个单位字跟着源变 (真机报 J 的时候
    * 色标那几个数就是 J 而不是 W), 而这一点在控件上原本一个字都没有 (标题写着"功率")。
    * 推到画布上的那两件 (单位字 + 除数) 与这一行只读字说的是同一件事, 一处算两处用。 */
   applyShadeUnitUi();
}

/*
 * 「总功率」框里那行结果 —— 每拍 30Hz 调 (与 refreshMeterReadout 同一拍)。
 *
 * 口径 (用户 2026-12-25 定): 圆形孔径填直径 (mm), 按功率密度积分算: 每点读数 ÷ 孔径面积
 * × 该点代表的格子面积求和, 边界点半格、角点四分之一格。结果**只显示在这个框里** ——
 * 不写 CSV 表头, CSV 格式一个字节没动。
 *
 * 三种"算不了"各说各的, 但都只写一个「—」+ 一句 tooltip (横幅/红字留给会动仪器的事):
 *   - 孔径未设置 (0): 请设置孔径直径。
 *   - 读数单位不是 W (J / dBm / 单位不明): 总功率这个量不成立, 不猜。
 *   - 还没有任何带读数的格: 也写「—」, 不说"总功率是 0" (0 W 是一个测出来的值)。
 */
void ScanWindow::refreshTotalPower()
{
   if (m_lTotalPower == nullptr || m_edApertureD == nullptr || m_ctl == nullptr)
      return;

   const double d = m_edApertureD->value();
   /* 单位取自**数据本身** (控制器记的: 新一轮来自功率计, 打开 CSV 时来自表头), 不取此刻的
    * 实时源 —— 离线看 CSV 时功率计没开着, 而改测量模式也不该改写旧数据的单位 */
   const QString unit = m_ctl->dataUnit();

   QString text = QStringLiteral("—");
   QString tip;

   double total = 0.0;
   if (!(d > 0.0))
      tip = QStringLiteral("请设置孔径直径。");
   else if (unit != QLatin1String("W"))
      tip = QStringLiteral("当前数据的单位不是 W, 无法计算总功率。");
   else if (m_ctl->totalPower(d, &total))
   {
      text = powerText(total, unit);
      tip  = QStringLiteral("各点按 功率 ÷ 孔径面积 × 格子面积 求和, 边界点半格权重。\n"
                            "只计已有读数的格。");
   }

   if (m_lTotalPower->text() != text)
      m_lTotalPower->setText(text);
   if (m_lTotalPower->toolTip() != tip)
      m_lTotalPower->setToolTip(tip);
}

/* 「保存」= 把**这一框**管的字段写进 ini。先读回上次那份, 只覆盖自己管的键 —— 每块框各存
 * 各的, 别的框里还没保存的改动不被顺手固化 (它们的「取消」因此照样退得回去)。
 * 「连接」与关窗那两次落盘不受这条限制: 那两次是"整份都记" (见 saveSettings)。 */
void ScanWindow::panelSavePrefs(int pi)
{
   Prefs pf = prefsLoad(prefsPath());

   switch (pi)
   {
   case PI_PARAM:
      /* 过不了体检的参数不覆盖旧的 (规则在 scanprefs 里, 那里能被自检钉住) */
      prefsMergeParams(&pf, currentParams());
      pf.manual_speed = m_edManSpeed->value();
      /* 限位记录不是这一框设的, 但「保存」是**先读回整份再写回整份** —— 不把它带上,
       * 这一框一按就会把盘上那几条冲掉 (prefsSave 整份重写, 没写的键就没了)。
       * 与"别的框里还没保存的改动不被顺手固化"不冲突: 这一份是界面手里的**当前值**,
       * 不是某个框的草稿。 */
      for (int i = 0; i < 2; i++)
         for (int side = 0; side < 2; side++)
         {
            const limitguard::LimitSide &s = (side == 0) ? m_lim[i].pos : m_lim[i].neg;
            pf.lim_have[i][side] = s.has_pos;
            pf.lim_pos[i][side]  = s.pos;
         }
      pf.lim_epoch = m_limEpoch;
      break;
   case PI_HOME:
      pf.home_vel   = m_edHomeVel->value();
      pf.home_tmo_s = m_edHomeTmo->value();
      /* 两个偏移照原值存 (0 也照存 —— "没记过"是 -1, 见 scanprefs.h) */
      pf.home_off_x = m_edHomeOff[0]->value();
      pf.home_off_y = m_edHomeOff[1]->value();
      break;
   case PI_ADV:
      pf.want_dig_in     = m_cbWantDigIn->isChecked();
      pf.npn_write_drive = m_cbNpnWrite->isChecked();
      pf.npn_sw_invert   = m_cbDiInvert->isChecked();
      break;
   case PI_SHADE:
      pf.shade_auto = m_cbShadeAuto->isChecked();
      /* 单位与自动跟随同型: 是个模式, 所以「保存」管它; 上下限那两个数照旧一个字节都不存 */
      pf.shade_unit = shadeUnitMode();
      break;
   default:
      return;      /* 「功率计」那一框不在表里, 没有「保存」 */
   }

   prefsSave(prefsPath(), pf);
}

void ScanWindow::onPanelSave(int pi)
{
   if (pi < 0 || pi >= m_panels.size())
      return;

   panelSavePrefs(pi);

   /* 刚写下去的就是新的"上次保存值": 基线跟上, 「未保存」标记随之落下去 (下一句重算) */
   panelCapture(pi);
   hint(QStringLiteral("「%1」已保存至 scan.ini。").arg(m_panels[pi].title_base), false);
   refreshEditability();
}

void ScanWindow::onPanelCancel(int pi)
{
   if (pi < 0 || pi >= m_panels.size())
      return;

   panelRevert(pi);
   hint(QStringLiteral("「%1」已恢复为上次保存的值并下发控制器。")
           .arg(m_panels[pi].title_base),
        false);
   refreshEditability();
}

void ScanWindow::refreshAdvWarn()
{
   const char *w = editgate::doubleInvertWarning(m_cbNpnWrite->isChecked(),
                                                 m_cbDiInvert->isChecked());
   m_lAdvWarn->setText(w == nullptr ? QString() : QString::fromUtf8(w));
   m_lAdvWarn->setVisible(w != nullptr);
}

/* 高级选项那三个勾。它们各自是连接期参数 (前两个) 或运行期参数 (第三个):
 * 前两个要重新「连接」才生效, 第三个下一帧就生效 —— 由 hmi/ecatworker 那边决定, 这里只推。 */
void ScanWindow::onAdvToggled()
{
   const bool dig = m_cbWantDigIn->isChecked();
   const bool wr  = m_cbNpnWrite->isChecked();
   const bool sw  = m_cbDiInvert->isChecked();

   m_thr->setWantDigIn(dig);
   m_thr->setNpnWriteDrive(wr);
   m_thr->setDiInvert(sw);

   refreshAdvWarn();

   if (m_connected && (dig != m_advLastWantDig || wr != m_advLastNpnWrite))
      hint(QStringLiteral("已记录。这两项为连接期参数, 下次连接时生效, 本次连接不受影响。"),
           false);

   m_advLastWantDig  = dig;
   m_advLastNpnWrite = wr;
}

/* 运行期那一个: 勾一下立刻生效, 且它整个换掉限位判据 —— 读不到 60FDh 就等于一条判据都没有
 * (限位一律按「有效」中止 -> 扫描永远开不了), 所以要在勾的一瞬间就说。 */
void ScanWindow::onDiInvertToggled(bool on)
{
   m_thr->setDiInvert(on);

   if (!on)
   {
      hint(QStringLiteral("上位机侧取反已关闭, 限位判据改为 6041h bit11。"), false);
      return;
   }

   const BusTelem t = m_thr->telemetry();

   if (!t.connected)
   {
      hint(QStringLiteral("上位机侧取反已开启 (连接后生效), 仅作用于本程序, 驱动器不受影响。"), false);
      return;
   }

   if (!t.ax[0].dig_known)
   {
      /* 出路只留一条 (2026-09-30): 关掉取反是"把操作员刚做的事退回去", 而他要的是判别据 */
      hint(QStringLiteral("读不到 60FDh, 取反后扫描无法启动。"
                          "请勾选「将 60FDh 加入 TxPDO」并重新连接。"), true);
      return;
   }

   const AxisTelem &a = t.ax[0];
   hint(QStringLiteral("上位机侧取反已开启 (轴0: 正限位 %1, 负限位 %2), 驱动器不受影响。")
           .arg(a.dig_pos ? QStringLiteral("触发") : QStringLiteral("未触发"),
                a.dig_neg ? QStringLiteral("触发") : QStringLiteral("未触发")), false);
}

/* ---------------------------------------------------------------- 信号灯 */

/* 信号灯: 一个 12px 的圆点, 四种样子 (ScanWindow::Lamp)。判据只一条: 灯亮 = 这件事正在发生。
 * Unknown 灰 = 不知道; Off 灭 = 没发生; Ok 绿亮 = 使能带电; Bad 红亮 = 出事了 (故障 / 撞限位) */
/* 每一盏灯都带上的那一句 (状态栏那两盏也用它) */
static const char *kLampRule =
   "\n\n指示灯: 亮 = 该状态成立; 灭 = 不成立; 灰 = 未知。";

static void paintLamp(QLabel *l, ScanWindow::Lamp s)
{
   static const char *kCss[] = {
      "border:1px solid #6b7480; border-radius:6px; background:#4a5058;",  /* Unknown */
      "border:1px solid #3c434e; border-radius:6px; background:#20242b;",  /* Off */
      "border:1px solid #1f8a4c; border-radius:6px; background:#33d17a;",  /* Ok */
      "border:1px solid #ffb3b3; border-radius:6px; background:#ff4d4d;"   /* Bad */
   };
   l->setStyleSheet(QString::fromLatin1(kCss[(int)s]));
}

static QLabel *makeLamp(QWidget *parent, const QString &tip)
{
   QLabel *l = new QLabel(parent);
   l->setFixedSize(12, 12);
   l->setToolTip(tip);
   paintLamp(l, ScanWindow::Lamp::Unknown);
   return l;
}

/* 灯 + 字 = 一条信息。装在一起, 免得布局把它们排散了。
 * 只有状态栏那两盏用 (2026-09-21 起「轴信号」那块表每格只有灯, 没有字) */
static QWidget *lampUnit(QWidget *parent, QLabel *lamp, QLabel *text, int left = 10)
{
   QWidget *w = new QWidget(parent);
   QHBoxLayout *h = new QHBoxLayout(w);
   h->setContentsMargins(left, 0, 2, 0);   /* 状态栏里留一点: 两根轴的信息要能分开读 */
   h->setSpacing(5);
   h->addWidget(lamp);
   h->addWidget(text);
   return w;
}

static QString fmtDur(int64_t ms)
{
   if (ms <= 0)
      return QStringLiteral("--");

   const int64_t s = ms / 1000;
   if (s < 60)
      return QStringLiteral("%1 s").arg(s);

   const int64_t m = s / 60;
   if (m < 60)
      return QStringLiteral("%1 min %2 s").arg(m).arg(s % 60);

   return QStringLiteral("%1 h %2 min").arg(m / 60).arg(m % 60);
}

/* ---------------------------------------------------------------- 滚轮闸 */

/* 滚轮只滚参数栏 —— **除非按住 Ctrl**。没按 Ctrl 时不吃这一滚, 让它去滚参数栏; 按住 Ctrl
 * 才按 Qt 原来的规矩改值。理由是"一次翻页不能顺手改掉路过的参数" —— 扫描区域算错一格是要
 * 撞限位的。
 *
 * 判据原本是"点过它 (拿着焦点) 就认滚轮"。那个例外本身就是坑: 焦点停在下拉框上时, 那一滚
 * 既改了值又没滚成页面, 于是焦点一直留着, 接着滚接着改。换成 Ctrl 这个一次性、明确的手势:
 * 想用滚轮调值就按住, 不想动它就松开 —— 参数框里的控件平时都是能改的 (2026-09-23 撤掉编辑
 * 门控之后更是全部能改), 靠"谁使能了"分不出哪一滚是故意的。
 *
 * 事件先落在 spin box 内部那个 QLineEdit 上, 所以过滤器要挂在输入框及其每一个子控件上
 * (见 guard()); 判"这一滚落在哪个输入框上"要从收到事件的控件往上找 —— 收到事件的不是被闸
 * 的那个控件本身 (见 guardedAncestor)。 */
class WheelNeedsCtrl : public QObject
{
public:
   explicit WheelNeedsCtrl(QObject *parent = nullptr) : QObject(parent) {}

   /* 把 w 以及它的每一个子控件都闸上 */
   void guard(QWidget *w)
   {
      if (w == nullptr)
         return;

      m_guards.insert(w);
      w->installEventFilter(this);
      for (QWidget *k : w->findChildren<QWidget *>())
         k->installEventFilter(this);
   }

protected:
   bool eventFilter(QObject *obj, QEvent *e) override
   {
      if (e->type() != QEvent::Wheel)
         return false;

      QWidget *w = qobject_cast<QWidget *>(obj);
      if (w == nullptr)
         return false;

      if (guardedAncestor(w) == nullptr)
         return false;                 /* 这一滚不落在参数框上 (画布 / 滚动区自己) */

      if (static_cast<QWheelEvent *>(e)->modifiers().testFlag(Qt::ControlModifier))
         return false;                 /* 按住 Ctrl = 明确要用滚轮调这个值 */

      e->ignore();                     /* 没按 Ctrl: 不吃, 让父级 (参数栏滚动区) 去滚 */
      return true;
   }

private:
   QWidget *guardedAncestor(QWidget *w) const
   {
      for (QObject *o = w; o != nullptr; o = o->parent())
      {
         auto *qw = qobject_cast<QWidget *>(o);
         if (qw != nullptr && m_guards.contains(qw))
            return qw;
      }
      return nullptr;
   }

   QSet<QWidget *> m_guards;
};

/* ---------------------------------------------------------------- 上下箭头那道闸 */

/* **windows11 样式 + 参数栏那份样式表**下, 每个 QSpinBox 内部那个 QLineEdit 都比样式给上下
 * 按钮留的位置**宽 16 px**, 于是它把两个箭头盖住 —— 点箭头的那一击落在输入框上, 值一动不动。
 * (2026-09-29 用一个探针在真窗口上量的: 一个 151x29 的框, 箭头画在 x=107…127, 输入框铺到
 *  x=122; 往箭头中心真发一次按下+抬起, 值一动不动 (110 → 110)。全窗口每个 spin box 都是这样。)
 *
 * 成因是两套算法打架: 按钮的位置由 QStyleSheetStyle 摆 (它认样式表里那些 padding), 而输入框
 * 那一格由 QWindows11Style 那套算。**与 QSpinBox 上挂了哪条规则无关** —— 只留一条
 * `padding: 0` 也照样盖住 (试过), 所以改 qss 修不了; 唯一的 qss 修法是给每个框加
 * `padding-right: 22px`, 那会把 151 撑成 167 (六个框一起变宽)。
 *
 * 这里在输入框每次被重排之后把它裁到箭头左边 —— **只动宽度**, 别的一个字节不动。
 * 样式自己留够了位置时 (不挂样式表, 或换成 Fusion / windowsvista) 这一步是空操作。 */
class SpinArrowGate : public QObject
{
public:
   explicit SpinArrowGate(QObject *parent = nullptr) : QObject(parent) {}

   /* 事件落在**输入框**上, 所以闸挂在它那儿: 父类摆完输入框才轮到我们 */
   void guard(QAbstractSpinBox *s)
   {
      if (s == nullptr)
         return;

      if (QLineEdit *le = s->findChild<QLineEdit *>())
      {
         le->installEventFilter(this);
         /* 装的时候先来一次。这一次多半是空操作 (版面还没跑起来, 两个矩形都是空的),
          * 真正那一次在 show 之后 —— 那时 spin box 会先重排, 输入框的 Resize 就来了 */
         clip(le);
      }
   }

protected:
   bool eventFilter(QObject *obj, QEvent *e) override
   {
      if (e->type() != QEvent::Resize)
         return false;

      clip(qobject_cast<QLineEdit *>(obj));
      return false;
   }

private:
   static void clip(QLineEdit *le)
   {
      if (le == nullptr)
         return;

      auto *s = qobject_cast<QAbstractSpinBox *>(le->parentWidget());
      if (s == nullptr || s->buttonSymbols() == QAbstractSpinBox::NoButtons)
         return;                   /* 没有按钮就无所谓盖不盖 (色标那两个只读时是 NoButtons) */

      QStyleOptionSpinBox o;
      o.initFrom(s);
      o.buttonSymbols = s->buttonSymbols();
      o.stepEnabled  = QAbstractSpinBox::StepUpEnabled | QAbstractSpinBox::StepDownEnabled;
      o.frame        = true;
      /* 判据用**画出来的那个矩形**, 不是"我以为按钮有多宽" —— 换样式、换字号都跟着走 */
      const QRect up = s->style()->subControlRect(QStyle::CC_SpinBox, &o, QStyle::SC_SpinBoxUp, s);
      if (up.isEmpty())
         return;

      QRect g = le->geometry();   /* 输入框的父就是 spin box, 两个矩形同一个坐标系 */
      if (g.right() < up.left())
         return;

      /* **上面那一句就是递归的出口**: setGeometry 会再来一个 Resize, 那一趟已经不重叠了,
       * 于是最多进两层。输入框不在任何布局里 (spin box 自己摆它), 所以这一改不会牵动版面 */
      g.setRight(up.left() - 1);
      le->setGeometry(g);
   }
};

/* 网卡名 (\Device\NPF_{GUID}) 太长, 横幅里只说得出那截 GUID —— 那是唯一有信息量的部分 */
static QString nicShort(const QString &n)
{
   const int i = n.lastIndexOf(QLatin1Char('\\'));
   QString s = (i >= 0) ? n.mid(i + 1) : n;
   s.remove(QLatin1Char('{'));
   s.remove(QLatin1Char('}'));
   return s;
}

/* ---------------------------------------------------------------- 构造 */

ScanWindow::ScanWindow(QWidget *parent) : QMainWindow(parent)
{
   setWindowTitle(QStringLiteral("扫描采集 —— YKD2205PE / SOEM"));

   m_thr = new EcatThread(this);
   /* **本程序这里开一个分叉**(2026-09-22): 断开重连时沿用上次那份零点, 显示坐标跨重连连续。
    * hmi 不开这个开关, 它保持"连接那一刻即零点"。这是两个程序**产品上的差别**, 不是同一件事
    * 的两种实现 —— 理由全在 EcatThread::setKeepOrigin 的注释里。
    * 必须在这里 (构造后立刻、任何连接之前) 调: 它是给 tryInitOrigin 看的旗标。 */
   m_thr->setKeepOrigin(true);
   m_busv = new EcatBusView(m_thr);

   m_manual = new ManualMeter(this);
   m_random = new RandomMeter(this);
   m_script = new ScriptMeter(this);
   m_ophir  = new OphirMeter(this);

   /* 连续读数器。**常驻**: 它是三方仲裁里的一方, 得跟窗口一样长寿 */
   m_mlog = new MeterLog(this);

   /* 它自己的报错上横幅。两种都走这一个信号: 一次读没要回来, 或那份 CSV 写不进去 ——
    * 两种都得让人看见, 却都不该打断采集 (读数还在曲线上, 只是那一份文件不再可信) */
   connect(m_mlog, &MeterLog::failed, this,
           [this](const QString &e) { hint(QStringLiteral("采集: ") + e, true); });

   /* 信息是工作线程攒好之后发过来的 (跨线程 → 自动排队, 落回 GUI 线程执行) */
   connect(m_ophir, &OphirMeter::infoChanged, this, &ScanWindow::onMeterInfoChanged);
   /* 设备自己拨了滤片 (0x040001)。**这条连接与上面两条不是一回事**: 它不是"我们发出去的
    * 那次改写走完了", 所以那个槽只重填 Filter 那一格, 不碰 m_cfgBusy (见 scanwindow.h) */
   connect(m_ophir, &OphirMeter::filterChanged, this, &ScanWindow::onMtrFilterChanged);
   connect(m_ophir, &OphirMeter::configFailed, this,
           [this](const QString &e) {
              m_cfgBusy = false;   /* 配置这条路走完了 (失败也是走完), 采集可以回来 */
              /* 加波长那一趟失败时**必须**把这面旗放下来: 它只能由"成功"那条回话兑现,
               * 留着的话下一次改波长成功会冒出一句张冠李戴的"已加入波长"。
               * e 里已经是"现象 + 出路"那一句 (例如「设备不接受这个波长。请换一个值。」) */
              m_wlAddNm = -1;
              hint(QStringLiteral("改功率计配置失败: ") + e, true);
           });

   /* **源只在这里定一次**, 面板上没有第二条换源的路 (那个下拉框 2026-09-28 删了)。
    * 窗口此后一个回话都不用听 —— 请求的发放与回话的认领全归 MeterLog (它在 setSource 里
    * 自己连), 这也是「读一次」那套 m_readPending 仲裁能整块拆掉的原因 */
#ifdef SCAN_ALLOW_SIM_METER
   /* 编译开关: 没接表头也想跑通整条流水线时开它。界面形状一个字不变, 只是状态行会如实
    * 写「随机 (噪声)」而不是「Ophir 功率计」。**扫描那份 CSV 的 `#` 行里记的是 tag()**,
    * 所以拿开关采出来的数据, 事后看得出不是真机 */
   m_meter = m_random;                  /* 也要走 openMeter(), 只是它不会失败 */
#else
   m_meter = m_ophir;
#endif
   /* 这里**不开** —— 打开统一走下面那个 singleShot 里的 openMeter()。放在这里开的话,
    * 真机那次阻塞发生在 buildUi() 之前, 「正在打开…」就没有地方可写 */

   m_mlog->setSource(m_meter);

   m_ctl = new ScanController(m_busv, m_meter, this);

   /* ---- 扫描取数: 从**连续读数那一条流**里取 (2026-09-29 §41.3) ----
    * 控制器不再自己背靠背发 N 次请求 (那会与连续读数争同一个功率计), 而是当消费者: 每有一笔
    * 真采样落进 MeterLog, 就喂它一笔; 一个点的值 = 该点读取期间到齐的那些采样的平均。
    *
    * 用 sampled 而**不是** sampleAdded: 后者是"屏幕上该重画了" (清空与裁窗也喊), 拿它当采样
    * 会把这半个点凭空补上一笔旧数。sampled 只跟着"新到一笔"走。
    *
    * 直连 (不是队列): 两边都在界面线程 —— MeterLog 的 tick/回包都在这一条线程上跑。 */
   connect(m_mlog, &MeterLog::sampled, m_ctl, &ScanController::feedMeterSample);

   /* 单调钟先起: 没 start 的 QElapsedTimer 读数未定义, 而 pushParams() 会走到 refresh()
    * 里的 m_ctl->tick(elapsed()) */
   m_clock.start();

   connect(m_thr, &EcatThread::notify, this,
           [this](const QString &s) {
              /* 工作线程已经在控制台打过一份了; 这里上横幅 */
              const bool fault = s.contains(QStringLiteral("失败"))
                              || s.contains(QStringLiteral("故障"))
                              || s.contains(QStringLiteral("拒绝"))
                              || s.contains(QStringLiteral("带电"));
              hint(s, fault);
           });
   connect(m_thr, &EcatThread::adaptersListed, this,
           [this](const QStringList &names, const QStringList &descs) {
              /* 当前选着的那条优先保住 (点「刷新网卡」不该把选好的卡弄丢);
               * 还没选过 (开机第一次) 才轮到 scan.ini 里记住的那条 */
              const QString cur = m_nic->currentData().toString();
              const QString want = cur.isEmpty() ? m_savedNic : cur;

              m_nic->clear();
              for (int i = 0; i < names.size(); i++)
                 m_nic->addItem(descs.value(i, names[i]), names[i]);

              if (want.isEmpty())
                 return;

              const int idx = m_nic->findData(want);
              if (idx >= 0)
              {
                 m_nic->setCurrentIndex(idx);
                 return;
              }

              /* 上次那张卡不在了 (换了机器 / USB 网卡没插)。必须说出来, 否则人以为程序记错了 */
              if (cur.isEmpty())
                 hint(QStringLiteral("网卡 %1 不在当前列表中。请重新选择网卡。").arg(nicShort(want)),
                      false);
           });

   connect(m_ctl, &ScanController::autoAborted, this, &ScanWindow::showFault);
   connect(m_ctl, &ScanController::runFinished,  this, [this](bool complete) {
      if (complete)
         hint(QStringLiteral("扫描完成: %1 点, 已写入 %2。")
                 .arg(m_ctl->totalPoints()).arg(shortPath(m_ctl->csvPath())), false);
      else if (m_ctl->state() != ScanController::State::Aborted)
         hint(QStringLiteral("扫描已结束 (未完成)"), false);
      refresh();
   });
   /* 一格落定 —— 只用来让画布重画。
    *
    * 2026-09-29 §41.4: 这里原来还有第二件事, 把这一格的值 addFollowSample 进曲线。那条路
    * **撤掉了** —— 曲线的时刻 (m_clock) 与扫描点的时刻 (每个点自己的读取段) 本来是两个钟,
    * 混在一个缓冲里就成了两套时刻; 现在曲线画的就是连续读数那一条流本身, 扫描点在读什么,
    * 曲线那一小段就是它。 */
   connect(m_ctl, &ScanController::pointLogged, this, [this](int, int, bool) {
      m_canvas->update();
   });

   buildUi();
   applyCsvDefaultName();

   /* ---------------------------------------------------------------- 长时间稳定性异常日志
    *
    * 定义、格式与完整的字段表见 docs/scan_runlog.md; 为什么要这样分层见 scan/runlog.h 顶部。
    * 一句话: **工作线程只入队, 落盘只在 GUI 线程** —— 往 2 ms 一圈的总线循环里塞一次写盘,
    * 是拿被测对象换日志。
    *
    * 摆在这里 (buildUi 之后、m_thr->start() 与 openMeter() 之前) 是硬要求:
    *   · buildUi 之后 —— 打不开那句要上横幅, 横幅那时才存在;
    *   · 两个 start 之前 —— setLogSink 两边都写明"只能在启动前设一次" (工作线程只读,
    *     后面再换就是并发读写。见 EcatThread::setLogSink / OphirMeter::setLogSink 的注释)。
    */
   m_runlog = new RunLog;      /* ★ 故意不给 parent, 也永不 delete —— 理由见 scanwindow.h */

   {
      const QString logpath = outDirPath() + QStringLiteral("/scan_runlog.log");
      QStringList   meta;
      meta << QStringLiteral("exe=%1")
                 .arg(QFileInfo(QCoreApplication::applicationFilePath()).fileName());
      meta << QStringLiteral("built=%1 %2")
                 .arg(QString::fromLatin1(__DATE__), QString::fromLatin1(__TIME__));
      meta << QStringLiteral("qt=%1").arg(QString::fromLatin1(qVersion()));
      meta << QStringLiteral("log=%1").arg(logpath);

      QString lerr;
      if (m_runlog->open(logpath, meta, &lerr))
         m_runlog->line(QStringLiteral("LIFE"),
                        QStringLiteral("start | - | 进程启动, 开始记录"));
      else
      {
         /* 控制台留一句原话 (含系统给的原因), 屏幕上一句人能照做的。
          * **仍然留着对象**: 它的 line() 会静默丢弃并计数, 上层一个判空都不必写 */
         std::fprintf(stderr, "[scan] 异常日志打不开: %s\n", lerr.toUtf8().constData());
         hint(QStringLiteral("异常日志打不开, 本次运行不记日志。请确认输出目录可写。"), true);
      }
   }

   {
      /* sink 在**工作线程**里执行, 所以它只许入队 —— RunLog::line 正好就是只入队的那一个
       * (取时间戳 + 拼一行 + 短锁入队), 一个字节都不碰磁盘。 */
      auto sink = [this](const QString &tag, const QString &body) { m_runlog->line(tag, body); };

      m_thr->setLogSink(sink);
      /* 只对真机那一路上 sink: 三个模拟源不会出异常, 给它们接上只会让日志里多一路空账 */
      m_ophir->setLogSink(sink);
   }

   m_logDrain = new QTimer(this);
   connect(m_logDrain, &QTimer::timeout, this, &ScanWindow::drainRunLog);
   m_logDrain->start(1000);

   /* 软件零点: 把 ini 里那份种进工作线程, 并把世代接到 m_epoch 上 —— 下一句 setZeroEpoch
    * 用的就是它。**必须在这里**: buildUi() 里已经跑完 loadSettings (别的项都灌进去了),
    * 而下面 m_thr->start() 是它唯一的同步点, 过了那一步就不能再碰那些成员了 (§39)。 */
   seedZeroFromPrefs();
   seedLimitFromPrefs();      /* 同一族, 同一个窗口 (见它自己的注释) */

   m_ctl->setZeroEpoch(m_epoch);
   pushParams();
   syncShadeEdits();

   /* 状态机的节拍 + 界面刷新, 30Hz 一把。状态机自己不持定时器 —— 时间由外面喂,
    * 单测里才能换一个手动时钟跑 */
   m_tick = new QTimer(this);
   connect(m_tick, &QTimer::timeout, this, &ScanWindow::refresh);
   m_tick->start(33);

   m_bannerTimer = new QTimer(this);
   m_bannerTimer->setSingleShot(true);
   connect(m_bannerTimer, &QTimer::timeout, this, [this] { m_banner->setVisible(false); });

   m_thr->start();
   m_thr->postListAdapters();

   hint(QStringLiteral("未连接。界面为只读状态, 不向总线写入。"), false);
   refresh();

   /* 打开功率计放在**这里**, 不放构造函数中段: ① 到这一刻面板已经建出来, 打开期间那句
    * 「正在打开…」有地方可写; ② 用带 context 的三参数重载 —— 两参数版是"到点就调",
    * 窗口先析构时会在一个死对象上跑 (真机最坏 12 s, 关窗比它快是常态)。
    *
    * 它**阻塞** (COM 同步打开: 正常几百 ms, 表头没插或 StarLab 坏掉时最长 12 s), 窗口会
    * 短暂画成"未响应"。这是这条路固有的代价, 不是漏了一步 —— 打开前那句 repaint() 见
    * openMeter() 的说明 */
   QTimer::singleShot(0, this, [this] { openMeter(); });
}

ScanWindow::~ScanWindow()
{
   if (m_thr->isRunning())
      disconnectAndStop();
}

/* ---------------------------------------------------------------- 界面 */

void ScanWindow::buildUi()
{
   QWidget *central = new QWidget(this);

   /* 横幅**不进布局**, 它是浮在画布顶上的一层 (位置见 placeBanner)。进了布局就会这样:
    * 它一出现, 下面那根分隔条连同右边的参数栏被整体往下推一行高; 一消失又弹回去 ——
    * 而这条横幅会来回闪 (连上/断开/每次提示), 于是参数栏一直上下跳, 点偏一格就是点到
    * 别的按钮。它本来就只是"说一句话", 不该占体积。 */
   m_banner = new QLabel(central);
   m_banner->setObjectName(QStringLiteral("banner"));
   m_banner->setWordWrap(true);
   m_banner->setStyleSheet(kBannerInfo);
   m_banner->setVisible(false);
   /* 它纯是信息, 点在它身上要能穿过去落到画布上 —— 否则"点了画布没反应"会看起来像卡了 */
   m_banner->setAttribute(Qt::WA_TransparentForMouseEvents, true);

   m_canvas = new MapCanvas(central);
   m_canvas->setController(m_ctl);
   m_canvas->setBus(m_busv);
   connect(m_canvas, &MapCanvas::manualMove, this, [this](int32_t x, int32_t y) {
      /* 与 hmi 的点击同义: 只是给目标, 走不走由总线线程的插补器决定。
       * 画布已吞掉扫描中的点击, 这里再拦一道 */
      if (m_ctl->running())
         return;

      /* 限位守卫: 记过线的那一侧不许再点过去 (2026-09-29, 见 limitguard.h)。
       * 夹取只在**这一侧有记录或此刻压着**时才动目标, 所以没撞过的机器上这一句是恒等变换。
       *
       * ★ 用当前位置 (t.ax[i].pos) 而不是别的: 界**永远不比当前位置更靠里**, 于是一次点击
       *   绝不会产生"往回走"这种没人点过的运动 —— 老 ini 里那条线落在当前位置内侧时,
       *   界就是当前位置 (点那一侧不动, 但也不会把滑台往里推)。 */
      const BusTelem t = m_thr->telemetry();
      const int32_t  want[2] = {x, y};
      int32_t        out[2]  = {x, y};

      for (int i = 0; i < 2; i++)
         out[i] = limitguard::limitClampManual(m_lim[i], t.ax[i].pos, want[i]);

      /* 夹了就明说 —— 不说的话"点了没走到"会看起来像卡了 (与 §42 那三条同一个教训)。
       * 两根轴可能各夹一次, 只说第一句被夹的 (横幅只有一个槽)。
       * 方向词由"被夹低了多少"定: 目标是往正方向被压下来 = 正限位那一条挡的 —— 不另传参数,
       * 一处算、两处用 (与 limitClampManual 里的判据是同一次比较)。 */
      for (int i = 0; i < 2; i++)
      {
         if (out[i] == want[i])
            continue;

         hint(QStringLiteral("%1 轴%2限位已锁住, 目标已夹到 %3 mm。")
                 .arg(i == 0 ? QStringLiteral("X") : QStringLiteral("Y"),
                      (out[i] < want[i]) ? QStringLiteral("正") : QStringLiteral("负"),
                      QString::number(unitOf(out[i], m_ctl->params().pulses_per_unit),
                                      'f', 3)),
              false);
         break;
      }

      m_thr->setTarget(0, out[0]);
      m_thr->setTarget(1, out[1]);
   });
   connect(m_canvas, &MapCanvas::cellPicked, this, [this](int, int) { refresh(); });

   /* 右侧这一列装进 QScrollArea: 这一列比窗口高是常态, 否则窗口一矮最下面的框就被挤得
    * 看不见了 */
   QWidget *side = new QWidget;
   side->setMinimumWidth(340);

   /* 可用性表按框号建满, 后面每块框自己往里填 (下标 = .cpp 顶上那几个 PI_) */
   m_panels.resize(PI_N);

   QVBoxLayout *sv = new QVBoxLayout(side);
   sv->setContentsMargins(0, 0, 0, 0);
   sv->setSpacing(8);

   /* ---- 建框: **建序与屏幕上的次序是两回事**, 这一段说了算 ----
    * 「轴信号」(2026-09-20 起它是"轴信号 + 限位开关"合成的那一块: 五个灯一行, 最右边那格是
    * 「故障复位」)。
    *
    * **下面这几块必须先建**: 「高级选项」那三个勾与「色标」那个「自动跟随」勾都要等参数灌
    * 进去, 而 loadSettings() 与 applyDefaults() 都在 buildParamPanel() 里面跑 —— 勾还没建
    * 出来就是读空 / 空指针。所以 2026-09-28 调屏幕次序时, 只动了后面那七行 addWidget。 */
   QWidget *axisPanel  = buildAxisPanel();
   QWidget *homePanel  = buildHomePanel();
   QWidget *advPanel   = buildAdvPanel();     /* 必须在 buildParamPanel() 之前 */
   QWidget *shadePanel = buildShadePanel();   /* 同上 */
   /* **「扫描控制」也在它之前** (2026-09-30): 输出路径那两件 (m_edCsv / m_btnCsv) 自这一轮起
    * 由 buildScanPanel() 建 (那一行搬进「扫描控制」了), 而 buildParamPanel() 末尾那张项表
    * 按**指针**收着它们。建序反了, 表里存进去的就是两个空指针 —— 下一拍 setEnabled 直接崩 */
   QWidget *scanPanel  = buildScanPanel();
   /* 「总功率」也必须在 buildParamPanel() 之前建: loadSettings() 在那一块里把 ini 里的
    * 孔径直径灌进 m_edApertureD (空指针的话就只能停在未设置) */
   QWidget *totalPowerPanel = buildTotalPowerPanel();
   QWidget *paramPanel = buildParamPanel();
   QWidget *meterPanel = buildMeterPanel();

   /* ---- 摆位: 屏幕从上到下 ---- */
   /* 「轴信号」排在最上面: 它是状态, 要滚才能看到的状态指示器不算指示器 */
   sv->addWidget(axisPanel);
   /* 取样源 + 连续读数: 手采最常用的一块, 紧着「读一次」 */
   sv->addWidget(meterPanel);
   /* 扫描控制: 起停与进度, 紧挨着它要用的那一堆参数 */
   sv->addWidget(scanPanel);
   /* 「总功率」单独一块, 夹在「扫描控制」与「扫描参数」之间 (2026-12-25 用户定的摆位) */
   sv->addWidget(totalPowerPanel);
   sv->addWidget(paramPanel);
   /* 「回零与找限位」是动作不是参数, 排在参数之后。它找的就是「轴信号」那几盏灯说的那几个
    * 开关, 但那个关系靠字面说得清, 不必靠挨着摆 */
   sv->addWidget(homePanel);
   sv->addWidget(shadePanel);
   /* 高级选项摆在最底下: 它是"设好了就别再动"的东西, 平时不该占视线 */
   sv->addWidget(advPanel);
   sv->addStretch(1);

   /* 基线 = **ini 里那一份**, 也就是此刻屏幕上的这些值 —— 六块框的控件到这里才全建齐
    * (loadSettings 在上面 buildParamPanel 里已经跑完, 存下来的值都灌进去了), 早一步采就是
    * 拿缺省值当基线, 一开门每块框都顶着「未保存」。「取消」退的就是这一份。 */
   for (int pi = 0; pi < PI_N; pi++)
      panelCapture(pi);

   /* 框标题那一行右端的 [保存][取消] 再摆一遍: 上面那一串框建完之后才拿到真实宽度
    * (addPanel 里摆的那一次用的是建框那一刻的尺寸)。之后每次变宽由 eventFilter 接手 */
   placePanelBars();

   QScrollArea *sideScroll = new QScrollArea(central);
   sideScroll->setWidget(side);
   sideScroll->setWidgetResizable(true);
   sideScroll->setFrameShape(QFrame::NoFrame);
   /* 两条滚动条都用 AsNeeded: 内容不允许被悄悄裁掉, 放不下时才出来提醒 */
   sideScroll->setMinimumWidth(320);
   /* 下限压到 0: 否则滚动区会拿里面那列的高度去顶窗口最小高度, 窗口就再也缩不小了 */
   sideScroll->setMinimumHeight(0);

   /* 左画布 | 右参数栏, 中间一根可拖的分隔条。参数栏那些输入框有自己的最小宽度, 用"固定
    * 宽度"方案一压到它下面 QScrollArea 就把右边裁掉、拖都拖不回来; QSplitter 自己算分配。 */
   QSplitter *split = new QSplitter(Qt::Horizontal, central);
   split->addWidget(m_canvas);
   split->addWidget(sideScroll);
   split->setStretchFactor(0, 1);        /* 窗口变大, 多出来的地方全给画布 */
   split->setStretchFactor(1, 0);
   split->setSizes({760, 400});
   split->setCollapsible(0, false);      /* 别把哪一边拖没了 —— 两边都是要看的 */
   split->setCollapsible(1, false);
   split->setChildrenCollapsible(false);

   QVBoxLayout *v = new QVBoxLayout(central);
   v->addWidget(buildTopBar());
   /* 横幅不在这里 (见上面 m_banner 那段): 它浮在画布顶上, 不占这一列的高度 */
   v->addWidget(split, 1);
   setCentralWidget(central);

   /* 分隔条一拖, 画布宽度就变了 —— 横幅那一层的宽度与折行高度都得跟着重算 */
   connect(split, &QSplitter::splitterMoved, this, [this](int, int) { placeBanner(); });
   placeBanner();

   /* 滚轮闸: 名单是找出来的, 不是手写的表 (漏一个只是那个框还在被滚轮改, 不报错)。
    * 挂在最后 —— 这里才保证上面那六组框全都建出来了。
    * QLineEdit (CSV / 脚本路径) 不闸: 滚轮改不了它的文字, 那一滚照旧去滚参数栏。 */
   m_wheelGuard = new WheelNeedsCtrl(this);
   for (QAbstractSpinBox *x : findChildren<QAbstractSpinBox *>())
      m_wheelGuard->guard(x);
   for (QComboBox *x : findChildren<QComboBox *>())
      m_wheelGuard->guard(x);

   /* 上下箭头闸: 同上, 名单也是找出来的 —— 挂了样式表之后 windows11 样式会把输入框摆得比箭头
    * 还宽 (类体那儿有实测数), 每一框都得过一遍, 漏一个就是那个框的箭头点不动 */
   m_spinArrows = new SpinArrowGate(this);
   for (QAbstractSpinBox *x : findChildren<QAbstractSpinBox *>())
      m_spinArrows->guard(x);

   /* 参数栏一滚, 把滚动区里那个焦点清掉: 焦点留在一个已经滚出视线的框上时, 上下箭头与打字
    * 会改到一个看不见的框 —— 滚轮那条闸管不到键盘。只清滚动区里面那个 (顶栏那张网卡表
    * 在滚动区外面, 不受影响) */
   connect(sideScroll->verticalScrollBar(), &QScrollBar::valueChanged, this, [sideScroll](int) {
      QWidget *fw = QApplication::focusWidget();
      if (fw != nullptr && sideScroll->isAncestorOf(fw))
         fw->clearFocus();
   });

   /* ---- 状态栏 ---- */
   m_lNote = new QLabel(this);
   m_lWkc  = new QLabel(this);
   m_lWkc->setFont(QFont(QStringLiteral("Consolas")));

   /* 限位两根轴各一个, 灯 + 字一起常显 (没连接时写 "--"、灯是灰的, 于是"看不到它"
    * 不会跟"限位正常"混淆) */
   /* 这一盏说的是判据, 不是开关本身: 默认判据是 6041h bit11 (勾了输入反转就换成反相后的
    * 那两个限位开关), 回答的是"会不会中止扫描"那一个问题 */
   const QString limTip = QStringLiteral(
      "6041h bit11: 硬件限位信号有效, 扫描中自动中止。\n"
      "红亮 = 该信号当前有效; 原点开关触发不中止扫描。\n"
      "与「轴信号」栏中 60FDh 的限位灯不一致时, 以本灯为准。")
      + QString::fromUtf8(kLampRule);

   m_lampX = makeLamp(this, limTip);
   m_lampY = makeLamp(this, limTip);
   m_lLimX = new QLabel(this);
   m_lLimY = new QLabel(this);

   statusBar()->addWidget(m_lNote, 1);
   statusBar()->addPermanentWidget(lampUnit(this, m_lampX, m_lLimX));
   statusBar()->addPermanentWidget(lampUnit(this, m_lampY, m_lLimY));
   statusBar()->addPermanentWidget(m_lWkc);

   /* F5 = 重读 exe 旁边那个 scan.qss。改外观不用重编译, 这是做样式表外置的全部理由
    * (见 scanstyle.h)。挂在窗口上而不是某个控件上: 焦点在哪个输入框里都该能按。
    * **界面上不写这条**: 它是一次性的调试入口, 不是操作流程 (按住 ctrl 滚轮那条闸同理)。 */
   QShortcut *scStyle = new QShortcut(QKeySequence(Qt::Key_F5), this);
   scStyle->setContext(Qt::WindowShortcut);
   connect(scStyle, &QShortcut::activated, this, &ScanWindow::reloadStyle);
}

/* 把横幅摆到"画布顶上那一层"去。它不在任何布局里 (见 buildUi 里 m_banner 那段),
 * 所以位置与折行高度都得自己算, 三处要调: 窗口缩放 (resizeEvent)、分隔条拖动
 * (splitterMoved)、换了一句话 (hint 里 setText 之后)。
 *
 * 宽度取**画布**那一栏而不是整窗: 横幅盖住画布顶部是可以的 (它盖的是图, 不是控件),
 * 盖住右边参数栏就不行 —— 那正是要让它别动、别被挡的那一栏。
 * raise() 每次都要: 横幅与分隔条是兄弟控件, 而分隔条是后建的, 默认压在它上面。 */
void ScanWindow::placeBanner()
{
   if (m_banner == nullptr || m_canvas == nullptr || centralWidget() == nullptr
       || !m_banner->isVisible())
      return;

   const int w = m_canvas->width() - 2 * kBannerInset;

   if (w <= 0)
      return;

   /* 折行之后的真实高度: wordWrap 开着时 heightForWidth 才给得出; 直接拿 sizeHint 是按
    * "整句不折行"算的, 长句会只露出第一行 */
   const int h = m_banner->heightForWidth(w);

   /* 横幅是 central 的孩子, 画布是分隔条的孩子 —— 坐标要换算一次, 不能用 m_canvas->x() */
   const QPoint at = m_canvas->mapTo(centralWidget(), QPoint(kBannerInset, kBannerInset));

   m_banner->setGeometry(at.x(), at.y(), w, (h > 0) ? h : m_banner->sizeHint().height());
   m_banner->raise();
}

void ScanWindow::resizeEvent(QResizeEvent *e)
{
   QMainWindow::resizeEvent(e);
   placeBanner();          /* 画布跟着变了宽, 横幅要重算 (它不在布局里, 不会自己跟) */
}

QWidget *ScanWindow::buildTopBar()
{
   QWidget *w = new QWidget(this);

   m_nic = new QComboBox(w);
   m_nic->setMinimumWidth(300);

   m_btnNic = new QPushButton(QStringLiteral("刷新网卡"), w);
   connect(m_btnNic, &QPushButton::clicked, m_thr, &EcatThread::postListAdapters);

   m_btnConn = new QPushButton(QStringLiteral("连接 (进 OP)"), w);
   m_btnConn->setToolTip(QStringLiteral("开始过程数据交换并进入 OP 状态, 电机不上电。\n"
                                        "零点沿用上次那份 (记在 scan.ini), 断开重连与重启程序都不重设。"));
   connect(m_btnConn, &QPushButton::clicked, this, &ScanWindow::onConnectClicked);

   /* 「重连总线」摆在「连接/断开」旁边, 不塞进菜单栏也不另开窗口 (仓库既有规矩:
    * 界面入口必须外露) —— 它与那个按钮是同一件事的两步, 中间还要等收尾真的走完。 */
   m_btnReconn = new QPushButton(QStringLiteral("重连总线"), w);
   m_btnReconn->setToolTip(QStringLiteral(
      "断开后重新连接: 断开先给各轴卸力, 重连重新进 OP, 各轴停在未使能。\n"
      "各轴不会自己带电, 要出力请重新「使能」。"));
   connect(m_btnReconn, &QPushButton::clicked, this, &ScanWindow::onReconnectClicked);

   m_btnEnable = new QPushButton(QStringLiteral("使能"), w);
   m_btnEnable->setObjectName(QStringLiteral("danger"));
   m_btnEnable->setToolTip(QStringLiteral("切换到 CSP 模式并使能电机。"));
   connect(m_btnEnable, &QPushButton::clicked, this, &ScanWindow::onEnableClicked);

   m_btnStop = new QPushButton(QStringLiteral("停止"), w);
   m_btnStop->setToolTip(QStringLiteral("目标锁定在当前位置并保持力矩。回零期间按下即中止回零。"));
   /* 走槽而不是直连 postStop: 回零期间这个按钮必须换成立即中止 (非回零时两者一字不差) */
   connect(m_btnStop, &QPushButton::clicked, this, &ScanWindow::onStopClicked);

   m_btnDis = new QPushButton(QStringLiteral("失能"), w);
   m_btnDis->setToolTip(QStringLiteral("回到失能状态, 电机释放。滑台可能因自重下滑。"));
   connect(m_btnDis, &QPushButton::clicked, m_thr, &EcatThread::postDisable);

   m_btnCenter = new QPushButton(QStringLiteral("全部回中"), w);
   m_btnCenter->setToolTip(QStringLiteral("两根轴均移动到显示坐标 0。"));
   connect(m_btnCenter, &QPushButton::clicked, this, &ScanWindow::onCenterAllClicked);

   m_btnZero = new QPushButton(QStringLiteral("设为区域中心"), w);
   m_btnZero->setToolTip(QStringLiteral("将当前位置设为显示坐标 0, 即扫描区域中心。\n"
                                        "断开重连与重启程序后仍沿用。"));
   connect(m_btnZero, &QPushButton::clicked, this, &ScanWindow::onZeroHereClicked);

   QHBoxLayout *bar = new QHBoxLayout(w);
   bar->setContentsMargins(0, 0, 0, 0);
   bar->addWidget(new QLabel(QStringLiteral("网卡"), w));
   bar->addWidget(m_nic, 1);
   bar->addWidget(m_btnNic);
   bar->addSpacing(12);
   bar->addWidget(m_btnConn);
   bar->addWidget(m_btnReconn);
   bar->addSpacing(12);
   bar->addWidget(m_btnEnable);
   bar->addWidget(m_btnStop);
   bar->addWidget(m_btnDis);
   bar->addSpacing(12);
   bar->addWidget(m_btnCenter);
   bar->addWidget(m_btnZero);
   return w;
}

/* 两组信号的列号。列号 = 本组信号数, 两组相加就是那张表的列数 (SIGN_NCOL) ——
 * 单独写错一次就会凭空多出一个空列, 把前面几列挤成一个字宽。 */
enum { AX_ENABLED = 0, AX_FAULT = 1, AX_COMM = 2, AX_NCOL = 3 };
enum { LIM_HOME = 0, LIM_POS = 1, LIM_NEG = 2, LIM_NCOL = 3 };

/* 那张表一共五列 = 上面两组信号相加。表头、tooltip、格子都照它建满 */
enum { SIGN_NCOL = AX_NCOL + LIM_NCOL };

/* 那一句 kLampRule 定义在本文件顶部 (状态栏那两盏也要用)。 */

/* 「轴信号」: 每根一行, 一行里五盏灯 —— 使能 / 故障 (6041h bit2/bit3) 与 原点 / 正限位 /
 * 负限位 (60FDh bit2/bit1/bit0), 最右边一格是「故障复位」。判据同 kLampRule; 名字写在表头上,
 * 不每格重复。
 *
 * **每格只有灯** (2026-09-21 起, 原先灯旁边还有一行"已使能/未使能"这样的字): 同一件事不必
 * 写两遍 —— 亮/灭就是那句话, 而五列并排时那行字占的宽度反而把灯挤小、整块表看着像一张表
 * 而不是五个信号。要知道某盏灯亮了算什么事, 鼠标停在灯上 (tooltip 里写着它问的是哪个字、
 * 哪一位, 以及绿亮/红亮各是什么意思)。**灰 = 不知道这件事没有别的表达方式了**, 所以灯本身
 * 必须一眼能分出四种样子: 灰(浅底) / 灭(暗底) / 绿亮 / 红亮。
 *
 * 原先「轴信号」与「限位开关」是两个框 (2026-09-20 合成一个): 分开时同一个侧栏里要滚才
 * 看得全, 而它们说的都是"这一根现在什么状态"。**分组没有丢, 只是不再各占一个框**:
 * 表头上前两个是 6041h 的两盏, 后三个是 60FDh 那三个开关; 每一格的 tooltip 里写着它问的是
 * 哪一个字、哪一位。判据也仍然分开算 (见 refreshAxisSignals: 前两格与后三格的 known 不是
 * 同一个条件), 这不是一次"数据合并"。 */
QWidget *ScanWindow::buildAxisPanel()
{
   QGroupBox *box = new QGroupBox(QStringLiteral("轴信号"), this);
   QGridLayout *g = new QGridLayout(box);
   g->setContentsMargins(6, 4, 6, 6);
   g->setHorizontalSpacing(12);
   g->setVerticalSpacing(5);

   /* 表头 与 tooltip 一列一个, 次序就是格子的次序: 使能/故障/原点/正限位/负限位。
    * 每格只有一盏灯, 所以 tooltip 要自己说清"这一列亮/灭各是什么意思" —— 表头只有个名字,
    * 灯只会亮灭, 而"亮"在五列里不是同一件事 (绿亮 = 使能带电, 红亮 = 撞限位) */
   static const char *kHead[SIGN_NCOL] = { "使能", "故障", "通讯", "原点", "正限位", "负限位" };
   static const char *kTip[SIGN_NCOL] = {
      "6041h bit2: 电机已使能。\n"
      "绿亮 = 已使能; 未使能时画布点击不会产生运动。",

      "驱动器自报故障: 6041h bit3, 或 603Fh 返回非 0 故障码。\n"
      "红亮 = 有故障; 扫描中置起将自动中止。\n"
      "故障种类见 603Fh (过流 / 过压 / 欠压 / 动力线 / 通讯 / 传感器等)。",

      "上位机侧的过程数据通讯状态, 与「故障」灯是两件事。\n"
      "红亮 = 连续 10 帧工作计数器 (WKC) 不足, 位置与状态为最后一次完整帧的陈旧值。\n"
      "最长未发帧时间见状态栏。",

      /* 原点灯是绿的, 所以要说出声来 */
      "60FDh bit2: 原点开关 (2310h X0)。\n"
      "绿亮 = 开关触发; 原点触发属位置信息, 回零与扫描经过时不中止。\n"
      "本格为开关本身状态, 是否中止扫描见状态栏限位灯 (6041h bit11)。",

      "60FDh bit1: 正限位开关 (2311h X1)。\n"
      "红亮 = 开关触发。\n"
      "本格为开关本身状态, 是否中止扫描见状态栏限位灯 (6041h bit11)。",

      "60FDh bit0: 负限位开关 (2312h X2)。\n"
      "红亮 = 开关触发。\n"
      "本格为开关本身状态, 是否中止扫描见状态栏限位灯 (6041h bit11)。"
   };

   for (int s = 0; s < SIGN_NCOL; s++)
   {
      QLabel *h = new QLabel(QString::fromUtf8(kHead[s]), box);
      h->setStyleSheet(QStringLiteral("color:#6b7480;"));
      g->addWidget(h, 0, s + 1);
   }

   for (int i = 0; i < 2; i++)
   {
      QLabel *nm = new QLabel(QStringLiteral("轴%1").arg(i == 0 ? 'X' : 'Y'), box);
      nm->setStyleSheet(QStringLiteral("color:#9aa3ae;"));
      g->addWidget(nm, i + 1, 0);

      for (int s = 0; s < SIGN_NCOL; s++)
      {
         /* 前两格归 m_axGrid, 后三格归 m_limGrid —— 两块网格仍在, 只是排在同一张表上。
          * refreshAxisSignals 照旧分两次填, 各用各的 known */
         LampGrid &gr = (s < AX_NCOL) ? m_axGrid : m_limGrid;
         const int c  = (s < AX_NCOL) ? s : (s - AX_NCOL);

         gr.lamp[i][c] = makeLamp(box, QString::fromUtf8(kTip[s])
                                       + QString::fromUtf8(kLampRule));
         /* 靠左排, 不靠网格拉伸: 灯是 12px 定尺, 居中的话五列会各对各不齐 */
         g->addWidget(gr.lamp[i][c], i + 1, s + 1, Qt::AlignLeft | Qt::AlignVCenter);
      }
   }

   /* 「故障复位」在两行最右边那一格, 跨两根轴。它**不按故障灯决定可用性** —— 那盏灯是遥测
    * 推的, 永远滞后于驱动器; 这里只拦界面自己才知道的两件事: 没连接、扫描在跑 (工作线程另
    * 有闸)。它也不是"一根轴一个": 命令是全总线的, 只对 6041h bit3 置起的那几根动手 */
   m_btnFaultRst = new QPushButton(QStringLiteral("故障复位"), box);
   m_btnFaultRst->setToolTip(QStringLiteral("清除驱动器故障位 (6040h=0 卸力, 再置 bit7)。\n仅对 6041h bit3 = 1 的轴执行; 复位后该轴停在未使能状态。"));
   connect(m_btnFaultRst, &QPushButton::clicked, this, &ScanWindow::onFaultResetClicked);
   g->addWidget(m_btnFaultRst, 1, SIGN_NCOL + 1, 2, 1);

   /* 多出来的宽度全给最后一列 (复位按钮那一格): 五盏灯靠左排成一条, 表不会被拉散。
    * 写死会多出一个空列 */
   g->setColumnStretch(SIGN_NCOL + 1, 1);
   return box;
}

/* 「高级选项」: 让三个灯与三个信号"对得上"的那两件事, 再加一个只改本程序判据的退路。
 *
 * 现场那台机器的根子在 2300h: 传感器是 NPN (高电平 = 未触发) 而驱动器配着常开, 于是
 * 60FDh 的 bit1/bit2 恒同时置起 -> 6041h bit11 恒为 1 -> 2204h = 0 (超程停车) 把两个方向
 * 都挡死 -> 回零进得去、一动不动。前两项默认开, 就是照这个来的:
 *   ① 让 60FDh 进 TxPDO —— 三个灯才有得看 (连接时补写 1A00h, 收尾还原, 仅 RAM);
 *   ② 写驱动器 2300h = 0x0007 —— 修根: 驱动器自己的限位保护 / 60FDh / bit11 一次全对;
 *   ③ 上位机侧取反 (默认关) —— 不写驱动器, 只换本程序的判据。②③ 同时开 = 判据恒成立。 */
QWidget *ScanWindow::buildAdvPanel()
{
   QGroupBox *box = new QGroupBox(QStringLiteral("高级选项"), this);
   QVBoxLayout *v = new QVBoxLayout(box);
   v->setContentsMargins(6, 4, 6, 6);
   v->setSpacing(4);

   m_cbWantDigIn = new QCheckBox(QStringLiteral("将 60FDh 加入 TxPDO (连接时写 1A00h)"), box);
   m_cbWantDigIn->setToolTip(QStringLiteral("连接时将 60FDh 追加到 TxPDO, 未追加时三个限位灯不显示。\n仅写 RAM, 断开时还原; 修改后需重新连接。"));

   m_cbNpnWrite = new QCheckBox(QStringLiteral("写入驱动器 2300h = 0x0007 (输入常闭 / NPN)"), box);
   m_cbNpnWrite->setToolTip(QStringLiteral("连接时将各轴 2300h 的 bit0~bit2 写为 1 (常闭), 断开时写回原值。\n仅写 RAM; 修改后需重新连接。"));

   m_cbDiInvert = new QCheckBox(QStringLiteral("上位机侧取反 (仅作用于本程序)"), box);
   m_cbDiInvert->setToolTip(QStringLiteral("对驱动器上报的 X0~X3 取反, 不修改驱动器。\n与「写入驱动器 2300h」同时启用将使判据恒成立, 扫描无法启动。立即生效。"));

   m_lAdvWarn = new QLabel(box);
   m_lAdvWarn->setWordWrap(true);
   m_lAdvWarn->setStyleSheet(QStringLiteral("color:#ff8f8f;"));
   m_lAdvWarn->setVisible(false);

   v->addWidget(m_cbWantDigIn);
   v->addWidget(m_cbNpnWrite);
   v->addWidget(m_cbDiInvert);
   v->addWidget(m_lAdvWarn);

   /* [保存][取消] 摆在框标题那一行的右端, 不占这个布局的行 */
   panelBar(PI_ADV, box);

   /* 三个都在表里 (**不含标题上那两个按钮**)。
    * **三个都不锁运行**: 前两个要重连才生效, 第三个立刻生效, 都不影响已经跑起来的那一趟
    * 扫描的几何 */
   addPanel(PI_ADV, box,
            QList<GateItem>{ GateItem{ m_cbWantDigIn, false, false },
                             GateItem{ m_cbNpnWrite,  false, false },
                             GateItem{ m_cbDiInvert,  false, false } });

   connect(m_cbWantDigIn, &QCheckBox::toggled, this, &ScanWindow::onAdvToggled);
   connect(m_cbNpnWrite,  &QCheckBox::toggled, this, &ScanWindow::onAdvToggled);
   connect(m_cbDiInvert,  &QCheckBox::toggled, this, [this] {
      onAdvToggled();
      onDiInvertToggled(m_cbDiInvert->isChecked());
   });

   return box;
}

/* 八个回零按钮的文字。下标: 0/1 = 找原点开关那两列 (正向 / 反向回零),
 * 2/3 = 找限位开关那两列 (找正限位 / 找负限位)。**建面板与 refresh 都读这一份**: 两处
 * 各写一遍就会出现"按下去了按钮还写着另一个动作"。轴名不在里面 —— 它写在行首那个标签上,
 * 写进按钮文字里这一行就宽得放不下四个。 */
static const char *kHomeBtnText[4] = { "正向回零", "反向回零", "找正限位", "找负限位" };

/* 「原点模式」—— 驱动器自带的正/反向找原点 (6060h = 6)。单开一个框: 它是动作不是参数,
 * 且是本程序里唯一"按下之后滑台会带电自己走"的按钮。回零会先失能再走 (6098h 只能在未
 * 使能时写), 竖直轴在这期间失去保持力矩, 所以"只回我这一根"必须点得出来。
 *
 * 版面 = 一个速度值 + 一个超时值 + 两行按钮 (2026-09-22 加超时)。**一行一根轴, 四个按钮**:
 * 第 0/1 列找原点开关 X0 (方式 24/29), 第 2/3 列找限位开关 (方式 18/17)。八个按钮**共用上面
 * 那两个值** —— 6099h:01/:02 与 609Ah 是同一对参数, 两个速度框会出现"哪个在生效"这种看不出来
 * 的组合; 超时同理, 它压根不是驱动器参数, 是上位机等 6041h bit12 的耐心。
 * 出处只有两处, 都在 tooltip 与顶部那条横幅里 (事前 / 事中), 框里不再写说明文字。 */
QWidget *ScanWindow::buildHomePanel()
{
   QGroupBox *box = new QGroupBox(QStringLiteral("回零与找限位"), this);
   QGridLayout *g = new QGridLayout(box);
   g->setContentsMargins(6, 4, 6, 6);
   g->setHorizontalSpacing(8);
   g->setVerticalSpacing(5);

   /* ---- 第 0 行: 外露的那一个按钮 + 展开开关 ----
    * **这一行是这块框平时唯一看得见的东西** (用户要的): 速度 / 超时 / 那八个按钮全在下面的
    * m_homeDetail 里, 收起时整块不可见。做法与 refreshMeterPanel() 那两行显隐同一个路子 ——
    * QLayout 会把不可见的整行收掉, 不用自己算高度。
    *
    * ★ **收起不等于"没生效"**: 速度与超时那两个值一直都在被用 (它们是参数不是存档), 只是
    * 看不见。所以按钮的 tooltip 里**一个数字都不写** —— 写了必然会与那两个框里的值对不上
    * (这个教训在 m_edHomeTmo 那里已经吃过一次)。报数字的活儿交给按下之后那条横幅: 它由
    * 工作线程按**真正下发的那几个值**出, 不会过期。 */
   m_btnHomeBoth = new QPushButton(QStringLiteral("回零校准"), box);
   m_btnHomeBoth->setObjectName(QStringLiteral("danger"));
   /* 文案按 CLAUDE.md §1 六条写: 无 `**` / 无操作步骤 / 出路只许「请……」/ 操作类 tooltip
    * 4 行 90 字以内。第二行那句是机械风险在界面上唯一能做的事 —— 若一根的行程穿过另一根
    * 的位置, 这一趟就不能用 (§33.7 第 1 条), 而软件判不出这件事, 只能先说出来。
    * **一个数字都不写**: 速度 / 超时 / 回零偏移那几个框收起时看不见, 写在这里的必然与它们在
    * 框里的值对不上。
    *
    * 2026-09-28 加「回零偏移」时改的是第 1、2 行: 原来那句「以原点开关 (X0) 为原点」在偏移
    * 非 0 时是假话 —— X0 只是**基准**, 显示坐标 0 由「回零偏移」定 (见 §38)。顺手把行宽收进
    * 30 字 (原来第 1 行 36 字, 本就超了每行上限), 四件事一件不少。 */
   m_btnHomeBoth->setToolTip(QStringLiteral(
      "轴X 轴Y 按方式 24 正向回零。\n"
      "基准是原点开关 (X0); 显示坐标 0 由「回零偏移」定。\n"
      "两根同时带电运动; 相碰时请改用单轴按钮。\n"
      "启动前先失能; 按「停止」可立即中止。"));
   connect(m_btnHomeBoth, &QPushButton::clicked, this, &ScanWindow::onHomeBothClicked);

   m_btnHomeFold = new QPushButton(box);
   /* 不加 objectName: 它不是危险动作。宽度由 layout 给, 文字在下面那一次 setChecked 里写 */
   m_btnHomeFold->setCheckable(true);
   m_btnHomeFold->setChecked(false);   /* 缺省收起 —— 平时只外露一个按钮 */
   connect(m_btnHomeFold, &QPushButton::clicked, this, &ScanWindow::onHomeFoldToggled);

   g->addWidget(m_btnHomeBoth, 0, 0, 1, 4);
   g->addWidget(m_btnHomeFold, 0, 4);

   /* ---- 第 1 行: 收起来的那一整块 ----
    * 它自己一个 grid。行的编号在 2026-09-28 插了两个「回零偏移」框之后**整体下移了两行**:
    * 0/1 = 速度 / 超时, 2/3 = 回零偏移X / 回零偏移Y, 4/5 = 两行按钮, 6/7 = 测量原点宽度 + 读数。
    * 偏移与速度 / 超时一样是**八个按钮共用的参数**, 所以排在按钮上面 —— 下面那三个 addWidget
    * 里的行号是 `i + 4` / `6` / `7`, 改一个都要一起改。 */
   m_homeDetail = new QWidget(box);
   /* `dg` 而不是 `d`: 下面那个内层循环里 `d` 已经是**方向** (0 = 正, 1 = 负) */
   QGridLayout *dg = new QGridLayout(m_homeDetail);
   dg->setContentsMargins(0, 4, 0, 0);
   dg->setHorizontalSpacing(8);
   dg->setVerticalSpacing(5);

   g->addWidget(m_homeDetail, 1, 0, 1, 5);

   /* 收起时的可见性由这一处决定 (构造之后一次、按下之后一次) —— 别处再 setVisible 会被
    * 那两次里的一次覆盖掉 */
   onHomeFoldToggled();

   m_edHomeVel = new QSpinBox(m_homeDetail);
   m_edHomeVel->setRange(HMI_HOME_VEL_MIN, HMI_HOME_VEL_MAX);
   m_edHomeVel->setSingleStep(1000);   /* 与「扫描速度」「手动速度」同一个步长 */
   m_edHomeVel->setSuffix(QStringLiteral(" pul/s"));
   /* 缺省必须显式设: 新建的 QSpinBox 是 0, setRange 会把它夹到下限 HMI_HOME_VEL_MIN,
    * 显示的就成了 100 而不是 HMI_HOME_VEL_DEF。
    * 放这里而不是 applyDefaults(): 后者会被「恢复默认」再跑一遍, 那是给扫描几何用的 */
   m_edHomeVel->setValue(HMI_HOME_VEL_DEF);
   /* 「够不着开关请先把滑台挪近, 不要为了够得着去调高速度」原本写在框里那行小字上, 那行
    * 删了之后搬到这里 —— 它是这个值唯一的一句事后提醒 */
   /* 这个数有两层意思: 表面是速度, 实际是「能找多远」的其中一个因子 (速度 × 超时, 超时是
    * 下面那个框)。够不着开关时该挪滑台 —— 调高速度等于把撞上去的动能一起调高 */
   m_edHomeVel->setToolTip(QStringLiteral(
      "八个回零按钮共用的速度 6099h:01, 返回速度为它的 1/4。\n"
      "单次回零可达距离 = 速度 × 超时。\n"
      "开关超出可达范围时, 请先移动滑台靠近开关。"));

   /* ---- 回零超时 (2026-09-22 加) ----
    * 做成可改是因为原来的常量 30 s 只对缺省速度成立: 速度下限 100 pul/s 时 30 s 只走 0.06 圈。
    * 八个按钮共用。上下限就是 HMI_HOME_TMO_*_S, 工作线程里还夹同一道 (两处夹取必须一致,
    * 自检里有一对断言钉着这件事)。值进 scan.ini 的 ui/home_tmo_s。 */
   m_edHomeTmo = new QSpinBox(m_homeDetail);
   m_edHomeTmo->setRange(HMI_HOME_TMO_MIN_S, HMI_HOME_TMO_MAX_S);
   m_edHomeTmo->setSingleStep(10);
   m_edHomeTmo->setSuffix(QStringLiteral(" s"));
   /* 缺省显式设, 理由同上面那个速度框 (新建的 QSpinBox 是 0, setRange 会把它夹到下限) */
   m_edHomeTmo->setValue(HMI_HOME_TMO_DEF_S);
   /* **tooltip 里一个数字都不写**(除了下限那句): 写了必然会过期 —— 原来那句「速度 × 30 s」
    * 就是这么变成假话的。 */
   m_edHomeTmo->setToolTip(QStringLiteral(
      "八个回零按钮共用的超时: 等待 6041h bit12 的上限。\n"
      "与速度共同决定单次回零的可达距离。\n"
      "该值不是停止条件; 触发硬件限位时运动即停止。"));

   /* 这两个框占满第 1~4 列: 前两行上再没有别的东西了 ([保存][取消] 原来摆在 3~4 列, 现在
    * 挪到框标题那一行) —— 不收满就会在速度框右边空出一块, 正对着下面那四个按钮的宽度 */
   dg->addWidget(new QLabel(QStringLiteral("速度"), m_homeDetail), 0, 0);
   dg->addWidget(m_edHomeVel, 0, 1, 1, 4);

   dg->addWidget(new QLabel(QStringLiteral("超时"), m_homeDetail), 1, 0);
   dg->addWidget(m_edHomeTmo, 1, 1, 1, 4);   /* 与速度同一列, 一眼看出是两个同类的数 */

   /* ---- 回零偏移 (2026-09-28 加; 2026-10-28 起允许负数, §53) ----
    * 找原点 (方式 24/29) 停稳之后, 显示坐标 0 放在落点**正方向**多少个脉冲处 —— 现场要的
    * 零点不在原点开关的落点上, 按缺省脉冲当量 75000 pul = 1.5 mm。逐轴一个, 填进
    * m_edHomeOff[0] / [1]。**填负数 = 零点放在落点的负方向** (范围是 ±HMI_RANGE), 于是落点
    * 在屏幕上读 +|off|, 而正数时读 -off —— 两边的数都不是笔误, 别在结论句或日志里"纠正"它。
    *
    * 名字里的「回零」不能省成「原点偏移」: 那是驱动器 607Ch 的名字, 而这一项**不写 607Ch**
    * (它是上位机的软件零点, 见 §20.5 / §38)。与结论句里那个「回零偏移」同一种说法。
    *
    * 缺省显式设, 理由同上面两个框: 新建的 QSpinBox 是 0, 而 0 在这里是"落点即零点" ——
    * 一个**合法但不想要**的值 (升级之后没人会发现缺省该是 75000)。界面 setRange 与工作线程
    * 的夹取读同一组宏。 */
   for (int i = 0; i < 2; i++)
   {
      m_edHomeOff[i] = new QSpinBox(m_homeDetail);
      m_edHomeOff[i]->setRange(HMI_HOME_OFF_MIN, HMI_HOME_OFF_MAX);
      m_edHomeOff[i]->setSingleStep(1000);   /* 0.02 mm, 与「手动速度」同一个量级的步长 */
      m_edHomeOff[i]->setSuffix(QStringLiteral(" pul"));
      m_edHomeOff[i]->setValue(HMI_HOME_OFF_DEF);
      /* 文案: 2 行 60 字以内, 一个数字都不写 (框收起时看不见), 出路那一句按规矩只说现象。
       * 第一行那半句「填负数则定在负方向」是**符号语义**, 不是操作步骤 —— 这一格因此成了
       * 全界面唯一能填负数的地方。 */
      m_edHomeOff[i]->setToolTip(QStringLiteral(
         "回零后显示坐标 0 定在落点正方向该数处, 填负数则定在负方向。\n"
         "0 = 落点即 0; 找限位不用; 超过量程本次不搬零点。"));

      dg->addWidget(new QLabel(QStringLiteral("回零偏移%1")
                                  .arg(i == 0 ? QStringLiteral("X") : QStringLiteral("Y")),
                               m_homeDetail), i + 2, 0);
      dg->addWidget(m_edHomeOff[i], i + 2, 1, 1, 4);
   }

   /* [保存][取消] 摆在框标题那一行的右端 (同另外三块框), 不占这个网格的格子 */
   panelBar(PI_HOME, box);
   addPanel(PI_HOME, box,
            /* 速度 / 超时 / 两个回零偏移是参数; 八个按钮是动作, 不进表 (它们要的是"连上了、
             * 不在回零中", 那条判据在 refresh() 里) */
            QList<GateItem>{ GateItem{ m_edHomeVel,    false, false },
                             GateItem{ m_edHomeTmo,    false, false },
                             GateItem{ m_edHomeOff[0], false, false },
                             GateItem{ m_edHomeOff[1], false, false } });

   /* 一行一根轴: 行首一个轴名 (同上面「轴信号」那块表的行标签), 右边四个按钮。
    * 轴名放在行首而不是按钮文字里 —— 四个按钮挤在一行, 每个再带个 "X " 就排不下了,
    * 而"这行是哪根轴"正是错点一下的代价最大的那件事。
    * 四个按钮的文字是唯一的事前标识, 所以 tooltip 里把那句话留着: 会带电移动 / 先失能 /
    * 方向对不对只有试一次才知道 */
   for (int i = 0; i < 2; i++)
   {
      QLabel *nm = new QLabel(QStringLiteral("轴%1").arg(i == 0 ? 'X' : 'Y'), m_homeDetail);
      nm->setStyleSheet(QStringLiteral("color:#9aa3ae;"));
      dg->addWidget(nm, i + 4, 0);   /* i + 4: 上面有「速度」「超时」「回零偏移X/Y」四行 */

      for (int d = 0; d < 2; d++)
      {
         const bool neg = (d == 1);

         /* ---- 找原点开关 X0 (方式 24 / 29) ---- */
         {
            const int meth = ecatcmd::home_method_for(neg);

            m_btnHome[i][d] = new QPushButton(
               QString::fromUtf8(kHomeBtnText[d]), m_homeDetail);
            m_btnHome[i][d]->setObjectName(QStringLiteral("danger"));
            /* 2026-09-28: 第 2 行原话是「以原点开关 (X0) 为原点」, 偏移非 0 时是假话 ——
             * X0 只是基准, 显示坐标 0 由「回零偏移」定 (§38)。原来那句「先向%3高速寻找」删了:
             * 按钮文字本身写着「正向 / 反向回零」, 而这一句留着会把行宽顶到 41 字 (上限 30)。 */
            m_btnHome[i][d]->setToolTip(QStringLiteral("轴%1: 6098h = %2。\n"
                                                       "基准是原点开关 (X0); 显示坐标 0 由「回零偏移」定。\n"
                                                       "该轴由驱动器驱动, 启动前先失能; 按「停止」可立即中止。\n"
                                                       "运动方向未经本程序验证。").arg(i == 0 ? QStringLiteral("X") : QStringLiteral("Y")).arg(meth));

            connect(m_btnHome[i][d], &QPushButton::clicked, this,
                     [this, i, d] { onHomeClicked(i, d, false); });

            dg->addWidget(m_btnHome[i][d], i + 4, 1 + d);
         }

         /* ---- 找限位开关 (方式 18 / 17, 手册叫"以限位开关为原点") ----
          * 与上面那两列**共用同一个速度**: 6099h:01/:02 是同一对参数。 */
         {
            const int meth = ecatcmd::home_lim_method_for(neg);

            m_btnLim[i][d] = new QPushButton(
               QString::fromUtf8(kHomeBtnText[2 + d]), m_homeDetail);
            m_btnLim[i][d]->setObjectName(QStringLiteral("danger"));
            m_btnLim[i][d]->setToolTip(QStringLiteral("轴%1: 6098h = %2, 以%3开关为原点。\n"
                                                      "开关未触发时: 先向%4高速寻找, 触发后减速停止并反向低速退出。\n"
                                                      "开关已触发时: 直接向%5低速退出。\n"
                                                      "坐标 0 落在开关的释放点; 该轴启动前先失能, 触发限位属本动作的预期结果。").arg(i == 0 ? QStringLiteral("X") : QStringLiteral("Y")).arg(meth).arg(QString::fromUtf8(ecatcmd::home_method_short(meth))).arg(QString::fromUtf8(ecatcmd::home_method_first_dir(meth, false))).arg(QString::fromUtf8(ecatcmd::home_method_first_dir(meth, true))));

            connect(m_btnLim[i][d], &QPushButton::clicked, this,
                     [this, i, d] { onHomeClicked(i, d, true); });

            dg->addWidget(m_btnLim[i][d], i + 4, 3 + d);
         }
      }
   }

   /* ---- 第 6 行: 「测量原点宽度」+ 第 7 行: 读数 ----
    * 摆在八个按钮**之下**: 它量的是那八个按钮跑完之后滑台停在哪儿, 语义上跟在它们后面。
    *
    * 按钮占满五列 —— 它是"两根一起"的动作, 不该长得像某一根的东西。
    * tooltip 按操作类写 (4 行 / 90 字以内): 不写步骤、不写任何数字 (速度与超时那两个框收起时
    * 看不见, 写在这里的必然与框里的值对不上), 出路那一句与另外几个按钮同一份措辞。 */
   m_btnSpan = new QPushButton(QStringLiteral("测量原点宽度"), m_homeDetail);
   m_btnSpan->setObjectName(QStringLiteral("danger"));
   /* 第 2 行 2026-09-28 改过: 原话「显示坐标不再是 0」在**偏移正好等于信号宽度**时是假话
    * (段 2 的终点显示坐标 = 宽度 − 偏移, 那时它正好是 0)。改成「不回到落点」—— 那句在任何
    * 偏移下都成立, 而且在偏移为 0 时说的仍是同一件事。 */
   m_btnSpan->setToolTip(QStringLiteral(
      "先以方式 24 回零, 再顺着正向量出原点信号两个边沿之间的脉冲数。\n"
      "量完停在信号远端边沿, 显示坐标不回到落点。\n"
      "两根轴会同时带电运动, 启动前先失能; 按「停止」可立即中止。"));
   connect(m_btnSpan, &QPushButton::clicked, this, &ScanWindow::onSpanClicked);

   dg->addWidget(m_btnSpan, 6, 0, 1, 5);

   m_lSpan = new QLabel(m_homeDetail);
   m_lSpan->setWordWrap(true);
   /* 灰一点, 与上面那两行「速度」「超时」的轴名同一个写法 —— 它是读数不是输入 */
   m_lSpan->setStyleSheet(QStringLiteral("color:#9aa3ae;"));
   dg->addWidget(new QLabel(QStringLiteral("原点宽度"), m_homeDetail), 7, 0);
   dg->addWidget(m_lSpan, 7, 1, 1, 4);

   /* 四列按钮等分本行宽度 (行首那列只放轴名, 不参与拉伸) */
   for (int c = 1; c <= 4; c++)
      dg->setColumnStretch(c, 1);

   /* 外层: 第 0 列是那个大按钮 (占 4 列宽), 第 4 列是展开开关 —— 开关不参与拉伸,
    * 否则它会跟着按钮一起变宽, 看着像个动作按钮 */
   g->setColumnStretch(2, 1);
   g->setColumnStretch(4, 0);

   return box;
}

/* 「展开 / 收起」。**唯一一处写这块面板可见性与那个开关文字的地方** —— 构造时一次、
 * 每次按下一次, 共两处调用点, 都在这个函数与它上面那个构造函数里。
 *
 * 收起时 `m_homeDetail` 那一行整块不可见 (QLayout 自动收掉), 但**里面的值照样生效**:
 * 速度与超时是"正在用的参数", 不是存档 —— 那两个框的 tooltip 里因此一个数字都不写。 */
void ScanWindow::onHomeFoldToggled()
{
   const bool open = (m_btnHomeFold != nullptr) && m_btnHomeFold->isChecked();

   if (m_homeDetail != nullptr)
      m_homeDetail->setVisible(open);

   if (m_btnHomeFold != nullptr)
      m_btnHomeFold->setText(open ? QStringLiteral("收起") : QStringLiteral("展开"));
}

/* 「回零校准」—— 一次把 X 与 Y 都按方式 24 (正向找原点) **同时**发起。
 *
 * 为什么不复用 onHomeClicked 两次: 那个槽是"点一根", 两次调就是**串行**两趟 (第一根走完才
 * 轮到第二根), 而在机械上这本是两根各走各的 —— 串行不是硬件的限制, 是上位机以前那个阻塞
 * 循环造成的 (docs/scan_sweep.md §33)。这一条走 postHomeBoth, 一趟两根。
 *
 * **零点世代不在这里推** (同 onHomeClicked 那一句, 理由也同): 那道闸可能把命令拦掉, 命令也
 * 可能一直躺在队列里, GUI 猜不准"到底动没动", 所以世代由工作线程在真写 m_origin[] 的地方
 * 维护。这里推一次的话, 被闸拦掉的那一趟会白白换掉世代 —— 而续扫正是靠世代判断
 * "已采的点还算不算数"。 */
void ScanWindow::onHomeBothClicked()
{
   /* 扫描中一律拦住 (与 onHomeClicked 同一道; 按钮在扫描期间本来就是灰的)。
    * 这一条**不是照抄**: 两根同时动的代价比一根大, 所以这里也必须有第二道。 */
   if (m_ctl->running())
   {
      hint(QStringLiteral("扫描进行中, 回零不可用。"), true);
      return;
   }

   /* 速度 / 超时 / 回零偏移都是**正在生效的值**, 与收起/展开无关 —— 界面把报数字的活儿交给
    * 工作线程 (横幅里按真正下发的值出), 所以这里一个数字都不印在按钮上。
    * 偏移**照实传下去**: 这一趟走的是方式 24, 它一定生效; 而"生效了还是装不下"由工作线程
    * 按当时的量程判 (home_off_decide), 结论句照实说。 */
   const uint32_t vel = ecatcmd::home_vel_clamp(m_edHomeVel->value());
   const int      tmo = ecatcmd::home_tmo_s_clamp(m_edHomeTmo->value());
   const int      met = ecatcmd::home_method_for(false);   /* 方式 24 = 正向找原点 */

   int      method[EM_MAX_AXES] = {};
   uint32_t v[EM_MAX_AXES]      = {};
   int32_t  off[EM_MAX_AXES]    = {};

   for (int i = 0; i < 2; i++)
   {
      method[i] = met;
      v[i]      = vel;
      off[i]    = m_edHomeOff[i]->value();
   }

   /* **零点世代不在这里推**(同 onHomeClicked): 那道闸可能把命令拦掉, 命令也可能一直躺在
    * 队列里, GUI 猜不准 —— 世代由工作线程在真写 m_origin[] 那三处维护。 */
   m_thr->postHomeBoth(0x3u, method, v, tmo, off);

   /* 这一句只在**命令没被那道闸接住**时才留得住 (真开始回零的话, 最多 33ms 之后 refresh
    * 就会用"轴X 轴Y 正在回零 (方式 24)…"那条**状态**横幅把它盖掉 —— 那是设计如此)。 */
   hint(QStringLiteral("轴X 轴Y 正向回零已下发 (方式 %1, 速度 %2 pul/s)。")
           .arg(met).arg(vel), false);
}

/* 「测量原点宽度」—— 量原点信号两个边沿之间跨了多少脉冲。
 *
 * 一趟两段, 同一个会话 (docs/scan_sweep.md §35): 段 1 就是「回零校准」那一趟 (方式 24, 两根
 * 同时), 段 2 从那个落点顺着正向慢速走过去, 每 2 ms 采一次 60FDh bit2 看它翻两次。所以这里
 * 下发的是 **postSpanWidth**, 不是 postHomeBoth —— 两者的差别只有一个牌子。
 *
 * 速度用「回零校准」那个框 (段 2 取它的 1/4: 走得越慢, 两次采样之间跨过的脉冲越少);
 * 超时也用它, 但只对段 2 计时。
 *
 * 拦扫描这一道与 onHomeBothClicked 同源且必须留着: 两根同时带电运动, 扫描循环也在发目标,
 * 谁也不该和谁抢 607Ah。 */
void ScanWindow::onSpanClicked()
{
   if (m_ctl->running())
   {
      hint(QStringLiteral("扫描进行中, 测量原点宽度不可用。"), true);
      return;
   }

   const uint32_t vel = ecatcmd::home_vel_clamp(m_edHomeVel->value());
   const int      tmo = ecatcmd::home_tmo_s_clamp(m_edHomeTmo->value());

   /* 回零偏移照实传下去 —— 段 1 就是方式 24 回零, 它生效。段 2 是相对运算, 搬零点不影响它,
    * 只是印出来的终点显示坐标 = 宽度 − 偏移 (那个数由工作线程出)。 */
   int32_t off[EM_MAX_AXES] = {};
   for (int i = 0; i < 2; i++)
      off[i] = m_edHomeOff[i]->value();

   /* **零点世代不在这里推** (同 onHomeBothClicked): 那道闸可能把命令拦掉, 命令也可能一直躺在
    * 队列里 —— 世代由工作线程在真写 m_origin[] 的地方维护。 */
   m_thr->postSpanWidth(0x3u, vel, tmo, off);

   /* 这一句只在**命令没被那道闸接住**时才留得住 (真跑起来的话, 最多 33 ms 之后 refresh 就会用
    * 那条"正在测量原点宽度…"的状态横幅把它盖掉 —— 那是设计如此)。 */
   hint(QStringLiteral("轴X 轴Y 测量原点宽度已下发 (速度 %1 pul/s)。").arg(vel), false);
}

QWidget *ScanWindow::buildParamPanel()
{
   QGroupBox *box = new QGroupBox(QStringLiteral("扫描参数"), this);

   /* **两列**: 每一行并排两组「标签 + 控件」。十一个参数纵排下来太高 (2026-09-28 §37),
    * 而参数栏那 340 px 横着放得下两组。
    *
    * 用 QGridLayout 而不是 QFormLayout —— 后者一行只能放一组。列号按 `(槽位 % 2) * 2` 算
    * (标签占偶数列、控件占奇数列), 与 hmi/axispanel.cpp 那张读数表同一个写法。
    *
    * **这里没有一处按下标去定位控件** (没有 itemAt / takeAt): 灰化与「保存 / 取消」都按
    * m_panels[PI_PARAM].items 里的**指针**走 (见 refreshEditability), 换布局动不到那些。
    * **2026-09-30 就是这么动的**: 输出路径那一行**连控件一起**搬进「扫描控制」, 而项表里
    * 那两条一个字节没改 —— 灰化、运行中锁住、"改没改"照旧全归这一框管 */
   QGridLayout *f = new QGridLayout(box);
   /* 两个控件列各自吃掉多余宽度; 标签列不伸展 (它们只要那么宽) */
   f->setColumnStretch(1, 1);
   f->setColumnStretch(3, 1);

   /* 区域与分辨率这两个长度量的单位是 **mm** (2026-09-22 起界面上这么写)。
    * 代码内部、以及 CSV 表头里的 `area_x_unit` / `pulses_per_unit` 仍旧叫 "unit" ——
    * 那是**文件格式**, 改名会让已有的 CSV 再也接不上 (见 docs/scan_sweep.md §3) */
   m_edAreaX = new QDoubleSpinBox(box);
   m_edAreaX->setRange(kGeomAreaMin, kGeomAreaMax);
   m_edAreaX->setDecimals(3);
   m_edAreaX->setSingleStep(1.0);
   m_edAreaX->setSuffix(QStringLiteral(" mm"));
   m_edAreaX->setToolTip(QStringLiteral("扫描区域的 X 边长 (mm), 以原点为中心, 范围 ±(X/2)。"));

   m_edAreaY = new QDoubleSpinBox(box);
   m_edAreaY->setRange(kGeomAreaMin, kGeomAreaMax);
   m_edAreaY->setDecimals(3);
   m_edAreaY->setSingleStep(1.0);
   m_edAreaY->setSuffix(QStringLiteral(" mm"));

   /* 点数 (2026-10-27): **操作员只设点数**, 分辨率由点数与区域算出来 (两端都取), 所以那两个
    * 是只读标签而不是控件。步进 1 点; 上限是总点数上限 (见 kGeomCountMax)。 */
   m_sbNx = new QSpinBox(box);
   m_sbNx->setRange(kGeomCountMin, kGeomCountMax);
   m_sbNx->setSingleStep(1);
   m_sbNx->setSuffix(QStringLiteral(" 点"));
   m_sbNx->setToolTip(QStringLiteral(
      "X 方向取几个点, 两端都算。\n"
      "分辨率 X = 区域 X ÷ (点数 X - 1)。"));

   m_sbNy = new QSpinBox(box);
   m_sbNy->setRange(kGeomCountMin, kGeomCountMax);
   m_sbNy->setSingleStep(1);
   m_sbNy->setSuffix(QStringLiteral(" 点"));
   m_sbNy->setToolTip(QStringLiteral(
      "Y 方向取几个点, 两端都算。\n"
      "分辨率 Y = 区域 Y ÷ (点数 Y - 1)。"));

   /* 派生出来的两个分辨率, 只读灰字。刷新只在 pushParams (参数有任何改动都必经那里);
    * 初值先写一个占位, 免得 buildUi 末尾那次 pushParams 之前布局按 0 宽量一遍 */
   m_lResX = new QLabel(QStringLiteral("—"), box);
   m_lResX->setStyleSheet(QStringLiteral("color:#7b8391;"));
   m_lResX->setToolTip(QStringLiteral("由区域 X 与点数 X 算出, 不可直接修改。"));
   m_lResY = new QLabel(QStringLiteral("—"), box);
   m_lResY->setStyleSheet(QStringLiteral("color:#7b8391;"));
   m_lResY->setToolTip(QStringLiteral("由区域 Y 与点数 Y 算出, 不可直接修改。"));

   m_edPpu = new QDoubleSpinBox(box);
   m_edPpu->setRange(kGeomPpuMin, kGeomPpuMax);
   m_edPpu->setDecimals(0);
   m_edPpu->setSingleStep(1000.0);
   m_edPpu->setSuffix(QStringLiteral(" pul"));
   m_edPpu->setToolTip(QStringLiteral(
      "每 1 mm 对应的 pul (脉冲当量)。\n"
      "缺省 50000 为 2400h 实测值, 即丝杠一圈走 1 mm。\n"
      "导程非 1 mm 的机器必须按实际丝杠修改; 该值错误会导致实际行程与显示不符。"));

   m_edSpeed = new QSpinBox(box);
   m_edSpeed->setRange(HMI_VEL_MIN, HMI_VEL_MAX);
   m_edSpeed->setSingleStep(1000);
   m_edSpeed->setSuffix(QStringLiteral(" pul/s"));
   m_edSpeed->setToolTip(QStringLiteral("扫描速度, 在「开始扫描」时下发一次, 运行中不可更改。"));

   /* 手动速度: 点画布 /「全部回中」时用。扫描中不生效 (那时速度归 ScanController 管),
    * 扫描一结束/中止会自己把手动速度推回去 */
   m_edManSpeed = new QSpinBox(box);
   m_edManSpeed->setRange(HMI_VEL_MIN, HMI_VEL_MAX);
   m_edManSpeed->setSingleStep(1000);
   m_edManSpeed->setSuffix(QStringLiteral(" pul/s"));
   /* 提示里不提「重测选中点」—— 它走扫描状态机 (armRun), 用的是「扫描速度」 */
   m_edManSpeed->setToolTip(QStringLiteral("画布点动与「全部回中」的速度。扫描过程使用「扫描速度」。"));

   /* 「单点停留」= 0 是连续行进的入口 (2026-10-29, §54) —— 不新增触发方式、不加复选框,
    * 用户定的口径就是"把单点时间设为 0 时候自动触发"。值为 0 时框里直接写「连续行进」
    * (不再显示 0 ms), 让人一眼看出这个 0 不是"没设"。
    *
    * **特值文本跟着扫描方式走**: 随机那两种停留 0 仍然逐点停, 那时写「连续行进」是假话,
    * 改回 0 ms。谁来写不在构造函数里定死 —— 见 syncDwellSpecialText() */
   m_edDwell = new QSpinBox(box);
   m_edDwell->setRange(0, 60000);
   m_edDwell->setSingleStep(50);
   m_edDwell->setSuffix(QStringLiteral(" ms"));
   /* 特殊值文本不一定进 sizeHint; 先按现宽度看, 屏幕上被截成「连续行」时这里给它兜底
    * (40 留给上下箭头) */
   m_edDwell->setMinimumWidth(
      m_edDwell->fontMetrics().horizontalAdvance(QStringLiteral("连续行进")) + 40);
   m_edDwell->setToolTip(QStringLiteral(
      "0 = 连续行进: 不在每点停留, 每点只取经过中心的一笔读数。\n"
      "随机那两种仍逐点停。"));

   /* 「稳定窗口」那一项 2026-10-29 移除 (用户: 移除这个设定)。到位 = 两轴 at_target 且进容差,
    * 不再等一段连续成立时间; 停稳要多久由「单点停留」那一项管。Params::settle_ms 还留着
    * (ini 键 / CSV 表头 / 估算公式都不动), 界面这一路恒推 0 —— 见 currentParams() */

   m_edSamples = new QSpinBox(box);
   m_edSamples->setRange(1, 100);
   m_edSamples->setToolTip(QStringLiteral(
      "每点连续采样的次数, 取平均值; 连续行进时只取一笔。"));

   m_cbDir = new QComboBox(box);
   m_cbDir->addItem(QStringLiteral("X 正向 (+X)"));
   m_cbDir->addItem(QStringLiteral("X 负向 (-X)"));

   /* 走法那几项**从 modeText() 循环建**, 文案不在界面里另抄一份 (2026-10-11 加的那两种
    * 随机扫描就在那儿)。顺序即 ScanMode 的数值, currentParams() 靠下标取值 */
   m_cbMode = new QComboBox(box);
   for (int i = 0; i < kScanModeCount; i++)
      m_cbMode->addItem(QString::fromUtf8(modeText((ScanMode)i)));
   /* 六项的名字自己说了怎么走, 所以 tooltip 只讲名字说不出来的那一件: 「随机 (可重复)」
    * 不会自己结束 —— 不说的话, 屏幕上那个「全程: 不限」与停不下来的进度看着像是出了岔子。
    * 30 字, 在「普通 tooltip 2 行 / 60 字」之内 (§26.2) */
   m_cbMode->setToolTip(QStringLiteral("随机 (可重复) 的池子始终是整片网格, 一轮不会自己结束。"));
   /* 走法一定, 「单点停留」那个 0 的意思就跟着变 (见 syncDwellSpecialText) */
   syncDwellSpecialText();

   /* 输出路径那一行 (m_edCsv + m_btnCsv) **不在这里建** (2026-09-30): 那一行整个搬进
    * 「扫描控制」了, 归 buildScanPanel() 建 (用户原话: 「扫描参数的csv栏并入扫描控制中」;
    * 见 buildScanPanel() 里那一段注)。
    *
    * **底下那张项表里照旧留着这两条, 一条都不许抽掉**: 那张表是**指针**表 —— 控件摆在哪个
    * 布局里它管不着, 而"改没改"是按它比的 (panelDiffers 逐项与基线比对)。抽掉这两条,
    * 改一次输出路径就不会再点亮这一框标题上的「未保存」, 「取消」也退不回那个路径了。 */

   /* [保存][取消] 摆在框标题那一行的右端, 不占这个表单的任何一行 */
   panelBar(PI_PARAM, box);

   /* 摆位: `row` / `col` 是游标, col = 0 表示这一格是某行的左半, 2 表示右半。
    * 每 pair 一次推进一格, 填满一行 (两格) 才换行 */
   int row = 0, col = 0;

   auto pair = [&](const QString &name, QWidget *w)
   {
      const int c = (col == 0) ? 0 : 2;
      /* 标签右对齐: 与改两列之前那张表单同一个读法 (控件紧挨着标签左侧那一列) */
      f->addWidget(new QLabel(name, box), row, c, Qt::AlignRight | Qt::AlignVCenter);
      f->addWidget(w, row, c + 1);
      if (c == 0)
         col = 1;
      else
      {
         col = 0;
         row++;
      }
   };

   /* 跨四列的一整行 (顶上那三句说明): 先把只填了一半的那一行封掉 */
   auto lone = [&](QLayout *l, QWidget *w)
   {
      if (col != 0)
      {
         col = 0;
         row++;
      }
      if (l != nullptr)
         f->addLayout(l, row, 0, 1, 4);
      else
         f->addWidget(w, row, 0, 1, 4);
      row++;
   };

   /* ---- 三句说明摆在这一框的**最上面** (2026-09-30) ----
    * 用户原话: 「扫描参数最后的文字说明提升到扫描参数最上面」。在这之前它们在这一框的最底下,
    * 与参数之间隔着十一个控件 —— 改完一项要往下找才看得见"这一趟多少点、多长时间、参数对不对",
    * 而它们说的正是**下面那些控件此刻算出来的结果**: 摆在最上面, 一改就看见它跟着变。
    * 三句各跨四列 (标签要占满整行才不挤)。 */
   m_lGrid = new QLabel(box);
   m_lGrid->setStyleSheet(QStringLiteral("color:#c8ced8;"));
   m_lEst  = new QLabel(box);
   m_lEst->setWordWrap(true);
   m_lEst->setStyleSheet(QStringLiteral("color:#7b8391;"));
   m_lWarn = new QLabel(box);
   m_lWarn->setWordWrap(true);
   m_lWarn->setStyleSheet(QStringLiteral("color:#ff8f8f;"));
   lone(nullptr, m_lGrid);
   lone(nullptr, m_lEst);
   lone(nullptr, m_lWarn);

   pair(QStringLiteral("区域 X"),   m_edAreaX);
   pair(QStringLiteral("区域 Y"),   m_edAreaY);
   pair(QStringLiteral("点数 X"),   m_sbNx);
   pair(QStringLiteral("点数 Y"),   m_sbNy);
   pair(QStringLiteral("分辨率 X"), m_lResX);
   pair(QStringLiteral("分辨率 Y"), m_lResY);
   pair(QStringLiteral("1 mm ="),   m_edPpu);
   pair(QStringLiteral("扫描速度"), m_edSpeed);
   pair(QStringLiteral("手动速度"), m_edManSpeed);
   pair(QStringLiteral("单点停留"), m_edDwell);
   pair(QStringLiteral("每点采样"), m_edSamples);
   pair(QStringLiteral("起始方向"), m_cbDir);
   pair(QStringLiteral("扫描方式"), m_cbMode);

   m_btnDef = new QPushButton(QStringLiteral("恢复默认"), box);
   {
      /* 提示里的数字从 Params 现算 —— 手抄一份的话, 缺省值一改这里就成了假话 */
      const Params d0;
      m_btnDef->setToolTip(QStringLiteral("将本组各项恢复为程序缺省值。CSV 输出路径不变。"));
   }
   connect(m_btnDef, &QPushButton::clicked, this, &ScanWindow::onRestoreDefaults);

   /* 「恢复默认」与「扫描方式」同一行: 它自带名字 (按钮上那四个字), 所以**不要标签**,
    * 直接摆在右半那一格, 靠右对齐 */
   {
      QWidget *w = new QWidget(box);
      QHBoxLayout *h = new QHBoxLayout(w);
      h->setContentsMargins(0, 0, 0, 0);
      h->addStretch(1);
      h->addWidget(m_btnDef);
      f->addWidget(w, row, 3);
      col = 0;
      row++;
   }

   /* 必须显式把缺省值填进控件: QDoubleSpinBox 初值是 0, 会被自己夹到最小值 0.1 —— 界面看着
    * 像那么回事, 而扫描区域其实只有 0.1 mm。必须在下面那些 connect 之前, 否则每 set 一个
    * 值都会触发 pushParams() → refresh(), 而 refresh() 要用的按钮和标签此刻还没建出来。 */
   applyDefaults();

   /* 再拿记忆覆盖一遍 (顺序不能反, 见 scanwindow.h)。也在 connect 之前 */
   loadSettings();

   /* 参数一改就重算, 让操作员在按开始之前就看见这一趟多长 */
   const QList<QDoubleSpinBox *> dspins{m_edAreaX, m_edAreaY, m_edPpu};
   for (QDoubleSpinBox *s : dspins)
      connect(s, &QDoubleSpinBox::valueChanged, this, &ScanWindow::pushParams);
   const QList<QSpinBox *> ispins{m_sbNx, m_sbNy, m_edSpeed, m_edDwell, m_edSamples};
   for (QSpinBox *s : ispins)
      connect(s, &QSpinBox::valueChanged, this, &ScanWindow::pushParams);

   /* 手动速度不进 Params (与扫描几何无关, 也不写进 CSV 表头), 所以不走 pushParams */
   connect(m_edManSpeed, &QSpinBox::valueChanged, this, &ScanWindow::refresh);
   connect(m_cbDir,  &QComboBox::currentIndexChanged, this, &ScanWindow::pushParams);
   connect(m_cbMode, &QComboBox::currentIndexChanged, this, &ScanWindow::pushParams);
   /* 「单点停留」那个 0 的含义跟着扫描方式变 (随机那两种的 0 不是连续行进) */
   connect(m_cbMode, &QComboBox::currentIndexChanged, this, &ScanWindow::syncDwellSpecialText);

   /* 可用性表。锁住的有两族, 判据是同一句话: **亮着就得真的有用**。
    *
    * 1) 这一趟怎么走 / 往哪写: 跑到一半改掉, 落进 CSV 的 (ix,iy) 就跟滑台实际站的地方对不上
    *    了 —— 那张表是按扫描开始时定的几何算出来的。
    * 2) 运行中改了**不生效**的那两项: 扫描速度一轮只在下发那一刻设一次 (scancontroller.cpp
    *    的 armRun 里那句"速度只在这里设一次"), 手动速度在扫描中根本不往外推
    *    (pushManualSpeed 一进门就 return) —— 留着能改就是让人白改 (2026-09-29 用户报的
    *    「正在扫描时依然有一部分扫描参数是亮的」)。
    *
    * 剩下的「单点停留 / 每点采样」**不锁**: 控制器每个点读一次, 改完从下一个点起算数 ——
    * 那才是真的改得动。
    *
    * **连续行进 (2026-10-29, §54) 只多一条**: 「每点采样」在那一轮里一个数都不读 (每格只取
    * 一笔), 所以用 need_stop_mode 把它灰掉。「单点停留」**照旧不锁** (用户定的: 保持可改) ——
    * 走法在 armRun 那一刻定死, 运行中把它改成 0 不会切到连续行进; 那正是"改完从下一个点起
    * 算数"这条口径在连续行进上的例外, 写在这里免得下一个人以为是漏锁。
    *
    * **装载态 (2026-09-29) 锁的只有第 1 族** (第四个字段 lock_loaded): 装进来的 (ix,iy) 绑在
    * 那份几何上, 与运行中同一个理由。第 2 族**恰恰不能锁** —— 它们运行中锁是因为"改了白改",
    * 而装载态一点没跑, 那两项按「继续」时由 armRun 真读, 也就是真改得动; 锁上就是"亮了却
    * 没用", 与上面那句判据相反。 */
   addPanel(PI_PARAM, box,
            QList<GateItem>{
               GateItem{ m_edAreaX,    true,  false, true },   /* 区域 X */
               GateItem{ m_edAreaY,    true,  false, true },   /* 区域 Y */
               GateItem{ m_sbNx,       true,  false, true },   /* 点数 X: 同样是几何 */
               GateItem{ m_sbNy,       true,  false, true },   /* 点数 Y */
               GateItem{ m_edPpu,      true,  false, true },   /* 1 mm = N 脉冲 */
               GateItem{ m_edSpeed,    true,  false },         /* 扫描速度: 一轮只设一次 */
               GateItem{ m_edManSpeed, true,  false },         /* 手动速度: 扫描中推不出去 */
               GateItem{ m_edDwell,    false, false },
               /* 每点采样: 末位 true = 只在逐点停的扫描里可用 (连续行进每格只取一笔) */
               GateItem{ m_edSamples,  false, false, false, false, true },
               /* 起始方向: 改的是轨迹 (末一个 true = 只在按行走的那两种走法下可用, 随机时灰) */
               GateItem{ m_cbDir,      true,  false, true,  true },
               GateItem{ m_cbMode,     true,  false, true },   /* 扫描方式: 同上 */
               /* 输出路径与它那个「…」: 句柄已经按装载那条开着。**控件 2026-09-30 起摆在
                * 「扫描控制」那一框里**, 而这两条留在这张表不动 —— 表里收的是指针 (见上面) */
               GateItem{ m_edCsv,      true,  false, true },
               /* 「选择保存文件」在装载态**不锁**: 它现在还能把当前那份复制成新名字并把
                * 写出句柄切过去 (ScanController::saveAs)。路径框本身照旧锁着 —— 装载态要改的
                * 不是"往哪写"那个字符串, 而是"写的那份文件"本身, 这一层由这个按钮代劳 */
               GateItem{ m_btnCsv,     true,  false },
               GateItem{ m_btnDef,     true,  false, true },   /* 恢复默认: 一按就是几何全变 */
            });

   return box;
}

QWidget *ScanWindow::buildScanPanel()
{
   QGroupBox *box = new QGroupBox(QStringLiteral("扫描控制"), this);

   m_btnStart = new QPushButton(QStringLiteral("开始扫描"), box);
   m_btnStart->setObjectName(QStringLiteral("go"));
   connect(m_btnStart, &QPushButton::clicked, this, &ScanWindow::onStartClicked);

   m_btnPause = new QPushButton(QStringLiteral("暂停"), box);
   m_btnPause->setToolTip(QStringLiteral("立即锁定当前位置并保持力矩。「继续」将重新走完当前点并重新采样。"));
   connect(m_btnPause, &QPushButton::clicked, this, &ScanWindow::onPauseClicked);

   m_btnResume = new QPushButton(QStringLiteral("继续"), box);
   connect(m_btnResume, &QPushButton::clicked, this, &ScanWindow::onResumeRunClicked);

   m_btnAbort = new QPushButton(QStringLiteral("中止"), box);
   m_btnAbort->setObjectName(QStringLiteral("danger"));
   m_btnAbort->setToolTip(QStringLiteral("锁定并结束本轮扫描。已采数据保留在 CSV 中, 之后可续扫。"));
   connect(m_btnAbort, &QPushButton::clicked, this, &ScanWindow::onAbortClicked);

   m_btnRetest = new QPushButton(QStringLiteral("重测选中点"), box);
   m_btnRetest->setToolTip(QStringLiteral("在画布上左键选中一个点后可用。"));

   connect(m_btnRetest, &QPushButton::clicked, this, &ScanWindow::onRetestClicked);

   /* 两个入口, 屏幕上永远看得出此刻在哪种模式 (2026-09-30, docs/scan_sweep.md §49)。
    * 从前只有一个「打开 CSV 续扫」, 它把选文件 / 对齐参数 / 读回数据三件事捆在一起,
    * 于是分不清"我要新开一份"和"我要看/接着那一份" */
   m_btnNew = new QPushButton(QStringLiteral("新建测试"), box);
   m_btnNew->setToolTip(QStringLiteral("清掉当前这份, 输出路径换成当前时刻的新名字。"));
   connect(m_btnNew, &QPushButton::clicked, this, &ScanWindow::onNewCsvClicked);

   m_btnOpen = new QPushButton(QStringLiteral("读取 csv"), box);
   m_btnOpen->setToolTip(QStringLiteral("读回已有数据并画到画布上, 参数对齐到这份文件。"
                                        "未采完的可继续补点, 采完的可重测单点。"
                                        "手里已有一份时, 按它会换成新选的这一份。"));
   connect(m_btnOpen, &QPushButton::clicked, this, &ScanWindow::onOpenCsvClicked);

   /* ---- 输出路径那一行 (2026-09-30 从「扫描参数」搬来的) ----
    * 用户原话: 「扫描参数的csv栏并入扫描控制中」。搬的只是**摆位**: 这两个控件的可用性
    * (运行中 / 装载态锁住) 与"改没改"仍在「扫描参数」那张项表里 —— 那张表收的是**指针**,
    * 与控件摆在哪一框无关 (理由见 buildParamPanel 里那一段)。所以这里的控件**一个 setEnabled
    * 都不许写**: 参数控件的可用性只有 refreshEditability() 一处写点。
    *
    * 摆在两个入口下面: 这三件说的是同一份文件 (那两个决定"新建还是接着哪份", 它决定"往哪写")。
    * 路径框那一份说明在占位字上, 不另加标签 (搬之前它也是这么摆的)。
    * 占位字必须是**小写** yyyyMMdd_HHmmss: 那是 applyCsvDefaultName() 真的生成的格式
    * (Qt 里大写的 MM 是**月**, 换成大写这张脸就与真实文件名对不上了) */
   m_edCsv = new QLineEdit(box);
   m_edCsv->setPlaceholderText(QStringLiteral("scan_out/scan_yyyyMMdd_HHmmss.csv"));
   m_btnCsv = new QPushButton(QStringLiteral("选择保存文件"), box);
   /* 两句话: 有数据时是"另存为"; 没有数据时只是选下一轮的输出文件。第二句说的是保护 ——
    * 另存之后按「开始扫描」会被 ScanController::start 拒绝 (目标是当前文件), 不会截断它。 */
   m_btnCsv->setToolTip(QStringLiteral(
      "有已采数据时, 复制到所选文件并切换为当前文件。\n"
      "当前文件不会被新一轮扫描覆盖。"));
   /* **按钮由「…」改成文字, 行为一个字没动** (2026-10-08)。用户原话:
    * 「我的意思是改为选择保存文件 按钮功能不需要改变」。
    *
    * 改的只有**屏幕上那六个字**: 从前是个「…」, 光看它说不出按下去会出什么 —— 是选目录?
    * 选文件? 还是别的。现在写着「选择保存文件」, 与它开的那个 `getSaveFileName` 对得上:
    * 那个对话框一次能改两样 (目录 + 文件名), 所以「选择保存文件」比「选择保存目录」**完整**
    * —— 后者把"能改文件名"那半件事说漏了。
    *
    * (中间有过一版把它连行为一起改成"只选目录"的 getExistingDirectory, 已按上面那句原话
    * 改回来: onBrowseCsv 仍原样调用 getSaveFileName, 起点那处 (§49.12 换的) 没动。)
    *
    * 宽度: 从前那段 `setFixedWidth(28)` 的注释说的是"28 px 把「…」剪成**一个点**" (§47.4 量过
    * 的数), 换成文字之后那件事不再存在。这里**仍然不设固定宽**, 理由与当时同: 按 sizeHint 走,
    * 字号 / DPI 变了它自己跟着长。
    * **没给它加 tooltip**: 一句话能说清的事写在自己身上就够了, 再加一句差不多意思的 tooltip
    * 是同一件事说两遍。
    * **m_btnMtrCsv 没有跟着改** (功率计那一行也是「…」, 也开 getSaveFileName): 那一行
    * 2026-09-29 起整块藏着 (见 buildMeterPanel), 改了屏幕上暂时看不出差别 —— 留原样是为了
    * "恢复显示"那一刻不至于变成一次谁也没看过的改动。 */
   connect(m_btnCsv, &QPushButton::clicked, this, &ScanWindow::onBrowseCsv);

   m_lProg = new QLabel(box);
   m_lProg->setStyleSheet(QStringLiteral("color:#c8ced8;"));
   m_lTime = new QLabel(box);
   m_lTime->setWordWrap(true);
   m_lTime->setStyleSheet(QStringLiteral("color:#7b8391;"));

   QHBoxLayout *r1 = new QHBoxLayout;
   r1->setContentsMargins(0, 0, 0, 0);
   r1->addWidget(m_btnStart, 2);
   r1->addWidget(m_btnPause, 1);
   r1->addWidget(m_btnResume, 1);
   r1->addWidget(m_btnAbort, 1);

   QHBoxLayout *r2 = new QHBoxLayout;
   r2->setContentsMargins(0, 0, 0, 0);
   r2->addWidget(m_btnRetest, 1);
   r2->addWidget(m_btnNew, 1);
   r2->addWidget(m_btnOpen, 1);

   QHBoxLayout *r3 = new QHBoxLayout;
   r3->setContentsMargins(0, 0, 0, 0);
   r3->addWidget(m_edCsv, 1);
   r3->addWidget(m_btnCsv);

   QVBoxLayout *v = new QVBoxLayout(box);
   v->addLayout(r1);
   v->addLayout(r2);
   v->addLayout(r3);
   v->addWidget(m_lProg);
   v->addWidget(m_lTime);
   return box;
}

/*
 * 「总功率」框 (2026-12-25) —— 单独一块, 摆在「扫描控制」与「扫描参数」之间 (用户定的摆位)。
 *
 * 用户定的三条口径: 孔径按**圆形直径 (mm)** 填; 总功率 = 各点功率 ÷ 孔径面积 × 格子面积
 * 求和 (边界点半格、角点四分之一格); 结果**只显示在这个框里**, 不进 CSV。
 *
 * 0 = 未设置 (缺省), 不计算也不猜 —— 显示「—」, tooltip 给一句出路。
 *
 * **建序**: 必须在 buildParamPanel() 之前建 (loadSettings() 在那一块里跑, 它要把 ini 里
 * 存的孔径直径灌进 m_edApertureD); 屏幕上摆在 scanPanel 之后、paramPanel 之前。
 */
QWidget *ScanWindow::buildTotalPowerPanel()
{
   QGroupBox *box = new QGroupBox(QStringLiteral("总功率"), this);

   m_edApertureD = new QDoubleSpinBox(box);
   m_edApertureD->setRange(kApertureDMin, kApertureDMax);
   m_edApertureD->setDecimals(3);
   m_edApertureD->setSingleStep(0.1);
   m_edApertureD->setSuffix(QStringLiteral(" mm"));
   m_edApertureD->setSpecialValueText(QStringLiteral("未设置"));
   m_edApertureD->setValue(kApertureDMin);
   m_edApertureD->setToolTip(QStringLiteral(
      "圆形有效受光面的直径 (mm)。\n"
      "用于按功率密度积分计算总功率。"));
   connect(m_edApertureD, &QDoubleSpinBox::valueChanged, this,
           [this](double) { refreshTotalPower(); });

   m_lTotalPower = new QLabel(QStringLiteral("—"), box);
   m_lTotalPower->setStyleSheet(QStringLiteral("color:#c8ced8;"));

   QFormLayout *f = new QFormLayout(box);
   f->setContentsMargins(6, 6, 6, 6);
   f->setSpacing(4);
   f->addRow(QStringLiteral("孔径直径"), m_edApertureD);
   f->addRow(QStringLiteral("总功率"), m_lTotalPower);
   return box;
}

/*
 * 参数栏里的「功率计」框 —— **一整个面板, 一直露在外面**。
 *
 * 2026-09-28 起这一块只剩三件事: **仪器**(打开没打开、打开的是哪一台) / **实时读数**(一直在采,
 * 不需要按任何键) / **记录**(写不写文件)。它**一个 EtherCAT 帧都不发** (功率计走 Ophir 的
 * COM 接口), 所以不插滑台、不连网卡时整块照常能用 —— 这正是当初要它的原因。
 *
 * 那次简化拆掉的东西 (取样源下拉、三个模拟源各自的参数行、模拟延迟、「读一次」、「每次平均」)
 * 与留下的每一个控件为什么这么排, 见 docs/scan_sweep.md §36。
 *
 * 三条决定这一块形状的约束 (见 docs/scan_sweep.md §23):
 *
 *  1. **不能有第二个 OphirMeter**。Ophir 表头是独占的 (ophirmeter.cpp:308, 第二个实例打开
 *     同一个头报 0x80040201), 所以真机那一路只有 m_ophir 这一个实例, 这里只是它的界面。
 *  2. **同一时刻只允许一个未决请求** (powermeter.h:28-31)。**2026-09-29 §41.3 起只有一方**:
 *     连续读数 (MeterLog)。扫描不再自己发请求, 它消费这条流 (feedMeterSample) —— 于是
 *     "谁优先"这件事彻底没有了, setHold 也只剩"改设备配置"一个理由, 在 refresh() 一处算。
 *     沿革: 「读一次」那第三方 2026-09-28 删掉 (连 `m_readPending` 那套仲裁一起撤), 扫描
 *     那一方 2026-09-29 从"发起方"改成"消费者"。
 *  3. **采集常开**。"源开着就该在采"是每拍重算的不变量, 唯一写点在 refresh(); 记录那**一个**
 *     按钮 (开与关共用, §37.10) 只管文件, 碰不到采集。滚轮/灰化那些判据全在
 *     refreshMeterPanel() 一处。
 *
 * 2026-09-22 曾经把这一整块搬进一个**独立窗口**、靠菜单栏点开, 参数栏只留一行取样源。
 * 当天又搬回来了: 那个窗口必须先点菜单才看得见, 而"外露"是当初提的要求。
 */
QWidget *ScanWindow::buildMeterPanel()
{
   QGroupBox *box = new QGroupBox(QStringLiteral("功率计"), this);
   QVBoxLayout *v = new QVBoxLayout(box);
   v->setSpacing(6);

   /* ---------------- 仪器 ----------------
    * 仍然没有"取样源"那一行: 只剩一个源, 写成一个下拉框或一句静态标签都是**不会变的假控件**。
    * "现在用的是哪一台"由下面的「设备」下拉承担 (2026-09-28 之前是状态行的第一段 kind()) */

   m_lMeter = new QLabel(box);
   m_lMeter->setWordWrap(true);
   m_lMeter->setStyleSheet(QStringLiteral("color:#7b8391;"));
   /* 这里面除了本程序写的那半句, 还有 COM 原样回来的字 (打不开的原因), 明写 PlainText:
    * QLabel 默认 AutoText, 字里有个 `<` 就会被当 HTML 解析 */
   m_lMeter->setTextFormat(Qt::PlainText);
   v->addWidget(m_lMeter);

   /* 「设备」那一行 —— 台面上可能不止一台表头 (2026-09-28 §37)。
    *
    * **它有个前提别弄混: 枚举只发生在打开设备的时候** (ScanUSB 在 runSession 开头跑一次),
    * 所以开着的时候再插一台要按「重试」才看得见 —— 而「重试」在一切正常时是藏着的, 那种
    * 情形得重开程序。这里**不加**「刷新」按钮是刻意的: 这一轮要的就是去冗余 */
   QHBoxLayout *devRow = new QHBoxLayout;
   devRow->setSpacing(6);
   devRow->addWidget(new QLabel(QStringLiteral("设备"), box));
   m_cbMtrDev = new QComboBox(box);
   m_cbMtrDev->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
   m_cbMtrDev->setToolTip(QStringLiteral("切换设备会停下采集并清空缓冲。"));
   /* 每一项**字**是「探头 (s/n: …) · 表头 (s/n: …)」、**data** 是序列号 (见选项里那一项是怎么
    * 填的: onMeterInfoChanged)。型号要打开设备才读得到, 所以工作线程在打开那一趟里会替别的
    * 表头各探一遍 —— 探不到的那几台就只有序列号 (说明与代价见 docs/scan_sweep.md §37.9) */
   /* **不接 onMeterCfgChanged**: 它列的不是配置而是"哪一台仪器" (见 scanwindow.h) */
   connect(m_cbMtrDev, &QComboBox::currentIndexChanged, this, &ScanWindow::onMtrDeviceChanged);
   devRow->addWidget(m_cbMtrDev, 1);
   v->addLayout(devRow);

   /* 「重试」。露不露归 refreshMeterPanel() (两个时机: 打开失败, 或采集卡死), 一开始不露 */
   m_btnMtrRetry = new QPushButton(QStringLiteral("重试"), box);
   /* 加一句"重新枚举设备": 枚举只发生在打开里, 开着的时候插的那台要按这里才看得见 (§37) */
   m_btnMtrRetry->setToolTip(QStringLiteral("重新打开功率计并重新枚举设备; 打开期间界面会停顿。"));
   connect(m_btnMtrRetry, &QPushButton::clicked, this, &ScanWindow::onMtrRetryOpen);
   m_btnMtrRetry->setVisible(false);
   v->addWidget(m_btnMtrRetry);

   /* ---------------- 真机那一块 ----------------
    * 选项表由设备给, 一个都不写死 (探头不同, 能选的波长与量程就不同)。这几行连着小标签
    * 一起收进 m_devBox, 真机没打开时整块 setVisible(false) —— 露不露归 refreshMeterPanel() */

   m_devBox = new QWidget(box);
   {
      /* **两列** (2026-10-15, 用户原话: "功率计界面 波长 量程 模式 filter改为两列"):
       * 这四行纵排改成两行两列 —— 波长 / 量程 一行, 模式 / Filter 一行。
       * 写法照抄 buildParamPanel() 里那套 `pair` / `lone` 游标 (2026-09-28 §37 把「扫描参数」
       * 从 QFormLayout 改成两列的就是它), 两处不必各写一套。
       *
       * **QGridLayout 与 QFormLayout 有一处不能直接换**: 下面「添加波长」那一行原来是靠
       * `QFormLayout::labelForField(row)` 拿到它左边那个标签、两个一起藏起来的; QGridLayout
       * 没有那个函数 (它只管格子, 不管"哪一个是这一行的标签")。所以那一行的标签现在由这里
       * **自己建、自己留着指针**, 藏的时候连它一起藏 —— 屏幕上的行为与改之前一字不差
       * (QFormLayout 与 QGridLayout 都跳过隐藏的格子, 那两行照旧各自收掉)。
       *
       * **量过 (2026-10-15, offscreen 探针, 宽度钉在这框可用宽 374 px, 与 §37.12 同一个做法)**:
       *   纵排(QFormLayout) 151x157, 每个下拉 **326 px**
       *   两列(QGridLayout) 184x83,  每个下拉 **154 px**
       * 也就是**矮 74 px (整整两行)**, 代价是**每个下拉窄掉一半**。这一框只有 374 px 可用,
       * 把侧栏拖到最窄是 314 px (§46.2) —— 而这一格的布局**最小**只要 184 px, 两种宽度都放得下
       * (374 px 下每个下拉比它自己的下限还高 95 px)。这一格的字都很短 (`1100 nm` 是波长那一列
       * 最长的, 那是 `k_wl_max_nm` 写死的; Filter 那一列是本机表头报的 `OUT` / `IN`), 不截。
       * **这一条量的是布局, 不是屏幕** —— 真界面上什么样仍归 §37.7 那份清单 (第 23 条)。 */
      QGridLayout *f = new QGridLayout(m_devBox);
      f->setContentsMargins(0, 0, 0, 0);
      /* 两个控件列各自吃掉多余宽度; 标签列不伸展 (它们只要那么宽) */
      f->setColumnStretch(1, 1);
      f->setColumnStretch(3, 1);

      /* row / col 是游标: col = 0 表示这一格是某行的左半, 2 表示右半。
       * 每 pair 一次推进一格, 填满一行 (两格) 才换行 —— 与 buildParamPanel 同一份游标逻辑 */
      int row = 0, col = 0;

      auto addDevRow = [&](const QString &name, QComboBox **cb) {
         *cb = new QComboBox(m_devBox);
         (*cb)->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
         /* 不在这里 setEnabled(false): 灰不灰归 refreshMeterPanel() 一处管 (它每拍重算) */
         connect(*cb, &QComboBox::currentIndexChanged, this, &ScanWindow::onMeterCfgChanged);
         const int c = (col == 0) ? 0 : 2;
         /* 标签右对齐: 与改两列之前那张表单同一个读法 (控件紧挨着标签左侧那一列) */
         f->addWidget(new QLabel(name, m_devBox), row, c, Qt::AlignRight | Qt::AlignVCenter);
         f->addWidget(*cb, row, c + 1);
         if (c == 0)
            col = 1;
         else
         {
            col = 0;
            row++;
         }
      };
      addDevRow(QStringLiteral("波长"), &m_cbWl);
      addDevRow(QStringLiteral("量程"), &m_cbRange);
      m_cbRange->setToolTip(QStringLiteral(
         "连续行进时建议用固定量程。\n"
         "切换量程会让采集短暂停顿。"));
      addDevRow(QStringLiteral("模式"), &m_cbMeasMode);
      /* 滤片状态 (滤片在光路里 / 不在光路里, 手册 §3.6.4.4)。**标签就写 Filter** ——
       * 选项字是设备原话, 而本机 PD300R 报的就是光秃秃的 `OUT` / `IN` (实测, 见自检那条
       * `INFO … filter:` 行): 左边那一列不写两个字, 一个裸 `IN` 摆在界面上没人猜得出
       * 是什么。与上面三行同一套: 选项由设备给、改一次走 停流→改→重开流、不记进 ini。
       * 探头没有这一项时 (光电二极管之外) 这一格是空表 + 灰的, 由 refreshMeterPanel 判 */
      addDevRow(QStringLiteral("Filter"), &m_cbFilter);

      /* 「添加波长」—— 设备给的那几档之外的值。它是**写设备**的动作, 所以与上面那四个下拉框
       * 一样归 m_devBox (真机开着才露) , 可不可按另算 (见 refreshMeterPanel)
       *
       * **2026-09-28 晚: 整行藏起来** (用户原话"隐藏添加波长功能", 见 §37.12)。**代码一个
       * 字节没删** —— 那个槽、那条写设备的协议、`OphirMeter::addCustomWavelength` 与自检里
       * 钉着它的那几条断言都照旧在 ("保留但不露", 与 `MeterLog::setAverage` 同一个处理);
       * 想恢复就把下面那两句 `setVisible(false)` 删掉, 别的都不用动。
       *
       * **行与它的标签要一起藏**: 左边那四个字是一个**独立**的控件, 不属于这一行 ——
       * 只藏行的话那一列会留下「添加波长」四个字。两个都藏了, 布局就把整行收掉
       * (2026-09-28 实测, 当时还是 QFormLayout: 隐藏前 form 高 101 px, 之后 72 px ——
       * 正好少一行, 不留空行。**换 QGridLayout 之后同一天又量了一次, 同一条成立**:
       * 露出来 112 px, 藏起来 83 px —— 差 29 px, 正是这一行自己的高 (它比一个下拉框高一点),
       * 底下那行诊断跟着上移, 没有留空行、也没有留下半个标签) */
      {
         /* 这一行是"标签 + 一个横排容器", 与上面那两行(标签 控件 标签 控件)不是一套:
          * 标签占第 0 列, 容器**跨第 1~3 列** —— 那一行里旋钮要伸展, 所以起点在第 1 列而不是
          * 第 2 列 (放第 2 列的话它会被压在半行里)。下面那行诊断跨满四列是另一个理由 (它没有标签) */

         QLabel *wlLabel = new QLabel(QStringLiteral("添加波长"), m_devBox);
         f->addWidget(wlLabel, row, 0, Qt::AlignRight | Qt::AlignVCenter);

         QWidget *wlRow = new QWidget(m_devBox);
         QHBoxLayout *h = new QHBoxLayout(wlRow);
         h->setContentsMargins(0, 0, 0, 0);
         h->setSpacing(6);

         m_sbWlAdd = new QSpinBox(wlRow);
         m_sbWlAdd->setRange(k_wl_min_nm, k_wl_max_nm);   /* 与工作线程的越界拒绝同一份常量 */
         m_sbWlAdd->setSuffix(QStringLiteral(" nm"));
         m_sbWlAdd->setToolTip(QStringLiteral(
            "把 330-1100 之间的一个值写进表头并选中。\n"
            "写入后会向设备读回一次列表核对。"));
         h->addWidget(m_sbWlAdd, 1);

         m_btnWlAdd = new QPushButton(QStringLiteral("添加"), wlRow);
         m_btnWlAdd->setToolTip(QStringLiteral("写进设备并选中; 写入后向设备读回一次列表核对。"));
         connect(m_btnWlAdd, &QPushButton::clicked, this, &ScanWindow::onMtrAddWavelength);
         h->addWidget(m_btnWlAdd);

         f->addWidget(wlRow, row, 1, 1, 3);

         wlLabel->setVisible(false);
         wlRow->setVisible(false);
         row++;
      }

      /* 诊断那一行 —— **只剩** ROM 版本 / 探头类型 / 驱动报的两个版本号 (2026-09-28 §37.10:
       * 原来那行「<表头> / <探头>   序列号 <探头> (表头 <表头>)」是**设备的身份**, 而下拉里
       * 每一项写的就是它, 同一件事在相隔两行的地方说两遍。下面那一段的可见性由
       * onMeterInfoChanged() 控制 (空则整行藏起来, 不留一个空行) */
      m_lDevInfo = new QLabel(m_devBox);
      m_lDevInfo->setWordWrap(true);
      m_lDevInfo->setTextFormat(Qt::PlainText);   /* 同样是设备给的字 */
      m_lDevInfo->setStyleSheet(QStringLiteral("color:#7b8391;"));
      f->addWidget(m_lDevInfo, row, 0, 1, 4);   /* 跨满四列: 它不属于「标签 + 控件」那一对 */
   }
   v->addWidget(m_devBox);

   /* ---------------- 采集与记录 ---------------- */

   auto *sep = new QFrame(box);
   sep->setFrameShape(QFrame::HLine);
   sep->setFrameShadow(QFrame::Sunken);
   v->addWidget(sep);

   /* 「间隔」/「曲线时长」/「清空」**同一行** (2026-09-29 用户原话: "把功率计的曲线时长放到间隔
    * 右边 清空按钮靠右放")。在这之前是两行: 「间隔」与「清空」一行 (§37.5 那次是间隔一行、三个
    * 按钮一行; §37.10 开始与停止并成一个按钮之后这一行只剩这两件), 「曲线时长」自占一行、摆在
    * 图表正下方。
    *
    * **这一行是挤的, 量过 (2026-09-29)**: 两个旋钮各要 131 / 117 px (它们的 sizePolicy 是
    * `Minimum`, 布局按 sizeHint 给底 151 / 142, 而这两个数得装得下 `60000 ms` 与 `120 min`),
    * 加两个标签与「清空」, 这一行最小要 439 px, 而这一框只有 374 px 可用 (栏宽 400 px 减去竖
    * 滚动条与框的 9 px 内边距)。落地后两个旋钮各约 105 px: 间隔值到五位数 (`60000 ms`) 时末尾
    * 那截会被截掉, 时长那一档 (`120 min`) 装得下。
    * **这是逐项量过之后选的**: 保留上下箭头、接受挤, 不为了宽度去动控件。另两个做法量过但没取
    * —— 把这两个旋钮的上下箭头去掉 (这一行只剩 282 px, 拖到最窄也不挤), 或给它们
    * `setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed)` 把布局的底从 sizeHint 落到
    * minimumSizeHint 上 (这一行 394 px)。 */
   QHBoxLayout *recRow = new QHBoxLayout;
   recRow->setSpacing(6);
   recRow->addWidget(new QLabel(QStringLiteral("间隔"), box));

   m_edMtrInterval = new QSpinBox(box);
   m_edMtrInterval->setRange(MeterLog::kMinIntervalMs, MeterLog::kMaxIntervalMs);
   m_edMtrInterval->setValue(MeterLog::kDefaultIntervalMs);
   m_edMtrInterval->setSuffix(QStringLiteral(" ms"));
   m_edMtrInterval->setToolTip(QStringLiteral(
      "两次请求之间的最小间隔。\n"
      "实际间隔 = 本值 + 单次往返耗时; 同一时刻只允许一个未完成请求。"));
   connect(m_edMtrInterval, &QSpinBox::valueChanged, this, &ScanWindow::onMtrIntervalChanged);
   recRow->addWidget(m_edMtrInterval, 1);

   /* ---- 曲线与统计看多长的一段 (2026-09-29) ----
    * 2026-09-29 从图表正下方移到「间隔」右边 (用户原话: "把功率计的曲线时长放到间隔右边")。
    * 量程 1…120 分钟, 缺省 5 —— 上界不再往上开: 缺省间隔下 120 分钟已经超过缓冲能装下的那一段
    * (见 MeterLog::kCapacity 的注释), 多给一档"不限"也只是同一个结果, 却多一个要解释的状态。
    *
    * 单位写 `min` 而不是「分」: 仓库既有的时长写法就是这一套 (`200 ms` / `2 h 5 min`, 见 fmtDur),
    * 与 `pul/s` / `nm` 同一个"英文符号 + 一个空格"的规矩 */
   recRow->addWidget(new QLabel(QStringLiteral("曲线时长"), box));

   m_sbMtrWindow = new QSpinBox(box);
   m_sbMtrWindow->setRange(MeterLog::kMinWindowMinutes, MeterLog::kMaxWindowMinutes);
   m_sbMtrWindow->setValue(MeterLog::kDefaultWindowMinutes);
   m_sbMtrWindow->setSuffix(QStringLiteral(" min"));
   m_sbMtrWindow->setToolTip(QStringLiteral(
      "曲线与统计只保留最近这段时间; 更旧的从内存里丢掉。"));
   connect(m_sbMtrWindow, &QSpinBox::valueChanged, this, &ScanWindow::onMtrWindowChanged);
   recRow->addWidget(m_sbMtrWindow, 1);

   /* **开与关共用这一个按钮** (2026-09-28 用户原话: "开始记录和停止记录共用一个按钮"):
    * 字随状态换 (没写文件 = 「开始记录」, 写着了 = 「停止记录」), 于是"按下去会发生什么"永远
    * 写在按钮上 —— 不必再靠一个灰着的兄弟按钮去猜现在在哪一态。字与可用性每拍在
    * refreshMeterPanel() 里重算 (那两个字**只在那里**写), 这里只给初始态。
    *
    * 它**只管文件**: 采集与曲线是常开的, 与这个按钮无关 —— 名字里"记录"两个字不能省:
    * 叫「开始」的话, 按下去屏幕上看不出任何变化 (曲线本来就在长), 而"到底开没开文件"要翻到
    * 下面计数行那截小字才知道 */
   m_btnMtrRec = new QPushButton(QStringLiteral("开始记录"), box);
   m_btnMtrRec->setObjectName(QStringLiteral("go"));
   connect(m_btnMtrRec, &QPushButton::clicked, this, &ScanWindow::onMtrRecordToggled);
   recRow->addWidget(m_btnMtrRec);
   /* **藏在代码里, 不是删掉** (2026-09-29 用户原话: "隐藏功率计独立的写入csv功能"): 这个
    * 按钮连同下面那一整行 CSV (路径框 / 「…」/「导出当前缓冲」) 都不再露面, 而它们的槽、
    * MeterLog 那半边协议、CSV 格式与自检里那一整族断言**一个字节没动**。这一框从此只做
    * "看数": 曲线 / 统计 / 大字读数 / 间隔 / 清空。
    * 要恢复: 删掉这一句与下面 csvBox 的那一句 setVisible(false), 别处一行不用改。 */
   m_btnMtrRec->setVisible(false);
   /* 伸展项摆在这里、「清空」排在它**后面** —— 这一行的空当就全落在左边, 按钮贴到最右端
    * (2026-09-29 用户原话: "清空按钮靠右放")。在这之前伸展项在按钮**之后**, 于是按钮紧跟着
    * 旋钮, 右侧反而留一大块空当。 */
   recRow->addStretch(1);

   m_btnMtrClear = new QPushButton(QStringLiteral("清空"), box);
   /* 后半句 ("已写入 CSV 的数据不变") 是给一个**已经藏起来的入口**作注解 —— 屏幕上再没有
    * "会不会把文件也清了"这个顾虑, 一句说不清任何事的说明不写 (§37 那次删「未写入文件」
    * 是同一个道理) */
   m_btnMtrClear->setToolTip(QStringLiteral("仅清除曲线与统计。"));
   connect(m_btnMtrClear, &QPushButton::clicked, this, &ScanWindow::onMtrClearClicked);
   recRow->addWidget(m_btnMtrClear);

   v->addLayout(recRow);

   /* 状态那一行 —— 只在有事可说时才有字 (卡住 / 改设备配置 / 已写入 N 行), 字与显隐都在
    * refreshMeterReadout() 里算 (§37.11; "跟随扫描"那一句 §41.4 改成了"改设备配置中") */
   m_lMtrCount = new QLabel(box);
   m_lMtrCount->setStyleSheet(QStringLiteral("color:#7b8391;"));
   v->addWidget(m_lMtrCount);

   m_lMtrLast = new QLabel(box);
   m_lMtrLast->setTextFormat(Qt::PlainText);
   {
      QFont big = m_lMtrLast->font();
      big.setPointSizeF(big.pointSizeF() + 4.0);
      m_lMtrLast->setFont(big);
   }
   v->addWidget(m_lMtrLast);

   /* 统计那一行 —— 一行: `缓冲 N 点   最小 …   最大 … (单位)` (§37.11: 平均与标准差去掉,
    * 开头那个 `n=` 换成缓冲点数) */
   m_lMtrStats = new QLabel(box);
   m_lMtrStats->setWordWrap(true);
   m_lMtrStats->setTextFormat(Qt::PlainText);
   m_lMtrStats->setStyleSheet(QStringLiteral("color:#7b8391;"));
   v->addWidget(m_lMtrStats);

   m_curve = new MeterCurve(box);
   m_curve->setLog(m_mlog);
   m_curve->setPlaceholder(QStringLiteral("等待第一个读数…"));
   v->addWidget(m_curve);

   /* 输出文件那一行。与扫描那份 CSV 同一个目录 (scan_out), 一眼能看出是同一条产线的东西。
    *
    * 「导出当前缓冲」并进这一行 (原来自占一行), 于是这一框底下**只剩这一行** —— 原来在它
    * 下面还有「未写入文件」那行与一整段说明, 两样都删了 (2026-09-28 §37: 前者是"没在写"时
    * 也不说清任何事的一句, 后者是手册里的话)。
    *
    * 原来那段说明里唯一真管用的两条 (空文件写表头 / 已有内容追加) 收在「开始记录」的 tooltip
    * 上, 那句本来就在那儿写着。
    *
    * **2026-09-29 起整行藏起来** (用户原话: "隐藏功率计独立的写入csv功能")。四个控件的父
    * 改成 m_csvBox 再整块藏, 不是各自 setVisible(false): 后者会在 v 里留下一条**全空的
    * 子布局**, 它占不占一条 spacing 得靠 Qt 内部行为赌 —— 而"藏一个容器控件"在本函数里
    * 有现成先例 (上面那个 m_devBox 就是整块藏)。
    * 代码一个字节没删: 槽、MeterLog::beginRecord/appendCsv/saveBuffer、CSV 格式与自检里
    * 那一整族断言照旧。要恢复: 删掉下面那一句 setVisible(false) 与「开始记录」那一句。 */
   m_csvBox = new QWidget(box);
   QHBoxLayout *csvRow = new QHBoxLayout(m_csvBox);
   csvRow->setContentsMargins(0, 0, 0, 0);
   csvRow->setSpacing(6);
   csvRow->addWidget(new QLabel(QStringLiteral("CSV"), m_csvBox));
   m_edMtrCsv = new QLineEdit(m_csvBox);
   csvRow->addWidget(m_edMtrCsv, 1);
   m_btnMtrCsv = new QPushButton(QStringLiteral("…"), m_csvBox);
   /* 与「扫描控制」里那个 m_btnCsv 同一条: **不设固定宽** (原先是 setFixedWidth(28), 那会把
    * 这个「…」剪成一个点, 见 buildScanPanel 里那段量出来的数)。这一行 2026-09-29 起整块藏着,
    * 所以屏幕上暂时看不到差别 —— 照改是为了"恢复显示"那一刻它俩还是同一个样子 */
   connect(m_btnMtrCsv, &QPushButton::clicked, this, &ScanWindow::onMtrBrowseCsv);
   csvRow->addWidget(m_btnMtrCsv);

   /* 「导出当前缓冲」: 名字**不缩成「导出」**—— 导的到底是哪一段数据是这一行的关键
    * (缓冲里是滚动的这一段, 而 CSV 记的是全部), 那两个字一省就说不清了 */
   m_btnMtrExport = new QPushButton(QStringLiteral("导出当前缓冲"), m_csvBox);
   m_btnMtrExport->setToolTip(QStringLiteral(
      "将当前缓冲中的点导出为新文件。\n"
      "与「开始记录」写入的文件无关。"));
   connect(m_btnMtrExport, &QPushButton::clicked, this, &ScanWindow::onMtrExportClicked);
   csvRow->addWidget(m_btnMtrExport);

   v->addWidget(m_csvBox);
   m_csvBox->setVisible(false);

   /* 这几个数**记进 scan.ini** (间隔 / 输出路径 / 上次那台设备是"这台机器怎么采", 不是
    * "上趟数据的范围")。
    * 读在这里而不是 loadSettings() 里: 那一句在 buildParamPanel() 里就调了, 比这一框建得早
    * (见 buildUi 顶上那段注释里的先后次序) */
   {
      const Prefs pf = prefsLoad(prefsPath());

      /* ★ **灌初值必须屏蔽信号**, 与 buildParamPanel() 那条"值灌完再 connect"是同一件事的
       * 另一种写法 (那个面板能把 connect 挪到后面, 这一框的槽是在建控件时挂的)。
       * 不屏蔽会**当场崩**: 「间隔」那个槽 2026-09-29 起会调 pushParams() (§41.3, 它也是扫描
       * 的节奏), 而 pushParams() 走到 refresh() —— 那里面用的按钮与标签这一框还没建出来
       * (buildMeterPanel 之后还有别的框), 空指针一解引用就是启动即段错误, 一个字都不打。
       * 屏蔽之后值照旧进控件, 下面那两句显式下推照旧 (m_mlog 拿的是**控件里**的值),
       * 而 meter_interval_ms 进 Params 由 buildUi() 末尾那次 pushParams() 一处负责。 */
      const QSignalBlocker bl(m_edMtrInterval), bw(m_sbMtrWindow);

      m_edMtrInterval->setValue(pf.meter_interval_ms);   /* 越界的值控件自己夹回量程内 */
      m_sbMtrWindow->setValue(pf.meter_window_min);      /* 同上: 夹回 1…120 */
      m_edMtrCsv->setText(QDir::toNativeSeparators(pf.meter_csv));

      /* 上次那台设备: **在 open() 之前**把它交给源, 工作线程一启动就按它选 (这里就是
       * 构造函数那一次打开之前 —— openMeter 在 buildUi 之后才调) */
      if (m_ophir != nullptr && !pf.meter_serial.isEmpty())
         m_ophir->setWantedSerial(pf.meter_serial);

      /* 用**控件里**的值下推, 不用 ini 里那个: 上面那一句可能刚夹过 (手改坏的 ini 不该让
       * 采集用一个没验过的节奏) */
      if (m_mlog != nullptr)
      {
         m_mlog->setInterval(m_edMtrInterval->value());
         m_mlog->setWindowMinutes(m_sbMtrWindow->value());
      }
   }

   m_devBox->setVisible(false);   /* 真机还没打开。之后每拍由 refreshMeterPanel 定 */

   onMeterInfoChanged();   /* 把设备信息填进去 (还没打开时它什么都不填) */
   return box;
}

QWidget *ScanWindow::buildShadePanel()
{
   QGroupBox *box = new QGroupBox(QStringLiteral("色标"), this);
   QFormLayout *f = new QFormLayout(box);

   /* ---- 「单位」那一项, 以及它顺带定下的"缺省那对上下限" (2026-09-29) ----
    * prefs 读在这里而不是 loadSettings() 里: 那一句在 buildParamPanel() 里跑, 而这一框在它
    * **之前**建 (buildUi 顶上那段"建序"注释) —— 与功率计那一框同一条理由。
    *
    * 缺省那对上下限是"0 … 1 个**当前单位**": 单位缺省 mW, 于是它落地成 0 … 1 mW
    * (原始值 0 … 0.001)。这个换算**只做这一次** —— 之后就一律是原始值, 换单位不再动它
    * (换单位只改怎么写出来, 绝不改颜色; 见 scanwindow.h 里色标那一段的 ★) */
   {
      const Prefs pf = prefsLoad(prefsPath());

      m_cbShadeUnit = new QComboBox(box);
      for (int m = SHADE_UNIT_FOLLOW; m <= SHADE_UNIT_UV; m++)
         m_cbShadeUnit->addItem(shadeUnitName(m));      /* 下标 == 模式号, 顺序不许动 */
      m_cbShadeUnit->setCurrentIndex(pf.shade_unit);
      m_cbShadeUnit->setToolTip(QStringLiteral(
         "色标数字的单位。换它只改屏幕上的数字与单位字, 不改颜色。\n"
         "选「随取样源」时用取样源自己报的单位。"));

      m_canvas->setShadeRange(0.0, 1.0 * shadeUnitDivisor(pf.shade_unit));
      connect(m_cbShadeUnit, &QComboBox::currentIndexChanged, this,
              [this](int) { onShadeUnitChanged(); });
   }

   const double lo = m_canvas->shadeLo();
   const double hi = m_canvas->shadeHi();
   /* 控件里放的是**显示值**, 画布那份是原始值 (见 scanwindow.h 里的 ★) */
   const double d  = shadeUnitDivisor(shadeUnitMode());

   /* 下限就是 0: 功率没有负的。**下限也钉在 0**, 于是"最小 >= 0"这条不用在槽里再判一次 ——
    * 敲 -5 会被控件自己夹成 0, valueChanged 拿到的一直是合法值 */
   const QString kShadeTip = QStringLiteral(
      "色标上下限, 单位由「单位」那一项定。\n"
      "任一端越过另一端时另一端随之移动, 跨度保持不变; 取值范围为非负数, 且最小 < 最大。");

   m_edShadeLo = new QDoubleSpinBox(box);
   m_edShadeLo->setRange(0.0, 1e12);
   m_edShadeLo->setDecimals(6);
   m_edShadeLo->setValue(lo / d);
   m_edShadeLo->setToolTip(kShadeTip);

   m_edShadeHi = new QDoubleSpinBox(box);
   m_edShadeHi->setRange(0.0, 1e12);
   m_edShadeHi->setDecimals(6);
   m_edShadeHi->setValue(hi / d);
   m_edShadeHi->setToolTip(kShadeTip);

   connect(m_edShadeLo, &QDoubleSpinBox::valueChanged, this, &ScanWindow::onShadeLoChanged);
   connect(m_edShadeHi, &QDoubleSpinBox::valueChanged, this, &ScanWindow::onShadeHiChanged);

   m_btnFit = new QPushButton(QStringLiteral("按数据定标"), box);
   m_btnFit->setToolTip(QStringLiteral("以已采数据的最小值 / 最大值作为色标上下限。仅在按下时执行一次。"));
   connect(m_btnFit, &QPushButton::clicked, this, [this] {
      if (!m_canvas->fitShadeToData())
      {
         hint(QStringLiteral("尚无已采数据, 无法定标。"), false);
         return;
      }
      syncShadeEdits();
   });

   m_cbShadeAuto = new QCheckBox(QStringLiteral("自动跟随数据"), box);
   m_cbShadeAuto->setToolTip(QStringLiteral(
      "色标上下限每帧跟随已采数据的最小值 / 最大值。\n"
      "开启时图上的颜色变化部分来自色标自身的变化, 对比多张图时应关闭。\n"
      "本项记录到 scan.ini。"));
   connect(m_cbShadeAuto, &QCheckBox::toggled, this, [this](bool on) {
      m_canvas->setAutoFit(on);
      applyShadeAutoUi(on);
   });

   /* [保存][取消] 摆在框标题那一行的右端, 不占这个表单的任何一行 */
   panelBar(PI_SHADE, box);

   f->addRow(QStringLiteral("最小"), m_edShadeLo);
   f->addRow(QStringLiteral("最大"), m_edShadeHi);
   /* 单位那一行在"最小/最大"**下面**: 它管的就是上面那两个数写成什么 */
   f->addRow(QStringLiteral("单位"), m_cbShadeUnit);

   /* 实际生效的那个单位 (只读)。上面那个下拉说的是"选了什么", 这一行说的是"现在算数的是什么"
    * —— 两者在「随取样源」那一档不是一回事 (源报什么得问源), 每拍由 refreshMeterReadout 写 */
   m_lShadeUnit = new QLabel(box);
   m_lShadeUnit->setWordWrap(true);
   m_lShadeUnit->setTextFormat(Qt::PlainText);
   m_lShadeUnit->setStyleSheet(QStringLiteral("color:#7b8391;"));
   f->addRow(m_lShadeUnit);

   /* 「自动跟随数据」与「按数据定标」**同一行** (2026-10-15, 用户原话: "自动跟随数据 和
    * 按数据定标按钮要在同一行 且下面不要有标签了")。
    *
    * 这两件本来就是一件事的两头: 勾上 = 每帧都按数据定标, 按钮 = 只按这一次。摆在一行上,
    * "按数据定标在自动跟随时是灰的"这个因果一眼就看得出来 (原来各占一行、中间隔着别的东西,
    * 看着像两件不相干的控件)。
    *
    * 写法与功率计那一框的「间隔 / 曲线时长 / 清空」同一套 (`QHBoxLayout`, 末尾一个
    * `addStretch` 把多余的宽度吃掉); 用 `addRow(QWidget *)` 进表单, 所以整行跨两列 ——
    * 这一行**没有标签**, 与它上面那几行(标签 + 控件)不是一套。 */
   {
      QWidget *shadeRow = new QWidget(box);
      QHBoxLayout *h = new QHBoxLayout(shadeRow);
      h->setContentsMargins(0, 0, 0, 0);
      h->setSpacing(8);
      h->addWidget(m_cbShadeAuto);
      h->addWidget(m_btnFit);
      h->addStretch(1);
      f->addRow(shadeRow);
   }

   /* **原来这下面还有一段三行的说明** (m_lblLocked: "色标锁定, 上下限固定, 不随数据变化。…"),
    * 2026-10-15 连同上面那一句"下面不要有标签了"一起**删掉了** —— 屏幕上一个字节都不剩。
    * 它讲的"锁定是什么、超出范围的格子怎么显示"是**设计理由**, 按 CLAUDE.md §3 搬进文档
    * (docs/scan_sweep.md 那一节开头那段"色阶是锁定的, 不跟着数据实时变"记的就是同一件事);
    * 「自动跟随数据」这一档的规则由勾选框自己的 tooltip 说, 不在屏幕上再说一遍。
    *
    * **删标签时的教训** (删 m_lblAuto 那一次留下的, 这一处照它办): 一个标签除了 `new`,
    * 在 `addRow` 与 `applyShadeAutoUi` 里还各有一处**引用** —— 只删 `new` 的话,
    * 空指针进 `QFormLayout` 只是警告, 而 `setVisible` 是**直接崩**。
    * **引用要一处不落地删干净**, 所以这一处同时删了: 这个文件里的 `new` / `addRow` /
    * `applyShadeAutoUi` 那一句, 以及 `scanwindow.h` 里那个成员。 */

   /* 这一框没有"运行中锁住"的项 (改色阶不会把跑起来的那一趟弄歪), 也没有要等设备的项 */
   addPanel(PI_SHADE, box,
            QList<GateItem>{
               GateItem{ m_edShadeLo,   false, false },
               GateItem{ m_edShadeHi,   false, false },
               GateItem{ m_cbShadeUnit, false, false },
               GateItem{ m_cbShadeAuto, false, false },
               /* 定标按钮在自动跟随时灰掉 (need_manual), 这个勾本身**不能灰**: 关掉它得按得动 */
               GateItem{ m_btnFit,      false, true },
            });

   /* 把单位推到画布与那一行只读字上 (上面 create 时还没连信号, 也不会自己推)。
    * 它同时把两个框按这个单位重写一遍 —— 与上面 setValue 那两行是同一件事, 幂等 */
   applyShadeUnitUi();
   return box;
}

/* 「最小」「最大」是一对, 任何时候都得 min < max (否则色带没法定标: 色阶是拿这两个数做线性
 * 映射的, 反着的区间除零)。规则是**推着走**: 被改的那一头越过另一头, 就把另一头一起推过去,
 * 跨度保持不变 —— 想把整段量程往上挪 (0..1 → 5..6) 时最顺手。夹住改的那一头 (把最小按住不让
 * 超过最大) 也合法, 但那样想挪量程得先改另一个, 绕一圈, 而且敲进去的数会被改掉, 看着像吞键。
 *
 * 推的那一下**屏蔽信号**: 不屏蔽的话被推的那个框会再发一次 valueChanged, 它拿到的一半是自己
 * 刚被写的新值、一半是这边还没落定的值, 两拍里会闪一次错的量程。
 *
 * 跨度取的是"上一次生效的那一份" (画布上还留着的那对值, 这两个槽是唯一的写入方)。两个框的
 * 读数与画布的色阶一直是一致的, 所以它就是要保留的跨度。
 *
 * 横幅只在**操作员敲的**那一次发。程序自己写这对值有三处: 自动跟随 syncShadeAuto 与按数据定标
 * syncShadeEdits 都挂了 QSignalBlocker, 走不到这里; 「取消」的回灌**故意不屏蔽信号** (它要顺带
 * 把新值下推给控制器), 于是它会走进来 —— 回灌是"先写 lo, 此时 hi 还是操作员敲的那个", 这一瞬
 * 两个数看着就是反的, 那条横幅会白弹一次。所以这里看 m_panelRevert 让开。 */
void ScanWindow::onShadeLoChanged(double lo)
{
   if (m_panelRevert)
      return;

   /* 这两个槽拿到的是**显示值**, 画布要的是**原始值** —— 乘那个除数 (见 scanwindow.h 的 ★)。
    * 横幅上那个数是给人看的, 所以它保持显示值并**带上单位字** (换过的数不带单位就是骗人) */
   const double d  = shadeUnitDivisor(shadeUnitMode());
   const QString u = shadeUnitName(shadeUnitMode());

   double hi = m_edShadeHi->value();
   if (hi <= lo)
   {
      const double span = (m_canvas->shadeHi() - m_canvas->shadeLo()) / d;
      hi = lo + ((span > 0.0) ? span : 1.0);
      QSignalBlocker b(m_edShadeHi);
      m_edShadeHi->setValue(hi);
      hint(QStringLiteral("最小值超过最大值, 最大值已调整至 %1 %2 (跨度不变)。")
              .arg(QString::number(hi, 'g', 6), u),
           false);
   }
   m_canvas->setShadeRange(lo * d, hi * d);
}

void ScanWindow::onShadeHiChanged(double hi)
{
   if (m_panelRevert)      /* 同上: 回灌那一路自己把色阶重新推给画布 */
      return;

   const double d  = shadeUnitDivisor(shadeUnitMode());
   const QString u = shadeUnitName(shadeUnitMode());

   double lo = m_edShadeLo->value();
   if (hi <= lo)
   {
      const double span = (m_canvas->shadeHi() - m_canvas->shadeLo()) / d;
      lo = hi - ((span > 0.0) ? span : 1.0);
      /* 下限非负, 0 就是地板。压到 0 还不够 (hi 自己也在 0 附近) 就只好掉头把 hi 抬回去:
       * 色阶可以很窄, 但**不能反过来**, 那是一条死规矩 */
      if (lo < 0.0)
         lo = 0.0;
      if (lo >= hi)
         hi = lo + ((span > 0.0) ? span : 1.0);
      {
         QSignalBlocker b(m_edShadeLo);
         m_edShadeLo->setValue(lo);
      }
      {
         QSignalBlocker b(m_edShadeHi);
         m_edShadeHi->setValue(hi);
      }
      hint(QStringLiteral("最大值低于最小值, 最小值已调整至 %1 %2 (跨度不变, 下限 0)。")
              .arg(QString::number(lo, 'g', 6), u),
           false);
   }
   m_canvas->setShadeRange(lo * d, hi * d);
}

int ScanWindow::shadeUnitMode() const
{
   /* 判据跟下拉的状态走, 不另记一份模式 —— 与 refreshEditability 里 need_manual 那条同一条
    * 规矩 (两处各记一份, 迟早有一处忘) */
   return (m_cbShadeUnit != nullptr) ? m_cbShadeUnit->currentIndex() : SHADE_UNIT_MW;
}

/* 把当前单位落到画布与那一行只读字上。
 * **不碰上下限**: 换单位只改写出来的数字, 原始值一个字节都不动 —— 颜色因此一点不变。
 * 两个框的改写不在这里 (这里是**每拍**跑的): 见 onShadeUnitChanged。 */
void ScanWindow::applyShadeUnitUi()
{
   if (m_cbShadeUnit == nullptr)
      return;

   const int     m   = shadeUnitMode();
   const QString src = (m_meter != nullptr) ? m_meter->unit() : QString();

   /* 画布上那句标题要的是**单位字** (shadeUnitWord), 不是下面那行说明 —— 两者在
    * 「随取样源」那一档说的不是一回事 */
   if (m_canvas != nullptr)
      m_canvas->setShadeUnit(shadeUnitWord(m, src), shadeUnitDivisor(m));

   if (m_lShadeUnit != nullptr)
      m_lShadeUnit->setText(shadeUnitLabel(m, src));
}

void ScanWindow::onShadeUnitChanged()
{
   if (m_panelRevert)      /* 回灌那一路走 panelRevert 的尾, 那里自己重推 (同 onShadeHiChanged) */
      return;

   applyShadeUnitUi();
   /* 同一个原始值换一个写法: 两个框里放的是显示值, 所以必须跟着重写一遍。
    * **只有这一处与 buildShadePanel 会写它们** —— 放在上面那个每拍都跑的函数里就是每拍
    * 白写一次正在打字的控件 */
   syncShadeEdits();
}

/* 自动跟随开着的时候, 两个输入框是**读数**而不是输入: 值由画布按数据算, 打字进去下一拍就被
 * 覆盖, 不如直接只读。「按数据定标」也就没必要按了 —— 它做的事其实每帧都在做 (它的**可用性**
 * 走 refreshEditability 的 need_manual, 不在这儿写 setEnabled: 那处才是唯一写点)。 */
void ScanWindow::applyShadeAutoUi(bool on)
{
   m_edShadeLo->setReadOnly(on);
   m_edShadeHi->setReadOnly(on);
   /* 只读的框**不再画上下箭头**: 箭头画着、点上没反应, 与"亮着却没用"是同一条骗人
    * (2026-09-29 用户报的「上下按钮都没有用」里就有这两个)。只读就是读数, 读数该长成读数的
    * 样子 —— 没有箭头就是"这是数、不是输入"那一句话本身 (2026-10-15 起屏幕上不再有
    * 替它解释的说明句, 见 buildShadePanel 末尾那段注)。
    * 关掉自动跟随时两个框又变回输入框, 箭头跟着回来 (那一趟会重排, 闸会再裁一次) */
   const QAbstractSpinBox::ButtonSymbols bs =
      on ? QAbstractSpinBox::NoButtons : QAbstractSpinBox::UpDownArrows;
   m_edShadeLo->setButtonSymbols(bs);
   m_edShadeHi->setButtonSymbols(bs);

   if (on)
      syncShadeAuto();
}

void ScanWindow::syncShadeAuto()
{
   const double lo = m_canvas->shadeLo();
   const double hi = m_canvas->shadeHi();
   /* 画布那两个是**原始值**, 框里要放**显示值** —— 除那个除数 (见 scanwindow.h 的 ★) */
   const double d  = shadeUnitDivisor(shadeUnitMode());

   /* 没变就一句话都不做: 本函数由 refresh() 每拍 (30Hz) 调用, 值一样时下面那两次 setValue
    * 是空转。比较也要在**显示值**这一层做 —— 拿原始值比就永远不等, 每拍白写两次 */
   if (m_edShadeLo->value() == lo / d && m_edShadeHi->value() == hi / d)
      return;

   /* **必须屏蔽信号**: 不屏蔽的话先设 lo 会触发 valueChanged, 而它拿的是还没更新的
    * m_edShadeHi->value() —— 色阶会被一个陈值盖一下, 下一拍才纠正回来 (看着像闪)。 */
   {
      QSignalBlocker bl(m_edShadeLo), bh(m_edShadeHi);
      m_edShadeLo->setValue(lo / d);
      m_edShadeHi->setValue(hi / d);
   }
}

/* ---------------------------------------------------------------- 参数 */

void ScanWindow::applyDefaults()
{
   /* Params (scanplan.h) 是缺省值的唯一定义处, 这里不另抄一份数字 */
   const Params d;

   m_edAreaX->setValue(d.area_x_unit);
   m_edAreaY->setValue(d.area_y_unit);
   m_sbNx   ->setValue(d.nx);
   m_sbNy   ->setValue(d.ny);
   m_edPpu  ->setValue(d.pulses_per_unit);
   m_edSpeed->setValue((int)d.speed_pul_s);
   m_edDwell->setValue(d.dwell_ms);
   m_edSamples->setValue(d.samples_per_point);
   m_cbDir  ->setCurrentIndex(d.start_positive ? 0 : 1);
   m_cbMode ->setCurrentIndex((int)d.mode);

   /* 手动速度不在 Params 里 (与扫描几何无关), 缺省就是 HMI_VEL_DEF */
   m_edManSpeed->setValue(HMI_VEL_DEF);

   /* 「高级选项」那三个勾的缺省。Prefs 那几个字段的初值是缺省的唯一定义处 (scanprefs.h),
    * 这里照它填 —— 「恢复默认」必须把它们也带回来, 否则那个按钮对这三个勾就是句空话。
    * 触发的是 onAdvToggled: 此刻工作线程还没连接, 推过去只是记着。 */
   const Prefs pd;
   m_cbWantDigIn->setChecked(pd.want_dig_in);
   m_cbNpnWrite ->setChecked(pd.npn_write_drive);
   m_cbDiInvert ->setChecked(pd.npn_sw_invert);
   m_cbShadeAuto->setChecked(pd.shade_auto);   /* 色标自动跟随 ("恢复默认"也回到这一档) */
   /* 色标单位同上 (它也是个模式)。**上下限那两个数刻意不在这里** —— 回到缺省单位只该改
    * 写出来的数字, 不该把色阶搬走 (与"换单位不改颜色"是同一条)。setCurrentIndex 变动时
    * 会触发 onShadeUnitChanged, 画布与两个框自己跟着重写 */
   m_cbShadeUnit->setCurrentIndex(pd.shade_unit);

   /* 回零速度 / 回零超时 / 两个回零偏移都刻意不在这里: 「恢复默认」会把 applyDefaults 再跑
    * 一遍, 会把为试回零特意压小的速度、特意调长的超时、或者现场量出来的偏移抬回去。
    * 这几个的缺省设在 buildHomePanel 里, 之后由 loadSettings 覆盖。 */
}

/* 记忆: 读回上次的参数 (见 scanprefs.h)。只覆盖 ini 里真有的项, 缺的留在 applyDefaults
 * 刚填的缺省上。setValue / setCurrentIndex 会自动夹进控件的量程, 一个被手改坏的 ini
 * (区域写成 1e9) 会变成 500 而不是让界面炸掉; 夹掉了不吭声。 */
void ScanWindow::loadSettings()
{
   const Prefs pf = prefsLoad(prefsPath());

   m_edAreaX ->setValue(pf.params.area_x_unit);
   m_edAreaY ->setValue(pf.params.area_y_unit);
   m_sbNx    ->setValue(pf.params.nx);
   m_sbNy    ->setValue(pf.params.ny);
   m_edPpu   ->setValue(pf.params.pulses_per_unit);
   m_edSpeed ->setValue((int)pf.params.speed_pul_s);
   m_edDwell ->setValue(pf.params.dwell_ms);
   m_edSamples->setValue(pf.params.samples_per_point);
   m_cbDir   ->setCurrentIndex(pf.params.start_positive ? 0 : 1);
   m_cbMode  ->setCurrentIndex((int)pf.params.mode);

   /* 手动速度: **-1 = ini 里没这一项** (或是个旧 ini), 那就留在 applyDefaults 填的缺省上 */
   if (pf.manual_speed > 0)
      m_edManSpeed->setValue(pf.manual_speed);

   /* 「高级选项」三个勾。prefsLoad 是**显式带缺省**读的 (见 scanprefs.h): QSettings 对缺项
    * 给无效 QVariant, toBool() 一律 false —— 不这样, 一个旧的 scan.ini 会把"默认开"读成
    * "用户关掉了", 于是 2300h 不再被修、60FDh 也不补, 而界面上那两个勾看着还像没动过。 */
   m_cbWantDigIn->setChecked(pf.want_dig_in);
   m_cbNpnWrite ->setChecked(pf.npn_write_drive);
   m_cbDiInvert ->setChecked(pf.npn_sw_invert);

   /* 色标自动跟随。这是**模式**不是数值, 所以它记 (上下限那两个数不记, 见 scanprefs.h):
    * 记不住的话每次开程序都要重新勾一遍 */
   m_cbShadeAuto->setChecked(pf.shade_auto);

   /* 回零速度: -1 = 没记过, 越界的夹回量程内 —— 一个被手改坏的 ini 不该让回零用一个
    * 没验过的速度 (夹取规则在 ecatcmd::home_vel_from_pref, 被自检钉着) */
   m_edHomeVel->setValue((int)ecatcmd::home_vel_from_pref(pf.home_vel));

   /* 回零超时: 同一套 (-1 = 没记过 → HMI_HOME_TMO_DEF_S; 越界的夹回 [MIN_S, MAX_S])。
    * **现存的那个 scan.ini 不需要迁移**: 缺这一项就是 -1, 落到 120 s, 正是要的缺省 */
   m_edHomeTmo->setValue(ecatcmd::home_tmo_s_from_pref(pf.home_tmo_s));

   /* 回零偏移: kHomeOffUnset = 没记过 → HMI_HOME_OFF_DEF; 越界的夹回 [MIN, MAX]。
    * ★ **0 与负数读回来还是原数** —— home_off_from_pref 认的是一个落在 [MIN, MAX] 之外的
    * 哨兵, 与上面那两个框 (它们的哨兵是 `<= 0`) 不一样: 0 (落点即零点) 与负数 (零点在落点
    * 另一侧) 在这里都是合法选择。 */
   m_edHomeOff[0]->setValue(ecatcmd::home_off_from_pref(pf.home_off_x));
   m_edHomeOff[1]->setValue(ecatcmd::home_off_from_pref(pf.home_off_y));

   /* 孔径直径: prefsLoad 已经把坏值夹回 [0, kApertureDMax], 控件自己也带同一段量程 */
   if (m_edApertureD != nullptr)
      m_edApertureD->setValue(pf.aperture_d_mm);

   /* 网卡此刻还选不了 (适配器清单是异步到的), 先存着, 到了再选 */
   m_savedNic = pf.nic;
}

/* 软件零点: 把 scan.ini 里那份交给工作线程。**构造期调一次, 在 m_thr->start() 之前** ——
 * 它写的是"只有工作线程碰"的那几个成员, start() 是唯一的同步点 (完整理由见 ecatworker.h
 * 的 setRememberedOrigin)。调用点就在 setZeroEpoch 那一句上面, 所以世代在这里定下来。
 *
 * 三件事分开做, 顺序不能换:
 *   ① **世代先接上** —— 它是**计数器**, 与那份零点值可不可用无关。一份手改坏了的 ini
 *      (origin 写着 "abc" 而 epoch 写着 5) 如果连世代也不接, 线程的 gen 每次从 0 起,
 *      重取一个零点只到 1, 而落盘那道"只许往前"的闸要求 >= 5 —— 零点从此再也存不进去。
 *   ② 没有一份可用的记录就到此为止 (zero_naxis == 0 或越界): 工作线程那边什么都不种,
 *      第一次连接走它自己的重取支「零点取自连接时的位置」—— 与改造前逐字相同。 */
void ScanWindow::seedZeroFromPrefs()
{
   const Prefs pf = prefsLoad(prefsPath());

   m_epoch = pf.zero_epoch;                            /* ① 计数器, 独立于那份值 */

   if (!ecatcmd::origin_naxis_usable(pf.zero_naxis))    /* ② 没记过 (或手改坏了) */
      return;

   /* ③ 有记录才种。**这里一个判据都不加** —— 位置与量程此刻都不知道, 能不能沿用交给
    * 连接那一刻的 tryInitOrigin / ecatcmd::origin_keep_ok。 */
   m_thr->setRememberedOrigin(pf.zero_origin, pf.zero_naxis, pf.zero_epoch);
}

/* 限位记录: scan.ini 里那几条 → m_lim[] + m_limEpoch。**紧跟 seedZeroFromPrefs** ——
 * 画布与控制器此刻都已建出来, 这是 start() 之前最后一个能碰它们的窗口。
 *
 * 盘上那份已经过了两道判据 (scanprefs: 全有或全无 + 与零点同一代, 见 prefsLoad),
 * 所以这里**一个判据都不加** —— 再加一道就会有两处各说各话的那天, 而这一份的口径
 * 自检钉不住 (scanwindow.cpp 不在 SCAN_COMMON_SRC 里)。
 *
 * 盘上没有记录时 m_lim 保持缺省 (has_pos 全 false): 不夹、不画、不拦, 一切照旧 ——
 * 于是"这一版之前的 ini"与"装完就没撞过限位"走同一条路, 不需要一个开关。 */
void ScanWindow::seedLimitFromPrefs()
{
   const Prefs pf = prefsLoad(prefsPath());

   m_limEpoch = pf.lim_epoch;

   for (int i = 0; i < 2; i++)
      for (int side = 0; side < 2; side++)
      {
         limitguard::LimitSide &s = (side == 0) ? m_lim[i].pos : m_lim[i].neg;
         s.has_pos = pf.lim_have[i][side];
         s.pos     = pf.lim_pos[i][side];
      }

   pushLimitLines();
}

/* m_lim[] 的两个收的人。画布那一份要拆成两个平行数组 (它不认识 LimitAxis, 也没必要认识),
 * 控制器那一份整份过去 —— 它是"起扫前有没有越线"这一件事的全部输入。 */
void ScanWindow::pushLimitLines()
{
   if (m_ctl != nullptr)
      m_ctl->setLimitLines(m_lim);

   if (m_canvas != nullptr)
   {
      int     dir[2] = {0, 0};
      int32_t at[2]  = {0, 0};
      for (int i = 0; i < 2; i++)
      {
         /* 一条线上限一个 —— 画布一轴一侧只有一条线, 而**正侧优先**: 两侧都记过时,
          * 两条线各自的位置不可能出现在同一张 ±16 mm 的图上还都看得见, 与其画两条
          * 互相盖住的线, 不如先把正侧那条画出来 (负侧那一条的位置在 HUD 那一行里)。 */
         if (m_lim[i].pos.has_pos)
         {
            dir[i] = +1;
            at[i]  = m_lim[i].pos.pos;
         }
         else if (m_lim[i].neg.has_pos)
         {
            dir[i] = -1;
            at[i]  = m_lim[i].neg.pos;
         }
      }
      m_canvas->setLimitZones(dir, at);
   }
}

/* 限位守卫: 每拍一次。三件事 —— 世代作废 / 记线 / 撞到就停。
 *
 * 位置: 挂在 refreshAxisSignals **之后** (那条红横幅的上升沿与清理都在里面, 这里要用它
 * 刚算完的 m_limBanner[] 才知道自己该不该补一句)。
 *
 * ★ 整套豁免的两趟: 「找限位」与「测量原点宽度」。那两条**故意往开关上开**, 由驱动器执行
 *   (a.homing / a.spanning), 一行都不许动它们 —— 记线会把线钉在开关上, 发停会打断那一趟。
 *   与 §10 那张表里「找限位期间不弹红横幅」是同一个豁免, 理由也同一条。 */
void ScanWindow::updateLimitGuard(const BusTelem &t)
{
   /* ---- ① 零点世代变了: 整份作废 ----
    * m_epoch 在 refresh() 开头刚同步过, 这里读的是同步之后的值 —— 回零 / 「设为区域中心」/
    * 设软件零点都会让它 +1。位置上记的是**那一个坐标系**里的一个点, 换了代那个数就没有
    * 意义了 (留着的唯一后果是拦下一次没人要求过的运动)。
    * 世代是单调往前的哨兵, 所以 `!=` 与 `<` 在这里同义 —— 写 `!=` 是为了不假装它只增。 */
   if (m_limEpoch != m_epoch)
   {
      for (int i = 0; i < 2; i++)
      {
         m_lim[i].pos.has_pos = false;
         m_lim[i].neg.has_pos = false;
      }
      m_limEpoch = m_epoch;
      pushLimitLines();
   }

   for (int i = 0; i < 2; i++)
   {
      const AxisTelem &a = t.ax[i];

      /* 判据与状态机、与那三盏灯**完全同一个** —— 不一致就会出现"灯说不可信而线画着" */
      const bool known = m_connected && a.valid && a.mirror_ok;
      if (!known)
         continue;      /* 不知道: latch 一个字节都不动 (见头文件那段) */

      /* 每拍刷: 这两个是"此刻的现状", 存不住也不必存 */
      m_lim[i].pos.known = m_lim[i].neg.known = true;
      m_lim[i].pos.pressed = a.dig_pos;
      m_lim[i].neg.pressed = a.dig_neg;

      /* ---- 「这一侧到边了」----
       * 判据是 (驱动器那位) 或 (物理开关) 任一为真, 而不是只看一位:
       *   · §9 那张表里「不一致时以 bit11 为准」说的是**中止扫描**, 那由控制器管;
       *   · 这里要的是"别再把滑台往那边推", 而物理开关比 bit11 更早知道 (一位是驱动器
       *     滤波后置起来的), 所以这里取的是**并集** —— 宁可早一步停。 */
      const bool in_lim = a.limit_active || a.dig_pos || a.dig_neg;
      if (!in_lim)
      {
         m_limLatch[i] = false;   /* 松开了 -> 重新上膛 (下一次撞上还要说一遍) */
         continue;
      }
      if (m_limLatch[i])
         continue;                /* 还压着: 不重复报、不重复落盘 */
      m_limLatch[i] = true;

      /* 方向只有 60FDh 说得出 (值已含「上位机侧取反」)。正负同时为真 = 物理上不成立的
       * 那个状态: **不猜、不记线** —— 记了就是把一侧的限位钉在另一侧的位置上, 那比不记
       * 危险得多 (它会拦住一个本来能走的方向)。停照旧停 (in_lim 已经成立)。 */
      const int side = (a.dig_known && a.dig_pos != a.dig_neg) ? (a.dig_pos ? +1 : -1) : 0;

      /* ---- ② 记线 (除了那两趟豁免) ---- */
      const bool exempt = a.homing || a.spanning;
      if (side != 0 && a.dig_known && !exempt)
      {
         limitguard::LimitSide &s = (side > 0) ? m_lim[i].pos : m_lim[i].neg;

         const bool fresh = !s.has_pos;
         limitguard::limitNote(side, s, a.pos);

         if (fresh)
         {
            /* 第一次撞上这一侧: **立刻落盘**。「永久记住」这四个字只有落盘才兑现 ——
             * 程序被别的路 (任务管理器 / 断电 / 另一个实例) 收掉时, 关窗那一次写不会发生。 */
            pushLimitLines();
            saveSettings();
         }

         /* 证据行: 与"停在哪个坐标上"有关的事故只有 stdout 说得清, 而这一件事**只有这一处
          * 知道** (界面字是给人看的, 这一行是给排查用的)。 */
         std::printf("[scan] 轴%d %s限位触发: 显示坐标 %.6f mm (%d pul) 零点 %d pul 世代 %d"
                     "  目标已冻结, 这一侧已记下\n",
                     i, (side > 0) ? "正" : "负",
                     (double)a.pos / ((m_ctl->params().pulses_per_unit > 0)
                                         ? m_ctl->params().pulses_per_unit : 1.0),
                     (int)a.pos, (int)t.origin[i], m_epoch);
         std::fflush(stdout);
      }

      /* ---- ③ 停 ----
       * **只在手动走的时候由界面停**: 扫描中那一路由控制器的自动中止管 (它带模态框, 说得出
       * 原因是哪一位), 这里再发一次就是两个人抢着说话。回零里整个会话都在驱动器手上。
       * postStop = 目标冻在当前位置 + **保持使能** (与 hmi 那个「停止」同义)。 */
      if (!m_ctl->running() && !t.homing)
         m_thr->postStop();

      /* ---- ④ 要不要自己说一句 ----
       * 那条红横幅 (6041h bit11 的上升沿) 已经在 refreshAxisSignals 里弹过了; 这里只在
       * **它没有说话**时补一句。判据就是那个抬 bit11 的机器上真会出现的情形: 60FDh 说压着
       * 而 bit11 没置起 (§9 那张表里那条"不一致")。少了这一句就是"滑台自己停了而屏幕上
       * 一个字都没有" —— 那是最难查的一种。 */
      const bool banner = (i == 0) ? m_limBanner[0].isEmpty() : m_limBanner[1].isEmpty();
      if (banner && side != 0)
         hint(QStringLiteral("%1 轴%2限位触发, 已停止; 这一侧已锁住。")
                 .arg(i == 0 ? QStringLiteral("X") : QStringLiteral("Y"),
                      side > 0 ? QStringLiteral("正") : QStringLiteral("负")),
              true);
   }
}

/* 记忆: 把当前参数写回去。「连接」时与关窗时各一次 —— 连接那一次记的是真连过的那张卡。
 *
 * 写的是**整份** (六块框全带上), 不是某一块: 这两次是"这一轮到此为止, 屏幕上这些值就是往后
 * 要用的"。各框的「保存」走另一条路 (见 panelSavePrefs), 那条只写自己管的字段。
 *
 * 落完盘顺手把每块框的基线换到当前值 —— 盘上那份跟屏幕一模一样了, 「取消」的承诺
 * ("退回上次保存的那一份") 此刻兑现成"什么都不用退", 那些「未保存」标记也该跟着落下去。 */
void ScanWindow::saveSettings()
{
   Prefs pf = prefsLoad(prefsPath());     /* 先读回上次那份: 下面两处都是"覆盖不了就留着" */

   /* 过不了体检的参数不覆盖旧的 (规则在 scanprefs 里, 那里能被自检钉住) */
   prefsMergeParams(&pf, currentParams());

   const QString nic = m_nic->currentData().toString();
   pf.nic = nic.isEmpty() ? m_savedNic : nic;   /* 清单还没到 / 卡被拔了: 别把记住的抹掉 */
   pf.manual_speed = m_edManSpeed->value();
   pf.home_vel     = m_edHomeVel->value();
   pf.home_tmo_s   = m_edHomeTmo->value();
   pf.home_off_x   = m_edHomeOff[0]->value();
   pf.home_off_y   = m_edHomeOff[1]->value();
   pf.want_dig_in     = m_cbWantDigIn->isChecked();
   pf.npn_write_drive = m_cbNpnWrite->isChecked();
   pf.npn_sw_invert   = m_cbDiInvert->isChecked();
   pf.shade_auto      = m_cbShadeAuto->isChecked();
   pf.shade_unit      = shadeUnitMode();

   /* 功率计那几格也跟着落盘。取样源本身**不记** —— 理由见 scanprefs.h。
    *
    * 设备那一项与网卡同一条规矩: 清单还没到 / 下拉是空的 (设备没插、表头枚举不到) 时**别把
    * 记住的抹掉**, 留着上一次那台 */
   pf.meter_interval_ms = m_edMtrInterval->value();
   /* 曲线时长 (分钟)。它也是**模式**不是数据 (窗口开多大是操作习惯), 所以记 —— 与间隔同一类 */
   pf.meter_window_min  = m_sbMtrWindow->value();
   /* 孔径直径 (mm, 0 = 未设置): 与上面同一条, 是"这台机器怎么看数"的习惯项 */
   if (m_edApertureD != nullptr)
      pf.aperture_d_mm = m_edApertureD->value();
   pf.meter_csv         = m_edMtrCsv->text().trimmed();
   /* 存的是**序列号** (itemData), 不是那一项的字 —— 字里现在带着型号, 而"上次用的是哪一台"
    * 认的是序列号 (进 ini 的也是它) */
   if (m_cbMtrDev != nullptr && !m_cbMtrDev->currentData().toString().isEmpty())
      pf.meter_serial = m_cbMtrDev->currentData().toString();

   /* 软件零点。**从遥测读**, 不从界面读 —— 它由工作线程持有, 界面从来不改它。
    * ★ 关窗这一趟读得到它, 靠的是 teardown() 把那份快照放回了被清空的电文 (ecatworker.cpp):
    *   那一行删掉, 这里读到的永远是 0, 表现成"本进程内一切正常, 重启后照旧显示 0"。
    * 世代那一条是**单调闸**: 盘上的比手上的新, 说明有另一个实例搬过零点, 覆盖它就是把这套
    * 显示坐标倒回去 —— 而倒回去之后盘上那份零点会被接到一个已经不属于它的坐标系统上。
    * 没连过就关窗时读到的是种子那份, 写回去与盘上逐字节相同 (幂等); 若那份本来就没采纳,
    * 这里是 0, 而 prefsSave 那边 zero_naxis == 0 时**一个键都不写**。 */
   {
      const BusTelem t = m_thr->telemetry();
      const int      zgen = ecatcmd::origin_epoch_sync(m_epoch, t.origin_gen);

      /* 用 origin_naxis_usable 而不是 > 0: 它同时把上界也管住, 而 prefsSave 是照着
       * zero_naxis 逐个写 zero_origin[0..n-1] 的 —— 一个越界的轴数会读越界 */
      if (ecatcmd::origin_naxis_usable(t.origin_naxis) && zgen >= pf.zero_epoch)
      {
         pf.zero_naxis = t.origin_naxis;
         for (int i = 0; i < t.origin_naxis; i++)
            pf.zero_origin[i] = t.origin[i];
         pf.zero_epoch = zgen;
      }
   }

   /* 限位记录。与上面零点那一段**同一条**: 只搬界面手里这一份, 不重新算、不重新判。
    * 一份都没有时 prefsSave 一个键都不写 (那是"没记过"的表达, 见它自己那段) —— 于是
    * "回过零之后关窗"会把盘上那几条清干净, 不需要另写一处删除。 */
   for (int i = 0; i < 2; i++)
      for (int side = 0; side < 2; side++)
      {
         const limitguard::LimitSide &s = (side == 0) ? m_lim[i].pos : m_lim[i].neg;
         pf.lim_have[i][side] = s.has_pos;
         pf.lim_pos[i][side]  = s.pos;
      }
   pf.lim_epoch = m_limEpoch;

   prefsSave(prefsPath(), pf);
   m_savedNic = pf.nic;

   /* 基线换到此刻的值; 标记与「取消」的灰不灰由下一拍 refreshEditability() 重算 */
   for (int pi = 0; pi < PI_N; pi++)
      panelCapture(pi);
}

void ScanWindow::onRestoreDefaults()
{
   /* 扫描中锁着这些控件, 这里再判一次: 恢复默认会重建网格, 几何改到一半的扫描落进
    * CSV 的 (ix,iy) 与实际位置就对不上了 */
   if (m_ctl->running())
   {
      hint(QStringLiteral("扫描进行中, 参数不可修改。"), true);
      return;
   }

   applyDefaults();     /* 每一 setValue 都会经 pushParams 重算一遍, 幂等 */

   /* 那几个数一个都不用念 (2026-09-30): 它们就在旁边的参数栏里, 而且这一下已经把那一栏
    * 刷成缺省值了 —— 横幅只说"做了什么" */
   hint(QStringLiteral("扫描参数已恢复为缺省值。"), false);
   refresh();
}

Params ScanWindow::currentParams() const
{
   Params p;
   p.area_x_unit = m_edAreaX->value();
   p.area_y_unit = m_edAreaY->value();
   p.nx          = m_sbNx->value();
   p.ny          = m_sbNy->value();
   p.pulses_per_unit = m_edPpu->value();

   p.speed_pul_s = (uint32_t)m_edSpeed->value();
   p.dwell_ms    = m_edDwell->value();
   /* 「稳定窗口」2026-10-29 从界面移除: 到位不再等一段连续成立时间, 这两处要求的就是 0。
    * 字段本身留着 (ini 键 / CSV 表头的 settle_ms 照旧写, 读旧文件的路径也照旧解析) ——
    * 只是界面这一路恒为 0, 控制器读到的就是 0。 */
   p.settle_ms   = 0;
   p.samples_per_point = m_edSamples->value();

   p.mode           = modeFromIndex(m_cbMode->currentIndex());
   p.start_positive = (m_cbDir->currentIndex() == 0);

   /* 连续读数的间隔 (2026-09-29 §41.3): 扫描不再自己发请求, 一个点的 N 笔采样要等这条流喂,
    * 于是**它也是扫描的节奏** —— 控制器的读期限与「预计全程」都按它算。
    * 与 meter_timeout_ms 同一个待遇: Params 里的字段、只在 validate() 里校验、不进 CSV 表头。 */
   p.meter_interval_ms = m_edMtrInterval->value();

   /* 量程永远按区域自动算, 不暴露给操作员: 它是个会因为手滑而把区域边缘悄悄削掉的量 */
   p.range_pul = autoRangePul(p);
   return p;
}

void ScanWindow::pushParams()
{
   const Params p = currentParams();

   /* 量程跟着区域走。只在数值真变了才投命令, 否则每敲一个键都投一条, 状态栏会被回执刷屏 */
   if (p.range_pul != m_last_range)
   {
      m_last_range = p.range_pul;
      m_thr->postRange(m_last_range);
   }

   m_ctl->setParams(p);
   m_ctl->rebuildPlan();

   /* 两个只读的分辨率标签 (2026-10-27): 唯一刷新处就在这里 —— 参数的任何改动都会走到
    * pushParams, 于是屏幕上那两个数永远跟着点数/区域走。 */
   m_lResX->setText(QStringLiteral("%1 mm").arg(resX(p), 0, 'f', 3));
   m_lResY->setText(QStringLiteral("%1 mm").arg(resY(p), 0, 'f', 3));

   /* 网格那一行自己按参数算 nx/ny, 不读 m_ctl->gridNx(): 超上限时控制器那边是 0×0
    * (一个 Point 都没建), 而这一行要说的是"参数说的网格有多大"。
    * 2026-10-27: nx/ny 就是点数本身, 不再从区域与分辨率折算。 */
   const int nx = p.nx;
   const int ny = p.ny;
   const qint64 total = (qint64)nx * (qint64)ny;

   if (total > kMaxPlanPoints)
      m_lGrid->setText(QStringLiteral("网格 %1 × %2 = %3 点   ±%4 mm\n"
                                      "超过上限 %5, 网格未建立 (画布为空, "
                                      "「开始扫描」不可用)")
                          .arg(nx).arg(ny).arg(total)
                          .arg(p.area_x_unit / 2.0, 0, 'f', 3)
                          .arg(kMaxPlanPoints));
   else
      m_lGrid->setText(QStringLiteral("网格 %1 × %2 = %3 点   ±%4 mm")
                          .arg(nx).arg(ny).arg(total)
                          .arg(p.area_x_unit / 2.0, 0, 'f', 3));

   /* 预估是线性的, 实际一定更长 (每次移动的进近段都要减速), 这一句必须写出来。
    * 「随机 (可重复)」那一轮不会自己结束, 所以它这一行**不报全程的钟点**: 报出来的数
    * 只是"一轮"的长短, 写成一个确切的终点是假话 (用户定的写法: 只说「全程: 不限」)。 */
   if (modeEndless(p.mode))     /* 读**选中的**模式, 不读控制器的: 没开扫时它还是上一轮的值 */
      m_lEst->setText(QStringLiteral("每点 ≈ %1 ms   全程: 不限")
                         .arg(estimatePerPointMs(p)));
   else
      m_lEst->setText(QStringLiteral("每点 ≈ %1 ms   全程 ≈ %2")
                         .arg(estimatePerPointMs(p)).arg(fmtDur(m_ctl->estimateTotalMs())));

   /* 两条否决: 参数本身不合法 (含连续行进走得起来与否, 见 runError) / 几何超出量程
    * (超出的部分会被静默夹掉)。这里与「开始扫描」用同一条判据, 红字说的就是那一按
    * 会被拒的理由 */
   QString bad = m_ctl->runError();
   if (bad.isEmpty())
   {
      std::string why;
      if (!fitsRange(p, &why))
         bad = QString::fromStdString(why);
   }
   m_lWarn->setText(bad);

   refresh();
}

void ScanWindow::syncShadeEdits()
{
   /* **必须屏蔽信号**: 两个框现在是一对 (改一个会推另一个), 不屏蔽的话先设 lo 会拿着还没更新的
    * hi 去判"顶没顶到头", 中间经过一次错的量程, 还可能把 hi 白推一下再被下一句改回来。
    * 值本身不用经信号下推 —— 走到这儿的时候画布的色阶已经是这一对了 (按数据定标定的)。 */
   {
      QSignalBlocker bl(m_edShadeLo), bh(m_edShadeHi);
      /* 画布那份是**原始值**, 框里放的是**显示值** —— 除那个除数 (见 scanwindow.h 的 ★) */
      const double d = shadeUnitDivisor(shadeUnitMode());
      m_edShadeLo->setValue(m_canvas->shadeLo() / d);
      m_edShadeHi->setValue(m_canvas->shadeHi() / d);
   }
}

void ScanWindow::applyCsvDefaultName()
{
   if (!m_edCsv->text().trimmed().isEmpty())
      return;

   /* 占位字那个格式 (scan_out/scan_yyyyMMdd_HHmmss.csv) 说的就是下面这一句 —— 必须是**小写**
    * yyyyMMdd_HHmmss: Qt 里大写的 MM 是**月**, 写成大写这张脸就与真实文件名对不上了。 */
   const QString name = QStringLiteral("scan_%1.csv")
                           .arg(QDateTime::currentDateTime().toString(
                                   QStringLiteral("yyyyMMdd_HHmmss")));
   ensureOutDir();   /* 框里写出来的那个目录必须是**真的在** (2026-10-08, 理由见 kOutDir) */
   m_edCsv->setText(QDir(outDirPath()).filePath(name));
}

/* 按钮「选择保存文件」的槽 (按钮原名「…」, 2026-10-08 只改了名字, **这里一个字没动**)。
 * 起的还是 getSaveFileName: 目录与文件名一起改, 与按钮上那六个字对得上。
 * 唯一变过的是**起点** —— 2026-10-08 起回 outDirPath() (见 §49.12), 从前是 QDir::current()。 */
void ScanWindow::onBrowseCsv()
{
   if (m_ctl->running())
   {
      hint(QStringLiteral("扫描进行中, 输出文件不可更改。"), false);
      return;
   }

   const QString start = m_edCsv->text().trimmed().isEmpty()
                            ? outDirPath()
                            : m_edCsv->text().trimmed();

   const QString f = QFileDialog::getSaveFileName(
      this, QStringLiteral("扫描数据输出文件"), start,
      QStringLiteral("CSV (*.csv);;所有文件 (*)"));
   if (f.isEmpty())
      return;

   /* 有已采数据时这一步是「另存为」: 复制到 f, 并把写出句柄切过去 (旧文件不动)。
    * 没有当前文件时 saveAs 只回 copied=false, 窗口照旧只换路径。
    *
    * 装载态也走得到这儿 (按钮不锁, 路径框锁): 「继续」要追加的是**句柄**指向的那份文件,
    * 只改路径框会让屏幕上的名字与真正写入的文件对不上。 */
   bool copied = false;
   QString err;
   if (!m_ctl->saveAs(f, &copied, &err))
   {
      hint(err, true);
      refresh();
      return;
   }

   m_edCsv->setText(QDir::toNativeSeparators(f));
   m_last_dir = QFileInfo(f).absolutePath();

   if (copied)
   {
      hint(QStringLiteral("已另存为: %1。").arg(shortPath(f)), false);
      refresh();
   }
}

/* ---------------------------------------------------------------- 总线操作 */

void ScanWindow::onConnectClicked()
{
   if (m_connected)
   {
      disconnectAndStop();
      return;
   }

   if (m_nic->currentIndex() < 0 || m_nic->currentData().toString().isEmpty())
   {
      hint(QStringLiteral("未选择网卡。列表为空时请点击「刷新网卡」, "
                          "仍为空表示未安装 Npcap。"), false);
      return;
   }

   /* 不弹确认框, 进来就发。它写什么由按钮上的 tooltip 一直写着: 进 OP 开始发帧、
    * 覆盖生效映射里主站拥有的项, 但不发使能 (电机不带电) */
   hint(QStringLiteral("正在连接… (需执行 SDO 配置, 可能需要一段时间)"), false);

   /* 连上之前先记住这张卡: 连接失败也说明人选的就是它, 下次开机仍该默认它 */
   saveSettings();

   m_thr->postConnect(m_nic->currentData().toString());
}

/* 「重连总线」= 断开 (走完整收尾: 失能 → 还原映射 → 降 PRE_OP, 所以**先卸力**) 再连。
 * 网卡名从 GUI 的 m_nic 取 —— 连接成功后它只是被置灰, 数据还在 (EcatThread 自己不存
 * 网卡名, 这一轮不给它加成员: 界面已经有这个数据了)。
 *
 * 没连上时它退化成「连接」: 按钮一直可点 (它最有用的时候正是总线出问题那一刻),
 * 而"没连上还想重连"没有别的合理语义。 */
void ScanWindow::onReconnectClicked()
{
   if (!m_connected)
   {
      onConnectClicked();
      return;
   }

   const QString nic = m_nic->currentData().toString();

   if (nic.isEmpty())
   {
      hint(QStringLiteral("网卡名已丢失, 无法自动重连。请断开后重新选择网卡。"), true);
      return;
   }

   hint(QStringLiteral("正在重连总线 (断开: 先给各轴卸力; 然后重新进 OP, 各轴停在未使能)…"),
        false);

   /* 同步等收尾真的走完 —— 与「断开」同一个通路, 也同一份等待逻辑 (12s + 回零掐断) */
   disconnectAndStop();

   if (!m_thr->isRunning())
      return;

   m_thr->postConnect(nic);
   saveSettings();
}

void ScanWindow::onEnableClicked()
{
   /* 「使能」= CLI 的 --allow-motion。不弹确认框: 带不带电靠按钮自己的形态说 ——
    * 已使能时它是灰的、写着「已使能」; 点得动就说明还有轴没使能 */
   m_thr->postEnable();
}

/* 清驱动器的故障位。两处闸分工: 这里的闸管界面自己才知道的事 (扫描在不在跑 / 有没有连上);
 * 工作线程的闸 (ecatcmd::axis_needs_reset) 管该不该对这根轴写字节 —— 该复位哪根是驱动器的
 * 事实 (6041h bit3), 不是操作员的选择, 所以按钮不带轴参数。 */
void ScanWindow::onFaultResetClicked()
{
   /* 复位后该轴失能, 而失能轴扫不动 —— 所以是「先中止」, 不是「暂停再继续」 */
   if (m_ctl->running())
   {
      hint(QStringLiteral("扫描进行中, 故障复位不可用。"), true);
      return;
   }

   /* 不弹确认框, 点了就发。但"它以为哪根轴报了故障"必须用横幅说出来 —— 遥测最多滞后
    * ~33ms, 真正的判据在工作线程里 (刚读到的 6041h bit3), 所以措辞用"看起来"。
    * 复位是 6040h = 0x0000 (卸力) 再抬 bit7 (上升沿触发)。 */
   const BusTelem t = m_thr->telemetry();
   int todo[EM_MAX_AXES];
   const int ntodo = ecatcmd::pick_faulted_axes(t, todo, EM_MAX_AXES);

   QString who;
   if (ntodo == 0)
   {
      who = QStringLiteral("未检测到轴故障 (6041h bit3 均为 0), 本次操作不写入驱动器。");
   }
   else
   {
      /* 名字后面带上 603Fh: **复位只是清故障位, 不消除原因** —— 这点信息正好在操作员
       * 就要动手的那一帧给他 (遥测里那份码要还是"还没读到", 这一句就照实这么说) */
      QStringList names;
      for (int k = 0; k < ntodo && k < EM_MAX_AXES; k++)
         names << ecatcmd::fault_axis_text(todo[k], t.ax[todo[k]].fault_code);
      who = QStringLiteral("复位轴 %1。复位成功后该轴停在未使能状态, "
                           "需重新「使能」方可继续。复位仅清除故障位, 不消除故障原因。").arg(names.join(QStringLiteral("、")));
   }

   hint(who, false);

   m_thr->postFaultReset();
}

void ScanWindow::onCenterAllClicked()
{
   m_thr->postCenterAll();
   hint(QStringLiteral("两根轴移动到显示坐标 0 (区域中心)。"), false);
}

/* 「停止」。回零是阻塞在工作线程里的 (em_home 自己泵帧、自己轮询), 而命令队列是那个线程
 * 在 run() 顶部排空的 —— 一条 CMD_STOP 要等回零自己退出来才轮到, 那时 30 秒超时早过了。
 * 所以回零期间走 requestMotionStop(): GUI 直呼 em_request_stop() 只往一个 volatile 标志
 * 里存 1, em_home 的 2ms 轮询下个周期就看见。这是全程序唯一一处 GUI 直呼 motor_api。 */
void ScanWindow::onStopClicked()
{
   if (m_thr->telemetry().homing)
   {
      m_thr->requestMotionStop();

      /* 不追加 postStop(): 回零的收尾自己会把目标冻在落点, 再投一条只会让它的 note
       * 把"回零是被中止的还是到位了"那句盖掉 (note 是覆盖写) */
      hint(QStringLiteral("正在中止回零… (收尾: 失能、切回 CSP、重新使能, 数秒内完成)"), false);
      return;
   }

   /* 非回零时与从前一字不差 (hmi 那边这个按钮仍然直连 postStop, 共用同一份 ecatworker.cpp) */
   m_thr->postStop();
}

/* 「正向/反向回零」与「找正/负限位」—— 全程序最危险的八个按钮: 按下之后滑台自己
 * 带电朝开关走, 朝哪走、什么时候停、撞不撞开关全由驱动器按 6098h 决定, 软件拦不住它撞开关。
 * 不弹确认框, 事前的话常驻在按钮 tooltip 里 (轴 / 方向 / 方式号 / 该轴会先失能)。
 * 限位判据已成立由 refresh 挂红横幅说, 回零中按「停止」= 立即中止由顶部横幅说。
 *
 * 找限位 (17/18) 与找原点共用这一条路, 差别只有方式号与文案 —— 两道否决 (60FDh 读不到 /
 * 两侧同时有效) 与"这一趟走 a 还是 b"的预告都在工作线程里做, 因为判据要读驱动器自己那两位。 */
void ScanWindow::onHomeClicked(int axis, int dir, bool find_limit)
{
   if (axis < 0 || axis > 1 || dir < 0 || dir > 1)
      return;

   /* 扫描中一律拦住。这是第二道 —— 按钮在扫描期间本来就是灰的 */
   if (m_ctl->running())
   {
      hint(QStringLiteral("扫描进行中, 回零不可用。"), true);
      return;
   }

   const bool     neg  = (dir == 1);
   const int      meth = find_limit ? ecatcmd::home_lim_method_for(neg)
                                    : ecatcmd::home_method_for(neg);
   const uint32_t vel  = ecatcmd::home_vel_clamp(m_edHomeVel->value());
   /* 超时同样夹一道再传 (工作线程里还有一道, 两处读同一对宏 —— 自检里有一对断言钉着这件事) */
   const int      tmo  = ecatcmd::home_tmo_s_clamp(m_edHomeTmo->value());
   const QString  ax   = (axis == 0) ? QStringLiteral("X") : QStringLiteral("Y");
   /* 动作名: 找限位那两个方式号本身就带方向, 找原点要把方向补进去才分得清 */
   const QString  act  = find_limit
      ? QString::fromUtf8(ecatcmd::home_method_short(meth))
      : QStringLiteral("%1回零").arg(QString::fromUtf8(ecatcmd::home_dir_text(neg)));

   /* **这里不再手工推进零点世代**(2026-09-22 改)。回零确实会搬零点, 但"这次到底搬没搬"只有
    * 工作线程知道: 它那道闸可能把命令拦掉, 命令也可能一直躺在队列里。在 GUI 猜是猜不准的,
    * 而且猜错的方向不对称 —— 多发一代最多让续扫多问一次, 漏发一代却会把回零前后的坐标静默
    * 拼在一起。现在世代由工作线程在**真写 m_origin[] 的那三处**维护, 界面在 refresh() 里从
    * 遥测同步 (只许往前, 见 ecatcmd::origin_epoch_sync)。 */

   /* 「回零偏移」**两条路传的是同一个数**, 不在这里按 find_limit 分叉: 用不用它由工作线程按
    * 6098h 判 (home_off_decide) —— 在界面上判的话, "填了 75000 却按了找限位"这件事在结论句
    * 里就没了, 而操作员正需要看见"这一趟没用它"。 */
   m_thr->postHome(axis, meth, vel, tmo, m_edHomeOff[axis]->value());

   /* 这一句只在**命令没被那道闸接住**时才留得住 (真开始回零的话, 最多 33ms 之后
    * refresh 就会用"轴X 正在回零…"那条**状态**横幅把它盖掉 —— 那是设计如此)。 */
   hint(QStringLiteral("轴 %1 的 %2 已下发 (方式 %3, 速度 %4 pul/s)。按「停止」可立即中止。").arg(ax, act).arg(meth).arg(vel), false);
}

void ScanWindow::onZeroHereClicked()
{
   if (m_ctl->running())
   {
      hint(QStringLiteral("扫描进行中, 零点不可重设。"), true);
      return;
   }

   /* 零点一动, 同一个显示坐标指的就不是同一个物理位置了 —— 世代由工作线程自己 +1, 界面在
    * refresh() 里从遥测同步 (只许往前)。这里不再手工推, 也不再把那个数报给操作员:
    * 它现在是异步跟上的, 说一个当场就过期的数不如不说 (§26 已经把世代从界面上拿掉了)。 */

   m_thr->postZeroHere(0);
   m_thr->postZeroHere(1);

   hint(QStringLiteral("当前位置已设为显示坐标 0 (区域中心), 断开重连与重启程序后仍沿用。"), false);
   m_canvas->update();
}

/* ---------------------------------------------------------------- 功率计 */

/* 「重试」—— 打开失败、或采集卡死时的**唯一出口**。它就是再走一遍 openMeter(), 没有第二条
 * 打开路径: 打开前那句 repaint、两道预检、失败原因落进 m_mtrWhy、成功之后把卡住的采集解开,
 * 这些只有那一处有。两条路各写一遍的话, 迟早一条改了另一条没改 */
void ScanWindow::onMtrRetryOpen()
{
   openMeter();
}

/* 设备信息回来了: 真机那三行填设备的选项表与当前选中项。
 * **灰不灰与露不露都不归这里管** —— 那是 refreshMeterPanel() 每拍算的 (空选项表也在那边判)。
 * 只在 infoChanged 时跑, 不放进 30Hz 的 refresh(): 那个频率下重填下拉框会跟操作员正在点的
 * 那一下抢, 而且每帧重建选项是白烧 CPU。
 *
 * 它同时是"改配置这一段结束了"的**一条**回话路 (另一条是 configFailed): 工作线程每次
 * 停流 → 改 → 重开流 走完都会发一次 infoChanged, 不管改没改成功 */
void ScanWindow::onMeterInfoChanged()
{
   m_cfgBusy = false;

   /* 这一趟回话如果是"加波长"等的那一次, 报一句 —— 值取自**写进去的那个数**而不是列表里
    * 那一项的设备原文 (设备可能回 "532nm" 也可能回别的写法, 而操作员刚敲的是这个数) */
   if (m_wlAddNm >= 0)
   {
      hint(QStringLiteral("已加入波长 %1 nm 并选中。").arg(m_wlAddNm), false);
      m_wlAddNm = -1;
   }

   if (m_cbWl == nullptr)
      return;                    /* 还没建出来 (构造期不会有 infoChanged, 这里只是兜底) */

   const OphirInfo i = m_ophir->info();

   /* ---- 「设备」那一行 ----
    * 每一项的**字**是「探头 (s/n: …) · 表头 (s/n: …)」(见 ophirmeter.h 的 deviceLabel), 而
    * **认设备一律用它挂的 data (序列号)**: 字给人看, 序列号才是判据 —— itemText 那一栏随时
    * 可能从"光秃秃的序列号"变成带型号的那一句 (工作线程探过之后)。
    *
    * 只在**项目真的变了**时重填: 每来一次 infoChanged 就 clear + addItems 的话, 会跟操作员
    * 正在点的那一下抢 (下拉框弹开着被清空, 点中的是别的项)。比的是**字**不是序列号 ——
    * 序列号没变而字变详细了 (探回来了), 也得重填。
    *
    * 这一趟**在打开失败时也会跑到** (failOpen 也发 infoChanged): 列表是枚举的结果, 与打开
    * 成没成功无关 —— 正是"这台打不开, 换一台"要靠的那一份。
    * 重填期间挡掉信号: currentIndexChanged 在这一行等于"操作员换了设备", 不是"设备信息更新" */
   if (m_cbMtrDev != nullptr)
   {
      /* 与 device_serials 一一对应; 还没读过的那几台是空 -> 退回显示序列号 */
      QStringList labels = i.device_labels;
      labels.resize(i.device_serials.size());
      for (int k = 0; k < labels.size(); k++)
         if (labels.at(k).isEmpty())
            labels[k] = i.device_serials.at(k);

      QStringList have;
      for (int k = 0; k < m_cbMtrDev->count(); k++)
         have << m_cbMtrDev->itemText(k);

      if (have != labels)
      {
         QSignalBlocker blocker(m_cbMtrDev);
         m_cbMtrDev->clear();
         for (int k = 0; k < labels.size(); k++)
            m_cbMtrDev->addItem(labels.at(k), i.device_serials.at(k));

         /* 选中现在开着的这一台 (没有就退到第一台) */
         const int k = m_cbMtrDev->findData(i.device_serial);
         if (k >= 0)
            m_cbMtrDev->setCurrentIndex(k);
      }
   }

   /* **只剩诊断那两行** (2026-09-28 §37.10)。原来这里第一行是设备的身份 ——
    * 「<表头> / <探头>   序列号 <探头> (表头 <表头>)」—— 而上面那个「设备」下拉里每一项写的
    * 就是表头名、探头名与两个序列号 (deviceLabel, §37.9): 同一件事在相隔两行的地方说两遍,
    * 而这一行还占着一整行的高度。留下的两行里:
    *   ROM 版本 / 探头类型 —— 设备报的事实, 屏幕上别处没有;
    *   对象 / 驱动版本 --- 驱动层给的两个版本号 (getVersion / getDriverVersion), 取不到就不写。
    * 两样都空 (设备没读回来) 时整行**藏起来**, 不留一个空行 */
   QString dev;
   if (i.valid)
      dev = QStringLiteral("ROM %1   探头类型 %2").arg(i.rom_version, i.sensor_type);

   QStringList vers;
   if (!i.com_version.isEmpty())
      vers << QStringLiteral("对象 %1").arg(i.com_version);
   if (!i.driver_version.isEmpty())
      vers << QStringLiteral("驱动 %1").arg(i.driver_version);
   if (!vers.isEmpty())
   {
      if (!dev.isEmpty())
         dev += QLatin1Char('\n');
      dev += QStringLiteral("版本: ") + vers.join(QStringLiteral("   "));
   }

   m_lDevInfo->setText(dev);
   /* 先比再写 (30 Hz 那条路): 空 <-> 非空的转换才动可见性 */
   if (m_lDevInfo->isHidden() != dev.isEmpty())
      m_lDevInfo->setVisible(!dev.isEmpty());

   /* 填的时候挡掉信号, 否则每 addItem 一次都会被当成操作员改配置 (一连串 stop/set/start) */
   m_meterCfgQuiet = true;

   auto fill = [&](QComboBox *cb, const QStringList &opts, int cur) {
      cb->clear();
      cb->addItems(opts);
      if (cur >= 0 && cur < cb->count())
         cb->setCurrentIndex(cur);
      /* 探头没有这一项 (手册: options 为空 / index 为 -1) 是正常的 -> refreshMeterPanel
       * 那边看到空表就不会放开这个框 */
   };
   fill(m_cbWl,       i.wavelengths, i.wl_index);
   fill(m_cbRange,    i.ranges,      i.range_index);
   fill(m_cbMeasMode, i.modes,       i.mode_index);
   fill(m_cbFilter,   i.filters,     i.filter_index);

   m_meterCfgQuiet = false;
}

/* 设备自己报了滤片状态变化 (工作线程重读 GetFilter 之后发)。**只重填 Filter 那一格** ——
 * 这是它与 onMeterInfoChanged 的全部区别: 别的事项 (设备下拉、波长/量程/模式、m_cfgBusy)
 * 一个都不许动。理由见 ophirmeter.h 的 filterChanged: 这个信号不是"改配置结束"的回话。
 *
 * 与 onMeterInfoChanged 一样挡着信号填 (不挡的话每次 addItem 都会被当成操作员改配置,
 * 于是往设备回写一次 —— 而这一次正是设备刚告诉我们的那个状态, 白跑一趟停流重开)。 */
void ScanWindow::onMtrFilterChanged()
{
   if (m_cbFilter == nullptr || m_ophir == nullptr)
      return;

   const OphirInfo i = m_ophir->info();

   /* 先比再填 (与 onMeterInfoChanged 里重建设备下拉那份写法同一条): 选项表与选中项都没变
    * 就一个字节都不动 —— 每来一次都把框 clear 掉, 会跟操作员正在点的那一下抢 */
   QStringList have;
   for (int k = 0; k < m_cbFilter->count(); k++)
      have << m_cbFilter->itemText(k);

   if (have == i.filters && m_cbFilter->currentIndex() == i.filter_index)
      return;

   m_meterCfgQuiet = true;
   m_cbFilter->clear();
   m_cbFilter->addItems(i.filters);
   if (i.filter_index >= 0 && i.filter_index < m_cbFilter->count())
      m_cbFilter->setCurrentIndex(i.filter_index);
   m_meterCfgQuiet = false;
}

/* 操作员改了波长/量程/模式。异步 —— 工作线程收到后是 停流 → 改 → 重新开流, 改完再发一次
 * infoChanged 回来 (见 ophirmeter.h), 这里不阻塞等结果。
 *
 * **这一段期间采集必须让位** (setHold): 那三项是"改配置方法不能在 streaming 时调"的手册要求,
 * 而工作线程自己会停流再重开。不让位的话, 那个窗口里飞出去的请求会撞在一次配置改写上,
 * 得到一个 ok=false 的样本和一条红横幅 —— 不是错数, 但是白挨一次。
 *
 * m_cfgBusy 是"这一段还没完"的旗标, 由 infoChanged 或 configFailed 关掉 (两条路都是
 * 工作线程走完了才发)。**工作线程自己死了就两条都到不了** —— 那时采集会一直停着、界面上
 * "采集中"的字还在而数不涨。这个缺口是已知的, 出路是「重试」(它会把 m_mlog 停掉重启) */
void ScanWindow::onMeterCfgChanged()
{
   if (m_meterCfgQuiet || m_meter != m_ophir || !m_ophir->isOpen())
      return;
   if (m_ctl->running())
      return;                 /* 扫描中那三个框本来就是灰的, 这是兜底 */

   m_cfgBusy = true;
   if (m_mlog != nullptr)
      m_mlog->setHold(true);

   m_ophir->setWavelengthIndex(m_cbWl->currentIndex());
   m_ophir->setRangeIndex(m_cbRange->currentIndex());
   m_ophir->setModeIndex(m_cbMeasMode->currentIndex());
   m_ophir->setFilterIndex(m_cbFilter->currentIndex());
}

/* 操作员在下拉里换了**另一台表头**。与上面那一条的区别是"换的是哪一台仪器"而不是"改它的
 * 一项配置", 所以: 停采集 → 把旧的那只还回去 (表头独占) → 清缓冲 → 按新序列号打开。
 *
 * **切设备会无声地清掉缓冲** —— 曲线与统计回到空, 已写进 CSV 的一个字节不动 (与「清空」
 * 同一个口径)。不这么做的话, 两台探头的读数会画成同一条曲线、混进同一段统计里 */
void ScanWindow::onMtrDeviceChanged(int idx)
{
   if (m_cbMtrDev == nullptr || m_ophir == nullptr || m_meter != m_ophir)
      return;
   if (m_mtrOpening || m_ctl->running())
      return;                    /* 扫描中那个框本来就是灰的, 这是兜底 (键盘也能到这儿) */

   m_contRangeApplied = false;   /* 换设备: 新设备的 AUTO 也要重新给默认固定档 */

   /* **序列号在 data 里, 不在字里** —— 字是「PD300R (s/n: …) · Juno (s/n: …)」那种给人看的
    * 说法 (见 ophirmeter.h 的 deviceLabel), 拿它去开设备是不行的 */
   const QString serial = m_cbMtrDev->itemData(idx).toString();
   if (serial.isEmpty())
      return;

   /* 已经开着的就是这一台: 什么都不做。重填列表时那句 findData 会把当前这台选上, 而
    * "再选一遍"不该把采集停一下、缓冲清掉 —— 那一下是白挨的 */
   if (m_ophir->isOpen() && serial == m_ophir->info().device_serial)
      return;

   m_ophir->setWantedSerial(serial);

   /* 先作废在飞的那个请求 (它是对旧那台说的), 再收线程把旧那台还回去 ——
    * OphirMeter::open() 对自己**已经开着**的情形直接返回 true, 不 close 就是白换一台 */
   if (m_mlog != nullptr)
      m_mlog->stop();
   m_ophir->close();
   if (m_mlog != nullptr)
      m_mlog->clear();

   openMeter();
}

/* 「添加」: 把旋钮上那个波长写进设备并选中。
 *
 * 与那三个下拉框走**同一套协议** (m_cfgBusy + setHold → 等 infoChanged / configFailed):
 * 工作线程收到后是 停流 → 写 → 读回核对 → 重开流, 一句话不多。两处都置 m_wlAddNm: 成功那
 * 条路要在 infoChanged 里报一句"已加入", 而那条回话与"改了波长"共用 —— 不记着是这一件事的
 * 话, 每次改配置成功都会冒出一句"已加入波长" */
void ScanWindow::onMtrAddWavelength()
{
   if (m_sbWlAdd == nullptr || m_ophir == nullptr || m_meter != m_ophir)
      return;
   if (!m_ophir->isOpen() || m_ctl->running() || m_cfgBusy)
      return;                    /* 同上: 那个按钮本来就是灰的, 这是兜底 */

   m_cfgBusy  = true;
   m_wlAddNm  = m_sbWlAdd->value();
   if (m_mlog != nullptr)
      m_mlog->setHold(true);

   m_ophir->addCustomWavelength(m_wlAddNm);
}

/* ---------------------------------------------------------------- 采集与记录 */

/* 记录那**一个**按钮 (2026-09-28 用户原话: "开始记录和停止记录共用一个按钮")。按下去之前先看
 * 现在在不在写文件: 写着就停, 没写就开 —— 两个动作都**只管文件**。
 *
 * 「开」这一支: 按下去之前曲线就在长, 按下去之后还是那样长, 区别只在于有没有一个 CSV 在落盘
 * (2026-09-28 用户原话: "开始只是开始记录")。所以这里既不 start() 也不 stop() 采集: 采集是
 * "源开着就该在采"的每拍不变量, 唯一写点在 refresh()。反过来说, 这个分支只在**采集已经在跑**
 * 的前提下动文件 —— 采集没跑 (功率计没打开) 时开一个文件, 得到的是一份只有表头的东西。
 *
 * 「停」这一支: **采集与曲线照旧** (2026-09-28 用户原话: "只停记录"), 所以这里不调
 * m_mlog->stop(): 那个会连采集一起停, 而下一拍 refresh() 又把它拉起来 —— 白闪一次, 还可能
 * 丢掉一个正在飞的请求。
 *
 * **判据是 `recording()`, 不是按钮上那两个字**: 字由 refreshMeterPanel() 每拍重算, 这条路上
 * 只认 MeterLog 自己的状态 (灰按钮与键盘都能到这儿) */
void ScanWindow::onMtrRecordToggled()
{
   if (m_mlog == nullptr)
      return;

   if (m_mlog->recording())
   {
      const int n = m_mlog->written();
      m_mlog->endRecord();

      hint(QStringLiteral("已停止记录 (本次写入 %1 行)。").arg(n), false);
      refresh();
      return;
   }

   if (m_meter == nullptr || !m_meter->isOpen())
   {
      hint(QStringLiteral("功率计未打开, 无法开始记录。"), true);
      return;
   }

   /* 这里原来还有一道兜底: "扫描进行中开不了这份文件 (那些点写在扫描那份 CSV 里, 这一份只会
    * 得到一个空表头)"。**2026-09-29 §41.4 撤掉** —— 那句话的前提是"跟随的点不进这份 CSV",
    * 而跟随那条路已经没了: 扫描期间这条流照旧在采, 记下来的是真数。
    * 撤掉还有一层理由: 记录这一族是**藏着**的 (入口不见, 代码一个字节没删, §41.1), 恢复显示
    * 只该是"删掉那两句 setVisible(false)"; 留一道前提已不成立的闸, 恢复那天就会挡下一件
    * 本来能做、而且没有理由不做的事 */

   applyMtrCsvDefaultName();

   /* 文件头上那几行 `#` (仪器/探头/波长/量程/模式/单位/间隔/平均次数) —— 在开文件**之前**
    * 推过去, 因为新文件的表头是 beginRecord 里一次写完的 */
   pushMeterMeta();

   QString err;
   if (!m_mlog->beginRecord(m_edMtrCsv->text().trimmed(), &err))
   {
      hint(QStringLiteral("CSV 打开失败: ") + err, true);
      return;
   }

   hint(QStringLiteral("开始记录: 写入 %1。").arg(shortPath(m_mlog->recordPath())), false);
   refresh();
}

void ScanWindow::onMtrClearClicked()
{
   if (m_mlog == nullptr)
      return;

   /* 清空只是把**眼前这一段**丢掉, 已经写进 CSV 的那些不动 —— 文件是追加的。
    * 要说清楚, 否则会以为把文件也清了 */
   m_mlog->clear();
   refresh();
}

void ScanWindow::onMtrIntervalChanged(int ms)
{
   if (m_mlog == nullptr)
      return;

   /* setInterval 不打断在飞的那一个请求, 只把"下一次"按新值重排 (见 meterlog.h) */
   m_mlog->setInterval(ms);

   /* 它现在**也是扫描的节奏** (§41.3): 推一遍参数, 下一个点的读期限与「预计全程」就按新值
    * 算。手上那个点不动 —— 它的预算在 beginReading 那一刻已经定了 (与"改间隔不打断在飞的
    * 请求"同一条口径)。扫描没在跑时这一句也是对的: 参数区照旧跟着走 */
   pushParams();
}

void ScanWindow::onMtrWindowChanged(int min)
{
   if (m_mlog == nullptr)
      return;

   /* setWindowMinutes 自己夹到量程内, 并在值真变了时**当场**裁一次 (不等下一笔) —— 曲线与
    * 统计当帧就跟着缩 */
   m_mlog->setWindowMinutes(min);
}

/* 把"这几行是哪个仪器什么配置采的"推给连续读数器, 它建文件时写进去 (meterlog.h 的 setMeta)。
 * 调用的两个时机: 开始记录、导出 —— 都是"马上要写文件了"。做在这里而不是每拍推一次:
 * 每拍都要拼一遍字符串, 而它只在写文件的那一刻有用。 */
void ScanWindow::pushMeterMeta()
{
   if (m_mlog == nullptr)
      return;

   QStringList lines = meterMetaLines(m_meter);
   /* 采样节奏也是数据的一部分: 间隔决定时间分辨率, 平均次数决定每个点的噪声 */
   lines << QStringLiteral("meter_interval_ms=%1").arg(m_edMtrInterval->value());
   lines << QStringLiteral("meter_avg=%1").arg(m_mlog->average());
   m_mlog->setMeta(lines);
}

void ScanWindow::onMtrBrowseCsv()
{
   const QString start = m_edMtrCsv->text().trimmed().isEmpty()
                            ? outDirPath()
                            : QFileInfo(m_edMtrCsv->text().trimmed()).absolutePath();

   const QString f = QFileDialog::getSaveFileName(
      this, QStringLiteral("连续读数输出文件"),
      QDir(start).filePath(QStringLiteral("meter_%1.csv")
                              .arg(QDateTime::currentDateTime().toString(
                                 QStringLiteral("yyyyMMdd_HHmmss")))),
      QStringLiteral("CSV (*.csv);;所有文件 (*)"));
   if (f.isEmpty())
      return;

   m_edMtrCsv->setText(QDir::toNativeSeparators(f));
}

/* 文件名留空就按时间戳起一个, 落在扫描那份输出同一个目录里 */
void ScanWindow::applyMtrCsvDefaultName()
{
   if (!m_edMtrCsv->text().trimmed().isEmpty())
      return;

   ensureOutDir();   /* 同 applyCsvDefaultName: 与扫描那份落在同一个目录里 */
   const QString name = QStringLiteral("meter_%1.csv")
                           .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss")));
   m_edMtrCsv->setText(QDir::toNativeSeparators(
      QDir(outDirPath()).filePath(name)));
}

void ScanWindow::onMtrExportClicked()
{
   if (m_mlog == nullptr || m_mlog->count() == 0)
   {
      hint(QStringLiteral("无数据点"), false);
      return;
   }

   const QString f = QFileDialog::getSaveFileName(
      this, QStringLiteral("导出当前缓冲"), m_edMtrCsv->text().trimmed(),
      QStringLiteral("CSV (*.csv);;所有文件 (*)"));
   if (f.isEmpty())
      return;

   /* 导出的也是**一个完整的文件**, 头几行照写 (这份是新文件, 每次都要写) */
   pushMeterMeta();

   QString err;
   if (!m_mlog->saveBuffer(f, &err))
   {
      hint(QStringLiteral("导出失败: ") + err, true);
      return;
   }

   hint(QStringLiteral("已导出 %1 个点至 %2。")
           .arg(m_mlog->count()).arg(shortPath(f)), false);
}

/* ---------------------------------------------------------------- 扫描 */

void ScanWindow::onStartClicked()
{
   if (m_ctl->running())
      return;

   /* 连续行进: 如果刚从别的走法切过来、refresh 还没来得及跑, 这里补一次默认量程。
    * 它可能把配置改成"正在切"—— 下面那道闸会挡住这一按。 */
   maybeApplyContinuousRange();

   /* 功率计正在改配置 (换量程/波长/模式) 时不能起扫: 那一段时间流是停着的,
    * 第一个点的采样会等空。 */
   if (m_cfgBusy)
   {
      hint(QStringLiteral("正在切换功率计配置, 请稍候。"), false);
      return;
   }

   /* 这里原来有一道 !m_readPending 的闸, 写着"「读一次」在飞时不能起扫"。2026-09-28 那个
    * 按钮删了, 隐患从根上没了。
    *
    * 2026-09-29 §41.3 之后**连"两个请求发起方"都不成立了**: 功率计上发请求的只剩 MeterLog
    * 一个, 扫描是它的消费者 (feedMeterSample)。所以起扫不需要向谁要那支话筒 —— 上面这段
    * 注记留着是为了说明"这道闸为什么没了两次" */

   applyCsvDefaultName();

   const QString path = m_edCsv->text().trimmed();
   if (path.isEmpty())
   {
      hint(QStringLiteral("请先指定 CSV 输出文件。"), false);
      return;
   }

   /* 不弹确认框 —— 这一趟的范围在按之前就全在眼前了 (参数栏填的数、扫描栏那两行、
    * 旁边的「开不了」红字)。这里只留一句"出发了": 点数、时长、写到哪个文件。
    * **区域 / 点数 / 速度一个都不念** (2026-09-30, §49.11): 参数栏就在旁边, 而横幅压在
    * 画布顶上, 每多念一项就多折一行。 */

   /* 2026-09-29 §41.3: 这里原来有一句 setHold(true) —— "扫描起来就让连续读数让位"。
    * **它撤掉了**: 不是让位, 从今往后扫描就是**消费这条流**。扫描期间连续读数照旧采 (曲线
    * 一直在长), 一个点的值取的就是该点读取期间到齐的那些采样的平均。
    * 于是"两个发起方抢那支话筒"这件事整个不存在了 —— 发请求的只剩 MeterLog 一个。
    * 下面 refresh() 里那句 setHold 照旧, 它管的只剩"改设备配置"那一件事。 */

   QString err;
   if (!m_ctl->start(path, &err))
   {
      hint(QStringLiteral("启动失败: ") + err, true);
      return;
   }

   /* 这里原来有一段"非真机才把源重开一遍"—— 脚本源要靠 close/open 把游标拨回第一个数。
    * 源只剩真机之后没有游标要复位 (真机取数按设备时间戳走水位线), 整块删掉;
    * 真机更不能这么做: 那次 close/open 要收线程 → 枚举 USB → 开设备 → 读探头 → 重新开流,
    * 几百毫秒起步, 而且会白冻一次界面 */

   /* 出发那一句必须在 m_ctl->start 之后: 它念的是控制器真建出来的网格 (totalPoints)。
    * 「随机 (可重复)」那一轮没有终点, 所以不念"预计多久" —— 念了就是一句假话 */
   if (m_ctl->endless())
      hint(QStringLiteral("扫描开始: %1 点 (可重复), 写入 %2。")
              .arg(m_ctl->totalPoints())
              .arg(shortPath(path)), false);
   else
      hint(QStringLiteral("扫描开始: %1 点, 预计 %2, 写入 %3。")
              .arg(m_ctl->totalPoints())
              .arg(fmtDur(m_ctl->estimateTotalMs()))
              .arg(shortPath(path)), false);

   m_bannerTimer->stop();    /* 这一句别自己消失: 它说清的是"现在在跑什么" */
   refresh();
}

void ScanWindow::onOpenCsvClicked()
{
   if (m_ctl->running())
      return;

   const QString start = m_last_dir.isEmpty()
                            ? outDirPath()
                            : m_last_dir;

   /* 「未完成」三个字去掉了 (2026-09-30, §49.3): 采完的 CSV 现在也打得开 —— 打开来看、
    * 挑几格重测是它与"补点"并列的第二条用途 */
   const QString f = QFileDialog::getOpenFileName(
      this, QStringLiteral("打开扫描 CSV"), start,
      QStringLiteral("CSV (*.csv);;所有文件 (*)"));
   if (f.isEmpty())
      return;

   m_last_dir = QFileInfo(f).absolutePath();
   const QString old_path = m_edCsv->text();   /* 退回时与那几个几何控件同进退, 见下面 restore */
   m_edCsv->setText(QDir::toNativeSeparators(f));

   /* ---- 先把参数栏对齐到这份 CSV 的几何 (2026-09-29, docs/scan_sweep.md §44) -------------
    * 续扫要求几何逐项一致, 而"一致"只有一种做法: CSV 里那些 (ix,iy) 只在那份文件的几何下
    * 才指向那些位置。从前是**拒绝**并让人回参数栏手抄那几个数 (区域 X/Y、点数 X/Y、每 mm
    * 脉冲数), 现在是直接抄过去。
    *
    * 下推走的就是控件自己的 valueChanged (与「恢复默认」同一条路), 于是参数栏那套"改了没
    * 保存"的语义自动到位: 标题出现「● 未保存」、[保存]/[取消] 亮起来, 按「取消」= 退回
    * 对齐之前那份值。**不需要为这件事新加任何控件。**
    *
    * 判据在 scanplan.cpp 的 csvAlignParams 里 (纯函数, 自检钉得住): 表头缺几何 / 值超出
    * 面板可设范围 / 那份几何过不了 validate() —— 三种都**拒绝且一个数都不动**。 */
   std::string text;
   {
      QString rerr;
      if (!readCsvText(f, &text, &rerr))
      {
         m_edCsv->setText(old_path);
         hint(QStringLiteral("无法打开: ") + rerr, true, kBannerOpenMs);
         return;
      }
   }

   Params cand = currentParams();     /* 那四项之外取的就是面板当下的值, 对齐不该动它们 */
   const std::string aerr = csvAlignParams(text, cand, &cand);
   if (!aerr.empty())
   {
      m_edCsv->setText(old_path);
      hint(QString::fromStdString(aerr), true, kBannerOpenMs);
      return;
   }

   /* 五项几何 (2026-10-27): 区域 X、区域 Y、点数 X、点数 Y、每 mm 脉冲数 —— 点数与区域是
    * **两种类型** (int / double), 所以用一个小结构, 不塞进一个 double 数组里碰运气 */
   struct GeomSnap
   {
      double area_x = 0.0, area_y = 0.0, ppu = 0.0;
      int    nx = 0, ny = 0;
   };
   const GeomSnap old{ m_edAreaX->value(), m_edAreaY->value(), m_edPpu->value(),
                       m_sbNx->value(),     m_sbNy->value() };
   const bool changed = (old.area_x != cand.area_x_unit) || (old.area_y != cand.area_y_unit)
                     || (old.nx     != cand.nx)          || (old.ny     != cand.ny)
                     || (old.ppu    != cand.pulses_per_unit);

   if (changed)
   {
      m_edAreaX->setValue(cand.area_x_unit);
      m_edAreaY->setValue(cand.area_y_unit);
      m_sbNx   ->setValue(cand.nx);
      m_sbNy   ->setValue(cand.ny);
      m_edPpu  ->setValue(cand.pulses_per_unit);
   }

   /* 退回去的那一手: 打开最终没成时把这五个控件退回原样 (也就退回了控制器与量程)。
    * 「要么整件事成了, 要么屏幕回到按之前那样」—— 限位闸拦下 / 写不进文件都跟参数无关,
    * 让面板留着一份"为这趟改过而结果没跑"的几何只会让人看不懂。
    * (退回之后「● 未保存」那个标记也跟着回到按之前的样子 —— 基线比对是幂等的)
    *
    * **路径框一起退** (2026-09-30, §49.5): 它是 beginNew 的 Truncate 目标 (scanlog.cpp:32),
    * 打开失败却把它留在那份"没打开成"的文件上, 再按「开始扫描」就是静默清空一份**别人写的**
    * 文件 —— 而屏幕上唯一能看出来的是这句 8 秒自灭的横幅。从前它退几个几何控件、不退路径,
    * 这个不对称本身就是错的 */
   auto restore = [this, old, old_path]()
   {
      m_edAreaX->setValue(old.area_x);
      m_edAreaY->setValue(old.area_y);
      m_sbNx   ->setValue(old.nx);
      m_sbNy   ->setValue(old.ny);
      m_edPpu  ->setValue(old.ppu);
      m_edCsv  ->setText(old_path);
   };

   /* 打开态下按「打开 CSV」= **换一份** (2026-09-30, §49.9)。失败时的退法比"未打开"那条路
    * 多一步, 而且非有不可:
    *   上面那句对齐 (把几个几何控件推到新文件那套值上) 走的是控件自己的 valueChanged,
    *   控制器那边收到 setParams 之后 rebuildPlan() 一看几何变了就把**点列与三个结果数组
    *   一起清掉** (那是它的本分)。所以手里这一份在"对齐"那一步就已经被清空了 ——
    *   只把几个控件退回去, 变不回来。要**把那份文件重新装一遍**。
    * 用 accept_zero_epoch_change=true: 那份文件的世代差操作员当初打开它时已经确认过一次,
    * 没有理由再问第二遍。装不回来 (刚被别的程序动过 / 删了) 就退回"未打开" —— 那也比一个
    * "写着已打开、画布空着、句柄关着"的撕裂态强。
    * 没碰过几何 (changed 为假) 时控制器那边一个字节都没动, 不用装。 */
   const bool    was_loaded = m_ctl->loaded();
   const QString held_path  = m_ctl->csvPath();   /* 打开态下它就是 m_log 手上那个文件 */

   /* 返回 true = 手里那一份还在 (要么本来就没有, 要么装回来了) */
   auto undoOpen = [&](bool was_changed) -> bool
   {
      if (was_changed)
         restore();
      else
         m_edCsv->setText(old_path);

      if (!was_loaded || !was_changed)
         return true;

      QString e, w;
      if (!held_path.isEmpty() && m_ctl->loadResume(held_path, true, &e, &w))
         return true;

      QString e2;
      m_ctl->newFile(&e2);
      return false;
   };

   /* 只有真变了才说这一句 —— 横幅就一个槽, 那几个数就在旁边的参数栏里 (横幅 1 句 / 40 字) */
   const QString aligned = changed ? QStringLiteral("已按 CSV 对齐扫描参数, ") : QString();

   /* 读入而已, **不开跑** (2026-09-29): 上半场已经在画布上, 要补的点也算好了,
    * 滑台一步没走 —— 开始补点是操作员按「继续」的事 (见 onResumeRunClicked)。
    * **采完的文件也装得进来** (2026-09-30): 那时 pendingPoints() == 0、「继续」是灰的,
    * 能做的是「重测选中点」 */
   QString err, why;
   if (m_ctl->loadResume(f, false, &err, &why))
   {
      m_banner->setVisible(false);
      hint(QStringLiteral("已打开: %1%2。").arg(aligned, shortPath(f)), false, kBannerOpenMs);
      refresh();
      return;
   }

   if (!err.isEmpty())
   {
      if (undoOpen(changed))
         hint(QStringLiteral("无法打开: ") + err, true, kBannerOpenMs);
      else
         hint(QStringLiteral("无法打开: ") + err
              + QStringLiteral("\n上一份也装不回来了, 请重新打开。"), true, kBannerOpenMs);
      return;
   }

   /* why 非空 = 只是"有个地方对不上, 要你知道", 不是错误: 零点世代不一致意味着中途重连过,
    * 下半场和上半场可能不在同一个物理位置上。
    * 不弹确认框: 直接按"允许世代差异"续下去, 把那句 why 留在红横幅上 (不自动消失的横幅
    * 比会被条件反射按掉的模态可靠), 觉得接得不对可随时「中止」, 已采的点都在 CSV 里。 */
   const QString mismatch = why;   /* loadResume 会把 why 重新写一遍, 先留住这一句 */

   err.clear();
   why.clear();
   if (!m_ctl->loadResume(f, true, &err, &why))
   {
      const QString msg = err.isEmpty() ? why : err;
      if (undoOpen(changed))
         hint(QStringLiteral("仍然无法打开: ") + msg, true, kBannerOpenMs);
      else
         hint(QStringLiteral("仍然无法打开: ") + msg
              + QStringLiteral("\n上一份也装不回来了, 请重新打开。"), true, kBannerOpenMs);
      return;
   }

   /* 世代差异单独说, 不与"打开成功"拼成一条 (2026-09-30, §49.11)。
    *
    * 上一版是 `已打开: %1%2\n%3` —— 两件事硬拼, 而 %3 那句控制器文案本身就有五行, 于是屏幕
    * 上是一条六行的红横幅, 把刚打开的那半场数据整个盖住。"打开了哪一份"由状态行
    * (「已打开 CSV (未启动)」/「…(此文件已采完)」) 与参数栏那个输出路径框说, 这一句只说
    * 该知道的那件事。 */
   hint(mismatch, true, kBannerOpenMs);
   refresh();
}

/* 「新建 CSV」: 回到"新建"模式 (2026-09-30, docs/scan_sweep.md §49.3)。
 *
 * 屏幕上它做三件事 —— 画布清空 / 几何解锁 ("打开态下间距大小改不动"这条解药就是它) /
 * 输出路径换成当前时刻的新时间戳名。前两件在这里, 第三件不在这里: 路径由 refresh() 里那个
 * 一次性标志 (takeStaleCsvName) 换, 四条来路 (新建 / 跑完 / 中止 / 放弃打开) 走同一条。
 *
 * 拒绝只有一种: 运行中。那句 err 由控制器给, 这里原样端上去 —— 界面上这个按钮那时候也
 * 是灰的, 这一道是"两处判据同一个算式"里靠后的那一道。 */
void ScanWindow::onNewCsvClicked()
{
   QString err;
   if (!m_ctl->newFile(&err))
   {
      hint(err, true);
      refresh();
      return;
   }

   m_banner->setVisible(false);   /* 上一轮那句红横幅说的是另一份文件, 跟着一起收掉 */
   hint(QStringLiteral("已新建一份 CSV。"), false);
   refresh();
}

void ScanWindow::onPauseClicked()
{
   m_ctl->pause();
   hint(QStringLiteral("已暂停, 保持力矩。"), false);
   refresh();
}

bool ScanWindow::ensureEnabledForResume()
{
   const BusTelem t = m_thr->telemetry();

   /* 有故障就不代按「使能」: 那一按本来就只会被驱动器拒 (故障位没清), 让 beginLoadedRun
    * → armRun 报它自己那一句 —— 它带轴号与 6041h bit3, 比这里编一句准 */
   if (t.fault)
      return true;

   bool any_off = false;
   for (int i = 0; i < t.naxis && i < 2; i++)
      if (!t.ax[i].enabled)
         any_off = true;

   if (!any_off)
      return true;

   m_resumeArm   = true;
   m_resumeArmMs = m_clock.elapsed();
   m_thr->postEnable();
   hint(QStringLiteral("正在使能, 使能后自动继续。"), false);
   refresh();
   return false;
}

void ScanWindow::onResumeRunClicked()
{
   /* 已经在等使能了: 这一按不作数 (refresh 那边会使能完再走一次这条路) */
   if (m_resumeArm)
      return;

   /* 三个来源 (2026-10-29 加第二个): 打开态 = 开始补点; 中止态 = 接着扫没采过的点;
    * 暂停态 = 接着跑完当前点。前两个都走 beginLoadedRun —— 它把几何 / 零点世代 / armRun
    * 的全部前提重查一遍, 与"打开一份 CSV 接着补"是同一条路 (见 stageResumeAfterAbort)。 */
   if (m_ctl->loaded() || m_ctl->state() == ScanController::State::Aborted)
   {
      const bool after_abort = (m_ctl->state() == ScanController::State::Aborted);

      /* 掉使能是最常见的一种自动中止 —— 而 armRun 的第一道闸就是"两轴都得使能"。
       * 先把使能补上 (异步), 使能回来之后 refresh() 会再走一次本函数。 */
      if (!ensureEnabledForResume())
         return;

      QString err;
      if (!m_ctl->beginLoadedRun(&err))
      {
         hint(err, true);      /* 留在原状态: 接好线 / 换一份 / 改回几何再按一次 */
         refresh();
         return;
      }

      /* 自动中止那条红横幅在接着扫之后就没有意义了 (它说的是"已中止") */
      m_banner->setVisible(false);
      hint(after_abort
              ? QStringLiteral("继续扫描: 剩 %1 点, 写入同一 CSV。").arg(m_ctl->pendingPoints())
              : QStringLiteral("开始补 %1 点。").arg(m_ctl->pendingPoints()),
           false);
   }
   else
   {
      m_ctl->resumeRun();
   }
   refresh();
}

void ScanWindow::onAbortClicked()
{
   /* 打开态那一支是"放弃这次打开": 一个点都没跑过, 所以那句话不能说"已采数据位于…"
    * (那份文件是**别人**采的, 这一趟一个字没写)。画布也一起清 —— 见 abortInternal */
   if (m_ctl->loaded())
   {
      m_ctl->abort(QStringLiteral("操作员放弃打开"));
      hint(QStringLiteral("已放弃这次打开。"), false);
      refresh();
      return;
   }

   m_ctl->abort(QStringLiteral("操作员中止"));
   hint(QStringLiteral("已中止。已采数据位于 %1。").arg(shortPath(m_ctl->csvPath())), false);
   refresh();
}

void ScanWindow::onRetestClicked()
{
   if (m_ctl->running())
      return;

   const int ix = m_canvas->selectedIx();
   const int iy = m_canvas->selectedIy();
   if (ix < 0 || iy < 0)
   {
      hint(QStringLiteral("请先在画布上用左键选中一个点。"), false);
      return;
   }

   QString err;
   if (!m_ctl->retest(ix, iy, &err))
   {
      hint(QStringLiteral("重测失败: ") + err, true);
      return;
   }

   m_banner->setVisible(false);
   hint(QStringLiteral("重测 (%1, %2), 将向同一 CSV 追加一行。").arg(ix).arg(iy), false);
   refresh();
}

/* ---------------------------------------------------------------- 刷新 */

/* 手动速度只在没在扫描的时候推: 扫描中的速度是 ScanController::start() 设的那一个, 这里
 * 再推就是中途改速度, 而状态机的「每点耗时」与「走到位超时」判据都建立在那个速度上。
 * 扫描结束/中止后 running 变假就自己推回去, 不需要谁记"该恢复了"。只在数值真不一样时才推。 */
void ScanWindow::pushManualSpeed(const BusTelem &t, bool running)
{
   if (!m_connected || running)
      return;

   const uint32_t v = (uint32_t)m_edManSpeed->value();
   for (int i = 0; i < t.naxis && i < EM_MAX_AXES; i++)
      if (t.ax[i].vel != v)
         m_thr->setSpeed(i, v);
}

/* 6061h 那条不再进界面 (2026-09-20 起「原点模式」框里只有速度与八个按钮): 它现在只在
 * 回零收尾那条控制台结论句里打 (见 EcatThread::doHome 的 note)。**遥测字段与工作线程
 * 那次读留着** —— 那条结论句就是它的消费者, 且它说的是"驱动器此刻按哪种模式解释 607Ah",
 * 是回零出问题时唯一能回看的证据。 */

/* 一根轴的五盏灯 + 状态栏那对。参数栏与状态栏都从这里出 (分开算就会两边说的不一样)。
 * 撞限位的判定只有一处定义: ecatcmd::limit_hit, 在 EcatThread::publish() 里算好,
 * 这里只读 a.limit_active。 */
void ScanWindow::refreshAxisSignals(const BusTelem &t)
{
   for (int i = 0; i < 2; i++)
   {
      const AxisTelem &a = t.ax[i];

      /* 正在**这一根**上找限位 (方式 17/18)。**这一位会让下面那条红横幅闭嘴** —— 找限位就是
       * 要去撞那个开关, 限位信号置起是这一趟的**目的**而不是出了事; 而且那条红横幅与"正在找
       * 限位"那条状态横幅争同一个 m_banner, 争赢的结果是唯一一句"按「停止」可立即中止"被顶掉。
       *
       * 判据落在**这一根**上 (a.homing / a.homing_method), 不是整个会话: 两轴并行时 X 在找
       * 原点、Y 在找限位是常态, 用会话级的量会让 X 那条红横幅也被压掉。 */
      const bool finding_limit = a.homing && ecatcmd::home_method_is_limit(a.homing_method);

      /* "不知道"的判据跟状态机完全一致 (ScanController 自动中止那一段用的就是
       * !valid || !mirror_ok): 判得比状态机宽的话, 会出现灯说"正常"而程序已经因为
       * 丢了过程数据帧中止了的不一致 */
      const bool known = m_connected && a.valid && a.mirror_ok;
      const bool lim   = known && a.limit_active;

      /* ---- 「轴信号」那两盏: 只有一个"亮成什么样", 没有字 ----
       * 想知道灯亮说的是什么, 挂在灯上的 tooltip 里写着 (kTip + kLampRule),
       * 以及表头上那一列的名字 */
      setSignalCell(m_axGrid, i, AX_ENABLED, known, a.enabled, Lamp::Ok);
      /* 「故障」用 ecatcmd::axis_alarm 而不是 a.fault: 它 = bit3 **或** 603Fh 读到非 0 的码。
       * 通讯报警 (0xFF06) 不保证把 bit3 立起来, 只看 bit3 就会出现"驱动器报警了而故障灯不亮" ——
       * 那正是这一轮要修的那件事。**只是显示放宽**: 「故障复位」挑哪根轴仍按 bit3
       * (ecatcmd::axis_needs_reset), 那条路会真的写 6040h = 0x0000 卸力 */
      setSignalCell(m_axGrid, i, AX_FAULT, known,
                    ecatcmd::axis_alarm(a.fault, a.fault_code), Lamp::Bad);
      /* 「通讯」是**上位机自己看到的**帧够不够 (t.comm_bad 是总线级, 两根轴同一件事)。
       * 判据刻意**不用上面那个 known**: 帧不够到一定程度 mirror_ok 就降 0, 用 known 的话
       * 这盏灯会在事情变糟的那一刻从红变成灰 —— 恰好相反。这里只要求"连着且有这根轴",
       * 而 comm_bad 本身就是"我们知道出事了" */
      const bool live = m_connected && a.valid;
      setSignalCell(m_axGrid, i, AX_COMM, live, t.comm_bad, Lamp::Bad);

      /* ---- 「限位开关」那三盏: 三个开关本身压着没有 (60FDh) ----
       * known 要再与 a.dig_known: 少了它, 读不到 60FDh 时那三位是 0, 界面会显示"三个都没
       * 压住" —— 一个看起来完全正常的结论。原点用 Ok (绿亮 = 正在压着, 位置信息), 正负限位
       * 用 Bad; 绿色在这里不是"没事", 灯亮一律表示这件事正在发生。 */
      const bool dk = known && a.dig_known;
      setSignalCell(m_limGrid, i, LIM_HOME, dk, a.dig_home, Lamp::Ok);
      setSignalCell(m_limGrid, i, LIM_POS, dk, a.dig_pos, Lamp::Bad);
      setSignalCell(m_limGrid, i, LIM_NEG, dk, a.dig_neg, Lamp::Bad);

      /* ---- 状态栏那一对: 用的是上面同一个 lim ---- */
      QLabel *lb   = (i == 0) ? m_lLimX : m_lLimY;
      QLabel *lamp = (i == 0) ? m_lampX : m_lampY;
      const QString ax = QStringLiteral("限位%1").arg(i == 0 ? 'X' : 'Y');

      if (!known)
      {
         lb->setText(ax + QStringLiteral(" --"));
         lb->setStyleSheet(QStringLiteral("color:#5a6270; padding:2px 6px;"));
         paintLamp(lamp, Lamp::Unknown);
         m_limShown[i] = false;      /* 不知道了就重新上膛: 再知道时该说的话还得说一遍 */

         /* 断线/丢帧也是"这一位现在怎么样我们不知道了": 挂着的横幅同理该走,
          * 否则界面会在没有任何数据时继续断言"正压着" */
         if (!m_limBanner[i].isEmpty() && m_banner->isVisible()
             && m_banner->text() == m_limBanner[i])
         {
            m_banner->setVisible(false);
            m_bannerTimer->stop();
         }
         m_limBanner[i] = QString();
         continue;
      }

      if (lim)
      {
         /* 「有效」而不是「撞上」—— 这一位是 CiA402 的 internal limit active,
          * 不等于"物理上已经撞到限位开关"。这一格短, 只能放驱动器自己那句话 */
         lb->setText(ax + QStringLiteral(" 有效"));
         lb->setStyleSheet(QStringLiteral(
            "background:#5a1f1f; color:#ffb3b3; padding:2px 6px;"
            "border-radius:3px; font-weight:bold;"));
         paintLamp(lamp, Lamp::Bad);
      }
      else
      {
         lb->setText(ax + QStringLiteral(" 正常"));
         lb->setStyleSheet(QStringLiteral("color:#7b8391; padding:2px 6px;"));
         paintLamp(lamp, Lamp::Off);   /* 灭, 不是绿 —— 见 paintLamp 上面那段 */
      }

      /* 上升沿弹一次横幅, 与上面故障那条同一个理由: 30Hz 每帧都设一遍会把重绘刷爆。
       * 扫描中 bit11 置起会走自动中止 (那条有模态框), 这一条管的是**平时手动走的时候** */
      if (lim && !m_limShown[i])
      {
         m_limShown[i] = true;

         /* 顺带把当时的 60FDh 打到 stdout: 30Hz 的面板灯会一闪而过, 而 stdout 留证据。
          *   bit11 置起而三位全 0   -> 两个视图不一致 (多半 2310h~2312h 功能码没配对);
          *   bit11 置起而只有原点位 -> 若原点也让 bit11 置起, 扫描经过原点就会误中止;
          *   bit11 置起而正/负限位位 -> 自洽: 那一路限位信号确实有效。
          * 说的都是信号不是"撞上了" (手册: 该位是电平不是闩锁)。这里不改判定。 */
         if (a.dig_known)
            std::printf("[scan] 轴%d 限位判据置起: 反转=%d  sw=0x%04X  60FDh 位: "
                        "原点 (bit2)=%d 正限位 (bit1)=%d 负限位 (bit0)=%d\n",
                        i, t.di_invert ? 1 : 0, (unsigned)a.sw, a.dig_home ? 1 : 0,
                        a.dig_pos ? 1 : 0, a.dig_neg ? 1 : 0);
         else
            std::printf("[scan] 轴%d 限位判据置起: 反转=%d  sw=0x%04X  "
                        "60FDh 不在生效映射里 (三个开关的状态无从得知)\n",
                        i, t.di_invert ? 1 : 0, (unsigned)a.sw);
         std::fflush(stdout);

         /* ★ 找限位期间**只压横幅**, 上面那行 stdout 证据与限位灯/状态栏那格照旧 ——
          * 它们说的是"这个信号此刻有效", 是事实; "这是个故障"才是这里不让说的话。
          * m_limShown[i] 上面已经置 true 了, 所以这一趟不会反复重算;
          * m_limBanner[i] 刻意**不写** —— 下面那个清理分支是按"这一位掉下去"清的,
          * 掉下去时 m_limShown 归 false, 于是找完限位之后压着限位启扫, 该响的还是响。 */
         if (finding_limit)
            continue;

         /* 「是什么状态」与「接下来查哪儿」两句都从 ecatcmd 里取 —— 那里是唯一一处定义,
          * 拒绝启扫与自动中止用的也是同一对函数。
          * 开场白: 反转开着时判据不看 bit11 (见 limit_hit_headline), 所以它不能再写
          * "bit11 置起" —— 那会让人去查一个决定不了任何事的位。上面那行 printf 同理,
          * 记下反转状态, 否则同一行日志在两种配置下看着一模一样。 */
         const QString ev = QString::fromUtf8(
            ecatcmd::limit_switch_text(a.dig_known, a.dig_pos, a.dig_neg, t.di_invert));
         const QString act = QString::fromUtf8(
            ecatcmd::limit_hit_advice(a.dig_known, a.dig_pos, a.dig_neg, a.dig_home,
                                      t.di_invert));

         const QString banner =
            QStringLiteral("%1。\n%2\n%3")
               .arg(QString::fromUtf8(ecatcmd::limit_hit_headline(t.di_invert)).arg(i),
                    ev, act);

         hint(banner, true);
         m_limBanner[i] = banner;
      }
      else if (!lim)
      {
         m_limShown[i] = false;

         /* 这一位掉了, 横幅就该跟着走: hint(s,true) 不自动消失, 而"触发"是个状态,
          * 早松开了还留着这句, 操作员会去处理一个不存在的问题。
          * 只清还是我们自己那条 (比对原文), 中止之类的消息换掉的那些不能动。 */
         if (!m_limBanner[i].isEmpty() && m_banner->isVisible()
             && m_banner->text() == m_limBanner[i])
         {
            m_banner->setVisible(false);
            m_bannerTimer->stop();
         }
         m_limBanner[i] = QString();
      }
   }

   /* ---- 「通讯」那条红横幅 (总线级, 在轴的循环之外) ----
    * 照限位那条现成的"持续状态"范式: 上升沿弹一次 (hint 的 fault 那一支会
    * m_bannerTimer->stop(), 也就是**不自动消失**), 下降沿按原文比对撤掉自己那一条。
    * 为什么值得不自动消失: 用户报的就是"驱动器报警了而我没看见" —— 一条会自动消失的
    * 提示正好会在没人看着屏幕的那几分钟里消失。 */
   if (t.comm_bad && !m_commShown)
   {
      m_commShown = true;

      /* stdout 留证据: 30Hz 的灯与横幅会一闪而过, 而"当时最长多久没发帧"是这一整件事
       * 唯一能对账的数 —— 现场回来只看这一个数就知道该查线还是查这台 PC */
      std::printf("[scan] 过程数据帧连续不足: WKC=%d/期望 %d  最长 %d ms 没发帧"
                  " (超 %d ms 共 %d 次)  AL: %s\n",
                  t.wkc, t.expected_wkc, t.max_gap_ms, HMI_GAP_WARN_MS, t.gaps_over_ms,
                  t.al_checked
                     ? ecatcmd::al_code_text(t.al_state, t.al_code).toUtf8().constData()
                     : "(没读到)");
      std::fflush(stdout);

      /* 措辞全在 ecatcmd::comm_banner_text 里 (**(B) 家族**: 讲的是"我这边的帧不够",
       * 与驱动器自报的 0xFF06 那套 fault_code_action 分开) */
      m_commBanner = ecatcmd::comm_banner_text(t.wkc, t.expected_wkc, t.bad_wkc_run,
                                               t.max_gap_ms, t.gaps_over_ms,
                                               t.max_gap_self_ms, t.period_avg_ms);
      hint(m_commBanner, true);
   }
   else if (!t.comm_bad)
   {
      m_commShown = false;

      if (!m_commBanner.isEmpty() && m_banner->isVisible()
          && m_banner->text() == m_commBanner)
      {
         m_banner->setVisible(false);
         m_bannerTimer->stop();
      }
      m_commBanner = QString();
   }
}

/* 一格 = 一盏灯, 状态全在这四种样子里 (一列一个 lit 颜色: 使能/原点用 Ok 绿, 故障/限位
 * 用 Bad 红)。**没有字** —— "已使能"那类说明原来写在灯旁边, 是同一件事说两遍;
 * 现在只有灰/灭/绿亮/红亮四种样子, 灰 = 不知道 (连不上 / 遥测丢了)。 */
void ScanWindow::setSignalCell(LampGrid &g, int i, int s, bool known, bool on, Lamp lit)
{
   Lamp l = Lamp::Unknown;

   if (!known)
      l = Lamp::Unknown;
   else if (on)
      l = lit;
   else
      l = Lamp::Off;

   /* 只在真变了才动控件: 30Hz 每帧重设一遍 styleSheet 会把重绘刷爆。
    * 一张表上五盏灯各自记着自己上一次画的是什么, 就是为这一句 */
   if (g.lampLast[i][s] != l)
   {
      g.lampLast[i][s] = l;
      paintLamp(g.lamp[i][s], l);
   }
}

void ScanWindow::refresh()
{
   /* 状态机先走一格, 再读遥测 —— 顺序反过来的话, 界面上显示的永远是上一拍的状态 */
   m_ctl->tick(m_clock.elapsed());

   const BusTelem t = m_thr->telemetry();

   /* ---- 「继续」那一按先要过一次使能 (2026-10-29) ----
    * 人只按一次「继续」: 按下那一刻轴没使能, 就先发使能, 由这里每拍看一眼 bit2。
    * 回来了就再走一次 onResumeRunClicked (那时的 m_resumeArm 已经清掉, 走的是正常那一路);
    * 5 s 还没回来就放弃 —— 多半是驱动器自己拒了 (STO / 故障位 / 从站不在 OP), 那种情况下
    * 再等也不会变, 而屏幕上会一直是"正在使能"。
    *
    * 已经不在中止态了 (另开一轮 / 打开一份 / 换一份) 或总线没了: 这一按作废。
    * 断线这一条不能省 —— 断开之后 t.naxis 是 0, 下面那个 any_off 会算成"全使能了",
    * 于是一按就"使能成功"了 (假的) */
   if (m_resumeArm && (m_ctl->state() != ScanController::State::Aborted || !t.connected))
      m_resumeArm = false;

   if (m_resumeArm)
   {
      bool any_off = false;
      for (int i = 0; i < t.naxis && i < 2; i++)
         if (!t.ax[i].enabled)
            any_off = true;

      if (!any_off)
      {
         m_resumeArm = false;
         /* 延到这一拍之后: onResumeRunClicked → beginLoadedRun 会发 stateChanged,
          * 而它的槽就是 refresh() 自己 —— 就地调就是在自己身上重入 */
         QTimer::singleShot(0, this, &ScanWindow::onResumeRunClicked);
      }
      else if (m_clock.elapsed() - m_resumeArmMs > 5000)
      {
         m_resumeArm = false;
         hint(QStringLiteral("使能没有成功, 扫描未继续。请检查驱动器状态后按「使能」。"), true);
      }
   }

   /* 零点世代的唯一同步点 (2026-09-22 改)。工作线程在**真写 m_origin[] 的那三处**各 +1
    * (第一次取零点 / 回零 / 设为区域中心), 界面只在这里跟一发。
    *
    * **只许往前** (ecatcmd::origin_epoch_sync): 倒回去等于给下一次续扫发一张假的"世代对不上"
    * 红横幅。真会倒的场合只有一个 —— 断开时工作线程把 teardown 跑了, 但那条路必经连接,
    * 而连接要么沿用(不加世代)要么重取(+1), 所以实测不会倒; 这条规矩是防将来改出来的。
    *
    * 为什么不需要再同步别的: 起扫的前提是两轴已使能, 而使能拒绝在零点就绪之前 —— 所以
    * "第一行 CSV 写在零点定下来之前"不可能发生, CSV 里那一代的坐标永远是那一代自己的。
    * 回零与「设为区域中心」在运行中都被拒, 跑起来的那一趟零点不会动。 */
   {
      const int gen = ecatcmd::origin_epoch_sync(m_epoch, t.origin_gen);
      if (gen != m_epoch)
      {
         m_epoch = gen;
         m_ctl->setZeroEpoch(m_epoch);
      }
   }

   /* 路径框里那个名字已经作废了 -> 换成当前时刻的新时间戳名 (2026-09-30, §49.5)。
    *
    * 四条来路 (新建 CSV / 跑完一轮 / 中止 / 放弃打开) 在控制器里各置一次那个一次性标志,
    * **这里是唯一的消费点** —— 一处写点, 于是"什么时候该换名"这件事只有一个答案。
    *
    * 为什么非换不可: 路径框是 beginNew 的 Truncate 目标 (scanlog.cpp:32), 而上面那四条路
    * 之后它写的还是**上一份**文件 —— 那时按「开始扫描」就是静默清空一份已经在盘上的数据,
    * 屏幕上只多出一句 8 秒自灭的横幅。换了名之后「开始扫描」永远写新文件。
    *
    * 放在 tick 之后: 上面第一句已经让状态机走了一格, 这一拍该发生的跳变都已经发生 (跑完
    * 一轮就是在 tick 里走的), 于是屏幕上不会闪一帧旧名字。 */
   if (m_ctl->takeStaleCsvName())
   {
      m_edCsv->clear();
      applyCsvDefaultName();
   }

   /* 按钮形态只看遥测, 不看"点过哪个按钮" —— 后者会与线程的真实状态错开。
    * in_op = 正在发帧 (真连上了), busy = 正在连接或正在收尾; 两者任一为真就是占着总线 */
   const bool onair = t.in_op || t.busy;
   if (onair != m_connected)
      setConnected(onair);

   if (t.in_op)
   {
      QString s = QStringLiteral("WKC %1 / 期望 %2").arg(t.wkc).arg(t.expected_wkc);
      bool    bad = (t.wkc < t.expected_wkc);

      /* 帧够的时候这一截**不出现** —— 状态栏是给异常留的地方, 常态多一串数只是噪声。
       * 出现过一次 (comm_bad 或读到过 AL) 之后就常驻: 用户遇到的是**闩锁**的报警,
       * 报警过去之后那个 AL 码正是最该留在屏幕上的东西。 */
      if (t.comm_bad || t.al_checked)
      {
         s += QStringLiteral("   ");
         s += t.al_checked ? ecatcmd::al_code_text(t.al_state, t.al_code)
                           : QStringLiteral("AL 状态未读取");

         if (t.max_gap_ms > 0)
         {
            s += QStringLiteral(" · 最长 %1 ms 未发帧").arg(t.max_gap_ms);

            /* 那最长的一次如果是**我们自己命令造成的**, 必须写在它旁边 —— 这一个数
             * 是操作员判断"是不是这台 PC 的锅"唯一能对账的量, 归因错了就是把人数到
             * 电源计划与网卡节能上去查一个不存在的问题 (见 comm_banner_text)。 */
            if (t.max_gap_self_ms > 0 && t.max_gap_self_ms >= t.max_gap_ms)
               s += QStringLiteral(" (本程序自己的命令)");
         }
      }
      if (t.comm_bad)
      {
         s += QStringLiteral(" · 连续 %1 帧 WKC 不足").arg(t.bad_wkc_run);
         bad = true;
      }
      /* 自动重请求 OP 动过手就常驻说出来 —— 它改过各轴的状态 (压成未使能),
       * 事后对账时要能从屏幕上看出"这中间有一次自动动作"。 */
      if (t.recover_tries > 0)
         s += QStringLiteral(" · 已自动重请求 OP %1 次").arg(t.recover_tries);

      /* 节拍那条**刻意不放进上面那个"出过事才常驻"的闸里** —— 它要抓的恰恰是"什么都没
       * 发生, 只是慢"那一拍: 一圈慢成 15.9 ms 时 comm_bad 一次都不会立起来, 而等到它立
       * 起来就已经断连了 (2026-09-24 那条现场反馈就这么被瞒过去的)。
       * 它自己带着"只在超过上限时才出字"这道闸 (cadence_text 返回空串), 所以常态下这块
       * 屏幕上不会多出任何东西。 */
      const QString cad = ecatcmd::cadence_text(t.period_avg_ms);
      if (!cad.isEmpty())
      {
         s += QStringLiteral(" · ") + cad;
         bad = true;
      }

      /* 连续行进的采样滞后 (p90, ms): 只读诊断, 不影响 bad 的颜色 —— 它是"值归到哪一刻"
       * 的量, 不是通讯故障。 */
      if (m_ctl->onTheFly() && m_ctl->lagCompEnabled() && m_ctl->lagEstimateMs() > 0)
         s += QStringLiteral(" · 滞后 %1 ms").arg(m_ctl->lagEstimateMs());

      m_lWkc->setText(s);
      m_lWkc->setStyleSheet(bad ? QStringLiteral("color:#ffb020; font-weight:bold")
                                : QStringLiteral("color:#7b8391"));
   }
   else
   {
      m_lWkc->setText(QString());
      m_lWkc->setStyleSheet(QString());
   }

   m_lNote->setText(t.note);

   /* 画布: 扫描中吞掉手动定位 (查看只读, 不归这条管)。只有画布一处决定吞不吞 */
   const bool running = m_ctl->running();
   m_canvas->setManualAllowed(!running);

   pushManualSpeed(t, running);

   /* 参数控件的可用性**全部**归 refreshEditability(): 随时能改 (没有"编辑态"这道门了),
    * 只有几何那几项运行中锁住 (改到一半, 落进 CSV 的 (ix,iy) 就和实际位置对不上)。
    * 原来那张"扫描中锁住"的表已经搬进各框的 GateItem.lock_running。 */
   refreshEditability();

   /* 自动跟随: 色阶是画布在画的时候按数据算的, 这里把两个框的读数跟上 (值没变时是 no-op) */
   if (m_cbShadeAuto->isChecked())
      syncShadeAuto();

   refreshAxisSignals(t);

   /* 限位守卫。**必须排在 refreshAxisSignals 之后** —— 它要用那条刚算完的 m_limBanner[]
    * 才知道自己该不该补一句 (见 updateLimitGuard 里 ④ 那一段)。
    * 排在 m_connected 更新之后 (上面 setConnected), 否则它读到的连接态是上一拍的。 */
   updateLimitGuard(t);

   const bool can_move = m_connected && !running;
   /* 回零期间不给目标 / 不改坐标 / 不改状态: 总线线程正阻塞在 doHome 里, interpolate()
    * 一帧不跑, 且轴此刻按 HM 解释, 607Ah 不是目标位置 (命令只会排队, 点了没反应) */
   const bool can_home = can_move && t.in_op && !t.homing && !t.resetting;

   /* 「回零校准」走的是**一趟两根**, 所以两根都得合格才可按 —— 任一根不合格时工作线程那道闸
    * 会整体不动, 而让它先按不动比按下之后再报"整体不动"更好 (同那八个按钮的判据)。
    * 它**不看另外一根是否在回零**: can_home 里已经含 !t.homing (会话级)。 */
   if (m_btnHomeBoth != nullptr)
      m_btnHomeBoth->setEnabled(can_home &&
                                t.ax[0].valid && t.ax[0].mirror_ok && !t.ax[0].fault &&
                                t.ax[1].valid && t.ax[1].mirror_ok && !t.ax[1].fault);

   /* 「测量原点宽度」= 「回零校准」那一整套判据, **再叠加 60FDh 读得到**。
    * 60FDh 不在生效 TxPDO 里时 bit2 永远是 0, 那一趟会一路走到行程上限, 报出一句"没等到
    * 原点信号" —— 而真正的原因是"根本没在采"。让按钮先按不动, 与工作线程那道闸同源
    * (ecatcmd::span_dig_refusal): 屏幕上先灰掉, 比跑完一趟再解释好。 */
   if (m_btnSpan != nullptr)
      m_btnSpan->setEnabled(can_home &&
                            t.ax[0].valid && t.ax[0].mirror_ok && !t.ax[0].fault &&
                            t.ax[1].valid && t.ax[1].mirror_ok && !t.ax[1].fault &&
                            t.ax[0].dig_known && t.ax[1].dig_known);

   /* 那一行读数。四态 (未测量 / 测量中 / 脉冲数 / 未测得) 的正文只由
    * ecatcmd::span_readout() 一处出 —— 这里只负责把遥测搬过去。 */
   if (m_lSpan != nullptr)
   {
      ecatcmd::SpanReadIn rin[2];

      for (int i = 0; i < 2; i++)
      {
         rin[i].axis     = i;
         rin[i].spanning = t.ax[i].spanning;
         rin[i].width    = t.ax[i].span_width;
         rin[i].why      = (ecatcmd::SpanWhy)t.ax[i].span_why;
      }

      m_lSpan->setText(ecatcmd::span_readout(rin, 2));
   }

   /* 「使能」: 已使能就灰掉并把字改成「已使能」—— 没有确认框了, 带不带电只能由按钮自己说。
    * 判据看每一根而非只看轴0: 还有轴没使能就仍可按 (故障复位会把某一根单独打回未使能)。 */
   bool any_enabled = false, any_off = false;
   for (int i = 0; i < t.naxis && i < EM_MAX_AXES; i++)
   {
      if (t.ax[i].enabled)
         any_enabled = true;
      else
         any_off = true;
   }

   m_btnEnable->setEnabled(can_move && !t.homing && any_off);
   m_btnEnable->setText(any_enabled && !any_off ? QStringLiteral("已使能")
                                                : QStringLiteral("使能"));
   /* 「停止」在回零中也必须可按: 它兼任"立即中止回零", 刻意不加 !t.homing */
   m_btnStop->setEnabled(m_connected);
   /* 失能排在回零后面执行的话, 收尾会再使能一次 —— "失能"以带电告终 */
   m_btnDis->setEnabled(m_connected && !t.homing);
   m_btnCenter->setEnabled(can_move);
   m_btnZero->setEnabled(can_move && !t.homing);

   /* 八个回零按钮逐轴判, 只看这一根; 另一根带不带电、有没有故障都与它无关。
    * 刻意不看 enabled: 未使能也能回零 (em_home 要求未使能才能写 6098h)。
    * fault / mirror_ok 这里再判一次: 工作线程那道闸才是权威, 但让按钮先按不动更好。
    * 找限位那四个与这四个**同一判据** —— 归"连接态 + 不在运行 + 不在回零"管, 不在可用性表里
    * (它们是动作不是参数)。 */
   for (int i = 0; i < 2; i++)
   {
      /* `mine` 必须问**这一根** (t.ax[i].homing), 不能问会话级那个 t.homing: 两轴并行时
       * 后者对两根都真, 报出来的就是"两根都在回零中…" —— 而按钮上的字要能分辨是哪一根。 */
      const bool    ok   = can_home && t.ax[i].valid && t.ax[i].mirror_ok && !t.ax[i].fault;
      const bool    mine = t.ax[i].homing;
      const bool    mine_lim = mine && ecatcmd::home_method_is_limit(t.ax[i].homing_method);
      /* 「这一根正被**段 2** 持有」—— 那一趟干的事已经不是回零了, 两排按钮都得改口, 否则
       * 屏幕在说一件正在发生的别的事 (段 1 里它是 false: 那一段与普通回零逐字一样, 说
       * "回零中…" 才是实话)。 */
      const bool    mine_span = t.ax[i].spanning;

      for (int d = 0; d < 2; d++)
      {
         m_btnHome[i][d]->setEnabled(ok);
         m_btnLim[i][d]->setEnabled(ok);

         /* 回零中只改正在动的那一根的按钮, 否则回 X 时 Y 那两个也写着"回零中…"。
          * 而且**两排各自认自己那一趟**: 找限位时左边两列不改字 (那一趟不是找原点),
          * 找原点时右边两列不改字 —— 说反了人会以为"找完还要再找一次"。
          * 文字里不再带轴名 (行首那个标签已经说了), 按下后变短也不会把列宽撑开。 */
         m_btnHome[i][d]->setText(mine_span ? QStringLiteral("测量中…")
                                            : ((mine && !mine_lim)
                                                  ? QStringLiteral("回零中…")
                                                  : QString::fromUtf8(kHomeBtnText[d])));
         m_btnLim[i][d]->setText(mine_span ? QStringLiteral("测量中…")
                                           : (mine_lim ? QStringLiteral("找限位中…")
                                                       : QString::fromUtf8(kHomeBtnText[2 + d])));
      }
   }

   /* 「回零速度」不进上面那张 locked 表, 扫描期间也可改 (它是个值不是动作)。框里那两行
    * 小字 (能找多远 / 6061h) 随它一起删了, 现在这个框里没有按速度重算的文字。 */

   /* 回零横幅: 上升沿起一条, 下降沿只清我们自己写的那条 (原文比对, 同 m_limBanner)。
    *
    * **收哪些根由逐轴旗标决定 (t.ax[i].homing), 不按会话级那个 t.homing 猜一根** ——
    * 两轴并行时"只说一根"是这次改造最不该出的错, 所以这里把正在回零的每一根都收进来,
    * 文案交给 ecatcmd::home_batch_banner() 一处出 (单轴那条分支逐字等于改造前那句)。 */
   QString home_s;

   if (t.spanning)
   {
      /* 这次会话是「测量原点宽度」—— **横幅换一条**, 不能沿用回零那句: 两句说的是两件事
       * (量边沿距离 vs 找开关), 共用一句必然要说错一件。
       * 收哪些根仍由逐轴旗标决定 (与下面那条同一条规矩)。段 1 期间 t.spanning 也是真的,
       * 那是对的 —— 那一段本来就是这次测量的第一步, 横幅从那时起就该说测量。 */
      int ax[EM_MAX_AXES];
      int n = 0;

      for (int i = 0; i < 2; i++)
         if (t.ax[i].homing)
            ax[n++] = i;

      home_s = ecatcmd::span_banner(ax, n);
   }
   else if (t.homing)
   {
      ecatcmd::HomeBannerIn in[EM_MAX_AXES];
      int                    n = 0;

      for (int i = 0; i < 2; i++)
      {
         if (!t.ax[i].homing)
            continue;

         in[n].axis      = i;
         in[n].method    = t.ax[i].homing_method;
         in[n].dig_known = t.ax[i].dig_known;
         in[n].dig_pos   = t.ax[i].dig_pos;
         in[n].dig_neg   = t.ax[i].dig_neg;
         n++;
      }

      home_s = ecatcmd::home_batch_banner(in, n);
   }

   if (!home_s.isEmpty())
   {
      if (m_homeBanner != home_s)
      {
         m_homeBanner = home_s;
         hint(home_s, false);
         /* hint() 会给非故障提示挂 8 秒自尽。回零是进行中的状态不是事件, 且这句上挂着
          * "按「停止」可立即中止" —— 让它自己消失, 超时那条路上就没了出路 */
         m_bannerTimer->stop();
      }
   }
   else if (!m_homeBanner.isEmpty())
   {
      /* 会话在跑、但一根都没报"在回零" (理论上到不了: 起手那处直写与 publish 是同源的) ——
       * 这时**清掉**而不是留着上一句: 留着的那句会说出一个已经不在动的轴。 */
      if (m_banner->text() == m_homeBanner)
      {
         m_banner->setVisible(false);
         m_bannerTimer->stop();
      }
      m_homeBanner.clear();
   }

   /* 故障复位: 没连接 / 扫描中 / 正在复位 -> 不可用。
    * 刻意不看故障灯: 那盏灯是遥测推的, 永远滞后; 拿它灰掉按钮会出现"灯灭而故障还在,
    * 按钮按不动"。没故障时按下去可证无害 (工作线程那道闸会拦住并说明一个字节都没写)。 */
   m_btnFaultRst->setEnabled(m_connected && !running && !t.resetting);
   m_btnFaultRst->setText(t.resetting ? QStringLiteral("正在复位…")
                                      : QStringLiteral("复位"));

   /* 高级选项那三个勾的可用性归 refreshEditability(), 它不跟 onair 走 (理由在
    * buildAdvPanel 的注释里)。这里只重申那条**不能回灌勾选状态**的规矩:
    * setNpnWriteDrive / setDiInvert 是立刻写, 而 publish 每周期才拷一次 —— 中间那一拍
    * 回灌会让勾自己跳回去。措辞那边走 BusTelem::di_invert (那是真值)。 */

   const bool meter_ok = (m_meter != nullptr) && m_meter->isOpen();
   /* runError() 而不是 paramsError(): 「开始扫描」按下会跑 start(), 它查的就是这一条
    * (连续行进的速度闸)。打开 CSV 那条路不受它影响 —— 那边只认 paramsError() */
   const bool params_ok = m_ctl->runError().isEmpty();
   /* 回零中不能起扫: 回零把轴留在使能, 扫描半路撞上既不会自动中止也等不到插补 ——
    * 状态机会以为到了点, 其实一格没动。纵深防御, armRun() 里那道才是权威。
    *
    * 这里原有一条 !m_readPending (2026-09-22 为"点「读一次」→ 立刻点「开始扫描」"这条
    * 动作序列补的)。2026-09-28「读一次」删了, 那一条跟着撤 —— 见 §23.4 */
   const bool loaded = m_ctl->loaded();

   m_btnStart->setEnabled(!running && !loaded && m_connected && meter_ok && params_ok
                          && !t.homing);

   const ScanController::State st = m_ctl->state();
   m_btnPause->setEnabled(running && st != ScanController::State::Paused);
   /* 「继续」有两个来源 (2026-09-29): 暂停之后接着跑, 或者打开一份 CSV 之后开始补点。
    * 两条路都叫"继续", 差别在那半句状态行上 (「已暂停…」/「已打开 CSV (未启动)」)。
    * **两个来源都要连接** (2026-09-30): 它按下去就**发新动作** (接着走点), 没总线走不动。
    * 暂停着掉线那一路本来也很快就自己结束 (running() 为真时 tick() 的健康检查照样在跑)。
    *
    * 打开态那一路还多一条**待补点数 > 0** (2026-09-30): 一份已经采完的 CSV 装得进来
    * (那时它在屏幕上是"一张完整的图"), 而它没有任何要补的点 —— 按钮亮着按下去只会换来
    * 一句拒绝。判据与控制器 beginLoadedRun() 那道闸是同一个算式 */
   /* 「继续」第三个来源 (2026-10-29): **中止之后接着扫剩下的点**。判据与上面那两个同一条
    * (有待补的点才亮), 而"中止态下还剩几个点"是 abortInternal 当场排好的 —— 一趟扫到
    * 最后一格才停时它就是 0, 按钮照旧是灰的, 按下去只会换来一句拒绝。 */
   m_btnResume->setEnabled(m_connected
                           && (st == ScanController::State::Paused
                               || ((loaded || st == ScanController::State::Aborted)
                                   && m_ctl->pendingPoints() > 0)));
   /* 「中止」**刻意不判连接** (2026-09-30): 它是"退出去"的那一个 —— 装载态下总线断了, 人得
    * 能按它放弃这次打开、把几何解锁; 判上连接就成了"断了线就卡在装载态里出不来"。
    * 它不向上面的「开始扫描 / 继续 / 重测选中点」看齐, 是因为那三个要**发新动作**,
    * 而这个只收尾 (收尾最坏也只是写不出去, 工作线程那边本来就拦得住) */
   m_btnAbort->setEnabled(running || loaded);   /* 装载态 = 放弃这次打开 */
   /* 「重测选中点」的判据从"装载态一律不许"改成**有待补的点才不许** (2026-09-30, §49.4):
    * 不许的理由是"它会把要补哪些点换成那一个点", 而一份采完的 CSV 没有待补集合可顶 ——
    * 那正是"打开一份旧数据、挑几格重测"这条用途 (用户原话: 「扫完了可以重扫单点并把数据加在
    * 最后」)。**没连接仍然不放开**: 它走 armRun 重走一点, 没有总线一步也走不了 */
   m_btnRetest->setEnabled(!running && m_connected && m_canvas->selectedIx() >= 0
                           && (!loaded || m_ctl->pendingPoints() == 0));

   /* ---- 进度 ---- */
   if (running || st == ScanController::State::Paused)
   {
      /* 「等待稳定 N ms」那一段 2026-10-29 跟着「稳定窗口」一起撤了 —— 到位不再等窗口,
       * settlingNow() 恒为假, 留着只能显示 0 ms */

      /* 「随机 (可重复)」那一支**不报「剩 / 第 i/j 个」**: 它的池子一轮一轮地整份重来,
       * pendingPoints() 会从 0 猛地跳回满格, 报在屏幕上就是一句假话。已采格数是准的
       * (热力图上那几个数就从它来), 照报。 */
      if (m_ctl->endless())
      {
         m_lProg->setText(QStringLiteral("%1 / %2 点 (可重复, 不设终点)")
                             .arg(m_ctl->completedPoints())
                             .arg(m_ctl->totalPoints()));
         m_lTime->setText(QStringLiteral("已用 %1").arg(fmtDur(m_ctl->elapsedMs())));
      }
      else
      {
         m_lProg->setText(QStringLiteral("%1 / %2 点   剩 %3   第 %4/%5 个")
                             .arg(m_ctl->completedPoints())
                             .arg(m_ctl->totalPoints())
                             .arg(m_ctl->pendingPoints())
                             .arg(m_ctl->index() >= 0 ? m_ctl->index() + 1 : 0)
                             .arg(m_ctl->totalPoints()));

         m_lTime->setText(QStringLiteral("已用 %1   预计剩余 %2")
                             .arg(fmtDur(m_ctl->elapsedMs()))
                             .arg(fmtDur(m_ctl->state() == ScanController::State::Paused
                                            ? -1
                                            : (int64_t)((double)m_ctl->estimateTotalMs()
                                                        * m_ctl->pendingPoints()
                                                        / (m_ctl->totalPoints() > 0
                                                              ? m_ctl->totalPoints() : 1)))));
      }
   }
   else
   {
      m_lProg->setText(QStringLiteral("%1 / %2 点")
                          .arg(m_ctl->completedPoints())
                          .arg(m_ctl->totalPoints()));
      m_lTime->setText(m_ctl->stateText());
   }

   /* ---- 功率计那一框的字 ---- */
   refreshMeterReadout();

   /* ---- 「总功率」框里的结果 ---- */
   refreshTotalPower();

   /* ---- 采集常开 + 唯一的让位理由。**全仓库只此一处** ----
    *
    * powermeter.h:28-31 定死了: 同一时刻只允许一个未决请求, 违约不报错、只会静默分错数。
    * **2026-09-29 §41.3 起功率计上只有一个发起方**: MeterLog。扫描不再自己发请求, 它消费
    * 这条流 (feedMeterSample)。所以这里没有"谁优先"要算 —— 那个仲裁随第二个发起方一起没了。
    *
    * 剩下的唯一让位理由是 `m_cfgBusy` (改波长/量程/模式期间, 工作线程在停流改配置; 那三项
    * 是"改配置方法不能在 streaming 时调"的手册要求)。它不由这里置位 —— 置位在
    * onMeterCfgChanged(), 清位在工作线程的回话里。
    *
    * **采集常开是"每拍重算的不变量", 不是构造里那一锤子**: 源开着就该在采。好处有三个 ——
    * 打开成功之后不需要任何额外的 start(); 任何来源的一次意外 stop() (包括「重试」为了
    * 解开卡死而调的那一次) 都会在下一拍被纠回来; 与"每拍重算、不缓存"这条既有规矩一致。
    *
    * **卡死那一支不救**: 那种情况下 running() 已经是 true, 这一句不会动它 —— 停在原地等
    * 是 MeterLog 刻意的行为 (见 meterlog.h), 出路是「重试」 */
   if (m_mlog != nullptr)
   {
      if (m_meter != nullptr && m_meter->isOpen() && !m_mlog->running())
      {
         QString err;
         /* 失败不喊: 下一拍还会再来一次。真正的"采不到数"由 MeterLog::failed 报 */
         m_mlog->start(m_edMtrInterval->value(), &err);
      }

      m_mlog->setHold(m_cfgBusy);
      m_mlog->tick(m_clock.elapsed());
   }

   /* 故障横幅 **分两拍**, 说的都是 ecatcmd::fault_banner_text(t) (那一条模板同时管着
    * "码还没读到"与"码到了"两种说法, 见它的注释):
    *   第一拍 —— 上升沿。这一刻 603Fh 还没读回来 (那条 SDO 在下一圈), 横幅只能说"还没读到"。
    *   第二拍 —— 码到了。**「驱动器故障要给出故障码」的重点就在这一拍**: 只弹第一拍的话,
    *             操作员看到的就是一句"出故障了", 而该查什么全在那四个十六进制数字里。
    * 两拍都只在"要说的话变了"时才弹: 30Hz 每帧都设会把重绘刷爆, 也会把刚点掉的提示顶回来。 */
   if (t.fault && !m_faultShown)
   {
      m_faultShown = true;
      hint(ecatcmd::fault_banner_text(t), true);

      /* 这一句里已经把**此刻**那份码写进去了 (可能已经有值, 也可能还是"还没读到")。
       * 记下来, 免得下面第二拍同一帧再弹一遍同样的字。
       * 判据用 alarm 与 fault_banner_text 一致 —— 只挑报警的轴 */
      for (int i = 0; i < 2; i++)
         if (t.ax[i].valid && t.ax[i].mirror_ok
             && ecatcmd::axis_alarm(t.ax[i].fault, t.ax[i].fault_code))
            m_faultCodeShown[i] = t.ax[i].fault_code;
   }
   else if (!t.fault)
   {
      m_faultShown = false;

      /* 故障没了: 把"横幅上说过哪个码"也忘掉 —— 留着的话下一次故障读到的若是同一个码,
       * 第二拍就永远不会弹 (这一句就是那条 bug 的闸) */
      for (int i = 0; i < 2; i++)
         m_faultCodeShown[i] = HMI_FAULT_CODE_UNREAD;
   }

   /* 第二拍: 逐轴比"横幅上已经说过的那一个码"。**只有报故障的轴参与**, 且 UNREAD 不算
    * "变了" (那还是第一拍的状态), FAIL 算 —— "读不到"是这一趟的结论, 该让操作员知道 */
   if (t.fault)
   {
      for (int i = 0; i < 2; i++)
      {
         const AxisTelem &a = t.ax[i];

         if (!m_connected || !a.valid || !a.mirror_ok
             || !ecatcmd::axis_alarm(a.fault, a.fault_code))
            continue;
         if (a.fault_code == m_faultCodeShown[i])
            continue;

         m_faultCodeShown[i] = a.fault_code;

         if (a.fault_code != HMI_FAULT_CODE_UNREAD)
            hint(ecatcmd::fault_banner_text(t), true);
      }
   }

   if (m_thr->maybeLive() && !m_warnedLive)
   {
      m_warnedLive = true;
      QTimer::singleShot(0, this, [this] { warnMaybeLive(); });
   }

   m_canvas->update();
}

void ScanWindow::setConnected(bool on)
{
   /* **这里不再 +1**(2026-09-22 改)。从前"连接会把零点重设为当时所在的位置"(tryInitOrigin
    * 无条件重取), 所以每次连接都得算换了一代; 现在 scan 开着 setKeepOrigin, 连接**沿用**上次
    * 那份零点, 显示坐标跨重连连续 —— 连接本身不再动零点, 也就不该推世代。
    * 真动了零点的那几处 (回零 / 设为区域中心 / 第一次取零点 / 沿用不了只好重取) 由工作线程
    * 各自 +1, 界面在 refresh() 里同步。 */
   m_connected = on;
   m_nic->setEnabled(!on);
   m_btnNic->setEnabled(!on);
   m_btnConn->setText(on ? QStringLiteral("断开") : QStringLiteral("连接 (进 OP)"));
}

void ScanWindow::hint(const QString &s, bool fault, int ms)
{
   m_banner->setText(s);
   m_banner->setStyleSheet(fault ? kBannerFault : kBannerWarn);
   m_banner->setVisible(true);
   /* 换了句话 -> 折行高度可能变了, 而它不在布局里, 大小得自己重算 (顺带 raise: 它一直是
    * 从隐藏的状态回来的, 不抬一次会被后建的分隔条盖住) */
   placeBanner();

   /* 故障不自动消失: 无人值守的一趟扫下来, 一闪而过的提示等于没提示。
    * 传了 ms 的那几句是例外 —— 它们是操作员刚点完某个按钮的回音, 人就在屏幕前
    * (「打开 CSV」那一族, 2026-09-30, §49.11) */
   if (ms > 0)
      m_bannerTimer->start(ms);
   else if (!fault)
      m_bannerTimer->start(8000);
   else
      m_bannerTimer->stop();
}

void ScanWindow::showFault(const QString &why)
{
   hint(QStringLiteral("扫描已自动中止: ") + why, true);

   /* 自动中止还要弹模态 (横幅之外, 无人值守时不会错过), 用 singleShot 挪出这一帧再弹,
    * 免得在 30Hz 的槽里嵌套事件循环 */
   if (m_autoStop > 0)
      return;
   m_autoStop = 1;
   QTimer::singleShot(0, this, [this, why] {
      m_autoStop = 0;
      QMessageBox::critical(this, QStringLiteral("扫描已自动中止"),
         QStringLiteral("%1\n\n"
                        "已采数据均已写入 CSV (%2)。\n\n")
            .arg(why, QDir::toNativeSeparators(m_ctl->csvPath())));
   });
}

void ScanWindow::warnMaybeLive()
{
   QMessageBox::critical(this, QStringLiteral("电机可能仍带电"),
      QStringLiteral("收尾时未能确认所有轴已失能 (控制台退出码 10)。\n\n"
                     "请立即断开驱动器的动力电源, 不要只依赖软件。"));
}

/* ---------------------------------------------------------------- 收尾 */

void ScanWindow::disconnectAndStop()
{
   /* 回零进行中先掐掉它: 这条断开路径是同步等的 (下面 18 秒), 而回零单次能阻塞到**整个回零
    * 超时**(缺省 120 s, 上限 600 s) —— 不掐的话 18 秒空转到底, 最后 QThread 会在 em_home 还在
    * 泵帧时被拆掉。
    * requestMotionStop() 只往一个标志里存 1, 与「停止」按钮直呼的是同一个。
    * 必须先于下面的 postDisconnect: 命令排队, 队列要等回零退出来才轮到。 */
   if (m_thr->isRunning() && m_thr->telemetry().homing)
      m_thr->requestMotionStop();

   /* 先中止扫描再断总线: 反过来状态机会把"掉出 OP"当异常自动中止, 正常收尾变成红色告警 */
   if (m_ctl->running())
      m_ctl->abort(QStringLiteral("总线已断开"));

   if (!m_thr->isRunning())
      return;

   /* 断开 = 让工作线程自己走 teardown (失能 → 还原映射 → 降 PRE_OP → 关网卡)。
    * 用队列命令而不是 ::terminate: 收尾这几步不能被打断 */
   m_thr->postDisconnect();

   /* 等它真的收完: 条件是"不在发帧且不在忙", 不是"点过断开" —— teardown 排队执行,
    * 从投递到开跑之间有一小段, 只看 in_op 会在那一段误判成收完了。
    * 每根轴的失能确认与状态机迁移都有超时。
    *
    * **上限是 18 秒 (900 圈), 2026-09-24 从 12 秒提上来的**, 因为「回零校准」一次收尾
    * **两根轴**: 收尾阶梯是逐轴做的 (X 走完五步再 Y), 单轴最坏 8 s, 两根就是 16 s ——
    * 而 16 s > 600 × 20 ms = 12 s。超时的后果不是"多等一会儿", 是**等待循环先退出、
    * QThread 随后在 em_disable 还在泵帧的时候被拆掉**。单轴那 8 s < 12 s, 所以这个缺口
    * 是两轴这一步引入的、改造前不存在 (scan_sweep.md §33.5(b))。
    * 18 s 按"两根各 8 s + 2 s 余量"取, 只影响**正常收完的情况**下多出来的等待 ——
    * 收完了就 break, 这个上限本身不产生任何延迟。
    *
    * **那一道"先掐掉"有一个窄缝**(2026-09-22 补): 上面判 homing 时 CMD_HOME 可能还在队列里,
    * 于是 homing 还是 false、标志没置上, 而线程随后要阻塞**整个回零超时**才轮到
    * postDisconnect —— 超时调到 600 s 时就是在这里卡 10 分钟外加一个"工作线程 15 s 没退出来"
    * 的模态框。所以在等待循环里补一次: 一旦 homing 真的变真就再掐一下。
    * 这时 requestMotionStop 落在 doHome 直接写 m_telem.homing = true **之后**, 也就是
    * em_clear_stop() 之后, 所以不会被清掉。这样这条路的时长就与超时值无关了。 */
   for (int i = 0; i < 900; i++)
   {
      const BusTelem t = m_thr->telemetry();
      if (!t.in_op && !t.busy)
         break;
      if (t.homing)
         m_thr->requestMotionStop();   /* 幂等: 只往标志里存 1 */
      QThread::msleep(20);
   }

   setConnected(false);
}

/* 稳定性日志的**唯一**落盘点 (GUI 线程, 1 s 一把, 关窗时再补一把)。
 *
 * 顺序不能反过来: 先 drain (把队排空、把队列腾出来), 再写"丢过多少"那一行 —— 倒过来写的话,
 * 那一行正好挤在队列已满的时刻, 自己就成了被丢掉的那一行。 */
void ScanWindow::drainRunLog()
{
   if (m_runlog == nullptr)
      return;

   QString err;
   m_runlog->drain(&err);     /* 写盘 + 到上限就裁头; 失败不弹窗 (见 runlog.h 第 3 条) */

   /* 背压丢行是**静默**的, 而"这一段日志缺了几行"正是事后最容易看错的地方 ——
    * 曲线会看着像"那段时间一切正常"。所以计数一涨就补一条内务行, 让缺口在文件里看得见。 */
   const quint64 dropped = m_runlog->dropped();
   if (dropped > m_logDropped)
   {
      const quint64 lost = dropped - m_logDropped;
      m_logDropped = dropped;
      m_runlog->line(QStringLiteral("LIFE"),
                     QStringLiteral("runlog_dropped | lost=%1 total=%2").arg(lost).arg(dropped));
   }
}

void ScanWindow::closeEvent(QCloseEvent *e)
{
   /* 扫描在跑也不弹确认框: 关窗 = 中止 + 断开, 已经采到的点都已经落在 CSV 里,
    * 之后「打开 CSV 续扫」能接着跑。要留住这一趟就别关窗 */

   /* 连续读数先收摊 (停 + 关 CSV), **早于下面的总线收尾**: 它会一直向源要数, 而真机那条源
    * 在断开时是要收线程的 —— 收线程的同时还有请求在飞, 那个请求就永远不会有人认领。
    * 它那份 CSV 同理要在这时候落盘并关掉 (stop() 里做) */
   if (m_mlog != nullptr)
      m_mlog->stop();

   /* 功率计那条工作线程也先收掉 —— **就从这一处提前** (从前要等窗口析构)。
    *
    * 两个理由, 缺一个都不行:
    *   ① 它还在跑的时候会一直往稳定性日志里写行 (meter_summary 每 10 s 一条);
    *   ② 下面 m_runlog->close() 之后再来行就只会被丢掉 —— "退出前那几笔"恰恰是最想看的。
    * 行为上不会变: 它做的事与"窗口析构时"逐字一样, 只是提早到关窗这一刻。
    * **它可能收不掉** (COM 调用卡在驱动里), 那时 close() 会把线程故意泄漏掉并留下
    * meter_thread_leak 一笔 —— 那正是本功能要抓的异常之一。 */
   if (m_ophir != nullptr)
      m_ophir->close();

   if (m_thr->isRunning())
   {
      disconnectAndStop();

      m_thr->requestQuit();
      if (!m_thr->wait(15000))
      {
         QMessageBox::warning(this, QStringLiteral("收尾超时"),
            QStringLiteral("工作线程在 15 s 内未退出, 收尾可能未完成。\n"
                           "关闭窗口后请断开驱动器动力电源。"));
      }
      else if (m_thr->maybeLive() && !m_warnedLive)
      {
         m_warnedLive = true;
         warnMaybeLive();
      }
   }

   /* 参数与网卡写回 scan.ini, 收尾之后才写: 上面那几步万一要弹"可能仍带电"的模态,
    * 那才是人要看的东西, 不该被一次写文件挡在前面 */
   saveSettings();

   /* ---- 日志排空收摊。**必须排在所有写日志的东西都停之后** (上面那两步), 否则最后
    * 那几笔 (ECAT|stop、meter_stop、meter_thread_leak) 还没排进来就被关了 */
   if (m_logDrain != nullptr)
      m_logDrain->stop();
   if (m_runlog != nullptr)
   {
      drainRunLog();          /* 把队列里剩的写出去, 顺带把"丢过多少"落下来 */
      m_runlog->close();      /* 排空 + flush + 关文件; 之后来的行静默丢弃并计数 */
   }

   /* 兜底: 把 sink 摘掉。RunLog 是进程寿命的 (见 scanwindow.h), 所以这里只是"关窗之后
    * 不再往里面写", 与 use-after-free 无关 —— 那件事由"永不 delete"保证。
    * ★ **顺序**: 上面 m_thr 已经 wait() 过、m_ophir 已经 close() 过, 两条工作线程都不在了,
    *   所以这里摘 sink 没有并发。摘早了才会与正在跑的那条线程抢 m_log_sink。 */
   if (m_thr != nullptr)
      m_thr->setLogSink(nullptr);
   if (m_ophir != nullptr)
      m_ophir->setLogSink(nullptr);

   e->accept();
}

}   /* namespace scan */
