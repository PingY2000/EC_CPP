#include "scanlog.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>

namespace scan {

ScanLog::~ScanLog()
{
   close();
}

bool ScanLog::beginNew(const QString &path, const Params &p,
                       const QString &started_iso, int zero_epoch,
                       const QStringList &extra_meta, QString *err)
{
   close();

   QFileInfo fi(path);
   if (!fi.absoluteDir().exists())
   {
      if (!QDir().mkpath(fi.absolutePath()))
      {
         m_err = QStringLiteral("新建目录失败: %1").arg(fi.absolutePath());
         if (err) *err = m_err;
         return false;
      }
   }

   m_f = new QFile(path);
   if (!m_f->open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text))
   {
      m_err = QStringLiteral("打开写入文件失败: %1").arg(m_f->errorString());
      delete m_f;
      m_f = nullptr;
      if (err) *err = m_err;
      return false;
   }

   m_path    = path;
   m_written = 0;

   std::string head = csvMetaLines(p, started_iso.toStdString(), zero_epoch);

   /* 仪器那几行 (探头/波长/量程/模式/单位 …)。加了前缀就是 `#` 注释, 而读回时只认那几个
    * 几何 key (scanplan.cpp 的 metaGet), 多几行不影响续扫的兼容性判定 —— 自检里有这一条 */
   for (const QString &l : extra_meta)
   {
      head += "# ";
      head += l.toStdString();
      head += "\n";
   }

   head += csvColumnHeader();
   head += "\n";

   if (m_f->write(head.c_str(), (qint64)head.size()) != (qint64)head.size())
   {
      m_err = QStringLiteral("写表头失败: %1").arg(m_f->errorString());
      close();
      if (err) *err = m_err;
      return false;
   }
   m_f->flush();
   return true;
}

bool ScanLog::beginAppend(const QString &path, QString *err)
{
   close();

   if (!QFile::exists(path))
   {
      m_err = QStringLiteral("续写目标文件不存在: %1").arg(path);
      if (err) *err = m_err;
      return false;
   }

   if (!trimTail(path, err))
      return false;

   m_f = new QFile(path);
   if (!m_f->open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text))
   {
      m_err = QStringLiteral("打开续写文件失败: %1").arg(m_f->errorString());
      delete m_f;
      m_f = nullptr;
      if (err) *err = m_err;
      return false;
   }

   m_path = path;
   return true;
}

bool ScanLog::copyTo(const QString &new_path, QString *err)
{
   if (m_f == nullptr || !m_f->isOpen())
   {
      m_err = QStringLiteral("当前没有打开的文件。");
      if (err) *err = m_err;
      return false;
   }
   if (new_path.isEmpty())
   {
      m_err = QStringLiteral("未指定文件名。");
      if (err) *err = m_err;
      return false;
   }

   /* 同一个文件是空动作。只比绝对路径, 不要求目标已存在 —— 两边都只是路径 */
   if (isCurrent(new_path))
      return true;

   /* 每一行都已经 append() 时 flush 过; 这里再 flush 一次, 保证第二个句柄读到的就是全部 */
   if (!m_f->flush())
   {
      m_err = QStringLiteral("刷新当前文件失败: %1。").arg(m_f->errorString());
      if (err) *err = m_err;
      return false;
   }

   const QDir dir = QFileInfo(new_path).absoluteDir();
   if (!dir.exists() && !dir.mkpath(QStringLiteral(".")))
   {
      m_err = QStringLiteral("新建目录失败: %1。").arg(QDir::toNativeSeparators(dir.absolutePath()));
      if (err) *err = m_err;
      return false;
   }

   /* 用 QSaveFile 复制: 写临时文件 + 提交时替换。失败时目标不会被留成半份
    * (覆盖已有文件也一样)。源文件由 m_f 开着写; 同一个进程再开一个只读句柄是允许的
    * (Qt 的 Windows 文件共享模式), 自检里钉了"复制期间源句柄一直开着"这一条。 */
   QFile src(m_path);
   if (!src.open(QIODevice::ReadOnly))
   {
      m_err = QStringLiteral("读取当前文件失败: %1。").arg(src.errorString());
      if (err) *err = m_err;
      return false;
   }

   QSaveFile dst(new_path);
   if (!dst.open(QIODevice::WriteOnly))
   {
      m_err = QStringLiteral("打开新文件失败: %1。").arg(dst.errorString());
      if (err) *err = m_err;
      return false;
   }

   while (!src.atEnd())
   {
      const QByteArray chunk = src.read(1 << 20);
      if (chunk.isEmpty())
      {
         if (src.error() != QFileDevice::NoError)
         {
            m_err = QStringLiteral("读取当前文件失败: %1。").arg(src.errorString());
            dst.cancelWriting();
            if (err) *err = m_err;
            return false;
         }
         break;
      }
      if (dst.write(chunk) != chunk.size())
      {
         m_err = QStringLiteral("写新文件失败: %1。").arg(dst.errorString());
         dst.cancelWriting();
         if (err) *err = m_err;
         return false;
      }
   }

   if (!dst.commit())
   {
      m_err = QStringLiteral("保存新文件失败: %1。").arg(dst.errorString());
      if (err) *err = m_err;
      return false;
   }

   /* 复制成功, 把写出句柄切到新文件。beginAppend 会先 close() 旧句柄; 新文件打不开就
    * 回滚到原文件 —— 两份数据都还在, 这里不能把唯一能写的句柄留在半路上。 */
   const QString old_path = m_path;
   QString e2;
   if (beginAppend(new_path, &e2))
   {
      m_err.clear();
      return true;
   }

   QString e3;
   const bool back = beginAppend(old_path, &e3);
   m_err = QStringLiteral("切换到新文件失败: %1。").arg(e2);
   if (!back)
      m_err += QStringLiteral("; 重新打开原文件也失败: %1。").arg(e3);
   if (err) *err = m_err;
   return false;
}

/* 把最后那半行切掉 (文件末尾没有换行 = 掉电时写了一半)。不切的话续写的下一个
 * 数据行会粘在它后面, 字段错位, 那一行以后的数据全废。 */
bool ScanLog::trimTail(const QString &path, QString *err)
{
   QFile probe(path);
   if (!probe.open(QIODevice::ReadOnly))
   {
      m_err = QStringLiteral("读取 %1 失败: %2").arg(path, probe.errorString());
      if (err) *err = m_err;
      return false;
   }

   const qint64 sz = probe.size();
   if (sz <= 0)
      return true;

   probe.seek(sz - 1);
   char last = 0;
   if (probe.read(&last, 1) != 1)
   {
      m_err = QStringLiteral("读 %1 的末尾失败").arg(path);
      if (err) *err = m_err;
      return false;
   }
   probe.close();

   if (last == '\n')
      return true;

   QByteArray all;
   {
      QFile r(path);
      if (!r.open(QIODevice::ReadOnly))
      {
         m_err = QStringLiteral("读取 %1 失败: %2").arg(path, r.errorString());
         if (err) *err = m_err;
         return false;
      }
      all = r.readAll();
   }

   const int cut = all.lastIndexOf('\n');   /* -1 = 整个文件都是那半行 */

   QFile w(path);
   if (!w.open(QIODevice::ReadWrite))
   {
      m_err = QStringLiteral("打开 %1 以截断尾部失败: %2").arg(path, w.errorString());
      if (err) *err = m_err;
      return false;
   }
   if (!w.resize(cut + 1))
   {
      m_err = QStringLiteral("截断 %1 失败: %2").arg(path, w.errorString());
      if (err) *err = m_err;
      return false;
   }
   w.close();
   return true;
}

bool ScanLog::append(const Row &r)
{
   if (m_f == nullptr)
   {
      m_err = QStringLiteral("当前没有打开的文件");
      return false;
   }

   std::string line = csvRowLine(r);
   if (m_f->write(line.c_str(), (qint64)line.size()) != (qint64)line.size())
   {
      m_err = QStringLiteral("写第 %1 行失败: %2").arg(m_written).arg(m_f->errorString());
      return false;
   }

   /* 每行都 flush: 崩了不丢已采的点 */
   m_f->flush();
   m_written++;
   return true;
}

void ScanLog::close()
{
   if (m_f != nullptr)
   {
      m_f->flush();
      m_f->close();
      delete m_f;
      m_f = nullptr;
   }
}

bool ScanLog::isOpen() const
{
   return m_f != nullptr && m_f->isOpen();
}

bool ScanLog::isCurrent(const QString &path) const
{
   if (m_f == nullptr || !m_f->isOpen() || m_path.isEmpty() || path.isEmpty())
      return false;

   /* 文件存在时用 canonicalFilePath (相对路径、`..`、大小写都归一);
    * 目标还不存在时退回绝对路径比较 —— 两份都只是路径, 仍然能判"是不是同一个" */
   const QFileInfo fa(m_path), fb(path);
   QString a = fa.canonicalFilePath();
   QString b = fb.canonicalFilePath();
   if (a.isEmpty())
      a = QDir::cleanPath(fa.absoluteFilePath());
   if (b.isEmpty())
      b = QDir::cleanPath(fb.absoluteFilePath());
   return QString::compare(a, b, Qt::CaseInsensitive) == 0;
}

bool readCsvText(const QString &path, std::string *text, QString *err)
{
   QFile f(path);
   if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
   {
      if (err) *err = QStringLiteral("打开 %1 失败: %2").arg(path, f.errorString());
      return false;
   }

   QByteArray raw = f.readAll();
   f.close();

   if (text != nullptr)
      text->assign(raw.constData(), (size_t)raw.size());
   return true;
}

}   /* namespace scan */
