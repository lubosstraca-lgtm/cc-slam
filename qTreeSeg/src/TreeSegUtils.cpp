#include "TreeSegUtils.h"
#include "TreeSegDialog.h"

#include <ccPointCloud.h>

#include <QApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QMutex>
#include <QMutexLocker>
#include <QProgressDialog>
#include <QTextStream>
#include <QThread>

#include <atomic>
#include <thread>

// diagnostic log (%TEMP%/TreeSeg_log.txt), flushed after every line
void diagLog(const QString& line)
{
	static QMutex m;
	QMutexLocker lk(&m);
	QFile f(QDir::temp().filePath("TreeSeg_log.txt"));
	if (f.open(QIODevice::Append | QIODevice::Text))
	{
		QTextStream(&f) << QDateTime::currentDateTime().toString("yyyy-MM-dd hh:mm:ss.zzz") << "  " << line << "\n";
		f.flush();
	}
}

CCCoreLib::ScalarField* getSF(ccPointCloud* pc, const char* name)
{
	int idx = pc->getScalarFieldIndexByName(name);
	if (idx < 0) // e.g. 'intensity' from PLY / text files
		for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
			if (QString::fromStdString(pc->getScalarFieldName(int(i))).compare(QString(name), Qt::CaseInsensitive) == 0)
			{
				idx = int(i);
				break;
			}
	return idx >= 0 ? rawPtr(pc->getScalarField(idx)) : nullptr;
}

// Runs job(progress) in a worker thread while the GUI shows a progress dialog.
// Returns false if cancelled. Exceptions are reported in 'error'.
bool runWithProgress(QWidget* parent, const QString& title, const std::function<void(const treeseg::ProgressFn&)>& job, QString& error)
{
	QProgressDialog pdlg(title, "Zrušiť", 0, 100, parent);
	pdlg.setWindowTitle("TreeSeg");
	pdlg.setWindowModality(Qt::WindowModal);
	pdlg.setMinimumDuration(0);
	pdlg.setValue(0);

	std::atomic<int> pct{0};
	std::atomic<bool> cancel{false}, done{false};
	QMutex msgMutex;
	std::string msg;
	std::string err;
	treeseg::ProgressFn progress = [&](int p, const std::string& m) {
		pct = p;
		{
			QMutexLocker lk(&msgMutex);
			if (m != msg)
				diagLog(QString("  [%1%] %2").arg(p).arg(QString::fromStdString(m)));
			msg = m;
		}
		return !cancel.load();
	};
	std::thread worker([&]() {
		try
		{
			job(progress);
		}
		catch (const std::bad_alloc&)
		{
			err = "Nedostatok pamäte (skús väčší voxel alebo menší výrez)";
		}
		catch (const std::exception& e)
		{
			err = std::string("Chyba: ") + e.what();
		}
		catch (...)
		{
			err = "Neznáma chyba";
		}
		done = true;
	});
	while (!done)
	{
		{
			QMutexLocker lk(&msgMutex);
			pdlg.setLabelText(QString("%1\n%2").arg(title, QString::fromStdString(msg)));
		}
		pdlg.setValue(std::min(99, pct.load()));
		QApplication::processEvents(QEventLoop::AllEvents, 50);
		if (pdlg.wasCanceled())
			cancel = true;
		QThread::msleep(30);
	}
	worker.join();
	pdlg.close();
	error = QString::fromStdString(err);
	return !cancel.load() && err.empty();
}

treeseg::Params savedSegmentationParams(QWidget* parent)
{
	TreeSegDialog dlg(parent); // loads the stored settings, never shown
	return dlg.params();
}
