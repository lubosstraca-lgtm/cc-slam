#pragma once
// slamkit: a long job in a worker thread behind a modal progress dialog (header only)

#include "Progress.h"

#include <QApplication>
#include <QMutex>
#include <QMutexLocker>
#include <QProgressDialog>
#include <QString>
#include <QThread>

#include <algorithm>
#include <atomic>
#include <functional>
#include <new>
#include <stdexcept>
#include <string>
#include <thread>

namespace slamkit
{

//! runs `job` in a worker thread behind a modal progress dialog; false if cancelled or failed
inline bool runWithProgress(QWidget* parent, const QString& title, const std::function<void(const Progress&)>& job, QString& error,
                            const QString& windowTitle = QString())
{
	QProgressDialog pdlg(title, "Zrušiť", 0, 100, parent);
	pdlg.setWindowTitle(windowTitle.isEmpty() ? title : windowTitle);
	pdlg.setWindowModality(Qt::WindowModal);
	pdlg.setMinimumDuration(300);
	pdlg.setValue(0);

	std::atomic<int> pct{0};
	std::atomic<bool> cancel{false}, done{false};
	QMutex mtx;
	std::string stage;
	std::string err;
	Progress progress = [&](const char* s, double f) {
		pct = int(f * 100.0);
		{
			QMutexLocker lk(&mtx);
			stage = s;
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
			err = "Nedostatok pamäte";
		}
		catch (const std::exception& e)
		{
			err = std::string("Chyba: ") + e.what();
		}
		catch (const Cancelled&)
		{
			cancel = true;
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
			QMutexLocker lk(&mtx);
			pdlg.setLabelText(QString("%1\n%2").arg(title, QString::fromStdString(stage)));
		}
		pdlg.setValue(std::min(99, pct.load()));
		QApplication::processEvents(QEventLoop::AllEvents, 50);
		if (pdlg.wasCanceled())
			cancel = true;
		QThread::msleep(20);
	}
	worker.join();
	pdlg.close();
	error = QString::fromStdString(err);
	return !cancel.load() && err.empty();
}

} // namespace slamkit
