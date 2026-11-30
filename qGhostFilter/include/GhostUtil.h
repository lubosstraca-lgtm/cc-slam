#pragma once
// small helpers shared by the plugin UI

#include "GhostCore.h"

#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>

#include <QApplication>
#include <QMutex>
#include <QMutexLocker>
#include <QProgressDialog>
#include <QString>
#include <QThread>

#include <algorithm>
#include <atomic>
#include <functional>
#include <string>
#include <thread>
#include <vector>

namespace ghostui
{

//! the most likely GPS time field of a cloud ("Gps Time" in CloudCompare), empty if none
inline QString guessTimeField(const ccPointCloud* pc)
{
	if (!pc)
		return {};
	QString best;
	int bestScore = 0;
	for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
	{
		const QString name = QString::fromStdString(pc->getScalarFieldName(int(i)));
		QString s = name.toLower();
		s.remove(' ').remove('_').remove('-');
		int score = 0;
		if (s == "gpstime")
			score = 3;
		else if (s.contains("gps") && s.contains("time"))
			score = 2;
		else if (s == "time" || s == "timestamp" || s.contains("gps"))
			score = 1;
		if (score > bestScore)
		{
			bestScore = score;
			best = name;
		}
	}
	return best;
}

//! point clouds that can be a trajectory (have a time field), likely ones first
inline std::vector<ccPointCloud*> trajectoryCandidates(ccMainAppInterface* app, const ccPointCloud* exclude)
{
	std::vector<ccPointCloud*> out;
	ccHObject* root = app ? app->dbRootObject() : nullptr;
	if (!root)
		return out;
	ccHObject::Container all;
	root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
	for (ccHObject* e : all)
	{
		ccPointCloud* pc = ccHObjectCaster::ToPointCloud(e);
		if (pc && pc != exclude && pc->size() >= 2 && !guessTimeField(pc).isEmpty())
			out.push_back(pc);
	}
	std::stable_sort(out.begin(), out.end(), [](ccPointCloud* a, ccPointCloud* b) {
		const bool ta = a->getName().contains("traj", Qt::CaseInsensitive), tb = b->getName().contains("traj", Qt::CaseInsensitive);
		if (ta != tb)
			return ta;
		return a->size() < b->size();
	});
	return out;
}

//! runs `job` in a worker thread behind a modal progress dialog; false if cancelled or failed
inline bool runWithProgress(QWidget* parent, const QString& title, const std::function<void(const ghost::Progress&)>& job, QString& error)
{
	QProgressDialog pdlg(title, "Zrušiť", 0, 100, parent);
	pdlg.setWindowTitle("Ghosty");
	pdlg.setWindowModality(Qt::WindowModal);
	pdlg.setMinimumDuration(300);
	pdlg.setValue(0);

	std::atomic<int> pct{0};
	std::atomic<bool> cancel{false}, done{false};
	QMutex mtx;
	std::string stage;
	std::string err;
	ghost::Progress progress = [&](const char* s, double f) {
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

} // namespace ghostui
