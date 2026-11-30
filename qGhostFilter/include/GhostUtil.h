#pragma once
// small helpers shared by the plugin UI

#include "GhostCore.h"
#include "CloudUtil.h"
#include "RunProgress.h"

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
// shared with the other SLAM plugins (slamkit/cc/CloudUtil.h, RunProgress.h)
using slamkit::guessTimeField;

inline std::vector<ccPointCloud*> trajectoryCandidates(ccMainAppInterface* app, const ccPointCloud* exclude)
{
	return slamkit::trajectoryCandidates(app, {exclude});
}

inline bool runWithProgress(QWidget* parent, const QString& title, const std::function<void(const ghost::Progress&)>& job, QString& error)
{
	return slamkit::runWithProgress(parent, title, job, error, "Ghosty");
}

} // namespace ghostui
