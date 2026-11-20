#pragma once

#include "TreeSegCore.h"

#include <QString>

#include <functional>

class ccPointCloud;
class QWidget;
namespace CCCoreLib
{
class ScalarField;
}

//! diagnostic log (%TEMP%/TreeSeg_log.txt)
void diagLog(const QString& line);

//! scalar field by name (nullptr if missing)
CCCoreLib::ScalarField* getSF(ccPointCloud* pc, const char* name);

//! Runs job(progress) in a worker thread while the GUI shows a progress dialog.
//! Returns false if cancelled or failed ('error' is then filled for failures).
bool runWithProgress(QWidget* parent, const QString& title, const std::function<void(const treeseg::ProgressFn&)>& job, QString& error);

//! segmentation parameters as last used in the segmentation dialog
treeseg::Params savedSegmentationParams(QWidget* parent);
