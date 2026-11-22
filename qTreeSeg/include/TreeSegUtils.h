#pragma once

#include "TreeSegCore.h"

#include <QString>

#include <functional>
#include <memory>

class ccPointCloud;
class QWidget;
namespace CCCoreLib
{
class ScalarField;
}

//! diagnostic log (%TEMP%/TreeSeg_log.txt)
void diagLog(const QString& line);

//! CloudCompare API compatibility: scalar fields are raw pointers up to 2.14.alpha and shared
//! pointers from 2.14.beta; the plugin works with raw pointers (the cloud keeps ownership)
template <class T> inline T* rawPtr(T* p) { return p; }
template <class T> inline T* rawPtr(const std::shared_ptr<T>& p) { return p.get(); }

//! scalar field by name (nullptr if missing)
CCCoreLib::ScalarField* getSF(ccPointCloud* pc, const char* name);

//! Runs job(progress) in a worker thread while the GUI shows a progress dialog.
//! Returns false if cancelled or failed ('error' is then filled for failures).
bool runWithProgress(QWidget* parent, const QString& title, const std::function<void(const treeseg::ProgressFn&)>& job, QString& error);

//! segmentation parameters as last used in the segmentation dialog
treeseg::Params savedSegmentationParams(QWidget* parent);
