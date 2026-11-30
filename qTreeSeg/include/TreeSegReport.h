#pragma once

#include "TreeSegCore.h"
#include "TreeSegDxf.h"

#include <QString>

//! Slovak description of QC flags
QString qcTextSk(uint32_t flags);

//! PDF report: summary, histograms, map, tree table, quality control
bool writePdfReport(const QString& path, const treeseg::Analysis& a, const treeseg::CoordTransform& toGlobal, const QString& cloudName, QString& error);
