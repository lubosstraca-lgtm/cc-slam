#pragma once
// slamkit: version line of a plugin build (commit and date come from slamkit.cmake / CI)

#include <QString>

#ifndef SLAMKIT_GIT_SHA
#define SLAMKIT_GIT_SHA "local"
#endif

namespace slamkit
{
//! e.g. "build a1b2c3d, 01.12.2026 (CloudCompare 2.14.beta)"
inline QString buildInfo()
{
	QString d = QStringLiteral(__DATE__); // "Dec  1 2026"
#if defined(SLAMKIT_CC_LABEL)
	const char* cc = SLAMKIT_CC_LABEL;
#elif defined(SLAMKIT_CC_SHARED_SF)
	const char* cc = "2.14.beta";
#else
	const char* cc = "2.14.alpha";
#endif
	return QString("build %1, %2 (CloudCompare %3)").arg(QString(SLAMKIT_GIT_SHA).left(7), d.simplified(), cc);
}
} // namespace slamkit
