#pragma once
// slamkit: helpers for clouds, GPS time and trajectories in CloudCompare (header only)

#include "CCCompat.h"
#include "Trajectory.h"

#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>

#include <QString>

#include <algorithm>
#include <vector>

namespace slamkit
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

//! the selected point clouds
inline std::vector<ccPointCloud*> selectedClouds(ccMainAppInterface* app)
{
	std::vector<ccPointCloud*> clouds;
	if (app)
		for (ccHObject* e : app->getSelectedEntities())
			if (e && e->isA(CC_TYPES::POINT_CLOUD))
				clouds.push_back(ccHObjectCaster::ToPointCloud(e));
	return clouds;
}

//! point clouds of the DB that can be a trajectory, likely ones first (name with "traj", then the
//! smaller ones). needTime: only clouds with a GPS time field, otherwise any cloud with a scalar field
inline std::vector<ccPointCloud*> trajectoryCandidates(ccMainAppInterface* app, const std::vector<const ccPointCloud*>& exclude,
                                                       bool needTime = true)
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
		if (!pc || pc->size() < 2 || std::find(exclude.begin(), exclude.end(), pc) != exclude.end())
			continue;
		if (needTime ? guessTimeField(pc).isEmpty() : pc->getNumberOfScalarFields() == 0)
			continue;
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

//! the trajectory cloud `traj` (time field `timeField`, empty = guessed) in the LOCAL frame of
//! `frame` (both clouds may have different global shifts). prepare = sort / clean (Trajectory::prepare)
inline bool loadTrajectory(const ccPointCloud* traj, QString timeField, const ccPointCloud* frame, Trajectory& T, bool prepare = true)
{
	T = Trajectory{};
	if (!traj || !frame)
		return false;
	if (timeField.isEmpty())
		timeField = guessTimeField(traj);
	CCCoreLib::ScalarField* sf = cccompat::sfByName(traj, timeField.toStdString());
	if (!sf)
		return false;
	const unsigned m = traj->size();
	T.t.resize(m), T.x.resize(m), T.y.resize(m), T.z.resize(m);
	for (unsigned i = 0; i < m; ++i)
	{
		const CCVector3d L = frame->toLocal3d(traj->toGlobal3d(*traj->getPoint(i)));
		T.t[i] = sf->getValue(i);
		T.x[i] = L.x, T.y[i] = L.y, T.z[i] = L.z;
	}
	return prepare ? T.prepare() : m >= 2;
}

} // namespace slamkit
