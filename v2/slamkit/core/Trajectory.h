#pragma once
// slamkit: scanner trajectory (positions over GPS time) and interpolation (pure C++17)

#include <cstddef>
#include <vector>

namespace slamkit
{
//! scanner trajectory: positions over time, in the local frame of the cloud
struct Trajectory
{
	std::vector<double> t, x, y, z;
	//! a gap longer than this (time units) is not interpolated; set by prepare()
	double maxGap = 0.0;

	//! sorts by time, drops duplicate times and non-finite samples, sets maxGap (20x the median
	//! step); false if < 2 poses
	bool prepare();
	//! interpolated position at time tq (after prepare()); hint speeds up nearly ordered queries;
	//! false outside the time range or in a gap
	bool poseAt(double tq, size_t& hint, double out[3]) const;
	size_t size() const { return t.size(); }
};
} // namespace slamkit
