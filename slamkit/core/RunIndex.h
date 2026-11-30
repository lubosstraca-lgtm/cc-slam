#pragma once
// slamkit: "run index" of a large point cloud (pure C++17).
//
// A SLAM cloud is stored in time order, so the points of one square tile (e.g. 6 m) form a few
// thousand runs of consecutive indices. One parallel pass over the cloud records these runs per
// tile; afterwards all points of a box (or the nearest point to a click) are found by reading only
// the runs of the tiles touched, instead of the whole cloud (10 GB clouds: milliseconds instead of
// seconds). When the cloud is not ordered (too many runs), the index gives up and every query scans
// the cloud in parallel.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace slamkit
{
class RunIndex
{
public:
	//! xyz: n x 3 packed floats, valid as long as the index is used; the index is built lazily
	RunIndex(const float* xyz, size_t n, double tile = 6.0);

	//! builds the runs now (otherwise at the first query); one parallel pass
	void build() const;
	//! the run index helps (false: the cloud is not ordered, queries scan everything)
	bool usable() const;
	double tile() const { return m_tile; }

	//! every point (index into the cloud) with x, y inside the box
	void forEachIn(double x0, double y0, double x1, double y1, const std::function<void(size_t)>& f) const;
	//! the runs [begin, end) of tile (tx, ty) = floor(x / tile), floor(y / tile); null if none or
	//! not usable
	const std::vector<std::pair<size_t, size_t>>* runsOfTile(int tx, int ty) const
	{
		if (!usable())
			return nullptr;
		auto it = m_runs.find(key(tx, ty));
		return it == m_runs.end() ? nullptr : &it->second;
	}
	//! the point nearest to q within r (3D distance); SIZE_MAX if none
	size_t nearest(const double q[3], double r) const;

private:
	static int64_t key(int tx, int ty) { return (int64_t(tx) << 32) ^ int64_t(uint32_t(ty)); }
	const float* m_xyz;
	size_t m_n;
	double m_tile;
	mutable bool m_ready = false, m_useless = false;
	mutable std::unordered_map<int64_t, std::vector<std::pair<size_t, size_t>>> m_runs;
};
} // namespace slamkit
