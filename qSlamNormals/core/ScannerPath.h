#pragma once
// scanner position of every point, shared by both normal engines (internal header of qSlamNormals/core):
// interpolated trajectory, stand-in positions from GPS-time bins, or no position at all (free-space test)

#include "SlamNormalsCore.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

namespace slamnrm
{
struct Traj
{
	std::vector<double> t, x, y, z;
	//! a trajectory joined from several scans (merged in CloudCompare: one after another): its parts, each
	//! interpolated on its own - their times may overlap (scans of different days in GPS week seconds...), the
	//! part nearest the point is used
	std::vector<Traj> parts;
	bool fromInput(const Trajectory& in)
	{
		const size_t m = in.t.size();
		if (m < 2 || in.x.size() != m || in.y.size() != m || in.z.size() != m)
			return false;
		parts.clear();
		{
			// parts (one per scan): every sample, in time order, joins the part it continues - the one whose last
			// sample is at most 2 s before it and nearest in space (within 0.5 m + 10 m/s); none: a new part.
			// Works whether the merged trajectory keeps the scans one after another or is sorted by time.
			std::vector<size_t> o(m);
			std::iota(o.begin(), o.end(), size_t(0));
			std::stable_sort(o.begin(), o.end(), [&](size_t a, size_t b) { return in.t[a] < in.t[b]; });
			struct Track
			{
				std::vector<size_t> idx;
			};
			std::vector<Track> tracks;
			for (size_t k : o)
			{
				int best = -1;
				double bd = 1e300;
				for (size_t j = 0; j < tracks.size(); ++j)
				{
					const size_t l = tracks[j].idx.back();
					const double dt = in.t[k] - in.t[l];
					if (dt < 0 || dt > 2.0)
						continue;
					const double d = std::hypot(in.x[k] - in.x[l], in.y[k] - in.y[l], in.z[k] - in.z[l]);
					if (d <= 0.5 + 10.0 * dt && d < bd)
						bd = d, best = int(j);
				}
				if (best < 0)
					tracks.push_back({{k}});
				else
					tracks[size_t(best)].idx.push_back(k);
			}
			for (const Track& tk : tracks)
			{
				if (tk.idx.size() < 10)
					continue;
				Trajectory sub;
				for (size_t i : tk.idx)
					sub.t.push_back(in.t[i]), sub.x.push_back(in.x[i]), sub.y.push_back(in.y[i]), sub.z.push_back(in.z[i]);
				Traj T;
				if (T.fromSorted(sub))
					parts.push_back(std::move(T));
			}
			if (parts.size() < 2)
				parts.clear();
		}
		std::vector<size_t> o(m);
		std::iota(o.begin(), o.end(), size_t(0));
		std::sort(o.begin(), o.end(), [&](size_t a, size_t b) { return in.t[a] < in.t[b]; });
		t.resize(m), x.resize(m), y.resize(m), z.resize(m);
		for (size_t i = 0; i < m; ++i)
		{
			t[i] = in.t[o[i]];
			x[i] = in.x[o[i]];
			y[i] = in.y[o[i]];
			z[i] = in.z[o[i]];
		}
		return t.back() > t.front();
	}
	//! a part from samples already in time order
	bool fromSorted(const Trajectory& in)
	{
		t = in.t, x = in.x, y = in.y, z = in.z;
		return t.size() >= 2 && t.back() > t.front();
	}
	//! points of the merged cloud in their order: where they form runs of one scan (the cloud's time restarts at
	//! each scan), the part of each run - then a point takes its own scan's scanner, not just the nearest one
	std::vector<std::pair<size_t, int>> runs; //!< (first point index, part) sorted
	void pointRuns(const Input& in)
	{
		runs.clear();
		if (parts.empty() || in.n < 1000)
			return;
		// runs: cut where the time goes back by more than 2 s; useful only if there are few of them
		std::vector<size_t> cut{0};
		double prev = in.time(0);
		for (size_t i = 1; i < in.n; ++i)
		{
			const double q = in.time(i);
			if (q < prev - 2.0)
			{
				cut.push_back(i);
				if (cut.size() > 64)
					return; // not in scan order
			}
			prev = q;
		}
		cut.push_back(in.n);
		if (cut.size() < 3)
			return;
		for (size_t c = 0; c + 1 < cut.size(); ++c)
		{
			const size_t b = cut[c], e = cut[c + 1];
			// the part that fits the run best: the median distance of up to 400 of its points to its scanner
			int bestP = -1;
			double best = 1e300;
			for (size_t j = 0; j < parts.size(); ++j)
			{
				std::vector<double> ds;
				const size_t step = std::max<size_t>(1, (e - b) / 400);
				size_t outside = 0;
				for (size_t i = b; i < e; i += step)
				{
					const double q = in.time(i);
					if (q < parts[j].t.front() - 1.0 || q > parts[j].t.back() + 1.0)
					{
						++outside;
						continue;
					}
					double sc[3];
					parts[j].at(q, sc);
					ds.push_back(std::hypot(sc[0] - in.xyz[3 * i], sc[1] - in.xyz[3 * i + 1], sc[2] - in.xyz[3 * i + 2]));
				}
				if (ds.size() < 3 * outside || ds.empty())
					continue;
				std::nth_element(ds.begin(), ds.begin() + std::ptrdiff_t(ds.size() / 2), ds.end());
				if (ds[ds.size() / 2] < best)
					best = ds[ds.size() / 2], bestP = int(j);
			}
			runs.push_back({b, bestP});
		}
	}
	//! the scanner at time q for the point p (index i): its run's scan when known, else the part whose time span
	//! holds q (+-1 s) nearest to p
	void at(double q, double s[3], const float* p, size_t i = size_t(-1)) const
	{
		if (parts.empty() || !p)
		{
			at(q, s);
			return;
		}
		if (!runs.empty() && i != size_t(-1))
		{
			auto it = std::upper_bound(runs.begin(), runs.end(), std::make_pair(i, std::numeric_limits<int>::max()));
			const int part = it == runs.begin() ? -1 : std::prev(it)->second;
			if (part >= 0 && q >= parts[size_t(part)].t.front() - 1.0 && q <= parts[size_t(part)].t.back() + 1.0)
			{
				parts[size_t(part)].at(q, s);
				return;
			}
		}
		double best = 1e300;
		const Traj* bestT = nullptr;
		for (const Traj& T : parts)
			if (q >= T.t.front() - 1.0 && q <= T.t.back() + 1.0)
			{
				double c[3];
				T.at(q, c);
				const double d = std::hypot(c[0] - p[0], c[1] - p[1], c[2] - p[2]);
				if (d < best)
					best = d, bestT = &T, s[0] = c[0], s[1] = c[1], s[2] = c[2];
			}
		if (!bestT)
			at(q, s);
	}
	//! linear interpolation, clamped at the ends (like numpy.interp)
	void at(double q, double s[3]) const
	{
		if (q <= t.front())
		{
			s[0] = x.front(), s[1] = y.front(), s[2] = z.front();
			return;
		}
		if (q >= t.back())
		{
			s[0] = x.back(), s[1] = y.back(), s[2] = z.back();
			return;
		}
		size_t j = size_t(std::upper_bound(t.begin(), t.end(), q) - t.begin());
		size_t i = j - 1;
		double dt = t[j] - t[i];
		double a = dt > 0 ? (q - t[i]) / dt : 0.0;
		s[0] = x[i] + a * (x[j] - x[i]);
		s[1] = y[i] + a * (y[j] - y[i]);
		s[2] = z[i] + a * (z[j] - z[i]);
	}
};

//! GPS-time units per second (1, 1e3, 1e6 or 1e9), from the point rate of the scan: `total` points of the cloud,
//! `time(i)` of m of them. A lidar gives 10^4..10^6 points a second, so only one of the units fits.
double timeUnitsPerSecond(const std::function<double(size_t)>& time, size_t m, size_t total);

//! no trajectory, but GPS time: the points captured within half a second surround the scanner (a rotating lidar
//! sweeps all around it), so their centroid is a usable stand-in for its position. W = m points with time(i),
//! `total` = points of the whole cloud they stand for. False when the times do not give at least 10 positions.
bool pathFromBins(const float* W, size_t m, const std::function<double(size_t)>& time, size_t total, Traj& tr, Report& rep);

//! neither trajectory nor time: normals N (m x 3) of the points W are turned to the empty side of the surface;
//! cosv = weight of the evidence, 0..1
void orientByFreeSpace(const float* W, size_t m, float* N, float* cosv, int threads, const Progress& progress);

double percentile(std::vector<double> v, double p);
} // namespace slamnrm
