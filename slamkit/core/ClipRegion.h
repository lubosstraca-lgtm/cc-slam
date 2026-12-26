#pragma once
// slamkit: temporary clip of a cloud by an outline ("orez útvarom"), pure C++17.
//
// An outline drawn on the screen (or taken from a polyline) is swept through the whole cloud: along the
// viewing direction, or straight up and down for an outline on the map. Both are one projective mapping of
// a 3D point to the plane of the outline:
//   u = (m0 m1 m2 m3) . (P, 1) / w,  v = (m4 .. m7) . (P, 1) / w,  w = (m8 .. m11) . (P, 1)  (w > 0: in front of the eye)

#include "Parallel.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <vector>

namespace slamkit
{
struct ClipPrism
{
	std::array<double, 12> m{{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1}};
	std::vector<std::array<double, 2>> poly; //!< the outline, closed by itself
	double margin = 0;                       //!< points up to this distance outside the outline belong to it too

	//! the same prism for points p given as P = p * scale + shift
	ClipPrism forLocal(double scale, const double shift[3]) const
	{
		ClipPrism q = *this;
		for (size_t r = 0; r < 12; r += 4)
		{
			q.m[r + 3] = m[r] * shift[0] + m[r + 1] * shift[1] + m[r + 2] * shift[2] + m[r + 3];
			for (size_t c = 0; c < 3; ++c)
				q.m[r + c] = m[r + c] * scale;
		}
		q.prepare();
		return q;
	}

	void prepare()
	{
		m_u0 = m_v0 = std::numeric_limits<double>::max();
		m_u1 = m_v1 = -m_u0;
		for (const auto& p : poly)
		{
			m_u0 = std::min(m_u0, p[0] - margin), m_u1 = std::max(m_u1, p[0] + margin);
			m_v0 = std::min(m_v0, p[1] - margin), m_v1 = std::max(m_v1, p[1] + margin);
		}
	}

	//! (after prepare())
	bool contains(double x, double y, double z) const
	{
		const double w = m[8] * x + m[9] * y + m[10] * z + m[11];
		if (!(w > 0))
			return false;
		const double u = (m[0] * x + m[1] * y + m[2] * z + m[3]) / w;
		if (!(u >= m_u0 && u <= m_u1))
			return false;
		const double v = (m[4] * x + m[5] * y + m[6] * z + m[7]) / w;
		if (!(v >= m_v0 && v <= m_v1))
			return false;
		bool in = false;
		const size_t n = poly.size();
		for (size_t i = 0, j = n - 1; i < n; j = i++)
		{
			const auto &a = poly[i], &b = poly[j];
			if ((a[1] > v) != (b[1] > v) && u < (b[0] - a[0]) * (v - a[1]) / (b[1] - a[1]) + a[0])
				in = !in;
		}
		if (in || margin <= 0)
			return in;
		for (size_t i = 0, j = n - 1; i < n; j = i++)
		{
			const double ex = poly[i][0] - poly[j][0], ey = poly[i][1] - poly[j][1], L = ex * ex + ey * ey;
			double t = L > 0 ? ((u - poly[j][0]) * ex + (v - poly[j][1]) * ey) / L : 0;
			t = std::max(0.0, std::min(1.0, t));
			const double dx = u - poly[j][0] - t * ex, dy = v - poly[j][1] - t * ey;
			if (dx * dx + dy * dy <= margin * margin)
				return true;
		}
		return false;
	}

private:
	double m_u0 = 0, m_u1 = 0, m_v0 = 0, m_v1 = 0;
};

//! an outline drawn inside other clips: only what all of `within` together left visible
struct ClipRegion
{
	ClipPrism prism;
	std::vector<ClipRegion> within; //!< empty = the whole cloud

	ClipRegion forLocal(double scale, const double shift[3]) const
	{
		ClipRegion r;
		r.prism = prism.forLocal(scale, shift);
		for (const ClipRegion& w : within)
			r.within.push_back(w.forLocal(scale, shift));
		return r;
	}
	bool contains(double x, double y, double z) const
	{
		if (!prism.contains(x, y, z))
			return false;
		for (const ClipRegion& w : within)
			if (w.contains(x, y, z))
				return true;
		return within.empty();
	}
};

//! the clips switched on, in the coordinates of one cloud. Visible: inside any "keep", outside every "hide".
struct ClipSet
{
	std::vector<ClipRegion> keep, hide;
	double bottom = -std::numeric_limits<double>::max(), top = std::numeric_limits<double>::max(); //!< height clip

	bool visible(double x, double y, double z) const
	{
		if (z < bottom || z > top)
			return false;
		bool in = keep.empty();
		for (size_t i = 0; !in && i < keep.size(); ++i)
			in = keep[i].contains(x, y, z);
		for (size_t i = 0; in && i < hide.size(); ++i)
			in = !hide[i].contains(x, y, z);
		return in;
	}
};

struct ClipCount
{
	size_t visible = 0;
	float lo[3] = {0, 0, 0}, hi[3] = {0, 0, 0}; //!< box of the visible points
};

//! sets `bit` in flags[i] of every point hidden by the clips and clears it in the others (the other bits stay).
//! Points with any other bit set (hidden by a tool) are not counted as visible.
inline ClipCount markClipped(const float* xyz, size_t n, const ClipSet& clips, uint8_t bit, uint8_t* flags, int threads)
{
	ClipCount out;
	std::mutex mx;
	parallelFor(n, threads, "", Progress(), [&](size_t b, size_t e) {
		size_t cnt = 0;
		float lo[3] = {std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
		float hi[3] = {-lo[0], -lo[1], -lo[2]};
		for (size_t i = b; i < e; ++i)
		{
			const float* p = xyz + 3 * i;
			if (!clips.visible(p[0], p[1], p[2]))
			{
				flags[i] = uint8_t(flags[i] | bit);
				continue;
			}
			flags[i] = uint8_t(flags[i] & ~bit);
			if (flags[i])
				continue;
			++cnt;
			for (int d = 0; d < 3; ++d)
				lo[d] = std::min(lo[d], p[d]), hi[d] = std::max(hi[d], p[d]);
		}
		if (!cnt)
			return;
		std::lock_guard<std::mutex> g(mx);
		for (int d = 0; d < 3; ++d)
		{
			out.lo[d] = out.visible ? std::min(out.lo[d], lo[d]) : lo[d];
			out.hi[d] = out.visible ? std::max(out.hi[d], hi[d]) : hi[d];
		}
		out.visible += cnt;
	});
	return out;
}

//! convex hull (counter-clockwise) of 2D points
inline std::vector<std::array<double, 2>> convexHull(std::vector<std::array<double, 2>> p)
{
	std::sort(p.begin(), p.end());
	p.erase(std::unique(p.begin(), p.end()), p.end());
	if (p.size() < 3)
		return p;
	std::vector<std::array<double, 2>> h(2 * p.size());
	size_t k = 0;
	auto turn = [&](const std::array<double, 2>& c) {
		return (h[k - 1][0] - h[k - 2][0]) * (c[1] - h[k - 2][1]) - (h[k - 1][1] - h[k - 2][1]) * (c[0] - h[k - 2][0]);
	};
	for (const auto& c : p)
	{
		while (k >= 2 && turn(c) <= 0)
			--k;
		h[k++] = c;
	}
	const size_t t = k + 1;
	for (size_t i = p.size() - 1; i-- > 0;)
	{
		while (k >= t && turn(p[i]) <= 0)
			--k;
		h[k++] = p[i];
	}
	h.resize(k - 1);
	return h;
}

inline double polygonArea(const std::vector<std::array<double, 2>>& p)
{
	double a = 0;
	for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
		a += (p[j][0] - p[0][0]) * (p[i][1] - p[0][1]) - (p[i][0] - p[0][0]) * (p[j][1] - p[0][1]);
	return a < 0 ? -a / 2 : a / 2;
}
} // namespace slamkit
