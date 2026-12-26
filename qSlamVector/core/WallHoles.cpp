#include "WallHoles.h"

#include <algorithm>
#include <cmath>

namespace edgecore
{
namespace
{
inline double dotv(const double a[3], const double b[3])
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
} // namespace

bool WallImage::setFrame(const Index& idx, const Plane& wall)
{
	const double* n = wall.n;
	const double l = std::hypot(n[0], n[1]);
	if (!wall.ok || wall.members.size() < 30 || std::fabs(n[2]) > 0.5 || !(l > 0))
		return false;
	m_u[0] = -n[1] / l, m_u[1] = n[0] / l, m_u[2] = 0;
	m_v[0] = n[1] * m_u[2] - n[2] * m_u[1], m_v[1] = n[2] * m_u[0] - n[0] * m_u[2], m_v[2] = n[0] * m_u[1] - n[1] * m_u[0];
	for (int k = 0; k < 3; ++k)
		m_n[k] = n[k], m_o[k] = wall.c[k];
	m_tol = std::max(0.02, 2.0 * wall.rms);
	m_a0 = m_b0 = 1e300, m_a1 = m_b1 = -1e300;
	for (uint32_t i : wall.members)
	{
		double a, b, d;
		toWall(idx.xyz() + 3 * size_t(i), a, b, d);
		m_a0 = std::min(m_a0, a), m_a1 = std::max(m_a1, a), m_b0 = std::min(m_b0, b), m_b1 = std::max(m_b1, b);
	}
	return true;
}

void WallImage::toWall(const float P[3], double& u, double& v, double& d) const
{
	const double q[3] = {P[0] - m_o[0], P[1] - m_o[1], P[2] - m_o[2]};
	u = dotv(q, m_u), v = dotv(q, m_v), d = dotv(q, m_n);
}

Vertex WallImage::toCloud(double u, double v) const
{
	return Vertex{m_o[0] + u * m_u[0] + v * m_v[0], m_o[1] + u * m_u[1] + v * m_v[1], m_o[2] + u * m_u[2] + v * m_v[2]};
}

void WallImage::setPoints(std::vector<std::array<float, 2>> uv)
{
	m_pts = std::move(uv);
	m_cell = 0.04;
	while ((m_a1 - m_a0) / m_cell * ((m_b1 - m_b0) / m_cell) > 2.5e7)
		m_cell *= 2;
	m_w = std::max(1, int((m_a1 - m_a0) / m_cell) + 1), m_h = std::max(1, int((m_b1 - m_b0) / m_cell) + 1);
	std::vector<uint32_t> count(size_t(m_w) * size_t(m_h), 0);
	for (const auto& q : m_pts)
	{
		const double i = (q[0] - m_a0) / m_cell, j = (q[1] - m_b0) / m_cell;
		if (i >= 0 && j >= 0 && i < m_w && j < m_h)
			++count[size_t(int(j)) * size_t(m_w) + size_t(int(i))];
	}
	// a cell belongs to the wall when it has at least a tenth of the usual number of points
	std::vector<uint32_t> some;
	for (uint32_t c : count)
		if (c)
			some.push_back(c);
	uint32_t need = 1;
	if (!some.empty())
	{
		std::nth_element(some.begin(), some.begin() + std::ptrdiff_t(some.size() / 2), some.end());
		need = std::max(1u, some[some.size() / 2] / 10);
	}
	m_occ.resize(count.size());
	for (size_t k = 0; k < count.size(); ++k)
		m_occ[k] = count[k] >= need;
	// single empty cells between filled ones are gaps of the sampling
	const std::vector<uint8_t> o(m_occ);
	for (int j = 1; j + 1 < m_h; ++j)
		for (int i = 1; i + 1 < m_w; ++i)
		{
			const size_t k = size_t(j) * size_t(m_w) + size_t(i);
			if (!o[k] && ((o[k - 1] && o[k + 1]) || (o[k - size_t(m_w)] && o[k + size_t(m_w)])))
				m_occ[k] = 1;
		}
}

bool WallImage::holeAt(double u, double v, double minSize, Opening& out) const
{
	const int ci = int(std::floor((u - m_a0) / m_cell)), cj = int(std::floor((v - m_b0) / m_cell));
	if (m_occ.empty() || ci < 0 || cj < 0 || ci >= m_w || cj >= m_h)
		return false;
	// the click may hit a stray point: an empty cell beside it
	int si = -1, sj = -1, best = 1000;
	for (int dj = -2; dj <= 2; ++dj)
		for (int di = -2; di <= 2; ++di)
		{
			const int i = ci + di, j = cj + dj, r = di * di + dj * dj;
			if (i >= 0 && j >= 0 && i < m_w && j < m_h && r < best && !filled(i, j))
				best = r, si = i, sj = j;
		}
	if (si < 0)
		return false;
	// share of a row / column of cells taken by the wall
	auto column = [&](int i, int j0, int j1) {
		int c = 0;
		for (int j = j0; j <= j1; ++j)
			c += filled(i, j);
		return double(c) / double(j1 - j0 + 1);
	};
	auto row = [&](int j, int i0, int i1) {
		int c = 0;
		for (int i = i0; i <= i1; ++i)
			c += filled(i, j);
		return double(c) / double(i1 - i0 + 1);
	};
	const double kWall = 0.35;
	int i0 = si, i1 = si, j0 = sj, j1 = sj;
	// a side moves on while the next strip is mostly empty; up to three filled strips (12 cm) are crossed when the hole goes on
	// behind them (stray points, a glazing bar)
	auto step = [&](int side) {
		for (int k = 1; k <= 4; ++k)
		{
			double f = 1;
			switch (side)
			{
			case S_LEFT:
				f = i0 - k >= 0 ? column(i0 - k, j0, j1) : 1;
				break;
			case S_RIGHT:
				f = i1 + k < m_w ? column(i1 + k, j0, j1) : 1;
				break;
			case S_BOTTOM:
				f = j0 - k >= 0 ? row(j0 - k, i0, i1) : 1;
				break;
			default:
				f = j1 + k < m_h ? row(j1 + k, i0, i1) : 1;
			}
			if (f >= kWall)
				continue;
			if (side == S_LEFT)
				i0 -= k;
			else if (side == S_RIGHT)
				i1 += k;
			else if (side == S_BOTTOM)
				j0 -= k;
			else
				j1 += k;
			return true;
		}
		return false;
	};
	for (bool moved = true; moved;)
	{
		moved = false;
		for (int s = 0; s < 4; ++s)
			moved = step(s) || moved;
	}
	if (i0 == 0 || i1 == m_w - 1 || j1 == m_h - 1)
		return false; // open to the side or upwards: past the end of the wall, not an opening in it
	out = Opening{};
	out.u0 = m_a0 + i0 * m_cell, out.u1 = std::min(m_a1, m_a0 + (i1 + 1) * m_cell);
	out.v0 = m_b0 + j0 * m_cell, out.v1 = std::min(m_b1, m_b0 + (j1 + 1) * m_cell);
	if (out.u1 - out.u0 < minSize || out.v1 - out.v0 < minSize)
		return false;
	if (out.v0 - m_b0 < 0.10)
		out.v0 = m_b0; // a door goes down to the foot of the wall
	snapAll(out, 2.0 * m_cell);
	finish(out);
	return true;
}

double WallImage::snap(Side s, double at, double lo, double hi, double reach) const
{
	const bool vertical = s == S_LEFT || s == S_RIGHT;  // the side is a vertical line: its position is u
	const double dir = s == S_LEFT || s == S_BOTTOM ? 1.0 : -1.0; // from the wall into the hole
	const double cut = 0.1 * (hi - lo); // the corners belong to the neighbouring sides
	lo += cut, hi -= cut;
	if (!(hi - lo > 0.05))
		return at;
	const double bin = 0.01, look = 0.04;
	const int half = int(std::ceil((reach + look) / bin)), nb = 2 * half + 1;
	const int rows = std::min(4000, std::max(1, int((hi - lo) / 0.03)));
	// x = distance from `at`, positive into the hole; which rows have a wall point in which bin
	std::vector<uint8_t> has(size_t(nb) * size_t(rows), 0);
	struct Near
	{
		float x;
		int row;
	};
	std::vector<Near> pts;
	for (const auto& q : m_pts)
	{
		const double w = vertical ? q[1] : q[0], x = ((vertical ? q[0] : q[1]) - at) * dir;
		if (w < lo || w >= hi || std::fabs(x) >= reach + look)
			continue;
		const int r = std::min(rows - 1, int((w - lo) / (hi - lo) * rows));
		has[size_t(r) * size_t(nb) + size_t(int(std::floor(x / bin)) + half)] = 1;
		pts.push_back({float(x), r});
	}
	std::vector<double> share(size_t(nb), 0.0);
	for (int r = 0; r < rows; ++r)
		for (int b = 0; b < nb; ++b)
			share[size_t(b)] += has[size_t(r) * size_t(nb) + size_t(b)] / double(rows);
	const int w = int(look / bin + 0.5), rb = int(reach / bin);
	double wall = 0;
	for (double f : share)
		wall = std::max(wall, f);
	double bestScore = 0.25 * wall; // no step this clear: the side stays
	int bestB = -1;
	for (int b = half - rb; b <= half + rb; ++b)
	{
		// the edge between the bins b - 1 and b: wall before it, hole behind it
		double before = 0, behind = 0;
		int nBefore = 0, nBehind = 0;
		for (int k = 1; k <= w; ++k)
		{
			if (b - k >= 0)
				before += share[size_t(b - k)], ++nBefore;
			if (b + k - 1 < nb)
				behind += share[size_t(b + k - 1)], ++nBehind;
		}
		if (!nBefore || !nBehind)
			continue;
		const double score = before / nBefore - behind / nBehind - 1e-3 * std::fabs(b - half);
		if (score > bestScore)
			bestScore = score, bestB = b;
	}
	if (bestB < 0 || !(wall > 0))
		return at;
	// finer: the median of the last wall point of every row
	const double x0 = (bestB - half) * bin;
	std::vector<double> last(size_t(rows), -1e300);
	for (const Near& q : pts)
		if (q.x > x0 - 0.03 && q.x < x0 + 0.015)
			last[size_t(q.row)] = std::max(last[size_t(q.row)], double(q.x));
	last.erase(std::remove_if(last.begin(), last.end(), [](double q) { return q < -1e299; }), last.end());
	if (last.empty())
		return at + dir * x0;
	std::nth_element(last.begin(), last.begin() + std::ptrdiff_t(last.size() / 2), last.end());
	return at + dir * last[last.size() / 2];
}

void WallImage::snapAll(Opening& o, double reach) const
{
	// twice: the first round moves the ends of the other sides
	for (int k = 0; k < 2; ++k)
	{
		const Opening q = o;
		o.u0 = snap(S_LEFT, q.u0, q.v0, q.v1, reach);
		o.u1 = snap(S_RIGHT, q.u1, q.v0, q.v1, reach);
		o.v1 = snap(S_TOP, q.v1, q.u0, q.u1, reach);
		if (q.v0 > m_b0 + 0.08) // below a door there is no wall
			o.v0 = snap(S_BOTTOM, q.v0, q.u0, q.u1, reach);
		if (o.u1 - o.u0 < 0.05 || o.v1 - o.v0 < 0.05)
		{
			o = q;
			return;
		}
	}
}

void WallImage::finish(Opening& o) const
{
	if (o.u0 > o.u1)
		std::swap(o.u0, o.u1);
	if (o.v0 > o.v1)
		std::swap(o.v0, o.v1);
	o.width = o.u1 - o.u0, o.height = o.v1 - o.v0, o.sill = o.v0 - m_b0;
	o.door = o.sill < 0.10;
	o.corners = {toCloud(o.u0, o.v0), toCloud(o.u1, o.v0), toCloud(o.u1, o.v1), toCloud(o.u0, o.v1)};
}

void WallImage::fromCorners(Opening& o) const
{
	o.u0 = o.v0 = 1e300, o.u1 = o.v1 = -1e300;
	for (const Vertex& c : o.corners)
	{
		const double q[3] = {c[0] - m_o[0], c[1] - m_o[1], c[2] - m_o[2]};
		const double a = dotv(q, m_u), b = dotv(q, m_v);
		o.u0 = std::min(o.u0, a), o.u1 = std::max(o.u1, a), o.v0 = std::min(o.v0, b), o.v1 = std::max(o.v1, b);
	}
	const bool door = o.door;
	finish(o);
	o.door = door;
}

} // namespace edgecore
