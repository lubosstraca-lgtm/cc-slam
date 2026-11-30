#include "GhostCore.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <numeric>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace ghost
{

namespace
{

inline double dot3(const double a[3], const double b[3])
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline bool normalize3(double a[3])
{
	const double l = std::sqrt(dot3(a, a));
	if (!(l > 1e-12))
		return false;
	a[0] /= l, a[1] /= l, a[2] /= l;
	return true;
}

inline void cross3(const double a[3], const double b[3], double out[3])
{
	out[0] = a[1] * b[2] - a[2] * b[1];
	out[1] = a[2] * b[0] - a[0] * b[2];
	out[2] = a[0] * b[1] - a[1] * b[0];
}

unsigned threadCount(unsigned requested, size_t n)
{
	unsigned t = requested ? requested : std::max(1u, std::thread::hardware_concurrency());
	const size_t maxByWork = std::max<size_t>(1, n / 100000); // tiny inputs: no threads
	return unsigned(std::min<size_t>(t, maxByWork));
}

//! runs body(begin, end, threadIndex) over [0, n) in parallel with progress / cancel
//! body returns false when it saw the cancel flag
template <class Body>
bool parallelRange(size_t n, unsigned threads, const char* stage, const Progress& progress, Body body)
{
	std::atomic<size_t> done{0};
	std::atomic<bool> cancel{false};
	const size_t block = 1 << 18;
	auto worker = [&](unsigned ti) {
		const size_t chunk = (n + threads - 1) / threads;
		const size_t b = std::min(n, size_t(ti) * chunk), e = std::min(n, b + chunk);
		for (size_t s = b; s < e; s += block)
		{
			if (cancel.load(std::memory_order_relaxed))
				return;
			const size_t se = std::min(e, s + block);
			body(s, se, ti);
			const size_t d = done.fetch_add(se - s) + (se - s);
			if (ti == 0 && progress && !progress(stage, double(d) / double(std::max<size_t>(1, n))))
				cancel = true;
		}
	};
	std::vector<std::thread> pool;
	for (unsigned ti = 1; ti < threads; ++ti)
		pool.emplace_back(worker, ti);
	worker(0);
	for (auto& th : pool)
		th.join();
	return !cancel.load();
}

//! the scanner-to-point segment crosses the plane: crossing point in plane coordinates
struct Crossing
{
	int side;   //!< 0 = scanner on +n side
	double u, v;
	double depth; //!< |distance of the point behind the plane|
};

inline bool crossing(const Plane& pl, const double s[3], const double p[3], double eps, Crossing& c)
{
	const double ds = pl.dist(s), dp = pl.dist(p);
	if (ds * dp >= 0.0 || std::abs(ds) <= eps || std::abs(dp) <= eps)
		return false;
	const double t = ds / (ds - dp);
	const double X[3] = {s[0] + (p[0] - s[0]) * t, s[1] + (p[1] - s[1]) * t, s[2] + (p[2] - s[2]) * t};
	pl.toUV(X, c.u, c.v);
	c.side = ds > 0 ? 0 : 1;
	c.depth = std::abs(dp);
	return true;
}

//! convex hull (monotone chain), counter-clockwise
Polygon convexHull(std::vector<std::array<double, 2>> pts)
{
	std::sort(pts.begin(), pts.end());
	pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
	if (pts.size() < 3)
		return Polygon(pts.begin(), pts.end());
	auto turn = [](const std::array<double, 2>& o, const std::array<double, 2>& a, const std::array<double, 2>& b) {
		return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
	};
	Polygon hull(2 * pts.size());
	size_t k = 0;
	for (size_t i = 0; i < pts.size(); ++i)
	{
		while (k >= 2 && turn(hull[k - 2], hull[k - 1], pts[i]) <= 0)
			--k;
		hull[k++] = pts[i];
	}
	for (size_t i = pts.size() - 1, t = k + 1; i > 0; --i)
	{
		while (k >= t && turn(hull[k - 2], hull[k - 1], pts[i - 1]) <= 0)
			--k;
		hull[k++] = pts[i - 1];
	}
	hull.resize(k > 0 ? k - 1 : 0);
	return hull;
}

inline double segDist2(double px, double py, double ax, double ay, double bx, double by)
{
	const double dx = bx - ax, dy = by - ay;
	const double l2 = dx * dx + dy * dy;
	double t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0;
	t = std::max(0.0, std::min(1.0, t));
	const double qx = ax + t * dx - px, qy = ay + t * dy - py;
	return qx * qx + qy * qy;
}

} // namespace

// =====================================================================================
// trajectory

bool Trajectory::prepare()
{
	const size_t m = std::min({t.size(), x.size(), y.size(), z.size()});
	std::vector<size_t> ord(m);
	std::iota(ord.begin(), ord.end(), size_t(0));
	std::stable_sort(ord.begin(), ord.end(), [this](size_t a, size_t b) { return t[a] < t[b]; });
	std::vector<double> T, X, Y, Z;
	T.reserve(m), X.reserve(m), Y.reserve(m), Z.reserve(m);
	for (size_t i : ord)
	{
		if (!std::isfinite(t[i]) || !std::isfinite(x[i]) || !std::isfinite(y[i]) || !std::isfinite(z[i]))
			continue;
		if (!T.empty() && t[i] <= T.back())
			continue;
		T.push_back(t[i]), X.push_back(x[i]), Y.push_back(y[i]), Z.push_back(z[i]);
	}
	t.swap(T), x.swap(X), y.swap(Y), z.swap(Z);
	if (t.size() < 2)
		return false;
	std::vector<double> dt(t.size() - 1);
	for (size_t i = 0; i + 1 < t.size(); ++i)
		dt[i] = t[i + 1] - t[i];
	std::nth_element(dt.begin(), dt.begin() + dt.size() / 2, dt.end());
	maxGap = 20.0 * dt[dt.size() / 2];
	return true;
}

bool Trajectory::poseAt(double tq, size_t& hint, double out[3]) const
{
	const size_t m = t.size();
	if (m < 2 || !(tq >= t.front()) || !(tq <= t.back()))
		return false;
	size_t i = hint;
	if (!(i + 1 < m && t[i] <= tq && tq <= t[i + 1]))
	{
		if (i + 2 < m && t[i + 1] <= tq && tq <= t[i + 2])
			++i;
		else
		{
			const auto it = std::upper_bound(t.begin(), t.end(), tq);
			i = size_t(std::max<std::ptrdiff_t>(1, it - t.begin()) - 1);
			if (i + 1 >= m)
				i = m - 2;
		}
	}
	hint = i;
	const double dt = t[i + 1] - t[i];
	if (dt > maxGap)
		return false;
	const double a = dt > 0 ? (tq - t[i]) / dt : 0.0;
	out[0] = x[i] + (x[i + 1] - x[i]) * a;
	out[1] = y[i] + (y[i + 1] - y[i]) * a;
	out[2] = z[i] + (z[i + 1] - z[i]) * a;
	return true;
}

// =====================================================================================
// plane

bool Plane::vertical(const double a[3], const double b[3], Plane& out)
{
	Plane p;
	p.u[0] = b[0] - a[0], p.u[1] = b[1] - a[1], p.u[2] = 0;
	if (!normalize3(p.u))
		return false;
	p.v[0] = 0, p.v[1] = 0, p.v[2] = 1;
	cross3(p.u, p.v, p.n);
	for (int d = 0; d < 3; ++d)
		p.o[d] = 0.5 * (a[d] + b[d]);
	out = p;
	return true;
}

Plane Plane::horizontal(const double a[3])
{
	Plane p;
	for (int d = 0; d < 3; ++d)
		p.o[d] = a[d];
	return p; // u = X, v = Y, n = Z
}

bool Plane::fromThree(const double a[3], const double b[3], const double c[3], Plane& out)
{
	Plane p;
	const double ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
	const double ac[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
	cross3(ab, ac, p.n);
	if (!normalize3(p.n))
		return false;
	for (int d = 0; d < 3; ++d)
		p.u[d] = ab[d];
	if (!normalize3(p.u))
		return false;
	cross3(p.n, p.u, p.v);
	for (int d = 0; d < 3; ++d)
		p.o[d] = (a[d] + b[d] + c[d]) / 3.0;
	out = p;
	return true;
}

bool Plane::fromPointNormal(const double o[3], const double n[3], Plane& out)
{
	Plane p;
	for (int k = 0; k < 3; ++k)
		p.o[k] = o[k], p.n[k] = n[k];
	if (!normalize3(p.n))
		return false;
	const double Z[3] = {0, 0, 1};
	if (std::abs(p.n[2]) < 0.9)
	{
		// u horizontal with n = u x Z  ->  u = Z x n
		cross3(Z, p.n, p.u);
		normalize3(p.u);
	}
	else
	{
		// near-horizontal plane: u along +X projected into the plane
		const double X[3] = {1, 0, 0};
		const double d = dot3(X, p.n);
		for (int k = 0; k < 3; ++k)
			p.u[k] = X[k] - d * p.n[k];
		normalize3(p.u);
	}
	cross3(p.n, p.u, p.v);
	out = p;
	return true;
}

void Plane::shift(double d)
{
	for (int k = 0; k < 3; ++k)
		o[k] += d * n[k];
}

double Plane::dist(const double p[3]) const
{
	const double r[3] = {p[0] - o[0], p[1] - o[1], p[2] - o[2]};
	return dot3(r, n);
}

void Plane::toUV(const double p[3], double& pu, double& pv) const
{
	const double r[3] = {p[0] - o[0], p[1] - o[1], p[2] - o[2]};
	pu = dot3(r, u);
	pv = dot3(r, v);
}

void Plane::fromUV(double pu, double pv, double out[3]) const
{
	for (int k = 0; k < 3; ++k)
		out[k] = o[k] + pu * u[k] + pv * v[k];
}

// =====================================================================================
// crossing map

bool computeMap(const Input& in, const Plane& plane, const MapParams& p, CrossMap& out, const Progress& progress)
{
	out = CrossMap{};
	if (!in.xyz || !in.time || !in.traj || in.traj->size() < 2 || !(p.cell > 0))
		return false;
	out.cell = p.cell;
	out.u0 = p.uMin;
	out.v0 = p.vMin;
	out.nu = std::max(1, int(std::ceil((p.uMax - p.uMin) / p.cell)));
	out.nv = std::max(1, int(std::ceil((p.vMax - p.vMin) / p.cell)));
	const size_t cells = size_t(out.nu) * size_t(out.nv);
	if (cells > 50u * 1000u * 1000u)
		return false;

	const unsigned threads = threadCount(in.threads, in.n);
	struct Local
	{
		std::vector<uint32_t> s0, s1, sec;
		uint64_t posed = 0, noPose = 0, c0 = 0, c1 = 0;
	};
	std::vector<Local> loc(threads);
	for (auto& L : loc)
		L.s0.assign(cells, 0), L.s1.assign(cells, 0), L.sec.assign(cells, 0);

	auto cellOf = [&](double u, double v, size_t& k) {
		const double fu = (u - out.u0) / out.cell, fv = (v - out.v0) / out.cell;
		if (!(fu >= 0) || !(fv >= 0) || fu >= out.nu || fv >= out.nv)
			return false;
		k = size_t(int(fv)) * size_t(out.nu) + size_t(int(fu));
		return true;
	};

	const bool ok = parallelRange(in.n, threads, "Mapa prechodov lúčov", progress, [&](size_t b, size_t e, unsigned ti) {
		Local& L = loc[ti];
		size_t hint = 0;
		for (size_t i = b; i < e; ++i)
		{
			const float* q = in.xyz + 3 * i;
			const double P[3] = {q[0], q[1], q[2]};
			const double dp = plane.dist(P);
			if (std::abs(dp) <= p.sectionHalf)
			{
				double pu, pv;
				plane.toUV(P, pu, pv);
				size_t k;
				if (cellOf(pu, pv, k))
					++L.sec[k];
			}
			double S[3];
			if (!in.traj->poseAt(in.time(i), hint, S))
			{
				++L.noPose;
				continue;
			}
			++L.posed;
			Crossing c;
			if (!crossing(plane, S, P, p.eps, c))
				continue;
			size_t k;
			if (!cellOf(c.u, c.v, k))
				continue;
			if (c.side == 0)
				++L.s0[k], ++L.c0;
			else
				++L.s1[k], ++L.c1;
		}
	});
	if (!ok)
		return false;

	out.side[0].assign(cells, 0);
	out.side[1].assign(cells, 0);
	out.section.assign(cells, 0);
	for (const Local& L : loc)
	{
		for (size_t k = 0; k < cells; ++k)
		{
			out.side[0][k] += L.s0[k];
			out.side[1][k] += L.s1[k];
			out.section[k] += L.sec[k];
		}
		out.posed += L.posed;
		out.noPose += L.noPose;
		out.crossings[0] += L.c0;
		out.crossings[1] += L.c1;
	}
	return true;
}

// =====================================================================================
// polygon

bool insideOrNear(const Polygon& poly, double u, double v, double buffer)
{
	const size_t m = poly.size();
	if (m < 3)
		return false;
	bool in = false;
	for (size_t i = 0, j = m - 1; i < m; j = i++)
	{
		const double xi = poly[i][0], yi = poly[i][1], xj = poly[j][0], yj = poly[j][1];
		if (((yi > v) != (yj > v)) && (u < (xj - xi) * (v - yi) / (yj - yi) + xi))
			in = !in;
	}
	if (in)
		return true;
	if (buffer <= 0)
		return false;
	const double b2 = buffer * buffer;
	for (size_t i = 0, j = m - 1; i < m; j = i++)
		if (segDist2(u, v, poly[j][0], poly[j][1], poly[i][0], poly[i][1]) <= b2)
			return true;
	return false;
}

std::array<uint64_t, 2> polygonSums(const CrossMap& map, const Polygon& poly)
{
	std::array<uint64_t, 2> s = {0, 0};
	if (poly.size() < 3 || map.side[0].empty())
		return s;
	double umin = poly[0][0], umax = umin, vmin = poly[0][1], vmax = vmin;
	for (const auto& q : poly)
		umin = std::min(umin, q[0]), umax = std::max(umax, q[0]), vmin = std::min(vmin, q[1]), vmax = std::max(vmax, q[1]);
	const int iu0 = std::max(0, int((umin - map.u0) / map.cell) - 1), iu1 = std::min(map.nu - 1, int((umax - map.u0) / map.cell) + 1);
	const int iv0 = std::max(0, int((vmin - map.v0) / map.cell) - 1), iv1 = std::min(map.nv - 1, int((vmax - map.v0) / map.cell) + 1);
	for (int iv = iv0; iv <= iv1; ++iv)
		for (int iu = iu0; iu <= iu1; ++iu)
			if (insideOrNear(poly, map.cellU(iu), map.cellV(iv), 0))
			{
				const size_t k = map.index(iu, iv);
				s[0] += map.side[0][k];
				s[1] += map.side[1][k];
			}
	return s;
}

Polygon hullOf(const std::vector<std::array<double, 2>>& pts)
{
	return convexHull(pts);
}

int dominantSide(const CrossMap& map, const Polygon& poly)
{
	const auto s = polygonSums(map, poly);
	if (s[0] == 0 && s[1] == 0)
		return -1;
	return s[0] >= s[1] ? 0 : 1;
}

namespace
{
//! 3x3 box-smoothed counts of one side (-1 = both)
std::vector<float> smoothedSide(const CrossMap& map, int side)
{
	const int nu = map.nu, nv = map.nv;
	std::vector<float> raw(size_t(nu) * size_t(nv)), g(raw.size(), 0.f);
	for (size_t k = 0; k < raw.size(); ++k)
		raw[k] = float(side == 0 ? map.side[0][k] : side == 1 ? map.side[1][k] : map.side[0][k] + map.side[1][k]);
	for (int iv = 0; iv < nv; ++iv)
		for (int iu = 0; iu < nu; ++iu)
		{
			float s = 0;
			int c = 0;
			for (int dv = -1; dv <= 1; ++dv)
				for (int du = -1; du <= 1; ++du)
				{
					const int a = iu + du, b = iv + dv;
					if (a < 0 || b < 0 || a >= nu || b >= nv)
						continue;
					s += raw[map.index(a, b)];
					++c;
				}
			g[map.index(iu, iv)] = s / float(c);
		}
	return g;
}

//! outline of a set of cells: convex hull, or a rectangle whose edges ignore the outermost
//! 1 % of the cells on each side (single stray cells do not stretch it)
Polygon outlineOfCells(const CrossMap& map, const std::vector<size_t>& cells, bool rectangle)
{
	if (cells.size() < 4)
		return {};
	const int nu = map.nu;
	if (rectangle)
	{
		std::vector<int> us, vs;
		us.reserve(cells.size());
		vs.reserve(cells.size());
		for (size_t k : cells)
			us.push_back(int(k % size_t(nu))), vs.push_back(int(k / size_t(nu)));
		std::sort(us.begin(), us.end());
		std::sort(vs.begin(), vs.end());
		const size_t trim = cells.size() >= 200 ? cells.size() / 100 : 0;
		const int iu0 = us[trim], iu1 = us[us.size() - 1 - trim], iv0 = vs[trim], iv1 = vs[vs.size() - 1 - trim];
		const double u0 = map.u0 + iu0 * map.cell, u1 = map.u0 + (iu1 + 1) * map.cell;
		const double v0 = map.v0 + iv0 * map.cell, v1 = map.v0 + (iv1 + 1) * map.cell;
		return Polygon{{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
	}
	std::vector<std::array<double, 2>> corners;
	corners.reserve(4 * cells.size());
	for (size_t k : cells)
	{
		const double u0 = map.u0 + double(k % size_t(nu)) * map.cell, v0 = map.v0 + double(k / size_t(nu)) * map.cell;
		corners.push_back({u0, v0});
		corners.push_back({u0 + map.cell, v0});
		corners.push_back({u0, v0 + map.cell});
		corners.push_back({u0 + map.cell, v0 + map.cell});
	}
	return convexHull(std::move(corners));
}
} // namespace

Polygon autoRegion(const CrossMap& map, int side, double u, double v, double relThreshold, bool rectangle, double maxOtherRatio)
{
	Polygon none;
	const int nu = map.nu, nv = map.nv;
	if (nu < 3 || nv < 3 || map.side[0].empty())
		return none;
	const std::vector<float> g = smoothedSide(map, side);
	// cells lit from both sides belong to an opening (door, window), not to a mirror
	std::vector<float> other;
	if (side >= 0 && maxOtherRatio > 0)
		other = smoothedSide(map, 1 - side);
	auto usable = [&](size_t k, float thr) {
		if (g[k] < thr)
			return false;
		return other.empty() || other[k] <= float(maxOtherRatio) * g[k];
	};
	const int su = int(std::floor((u - map.u0) / map.cell)), sv = int(std::floor((v - map.v0) / map.cell));
	if (su < 0 || sv < 0 || su >= nu || sv >= nv)
		return none;
	// local maximum around the click (the click may land on a sparse spot)
	const int r = std::max(1, int(0.25 / map.cell));
	float peak = 0;
	for (int iv = std::max(0, sv - r); iv <= std::min(nv - 1, sv + r); ++iv)
		for (int iu = std::max(0, su - r); iu <= std::min(nu - 1, su + r); ++iu)
		{
			const size_t k = map.index(iu, iv);
			if (other.empty() || other[k] <= float(maxOtherRatio) * g[k])
				peak = std::max(peak, g[k]);
		}
	if (peak <= 0)
		return none;
	const float thr = float(relThreshold) * peak;
	// seed: the usable cell nearest to the click
	int seed = -1;
	double best = 1e300;
	for (int iv = std::max(0, sv - r); iv <= std::min(nv - 1, sv + r); ++iv)
		for (int iu = std::max(0, su - r); iu <= std::min(nu - 1, su + r); ++iu)
			if (usable(map.index(iu, iv), thr))
			{
				const double d = double(iu - su) * (iu - su) + double(iv - sv) * (iv - sv);
				if (d < best)
					best = d, seed = int(map.index(iu, iv));
			}
	if (seed < 0)
		return none;
	std::vector<uint8_t> seen(g.size(), 0);
	std::vector<size_t> stack = {size_t(seed)}, cells;
	seen[size_t(seed)] = 1;
	while (!stack.empty())
	{
		const size_t k = stack.back();
		stack.pop_back();
		cells.push_back(k);
		const int iu = int(k % size_t(nu)), iv = int(k / size_t(nu));
		const int nb[4][2] = {{iu - 1, iv}, {iu + 1, iv}, {iu, iv - 1}, {iu, iv + 1}};
		for (const auto& q : nb)
		{
			if (q[0] < 0 || q[1] < 0 || q[0] >= nu || q[1] >= nv)
				continue;
			const size_t kk = map.index(q[0], q[1]);
			if (!seen[kk] && usable(kk, thr))
			{
				seen[kk] = 1;
				stack.push_back(kk);
			}
		}
	}
	return outlineOfCells(map, cells, rectangle);
}

// =====================================================================================
// filter

namespace
{

struct RegionBox
{
	double umin, umax, vmin, vmax; //!< polygon bbox grown by buffer
	double gumin, gumax, gvmin, gvmax; //!< grown by buffer + growMargin
};

//! voxel hash of points (index list per cell) for the clean-up neighbour search
struct VoxelHash
{
	double cell;
	std::unordered_map<int64_t, std::vector<uint32_t>> cells;
	static int64_t key(int64_t x, int64_t y, int64_t z)
	{
		return ((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF);
	}
	void add(const float* q, uint32_t i)
	{
		cells[key(int64_t(std::floor(q[0] / cell)), int64_t(std::floor(q[1] / cell)), int64_t(std::floor(q[2] / cell)))].push_back(i);
	}
	bool near(const float* xyz, const float* q, double r) const
	{
		const int64_t cx = int64_t(std::floor(q[0] / cell)), cy = int64_t(std::floor(q[1] / cell)), cz = int64_t(std::floor(q[2] / cell));
		const double r2 = r * r;
		for (int64_t dx = -1; dx <= 1; ++dx)
			for (int64_t dy = -1; dy <= 1; ++dy)
				for (int64_t dz = -1; dz <= 1; ++dz)
				{
					const auto it = cells.find(key(cx + dx, cy + dy, cz + dz));
					if (it == cells.end())
						continue;
					for (uint32_t j : it->second)
					{
						const float* o = xyz + 3 * size_t(j);
						const double ex = o[0] - q[0], ey = o[1] - q[1], ez = o[2] - q[2];
						if (ex * ex + ey * ey + ez * ez <= r2)
							return true;
					}
				}
		return false;
	}
};

} // namespace

bool filterRegions(const Input& in, const Plane& plane, const std::vector<Region>& regions, const FilterParams& p, FilterResult& out,
                   const Progress& progress)
{
	out = FilterResult{};
	if (!in.xyz || !in.time || !in.traj || in.traj->size() < 2 || regions.empty() || regions.size() > 65535)
		return false;
	const bool grow = p.growRadius > 0;
	const double gm = grow ? p.growMargin : 0.0;
	std::vector<RegionBox> box(regions.size());
	for (size_t r = 0; r < regions.size(); ++r)
	{
		const Polygon& poly = regions[r].poly;
		if (poly.size() < 3)
			return false;
		RegionBox& b = box[r];
		b.umin = b.umax = poly[0][0];
		b.vmin = b.vmax = poly[0][1];
		for (const auto& q : poly)
			b.umin = std::min(b.umin, q[0]), b.umax = std::max(b.umax, q[0]), b.vmin = std::min(b.vmin, q[1]), b.vmax = std::max(b.vmax, q[1]);
		b.gumin = b.umin - p.buffer - gm, b.gumax = b.umax + p.buffer + gm, b.gvmin = b.vmin - p.buffer - gm, b.gvmax = b.vmax + p.buffer + gm;
		b.umin -= p.buffer, b.umax += p.buffer, b.vmin -= p.buffer, b.vmax += p.buffer;
	}

	const unsigned threads = threadCount(in.threads, in.n);
	struct Local
	{
		std::vector<uint32_t> idx;
		std::vector<uint16_t> reg;
		std::vector<float> depth;
		std::vector<uint32_t> cand; //!< clean-up candidates
		std::vector<uint16_t> candReg;
		uint64_t posed = 0, noPose = 0;
	};
	std::vector<Local> loc(threads);

	const bool ok = parallelRange(in.n, threads, "Hľadanie ghostov", progress, [&](size_t b, size_t e, unsigned ti) {
		Local& L = loc[ti];
		size_t hint = 0;
		for (size_t i = b; i < e; ++i)
		{
			const float* q = in.xyz + 3 * i;
			const double P[3] = {q[0], q[1], q[2]};
			// cheap reject before the pose: a ghost lies clearly off the plane
			if (std::abs(plane.dist(P)) <= p.eps)
				continue;
			double S[3];
			if (!in.traj->poseAt(in.time(i), hint, S))
			{
				++L.noPose;
				continue;
			}
			++L.posed;
			Crossing c;
			if (!crossing(plane, S, P, p.eps, c))
				continue;
			int candidate = -1;
			for (size_t r = 0; r < regions.size(); ++r)
			{
				if (regions[r].side >= 0 && c.side != regions[r].side)
					continue;
				const RegionBox& bx = box[r];
				if (c.u < bx.gumin || c.u > bx.gumax || c.v < bx.gvmin || c.v > bx.gvmax)
					continue;
				if (c.u >= bx.umin && c.u <= bx.umax && c.v >= bx.vmin && c.v <= bx.vmax &&
				    insideOrNear(regions[r].poly, c.u, c.v, p.buffer))
				{
					L.idx.push_back(uint32_t(i));
					L.reg.push_back(uint16_t(r));
					L.depth.push_back(float(c.depth));
					candidate = -2;
					break;
				}
				if (grow && candidate == -1 && insideOrNear(regions[r].poly, c.u, c.v, p.buffer + gm))
					candidate = int(r);
			}
			if (candidate >= 0)
			{
				L.cand.push_back(uint32_t(i));
				L.candReg.push_back(uint16_t(candidate));
			}
		}
	});
	if (!ok)
		return false;

	std::vector<float> depth;
	std::vector<uint32_t> cand;
	std::vector<uint16_t> candReg;
	for (Local& L : loc)
	{
		out.ghosts.insert(out.ghosts.end(), L.idx.begin(), L.idx.end());
		out.region.insert(out.region.end(), L.reg.begin(), L.reg.end());
		depth.insert(depth.end(), L.depth.begin(), L.depth.end());
		cand.insert(cand.end(), L.cand.begin(), L.cand.end());
		candReg.insert(candReg.end(), L.candReg.begin(), L.candReg.end());
		out.posed += L.posed; // points near the plane are skipped before their pose and not counted
		out.noPose += L.noPose;
	}
	out.perRegion.assign(regions.size(), 0);
	out.grownPerRegion.assign(regions.size(), 0);
	for (uint16_t r : out.region)
		++out.perRegion[r];

	// clean-up: grow each region's ghosts into nearby candidates of the same region
	if (grow && !cand.empty() && !out.ghosts.empty())
	{
		std::vector<VoxelHash> hash(regions.size());
		for (auto& h : hash)
			h.cell = p.growRadius;
		for (size_t k = 0; k < out.ghosts.size(); ++k)
			hash[out.region[k]].add(in.xyz + 3 * size_t(out.ghosts[k]), out.ghosts[k]);
		std::vector<char> taken(cand.size(), 0);
		for (int iter = 0; iter < 4; ++iter)
		{
			std::vector<size_t> added;
			for (size_t k = 0; k < cand.size(); ++k)
				if (!taken[k] && hash[candReg[k]].near(in.xyz, in.xyz + 3 * size_t(cand[k]), p.growRadius))
					added.push_back(k);
			if (added.empty())
				break;
			for (size_t k : added)
			{
				taken[k] = 1;
				hash[candReg[k]].add(in.xyz + 3 * size_t(cand[k]), cand[k]);
				out.ghosts.push_back(cand[k]);
				out.region.push_back(candReg[k]);
				++out.perRegion[candReg[k]];
				++out.grownPerRegion[candReg[k]];
			}
		}
	}

	// sort by point index (region kept alongside)
	if (!std::is_sorted(out.ghosts.begin(), out.ghosts.end()))
	{
		std::vector<size_t> ord(out.ghosts.size());
		std::iota(ord.begin(), ord.end(), size_t(0));
		std::sort(ord.begin(), ord.end(), [&](size_t a, size_t b) { return out.ghosts[a] < out.ghosts[b]; });
		std::vector<uint32_t> g(ord.size());
		std::vector<uint16_t> r(ord.size());
		for (size_t k = 0; k < ord.size(); ++k)
			g[k] = out.ghosts[ord[k]], r[k] = out.region[ord[k]];
		out.ghosts.swap(g);
		out.region.swap(r);
	}
	if (!depth.empty())
	{
		std::nth_element(depth.begin(), depth.begin() + depth.size() / 2, depth.end());
		out.depthMedian = depth[depth.size() / 2];
		out.depthMax = *std::max_element(depth.begin(), depth.end());
	}
	return true;
}

bool filterGhosts(const Input& in, const Plane& plane, const Polygon& poly, const FilterParams& p, FilterResult& out,
                  const Progress& progress)
{
	Region r;
	r.poly = poly;
	r.side = p.side;
	return filterRegions(in, plane, {r}, p, out, progress);
}

// =====================================================================================
// suggestions

std::vector<Suggestion> suggestRegions(const CrossMap& map, const SuggestParams& p)
{
	std::vector<Suggestion> out;
	const int nu = map.nu, nv = map.nv;
	if (nu < 3 || nv < 3 || map.side[0].empty())
		return out;
	const size_t cells = size_t(nu) * size_t(nv);
	auto smooth = [&](const std::vector<uint32_t>& raw) {
		std::vector<float> g(cells, 0.f);
		for (int iv = 0; iv < nv; ++iv)
			for (int iu = 0; iu < nu; ++iu)
			{
				float s = 0;
				int c = 0;
				for (int dv = -1; dv <= 1; ++dv)
					for (int du = -1; du <= 1; ++du)
					{
						const int a = iu + du, b = iv + dv;
						if (a < 0 || b < 0 || a >= nu || b >= nv)
							continue;
						s += float(raw[map.index(a, b)]);
						++c;
					}
				g[map.index(iu, iv)] = s / float(c);
			}
		return g;
	};
	const std::vector<float> g[2] = {smooth(map.side[0]), smooth(map.side[1])};
	const double cellArea = map.cell * map.cell;

	for (int side = 0; side < 2; ++side)
	{
		const std::vector<float>& G = g[side];
		// seeds from the brightest cell down; each region is grown with a threshold relative to its
		// own peak, so a faint mirror next to a bright door is found too
		std::vector<uint32_t> order;
		float gmax = 0;
		for (size_t k = 0; k < cells; ++k)
			gmax = std::max(gmax, G[k]);
		const float minLevel = std::max(1.0f, 0.01f * gmax);
		for (size_t k = 0; k < cells; ++k)
			if (G[k] >= minLevel)
				order.push_back(uint32_t(k));
		std::sort(order.begin(), order.end(), [&](uint32_t x, uint32_t y) { return G[x] > G[y]; });
		std::vector<uint8_t> seen(cells, 0);
		for (uint32_t start : order)
		{
			if (seen[start])
				continue;
			const float thr = std::max(minLevel, float(p.relThreshold) * G[start]);
			// flood fill
			std::vector<size_t> comp, stack = {start};
			seen[start] = 1;
			while (!stack.empty())
			{
				const size_t k = stack.back();
				stack.pop_back();
				comp.push_back(k);
				const int iu = int(k % size_t(nu)), iv = int(k / size_t(nu));
				const int nb[4][2] = {{iu - 1, iv}, {iu + 1, iv}, {iu, iv - 1}, {iu, iv + 1}};
				for (const auto& c : nb)
				{
					if (c[0] < 0 || c[1] < 0 || c[0] >= nu || c[1] >= nv)
						continue;
					const size_t kk = map.index(c[0], c[1]);
					if (!seen[kk] && G[kk] >= thr)
					{
						seen[kk] = 1;
						stack.push_back(kk);
					}
				}
			}
			if (double(comp.size()) * cellArea < p.minArea)
				continue;
			int iu0 = nu, iu1 = -1, iv0 = nv, iv1 = -1;
			for (size_t k : comp)
			{
				const int iu = int(k % size_t(nu)), iv = int(k / size_t(nu));
				iu0 = std::min(iu0, iu), iu1 = std::max(iu1, iu), iv0 = std::min(iv0, iv), iv1 = std::max(iv1, iv);
			}
			Suggestion s;
			s.region.side = side;
			if (p.rectangle)
			{
				const double u0 = map.u0 + iu0 * map.cell, u1 = map.u0 + (iu1 + 1) * map.cell;
				const double v0 = map.v0 + iv0 * map.cell, v1 = map.v0 + (iv1 + 1) * map.cell;
				s.region.poly = Polygon{{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
			}
			else
			{
				std::vector<std::array<double, 2>> corners;
				for (size_t k : comp)
				{
					const double u0 = map.u0 + double(k % size_t(nu)) * map.cell, v0 = map.v0 + double(k / size_t(nu)) * map.cell;
					corners.push_back({u0, v0});
					corners.push_back({u0 + map.cell, v0});
					corners.push_back({u0, v0 + map.cell});
					corners.push_back({u0 + map.cell, v0 + map.cell});
				}
				s.region.poly = convexHull(std::move(corners));
				if (s.region.poly.size() < 3)
					continue;
			}
			// one-sidedness inside the bounding box (raw counts)
			uint64_t mine = 0, other = 0;
			for (int iv = iv0; iv <= iv1; ++iv)
				for (int iu = iu0; iu <= iu1; ++iu)
				{
					const size_t k = map.index(iu, iv);
					mine += map.side[side][k];
					other += map.side[1 - side][k];
				}
			s.crossings = mine;
			s.oneSided = mine + other ? double(mine) / double(mine + other) : 0.0;
			out.push_back(std::move(s)); // filtered after merging
		}
	}
	// pieces of one area (a bright core cut off from its dimmer rest) overlap or touch: merge the
	// pieces of the same side whose bounding boxes overlap (or are less than 2 cells apart)
	auto bbox = [](const Polygon& poly, double b[4]) {
		b[0] = b[1] = poly[0][0];
		b[2] = b[3] = poly[0][1];
		for (const auto& q : poly)
			b[0] = std::min(b[0], q[0]), b[1] = std::max(b[1], q[0]), b[2] = std::min(b[2], q[1]), b[3] = std::max(b[3], q[1]);
	};
	const double gap = 2 * map.cell;
	for (bool changed = true; changed;)
	{
		changed = false;
		for (size_t i = 0; i < out.size() && !changed; ++i)
			for (size_t j = i + 1; j < out.size() && !changed; ++j)
			{
				if (out[i].region.side != out[j].region.side)
					continue;
				double a[4], b[4];
				bbox(out[i].region.poly, a);
				bbox(out[j].region.poly, b);
				if (a[0] > b[1] + gap || b[0] > a[1] + gap || a[2] > b[3] + gap || b[2] > a[3] + gap)
					continue;
				std::vector<std::array<double, 2>> pts(out[i].region.poly.begin(), out[i].region.poly.end());
				pts.insert(pts.end(), out[j].region.poly.begin(), out[j].region.poly.end());
				if (p.rectangle)
				{
					const double u0 = std::min(a[0], b[0]), u1 = std::max(a[1], b[1]), v0 = std::min(a[2], b[2]), v1 = std::max(a[3], b[3]);
					out[i].region.poly = Polygon{{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
				}
				else
					out[i].region.poly = convexHull(std::move(pts));
				out.erase(out.begin() + std::ptrdiff_t(j));
				changed = true;
			}
	}
	// statistics of the merged areas (raw counts inside the outline) and the one-sided filter
	std::vector<Suggestion> kept;
	for (Suggestion& s : out)
	{
		double b[4];
		bbox(s.region.poly, b);
		const int iu0 = std::max(0, int((b[0] - map.u0) / map.cell)), iu1 = std::min(nu - 1, int((b[1] - map.u0) / map.cell));
		const int iv0 = std::max(0, int((b[2] - map.v0) / map.cell)), iv1 = std::min(nv - 1, int((b[3] - map.v0) / map.cell));
		uint64_t mine = 0, other = 0;
		for (int iv = iv0; iv <= iv1; ++iv)
			for (int iu = iu0; iu <= iu1; ++iu)
				if (insideOrNear(s.region.poly, map.cellU(iu), map.cellV(iv), 0.0))
				{
					const size_t k = map.index(iu, iv);
					mine += map.side[s.region.side][k];
					other += map.side[1 - s.region.side][k];
				}
		s.crossings = mine;
		s.oneSided = mine + other ? double(mine) / double(mine + other) : 0.0;
		if (s.oneSided >= p.minOneSided)
			kept.push_back(std::move(s));
	}
	out.swap(kept);
	std::sort(out.begin(), out.end(), [](const Suggestion& a, const Suggestion& b) { return a.crossings > b.crossings; });
	return out;
}

// =====================================================================================
// region scoring (mirror vs opening)

bool scoreRegions(const Input& in, const Plane& plane, const std::vector<Region>& regions, double eps, double voxel,
                  std::vector<RegionScore>& out, const Progress& progress)
{
	out.assign(regions.size(), RegionScore{});
	if (!in.xyz || !in.time || !in.traj || regions.empty() || !(voxel > 0))
		return false;
	const unsigned threads = threadCount(in.threads, in.n);
	// match = region crossed from its side (-1 none); any = the ray crossed some region (any side)
	auto crossed = [&](const double S[3], const double P[3], bool& any) {
		Crossing c;
		any = false;
		if (!crossing(plane, S, P, eps, c))
			return -1;
		int match = -1;
		for (size_t r = 0; r < regions.size(); ++r)
			if (insideOrNear(regions[r].poly, c.u, c.v, 0.0))
			{
				any = true;
				if (regions[r].side < 0 || regions[r].side == c.side)
				{
					match = int(r);
					break;
				}
			}
		return match;
	};

	// pass 1: count the points behind each region (for the sampling stride)
	std::vector<std::vector<uint64_t>> cnt(threads, std::vector<uint64_t>(regions.size(), 0));
	if (!parallelRange(in.n, threads, "Hodnotenie oblastí", progress, [&](size_t b, size_t e, unsigned ti) {
		    size_t hint = 0;
		    for (size_t i = b; i < e; ++i)
		    {
			    const float* q = in.xyz + 3 * i;
			    const double P[3] = {q[0], q[1], q[2]};
			    if (std::abs(plane.dist(P)) <= eps)
				    continue;
			    double S[3];
			    if (!in.traj->poseAt(in.time(i), hint, S))
				    continue;
			    bool any;
			    const int r = crossed(S, P, any);
			    if (r >= 0)
				    ++cnt[ti][size_t(r)];
		    }
	    }))
		return false;
	std::vector<uint64_t> total(regions.size(), 0), stride(regions.size(), 1);
	for (const auto& c : cnt)
		for (size_t r = 0; r < regions.size(); ++r)
			total[r] += c[r];
	for (size_t r = 0; r < regions.size(); ++r)
		stride[r] = std::max<uint64_t>(1, total[r] / 20000);

	// pass 2: samples behind each region
	std::vector<std::vector<std::vector<uint32_t>>> smp(threads, std::vector<std::vector<uint32_t>>(regions.size()));
	if (!parallelRange(in.n, threads, "Hodnotenie oblastí", progress, [&](size_t b, size_t e, unsigned ti) {
		    size_t hint = 0;
		    std::vector<uint64_t> k(regions.size(), 0);
		    for (size_t i = b; i < e; ++i)
		    {
			    const float* q = in.xyz + 3 * i;
			    const double P[3] = {q[0], q[1], q[2]};
			    if (std::abs(plane.dist(P)) <= eps)
				    continue;
			    double S[3];
			    if (!in.traj->poseAt(in.time(i), hint, S))
				    continue;
			    bool any;
			    const int r = crossed(S, P, any);
			    if (r >= 0 && (k[size_t(r)]++ % stride[size_t(r)]) == 0)
				    smp[ti][size_t(r)].push_back(uint32_t(i));
		    }
	    }))
		return false;
	// samples and their reflections; the box covers both
	std::vector<std::vector<std::array<float, 3>>> where(regions.size()), mirrored(regions.size());
	double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
	auto grow = [&](const std::array<float, 3>& q) {
		for (int d = 0; d < 3; ++d)
			lo[d] = std::min(lo[d], double(q[d])), hi[d] = std::max(hi[d], double(q[d]));
	};
	for (auto& t : smp)
		for (size_t r = 0; r < regions.size(); ++r)
			for (uint32_t i : t[r])
			{
				const float* q = in.xyz + 3 * size_t(i);
				const double P[3] = {q[0], q[1], q[2]};
				const double d = plane.dist(P);
				const std::array<float, 3> a = {q[0], q[1], q[2]};
				const std::array<float, 3> m = {float(P[0] - 2 * d * plane.n[0]), float(P[1] - 2 * d * plane.n[1]), float(P[2] - 2 * d * plane.n[2])};
				where[r].push_back(a);
				mirrored[r].push_back(m);
				grow(a);
				grow(m);
			}
	bool anySample = false;
	for (const auto& w : where)
		anySample = anySample || !w.empty();
	if (!anySample)
		return true;
	for (int d = 0; d < 3; ++d)
		lo[d] -= 2 * voxel, hi[d] += 2 * voxel;

	// pass 3: voxels of the points whose ray did not cross any region (inside the box)
	auto cellOf = [&](const float* q, int64_t c[3]) {
		for (int d = 0; d < 3; ++d)
			c[d] = int64_t(std::floor((double(q[d]) - lo[d]) / voxel));
	};
	auto key = [](int64_t x, int64_t y, int64_t z) { return ((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF); };
	std::vector<std::vector<int64_t>> keys(threads);
	if (!parallelRange(in.n, threads, "Hodnotenie oblastí", progress, [&](size_t b, size_t e, unsigned ti) {
		    size_t hint = 0;
		    for (size_t i = b; i < e; ++i)
		    {
			    const float* q = in.xyz + 3 * i;
			    if (q[0] < lo[0] || q[0] > hi[0] || q[1] < lo[1] || q[1] > hi[1] || q[2] < lo[2] || q[2] > hi[2])
				    continue;
			    const double P[3] = {q[0], q[1], q[2]};
			    double S[3];
			    if (in.traj->poseAt(in.time(i), hint, S))
			    {
				    bool any;
				    crossed(S, P, any);
				    if (any)
					    continue; // seen through one of the regions: not an independent measurement
			    }
			    int64_t c[3];
			    cellOf(q, c);
			    keys[ti].push_back(key(c[0], c[1], c[2]));
		    }
	    }))
		return false;
	std::unordered_set<int64_t> occ;
	size_t nk = 0;
	for (const auto& k : keys)
		nk += k.size();
	occ.reserve(std::min<size_t>(nk, 20000000));
	for (auto& k : keys)
	{
		occ.insert(k.begin(), k.end());
		std::vector<int64_t>().swap(k);
	}
	auto confirmed = [&](const std::array<float, 3>& q) {
		int64_t c[3];
		cellOf(q.data(), c);
		for (int64_t dx = -1; dx <= 1; ++dx)
			for (int64_t dy = -1; dy <= 1; ++dy)
				for (int64_t dz = -1; dz <= 1; ++dz)
					if (occ.count(key(c[0] + dx, c[1] + dy, c[2] + dz)))
						return true;
		return false;
	};
	for (size_t r = 0; r < regions.size(); ++r)
	{
		uint64_t real = 0, virt = 0;
		for (size_t k = 0; k < where[r].size(); ++k)
		{
			const bool a = confirmed(where[r][k]), m = confirmed(mirrored[r][k]);
			if (a && !m)
				++real;
			else if (m && !a)
				++virt;
		}
		out[r].samples = where[r].size();
		out[r].informative = real + virt;
		out[r].support = real + virt ? double(real) / double(real + virt) : 0.5;
	}
	return true;
}

bool suggestMirrors(const Input& in, const Plane& plane, const CrossMap& map, const SuggestParams& p, std::vector<Suggestion>& out,
                    std::vector<Suggestion>* rejected, const Progress& progress)
{
	out.clear();
	if (rejected)
		rejected->clear();
	std::vector<Suggestion> all = suggestRegions(map, p);
	if (all.empty())
		return true;
	std::vector<Region> regions;
	for (const auto& s : all)
		regions.push_back(s.region);
	std::vector<RegionScore> sc;
	if (!scoreRegions(in, plane, regions, 0.03, p.voxel, sc, progress))
		return false;
	for (size_t k = 0; k < all.size(); ++k)
	{
		all[k].support = sc[k].support;
		all[k].samples = sc[k].samples;
		all[k].informative = sc[k].informative;
		if (sc[k].informative >= 20 && sc[k].support <= p.maxSupport)
			out.push_back(all[k]);
		else if (rejected)
			rejected->push_back(all[k]);
	}
	return true;
}

// =====================================================================================
// mirror plane from clicked ghost points

bool estimateMirrorPlane(const Input& in, const std::vector<uint32_t>& seeds, const EstimateParams& p, PlaneEstimate& out,
                         const Progress& progress)
{
	out = PlaneEstimate{};
	if (!in.xyz || !in.time || !in.traj || seeds.empty())
		return false;
	const unsigned threads = threadCount(in.threads, in.n);
	std::vector<std::array<double, 3>> sp;
	double slo[3] = {1e300, 1e300, 1e300}, shi[3] = {-1e300, -1e300, -1e300};
	for (uint32_t i : seeds)
	{
		if (i >= in.n)
			continue;
		const float* q = in.xyz + 3 * size_t(i);
		sp.push_back({q[0], q[1], q[2]});
		for (int d = 0; d < 3; ++d)
			slo[d] = std::min(slo[d], double(q[d])), shi[d] = std::max(shi[d], double(q[d]));
	}
	if (sp.empty())
		return false;
	const double R = std::max(p.seedRadius, p.excludeRadius);
	auto nearSeed = [&](const float* q, double r) {
		if (q[0] < slo[0] - r || q[0] > shi[0] + r || q[1] < slo[1] - r || q[1] > shi[1] + r || q[2] < slo[2] - r || q[2] > shi[2] + r)
			return false;
		for (const auto& s : sp)
		{
			const double dx = q[0] - s[0], dy = q[1] - s[1], dz = q[2] - s[2];
			if (dx * dx + dy * dy + dz * dz <= r * r)
				return true;
		}
		return false;
	};

	// samples: points around the seeds, with their scanner positions
	std::vector<std::vector<uint32_t>> near(threads);
	if (!parallelRange(in.n, threads, "Odhad roviny", progress, [&](size_t b, size_t e, unsigned ti) {
		    for (size_t i = b; i < e; ++i)
			    if (nearSeed(in.xyz + 3 * i, p.seedRadius))
				    near[ti].push_back(uint32_t(i));
	    }))
		return false;
	std::vector<uint32_t> cand;
	for (auto& v : near)
		cand.insert(cand.end(), v.begin(), v.end());
	std::sort(cand.begin(), cand.end());
	struct Sample
	{
		double g[3], s[3];
	};
	std::vector<Sample> smp;
	const size_t stride = std::max<size_t>(1, cand.size() / std::max<size_t>(1, p.maxSamples));
	size_t hint = 0;
	for (size_t k = 0; k < cand.size(); k += stride)
	{
		const uint32_t i = cand[k];
		Sample S;
		if (!in.traj->poseAt(in.time(i), hint, S.s))
			continue;
		const float* q = in.xyz + 3 * size_t(i);
		S.g[0] = q[0], S.g[1] = q[1], S.g[2] = q[2];
		smp.push_back(S);
	}
	out.samples = smp.size();
	if (smp.size() < 3)
		return false;

	// support: points around the scanners (reflections land within |g - s| of the scanner)
	double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
	for (const Sample& S : smp)
	{
		const double L = std::sqrt((S.g[0] - S.s[0]) * (S.g[0] - S.s[0]) + (S.g[1] - S.s[1]) * (S.g[1] - S.s[1]) + (S.g[2] - S.s[2]) * (S.g[2] - S.s[2]));
		for (int d = 0; d < 3; ++d)
			lo[d] = std::min(lo[d], S.s[d] - L), hi[d] = std::max(hi[d], S.s[d] + L);
	}
	auto inBox = [&](const float* q) {
		return q[0] >= lo[0] && q[0] <= hi[0] && q[1] >= lo[1] && q[1] <= hi[1] && q[2] >= lo[2] && q[2] <= hi[2];
	};
	std::vector<uint64_t> cnt(threads, 0);
	if (!parallelRange(in.n, threads, "Odhad roviny", progress, [&](size_t b, size_t e, unsigned ti) {
		    for (size_t i = b; i < e; ++i)
		    {
			    const float* q = in.xyz + 3 * i;
			    if (inBox(q) && !nearSeed(q, R))
				    ++cnt[ti];
		    }
	    }))
		return false;
	uint64_t total = 0;
	for (uint64_t c : cnt)
		total += c;
	const uint64_t sstride = std::max<uint64_t>(1, total / std::max<size_t>(1, p.maxSupport));
	const double vc = 0.10, vf = 0.05; // coarse / fine voxels
	auto key = [&](double x, double y, double z, double v) {
		const int64_t a = int64_t(std::floor((x - lo[0]) / v)), b = int64_t(std::floor((y - lo[1]) / v)), c = int64_t(std::floor((z - lo[2]) / v));
		return ((a & 0x1FFFFF) << 42) | ((b & 0x1FFFFF) << 21) | (c & 0x1FFFFF);
	};
	std::vector<std::vector<int64_t>> kc(threads), kf(threads);
	if (!parallelRange(in.n, threads, "Odhad roviny", progress, [&](size_t b, size_t e, unsigned ti) {
		    uint64_t k = 0;
		    for (size_t i = b; i < e; ++i)
		    {
			    const float* q = in.xyz + 3 * i;
			    if (!inBox(q) || nearSeed(q, R) || (k++ % sstride) != 0)
				    continue;
			    kc[ti].push_back(key(q[0], q[1], q[2], vc));
			    kf[ti].push_back(key(q[0], q[1], q[2], vf));
		    }
	    }))
		return false;
	std::unordered_set<int64_t> occC, occF;
	for (auto& v : kc)
	{
		occC.insert(v.begin(), v.end());
		std::vector<int64_t>().swap(v);
	}
	for (auto& v : kf)
	{
		occF.insert(v.begin(), v.end());
		std::vector<int64_t>().swap(v);
	}
	if (occC.empty())
		return false;

	// The rays to the ghosts pass through the mirror; the mirror sits on the first real surface they
	// cross (a wall, a cabinet front, a water surface), and that surface surrounds the place where the
	// rays cross it. A candidate plane (vertical every 1 deg, or horizontal; offsets every 2 cm between
	// the scanners and the ghosts) is scored by the COVERAGE of a 30 cm ring around the crossings with
	// real points on the plane (+-2.5 cm, 5 cm cells), times the share of samples it lies in front of.
	// "Real" = the point's own ray does not cross the candidate plane: the ghosts behind a mirror fill
	// the space behind it (also inside the wall) and are excluded this way. Of the strong offsets of
	// the best normal, the one nearest to the scanners wins (rays cross the wall's other face too).
	struct SupPt
	{
		float p[3], s[3];
		bool posed;
	};
	std::vector<SupPt> sup;
	{
		std::vector<std::vector<SupPt>> ps(threads);
		if (!parallelRange(in.n, threads, "Odhad roviny", progress, [&](size_t b, size_t e, unsigned ti) {
			    uint64_t k = 0;
			    size_t h = 0;
			    for (size_t i = b; i < e; ++i)
			    {
				    const float* q = in.xyz + 3 * i;
				    if (!inBox(q) || nearSeed(q, R) || (k++ % sstride) != 0)
					    continue;
				    SupPt sp;
				    sp.p[0] = q[0], sp.p[1] = q[1], sp.p[2] = q[2];
				    double S3[3];
				    sp.posed = in.traj->poseAt(in.time(i), h, S3);
				    sp.s[0] = float(S3[0]), sp.s[1] = float(S3[1]), sp.s[2] = float(S3[2]);
				    if (!sp.posed)
					    sp.s[0] = sp.s[1] = sp.s[2] = 0.f;
				    ps[ti].push_back(sp);
			    }
		    }))
			return false;
		for (auto& v : ps)
			sup.insert(sup.end(), v.begin(), v.end());
	}
	(void)occC;
	(void)occF;
	if (sup.size() < 50)
		return true;

	const double slab = 0.025, margin = 0.3, cellC = 0.05;
	struct Off
	{
		double d, cov, front; //!< offset, coverage score, mean distance from the scanners along the rays
	};
	auto dot = [](const double n[3], const float q[3]) { return double(q[0]) * n[0] + double(q[1]) * n[1] + double(q[2]) * n[2]; };
	auto dotd = [](const double n[3], const double q[3]) { return q[0] * n[0] + q[1] * n[1] + q[2] * n[2]; };
	auto scanNormal = [&](const double n[3], const double t1[3], const double t2[3], double dStep, double dLo, double dHi, bool useRange) {
		struct PP
		{
			float d, u, v, sd;
			bool posed;
		};
		std::vector<PP> pp(sup.size());
		for (size_t k = 0; k < sup.size(); ++k)
			pp[k] = {float(dot(n, sup[k].p)), float(dot(t1, sup[k].p)), float(dot(t2, sup[k].p)), float(dot(n, sup[k].s)), sup[k].posed};
		std::sort(pp.begin(), pp.end(), [](const PP& x, const PP& y) { return x.d < y.d; });
		struct SP
		{
			double a, b, ua, ub, va, vb;
		};
		std::vector<SP> sm(smp.size());
		double dmin = 1e300, dmax = -1e300;
		for (size_t k = 0; k < smp.size(); ++k)
		{
			const Sample& S = smp[k];
			sm[k] = {dotd(n, S.s), dotd(n, S.g), dotd(t1, S.s), dotd(t1, S.g), dotd(t2, S.s), dotd(t2, S.g)};
			dmin = std::min(dmin, std::min(sm[k].a, sm[k].b)), dmax = std::max(dmax, std::max(sm[k].a, sm[k].b));
		}
		if (useRange)
			dmin = dLo, dmax = dHi;
		std::vector<Off> res;
		std::vector<uint8_t> occ;
		for (double d = dmin; d <= dmax + 1e-9; d += dStep)
		{
			uint32_t valid = 0;
			double u0 = 1e300, u1 = -1e300, v0 = 1e300, v1 = -1e300, front = 0;
			for (const SP& o : sm)
			{
				const double sg = o.b > o.a ? 1.0 : -1.0;
				if ((d - o.a) * sg < 0.1 || (o.b - d) * sg < p.minDepth)
					continue;
				const double l = (d - o.a) / (o.b - o.a);
				const double u = o.ua + l * (o.ub - o.ua), v = o.va + l * (o.vb - o.va);
				u0 = std::min(u0, u), u1 = std::max(u1, u), v0 = std::min(v0, v), v1 = std::max(v1, v);
				front += (d - o.a) * sg;
				++valid;
			}
			if (valid < std::max<size_t>(3, sm.size() / 2))
				continue;
			front /= valid;
			const double iu0 = u0, iu1 = u1, iv0 = v0, iv1 = v1;
			u0 -= margin, u1 += margin, v0 -= margin, v1 += margin;
			const int nu = std::max(1, int(std::ceil((u1 - u0) / cellC))), nv = std::max(1, int(std::ceil((v1 - v0) / cellC)));
			if (size_t(nu) * size_t(nv) > 4000000)
				continue; // absurdly spread crossings
			occ.assign(size_t(nu) * size_t(nv), 0);
			auto lo = std::lower_bound(pp.begin(), pp.end(), float(d - slab), [](const PP& x, float v) { return x.d < v; });
			for (auto it = lo; it != pp.end() && it->d <= float(d + slab); ++it)
			{
				if (it->u < u0 || it->u > u1 || it->v < v0 || it->v > v1)
					continue;
				if (it->posed && (double(it->sd) - d) * (double(it->d) - d) <= 0)
					continue; // its ray crosses the candidate: seen through it (a ghost), not part of it
				const int cu = std::min(nu - 1, int((it->u - u0) / cellC)), cv = std::min(nv - 1, int((it->v - v0) / cellC));
				occ[size_t(cv) * size_t(nu) + size_t(cu)] = 1;
			}
			uint64_t ring = 0, hit = 0;
			for (int jv = 0; jv < nv; ++jv)
				for (int ju = 0; ju < nu; ++ju)
				{
					const double cu = u0 + (ju + 0.5) * cellC, cv = v0 + (jv + 0.5) * cellC;
					if (cu >= iu0 && cu <= iu1 && cv >= iv0 && cv <= iv1)
						continue; // the mirror itself
					++ring;
					hit += occ[size_t(jv) * size_t(nu) + size_t(ju)];
				}
			if (ring)
				res.push_back({d, double(hit) / double(ring) * double(valid) / double(sm.size()), front});
		}
		return res;
	};
	//! strongest coverage of a normal, and its chosen offset: the strong peak nearest to the scanners
	auto choose = [](const std::vector<Off>& r, double& maxCov) {
		maxCov = 0;
		for (const Off& o : r)
			maxCov = std::max(maxCov, o.cov);
		int pick = -1;
		for (int k = 0; k < int(r.size()); ++k)
		{
			if (r[size_t(k)].cov < 0.35 * maxCov)
				continue;
			if ((k > 0 && r[size_t(k - 1)].cov > r[size_t(k)].cov) || (k + 1 < int(r.size()) && r[size_t(k + 1)].cov > r[size_t(k)].cov))
				continue; // not a local maximum
			if (pick < 0 || r[size_t(k)].front < r[size_t(pick)].front)
				pick = k;
		}
		return pick;
	};
	const double deg = 3.14159265358979 / 180.0;
	struct NormalBest
	{
		double n[3], cov, d;
	};
	std::vector<NormalBest> nb;
	for (int a = 0; a < 181; a += (a < 180 ? 2 : 1))
	{
		double n[3], t1[3], t2[3];
		if (a < 180)
		{
			n[0] = std::cos(a * deg), n[1] = std::sin(a * deg), n[2] = 0;
			t1[0] = -std::sin(a * deg), t1[1] = std::cos(a * deg), t1[2] = 0;
			t2[0] = 0, t2[1] = 0, t2[2] = 1;
		}
		else
		{
			n[0] = 0, n[1] = 0, n[2] = 1;
			t1[0] = 1, t1[1] = 0, t1[2] = 0;
			t2[0] = 0, t2[1] = 1, t2[2] = 0;
		}
		const std::vector<Off> r = scanNormal(n, t1, t2, 0.02, 0, 0, false);
		double mc = 0;
		const int k = choose(r, mc);
		if (k >= 0)
			nb.push_back({{n[0], n[1], n[2]}, mc, r[size_t(k)].d});
		if (progress && (a % 20) == 0 && !progress("Odhad roviny", 0.75 + 0.2 * a / 181.0))
			return false;
	}
	if (nb.empty())
		return true; // no surface between the scanners and the ghosts
	size_t bi = 0;
	for (size_t k = 1; k < nb.size(); ++k)
		if (nb[k].cov > nb[bi].cov)
			bi = k;
	for (size_t k = 0; k < nb.size(); ++k)
	{
		const double c = std::abs(nb[k].n[0] * nb[bi].n[0] + nb[k].n[1] * nb[bi].n[1] + nb[k].n[2] * nb[bi].n[2]);
		if (c < std::cos(10 * deg))
			out.second = std::max(out.second, nb[k].cov);
	}
	// refine around the chosen offset: normal +-2 deg every 0.2 deg (vertical), offset +-6 cm every 5 mm
	const bool horizontal = std::abs(nb[bi].n[2]) > 0.5;
	double bnx = nb[bi].n[0], bny = nb[bi].n[1], bnz = nb[bi].n[2], bd = nb[bi].d, bcov = -1;
	const double a0 = std::atan2(nb[bi].n[1], nb[bi].n[0]);
	for (double da = horizontal ? 0.0 : -2.0; da <= (horizontal ? 0.0 : 2.0) + 1e-9; da += 0.2)
	{
		double n[3], t1[3], t2[3] = {0, 0, 1};
		if (horizontal)
		{
			n[0] = 0, n[1] = 0, n[2] = 1, t1[0] = 1, t1[1] = 0, t1[2] = 0, t2[0] = 0, t2[1] = 1, t2[2] = 0;
		}
		else
		{
			const double an = a0 + da * deg;
			n[0] = std::cos(an), n[1] = std::sin(an), n[2] = 0, t1[0] = -std::sin(an), t1[1] = std::cos(an), t1[2] = 0;
		}
		for (const Off& o : scanNormal(n, t1, t2, 0.005, nb[bi].d - 0.06, nb[bi].d + 0.06, true))
			if (o.cov > bcov)
				bcov = o.cov, bnx = n[0], bny = n[1], bnz = n[2], bd = o.d;
	}
	out.score = std::max(bcov, nb[bi].cov);
	out.horizontal = horizontal;
	{
		uint64_t c = 0;
		for (const Sample& S : smp)
		{
			const double a = S.s[0] * bnx + S.s[1] * bny + S.s[2] * bnz, b = S.g[0] * bnx + S.g[1] * bny + S.g[2] * bnz;
			const double sg = b > a ? 1.0 : -1.0;
			if ((bd - a) * sg >= 0.1 && (b - bd) * sg >= p.minDepth)
				++c;
		}
		out.confirmed = c;
	}

	// plane frame and the extent of the crossings of the confirmed samples
	const double nrm[3] = {bnx, bny, bnz};
	double o0[3] = {bnx * bd, bny * bd, bnz * bd};
	Plane pl;
	if (!Plane::fromPointNormal(o0, nrm, pl))
		return false;
	std::vector<std::array<double, 2>> uv;
	double cu = 0, cv = 0;
	for (const Sample& S : smp)
	{
		Crossing c;
		if (!crossing(pl, S.s, S.g, 0.0, c))
			continue;
		uv.push_back({c.u, c.v});
		cu += c.u, cv += c.v;
	}
	if (uv.empty())
		return false;
	cu /= double(uv.size()), cv /= double(uv.size());
	double X[3];
	pl.fromUV(cu, cv, X);
	for (int k = 0; k < 3; ++k)
		pl.o[k] = X[k];
	std::vector<double> us, vs;
	for (const auto& q : uv)
		us.push_back(q[0] - cu), vs.push_back(q[1] - cv);
	std::sort(us.begin(), us.end());
	std::sort(vs.begin(), vs.end());
	const size_t tr = us.size() / 50; // ignore 2 % on each side
	out.u0 = us[tr], out.u1 = us[us.size() - 1 - tr], out.v0 = vs[tr], out.v1 = vs[vs.size() - 1 - tr];
	out.plane = pl;
	out.ok = true;
	return true;
}

// =====================================================================================
// snapping a drawn line to the wall

bool snapVerticalPlane(const float* xyz, size_t n, const double a[3], const double b[3], double band, double maxAngleDeg, Plane& out,
                       SnapInfo& info, unsigned threadsReq, const Progress& progress)
{
	info = SnapInfo{};
	Plane base;
	if (!xyz || !Plane::vertical(a, b, base))
		return false;
	out = base;
	const double halfLen = 0.5 * std::hypot(b[0] - a[0], b[1] - a[1]);
	const double uLim = halfLen + 0.3;
	const double wide = band + halfLen * std::tan(maxAngleDeg * 3.14159265358979 / 180.0); // rotation reach at the ends
	const unsigned threads = threadCount(threadsReq, n);

	// pass 1: count, pass 2: collect (u, d) with a stride to keep at most ~1.5 M points
	std::vector<uint64_t> cnt(threads, 0);
	auto inBand = [&](const float* q, double& u, double& d) {
		const double P[3] = {q[0], q[1], q[2]};
		d = base.dist(P);
		if (std::abs(d) > wide)
			return false;
		double v;
		base.toUV(P, u, v);
		return std::abs(u) <= uLim;
	};
	if (!parallelRange(n, threads, "Prichytenie na stenu", progress, [&](size_t s, size_t e, unsigned ti) {
		    for (size_t i = s; i < e; ++i)
		    {
			    double u, d;
			    if (inBand(xyz + 3 * i, u, d))
				    ++cnt[ti];
		    }
	    }))
		return false;
	uint64_t total = 0;
	for (uint64_t c : cnt)
		total += c;
	info.bandPoints = total;
	if (total < 200)
		return true; // not enough points: keep the drawn plane
	const uint64_t stride = std::max<uint64_t>(1, total / 1500000);
	std::vector<std::vector<std::array<float, 2>>> pts(threads);
	if (!parallelRange(n, threads, "Prichytenie na stenu", progress, [&](size_t s, size_t e, unsigned ti) {
		    uint64_t k = 0;
		    for (size_t i = s; i < e; ++i)
		    {
			    double u, d;
			    if (inBand(xyz + 3 * i, u, d) && (k++ % stride) == 0)
				    pts[ti].push_back({float(u), float(d)});
		    }
	    }))
		return false;
	std::vector<std::array<float, 2>> P;
	for (auto& v : pts)
		P.insert(P.end(), v.begin(), v.end());

	const double bin = 0.01;
	const int nb = int(std::ceil(2 * band / bin));
	auto histogram = [&](double th, std::vector<double>& h) {
		h.assign(size_t(nb), 0.0);
		const double cs = std::cos(th), sn = std::sin(th);
		for (const auto& q : P)
		{
			const double d = q[1] * cs - q[0] * sn;
			const int k = int(std::floor((d + band) / bin));
			if (k >= 0 && k < nb)
				h[size_t(k)] += 1.0;
		}
	};
	auto sharpness = [&](double th) {
		std::vector<double> h;
		histogram(th, h);
		double s = 0;
		for (double v : h)
			s += v * v;
		return s;
	};
	const double deg = 3.14159265358979 / 180.0;
	double bestTh = 0, best = -1;
	for (double t = -maxAngleDeg; t <= maxAngleDeg + 1e-9; t += 0.25)
	{
		const double s = sharpness(t * deg);
		if (s > best)
			best = s, bestTh = t;
	}
	for (double t = bestTh - 0.25; t <= bestTh + 0.25 + 1e-9; t += 0.02)
	{
		const double s = sharpness(t * deg);
		if (s > best)
			best = s, bestTh = t;
	}
	const double th = bestTh * deg;
	std::vector<double> h;
	histogram(th, h);
	std::vector<double> hs(h.size(), 0.0);
	for (int k = 0; k < nb; ++k)
		for (int d = -1; d <= 1; ++d)
			if (k + d >= 0 && k + d < nb)
				hs[size_t(k)] += h[size_t(k + d)];
	const double mx = *std::max_element(hs.begin(), hs.end());
	if (mx < 50)
		return true;
	// wall faces = local maxima >= 30 % of the strongest; take the one nearest to the drawn line
	int pick = -1;
	double pickDist = 1e300;
	for (int k = 0; k < nb; ++k)
	{
		const double v = hs[size_t(k)];
		if (v < 0.3 * mx)
			continue;
		if ((k > 0 && hs[size_t(k - 1)] > v) || (k + 1 < nb && hs[size_t(k + 1)] > v))
			continue;
		const double c = -band + (k + 0.5) * bin;
		if (std::abs(c) < pickDist)
			pickDist = std::abs(c), pick = k;
	}
	if (pick < 0)
		return true;
	// refine: mean of the points within 1.5 cm of the face
	const double c0 = -band + (pick + 0.5) * bin;
	const double cs = std::cos(th), sn = std::sin(th);
	double sum = 0;
	uint64_t m = 0;
	for (const auto& q : P)
	{
		const double d = q[1] * cs - q[0] * sn;
		if (std::abs(d - c0) <= 0.015)
			sum += d, ++m;
	}
	if (m < 30)
		return true;
	const double off = sum / double(m);

	Plane pl = base;
	for (int k = 0; k < 3; ++k)
	{
		pl.u[k] = cs * base.u[k] + sn * base.n[k];
		pl.n[k] = -sn * base.u[k] + cs * base.n[k];
		pl.o[k] = base.o[k] + off * pl.n[k];
	}
	out = pl;
	info.snapped = true;
	info.offset = off;
	info.angleDeg = bestTh;
	info.facePoints = m * stride;
	return true;
}

} // namespace ghost
