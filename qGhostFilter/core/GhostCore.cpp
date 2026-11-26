#include "GhostCore.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <numeric>
#include <thread>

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

int dominantSide(const CrossMap& map, const Polygon& poly)
{
	const auto s = polygonSums(map, poly);
	if (s[0] == 0 && s[1] == 0)
		return -1;
	return s[0] >= s[1] ? 0 : 1;
}

Polygon autoRegion(const CrossMap& map, int side, double u, double v, double relThreshold, bool rectangle)
{
	Polygon none;
	const int nu = map.nu, nv = map.nv;
	if (nu < 3 || nv < 3 || map.side[0].empty())
		return none;
	// counts of the chosen side, smoothed 3x3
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
	const int su = int((u - map.u0) / map.cell), sv = int((v - map.v0) / map.cell);
	if (su < 0 || sv < 0 || su >= nu || sv >= nv)
		return none;
	// local maximum around the click (the click may land on a sparse spot)
	const int r = std::max(1, int(0.25 / map.cell));
	float peak = 0;
	for (int iv = std::max(0, sv - r); iv <= std::min(nv - 1, sv + r); ++iv)
		for (int iu = std::max(0, su - r); iu <= std::min(nu - 1, su + r); ++iu)
			peak = std::max(peak, g[map.index(iu, iv)]);
	if (peak <= 0)
		return none;
	const float thr = float(relThreshold) * peak;
	// seed: the cell nearest to the click above the threshold
	int seed = -1;
	double best = 1e300;
	for (int iv = std::max(0, sv - r); iv <= std::min(nv - 1, sv + r); ++iv)
		for (int iu = std::max(0, su - r); iu <= std::min(nu - 1, su + r); ++iu)
			if (g[map.index(iu, iv)] >= thr)
			{
				const double d = double(iu - su) * (iu - su) + double(iv - sv) * (iv - sv);
				if (d < best)
					best = d, seed = int(map.index(iu, iv));
			}
	if (seed < 0)
		return none;
	std::vector<uint8_t> seen(g.size(), 0);
	std::vector<int> stack = {seed};
	seen[size_t(seed)] = 1;
	std::vector<std::array<double, 2>> corners;
	size_t count = 0;
	while (!stack.empty())
	{
		const int k = stack.back();
		stack.pop_back();
		++count;
		const int iu = k % nu, iv = k / nu;
		const double u0 = map.u0 + iu * map.cell, v0 = map.v0 + iv * map.cell;
		corners.push_back({u0, v0});
		corners.push_back({u0 + map.cell, v0});
		corners.push_back({u0, v0 + map.cell});
		corners.push_back({u0 + map.cell, v0 + map.cell});
		const int nb[4][2] = {{iu - 1, iv}, {iu + 1, iv}, {iu, iv - 1}, {iu, iv + 1}};
		for (const auto& q : nb)
		{
			if (q[0] < 0 || q[1] < 0 || q[0] >= nu || q[1] >= nv)
				continue;
			const size_t kk = map.index(q[0], q[1]);
			if (!seen[kk] && g[kk] >= thr)
			{
				seen[kk] = 1;
				stack.push_back(int(kk));
			}
		}
	}
	if (count < 4)
		return none;
	if (rectangle)
	{
		double umin = corners[0][0], umax = umin, vmin = corners[0][1], vmax = vmin;
		for (const auto& q : corners)
			umin = std::min(umin, q[0]), umax = std::max(umax, q[0]), vmin = std::min(vmin, q[1]), vmax = std::max(vmax, q[1]);
		return Polygon{{umin, vmin}, {umax, vmin}, {umax, vmax}, {umin, vmax}};
	}
	// convex hull (monotone chain)
	std::sort(corners.begin(), corners.end());
	corners.erase(std::unique(corners.begin(), corners.end()), corners.end());
	auto turn = [](const std::array<double, 2>& o, const std::array<double, 2>& a, const std::array<double, 2>& b) {
		return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
	};
	Polygon hull(2 * corners.size());
	size_t k = 0;
	for (size_t i = 0; i < corners.size(); ++i)
	{
		while (k >= 2 && turn(hull[k - 2], hull[k - 1], corners[i]) <= 0)
			--k;
		hull[k++] = corners[i];
	}
	for (size_t i = corners.size() - 1, t = k + 1; i > 0; --i)
	{
		while (k >= t && turn(hull[k - 2], hull[k - 1], corners[i - 1]) <= 0)
			--k;
		hull[k++] = corners[i - 1];
	}
	hull.resize(k > 0 ? k - 1 : 0);
	return hull;
}

// =====================================================================================
// filter

bool filterGhosts(const Input& in, const Plane& plane, const Polygon& poly, const FilterParams& p, FilterResult& out,
                  const Progress& progress)
{
	out = FilterResult{};
	if (!in.xyz || !in.time || !in.traj || in.traj->size() < 2 || poly.size() < 3)
		return false;
	double umin = poly[0][0], umax = umin, vmin = poly[0][1], vmax = vmin;
	for (const auto& q : poly)
		umin = std::min(umin, q[0]), umax = std::max(umax, q[0]), vmin = std::min(vmin, q[1]), vmax = std::max(vmax, q[1]);
	umin -= p.buffer, umax += p.buffer, vmin -= p.buffer, vmax += p.buffer;

	const unsigned threads = threadCount(in.threads, in.n);
	struct Local
	{
		std::vector<uint32_t> idx;
		std::vector<float> depth;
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
			if (p.side >= 0 && c.side != p.side)
				continue;
			if (c.u < umin || c.u > umax || c.v < vmin || c.v > vmax)
				continue;
			if (!insideOrNear(poly, c.u, c.v, p.buffer))
				continue;
			L.idx.push_back(uint32_t(i));
			L.depth.push_back(float(c.depth));
		}
	});
	if (!ok)
		return false;

	std::vector<float> depth;
	for (Local& L : loc)
	{
		out.ghosts.insert(out.ghosts.end(), L.idx.begin(), L.idx.end());
		depth.insert(depth.end(), L.depth.begin(), L.depth.end());
		out.posed += L.posed; // points near the plane are skipped before their pose and not counted
		out.noPose += L.noPose;
	}
	// chunks are contiguous and processed in order per thread: indices are already sorted
	if (!std::is_sorted(out.ghosts.begin(), out.ghosts.end()))
		std::sort(out.ghosts.begin(), out.ghosts.end());
	if (!depth.empty())
	{
		std::nth_element(depth.begin(), depth.begin() + depth.size() / 2, depth.end());
		out.depthMedian = depth[depth.size() / 2];
		out.depthMax = *std::max_element(depth.begin(), depth.end());
	}
	return true;
}

} // namespace ghost
