// TreeSeg core - individual tree segmentation for dense (SLAM / TLS) forest point clouds.
//
// Pipeline
//  1. voxelisation (working resolution)
//  2. robust DTM + height above ground (HAG)
//  3. stem detection: locally vertical surfaces (horizontal normals) in a low height band,
//     clustered into fragments, fragments stacked into stems (tolerates occlusion gaps)
//  4. multi-source shortest-path growing on a voxel kNN graph from all stems at once;
//     edge cost = length^gapPenalty, so crossing gaps between crowns is expensive
//  5. understory separation: vegetation reached only through low paths far from the stem
//  6. stem-less tall clusters -> extra trees, small trees -> understory
//  7. per tree: DBH (RANSAC + geometric circle fit), height, crown projection area

#include "TreeSegCore.h"
#include "nanoflann.hpp"

#include <algorithm>
#include <exception>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <mutex>
#include <numeric>
#include <queue>
#include <random>
#include <sstream>
#include <thread>
#include <unordered_map>

namespace treeseg
{
namespace
{

using Vec3 = std::array<float, 3>;

// ---------------------------------------------------------------- utilities

struct Cancelled
{
};

class Progress
{
public:
	explicit Progress(ProgressFn fn) : m_fn(std::move(fn)) {}
	void operator()(int pct, const std::string& msg)
	{
		if (m_fn && !m_fn(pct, msg))
			throw Cancelled{};
	}

private:
	ProgressFn m_fn;
};

int threadCount(int requested)
{
	if (requested > 0)
		return requested;
	unsigned hc = std::thread::hardware_concurrency();
	return hc == 0 ? 4 : static_cast<int>(hc);
}

template <class F> void parallelFor(size_t n, int threads, F&& fn)
{
	if (n == 0)
		return;
	threads = std::max(1, std::min<int>(threads, static_cast<int>((n + 1023) / 1024)));
	if (threads == 1)
	{
		fn(size_t(0), n);
		return;
	}
	std::vector<std::thread> pool;
	std::exception_ptr err;
	std::mutex errMutex;
	size_t chunk = (n + threads - 1) / threads;
	for (int t = 0; t < threads; ++t)
	{
		size_t b = t * chunk, e = std::min(n, b + chunk);
		if (b >= e)
			break;
		pool.emplace_back([&fn, &err, &errMutex, b, e]() {
			try
			{
				fn(b, e);
			}
			catch (...)
			{
				std::lock_guard<std::mutex> lk(errMutex);
				if (!err)
					err = std::current_exception();
			}
		});
	}
	for (auto& th : pool)
		th.join();
	if (err)
		std::rethrow_exception(err);
}

struct UnionFind
{
	std::vector<int32_t> p;
	explicit UnionFind(size_t n) : p(n) { std::iota(p.begin(), p.end(), 0); }
	int32_t find(int32_t x)
	{
		while (p[x] != x)
		{
			p[x] = p[p[x]];
			x = p[x];
		}
		return x;
	}
	void unite(int32_t a, int32_t b)
	{
		a = find(a);
		b = find(b);
		if (a != b)
			p[std::max(a, b)] = std::min(a, b);
	}
};

// nanoflann adaptor
struct CloudAdaptor
{
	const std::vector<Vec3>& pts;
	explicit CloudAdaptor(const std::vector<Vec3>& p) : pts(p) {}
	inline size_t kdtree_get_point_count() const { return pts.size(); }
	inline float kdtree_get_pt(size_t i, size_t d) const { return pts[i][d]; }
	template <class BBOX> bool kdtree_get_bbox(BBOX&) const { return false; }
};
using KDTree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, CloudAdaptor>, CloudAdaptor, 3, uint32_t>;

struct CloudAdaptor2D
{
	const std::vector<std::array<float, 2>>& pts;
	explicit CloudAdaptor2D(const std::vector<std::array<float, 2>>& p) : pts(p) {}
	inline size_t kdtree_get_point_count() const { return pts.size(); }
	inline float kdtree_get_pt(size_t i, size_t d) const { return pts[i][d]; }
	template <class BBOX> bool kdtree_get_bbox(BBOX&) const { return false; }
};
using KDTree2D = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, CloudAdaptor2D>, CloudAdaptor2D, 2, uint32_t>;

// symmetric 3x3 eigen decomposition (Jacobi). Eigenvalues ascending, eigenvectors in columns.
void eigenSym3(const double A_in[3][3], double w[3], double V[3][3])
{
	double A[3][3];
	for (int i = 0; i < 3; ++i)
		for (int j = 0; j < 3; ++j)
		{
			A[i][j] = A_in[i][j];
			V[i][j] = (i == j) ? 1.0 : 0.0;
		}
	for (int sweep = 0; sweep < 50; ++sweep)
	{
		double off = std::abs(A[0][1]) + std::abs(A[0][2]) + std::abs(A[1][2]);
		if (off < 1e-15)
			break;
		for (int p = 0; p < 2; ++p)
			for (int q = p + 1; q < 3; ++q)
			{
				if (std::abs(A[p][q]) < 1e-18)
					continue;
				double theta = (A[q][q] - A[p][p]) / (2.0 * A[p][q]);
				double t = (theta >= 0 ? 1.0 : -1.0) / (std::abs(theta) + std::sqrt(theta * theta + 1.0));
				double c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
				for (int k = 0; k < 3; ++k)
				{
					double akp = A[k][p], akq = A[k][q];
					A[k][p] = c * akp - s * akq;
					A[k][q] = s * akp + c * akq;
				}
				for (int k = 0; k < 3; ++k)
				{
					double apk = A[p][k], aqk = A[q][k];
					A[p][k] = c * apk - s * aqk;
					A[q][k] = s * apk + c * aqk;
				}
				for (int k = 0; k < 3; ++k)
				{
					double vkp = V[k][p], vkq = V[k][q];
					V[k][p] = c * vkp - s * vkq;
					V[k][q] = s * vkp + c * vkq;
				}
			}
	}
	int idx[3] = {0, 1, 2};
	std::sort(idx, idx + 3, [&](int a, int b) { return A[a][a] < A[b][b]; });
	double Vs[3][3];
	for (int c = 0; c < 3; ++c)
	{
		w[c] = A[idx[c]][idx[c]];
		for (int r = 0; r < 3; ++r)
			Vs[r][c] = V[r][idx[c]];
	}
	for (int r = 0; r < 3; ++r)
		for (int c = 0; c < 3; ++c)
			V[r][c] = Vs[r][c];
}

// ---------------------------------------------------------------- voxel grid

struct VoxelGrid
{
	std::vector<uint64_t> keys;   // sorted
	std::vector<Vec3> centroid;
	std::vector<uint32_t> count;
	std::vector<uint32_t> pointVoxel; // per point (only when requested)
	double ox = 0, oy = 0, oz = 0, size = 1;

	static uint64_t pack(int64_t ix, int64_t iy, int64_t iz)
	{
		return (uint64_t(ix & 0x1FFFFF) << 42) | (uint64_t(iy & 0x1FFFFF) << 21) | uint64_t(iz & 0x1FFFFF);
	}
	uint64_t keyOf(float x, float y, float z) const
	{
		return pack(int64_t(std::floor((x - ox) / size)), int64_t(std::floor((y - oy) / size)), int64_t(std::floor((z - oz) / size)));
	}
	int64_t find(uint64_t k) const
	{
		auto it = std::lower_bound(keys.begin(), keys.end(), k);
		if (it == keys.end() || *it != k)
			return -1;
		return it - keys.begin();
	}
};

// pts: local float coordinates; subset: optional list of point indices to use
VoxelGrid voxelize(const std::vector<Vec3>& pts, const std::vector<uint32_t>* subset, double size, bool keepMapping,
                   const Vec3& minCorner)
{
	VoxelGrid g;
	g.size = size;
	g.ox = minCorner[0];
	g.oy = minCorner[1];
	g.oz = minCorner[2];
	size_t n = subset ? subset->size() : pts.size();
	std::vector<std::pair<uint64_t, uint32_t>> kv(n);
	for (size_t i = 0; i < n; ++i)
	{
		uint32_t pi = subset ? (*subset)[i] : uint32_t(i);
		const Vec3& p = pts[pi];
		kv[i] = {g.keyOf(p[0], p[1], p[2]), pi};
	}
	std::sort(kv.begin(), kv.end());
	if (keepMapping)
		g.pointVoxel.assign(pts.size(), std::numeric_limits<uint32_t>::max());
	std::array<double, 3> acc{0, 0, 0};
	uint32_t cnt = 0;
	for (size_t i = 0; i < n; ++i)
	{
		const Vec3& p = pts[kv[i].second];
		acc[0] += p[0];
		acc[1] += p[1];
		acc[2] += p[2];
		++cnt;
		if (keepMapping)
			g.pointVoxel[kv[i].second] = uint32_t(g.keys.size());
		if (i + 1 == n || kv[i + 1].first != kv[i].first)
		{
			g.keys.push_back(kv[i].first);
			g.centroid.push_back({float(acc[0] / cnt), float(acc[1] / cnt), float(acc[2] / cnt)});
			g.count.push_back(cnt);
			acc = {0, 0, 0};
			cnt = 0;
		}
	}
	return g;
}

// ---------------------------------------------------------------- DTM

struct DTM
{
	double x0 = 0, y0 = 0, cell = 1;
	int nx = 0, ny = 0;
	std::vector<float> z;

	float at(int i, int j) const { return z[size_t(j) * nx + i]; }
	float height(float x, float y) const
	{
		double fx = (x - x0) / cell - 0.5, fy = (y - y0) / cell - 0.5;
		fx = std::min(std::max(fx, 0.0), double(nx - 1) - 1e-6);
		fy = std::min(std::max(fy, 0.0), double(ny - 1) - 1e-6);
		int i = int(fx), j = int(fy);
		int i1 = std::min(i + 1, nx - 1), j1 = std::min(j + 1, ny - 1);
		double ax = fx - i, ay = fy - j;
		return float(at(i, j) * (1 - ax) * (1 - ay) + at(i1, j) * ax * (1 - ay) + at(i, j1) * (1 - ax) * ay + at(i1, j1) * ax * ay);
	}
};

// nearest-valid fill (multi-source BFS, 8-connected)
void fillNearest(std::vector<float>& g, int nx, int ny)
{
	std::vector<int> q;
	q.reserve(g.size());
	for (size_t i = 0; i < g.size(); ++i)
		if (!std::isnan(g[i]))
			q.push_back(int(i));
	if (q.empty())
	{
		std::fill(g.begin(), g.end(), 0.f);
		return;
	}
	for (size_t h = 0; h < q.size(); ++h)
	{
		int c = q[h], cx = c % nx, cy = c / nx;
		for (int dy = -1; dy <= 1; ++dy)
			for (int dx = -1; dx <= 1; ++dx)
			{
				int x = cx + dx, y = cy + dy;
				if (x < 0 || y < 0 || x >= nx || y >= ny)
					continue;
				int k = y * nx + x;
				if (std::isnan(g[k]))
				{
					g[k] = g[c];
					q.push_back(k);
				}
			}
	}
}

DTM computeDTM(const VoxelGrid& vg, const Params& p)
{
	DTM d;
	d.cell = p.dtmCell;
	float minx = std::numeric_limits<float>::max(), miny = minx, maxx = -minx, maxy = -minx;
	for (auto& c : vg.centroid)
	{
		minx = std::min(minx, c[0]);
		miny = std::min(miny, c[1]);
		maxx = std::max(maxx, c[0]);
		maxy = std::max(maxy, c[1]);
	}
	d.x0 = minx;
	d.y0 = miny;
	d.nx = int((maxx - minx) / d.cell) + 1;
	d.ny = int((maxy - miny) / d.cell) + 1;
	const float NaN = std::numeric_limits<float>::quiet_NaN();
	std::vector<float> zmin(size_t(d.nx) * d.ny, std::numeric_limits<float>::max());
	for (auto& c : vg.centroid)
	{
		int i = std::min(d.nx - 1, int((c[0] - d.x0) / d.cell));
		int j = std::min(d.ny - 1, int((c[1] - d.y0) / d.cell));
		float& z = zmin[size_t(j) * d.nx + i];
		z = std::min(z, c[2]);
	}
	std::vector<char> valid(zmin.size());
	for (size_t i = 0; i < zmin.size(); ++i)
	{
		valid[i] = zmin[i] < std::numeric_limits<float>::max();
		if (!valid[i])
			zmin[i] = NaN;
	}

	int half = std::max(1, int(std::round(p.dtmWindow / d.cell / 2)));
	std::vector<float> g = zmin;
	for (int it = 0; it < 3; ++it)
	{
		std::vector<float> filled = g;
		fillNearest(filled, d.nx, d.ny);
		std::vector<float> ref(g.size());
		std::vector<float> buf;
		for (int y = 0; y < d.ny; ++y)
			for (int x = 0; x < d.nx; ++x)
			{
				buf.clear();
				for (int yy = std::max(0, y - half); yy <= std::min(d.ny - 1, y + half); ++yy)
					for (int xx = std::max(0, x - half); xx <= std::min(d.nx - 1, x + half); ++xx)
						buf.push_back(filled[size_t(yy) * d.nx + xx]);
				size_t k = buf.size() / 5; // 20th percentile
				std::nth_element(buf.begin(), buf.begin() + k, buf.end());
				ref[size_t(y) * d.nx + x] = buf[k];
			}
		bool changed = false;
		for (size_t i = 0; i < g.size(); ++i)
			if (!std::isnan(g[i]) && g[i] > ref[i] + p.dtmMaxStep)
			{
				g[i] = NaN;
				changed = true;
			}
		if (!changed)
			break;
	}
	fillNearest(g, d.nx, d.ny);
	// gaussian smoothing (sigma = 1 cell)
	const float k5[5] = {0.0545f, 0.2442f, 0.4026f, 0.2442f, 0.0545f};
	std::vector<float> tmp(g.size());
	for (int y = 0; y < d.ny; ++y)
		for (int x = 0; x < d.nx; ++x)
		{
			float s = 0;
			for (int t = -2; t <= 2; ++t)
				s += k5[t + 2] * g[size_t(y) * d.nx + std::min(d.nx - 1, std::max(0, x + t))];
			tmp[size_t(y) * d.nx + x] = s;
		}
	for (int y = 0; y < d.ny; ++y)
		for (int x = 0; x < d.nx; ++x)
		{
			float s = 0;
			for (int t = -2; t <= 2; ++t)
				s += k5[t + 2] * tmp[size_t(std::min(d.ny - 1, std::max(0, y + t))) * d.nx + x];
			g[size_t(y) * d.nx + x] = s;
		}
	d.z = std::move(g);
	return d;
}

// ---------------------------------------------------------------- circle fit

struct Circle
{
	double cx = 0, cy = 0, r = -1, rmse = -1;
	size_t inliers = 0;
	double coverage = 0; // angular coverage [deg]
};

bool circleFrom3(const std::array<float, 2>& a, const std::array<float, 2>& b, const std::array<float, 2>& c, double& cx, double& cy, double& r)
{
	double ax = a[0], ay = a[1], bx = b[0], by = b[1], qx = c[0], qy = c[1];
	double d = 2 * (ax * (by - qy) + bx * (qy - ay) + qx * (ay - by));
	if (std::abs(d) < 1e-12)
		return false;
	double a2 = ax * ax + ay * ay, b2 = bx * bx + by * by, c2 = qx * qx + qy * qy;
	cx = (a2 * (by - qy) + b2 * (qy - ay) + c2 * (ay - by)) / d;
	cy = (a2 * (qx - bx) + b2 * (ax - qx) + c2 * (bx - ax)) / d;
	r = std::hypot(ax - cx, ay - cy);
	return true;
}

Circle fitCircleRobust(const std::vector<std::array<float, 2>>& pts, double rMin, double rMax, double tol, uint32_t seed)
{
	Circle best;
	if (pts.size() < 10)
		return best;
	std::mt19937 rng(seed);
	std::uniform_int_distribution<size_t> U(0, pts.size() - 1);
	size_t bestCount = 0;
	double bcx = 0, bcy = 0, br = 0;
	for (int it = 0; it < 300; ++it)
	{
		size_t i = U(rng), j = U(rng), k = U(rng);
		if (i == j || j == k || i == k)
			continue;
		double cx, cy, r;
		if (!circleFrom3(pts[i], pts[j], pts[k], cx, cy, r) || r < rMin || r > rMax)
			continue;
		size_t c = 0;
		for (auto& q : pts)
			if (std::abs(std::hypot(q[0] - cx, q[1] - cy) - r) < tol)
				++c;
		if (c > bestCount)
		{
			bestCount = c;
			bcx = cx;
			bcy = cy;
			br = r;
		}
	}
	if (bestCount < 10)
		return best;
	// geometric refinement (Gauss-Newton) on inliers
	std::vector<std::array<float, 2>> in;
	for (int pass = 0; pass < 3; ++pass)
	{
		in.clear();
		for (auto& q : pts)
			if (std::abs(std::hypot(q[0] - bcx, q[1] - bcy) - br) < tol)
				in.push_back(q);
		if (in.size() < 10)
			return best;
		for (int gn = 0; gn < 10; ++gn)
		{
			double JtJ[3][3] = {{0}}, Jtr[3] = {0};
			for (auto& q : in)
			{
				double dx = q[0] - bcx, dy = q[1] - bcy, d = std::hypot(dx, dy);
				if (d < 1e-9)
					continue;
				double J[3] = {-dx / d, -dy / d, -1.0}, res = d - br;
				for (int a = 0; a < 3; ++a)
				{
					Jtr[a] += J[a] * res;
					for (int b = 0; b < 3; ++b)
						JtJ[a][b] += J[a] * J[b];
				}
			}
			// solve 3x3 (Cramer)
			auto det3 = [](double M[3][3]) {
				return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
				       M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
			};
			double D = det3(JtJ);
			if (std::abs(D) < 1e-18)
				break;
			double delta[3];
			for (int c = 0; c < 3; ++c)
			{
				double M[3][3];
				for (int r = 0; r < 3; ++r)
					for (int cc = 0; cc < 3; ++cc)
						M[r][cc] = (cc == c) ? -Jtr[r] : JtJ[r][cc];
				delta[c] = det3(M) / D;
			}
			bcx += delta[0];
			bcy += delta[1];
			br += delta[2];
			if (std::abs(delta[0]) + std::abs(delta[1]) + std::abs(delta[2]) < 1e-6)
				break;
		}
	}
	if (br < rMin || br > rMax)
		return best;
	double ss = 0;
	std::vector<char> bins(36, 0);
	for (auto& q : in)
	{
		double d = std::hypot(q[0] - bcx, q[1] - bcy) - br;
		ss += d * d;
		double ang = std::atan2(q[1] - bcy, q[0] - bcx);
		int b = std::min(35, std::max(0, int((ang + 3.14159265358979) / (6.28318530717959) * 36)));
		bins[b] = 1;
	}
	best.cx = bcx;
	best.cy = bcy;
	best.r = br;
	best.inliers = in.size();
	best.rmse = std::sqrt(ss / in.size());
	best.coverage = 10.0 * std::count(bins.begin(), bins.end(), 1);
	return best;
}

double convexHullArea(std::vector<std::array<float, 2>> P)
{
	if (P.size() < 3)
		return 0;
	std::sort(P.begin(), P.end());
	P.erase(std::unique(P.begin(), P.end()), P.end());
	if (P.size() < 3)
		return 0;
	auto cross = [](const std::array<float, 2>& O, const std::array<float, 2>& A, const std::array<float, 2>& B) {
		return double(A[0] - O[0]) * (B[1] - O[1]) - double(A[1] - O[1]) * (B[0] - O[0]);
	};
	std::vector<std::array<float, 2>> H(2 * P.size());
	size_t k = 0;
	for (size_t i = 0; i < P.size(); ++i)
	{
		while (k >= 2 && cross(H[k - 2], H[k - 1], P[i]) <= 0)
			--k;
		H[k++] = P[i];
	}
	for (size_t i = P.size() - 1, t = k + 1; i > 0; --i)
	{
		while (k >= t && cross(H[k - 2], H[k - 1], P[i - 1]) <= 0)
			--k;
		H[k++] = P[i - 1];
	}
	H.resize(k - 1);
	double a = 0;
	for (size_t i = 0; i < H.size(); ++i)
	{
		const auto& p = H[i];
		const auto& q = H[(i + 1) % H.size()];
		a += double(p[0]) * q[1] - double(q[0]) * p[1];
	}
	return std::abs(a) * 0.5;
}

// stem model: XY axis as a linear function of height above ground
struct Stem
{
	std::vector<uint32_t> samples;   // indices into the stem-detection sample cloud
	std::vector<uint32_t> seedNodes; // graph nodes (stems found by the descent analysis)
	double hMin = 0, hMax = 0;
	double ax = 0, bx = 0, ay = 0, by = 0; // x(h) = ax + bx*h
	bool fromDescent = false;
	Circle circle;                   // at breast height (r < 0: not measurable)
	double axisX(double h) const { return ax + bx * h; }
	double axisY(double h) const { return ay + by * h; }
};

// least squares x(h), y(h); slope limited to avoid wild extrapolation
template <class F> void fitAxis(Stem& st, size_t count, F&& xyh)
{
	double sw = 0, sh1 = 0, shh = 0, sx = 0, sy = 0, shx = 0, shy = 0;
	for (size_t i = 0; i < count; ++i)
	{
		double x, y, h;
		xyh(i, x, y, h);
		sw += 1;
		sh1 += h;
		shh += h * h;
		sx += x;
		sy += y;
		shx += h * x;
		shy += h * y;
	}
	if (sw < 1)
		return;
	st.bx = st.by = 0;
	double den = sw * shh - sh1 * sh1;
	if (den > 1e-9 * sw * sw)
	{
		st.bx = (sw * shx - sh1 * sx) / den;
		st.by = (sw * shy - sh1 * sy) / den;
	}
	st.bx = std::max(-0.5, std::min(0.5, st.bx));
	st.by = std::max(-0.5, std::min(0.5, st.by));
	st.ax = (sx - st.bx * sh1) / sw;
	st.ay = (sy - st.by * sh1) / sw;
}

// circle at breast height from the stem-surface samples (band widened when occluded)
Circle stemCircle(const Stem& st, const std::vector<Vec3>& S, const std::vector<float>& sh, const Params& p, uint32_t seed)
{
	const double h0 = p.dbhHeight;
	std::vector<std::array<float, 2>> ring;
	for (double band = p.dbhBand; band <= 0.6 && ring.size() < 25; band += 0.1)
	{
		ring.clear();
		for (auto s : st.samples)
			if (std::abs(sh[s] - h0) <= band)
			{
				// remove the lean so that a wider band still projects onto one circle
				double dh = sh[s] - h0;
				ring.push_back({float(S[s][0] - st.bx * dh), float(S[s][1] - st.by * dh)});
			}
	}
	Circle c = fitCircleRobust(ring, 0.02, p.maxStemWidth / 2, std::max(0.01, p.stemSampling * 0.6), seed);
	if (!(c.r > 0 && c.coverage >= 120 && c.rmse < 0.25 * c.r + 0.01))
		c = Circle();
	return c;
}

} // namespace

// =====================================================================================

Result segment(const double* xyz, size_t n, const Params& p, ProgressFn progressFn)
{
	Result res;
	Progress progress(progressFn);
	std::ostringstream log;
	log << std::fixed << std::setprecision(2);
	const int nThreads = threadCount(p.numThreads);

	try
	{
		if (n == 0)
			return res;
		progress(0, "Preparing");

		// ---- local float coordinates
		double gmin[3] = {xyz[0], xyz[1], xyz[2]};
		for (size_t i = 0; i < n; ++i)
			for (int d = 0; d < 3; ++d)
				gmin[d] = std::min(gmin[d], xyz[3 * i + d]);
		std::vector<Vec3> pts(n);
		for (size_t i = 0; i < n; ++i)
			pts[i] = {float(xyz[3 * i] - gmin[0]), float(xyz[3 * i + 1] - gmin[1]), float(xyz[3 * i + 2] - gmin[2])};
		const Vec3 origin{0.f, 0.f, 0.f};

		// ---- 1. voxelisation
		progress(2, "Voxelisation");
		VoxelGrid vox = voxelize(pts, nullptr, p.voxelSize, true, origin);
		const size_t nv = vox.centroid.size();
		log << "Points: " << n << ", voxels (" << p.voxelSize << " m): " << nv << "\n";

		// ---- 2. DTM + HAG
		progress(8, "Terrain model");
		DTM dtm = computeDTM(vox, p);
		std::vector<float> vh(nv);
		parallelFor(nv, nThreads, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
				vh[i] = vox.centroid[i][2] - dtm.height(vox.centroid[i][0], vox.centroid[i][1]);
		});
		res.hag.resize(n);
		parallelFor(n, nThreads, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
				res.hag[i] = pts[i][2] - dtm.height(pts[i][0], pts[i][1]);
		});

		// ---- 3. stem detection
		progress(15, "Stem detection: features");
		std::vector<uint32_t> band;
		for (size_t i = 0; i < n; ++i)
			if (res.hag[i] > p.stemMinH && res.hag[i] < p.stemMaxH)
				band.push_back(uint32_t(i));
		VoxelGrid sg = voxelize(pts, &band, p.stemSampling, false, origin);
		std::vector<uint32_t>().swap(band);
		const std::vector<Vec3>& S = sg.centroid;
		const size_t ns = S.size();
		std::vector<float> sh(ns);
		for (size_t i = 0; i < ns; ++i)
			sh[i] = S[i][2] - dtm.height(S[i][0], S[i][1]);

		CloudAdaptor sAd(S);
		KDTree sTree(3, sAd, nanoflann::KDTreeSingleIndexAdaptorParams(16));
		sTree.buildIndex();

		std::vector<char> cand(ns, 0);
		const float r2 = float(p.normalRadius * p.normalRadius);
		parallelFor(ns, nThreads, [&](size_t b, size_t e) {
			std::vector<nanoflann::ResultItem<uint32_t, float>> nb;
			nanoflann::SearchParameters sp;
			sp.sorted = false;
			for (size_t i = b; i < e; ++i)
			{
				nb.clear();
				sTree.radiusSearch(S[i].data(), r2, nb, sp);
				if (nb.size() < 8)
					continue;
				double m[3] = {0, 0, 0};
				for (auto& r : nb)
					for (int d = 0; d < 3; ++d)
						m[d] += S[r.first][d];
				for (int d = 0; d < 3; ++d)
					m[d] /= nb.size();
				double C[3][3] = {{0}};
				for (auto& r : nb)
				{
					double v[3] = {S[r.first][0] - m[0], S[r.first][1] - m[1], S[r.first][2] - m[2]};
					for (int a = 0; a < 3; ++a)
						for (int c = 0; c < 3; ++c)
							C[a][c] += v[a] * v[c];
				}
				double w[3], V[3][3];
				eigenSym3(C, w, V);
				if (w[2] <= 0)
					continue;
				double vert = 1.0 - std::abs(V[2][0]);
				double sca = std::max(0.0, w[0]) / w[2];
				if (vert > p.minVerticality && sca < 0.1)
					cand[i] = 1;
			}
		});

		progress(25, "Stem detection: clustering");
		std::vector<uint32_t> candIdx;
		for (size_t i = 0; i < ns; ++i)
			if (cand[i])
				candIdx.push_back(uint32_t(i));
		std::vector<Vec3> C(candIdx.size());
		for (size_t i = 0; i < candIdx.size(); ++i)
			C[i] = S[candIdx[i]];
		std::vector<Stem> stems;
		if (!C.empty())
		{
			CloudAdaptor cAd(C);
			KDTree cTree(3, cAd, nanoflann::KDTreeSingleIndexAdaptorParams(16));
			cTree.buildIndex();
			// --- arcs: connected pieces of vertical surface within thin height slices.
			// Working per slice keeps thick trunks (whose 3D component is often glued to
			// branches / shrubs / neighbours) and splits wide components into stem-sized arcs.
			const double sliceH = 0.3;
			std::vector<int32_t> slice(C.size());
			for (size_t i = 0; i < C.size(); ++i)
				slice[i] = int32_t(std::floor((sh[candIdx[i]] - p.stemMinH) / sliceH));
			UnionFind uf(C.size());
			const float e2 = float(2.5 * p.stemSampling) * float(2.5 * p.stemSampling);
			{
				std::vector<nanoflann::ResultItem<uint32_t, float>> nb;
				nanoflann::SearchParameters sp;
				sp.sorted = false;
				for (size_t i = 0; i < C.size(); ++i)
				{
					nb.clear();
					cTree.radiusSearch(C[i].data(), e2, nb, sp);
					for (auto& r : nb)
						if (r.first > i && slice[r.first] == slice[i])
							uf.unite(int32_t(i), int32_t(r.first));
				}
			}
			std::unordered_map<int32_t, std::vector<uint32_t>> comps;
			for (size_t i = 0; i < C.size(); ++i)
				comps[uf.find(int32_t(i))].push_back(uint32_t(i));

			struct Arc
			{
				std::vector<uint32_t> idx; // into S
				float cx, cy, hlo, hhi, ext;
				int32_t slice;
			};
			std::vector<Arc> arcs;
			for (auto& kv : comps)
			{
				auto& ii = kv.second;
				if (ii.size() < 8)
					continue;
				double mx = 0, my = 0;
				float hlo = 1e9f, hhi = -1e9f, xlo = 1e9f, xhi = -1e9f, ylo = 1e9f, yhi = -1e9f;
				for (auto k : ii)
				{
					uint32_t s = candIdx[k];
					mx += S[s][0];
					my += S[s][1];
					hlo = std::min(hlo, sh[s]);
					hhi = std::max(hhi, sh[s]);
					xlo = std::min(xlo, S[s][0]);
					xhi = std::max(xhi, S[s][0]);
					ylo = std::min(ylo, S[s][1]);
					yhi = std::max(yhi, S[s][1]);
				}
				float ext = std::max(xhi - xlo, yhi - ylo);
				if (ext > p.maxStemWidth)
					continue; // wall, fence, dense foliage
				if (hhi - hlo < 0.5 * sliceH)
					continue; // flat piece (leaf, branch top)
				Arc a;
				a.idx.reserve(ii.size());
				for (auto k : ii)
					a.idx.push_back(candIdx[k]);
				a.cx = float(mx / ii.size());
				a.cy = float(my / ii.size());
				a.hlo = hlo;
				a.hhi = hhi;
				a.ext = ext;
				a.slice = slice[ii[0]];
				arcs.push_back(std::move(a));
			}
			log << "Stem arcs: " << arcs.size() << "\n";

			// --- stack arcs into stems (spatial hash on arc centroids)
			UnionFind fu(arcs.size());
			{
				const double cell = std::max(0.05, p.stemMergeDist);
				std::unordered_map<uint64_t, std::vector<uint32_t>> grid;
				auto ckey = [](int64_t gx, int64_t gy) { return (uint64_t(gx & 0xFFFFFFFF) << 32) | uint64_t(gy & 0xFFFFFFFF); };
				for (size_t i = 0; i < arcs.size(); ++i)
					grid[ckey(int64_t(std::floor(arcs[i].cx / cell)), int64_t(std::floor(arcs[i].cy / cell)))].push_back(uint32_t(i));
				const int maxSliceGap = std::max(1, int(std::ceil(p.stemMergeGap / sliceH)));
				for (size_t i = 0; i < arcs.size(); ++i)
				{
					int64_t gx = int64_t(std::floor(arcs[i].cx / cell)), gy = int64_t(std::floor(arcs[i].cy / cell));
					for (int64_t dx = -1; dx <= 1; ++dx)
						for (int64_t dy = -1; dy <= 1; ++dy)
						{
							auto it = grid.find(ckey(gx + dx, gy + dy));
							if (it == grid.end())
								continue;
							for (uint32_t j : it->second)
							{
								if (j <= i)
									continue;
								int ds = std::abs(arcs[i].slice - arcs[j].slice);
								double d = std::hypot(arcs[i].cx - arcs[j].cx, arcs[i].cy - arcs[j].cy);
								// arcs of one ring in the same slice: centroids closer than the ring size
								double lim = (ds == 0) ? std::min<double>(p.stemMergeDist, 0.5 * (arcs[i].ext + arcs[j].ext)) : p.stemMergeDist;
								if (ds <= maxSliceGap && d <= lim)
									fu.unite(int32_t(i), int32_t(j));
							}
						}
				}
			}
			std::unordered_map<int32_t, std::vector<size_t>> groups;
			for (size_t i = 0; i < arcs.size(); ++i)
				groups[fu.find(int32_t(i))].push_back(i);
			for (auto& kv : groups)
			{
				Stem st;
				st.hMin = 1e9;
				st.hMax = -1e9;
				std::vector<char> usedSlice;
				for (auto fi : kv.second)
				{
					st.samples.insert(st.samples.end(), arcs[fi].idx.begin(), arcs[fi].idx.end());
					st.hMin = std::min<double>(st.hMin, arcs[fi].hlo);
					st.hMax = std::max<double>(st.hMax, arcs[fi].hhi);
					if (arcs[fi].slice >= 0)
					{
						if (size_t(arcs[fi].slice) >= usedSlice.size())
							usedSlice.resize(arcs[fi].slice + 1, 0);
						usedSlice[arcs[fi].slice] = 1;
					}
				}
				int nSl = int(std::count(usedSlice.begin(), usedSlice.end(), 1));
				if (st.hMax - st.hMin < p.minStemLength || st.hMin > p.maxStemBaseH || st.samples.size() < 60)
					continue;
				// visible in enough slices (occlusion tolerant, but not one tall blob)
				if (nSl < std::max(3, int(0.4 * (st.hMax - st.hMin) / sliceH)))
					continue;
				fitAxis(st, st.samples.size(), [&](size_t i, double& x, double& y, double& h) {
					uint32_t q = st.samples[i];
					x = S[q][0];
					y = S[q][1];
					h = sh[q];
				});
				stems.push_back(std::move(st));
			}
			for (auto& st : stems)
				st.circle = stemCircle(st, S, sh, p, 1234u);
			// merge duplicates (arcs of one thick trunk stacked into two chains, two
			// overlapping circles cannot be two trees)
			for (bool merged = true; merged;)
			{
				merged = false;
				for (size_t i = 0; i < stems.size() && !merged; ++i)
					for (size_t j = i + 1; j < stems.size() && !merged; ++j)
					{
						const double h = p.dbhHeight;
						double d = std::hypot(stems[i].axisX(h) - stems[j].axisX(h), stems[i].axisY(h) - stems[j].axisY(h));
						double ri = stems[i].circle.r > 0 ? stems[i].circle.r : 0.0, rj = stems[j].circle.r > 0 ? stems[j].circle.r : 0.0;
						if (d < std::max(p.stemDuplicateDist, ri + rj + 0.05))
						{
							Stem& A = stems[i];
							A.samples.insert(A.samples.end(), stems[j].samples.begin(), stems[j].samples.end());
							A.hMin = std::min(A.hMin, stems[j].hMin);
							A.hMax = std::max(A.hMax, stems[j].hMax);
							fitAxis(A, A.samples.size(), [&](size_t k, double& x, double& y, double& hh) {
								uint32_t q = A.samples[k];
								x = S[q][0];
								y = S[q][1];
								hh = sh[q];
							});
							A.circle = stemCircle(A, S, sh, p, 1234u);
							stems.erase(stems.begin() + j);
							merged = true;
						}
					}
			}
			// deterministic order (by position)
			std::sort(stems.begin(), stems.end(), [](const Stem& a, const Stem& b) {
				return a.ay != b.ay ? a.ay > b.ay : a.ax < b.ax;
			});
		}
		log << "Stems detected: " << stems.size() << "\n";

		// ---- 4. graph growing
		progress(35, "Building neighbourhood graph");
		std::vector<uint32_t> nodeOf(nv, std::numeric_limits<uint32_t>::max());
		std::vector<uint32_t> nodes;
		for (size_t i = 0; i < nv; ++i)
			if (vh[i] >= p.groundTolerance)
			{
				nodeOf[i] = uint32_t(nodes.size());
				nodes.push_back(uint32_t(i));
			}
		const size_t nn = nodes.size();
		std::vector<Vec3> NP(nn);
		std::vector<float> NH(nn);
		for (size_t i = 0; i < nn; ++i)
		{
			NP[i] = vox.centroid[nodes[i]];
			NH[i] = vh[nodes[i]];
		}
		const int K = std::max(4, p.graphK);
		const uint32_t NONE = std::numeric_limits<uint32_t>::max();
		std::vector<uint32_t> nbr(nn * size_t(K), NONE);
		if (nn > 0)
		{
			CloudAdaptor nAd(NP);
			KDTree nTree(3, nAd, nanoflann::KDTreeSingleIndexAdaptorParams(16));
			nTree.buildIndex();
			const float gr2 = float(p.graphRadius * p.graphRadius);
			std::atomic<size_t> done{0};
			parallelFor(nn, nThreads, [&](size_t b, size_t e) {
				std::vector<uint32_t> idx(K + 1);
				std::vector<float> d2(K + 1);
				for (size_t i = b; i < e; ++i)
				{
					size_t f = nTree.knnSearch(NP[i].data(), K + 1, idx.data(), d2.data());
					int c = 0;
					for (size_t k = 0; k < f && c < K; ++k)
						if (idx[k] != i && d2[k] <= gr2)
							nbr[i * K + c++] = idx[k];
				}
			});
		}

		const float INF = std::numeric_limits<float>::infinity();
		std::vector<float> cost(nn, INF), pathMax(nn, 0.f);
		std::vector<int32_t> label(nn, -1);
		std::vector<char> isStem(nn, 0);
		const double inv = 1.0 / p.voxelSize;
		auto edgeCost = [&](uint32_t a, uint32_t b) {
			double dx = NP[a][0] - NP[b][0], dy = NP[a][1] - NP[b][1], dz = NP[a][2] - NP[b][2];
			double L = std::sqrt(dx * dx + dy * dy + dz * dz) * inv; // in voxel units
			return float(std::pow(std::max(L, 1e-3), p.gapPenalty));
		};

		// A node of low vegetation, reached only along low paths and away from its stem,
		// is labelled understory later; it must not carry the label further, otherwise
		// shrubs bridge a stem to the trunk of a neighbouring tree and merge the two.
		auto isBarrier = [&](uint32_t u) {
			if (isStem[u] || label[u] < 0 || NH[u] >= p.understoryHeight)
				return false;
			const Stem& st = stems[label[u]];
			double h = std::min<double>(NH[u], st.hMax);
			return std::hypot(NP[u][0] - st.axisX(h), NP[u][1] - st.axisY(h)) > p.understoryDist;
		};

		// multi-source shortest paths from all stems
		auto grow = [&](int pctFrom, int pctTo) {
			std::fill(cost.begin(), cost.end(), INF);
			std::fill(pathMax.begin(), pathMax.end(), 0.f);
			std::fill(label.begin(), label.end(), -1);
			std::fill(isStem.begin(), isStem.end(), 0);
			using QE = std::pair<float, uint32_t>;
			std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
			auto seed = [&](uint32_t nd, size_t s) {
				if (label[nd] >= 0)
					return;
				label[nd] = int32_t(s);
				cost[nd] = 0;
				pathMax[nd] = NH[nd];
				isStem[nd] = 1;
				pq.push({0.f, nd});
			};
			for (size_t s = 0; s < stems.size(); ++s)
			{
				for (auto si : stems[s].samples)
				{
					int64_t v = vox.find(vox.keyOf(S[si][0], S[si][1], S[si][2]));
					if (v >= 0 && nodeOf[v] != NONE)
						seed(nodeOf[v], s);
				}
				for (auto nd : stems[s].seedNodes)
					seed(nd, s);
			}
			size_t settled = 0;
			while (!pq.empty())
			{
				const float c = pq.top().first;
				const uint32_t u = pq.top().second;
				pq.pop();
				if (c > cost[u])
					continue;
				if ((++settled & 0x3FFFF) == 0)
					progress(pctFrom + int((pctTo - pctFrom) * double(settled) / std::max<size_t>(1, nn)), "Growing trees from stems");
				if (isBarrier(u))
					continue; // understory reached through low vegetation does not propagate
				for (int k = 0; k < K; ++k)
				{
					uint32_t v = nbr[size_t(u) * K + k];
					if (v == NONE)
						break;
					float nc = c + edgeCost(u, v);
					if (nc < cost[v])
					{
						cost[v] = nc;
						label[v] = label[u];
						pathMax[v] = std::max(pathMax[u], NH[v]);
						pq.push({nc, v});
					}
				}
			}
			// kNN graph is not symmetric: let unreached nodes pull a label from reached neighbours
			for (int pass = 0; pass < 50; ++pass)
			{
				size_t changed = 0;
				for (size_t i = 0; i < nn; ++i)
				{
					if (label[i] >= 0)
						continue;
					float best = INF;
					uint32_t bj = NONE;
					for (int k = 0; k < K; ++k)
					{
						uint32_t j = nbr[i * K + k];
						if (j == NONE)
							break;
						if (label[j] >= 0 && !isBarrier(j))
						{
							float cc = cost[j] + edgeCost(uint32_t(i), j);
							if (cc < best)
							{
								best = cc;
								bj = j;
							}
						}
					}
					if (bj != NONE)
					{
						label[i] = label[bj];
						cost[i] = best;
						pathMax[i] = std::max(pathMax[bj], NH[i]);
						++changed;
					}
				}
				if (!changed)
					break;
			}
		};

		// Descent analysis: low vegetation that is reached only by climbing up a stem and
		// descending again (path max height far above the point) is the trunk of a tree
		// whose stem was not detected - otherwise its whole crown would be merged into the
		// neighbour. Such trunks become new seeds and the growing is repeated.
		const int maxRounds = p.descentRounds;
		for (int round = 0; round <= maxRounds; ++round)
		{
			progress(50 + round * 10, round == 0 ? "Growing trees from stems" : "Re-growing with recovered stems");
			grow(50 + round * 10, 58 + round * 10);
			if (round == maxRounds || stems.empty())
				break;
			const float lowH = float(p.maxStemBaseH + 1.0);
			std::vector<char> flag(nn, 0);
			for (size_t i = 0; i < nn; ++i)
				if (label[i] >= 0 && !isStem[i] && NH[i] < lowH && pathMax[i] - NH[i] > p.descentMin)
				{
					const Stem& st = stems[label[i]];
					double h = std::min<double>(NH[i], st.hMax);
					if (std::hypot(NP[i][0] - st.axisX(h), NP[i][1] - st.axisY(h)) > 0.5 * p.understoryDist)
						flag[i] = 1;
				}
			UnionFind duf(nn);
			for (size_t i = 0; i < nn; ++i)
			{
				if (!flag[i])
					continue;
				for (int k = 0; k < K; ++k)
				{
					uint32_t j = nbr[i * K + k];
					if (j == NONE)
						break;
					if (flag[j])
						duf.unite(int32_t(i), int32_t(j));
				}
			}
			std::unordered_map<int32_t, std::vector<uint32_t>> dcl;
			for (size_t i = 0; i < nn; ++i)
				if (flag[i])
					dcl[duf.find(int32_t(i))].push_back(uint32_t(i));
			size_t added = 0;
			for (auto& kv : dcl)
			{
				auto& ii = kv.second;
				if (ii.size() < 20)
					continue;
				float hlo = 1e9f, hhi = -1e9f;
				for (auto i : ii)
				{
					hlo = std::min(hlo, NH[i]);
					hhi = std::max(hhi, NH[i]);
				}
				if (hlo > p.maxStemBaseH || hhi - hlo < 0.75 * p.minStemLength)
					continue;
				// trunk-like: the lowest metre must be narrow (shrubs are wide)
				float xlo = 1e9f, xhi = -1e9f, ylo = 1e9f, yhi = -1e9f;
				std::vector<uint32_t> trunk;
				for (auto i : ii)
					if (NH[i] <= hlo + 1.0f)
					{
						xlo = std::min(xlo, NP[i][0]);
						xhi = std::max(xhi, NP[i][0]);
						ylo = std::min(ylo, NP[i][1]);
						yhi = std::max(yhi, NP[i][1]);
						trunk.push_back(i);
					}
				if (std::max(xhi - xlo, yhi - ylo) > p.maxStemWidth + 2 * p.voxelSize)
					continue;
				Stem st;
				st.fromDescent = true;
				st.hMin = hlo;
				st.hMax = hhi;
				st.seedNodes = trunk;
				fitAxis(st, trunk.size(), [&](size_t k, double& x, double& y, double& h) {
					x = NP[trunk[k]][0];
					y = NP[trunk[k]][1];
					h = NH[trunk[k]];
				});
				// stem-surface samples of this trunk (for DBH)
				std::vector<nanoflann::ResultItem<uint32_t, float>> nb;
				for (double h = hlo; h <= hhi; h += 0.25)
				{
					float q[3] = {float(st.axisX(h)), float(st.axisY(h)), 0.f};
					q[2] = float(dtm.height(q[0], q[1]) + h);
					nb.clear();
					sTree.radiusSearch(q, float(std::pow(0.5 * p.maxStemWidth, 2)), nb);
					for (auto& r : nb)
						if (cand[r.first] && std::abs(sh[r.first] - h) <= 0.125)
							st.samples.push_back(r.first);
				}
				stems.push_back(std::move(st));
				++added;
			}
			log << "Hidden stems recovered (round " << (round + 1) << "): " << added << "\n";
			if (!added)
				break;
		}

		// ---- 5. understory
		progress(82, "Understory separation");
		std::vector<uint8_t> ncls(nn, CLS_UNCLASSIFIED);
		for (size_t i = 0; i < nn; ++i)
		{
			if (label[i] < 0)
				continue;
			const Stem& st = stems[label[i]];
			if (isStem[i])
			{
				ncls[i] = CLS_STEM;
				continue;
			}
			double h = NH[i];
			double dx = NP[i][0] - st.axisX(std::min(h, st.hMax)), dy = NP[i][1] - st.axisY(std::min(h, st.hMax));
			if (h < p.understoryHeight && std::hypot(dx, dy) > p.understoryDist)
			{
				label[i] = -1;
				ncls[i] = CLS_UNDERSTORY;
			}
			else
				ncls[i] = CLS_CROWN;
		}

		// ---- 6. unassigned clusters
		std::vector<int32_t> treeOfStem(stems.size());
		std::iota(treeOfStem.begin(), treeOfStem.end(), 0);
		int32_t nextLabel = int32_t(stems.size());
		std::vector<char> extraTree; // per label >= stems.size()
		{
			// only vegetation above the understory layer can form a stem-less tree; otherwise
			// a continuous shrub layer would chain everything into one "tree"
			auto eligible = [&](size_t i) { return label[i] < 0 && ncls[i] != CLS_UNDERSTORY && NH[i] >= p.understoryHeight; };
			UnionFind uf(nn);
			for (size_t i = 0; i < nn; ++i)
			{
				if (!eligible(i))
					continue;
				for (int k = 0; k < K; ++k)
				{
					uint32_t j = nbr[i * K + k];
					if (j == NONE)
						break;
					if (eligible(j))
						uf.unite(int32_t(i), int32_t(j));
				}
			}
			struct Ext
			{
				float hmin, hmax;
				size_t n;
			};
			std::unordered_map<int32_t, Ext> ext;
			for (size_t i = 0; i < nn; ++i)
				if (eligible(i))
				{
					auto r = uf.find(int32_t(i));
					auto it = ext.find(r);
					if (it == ext.end())
						ext[r] = {NH[i], NH[i], 1};
					else
					{
						it->second.hmin = std::min(it->second.hmin, NH[i]);
						it->second.hmax = std::max(it->second.hmax, NH[i]);
						++it->second.n;
					}
				}
			std::unordered_map<int32_t, int32_t> newLabel;
			for (auto& kv : ext)
			{
				const Ext& e = kv.second;
				if (p.detectStemlessTrees && e.hmax >= p.minTreeHeight && e.hmin <= p.understoryHeight + 1.0 && e.hmax - e.hmin >= 1.5 && e.n >= 50)
					newLabel[kv.first] = nextLabel++;
			}
			for (size_t i = 0; i < nn; ++i)
			{
				if (label[i] >= 0)
					continue;
				if (eligible(i))
				{
					auto it = newLabel.find(uf.find(int32_t(i)));
					if (it != newLabel.end())
					{
						label[i] = it->second;
						ncls[i] = CLS_CROWN;
						continue;
					}
				}
				ncls[i] = (NH[i] < p.understoryHeight) ? CLS_UNDERSTORY : CLS_UNCLASSIFIED;
			}
			log << "Stem-less tall clusters added as trees: " << newLabel.size() << "\n";
		}

		// ---- 7. per-tree statistics & filtering
		progress(88, "Tree statistics");
		const int32_t nLabels = nextLabel;
		std::vector<float> lMaxH(nLabels, -1e9f), lMinZ(nLabels, 1e9f);
		std::vector<size_t> lCount(nLabels, 0);
		for (size_t i = 0; i < nn; ++i)
			if (label[i] >= 0)
			{
				lMaxH[label[i]] = std::max(lMaxH[label[i]], NH[i]);
				lCount[label[i]] += vox.count[nodes[i]];
			}
		std::vector<int32_t> finalId(nLabels, 0);
		int32_t tid = 0;
		for (int32_t l = 0; l < nLabels; ++l)
			if (lCount[l] > 0 && lMaxH[l] >= p.minTreeHeight)
				finalId[l] = ++tid;
		for (size_t i = 0; i < nn; ++i)
			if (label[i] >= 0 && finalId[label[i]] == 0)
			{
				label[i] = -1;
				ncls[i] = CLS_UNDERSTORY;
			}

		res.trees.resize(tid);
		std::vector<std::vector<std::array<float, 2>>> hullPts(tid);
		for (size_t i = 0; i < nn; ++i)
			if (label[i] >= 0)
			{
				int t = finalId[label[i]] - 1;
				hullPts[t].push_back({NP[i][0], NP[i][1]});
			}
		for (int32_t l = 0; l < nLabels; ++l)
		{
			if (!finalId[l])
				continue;
			TreeInfo& T = res.trees[finalId[l] - 1];
			T.id = finalId[l];
			T.height = lMaxH[l];
			T.pointCount = lCount[l];
			T.crownArea = convexHullArea(hullPts[T.id - 1]);
			if (l < int32_t(stems.size()))
			{
				const Stem& st = stems[l];
				T.stemDetected = true;
				double bx = st.axisX(0), by = st.axisY(0);
				T.x = bx + gmin[0];
				T.y = by + gmin[1];
				T.z = dtm.height(float(bx), float(by)) + gmin[2];
				Circle c = stemCircle(st, S, sh, p, 1234u + uint32_t(l));
				if (c.r > 0)
				{
					T.dbh = 2 * c.r;
					T.dbhRmse = c.rmse;
				}
			}
			else
			{
				T.stemDetected = false;
				// position = lowest voxels' mean
				double sx = 0, sy = 0;
				size_t sc = 0;
				for (size_t i = 0; i < nn; ++i)
					if (label[i] == l && NH[i] < 1.0f)
					{
						sx += NP[i][0];
						sy += NP[i][1];
						++sc;
					}
				if (sc == 0)
					for (auto& h : hullPts[T.id - 1])
					{
						sx += h[0];
						sy += h[1];
						++sc;
					}
				sx /= std::max<size_t>(1, sc);
				sy /= std::max<size_t>(1, sc);
				T.x = sx + gmin[0];
				T.y = sy + gmin[1];
				T.z = dtm.height(float(sx), float(sy)) + gmin[2];
			}
		}

		// ---- 8. back to points
		progress(95, "Writing labels");
		res.treeId.assign(n, 0);
		res.cls.assign(n, CLS_GROUND);
		parallelFor(n, nThreads, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				uint32_t v = vox.pointVoxel[i];
				uint32_t nd = nodeOf[v];
				if (nd == NONE)
				{
					res.cls[i] = CLS_GROUND;
					continue;
				}
				res.cls[i] = ncls[nd];
				if (label[nd] >= 0)
					res.treeId[i] = finalId[label[nd]];
			}
		});
		size_t nStemTrees = 0;
		for (auto& t : res.trees)
			nStemTrees += t.stemDetected;
		log << "Trees: " << res.trees.size() << " (with detected stem: " << nStemTrees << ")\n";
		progress(100, "Done");
	}
	catch (const Cancelled&)
	{
		res = Result();
		res.cancelled = true;
		log << "Cancelled by user\n";
	}
	res.log = log.str();
	return res;
}

std::string treesToCSV(const std::vector<TreeInfo>& trees, char sep)
{
	std::ostringstream o;
	o << "TreeID" << sep << "X" << sep << "Y" << sep << "Z" << sep << "Height_m" << sep << "DBH_cm" << sep << "DBH_RMSE_cm" << sep
	  << "CrownArea_m2" << sep << "Points" << sep << "StemDetected\n";
	for (auto& t : trees)
	{
		o << t.id << sep << std::fixed << std::setprecision(3) << t.x << sep << t.y << sep << t.z << sep << std::setprecision(2) << t.height
		  << sep;
		if (t.dbh > 0)
			o << std::setprecision(1) << t.dbh * 100 << sep << t.dbhRmse * 100;
		else
			o << sep;
		o << sep << std::setprecision(2) << t.crownArea << sep << t.pointCount << sep << (t.stemDetected ? 1 : 0) << "\n";
	}
	return o.str();
}

} // namespace treeseg
