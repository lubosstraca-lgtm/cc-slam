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
#include <cstdlib>
#include <exception>
#include <array>
#include <chrono>
#include <cfloat>
#include <deque>
#include <fstream>
#include <climits>
#include <set>
#include <functional>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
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

//! a point without a voxel (left out by Params::skip)
constexpr uint32_t kNoVoxel = std::numeric_limits<uint32_t>::max();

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

// ---------------------------------------------------------------- point access

// read-only view on xyz float triplets (no copy)
struct PtsView
{
	const Vec3* d = nullptr;
	size_t n = 0;
	PtsView() = default;
	PtsView(const std::vector<Vec3>& v) : d(v.data()), n(v.size()) {}
	PtsView(const Vec3* p, size_t c) : d(p), n(c) {}
	size_t size() const { return n; }
	const Vec3& operator[](size_t i) const { return d[i]; }
};

// input points: double (copied to local floats) or float (used in place)
struct PointsIn
{
	const double* dbl = nullptr;
	const float* flt = nullptr;
	size_t n = 0;
	const float* intensity = nullptr; // optional
};

// local float points + offset (gmin) such that input = local + gmin
struct LocalPoints
{
	std::vector<Vec3> own;
	PtsView view;
	double gmin[3] = {0, 0, 0};
	explicit LocalPoints(const PointsIn& in)
	{
		if (in.flt)
		{
			view = PtsView(reinterpret_cast<const Vec3*>(in.flt), in.n);
			return;
		}
		const double* xyz = in.dbl;
		const size_t n = in.n;
		if (n == 0 || !xyz)
			return;
		for (int d = 0; d < 3; ++d)
			gmin[d] = xyz[d];
		for (size_t i = 0; i < n; ++i)
			for (int d = 0; d < 3; ++d)
				gmin[d] = std::min(gmin[d], xyz[3 * i + d]);
		own.resize(n);
		for (size_t i = 0; i < n; ++i)
			own[i] = {float(xyz[3 * i] - gmin[0]), float(xyz[3 * i + 1] - gmin[1]), float(xyz[3 * i + 2] - gmin[2])};
		view = PtsView(own);
	}
};
static_assert(sizeof(Vec3) == 3 * sizeof(float), "Vec3 must be 3 packed floats");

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
VoxelGrid voxelize(const PtsView& pts, const std::vector<uint32_t>* subset, double size, bool keepMapping,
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
	std::vector<uint8_t> mask; // 1 footprint, 2 observed ground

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

// ext (optional): xmin, ymin, xmax, ymax of the grid (e.g. extent of the whole cloud when the
// DTM is built from ground points only)
DTM computeDTM(const VoxelGrid& vg, const Params& p, const float* ext = nullptr)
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
	if (ext)
	{
		minx = std::min(minx, ext[0]);
		miny = std::min(miny, ext[1]);
		maxx = std::max(maxx, ext[2]);
		maxy = std::max(maxy, ext[3]);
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
	d.mask.assign(g.size(), 0);
	for (size_t i = 0; i < g.size(); ++i)
		d.mask[i] = !std::isnan(g[i]) ? 2 : (valid[i] ? 1 : 0);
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

// convex hull (Andrew monotone chain), CCW, without repeated first point
std::vector<std::array<float, 2>> convexHull(std::vector<std::array<float, 2>> P)
{
	std::sort(P.begin(), P.end());
	P.erase(std::unique(P.begin(), P.end()), P.end());
	if (P.size() < 3)
		return P;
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
	return H;
}

double polygonArea(const std::vector<std::array<float, 2>>& H)
{
	if (H.size() < 3)
		return 0;
	double a = 0;
	for (size_t i = 0; i < H.size(); ++i)
	{
		const auto& p = H[i];
		const auto& q = H[(i + 1) % H.size()];
		a += double(p[0]) * q[1] - double(q[0]) * p[1];
	}
	return std::abs(a) * 0.5;
}

double convexHullArea(std::vector<std::array<float, 2>> P)
{
	return polygonArea(convexHull(std::move(P)));
}

// stem model: XY axis as a linear function of height above ground
struct Stem
{
	std::vector<uint32_t> samples;   // indices into the stem-detection sample cloud
	std::vector<uint32_t> seedNodes; // graph nodes (stems found by the descent analysis)
	double hMin = 0, hMax = 0;
	double ax = 0, bx = 0, ay = 0, by = 0; // x(h) = ax + bx*h
	bool fromDescent = false;
	bool fromTop = false;            // aerial data: tree seeded from its top (no stem found)
	bool fromLine = false;           // aerial data: trunk found as a vertical line of returns
	std::vector<uint32_t> seedVoxels;// aerial data: voxels around the tree top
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

// terrain from external classified ground (same grid as the SLAM DTM); vox: voxels of the cloud
// (or of its ground points) used to estimate the vertical offset
static void applyExternalGround(DTM& dtm, const VoxelGrid& vox, const ExternalGround* ground, const double* gmin, std::ostringstream& log)
{
	if (!ground || !ground->xyz || ground->n == 0)
		return;
	const size_t nv = vox.centroid.size();

	// terrain from external classified ground (same grid as the SLAM DTM)
	DTM ext = dtm;
	const size_t cells = size_t(ext.nx) * ext.ny;
	std::vector<double> sum(cells, 0.0);
	std::vector<uint32_t> cnt(cells, 0);
	for (size_t i = 0; i < ground->n; ++i)
	{
		double x = ground->xyz[3 * i] - gmin[0], y = ground->xyz[3 * i + 1] - gmin[1], z = ground->xyz[3 * i + 2] - gmin[2];
		int ci = int(std::floor((x - ext.x0) / ext.cell)), cj = int(std::floor((y - ext.y0) / ext.cell));
		if (ci < 0 || cj < 0 || ci >= ext.nx || cj >= ext.ny)
			continue;
		sum[size_t(cj) * ext.nx + ci] += z;
		cnt[size_t(cj) * ext.nx + ci]++;
	}
	size_t used = 0;
	const float NaN = std::numeric_limits<float>::quiet_NaN();
	std::vector<float> g(cells, NaN);
	for (size_t k = 0; k < cells; ++k)
		if (cnt[k])
		{
			g[k] = float(sum[k] / cnt[k]);
			++used;
		}
	if (used < 10)
	{
		log << "External ground: only " << used << " cells covered - terrain computed from the SLAM cloud instead\n";
	}
	else
	{
		// vertical offset SLAM - external, from cells where both see the ground
		// SLAM ground surface per cell: mean of voxels in the lowest 0.3 m above its own DTM
		std::vector<double> ssum(cells, 0.0);
		std::vector<uint32_t> scnt(cells, 0);
		for (size_t v = 0; v < nv; ++v)
		{
			const Vec3& c = vox.centroid[v];
			int ci = int(std::floor((c[0] - ext.x0) / ext.cell)), cj = int(std::floor((c[1] - ext.y0) / ext.cell));
			if (ci < 0 || cj < 0 || ci >= ext.nx || cj >= ext.ny)
				continue;
			size_t k = size_t(cj) * ext.nx + ci;
			float h = c[2] - dtm.height(c[0], c[1]);
			if (h > -0.3f && h < 0.3f)
			{
				ssum[k] += c[2];
				scnt[k]++;
			}
		}
		// d: ground surface difference (reported), dl: difference to the lowest-point DTM
		// (applied, so that heights above ground mean the same as with the SLAM terrain)
		std::vector<float> d, dl;
		for (size_t k = 0; k < cells; ++k)
			if (cnt[k] && scnt[k] >= 3 && dtm.mask[k] == 2)
			{
				d.push_back(float(ssum[k] / scnt[k] - g[k]));
				dl.push_back(dtm.z[k] - g[k]);
			}
		double offset = 0;
		if (d.size() >= 10)
		{
			std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
			std::nth_element(dl.begin(), dl.begin() + dl.size() / 2, dl.end());
			double surf = d[d.size() / 2];
			offset = dl[dl.size() / 2];
			log << "Height offset SLAM - external ground: " << std::setprecision(3) << surf << std::setprecision(2) << " m (" << d.size()
			    << " cells)" << (ground->alignHeight ? ", corrected" : ", NOT corrected") << "\n";
			if (std::abs(surf) > 0.3)
				log << "WARNING: large height offset - check the height systems of both clouds\n";
		}
		else
			log << "Height offset SLAM - external ground: not enough common cells to estimate\n";
		if (!ground->alignHeight)
			offset = 0;
		std::vector<uint8_t> mask(cells, 0);
		for (size_t k = 0; k < cells; ++k)
			mask[k] = cnt[k] ? 2 : (dtm.mask[k] ? 1 : 0);
		fillNearest(g, ext.nx, ext.ny);
		// light smoothing of the filled surface
		std::vector<float> t(g);
		for (int j = 0; j < ext.ny; ++j)
			for (int i = 0; i < ext.nx; ++i)
			{
				double a = 0;
				int c = 0;
				for (int dj = -1; dj <= 1; ++dj)
					for (int di = -1; di <= 1; ++di)
					{
						int ii = i + di, jj = j + dj;
						if (ii >= 0 && jj >= 0 && ii < ext.nx && jj < ext.ny)
						{
							a += g[size_t(jj) * ext.nx + ii];
							++c;
						}
					}
				size_t k = size_t(j) * ext.nx + i;
				t[k] = cnt[k] >= 3 ? g[k] : float(a / c); // keep well-measured cells
			}
		for (auto& z : t)
			z = float(z + offset);
		ext.z = std::move(t);
		ext.mask = std::move(mask);
		dtm = std::move(ext);
		log << "Terrain from external ground: " << ground->n << " points, " << used << " cells of " << cells << "\n";
	}
}

// Crowns in a canopy height model: watershed from local maxima (priority flood), cells below hGap
// are gaps; maxima of one crown (shallow dip between them) are merged. region: crown per cell
// (-1 gap), peakCell / peakH: highest cell of every crown.
struct CrownMap
{
	std::vector<int32_t> region;
	std::vector<int> peakCell;
	std::vector<float> peakH;
};
static CrownMap crownRegions(const std::vector<float>& chm, int gw, int gh, float hTop, float hGap, int winR, float dipAbs, float dipRel, int maxCells)
{
	CrownMap cm;
	const size_t ncell = size_t(gw) * gh;
	std::vector<int32_t> reg(ncell, -1);
	std::vector<float> peakH;
	std::vector<int> peakCell;
	struct QItem
	{
		float h;
		uint32_t cell;
		bool operator<(const QItem& o) const { return h < o.h; }
	};
	std::priority_queue<QItem> pq;
	for (int r = 0; r < gh; ++r)
		for (int c = 0; c < gw; ++c)
		{
			const float h = chm[size_t(r) * gw + c];
			if (h < hTop)
				continue;
			bool isMax = true;
			for (int dr = -winR; dr <= winR && isMax; ++dr)
				for (int dc = -winR; dc <= winR; ++dc)
				{
					int rr = r + dr, cc = c + dc;
					if ((dr || dc) && rr >= 0 && cc >= 0 && rr < gh && cc < gw && dr * dr + dc * dc <= winR * winR)
					{
						float h2 = chm[size_t(rr) * gw + cc];
						if (h2 > h || (h2 == h && (dr < 0 || (dr == 0 && dc < 0))))
						{
							isMax = false;
							break;
						}
					}
				}
			if (!isMax)
				continue;
			const size_t cell = size_t(r) * gw + c;
			reg[cell] = int32_t(peakH.size());
			peakH.push_back(h);
			peakCell.push_back(int(cell));
			pq.push({h, uint32_t(cell)});
		}
	std::map<std::pair<int, int>, float> saddle;
	while (!pq.empty())
	{
		const QItem it = pq.top();
		pq.pop();
		const int r = int(it.cell / gw), c = int(it.cell % gw);
		const int32_t L = reg[it.cell];
		const int dr4[4] = {-1, 1, 0, 0}, dc4[4] = {0, 0, -1, 1};
		for (int k = 0; k < 4; ++k)
		{
			int rr = r + dr4[k], cc = c + dc4[k];
			if (rr < 0 || cc < 0 || rr >= gh || cc >= gw)
				continue;
			const size_t nc = size_t(rr) * gw + cc;
			const float h2 = chm[nc];
			if (reg[nc] < 0)
			{
				if (h2 >= hGap)
				{
					reg[nc] = L;
					pq.push({h2, uint32_t(nc)});
				}
			}
			else if (reg[nc] != L)
			{
				auto key = std::make_pair(std::min(L, reg[nc]), std::max(L, reg[nc]));
				float sh = std::min(it.h, h2);
				auto f = saddle.find(key);
				if (f == saddle.end() || f->second < sh)
					saddle[key] = sh;
			}
		}
	}
	const int nreg = int(peakH.size());
	std::vector<int> parent(nreg), area(nreg, 0);
	std::vector<float> top(peakH);
	for (int k = 0; k < nreg; ++k)
		parent[k] = k;
	for (size_t c = 0; c < ncell; ++c)
		if (reg[c] >= 0)
			area[reg[c]]++;
	std::function<int(int)> findR = [&](int a) { return parent[a] == a ? a : parent[a] = findR(parent[a]); };
	std::vector<std::pair<float, std::pair<int, int>>> sad;
	for (auto& kv : saddle)
		sad.push_back({kv.second, kv.first});
	std::sort(sad.begin(), sad.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
	for (auto& sd : sad)
	{
		int A = findR(sd.second.first), B = findR(sd.second.second);
		if (A == B)
			continue;
		const float lower = std::min(top[A], top[B]);
		if (lower - sd.first <= std::max(dipAbs, dipRel * lower) && area[A] + area[B] <= maxCells)
		{
			if (top[A] < top[B])
				std::swap(A, B);
			parent[B] = A;
			area[A] += area[B];
		}
	}
	std::vector<int> compact(nreg, -1);
	for (int k = 0; k < nreg; ++k)
		if (findR(k) == k)
		{
			compact[k] = int(cm.peakH.size());
			cm.peakH.push_back(peakH[k]);
			cm.peakCell.push_back(peakCell[k]);
		}
	cm.region.assign(ncell, -1);
	for (size_t c = 0; c < ncell; ++c)
		if (reg[c] >= 0)
			cm.region[c] = compact[findR(reg[c])];
	return cm;
}

// ------------------------------------------------------------------ walls
// Flat vertical surfaces (building walls, concrete fences, car sides). A trunk seen from one side is
// a curved arc: a patch that stays within a few cm of one plane over more than ~1.2 m of width can't
// be a trunk (its sagitta would exceed the tolerance), so such patches are excluded from stems and trees.
// Works on 10 cm cells of the voxel centroids above the ground. Returns a flag per voxel.
static std::vector<char> detectWalls(const std::vector<Vec3>& vc, const std::vector<float>& vh, const Params& p, int nThreads, std::ostringstream& log,
                                     std::vector<char>* localPlanar = nullptr)
{
	std::vector<char> out(vc.size(), 0);
	if (localPlanar)
		localPlanar->assign(vc.size(), 0);
	if (!p.wallFilter || vc.empty())
		return out;
	const double cs = 0.1;
	// cells
	std::vector<std::pair<uint64_t, uint32_t>> kv;
	kv.reserve(vc.size());
	for (size_t i = 0; i < vc.size(); ++i)
		if (vh[i] >= p.groundTolerance)
			kv.push_back({VoxelGrid::pack(int64_t(std::floor(vc[i][0] / cs)), int64_t(std::floor(vc[i][1] / cs)), int64_t(std::floor(vc[i][2] / cs))), uint32_t(i)});
	if (kv.size() < 50)
		return out;
	std::sort(kv.begin(), kv.end());
	std::vector<Vec3> C;
	std::vector<float> CH; // height above ground of the cell
	std::vector<uint32_t> cellOf(kv.size());
	{
		double sx = 0, sy = 0, sz = 0, sh = 0;
		size_t cnt = 0;
		for (size_t j = 0; j <= kv.size(); ++j)
		{
			if (j > 0 && (j == kv.size() || kv[j].first != kv[j - 1].first))
			{
				C.push_back({float(sx / cnt), float(sy / cnt), float(sz / cnt)});
				CH.push_back(float(sh / cnt));
				sx = sy = sz = sh = 0;
				cnt = 0;
			}
			if (j == kv.size())
				break;
			const Vec3& q = vc[kv[j].second];
			sx += q[0];
			sy += q[1];
			sz += q[2];
			sh += vh[kv[j].second];
			++cnt;
			cellOf[j] = uint32_t(C.size());
		}
	}
	const size_t nc = C.size();
	CloudAdaptor ad(C);
	KDTree kd(3, ad, nanoflann::KDTreeSingleIndexAdaptorParams(16));
	kd.buildIndex();

	// local plane per cell
	const double R = 0.35;
	const double tol = p.wallTolerance;
	std::vector<std::array<float, 3>> nrm(nc, {0.f, 0.f, 0.f});
	std::vector<char> seed(nc, 0);
	std::vector<char> feat(nc, 0); // bit 0: flat (seed), 1: vertical surface, 2: planar shape
	parallelFor(nc, nThreads, [&](size_t b, size_t e) {
		std::vector<nanoflann::ResultItem<uint32_t, float>> nb;
		nanoflann::SearchParameters sp;
		sp.sorted = false;
		for (size_t i = b; i < e; ++i)
		{
			nb.clear();
			kd.radiusSearch(C[i].data(), float(R * R), nb, sp);
			if (nb.size() < 15)
				continue;
			double m[3] = {0, 0, 0};
			for (auto& r : nb)
				for (int d = 0; d < 3; ++d)
					m[d] += C[r.first][d];
			for (int d = 0; d < 3; ++d)
				m[d] /= nb.size();
			double A[3][3] = {{0}};
			for (auto& r : nb)
			{
				double v[3] = {C[r.first][0] - m[0], C[r.first][1] - m[1], C[r.first][2] - m[2]};
				for (int a = 0; a < 3; ++a)
					for (int c = 0; c < 3; ++c)
						A[a][c] += v[a] * v[c];
			}
			double w[3], V[3][3];
			eigenSym3(A, w, V);
			const double k = double(nb.size());
			const double t = std::sqrt(std::max(0.0, w[0]) / k), s1 = std::sqrt(std::max(0.0, w[1]) / k);
			nrm[i] = {float(V[0][0]), float(V[1][0]), float(V[2][0])};
			// any orientation: walls, fences, roofs, ceilings, ramps, car bodies (the terrain itself
			// is below groundTolerance and not in the cells)
			if (t < 0.75 * tol && s1 > 0.08)
				seed[i] = 1;
			char f = seed[i] ? 1 : 0;
			if (std::abs(V[2][0]) < 0.3)
				f |= 2;
			if (w[2] > 0 && (w[1] - w[0]) / w[2] > 0.6)
				f |= 4;
			feat[i] = f;
		}
	});

	// region growing over seed cells with a common plane
	UnionFind uf(nc);
	{
		std::vector<nanoflann::ResultItem<uint32_t, float>> nb;
		nanoflann::SearchParameters sp;
		sp.sorted = false;
		const float r2 = float(0.15 * 0.15);
		for (size_t i = 0; i < nc; ++i)
		{
			if (!seed[i])
				continue;
			nb.clear();
			kd.radiusSearch(C[i].data(), r2, nb, sp);
			for (auto& r : nb)
			{
				uint32_t j = r.first;
				if (j <= i || !seed[j])
					continue;
				const auto &a = nrm[i], &c = nrm[j];
				if (std::abs(a[0] * c[0] + a[1] * c[1] + a[2] * c[2]) < 0.9)
					continue;
				// walls and roofs / paving grow separately (no chain over a rounded foot of a wall)
				if ((std::abs(a[2]) < 0.3f) != (std::abs(c[2]) < 0.3f))
					continue;
				double d = (C[j][0] - C[i][0]) * a[0] + (C[j][1] - C[i][1]) * a[1] + (C[j][2] - C[i][2]) * a[2];
				if (std::abs(d) < tol)
					uf.unite(int32_t(i), int32_t(j));
			}
		}
	}
	std::unordered_map<int32_t, std::vector<uint32_t>> comps;
	for (size_t i = 0; i < nc; ++i)
		if (seed[i])
			comps[uf.find(int32_t(i))].push_back(uint32_t(i));

	std::vector<char> wall(nc, 0);
	size_t nWalls = 0, nCells = 0;
	const size_t minCells = size_t(std::max(20.0, 0.3 * p.wallMinWidth * p.wallMinHeight / (cs * cs)));
	for (auto& kvc : comps)
	{
		auto& ii = kvc.second;
		if (ii.size() < minCells)
			continue;
		// whole patch: plane, flatness, extent
		double m[3] = {0, 0, 0};
		for (auto i : ii)
			for (int d = 0; d < 3; ++d)
				m[d] += C[i][d];
		for (int d = 0; d < 3; ++d)
			m[d] /= ii.size();
		double A[3][3] = {{0}};
		for (auto i : ii)
		{
			double v[3] = {C[i][0] - m[0], C[i][1] - m[1], C[i][2] - m[2]};
			for (int a = 0; a < 3; ++a)
				for (int c = 0; c < 3; ++c)
					A[a][c] += v[a] * v[c];
		}
		double w[3], V[3][3];
		eigenSym3(A, w, V);
		const double nx = V[0][0], ny = V[1][0], nz = V[2][0];
		if (std::sqrt(std::max(0.0, w[0]) / ii.size()) > tol)
			continue;
		// extent along the two in-plane axes (for a wall: along the wall and its height)
		double u0 = 1e9, u1 = -1e9, v0 = 1e9, v1 = -1e9;
		for (auto i : ii)
		{
			const double d[3] = {C[i][0] - m[0], C[i][1] - m[1], C[i][2] - m[2]};
			const double u = d[0] * V[0][2] + d[1] * V[1][2] + d[2] * V[2][2];
			const double v = d[0] * V[0][1] + d[1] * V[1][1] + d[2] * V[2][1];
			u0 = std::min(u0, u);
			u1 = std::max(u1, u);
			v0 = std::min(v0, v);
			v1 = std::max(v1, v);
		}
		if (u1 - u0 < p.wallMinWidth || v1 - v0 < p.wallMinHeight)
			continue;
		// a tilted / horizontal surface must be up in the air (roof, ceiling, carport, terrace):
		// paving, lawn or low walls just above the terrain model are left alone
		if (std::abs(nz) > 0.3)
		{
			std::vector<float> hh;
			hh.reserve(ii.size());
			for (auto i : ii)
				hh.push_back(CH[i]);
			std::nth_element(hh.begin(), hh.begin() + hh.size() / 2, hh.end());
			if (hh[hh.size() / 2] < 1.5f)
				continue;
		}
		// accepted: the patch plus its border cells lying in the same plane (edges of the wall)
		std::vector<uint32_t> front(ii.begin(), ii.end());
		for (auto i : ii)
			wall[i] = 1;
		std::vector<nanoflann::ResultItem<uint32_t, float>> nb;
		nanoflann::SearchParameters sp;
		sp.sorted = false;
		for (int ring = 0; ring < 3 && !front.empty(); ++ring)
		{
			std::vector<uint32_t> next;
			for (auto i : front)
			{
				nb.clear();
				kd.radiusSearch(C[i].data(), float(0.15 * 0.15), nb, sp);
				for (auto& r : nb)
				{
					uint32_t j = r.first;
					if (wall[j])
						continue;
					double d = (C[j][0] - m[0]) * nx + (C[j][1] - m[1]) * ny + (C[j][2] - m[2]) * nz;
					if (std::abs(d) < 1.5 * tol)
					{
						wall[j] = 1;
						next.push_back(j);
					}
				}
			}
			front.swap(next);
		}
		++nWalls;
	}
	for (size_t j = 0; j < kv.size(); ++j)
	{
		if (wall[cellOf[j]])
		{
			out[kv[j].second] = 1;
			++nCells;
		}
		if (localPlanar)
			(*localPlanar)[kv[j].second] = feat[cellOf[j]];
	}
	if (nWalls)
		log << "Flat surfaces (walls, fences, roofs, ceilings) excluded: " << nWalls << " (" << nCells << " voxels)\n";
	return out;
}

static Result segmentImpl(const PointsIn& in, const Params& p, ProgressFn progressFn, const ExternalGround* ground)
{
	const size_t n = in.n;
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
		LocalPoints lp(in);
		const PtsView& pts = lp.view;
		const double* gmin = lp.gmin;
		const Vec3 origin{0.f, 0.f, 0.f};

		// ---- 1. voxelisation
		progress(2, "Voxelisation");
		// noise (Params::skip) is left out: such points have no voxel
		std::vector<uint32_t> kept;
		if (p.skip)
		{
			kept.reserve(n);
			for (size_t i = 0; i < n; ++i)
				if (!p.skip[i])
					kept.push_back(uint32_t(i));
			log << "Noise left out: " << (n - kept.size()) << " points\n";
		}
		VoxelGrid vox = voxelize(pts, p.skip ? &kept : nullptr, p.voxelSize, true, origin);
		std::vector<uint32_t>().swap(kept);
		const size_t nv = vox.centroid.size();
		log << "Points: " << n << ", voxels (" << p.voxelSize << " m): " << nv << "\n";

		// ---- 2. DTM + HAG
		progress(8, "Terrain model");
		DTM dtm = computeDTM(vox, p);
		applyExternalGround(dtm, vox, ground, gmin, log);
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

		// ---- 2b. walls, fences: flat vertical surfaces are neither stems nor trees
		std::vector<char> planarVox; // locally flat (any orientation, 0.35 m scale): man-made surfaces
		const std::vector<char> wallVox = detectWalls(vox.centroid, vh, p, nThreads, log, &planarVox);
		const bool anyWall = std::find(wallVox.begin(), wallVox.end(), 1) != wallVox.end();

		// ---- 3. stem detection
		progress(15, "Stem detection: features");
		std::vector<uint32_t> band;
		for (size_t i = 0; i < n; ++i)
			if (res.hag[i] > p.stemMinH && res.hag[i] < p.stemMaxH && vox.pointVoxel[i] != kNoVoxel && !(anyWall && wallVox[vox.pointVoxel[i]]))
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

		// adapt to the real point spacing (subsampled clouds): median nearest-neighbour distance
		double spacing = p.stemSampling;
		if (ns > 100)
		{
			std::vector<float> nn;
			size_t step = std::max<size_t>(1, ns / 5000);
			uint32_t id2[2];
			float d2[2];
			for (size_t i = 0; i < ns; i += step)
				if (sTree.knnSearch(S[i].data(), 2, id2, d2) == 2)
					nn.push_back(std::sqrt(d2[1]));
			if (!nn.empty())
			{
				std::nth_element(nn.begin(), nn.begin() + nn.size() / 2, nn.end());
				spacing = std::max(p.stemSampling, double(nn[nn.size() / 2]));
			}
		}
		if (spacing <= 1.15 * p.stemSampling)
			spacing = p.stemSampling; // native density: keep the tuned parameters
		const double sampling = spacing;
		const double normalRadius = std::max(p.normalRadius, 3.5 * sampling);
		const double densityF = std::pow(p.stemSampling / sampling, 2); // < 1 for sparser clouds
		const int minArcPts = std::max(5, int(std::round(8 * std::sqrt(densityF))));
		const size_t minStemPts = size_t(std::max(15.0, 60 * densityF));
		if (sampling > p.stemSampling)
			log << "Point spacing in the stem band: " << std::setprecision(3) << sampling << std::setprecision(2) << " m (stem detection adapted)\n";

		std::vector<char> cand(ns, 0);
		const float r2 = float(normalRadius * normalRadius);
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
			const float e2 = float(2.5 * sampling) * float(2.5 * sampling);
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
				if (ii.size() < size_t(minArcPts))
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
				if (st.hMax - st.hMin < p.minStemLength || st.hMin > p.maxStemBaseH || st.samples.size() < minStemPts)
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

		// ---- 3b. aerial data: trees from their tops (canopy height model of the voxels)
		if (p.aerial && nv > 0)
		{
			progress(30, "Tree tops");
			const double g = 0.5;
			float vx0 = 1e30f, vy0 = 1e30f, vx1 = -1e30f, vy1 = -1e30f;
			for (size_t i = 0; i < nv; ++i)
			{
				vx0 = std::min(vx0, vox.centroid[i][0]);
				vy0 = std::min(vy0, vox.centroid[i][1]);
				vx1 = std::max(vx1, vox.centroid[i][0]);
				vy1 = std::max(vy1, vox.centroid[i][1]);
			}
			const int gw = int((vx1 - vx0) / g) + 1, gh = int((vy1 - vy0) / g) + 1;
			auto cellOf = [&](float x, float y) {
				int c = std::min(gw - 1, std::max(0, int((x - vx0) / g))), r = std::min(gh - 1, std::max(0, int((y - vy0) / g)));
				return size_t(r) * gw + c;
			};
			std::vector<float> chm0(size_t(gw) * gh, 0.f);
			for (size_t i = 0; i < nv; ++i)
			{
				float& c = chm0[cellOf(vox.centroid[i][0], vox.centroid[i][1])];
				c = std::max(c, vh[i]);
			}
			// fill small holes (cells without returns), then a light smoothing
			std::vector<float> chm(chm0);
			for (int r = 0; r < gh; ++r)
				for (int c = 0; c < gw; ++c)
					if (chm0[size_t(r) * gw + c] <= 0.f)
					{
						float m = 0;
						for (int dr = -1; dr <= 1; ++dr)
							for (int dc = -1; dc <= 1; ++dc)
							{
								int rr = r + dr, cc = c + dc;
								if (rr >= 0 && cc >= 0 && rr < gh && cc < gw)
									m = std::max(m, chm0[size_t(rr) * gw + cc]);
							}
						chm[size_t(r) * gw + c] = m;
					}
			for (int r = 0; r < gh; ++r)
				for (int c = 0; c < gw; ++c)
				{
					double s = 0, w = 0;
					for (int dr = -1; dr <= 1; ++dr)
						for (int dc = -1; dc <= 1; ++dc)
						{
							int rr = r + dr, cc = c + dc;
							if (rr >= 0 && cc >= 0 && rr < gh && cc < gw)
							{
								double wt = (dr || dc) ? ((dr && dc) ? 0.5 : 1.0) : 2.0;
								s += wt * chm[size_t(rr) * gw + cc];
								w += wt;
							}
						}
					chm0[size_t(r) * gw + c] = float(s / w);
				}
			chm.swap(chm0);
			const float hTop = float(std::max(p.minTreeHeight, p.understoryHeight + 1.0));
			CrownMap cm = crownRegions(chm, gw, gh, hTop, float(p.understoryHeight), 2, float(p.topMergeDip), float(p.topMergeRel),
			                           int(600.0 / (g * g)));
			const size_t nTops = cm.peakH.size();

			// trunks seen from above (leaf-off data): vertical columns of returns, 0.3 m cells and
			// 0.3 m levels between 1 and 13 m above ground; a trunk fills a long run of levels
			{
				const double cs = 0.3;
				const int nLev = 40;
				const float lev0 = 1.0f;
				const int cw = int((vx1 - vx0) / cs) + 1, ch = int((vy1 - vy0) / cs) + 1;
				std::vector<uint64_t> occ(size_t(cw) * ch, 0);
				// Intensity (if available): trunks and thick branches reflect much more than twigs and
				// shrubs, so only bright returns build the columns. Threshold relative to the
				// vegetation of this cloud (sensors differ): 80th percentile above the understory.
				const float* inten = in.intensity;
				float iThr = -1e30f;
				if (inten)
				{
					std::vector<float> vi;
					for (size_t i = 0; i < n; i += 7)
						if (res.hag[i] > p.understoryHeight)
							vi.push_back(inten[i]);
					if (vi.size() > 100)
					{
						std::nth_element(vi.begin(), vi.begin() + vi.size() * 8 / 10, vi.end());
						iThr = vi[vi.size() * 8 / 10];
						log << "Trunk detection with intensity: bright returns >= " << iThr << "\n";
					}
				}
				if (inten && iThr > -1e30f)
				{
					for (size_t i = 0; i < n; ++i)
					{
						if (inten[i] < iThr)
							continue;
						const int l = int((res.hag[i] - lev0) / cs);
						if (l < 0 || l >= nLev)
							continue;
						const int c = std::min(cw - 1, std::max(0, int((pts[i][0] - vx0) / cs))), r = std::min(ch - 1, std::max(0, int((pts[i][1] - vy0) / cs)));
						occ[size_t(r) * cw + c] |= (uint64_t(1) << l);
					}
				}
				else
					for (size_t i = 0; i < nv; ++i)
					{
						const int l = int((vh[i] - lev0) / cs);
						if (l < 0 || l >= nLev)
							continue;
						const int c = std::min(cw - 1, int((vox.centroid[i][0] - vx0) / cs)), r = std::min(ch - 1, int((vox.centroid[i][1] - vy0) / cs));
						occ[size_t(r) * cw + c] |= (uint64_t(1) << l);
					}
				// longest run of levels (one empty level tolerated)
				std::vector<uint8_t> runLo(occ.size(), 0), runHi(occ.size(), 0);
				std::vector<char> cand(occ.size(), 0);
				const int minRun = 7; // 2.1 m
				for (size_t k = 0; k < occ.size(); ++k)
				{
					const uint64_t m = occ[k];
					if (!m)
						continue;
					int bestLo = 0, bestLen = 0, lo = -1, last = -10;
					for (int l = 0; l < nLev; ++l)
						if (m & (uint64_t(1) << l))
						{
							if (l - last > 2)
								lo = l;
							last = l;
							if (l - lo + 1 > bestLen)
							{
								bestLen = l - lo + 1;
								bestLo = lo;
							}
						}
					// a trunk reaches down close to the ground (vertical branches in a crown do not)
					if (bestLen >= minRun && lev0 + bestLo * cs <= p.maxStemBaseH + 1.0)
					{
						cand[k] = 1;
						runLo[k] = uint8_t(bestLo);
						runHi[k] = uint8_t(bestLo + bestLen - 1);
					}
				}
				// candidate columns -> trunks (8-connected, narrow)
				std::vector<int> compOf(occ.size(), -1);
				std::vector<std::vector<size_t>> comps;
				for (size_t k = 0; k < occ.size(); ++k)
				{
					if (!cand[k] || compOf[k] >= 0)
						continue;
					std::vector<size_t> q{k};
					compOf[k] = int(comps.size());
					for (size_t h = 0; h < q.size(); ++h)
					{
						const int r = int(q[h] / cw), c = int(q[h] % cw);
						for (int dr = -1; dr <= 1; ++dr)
							for (int dc = -1; dc <= 1; ++dc)
							{
								int rr = r + dr, cc = c + dc;
								if (rr < 0 || cc < 0 || rr >= ch || cc >= cw)
									continue;
								size_t kk = size_t(rr) * cw + cc;
								if (cand[kk] && compOf[kk] < 0)
								{
									compOf[kk] = int(comps.size());
									q.push_back(kk);
								}
							}
					}
					comps.push_back(std::move(q));
				}
				std::vector<std::vector<uint32_t>> compVox(comps.size());
				for (size_t i = 0; i < nv; ++i)
				{
					const int c = std::min(cw - 1, int((vox.centroid[i][0] - vx0) / cs)), r = std::min(ch - 1, int((vox.centroid[i][1] - vy0) / cs));
					const size_t k = size_t(r) * cw + c;
					if (compOf[k] < 0)
						continue;
					const int l = int((vh[i] - lev0) / cs);
					if (l >= runLo[k] && l <= runHi[k])
						compVox[compOf[k]].push_back(uint32_t(i));
				}
				size_t nLine = 0;
				for (size_t ci = 0; ci < comps.size(); ++ci)
				{
					int c0 = 1 << 30, c1 = -1, r0 = 1 << 30, r1 = -1;
					for (size_t k : comps[ci])
					{
						c0 = std::min(c0, int(k % cw));
						c1 = std::max(c1, int(k % cw));
						r0 = std::min(r0, int(k / cw));
						r1 = std::max(r1, int(k / cw));
					}
					if ((c1 - c0 + 1) * cs > 1.2 || (r1 - r0 + 1) * cs > 1.2 || compVox[ci].size() < 8)
						continue; // not a trunk (thicket, wall)
					const auto& vv = compVox[ci];
					Stem st;
					st.hMin = 1e9;
					st.hMax = -1e9;
					for (auto v : vv)
					{
						st.hMin = std::min<double>(st.hMin, vh[v]);
						st.hMax = std::max<double>(st.hMax, vh[v]);
					}
					// shrubs and young growth below the canopy are not trunks
					if (st.hMax - st.hMin < 2.5 || st.hMax < std::max(4.5, p.understoryHeight + 2.0))
						continue;
					fitAxis(st, vv.size(), [&](size_t k, double& x, double& y, double& h) {
						x = vox.centroid[vv[k]][0];
						y = vox.centroid[vv[k]][1];
						h = vh[vv[k]];
					});
					// thin: horizontal scatter around the axis
					double ss = 0;
					for (auto v : vv)
					{
						const double dx = vox.centroid[v][0] - st.axisX(vh[v]), dy = vox.centroid[v][1] - st.axisY(vh[v]);
						ss += dx * dx + dy * dy;
					}
					if (std::sqrt(ss / vv.size()) > 0.25)
						continue;
					// already found as a stem (arcs)?
					bool dup = false;
					const double hm = 0.5 * (st.hMin + st.hMax);
					for (auto& o : stems)
						if (std::hypot(o.axisX(hm) - st.axisX(hm), o.axisY(hm) - st.axisY(hm)) < 0.5)
						{
							o.seedVoxels.insert(o.seedVoxels.end(), vv.begin(), vv.end());
							dup = true;
							break;
						}
					if (dup)
						continue;
					st.seedVoxels = vv;
					st.fromLine = true;
					stems.push_back(std::move(st));
					++nLine;
				}
				log << "Trunks seen from above (vertical lines): " << nLine << "\n";
			}

			// voxels around every top
			std::vector<std::vector<uint32_t>> topSeeds(nTops);
			std::vector<std::array<float, 2>> topXY(nTops);
			for (size_t k = 0; k < nTops; ++k)
			{
				const int cell = cm.peakCell[k];
				topXY[k] = {float(vx0 + (cell % gw + 0.5) * g), float(vy0 + (cell / gw + 0.5) * g)};
			}
			for (size_t i = 0; i < nv; ++i)
			{
				const int k = cm.region[cellOf(vox.centroid[i][0], vox.centroid[i][1])];
				if (k < 0)
					continue;
				if (vh[i] >= cm.peakH[k] - 1.5f &&
				    std::hypot(vox.centroid[i][0] - topXY[k][0], vox.centroid[i][1] - topXY[k][1]) <= 1.0f)
					topSeeds[k].push_back(uint32_t(i));
			}
			// a detected stem below a crown belongs to that crown's tree
			std::vector<int> stemOfTop(nTops, -1);
			size_t joined = 0;
			// several trunks under one crown: the tallest one carries it (the others are trees
			// below the canopy)
			for (size_t s = 0; s < stems.size(); ++s)
			{
				const Stem& st = stems[s];
				const int k = cm.region[cellOf(float(st.axisX(st.hMax)), float(st.axisY(st.hMax)))];
				if (k < 0 || st.hMax >= cm.peakH[k])
					continue;
				if (stemOfTop[k] < 0)
					stemOfTop[k] = int(s);
				else
				{
					const Stem& o = stems[stemOfTop[k]];
					const double ds = std::hypot(st.axisX(st.hMax) - topXY[k][0], st.axisY(st.hMax) - topXY[k][1]);
					const double dO = std::hypot(o.axisX(o.hMax) - topXY[k][0], o.axisY(o.hMax) - topXY[k][1]);
					if (st.hMax > o.hMax + 1.0 || (std::abs(st.hMax - o.hMax) <= 1.0 && ds < dO))
						stemOfTop[k] = int(s);
				}
			}
			for (size_t k = 0; k < nTops; ++k)
				if (stemOfTop[k] >= 0)
				{
					auto& sv = stems[stemOfTop[k]].seedVoxels;
					sv.insert(sv.end(), topSeeds[k].begin(), topSeeds[k].end());
					++joined;
				}
			size_t added = 0;
			for (size_t k = 0; k < nTops; ++k)
			{
				if (stemOfTop[k] >= 0 || topSeeds[k].empty())
					continue;
				Stem st;
				st.fromTop = true;
				st.ax = topXY[k][0];
				st.ay = topXY[k][1];
				st.hMin = 0;
				st.hMax = cm.peakH[k];
				st.seedVoxels = std::move(topSeeds[k]);
				stems.push_back(std::move(st));
				++added;
			}
			log << "Tree tops (canopy height model): " << nTops << ", with a detected stem: " << joined << ", seeded from the top: " << added << "\n";
		}

		// ---- 4. graph growing
		progress(35, "Building neighbourhood graph");
		std::vector<uint32_t> nodeOf(nv, std::numeric_limits<uint32_t>::max());
		std::vector<uint32_t> nodes;
		for (size_t i = 0; i < nv; ++i)
			if (vh[i] >= p.groundTolerance && !wallVox[i])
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
				for (auto v : stems[s].seedVoxels)
					if (nodeOf[v] != NONE)
						seed(nodeOf[v], s);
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
		// (aerial data: trees grow down from their tops, every trunk is reached by descending)
		const int maxRounds = p.aerial ? 0 : p.descentRounds;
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

		// aerial data: a crown part grown from its own top but without any trunk below it, touching
		// a tree with a trunk, is a part of that tree (wide deciduous crowns have several tops)
		if (p.aerial && !stems.empty())
		{
			const size_t ns2 = stems.size();
			for (int pass = 0; pass < 3; ++pass)
			{
				std::vector<float> lo(ns2, 1e9f), hi(ns2, -1e9f);
				std::vector<std::array<float, 4>> bb(ns2, {1e9f, 1e9f, -1e9f, -1e9f});
				for (size_t i = 0; i < nn; ++i)
					if (label[i] >= 0)
					{
						const int32_t L = label[i];
						lo[L] = std::min(lo[L], NH[i]);
						hi[L] = std::max(hi[L], NH[i]);
						bb[L] = {std::min(bb[L][0], NP[i][0]), std::min(bb[L][1], NP[i][1]), std::max(bb[L][2], NP[i][0]), std::max(bb[L][3], NP[i][1])};
					}
				// the trunk of N ends below the middle part of the crown F (a taller crown may sit
				// on a trunk that was found only up to its first branches)
				auto trunkUnder = [&](int32_t F, int32_t N) {
					const Stem& st = stems[N];
					const double x = st.axisX(st.hMax), y = st.axisY(st.hMax);
					const float mx = 0.2f * (bb[F][2] - bb[F][0]), my = 0.2f * (bb[F][3] - bb[F][1]);
					return x > bb[F][0] + mx && x < bb[F][2] - mx && y > bb[F][1] + my && y < bb[F][3] - my;
				};
				std::map<std::pair<int32_t, int32_t>, size_t> contact;
				for (size_t i = 0; i < nn; ++i)
				{
					if (label[i] < 0 || !stems[label[i]].fromTop)
						continue;
					for (int k = 0; k < K; ++k)
					{
						uint32_t j = nbr[i * K + k];
						if (j == NONE)
							break;
						if (label[j] >= 0 && label[j] != label[i] && !stems[label[j]].fromTop)
							contact[{label[i], label[j]}]++;
					}
				}
				std::vector<int32_t> into(ns2, -1);
				std::vector<size_t> best(ns2, 0);
				for (auto& kv : contact)
				{
					const int32_t F = kv.first.first, N = kv.first.second;
					const bool noTrunk = lo[F] > std::max(5.0f, 0.4f * hi[F]);
					if (noTrunk && kv.second >= 10 && kv.second > best[F] && (hi[F] <= hi[N] + 3.0f || trunkUnder(F, N)))
					{
						best[F] = kv.second;
						into[F] = N;
					}
				}
				size_t merged = 0;
				for (size_t i = 0; i < nn; ++i)
					if (label[i] >= 0 && into[label[i]] >= 0)
						label[i] = into[label[i]];
				for (size_t s = 0; s < ns2; ++s)
					if (into[s] >= 0)
						++merged;
				if (!merged)
					break;
				log << "Crown parts without a trunk joined to a neighbouring tree: " << merged << "\n";
			}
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
		// aerial data: a "tree" without vertical extent hangs in the air (wires, birds, a top
		// without the rest of the tree)
		std::vector<float> lMinH(nLabels, 1e9f);
		for (size_t i = 0; i < nn; ++i)
			if (label[i] >= 0)
				lMinH[label[i]] = std::min(lMinH[label[i]], NH[i]);
		// man-made structures (fences, walls with openings, pergolas, roofs smaller than the wall
		// filter): a large part of the "crown" is locally flat; a crown (with or without leaves) is not
		std::vector<size_t> lCrownVox(nLabels, 0), lFlatVox(nLabels, 0), lVertVox(nLabels, 0), lPlanVox(nLabels, 0);
		if (!planarVox.empty())
			for (size_t i = 0; i < nn; ++i)
				if (label[i] >= 0 && !isStem[i])
				{
					const char f = planarVox[nodes[i]];
					++lCrownVox[label[i]];
					lFlatVox[label[i]] += (f & 1) ? 1 : 0;
					lVertVox[label[i]] += (f & 2) ? 1 : 0;
					lPlanVox[label[i]] += (f & 4) ? 1 : 0;
				}
		// footprint shape (horizontal covariance) and stem voxels of every label: a long narrow
		// stem-less "tree" is a hedge, a stem-less one only a few dm wide is a pole / pipe
		std::vector<double> lSx(nLabels, 0), lSy(nLabels, 0), lSxx(nLabels, 0), lSyy(nLabels, 0), lSxy(nLabels, 0);
		std::vector<size_t> lN(nLabels, 0), lStemVox(nLabels, 0);
		for (size_t i = 0; i < nn; ++i)
			if (label[i] >= 0)
			{
				const int32_t l = label[i];
				const double x = NP[i][0], y = NP[i][1];
				lSx[l] += x;
				lSy[l] += y;
				lSxx[l] += x * x;
				lSyy[l] += y * y;
				lSxy[l] += x * y;
				++lN[l];
				lStemVox[l] += isStem[i] ? 1 : 0;
			}
		std::vector<char> lHedge(nLabels, 0);
		const bool dbg = std::getenv("TREESEG_DEBUG") != nullptr;
		size_t floating = 0, structures = 0, hedges = 0, poles = 0;
		std::vector<int32_t> finalId(nLabels, 0);
		int32_t tid = 0;
		for (int32_t l = 0; l < nLabels; ++l)
			if (lCount[l] > 0 && lMaxH[l] >= p.minTreeHeight)
			{
				if (p.aerial && lMaxH[l] - lMinH[l] < std::max(2.0f, 0.25f * lMaxH[l]))
				{
					++floating;
					continue;
				}
				const double cv = std::max<size_t>(1, lCrownVox[l]);
				const double flat = lFlatVox[l] / cv, vert = lVertVox[l] / cv, plan = lPlanVox[l] / cv;
				if (dbg)
					log << "  label " << l << " h " << lMaxH[l] << " crownVox " << lCrownVox[l] << " flat " << flat << " vert " << vert << " planar " << plan << "\n";
				if (p.structureFilter && lCrownVox[l] >= 50 && (plan > p.structureMaxPlanar || flat > 1.25 * p.structureMaxPlanar))
				{
					++structures;
					continue;
				}
				if (p.hedgeFilter && lStemVox[l] == 0 && lN[l] >= 3)
				{
					// extents of the footprint along its two main directions (uniform spread: 3.46 sigma)
					const double nI = double(lN[l]), mx = lSx[l] / nI, my = lSy[l] / nI;
					const double cxx = lSxx[l] / nI - mx * mx, cyy = lSyy[l] / nI - my * my, cxy = lSxy[l] / nI - mx * my;
					const double tr = 0.5 * (cxx + cyy), dd = std::sqrt(std::max(0.0, 0.25 * (cxx - cyy) * (cxx - cyy) + cxy * cxy));
					const double L = 3.46 * std::sqrt(std::max(0.0, tr + dd)), W = 3.46 * std::sqrt(std::max(0.0, tr - dd));
					if (dbg)
						log << "    stem-less footprint L " << L << " W " << W << "\n";
					if (L < 0.5)
					{
						++poles;
						continue;
					}
					if (L >= 3 * std::max(W, 0.01) && W <= 2.5)
					{
						lHedge[l] = 1;
						++hedges;
						continue;
					}
				}
				finalId[l] = ++tid;
			}
		if (floating)
			log << "Objects without vertical extent removed (wires, noise): " << floating << "\n";
		if (structures)
			log << "Man-made structures removed (flat surfaces, not a crown): " << structures << "\n";
		if (hedges)
			log << "Hedges (long narrow vegetation without a stem) -> understory: " << hedges << "\n";
		if (poles)
			log << "Poles / pipes without a crown removed: " << poles << "\n";
		for (size_t i = 0; i < nn; ++i)
			if (label[i] >= 0 && finalId[label[i]] == 0)
			{
				// small trees and hedges -> understory; things in the air (wires) and structures stay unclassified
				ncls[i] = (lHedge[label[i]] || lMaxH[label[i]] < p.minTreeHeight) ? CLS_UNDERSTORY : CLS_UNCLASSIFIED;
				label[i] = -1;
			}

		res.trees.resize(tid);
		std::vector<std::vector<std::array<float, 2>>> hullPts(tid);
		std::vector<std::vector<float>> hullH(tid);
		for (size_t i = 0; i < nn; ++i)
			if (label[i] >= 0)
			{
				int t = finalId[label[i]] - 1;
				hullPts[t].push_back({NP[i][0], NP[i][1]});
				hullH[t].push_back(NH[i]);
			}
		for (int32_t l = 0; l < nLabels; ++l)
		{
			if (!finalId[l])
				continue;
			TreeInfo& T = res.trees[finalId[l] - 1];
			T.id = finalId[l];
			T.height = lMaxH[l];
			T.pointCount = lCount[l];
			{
				auto H = convexHull(hullPts[T.id - 1]);
				T.crownArea = polygonArea(H);
				T.crown.clear();
				for (auto& h : H)
					T.crown.push_back({h[0] + gmin[0], h[1] + gmin[1]});
				// widest part of the crown: 0.5 m layer with the largest projected hull
				const auto& hp = hullPts[T.id - 1];
				const auto& hh = hullH[T.id - 1];
				float hmaxT = *std::max_element(hh.begin(), hh.end());
				int nb = std::max(1, int(hmaxT / 0.5f) + 1);
				std::vector<std::vector<std::array<float, 2>>> layers(nb);
				for (size_t k = 0; k < hp.size(); ++k)
					layers[std::min(nb - 1, std::max(0, int(hh[k] / 0.5f)))].push_back(hp[k]);
				double best = -1;
				for (int b = 0; b < nb; ++b)
				{
					if (layers[b].size() < 3)
						continue;
					double a = convexHullArea(layers[b]);
					if (a > best)
					{
						best = a;
						T.crownWidestH = (b + 0.5) * 0.5;
					}
				}
			}
			if (l < int32_t(stems.size()) && !stems[l].fromTop)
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
					T.dbhX = c.cx + gmin[0];
					T.dbhY = c.cy + gmin[1];
					T.dbhZ = dtm.height(float(c.cx), float(c.cy)) + p.dbhHeight + gmin[2];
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

		// ---- rasters for drawings
		res.dtm.x0 = dtm.x0 + gmin[0];
		res.dtm.y0 = dtm.y0 + gmin[1];
		res.dtm.cell = dtm.cell;
		res.dtm.nx = dtm.nx;
		res.dtm.ny = dtm.ny;
		res.dtm.z.resize(dtm.z.size());
		for (size_t i = 0; i < dtm.z.size(); ++i)
			res.dtm.z[i] = float(dtm.z[i] + gmin[2]);
		res.dtm.mask = dtm.mask;
		{
			Raster& U = res.understory;
			U.cell = 0.5;
			U.x0 = dtm.x0 + gmin[0];
			U.y0 = dtm.y0 + gmin[1];
			U.nx = int(dtm.nx * dtm.cell / U.cell) + 1;
			U.ny = int(dtm.ny * dtm.cell / U.cell) + 1;
			U.z.assign(size_t(U.nx) * U.ny, 0.f);
			for (size_t i = 0; i < nn; ++i)
				if (ncls[i] == CLS_UNDERSTORY && label[i] < 0 && NH[i] > 0.3f)
				{
					int x = int((NP[i][0] - dtm.x0) / U.cell), y = int((NP[i][1] - dtm.y0) / U.cell);
					if (x >= 0 && y >= 0 && x < U.nx && y < U.ny)
						U.z[size_t(y) * U.nx + x] += 1.f;
				}
			U.mask.assign(U.z.size(), 0);
			for (size_t i = 0; i < U.z.size(); ++i)
				U.mask[i] = U.z[i] >= 3.f ? 1 : 0;
		}

		// ---- 8. back to points
		progress(95, "Writing labels");
		res.treeId.assign(n, 0);
		res.cls.assign(n, CLS_GROUND);
		if (anyWall)
			res.wall.assign(n, 0);
		parallelFor(n, nThreads, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				uint32_t v = vox.pointVoxel[i];
				if (v == kNoVoxel) // noise left out (Params::skip)
				{
					res.cls[i] = CLS_UNCLASSIFIED;
					continue;
				}
				uint32_t nd = nodeOf[v];
				if (nd == NONE)
				{
					if (anyWall && wallVox[v])
					{
						res.cls[i] = CLS_UNCLASSIFIED;
						res.wall[i] = 1;
					}
					else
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

// =====================================================================================
// tree analysis (geometry of segmented trees)

namespace
{

// Douglas-Peucker on 3D polylines
void simplifyDP(const std::vector<std::array<double, 3>>& in, double tol, std::vector<std::array<double, 3>>& out)
{
	if (in.size() <= 2)
	{
		out = in;
		return;
	}
	std::vector<char> keep(in.size(), 0);
	keep.front() = keep.back() = 1;
	std::vector<std::pair<size_t, size_t>> st{{0, in.size() - 1}};
	while (!st.empty())
	{
		auto [a, b] = st.back();
		st.pop_back();
		double best = -1;
		size_t bi = a;
		double ux = in[b][0] - in[a][0], uy = in[b][1] - in[a][1], uz = in[b][2] - in[a][2];
		double L2 = ux * ux + uy * uy + uz * uz;
		for (size_t i = a + 1; i < b; ++i)
		{
			double vx = in[i][0] - in[a][0], vy = in[i][1] - in[a][1], vz = in[i][2] - in[a][2];
			double t = L2 > 0 ? std::max(0.0, std::min(1.0, (vx * ux + vy * uy + vz * uz) / L2)) : 0.0;
			double dx = vx - t * ux, dy = vy - t * uy, dz = vz - t * uz;
			double d = dx * dx + dy * dy + dz * dz;
			if (d > best)
			{
				best = d;
				bi = i;
			}
		}
		if (best > tol * tol)
		{
			keep[bi] = 1;
			st.push_back({a, bi});
			st.push_back({bi, b});
		}
	}
	out.clear();
	for (size_t i = 0; i < in.size(); ++i)
		if (keep[i])
			out.push_back(in[i]);
}

struct TreePts
{
	std::vector<Vec3> P;   // local coordinates
	std::vector<float> H;  // height above ground
	std::vector<uint8_t> C;
};

// circle at height h from tree points near a predicted centre
Circle sectionAt(const TreePts& T, double h, double band, double cx, double cy, double searchR, double rMax, uint32_t seed, bool stemOnly,
                 double leanX = 0, double leanY = 0)
{
	std::vector<std::array<float, 2>> ring;
	// stem points: widen the band when occluded, remove the lean so the band projects onto one circle
	for (double b = band; ; b += 0.1)
	{
		ring.clear();
		for (size_t i = 0; i < T.P.size(); ++i)
		{
			double dh = T.H[i] - h;
			if (std::abs(dh) > b || (stemOnly && T.C[i] != CLS_STEM))
				continue;
			double x = T.P[i][0] - leanX * dh, y = T.P[i][1] - leanY * dh;
			if (std::hypot(x - cx, y - cy) <= searchR)
				ring.push_back({float(x), float(y)});
		}
		if (!stemOnly || ring.size() >= 25 || b >= 0.6)
			break;
	}
	if (ring.size() > 4000)
	{
		// thin out for speed
		std::vector<std::array<float, 2>> t;
		size_t step = ring.size() / 4000 + 1;
		for (size_t i = 0; i < ring.size(); i += step)
			t.push_back(ring[i]);
		ring.swap(t);
	}
	Circle c = fitCircleRobust(ring, 0.02, rMax, 0.012, seed);
	if (!(c.r > 0 && c.coverage >= 120 && c.rmse < 0.25 * c.r + 0.01))
		return Circle();
	// a stem cross-section dominates its neighbourhood; foliage rings do not
	if (!stemOnly && c.inliers < 0.3 * ring.size())
		return Circle();
	return c;
}

} // namespace

static Analysis analyzeImpl(const PointsIn& in, const int32_t* treeId, const uint8_t* cls, const AnalysisParams& ap, ProgressFn progressFn,
                            const ExternalGround* ground)
{
	const size_t n = in.n;
	Analysis out;
	Progress progress(progressFn);
	std::ostringstream log;
	const int nThreads = threadCount(ap.numThreads);
	try
	{
		if (n == 0)
			return out;
		progress(0, "Analysis: terrain");
		LocalPoints lp(in);
		const PtsView& pts = lp.view;
		const double* gmin = lp.gmin;

		// --- DTM (from ground class if available, else robust lowest points)
		Params dp;
		dp.dtmCell = ap.dtmCell;
		dp.dtmWindow = ap.dtmWindow;
		dp.dtmMaxStep = ap.dtmMaxStep;
		std::vector<uint32_t> sub;
		if (cls)
		{
			for (size_t i = 0; i < n; ++i)
				if (cls[i] == CLS_GROUND)
					sub.push_back(uint32_t(i));
		}
		const bool groundClass = sub.size() > 100;
		VoxelGrid vg = voxelize(pts, groundClass ? &sub : nullptr, 0.1, false, Vec3{0, 0, 0});
		std::vector<uint32_t>().swap(sub);
		// footprint of the whole cloud (for contours), ground cells from vg
		float ext[4] = {1e30f, 1e30f, -1e30f, -1e30f};
		for (size_t i = 0; i < n; ++i)
		{
			ext[0] = std::min(ext[0], pts[i][0]);
			ext[1] = std::min(ext[1], pts[i][1]);
			ext[2] = std::max(ext[2], pts[i][0]);
			ext[3] = std::max(ext[3], pts[i][1]);
		}
		DTM dtm = computeDTM(vg, dp, ext);
		applyExternalGround(dtm, vg, ground, gmin, log);
		{
			// extend footprint to all points
			std::vector<uint8_t> fp(dtm.mask.size(), 0);
			for (size_t i = 0; i < n; ++i)
			{
				int x = int((pts[i][0] - dtm.x0) / dtm.cell), y = int((pts[i][1] - dtm.y0) / dtm.cell);
				if (x >= 0 && y >= 0 && x < dtm.nx && y < dtm.ny)
					fp[size_t(y) * dtm.nx + x] = 1;
			}
			for (size_t i = 0; i < fp.size(); ++i)
				if (fp[i] && dtm.mask[i] == 0)
					dtm.mask[i] = 1;
		}
		// cells outside the scanned area (empty and connected to the grid border); holes inside stay "inside"
		std::vector<uint8_t> outside(dtm.mask.size(), 0);
		{
			std::vector<int> q;
			auto push = [&](int i, int j) {
				size_t k = size_t(j) * dtm.nx + i;
				if (dtm.mask[k] == 0 && !outside[k])
				{
					outside[k] = 1;
					q.push_back(int(k));
				}
			};
			for (int i = 0; i < dtm.nx; ++i)
			{
				push(i, 0);
				push(i, dtm.ny - 1);
			}
			for (int j = 0; j < dtm.ny; ++j)
			{
				push(0, j);
				push(dtm.nx - 1, j);
			}
			for (size_t h = 0; h < q.size(); ++h)
			{
				int i = q[h] % dtm.nx, j = q[h] / dtm.nx;
				if (i > 0) push(i - 1, j);
				if (j > 0) push(i, j - 1);
				if (i + 1 < dtm.nx) push(i + 1, j);
				if (j + 1 < dtm.ny) push(i, j + 1);
			}
		}
		out.dtm.x0 = dtm.x0 + gmin[0];
		out.dtm.y0 = dtm.y0 + gmin[1];
		out.dtm.cell = dtm.cell;
		out.dtm.nx = dtm.nx;
		out.dtm.ny = dtm.ny;
		out.dtm.z.resize(dtm.z.size());
		for (size_t i = 0; i < dtm.z.size(); ++i)
			out.dtm.z[i] = float(dtm.z[i] + gmin[2]);
		out.dtm.mask = dtm.mask;

		std::vector<float> hag(n);
		parallelFor(n, nThreads, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
				hag[i] = pts[i][2] - dtm.height(pts[i][0], pts[i][1]);
		});

		// --- understory raster
		if (cls)
		{
			Raster& U = out.understory;
			U.cell = 0.5;
			U.x0 = dtm.x0 + gmin[0];
			U.y0 = dtm.y0 + gmin[1];
			U.nx = int(dtm.nx * dtm.cell / U.cell) + 1;
			U.ny = int(dtm.ny * dtm.cell / U.cell) + 1;
			U.z.assign(size_t(U.nx) * U.ny, 0.f);
			std::vector<float> hmax(U.z.size(), 0.f);
			const float hMin = float(std::max(0.05, ap.shrubMinHeight));
			for (size_t i = 0; i < n; ++i)
				if (cls[i] == CLS_UNDERSTORY && treeId[i] <= 0 && hag[i] > hMin)
				{
					int x = int((pts[i][0] - dtm.x0) / U.cell), y = int((pts[i][1] - dtm.y0) / U.cell);
					if (x >= 0 && y >= 0 && x < U.nx && y < U.ny)
					{
						U.z[size_t(y) * U.nx + x] += 1.f;
						hmax[size_t(y) * U.nx + x] = std::max(hmax[size_t(y) * U.nx + x], hag[i]);
					}
				}
			U.mask.assign(U.z.size(), 0);
			for (size_t i = 0; i < U.z.size(); ++i)
				U.mask[i] = U.z[i] >= 15.f ? 1 : 0; // ~15 points (2 cm sampling) per 0.25 m2

			// --- shrub / dense understory areas: patches closer than the merge distance form one area,
			// outlined by the convex hull draped on the terrain
			progress(8, "Analysis: shrubs");
			const int W = U.nx, H = U.ny;
			const int rad = std::max(0, int(std::lround(0.5 * ap.shrubMergeDist / U.cell)));
			std::vector<uint8_t> dil(U.mask);
			if (rad > 0)
			{
				std::vector<uint8_t> tmp(dil.size(), 0);
				for (int y = 0; y < H; ++y)
					for (int x = 0; x < W; ++x)
					{
						uint8_t v = 0;
						for (int d = -rad; d <= rad && !v; ++d)
							if (x + d >= 0 && x + d < W)
								v = U.mask[size_t(y) * W + x + d];
						tmp[size_t(y) * W + x] = v;
					}
				for (int y = 0; y < H; ++y)
					for (int x = 0; x < W; ++x)
					{
						uint8_t v = 0;
						for (int d = -rad; d <= rad && !v; ++d)
							if (y + d >= 0 && y + d < H)
								v = tmp[size_t(y + d) * W + x];
						dil[size_t(y) * W + x] = v;
					}
			}
			struct Patch
			{
				std::vector<std::array<double, 2>> corners;
				size_t covered;
				double hm;
			};
			std::vector<Patch> patches;
			std::vector<int> comp(dil.size(), -1);
			for (size_t s0 = 0; s0 < dil.size(); ++s0)
			{
				if (!dil[s0] || comp[s0] >= 0)
					continue;
				std::vector<size_t> q{s0};
				comp[s0] = int(s0);
				std::vector<std::array<double, 2>> corners;
				size_t covered = 0;
				double hm = 0;
				for (size_t h = 0; h < q.size(); ++h)
				{
					const size_t c = q[h];
					const int cx = int(c % W), cy = int(c / W);
					if (U.mask[c])
					{
						++covered;
						hm = std::max(hm, double(hmax[c]));
						const double x0c = dtm.x0 + cx * U.cell, y0c = dtm.y0 + cy * U.cell;
						corners.push_back({x0c, y0c});
						corners.push_back({x0c + U.cell, y0c});
						corners.push_back({x0c + U.cell, y0c + U.cell});
						corners.push_back({x0c, y0c + U.cell});
					}
					for (int dy = -1; dy <= 1; ++dy)
						for (int dx = -1; dx <= 1; ++dx)
						{
							int xx = cx + dx, yy = cy + dy;
							if (xx < 0 || yy < 0 || xx >= W || yy >= H)
								continue;
							size_t k = size_t(yy) * W + xx;
							if (dil[k] && comp[k] < 0)
							{
								comp[k] = int(s0);
								q.push_back(k);
							}
						}
				}
				if (corners.size() >= 3)
					patches.push_back({std::move(corners), covered, hm});
			}
			// convex hull (monotone chain)
			using V2 = std::array<double, 2>;
			auto cross = [](const V2& o, const V2& a, const V2& b) { return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]); };
			auto convexHull = [&](std::vector<V2> pts) {
				std::sort(pts.begin(), pts.end());
				pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
				if (pts.size() < 3)
					return pts;
				std::vector<V2> hull(2 * pts.size());
				size_t k = 0;
				for (size_t i = 0; i < pts.size(); ++i)
				{
					while (k >= 2 && cross(hull[k - 2], hull[k - 1], pts[i]) <= 0)
						--k;
					hull[k++] = pts[i];
				}
				for (size_t i = pts.size() - 1, t = k + 1; i-- > 0;)
				{
					while (k >= t && cross(hull[k - 2], hull[k - 1], pts[i]) <= 0)
						--k;
					hull[k++] = pts[i];
				}
				hull.resize(k - 1);
				return hull;
			};
			// convex polygons overlap (separating axis test)
			auto overlap = [](const std::vector<V2>& A, const std::vector<V2>& B) {
				for (int pass = 0; pass < 2; ++pass)
				{
					const auto& P = pass ? B : A;
					for (size_t i = 0; i < P.size(); ++i)
					{
						const V2& p0 = P[i];
						const V2& p1 = P[(i + 1) % P.size()];
						const double nx = p1[1] - p0[1], ny = p0[0] - p1[0];
						double a0 = 1e300, a1 = -1e300, b0 = 1e300, b1 = -1e300;
						for (auto& q : A)
						{
							double d = q[0] * nx + q[1] * ny;
							a0 = std::min(a0, d);
							a1 = std::max(a1, d);
						}
						for (auto& q : B)
						{
							double d = q[0] * nx + q[1] * ny;
							b0 = std::min(b0, d);
							b1 = std::max(b1, d);
						}
						if (a1 < b0 || b1 < a0)
							return false;
					}
				}
				return true;
			};
			std::vector<std::vector<V2>> hulls;
			for (auto& pt : patches)
				hulls.push_back(convexHull(pt.corners));
			// overlapping hulls form one area (no hull inside another)
			for (bool merged = true; merged;)
			{
				merged = false;
				for (size_t i = 0; i < patches.size() && !merged; ++i)
					for (size_t j = i + 1; j < patches.size() && !merged; ++j)
						if (overlap(hulls[i], hulls[j]))
						{
							patches[i].corners.insert(patches[i].corners.end(), patches[j].corners.begin(), patches[j].corners.end());
							patches[i].covered += patches[j].covered;
							patches[i].hm = std::max(patches[i].hm, patches[j].hm);
							std::vector<V2> both(hulls[i]);
							both.insert(both.end(), hulls[j].begin(), hulls[j].end());
							hulls[i] = convexHull(std::move(both));
							patches.erase(patches.begin() + j);
							hulls.erase(hulls.begin() + j);
							merged = true;
						}
			}
			for (size_t pi = 0; pi < patches.size(); ++pi)
			{
				const std::vector<V2>& hull = hulls[pi];
				if (hull.size() < 3)
					continue;
				const size_t covered = patches[pi].covered;
				const double hm = patches[pi].hm;
				double area = 0, ax = 0, ay = 0;
				for (size_t i = 0; i < hull.size(); ++i)
				{
					const auto& a = hull[i];
					const auto& b = hull[(i + 1) % hull.size()];
					const double cr = a[0] * b[1] - b[0] * a[1];
					area += cr;
					ax += (a[0] + b[0]) * cr;
					ay += (a[1] + b[1]) * cr;
				}
				area *= 0.5;
				if (std::abs(area) < std::max(0.01, ap.shrubMinArea))
					continue;
				ShrubArea sa;
				sa.area = std::abs(area);
				sa.coverArea = covered * U.cell * U.cell;
				sa.maxHeight = hm;
				const double cxl = ax / (6 * area), cyl = ay / (6 * area);
				sa.cx = cxl + gmin[0];
				sa.cy = cyl + gmin[1];
				sa.cz = dtm.height(float(cxl), float(cyl)) + gmin[2];
				// densified edges (every ~1 m) so that the outline follows the terrain
				for (size_t i = 0; i < hull.size(); ++i)
				{
					const auto& a = hull[i];
					const auto& b = hull[(i + 1) % hull.size()];
					const int steps = std::max(1, int(std::ceil(std::hypot(b[0] - a[0], b[1] - a[1]) / 1.0)));
					for (int st = 0; st < steps; ++st)
					{
						const double t = double(st) / steps;
						const double x = a[0] + t * (b[0] - a[0]), y = a[1] + t * (b[1] - a[1]);
						sa.hull.push_back({x + gmin[0], y + gmin[1], dtm.height(float(x), float(y)) + gmin[2]});
					}
				}
				out.shrubs.push_back(std::move(sa));
			}
			double tot = 0;
			for (auto& sa : out.shrubs)
				tot += sa.area;
			log << "Shrub / understory areas: " << out.shrubs.size() << ", " << std::fixed << std::setprecision(1) << tot << std::setprecision(2) << " m2\n";
		}

		// --- group points by tree
		progress(10, "Analysis: trees");
		std::vector<int32_t> ids;
		{
			std::vector<int32_t> tmp(treeId, treeId + n);
			std::sort(tmp.begin(), tmp.end());
			tmp.erase(std::unique(tmp.begin(), tmp.end()), tmp.end());
			for (auto t : tmp)
				if (t > 0)
					ids.push_back(t);
		}
		std::unordered_map<int32_t, size_t> slot;
		for (size_t k = 0; k < ids.size(); ++k)
			slot[ids[k]] = k;
		std::vector<std::vector<uint32_t>> members(ids.size());
		for (size_t i = 0; i < n; ++i)
			if (treeId[i] > 0)
				members[slot[treeId[i]]].push_back(uint32_t(i));
		out.trees.resize(ids.size());

		// terrain right at the stem (tree position / block insertion height): a plane fitted to the ground
		// points around the stem base. The DTM grid (0.5 m cells, smoothed) can be off by decimetres on
		// slopes or where the ground next to the trunk is hidden.
		std::vector<Vec3> gp;
		if (groundClass)
			gp = vg.centroid;
		if (ground && ground->xyz && ground->n)
			for (size_t i = 0; i < ground->n; ++i)
			{
				const double x = ground->xyz[3 * i] - gmin[0], y = ground->xyz[3 * i + 1] - gmin[1];
				if (x >= ext[0] - 5 && x <= ext[2] + 5 && y >= ext[1] - 5 && y <= ext[3] + 5)
					gp.push_back({float(x), float(y), float(ground->xyz[3 * i + 2] - gmin[2])});
			}
		std::unordered_map<uint64_t, std::vector<uint32_t>> gcell;
		for (size_t i = 0; i < gp.size(); ++i)
			gcell[VoxelGrid::pack(int64_t(std::floor(gp[i][0])), int64_t(std::floor(gp[i][1])), 0)].push_back(uint32_t(i));
		auto groundAtStem = [&](double x, double y, double fallback) -> double {
			if (gcell.empty())
				return fallback;
			for (double r : {0.75, 1.5, 3.0})
			{
				std::vector<std::array<double, 3>> q;
				const int64_t cx = int64_t(std::floor(x)), cy = int64_t(std::floor(y)), cr = int64_t(std::ceil(r));
				for (int64_t a = cx - cr; a <= cx + cr; ++a)
					for (int64_t b = cy - cr; b <= cy + cr; ++b)
					{
						auto it = gcell.find(VoxelGrid::pack(a, b, 0));
						if (it == gcell.end())
							continue;
						for (auto i : it->second)
						{
							double dx = gp[i][0] - x, dy = gp[i][1] - y;
							if (dx * dx + dy * dy <= r * r)
								q.push_back({dx, dy, double(gp[i][2])});
						}
					}
				if (q.size() < 10)
					continue;
				// robust plane z = a + b*dx + c*dy (outliers: misclassified low vegetation, stones)
				std::vector<char> use(q.size(), 1);
				double A = 0, B = 0, C = 0;
				bool okFit = false;
				for (int it = 0; it < 4; ++it)
				{
					double M[3][3] = {{0}}, v[3] = {0, 0, 0};
					size_t cnt = 0;
					for (size_t j = 0; j < q.size(); ++j)
					{
						if (!use[j])
							continue;
						const double f[3] = {1, q[j][0], q[j][1]};
						for (int a = 0; a < 3; ++a)
						{
							v[a] += f[a] * q[j][2];
							for (int b = 0; b < 3; ++b)
								M[a][b] += f[a] * f[b];
						}
						++cnt;
					}
					if (cnt < 8)
						break;
					// Cramer's rule
					auto det3 = [](const double m[3][3]) {
						return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
						       m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
					};
					const double d = det3(M);
					if (std::abs(d) < 1e-9 * cnt * cnt * cnt)
						break; // degenerate (points on a line)
					double sol[3];
					for (int col = 0; col < 3; ++col)
					{
						double T[3][3];
						for (int a = 0; a < 3; ++a)
							for (int b = 0; b < 3; ++b)
								T[a][b] = (b == col) ? v[a] : M[a][b];
						sol[col] = det3(T) / d;
					}
					A = sol[0];
					B = sol[1];
					C = sol[2];
					okFit = true;
					std::vector<double> res;
					for (size_t j = 0; j < q.size(); ++j)
						if (use[j])
							res.push_back(std::abs(q[j][2] - (A + B * q[j][0] + C * q[j][1])));
					std::nth_element(res.begin(), res.begin() + res.size() / 2, res.end());
					const double lim = std::max(0.05, 3.0 * 1.4826 * res[res.size() / 2]);
					for (size_t j = 0; j < q.size(); ++j)
						use[j] = std::abs(q[j][2] - (A + B * q[j][0] + C * q[j][1])) < lim;
				}
				if (okFit && std::hypot(B, C) < 1.5 && std::abs(A - fallback) < 2.0)
					return A;
			}
			return fallback;
		};

		std::atomic<size_t> next{0}, doneCount{0};
		std::atomic<bool> stop{false};
		auto work = [&]() {
			for (;;)
			{
				size_t k = next++;
				if (k >= ids.size() || stop)
					return;
				TreeGeometry& G = out.trees[k];
				TreeInfo& I = G.info;
				I.id = ids[k];
				const auto& mem = members[k];
				I.pointCount = mem.size();

				// subsample (2 cm) for geometry
				TreePts T;
				{
					std::vector<std::pair<uint64_t, uint32_t>> kv;
					kv.reserve(mem.size());
					for (auto i : mem)
					{
						const Vec3& q = pts[i];
						kv.push_back({VoxelGrid::pack(int64_t(std::floor(q[0] / 0.02)), int64_t(std::floor(q[1] / 0.02)), int64_t(std::floor(q[2] / 0.02))), i});
					}
					std::sort(kv.begin(), kv.end());
					for (size_t j = 0; j < kv.size(); ++j)
						if (j == 0 || kv[j].first != kv[j - 1].first)
						{
							uint32_t i = kv[j].second;
							T.P.push_back(pts[i]);
							T.H.push_back(hag[i]);
							T.C.push_back(cls ? cls[i] : uint8_t(CLS_CROWN));
						}
				}
				const size_t m = T.P.size();
				float hmax = 0;
				for (auto h : T.H)
					hmax = std::max(hmax, h);
				I.height = hmax;

				// stem seed points
				std::vector<size_t> stemIdx;
				for (size_t i = 0; i < m; ++i)
					if (T.C[i] == CLS_STEM)
						stemIdx.push_back(i);
				bool hasStemClass = stemIdx.size() >= 30;
				if (!hasStemClass)
				{
					stemIdx.clear();
					float hlo = 1e9f;
					for (auto h : T.H)
						hlo = std::min(hlo, h);
					for (size_t i = 0; i < m; ++i)
						if (T.H[i] <= hlo + 1.0f)
							stemIdx.push_back(i);
				}
				Stem st;
				if (!stemIdx.empty())
				{
					fitAxis(st, stemIdx.size(), [&](size_t j, double& x, double& y, double& h) {
						x = T.P[stemIdx[j]][0];
						y = T.P[stemIdx[j]][1];
						h = T.H[stemIdx[j]];
					});
					if (!hasStemClass)
						st.bx = st.by = 0;
					st.hMax = 0;
					for (auto j : stemIdx)
						st.hMax = std::max<double>(st.hMax, T.H[j]);
				}
				I.stemDetected = hasStemClass;
				double bx = st.axisX(0), by = st.axisY(0);
				double gz = groundAtStem(bx, by, dtm.height(float(bx), float(by)));
				I.x = bx + gmin[0];
				I.y = by + gmin[1];
				I.z = gz + gmin[2];
				{
					// height = top of the tree above the terrain at the stem (same base as the block in the drawing)
					float topZ = -1e30f;
					for (auto& q : T.P)
						topZ = std::max(topZ, q[2]);
					if (topZ > -1e29f && topZ - gz > 0)
						I.height = topZ - gz;
				}

				// stem sections traced upwards
				const double rMax = 0.6;
				double cx = st.axisX(0.3), cy = st.axisY(0.3), searchR = 0.6, lastR = -1;
				std::vector<double> hs;
				for (double h = 0.3; h < hmax * 0.85; h += ap.stemSectionStep)
					hs.push_back(h);
				if (std::find_if(hs.begin(), hs.end(), [&](double h) { return std::abs(h - ap.dbhHeight) < 1e-6; }) == hs.end())
					hs.push_back(ap.dbhHeight);
				std::sort(hs.begin(), hs.end());
				int fails = 0;
				for (double h : hs)
				{
					if (h <= st.hMax || lastR > 0)
					{
						double px = (h <= st.hMax) ? st.axisX(h) : cx, py = (h <= st.hMax) ? st.axisY(h) : cy;
						const bool stemOnly = hasStemClass && h <= st.hMax;
						Circle c = sectionAt(T, h, stemOnly ? 0.15 : 0.1, px, py, lastR > 0 ? std::min(searchR, lastR * 2 + 0.15) : searchR,
						                     lastR > 0 ? std::min(rMax, lastR * 1.3 + 0.02) : rMax, 77u + uint32_t(k) + uint32_t(h * 10), stemOnly,
						                     stemOnly ? st.bx : 0.0, stemOnly ? st.by : 0.0);
						if (c.r > 0 && (lastR < 0 || std::hypot(c.cx - cx, c.cy - cy) < lastR + 0.2))
						{
							StemSection s;
							s.x = c.cx + gmin[0];
							s.y = c.cy + gmin[1];
							s.z = dtm.height(float(c.cx), float(c.cy)) + h + gmin[2];
							s.r = c.r;
							if (std::abs(h - ap.dbhHeight) < 1e-6)
							{
								I.dbh = 2 * c.r;
								I.dbhRmse = c.rmse;
								I.dbhX = s.x;
								I.dbhY = s.y;
								I.dbhZ = s.z;
							}
							G.sections.push_back(s);
							cx = c.cx;
							cy = c.cy;
							lastR = c.r;
							fails = 0;
						}
						else if (h > st.hMax && ++fails >= 2)
							break;
					}
				}
				// keep the DBH section only if it lies in the regular sequence
				// axis: ground, section centres
				G.axis.push_back({I.x, I.y, I.z});
				for (auto& s : G.sections)
					G.axis.push_back({s.x, s.y, s.z});
				if (G.sections.empty() && hasStemClass)
					G.axis.push_back({st.axisX(st.hMax) + gmin[0], st.axisY(st.hMax) + gmin[1],
					                  dtm.height(float(st.axisX(st.hMax)), float(st.axisY(st.hMax))) + st.hMax + gmin[2]});

				// crown
				std::vector<std::array<float, 2>> all(m);
				for (size_t i = 0; i < m; ++i)
					all[i] = {T.P[i][0], T.P[i][1]};
				auto H = convexHull(all);
				I.crownArea = polygonArea(H);
				for (auto& q : H)
					I.crown.push_back({q[0] + gmin[0], q[1] + gmin[1]});
				{
					const float L = 0.5f;
					int nb = std::max(1, int(hmax / L) + 1);
					std::vector<std::vector<std::array<float, 2>>> layers(nb);
					for (size_t i = 0; i < m; ++i)
						layers[std::min(nb - 1, std::max(0, int(T.H[i] / L)))].push_back(all[i]);
					double best = -1;
					for (int b = 0; b < nb; ++b)
					{
						if (layers[b].size() < 3)
							continue;
						double a = convexHullArea(layers[b]);
						if (a > best)
						{
							best = a;
							I.crownWidestH = (b + 0.5) * L;
						}
					}
				}
				if (ap.crownLayerStep > 0)
				{
					for (double h0 = 0; h0 < hmax; h0 += ap.crownLayerStep)
					{
						std::vector<std::array<float, 2>> lp;
						for (size_t i = 0; i < m; ++i)
							if (T.H[i] >= h0 && T.H[i] < h0 + ap.crownLayerStep && T.C[i] != CLS_STEM)
								lp.push_back(all[i]);
						if (lp.size() < 20)
							continue;
						auto R = convexHull(lp);
						if (polygonArea(R) < 0.05)
							continue;
						CrownLayer cl;
						cl.z = gz + h0 + 0.5 * ap.crownLayerStep + gmin[2];
						for (auto& q : R)
							cl.ring.push_back({q[0] + gmin[0], q[1] + gmin[1]});
						G.layers.push_back(std::move(cl));
					}
				}

				// skeleton
				if (ap.computeSkeleton && m >= 50)
				{
					// voxel nodes
					std::vector<std::pair<uint64_t, uint32_t>> kv(m);
					const double sv = ap.skeletonVoxel;
					for (size_t i = 0; i < m; ++i)
						kv[i] = {VoxelGrid::pack(int64_t(std::floor(T.P[i][0] / sv)), int64_t(std::floor(T.P[i][1] / sv)), int64_t(std::floor(T.P[i][2] / sv))), uint32_t(i)};
					std::sort(kv.begin(), kv.end());
					std::vector<Vec3> N;
					std::vector<float> NHt;
					{
						double a[3] = {0, 0, 0}, ah = 0;
						int c = 0;
						for (size_t j = 0; j < m; ++j)
						{
							uint32_t i = kv[j].second;
							for (int d = 0; d < 3; ++d)
								a[d] += T.P[i][d];
							ah += T.H[i];
							++c;
							if (j + 1 == m || kv[j + 1].first != kv[j].first)
							{
								N.push_back({float(a[0] / c), float(a[1] / c), float(a[2] / c)});
								NHt.push_back(float(ah / c));
								a[0] = a[1] = a[2] = ah = 0;
								c = 0;
							}
						}
					}
					const size_t nn = N.size();
					CloudAdaptor ad(N);
					KDTree kd(3, ad, nanoflann::KDTreeSingleIndexAdaptorParams(16));
					kd.buildIndex();
					const int K = 10;
					const float r2 = float(std::pow(3.0 * sv, 2));
					std::vector<uint32_t> nb(nn * K, std::numeric_limits<uint32_t>::max());
					{
						std::vector<uint32_t> idx(K + 1);
						std::vector<float> d2(K + 1);
						for (size_t i = 0; i < nn; ++i)
						{
							size_t f = kd.knnSearch(N[i].data(), K + 1, idx.data(), d2.data());
							int c = 0;
							for (size_t q = 0; q < f && c < K; ++q)
								if (idx[q] != i && d2[q] <= r2)
									nb[i * K + c++] = idx[q];
						}
					}
					// root: node closest to the stem base
					uint32_t root = 0;
					{
						double best = 1e18;
						for (size_t i = 0; i < nn; ++i)
						{
							double d = std::hypot(N[i][0] - bx, N[i][1] - by) + 2.0 * NHt[i];
							if (d < best)
							{
								best = d;
								root = uint32_t(i);
							}
						}
					}
					// geodesic distances (symmetric relaxation through kNN lists)
					std::vector<float> dist(nn, std::numeric_limits<float>::infinity());
					std::vector<uint32_t> pred(nn, std::numeric_limits<uint32_t>::max());
					using QE = std::pair<float, uint32_t>;
					std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
					dist[root] = 0;
					pq.push({0.f, root});
					// reverse adjacency for symmetry
					std::vector<std::vector<uint32_t>> rev(nn);
					for (size_t i = 0; i < nn; ++i)
						for (int q = 0; q < K; ++q)
						{
							uint32_t j = nb[i * K + q];
							if (j == std::numeric_limits<uint32_t>::max())
								break;
							rev[j].push_back(uint32_t(i));
						}
					auto relax = [&](uint32_t u, uint32_t v, float du) {
						float dx = N[u][0] - N[v][0], dy = N[u][1] - N[v][1], dz = N[u][2] - N[v][2];
						float nd = du + std::sqrt(dx * dx + dy * dy + dz * dz);
						if (nd < dist[v])
						{
							dist[v] = nd;
							pred[v] = u;
							pq.push({nd, v});
						}
					};
					while (!pq.empty())
					{
						auto [du, u] = pq.top();
						pq.pop();
						if (du > dist[u])
							continue;
						for (int q = 0; q < K; ++q)
						{
							uint32_t v = nb[size_t(u) * K + q];
							if (v == std::numeric_limits<uint32_t>::max())
								break;
							relax(u, v, du);
						}
						for (uint32_t v : rev[u])
							relax(u, v, du);
					}
					// bins of geodesic distance -> clusters
					const double bin = ap.skeletonBin;
					std::vector<int32_t> binOf(nn, -1);
					for (size_t i = 0; i < nn; ++i)
						if (std::isfinite(dist[i]))
							binOf[i] = int32_t(dist[i] / bin);
					UnionFind uf(nn);
					for (size_t i = 0; i < nn; ++i)
					{
						if (binOf[i] < 0)
							continue;
						for (int q = 0; q < K; ++q)
						{
							uint32_t j = nb[i * K + q];
							if (j == std::numeric_limits<uint32_t>::max())
								break;
							if (binOf[j] == binOf[i])
								uf.unite(int32_t(i), int32_t(j));
						}
					}
					std::unordered_map<int32_t, int32_t> cid;
					struct Cl
					{
						double x = 0, y = 0, z = 0;
						int n = 0;
						int32_t parent = -1;
						float minDist = std::numeric_limits<float>::infinity();
						uint32_t minNode = 0;
						std::vector<int32_t> children;
						double subLen = 0; // longest path length below (incl. edge to parent)
					};
					std::vector<Cl> cl;
					for (size_t i = 0; i < nn; ++i)
					{
						if (binOf[i] < 0)
							continue;
						int32_t r = uf.find(int32_t(i));
						auto it = cid.find(r);
						int32_t c;
						if (it == cid.end())
						{
							c = int32_t(cl.size());
							cid[r] = c;
							cl.emplace_back();
						}
						else
							c = it->second;
						Cl& C = cl[c];
						C.x += N[i][0];
						C.y += N[i][1];
						C.z += N[i][2];
						++C.n;
						if (dist[i] < C.minDist)
						{
							C.minDist = dist[i];
							C.minNode = uint32_t(i);
						}
					}
					for (auto& C : cl)
					{
						C.x /= C.n;
						C.y /= C.n;
						C.z /= C.n;
					}
					int32_t rootCl = -1;
					for (size_t c = 0; c < cl.size(); ++c)
					{
						uint32_t pn = pred[cl[c].minNode];
						if (pn == std::numeric_limits<uint32_t>::max())
						{
							rootCl = int32_t(c);
							continue;
						}
						cl[c].parent = cid[uf.find(int32_t(pn))];
						if (cl[c].parent == int32_t(c))
							cl[c].parent = -1;
					}
					for (size_t c = 0; c < cl.size(); ++c)
						if (cl[c].parent >= 0)
							cl[cl[c].parent].children.push_back(int32_t(c));
					if (rootCl >= 0)
					{
						// post-order: longest path below each cluster
						std::vector<int32_t> order, stack{rootCl};
						while (!stack.empty())
						{
							int32_t c = stack.back();
							stack.pop_back();
							order.push_back(c);
							for (auto ch : cl[c].children)
								stack.push_back(ch);
						}
						for (auto it = order.rbegin(); it != order.rend(); ++it)
						{
							Cl& C = cl[*it];
							double best = 0;
							for (auto ch : C.children)
							{
								double e = std::sqrt(std::pow(cl[ch].x - C.x, 2) + std::pow(cl[ch].y - C.y, 2) + std::pow(cl[ch].z - C.z, 2));
								best = std::max(best, cl[ch].subLen + e);
							}
							C.subLen = best;
						}
						// decompose into chains: follow the longest child, others start new chains
						auto P3 = [&](int32_t c) {
							return std::array<double, 3>{cl[c].x + gmin[0], cl[c].y + gmin[1], cl[c].z + gmin[2]};
						};
						struct Start
						{
							int32_t c, j, order;
						};
						std::vector<Start> starts{{rootCl, -1, 0}}; // (cluster, junction, branch order)
						while (!starts.empty())
						{
							Start sc = starts.back();
							starts.pop_back();
							int32_t c = sc.c, j = sc.j;
							std::vector<std::array<double, 3>> line;
							if (j >= 0)
								line.push_back(P3(j));
							int32_t cur = c;
							double len = 0;
							for (;;)
							{
								if (!line.empty())
								{
									auto q = P3(cur);
									len += std::sqrt(std::pow(q[0] - line.back()[0], 2) + std::pow(q[1] - line.back()[1], 2) + std::pow(q[2] - line.back()[2], 2));
								}
								line.push_back(P3(cur));
								int32_t bestCh = -1;
								double bl = -1;
								for (auto ch : cl[cur].children)
									if (cl[ch].subLen > bl)
									{
										bl = cl[ch].subLen;
										bestCh = ch;
									}
								if (sc.order < ap.skeletonMaxOrder)
									for (auto ch : cl[cur].children)
										if (ch != bestCh && cl[ch].subLen + 1e-9 >= ap.minBranchLength - ap.skeletonBin)
											starts.push_back({ch, cur, sc.order + 1});
								if (bestCh < 0)
									break;
								cur = bestCh;
							}
							if (line.size() >= 2 && (j < 0 || len >= ap.minBranchLength))
							{
								// optional smoothing (keep end points), then simplify
								for (int it = 0; ap.skeletonSmooth && it < 2 && line.size() > 2; ++it)
								{
									auto sm = line;
									for (size_t q = 1; q + 1 < line.size(); ++q)
										for (int d = 0; d < 3; ++d)
											sm[q][d] = 0.25 * line[q - 1][d] + 0.5 * line[q][d] + 0.25 * line[q + 1][d];
									line.swap(sm);
								}
								std::vector<std::array<double, 3>> simp;
								simplifyDP(line, 0.05, simp);
								G.skeleton.push_back(std::move(simp));
							}
						}
					}
				}
				// ---------------- crown profile: type, crown base, volume
				{
					const float L = 0.5f;
					int nb = std::max(1, int(hmax / L) + 1);
					std::vector<std::vector<std::array<float, 2>>> lay(nb);
					std::vector<size_t> far(nb, 0);
					double ax0 = st.axisX(0), ay0 = st.axisY(0);
					for (size_t i = 0; i < m; ++i)
					{
						int b = std::min(nb - 1, std::max(0, int(T.H[i] / L)));
						if (lay[b].size() < 4000)
							lay[b].push_back(all[i]);
						if (T.C[i] != CLS_STEM)
						{
							double h = T.H[i];
							double cx = hasStemClass ? st.axisX(std::min(h, st.hMax)) : ax0, cy = hasStemClass ? st.axisY(std::min(h, st.hMax)) : ay0;
							if (std::hypot(T.P[i][0] - cx, T.P[i][1] - cy) > 0.6)
								far[b]++;
						}
					}
					std::vector<double> area(nb, 0.0);
					int bw = 0;
					for (int b = 0; b < nb; ++b)
					{
						if (lay[b].size() >= 3)
							area[b] = convexHullArea(lay[b]);
						if (area[b] > area[bw])
							bw = b;
					}
					// crown base: lowest layer from which branches/foliage are continuous upwards
					size_t fmax = *std::max_element(far.begin(), far.end());
					if (fmax > 0)
						for (int b = 0; b + 1 < nb; ++b)
							if (far[b] >= 0.1 * fmax && far[b + 1] >= 0.1 * fmax)
							{
								I.crownBaseHeight = b * L;
								break;
							}
					// type from the vertical crown profile (conical crown = conifer)
					if (hmax > 5 && area[bw] > 0.5 && m >= 500)
					{
						double relW = (bw + 0.5) * L / hmax;
						double a75 = 0;
						int c75 = 0;
						for (int b = 0; b < nb; ++b)
						{
							double hm = (b + 0.5) * L;
							if (hm >= 0.7 * hmax && hm <= 0.85 * hmax)
							{
								a75 += area[b];
								++c75;
							}
						}
						double r75 = c75 ? std::sqrt(a75 / c75 / area[bw]) : 1.0;
						if (relW < 0.45 && r75 < 0.45)
							I.type = 1;
						else if (relW > 0.5 || r75 > 0.6)
							I.type = 2;
					}
					if (I.dbh > 0)
					{
						double f = I.type == 1 ? 0.45 : (I.type == 2 ? 0.50 : 0.48);
						I.volume = 3.14159265358979 / 4 * I.dbh * I.dbh * I.height * f;
					}
				}
				// ---------------- quality control
				{
					if (!hasStemClass)
						I.qc |= QC_NO_STEM;
					double crownD = 2 * std::sqrt(I.crownArea / 3.14159265358979);
					if (I.height > 2 && crownD > 1.0 * I.height + 2.0)
						I.qc |= QC_WIDE_CROWN;
					if (I.dbh > 0 && I.height > 5)
					{
						double sl = I.height / I.dbh;
						if (sl > 160 || sl < 20)
							I.qc |= QC_DBH_HEIGHT;
					}
					if (m < 300)
						I.qc |= QC_FRAGMENT;
					// lean from the traced sections (or the stem axis)
					if (G.sections.size() >= 2 && G.sections.back().z - G.sections.front().z > 1.0)
					{
						const auto& a = G.sections.front();
						const auto& b = G.sections.back();
						I.lean = std::hypot(b.x - a.x, b.y - a.y) / (b.z - a.z);
					}
					else if (hasStemClass)
						I.lean = std::hypot(st.bx, st.by);
					if (I.lean > 0.6)
						I.qc |= QC_LEAN;
					// edge of the data
					{
						const int rc = int(std::ceil(1.0 / dtm.cell));
						bool edge = false;
						for (auto& q : H)
						{
							int ci = int((q[0] - dtm.x0) / dtm.cell), cj = int((q[1] - dtm.y0) / dtm.cell);
							for (int dj = -rc; dj <= rc && !edge; ++dj)
								for (int di = -rc; di <= rc && !edge; ++di)
								{
									int ii = ci + di, jj = cj + dj;
									if (ii < 0 || jj < 0 || ii >= dtm.nx || jj >= dtm.ny || outside[size_t(jj) * dtm.nx + ii])
										edge = true;
								}
							if (edge)
								break;
						}
						if (edge)
							I.qc |= QC_EDGE;
					}
					// crown tops: local maxima of the tree's own canopy height model
					if (hmax > 4 && m >= 300)
					{
						const double c = 0.25;
						float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
						for (auto& q : all)
						{
							x0 = std::min(x0, q[0]);
							y0 = std::min(y0, q[1]);
							x1 = std::max(x1, q[0]);
							y1 = std::max(y1, q[1]);
						}
						int nx = int((x1 - x0) / c) + 1, ny = int((y1 - y0) / c) + 1;
						if (size_t(nx) * ny < 4000000)
						{
							std::vector<float> chm(size_t(nx) * ny, -1.f);
							for (size_t i = 0; i < m; ++i)
							{
								int ci = int((all[i][0] - x0) / c), cj = int((all[i][1] - y0) / c);
								float& v = chm[size_t(cj) * nx + ci];
								v = std::max(v, T.H[i]);
							}
							// 3x3 mean of valid cells
							std::vector<float> sm(chm.size(), -1.f);
							for (int j = 0; j < ny; ++j)
								for (int i = 0; i < nx; ++i)
								{
									double a = 0;
									int k = 0;
									for (int dj = -1; dj <= 1; ++dj)
										for (int di = -1; di <= 1; ++di)
										{
											int ii = i + di, jj = j + dj;
											if (ii >= 0 && jj >= 0 && ii < nx && jj < ny && chm[size_t(jj) * nx + ii] >= 0)
											{
												a += chm[size_t(jj) * nx + ii];
												++k;
											}
										}
									if (k >= 3)
										sm[size_t(j) * nx + i] = float(a / k);
								}
							const int w = std::max(4, int(std::ceil(std::max(1.0, 0.08 * hmax) / c)));
							struct Top
							{
								int i, j;
								float h;
							};
							std::vector<Top> tops;
							for (int j = 0; j < ny; ++j)
								for (int i = 0; i < nx; ++i)
								{
									float v = sm[size_t(j) * nx + i];
									if (v < 0.5f * hmax)
										continue;
									bool isMax = true;
									for (int dj = -w; dj <= w && isMax; ++dj)
										for (int di = -w; di <= w; ++di)
										{
											int ii = i + di, jj = j + dj;
											if (ii < 0 || jj < 0 || ii >= nx || jj >= ny || (di == 0 && dj == 0))
												continue;
											if (sm[size_t(jj) * nx + ii] > v)
											{
												isMax = false;
												break;
											}
										}
									if (isMax)
										tops.push_back({i, j, v});
								}
							std::sort(tops.begin(), tops.end(), [](const Top& a, const Top& b) { return a.h > b.h; });
							// keep tops that are separated from all higher kept tops by a valley
							std::vector<Top> kept;
							for (auto& t : tops)
							{
								bool sep = true;
								for (auto& k : kept)
								{
									double d = std::hypot(double(t.i - k.i), double(t.j - k.j)) * c;
									if (d < 2.0)
									{
										sep = false;
										break;
									}
									// lowest canopy along the line (gaps count as deep valleys)
									int steps = int(d / c) + 1;
									float lo = 1e9f;
									for (int q = 0; q <= steps; ++q)
									{
										double f = double(q) / steps;
										int ii = int(std::lround(k.i + f * (t.i - k.i))), jj = int(std::lround(k.j + f * (t.j - k.j)));
										lo = std::min(lo, sm[size_t(jj) * nx + ii]);
									}
									float need = float(std::max(1.5, 0.15 * t.h));
									if (lo > t.h - need)
									{
										sep = false;
										break;
									}
								}
								if (sep)
									kept.push_back(t);
							}
							I.crownTops = std::max<int>(1, int(kept.size()));
							if (I.crownTops >= 2)
								I.qc |= QC_MULTI_TOP;
						}
					}
				}
				size_t d = ++doneCount;
				(void)d;
			}
		};
		{
			int th = std::max(1, std::min<int>(nThreads, int(ids.size())));
			std::vector<std::thread> pool;
			std::exception_ptr err;
			std::mutex em;
			for (int t = 0; t < th; ++t)
				pool.emplace_back([&]() {
					try
					{
						work();
					}
					catch (...)
					{
						std::lock_guard<std::mutex> lk(em);
						if (!err)
							err = std::current_exception();
						stop = true;
					}
				});
			// progress from the calling thread
			while (doneCount < ids.size() && !stop)
			{
				try
				{
					progress(10 + int(85.0 * doneCount / std::max<size_t>(1, ids.size())), "Analysis: trees");
				}
				catch (...)
				{
					stop = true;
					for (auto& t : pool)
						t.join();
					throw;
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(50));
			}
			for (auto& t : pool)
				t.join();
			if (err)
				std::rethrow_exception(err);
		}
		size_t withDbh = 0;
		for (auto& g : out.trees)
			withDbh += g.info.dbh > 0;
		log << "Analysed trees: " << out.trees.size() << ", DBH measured: " << withDbh << "\n";
		progress(100, "Analysis done");
	}
	catch (const Cancelled&)
	{
		out = Analysis();
		out.cancelled = true;
		log << "Cancelled by user\n";
	}
	out.log = log.str();
	return out;
}

// =====================================================================================
// splitting one (merged) tree

StemRedetection redetectStem(const double* xyz, size_t n, const uint8_t* isTree, const Params& base)
{
	StemRedetection out;
	std::ostringstream log;
	out.cls.assign(n, CLS_CROWN);
	out.wall.assign(n, 0);
	for (int attempt = 0; attempt < 2 && !out.stemFound; ++attempt)
	{
		Params p = base;
		p.minTreeHeight = 1.0;
		if (attempt == 1)
		{
			// more sensitive (occluded trunks)
			p.minVerticality = std::max(0.6, base.minVerticality - 0.07);
			p.minStemLength = std::max(0.5, base.minStemLength * 0.6);
			p.maxStemBaseH = base.maxStemBaseH + 1.0;
		}
		Result r = segment(xyz, n, p);
		if (r.cancelled || r.cls.size() != n)
			break;
		std::map<int32_t, size_t> cnt;
		for (size_t i = 0; i < n; ++i)
			if (isTree[i] && r.cls[i] == CLS_STEM && r.treeId[i] > 0)
				++cnt[r.treeId[i]];
		if (!r.wall.empty())
			for (size_t i = 0; i < n; ++i)
				out.wall[i] = isTree[i] && r.wall[i];
		if (cnt.empty())
			continue;
		auto best = std::max_element(cnt.begin(), cnt.end(), [](const std::pair<const int32_t, size_t>& a, const std::pair<const int32_t, size_t>& b) { return a.second < b.second; });
		for (size_t i = 0; i < n; ++i)
			if (isTree[i] && r.cls[i] == CLS_STEM && r.treeId[i] == best->first)
				out.cls[i] = CLS_STEM;
		out.stemFound = true;
		log << "Stem found" << (attempt ? " (sensitive detection)" : "") << ": " << best->second << " points";
		if (cnt.size() > 1)
			log << ", other trunk candidates ignored: " << cnt.size() - 1;
		log << "\n";
	}
	if (!out.stemFound)
		log << "No stem found\n";
	out.log = log.str();
	return out;
}

std::vector<int32_t> splitTree(const double* xyz, size_t n, const uint8_t* isTree, int parts, const Params& base, std::string& logOut)
{
	std::ostringstream log;
	std::vector<int32_t> out(n, -1);
	std::vector<uint32_t> treeIdx;
	for (size_t i = 0; i < n; ++i)
		if (isTree[i])
			treeIdx.push_back(uint32_t(i));
	if (treeIdx.size() < 100)
	{
		logOut = "Too few points to split\n";
		return out;
	}

	// 1) relaxed re-segmentation (more sensitive stem detection)
	Params p = base;
	p.minVerticality = std::max(0.6, base.minVerticality - 0.07);
	p.minStemLength = std::max(0.5, base.minStemLength * 0.6);
	p.maxStemBaseH = base.maxStemBaseH + 1.0;
	p.minTreeHeight = 1.0;
	p.detectStemlessTrees = true;
	Result r = segment(xyz, n, p);
	std::map<int32_t, size_t> cnt;
	for (auto i : treeIdx)
		if (r.treeId.size() == n && r.treeId[i] > 0)
			++cnt[r.treeId[i]];
	// significant parts only (>= 3 % of the tree)
	std::vector<std::pair<size_t, int32_t>> sig;
	for (auto& kv : cnt)
		if (kv.second >= 0.03 * treeIdx.size())
			sig.push_back({kv.second, kv.first});
	std::sort(sig.rbegin(), sig.rend());
	log << "Re-segmentation found " << sig.size() << " part(s)\n";

	std::vector<Vec3> P(treeIdx.size());
	double g0[3] = {xyz[3 * treeIdx[0]], xyz[3 * treeIdx[0] + 1], xyz[3 * treeIdx[0] + 2]};
	for (size_t k = 0; k < treeIdx.size(); ++k)
	{
		size_t i = treeIdx[k];
		P[k] = {float(xyz[3 * i] - g0[0]), float(xyz[3 * i + 1] - g0[1]), float(xyz[3 * i + 2] - g0[2])};
	}
	std::vector<int32_t> lab(treeIdx.size(), -1);

	bool useSeg = sig.size() >= 2 && (parts <= 0 || int(sig.size()) >= parts);
	if (useSeg)
	{
		if (parts > 0)
			sig.resize(parts);
		std::map<int32_t, int32_t> to;
		for (size_t k = 0; k < sig.size(); ++k)
			to[sig[k].second] = int32_t(k);
		for (size_t k = 0; k < treeIdx.size(); ++k)
		{
			auto it = to.find(r.treeId[treeIdx[k]]);
			if (it != to.end())
				lab[k] = it->second;
		}
	}
	else
	{
		// 2) top-down: k highest separated crown tops, geodesic growing downwards
		int k = parts > 0 ? parts : 2;
		VoxelGrid vg = voxelize(P, nullptr, 0.1, true, Vec3{0, 0, 0});
		const auto& C = vg.centroid;
		float zmin = 1e9f, zmax = -1e9f;
		for (auto& c : C)
		{
			zmin = std::min(zmin, c[2]);
			zmax = std::max(zmax, c[2]);
		}
		double dmin = std::max(1.5, 0.15 * (zmax - zmin));
		std::vector<uint32_t> order(C.size());
		std::iota(order.begin(), order.end(), 0);
		std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) { return C[a][2] > C[b][2]; });
		std::vector<uint32_t> seeds;
		for (double d = dmin; seeds.size() < size_t(k) && d > 0.3; d *= 0.7)
		{
			seeds.clear();
			for (auto v : order)
			{
				bool far = true;
				for (auto s : seeds)
					if (std::hypot(C[v][0] - C[s][0], C[v][1] - C[s][1]) < d)
					{
						far = false;
						break;
					}
				if (far)
					seeds.push_back(v);
				if (seeds.size() == size_t(k))
					break;
			}
		}
		log << "Top-down split from " << seeds.size() << " crown top(s)\n";
		CloudAdaptor ad(C);
		KDTree kd(3, ad, nanoflann::KDTreeSingleIndexAdaptorParams(16));
		kd.buildIndex();
		const int K = 12;
		std::vector<float> cost(C.size(), std::numeric_limits<float>::infinity());
		std::vector<int32_t> vl(C.size(), -1);
		using QE = std::pair<float, uint32_t>;
		std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
		for (size_t s = 0; s < seeds.size(); ++s)
		{
			cost[seeds[s]] = 0;
			vl[seeds[s]] = int32_t(s);
			pq.push({0.f, seeds[s]});
		}
		std::vector<uint32_t> idx(K);
		std::vector<float> d2(K);
		while (!pq.empty())
		{
			auto [c, u] = pq.top();
			pq.pop();
			if (c > cost[u])
				continue;
			size_t f = kd.knnSearch(C[u].data(), K, idx.data(), d2.data());
			for (size_t q = 0; q < f; ++q)
			{
				uint32_t v = idx[q];
				if (v == u || d2[q] > 0.09f)
					continue;
				float nc = c + d2[q] / 0.01f; // (len / voxel)^2
				if (nc < cost[v])
				{
					cost[v] = nc;
					vl[v] = vl[u];
					pq.push({nc, v});
				}
			}
		}
		for (size_t q = 0; q < treeIdx.size(); ++q)
			lab[q] = vl[vg.pointVoxel[q]];
	}

	// 3) unlabelled tree points -> nearest labelled point
	{
		std::vector<Vec3> L;
		std::vector<int32_t> LL;
		for (size_t q = 0; q < lab.size(); q += 3)
			if (lab[q] >= 0)
			{
				L.push_back(P[q]);
				LL.push_back(lab[q]);
			}
		if (L.empty())
		{
			logOut = log.str() + "Split failed\n";
			return out;
		}
		CloudAdaptor ad(L);
		KDTree kd(3, ad, nanoflann::KDTreeSingleIndexAdaptorParams(16));
		kd.buildIndex();
		for (size_t q = 0; q < lab.size(); ++q)
			if (lab[q] < 0)
			{
				uint32_t id;
				float d2;
				kd.knnSearch(P[q].data(), 1, &id, &d2);
				lab[q] = LL[id];
			}
	}
	int32_t maxLab = 0;
	for (size_t q = 0; q < treeIdx.size(); ++q)
	{
		out[treeIdx[q]] = lab[q];
		maxLab = std::max(maxLab, lab[q]);
	}
	log << "Tree split into " << (maxLab + 1) << " part(s)\n";
	logOut = log.str();
	return out;
}

static std::vector<float> hagImpl(const PointsIn& in, const uint8_t* cls, const AnalysisParams& ap)
{
	const size_t n = in.n;
	std::vector<float> hag(n, 0.f);
	if (n == 0)
		return hag;
	LocalPoints lp(in);
	const PtsView& pts = lp.view;
	Params dp;
	dp.dtmCell = ap.dtmCell;
	dp.dtmWindow = ap.dtmWindow;
	dp.dtmMaxStep = ap.dtmMaxStep;
	std::vector<uint32_t> sub;
	if (cls)
		for (size_t i = 0; i < n; ++i)
			if (cls[i] == CLS_GROUND)
				sub.push_back(uint32_t(i));
	VoxelGrid vg = voxelize(pts, sub.size() > 100 ? &sub : nullptr, 0.1, false, Vec3{0, 0, 0});
	float ext[4] = {1e30f, 1e30f, -1e30f, -1e30f};
	for (size_t i = 0; i < n; ++i)
	{
		ext[0] = std::min(ext[0], pts[i][0]);
		ext[1] = std::min(ext[1], pts[i][1]);
		ext[2] = std::max(ext[2], pts[i][0]);
		ext[3] = std::max(ext[3], pts[i][1]);
	}
	DTM dtm = computeDTM(vg, dp, ext);
	parallelFor(n, threadCount(ap.numThreads), [&](size_t b, size_t e) {
		for (size_t i = b; i < e; ++i)
			hag[i] = pts[i][2] - dtm.height(pts[i][0], pts[i][1]);
	});
	return hag;
}

Result segment(const double* xyz, size_t n, const Params& p, ProgressFn progress, const ExternalGround* ground, const float* intensity)
{
	PointsIn in;
	in.dbl = xyz;
	in.n = n;
	in.intensity = intensity;
	return segmentImpl(in, p, progress, ground);
}
Result segment(const float* xyz, size_t n, const Params& p, ProgressFn progress, const ExternalGround* ground, const float* intensity)
{
	PointsIn in;
	in.flt = xyz;
	in.n = n;
	in.intensity = intensity;
	return segmentImpl(in, p, progress, ground);
}
GroundOnly groundOnly(const float* xyz, size_t n, const Params& p, ProgressFn progressFn, const ExternalGround* ground)
{
	GroundOnly g;
	Progress progress(progressFn);
	std::ostringstream log;
	log << std::fixed << std::setprecision(2);
	const int nThreads = threadCount(p.numThreads);
	try
	{
		if (n == 0)
			return g;
		PointsIn in;
		in.flt = xyz;
		in.n = n;
		LocalPoints lp(in);
		const PtsView& pts = lp.view;
		const double* gmin = lp.gmin;
		const Vec3 origin{0.f, 0.f, 0.f};
		progress(5, "Voxelisation");
		std::vector<uint32_t> kept;
		if (p.skip)
			for (size_t i = 0; i < n; ++i)
				if (!p.skip[i])
					kept.push_back(uint32_t(i));
		VoxelGrid vox = voxelize(pts, p.skip ? &kept : nullptr, p.voxelSize, true, origin);
		std::vector<uint32_t>().swap(kept);
		const size_t nv = vox.centroid.size();
		progress(40, "Terrain model");
		DTM dtm = computeDTM(vox, p);
		applyExternalGround(dtm, vox, ground, gmin, log);
		std::vector<float> vh(nv);
		parallelFor(nv, nThreads, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
				vh[i] = vox.centroid[i][2] - dtm.height(vox.centroid[i][0], vox.centroid[i][1]);
		});
		progress(70, "Walls");
		const std::vector<char> wallVox = detectWalls(vox.centroid, vh, p, nThreads, log);
		const bool anyWall = std::find(wallVox.begin(), wallVox.end(), 1) != wallVox.end();
		g.hag.resize(n);
		g.ground.assign(n, 0);
		parallelFor(n, nThreads, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				g.hag[i] = pts[i][2] - dtm.height(pts[i][0], pts[i][1]);
				const uint32_t v = vox.pointVoxel[i];
				// as segment(): a voxel below groundTolerance that is not a wall is ground
				g.ground[i] = (v != kNoVoxel && vh[v] < p.groundTolerance && !(anyWall && wallVox[v])) ? 1 : 0;
			}
		});
		progress(100, "Done");
	}
	catch (const Cancelled&)
	{
		g = GroundOnly{};
		g.cancelled = true;
	}
	catch (const std::exception& e)
	{
		g = GroundOnly{};
		g.error = e.what();
	}
	g.log = log.str();
	return g;
}

Analysis analyzeTrees(const double* xyz, size_t n, const int32_t* treeId, const uint8_t* cls, const AnalysisParams& p, ProgressFn progress,
                      const ExternalGround* ground)
{
	PointsIn in;
	in.dbl = xyz;
	in.n = n;
	return analyzeImpl(in, treeId, cls, p, progress, ground);
}
Analysis analyzeTrees(const float* xyz, size_t n, const int32_t* treeId, const uint8_t* cls, const AnalysisParams& p, ProgressFn progress,
                      const ExternalGround* ground)
{
	PointsIn in;
	in.flt = xyz;
	in.n = n;
	return analyzeImpl(in, treeId, cls, p, progress, ground);
}
std::vector<float> heightAboveGround(const double* xyz, size_t n, const uint8_t* cls, const AnalysisParams& p)
{
	PointsIn in;
	in.dbl = xyz;
	in.n = n;
	return hagImpl(in, cls, p);
}
std::vector<float> heightAboveGround(const float* xyz, size_t n, const uint8_t* cls, const AnalysisParams& p)
{
	PointsIn in;
	in.flt = xyz;
	in.n = n;
	return hagImpl(in, cls, p);
}

// =====================================================================================
// tiled segmentation (large clouds)

Result segmentTiled(const float* xyz, size_t n, const Params& p, size_t maxPointsPerTile, double overlap, ProgressFn progressFn,
                    const ExternalGround* ground, const float* intensity)
{
	if (n == 0 || maxPointsPerTile == 0 || n <= maxPointsPerTile)
		return segment(xyz, n, p, progressFn, ground, intensity);

	Result res;
	std::ostringstream log;
	log << std::fixed << std::setprecision(2);
	try
	{
		Progress progress(progressFn);
		const Vec3* P = reinterpret_cast<const Vec3*>(xyz);
		double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
		for (size_t i = 0; i < n; ++i)
		{
			x0 = std::min<double>(x0, P[i][0]);
			y0 = std::min<double>(y0, P[i][1]);
			x1 = std::max<double>(x1, P[i][0]);
			y1 = std::max<double>(y1, P[i][1]);
		}
		// density where the points are (1 m grid, point-weighted: stray far points do not matter)
		double density = 0;
		{
			const int w1 = int(x1 - x0) + 1, h1 = int(y1 - y0) + 1;
			std::vector<uint32_t> c1(size_t(w1) * h1, 0);
			for (size_t i = 0; i < n; ++i)
				c1[size_t(int(P[i][1] - y0)) * w1 + int(P[i][0] - x0)]++;
			double s1 = 0, s2 = 0;
			for (uint32_t c : c1)
			{
				s1 += c;
				s2 += double(c) * c;
			}
			density = std::max(1.0, s2 / std::max(1.0, s1));
		}
		// very dense clouds: the overlap must leave room for the tile core
		if (9 * overlap * overlap * density > double(maxPointsPerTile))
		{
			const double ov = std::max(4.0, std::sqrt(double(maxPointsPerTile) / density) / 3);
			if (ov < overlap)
			{
				log << "Dense cloud (" << int(density) << " points/m2): tile overlap reduced from " << overlap << " to " << ov
				    << " m - for a larger overlap raise the points per tile\n";
				overlap = ov;
			}
		}
		// rectangular tiles (open areas, spatial index) so that an extended tile holds ~maxPointsPerTile points
		double ext = std::sqrt(double(maxPointsPerTile) / density);
		double T = std::max(ext - 2 * overlap, std::max(4.0, overlap));
		const int nx = std::max(1, int(std::ceil((x1 - x0) / T))), ny = std::max(1, int(std::ceil((y1 - y0) / T)));
		T = std::max((x1 - x0) / nx, (y1 - y0) / ny) + 1e-3; // even tiles
		log << "Tiling: max. " << std::setprecision(1) << maxPointsPerTile / 1e6 << " M points per tile incl. overlap " << std::setprecision(2)
		    << overlap << " m, density " << int(density) << " points/m2\n";

		// rectangular tile of every point (only used to gather points), points sorted by it
		auto rectOf = [&](const Vec3& q) {
			int i = std::min(nx - 1, std::max(0, int((q[0] - x0) / T)));
			int j = std::min(ny - 1, std::max(0, int((q[1] - y0) / T)));
			return j * nx + i;
		};
		const int nRect = nx * ny;
		const double openOverlap = std::min(overlap, 3.0); // tiles of open areas (no tree tops)

		// ---- canopy height model and tile boundaries routed through canopy gaps
		// The straight tile borders are replaced by seams that follow the lowest canopy (gaps between
		// crowns), like seamlines in orthophoto mosaics, so that a border rarely crosses a crown.
		progress(0, "Canopy height model");
		const double g = 0.5;
		const int gw = int((x1 - x0) / g) + 1, gh = int((y1 - y0) / g) + 1;
		std::vector<float> zmax(size_t(gw) * gh, -FLT_MAX);
		std::vector<uint32_t> cellPts(size_t(gw) * gh, 0);
		const int B2 = 4; // ground blocks of 2 m
		const int bw = gw / B2 + 1, bh = gh / B2 + 1;
		std::vector<float> bmin(size_t(bw) * bh, FLT_MAX);
		for (size_t i = 0; i < n; ++i)
		{
			int c = std::min(gw - 1, int((P[i][0] - x0) / g)), r = std::min(gh - 1, int((P[i][1] - y0) / g));
			cellPts[size_t(r) * gw + c]++;
			float& zm = zmax[size_t(r) * gw + c];
			zm = std::max(zm, P[i][2]);
			float& bm = bmin[size_t(r / B2) * bw + c / B2];
			bm = std::min(bm, P[i][2]);
		}
		// ground = lowest point in a 6 x 6 m window (coarse, only used to find low canopy)
		std::vector<float> gmin(bmin.size(), FLT_MAX);
		for (int r = 0; r < bh; ++r)
			for (int c = 0; c < bw; ++c)
			{
				float m = FLT_MAX;
				for (int dr = -1; dr <= 1; ++dr)
					for (int dc = -1; dc <= 1; ++dc)
					{
						int rr = r + dr, cc = c + dc;
						if (rr >= 0 && cc >= 0 && rr < bh && cc < bw)
							m = std::min(m, bmin[size_t(rr) * bw + cc]);
					}
				gmin[size_t(r) * bw + c] = m;
			}
		std::vector<float> chm0(size_t(gw) * gh, 0.f);
		for (int r = 0; r < gh; ++r)
			for (int c = 0; c < gw; ++c)
			{
				float zm = zmax[size_t(r) * gw + c], gz = gmin[size_t(r / B2) * bw + c / B2];
				if (zm > -FLT_MAX && gz < FLT_MAX)
					chm0[size_t(r) * gw + c] = std::max(0.f, zm - gz);
			}
		auto groundAt = [&](int r, int c) {
			float gz = gmin[size_t(std::min(bh - 1, r / B2)) * bw + std::min(bw - 1, c / B2)];
			return gz < FLT_MAX ? double(gz) : 0.0;
		};
		// close small holes inside crowns (3x3 maximum), then smooth (2 x box 5x5)
		std::vector<float> chm(chm0.size(), 0.f);
		for (int r = 0; r < gh; ++r)
			for (int c = 0; c < gw; ++c)
			{
				float m = 0;
				for (int dr = -1; dr <= 1; ++dr)
					for (int dc = -1; dc <= 1; ++dc)
					{
						int rr = r + dr, cc = c + dc;
						if (rr >= 0 && cc >= 0 && rr < gh && cc < gw)
							m = std::max(m, chm0[size_t(rr) * gw + cc]);
					}
				chm[size_t(r) * gw + c] = m;
			}
		for (int pass = 0; pass < 1; ++pass)
		{
			// separable box filter 5 x 5 (2.5 m)
			for (int r = 0; r < gh; ++r)
				for (int c = 0; c < gw; ++c)
				{
					double sum = 0;
					int cnt = 0;
					for (int d = -2; d <= 2; ++d)
						if (c + d >= 0 && c + d < gw)
						{
							sum += chm[size_t(r) * gw + c + d];
							++cnt;
						}
					chm0[size_t(r) * gw + c] = float(sum / cnt);
				}
			for (int r = 0; r < gh; ++r)
				for (int c = 0; c < gw; ++c)
				{
					double sum = 0;
					int cnt = 0;
					for (int d = -2; d <= 2; ++d)
						if (r + d >= 0 && r + d < gh)
						{
							sum += chm0[size_t(r + d) * gw + c];
							++cnt;
						}
					chm[size_t(r) * gw + c] = float(sum / cnt);
				}
		}
		std::vector<float>().swap(chm0);

		// crowns in the canopy height model: watershed (priority flood from local maxima), cells
		// below the understory height are gaps
		progress(0, "Canopy map - crowns");
		const float hGap = float(std::max(1.0, p.understoryHeight));
		const float hTop = float(std::max<double>(hGap + 1.0, 0.5 * p.minTreeHeight));
		const size_t ncell = size_t(gw) * gh;
		std::vector<int32_t> reg(ncell, -1);
		std::vector<float> peakH;
		std::vector<int> peakCell;
		struct QItem
		{
			float h;
			uint32_t cell;
			bool operator<(const QItem& o) const { return h < o.h; }
		};
		std::priority_queue<QItem> pq;
		for (int r = 0; r < gh; ++r)
			for (int c = 0; c < gw; ++c)
			{
				const float h = chm[size_t(r) * gw + c];
				if (h < hTop)
					continue;
				bool isMax = true;
				for (int dr = -2; dr <= 2 && isMax; ++dr)
					for (int dc = -2; dc <= 2; ++dc)
					{
						int rr = r + dr, cc = c + dc;
						if ((dr || dc) && rr >= 0 && cc >= 0 && rr < gh && cc < gw)
						{
							float h2 = chm[size_t(rr) * gw + cc];
							// strict for earlier cells so that plateaus get one marker
							if (h2 > h || (h2 == h && (dr < 0 || (dr == 0 && dc < 0))))
							{
								isMax = false;
								break;
							}
						}
					}
				if (!isMax)
					continue;
				const size_t cell = size_t(r) * gw + c;
				reg[cell] = int32_t(peakH.size());
				peakH.push_back(h);
				peakCell.push_back(int(cell));
				pq.push({h, uint32_t(cell)});
			}
		if (peakH.empty())
			return segment(xyz, n, p, progressFn, ground); // no canopy at all
		std::map<std::pair<int, int>, float> saddle; // highest contact between two crowns
		while (!pq.empty())
		{
			const QItem it = pq.top();
			pq.pop();
			const int r = int(it.cell / gw), c = int(it.cell % gw);
			const int32_t L = reg[it.cell];
			const int dr4[4] = {-1, 1, 0, 0}, dc4[4] = {0, 0, -1, 1};
			for (int k = 0; k < 4; ++k)
			{
				int rr = r + dr4[k], cc = c + dc4[k];
				if (rr < 0 || cc < 0 || rr >= gh || cc >= gw)
					continue;
				const size_t nc = size_t(rr) * gw + cc;
				const float h2 = chm[nc];
				if (reg[nc] < 0)
				{
					// crowns meet on the lowest canopy between them (watershed lines); gaps below
					// the understory height are assigned later
					if (h2 >= hGap)
					{
						reg[nc] = L;
						pq.push({h2, uint32_t(nc)});
					}
				}
				else if (reg[nc] != L)
				{
					auto key = std::make_pair(std::min(L, reg[nc]), std::max(L, reg[nc]));
					float sh = std::min(it.h, h2);
					auto f = saddle.find(key);
					if (f == saddle.end() || f->second < sh)
						saddle[key] = sh;
				}
			}
		}
		// merge maxima of one crown (shallow dip between them); size limited so that one tile
		// cannot grow without bounds in a closed canopy
		const int nreg = int(peakH.size());
		std::vector<int> parent(nreg), regArea(nreg, 0);
		std::vector<float> top(peakH);
		for (int k = 0; k < nreg; ++k)
			parent[k] = k;
		std::vector<double> regP(nreg, 0);
		for (size_t c = 0; c < ncell; ++c)
			if (reg[c] >= 0)
			{
				regArea[reg[c]]++;
				regP[reg[c]] += cellPts[c];
			}
		std::function<int(int)> findR = [&](int a) { return parent[a] == a ? a : parent[a] = findR(parent[a]); };
		{
			std::vector<std::pair<float, std::pair<int, int>>> sad;
			for (auto& kv : saddle)
				sad.push_back({kv.second, kv.first});
			std::sort(sad.begin(), sad.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
			const int maxCells = int(500.0 / (g * g)); // ~ crown of 25 m
			for (auto& sd : sad)
			{
				int A = findR(sd.second.first), Bq = findR(sd.second.second);
				if (A == Bq)
					continue;
				const float lower = std::min(top[A], top[Bq]);
				const float dip = lower - sd.first;
				if (dip <= std::max(1.0f, 0.06f * lower) && regArea[A] + regArea[Bq] <= maxCells &&
				    regP[A] + regP[Bq] <= 0.4 * double(maxPointsPerTile))
				{
					if (top[A] < top[Bq])
						std::swap(A, Bq);
					parent[Bq] = A;
					regArea[A] += regArea[Bq];
					regP[A] += regP[Bq];
				}
			}
		}
		// ---- crowns grouped into tiles of irregular shape: a tile grows from a seed crown over
		// neighbouring crowns (closest first) until it holds enough points; the borders between
		// tiles therefore always run along the lowest canopy between crowns
		std::vector<int> root(nreg);
		for (int k = 0; k < nreg; ++k)
			root[k] = findR(k);
		std::vector<double> regPts(nreg, 0);
		std::vector<std::array<int, 4>> regBox(nreg, {INT_MAX, INT_MAX, -1, -1}); // c0 r0 c1 r1
		for (size_t c = 0; c < ncell; ++c)
			if (reg[c] >= 0)
			{
				const int k = root[reg[c]];
				regPts[k] += cellPts[c];
				if (!cellPts[c])
					continue;
				auto& b = regBox[k];
				const int cc = int(c % gw), rr = int(c / gw);
				b = {std::min(b[0], cc), std::min(b[1], rr), std::max(b[2], cc), std::max(b[3], rr)};
			}
		std::vector<std::set<int>> adj(nreg);
		for (auto& kv : saddle)
		{
			int A = root[kv.first.first], Bq = root[kv.first.second];
			if (A != Bq)
			{
				adj[A].insert(Bq);
				adj[Bq].insert(A);
			}
		}
		auto peakXY = [&](int k) {
			const int cell = peakCell[k];
			return std::array<double, 2>{x0 + (cell % gw + 0.5) * g, y0 + (cell / gw + 0.5) * g};
		};
		std::vector<int> roots;
		for (int k = 0; k < nreg; ++k)
			if (root[k] == k)
				roots.push_back(k);
		// seeds in rows from south to north (serpentine), so that tiles stay compact
		std::sort(roots.begin(), roots.end(), [&](int a, int b) {
			auto pa = peakXY(a), pb = peakXY(b);
			int ra = int((pa[1] - y0) / T), rb = int((pb[1] - y0) / T);
			if (ra != rb)
				return ra < rb;
			return (ra % 2 == 0) ? pa[0] < pb[0] : pa[0] > pb[0];
		});
		// points in a box of cells extended by the overlap (integral image of the point counts)
		std::vector<uint64_t> II(size_t(gw + 1) * (gh + 1), 0);
		for (int r = 0; r < gh; ++r)
			for (int c = 0; c < gw; ++c)
				II[size_t(r + 1) * (gw + 1) + c + 1] = cellPts[size_t(r) * gw + c] + II[size_t(r) * (gw + 1) + c + 1] +
				                                       II[size_t(r + 1) * (gw + 1) + c] - II[size_t(r) * (gw + 1) + c];
		const int ovc = int(std::ceil(overlap / g));
		auto extPoints = [&](const std::array<int, 4>& b) {
			const int c0 = std::max(0, b[0] - ovc), r0 = std::max(0, b[1] - ovc);
			const int c1 = std::min(gw, b[2] + 1 + ovc), r1 = std::min(gh, b[3] + 1 + ovc);
			return double(II[size_t(r1) * (gw + 1) + c1] - II[size_t(r0) * (gw + 1) + c1] - II[size_t(r1) * (gw + 1) + c0] +
			              II[size_t(r0) * (gw + 1) + c0]);
		};
		std::vector<int> regTile(nreg, -1);
		std::vector<double> tilePts;
		std::vector<std::array<int, 4>> tileBox;
		for (int seed : roots)
		{
			if (regTile[seed] >= 0)
				continue;
			const int tId = int(tilePts.size());
			tilePts.push_back(0);
			const auto sp = peakXY(seed);
			std::array<int, 4> tb{INT_MAX, INT_MAX, -1, -1};
			std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> fr;
			fr.push({0.0, seed});
			while (!fr.empty())
			{
				int k = fr.top().second;
				fr.pop();
				if (regTile[k] >= 0)
					continue;
				// keep the extended tile (bounding box + overlap) within the point budget
				const auto& rb = regBox[k];
				std::array<int, 4> nbx{std::min(tb[0], rb[0]), std::min(tb[1], rb[1]), std::max(tb[2], rb[2]), std::max(tb[3], rb[3])};
				if (tilePts[tId] > 0 && extPoints(nbx) > double(maxPointsPerTile))
					continue; // left for another tile
				tb = nbx;
				regTile[k] = tId;
				tilePts[tId] += regPts[k];
				for (int nb2 : adj[k])
					if (regTile[nb2] < 0)
					{
						auto q = peakXY(nb2);
						fr.push({std::hypot(q[0] - sp[0], q[1] - sp[1]), nb2});
					}
			}
			tileBox.push_back(tb);
		}
		// small leftover tiles join their smallest neighbouring tile
		int nt = int(tilePts.size());
		{
			std::vector<int> remap(nt);
			for (int t = 0; t < nt; ++t)
				remap[t] = t;
			std::function<int(int)> findT = [&](int a) { return remap[a] == a ? a : remap[a] = findT(remap[a]); };
			bool changed = true;
			while (changed)
			{
				changed = false;
				for (int t = 0; t < nt; ++t)
				{
					if (findT(t) != t || extPoints(tileBox[t]) >= 0.5 * maxPointsPerTile)
						continue;
					int best = -1;
					for (int k : roots)
						if (findT(regTile[k]) == t)
							for (int nb2 : adj[k])
							{
								int t2 = findT(regTile[nb2]);
								if (t2 != t && (best < 0 || tilePts[t2] < tilePts[best]))
									best = t2;
							}
					if (best >= 0)
					{
						const auto& a2 = tileBox[t];
						const auto& b2 = tileBox[best];
						std::array<int, 4> u{std::min(a2[0], b2[0]), std::min(a2[1], b2[1]), std::max(a2[2], b2[2]), std::max(a2[3], b2[3])};
						if (extPoints(u) <= 1.2 * maxPointsPerTile)
						{
							remap[t] = best;
							tilePts[best] += tilePts[t];
							tileBox[best] = u;
							changed = true;
						}
					}
				}
			}
			std::vector<int> dense(nt, -1);
			int m = 0;
			for (int t = 0; t < nt; ++t)
				if (findT(t) == t)
					dense[t] = m++;
			for (int k : roots)
				regTile[k] = dense[findT(regTile[k])];
			nt = m;
		}
		const int ntCrown = nt;
		std::vector<int32_t> label(ncell, -1);
		for (size_t c = 0; c < ncell; ++c)
			if (reg[c] >= 0)
				label[c] = regTile[root[reg[c]]];
		// gaps: nearest tile up to half a tile away (the border then lies in the middle of the gap),
		// larger open areas get tiles of their own
		{
			const int maxD = std::max(4, int(std::min(0.5 * T, 3.0) / g));
			std::vector<int> dist(ncell, -1);
			std::deque<uint32_t> q;
			for (size_t c = 0; c < ncell; ++c)
				if (label[c] >= 0)
				{
					dist[c] = 0;
					q.push_back(uint32_t(c));
				}
			while (!q.empty())
			{
				const uint32_t cur = q.front();
				q.pop_front();
				if (dist[cur] >= maxD)
					continue;
				const int r = int(cur / gw), c = int(cur % gw);
				const int dr4[4] = {-1, 1, 0, 0}, dc4[4] = {0, 0, -1, 1};
				for (int k = 0; k < 4; ++k)
				{
					int rr = r + dr4[k], cc = c + dc4[k];
					if (rr < 0 || cc < 0 || rr >= gh || cc >= gw)
						continue;
					const size_t nc = size_t(rr) * gw + cc;
					if (label[nc] < 0)
					{
						label[nc] = label[cur];
						dist[nc] = dist[cur] + 1;
						q.push_back(uint32_t(nc));
					}
				}
			}
			// open areas: square tiles sized from the density of the open cells
			double os1 = 0, os2 = 0;
			for (size_t c = 0; c < ncell; ++c)
				if (label[c] < 0 && cellPts[c])
				{
					os1 += cellPts[c];
					os2 += double(cellPts[c]) * cellPts[c];
				}
			const double openDens = std::max(1.0, os2 / std::max(1.0, os1)) / (g * g);
			const double To = std::max({4.0, T, std::sqrt(double(maxPointsPerTile) / openDens) - 2 * overlap});
			const int nxo = int(std::ceil(gw * g / To)) + 1, nyo = int(std::ceil(gh * g / To)) + 1;
			// open areas need little context (no tree tops there): small overlap; a block whose
			// extended box would hold too many points is split in four
			const int ovo = int(std::ceil(openOverlap / g));
			auto openExtPoints = [&](int c0, int r0, int c1, int r1) {
				c0 = std::max(0, c0 - ovo);
				r0 = std::max(0, r0 - ovo);
				c1 = std::min(gw, c1 + 1 + ovo);
				r1 = std::min(gh, r1 + 1 + ovo);
				return double(II[size_t(r1) * (gw + 1) + c1] - II[size_t(r0) * (gw + 1) + c1] - II[size_t(r1) * (gw + 1) + c0] +
				              II[size_t(r0) * (gw + 1) + c0]);
			};
			int nOpen = 0;
			std::function<void(int, int, int, int)> openBlock = [&](int c0, int r0, int c1, int r1) {
				bool any = false;
				for (int r = r0; r <= r1 && !any; ++r)
					for (int c = c0; c <= c1; ++c)
					{
						const size_t cell = size_t(r) * gw + c;
						if (label[cell] < 0 && cellPts[cell])
						{
							any = true;
							break;
						}
					}
				if (!any)
					return;
				if (openExtPoints(c0, r0, c1, r1) > double(maxPointsPerTile) && (c1 - c0 + 1) * g > 8 && (r1 - r0 + 1) * g > 8)
				{
					const int cm = (c0 + c1) / 2, rm = (r0 + r1) / 2;
					openBlock(c0, r0, cm, rm);
					openBlock(cm + 1, r0, c1, rm);
					openBlock(c0, rm + 1, cm, r1);
					openBlock(cm + 1, rm + 1, c1, r1);
					return;
				}
				const int id = nt++;
				++nOpen;
				for (int r = r0; r <= r1; ++r)
					for (int c = c0; c <= c1; ++c)
						if (label[size_t(r) * gw + c] < 0)
							label[size_t(r) * gw + c] = id;
			};
			const int cpb = std::max(1, int(To / g));
			for (int bj = 0; bj < nyo; ++bj)
				for (int bi = 0; bi < nxo; ++bi)
				{
					const int c0 = bi * cpb, r0 = bj * cpb;
					if (c0 >= gw || r0 >= gh)
						continue;
					openBlock(c0, r0, std::min(gw - 1, c0 + cpb - 1), std::min(gh - 1, r0 + cpb - 1));
				}
			for (size_t c = 0; c < ncell; ++c)
				if (label[c] < 0)
					label[c] = 0; // cells without points
			if (nOpen)
				log << "Open areas without canopy: " << nOpen << " extra tiles\n";
		}
		log << "Canopy map: " << nreg << " maxima, " << roots.size() << " crowns grouped into " << ntCrown << " tiles (~" << std::setprecision(1)
		    << maxPointsPerTile / 1e6 << " M points incl. overlap " << std::setprecision(2) << overlap
		    << " m), tile borders follow the lowest canopy\n";
		// border lines between tiles (cell edges), for display
		{
			std::vector<std::pair<uint64_t, uint64_t>> segs;
			auto node = [&](int r, int c) { return uint64_t(r) * uint64_t(gw + 1) + uint64_t(c); };
			for (int r = 0; r < gh; ++r)
				for (int c = 0; c < gw; ++c)
				{
					const size_t cell = size_t(r) * gw + c;
					const int32_t l = label[cell];
					// only inside the data footprint
					if (c + 1 < gw && label[cell + 1] != l && (cellPts[cell] || cellPts[cell + 1]))
						segs.push_back({node(r, c + 1), node(r + 1, c + 1)});
					if (r + 1 < gh && label[cell + gw] != l && (cellPts[cell] || cellPts[cell + gw]))
						segs.push_back({node(r + 1, c), node(r + 1, c + 1)});
				}
			std::unordered_map<uint64_t, std::vector<size_t>> at;
			for (size_t k = 0; k < segs.size(); ++k)
			{
				at[segs[k].first].push_back(k);
				at[segs[k].second].push_back(k);
			}
			std::vector<char> used(segs.size(), 0);
			auto vtx = [&](uint64_t nd) {
				int r = int(nd / uint64_t(gw + 1)), c = int(nd % uint64_t(gw + 1));
				return std::array<double, 3>{x0 + c * g, y0 + r * g, groundAt(std::min(gh - 1, r), std::min(gw - 1, c))};
			};
			auto walk = [&](size_t k0, uint64_t from) {
				std::vector<std::array<double, 3>> pl{vtx(from)};
				uint64_t cur = from;
				size_t k = k0;
				for (;;)
				{
					used[k] = 1;
					cur = segs[k].first == cur ? segs[k].second : segs[k].first;
					auto v = vtx(cur);
					if (pl.size() >= 2)
					{
						auto& p0 = pl[pl.size() - 2];
						auto& p1 = pl.back();
						if (std::abs((p1[0] - p0[0]) * (v[1] - p0[1]) - (p1[1] - p0[1]) * (v[0] - p0[0])) < 1e-9)
							pl.pop_back(); // collinear
					}
					pl.push_back(v);
					auto& lst = at[cur];
					if (lst.size() != 2) // end or junction
						break;
					size_t nk = lst[0] == k ? lst[1] : lst[0];
					if (used[nk])
						break;
					k = nk;
				}
				// smooth the staircase of grid edges (Douglas-Peucker)
				std::vector<char> keepV(pl.size(), 0);
				keepV.front() = keepV.back() = 1;
				std::function<void(size_t, size_t)> dp = [&](size_t a, size_t b) {
					if (b <= a + 1)
						return;
					const double dx = pl[b][0] - pl[a][0], dy = pl[b][1] - pl[a][1], L = std::hypot(dx, dy);
					double best = -1;
					size_t bi = a;
					for (size_t i = a + 1; i < b; ++i)
					{
						double d = L > 1e-9 ? std::abs(dx * (pl[i][1] - pl[a][1]) - dy * (pl[i][0] - pl[a][0])) / L
						                    : std::hypot(pl[i][0] - pl[a][0], pl[i][1] - pl[a][1]);
						if (d > best)
						{
							best = d;
							bi = i;
						}
					}
					if (best > 0.75 * g)
					{
						keepV[bi] = 1;
						dp(a, bi);
						dp(bi, b);
					}
				};
				dp(0, pl.size() - 1);
				std::vector<std::array<double, 3>> out;
				for (size_t i = 0; i < pl.size(); ++i)
					if (keepV[i])
						out.push_back(pl[i]);
				res.tileSeams.push_back(std::move(out));
			};
			for (auto& kv : at)
				if (kv.second.size() != 2)
					for (size_t k : kv.second)
						if (!used[k])
							walk(k, kv.first);
			for (size_t k = 0; k < segs.size(); ++k)
				if (!used[k])
					walk(k, segs[k].first);
		}
		std::vector<float>().swap(chm);
		auto coreOf = [&](double x, double y) {
			int c = std::min(gw - 1, std::max(0, int((x - x0) / g))), r = std::min(gh - 1, std::max(0, int((y - y0) / g)));
			return int(label[size_t(r) * gw + c]);
		};
		std::vector<uint32_t> coreCount(nt, 0);
		for (size_t i = 0; i < n; ++i)
			coreCount[coreOf(P[i][0], P[i][1])]++;

		std::vector<uint32_t> start(nRect + 1, 0);
		for (size_t i = 0; i < n; ++i)
			start[rectOf(P[i]) + 1]++;
		for (int t = 0; t < nRect; ++t)
			start[t + 1] += start[t];
		std::vector<uint32_t> order(n);
		{
			std::vector<uint32_t> fill(start.begin(), start.end() - 1);
			for (size_t i = 0; i < n; ++i)
				order[fill[rectOf(P[i])]++] = uint32_t(i);
		}

		res.treeId.assign(n, 0);
		res.cls.assign(n, CLS_UNCLASSIFIED);
		res.hag.assign(n, 0.f);
		bool anyWall = false;
		std::vector<uint8_t> clsTree(n, 0);
		std::vector<int32_t> owner(n, -1); // tile that assigned the tree id
		int32_t nextId = 0;
		// bounding box of every tile core (crowns may reach over the straight tile border)
		std::vector<std::array<double, 4>> coreBox(nt, {1e300, 1e300, -1e300, -1e300});
		for (int r = 0; r < gh; ++r)
			for (int c = 0; c < gw; ++c)
			{
				if (!cellPts[size_t(r) * gw + c])
					continue;
				auto& bx = coreBox[label[size_t(r) * gw + c]];
				bx[0] = std::min(bx[0], x0 + c * g);
				bx[1] = std::min(bx[1], y0 + r * g);
				bx[2] = std::max(bx[2], x0 + (c + 1) * g);
				bx[3] = std::max(bx[3], y0 + (r + 1) * g);
			}

		for (int tile = 0; tile < nt; ++tile)
			{
				if (coreCount[tile] == 0)
					continue; // empty core
				const auto& bx = coreBox[tile];
				const double ov = tile >= ntCrown ? openOverlap : overlap;
				const double ex0 = bx[0] - ov, ey0 = bx[1] - ov, ex1 = bx[2] + ov, ey1 = bx[3] + ov;
				// gather points of the extended tile from the rectangular tiles it touches
				std::vector<uint32_t> idx;
				const int i0 = std::max(0, int((ex0 - x0) / T)), i1 = std::min(nx - 1, int((ex1 - x0) / T));
				const int j0 = std::max(0, int((ey0 - y0) / T)), j1 = std::min(ny - 1, int((ey1 - y0) / T));
				for (int jj = j0; jj <= j1; ++jj)
					for (int ii = i0; ii <= i1; ++ii)
					{
						int t2 = jj * nx + ii;
						for (uint32_t k = start[t2]; k < start[t2 + 1]; ++k)
						{
							const Vec3& q = P[order[k]];
							if (q[0] >= ex0 && q[0] <= ex1 && q[1] >= ey0 && q[1] <= ey1)
								idx.push_back(order[k]);
						}
					}
				std::vector<float> sub(idx.size() * 3);
				for (size_t k = 0; k < idx.size(); ++k)
					for (int d = 0; d < 3; ++d)
						sub[3 * k + d] = P[idx[k]][d];
				std::vector<double> gsub;
				ExternalGround eg;
				if (ground && ground->n)
				{
					for (size_t g = 0; g < ground->n; ++g)
					{
						double gx = ground->xyz[3 * g], gy = ground->xyz[3 * g + 1];
						if (gx >= ex0 - 5 && gx <= ex1 + 5 && gy >= ey0 - 5 && gy <= ey1 + 5)
							for (int d = 0; d < 3; ++d)
								gsub.push_back(ground->xyz[3 * g + d]);
					}
					eg.xyz = gsub.data();
					eg.n = gsub.size() / 3;
					eg.alignHeight = ground->alignHeight;
				}
				const int done = tile;
				std::vector<float> subI;
				if (intensity)
				{
					subI.resize(idx.size());
					for (size_t k = 0; k < idx.size(); ++k)
						subI[k] = intensity[idx[k]];
				}
				Params tp = p;
				std::vector<uint8_t> subSkip;
				if (p.skip)
				{
					subSkip.resize(idx.size());
					for (size_t k = 0; k < idx.size(); ++k)
						subSkip[k] = p.skip[idx[k]];
					tp.skip = subSkip.data();
				}
				Result r = segment(
				    sub.data(), idx.size(), tp,
				    [&](int pct, const std::string& msg) {
					    progress(int((done + pct / 100.0) * 100.0 / nt), "Tile " + std::to_string(done + 1) + "/" + std::to_string(nt) + ": " + msg);
					    return true;
				    },
				    eg.n ? &eg : nullptr, intensity ? subI.data() : nullptr);
				std::vector<float>().swap(sub);
				std::vector<float>().swap(subI);
				if (r.cancelled)
					throw Cancelled{};
				// trees whose stem base lies in the core of this tile
				std::unordered_map<int32_t, int32_t> keep;
				for (const TreeInfo& t : r.trees)
					if (coreOf(t.x, t.y) == tile)
					{
						TreeInfo ti2 = t;
						ti2.id = ++nextId;
						keep[t.id] = ti2.id;
						res.trees.push_back(ti2);
					}
				for (size_t k = 0; k < idx.size(); ++k)
				{
					const uint32_t i = idx[k];
					const Vec3& q = P[i];
					const bool inCore = coreOf(q[0], q[1]) == tile;
					if (inCore)
					{
						res.cls[i] = r.cls[k];
						res.hag[i] = r.hag[k];
						if (!r.wall.empty() && r.wall[k])
						{
							if (!anyWall)
								res.wall.assign(n, 0);
							anyWall = true;
							res.wall[i] = 1;
						}
					}
					if (r.treeId[k] > 0)
					{
						auto it = keep.find(r.treeId[k]);
						if (it != keep.end() && (res.treeId[i] == 0 || inCore))
						{
							res.treeId[i] = it->second;
							clsTree[i] = r.cls[k];
							owner[i] = tile;
						}
					}
				}
				log << "Tile " << (tile + 1) << "/" << nt << ": " << idx.size() << " points, " << keep.size() << " trees"
				    << (idx.size() > 1.5 * maxPointsPerTile ? " (more than the tile limit: large continuous canopy)" : "") << "\n";
			}
		// final classes: tree points take the class from the tile that owns the tree
		for (size_t i = 0; i < n; ++i)
		{
			if (anyWall && res.wall[i])
			{
				res.treeId[i] = 0;
				res.cls[i] = CLS_UNCLASSIFIED;
			}
			else if (res.treeId[i] > 0)
				res.cls[i] = clsTree[i];
			else if (res.cls[i] == CLS_STEM || res.cls[i] == CLS_CROWN)
				res.cls[i] = CLS_UNCLASSIFIED; // tree whose base lies in another tile but which that tile did not claim
		}
		// point counts
		std::vector<size_t> cnt(nextId + 1, 0);
		for (size_t i = 0; i < n; ++i)
			cnt[res.treeId[i]]++;
		for (auto& t : res.trees)
			t.pointCount = cnt[t.id];
		size_t withStem = 0;
		for (auto& t : res.trees)
			withStem += t.stemDetected;
		log << "Trees: " << res.trees.size() << " (with detected stem: " << withStem << ")\n";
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

std::string qcCodes(uint32_t f)
{
	static const std::pair<uint32_t, const char*> names[] = {{QC_WIDE_CROWN, "SIROKA_KORUNA"}, {QC_MULTI_TOP, "VIAC_VRCHOLOV"},
	                                                         {QC_NO_STEM, "BEZ_KMENA"},        {QC_DBH_HEIGHT, "DBH_VYSKA"},
	                                                         {QC_LEAN, "NAKLON"},              {QC_EDGE, "OKRAJ"},
	                                                         {QC_FRAGMENT, "FRAGMENT"}};
	std::string r;
	for (auto& n : names)
		if (f & n.first)
		{
			if (!r.empty())
				r += ",";
			r += n.second;
		}
	return r;
}

int qcSeverity(uint32_t f)
{
	int s = 0;
	if (f & QC_MULTI_TOP)
		s += 40;
	if (f & QC_WIDE_CROWN)
		s += 30;
	if (f & QC_FRAGMENT)
		s += 20;
	if (f & QC_DBH_HEIGHT)
		s += 15;
	if (f & QC_NO_STEM)
		s += 10;
	if (f & QC_LEAN)
		s += 10;
	if (f & QC_EDGE)
		s += 3;
	return s;
}

std::string treesToCSV(const std::vector<TreeInfo>& trees, char sep)
{
	std::ostringstream o;
	o << "TreeID" << sep << "X" << sep << "Y" << sep << "Z" << sep << "Height_m" << sep << "DBH_cm" << sep << "DBH_RMSE_cm" << sep
	  << "CrownArea_m2" << sep << "Points" << sep << "StemDetected" << sep << "Type" << sep << "CrownBase_m" << sep << "Volume_m3" << sep << "QC\n";
	for (auto& t : trees)
	{
		o << t.id << sep << std::fixed << std::setprecision(3) << t.x << sep << t.y << sep << t.z << sep << std::setprecision(2) << t.height
		  << sep;
		if (t.dbh > 0)
			o << std::setprecision(1) << t.dbh * 100 << sep << t.dbhRmse * 100;
		else
			o << sep;
		o << sep << std::setprecision(2) << t.crownArea << sep << t.pointCount << sep << (t.stemDetected ? 1 : 0) << sep
		  << (t.type == 1 ? "IHL" : (t.type == 2 ? "LIST" : "")) << sep;
		if (t.crownBaseHeight >= 0)
			o << std::setprecision(1) << t.crownBaseHeight;
		o << sep;
		if (t.volume > 0)
			o << std::setprecision(3) << t.volume;
		o << sep << qcCodes(t.qc) << "\n";
	}
	return o.str();
}

} // namespace treeseg
