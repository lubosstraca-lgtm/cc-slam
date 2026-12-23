#include "TerrainLayers.h"

#include "SymEigen3.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <sstream>
#include <thread>

namespace terrainlayers
{
namespace
{

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr uint32_t kNone = 0xFFFFFFFFu;
constexpr int kFar = 1 << 28;

//! dynamic parallel loop: f(begin, end) on small pieces
template <class F>
void parallelFor(size_t n, int threads, F&& f, size_t grain = 1024)
{
	const size_t nt = std::min<size_t>(size_t(threads), std::max<size_t>(1, n / grain));
	if (nt <= 1)
	{
		f(size_t(0), n);
		return;
	}
	std::atomic<size_t> next{0};
	const size_t chunk = std::max<size_t>(grain / 4 + 1, n / (nt * 16));
	std::vector<std::thread> pool;
	for (size_t t = 0; t < nt; ++t)
		pool.emplace_back([&]() {
			for (;;)
			{
				const size_t a = next.fetch_add(chunk);
				if (a >= n)
					break;
				f(a, std::min(n, a + chunk));
			}
		});
	for (auto& th : pool)
		th.join();
}

int bitCount(uint32_t v)
{
	int c = 0;
	for (; v; v &= v - 1)
		++c;
	return c;
}

//! rank of the "lowest" of m sub-cells: the lowest one is skipped when there are enough of them
size_t lowRank(size_t m)
{
	return m < 3 ? 0 : std::max<size_t>(1, size_t(0.15 * double(m - 1) + 0.5));
}

//! solves the n x n system in A (n rows of n + 1 values), the result ends in the last column
bool solve(double* A, int n)
{
	const int w = n + 1;
	for (int c = 0; c < n; ++c)
	{
		int piv = c;
		for (int r = c + 1; r < n; ++r)
			if (std::fabs(A[r * w + c]) > std::fabs(A[piv * w + c]))
				piv = r;
		if (std::fabs(A[piv * w + c]) < 1e-9)
			return false;
		if (piv != c)
			for (int q = 0; q <= n; ++q)
				std::swap(A[c * w + q], A[piv * w + q]);
		for (int r = 0; r < n; ++r)
			if (r != c)
			{
				const double f = A[r * w + c] / A[c * w + c];
				if (f != 0)
					for (int q = c; q <= n; ++q)
						A[r * w + q] -= f * A[c * w + q];
			}
	}
	for (int r = 0; r < n; ++r)
		A[r * w + n] /= A[r * w + r];
	return true;
}

//! open addressing hash 64-bit key -> index
struct Hash
{
	std::vector<uint64_t> keys;
	std::vector<int> values;
	uint64_t mask = 0;
	static constexpr uint64_t kEmpty = ~uint64_t(0);

	void init(size_t n)
	{
		size_t c = 16;
		while (c < n * 2)
			c <<= 1;
		keys.assign(c, kEmpty);
		values.assign(c, -1);
		mask = c - 1;
	}
	static uint64_t mix(uint64_t x)
	{
		x ^= x >> 31;
		x *= 0x9E3779B97F4A7C15ull;
		return x ^ (x >> 29);
	}
	int find(uint64_t key) const
	{
		for (uint64_t i = mix(key) & mask;; i = (i + 1) & mask)
		{
			if (keys[i] == key)
				return values[i];
			if (keys[i] == kEmpty)
				return -1;
		}
	}
	void put(uint64_t key, int value)
	{
		for (uint64_t i = mix(key) & mask;; i = (i + 1) & mask)
			if (keys[i] == kEmpty)
			{
				keys[i] = key;
				values[i] = value;
				return;
			}
	}
};

struct UnionFind
{
	std::vector<int> parent;
	explicit UnionFind(size_t n)
	    : parent(n)
	{
		std::iota(parent.begin(), parent.end(), 0);
	}
	int root(int a)
	{
		while (parent[size_t(a)] != a)
			a = parent[size_t(a)] = parent[size_t(parent[size_t(a)])];
		return a;
	}
	void join(int a, int b)
	{
		a = root(a);
		b = root(b);
		if (a != b)
			parent[size_t(std::max(a, b))] = std::min(a, b);
	}
};

enum VoxelKind : uint8_t
{
	V_ROUGH = 0, //!< not flat (vegetation, edges)
	V_PLANE = 1, //!< part of a flat surface that can be walked on
	V_WALL = 2   //!< part of a steep flat surface
};

//! small voxel (1/4 of the cell): mean of its points
struct Voxel
{
	float x, y, z;
	uint32_t point;  //!< one of its points (GPS time)
	uint8_t sub;     //!< which of the 4 x 4 sub-cells
	uint8_t kind;    //!< VoxelKind
	int8_t view;     //!< +1 seen from above, -1 from below, 0 unknown
	float gx, gy;    //!< slope of the plane
};

//! moments of the small voxels in a plane voxel (1/2 of the cell), relative to its centre
struct Moments
{
	double n = 0, s[3] = {0, 0, 0}, c[6] = {0, 0, 0, 0, 0, 0};
};
struct PlaneVoxel
{
	uint64_t key;
	Moments m;
	float normal[3] = {0, 0, 0};
	uint8_t kind = V_ROUGH;
};

//! one horizontal surface in one cell
struct Layer
{
	int cell = 0;
	float z = 0, gx = 0, gy = 0;    //!< plane through the centre of the cell
	float rough = 0;                //!< (m) scatter around the plane
	float bottom = 0, top = 0;      //!< height range of a soft layer
	float support = 0;              //!< 0..1: how completely the 3 x 3 cells around continue it
	float fit = 0;                  //!< (m) scatter of the layer in the 5 x 5 cells around
	int segment = -1;
	uint8_t coverage = 0;           //!< sub-cells with points (0..16)
	bool flat = false;              //!< from flat voxels (false: bottom of a rough cluster)
	bool wall = false;              //!< at the foot or on top of a wall in the cell: slope not reliable
	bool sparse = false;            //!< likely a reflection, never decides
	bool firm = false;              //!< hard ground (road, floor, mown lawn)
	bool walked = false;            //!< right under the trajectory
	bool terrain = false;
	bool refused = false;           //!< top of a small shrub, never terrain
};

//! smooth connected surface
struct Segment
{
	std::vector<int> layers;
	int firm = 0, walked = 0;
	bool terrain = false;
	size_t size() const { return layers.size(); }
};

uint64_t voxelKey(int x, int y, int z)
{
	return (uint64_t(uint32_t(x)) << 42) | (uint64_t(uint32_t(y)) << 21) | uint64_t(uint32_t(z));
}

class Engine
{
public:
	Engine(const float* xyz_, size_t n_, const Params& p_, const groundcore::External* ext, const groundcore::Progress& progress)
	    : xyz(xyz_)
	    , n(n_)
	    , p(p_)
	    , external(ext)
	    , report(progress)
	{
	}
	groundcore::Result run();

private:
	const float* xyz;
	size_t n;
	const Params& p;
	const groundcore::External* external;
	const groundcore::Progress& report;
	groundcore::Result R;
	std::ostringstream log;

	int threads = 1;
	double h = 0.2;   //!< cell
	double hv = 0.05; //!< small voxel
	double hp = 0.1;  //!< plane voxel
	float mn[3] = {0, 0, 0};
	int nx = 0, ny = 0;
	size_t cells = 0;
	float wallNz = 0.5f;

	std::vector<uint32_t> pointStart, pointOrder; //!< points by cell
	std::vector<uint32_t> voxelStart;             //!< voxels by cell
	std::vector<Voxel> voxels;
	std::vector<PlaneVoxel> planes;
	Hash planeIndex;
	std::vector<uint32_t> layerStart; //!< layers by cell, from the lowest
	std::vector<Layer> layers;
	std::vector<Segment> segments;
	std::vector<int> terrain;         //!< layer that is the terrain of the cell (the lowest one), -1 = none
	std::vector<float> model;
	std::vector<int> distance;        //!< (cells) to measured terrain
	std::vector<int> source;          //!< layer the model of an empty cell comes from
	std::vector<uint8_t> fromExternal;

	size_t nSparse = 0, nAccepted = 0, nSoft = 0, nTufts = 0, nConfirmed = 0;

	void makeGrid();
	void makeVoxels();
	void fitPlanes();
	void makeLayers();
	void layersOfCell(int x, int y, std::vector<const Voxel*>& flat, std::vector<const Voxel*>& all, std::vector<Layer>& out) const;
	void describeLayers();
	void findSparse();
	void makeSegments();
	void chooseSegments();
	bool acceptSegment(int index, int pass, bool& undecided) const;
	void filterSoft();
	void dropTufts();
	void levelPatches();
	void keepMounds(std::vector<uint8_t>& kill) const;
	void cleanUp();
	void fillModel();
	void confirmAndRefine();
	void useExternal();
	void classifyPoints();

	long cellOf(double x, double y) const
	{
		const double a = (x - mn[0]) / h, b = (y - mn[1]) / h;
		if (!(a >= 0 && b >= 0 && a < nx && b < ny))
			return -1;
		return long(int(b)) * nx + int(a);
	}
	double centreX(int cell) const { return mn[0] + (cell % nx + 0.5) * h; }
	double centreY(int cell) const { return mn[1] + (cell / nx + 0.5) * h; }
	bool excluded(size_t i) const { return p.exclude && p.exclude[i]; }
	int voxelLevel(float z) const { return int((z - mn[2]) / hv); }
	double area(const Segment& s) const { return double(s.size()) * h * h; }

	//! f(cell, dx, dy) for the cells within r (including the cell itself)
	template <class F>
	void around(int cell, int r, F&& f) const
	{
		const int x = cell % nx, y = cell / nx;
		for (int j = std::max(0, y - r); j <= std::min(ny - 1, y + r); ++j)
			for (int i = std::max(0, x - r); i <= std::min(nx - 1, x + r); ++i)
				f(j * nx + i, i - x, j - y);
	}
	//! layer of the cell closest to height z, -1 = none
	int nearestLayer(int cell, float z) const
	{
		int best = -1;
		float bd = 1e9f;
		for (uint32_t k = layerStart[size_t(cell)]; k < layerStart[size_t(cell) + 1]; ++k)
		{
			const float d = std::fabs(layers[k].z - z);
			if (d < bd)
			{
				bd = d;
				best = int(k);
			}
		}
		return best;
	}
	//! (m) deviation of layer b (dx, dy cells away) from the smooth continuation of a
	double gap(const Layer& a, const Layer& b, int dx, int dy) const
	{
		return std::fabs(b.z - a.z - 0.5 * ((a.gx + b.gx) * dx + (a.gy + b.gy) * dy) * h);
	}
	int8_t viewSide(const Voxel& v, const float* normal) const;
};

void Engine::makeGrid()
{
	for (int d = 0; d < 3; ++d)
		mn[d] = 1e30f;
	float mx[3] = {-1e30f, -1e30f, -1e30f};
	for (size_t i = 0; i < n; ++i)
	{
		if (excluded(i))
		{
			++R.excludedCount;
			continue;
		}
		for (int d = 0; d < 3; ++d)
		{
			mn[d] = std::min(mn[d], xyz[3 * i + d]);
			mx[d] = std::max(mx[d], xyz[3 * i + d]);
		}
	}
	if (R.excludedCount == n)
		return;
	h = std::max(0.05, p.cell);
	while (((mx[0] - mn[0]) / h + 1) * ((mx[1] - mn[1]) / h + 1) > 40e6)
		h *= 1.5;
	if (h > p.cell * 1.01)
		log << "Terrain grid enlarged to " << h << " m (large extent)\n";
	hv = h / 4;
	hp = h / 2;
	nx = int((mx[0] - mn[0]) / h) + 1;
	ny = int((mx[1] - mn[1]) / h) + 1;
	cells = size_t(nx) * size_t(ny);

	std::vector<uint32_t> cellId(n);
	parallelFor(n, threads, [&](size_t a, size_t b) {
		for (size_t i = a; i < b; ++i)
		{
			const long c = excluded(i) ? -1 : cellOf(xyz[3 * i], xyz[3 * i + 1]);
			cellId[i] = c < 0 ? kNone : uint32_t(c);
		}
	});
	pointStart.assign(cells + 1, 0);
	for (size_t i = 0; i < n; ++i)
		if (cellId[i] != kNone)
			++pointStart[cellId[i] + 1];
	for (size_t c = 0; c < cells; ++c)
		pointStart[c + 1] += pointStart[c];
	std::vector<uint32_t> next(pointStart.begin(), pointStart.end() - 1);
	pointOrder.resize(pointStart[cells]);
	for (size_t i = 0; i < n; ++i)
		if (cellId[i] != kNone)
			pointOrder[next[cellId[i]]++] = uint32_t(i);
}

//! small voxels of every cell and the moments of the plane voxels. Every small voxel counts once, so
//! the density of the scan (distance, number of passes) does not matter
void Engine::makeVoxels()
{
	std::vector<std::vector<Voxel>> rowVoxels(static_cast<size_t>(ny));
	std::vector<std::vector<PlaneVoxel>> rowPlanes(static_cast<size_t>(ny));
	voxelStart.assign(cells + 1, 0);
	parallelFor(
	    size_t(ny), threads,
	    [&](size_t y0, size_t y1) {
		    std::vector<std::pair<uint32_t, uint32_t>> order; // (level * 16 + sub-cell, point)
		    for (size_t y = y0; y < y1; ++y)
		    {
			    std::vector<Voxel>& V = rowVoxels[y];
			    std::vector<PlaneVoxel>& M = rowPlanes[y];
			    for (int x = 0; x < nx; ++x)
			    {
				    const size_t c = y * size_t(nx) + size_t(x);
				    const size_t v0 = V.size(), m0 = M.size();
				    order.clear();
				    for (uint32_t q = pointStart[c]; q < pointStart[c + 1]; ++q)
				    {
					    const float* P = &xyz[3 * size_t(pointOrder[q])];
					    const int sx = std::min(3, std::max(0, int((P[0] - mn[0] - x * h) / hv)));
					    const int sy = std::min(3, std::max(0, int((P[1] - mn[1] - double(y) * h) / hv)));
					    order.push_back({uint32_t(voxelLevel(P[2])) * 16u + uint32_t(sy * 4 + sx), pointOrder[q]});
				    }
				    std::sort(order.begin(), order.end());
				    for (size_t a = 0; a < order.size();)
				    {
					    const uint32_t id = order[a].first;
					    const int sub = int(id % 16), level = int(id / 16);
					    const int px = 2 * x + (sub % 4) / 2, py = int(2 * y) + (sub / 4) / 2, pz = level / 2;
					    size_t b = a;
					    double s[3] = {0, 0, 0};
					    for (; b < order.size() && order[b].first == id; ++b)
						    for (int d = 0; d < 3; ++d)
							    s[d] += xyz[3 * size_t(order[b].second) + size_t(d)];
					    const double w = double(b - a);

					    const uint64_t key = voxelKey(px, py, pz);
					    size_t mi = m0;
					    while (mi < M.size() && M[mi].key != key)
						    ++mi;
					    if (mi == M.size())
					    {
						    M.emplace_back();
						    M.back().key = key;
					    }
					    Moments& m = M[mi].m;
					    const double d[3] = {s[0] / w - (mn[0] + (px + 0.5) * hp), s[1] / w - (mn[1] + (py + 0.5) * hp),
					                         s[2] / w - (mn[2] + (pz + 0.5) * hp)};
					    m.n += 1;
					    for (int r = 0, q = 0; r < 3; ++r)
					    {
						    m.s[r] += d[r];
						    for (int t = r; t < 3; ++t)
							    m.c[q++] += d[r] * d[t];
					    }
					    V.push_back({float(s[0] / w), float(s[1] / w), float(s[2] / w), order[a].second, uint8_t(sub), V_ROUGH, 0, 0.f, 0.f});
					    a = b;
				    }
				    voxelStart[c + 1] = uint32_t(V.size() - v0);
			    }
		    }
	    },
	    1);
	for (size_t c = 0; c < cells; ++c)
		voxelStart[c + 1] += voxelStart[c];
	voxels.reserve(voxelStart[cells]);
	for (auto& r : rowVoxels)
	{
		voxels.insert(voxels.end(), r.begin(), r.end());
		std::vector<Voxel>().swap(r);
	}
	for (auto& r : rowPlanes)
	{
		planes.insert(planes.end(), r.begin(), r.end());
		std::vector<PlaneVoxel>().swap(r);
	}
	planeIndex.init(planes.size());
	for (size_t i = 0; i < planes.size(); ++i)
		planeIndex.put(planes[i].key, int(i));
}

//! from which side the scanner looked at a plane: ceilings and undersides are seen from below
int8_t Engine::viewSide(const Voxel& v, const float* normal) const
{
	const std::vector<double>& T = *p.trajectoryTime;
	const double t = p.time(v.point);
	if (!(t >= T.front() && t <= T.back()))
		return 0;
	size_t i = size_t(std::upper_bound(T.begin(), T.end(), t) - T.begin());
	i = std::min(T.size() - 1, std::max<size_t>(1, i));
	const double u = (t - T[i - 1]) / std::max(1e-12, T[i] - T[i - 1]);
	const auto &a = (*p.trajectory)[i - 1], &b = (*p.trajectory)[i];
	const double q[3] = {v.x, v.y, v.z};
	double dot = 0, len = 0;
	for (size_t r = 0; r < 3; ++r)
	{
		const double e = a[r] + u * (b[r] - a[r]) - q[r];
		dot += e * double(normal[r]);
		len += e * e;
	}
	if (normal[2] < 0)
		dot = -dot;
	dot /= std::sqrt(len) + 1e-9;
	return dot > 0.02 ? 1 : (dot < -0.02 ? -1 : 0);
}

//! plane through the 3 x 3 x 3 plane voxels around every one, then the kind of the small voxels
void Engine::fitPlanes()
{
	bool hasView = p.time && p.trajectoryTime && p.trajectory && p.trajectoryTime->size() == p.trajectory->size() && p.trajectoryTime->size() > 1;
	if (hasView)
	{
		// merged scans whose clocks overlap: the positions jump between the scans, the time says nothing
		const auto& T = *p.trajectory;
		size_t jumps = 0;
		for (size_t i = 1; i < T.size(); ++i)
			jumps += std::hypot(T[i][0] - T[i - 1][0], T[i][1] - T[i - 1][1], T[i][2] - T[i - 1][2]) > 5.0;
		if (double(jumps) > std::max(2.0, 0.02 * double(T.size())))
		{
			hasView = false;
			log << "Trajectory: " << jumps << " jumps over 5 m (merged scans?) - the viewing direction is not used\n";
		}
	}
	parallelFor(planes.size(), threads, [&](size_t a, size_t b) {
		for (size_t i = a; i < b; ++i)
		{
			PlaneVoxel& P = planes[i];
			const int gx = int(P.key >> 42), gy = int((P.key >> 21) & 0x1FFFFF), gz = int(P.key & 0x1FFFFF);
			Moments s;
			for (int dx = -1; dx <= 1; ++dx)
				for (int dy = -1; dy <= 1; ++dy)
					for (int dz = -1; dz <= 1; ++dz)
					{
						if (gx + dx < 0 || gy + dy < 0 || gz + dz < 0)
							continue;
						const int j = planeIndex.find(voxelKey(gx + dx, gy + dy, gz + dz));
						if (j < 0)
							continue;
						const Moments& m = planes[size_t(j)].m;
						const double o[3] = {dx * hp, dy * hp, dz * hp};
						for (int r = 0, q = 0; r < 3; ++r)
							for (int t = r; t < 3; ++t, ++q)
								s.c[q] += m.c[q] + o[r] * m.s[t] + o[t] * m.s[r] + m.n * o[r] * o[t];
						for (int r = 0; r < 3; ++r)
							s.s[r] += m.s[r] + m.n * o[r];
						s.n += m.n;
					}
			if (s.n < 6)
				continue;
			double C[3][3], mu[3], w[3], E[3][3];
			for (int r = 0; r < 3; ++r)
				mu[r] = s.s[r] / s.n;
			for (int r = 0, q = 0; r < 3; ++r)
				for (int t = r; t < 3; ++t, ++q)
					C[r][t] = C[t][r] = s.c[q] / s.n - mu[r] * mu[t];
			slamnrm::eigenSym3(C, w, E);
			const float sigma = float(std::sqrt(std::max(0.0, w[0])));
			for (int r = 0; r < 3; ++r)
				P.normal[r] = float(E[r][0]);
			if (sigma < 0.12 * h && w[0] < 0.12 * w[1])
				P.kind = std::fabs(P.normal[2]) < wallNz ? V_WALL : V_PLANE;
		}
	});
	parallelFor(cells, threads, [&](size_t a, size_t b) {
		for (size_t c = a; c < b; ++c)
		{
			const int x = int(c % size_t(nx)), y = int(c / size_t(nx));
			for (uint32_t k = voxelStart[c]; k < voxelStart[c + 1]; ++k)
			{
				Voxel& v = voxels[k];
				const int j = planeIndex.find(voxelKey(2 * x + (v.sub % 4) / 2, 2 * y + (v.sub / 4) / 2, voxelLevel(v.z) / 2));
				if (j < 0)
					continue;
				const PlaneVoxel& P = planes[size_t(j)];
				v.kind = P.kind;
				if (P.kind == V_PLANE)
				{
					v.view = hasView ? viewSide(v, P.normal) : int8_t(0);
					v.gx = -P.normal[0] / P.normal[2];
					v.gy = -P.normal[1] / P.normal[2];
				}
			}
		}
	});
}

//! layers of one cell: flat ones (groups of flat voxels) and the bottoms of rough clusters
void Engine::layersOfCell(int x, int y, std::vector<const Voxel*>& flat, std::vector<const Voxel*>& all, std::vector<Layer>& out) const
{
	const size_t c = size_t(y) * size_t(nx) + size_t(x);
	const size_t o0 = out.size();
	const double cx = mn[0] + (x + 0.5) * h, cy = mn[1] + (double(y) + 0.5) * h;
	flat.clear();
	all.clear();
	for (uint32_t k = voxelStart[c]; k < voxelStart[c + 1]; ++k)
	{
		if (voxels[k].kind == V_WALL)
			continue;
		all.push_back(&voxels[k]);
		if (voxels[k].kind == V_PLANE)
			flat.push_back(&voxels[k]);
	}
	const auto lower = [](const Voxel* a, const Voxel* b) { return a->z < b->z; };
	std::sort(flat.begin(), flat.end(), lower);
	std::sort(all.begin(), all.end(), lower);

	// ---- flat layers; those seen mostly from below (ceilings) are left out
	std::vector<double> res;
	for (size_t a = 0; a < flat.size();)
	{
		size_t b = a + 1;
		while (b < flat.size() && flat[b]->z - flat[b - 1]->z < 0.09f)
			++b;
		const double m = double(b - a);
		double gx = 0, gy = 0;
		uint32_t bits = 0;
		int seen = 0;
		for (size_t i = a; i < b; ++i)
		{
			gx += flat[i]->gx;
			gy += flat[i]->gy;
			bits |= 1u << flat[i]->sub;
			seen += flat[i]->view;
		}
		gx /= m;
		gy /= m;
		res.clear();
		double mean = 0, e = 0;
		for (size_t i = a; i < b; ++i)
		{
			res.push_back(flat[i]->z - gx * (flat[i]->x - cx) - gy * (flat[i]->y - cy));
			mean += res.back();
		}
		mean /= m;
		for (double q : res)
			e += (q - mean) * (q - mean);
		Layer L;
		L.cell = int(c);
		L.flat = true;
		L.z = float(mean);
		L.gx = float(gx);
		L.gy = float(gy);
		L.rough = float(std::sqrt(e / m));
		L.coverage = uint8_t(bitCount(bits));
		if (L.coverage >= 2 && !(seen < 0 && -seen > 0.4 * m))
			out.push_back(L);
		a = b;
	}

	// ---- a wall in the cell: the lowest tall run of voxels without a gap. Flat bits on a rough wall are
	// no layers; at its foot and top the slope of the layer is not reliable
	float wallLo = 1e9f, wallHi = -1e9f;
	{
		std::vector<int> level;
		for (uint32_t k = voxelStart[c]; k < voxelStart[c + 1]; ++k)
			level.push_back(voxelLevel(voxels[k].z));
		std::sort(level.begin(), level.end());
		level.erase(std::unique(level.begin(), level.end()), level.end());
		for (size_t i = 0; i < level.size();)
		{
			size_t j = i + 1;
			while (j < level.size() && level[j] - level[j - 1] <= 2)
				++j;
			if (double(level[j - 1] - level[i] + 1) * hv >= 0.5 + h)
			{
				wallLo = float(mn[2] + level[i] * hv);
				wallHi = float(mn[2] + (level[j - 1] + 1) * hv);
				break;
			}
			i = j;
		}
	}
	const bool hasWall = wallHi > wallLo;
	if (hasWall)
	{
		size_t w = o0;
		for (size_t i = o0; i < out.size(); ++i)
			if (!(out[i].z > wallLo + 0.12f && out[i].z < wallHi - 0.15f))
				out[w++] = out[i];
		out.resize(w);
		for (size_t i = o0; i < out.size(); ++i)
			if (out[i].z < wallHi - 0.15f)
			{
				out[i].wall = true;
				out[i].gx = out[i].gy = 0;
			}
	}

	// ---- bottoms of the clusters that have no flat layer there (grass, shrubs, rough ground)
	const size_t nFlat = out.size();
	std::vector<float> low;
	for (size_t a = 0; a < all.size();)
	{
		size_t b = a + 1;
		while (b < all.size() && all[b]->z - all[b - 1]->z < 0.12f)
			++b;
		float lo[16];
		std::fill(lo, lo + 16, 1e30f);
		for (size_t i = a; i < b; ++i)
			lo[all[i]->sub] = std::min(lo[all[i]->sub], all[i]->z);
		low.clear();
		for (float f : lo)
			if (f < 1e29f)
				low.push_back(f);
		std::sort(low.begin(), low.end());
		const float z = low[lowRank(low.size())];
		int seen = 0; // a ceiling left out above must not come back as a soft layer
		for (size_t i = a; i < b; ++i)
			seen += all[i]->view;
		bool hasFlat = -seen > 0.4 * double(b - a);
		for (size_t i = o0; i < nFlat; ++i)
			hasFlat |= out[i].z < z + 0.10f && out[i].z > all[a]->z - 0.05f;
		int wallBelow = 0;
		for (uint32_t k = voxelStart[c]; k < voxelStart[c + 1]; ++k)
			wallBelow += voxels[k].kind == V_WALL && voxels[k].z < z - 0.02f && voxels[k].z > z - 0.30f;
		if (!hasFlat && b - a >= 2 && wallBelow < 3 && !(z > wallLo + 0.12f && z < wallHi))
		{
			Layer L;
			L.cell = int(c);
			L.z = z;
			L.bottom = all[a]->z - 1e-4f;
			L.top = all[b - 1]->z + 1e-4f;
			L.wall = hasWall;
			L.coverage = uint8_t(low.size());
			L.rough = low.back() - low.front();
			out.push_back(L);
		}
		a = b;
	}
	std::sort(out.begin() + long(o0), out.end(), [](const Layer& a, const Layer& b) { return a.z < b.z; });
}

void Engine::makeLayers()
{
	std::vector<std::vector<Layer>> rowLayers(static_cast<size_t>(ny));
	layerStart.assign(cells + 1, 0);
	parallelFor(
	    size_t(ny), threads,
	    [&](size_t y0, size_t y1) {
		    std::vector<const Voxel*> flat, all;
		    for (size_t y = y0; y < y1; ++y)
			    for (int x = 0; x < nx; ++x)
			    {
				    const size_t before = rowLayers[y].size();
				    layersOfCell(x, int(y), flat, all, rowLayers[y]);
				    layerStart[y * size_t(nx) + size_t(x) + 1] = uint32_t(rowLayers[y].size() - before);
			    }
	    },
	    1);
	for (size_t c = 0; c < cells; ++c)
		layerStart[c + 1] += layerStart[c];
	layers.reserve(layerStart[cells]);
	for (auto& r : rowLayers)
	{
		layers.insert(layers.end(), r.begin(), r.end());
		std::vector<Layer>().swap(r);
	}
}

//! slope of the soft layers and support / scatter / firmness of all from the cells around
void Engine::describeLayers()
{
	struct Description
	{
		float z, gx, gy, support, fit;
	};
	std::vector<Description> D(layers.size());
	parallelFor(layers.size(), threads, [&](size_t a, size_t b) {
		std::vector<std::array<double, 3>> pts; // dx, dy (m), z
		for (size_t i = a; i < b; ++i)
		{
			const Layer& L = layers[i];
			Description& d = D[i];
			d = {L.z, 0.f, 0.f, 0.f, 0.2f};
			// plane through the same surface in 5 x 5 cells
			double A[12] = {0};
			pts.clear();
			around(L.cell, 2, [&](int cell, int dx, int dy) {
				const int j = nearestLayer(cell, L.z);
				if (j < 0 || std::fabs(layers[size_t(j)].z - L.z) > 0.9 * h * std::hypot(dx, dy) + 0.05 || (layers[size_t(j)].wall && (dx || dy)))
					return;
				const double v[4] = {1, dx * h, dy * h, layers[size_t(j)].z};
				pts.push_back({v[1], v[2], v[3]});
				for (int r = 0; r < 3; ++r)
					for (int q = 0; q < 4; ++q)
						A[r * 4 + q] += v[r] * v[q];
			});
			if (pts.size() >= 6)
			{
				A[0] += 1e-6;
				A[5] += 1e-4;
				A[10] += 1e-4;
				if (solve(A, 3))
				{
					d.gx = float(A[7]);
					d.gy = float(A[11]);
					double e = 0;
					for (const auto& v : pts)
					{
						const double r = v[2] - A[3] - A[7] * v[0] - A[11] * v[1];
						e += r * r;
					}
					if (pts.size() >= 12)
						d.fit = float(std::sqrt(e / double(pts.size())));
				}
			}
			if (L.flat && !L.wall && pts.size() >= 6)
			{
				d.gx = L.gx;
				d.gy = L.gy;
			}
			// how completely the 3 x 3 cells around continue it (16 sub-cells each)
			float s = 0;
			around(L.cell, 1, [&](int cell, int dx, int dy) {
				const float zp = L.z + float((d.gx * dx + d.gy * dy) * h);
				const int j = nearestLayer(cell, zp);
				if (j >= 0 && std::fabs(layers[size_t(j)].z - zp) < 0.12f)
					s += layers[size_t(j)].coverage;
			});
			d.support = s / 144.f;
			// bottom of a soft cluster again, now without the influence of the slope
			if (!L.flat)
			{
				const double cx = centreX(L.cell), cy = centreY(L.cell);
				float lo[16];
				std::fill(lo, lo + 16, 1e30f);
				for (uint32_t k = voxelStart[size_t(L.cell)]; k < voxelStart[size_t(L.cell) + 1]; ++k)
				{
					const Voxel& v = voxels[k];
					if (v.kind != V_WALL && v.z >= L.bottom && v.z <= L.top)
						lo[v.sub] = std::min(lo[v.sub], float(v.z - d.gx * (v.x - cx) - d.gy * (v.y - cy)));
				}
				std::sort(lo, lo + 16);
				size_t m = 0;
				while (m < 16 && lo[m] < 1e29f)
					++m;
				if (m)
					d.z = lo[lowRank(m)];
			}
		}
	});
	for (size_t i = 0; i < layers.size(); ++i)
	{
		Layer& L = layers[i];
		L.z = D[i].z;
		L.gx = D[i].gx;
		L.gy = D[i].gy;
		L.support = D[i].support;
		L.fit = D[i].fit;
		L.firm = (L.flat && !L.wall && L.fit < 0.07f) || (L.support > 0.5f && L.fit < 0.03f);
	}
}

//! a sparse layer under a continuous firm one: a reflection (or the ground under a parked car)
void Engine::findSparse()
{
	for (size_t c = 0; c < cells; ++c)
		for (uint32_t a = layerStart[c]; a < layerStart[c + 1]; ++a)
		{
			Layer& L = layers[a];
			for (uint32_t b = a + 1; b < layerStart[c + 1] && !L.sparse; ++b)
				if (layers[b].firm && layers[b].z - L.z > 0.2f && layers[b].support > 0.45f && L.support < 0.5f * layers[b].support)
				{
					L.sparse = true;
					++nSparse;
				}
			if (L.support < 0.03f)
				L.sparse = true;
		}
}

void Engine::makeSegments()
{
	UnionFind uf(layers.size());
	for (size_t i = 0; i < layers.size(); ++i)
	{
		const Layer& A = layers[i];
		if (A.sparse)
			continue;
		around(A.cell, 1, [&](int cell, int dx, int dy) {
			if (cell <= A.cell)
				return;
			for (uint32_t j = layerStart[size_t(cell)]; j < layerStart[size_t(cell) + 1]; ++j)
			{
				const Layer& B = layers[j];
				if (B.sparse)
					continue;
				const double tol = p.smooth + (A.firm && B.firm ? 0 : 0.03);
				if (gap(A, B, dx, dy) < tol && std::fabs(A.gx - B.gx) + std::fabs(A.gy - B.gy) < 1.6)
					uf.join(int(i), int(j));
			}
		});
	}
	std::vector<int> id(layers.size(), -1);
	for (size_t i = 0; i < layers.size(); ++i)
	{
		if (layers[i].sparse)
			continue;
		int& s = id[size_t(uf.root(int(i)))];
		if (s < 0)
		{
			s = int(segments.size());
			segments.emplace_back();
		}
		layers[i].segment = s;
		segments[size_t(s)].layers.push_back(int(i));
		segments[size_t(s)].firm += layers[i].firm;
	}
	// walked on: the highest layer 0.3 .. 3 m under the scanner
	if (p.trajectory)
		for (const auto& t : *p.trajectory)
		{
			const long c = cellOf(t[0], t[1]);
			if (c < 0)
				continue;
			around(int(c), 2, [&](int cell, int, int) {
				for (int k = int(layerStart[size_t(cell) + 1]) - 1; k >= int(layerStart[size_t(cell)]); --k)
				{
					Layer& L = layers[size_t(k)];
					const double dz = t[2] - L.z;
					if (dz > 0.3 && dz < 3 && !L.sparse)
					{
						++segments[size_t(L.segment)].walked;
						L.walked = true;
						break;
					}
				}
			});
		}
}

//! is the surface terrain, given the terrain accepted so far? undecided = nothing to compare with yet
bool Engine::acceptSegment(int index, int pass, bool& undecided) const
{
	static const int kDir[8][2] = {{1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}};
	const Segment& s = segments[size_t(index)];
	const int ring = std::max(2, int(std::round(0.7 / h)));
	const double size = double(s.size()), A = area(s);
	const bool firm = s.firm * 2 > int(s.size());
	int over = 0, under = 0, hollow = 0, drop = 0, rise = 0, level = 0;
	std::vector<float> steps; // height above the terrain around, along the outline
	for (int k : s.layers)
	{
		const Layer& L = layers[size_t(k)];
		// something else under it in the same cell (a crown or a shrub, not the ground)
		for (uint32_t q = layerStart[size_t(L.cell)]; q < uint32_t(k); ++q)
			if (layers[q].z < L.z - 0.2f && (!firm || !layers[q].sparse))
			{
				++hollow;
				break;
			}
		const int t = terrain[size_t(L.cell)];
		if (t >= 0)
		{
			if (layers[size_t(t)].z < L.z - 0.1f)
				++over;
			else if (layers[size_t(t)].z > L.z + 0.1f)
				++under;
		}
		// the outline: directions in which the surface ends and the terrain follows
		const int x = L.cell % nx, y = L.cell / nx;
		for (const auto& d : kDir)
			for (int r = 1; r <= ring; ++r)
			{
				const int i = x + d[0] * r, j = y + d[1] * r;
				if (i < 0 || j < 0 || i >= nx || j >= ny)
					break;
				const size_t c = size_t(j) * size_t(nx) + size_t(i);
				bool inside = false;
				for (uint32_t q = layerStart[c]; q < layerStart[c + 1] && !inside; ++q)
					inside = layers[q].segment == index;
				if (inside)
					break;
				const int t2 = terrain[c];
				if (t2 < 0)
					continue;
				const Layer& B = layers[size_t(t2)];
				const double expected = 0.5 * ((L.gx + B.gx) * d[0] + (L.gy + B.gy) * d[1]) * h * r;
				const double e = L.z - (B.z - expected);
				steps.push_back(float(e));
				if (e > 0.09)
					++drop;
				else if (e < -0.09)
					++rise;
				else
					++level;
				break;
			}
	}
	const int ev = drop + rise + level;
	undecided = !ev && !over && !under && pass < 3;
	if (undecided)
		return false;
	if (over > 0.4 * size || under > 0.4 * size || (!firm && hollow > 0.3 * size))
		return false;
	if (ev)
	{
		std::nth_element(steps.begin(), steps.begin() + long(steps.size() / 2), steps.end());
		const double median = steps[steps.size() / 2], fd = double(drop) / ev;
		if (level > 0.35 * ev)
			return true;
		if (rise > 0.5 * ev) // pit, ditch, bottom of a ramp
			return firm || A > 1;
		if (fd < 0.6)
			return A > 1 || rise > 0.25 * ev || median < p.kerb;
		if (median < p.kerb)
			return A > 1.5 && firm;
		return A >= p.minLevelArea && firm && median < p.maxLevelDrop;
	}
	// an island without contact: compare with the nearest terrain up to 20 m away
	if (A < 1)
	{
		undecided = true;
		return false;
	}
	double bd = 1e9, be = 0;
	for (size_t q = 0; q < s.size(); q += std::max<size_t>(1, s.size() / 40))
	{
		const Layer& L = layers[size_t(s.layers[q])];
		const int x = L.cell % nx, y = L.cell / nx;
		for (int r = ring; r <= int(20 / h) && r * h < bd; r += 2)
			for (int j = -r; j <= r; j += 2)
				for (int i = -r; i <= r; i += (std::abs(j) == r ? 2 : 2 * r))
				{
					const int X = x + i, Y = y + j;
					if (X < 0 || Y < 0 || X >= nx || Y >= ny)
						continue;
					const int t = terrain[size_t(Y) * size_t(nx) + size_t(X)];
					const double d = std::hypot(i, j) * h;
					if (t >= 0 && d < bd)
					{
						bd = d;
						be = L.z - layers[size_t(t)].z;
					}
				}
	}
	return bd < 1e8 && std::fabs(be) < 0.25 + (firm ? 0.30 : 0.15) * bd && (A > 4 || bd < 3);
}

void Engine::chooseSegments()
{
	terrain.assign(cells, -1);
	if (segments.empty())
		return;
	constexpr int kWalked = 20; // positions of the trajectory over a surface
	// walked on first, then by size
	std::vector<int> order(segments.size());
	std::iota(order.begin(), order.end(), 0);
	std::sort(order.begin(), order.end(), [&](int a, int b) {
		const Segment &A = segments[size_t(a)], &B = segments[size_t(b)];
		const bool wa = A.walked > kWalked, wb = B.walked > kWalked;
		if (wa != wb)
			return wa;
		return A.size() > B.size();
	});
	auto accept = [&](Segment& s) {
		s.terrain = true;
		++nAccepted;
		for (int k : s.layers)
		{
			Layer& L = layers[size_t(k)];
			L.terrain = true;
			int& t = terrain[size_t(L.cell)];
			if (t < 0 || L.z < layers[size_t(t)].z)
				t = k;
		}
	};
	bool any = false;
	for (int i : order)
		if (segments[size_t(i)].walked > kWalked && area(segments[size_t(i)]) > 1)
		{
			accept(segments[size_t(i)]);
			any = true;
		}
	if (!any)
		accept(segments[size_t(order[0])]);
	// the rest from the accepted terrain outwards
	for (int pass = 0; pass < 6; ++pass)
	{
		size_t changed = 0;
		for (int i : order)
		{
			Segment& s = segments[size_t(i)];
			if (s.terrain || s.size() < 3)
				continue;
			bool undecided = false;
			if (acceptSegment(i, pass, undecided))
			{
				accept(s);
				++changed;
			}
		}
		if (!changed && pass >= 3)
			break;
	}
}

//! natural mounds (around tree roots, small banks): a removed patch comes back when the ground runs over
//! it smoothly - its cells fit a plane with the cells around them, and so does its outline. The bottom of
//! a shrub or a lying trunk is rough or ends with a step
void Engine::keepMounds(std::vector<uint8_t>& kill) const
{
	std::vector<int> removed;
	for (size_t c = 0; c < cells; ++c)
		if (kill[c])
			removed.push_back(int(c));
	if (removed.empty())
		return;
	// slope of the accepted terrain in the 5 x 5 cells around (the slope of a layer itself is not reliable
	// under vegetation)
	struct Slope
	{
		float gx = 0, gy = 0, fit = 1;
	};
	auto slopeAt = [&](int c) {
		Slope S;
		const Layer& L = layers[size_t(terrain[size_t(c)])];
		double A[12] = {0};
		std::array<std::array<double, 3>, 25> pts;
		size_t m = 0;
		around(c, 2, [&](int cell, int dx, int dy) {
			const int t = terrain[size_t(cell)];
			if (t < 0)
				return;
			const double v[4] = {1, dx * h, dy * h, double(layers[size_t(t)].z - L.z)};
			pts[m++] = {v[1], v[2], v[3]};
			for (int r = 0; r < 3; ++r)
				for (int q = 0; q < 4; ++q)
					A[r * 4 + q] += v[r] * v[q];
		});
		A[0] += 1e-6;
		A[5] += 1e-4;
		A[10] += 1e-4;
		if (m < 9 || !solve(A, 3))
			return S;
		double e = 0;
		for (size_t i = 0; i < m; ++i)
		{
			const double d = pts[i][2] - A[3] - A[7] * pts[i][0] - A[11] * pts[i][1];
			e += d * d;
		}
		S.gx = float(A[7]);
		S.gy = float(A[11]);
		S.fit = float(std::sqrt(e / double(m)));
		return S;
	};
	constexpr float kSmoothFit = 0.07f; // (m)
	constexpr double kMinArea = 3.0;     // (m2) smaller smooth domes are ground cover shrubs
	std::vector<Slope> slope(removed.size());
	std::vector<int> index(cells, -1);
	parallelFor(removed.size(), threads, [&](size_t a, size_t b) {
		for (size_t i = a; i < b; ++i)
			slope[i] = slopeAt(removed[i]);
	});
	for (size_t i = 0; i < removed.size(); ++i)
		index[size_t(removed[i])] = int(i);

	std::vector<uint8_t> seen(removed.size(), 0);
	std::vector<int> stack, blob;
	for (size_t i0 = 0; i0 < removed.size(); ++i0)
	{
		if (seen[i0] || slope[i0].fit >= kSmoothFit)
			continue;
		blob.clear();
		stack.assign(1, int(i0));
		seen[i0] = 1;
		int edges = 0, linked = 0;
		float support = 0;
		while (!stack.empty())
		{
			const int i = stack.back(), c = removed[size_t(i)];
			stack.pop_back();
			blob.push_back(c);
			const Slope& A = slope[size_t(i)];
			const Layer& L = layers[size_t(terrain[size_t(c)])];
			support += L.support;
			around(c, 1, [&](int cell, int dx, int dy) {
				const int j = index[size_t(cell)];
				if ((!dx && !dy) || terrain[size_t(cell)] < 0)
					return;
				if (j >= 0 && slope[size_t(j)].fit < kSmoothFit)
				{
					if (!seen[size_t(j)])
					{
						seen[size_t(j)] = 1;
						stack.push_back(j);
					}
					return;
				}
				const Slope B = j >= 0 ? slope[size_t(j)] : slopeAt(cell);
				const double dz = layers[size_t(terrain[size_t(cell)])].z - L.z;
				++edges;
				linked += std::fabs(dz - 0.5 * ((A.gx + B.gx) * dx + (A.gy + B.gy) * dy) * h) < p.smooth;
			});
		}
		if (double(blob.size()) * h * h > kMinArea && linked > 0.6 * edges && edges && support > 0.4f * float(blob.size()))
			for (int c : blob)
				kill[size_t(c)] = 0;
	}
}

//! soft surfaces: a quadratic surface through the window that prefers the lower cells; cells high above
//! it (shrubs, lying trunks) are no terrain. Firm raised patches stay when they continue smoothly into
//! the terrain around them (edge of an embankment) or were walked on
void Engine::filterSoft()
{
	struct Sample
	{
		float u, v, z, w;
	};
	const int r = int(p.window / h / 2), step = std::max(1, r / 6);
	for (int it = 0; it < 3; ++it)
	{
		std::vector<uint8_t> kill(cells, 0); // 1 = remove, 2 = remove unless it continues smoothly
		parallelFor(cells, threads, [&](size_t a, size_t b) {
			std::vector<Sample> S;
			for (size_t c = a; c < b; ++c)
			{
				const int t = terrain[c];
				if (t < 0)
					continue;
				const int x = int(c % size_t(nx)), y = int(c / size_t(nx));
				const Layer& L = layers[size_t(t)];
				S.clear();
				for (int j = std::max(0, y - r); j <= std::min(ny - 1, y + r); j += step)
					for (int i = std::max(0, x - r); i <= std::min(nx - 1, x + r); i += step)
					{
						const int k = terrain[size_t(j) * size_t(nx) + size_t(i)];
						if (k < 0)
							continue;
						const float dz = layers[size_t(k)].z - L.z;
						if (std::fabs(dz) > 1.2f * float(std::hypot(i - x, j - y) * h) + 0.5f)
							continue; // another level
						S.push_back({float(i - x) / float(r), float(j - y) / float(r), dz, layers[size_t(k)].firm ? 1.f : 0.4f});
					}
				if (S.size() < 12)
					continue;
				double co[6] = {0};
				for (int ir = 0; ir < 5; ++ir)
				{
					double A[42] = {0};
					for (const Sample& e : S)
					{
						const double f[7] = {1, e.u, e.v, e.u * e.u, e.u * e.v, e.v * e.v, e.z};
						double w = e.w * (1.2 - 0.5 * (e.u * e.u + e.v * e.v));
						if (ir)
						{
							double fz = 0;
							for (int s = 0; s < 6; ++s)
								fz += co[s] * f[s];
							const double res = e.z - fz;
							if (res > 0)
								w /= 1 + std::pow(res / 0.06, 2);
							else if (res < -0.5)
								w *= 0.05;
						}
						for (int s = 0; s < 6; ++s)
							for (int o = 0; o < 7; ++o)
								A[s * 7 + o] += w * f[s] * f[o];
					}
					for (int s = 0; s < 6; ++s)
						A[s * 8] += 1e-3;
					if (!solve(A, 6))
						break;
					for (int s = 0; s < 6; ++s)
						co[s] = A[s * 7 + 6];
				}
				if (-co[0] > p.softStep)
					kill[c] = (L.firm || L.flat) && L.support > 0.3f ? 2 : 1;
			}
		});
		std::vector<int> stack, blob;
		std::vector<uint8_t> seen(cells, 0);
		for (size_t c0 = 0; c0 < cells; ++c0)
		{
			if (!kill[c0] || seen[c0])
				continue;
			int linked = 0, edges = 0;
			bool walked = false;
			blob.clear();
			stack.assign(1, int(c0));
			seen[c0] = 1;
			while (!stack.empty())
			{
				const int c = stack.back();
				stack.pop_back();
				blob.push_back(c);
				const Layer& L = layers[size_t(terrain[size_t(c)])];
				walked |= L.walked;
				around(c, 1, [&](int cell, int dx, int dy) {
					if (!dx && !dy)
						return;
					if (kill[size_t(cell)])
					{
						if (!seen[size_t(cell)])
						{
							seen[size_t(cell)] = 1;
							stack.push_back(cell);
						}
						return;
					}
					const int t = terrain[size_t(cell)];
					if (t < 0)
						return;
					++edges;
					linked += gap(L, layers[size_t(t)], dx, dy) < p.smooth;
				});
			}
			if (walked || linked > 0.35 * edges)
				for (int c : blob)
					if (kill[size_t(c)] == 2)
						kill[size_t(c)] = 0;
		}
		keepMounds(kill);
		size_t removed = 0;
		for (size_t c = 0; c < cells; ++c)
			if (kill[c])
			{
				layers[size_t(terrain[c])].terrain = false;
				terrain[c] = -1;
				++removed;
			}
		nSoft += removed;
		if (!removed)
			break;
	}
}

//! tops of small dense shrubs: they hide the ground under them, so their top is the lowest surface there and
//! looks like ground. A small patch that stands above the terrain around it with a step and is not as smooth
//! as paving is no terrain. Mounds at a trunk have no step
void Engine::dropTufts()
{
	constexpr double kRadius = 1.0, kMaxArea = 1.3; // (m), (m2)
	constexpr float kRise = 0.08f, kStep = 0.10f;   // (m)
	constexpr double kSmooth = 0.007;               // (m) scatter of paving and concrete
	constexpr double kMinRise = 0.12, kMaxRise = 0.7; // (m) lower: ballast, clods; higher: strips of the next terrace
	const int r = int(kRadius / h + 0.5);
	std::vector<std::pair<int, int>> disc;
	for (int j = -r; j <= r; ++j)
		for (int i = -r; i <= r; ++i)
			if (i * i + j * j <= r * r)
				disc.push_back({i, j});
	std::vector<float> top(cells), low(cells), base(cells);
	std::vector<uint8_t> seen(cells);
	std::vector<int> stack, blob;
	for (int it = 0; it < 3; ++it)
	{
		// the terrain without patches narrower than the disc (morphological opening; slopes stay as they are)
		for (size_t c = 0; c < cells; ++c)
			top[c] = terrain[c] >= 0 ? layers[size_t(terrain[c])].z : kNaN;
		auto extreme = [&](const std::vector<float>& in, std::vector<float>& out, float sign) {
			parallelFor(cells, threads, [&](size_t a, size_t b) {
				for (size_t c = a; c < b; ++c)
				{
					out[c] = in[c];
					if (std::isnan(in[c]))
						continue;
					const int x = int(c % size_t(nx)), y = int(c / size_t(nx));
					for (const auto& d : disc)
					{
						const int X = x + d.first, Y = y + d.second;
						if (X < 0 || Y < 0 || X >= nx || Y >= ny)
							continue;
						const float v = in[size_t(Y) * size_t(nx) + size_t(X)];
						if (sign * v > sign * out[c]) // false for NaN
							out[c] = v;
					}
				}
			});
		};
		extreme(top, low, -1);
		extreme(low, base, 1);
		auto raised = [&](int c) { return terrain[size_t(c)] >= 0 && top[size_t(c)] - base[size_t(c)] > kRise; };

		std::vector<int> drop;
		std::fill(seen.begin(), seen.end(), uint8_t(0));
		for (size_t c0 = 0; c0 < cells; ++c0)
		{
			if (seen[c0] || !raised(int(c0)))
				continue;
			blob.clear();
			stack.assign(1, int(c0));
			seen[c0] = 1;
			int edges = 0, steps = 0, lower = 0, gaps = 0, firm = 0, wall = 0, rough = 0, near = 0;
			double rise = 0, scatter = 0;
			while (!stack.empty())
			{
				const int c = stack.back();
				stack.pop_back();
				blob.push_back(c);
				const Layer& L = layers[size_t(terrain[size_t(c)])];
				firm += L.firm;
				wall += L.wall;
				rise += top[size_t(c)] - base[size_t(c)];
				scatter += L.rough;
				for (uint32_t k = voxelStart[size_t(c)]; k < voxelStart[size_t(c) + 1]; ++k)
				{
					const Voxel& v = voxels[k];
					const double d = v.z - L.z - L.gx * (v.x - centreX(c)) - L.gy * (v.y - centreY(c));
					if (std::fabs(d) < 0.06)
					{
						++near;
						rough += v.kind == V_ROUGH;
					}
				}
				around(c, 1, [&](int cell, int dx, int dy) {
					if (raised(cell))
					{
						if (!seen[size_t(cell)])
						{
							seen[size_t(cell)] = 1;
							stack.push_back(cell);
						}
						return;
					}
					const int t = terrain[size_t(cell)];
					if (t < 0)
					{
						++gaps;
						return;
					}
					const double down = L.z - layers[size_t(t)].z;
					++edges;
					steps += gap(L, layers[size_t(t)], dx, dy) > kStep;
					lower += down > 0.02 && down < kMaxRise;
				});
			}
			const double size = double(blob.size());
			// lower ground on all sides: leaves may be dense enough to look firm. The top of a garden wall has
			// a deep drop on one side
			const bool island = lower > 0.9 * edges && edges > gaps;
			if (size * h * h > kMaxArea || wall > 0.3 * size || rise < kMinRise * size || rise > kMaxRise * size || steps <= 0.25 * edges)
				continue;
			const bool smooth = rough < 0.3 * near && scatter < kSmooth * size; // a step, a kerb, a lid
			if (smooth || (rough < 0.4 * near && firm > 0.7 * size && !island))
				continue;
			drop.insert(drop.end(), blob.begin(), blob.end());
		}
		for (int c : drop)
		{
			layers[size_t(terrain[size_t(c)])].refused = true;
			for (uint32_t k = layerStart[size_t(c)]; k < layerStart[size_t(c) + 1]; ++k)
				layers[k].terrain = false;
			terrain[size_t(c)] = -1;
		}
		nTufts += drop.size();
		if (drop.empty())
			break;
	}
}

//! the side of a shrub: a steep patch in terrain that is not steep there. Its slope would carry the terrain up
//! into the shrub, so the cell takes the slope of its surroundings
void Engine::levelPatches()
{
	std::vector<std::pair<int, std::array<float, 2>>> flatter;
	for (size_t c = 0; c < cells; ++c)
	{
		if (terrain[c] < 0)
			continue;
		const Layer& L = layers[size_t(terrain[c])];
		if (std::hypot(L.gx, L.gy) < 0.6f)
			continue;
		double A[12] = {0};
		int m = 0;
		around(int(c), 2, [&](int cell, int dx, int dy) {
			const int t = terrain[size_t(cell)];
			if (t < 0)
				return;
			const double v[4] = {1, dx * h, dy * h, double(layers[size_t(t)].z - L.z)};
			++m;
			for (int r = 0; r < 3; ++r)
				for (int q = 0; q < 4; ++q)
					A[r * 4 + q] += v[r] * v[q];
		});
		A[0] += 1e-6;
		A[5] += 1e-4;
		A[10] += 1e-4;
		if (m >= 9 && solve(A, 3) && std::hypot(L.gx - A[7], L.gy - A[11]) > 0.5)
			flatter.push_back({terrain[c], {float(A[7]), float(A[11])}});
	}
	for (const auto& q : flatter)
	{
		layers[size_t(q.first)].gx = q.second[0];
		layers[size_t(q.first)].gy = q.second[1];
	}
}

void Engine::cleanUp()
{
	// a narrow groove (flangeway of a level crossing): the model follows the surface that more neighbours continue
	std::vector<std::pair<size_t, int>> change;
	for (size_t c = 0; c < cells; ++c)
	{
		if (terrain[c] < 0)
			continue;
		auto links = [&](const Layer& L) {
			int m = 0;
			around(int(c), 1, [&](int cell, int dx, int dy) {
				const int t = terrain[size_t(cell)];
				m += (dx || dy) && t >= 0 && gap(L, layers[size_t(t)], dx, dy) < p.smooth;
			});
			return m;
		};
		const Layer& L = layers[size_t(terrain[c])];
		const int own = links(L);
		if (own >= 4)
			continue;
		int best = terrain[c], bl = own;
		for (uint32_t k = layerStart[c]; k < layerStart[c + 1]; ++k)
			if (int(k) != terrain[c] && layers[k].terrain && layers[k].firm && layers[k].z - L.z < 0.3f)
			{
				const int l = links(layers[k]);
				if (l > bl + 2)
				{
					bl = l;
					best = int(k);
				}
			}
		if (best != terrain[c])
			change.push_back({c, best});
	}
	for (const auto& q : change)
		terrain[q.first] = q.second;

	// an upper level in the same cell counts only as a firm surface with head room under it (bridge) or
	// when it continues in a neighbouring cell (terrace edge). Low ones (kerb, top of a small shrub) have to
	// continue level, not only along their own slope
	std::vector<uint32_t> off;
	for (size_t c = 0; c < cells; ++c)
		for (uint32_t k = layerStart[c]; k < layerStart[c + 1]; ++k)
		{
			const Layer& L = layers[k];
			if (!L.terrain || int(k) == terrain[c])
				continue;
			bool ok = L.firm && terrain[c] >= 0 && L.z - layers[size_t(terrain[c])].z > 1.8f;
			if (!ok && (L.firm || L.flat))
			{
				const bool low = terrain[c] < 0 || L.z - layers[size_t(terrain[c])].z < 0.7f;
				int links = 0;
				around(int(c), 1, [&](int cell, int dx, int dy) {
					const int t = terrain[size_t(cell)];
					links += (dx || dy) && t >= 0 && gap(L, layers[size_t(t)], dx, dy) < 1.5 * p.smooth &&
					         (!low || std::fabs(L.z - layers[size_t(t)].z) < 1.5 * p.smooth);
				});
				ok = links > (low ? 1 : 0);
			}
			if (!ok)
				off.push_back(k);
		}
	for (uint32_t k : off)
		layers[k].terrain = false;
}

//! model of every cell: measured terrain, gaps as a smooth membrane between their borders
void Engine::fillModel()
{
	model.assign(cells, kNaN);
	distance.assign(cells, kFar);
	source.resize(cells, -1);
	std::vector<int> queue;
	for (size_t c = 0; c < cells; ++c)
		if (terrain[c] >= 0)
		{
			model[c] = layers[size_t(terrain[c])].z;
			distance[c] = 0;
			source[c] = terrain[c];
			queue.push_back(int(c));
		}
	for (size_t i = 0; i < queue.size(); ++i)
	{
		static const int kDir[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
		const int c = queue[i], x = c % nx, y = c / nx;
		for (const auto& d : kDir)
		{
			const int X = x + d[0], Y = y + d[1];
			if (X < 0 || Y < 0 || X >= nx || Y >= ny)
				continue;
			const size_t e = size_t(Y) * size_t(nx) + size_t(X);
			if (distance[e] != kFar)
				continue;
			distance[e] = distance[size_t(c)] + 1;
			model[e] = model[size_t(c)];
			source[e] = source[size_t(c)];
			queue.push_back(int(e));
		}
	}
	std::vector<int> gaps;
	for (int c : queue)
		if (distance[size_t(c)] > 0 && distance[size_t(c)] < 200)
			gaps.push_back(c);
	for (int it = 0; it < 120; ++it)
		for (size_t i = 0; i < gaps.size(); ++i)
		{
			const int c = gaps[it & 1 ? gaps.size() - 1 - i : i], x = c % nx, y = c / nx;
			float s = 0;
			int m = 0;
			if (x)
				s += model[size_t(c - 1)], ++m;
			if (x < nx - 1)
				s += model[size_t(c + 1)], ++m;
			if (y)
				s += model[size_t(c - nx)], ++m;
			if (y < ny - 1)
				s += model[size_t(c + nx)], ++m;
			model[size_t(c)] = s / float(m);
		}
}

//! layers left aside (sparse, small) that lie on the model of the gap confirm it; then the model moves
//! from the bottom to the middle of the surface
void Engine::confirmAndRefine()
{
	for (size_t c = 0; c < cells; ++c)
		if (terrain[c] < 0 && distance[c] * h < 6)
			for (uint32_t k = layerStart[c]; k < layerStart[c + 1]; ++k)
				if (!layers[k].refused && std::fabs(layers[k].z - model[c]) < 0.10f + 0.02f * float(distance[c]))
				{
					if (!layers[k].terrain)
					{
						terrain[c] = int(k);
						layers[k].terrain = true;
						++nConfirmed;
					}
					break;
				}
	levelPatches();
	parallelFor(cells, threads, [&](size_t a, size_t b) {
		for (size_t c = a; c < b; ++c)
		{
			if (terrain[c] < 0)
				continue;
			Layer& L = layers[size_t(terrain[c])];
			const double cx = centreX(int(c)), cy = centreY(int(c));
			for (int it = 0; it < 2; ++it)
			{
				double s = 0;
				int m = 0;
				for (uint32_t k = voxelStart[c]; k < voxelStart[c + 1]; ++k)
				{
					const Voxel& v = voxels[k];
					if (v.kind == V_WALL)
						continue;
					const double d = v.z - L.z - L.gx * (v.x - cx) - L.gy * (v.y - cy);
					if (std::fabs(d) < (L.firm ? 0.05 : 0.04))
					{
						s += d;
						++m;
					}
				}
				if (m >= 3)
					L.z += float(s / m);
			}
		}
	});
}

void Engine::useExternal()
{
	groundcore::Raster& D = R.dtm;
	R.externalUsed = groundcore::applyExternal(D, *external, fromExternal, R.externalOffset, log);
	if (!R.externalUsed)
		fromExternal.clear();
}

//! points against the surface of their own or a neighbouring cell, along its normal; several levels
//! above each other are possible
void Engine::classifyPoints()
{
	R.ground.assign(n, 0);
	R.hag.assign(n, 0.f);
	const float up = float(p.tolUp), down = float(p.tolDown);
	const std::vector<float>& Z = R.dtm.z;
	std::atomic<size_t> count{0};
	parallelFor(
	    cells, threads,
	    [&](size_t a, size_t b) {
		    size_t local = 0;
		    std::vector<const Layer*> nearby;
		    auto planeAt = [&](const Layer& L, const float* P, float& ex, float& ey) {
			    ex = P[0] - float(mn[0] + (L.cell % nx + 0.5) * h);
			    ey = P[1] - float(mn[1] + (L.cell / nx + 0.5) * h);
			    return L.z + L.gx * ex + L.gy * ey;
		    };
		    auto onWall = [&](const float* P) {
			    const int j = planeIndex.find(voxelKey(int((P[0] - mn[0]) / hp), int((P[1] - mn[1]) / hp), voxelLevel(P[2]) / 2));
			    return j >= 0 && planes[size_t(j)].kind == V_WALL;
		    };
		    for (size_t c = a; c < b; ++c)
		    {
			    if (pointStart[c] == pointStart[c + 1])
				    continue;
			    const bool ext = !fromExternal.empty() && fromExternal[c];
			    nearby.clear();
			    int firm = 0, known = 0;
			    if (!(ext && external->replace))
				    around(int(c), 1, [&](int cell, int, int) {
					    if (terrain[size_t(cell)] >= 0)
					    {
						    ++known;
						    firm += layers[size_t(terrain[size_t(cell)])].firm;
					    }
					    for (uint32_t k = layerStart[size_t(cell)]; k < layerStart[size_t(cell) + 1]; ++k)
						    if (layers[k].terrain)
							    nearby.push_back(&layers[k]);
				    });
			    for (uint32_t q = pointStart[c]; q < pointStart[c + 1]; ++q)
			    {
				    const size_t i = pointOrder[q];
				    const float* P = &xyz[3 * i];
				    float ex = 0, ey = 0;
				    // the level the point belongs to
				    const Layer* L = nullptr;
				    float best = 1e9f;
				    for (const Layer* k : nearby)
				    {
					    const float d = P[2] - planeAt(*k, P, ex, ey);
					    const float w = std::fabs(d) + 0.3f * std::max(std::fabs(ex), std::fabs(ey));
					    if (w < best)
					    {
						    best = w;
						    L = k;
					    }
				    }
				    float height = 1e9f;
				    if (L)
				    {
					    // height of the model: weighted mean of the planes of that level
					    const float zp = planeAt(*L, P, ex, ey);
					    float s = 0, sw = 0;
					    for (const Layer* k : nearby)
					    {
						    const float zk = planeAt(*k, P, ex, ey);
						    if (std::fabs(zk - zp) > (k->firm && L->firm ? 0.07f : 0.2f))
							    continue;
						    const float ax = 1 - std::fabs(ex) / float(h * 1.5), ay = 1 - std::fabs(ey) / float(h * 1.5);
						    if (ax <= 0 || ay <= 0)
							    continue;
						    const float w = ax * ax * ay * ay;
						    s += w * zk;
						    sw += w;
					    }
					    if (sw > 0)
						    height = P[2] - s / sw;
					    const float cosSlope = 1 / std::sqrt(1 + L->gx * L->gx + L->gy * L->gy);
					    const float d = height * cosSlope;
					    // firm surfaces are followed closely (foot of a wall, side of a rail), soft ones up to tolUp
					    const float tu = L->firm && !L->wall ? std::min(up, std::max(0.05f, 0.03f + 3 * L->rough)) : (2 * firm > known ? std::min(up, 0.055f) : up);
					    const float td = L->firm ? tu : down;
					    const float nzP = p.normalZ ? std::fabs(p.normalZ(i)) : 1.f;
					    const bool steep = nzP < wallNz && nzP < cosSlope * 0.7f;
					    if (d <= tu && d >= -td && !steep && !(height > 0.03f && onWall(P)))
					    {
						    R.ground[i] = 1;
						    ++local;
					    }
				    }
				    if (height > 1e8f)
					    height = P[2] - Z[c];
				    // terrain of another cloud: where this one does not see it (or everywhere, replace)
				    if (ext && !R.ground[i])
				    {
					    const float he = P[2] - R.dtm.height(P[0], P[1]);
					    if (!L)
						    height = he;
					    if (he <= up && he >= -down && !(p.normalZ && std::fabs(p.normalZ(i)) < wallNz) && !onWall(P))
					    {
						    height = he;
						    R.ground[i] = 1;
						    ++local;
					    }
				    }
				    R.hag[i] = height;
			    }
		    }
		    count += local;
	    },
	    4096);
	// excluded points only get their height
	if (p.exclude)
		for (size_t i = 0; i < n; ++i)
			if (p.exclude[i])
			{
				const long c = cellOf(xyz[3 * i], xyz[3 * i + 1]);
				if (c >= 0)
					R.hag[i] = xyz[3 * i + 2] - Z[size_t(c)];
			}
	R.groundCount = count;
}

groundcore::Result Engine::run()
{
	auto stage = [&](const char* s, double f) {
		if (report && !report(s, f))
		{
			R.cancelled = true;
			R.error = "cancelled";
			return false;
		}
		return true;
	};
	if (!xyz || n == 0)
	{
		R.error = "empty cloud";
		return R;
	}
	threads = p.threads > 0 ? p.threads : int(std::max(1u, std::thread::hardware_concurrency()));
	wallNz = float(std::cos(p.maxSlopeDeg * 3.14159265358979323846 / 180.0));
	log.setf(std::ios::fixed);
	log.precision(3);

	if (!stage("Terén: mriežka", 0.0))
		return R;
	makeGrid();
	if (R.excludedCount == n)
	{
		R.error = "all points excluded";
		return R;
	}
	if (R.excludedCount)
		log << "Excluded points (noise classes): " << R.excludedCount << "\n";
	if (!stage("Terén: voxely", 0.10))
		return R;
	makeVoxels();
	if (!stage("Terén: plochy", 0.35))
		return R;
	fitPlanes();
	if (!stage("Terén: vrstvy", 0.45))
		return R;
	makeLayers();
	describeLayers();
	findSparse();
	if (!stage("Terén: súvislé plochy", 0.60))
		return R;
	makeSegments();
	chooseSegments();
	if (!stage("Terén: tráva a kríky", 0.70))
		return R;
	filterSoft();
	dropTufts();
	cleanUp();
	levelPatches();
	size_t observed = 0;
	for (int t : terrain)
		observed += t >= 0;
	if (observed < 4)
	{
		R.error = "no terrain found";
		return R;
	}
	if (!stage("Terén: model", 0.80))
		return R;
	fillModel();
	confirmAndRefine();
	fillModel();

	groundcore::Raster& D = R.dtm;
	D.x0 = mn[0];
	D.y0 = mn[1];
	D.cell = h;
	D.nx = nx;
	D.ny = ny;
	D.z = model;
	D.mask.assign(cells, 0);
	D.level.assign(cells, -1);
	observed = 0;
	for (size_t c = 0; c < cells; ++c)
	{
		D.mask[c] = distance[c] == 0 ? 2 : (pointStart[c + 1] > pointStart[c] ? 1 : 0);
		observed += D.mask[c] == 2;
		if (source[c] >= 0)
			D.level[c] = layers[size_t(source[c])].segment;
	}
	log << "Terrain layers: " << layers.size() << " in " << nx << " x " << ny << " cells of " << h << " m, " << nSparse << " likely reflections; "
	    << nAccepted << " of " << segments.size() << " surfaces are terrain\n";
	log << "Soft surfaces: " << nSoft << " cells removed; tops of small shrubs: " << nTufts << " cells; " << nConfirmed << " cells confirmed by sparse points; terrain seen in " << observed << " cells\n";
	if (external && external->xyz && external->n > 0)
	{
		if (!stage("Terén: externý terén", 0.86))
			return R;
		useExternal();
	}
	if (!stage("Terén: klasifikácia", 0.88))
		return R;
	classifyPoints();
	log << "Terrain points: " << R.groundCount << " of " << n << "\n";
	stage("Terén: hotovo", 1.0);
	R.cancelled = false;
	R.error.clear();
	R.log = log.str();
	R.ok = true;
	return R;
}

} // namespace

groundcore::Result classify(const float* xyz, size_t n, const Params& p, const groundcore::External* external, const groundcore::Progress& progress)
{
	Engine e(xyz, n, p, external, progress);
	return e.run();
}

} // namespace terrainlayers
