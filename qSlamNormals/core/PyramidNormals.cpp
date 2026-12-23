#include "PyramidNormals.h"

// Normals without nearest-neighbour searches:
//   1. the points are sorted into voxels (2 cm); each voxel keeps the count, sum and scatter of its points, the
//      voxels of 4 and 8 cm are sums of the finer ones
//   2. plane of every voxel from its 3 x 3 x 3 neighbourhood, at every size
//   3. size: the largest one the surface is still as thin at as at the finer sizes - large on walls and roads (the
//      scan noise averages out), small next to edges
//   4. poles and pipes: where the normals turn around one axis, a cylinder is fitted
//   5. a point its own voxel's plane does not pass through (edges) takes the plane or the cylinder of a voxel nearby
//      that does -> sharp edges
//   6. sign: all points of a plane vote for the side their scanner was on, then the coplanar voxels around

#include "Parallel.h"
#include "SymEigen3.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cstring>

namespace slamnrm
{
namespace
{
using Clock = std::chrono::steady_clock;
using Key = uint64_t;
using slamkit::parallelFor;
constexpr uint32_t kNone = 0xffffffffu;

// ---------------------------------------------------------------------------------------- Morton keys
// 21 bits per axis; the parent voxel is key >> 3, so one sort serves every size
inline Key spread(uint32_t a)
{
	Key x = a & 0x1fffff;
	x = (x | x << 32) & 0x1f00000000ffffull;
	x = (x | x << 16) & 0x1f0000ff0000ffull;
	x = (x | x << 8) & 0x100f00f00f00f00full;
	x = (x | x << 4) & 0x10c30c30c30c30c3ull;
	x = (x | x << 2) & 0x1249249249249249ull;
	return x;
}
inline uint32_t compact(Key x)
{
	x &= 0x1249249249249249ull;
	x = (x ^ (x >> 2)) & 0x10c30c30c30c30c3ull;
	x = (x ^ (x >> 4)) & 0x100f00f00f00f00full;
	x = (x ^ (x >> 8)) & 0x1f0000ff0000ffull;
	x = (x ^ (x >> 16)) & 0x1f00000000ffffull;
	x = (x ^ (x >> 32)) & 0x1fffffull;
	return uint32_t(x);
}
inline void decode(Key k, int g[3])
{
	g[0] = int(compact(k)), g[1] = int(compact(k >> 1)), g[2] = int(compact(k >> 2));
}

//! runs body(i) for i in [0, count) on several threads (few, large tasks)
template <class F> void runTasks(size_t count, int threads, F&& body)
{
	std::atomic<size_t> next{0};
	auto worker = [&]() {
		for (size_t i = next.fetch_add(1); i < count; i = next.fetch_add(1))
			body(i);
	};
	std::vector<std::thread> pool;
	for (int t = 1; t < threads; ++t)
		pool.emplace_back(worker);
	worker();
	for (auto& th : pool)
		th.join();
}

struct Item
{
	Key key;
	uint32_t idx;
	bool operator<(const Item& o) const { return key < o.key || (key == o.key && idx < o.idx); }
};

//! sample sort: splitters from a sample, every bucket sorted by one thread
void sortItems(std::vector<Item>& a, int threads)
{
	const size_t n = a.size();
	if (threads < 2 || n < 100000)
	{
		std::sort(a.begin(), a.end());
		return;
	}
	const size_t B = size_t(threads) * 8, S = B * 64;
	std::vector<Item> smp;
	smp.reserve(S);
	for (size_t i = 0; i < S; ++i)
		smp.push_back(a[i * (n / S) + (i * 7919) % (n / S)]);
	std::sort(smp.begin(), smp.end());
	std::vector<Item> split;
	for (size_t b = 1; b < B; ++b)
		split.push_back(smp[b * 64]);
	const size_t T = size_t(threads);
	std::vector<std::vector<size_t>> cnt(T, std::vector<size_t>(B, 0));
	std::vector<uint16_t> bucket(n);
	runTasks(T, threads, [&](size_t t) {
		for (size_t i = n * t / T; i < n * (t + 1) / T; ++i)
		{
			const size_t b = size_t(std::upper_bound(split.begin(), split.end(), a[i]) - split.begin());
			bucket[i] = uint16_t(b);
			++cnt[t][b];
		}
	});
	std::vector<size_t> begin(B + 1, 0);
	{
		size_t s = 0;
		for (size_t b = 0; b < B; ++b)
		{
			begin[b] = s;
			for (size_t t = 0; t < T; ++t)
			{
				const size_t c = cnt[t][b];
				cnt[t][b] = s;
				s += c;
			}
		}
		begin[B] = s;
	}
	std::vector<Item> o(n);
	runTasks(T, threads, [&](size_t t) {
		for (size_t i = n * t / T; i < n * (t + 1) / T; ++i)
			o[cnt[t][bucket[i]]++] = a[i];
	});
	a.swap(o);
	std::vector<Item>().swap(o);
	runTasks(B, threads, [&](size_t b) { std::sort(a.begin() + std::ptrdiff_t(begin[b]), a.begin() + std::ptrdiff_t(begin[b + 1])); });
}

// ---------------------------------------------------------------------------------------- voxels
//! count, sum and scatter of the points of a voxel, relative to the voxel centre (m)
struct Moments
{
	float n = 0, s[3] = {0, 0, 0}, c[6] = {0, 0, 0, 0, 0, 0};
};
//! a += b, whose centre lies at d from the centre of a
inline void add(Moments& a, const Moments& b, const double d[3])
{
	const double n = b.n, s[3] = {b.s[0], b.s[1], b.s[2]};
	int q = 0;
	for (int r = 0; r < 3; ++r)
		for (int t = r; t < 3; ++t, ++q)
			a.c[q] += float(b.c[q] + d[r] * s[t] + d[t] * s[r] + n * d[r] * d[t]);
	for (int r = 0; r < 3; ++r)
		a.s[r] += float(s[r] + n * d[r]);
	a.n += b.n;
}

struct Level
{
	float h = 0;
	std::vector<Key> key;
	std::vector<uint32_t> start;  //!< first sorted point of the voxel (size + 1)
	std::vector<uint32_t> child;  //!< first voxel of the finer level (size + 1), empty at the finest
	std::vector<uint32_t> parent; //!< voxel of the coarser level
	std::vector<Moments> m;
	std::vector<uint32_t> table;
	uint64_t mask = 0;
	std::vector<uint32_t> block;  //!< first voxel of every block of 8 x 8 x 8 (blocks + 1), see Window
	std::vector<uint32_t> blockTable;
	uint64_t blockMask = 0;
	// plane of the 3 x 3 x 3 neighbourhood
	std::vector<float> nrm, ctr, sig, curv;
	std::vector<uint8_t> ok, few; //!< enough points spread over a plane; too few to tell

	size_t size() const { return key.size(); }
	static uint64_t hash(Key k)
	{
		k *= 0x9E3779B97F4A7C15ull;
		return k ^ (k >> 32);
	}
	//! hash table of the blocks: block number by key >> 9
	void indexBlocks()
	{
		block.clear();
		for (size_t i = 0; i < key.size(); ++i)
			if (!i || key[i] >> 9 != key[i - 1] >> 9)
				block.push_back(uint32_t(i));
		uint64_t z = 16;
		while (z < block.size() * 2)
			z <<= 1;
		blockMask = z - 1;
		blockTable.assign(z, kNone);
		for (size_t b = 0; b < block.size(); ++b)
		{
			uint64_t p = hash(key[block[b]] >> 9) & blockMask;
			while (blockTable[p] != kNone)
				p = (p + 1) & blockMask;
			blockTable[p] = uint32_t(b);
		}
		block.push_back(uint32_t(key.size()));
	}
	uint32_t findBlock(Key k) const
	{
		for (uint64_t p = hash(k) & blockMask; blockTable[p] != kNone; p = (p + 1) & blockMask)
			if (key[block[blockTable[p]]] >> 9 == k)
				return blockTable[p];
		return kNone;
	}
	void index()
	{
		indexBlocks();
		uint64_t z = 16;
		while (z < key.size() * 2)
			z <<= 1;
		mask = z - 1;
		table.assign(z, kNone);
		for (size_t i = 0; i < key.size(); ++i)
		{
			uint64_t p = hash(key[i]) & mask;
			while (table[p] != kNone)
				p = (p + 1) & mask;
			table[p] = uint32_t(i);
		}
	}
	uint32_t find(Key k) const
	{
		for (uint64_t p = hash(k) & mask; table[p] != kNone; p = (p + 1) & mask)
			if (key[table[p]] == k)
				return table[p];
		return kNone;
	}
	//! f(voxel, dx, dy, dz) for the existing voxels within R of voxel i
	template <class F> void around(size_t i, int R, F&& f) const
	{
		int g[3];
		decode(key[i], g);
		Key e[3][11];
		for (int d = 0; d < 3; ++d)
			for (int k = -R; k <= R; ++k)
				e[d][k + R] = spread(uint32_t(g[d] + k)) << d;
		for (int dx = -R; dx <= R; ++dx)
			for (int dy = -R; dy <= R; ++dy)
				for (int dz = -R; dz <= R; ++dz)
				{
					const uint32_t j = find(e[0][dx + R] | e[1][dy + R] | e[2][dz + R]);
					if (j != kNone)
						f(j, dx, dy, dz);
				}
	}
	inline void planes(const double org[3], int threads, const Progress& progress);
};

//! The voxels within R of a voxel, for loops that go through the voxels in order: the block of 8 x 8 x 8 voxels around
//! the current one and its border are laid out in a small dense array once, instead of a hash lookup for every
//! neighbour of every voxel. Visits the same voxels in the same order as Level::around. One per thread.
class Window
{
public:
	Window(const Level& level, int radius) : L(level), R(radius), W(8 + 2 * radius)
	{
		at.resize(size_t(W) * size_t(W) * size_t(W));
		row.resize(size_t(W) * size_t(W));
	}
	//! f(voxel, dx, dy, dz) for the existing voxels within R of voxel i
	template <class F> void around(size_t i, F&& f)
	{
		const Key k = L.key[i];
		if (k >> 9 != current)
			load(k >> 9);
		int g[3];
		decode(k & 511, g);
		for (int dx = -R; dx <= R; ++dx)
			for (int dy = -R; dy <= R; ++dy)
			{
				const size_t r = size_t(g[0] + dx + R) * size_t(W) + size_t(g[1] + dy + R);
				uint32_t z = row[r] >> g[2]; // bit k: the voxel at dz = k - R
				z &= (2u << (2 * R)) - 1;
				const uint32_t* a = &at[r * size_t(W) + size_t(g[2])];
				for (int dz = -R; z; ++dz, z >>= 1)
					if (z & 1)
						f(a[dz + R], dx, dy, dz);
			}
	}

private:
	void load(Key b)
	{
		current = b;
		std::fill(row.begin(), row.end(), 0u);
		int g[3], q[3];
		decode(b, g);
		for (int x = -1; x <= 1; ++x)
			for (int y = -1; y <= 1; ++y)
				for (int z = -1; z <= 1; ++z)
				{
					const uint32_t c = L.findBlock(spread(uint32_t(g[0] + x)) | spread(uint32_t(g[1] + y)) << 1 | spread(uint32_t(g[2] + z)) << 2);
					if (c == kNone)
						continue;
					for (uint32_t j = L.block[c]; j < L.block[c + 1]; ++j)
					{
						decode(L.key[j] & 511, q);
						q[0] += 8 * x + R, q[1] += 8 * y + R, q[2] += 8 * z + R;
						if (q[0] < 0 || q[1] < 0 || q[2] < 0 || q[0] >= W || q[1] >= W || q[2] >= W)
							continue;
						const size_t r = size_t(q[0]) * size_t(W) + size_t(q[1]);
						row[r] |= 1u << q[2];
						at[r * size_t(W) + size_t(q[2])] = j;
					}
				}
	}
	const Level& L;
	int R, W;
	Key current = ~Key(0);
	std::vector<uint32_t> at;  //!< voxel number by x, y, z; valid where the bit of `row` is set
	std::vector<uint32_t> row; //!< occupied z by x, y
};

void Level::planes(const double org[3], int threads, const Progress& progress)
{
	const size_t N = size();
	nrm.resize(3 * N), ctr.resize(3 * N), sig.resize(N), curv.resize(N), ok.assign(N, 0), few.assign(N, 1);
	parallelFor(N, threads, "roviny voxelov", progress, [&](size_t b, size_t e) {
		Window near1(*this, 1);
		for (size_t i = b; i < e; ++i)
		{
			Moments s;
			near1.around(i, [&](uint32_t j, int dx, int dy, int dz) {
				const double d[3] = {dx * double(h), dy * double(h), dz * double(h)};
				add(s, m[j], d);
			});
			int g[3];
			decode(key[i], g);
			if (!(s.n > 0)) // only left-out points here
			{
				for (int r = 0; r < 3; ++r)
					ctr[3 * i + r] = float(org[r] + (g[r] + 0.5) * h), nrm[3 * i + r] = r == 2 ? 1.f : 0.f;
				sig[i] = 0, curv[i] = 1.f / 3.f;
				continue;
			}
			const double q = 1.0 / s.n, mu[3] = {s.s[0] * q, s.s[1] * q, s.s[2] * q};
			double C[3][3], w[3], V[3][3];
			int k = 0;
			for (int r = 0; r < 3; ++r)
				for (int t = r; t < 3; ++t, ++k)
					C[r][t] = C[t][r] = s.c[k] * q - mu[r] * mu[t];
			eigenSym3(C, w, V);
			for (double& x : w)
				x = std::max(0.0, x);
			for (int r = 0; r < 3; ++r)
			{
				nrm[3 * i + r] = float(V[r][0]);
				ctr[3 * i + r] = float(org[r] + (g[r] + 0.5) * h + mu[r]);
			}
			sig[i] = float(std::sqrt(w[0]));
			const double sum = w[0] + w[1] + w[2];
			curv[i] = sum > 0 ? float(w[0] / sum) : 1.f / 3.f;
			ok[i] = s.n >= 8 && w[1] > 0.1 * w[2] ? 1 : 0;
			few[i] = s.n < 12 ? 1 : 0;
		}
	});
}

// ---------------------------------------------------------------------------------------- cylinders
struct Cylinder
{
	float axis[3], c[3], r, sig;
	//! distance of p from the surface; radial = unit direction from the axis
	float distance(const float* p, float radial[3]) const
	{
		const float v[3] = {p[0] - c[0], p[1] - c[1], p[2] - c[2]};
		const float z = v[0] * axis[0] + v[1] * axis[1] + v[2] * axis[2];
		float len = 0;
		for (int k = 0; k < 3; ++k)
			radial[k] = v[k] - z * axis[k], len += radial[k] * radial[k];
		len = std::sqrt(len);
		for (int k = 0; k < 3; ++k)
			radial[k] /= std::max(len, 1e-6f);
		return std::fabs(len - r);
	}
};

//! two fits of one pole; t = distance of b's centre along the axis of a
bool sameAxis(const Cylinder& a, const Cylinder& b, float& t)
{
	const float dot = std::fabs(a.axis[0] * b.axis[0] + a.axis[1] * b.axis[1] + a.axis[2] * b.axis[2]);
	const float d[3] = {b.c[0] - a.c[0], b.c[1] - a.c[1], b.c[2] - a.c[2]};
	t = d[0] * a.axis[0] + d[1] * a.axis[1] + d[2] * a.axis[2];
	const float off = std::sqrt(std::max(0.f, d[0] * d[0] + d[1] * d[1] + d[2] * d[2] - t * t));
	const float r = std::max(a.r, b.r);
	return dot > 0.97f && off < 0.3f * r + 0.005f && std::fabs(a.r - b.r) < 0.3f * r + 0.003f;
}

//! solves the symmetric system A x = b (n <= 5); false if singular
bool solve(double A[5][5], double b[5], int n)
{
	for (int i = 0; i < n; ++i)
	{
		int p = i;
		for (int j = i + 1; j < n; ++j)
			if (std::fabs(A[j][i]) > std::fabs(A[p][i]))
				p = j;
		if (std::fabs(A[p][i]) < 1e-14)
			return false;
		if (p != i)
		{
			for (int k = 0; k < n; ++k)
				std::swap(A[i][k], A[p][k]);
			std::swap(b[i], b[p]);
		}
		for (int j = i + 1; j < n; ++j)
		{
			const double f = A[j][i] / A[i][i];
			for (int k = i; k < n; ++k)
				A[j][k] -= f * A[i][k];
			b[j] -= f * b[i];
		}
	}
	for (int i = n - 1; i >= 0; --i)
	{
		for (int k = i + 1; k < n; ++k)
			b[i] -= A[i][k] * b[k];
		b[i] /= A[i][i];
	}
	return true;
}

struct P2
{
	double u, v, z;
};

//! algebraic circle (Taubin, Newton iteration after Chernov): centre and radius of the points in the u, v plane
bool circleTaubin(const std::vector<P2>& q, double& cu, double& cv, double& r)
{
	const double n = double(q.size());
	double mu = 0, mv = 0;
	for (const P2& p : q)
		mu += p.u, mv += p.v;
	mu /= n, mv /= n;
	double Muu = 0, Mvv = 0, Muv = 0, Muz = 0, Mvz = 0, Mzz = 0;
	for (const P2& p : q)
	{
		const double x = p.u - mu, y = p.v - mv, z = x * x + y * y;
		Muu += x * x, Mvv += y * y, Muv += x * y, Muz += x * z, Mvz += y * z, Mzz += z * z;
	}
	Muu /= n, Mvv /= n, Muv /= n, Muz /= n, Mvz /= n, Mzz /= n;
	const double Mz = Muu + Mvv, Cov = Muu * Mvv - Muv * Muv, Var = Mzz - Mz * Mz;
	const double A3 = 4 * Mz, A2 = -3 * Mz * Mz - Mzz, A1 = Var * Mz + 4 * Cov * Mz - Muz * Muz - Mvz * Mvz;
	const double A0 = Muz * (Muz * Mvv - Mvz * Muv) + Mvz * (Mvz * Muu - Muz * Muv) - Var * Cov;
	double x = 0, y = A0;
	for (int it = 0; it < 50; ++it)
	{
		const double Dy = A1 + x * (2 * A2 + 3 * A3 * x);
		if (Dy == 0)
			break;
		const double xn = x - y / Dy;
		if (xn == x || !std::isfinite(xn))
			break;
		const double yn = A0 + xn * (A1 + xn * (A2 + xn * A3));
		if (std::fabs(yn) >= std::fabs(y))
			break;
		x = xn, y = yn;
	}
	const double det = x * x - x * Mz + Cov;
	if (std::fabs(det) < 1e-18)
		return false;
	const double a = (Muz * (Mvv - x) - Mvz * Muv) / det / 2, b = (Mvz * (Muu - x) - Muz * Muv) / det / 2;
	cu = a + mu, cv = b + mv, r = std::sqrt(a * a + b * b + Mz);
	return std::isfinite(r);
}

//! mean of min(residual^2, cap^2) of two lines fitted to the cross-section: the edge the cylinder competes with
double twoLines(const std::vector<P2>& q, double cap)
{
	double best = 1e300;
	const size_t n = q.size();
	std::vector<uint8_t> side(n);
	for (int start = 0; start < 2; ++start)
	{
		double mu = 0, mv = 0;
		for (const P2& p : q)
			mu += p.u, mv += p.v;
		mu /= double(n), mv /= double(n);
		for (size_t i = 0; i < n; ++i)
			side[i] = (start ? q[i].v - mv : q[i].u - mu) > 0;
		double cost = 0;
		for (int it = 0; it < 3; ++it)
		{
			double L[2][3]; // nu, nv, d
			for (int s = 0; s < 2; ++s)
			{
				double c = 0, x = 0, y = 0, xx = 0, yy = 0, xy = 0;
				for (size_t i = 0; i < n; ++i)
					if (side[i] == s)
						c += 1, x += q[i].u, y += q[i].v, xx += q[i].u * q[i].u, yy += q[i].v * q[i].v, xy += q[i].u * q[i].v;
				if (c < 3)
				{
					L[s][0] = L[s][1] = 0, L[s][2] = 1e3;
					continue;
				}
				x /= c, y /= c, xx = xx / c - x * x, yy = yy / c - y * y, xy = xy / c - x * y;
				const double th = 0.5 * std::atan2(2 * xy, xx - yy);
				L[s][0] = -std::sin(th), L[s][1] = std::cos(th), L[s][2] = L[s][0] * x + L[s][1] * y;
			}
			cost = 0;
			for (size_t i = 0; i < n; ++i)
			{
				const double a = std::fabs(L[0][0] * q[i].u + L[0][1] * q[i].v - L[0][2]);
				const double b = std::fabs(L[1][0] * q[i].u + L[1][1] * q[i].v - L[1][2]);
				side[i] = b < a;
				const double d = std::min({a, b, cap});
				cost += d * d;
			}
		}
		best = std::min(best, cost / double(n));
	}
	return best;
}

//! cylinder through the points `pts` around `org`, axis near V[.][0]
bool fitCylinder(const std::vector<std::array<float, 3>>& pts, const double V[3][3], double maxRadius, const Params& p, Cylinder& out)
{
	const size_t n = pts.size();
	double org[3] = {0, 0, 0};
	for (const auto& a : pts)
		for (int d = 0; d < 3; ++d)
			org[d] += a[size_t(d)];
	for (double& o : org)
		o /= double(n);
	std::vector<P2> q(n);
	for (size_t i = 0; i < n; ++i)
	{
		const double x[3] = {pts[i][0] - org[0], pts[i][1] - org[1], pts[i][2] - org[2]};
		q[i].z = x[0] * V[0][0] + x[1] * V[1][0] + x[2] * V[2][0];
		q[i].u = x[0] * V[0][1] + x[1] * V[1][1] + x[2] * V[2][1];
		q[i].v = x[0] * V[0][2] + x[1] * V[1][2] + x[2] * V[2][2];
	}
	double cu, cv, r, au = 0, av = 0;
	if (n > 100)
	{
		// most candidates are foliage: every fourth point is enough to turn those away
		std::vector<P2> few;
		few.reserve(n / 4 + 1);
		for (size_t i = 0; i < n; i += 4)
			few.push_back(q[i]);
		if (!circleTaubin(few, cu, cv, r) || r > 2 * maxRadius)
			return false;
		double sum = 0;
		for (const P2& a : few)
			sum += std::fabs(std::sqrt((a.u - cu) * (a.u - cu) + (a.v - cv) * (a.v - cv)) - r);
		if (sum / double(few.size()) > 1.5 * p.maxNoise)
			return false;
	}
	if (!circleTaubin(q, cu, cv, r) || r > 1.0)
		return false;
	std::vector<double> res(n), tmp(n);
	double s = 0;
	for (int it = 0; it < 5; ++it)
	{
		for (size_t i = 0; i < n; ++i)
		{
			const double x = q[i].u - au * q[i].z - cu, y = q[i].v - av * q[i].z - cv;
			res[i] = std::sqrt(x * x + y * y) - r;
			tmp[i] = std::fabs(res[i]);
		}
		std::nth_element(tmp.begin(), tmp.begin() + std::ptrdiff_t(n / 2), tmp.end());
		s = std::max(0.0005, 1.4826 * tmp[n / 2]);
		if (it == 4)
			break;
		if (s > (it < 2 ? 2.0 : 1.1) * p.maxNoise)
			return false; // foliage
		double A[5][5] = {}, b[5] = {};
		for (size_t i = 0; i < n; ++i)
		{
			const double k = res[i] / (4.0 * s);
			if (std::fabs(k) >= 1)
				continue;
			const double w = (1 - k * k) * (1 - k * k);
			const double x = q[i].u - au * q[i].z - cu, y = q[i].v - av * q[i].z - cv, l = std::max(1e-6, std::sqrt(x * x + y * y));
			const double J[5] = {-x / l, -y / l, -1.0, -q[i].z * x / l, -q[i].z * y / l};
			for (int a = 0; a < 5; ++a)
			{
				for (int c = a; c < 5; ++c)
					A[a][c] += w * J[a] * J[c];
				b[a] -= w * J[a] * res[i];
			}
		}
		// a weak prior on the tilt and the radius keeps short arcs from running away
		const double pw = double(n) * 1e-4;
		for (int a = 1; a < 5; ++a)
			for (int c = 0; c < a; ++c)
				A[a][c] = A[c][a];
		for (int a = 0; a < 5; ++a)
			A[a][a] += pw * (a >= 3 ? 1.0 : 1e-2);
		if (!solve(A, b, 5))
			return false;
		cu += b[0], cv += b[1], r += b[2], au += b[3], av += b[4];
		if (!(r > 0.005) || r > 1.0 || std::fabs(au) > 0.4 || std::fabs(av) > 0.4)
			return false;
	}
	if (r < 0.012 || r > maxRadius || s > p.maxNoise)
		return false;
	size_t in = 0;
	const double lim = std::max(0.6 * p.maxNoise, 3 * s), cap = 1.5 * p.maxNoise;
	double cost = 0;
	for (double e : res)
	{
		in += std::fabs(e) < lim;
		cost += std::min(e * e, cap * cap);
	}
	if (double(in) < 0.85 * double(n))
		return false;
	for (P2& a : q)
		a.u -= au * a.z, a.v -= av * a.z;
	// round, not only roughly: the residuals must not follow the angle around the axis. Profiles (U, rails, window
	// frames) leave whole sides inside and corners outside of the circle
	{
		constexpr int kBins = 36;
		double sum[kBins] = {}, sq[kBins] = {}, cnt[kBins] = {};
		for (size_t i = 0; i < n; ++i)
		{
			if (std::fabs(res[i]) > 2 * lim)
				continue;
			const double t = (std::atan2(q[i].v - cv, q[i].u - cu) / 6.283185307179586 + 0.5) * kBins;
			const int b = std::min(kBins - 1, std::max(0, int(t)));
			sum[b] += res[i], sq[b] += res[i] * res[i], cnt[b] += 1;
		}
		double sys = 0, all = 0;
		for (int b = 0; b < kBins; ++b)
		{
			if (cnt[b] < 4)
				continue;
			const double mean = sum[b] / cnt[b], var = std::max(0.0, sq[b] / cnt[b] - mean * mean) / (cnt[b] - 1);
			sys += cnt[b] * (mean * mean - var), all += cnt[b];
		}
		const double tol = 0.2 * p.maxNoise;
		if (!(all > 0) || sys / all > tol * tol)
			return false;
	}
	if (cost / double(n) > 1.10 * twoLines(q, cap))
		return false; // an edge of two planes explains the points better
	double len = 0;
	for (int d = 0; d < 3; ++d)
	{
		out.axis[d] = float(V[d][0] + au * V[d][1] + av * V[d][2]);
		out.c[d] = float(org[d] + cu * V[d][1] + cv * V[d][2]);
		len += double(out.axis[d]) * out.axis[d];
	}
	for (float& a : out.axis)
		a = float(a / std::sqrt(len));
	out.r = float(r), out.sig = float(s);
	return true;
}

} // namespace

bool computePyramid(const Input& in, const Params& p, Traj& tr, Output& out, Report& rep, const Progress& progress)
{
	const int threads = p.threads > 0 ? p.threads : int(std::max(1u, std::thread::hardware_concurrency()));
	auto lap = Clock::now();
	auto stageDone = [&](const char* name) {
		const auto now = Clock::now();
		rep.stageSeconds.emplace_back(name, std::chrono::duration<double>(now - lap).count());
		lap = now;
	};
	const auto step = [&](const char* stage) {
		if (progress && !progress(stage, 0.0))
			throw slamkit::Cancelled{};
	};
	const size_t n = in.n, total = n + in.nContext;
	const auto P = [&](uint32_t i) { return i < n ? in.xyz + 3 * size_t(i) : in.context + 3 * (size_t(i) - n); };
	std::vector<uint8_t> skip;
	if (in.skip)
	{
		skip.assign(n, 0);
		parallelFor(n, threads, "vynechanie šumu", progress, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
				skip[i] = in.skip(i) ? 1 : 0;
		});
		for (uint8_t s : skip)
			rep.nSkipped += s;
	}
	const auto finite = [](const float* q) { return std::isfinite(q[0]) && std::isfinite(q[1]) && std::isfinite(q[2]); };
	const auto skipped = [&](uint32_t i) { return !skip.empty() && i < n && skip[i]; };

	// ---------------------------------------------------------------- 1. voxels
	double mn[3] = {1e300, 1e300, 1e300}, mx[3] = {-1e300, -1e300, -1e300};
	{
		const size_t T = size_t(threads);
		std::vector<std::array<double, 6>> part(T, {1e300, 1e300, 1e300, -1e300, -1e300, -1e300});
		runTasks(T, threads, [&](size_t t) {
			for (size_t i = total * t / T; i < total * (t + 1) / T; ++i)
				for (int d = 0; d < 3; ++d)
				{
					const double v = P(uint32_t(i))[d];
					if (!std::isfinite(v))
						continue;
					part[t][size_t(d)] = std::min(part[t][size_t(d)], v);
					part[t][size_t(d) + 3] = std::max(part[t][size_t(d) + 3], v);
				}
		});
		for (const auto& a : part)
			for (int d = 0; d < 3; ++d)
				mn[d] = std::min(mn[d], a[size_t(d)]), mx[d] = std::max(mx[d], a[size_t(d) + 3]);
	}
	double cell = std::max(0.002, double(p.cell));
	const double ext = std::max({mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]});
	while (ext / cell > 2.0e6) // 21 bits per axis
		cell *= 2;
	const double h0 = cell;
	size_t nSizes = 1; // sizes the plane is chosen from
	for (double h = cell * 2; h <= double(p.maxCell) * 1.001; h *= 2)
		++nSizes;
	// and larger ones, only for places with too few points: far from the scanner, thinned clouds
	size_t nLevels = nSizes;
	for (double h = cell * double(size_t(1) << nSizes); h <= 0.65; h *= 2)
		++nLevels;
	double org[3];
	for (int d = 0; d < 3; ++d)
		org[d] = mn[d] - 64 * h0; // room for the neighbours of the border voxels, also at the coarsest size
	std::vector<Level> L(nLevels);
	std::vector<uint32_t> idx(total);
	{
		std::vector<Item> it(total);
		parallelFor(total, threads, "voxely", progress, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				const float* q = P(uint32_t(i));
				Key k = 0; // points without coordinates end up in the corner, away from the others
				for (int d = 0; d < 3 && finite(q); ++d)
					k |= spread(uint32_t((q[d] - org[d]) / h0)) << d;
				it[i] = {k, uint32_t(i)};
			}
		});
		step("triedenie do voxelov");
		sortItems(it, threads);
		step("triedenie do voxelov");
		Level& f = L[0];
		f.h = float(h0);
		for (size_t i = 0; i < total; ++i)
		{
			if (!i || it[i].key != it[i - 1].key)
				f.key.push_back(it[i].key), f.start.push_back(uint32_t(i));
			idx[i] = it[i].idx;
		}
		f.start.push_back(uint32_t(total));
	}
	L[0].m.resize(L[0].size());
	parallelFor(L[0].size(), threads, "voxely", progress, [&](size_t b, size_t e) {
		const Level& f = L[0];
		for (size_t j = b; j < e; ++j)
		{
			int g[3];
			decode(f.key[j], g);
			double c[3], s[3] = {0, 0, 0}, C[6] = {0, 0, 0, 0, 0, 0}, cnt = 0;
			for (int d = 0; d < 3; ++d)
				c[d] = org[d] + (g[d] + 0.5) * h0;
			for (uint32_t i = f.start[j]; i < f.start[j + 1]; ++i)
			{
				const float* q = P(idx[i]);
				if (skipped(idx[i]) || !finite(q))
					continue;
				const double v[3] = {q[0] - c[0], q[1] - c[1], q[2] - c[2]};
				cnt += 1;
				int k = 0;
				for (int r = 0; r < 3; ++r)
				{
					s[r] += v[r];
					for (int t = r; t < 3; ++t)
						C[k++] += v[r] * v[t];
				}
			}
			Moments& m = L[0].m[j];
			m.n = float(cnt);
			for (int r = 0; r < 3; ++r)
				m.s[r] = float(s[r]);
			for (int r = 0; r < 6; ++r)
				m.c[r] = float(C[r]);
		}
	});
	for (size_t l = 1; l < nLevels; ++l)
	{
		Level &u = L[l - 1], &v = L[l];
		v.h = u.h * 2;
		u.parent.resize(u.size());
		for (size_t i = 0; i < u.size(); ++i)
		{
			const Key k = u.key[i] >> 3;
			if (v.key.empty() || v.key.back() != k)
			{
				v.key.push_back(k), v.child.push_back(uint32_t(i)), v.start.push_back(u.start[i]);
				v.m.emplace_back();
			}
			u.parent[i] = uint32_t(v.key.size() - 1);
			const Key o = u.key[i] & 7;
			const double d[3] = {((o & 1) - 0.5) * u.h, ((o >> 1 & 1) - 0.5) * u.h, ((o >> 2 & 1) - 0.5) * u.h};
			add(v.m.back(), u.m[i], d);
		}
		v.child.push_back(uint32_t(u.size()));
		v.start.push_back(uint32_t(total));
	}
	runTasks(nLevels, threads, [&](size_t l) { L[l].index(); });
	stageDone("voxels");

	// ---------------------------------------------------------------- 2. planes at every size
	for (Level& v : L)
		v.planes(org, threads, progress);
	stageDone("planes");

	// ---------------------------------------------------------------- 3. size per voxel
	const Level& F = L[0];
	const size_t m = F.size();
	rep.nWork = m;
	const float noise = p.maxNoise, floorSig = 0.4f * p.growth * noise;
	// a plane counts as settled from a size well above the noise (4 cm for 1 cm); a point in a voxel with only a
	// smaller one looks for a better one that far around
	int settled = 1;
	while (size_t(settled) + 1 < nSizes && L[size_t(settled)].h < 3.9f * noise)
		++settled;
	const int sizeOk = F.h >= 3.9f * noise ? 0 : settled; // the size a reliable plane has at least
	const float far1 = 0.5f * std::min(1.f, F.h / (2 * noise)); // cost of the distance, per voxel
	const int reach = std::min(5, std::max(2, int(std::lround(4 * noise / F.h))));
	// records a point can take its normal from: planes of the voxels, cylinders
	std::vector<float> G(3 * m), S(m), D(m);
	std::vector<int8_t> lev(m, -1), sparse(m, 0); // chosen size; the larger one of a place with few points
	std::vector<uint32_t> from(m); // voxel of the chosen size the plane comes from
	parallelFor(m, threads, "výber veľkosti", progress, [&](size_t b, size_t e) {
		for (size_t i = b; i < e; ++i)
		{
			size_t j = i, bestJ = i;
			int best = -1;
			float prev = 0;
			bool few = true;
			for (size_t l = 0; l < nLevels; ++l)
			{
				if (l >= nSizes && (best >= 0 || !few))
					break;
				if (l > 0)
					j = L[l - 1].parent[j];
				const Level& v = L[l];
				few = v.few[j] != 0;
				if (!v.ok[j])
				{
					if (best < 0)
						continue;
					break;
				}
				const bool flat = v.sig[j] < 0.2f * v.h + noise && v.curv[j] < 0.04f;
				// much thicker than at a finer size: the voxel has taken in another surface
				const bool grown = prev > 0 && v.sig[j] > std::max(p.growth * prev, floorSig);
				if (!(prev > 0) || (flat && !grown))
					prev = std::max(prev, v.sig[j]);
				if (best >= 0)
				{
					float d = 0;
					for (int r = 0; r < 3; ++r)
						d += v.nrm[3 * j + size_t(r)] * (v.ctr[3 * j + size_t(r)] - F.ctr[3 * i + size_t(r)]);
					if (!flat || grown || std::fabs(d) > std::max(0.5f * v.sig[j], 0.2f * noise))
						break;
				}
				else if (grown)
					break;
				else if (!flat)
					continue;
				best = int(l), bestJ = j;
			}
			const Level& v = L[best < 0 ? 0 : size_t(best)];
			double d = 0;
			for (int r = 0; r < 3; ++r)
			{
				G[3 * i + size_t(r)] = v.nrm[3 * bestJ + size_t(r)];
				d += double(v.nrm[3 * bestJ + size_t(r)]) * v.ctr[3 * bestJ + size_t(r)];
			}
			D[i] = float(d), S[i] = v.sig[bestJ], from[i] = uint32_t(bestJ);
			lev[i] = best < 0 ? int8_t(-1) : int8_t(std::min(best, int(nSizes) - 1));
			sparse[i] = best >= int(nSizes) ? int8_t(best) : int8_t(0);
		}
	});
	stageDone("size");

	// how much of the surroundings (20 cm) lies on the plane of the voxel and faces the same way: all of it on a wall,
	// a third in a corner, next to nothing in foliage
	std::vector<float> support(m, 0.f);
	{
		size_t l = 0;
		while (l + 1 < nLevels && L[l].h < 0.035f)
			++l;
		const Level& A = L[l];
		// the plane chosen for the most points of the voxel speaks for it
		std::vector<uint32_t> best(A.size(), kNone);
		const auto children = [&](size_t i, size_t& j0, size_t& j1) {
			j0 = i, j1 = i + 1;
			for (size_t k = l; k > 0; --k)
				j0 = L[k].child[j0], j1 = L[k].child[j1];
		};
		parallelFor(A.size(), threads, "spoľahlivosť", progress, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				size_t j0, j1;
				children(i, j0, j1);
				float w = 0;
				for (size_t v = j0; v < j1; ++v)
					if (lev[v] >= 0 && F.m[v].n * float(1 + lev[v]) > w)
						w = F.m[v].n * float(1 + lev[v]), best[i] = uint32_t(v);
			}
		});
		parallelFor(A.size(), threads, "spoľahlivosť", progress, [&](size_t b, size_t e) {
			std::vector<uint32_t> nearby;
			Window win(A, 2);
			for (size_t i = b; i < e; ++i)
			{
				nearby.clear();
				double cnt = 0;
				win.around(i, [&](uint32_t j, int, int, int) {
					if (A.m[j].n > 0)
						nearby.push_back(j), cnt += std::min(A.m[j].n, 10.f);
				});
				size_t j0, j1;
				children(i, j0, j1);
				for (size_t v = j0; v < j1; ++v)
				{
					if (lev[v] < 0)
						continue;
					const float* g = &G[3 * v];
					const float tol = std::max(0.015f, 2 * S[v]);
					double on = 0;
					for (uint32_t j : nearby)
					{
						if (best[j] == kNone)
							continue;
						const float *q = &G[3 * size_t(best[j])], *c = &F.ctr[3 * size_t(best[j])];
						if (std::fabs(g[0] * q[0] + g[1] * q[1] + g[2] * q[2]) > 0.9f && std::fabs(g[0] * c[0] + g[1] * c[1] + g[2] * c[2] - D[v]) < tol)
							on += std::min(A.m[j].n, 10.f);
					}
					support[v] = cnt > 0 ? float(on / cnt) : 0.f;
				}
			}
		});
	}
	stageDone("reliability");

	// ---------------------------------------------------------------- 4. poles and pipes
	std::vector<Cylinder> cyl;
	// cylinders by voxel: thin poles from neighbourhoods of 12 cm, thicker ones (they look flat there) from 24 cm
	struct CylGrid
	{
		size_t level;
		std::vector<uint32_t> of;  // cylinder of the voxel
		std::vector<uint8_t> nearby; // a cylinder in the voxel or next to it
	};
	std::vector<CylGrid> grids;
	if (p.cylinders)
	{
		size_t l = 0;
		while (l + 1 < nSizes && L[l].h < 0.035f)
			++l;
		grids.push_back({l, {}, {}});
		if (l + 1 < nSizes)
			grids.push_back({l + 1, {}, {}});
	}
	for (CylGrid& g : grids)
	{
		const Level& A = L[g.level];
		// first voxel of the finest level in every seed voxel
		std::vector<uint32_t> first(A.size() + 1);
		for (size_t i = 0; i <= A.size(); ++i)
		{
			size_t j = i;
			for (size_t l = g.level; l > 0; --l)
				j = L[l].child[j];
			first[i] = uint32_t(j);
		}
		// already on a cylinder of the finer pass
		const auto done = [&](size_t i) {
			if (&g == &grids[0] || g.level != grids[0].level + 1)
				return false;
			for (uint32_t j = A.child[i]; j < A.child[i + 1]; ++j)
				if (grids[0].of[j] != kNone)
					return true;
			return false;
		};
		// scatter of the normals of the voxel (weighted by points)
		std::vector<std::array<float, 6>> T(A.size());
		parallelFor(A.size(), threads, "stĺpy a rúry", progress, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				T[i].fill(0.f);
				for (uint32_t j = first[i]; j < first[i + 1]; ++j)
				{
					const float* g = &F.nrm[3 * size_t(j)];
					const float w = F.m[j].n;
					size_t k = 0;
					for (int r = 0; r < 3; ++r)
						for (int t = r; t < 3; ++t)
							T[i][k++] += w * g[r] * g[t];
				}
			}
		});
		std::vector<Cylinder> found(A.size());
		g.of.assign(A.size(), kNone);
		std::vector<uint8_t> has(A.size(), 0);
		parallelFor(A.size(), threads, "stĺpy a rúry", progress, [&](size_t b, size_t e) {
			std::vector<std::array<float, 3>> pts;
			std::vector<uint32_t> nearby;
			Window win(A, 1);
			for (size_t i = b; i < e; ++i)
			{
				if (!(A.m[i].n > 0) || done(i))
					continue;
				double C[3][3] = {}, w[3], V[3][3], cnt = 0;
				nearby.clear();
				win.around(i, [&](uint32_t j, int, int, int) {
					nearby.push_back(j);
					size_t k = 0;
					for (int r = 0; r < 3; ++r)
						for (int t = r; t < 3; ++t)
							C[r][t] += T[j][k++];
					cnt += A.m[j].n;
				});
				if (cnt < 40)
					continue;
				for (int r = 0; r < 3; ++r)
					for (int t = r; t < 3; ++t)
						C[t][r] = C[r][t] = C[r][t] / cnt;
				eigenSym3(C, w, V);
				// the normals turn around one axis and hardly leave the plane across it
				if (w[1] < 0.012 || w[0] > 0.3 * w[1])
					continue;
				pts.clear();
				const size_t strideN = std::max<size_t>(1, size_t(cnt) / 180);
				size_t c = 0;
				for (uint32_t j : nearby)
					for (uint32_t s = A.start[j]; s < A.start[j + 1]; ++s)
						if (!skipped(idx[s]) && c++ % strideN == 0)
						{
							const float* q = P(idx[s]);
							pts.push_back({q[0], q[1], q[2]});
						}
				if (pts.size() < 30)
					continue;
				if (fitCylinder(pts, V, 3.5 * A.h, p, found[i]))
					has[i] = 1;
			}
		});
		// a pole goes on: the cylinders next to a true one lie on the same axis, over a length; the ones that fit
		// foliage by chance point everywhere
		std::vector<uint8_t> keep(A.size(), 0);
		parallelFor(A.size(), threads, "stĺpy a rúry", progress, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				if (!has[i])
					continue;
				const Cylinder& y = found[i];
				size_t same = 0, other = 0;
				float t0 = 0, t1 = 0;
				A.around(i, 2, [&](uint32_t j, int, int, int) {
					if (!has[j] || j == i)
						return;
					float t = 0;
					if (sameAxis(y, found[j], t))
						++same, t0 = std::min(t0, t), t1 = std::max(t1, t);
					else
						++other;
				});
				keep[i] = same >= 3 && same >= other && t1 - t0 >= 2.5f * A.h;
			}
		});
		for (size_t i = 0; i < A.size(); ++i)
			if (keep[i])
				g.of[i] = uint32_t(cyl.size()), cyl.push_back(found[i]);
		g.nearby.assign(A.size(), 0);
		for (size_t i = 0; i < A.size(); ++i)
			if (g.of[i] != kNone)
				A.around(i, 1, [&](uint32_t j, int, int, int) { g.nearby[j] = 1; });
	}
	if (p.cylinders)
		stageDone("cylinders");

	// clean corners of buildings: `noise` is meant for the noisy places of a cloud, a facade seen from close by has
	// 2 mm. There a small plane is already good, and next to an edge the clean planes beat the blended one of the
	// rounded edge itself, even if that one is larger.
	const auto dotG = [&](size_t a, size_t b) {
		return std::fabs(G[3 * a] * G[3 * b] + G[3 * a + 1] * G[3 * b + 1] + G[3 * a + 2] * G[3 * b + 2]);
	};
	std::vector<uint8_t> good(m, 0), corner(m, 0); // good: the plane of the voxel counts as settled in a corner
	std::vector<float> clean(m, 1.f);              // thickness of the cleanest good plane around
	{
		// clean surroundings: thin planes in the voxels of 30 cm around
		std::vector<uint8_t> tidy(m, 0);
		size_t l = 0;
		while (l + 1 < nLevels && L[l].h < 0.3f)
			++l;
		parallelFor(L[l].size(), threads, "rohy", progress, [&](size_t b, size_t e) {
			std::vector<float> q;
			for (size_t i = b; i < e; ++i)
			{
				size_t j0 = i, j1 = i + 1;
				for (size_t k = l; k > 0; --k)
					j0 = L[k].child[j0], j1 = L[k].child[j1];
				q.clear();
				for (size_t v = j0; v < j1; ++v)
					if (F.ok[v])
						q.push_back(F.sig[v]);
				if (q.size() < 10)
					continue;
				const size_t k = q.size() * 2 / 5;
				std::nth_element(q.begin(), q.begin() + std::ptrdiff_t(k), q.end());
				if (q[k] < 0.35f * noise)
					std::fill(tidy.begin() + std::ptrdiff_t(j0), tidy.begin() + std::ptrdiff_t(j1), uint8_t(1));
			}
		});
		for (size_t i = 0; i < m; ++i)
			good[i] = lev[i] >= settled || (tidy[i] && lev[i] >= 0 && L[size_t(lev[i])].h >= 6 * S[i]);
		// two clean planes that meet at more than about 50 degrees
		std::vector<uint8_t> meet(m, 0);
		parallelFor(m, threads, "rohy", progress, [&](size_t b, size_t e) {
			Window win(F, reach);
			std::vector<uint32_t> nearby; // the good planes around
			for (size_t i = b; i < e; ++i)
			{
				if (!tidy[i])
					continue;
				size_t best = i;
				float s = good[i] ? S[i] : 1.f;
				nearby.clear();
				win.around(i, [&](uint32_t j, int, int, int) {
					if (!good[j])
						return;
					nearby.push_back(j);
					if (S[j] < s)
						s = S[j], best = j;
				});
				clean[i] = std::max(s, 0.1f * noise);
				if (nearby.empty())
					continue;
				const float thin = std::max(0.15f * noise, 5 * s);
				for (uint32_t j : nearby)
					if (S[j] <= thin && dotG(j, best) < 0.6f)
					{
						meet[i] = 1;
						break;
					}
			}
		});
		parallelFor(m, threads, "rohy", progress, [&](size_t b, size_t e) {
			Window win(F, 1);
			for (size_t i = b; i < e; ++i)
			{
				if (!tidy[i])
					continue;
				bool c = meet[i] != 0;
				if (!c)
					win.around(i, [&](uint32_t j, int, int, int) { c = c || meet[j]; });
				corner[i] = c;
			}
		});
	}
	stageDone("corners");

	// ---------------------------------------------------------------- 5. every point: a surface that passes through it
	const size_t offCyl = m, nRec = offCyl + cyl.size();
	std::vector<uint32_t> pick(total);
	out.normals.resize(3 * n);
	out.curvature.resize(n);
	out.viewCos.assign(n, 0.f);
	out.reliability.resize(n);
	parallelFor(m, threads, "prenos na body", progress, [&](size_t b, size_t e) {
		// planes around a voxel. The voxels of one larger voxel share its plane, the nearest of them speaks for it
		struct Candidate
		{
			float g[3], d, limit, scale, cost, lev, extra; // extra: preference of the clean planes in a corner
			float least;                                   // the score is at least this
			uint32_t j;
		};
		std::vector<Candidate> nearby;
		std::vector<std::array<uint32_t, 2>> seen(size_t(1) << 12); // hash table: number of the voxel + 1, candidate
		std::vector<uint32_t> used;
		Window win(F, reach);
		std::vector<uint32_t> cylNear;
		for (size_t i = b; i < e; ++i)
		{
			nearby.clear(), cylNear.clear();
			bool gathered = false, cylGathered = false, poleNear = false;
			uint32_t own = kNone, sv[2] = {0, 0};
			if (!cyl.empty())
				for (size_t k = 0; k < grids.size(); ++k)
				{
					sv[k] = uint32_t(i);
					for (size_t l = 0; l < grids[k].level; ++l)
						sv[k] = L[l].parent[sv[k]];
					if (own == kNone)
						own = grids[k].of[sv[k]];
					poleNear = poleNear || grids[k].nearby[sv[k]];
				}
			const auto dist = [&](size_t j, const float* q) {
				return std::fabs(G[3 * j] * q[0] + G[3 * j + 1] * q[1] + G[3 * j + 2] * q[2] - D[j]);
			};
			for (uint32_t s = F.start[i]; s < F.start[i + 1]; ++s)
			{
				const uint32_t id = idx[s];
				const float* q = P(id);
				float radial[3] = {0, 0, 0}, rel = 0;
				uint32_t rec = uint32_t(i);
				const float own0 = dist(i, q);
				bool done = false;
				const auto tryCyl = [&](uint32_t c) {
					const Cylinder& y = cyl[c];
					float rd[3];
					const float d = y.distance(q, rd);
					if (d > std::max(0.4f * noise, 2.5f * y.sig))
						return 1e9f;
					return d;
				};
				if (own != kNone && tryCyl(own) < 1e8f)
					rec = uint32_t(offCyl + own), done = true, rel = 1;
				if (!done && poleNear)
				{
					if (!cylGathered)
					{
						cylGathered = true;
						for (size_t k = 0; k < grids.size(); ++k)
							if (grids[k].nearby[sv[k]])
								L[grids[k].level].around(sv[k], 1, [&](uint32_t j, int, int, int) {
									if (grids[k].of[j] != kNone)
										cylNear.push_back(grids[k].of[j]);
								});
					}
					float bd = 1e8f;
					for (uint32_t c : cylNear)
					{
						const float d = tryCyl(c);
						if (d < bd)
							bd = d, rec = uint32_t(offCyl + c), done = true, rel = 1;
					}
				}
				if (!done && (corner[i] ? good[i] && S[i] <= 1.4f * clean[i] : lev[i] >= settled) && own0 <= std::max(0.4f * noise, 3 * S[i]))
					done = true, rel = 1;
				if (!done)
				{
					if (!gathered)
					{
						gathered = true;
						win.around(i, [&](uint32_t j, int dx, int dy, int dz) {
							if (lev[j] < 0)
								return;
							const float cost = far1 * std::sqrt(float(dx * dx + dy * dy + dz * dz));
							const int size = sparse[j] ? sparse[j] : lev[j];
							size_t h = size_t(Level::hash(Key(from[j]) << 5 | Key(size) << 1 | good[j])) & (seen.size() - 1);
							for (; seen[h][0]; h = (h + 1) & (seen.size() - 1))
							{
								const uint32_t o = seen[h][0] - 1;
								if (from[o] == from[j] && lev[o] == lev[j] && sparse[o] == sparse[j] && good[o] == good[j])
									break;
							}
							if (!seen[h][0])
							{
								seen[h] = {j + 1, uint32_t(nearby.size())};
								used.push_back(uint32_t(h));
								Candidate a;
								for (size_t k = 0; k < 3; ++k)
									a.g[k] = G[3 * size_t(j) + k];
								a.d = D[j], a.limit = std::max(0.4f * noise, 2.5f * S[j]), a.scale = std::max(0.2f * noise, S[j]);
								a.cost = cost, a.lev = float(lev[j]), a.extra = corner[i] ? S[j] / clean[i] - (good[j] ? 2.f : 0.f) : 0.f;
								a.j = j;
								nearby.push_back(a);
							}
							else if (cost < nearby[seen[h][1]].cost)
								nearby[seen[h][1]].cost = cost, nearby[seen[h][1]].j = j;
						});
						for (uint32_t h : used)
							seen[h] = {0, 0};
						used.clear();
						// the promising ones first: the rest is not worth a look once a good one is found
						for (Candidate& a : nearby)
							a.least = a.cost - a.lev + a.extra - 1e-4f;
						std::sort(nearby.begin(), nearby.end(), [](const Candidate& a, const Candidate& c) { return a.least < c.least || (a.least == c.least && a.j < c.j); });
					}
					float bs = 1e9f;
					for (const Candidate& a : nearby)
					{
						if (a.least >= bs)
							break;
						const float d = std::fabs(a.g[0] * q[0] + a.g[1] * q[1] + a.g[2] * q[2] - a.d);
						if (d > a.limit)
							continue;
						const float sc = d / a.scale + a.cost - a.lev + a.extra;
						if (sc < bs)
							bs = sc, rec = a.j, done = true, rel = lev[a.j] >= sizeOk || (corner[i] && good[a.j]) ? 0.9f : 0.4f;
					}
				}
				pick[s] = rec;
				if (id >= n)
					continue;
				const float* g = rec >= offCyl ? (cyl[rec - offCyl].distance(q, radial), radial)
				                               : &G[3 * size_t(rec)];
				for (size_t d = 0; d < 3; ++d)
					out.normals[3 * size_t(id) + d] = g[d];
				out.curvature[id] = F.curv[i];
				if (rec < offCyl)
					rel *= std::min(1.f, std::max(0.f, (support[rec] - 0.12f) / 0.25f));
				out.reliability[id] = rel;
			}
		}
	});
	stageDone("points");

	// ---------------------------------------------------------------- 6. sign
	const auto recNormal = [&](size_t r, float g[3], float c[3]) {
		if (r >= offCyl)
		{
			const Cylinder& y = cyl[r - offCyl];
			// a point of the cylinder: sideways from its axis
			const float a[3] = {std::fabs(y.axis[0]) < 0.9f ? 1.f : 0.f, std::fabs(y.axis[0]) < 0.9f ? 0.f : 1.f, 0.f};
			const float z = a[0] * y.axis[0] + a[1] * y.axis[1];
			float len = 0;
			for (int k = 0; k < 3; ++k)
				g[k] = a[k] - z * y.axis[k], len += g[k] * g[k];
			for (int k = 0; k < 3; ++k)
				g[k] /= std::sqrt(len), c[k] = y.c[k] + y.r * g[k];
			return;
		}
		for (size_t k = 0; k < 3; ++k)
			g[k] = G[3 * r + k], c[k] = F.ctr[3 * r + k];
	};
	std::vector<float> vote(nRec, 0.f);
	bool path = in.trajectory != nullptr;
	if (!path && in.time)
	{
		// about 2 million points are enough for the stand-in positions
		const size_t st = std::max<size_t>(1, n / 2000000), k = (n + st - 1) / st;
		std::vector<float> W(3 * k);
		for (size_t i = 0; i < k; ++i)
			std::copy(in.xyz + 3 * i * st, in.xyz + 3 * i * st + 3, &W[3 * i]);
		path = pathFromBins(W.data(), k, [&](size_t i) { return in.time(i * st); }, n, tr, rep);
	}
	rep.orientation = in.trajectory ? "trajectory" : (path ? "time" : "geometry");
	if (path)
	{
		// whole numbers: the result does not depend on the order the threads add in
		std::vector<std::atomic<int32_t>> sum(nRec);
		for (auto& a : sum)
			a.store(0, std::memory_order_relaxed);
		parallelFor(total, threads, "orientácia", progress, [&](size_t b, size_t e) {
			for (size_t s = b; s < e; ++s)
			{
				const uint32_t id = idx[s];
				if (id >= n)
					continue;
				const float *q = in.xyz + 3 * size_t(id), *g = &out.normals[3 * size_t(id)];
				double c[3];
				tr.at(in.time(id), c, q, id);
				const double r[3] = {c[0] - q[0], c[1] - q[1], c[2] - q[2]};
				const double len = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
				const double d = (g[0] * r[0] + g[1] * r[1] + g[2] * r[2]) / std::max(len, 1e-9);
				out.viewCos[id] = std::isfinite(d) ? float(std::fabs(d)) : 0.f;
				if (!skipped(id) && std::isfinite(d))
					sum[pick[s]].fetch_add(int32_t(std::lround(d * 64)), std::memory_order_relaxed);
			}
		});
		for (size_t i = 0; i < nRec; ++i)
			vote[i] = float(sum[i].load(std::memory_order_relaxed)) / 64.f;
	}
	else
	{
		std::vector<float> W(3 * nRec), N(3 * nRec), N0, c(nRec);
		for (size_t i = 0; i < nRec; ++i)
			recNormal(i, &N[3 * i], &W[3 * i]);
		N0 = N;
		orientByFreeSpace(W.data(), nRec, N.data(), c.data(), threads, progress);
		for (size_t i = 0; i < nRec; ++i)
		{
			const float d = N[3 * i] * N0[3 * i] + N[3 * i + 1] * N0[3 * i + 1] + N[3 * i + 2] * N0[3 * i + 2];
			const float cnt = i < m ? std::max(1.f, F.m[i].n) : 20.f;
			vote[i] = (d < 0 ? -1.f : 1.f) * c[i] * cnt;
		}
	}
	// the coplanar voxels around settle weak and mixed votes
	std::vector<int8_t> sign(nRec, 1);
	std::atomic<size_t> flips{0};
	parallelFor(m, threads, "zjednotenie znamienok", progress, [&](size_t b, size_t e) {
		size_t f = 0;
		Window win(F, 1);
		for (size_t i = b; i < e; ++i)
		{
			const float* g = &G[3 * i];
			double v = vote[i];
			const auto ballot = [&](uint32_t j) {
				const float d = g[0] * G[3 * size_t(j)] + g[1] * G[3 * size_t(j) + 1] + g[2] * G[3 * size_t(j) + 2];
				if (std::fabs(d) > 0.85f)
					v += d > 0 ? vote[j] : -vote[j];
			};
			if (p.consensus && !sparse[i])
				win.around(i, [&](uint32_t j, int, int, int) { ballot(j); });
			else if (p.consensus)
			{
				// few points: all of the large voxel the plane comes from
				size_t j0 = i;
				for (int l = 0; l < sparse[i]; ++l)
					j0 = L[size_t(l)].parent[j0];
				size_t j1 = j0 + 1;
				for (int l = sparse[i]; l > 0; --l)
					j0 = L[size_t(l)].child[j0], j1 = L[size_t(l)].child[j1];
				for (size_t j = j0; j < j1; ++j)
					ballot(uint32_t(j));
			}
			sign[i] = v < 0 ? -1 : 1;
			f += double(vote[i]) * v < 0;
		}
		flips.fetch_add(f);
	});
	rep.nConsensusFlips = flips.load();
	for (const CylGrid& cg : grids)
	{
		const Level& A = L[cg.level];
		parallelFor(A.size(), threads, "zjednotenie znamienok", progress, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				if (cg.of[i] == kNone)
					continue;
				const Cylinder& y = cyl[cg.of[i]];
				double v = 0;
				A.around(i, 1, [&](uint32_t j, int, int, int) {
					if (cg.of[j] == kNone)
						return;
					float t = 0;
					if (sameAxis(y, cyl[cg.of[j]], t))
						v += vote[offCyl + cg.of[j]];
				});
				sign[offCyl + cg.of[i]] = v < 0 ? -1 : 1;
			}
		});
	}
	std::atomic<size_t> onCyl{0}, unrel{0};
	parallelFor(total, threads, "zápis", progress, [&](size_t b, size_t e) {
		size_t c = 0, u = 0;
		for (size_t s = b; s < e; ++s)
		{
			const uint32_t id = idx[s];
			if (id >= n)
				continue;
			c += pick[s] >= offCyl;
			u += out.reliability[id] < 0.5f;
			if (sign[pick[s]] < 0)
				for (size_t d = 0; d < 3; ++d)
					out.normals[3 * size_t(id) + d] = -out.normals[3 * size_t(id) + d];
		}
		onCyl.fetch_add(c), unrel.fetch_add(u);
	});
	rep.nCylinder = onCyl.load(), rep.nUnreliable = unrel.load();
	stageDone("sign");
	return true;
}

std::vector<float> borderPoints(const float* own, size_t n, const float* other, size_t m, const double shift[3], float strip,
                                const std::function<bool(size_t)>& skipOther, double* overlap)
{
	std::vector<float> out;
	if (overlap)
		*overlap = 0;
	if (!n || !m || !(strip > 0))
		return out;
	double mn[3] = {1e300, 1e300, 1e300}, mx[3] = {-1e300, -1e300, -1e300};
	for (size_t i = 0; i < n; ++i)
		for (int d = 0; d < 3; ++d)
			mn[d] = std::min(mn[d], double(own[3 * i + size_t(d)])), mx[d] = std::max(mx[d], double(own[3 * i + size_t(d)]));
	double dim[3];
	for (int d = 0; d < 3; ++d)
		dim[d] = std::floor((mx[d] - mn[d]) / strip) + 3; // one cell of margin
	const auto cellOf = [&](const double q[3], int64_t& k) {
		k = 0;
		for (int d = 2; d >= 0; --d)
		{
			const double c = std::floor((q[d] - mn[d]) / strip) + 1;
			if (!(c >= 0) || c >= dim[d])
				return false;
			k = k * int64_t(dim[d]) + int64_t(c);
		}
		return true;
	};
	std::vector<int64_t> occ;
	for (size_t i = 0; i < n; ++i)
	{
		const double q[3] = {own[3 * i], own[3 * i + 1], own[3 * i + 2]};
		int64_t k;
		if (cellOf(q, k) && (occ.empty() || occ.back() != k))
			occ.push_back(k);
		if (occ.size() > (size_t(1) << 24) && (occ.size() & (occ.size() - 1)) == 0)
		{
			std::sort(occ.begin(), occ.end());
			occ.erase(std::unique(occ.begin(), occ.end()), occ.end());
		}
	}
	std::sort(occ.begin(), occ.end());
	occ.erase(std::unique(occ.begin(), occ.end()), occ.end());
	const auto has = [&](int64_t k) { return std::binary_search(occ.begin(), occ.end(), k); };
	size_t shared = 0, count = 0;
	int64_t last = -1;
	int state = 0; // of the cell `last`: 0 away, 1 next to the cloud, 2 inside it
	for (size_t i = 0; i < m; ++i)
	{
		if (skipOther && skipOther(i))
			continue;
		++count;
		const double q[3] = {other[3 * i] + shift[0], other[3 * i + 1] + shift[1], other[3 * i + 2] + shift[2]};
		int64_t k;
		if (!cellOf(q, k))
			continue;
		if (k != last)
		{
			last = k;
			state = has(k) ? 2 : 0;
			const int64_t sy = int64_t(dim[0]), sz = sy * int64_t(dim[1]);
			for (int dz = -1; dz <= 1 && !state; ++dz)
				for (int dy = -1; dy <= 1 && !state; ++dy)
					for (int dx = -1; dx <= 1 && !state; ++dx)
						if (has(k + dx + dy * sy + dz * sz))
							state = 1;
		}
		if (!state)
			continue;
		shared += state == 2;
		for (double c : q)
			out.push_back(float(c));
	}
	const double part = count ? double(shared) / double(std::min(count, n)) : 0;
	if (overlap)
		*overlap = part;
	if (part > 0.2)
		out.clear();
	return out;
}
} // namespace slamnrm
