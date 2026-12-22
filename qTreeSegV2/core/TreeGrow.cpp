#include "TreeGrow.h"
#include "SymEigen3.h"
#include "nanoflann.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <map>
#include <numeric>
#include <queue>
#include <sstream>
#include <thread>
#include <unordered_map>

namespace treegrow
{
namespace
{
struct Cancelled {};
struct Node { float x, y, z, h; };
struct Cloud
{
	const std::vector<Node>& p;
	size_t kdtree_get_point_count() const { return p.size(); }
	float kdtree_get_pt(size_t i, size_t d) const { return d == 0 ? p[i].x : d == 1 ? p[i].y : p[i].z; }
	template <class B> bool kdtree_get_bbox(B&) const { return false; }
};
using KD = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, Cloud>, Cloud, 3, uint32_t>;

template <class F> void parallel(size_t n, int threads, F f)
{
	const int nt = threads > 0 ? threads : int(std::max(1u, std::thread::hardware_concurrency()));
	std::atomic<size_t> next{0};
	auto w = [&]() { for (size_t a; (a = next.fetch_add(4096)) < n;) for (size_t i = a; i < std::min(n, a + 4096); ++i) f(i); };
	std::vector<std::thread> t;
	for (int i = 1; i < nt; ++i) t.emplace_back(w);
	w();
	for (auto& x : t) x.join();
}
struct DSU
{
	std::vector<int> p;
	explicit DSU(size_t n) : p(n) { std::iota(p.begin(), p.end(), 0); }
	int find(int a) { while (p[a] != a) a = p[a] = p[p[a]]; return a; }
	bool unite(int a, int b) { a = find(a); b = find(b); if (a == b) return false; p[std::max(a, b)] = std::min(a, b); return true; }
};
inline uint64_t key3(int64_t x, int64_t y, int64_t z) { return (uint64_t(x + (1 << 20)) << 42) | (uint64_t(y + (1 << 20)) << 21) | uint64_t(z + (1 << 20)); }
inline int64_t fl(double v) { return int64_t(std::floor(v)); }

struct Graph // CSR
{
	std::vector<uint32_t> start, to;
	std::vector<float> w;
};

Graph buildGraph(const std::vector<Node>& P, double voxel, int threads)
{
	const size_t n = P.size();
	Cloud cl{P};
	KD kd(3, cl, nanoflann::KDTreeSingleIndexAdaptorParams(16));
	const int K = 13;
	std::vector<uint32_t> nb(n * K, UINT32_MAX);
	const float r2 = 0.45f * 0.45f;
	parallel(n, threads, [&](size_t i) {
		uint32_t id[K]; float d2[K];
		const float q[3] = {P[i].x, P[i].y, P[i].z};
		const size_t m = kd.knnSearch(q, K, id, d2);
		for (size_t j = 0; j < m; ++j) if (id[j] != i && d2[j] < r2) nb[i * K + j] = id[j];
	});
	std::vector<std::pair<uint32_t, uint32_t>> e;
	e.reserve(n * 9);
	for (size_t i = 0; i < n; ++i) for (int j = 0; j < K; ++j)
	{
		const uint32_t b = nb[i * K + j];
		if (b == UINT32_MAX) continue;
		e.push_back({std::min<uint32_t>(uint32_t(i), b), std::max<uint32_t>(uint32_t(i), b)});
	}
	std::vector<uint32_t>().swap(nb);
	// bridges over occlusions: nearest nodes of neighbouring 0.3 m blocks (below also farther)
	const double B = 0.3;
	std::unordered_map<uint64_t, std::vector<uint32_t>> blk;
	blk.reserve(n / 8);
	for (size_t i = 0; i < n; ++i) blk[key3(fl(P[i].x / B), fl(P[i].y / B), fl(P[i].z / B))].push_back(uint32_t(i));
	auto d2 = [&](uint32_t a, uint32_t b) { const float x = P[a].x - P[b].x, y = P[a].y - P[b].y, z = P[a].z - P[b].z; return x * x + y * y + z * z; };
	auto link = [&](const std::vector<uint32_t>& A, const std::vector<uint32_t>& C) {
		uint32_t a = A[A.size() / 2], c = C[0];
		for (int it = 0; it < 3; ++it)
		{
			float b = 1e9f;
			for (uint32_t q : C) if (d2(a, q) < b) { b = d2(a, q); c = q; }
			b = 1e9f;
			for (uint32_t q : A) if (d2(c, q) < b) { b = d2(c, q); a = q; }
		}
		e.push_back({std::min(a, c), std::max(a, c)});
	};
	for (auto& kv : blk)
	{
		const int64_t x = int64_t(kv.first >> 42) - (1 << 20), y = int64_t((kv.first >> 21) & 0x1fffff) - (1 << 20), z = int64_t(kv.first & 0x1fffff) - (1 << 20);
		bool below = false;
		for (int dz = -1; dz <= 1; ++dz) for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx)
		{
			if (!dx && !dy && !dz) continue;
			auto it = blk.find(key3(x + dx, y + dy, z + dz));
			if (it == blk.end()) continue;
			if (dz < 0) below = true;
			if (dz < 0 || (dz == 0 && (dy < 0 || (dy == 0 && dx < 0)))) link(kv.second, it->second);
		}
		for (int dz = -2; dz >= -4 && !below; --dz) for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx)
		{
			auto it = blk.find(key3(x + dx, y + dy, z + dz));
			if (it != blk.end()) { link(kv.second, it->second); below = true; }
		}
	}
	std::sort(e.begin(), e.end());
	e.erase(std::unique(e.begin(), e.end()), e.end());
	Graph g;
	g.start.assign(n + 1, 0);
	for (auto& q : e) { ++g.start[q.first + 1]; ++g.start[q.second + 1]; }
	for (size_t i = 0; i < n; ++i) g.start[i + 1] += g.start[i];
	g.to.resize(e.size() * 2); g.w.resize(e.size() * 2);
	std::vector<uint32_t> at(g.start.begin(), g.start.end() - 1);
	const float v2 = float(voxel * voxel);
	for (auto& q : e)
	{
		const float w = std::max(v2 * 0.5f, d2(q.first, q.second));
		g.to[at[q.first]] = q.second; g.w[at[q.first]++] = w;
		g.to[at[q.second]] = q.first; g.w[at[q.second]++] = w;
	}
	return g;
}

//! flat surfaces: coarse cells with a planar neighbourhood, grown over similar normals
std::vector<uint8_t> flatSurfaces(const std::vector<Node>& P, int threads)
{
	const double C = 0.25;
	std::unordered_map<uint64_t, int> idx;
	std::vector<std::array<int64_t, 3>> cell;
	std::vector<std::array<double, 10>> acc;
	std::vector<int> cellOf(P.size());
	for (size_t i = 0; i < P.size(); ++i)
	{
		const int64_t a = fl(P[i].x / C), b = fl(P[i].y / C), c = fl(P[i].z / C);
		auto it = idx.emplace(key3(a, b, c), int(cell.size()));
		if (it.second) { cell.push_back({a, b, c}); acc.push_back({}); }
		cellOf[i] = it.first->second;
		auto& A = acc[size_t(it.first->second)];
		const double x = P[i].x, y = P[i].y, z = P[i].z;
		const double q[10] = {1, x, y, z, x * x, x * y, x * z, y * y, y * z, z * z};
		for (int k = 0; k < 10; ++k) A[size_t(k)] += q[k];
	}
	const size_t m = cell.size();
	struct Pl { float n[3]; float cx, cy, cz; uint8_t ok; };
	std::vector<Pl> pl(m);
	auto find = [&](int64_t a, int64_t b, int64_t c) { auto it = idx.find(key3(a, b, c)); return it == idx.end() ? -1 : it->second; };
	parallel(m, threads, [&](size_t i) {
		std::array<double, 10> S{};
		for (int dz = -1; dz <= 1; ++dz) for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx)
		{
			const int j = find(cell[i][0] + dx, cell[i][1] + dy, cell[i][2] + dz);
			if (j >= 0) for (size_t k = 0; k < 10; ++k) S[k] += acc[size_t(j)][k];
		}
		Pl& q = pl[i]; q.ok = 0;
		if (S[0] < 25) return;
		const double s = 1 / S[0], x = S[1] * s, y = S[2] * s, z = S[3] * s;
		double M[3][3] = {{S[4] * s - x * x, S[5] * s - x * y, S[6] * s - x * z}, {0, S[7] * s - y * y, S[8] * s - y * z}, {0, 0, S[9] * s - z * z}};
		M[1][0] = M[0][1]; M[2][0] = M[0][2]; M[2][1] = M[1][2];
		double w[3], V[3][3];
		slamnrm::eigenSym3(M, w, V);
		q.ok = w[0] < 0.035 * 0.035 && w[1] > 0.13 * 0.13 && S[0] > 40;
		for (int k = 0; k < 3; ++k) q.n[k] = float(V[k][0]);
		q.cx = float(x); q.cy = float(y); q.cz = float(z);
	});
	DSU ds(m);
	for (size_t i = 0; i < m; ++i) if (pl[i].ok)
		for (int dz = -1; dz <= 1; ++dz) for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx)
		{
			const int j = find(cell[i][0] + dx, cell[i][1] + dy, cell[i][2] + dz);
			if (j <= int(i) || !pl[size_t(j)].ok) continue;
			const Pl &a = pl[i], &b = pl[size_t(j)];
			const float dot = a.n[0] * b.n[0] + a.n[1] * b.n[1] + a.n[2] * b.n[2];
			const float off = std::fabs((b.cx - a.cx) * a.n[0] + (b.cy - a.cy) * a.n[1] + (b.cz - a.cz) * a.n[2]);
			if (std::fabs(dot) > 0.95f && off < 0.05f) ds.unite(int(i), j);
		}
	std::vector<int> cnt(m, 0);
	for (size_t i = 0; i < m; ++i) if (pl[i].ok) ++cnt[size_t(ds.find(int(i)))];
	std::vector<uint8_t> big(m, 0);
	for (size_t i = 0; i < m; ++i) big[i] = pl[i].ok && cnt[size_t(ds.find(int(i)))] >= 20; // ~1.2 m^2
	std::vector<uint8_t> out(P.size(), 0);
	parallel(P.size(), threads, [&](size_t i) {
		const auto& c = cell[size_t(cellOf[i])];
		if (pl[size_t(cellOf[i])].ok) out[i] = 2;
		for (int dz = -2; dz <= 2; ++dz) for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx)
		{
			const int j = find(c[0] + dx, c[1] + dy, c[2] + dz);
			if (j < 0 || !big[size_t(j)]) continue;
			const Pl& q = pl[size_t(j)];
			if (std::fabs((P[i].x - q.cx) * q.n[0] + (P[i].y - q.cy) * q.n[1] + (P[i].z - q.cz) * q.n[2]) < 0.08f) { out[i] = 1; return; }
		}
	});
	return out;
}
} // namespace

Result segment(const float* xyz, size_t n, const float* hag, const uint8_t* ground, const Params& p, const Progress& progress)
{
	Result R;
	std::ostringstream log;
	auto step = [&](const char* s, double f) { if (progress && !progress(s, f)) throw Cancelled{}; };
	try
	{
		// ---------------------------------------------------------------- voxels
		step("Príprava", 0);
		std::vector<std::pair<uint64_t, uint32_t>> k;
		for (size_t i = 0; i < n; ++i)
			if (!ground[i] && hag[i] > 0.12f && hag[i] < 60.f)
				k.push_back({key3(fl(xyz[3 * i] / p.voxel), fl(xyz[3 * i + 1] / p.voxel), fl(xyz[3 * i + 2] / p.voxel)), uint32_t(i)});
		std::sort(k.begin(), k.end());
		std::vector<Node> P;
		std::vector<int32_t> nodeOf(n, -1);
		for (size_t a = 0; a < k.size();)
		{
			size_t b = a; double s[4] = {0, 0, 0, 0};
			for (; b < k.size() && k[b].first == k[a].first; ++b)
			{
				const size_t i = k[b].second;
				s[0] += xyz[3 * i]; s[1] += xyz[3 * i + 1]; s[2] += xyz[3 * i + 2]; s[3] += hag[i];
				nodeOf[i] = int32_t(P.size());
			}
			const double m = double(b - a);
			P.push_back({float(s[0] / m), float(s[1] / m), float(s[2] / m), float(s[3] / m)});
			a = b;
		}
		std::vector<std::pair<uint64_t, uint32_t>>().swap(k);
		const size_t N = P.size();
		R.treeId.assign(n, 0); R.structure.assign(n, 0);
		if (N < 50) { R.ok = true; return R; }
		step("Rovné plochy", 0.1);
		std::vector<uint8_t> flat = flatSurfaces(P, p.threads), planar(N, 0);
		for (size_t i = 0; i < N; ++i) { planar[i] = flat[i] != 0; flat[i] = flat[i] == 1; }
		step("Graf", 0.2);
		const Graph g = buildGraph(P, p.voxel, p.threads);
		std::vector<uint8_t> noise(N, 0);
		log << "Voxely " << N << ", hrany " << g.to.size() / 2 << ", rovné plochy " << std::count(flat.begin(), flat.end(), 1) << "\n";

		// noise in the air: small islands far from everything take no part
		{
			DSU is(N);
			for (size_t i = 0; i < N; ++i) for (uint32_t e = g.start[i]; e < g.start[i + 1]; ++e) if (g.to[e] > i && g.w[e] < 0.3f * 0.3f) is.unite(int(i), int(g.to[e]));
			std::vector<int> c(N, 0);
			for (size_t i = 0; i < N; ++i) ++c[size_t(is.find(int(i)))];
			for (size_t i = 0; i < N; ++i) if (c[size_t(is.find(int(i)))] < 25 && P[i].h > 1.f) noise[i] = 1;
		}
		// ---------------------------------------------------------------- 1. ways to the ground
		step("Kandidáti", 0.4);
		using QE = std::pair<float, uint32_t>;
		std::vector<float> cost(N, 1e30f);
		std::vector<int32_t> par(N, -1);
		std::vector<uint32_t> order; order.reserve(N);
		{
			std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
			for (size_t i = 0; i < N; ++i) if (!flat[i] && P[i].h < 0.35f) { cost[i] = P[i].h * P[i].h; q.push({cost[i], uint32_t(i)}); }
			while (!q.empty())
			{
				const QE t = q.top(); q.pop();
				const uint32_t a = t.second;
				if (t.first > cost[a]) continue;
				order.push_back(a);
				for (uint32_t e = g.start[a]; e < g.start[a + 1]; ++e)
				{
					const uint32_t b = g.to[e];
					if (flat[b]) continue;
					const float c = t.first + g.w[e];
					if (c < cost[b]) { cost[b] = c; par[b] = int32_t(a); q.push({c, b}); }
				}
			}
		}
		// what every node carries: voxels above it and the highest one
		std::vector<float> mass(N, 1.f), hmax(N);
		for (size_t i = 0; i < N; ++i) hmax[i] = noise[i] ? 0.f : P[i].h;
		for (size_t q = order.size(); q-- > 0;)
		{
			const uint32_t a = order[q];
			if (par[a] >= 0) { mass[size_t(par[a])] += mass[a]; hmax[size_t(par[a])] = std::max(hmax[size_t(par[a])], hmax[a]); }
		}
		struct Stem { double x, y, h, m; };
		std::vector<Stem> stems;
		std::vector<int32_t> seed(N, 0);
		std::vector<int32_t> lab(N, 0);
		size_t weak = 0, all = 0;
		// first at 0.8 m, then lower for the trees that fork below it
		for (const double H : {0.8, 0.45})
		{
		const float lo = float(H - 0.2 * H - 0.02), hi = float(H + (H > 0.6 ? 0.3 : 0.17));
		// crossings of the height H that carry something tall
		std::vector<uint32_t> cr;
		for (uint32_t a : order) if (!lab[a] && P[a].h >= H && par[a] >= 0 && P[size_t(par[a])].h < H && hmax[a] >= p.minHeightStem * 0.8 && mass[a] >= 5) cr.push_back(a);
		// ... joined when they pass through one piece of wood (connected in the layer around H)
		DSU slab(N);
		for (size_t i = 0; i < N; ++i) if (P[i].h > lo && P[i].h < hi && !flat[i])
			for (uint32_t e = g.start[i]; e < g.start[i + 1]; ++e)
			{
				const uint32_t b = g.to[e];
				if (b > i && !flat[b] && P[b].h > lo && P[b].h < hi && g.w[e] < 0.13f * 0.13f) slab.unite(int(i), int(b));
			}
		struct Cand { double m = 0, x = 0, y = 0, xx = 0, h = 0; std::vector<uint32_t> c; };
		auto addTo = [&](Cand& c, uint32_t i) {
			const double w = mass[i];
			c.m += w; c.x += w * P[i].x; c.y += w * P[i].y; c.xx += w * (double(P[i].x) * P[i].x + double(P[i].y) * P[i].y);
			c.h = std::max(c.h, double(hmax[i])); c.c.push_back(i);
		};
		std::vector<Cand> cand;
		{
			std::map<int, Cand> cm;
			for (uint32_t i : cr) addTo(cm[slab.find(int(i))], i);
			for (auto& kv : cm)
			{
				Cand& c = kv.second;
				const double X = c.x / c.m, Y = c.y / c.m, sp = std::sqrt(std::max(0.0, c.xx / c.m - X * X - Y * Y));
				if (sp < p.stemSpread) { cand.push_back(std::move(c)); continue; }
				// a wide piece (hedge, shrub around a stem): its ways one by one, 0.25 m clusters
				std::vector<uint32_t> v = c.c;
				std::sort(v.begin(), v.end(), [&](uint32_t a, uint32_t b) { return mass[a] > mass[b]; });
				std::vector<Cand> sub;
				for (uint32_t i : v)
				{
					int best = -1;
					for (size_t q = 0; q < sub.size(); ++q) if (std::hypot(sub[q].x / sub[q].m - P[i].x, sub[q].y / sub[q].m - P[i].y) < 0.3) { best = int(q); break; }
					if (best < 0) { sub.emplace_back(); best = int(sub.size()) - 1; }
					addTo(sub[size_t(best)], i);
				}
				for (auto& q : sub) cand.push_back(std::move(q));
			}
		}
		for (auto& c : cand) { c.x /= c.m; c.y /= c.m; c.xx = std::sqrt(std::max(0.0, c.xx / c.m - c.x * c.x - c.y * c.y)); }
		// stems a hand apart that belong together (thick trunk seen from two sides, two legs)
		std::sort(cand.begin(), cand.end(), [](const Cand& a, const Cand& b) { return a.m > b.m; });
		std::unordered_map<uint64_t, std::vector<uint32_t>> low;
		for (size_t i = 0; i < N; ++i) if (!flat[i] && P[i].h > lo && P[i].h < (H > 0.6 ? 1.4f : hi)) low[key3(fl(P[i].x), fl(P[i].y), 0)].push_back(uint32_t(i));
		for (auto& c : cand)
		{
			if (c.h < p.minHeightStem || c.m < (c.h < 3 ? 60 : 120) || c.xx > p.stemSpread) { ++weak; continue; }
			int same = -1;
			for (size_t q = 0; q < stems.size(); ++q) if (std::hypot(stems[q].x - c.x, stems[q].y - c.y) < 0.45) { same = int(q); break; }
			if (same < 0)
			{
				size_t in = 0, ring = 0;
				for (int dx = -1; dx <= 1; ++dx) for (int dy = -1; dy <= 1; ++dy)
				{
					auto it = low.find(key3(fl(c.x) + dx, fl(c.y) + dy, 0));
					if (it != low.end()) for (uint32_t i : it->second) { const double d = std::hypot(P[i].x - c.x, P[i].y - c.y); in += d < 0.35; ring += d >= 0.35 && d < 0.9; }
				}
				double around = 0;
				for (const auto& q : cand) if (std::hypot(q.x - c.x, q.y - c.y) < 1.2) around += q.m;
				const bool clear = double(ring) < (c.h < p.minHeight ? 0.7 : 1.0) * double(in);          // a stem you can see
				const bool dominant = c.m > 0.6 * around && c.h > 4.0;       // or one way that carries (almost) everything here
				if (!clear && !dominant) { ++weak; continue; }
				stems.push_back({c.x, c.y, c.h, c.m});
				same = int(stems.size()) - 1;
			}
			for (uint32_t i : c.c) seed[i] = same + 1;
		}
		all += cand.size();
		// ---------------------------------------------------------------- 2. growth: the ways of a stem are its tree
		for (uint32_t a : order) if (!lab[a]) lab[a] = seed[a] ? seed[a] : par[a] >= 0 ? lab[size_t(par[a])] : 0;
		// the foot of the stem below the crossing
		for (uint32_t c : cr) if (seed[c]) for (int32_t a = par[c]; a >= 0; a = par[size_t(a)]) lab[size_t(a)] = seed[c];
		}
		log << "Kandidáti pri zemi " << all << ", kmene " << stems.size() << ", nejasné (idú podľa vrcholu) " << weak << "\n";

		// ---------------------------------------------------------------- 3. the rest by its tops
		step("Stromy bez kmeňa", 0.7);
		const double cell = 0.12;
		double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
		for (auto& q : P) { x0 = std::min<double>(x0, q.x); y0 = std::min<double>(y0, q.y); x1 = std::max<double>(x1, q.x); y1 = std::max<double>(y1, q.y); }
		const int NX = int((x1 - x0) / cell) + 1, NY = int((y1 - y0) / cell) + 1;
		auto cellOf = [&](const Node& q) { return size_t(int((q.y - y0) / cell)) * size_t(NX) + size_t(int((q.x - x0) / cell)); };
		std::vector<float> chm(size_t(NX) * size_t(NY), 0.f);
		for (size_t i = 0; i < N; ++i) if (!lab[i] && !flat[i] && !noise[i]) { float& c = chm[cellOf(P[i])]; c = std::max(c, P[i].h); }
		// persistence: flood from the highest cell down; a basin whose top is less prominent joins the higher one
		std::vector<int32_t> basin(chm.size(), -1);
		std::vector<uint32_t> cells;
		for (size_t c = 0; c < chm.size(); ++c) if (chm[c] > 0.5f) cells.push_back(uint32_t(c));
		std::sort(cells.begin(), cells.end(), [&](uint32_t a, uint32_t b) { return chm[a] != chm[b] ? chm[a] > chm[b] : a < b; });
		struct Top { uint32_t c; float h; };
		std::vector<Top> tops;
		std::vector<int> tp;
		auto tf = [&](int a) { while (tp[size_t(a)] != a) a = tp[size_t(a)] = tp[size_t(tp[size_t(a)])]; return a; };
		for (uint32_t c : cells)
		{
			const int i = int(c % uint32_t(NX)), j = int(c / uint32_t(NX));
			int best = -1;
			std::vector<int> around;
			for (int dj = -2; dj <= 2; ++dj) for (int di = -2; di <= 2; ++di)
			{
				const int a = i + di, b = j + dj;
				if (a < 0 || b < 0 || a >= NX || b >= NY) continue;
				const int32_t t = basin[size_t(b) * size_t(NX) + size_t(a)];
				if (t < 0) continue;
				const int r = tf(t);
				if (std::find(around.begin(), around.end(), r) == around.end()) around.push_back(r);
			}
			if (around.empty()) { tops.push_back({c, chm[c]}); tp.push_back(int(tops.size()) - 1); basin[c] = int(tops.size()) - 1; continue; }
			// steepest: the basin whose top is nearest in plan, relative to its height
			double bd = 1e30;
			for (int r : around)
			{
				const Top& t = tops[size_t(r)];
				const double d = std::hypot(double(int(t.c % uint32_t(NX)) - i), double(int(t.c / uint32_t(NX)) - j)) * cell / (0.3 + 0.2 * (t.h - chm[c]));
				if (d < bd) { bd = d; best = r; }
			}
			basin[c] = best;
			for (int r : around) if (r != best)
			{
				const int lo = tops[size_t(r)].h < tops[size_t(best)].h ? r : best, hi = lo == r ? best : r;
				if (tops[size_t(lo)].h - chm[c] < std::max(p.topProminence, 0.11 * tops[size_t(lo)].h)) { tp[size_t(lo)] = hi; if (best == lo) best = hi; }
			}
		}
		const int S = int(stems.size());
		std::vector<int> topId(tops.size(), 0);
		int next = S;
		for (size_t t = 0; t < tops.size(); ++t) if (tf(int(t)) == int(t) && tops[t].h >= p.minHeightStem) topId[t] = ++next;
		for (size_t i = 0; i < N; ++i) if (!lab[i] && !flat[i] && !noise[i])
		{
			const int32_t b = basin[cellOf(P[i])];
			if (b >= 0) lab[i] = topId[size_t(tf(b))];
		}

		// ---------------------------------------------------------------- branches that belong to the neighbour
		// a subtree held by a thin neck but touching another tree all over goes to that tree
		step("Hranice korún", 0.8);
		size_t moved = 0;
		for (int round = 0; round < 3; ++round)
		{
			std::vector<uint32_t> pos(N, UINT32_MAX);
			for (size_t q = 0; q < order.size(); ++q) pos[order[q]] = uint32_t(q);
			// parent inside the same label only
			auto up = [&](uint32_t a) -> int32_t { return par[a] >= 0 && lab[size_t(par[a])] == lab[a] ? par[a] : -1; };
			std::vector<int32_t> depth(N, 0), jump(N, -1); // skew-binary jump pointers for the common ancestor
			for (uint32_t a : order)
			{
				const int32_t q = up(a);
				if (q < 0) { jump[a] = int32_t(a); continue; }
				depth[a] = depth[size_t(q)] + 1;
				const int32_t j = jump[size_t(q)];
				jump[a] = depth[size_t(q)] - depth[size_t(j)] == depth[size_t(j)] - depth[size_t(jump[size_t(j)])] ? jump[size_t(j)] : q;
			}
			auto lca = [&](int32_t a, int32_t b) -> int32_t {
				if (depth[size_t(a)] < depth[size_t(b)]) std::swap(a, b);
				while (depth[size_t(a)] > depth[size_t(b)]) a = depth[size_t(jump[size_t(a)])] >= depth[size_t(b)] ? jump[size_t(a)] : up(uint32_t(a));
				while (a != b)
				{
					if (depth[size_t(a)] == 0) return -1;
					if (jump[size_t(a)] != jump[size_t(b)]) { a = jump[size_t(a)]; b = jump[size_t(b)]; } else { a = up(uint32_t(a)); b = up(uint32_t(b)); }
				}
				return a;
			};
			std::vector<int32_t> inner(N, 0), sz(N, 1);
			std::vector<std::vector<std::pair<int32_t, int32_t>>> ext(N);
			auto put = [](std::vector<std::pair<int32_t, int32_t>>& v, int32_t l, int32_t c) { for (auto& q : v) if (q.first == l) { q.second += c; return; } v.push_back({l, c}); };
			const float touchW = 0.14f * 0.14f;
			for (uint32_t a : order) if (lab[a]) for (uint32_t e = g.start[a]; e < g.start[a + 1]; ++e)
			{
				const uint32_t b = g.to[e];
				if (g.w[e] > touchW || !lab[b]) continue;
				if (lab[b] != lab[a]) { put(ext[a], lab[b], 1); continue; }
				if (b < a || pos[b] == UINT32_MAX) continue;
				const int32_t c = lca(int32_t(a), int32_t(b));
				++inner[a]; ++inner[b];
				if (c >= 0) inner[size_t(c)] -= 2;
			}
			std::vector<int32_t> to(N, 0), whole(size_t(next) + 1, 0);
			for (size_t i = 0; i < N; ++i) ++whole[size_t(lab[i])];
			for (size_t q = order.size(); q-- > 0;)
			{
				const uint32_t a = order[q];
				if (!lab[a]) continue;
				const int32_t u = up(a);
				int32_t bl = 0, bc = 0;
				for (auto& x : ext[a]) if (x.second > bc) { bc = x.second; bl = x.first; }
				// (never the bulk of a tree - its trunk is a thin neck too - and only when it is embedded in the other one)
				if (u >= 0 && sz[a] >= 25 && sz[a] < 0.45 * whole[size_t(lab[a])] && sz[a] < whole[size_t(bl)] && bc > 12 && bc > 0.25 * sz[a] && bc > 2.0 * std::max(1, inner[a])) to[a] = bl;
				if (u >= 0)
				{
					sz[size_t(u)] += sz[a]; inner[size_t(u)] += inner[a];
					auto& D = ext[size_t(u)];
					if (D.size() < ext[a].size()) D.swap(ext[a]);
					for (auto& x : ext[a]) put(D, x.first, x.second);
				}
				std::vector<std::pair<int32_t, int32_t>>().swap(ext[a]);
			}
			size_t ch = 0;
			std::vector<int32_t> nl = lab;
			for (uint32_t a : order) if (lab[a])
			{
				const int32_t u = up(a);
				if (u >= 0 && nl[size_t(u)] != lab[size_t(u)]) nl[a] = nl[size_t(u)]; // moves with its branch
				else if (to[a]) nl[a] = to[a];
				ch += nl[a] != lab[a];
			}
			lab.swap(nl);
			moved += ch;
			if (ch < N / 5000) break;
		}
		log << "Vetvy presunuté k susedovi: " << moved << " voxelov\n";

		// ---------------------------------------------------------------- second check: two trees in one?
		// the tops of every object again; a part with its own clear top is a tree of its own when it
		// goes down to the ground by itself, or when it is too far away to be a branch
		step("Dva stromy v jednom?", 0.83);
		size_t split = 0;
		{
			std::vector<std::vector<uint32_t>> mem(size_t(next) + 1);
			for (size_t i = 0; i < N; ++i) if (lab[i] && !noise[i]) mem[size_t(lab[i])].push_back(uint32_t(i));
			const int n0 = next;
			for (int t = 1; t <= n0; ++t)
			{
				const auto& M = mem[size_t(t)];
				if (M.size() < 600) continue;
				const double c2 = 0.2;
				std::unordered_map<uint64_t, int> id; std::vector<std::array<int64_t, 2>> cc; std::vector<float> top; std::vector<int> of(M.size());
				for (size_t q = 0; q < M.size(); ++q)
				{
					const Node& v = P[M[q]]; const int64_t a = fl(v.x / c2), b = fl(v.y / c2);
					auto it = id.emplace(key3(a, b, 0), int(cc.size()));
					if (it.second) { cc.push_back({a, b}); top.push_back(0); }
					of[q] = it.first->second; top[size_t(of[q])] = std::max(top[size_t(of[q])], v.h);
				}
				std::vector<int> ord(cc.size()), bas(cc.size(), -1), root, peak;
				std::iota(ord.begin(), ord.end(), 0);
				std::sort(ord.begin(), ord.end(), [&](int a, int b) { return top[size_t(a)] != top[size_t(b)] ? top[size_t(a)] > top[size_t(b)] : a < b; });
				auto rf = [&](int a) { while (root[size_t(a)] != a) a = root[size_t(a)]; return a; };
				for (int c : ord)
				{
					std::vector<int> ar;
					for (int dx = -2; dx <= 2; ++dx) for (int dy = -2; dy <= 2; ++dy)
					{
						auto it = id.find(key3(cc[size_t(c)][0] + dx, cc[size_t(c)][1] + dy, 0));
						if (it == id.end() || bas[size_t(it->second)] < 0) continue;
						const int r = rf(bas[size_t(it->second)]);
						if (std::find(ar.begin(), ar.end(), r) == ar.end()) ar.push_back(r);
					}
					if (ar.empty()) { bas[size_t(c)] = int(root.size()); root.push_back(int(root.size())); peak.push_back(c); continue; }
					int best = ar[0]; double bd = 1e30;
					auto dist = [&](int a, int b) { return std::hypot(double(cc[size_t(a)][0] - cc[size_t(b)][0]), double(cc[size_t(a)][1] - cc[size_t(b)][1])) * c2; };
					for (int r : ar) { const double d = dist(peak[size_t(r)], c); if (d < bd) { bd = d; best = r; } }
					bas[size_t(c)] = best;
					for (int r : ar) if (r != best)
					{
						const int lo = top[size_t(peak[size_t(r)])] < top[size_t(peak[size_t(best)])] ? r : best, hi = lo == r ? best : r;
						const double hl = top[size_t(peak[size_t(lo)])];
						if (hl - top[size_t(c)] < std::max(0.8, 0.18 * hl) || dist(peak[size_t(lo)], peak[size_t(hi)]) < std::max(0.8, 0.15 * hl)) { root[size_t(lo)] = hi; if (best == lo) best = hi; }
					}
				}
				std::map<int, std::vector<uint32_t>> part;
				for (size_t q = 0; q < M.size(); ++q) part[rf(bas[size_t(of[q])])].push_back(M[q]);
				if (part.size() < 2) continue;
				// the part with the stem (or the biggest one) keeps the number
				int keep = -1; double kd = 1e30;
				for (auto& kv : part)
				{
					double d = -double(kv.second.size());
					if (t <= S) { d = 1e30; for (uint32_t i : kv.second) if (P[i].h < 1.2f) d = std::min(d, std::hypot(P[i].x - stems[size_t(t - 1)].x, P[i].y - stems[size_t(t - 1)].y)); }
					if (d < kd) { kd = d; keep = kv.first; }
				}
				if (keep < 0) continue;
				const int kp = peak[size_t(keep)];
				for (auto& kv : part)
				{
					if (kv.first == keep || kv.second.size() < 250) continue;
					const int pk = peak[size_t(kv.first)];
					const double h = top[size_t(pk)];
					if (h < p.minHeight) continue;
					std::vector<float> hs; for (uint32_t i : kv.second) hs.push_back(P[i].h);
					std::nth_element(hs.begin(), hs.begin() + long(hs.size() / 50), hs.end());
					const double base = hs[hs.size() / 50];
					const double sx = t <= S ? stems[size_t(t - 1)].x : (double(cc[size_t(kp)][0]) + .5) * c2, sy = t <= S ? stems[size_t(t - 1)].y : (double(cc[size_t(kp)][1]) + .5) * c2;
					const double d = std::hypot((double(cc[size_t(pk)][0]) + .5) * c2 - sx, (double(cc[size_t(pk)][1]) + .5) * c2 - sy);
					if (base < 0.25 * h || d > std::max(3.5, 0.65 * std::max(h, double(top[size_t(kp)]))))
					{
						++next; ++split;
						for (uint32_t i : kv.second) lab[i] = next;
						tops.push_back({0, float(h)});
					}
				}
			}
		}
		log << "Rozdelené zhluky: " << split << " stromov navyše\n";

		// ---------------------------------------------------------------- 4. check of every object
		step("Kontrola", 0.85);
		struct Obj { double m = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0; float h = 0, tx = 0, ty = 0; size_t low = 0; std::vector<float> hs; size_t flatNb = 0, planar = 0, inside = 0, touch = 0; };
		std::vector<Obj> ob(size_t(next) + 1);
		std::unordered_map<uint64_t, float> roof; // highest flat surface of every 0.5 m column
		for (size_t i = 0; i < N; ++i) if (flat[i]) { float& r = roof[key3(fl(P[i].x * 2), fl(P[i].y * 2), 0)]; r = std::max(r, P[i].h); }
		for (size_t i = 0; i < N; ++i) if (lab[i])
		{
			Obj& o = ob[size_t(lab[i])]; const Node& q = P[i];
			o.m += 1; o.x += q.x; o.y += q.y; o.xx += double(q.x) * q.x; o.xy += double(q.x) * q.y; o.yy += double(q.y) * q.y;
			if (!noise[i] && q.h > o.h) { o.h = q.h; o.tx = q.x; o.ty = q.y; }
			o.low += q.h < 1.0f; o.planar += planar[i];
			{ auto it = roof.find(key3(fl(q.x * 2), fl(q.y * 2), 0)); o.inside += it != roof.end() && it->second > q.h + 0.1f; }
			for (uint32_t e = g.start[i]; e < g.start[i + 1]; ++e) if (lab[g.to[e]] && lab[g.to[e]] != lab[i] && g.w[e] < 0.15 * 0.15) { ++o.touch; break; }
			for (uint32_t e = g.start[i]; e < g.start[i + 1]; ++e) if (flat[g.to[e]]) { ++o.flatNb; break; }
		}
		// shape: how much of the footprint is filled down to the ground, how level is the top (hedge: both)
		std::vector<double> fillLow(size_t(next) + 1, 0), level(size_t(next) + 1, 0);
		{
			struct Col { float top = 0; uint8_t bins = 0; };
			std::vector<std::unordered_map<uint64_t, Col>> col(size_t(next) + 1);
			for (size_t i = 0; i < N; ++i) if (lab[i] && !noise[i])
			{
				Col& c = col[size_t(lab[i])][key3(fl(P[i].x * 4), fl(P[i].y * 4), 0)];
				c.top = std::max(c.top, P[i].h);
				if (P[i].h > 0.3f && P[i].h < 1.5f) c.bins |= uint8_t(1 << int((P[i].h - 0.3f) / 0.4f));
			}
			for (int t = 1; t <= next; ++t)
			{
				std::vector<float> v; double f = 0;
				for (auto& kv : col[size_t(t)]) { v.push_back(kv.second.top); const int b = kv.second.bins; f += ((b & 1) + ((b >> 1) & 1) + ((b >> 2) & 1)) >= 2; }
				if (v.empty()) continue;
				std::sort(v.begin(), v.end());
				fillLow[size_t(t)] = f / double(v.size());
				level[size_t(t)] = v[v.size() / 2] / std::max(0.1f, v[v.size() * 95 / 100]);
			}
		}
		// contacts between objects (strong = short edges)
		std::map<std::pair<int, int>, int> touch, touchUp; // touchUp[a,b]: nodes of the upper part of a that touch b
		std::vector<double> upper(size_t(next) + 1, 0);
		for (size_t i = 0; i < N; ++i) if (lab[i]) for (uint32_t e = g.start[i]; e < g.start[i + 1]; ++e)
		{
			const int a = lab[i], b = lab[g.to[e]];
			if (b > a && g.w[e] < 0.15 * 0.15) ++touch[{a, b}];
		}
		for (size_t i = 0; i < N; ++i) if (lab[i] > S && P[i].h > 0.65f * ob[size_t(lab[i])].h)
		{
			++upper[size_t(lab[i])];
			int last = 0;
			for (uint32_t e = g.start[i]; e < g.start[i + 1]; ++e) { const int b = lab[g.to[e]]; if (b && b != lab[i] && b != last && g.w[e] < 0.15 * 0.15) { ++touchUp[{lab[i], b}]; last = b; } }
		}
		std::vector<int> join(size_t(next) + 1);
		std::iota(join.begin(), join.end(), 0);
		std::vector<uint8_t> drop(size_t(next) + 1, 0), unsure(size_t(next) + 1, 0);
		std::vector<std::string> note(size_t(next) + 1);
		size_t dPost = 0, dStruct = 0, dShrub = 0, joined = 0;
		for (int t = 1; t <= next; ++t)
		{
			Obj& o = ob[size_t(t)];
			if (o.m < 1) { drop[size_t(t)] = 1; continue; }
			o.x /= o.m; o.y /= o.m;
			const double cxx = o.xx / o.m - o.x * o.x, cyy = o.yy / o.m - o.y * o.y, cxy = o.xy / o.m - o.x * o.y;
			const double tr = cxx + cyy, dt = std::sqrt(std::max(0.0, (cxx - cyy) * (cxx - cyy) / 4 + cxy * cxy));
			const double L = 3.46 * std::sqrt(std::max(0.0, tr / 2 + dt)), W = 3.46 * std::sqrt(std::max(0.0, tr / 2 - dt));
			const bool isStem = t <= S;
			const bool small = o.h < p.minHeight;
			// a fragment right next to a stem (or to a higher top) is a part of that tree
			if (!isStem)
			{
				int best = 0, bc = 5;
				for (auto& kv : touch)
				{
					const int q = kv.first.first == t ? kv.first.second : kv.first.second == t ? kv.first.first : 0;
					if (!q || kv.second <= bc || drop[size_t(q)] || join[size_t(q)] != q) continue;
					const Obj& b = ob[size_t(q)];
					const bool near = q <= S ? small && b.h < 4.5 && std::hypot(stems[size_t(q - 1)].x - o.x, stems[size_t(q - 1)].y - o.y) < 1.7
					                         : q < t && std::hypot(double(b.tx) - o.tx, double(b.ty) - o.ty) < 0.25 * std::min(o.h, b.h);
					if (near) { bc = kv.second; best = q; }
				}
				if (best) { join[size_t(t)] = best; ++joined; continue; }
			}
			if (small && (o.h < p.minHeightStem || (!isStem && (double(o.touch) > 0.02 * o.m || o.h < 0.9 * L)))) { drop[size_t(t)] = 1; ++dShrub; continue; }
			if (small && !isStem) { unsure[size_t(t)] = 1; note[size_t(t)] = "nízky, bez kmeňa"; }
			if (L > 1.2 && W < 0.5 && W < 0.35 * L) { drop[size_t(t)] = 1; ++dStruct; note[size_t(t)] = "plot"; continue; }
			const bool longish = L > 1.4 && (W < 0.6 * L || (!isStem && o.h < L));
			if (o.h < 7.0 && ((longish && fillLow[size_t(t)] > 0.55 && level[size_t(t)] > 0.74) || (W < 1.4 && L > 2.0 * W && L > 1.8 && fillLow[size_t(t)] > 0.3 && level[size_t(t)] > 0.74))) { drop[size_t(t)] = 1; ++dShrub; note[size_t(t)] = "živý plot / húština"; continue; }
			if (!isStem && fillLow[size_t(t)] > 0.5 && level[size_t(t)] > 0.66) { unsure[size_t(t)] = 1; note[size_t(t)] = "krík?"; }
			if (double(o.inside) > 0.45 * o.m) { drop[size_t(t)] = 1; ++dStruct; continue; }
			if (isStem && L > 2.5 * W && W < 4.0 && L > 1.2 * o.h) { drop[size_t(t)] = 1; ++dShrub; note[size_t(t)] = "pás"; continue; }
			if (L < 0.4 || o.m < (small ? 60 : 200)) { // a post, a lamp, a wire
				drop[size_t(t)] = 1; ++dPost; continue; }
			if (double(o.flatNb) > 0.10 * o.m || double(o.planar) > 0.25 * o.m) { drop[size_t(t)] = 1; ++dStruct; continue; }
			if (!isStem)
			{
				// a piece of a crown: hangs in the air next to a tree with a stem
				const bool hangs = double(o.low) < 0.01 * o.m;
				int best = 0, bc = 0;
				for (auto& kv : touch)
				{
					const int other = kv.first.first == t ? kv.first.second : kv.first.second == t ? kv.first.first : 0;
					if (other && other <= S && kv.second > bc) { bc = kv.second; best = other; }
				}
				for (auto it = touchUp.lower_bound({t, 0}); it != touchUp.end() && it->first.first == t; ++it)
					if (it->first.second <= S && it->second > 0.1 * upper[size_t(t)] && ob[size_t(it->first.second)].h > o.h + 0.2) { best = it->first.second; bc = -1; }
				if ((hangs && best && bc > 10) || bc < 0) { join[size_t(t)] = best; ++joined; continue; }
				if (L > 3.0 * W && W < 2.0) { drop[size_t(t)] = 1; ++dShrub; note[size_t(t)] = "pás"; continue; }
				if (o.h < 0.8 * L) { drop[size_t(t)] = 1; ++dShrub; continue; } // lower than wide: a shrub
				if (hangs) { unsure[size_t(t)] = 1; note[size_t(t)] = "spodok nenaskenovaný"; }
			}
		}
		log << "Zamietnuté: tyče " << dPost << ", stavby " << dStruct << ", kríky " << dShrub << "; pripojené časti korún " << joined << "\n";
		std::vector<int> fin(size_t(next) + 1, 0);
		for (int t = 1; t <= next; ++t) if (!drop[size_t(t)] && join[size_t(t)] == t)
		{
			Tree T; T.id = int(R.trees.size()) + 1; fin[size_t(t)] = T.id;
			const Obj& o = ob[size_t(t)];
			T.kind = t <= S ? K_STEM : K_TOP;
			T.x = t <= S ? stems[size_t(t - 1)].x : o.tx; T.y = t <= S ? stems[size_t(t - 1)].y : o.ty;
			T.height = o.h; T.uncertain = unsure[size_t(t)]; T.note = note[size_t(t)]; T.voxels = size_t(o.m);
			R.trees.push_back(T);
		}
		for (int t = 1; t <= next; ++t) if (join[size_t(t)] != t) fin[size_t(t)] = fin[size_t(join[size_t(t)])];
		if (getenv("TG_DEBUG")) for (int t = 1; t <= next; ++t) { const Obj& O = ob[size_t(t)]; const double A = O.xx / O.m - O.x * O.x, B = O.yy / O.m - O.y * O.y, C = O.xy / O.m - O.x * O.y, D = std::sqrt((A - B) * (A - B) / 4 + C * C); fprintf(stderr, "%d>%d drop %d L %.1f W %.1f fill %.2f lev %.2f in %.2f touch %.2f m %.0f h %.1f flat %.3f planar %.3f at %.1f %.1f\n", t, fin[size_t(t)], int(drop[size_t(t)]), 3.46 * std::sqrt(std::max(0.0, (A + B) / 2 + D)), 3.46 * std::sqrt(std::max(0.0, (A + B) / 2 - D)), fillLow[size_t(t)], level[size_t(t)], double(ob[size_t(t)].inside) / ob[size_t(t)].m, double(ob[size_t(t)].touch) / ob[size_t(t)].m, ob[size_t(t)].m, double(ob[size_t(t)].h), double(ob[size_t(t)].flatNb) / ob[size_t(t)].m, double(ob[size_t(t)].planar) / ob[size_t(t)].m, ob[size_t(t)].x, ob[size_t(t)].y); }
		for (size_t i = 0; i < n; ++i) if (nodeOf[i] >= 0) { R.treeId[i] = fin[size_t(lab[size_t(nodeOf[i])])]; R.structure[i] = flat[size_t(nodeOf[i])]; }
		size_t ns = 0; for (auto& t : R.trees) ns += t.kind == K_STEM;
		log << "Stromy " << R.trees.size() << " (z kmeňa " << ns << ", podľa vrcholu " << R.trees.size() - ns << ")\n";
		R.log = log.str(); R.ok = true;
	}
	catch (const Cancelled&) { R.error = "cancelled"; }
	catch (const std::bad_alloc&) { R.error = "not enough memory"; }
	return R;
}
} // namespace treegrow
