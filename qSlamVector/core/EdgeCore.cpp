#include "EdgeCore.h"

#include "SymEigen3.h"
#include "Parallel.h"
#include "nanoflann.hpp"

#include <cstdio>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <mutex>
#include <thread>

namespace edgecore
{
namespace
{

struct PtsAdaptor
{
	const float* p = nullptr;
	size_t n = 0;
	inline size_t kdtree_get_point_count() const { return n; }
	inline float kdtree_get_pt(size_t i, size_t d) const { return p[3 * i + d]; }
	template <class BBOX> bool kdtree_get_bbox(BBOX&) const { return false; }
};
using KDTree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, PtsAdaptor>, PtsAdaptor, 3, uint32_t>;

constexpr double kPi = 3.14159265358979323846;

inline double dot3(const double a[3], const double b[3])
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

//! running sums of coordinates relative to an origin -> centroid / covariance at any time
struct Moments
{
	double o[3] = {0, 0, 0};
	double s1[3] = {0, 0, 0};
	double s2[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
	size_t n = 0;
	void add(const float* p)
	{
		const double v[3] = {p[0] - o[0], p[1] - o[1], p[2] - o[2]};
		for (int r = 0; r < 3; ++r)
		{
			s1[r] += v[r];
			for (int c = r; c < 3; ++c)
				s2[r][c] += v[r] * v[c];
		}
		++n;
	}
	//! plane through the centroid; normal oriented like `ref`; returns false if degenerate
	bool fit(double nOut[3], double cOut[3], const double ref[3]) const
	{
		if (n < 3)
			return false;
		const double inv = 1.0 / double(n);
		double m[3] = {s1[0] * inv, s1[1] * inv, s1[2] * inv};
		double C[3][3];
		for (int r = 0; r < 3; ++r)
			for (int c = r; c < 3; ++c)
			{
				C[r][c] = s2[r][c] * inv - m[r] * m[c];
				C[c][r] = C[r][c];
			}
		double w[3], V[3][3];
		slamnrm::eigenSym3(C, w, V);
		double nn[3] = {V[0][0], V[1][0], V[2][0]};
		const double len = std::sqrt(dot3(nn, nn));
		if (!(len > 0))
			return false;
		for (int k = 0; k < 3; ++k)
			nn[k] /= len;
		if (dot3(nn, ref) < 0)
			for (int k = 0; k < 3; ++k)
				nn[k] = -nn[k];
		for (int k = 0; k < 3; ++k)
		{
			nOut[k] = nn[k];
			cOut[k] = m[k] + o[k];
		}
		return true;
	}
};

} // namespace

double Segment::length() const
{
	const double d[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
	return std::sqrt(dot3(d, d));
}

// ===================================================================================== Index
struct Index::Impl
{
	std::vector<float> xyz, nrm;
	float spacing = 0;
	PtsAdaptor ad;
	std::unique_ptr<KDTree> tree;
	std::vector<uint8_t> ground;
	// normals computed only where asked (the cloud has none): every point a query returns gets its own
	bool lazyN = false;
	std::vector<uint8_t> nDone;
	std::mutex nMutex;
	void ensureNormals(const uint32_t* ids, size_t m)
	{
		std::lock_guard<std::mutex> lock(nMutex);
		const size_t k = 16;
		uint32_t nb[16];
		float d2[16];
		for (size_t j = 0; j < m; ++j)
		{
			const uint32_t i = ids[j];
			if (nDone[i])
				continue;
			nDone[i] = 1;
			const size_t c = tree->knnSearch(&xyz[3 * size_t(i)], k, nb, d2);
			double mc[3] = {0, 0, 0};
			for (size_t q = 0; q < c; ++q)
				for (int a = 0; a < 3; ++a)
					mc[a] += xyz[3 * size_t(nb[q]) + a];
			for (double& v : mc)
				v /= double(std::max<size_t>(c, 1));
			double C[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
			for (size_t q = 0; q < c; ++q)
			{
				double r[3];
				for (int a = 0; a < 3; ++a)
					r[a] = xyz[3 * size_t(nb[q]) + a] - mc[a];
				for (int a = 0; a < 3; ++a)
					for (int b = 0; b < 3; ++b)
						C[a][b] += r[a] * r[b];
			}
			double w[3], V[3][3];
			slamnrm::eigenSym3(C, w, V);
			for (int a = 0; a < 3; ++a)
				nrm[3 * size_t(i) + size_t(a)] = float(V[a][0]);
		}
	}
};

Index::Index()
    : d(new Impl)
{
}

Index::~Index() = default;

bool Index::build(const float* xyz, const float* normals, size_t n, float spacing, int threads)
{
	if (!xyz || !normals || n < 3)
		return false;
	try
	{
		d->xyz.assign(xyz, xyz + 3 * n);
		d->nrm.assign(normals, normals + 3 * n);
	}
	catch (const std::bad_alloc&)
	{
		return false;
	}
	d->spacing = spacing;
	d->ad = PtsAdaptor{d->xyz.data(), n};
	const unsigned nt = threads > 0 ? unsigned(threads) : std::max(1u, std::thread::hardware_concurrency());
	d->tree.reset(new KDTree(3, d->ad, nanoflann::KDTreeSingleIndexAdaptorParams(16, nanoflann::KDTreeSingleIndexAdaptorFlags::None, nt)));
	d->tree->buildIndex();
	return true;
}

void Index::estimateNormals(int k, int threads)
{
	const size_t n = d->ad.n;
	if (!d->tree || n < size_t(k))
		return;
	d->nrm.assign(3 * n, 0.f);
	const unsigned nt = threads > 0 ? unsigned(threads) : std::max(1u, std::thread::hardware_concurrency());
	std::vector<std::thread> pool;
	for (unsigned t = 0; t < nt; ++t)
		pool.emplace_back([&, t]() {
			std::vector<uint32_t> idx(static_cast<size_t>(k));
			std::vector<float> d2(static_cast<size_t>(k));
			for (size_t i = t; i < n; i += nt)
			{
				const float* P = d->xyz.data() + 3 * i;
				const size_t m = d->tree->knnSearch(P, size_t(k), idx.data(), d2.data());
				double c[3] = {0, 0, 0};
				for (size_t j = 0; j < m; ++j)
					for (int a = 0; a < 3; ++a)
						c[a] += d->xyz[3 * size_t(idx[j]) + a];
				for (double& v : c)
					v /= double(std::max<size_t>(m, 1));
				double C[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
				for (size_t j = 0; j < m; ++j)
				{
					double r[3];
					for (int a = 0; a < 3; ++a)
						r[a] = d->xyz[3 * size_t(idx[j]) + a] - c[a];
					for (int a = 0; a < 3; ++a)
						for (int b = 0; b < 3; ++b)
							C[a][b] += r[a] * r[b];
				}
				double w[3], V[3][3];
				slamnrm::eigenSym3(C, w, V);
				// the smallest eigenvector (eigenSym3: ascending order)
				for (int a = 0; a < 3; ++a)
					d->nrm[3 * i + size_t(a)] = float(V[a][0]);
			}
		});
	for (auto& th : pool)
		th.join();
}

size_t Index::size() const
{
	return d->ad.n;
}
float Index::spacing() const
{
	return d->spacing;
}
const float* Index::xyz() const
{
	return d->xyz.data();
}
const float* Index::normals() const
{
	return d->nrm.data();
}

uint32_t Index::nearest(const float P[3]) const
{
	uint32_t i = 0;
	float d2 = 0;
	d->tree->knnSearch(P, 1, &i, &d2);
	if (d->lazyN)
		d->ensureNormals(&i, 1);
	return i;
}

void Index::enableLazyNormals()
{
	const size_t n = d->ad.n;
	d->nrm.assign(3 * n, 0.f);
	d->nDone.assign(n, 0);
	d->lazyN = true;
}

bool Index::lazyNormals() const
{
	return d->lazyN;
}

void Index::radius(const float P[3], float r, std::vector<uint32_t>& out) const
{
	out.clear();
	std::vector<nanoflann::ResultItem<uint32_t, float>> res;
	nanoflann::SearchParameters sp;
	sp.sorted = false;
	d->tree->radiusSearch(P, r * r, res, sp);
	out.reserve(res.size());
	for (const auto& q : res)
		out.push_back(q.first);
	if (d->lazyN)
		d->ensureNormals(out.data(), out.size());
}

void Index::setGround(std::vector<uint8_t> flags)
{
	if (flags.size() == size())
		d->ground = std::move(flags);
	else
		d->ground.clear();
}

bool Index::hasGround() const
{
	return !d->ground.empty();
}

bool Index::isGround(uint32_t i) const
{
	return i < d->ground.size() && d->ground[i] != 0;
}

// ===================================================================================== growing
namespace
{

struct Grower
{
	const Index& index;
	const KDTree& tree;
	const GrowParams& p;
	const float* X;
	const float* Nn;
	double cosA, cosWide, localTol, maxR2;
	float step;
	std::vector<nanoflann::ResultItem<uint32_t, float>> res;
	nanoflann::SearchParameters sp;

	Grower(const Index& idx, const KDTree& t, const GrowParams& gp)
	    : index(idx)
	    , tree(t)
	    , p(gp)
	    , X(idx.xyz())
	    , Nn(idx.normals())
	{
		cosA = std::cos(double(p.angleDeg) * kPi / 180.0);
		cosWide = std::cos(std::min(80.0, 3.0 * double(p.angleDeg)) * kPi / 180.0);
		localTol = std::max(0.003, double(p.distTol) / 4.0);
		maxR2 = p.maxRange > 0 ? double(p.maxRange) * p.maxRange : std::numeric_limits<double>::infinity();
		step = p.stepRadius > 0 ? p.stepRadius : std::max(0.01f, 3.0f * idx.spacing());
		sp.sorted = false;
	}
	bool normalOk(uint32_t j, const double n[3]) const
	{
		const double dd = Nn[3 * j] * n[0] + Nn[3 * j + 1] * n[1] + Nn[3 * j + 2] * n[2];
		return p.signedNormals ? dd > cosA : std::fabs(dd) > cosA;
	}

	//! the click may land on an edge or a stray point -> the DOMINANT surface around it
	//! (distance-weighted vote of the neighbours' normals) and its nearest point; keeps the clicked
	//! point's own surface unless it is clearly an outlier there
	uint32_t dominantSeed(const float click[3])
	{
		uint32_t seed = index.nearest(click);
		const float r0 = std::max(2.0f * step, 0.05f);
		const double sig2 = double(r0) * r0 / 16.0;
		tree.radiusSearch(X + 3 * size_t(seed), r0 * r0, res, sp);
		size_t bestK = res.size(), selfK = res.size();
		double bestW = -1, selfW = 0;
		for (size_t a = 0; a < res.size(); ++a)
		{
			if (res[a].first == seed)
				selfK = a;
			const float* na = Nn + 3 * size_t(res[a].first);
			const double nad[3] = {na[0], na[1], na[2]};
			double w = 0;
			for (size_t b = 0; b < res.size(); ++b)
				if (normalOk(res[b].first, nad))
					w += std::exp(-double(res[b].second) / (2 * sig2));
			if (w > bestW)
				bestW = w, bestK = a;
			if (a == selfK)
				selfW = w;
		}
		if (selfK < res.size() && selfW >= 0.5 * bestW)
			return seed;
		if (bestK >= res.size())
			return seed;
		const float* nb = Nn + 3 * size_t(res[bestK].first);
		const double nbd[3] = {nb[0], nb[1], nb[2]};
		float bestD = std::numeric_limits<float>::max();
		for (const auto& r : res)
		{
			if (!normalOk(r.first, nbd))
				continue;
			const float* Q = X + 3 * size_t(r.first);
			const float dx = Q[0] - click[0], dy = Q[1] - click[1], dz = Q[2] - click[2];
			const float d2 = dx * dx + dy * dy + dz * dz;
			if (d2 < bestD)
				bestD = d2, seed = r.first;
		}
		return seed;
	}

	//! breadth-first growth from `seed` over points not yet `taken` (marked as they are added);
	//! the plane is refitted whenever the region has grown by half. Returns the members, n / c = plane.
	std::vector<uint32_t> grow(uint32_t seed, std::vector<uint8_t>& taken, double n[3], double c[3])
	{
		const float* S = X + 3 * size_t(seed);
		double nSeed[3] = {Nn[3 * seed], Nn[3 * seed + 1], Nn[3 * seed + 2]};
		const double l = std::sqrt(dot3(nSeed, nSeed));
		if (!(l > 0.5))
			return {};
		for (double& v : nSeed)
			v /= l;
		for (int k = 0; k < 3; ++k)
			n[k] = nSeed[k], c[k] = S[k];
		{
			// initial plane: seed neighbourhood with an agreeing normal
			Moments mo;
			mo.o[0] = S[0], mo.o[1] = S[1], mo.o[2] = S[2];
			const float r0 = std::max(step, 0.10f);
			tree.radiusSearch(S, r0 * r0, res, sp);
			for (const auto& r : res)
				if (normalOk(r.first, nSeed))
					mo.add(X + 3 * size_t(r.first));
			if (mo.n >= 10)
				mo.fit(n, c, nSeed);
		}
		std::vector<uint32_t> queue;
		queue.reserve(1024);
		Moments mo;
		mo.o[0] = S[0], mo.o[1] = S[1], mo.o[2] = S[2];
		queue.push_back(seed);
		taken[seed] = 1;
		mo.add(S);
		size_t nextRefit = 32;
		const float step2 = step * step;
		for (size_t head = 0; head < queue.size(); ++head)
		{
			if (p.maxPoints && queue.size() >= p.maxPoints)
				break;
			const float* P = X + 3 * size_t(queue[head]);
			tree.radiusSearch(P, step2, res, sp);
			for (const auto& r : res)
			{
				const uint32_t j = r.first;
				if (taken[j])
					continue;
				const float* Q = X + 3 * size_t(j);
				if (p.followShape)
				{
					// smooth growth: tangent plane of the point we come from, normals continuous, and
					// never more than 3x the angle away from the overall plane (no creeping round corners)
					const float* np = Nn + 3 * size_t(queue[head]);
					const double npd[3] = {np[0], np[1], np[2]};
					const double dist = std::fabs((Q[0] - P[0]) * npd[0] + (Q[1] - P[1]) * npd[1] + (Q[2] - P[2]) * npd[2]);
					if (dist > localTol || !normalOk(j, npd))
						continue;
					const double dg = Nn[3 * j] * n[0] + Nn[3 * j + 1] * n[1] + Nn[3 * j + 2] * n[2];
					if ((p.signedNormals ? dg : std::fabs(dg)) < cosWide)
						continue;
				}
				else
				{
					const double dist = std::fabs((Q[0] - c[0]) * n[0] + (Q[1] - c[1]) * n[1] + (Q[2] - c[2]) * n[2]);
					if (dist > p.distTol || !normalOk(j, n))
						continue;
				}
				if (p.maxRange > 0)
				{
					const double dx = Q[0] - S[0], dy = Q[1] - S[1], dz = Q[2] - S[2];
					if (dx * dx + dy * dy + dz * dz > maxR2)
						continue;
				}
				taken[j] = 1;
				queue.push_back(j);
				mo.add(Q);
			}
			if (mo.n >= nextRefit)
			{
				double nn[3], cc[3];
				if (mo.fit(nn, cc, n))
					for (int k = 0; k < 3; ++k)
						n[k] = nn[k], c[k] = cc[k];
				nextRefit = mo.n + mo.n / 2;
			}
		}
		double nn[3], cc[3];
		if (mo.fit(nn, cc, n))
			for (int k = 0; k < 3; ++k)
				n[k] = nn[k], c[k] = cc[k];
		return queue;
	}
};

//! final plane of a member set: fit, then (rigid planes only) drop residuals above 3 x RMS and refit
Plane finalizePlane(const float* X, std::vector<uint32_t>&& members, const double nRef[3], bool followShape)
{
	Plane out;
	if (members.size() < 30)
	{
		out.error = "plane too small";
		out.members = std::move(members);
		return out;
	}
	double n[3] = {nRef[0], nRef[1], nRef[2]}, c[3];
	{
		Moments m;
		const float* O = X + 3 * size_t(members[0]);
		m.o[0] = O[0], m.o[1] = O[1], m.o[2] = O[2];
		for (uint32_t j : members)
			m.add(X + 3 * size_t(j));
		if (!m.fit(n, c, nRef))
		{
			out.error = "plane too small";
			return out;
		}
	}
	auto rmsOf = [&](const std::vector<uint32_t>& v) {
		double ss = 0;
		for (uint32_t j : v)
		{
			const float* Q = X + 3 * size_t(j);
			const double r = (Q[0] - c[0]) * n[0] + (Q[1] - c[1]) * n[1] + (Q[2] - c[2]) * n[2];
			ss += r * r;
		}
		return v.empty() ? 0.0 : std::sqrt(ss / double(v.size()));
	};
	const double rms0 = rmsOf(members);
	if (followShape)
	{
		// a bent surface is kept whole (the trace needs it); the plane is just its best fit
		out.rms = rms0;
		for (int k = 0; k < 3; ++k)
			out.n[k] = n[k], out.c[k] = c[k];
		out.members = std::move(members);
		out.ok = true;
		return out;
	}
	Moments m2;
	m2.o[0] = c[0], m2.o[1] = c[1], m2.o[2] = c[2];
	std::vector<uint32_t> inl;
	inl.reserve(members.size());
	for (uint32_t j : members)
	{
		const float* Q = X + 3 * size_t(j);
		const double r = (Q[0] - c[0]) * n[0] + (Q[1] - c[1]) * n[1] + (Q[2] - c[2]) * n[2];
		if (std::fabs(r) <= 3.0 * rms0 + 1e-6)
		{
			inl.push_back(j);
			m2.add(Q);
		}
	}
	double nn[3], cc[3];
	if (m2.fit(nn, cc, n))
		for (int k = 0; k < 3; ++k)
			n[k] = nn[k], c[k] = cc[k];
	out.rms = rmsOf(inl);
	for (int k = 0; k < 3; ++k)
		out.n[k] = n[k], out.c[k] = c[k];
	out.members = std::move(inl);
	out.ok = true;
	return out;
}

} // namespace

Plane growPlane(const Index& index, const float seedXYZ[3], const GrowParams& p)
{
	if (index.size() < 3)
	{
		Plane out;
		out.error = "empty index";
		return out;
	}
	Grower g(index, *index.d->tree, p);
	const uint32_t seed = g.dominantSeed(seedXYZ);
	std::vector<uint8_t> taken(index.size(), 0);
	double n[3], c[3];
	std::vector<uint32_t> members = g.grow(seed, taken, n, c);
	if (members.empty())
	{
		Plane out;
		out.error = "seed has no normal";
		return out;
	}
	return finalizePlane(index.xyz(), std::move(members), n, p.followShape);
}

// ===================================================================================== segmentation
bool Segmentation::valid() const
{
	return !label.empty();
}

size_t Segmentation::regionCount() const
{
	return offsets.empty() ? 0 : offsets.size() - 1;
}

namespace
{
//! The working cloud in cubic cells of 4/3 of the growth step (8 cm for a 2 cm cloud). A cell whose points form one
//! small flat patch is taken into a region as a whole, so large walls and floors are walked cell by cell; everything
//! else (edges, reveals, vegetation) still goes point by point. No point is dropped: the members of a region are the
//! same points of the working cloud, the plane of a region is fitted to all of them.
struct FlatCells
{
	std::vector<uint32_t> id;     //!< sorted position -> working point
	std::vector<float> x, n;      //!< positions, normals in the sorted order
	std::vector<uint32_t> cellOf; //!< cell of a sorted position
	std::vector<uint32_t> start;  //!< cell c = sorted positions start[c] .. start[c + 1]
	std::vector<uint8_t> flat;
	std::vector<uint32_t> nbStart, nb; //!< occupied neighbours of a cell (up to 26)
	size_t size() const { return flat.size(); }

	void build(const Index& index, const GrowParams& p, float step, int threads)
	{
		const size_t m = index.size();
		const float* X = index.xyz();
		const float* N = index.normals();
		float lo[3] = {X[0], X[1], X[2]};
		for (size_t i = 0; i < m; ++i)
			for (int d = 0; d < 3; ++d)
				lo[d] = std::min(lo[d], X[3 * i + size_t(d)]);
		const double inv = 0.75 / double(step);
		std::vector<std::pair<uint64_t, uint32_t>> kv(m);
		slamkit::parallelFor(m, threads, "cells", {}, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				uint64_t k[3];
				for (int d = 0; d < 3; ++d)
					k[d] = (uint64_t((double(X[3 * i + size_t(d)]) - lo[d]) * inv) + 1) & 0x1FFFFF; // + 1: room for the neighbour below
				kv[i] = {(k[0] << 42) | (k[1] << 21) | k[2], uint32_t(i)};
			}
		});
		// sort in parts, then merge them pairwise
		std::vector<size_t> cut;
		const size_t parts = size_t(std::max(1, threads));
		for (size_t t = 0; t <= parts; ++t)
			cut.push_back(m * t / parts);
		auto at = [&kv](size_t i) { return kv.begin() + std::ptrdiff_t(i); };
		{
			std::vector<std::thread> pool;
			for (size_t t = 0; t < parts; ++t)
				pool.emplace_back([&, t]() { std::sort(at(cut[t]), at(cut[t + 1])); });
			for (auto& th : pool)
				th.join();
		}
		while (cut.size() > 2)
		{
			std::vector<size_t> next(1, 0);
			std::vector<std::thread> pool;
			for (size_t t = 0; t + 1 < cut.size(); t += 2)
			{
				const size_t e = t + 2 < cut.size() ? cut[t + 2] : cut[t + 1];
				if (t + 2 < cut.size())
					pool.emplace_back([&at, a = cut[t], b = cut[t + 1], e]() { std::inplace_merge(at(a), at(b), at(e)); });
				next.push_back(e);
			}
			for (auto& th : pool)
				th.join();
			cut.swap(next);
		}
		id.resize(m), x.resize(3 * m), n.resize(3 * m), cellOf.resize(m);
		std::vector<uint64_t> key;
		start.clear();
		for (size_t i = 0; i < m; ++i)
		{
			if (i == 0 || kv[i].first != kv[i - 1].first)
				start.push_back(uint32_t(i)), key.push_back(kv[i].first);
			cellOf[i] = uint32_t(key.size() - 1);
		}
		start.push_back(uint32_t(m));
		slamkit::parallelFor(m, threads, "cells", {}, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				id[i] = kv[i].second;
				for (size_t d = 0; d < 3; ++d)
					x[3 * i + d] = X[3 * size_t(id[i]) + d], n[3 * i + d] = N[3 * size_t(id[i]) + d];
			}
		});
		std::vector<std::pair<uint64_t, uint32_t>>().swap(kv);
		const size_t nc = key.size();
		flat.assign(nc, 0);
		const double cosA = std::cos(0.5 * double(p.angleDeg) * kPi / 180.0), tol = std::max(0.003, double(p.distTol) / 4.0);
		std::vector<uint32_t> nb26(26 * nc);
		std::vector<uint8_t> nbCount(nc, 0);
		slamkit::parallelFor(nc, threads, "cells", {}, [&](size_t b, size_t e) {
			for (size_t c = b; c < e; ++c)
			{
				// one patch: normals within half of the growth angle of their mean, points in its plane
				const uint32_t s = start[c], t = start[c + 1];
				if (t - s >= 6)
				{
					double mn[3] = {0, 0, 0}, mc[3] = {0, 0, 0};
					for (uint32_t i = s; i < t; ++i)
						for (size_t d = 0; d < 3; ++d)
							mn[d] += n[3 * size_t(i) + d], mc[d] += x[3 * size_t(i) + d];
					const double l = std::sqrt(dot3(mn, mn));
					bool ok = l > 0;
					for (int d = 0; d < 3 && ok; ++d)
						mn[d] /= l, mc[d] /= double(t - s);
					for (uint32_t i = s; i < t && ok; ++i)
					{
						const float *q = &x[3 * size_t(i)], *nq = &n[3 * size_t(i)];
						ok = nq[0] * mn[0] + nq[1] * mn[1] + nq[2] * mn[2] > cosA &&
						     std::fabs((q[0] - mc[0]) * mn[0] + (q[1] - mc[1]) * mn[1] + (q[2] - mc[2]) * mn[2]) <= tol;
					}
					flat[c] = ok;
				}
				// neighbours: three cells above each other follow in the order of the keys
				for (int dx = -1; dx <= 1; ++dx)
					for (int dy = -1; dy <= 1; ++dy)
					{
						const uint64_t k0 = key[c] + (uint64_t(int64_t(dx)) << 42) + (uint64_t(int64_t(dy)) << 21) - 1;
						for (size_t r = size_t(std::lower_bound(key.begin(), key.end(), k0) - key.begin()); r < nc && key[r] <= k0 + 2; ++r)
							if (r != c)
								nb26[26 * c + nbCount[c]++] = uint32_t(r);
					}
			}
		});
		nbStart.assign(nc + 1, 0);
		for (size_t c = 0; c < nc; ++c)
			nbStart[c + 1] = nbStart[c] + nbCount[c];
		nb.resize(nbStart[nc]);
		for (size_t c = 0; c < nc; ++c)
			std::copy_n(nb26.begin() + std::ptrdiff_t(26 * c), nbCount[c], nb.begin() + std::ptrdiff_t(nbStart[c]));
	}
};
} // namespace

bool segment(const Index& index, const GrowParams& p, Segmentation& seg, const std::function<bool(double)>& progress)
{
	seg = Segmentation{};
	const size_t m = index.size();
	if (m < 3)
		return false;
	GrowParams gp = p;
	gp.maxRange = 0; // a region is the whole surface; the range is applied per click
	Grower g(index, *index.d->tree, gp);
	const int threads = int(std::max(1u, std::thread::hardware_concurrency()));
	FlatCells F;
	F.build(index, gp, g.step, threads);
	const float *X = F.x.data(), *Nn = F.n.data();
	const float step2 = g.step * g.step;

	std::vector<uint8_t> taken(m, 0), tried(m, 0);
	std::vector<uint8_t> whole(F.flat); // the cell can still be taken as a whole
	std::vector<uint32_t> regionStart(1, 0), members; // sorted positions
	members.reserve(m);
	std::vector<uint32_t> queue, wholeUsed;
	const uint32_t kCell = 0x80000000u; // queue: a cell taken as a whole, otherwise a point
	if (m >= kCell)
		return false;

	double n[3], c[3];
	// can point j (sorted) join the region: against the plane of the region, or (following the shape) only not too
	// far from its direction
	auto fits = [&](uint32_t j) {
		const float *Q = X + 3 * size_t(j), *nq = Nn + 3 * size_t(j);
		const double dn = nq[0] * n[0] + nq[1] * n[1] + nq[2] * n[2];
		if ((gp.signedNormals ? dn : std::fabs(dn)) < (gp.followShape ? g.cosWide : g.cosA))
			return false;
		return gp.followShape || std::fabs((Q[0] - c[0]) * n[0] + (Q[1] - c[1]) * n[1] + (Q[2] - c[2]) * n[2]) <= gp.distTol;
	};
	// is j reached from the point i of the region
	auto reached = [&](uint32_t i, uint32_t j) {
		const float *P = X + 3 * size_t(i), *Q = X + 3 * size_t(j);
		const float d[3] = {Q[0] - P[0], Q[1] - P[1], Q[2] - P[2]};
		if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] > step2)
			return false;
		if (!gp.followShape)
			return true;
		const float *np = Nn + 3 * size_t(i), *nq = Nn + 3 * size_t(j);
		const double dn = np[0] * nq[0] + np[1] * nq[1] + np[2] * nq[2];
		return std::fabs(d[0] * np[0] + d[1] * np[1] + d[2] * np[2]) <= g.localTol && (gp.signedNormals ? dn : std::fabs(dn)) > g.cosA;
	};
	Moments mo;
	auto add = [&](uint32_t j) {
		taken[j] = 1;
		members.push_back(j);
		mo.add(X + 3 * size_t(j));
	};
	// neighbours in cell `to` of the points s .. t of the region
	auto visit = [&](uint32_t s, uint32_t t, uint32_t to) {
		const uint32_t b = F.start[to], e = F.start[to + 1];
		if (whole[to])
		{
			uint32_t ok = 0;
			for (uint32_t j = b; j < e; ++j)
				ok += fits(j);
			if (ok == 0)
				return;
			if (ok == e - b)
			{
				bool touch = false;
				for (uint32_t i = s; i < t && !touch; ++i)
					for (uint32_t j = b; j < e && !touch; ++j)
						touch = reached(i, j);
				if (!touch)
					return;
				for (uint32_t j = b; j < e; ++j)
					add(j);
				whole[to] = 0;
				wholeUsed.push_back(to);
				queue.push_back(to | kCell);
				return;
			}
			whole[to] = 0; // only a part belongs to the region: point by point from now on
		}
		if (t - s == 1)
		{
			for (uint32_t j = b; j < e; ++j)
				if (!taken[j] && reached(s, j) && fits(j))
				{
					add(j);
					queue.push_back(j);
				}
			return;
		}
		for (uint32_t j = b; j < e; ++j)
		{
			if (taken[j] || !fits(j))
				continue;
			for (uint32_t i = s; i < t; ++i)
				if (reached(i, j))
				{
					add(j);
					queue.push_back(j);
					break;
				}
		}
	};
	auto grow = [&](uint32_t seed) {
		const uint32_t from = uint32_t(members.size());
		const float* S = X + 3 * size_t(seed);
		double nSeed[3] = {Nn[3 * size_t(seed)], Nn[3 * size_t(seed) + 1], Nn[3 * size_t(seed) + 2]};
		const double l = std::sqrt(dot3(nSeed, nSeed));
		if (!(l > 0.5))
			return;
		for (int k = 0; k < 3; ++k)
			nSeed[k] /= l, n[k] = nSeed[k], c[k] = S[k];
		{
			// initial plane: seed neighbourhood with an agreeing normal
			Moments m0;
			m0.o[0] = S[0], m0.o[1] = S[1], m0.o[2] = S[2];
			const float r0 = std::max(g.step, 0.10f);
			g.tree.radiusSearch(S, r0 * r0, g.res, g.sp);
			for (const auto& r : g.res)
				if (g.normalOk(r.first, nSeed))
					m0.add(index.xyz() + 3 * size_t(r.first));
			if (m0.n >= 10)
				m0.fit(n, c, nSeed);
		}
		mo = Moments{};
		mo.o[0] = S[0], mo.o[1] = S[1], mo.o[2] = S[2];
		queue.clear(), wholeUsed.clear();
		add(seed);
		queue.push_back(seed);
		if (whole[F.cellOf[seed]])
		{
			whole[F.cellOf[seed]] = 0; // the rest of the seed's cell follows point by point
			wholeUsed.push_back(F.cellOf[seed]);
		}
		size_t nextRefit = 32;
		for (size_t head = 0; head < queue.size(); ++head)
		{
			const bool isCell = (queue[head] & kCell) != 0;
			const uint32_t q = queue[head] & ~kCell;
			const uint32_t cell = isCell ? q : F.cellOf[q];
			const uint32_t s = isCell ? F.start[cell] : q, t = isCell ? F.start[cell + 1] : q + 1;
			if (!isCell)
				visit(s, t, cell);
			for (uint32_t k = F.nbStart[cell]; k < F.nbStart[cell + 1]; ++k)
				visit(s, t, F.nb[k]);
			if (mo.n >= nextRefit)
			{
				double nn[3], cc[3];
				if (mo.fit(nn, cc, n))
					for (int k = 0; k < 3; ++k)
						n[k] = nn[k], c[k] = cc[k];
				nextRefit = mo.n + mo.n / 2;
			}
		}
		if (members.size() - from < 30)
		{
			for (size_t k = from; k < members.size(); ++k)
				taken[members[k]] = 0, tried[members[k]] = 1; // let a real surface take these points later
			for (uint32_t w : wholeUsed)
				whole[w] = 1;
			members.resize(from);
			return;
		}
		regionStart.push_back(uint32_t(members.size()));
	};
	auto lastReport = std::chrono::steady_clock::now();
	auto report = [&](double f) {
		if (!progress || std::chrono::steady_clock::now() - lastReport < std::chrono::milliseconds(200))
			return true;
		lastReport = std::chrono::steady_clock::now();
		return progress(f);
	};
	// surfaces start in flat cells; what they left over starts from points whose neighbours share their normal
	for (size_t k = 0; k < F.size(); ++k)
	{
		if (whole[k])
			grow((F.start[k] + F.start[k + 1]) / 2);
		if (!report(0.1 + 0.6 * double(k) / double(F.size())))
			return false;
	}
	std::vector<uint8_t> seedOk(m, 0);
	slamkit::parallelFor(m, threads, "seeds", {}, [&](size_t b, size_t e) {
		uint32_t near12[12];
		float d2[12];
		for (size_t i = b; i < e; ++i)
		{
			if (taken[i] || tried[i])
				continue;
			const size_t f = index.d->tree->knnSearch(X + 3 * i, 12, near12, d2);
			const double ni[3] = {Nn[3 * i], Nn[3 * i + 1], Nn[3 * i + 2]};
			size_t agree = 0;
			for (size_t a = 0; a < f; ++a)
				agree += g.normalOk(near12[a], ni) ? 1 : 0;
			seedOk[i] = agree * 10 >= f * 8;
		}
	});
	for (size_t i = 0; i < m; ++i)
	{
		if (seedOk[i] && !taken[i] && !tried[i])
			grow(uint32_t(i));
		if ((i & 1023) == 0 && !report(0.7 + 0.3 * double(i) / double(m)))
			return false;
	}
	seg.params = p;
	seg.offsets = std::move(regionStart);
	seg.label.assign(m, -1);
	seg.members.resize(members.size());
	for (size_t r = 0; r + 1 < seg.offsets.size(); ++r)
		for (uint32_t k = seg.offsets[r]; k < seg.offsets[r + 1]; ++k)
		{
			const uint32_t j = F.id[members[k]];
			seg.members[k] = j;
			seg.label[j] = int32_t(r);
		}
	if (progress)
		progress(1.0);
	return true;
}

int32_t regionAt(const Index& index, const Segmentation& seg, const float P[3])
{
	if (!seg.valid())
		return -1;
	Grower g(index, *index.d->tree, seg.params);
	return seg.label[g.dominantSeed(P)];
}

Plane planeFromRegion(const Index& index, const Segmentation& seg, int32_t region, const float click[3], float maxRange)
{
	Plane out;
	if (region < 0 || size_t(region) >= seg.regionCount())
	{
		out.error = "plane too small";
		return out;
	}
	const float* X = index.xyz();
	const float* Nn = index.normals();
	std::vector<uint32_t> mem;
	const uint32_t b = seg.offsets[size_t(region)], e = seg.offsets[size_t(region) + 1];
	const double r2 = maxRange > 0 ? double(maxRange) * maxRange : std::numeric_limits<double>::infinity();
	double nRef[3] = {0, 0, 0};
	mem.reserve(e - b);
	for (uint32_t k = b; k < e; ++k)
	{
		const uint32_t j = seg.members[k];
		const float* Q = X + 3 * size_t(j);
		const double dx = Q[0] - click[0], dy = Q[1] - click[1], dz = Q[2] - click[2];
		if (dx * dx + dy * dy + dz * dz > r2)
			continue;
		mem.push_back(j);
		for (int d = 0; d < 3; ++d)
			nRef[d] += Nn[3 * size_t(j) + d];
	}
	const double l = std::sqrt(dot3(nRef, nRef));
	if (!(l > 0))
	{
		out.error = "plane too small";
		return out;
	}
	for (double& v : nRef)
		v /= l;
	return finalizePlane(X, std::move(mem), nRef, seg.params.followShape);
}

Plane mergePlanes(const Index& index, const Plane& a, const Plane& b)
{
	std::vector<uint32_t> mem = a.members;
	mem.insert(mem.end(), b.members.begin(), b.members.end());
	std::sort(mem.begin(), mem.end());
	mem.erase(std::unique(mem.begin(), mem.end()), mem.end());
	double ref[3] = {a.n[0], a.n[1], a.n[2]}; // a's orientation is kept
	Plane out = finalizePlane(index.xyz(), std::move(mem), ref, false);
	out.parts = std::max(1, a.parts) + std::max(1, b.parts);
	return out;
}

std::vector<int32_t> coplanarRegions(const Index& index, const Segmentation& seg, const Plane& P, double angleDeg, double offset, double maxDist)
{
	std::vector<int32_t> out;
	if (!seg.valid() || !P.ok || P.members.empty())
		return out;
	const float* X = index.xyz();
	const float* Nn = index.normals();
	const double cosA = std::cos(angleDeg * kPi / 180.0);
	// bounding box of the plane's points, enlarged
	double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
	for (uint32_t j : P.members)
		for (int d = 0; d < 3; ++d)
			lo[d] = std::min(lo[d], double(X[3 * size_t(j) + d])), hi[d] = std::max(hi[d], double(X[3 * size_t(j) + d]));
	for (int d = 0; d < 3; ++d)
		lo[d] -= maxDist, hi[d] += maxDist;
	std::vector<uint8_t> own(seg.regionCount(), 0);
	for (uint32_t j : P.members)
		if (j < seg.label.size() && seg.label[j] >= 0)
			own[size_t(seg.label[j])] = 1;
	for (size_t r = 0; r < seg.regionCount(); ++r)
	{
		if (own[r])
			continue;
		const uint32_t b = seg.offsets[r], e = seg.offsets[r + 1];
		if (e - b < 30)
			continue;
		double ns[3] = {0, 0, 0}, cs[3] = {0, 0, 0};
		size_t inBox = 0, m = 0;
		for (uint32_t k = b; k < e; k += 3)
		{
			const float* Q = X + 3 * size_t(seg.members[k]);
			const float* nq = Nn + 3 * size_t(seg.members[k]);
			const double s = (nq[0] * P.n[0] + nq[1] * P.n[1] + nq[2] * P.n[2]) < 0 ? -1.0 : 1.0;
			for (int d = 0; d < 3; ++d)
				ns[d] += s * nq[d], cs[d] += Q[d];
			++m;
			inBox += Q[0] >= lo[0] && Q[0] <= hi[0] && Q[1] >= lo[1] && Q[1] <= hi[1] && Q[2] >= lo[2] && Q[2] <= hi[2];
		}
		if (!m || inBox == 0)
			continue;
		const double l = std::sqrt(dot3(ns, ns));
		if (!(l > 0) || std::fabs(dot3(ns, P.n)) / l < cosA)
			continue;
		for (double& v : cs)
			v /= double(m);
		const double off = std::fabs((cs[0] - P.c[0]) * P.n[0] + (cs[1] - P.c[1]) * P.n[1] + (cs[2] - P.c[2]) * P.n[2]);
		if (off > offset)
			continue;
		out.push_back(int32_t(r));
	}
	return out;
}

bool planesAdjacent(const Index& index, const Plane& A, const Plane& B, float band)
{
	EdgeParams ep;
	ep.band = band;
	ep.split = false;
	ep.minLength = 0.05f;
	return intersect(index, A, B, ep).ok;
}

// ===================================================================================== tracing
namespace
{

struct BandPt
{
	double t;
	uint32_t j;
};

//! members of a plane lying within `band` of the line, sorted by their position along it
std::vector<BandPt> bandPoints(const float* X, const Plane& P, const double x0[3], const double u[3], double band)
{
	std::vector<BandPt> out;
	const double b2 = band * band;
	for (uint32_t j : P.members)
	{
		const float* Q = X + 3 * size_t(j);
		const double q[3] = {Q[0] - x0[0], Q[1] - x0[1], Q[2] - x0[2]};
		const double t = dot3(q, u);
		if (dot3(q, q) - t * t <= b2)
			out.push_back({t, j});
	}
	std::sort(out.begin(), out.end(), [](const BandPt& a, const BandPt& b) { return a.t < b.t; });
	return out;
}

//! local plane of the band points with t in [t0, t1]; one 3-sigma trimming pass
bool localPlane(const float* X, const std::vector<BandPt>& pts, double t0, double t1, const double ref[3], double n[3], double c[3])
{
	auto lo = std::lower_bound(pts.begin(), pts.end(), t0, [](const BandPt& a, double t) { return a.t < t; });
	auto hi = std::upper_bound(pts.begin(), pts.end(), t1, [](double t, const BandPt& a) { return t < a.t; });
	if (hi - lo < 15)
		return false;
	Moments m;
	const float* O = X + 3 * size_t(lo->j);
	m.o[0] = O[0], m.o[1] = O[1], m.o[2] = O[2];
	for (auto it = lo; it != hi; ++it)
		m.add(X + 3 * size_t(it->j));
	if (!m.fit(n, c, ref))
		return false;
	double ss = 0;
	for (auto it = lo; it != hi; ++it)
	{
		const float* Q = X + 3 * size_t(it->j);
		const double r = (Q[0] - c[0]) * n[0] + (Q[1] - c[1]) * n[1] + (Q[2] - c[2]) * n[2];
		ss += r * r;
	}
	const double lim = std::max(0.005, 3.0 * std::sqrt(ss / double(hi - lo)));
	Moments m2;
	m2.o[0] = c[0], m2.o[1] = c[1], m2.o[2] = c[2];
	for (auto it = lo; it != hi; ++it)
	{
		const float* Q = X + 3 * size_t(it->j);
		const double r = (Q[0] - c[0]) * n[0] + (Q[1] - c[1]) * n[1] + (Q[2] - c[2]) * n[2];
		if (std::fabs(r) <= lim)
			m2.add(Q);
	}
	if (m2.n < 10 || !m2.fit(n, c, ref))
		return false;
	return dot3(n, ref) > std::cos(30.0 * kPi / 180.0); // a local patch must still be this surface
}

//! x with a.x = da, b.x = db, c.x = dc (Cramer); false if (nearly) singular
bool solve3(const double a[3], double da, const double b[3], double db, const double c[3], double dc, double x[3])
{
	const double bc[3] = {b[1] * c[2] - b[2] * c[1], b[2] * c[0] - b[0] * c[2], b[0] * c[1] - b[1] * c[0]};
	const double det = dot3(a, bc);
	if (std::fabs(det) < 1e-6)
		return false;
	const double ca[3] = {c[1] * a[2] - c[2] * a[1], c[2] * a[0] - c[0] * a[2], c[0] * a[1] - c[1] * a[0]};
	const double ab[3] = {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
	for (int i = 0; i < 3; ++i)
		x[i] = (da * bc[i] + db * ca[i] + dc * ab[i]) / det;
	return true;
}

double distToSegment(const Vertex& p, const Vertex& a, const Vertex& b)
{
	const double ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
	const double ap[3] = {p[0] - a[0], p[1] - a[1], p[2] - a[2]};
	const double L2 = dot3(ab, ab);
	double t = L2 > 0 ? dot3(ap, ab) / L2 : 0.0;
	t = std::max(0.0, std::min(1.0, t));
	const double d[3] = {ap[0] - t * ab[0], ap[1] - t * ab[1], ap[2] - t * ab[2]};
	return std::sqrt(dot3(d, d));
}

//! Douglas-Peucker; tolerance 0 keeps every point
std::vector<Vertex> simplify(const std::vector<Vertex>& pts, double tol)
{
	if (pts.size() <= 2 || tol <= 0)
		return pts;
	std::vector<uint8_t> keep(pts.size(), 0);
	keep.front() = keep.back() = 1;
	std::vector<std::pair<size_t, size_t>> stack{{0, pts.size() - 1}};
	while (!stack.empty())
	{
		auto [i0, i1] = stack.back();
		stack.pop_back();
		double best = -1;
		size_t bi = i0;
		for (size_t i = i0 + 1; i < i1; ++i)
		{
			const double d = distToSegment(pts[i], pts[i0], pts[i1]);
			if (d > best)
				best = d, bi = i;
		}
		if (best > tol)
		{
			keep[bi] = 1;
			stack.push_back({i0, bi});
			stack.push_back({bi, i1});
		}
	}
	std::vector<Vertex> out;
	for (size_t i = 0; i < pts.size(); ++i)
		if (keep[i])
			out.push_back(pts[i]);
	return out;
}

} // namespace

static void traceSegments(const Index& index, const Plane& A, const Plane& B, const double x0[3], const double u[3], const TraceParams& tp, Edge& e)
{
	const float* X = index.xyz();
	const double step = std::max(0.01, double(tp.step));
	const double band = tp.band > 0 ? double(tp.band) : std::max(0.15, 3.0 * double(tp.tolerance));
	const double half = std::max(0.5 * step, 0.05);
	const std::vector<BandPt> pa = bandPoints(X, A, x0, u, band), pb = bandPoints(X, B, x0, u, band);
	for (const Segment& sg : e.segments)
	{
		const double s0 = dot3(std::array<double, 3>{sg.a[0] - x0[0], sg.a[1] - x0[1], sg.a[2] - x0[2]}.data(), u);
		const double s1 = dot3(std::array<double, 3>{sg.b[0] - x0[0], sg.b[1] - x0[1], sg.b[2] - x0[2]}.data(), u);
		const size_t ns = std::max<size_t>(1, size_t(std::ceil((s1 - s0) / step)));
		std::vector<Vertex> pts;
		for (size_t k = 0; k <= ns; ++k)
		{
			const double t = s0 + (s1 - s0) * double(k) / double(ns);
			++e.stations;
			double nA[3], cA[3], nB[3], cB[3];
			if (!localPlane(X, pa, t - half, t + half, A.n, nA, cA) || !localPlane(X, pb, t - half, t + half, B.n, nB, cB))
				continue;
			double v[3];
			if (!solve3(nA, dot3(nA, cA), nB, dot3(nB, cB), u, dot3(u, x0) + t, v))
				continue;
			const double q[3] = {v[0] - x0[0], v[1] - x0[1], v[2] - x0[2]};
			const double tt = dot3(q, u);
			const double r = std::sqrt(std::max(0.0, dot3(q, q) - tt * tt));
			if (r > band)
				continue;
			e.maxDeviation = std::max(e.maxDeviation, r);
			++e.stationsOk;
			pts.push_back(Vertex{v[0], v[1], v[2]});
		}
		if (pts.size() < 2) // nothing measurable: keep the straight piece
		{
			e.lines.push_back({Vertex{sg.a[0], sg.a[1], sg.a[2]}, Vertex{sg.b[0], sg.b[1], sg.b[2]}});
			continue;
		}
		e.lines.push_back(simplify(pts, double(tp.tolerance)));
	}
}

// ===================================================================================== intersection
Edge intersect(const Index& index, const Plane& A, const Plane& B, const EdgeParams& p, const TraceParams& trace)
{
	Edge e;
	if (!A.ok || !B.ok)
	{
		e.error = "plane missing";
		return e;
	}
	double u[3] = {A.n[1] * B.n[2] - A.n[2] * B.n[1], A.n[2] * B.n[0] - A.n[0] * B.n[2], A.n[0] * B.n[1] - A.n[1] * B.n[0]};
	const double s = std::sqrt(dot3(u, u));
	const double k = dot3(A.n, B.n);
	e.angleDeg = std::acos(std::min(1.0, std::fabs(k))) * 180.0 / kPi;
	if (e.angleDeg < p.minAngleDeg || !(s > 0))
	{
		e.error = "planes nearly parallel";
		return e;
	}
	for (double& v : u)
		v /= s;
	// point of the line closest to the midpoint of the centroids
	const double mid[3] = {(A.c[0] + B.c[0]) / 2, (A.c[1] + B.c[1]) / 2, (A.c[2] + B.c[2]) / 2};
	const double rA = dot3(A.n, A.c) - dot3(A.n, mid), rB = dot3(B.n, B.c) - dot3(B.n, mid);
	const double det = 1.0 - k * k;
	const double al = (rA - k * rB) / det, be = (rB - k * rA) / det;
	double x0[3];
	for (int i = 0; i < 3; ++i)
		x0[i] = mid[i] + al * A.n[i] + be * B.n[i];
	for (int i = 0; i < 3; ++i)
		e.point[i] = x0[i], e.dir[i] = u[i];

	// support: parameters along the line of each plane's points close to it
	const float* X = index.xyz();
	auto near = [&](const Plane& P, std::vector<double>& ts) {
		const double band2 = double(p.band) * p.band;
		for (uint32_t j : P.members)
		{
			const float* Q = X + 3 * size_t(j);
			const double q[3] = {Q[0] - x0[0], Q[1] - x0[1], Q[2] - x0[2]};
			const double t = dot3(q, u);
			const double r2 = dot3(q, q) - t * t;
			if (r2 <= band2)
				ts.push_back(t);
		}
	};
	std::vector<double> tA, tB;
	near(A, tA);
	near(B, tB);
	if (tA.empty() || tB.empty())
	{
		e.error = "no points near the line";
		return e;
	}
	double t0 = std::numeric_limits<double>::max(), t1 = -t0;
	for (double t : tA)
		t0 = std::min(t0, t), t1 = std::max(t1, t);
	for (double t : tB)
		t0 = std::min(t0, t), t1 = std::max(t1, t);
	const double bin = std::max(1e-3, double(p.bin));
	const size_t nb = size_t((t1 - t0) / bin) + 1;
	std::vector<uint32_t> occA(nb, 0), occB(nb, 0);
	std::vector<double> loA(nb, std::numeric_limits<double>::max()), hiA(nb, -std::numeric_limits<double>::max());
	std::vector<double> loB(loA), hiB(hiA);
	auto put = [&](const std::vector<double>& ts, std::vector<uint32_t>& occ, std::vector<double>& lo, std::vector<double>& hi) {
		for (double t : ts)
		{
			const size_t b = std::min(nb - 1, size_t((t - t0) / bin));
			++occ[b];
			lo[b] = std::min(lo[b], t);
			hi[b] = std::max(hi[b], t);
		}
	};
	put(tA, occA, loA, hiA);
	put(tB, occB, loB, hiB);
	std::vector<uint8_t> sup(nb, 0);
	size_t first = nb, last = 0;
	for (size_t b = 0; b < nb; ++b)
		if (occA[b] && occB[b])
		{
			sup[b] = 1;
			first = std::min(first, b);
			last = b;
		}
	if (first == nb)
	{
		e.error = "planes do not meet";
		return e;
	}
	// bridge short gaps (or everything, when not splitting)
	const size_t maxGapBins = p.split ? size_t(double(p.maxGap) / bin + 1e-9) : nb;
	for (size_t b = first; b <= last;)
	{
		if (sup[b])
		{
			++b;
			continue;
		}
		size_t g = b;
		while (g <= last && !sup[g])
			++g;
		if (g - b <= maxGapBins)
			std::fill(sup.begin() + long(b), sup.begin() + long(g), uint8_t(1));
		b = g;
	}
	// runs -> segments; ends refined to where BOTH planes still have points
	for (size_t b = first; b <= last;)
	{
		if (!sup[b])
		{
			++b;
			continue;
		}
		size_t g = b;
		double aLo = std::numeric_limits<double>::max(), aHi = -aLo, bLo = aLo, bHi = -aLo;
		while (g <= last && sup[g])
		{
			if (occA[g])
				aLo = std::min(aLo, loA[g]), aHi = std::max(aHi, hiA[g]);
			if (occB[g])
				bLo = std::min(bLo, loB[g]), bHi = std::max(bHi, hiB[g]);
			++g;
		}
		const double s0 = std::max(aLo, bLo), s1 = std::min(aHi, bHi);
		if (s1 - s0 >= double(p.minLength))
		{
			Segment sg;
			for (int i = 0; i < 3; ++i)
			{
				sg.a[i] = x0[i] + s0 * u[i];
				sg.b[i] = x0[i] + s1 * u[i];
			}
			e.segments.push_back(sg);
		}
		b = g;
	}
	if (e.segments.empty())
	{
		e.error = "only pieces shorter than the minimum length";
		return e;
	}
	if (trace.enabled)
		traceSegments(index, A, B, x0, u, trace, e);
	else
		for (const Segment& sg : e.segments)
			e.lines.push_back({Vertex{sg.a[0], sg.a[1], sg.a[2]}, Vertex{sg.b[0], sg.b[1], sg.b[2]}});
	e.ok = true;
	return e;
}

// ===================================================================================== terrain
namespace
{

//! wall frame: horizontal normal nh, horizontal direction u along the wall; for a leaning wall the
//! wall's horizontal position changes with the height by t(z) = -k (z - c_z) along nh
struct WallFrame
{
	double c[3], nh[3], u[3], k = 0;
	bool ok = false;
	explicit WallFrame(const Plane& P)
	{
		for (int i = 0; i < 3; ++i)
			c[i] = P.c[i];
		const double a = std::hypot(P.n[0], P.n[1]);
		if (!(a > 0.2))
			return;
		nh[0] = P.n[0] / a, nh[1] = P.n[1] / a, nh[2] = 0;
		u[0] = -nh[1], u[1] = nh[0], u[2] = 0;
		k = P.n[2] / a;
		ok = true;
	}
	double t(double z) const { return -k * (z - c[2]); }
	double along(const double p[3]) const { return (p[0] - c[0]) * u[0] + (p[1] - c[1]) * u[1]; }
	//! horizontal distance in front of the wall (along nh) at the point's own height
	double front(const double p[3]) const { return (p[0] - c[0]) * nh[0] + (p[1] - c[1]) * nh[1] - t(p[2]); }
	Vertex at(double s, double z) const
	{
		const double tt = t(z);
		return Vertex{c[0] + u[0] * s + nh[0] * tt, c[1] + u[1] * s + nh[1] * tt, z};
	}
};

struct GroundPt
{
	float s, d, z; //!< along the wall, distance in front of it (terrain side > 0), height
};

struct Station
{
	double s = 0, z = 0, slope = 0;
	bool ok = false;
};

//! terrain points in the strip in front of the wall (sorted along the wall)
std::vector<GroundPt> terrainStrip(const Index& idx, const WallFrame& F, double side, double s0, double s1, const TerrainParams& tr, double margin)
{
	std::vector<GroundPt> out;
	const float* X = idx.xyz();
	const size_t n = idx.size();
	for (size_t i = 0; i < n; ++i)
	{
		if (!idx.isGround(uint32_t(i)))
			continue;
		const double p[3] = {X[3 * i], X[3 * i + 1], X[3 * i + 2]};
		const double s = F.along(p);
		if (s < s0 - margin || s > s1 + margin)
			continue;
		const double d = side * F.front(p);
		if (d < double(tr.minDist) || d > double(tr.band))
			continue;
		out.push_back(GroundPt{float(s), float(d), float(p[2])});
	}
	std::sort(out.begin(), out.end(), [](const GroundPt& a, const GroundPt& b) { return a.s < b.s; });
	return out;
}

//! lowest wall point per bin along the wall (does the wall come down to the terrain?)
struct WallLow
{
	double s0 = 0, bin = 0.1;
	std::vector<float> low;
	bool empty() const { return low.empty(); }
	double lowest(double a, double b) const
	{
		double m = std::numeric_limits<double>::max();
		if (low.empty())
			return m;
		const long i0 = std::max(0L, long(std::floor((a - s0) / bin))), i1 = std::min(long(low.size()) - 1, long(std::floor((b - s0) / bin)));
		for (long i = i0; i <= i1; ++i)
			m = std::min(m, double(low[size_t(i)]));
		return m;
	}
};

WallLow wallLow(const Index& idx, const Plane& wall, const WallFrame& F, double bin)
{
	WallLow W;
	if (wall.members.empty())
		return W;
	const float* X = idx.xyz();
	double s0 = std::numeric_limits<double>::max(), s1 = -s0;
	std::vector<std::pair<double, float>> sz;
	sz.reserve(wall.members.size());
	for (uint32_t j : wall.members)
	{
		const double p[3] = {X[3 * size_t(j)], X[3 * size_t(j) + 1], X[3 * size_t(j) + 2]};
		const double s = F.along(p);
		sz.push_back({s, float(p[2])});
		s0 = std::min(s0, s), s1 = std::max(s1, s);
	}
	W.s0 = s0;
	W.bin = bin;
	W.low.assign(size_t((s1 - s0) / bin) + 1, std::numeric_limits<float>::max());
	for (const auto& q : sz)
	{
		float& l = W.low[std::min(W.low.size() - 1, size_t((q.first - s0) / bin))];
		l = std::min(l, q.second);
	}
	return W;
}

//! terrain height at the wall (d = 0) from the strip points with |s - s_k| <= half
Station fitStation(const std::vector<GroundPt>& G, double sk, double half, const TerrainParams& tr)
{
	Station st;
	st.s = sk;
	auto lo = std::lower_bound(G.begin(), G.end(), sk - half, [](const GroundPt& g, double v) { return double(g.s) < v; });
	std::vector<const GroundPt*> pts;
	for (auto it = lo; it != G.end() && double(it->s) <= sk + half; ++it)
		pts.push_back(&*it);
	if (pts.size() < tr.minPoints)
		return st;
	double a = 0, b = 0;
	std::vector<double> res;
	for (int pass = 0; pass < 3; ++pass)
	{
		double sd = 0, sz = 0, sdd = 0, sdz = 0, dmin = 1e9, dmax = -1e9;
		const double m = double(pts.size());
		for (const GroundPt* g : pts)
		{
			sd += g->d, sz += g->z, sdd += double(g->d) * g->d, sdz += double(g->d) * g->z;
			dmin = std::min(dmin, double(g->d)), dmax = std::max(dmax, double(g->d));
		}
		const double den = m * sdd - sd * sd;
		if (dmax - dmin > 0.15 && den > 1e-12)
		{
			b = (m * sdz - sd * sz) / den;
			b = std::max(-1.5, std::min(1.5, b)); // steeper than ~56 deg: not a terrain profile
			a = (sz - b * sd) / m;
		}
		else
		{
			// too narrow a strip for a slope: median height
			std::vector<double> z;
			for (const GroundPt* g : pts)
				z.push_back(g->z);
			std::nth_element(z.begin(), z.begin() + long(z.size() / 2), z.end());
			a = z[z.size() / 2];
			b = 0;
		}
		// reject outliers (stones, grass tufts, noise) and refit
		res.clear();
		for (const GroundPt* g : pts)
			res.push_back(std::fabs(double(g->z) - (a + b * g->d)));
		std::vector<double> r = res;
		std::nth_element(r.begin(), r.begin() + long(r.size() / 2), r.end());
		const double lim = std::max(0.02, 3.0 * 1.4826 * r[r.size() / 2]);
		std::vector<const GroundPt*> keep;
		for (size_t i = 0; i < pts.size(); ++i)
			if (res[i] <= lim)
				keep.push_back(pts[i]);
		if (keep.size() == pts.size() || keep.size() < tr.minPoints)
			break;
		pts.swap(keep);
	}
	st.z = a;
	st.slope = b;
	st.ok = true;
	return st;
}

//! stations from s0 to s1 (both ends included)
std::vector<Station> footProfile(const std::vector<GroundPt>& G, const WallLow& W, double s0, double s1, double step, const TerrainParams& tr)
{
	std::vector<Station> out;
	const double half = 0.5 * (tr.window > 0 ? double(tr.window) : std::max(step, 0.3));
	const size_t ns = std::max<size_t>(1, size_t(std::ceil(std::fabs(s1 - s0) / std::max(0.01, step))));
	for (size_t k = 0; k <= ns; ++k)
	{
		const double sk = s0 + (s1 - s0) * double(k) / double(ns);
		Station st = fitStation(G, sk, half, tr);
		if (st.ok && !W.empty() && W.lowest(sk - 0.05, sk + 0.05) > st.z + double(tr.wallReach))
			st.ok = false; // the wall does not come down here (door, passage, overhang)
		out.push_back(st);
	}
	return out;
}

//! straight line through the stations of a run (least squares z(s)) -> its two ends
std::vector<Vertex> straightRun(const WallFrame& F, const std::vector<const Station*>& run)
{
	double m = 0, ss = 0, sz = 0, sss = 0, ssz = 0;
	for (const Station* st : run)
		m += 1, ss += st->s, sz += st->z, sss += st->s * st->s, ssz += st->s * st->z;
	const double den = m * sss - ss * ss;
	const double b = den > 1e-12 ? (m * ssz - ss * sz) / den : 0.0, a = (sz - b * ss) / m;
	const double s0 = run.front()->s, s1 = run.back()->s;
	return {F.at(s0, a + b * s0), F.at(s1, a + b * s1)};
}

} // namespace

std::vector<Vertex> simplifyPolyline(const std::vector<Vertex>& pts, double tol)
{
	return simplify(pts, tol);
}

Plane terrainPick(const Index& idx, const float click[3], const TerrainParams& tr)
{
	Plane P;
	if (!idx.hasGround())
	{
		P.error = "no terrain classification";
		return P;
	}
	P.terrain = true;
	P.n[0] = 0, P.n[1] = 0, P.n[2] = 1;
	for (int i = 0; i < 3; ++i)
		P.c[i] = click[i];
	const float* X = idx.xyz();
	const double r2 = double(tr.pickRadius) * tr.pickRadius;
	for (size_t i = 0; i < idx.size(); ++i)
		if (idx.isGround(uint32_t(i)))
		{
			const double dx = X[3 * i] - click[0], dy = X[3 * i + 1] - click[1];
			if (dx * dx + dy * dy <= r2 && std::fabs(X[3 * i + 2] - click[2]) < 2.0)
				P.members.push_back(uint32_t(i));
		}
	if (P.members.size() < 10)
	{
		P.error = "no terrain points around the click";
		return P;
	}
	P.ok = true;
	return P;
}

Edge terrainEdge(const Index& idx, const Plane& wall, const Plane& terrain, const EdgeParams& p, const TraceParams& trace, const TerrainParams& tr)
{
	Edge e;
	if (!wall.ok || !terrain.ok || wall.terrain || !terrain.terrain)
	{
		e.error = wall.terrain && terrain.terrain ? "two terrain picks" : "plane missing";
		return e;
	}
	const WallFrame F(wall);
	if (!F.ok || std::fabs(wall.n[2]) > 0.8)
	{
		e.error = "plane not steep enough for a wall";
		return e;
	}
	const double side = F.front(terrain.c) >= 0 ? 1.0 : -1.0;
	// wall extent along itself
	const float* X = idx.xyz();
	double s0 = std::numeric_limits<double>::max(), s1 = -s0;
	for (uint32_t j : wall.members)
	{
		const double q[3] = {X[3 * size_t(j)], X[3 * size_t(j) + 1], X[3 * size_t(j) + 2]};
		const double s = F.along(q);
		s0 = std::min(s0, s), s1 = std::max(s1, s);
	}
	if (!(s1 > s0))
	{
		e.error = "no points near the line";
		return e;
	}
	const double step = std::max(0.02, double(trace.step));
	const std::vector<GroundPt> G = terrainStrip(idx, F, side, s0, s1, tr, std::max(step, 0.3));
	if (G.size() < tr.minPoints)
	{
		e.error = "no terrain in front of the wall";
		return e;
	}
	const WallLow W = wallLow(idx, wall, F, 0.1);
	const std::vector<Station> st = footProfile(G, W, s0, s1, step, tr);
	e.stations = st.size();
	// runs of valid stations; a gap longer than maxGap splits the edge
	std::vector<std::vector<const Station*>> runs;
	const Station* prev = nullptr;
	double angSum = 0;
	for (const Station& s : st)
	{
		if (!s.ok)
			continue;
		++e.stationsOk;
		// angle wall / terrain at the station (terrain normal in the plane across the wall)
		const double tn[3] = {-side * s.slope * F.nh[0], -side * s.slope * F.nh[1], 1.0};
		const double ln = std::sqrt(dot3(tn, tn));
		angSum += std::acos(std::min(1.0, std::fabs(dot3(wall.n, tn)) / ln));
		if (!prev || (p.split && s.s - prev->s > double(p.maxGap) + 1e-9))
			runs.emplace_back();
		runs.back().push_back(&s);
		prev = &s;
	}
	if (runs.empty())
	{
		e.error = "no terrain in front of the wall";
		return e;
	}
	e.angleDeg = (angSum / double(e.stationsOk)) * 180.0 / kPi;
	for (const auto& run : runs)
	{
		if (run.size() < 2 || run.back()->s - run.front()->s < double(p.minLength))
			continue;
		std::vector<Vertex> pts;
		for (const Station* s : run)
			pts.push_back(F.at(s->s, s->z));
		std::vector<Vertex> line = trace.enabled ? simplify(pts, double(trace.tolerance)) : straightRun(F, run);
		for (const Vertex& v : pts)
			e.maxDeviation = std::max(e.maxDeviation, distToSegment(v, pts.front(), pts.back()));
		Segment sg;
		for (int i = 0; i < 3; ++i)
			sg.a[i] = line.front()[size_t(i)], sg.b[i] = line.back()[size_t(i)];
		e.segments.push_back(sg);
		e.lines.push_back(std::move(line));
	}
	if (e.lines.empty())
	{
		e.error = "only pieces shorter than the minimum length";
		return e;
	}
	const Segment& s = e.segments.front();
	double dir[3] = {s.b[0] - s.a[0], s.b[1] - s.a[1], s.b[2] - s.a[2]};
	const double L = std::sqrt(dot3(dir, dir));
	for (int i = 0; i < 3; ++i)
		e.point[i] = s.a[i], e.dir[i] = L > 0 ? dir[i] / L : F.u[i];
	e.ok = true;
	return e;
}

Shape closedShapeOnTerrain(const Index& idx, const std::vector<const Plane*>& sides, const Plane& terrain, const Plane* top, bool autoOrder,
                           const TraceParams& trace, const TerrainParams& tr, double minAngleDeg)
{
	// corners and order as on a level base at the click height, then every corner is moved along
	// its corner line to the terrain and the bottom follows the terrain between the corners
	Plane base;
	base.ok = true;
	base.n[0] = 0, base.n[1] = 0, base.n[2] = 1;
	for (int i = 0; i < 3; ++i)
		base.c[i] = terrain.c[i];
	Shape S = closedShape(sides, base, top, autoOrder, minAngleDeg, &idx);
	if (!S.ok)
		return S;
	if (S.bottom.size() != sides.size())
	{
		S.ok = false;
		S.error = "jog on terrain";
		return S;
	}
	S.ok = false;
	const size_t k = sides.size();
	const double z0 = terrain.c[2];
	// terrain inside or outside of the outline (from the click)
	double g[2] = {0, 0};
	bool inside = false;
	for (size_t i = 0, j = k - 1; i < k; j = i++)
	{
		const Vertex &a = S.bottom[i], &b = S.bottom[j];
		g[0] += a[0] / double(k), g[1] += a[1] / double(k);
		if (((a[1] > terrain.c[1]) != (b[1] > terrain.c[1])) && (terrain.c[0] < (b[0] - a[0]) * (terrain.c[1] - a[1]) / (b[1] - a[1]) + a[0]))
			inside = !inside;
	}
	const double step = std::max(0.02, double(trace.step));
	// per side (in outline order: side order[(i+1)%k] runs from corner i to corner i+1)
	std::vector<std::vector<Station>> prof(k);
	std::vector<WallFrame> frames;
	for (size_t i = 0; i < k; ++i)
	{
		const Plane& P = *sides[size_t(S.order[(i + 1) % k])];
		WallFrame F(P);
		if (!F.ok)
		{
			S.error = "side parallel to base";
			S.badA = S.order[(i + 1) % k];
			return S;
		}
		const Vertex &A = S.bottom[i], &B = S.bottom[(i + 1) % k];
		const double sa = F.along(A.data()), sb = F.along(B.data());
		const double gp[3] = {g[0], g[1], z0};
		const double outside = F.front(gp) >= 0 ? -1.0 : 1.0;
		const double side = inside ? -outside : outside;
		const std::vector<GroundPt> G = terrainStrip(idx, F, side, std::min(sa, sb), std::max(sa, sb), tr, std::max(step, 0.3));
		const WallLow W = wallLow(idx, P, F, 0.1);
		prof[i] = footProfile(G, W, sa, sb, step, tr);
		frames.push_back(F);
	}
	// corner heights: ends of the two sides meeting there
	std::vector<double> zc(k, 0.0);
	for (size_t i = 0; i < k; ++i)
	{
		const Station& a = prof[(i + k - 1) % k].back(); // side ending at corner i
		const Station& b = prof[i].front();               // side starting at corner i
		if (a.ok && b.ok)
			zc[i] = 0.5 * (a.z + b.z);
		else if (a.ok || b.ok)
			zc[i] = a.ok ? a.z : b.z;
		else
		{
			// nearest measured station of either side
			double best = std::numeric_limits<double>::max();
			bool found = false;
			for (const auto* pr : {&prof[(i + k - 1) % k], &prof[i]})
				for (size_t q = 0; q < pr->size(); ++q)
					if ((*pr)[q].ok)
					{
						const double dist = pr == &prof[i] ? double(q) : double(pr->size() - 1 - q);
						if (dist < best)
							best = dist, zc[i] = (*pr)[q].z, found = true;
					}
			if (!found)
			{
				S.error = "no terrain at a corner";
				S.badA = S.order[i], S.badB = S.order[(i + 1) % k];
				return S;
			}
		}
	}
	// corners moved along their corner lines (intersection of the two sides) to the terrain
	std::vector<Vertex> corner(k);
	for (size_t i = 0; i < k; ++i)
	{
		const Plane& A = *sides[size_t(S.order[i])];
		const Plane& B = *sides[size_t(S.order[(i + 1) % k])];
		double L[3] = {A.n[1] * B.n[2] - A.n[2] * B.n[1], A.n[2] * B.n[0] - A.n[0] * B.n[2], A.n[0] * B.n[1] - A.n[1] * B.n[0]};
		const double l = std::sqrt(dot3(L, L));
		if (!(l > 0) || std::fabs(L[2] / l) < 0.3)
		{
			S.error = "corner not vertical";
			S.badA = S.order[i], S.badB = S.order[(i + 1) % k];
			return S;
		}
		const double t = (zc[i] - z0) / L[2];
		corner[i] = Vertex{S.bottom[i][0] + L[0] * t, S.bottom[i][1] + L[1] * t, zc[i]};
	}
	std::vector<Vertex> bottom;
	std::vector<int> corners;
	for (size_t i = 0; i < k; ++i)
	{
		corners.push_back(int(bottom.size()));
		std::vector<Vertex> pts{corner[i]};
		if (trace.enabled)
		{
			const std::vector<Station>& pr = prof[i];
			for (size_t q = 1; q + 1 < pr.size(); ++q)
				if (pr[q].ok)
					pts.push_back(frames[i].at(pr[q].s, pr[q].z));
		}
		pts.push_back(corner[(i + 1) % k]);
		std::vector<Vertex> simp = simplify(pts, double(trace.tolerance));
		bottom.insert(bottom.end(), simp.begin(), simp.end() - 1);
	}
	S.bottom = std::move(bottom);
	S.corners = std::move(corners);
	S.ok = true;
	return S;
}

Plane baseFromSides(const Index& idx, const std::vector<const Plane*>& sides, bool onTerrain)
{
	Plane base;
	base.n[0] = 0, base.n[1] = 0, base.n[2] = 1;
	const float* X = idx.xyz();
	std::vector<double> low; // where the points of every side end
	for (const Plane* P : sides)
	{
		if (!P || P->members.empty())
			continue;
		std::vector<float> z;
		z.reserve(P->members.size());
		for (uint32_t j : P->members)
			z.push_back(X[3 * size_t(j) + 2]);
		const size_t q = z.size() / 200; // 0.5 %: single stray points do not count
		std::nth_element(z.begin(), z.begin() + std::ptrdiff_t(q), z.end());
		const double zl = z[q];
		low.push_back(zl);
		if (!onTerrain)
			continue;
		// terrain in front of the wall (its normal faces the scanner), beside the lowest part of it
		const double nh = std::hypot(P->n[0], P->n[1]);
		if (!(nh > 0.5))
			continue;
		const float c[3] = {float(P->c[0] + 0.8 * P->n[0] / nh), float(P->c[1] + 0.8 * P->n[1] / nh), float(zl)};
		std::vector<uint32_t> near;
		idx.radius(c, 2.0f, near);
		double best = 1e300;
		uint32_t pick = 0;
		for (uint32_t j : near)
		{
			const float* Q = X + 3 * size_t(j);
			const double front = ((Q[0] - P->c[0]) * P->n[0] + (Q[1] - P->c[1]) * P->n[1]) / nh;
			if (!idx.isGround(j) || front < 0.1)
				continue;
			const double d = std::hypot(double(Q[0]) - c[0], double(Q[1]) - c[1]);
			if (d < best)
				best = d, pick = j;
		}
		if (best < 1e300)
		{
			const Plane T = terrainPick(idx, X + 3 * size_t(pick));
			if (T.ok)
				return T;
		}
	}
	if (onTerrain || low.empty())
	{
		base.error = onTerrain ? "no terrain beside the sides" : "sides without points";
		return base;
	}
	std::sort(low.begin(), low.end());
	double z = low.front();
	for (size_t i = 0; i + 1 < low.size(); ++i)
		if (low[i + 1] - low[i] < 0.10)
		{
			z = low[i];
			break;
		}
	for (const Plane* P : sides)
		if (P)
			for (int d = 0; d < 2; ++d)
				base.c[d] += P->c[d] / double(sides.size());
	base.c[2] = z;
	base.ok = true;
	return base;
}

namespace
{
//! height where the points of a wall end beside the corner at `sc` (along the wall); false without points there
bool wallTopAt(const float* X, const Plane& P, const WallFrame& F, double sc, double& zTop)
{
	const double bin = 0.10;
	const int nb = 15; // looks at the wall up to 1.5 m from the corner
	// both directions from the corner: the wall lies in one of them, a wall that runs on past the corner in both
	std::vector<std::array<float, 3>> high(size_t(2 * nb), {-1e30f, -1e30f, -1e30f}); // three highest points of a bin
	std::vector<int> count(size_t(2 * nb), 0);
	for (uint32_t j : P.members)
	{
		const float* Q = X + 3 * size_t(j);
		const double q[3] = {Q[0], Q[1], Q[2]};
		const double d = (F.along(q) - sc) / bin;
		if (!(std::fabs(d) < nb))
			continue;
		const size_t b = size_t(int(std::floor(d)) + nb);
		++count[b];
		auto& H = high[b];
		if (Q[2] > H[2])
		{
			H[2] = Q[2];
			if (H[2] > H[1])
				std::swap(H[1], H[2]);
			if (H[1] > H[0])
				std::swap(H[0], H[1]);
		}
	}
	int right = 0, left = 0;
	for (int b = 0; b < nb; ++b)
		left += count[size_t(b)], right += count[size_t(nb + b)];
	std::vector<std::array<double, 2>> top; // distance from the corner, height
	for (int b = 0; b < nb; ++b)
	{
		const size_t i = size_t(right >= left ? nb + b : nb - 1 - b);
		if (count[i] >= 5)
			top.push_back({(b + 0.5) * bin, high[i][2]});
	}
	if (top.size() < 3)
		return false;
	auto median = [](std::vector<double> v) {
		std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
		return v[v.size() / 2];
	};
	// a gable rises from the corner: a line through the tops, taken at the corner
	std::vector<double> v;
	for (size_t i = 0; i < top.size(); ++i)
		for (size_t j = i + 1; j < top.size(); ++j)
			v.push_back((top[j][1] - top[i][1]) / (top[j][0] - top[i][0]));
	const double slope = median(v);
	v.clear();
	for (const auto& t : top)
		v.push_back(t[1] - slope * t[0]);
	const double at0 = median(v);
	for (double& r : v)
		r = std::fabs(r - at0);
	if (std::fabs(slope) > 0.1 && top.size() >= 5 && median(v) < 0.04)
	{
		zTop = at0;
		return true;
	}
	// level, perhaps partly hidden (a shrub, a gutter): most of the higher tops
	v.clear();
	for (const auto& t : top)
		v.push_back(t[1]);
	std::sort(v.begin(), v.end());
	zTop = v[(v.size() - 1) * 3 / 4];
	return true;
}
} // namespace

bool topFromSides(const Index& idx, const std::vector<const Plane*>& sides, Shape& S)
{
	const size_t k = S.corners.size();
	auto fail = [&S]() {
		S.top.clear();
		return false;
	};
	if (!S.ok || k == 0 || S.top.size() != k)
		return fail();
	auto distance = [](const Plane& P, const Vertex& v) { return std::fabs((v[0] - P.c[0]) * P.n[0] + (v[1] - P.c[1]) * P.n[1] + (v[2] - P.c[2]) * P.n[2]); };
	// heights seen beside every corner, on each of the walls that meet there
	std::vector<std::vector<double>> seen(k);
	std::vector<double> agreed, all;
	for (size_t i = 0; i < k; ++i)
	{
		for (const Plane* P : sides)
		{
			if (!P || distance(*P, S.top[i]) > 0.002 || distance(*P, S.bottom[size_t(S.corners[i])]) > 0.002)
				continue;
			const WallFrame F(*P);
			double z = 0;
			if (F.ok && wallTopAt(idx.xyz(), *P, F, F.along(S.top[i].data()), z))
				seen[i].push_back(z), all.push_back(z);
		}
		std::sort(seen[i].begin(), seen[i].end());
		if (seen[i].size() >= 2 && seen[i].back() - seen[i].front() < 0.15)
			agreed.push_back(0.5 * (seen[i].front() + seen[i].back()));
	}
	if (all.empty())
		return fail();
	std::vector<double>& ref = agreed.empty() ? all : agreed;
	std::sort(ref.begin(), ref.end());
	const double usual = ref[ref.size() / 2];
	std::vector<double> z(k, usual); // a corner with no points beside it gets the usual height
	for (size_t i = 0; i < k; ++i)
	{
		if (seen[i].empty())
			continue;
		if (seen[i].back() - seen[i].front() < 0.15)
			z[i] = 0.5 * (seen[i].front() + seen[i].back());
		else // one of the walls is hidden or runs on above the other: the height closer to the other corners
			z[i] = *std::min_element(seen[i].begin(), seen[i].end(), [&](double a, double b) { return std::fabs(a - usual) < std::fabs(b - usual); });
	}
	// corners that differ only by the measurement get one level
	std::vector<size_t> by(k);
	for (size_t i = 0; i < k; ++i)
		by[i] = i;
	std::sort(by.begin(), by.end(), [&](size_t a, size_t b) { return z[a] < z[b]; });
	for (size_t a = 0; a < k;)
	{
		size_t b = a;
		double sum = 0;
		const double z0 = z[by[a]];
		while (b < k && z[by[b]] - z0 < 0.15)
			sum += z[by[b++]];
		const double mean = sum / double(b - a);
		for (; a < b; ++a)
			z[by[a]] = mean;
	}
	for (size_t i = 0; i < k; ++i)
	{
		const Vertex &B = S.bottom[size_t(S.corners[i])], T = S.top[i];
		const double dz = T[2] - B[2];
		if (z[i] - B[2] < 0.10 || std::fabs(dz) < 1e-6)
			return fail();
		const double t = (z[i] - B[2]) / dz;
		S.top[i] = Vertex{B[0] + (T[0] - B[0]) * t, B[1] + (T[1] - B[1]) * t, z[i]};
	}
	return true;
}

// ===================================================================================== closed shapes
Shape closedShape(const std::vector<const Plane*>& sides, const Plane& base, const Plane* top, bool autoOrder, double minAngleDeg, const Index* idx)
{
	Shape s;
	const size_t k = sides.size();
	if (k < 3)
	{
		s.error = "need at least 3 sides";
		return s;
	}
	const double cosMin = std::cos(minAngleDeg * kPi / 180.0);
	// 2D frame on the base plane
	double e1[3], e2[3];
	{
		const double* nb = base.n;
		const double a[3] = {std::fabs(nb[0]) < 0.9 ? 1.0 : 0.0, std::fabs(nb[0]) < 0.9 ? 0.0 : 1.0, 0.0};
		e1[0] = a[1] * nb[2] - a[2] * nb[1], e1[1] = a[2] * nb[0] - a[0] * nb[2], e1[2] = a[0] * nb[1] - a[1] * nb[0];
		const double l = std::sqrt(dot3(e1, e1));
		for (double& v : e1)
			v /= l;
		e2[0] = nb[1] * e1[2] - nb[2] * e1[1], e2[1] = nb[2] * e1[0] - nb[0] * e1[2], e2[2] = nb[0] * e1[1] - nb[1] * e1[0];
	}
	for (size_t i = 0; i < k; ++i)
		if (std::fabs(dot3(sides[i]->n, base.n)) > cosMin || (top && std::fabs(dot3(sides[i]->n, top->n)) > cosMin))
		{
			s.error = "side parallel to base";
			s.badA = int(i);
			return s;
		}
	// order around the outline
	s.order.resize(k);
	for (size_t i = 0; i < k; ++i)
		s.order[i] = int(i);
	// plan segment of every side (from its points), for the order along the outline and for jogs
	// between parallel neighbours
	struct Seg2
	{
		bool ok = false;
		double c[2], u[2], s0 = 0, s1 = 0;
		std::array<double, 2> at(double s) const { return {c[0] + u[0] * s, c[1] + u[1] * s}; }
	};
	std::vector<Seg2> seg2(k);
	if (idx)
		for (size_t i = 0; i < k; ++i)
		{
			const Plane& P = *sides[i];
			if (P.members.empty())
				continue;
			// side direction in the base plane: n_side x n_base
			double d[3] = {P.n[1] * base.n[2] - P.n[2] * base.n[1], P.n[2] * base.n[0] - P.n[0] * base.n[2], P.n[0] * base.n[1] - P.n[1] * base.n[0]};
			double u2[2] = {dot3(d, e1), dot3(d, e2)};
			const double l = std::hypot(u2[0], u2[1]);
			if (!(l > 0))
				continue;
			Seg2& S = seg2[i];
			S.u[0] = u2[0] / l, S.u[1] = u2[1] / l;
			S.c[0] = dot3(P.c, e1), S.c[1] = dot3(P.c, e2);
			S.s0 = 1e300, S.s1 = -1e300;
			const float* X = idx->xyz();
			for (uint32_t j : P.members)
			{
				const double q[3] = {X[3 * size_t(j)], X[3 * size_t(j) + 1], X[3 * size_t(j) + 2]};
				const double s = (dot3(q, e1) - S.c[0]) * S.u[0] + (dot3(q, e2) - S.c[1]) * S.u[1];
				S.s0 = std::min(S.s0, s), S.s1 = std::max(S.s1, s);
			}
			S.ok = S.s1 > S.s0;
		}
	bool allSeg = true;
	for (const Seg2& S : seg2)
		allSeg &= S.ok;
	if (autoOrder && allSeg)
	{
		// walk around the outline: from the end of the current side to the side whose end is
		// nearest (works for any simple polygon: L, U, T shapes, not only convex ones)
		auto d2 = [](const std::array<double, 2>& a, const std::array<double, 2>& b) { return std::hypot(a[0] - b[0], a[1] - b[1]); };
		std::vector<int> ord{0};
		std::vector<bool> used(k, false);
		used[0] = true;
		std::array<double, 2> cur = seg2[0].at(seg2[0].s1);
		for (size_t step = 1; step < k; ++step)
		{
			double best = 1e300;
			int bj = -1, bend = 0;
			for (size_t j = 0; j < k; ++j)
			{
				if (used[j])
					continue;
				for (int e = 0; e < 2; ++e)
				{
					const double dd = d2(cur, seg2[j].at(e ? seg2[j].s1 : seg2[j].s0));
					if (dd < best)
						best = dd, bj = int(j), bend = e;
				}
			}
			used[size_t(bj)] = true;
			ord.push_back(bj);
			// leave the side at its other end
			cur = seg2[size_t(bj)].at(bend ? seg2[size_t(bj)].s0 : seg2[size_t(bj)].s1);
		}
		for (size_t i = 0; i < k; ++i)
			s.order[i] = ord[i];
	}
	else if (autoOrder)
	{
		double m[2] = {0, 0};
		std::vector<std::array<double, 2>> p(k);
		for (size_t i = 0; i < k; ++i)
		{
			p[i] = {dot3(sides[i]->c, e1), dot3(sides[i]->c, e2)};
			m[0] += p[i][0] / double(k), m[1] += p[i][1] / double(k);
		}
		std::sort(s.order.begin(), s.order.end(), [&](int a, int b) {
			return std::atan2(p[size_t(a)][1] - m[1], p[size_t(a)][0] - m[0]) < std::atan2(p[size_t(b)][1] - m[1], p[size_t(b)][0] - m[0]);
		});
	}
	std::vector<int> cornerIdx;
	auto loop = [&](const Plane& P, std::vector<Vertex>& out) {
		cornerIdx.clear();
		for (size_t i = 0; i < k; ++i)
		{
			const int ia = s.order[i], ib = s.order[(i + 1) % k];
			const Plane& A = *sides[size_t(ia)];
			const Plane& B = *sides[size_t(ib)];
			if (std::fabs(dot3(A.n, B.n)) > cosMin)
			{
				// parallel neighbours (a jog of the facade / wall): two vertices joined by a
				// connecting segment across, half way between the ends of the two sides
				const Seg2 &SA = seg2[size_t(ia)], &SB = seg2[size_t(ib)];
				if (!SA.ok || !SB.ok)
				{
					s.error = "neighbouring sides parallel";
					s.badA = ia, s.badB = ib;
					return false;
				}
				// ends facing each other: the end of A nearest to B, the end of B nearest to A
				auto nearEnd = [](const Seg2& S, const Seg2& O) {
					const auto a = S.at(S.s0), b = S.at(S.s1);
					double da = 1e300, db = 1e300;
					for (double t : {O.s0, O.s1})
					{
						const auto q = O.at(t);
						da = std::min(da, std::hypot(a[0] - q[0], a[1] - q[1]));
						db = std::min(db, std::hypot(b[0] - q[0], b[1] - q[1]));
					}
					return da < db ? a : b;
				};
				const auto ea = nearEnd(SA, SB), eb = nearEnd(SB, SA);
				const std::array<double, 2> mid = {0.5 * (ea[0] + eb[0]), 0.5 * (ea[1] + eb[1])};
				// the joint line through `mid`, perpendicular to the sides
				const double nx = SA.u[0], ny = SA.u[1];
				for (const Plane* S : {&A, &B})
				{
					// point on S and P with (q - mid) . u = 0 in the base frame
					double jn[3] = {nx * e1[0] + ny * e2[0], nx * e1[1] + ny * e2[1], nx * e1[2] + ny * e2[2]};
					const double jd = mid[0] * nx + mid[1] * ny;
					double x[3];
					if (!solve3(S->n, dot3(S->n, S->c), P.n, dot3(P.n, P.c), jn, jd, x))
					{
						s.error = "neighbouring sides parallel";
						s.badA = ia, s.badB = ib;
						return false;
					}
					out.push_back(Vertex{x[0], x[1], x[2]});
				}
				cornerIdx.push_back(int(out.size()) - 2);
				continue;
			}
			double x[3];
			if (!solve3(A.n, dot3(A.n, A.c), B.n, dot3(B.n, B.c), P.n, dot3(P.n, P.c), x))
			{
				s.error = "neighbouring sides parallel";
				s.badA = s.order[i], s.badB = s.order[(i + 1) % k];
				return false;
			}
			cornerIdx.push_back(int(out.size()));
			out.push_back(Vertex{x[0], x[1], x[2]});
		}
		return true;
	};
	if (!loop(base, s.bottom) || (top && !loop(*top, s.top)))
		return s;
	const size_t nv = s.bottom.size();
	// 2D checks: simple polygon, area, angles
	std::vector<std::array<double, 2>> q(nv);
	for (size_t i = 0; i < nv; ++i)
		q[i] = {dot3(s.bottom[i].data(), e1), dot3(s.bottom[i].data(), e2)};
	auto cross2 = [](const std::array<double, 2>& o, const std::array<double, 2>& a, const std::array<double, 2>& b) {
		return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
	};
	for (size_t i = 0; i < nv; ++i)
		for (size_t j = i + 1; j < nv; ++j)
		{
			if (j == i + 1 || (i == 0 && j == nv - 1))
				continue; // adjacent edges
			const auto &a = q[i], &b = q[(i + 1) % nv], &c = q[j], &d = q[(j + 1) % nv];
			const double d1 = cross2(a, b, c), d2 = cross2(a, b, d), d3 = cross2(c, d, a), d4 = cross2(c, d, b);
			if (((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0)))
			{
				s.error = "outline crosses itself";
				return s;
			}
		}
	double area2 = 0;
	for (size_t i = 0; i < nv; ++i)
	{
		const auto &a = q[i], &b = q[(i + 1) % nv];
		area2 += a[0] * b[1] - a[1] * b[0];
		const double L = std::hypot(b[0] - a[0], b[1] - a[1]);
		s.sideLengths.push_back(L);
		s.perimeter += L;
	}
	s.area = std::fabs(area2) / 2.0;
	s.corners.resize(nv);
	for (size_t i = 0; i < nv; ++i)
		s.corners[i] = int(i);
	const double orient = area2 >= 0 ? 1.0 : -1.0;
	for (size_t i = 0; i < nv; ++i)
	{
		const auto &p0 = q[(i + nv - 1) % nv], &p1 = q[i], &p2 = q[(i + 1) % nv];
		const double ax = p0[0] - p1[0], ay = p0[1] - p1[1], bx = p2[0] - p1[0], by = p2[1] - p1[1];
		double ang = std::atan2(ax * by - ay * bx, ax * bx + ay * by) * 180.0 / kPi; // signed angle from a to b
		ang = orient > 0 ? (ang < 0 ? -ang : 360.0 - ang) : (ang > 0 ? ang : 360.0 + ang);
		s.cornerAnglesDeg.push_back(ang);
	}
	s.ok = true;
	return s;
}

// ===================================================================================== joining
JoinResult joinEdges(const std::vector<std::vector<Vertex>>& linesIn, const JoinParams& p)
{
	JoinResult out;
	std::vector<std::vector<Vertex>> L;
	for (const auto& l : linesIn)
		if (l.size() >= 2)
			L.push_back(l);
	const size_t nE = 2 * L.size();
	struct EndInfo
	{
		Vertex P;
		double d[3];
		double segLen;
	};
	std::vector<EndInfo> E(nE);
	for (size_t i = 0; i < L.size(); ++i)
		for (int e = 0; e < 2; ++e)
		{
			const Vertex& P = e == 0 ? L[i].front() : L[i].back();
			const Vertex& Q = e == 0 ? L[i][1] : L[i][L[i].size() - 2];
			double d[3] = {P[0] - Q[0], P[1] - Q[1], P[2] - Q[2]};
			const double len = std::sqrt(dot3(d, d));
			EndInfo& ei = E[2 * i + size_t(e)];
			ei.P = P;
			ei.segLen = len;
			for (int k = 0; k < 3; ++k)
				ei.d[k] = len > 0 ? d[k] / len : 0.0;
		}
	struct Cand
	{
		double cost;
		size_t a, b;
		Vertex C;
	};
	std::vector<Cand> cands;
	const double cosMin = std::cos(p.minAngleDeg * kPi / 180.0);
	for (size_t a = 0; a < nE; ++a)
		for (size_t b = a + 1; b < nE; ++b)
		{
			if (a / 2 == b / 2)
				continue; // two ends of the same line
			const EndInfo &A = E[a], &B = E[b];
			const double dd = dot3(A.d, B.d);
			if (std::fabs(dd) > cosMin || A.segLen <= 0 || B.segLen <= 0)
				continue;
			const double w[3] = {A.P[0] - B.P[0], A.P[1] - B.P[1], A.P[2] - B.P[2]};
			if (std::sqrt(dot3(w, w)) > 2.0 * p.maxExtend + p.maxSkew)
				continue;
			// closest points of the lines A.P + t A.d and B.P + s B.d
			const double den = 1.0 - dd * dd;
			const double t = (dd * dot3(w, B.d) - dot3(w, A.d)) / den;
			const double s = (dot3(w, B.d) - dd * dot3(w, A.d)) / den;
			if (t > p.maxExtend || s > p.maxExtend || t < -0.9 * A.segLen || s < -0.9 * B.segLen)
				continue;
			Vertex pa, pb;
			for (int k = 0; k < 3; ++k)
				pa[k] = A.P[k] + t * A.d[k], pb[k] = B.P[k] + s * B.d[k];
			const double g[3] = {pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2]};
			if (std::sqrt(dot3(g, g)) > p.maxSkew)
				continue;
			cands.push_back({std::fabs(t) + std::fabs(s), a, b, Vertex{(pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2, (pa[2] + pb[2]) / 2}});
		}
	std::sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.cost < y.cost; });
	std::vector<long> partner(nE, -1);
	for (const Cand& c : cands)
	{
		if (partner[c.a] >= 0 || partner[c.b] >= 0)
			continue;
		partner[c.a] = long(c.b);
		partner[c.b] = long(c.a);
		for (size_t end : {c.a, c.b})
		{
			auto& line = L[end / 2];
			(end % 2 == 0 ? line.front() : line.back()) = c.C;
		}
		++out.corners;
	}
	if (!p.chain)
	{
		out.lines = std::move(L);
		out.closed.assign(out.lines.size(), false);
		return out;
	}
	// chains: follow partner links from a free end (open chains), then the remaining loops
	std::vector<bool> used(L.size(), false);
	auto walk = [&](size_t startEnd, bool loop) {
		std::vector<Vertex> chain;
		size_t end = startEnd;
		for (;;)
		{
			const size_t li = end / 2;
			if (used[li])
				break;
			used[li] = true;
			std::vector<Vertex> seg = L[li];
			if (end % 2 == 1) // entering through its end: walk it backwards
				std::reverse(seg.begin(), seg.end());
			chain.insert(chain.end(), chain.empty() ? seg.begin() : seg.begin() + 1, seg.end());
			const size_t exitEnd = (end % 2 == 0) ? end + 1 : end - 1;
			if (partner[exitEnd] < 0)
				break;
			end = size_t(partner[exitEnd]);
		}
		if (loop && chain.size() > 2)
			chain.pop_back(); // the first vertex repeated at the end
		out.lines.push_back(std::move(chain));
		out.closed.push_back(loop);
	};
	for (size_t e = 0; e < nE; ++e)
		if (!used[e / 2] && partner[e] < 0)
			walk(e, false);
	for (size_t i = 0; i < L.size(); ++i)
		if (!used[i])
			walk(2 * i, true);
	return out;
}

// ===================================================================================== deviation map
Deviation deviationFromPlane(const Index& index, const std::vector<uint32_t>& members, const double nRef[3], Reference ref)
{
	Deviation D;
	if (members.size() < 30)
	{
		D.error = "plane too small";
		return D;
	}
	const float* X = index.xyz();
	Moments m;
	const float* O = X + 3 * size_t(members[0]);
	m.o[0] = O[0], m.o[1] = O[1], m.o[2] = O[2];
	for (uint32_t j : members)
		m.add(X + 3 * size_t(j));
	double n[3], c[3];
	if (!m.fit(n, c, nRef))
	{
		D.error = "plane too small";
		return D;
	}
	for (int k = 0; k < 3; ++k)
		D.fitN[k] = n[k];
	D.horizontal = std::fabs(n[2]) > 0.7;
	const double hz = std::sqrt(n[0] * n[0] + n[1] * n[1]);
	D.tiltMmPerM = D.horizontal ? 1000.0 * hz / std::max(1e-12, std::fabs(n[2])) : 1000.0 * std::fabs(n[2]) / std::max(1e-12, hz);
	if (ref == Reference::LevelOrPlumb)
	{
		if (D.horizontal)
			n[0] = 0, n[1] = 0, n[2] = n[2] > 0 ? 1.0 : -1.0;
		else
			n[0] /= hz, n[1] /= hz, n[2] = 0;
	}
	for (int k = 0; k < 3; ++k)
		D.n[k] = n[k], D.c[k] = c[k];
	D.d.resize(members.size());
	double s = 0, ss = 0;
	D.minv = std::numeric_limits<double>::max();
	D.maxv = -D.minv;
	size_t cnt[5] = {0, 0, 0, 0, 0};
	for (size_t i = 0; i < members.size(); ++i)
	{
		const float* Q = X + 3 * size_t(members[i]);
		const double r = (Q[0] - c[0]) * n[0] + (Q[1] - c[1]) * n[1] + (Q[2] - c[2]) * n[2];
		D.d[i] = float(r);
		s += r;
		ss += r * r;
		if (r < D.minv)
			D.minv = r, D.argMin = uint32_t(i);
		if (r > D.maxv)
			D.maxv = r, D.argMax = uint32_t(i);
		const double a = std::fabs(r);
		++cnt[a <= 0.002 ? 0 : a <= 0.005 ? 1 : a <= 0.010 ? 2 : a <= 0.020 ? 3 : 4];
	}
	const double N = double(members.size());
	D.mean = s / N;
	D.rms = std::sqrt(ss / N);
	double acc = 0;
	for (int k = 0; k < 5; ++k)
	{
		acc += double(cnt[k]) / N;
		D.share[k] = k < 4 ? acc : double(cnt[4]) / N; // cumulative up to 20 mm, then the rest
	}
	std::vector<float> sorted(D.d);
	auto pct = [&](double q) {
		const size_t k = std::min(sorted.size() - 1, size_t(q * double(sorted.size() - 1) + 0.5));
		std::nth_element(sorted.begin(), sorted.begin() + long(k), sorted.end());
		return double(sorted[k]);
	};
	D.p5 = pct(0.05);
	D.p50 = pct(0.50);
	D.p95 = pct(0.95);
	D.ok = true;
	return D;
}

// ===================================================================================== room from one click
Room roomFromClick(const Index& index, const Segmentation& seg, const float click[3], const RoomParams& p)
{
	Room R;
	if (!seg.valid())
	{
		R.error = "no segmentation";
		return R;
	}
	const int32_t fr = regionAt(index, seg, click);
	if (fr < 0)
	{
		R.error = "click on the floor";
		return R;
	}
	R.floor = planeFromRegion(index, seg, fr, click, 0);
	if (!R.floor.ok || R.floor.n[2] < 0.866)
	{
		R.error = "click on the floor";
		return R;
	}
	const float* X = index.xyz();
	const float* Nn = index.normals();
	const double px = click[0], py = click[1];
	const double hFloor = R.floor.c[2] - (R.floor.n[0] * (px - R.floor.c[0]) + R.floor.n[1] * (py - R.floor.c[1])) / R.floor.n[2];

	// ceiling: lowest horizontal surface facing down above the click, covering it in plan
	double hCeil = 0;
	{
		double bestH = 1e300;
		int32_t best = -1;
		for (size_t r = 0; r < seg.regionCount(); ++r)
		{
			const uint32_t b = seg.offsets[r], e = seg.offsets[r + 1];
			if (e - b < 200)
				continue;
			double nz = 0;
			for (uint32_t k = b; k < e; k += 7)
				nz += Nn[3 * size_t(seg.members[k]) + 2];
			if (nz / double((e - b + 6) / 7) > -0.866)
				continue;
			double hmin = 1e300;
			for (uint32_t k = b; k < e; ++k)
			{
				const float* Q = X + 3 * size_t(seg.members[k]);
				if (std::hypot(Q[0] - px, Q[1] - py) < 0.5 && Q[2] > hFloor + 1.5)
					hmin = std::min(hmin, double(Q[2]));
			}
			if (hmin < bestH)
				bestH = hmin, best = int32_t(r);
		}
		if (best >= 0)
		{
			R.ceiling = planeFromRegion(index, seg, best, click, 0);
			hCeil = bestH;
		}
	}
	// candidate walls: vertical regions (normal signs are not trusted: oriented toward the click)
	struct Wall
	{
		Moments m;
		double n[3], c[3];
		double zmin, zmax;
		double size;
		std::vector<int32_t> regions;
	};
	std::vector<Wall> cand;
	for (size_t r = 0; r < seg.regionCount(); ++r)
	{
		const uint32_t b = seg.offsets[r], e = seg.offsets[r + 1];
		if (e - b < 50)
			continue;
		double ns[3] = {0, 0, 0};
		for (uint32_t k = b; k < e; ++k)
		{
			const float* nk = Nn + 3 * size_t(seg.members[k]);
			// sign-free mean: flip toward the first normal
			const float* n0 = Nn + 3 * size_t(seg.members[b]);
			const double s = (nk[0] * n0[0] + nk[1] * n0[1] + nk[2] * n0[2]) < 0 ? -1.0 : 1.0;
			for (int d = 0; d < 3; ++d)
				ns[d] += s * nk[d];
		}
		const double l = std::sqrt(dot3(ns, ns));
		if (!(l > 0) || std::fabs(ns[2] / l) > 0.25)
			continue;
		Wall w;
		const float* O = X + 3 * size_t(seg.members[b]);
		w.m.o[0] = O[0], w.m.o[1] = O[1], w.m.o[2] = O[2];
		w.zmin = 1e300, w.zmax = -1e300;
		for (uint32_t k = b; k < e; ++k)
		{
			const float* Q = X + 3 * size_t(seg.members[k]);
			w.m.add(Q);
			w.zmin = std::min(w.zmin, double(Q[2]));
			w.zmax = std::max(w.zmax, double(Q[2]));
		}
		const double ref[3] = {ns[0] / l, ns[1] / l, ns[2] / l};
		if (!w.m.fit(w.n, w.c, ref))
			continue;
		if ((px - w.c[0]) * w.n[0] + (py - w.c[1]) * w.n[1] < 0)
			for (double& v : w.n)
				v = -v;
		// only what overlaps the storey of the click at all
		const double top = R.ceiling.ok ? hCeil : hFloor + 3.0;
		if (w.zmax < hFloor + 0.3 || w.zmin > top - 0.3)
			continue;
		w.size = double(e - b);
		w.regions.push_back(int32_t(r));
		cand.push_back(std::move(w));
	}
	// merge coplanar pieces (a wall split by a passage, a picture, furniture...), biggest first
	std::sort(cand.begin(), cand.end(), [](const Wall& a, const Wall& b) { return a.size > b.size; });
	const double cosMerge = std::cos(p.mergeAngleDeg * kPi / 180.0);
	std::vector<Wall> merged;
	for (Wall& w : cand)
	{
		bool done = false;
		for (Wall& W : merged)
			if (dot3(w.n, W.n) > cosMerge && std::fabs((w.c[0] - W.c[0]) * W.n[0] + (w.c[1] - W.c[1]) * W.n[1] + (w.c[2] - W.c[2]) * W.n[2]) < p.mergeOffset)
			{
				const double dO[3] = {w.m.o[0] - W.m.o[0], w.m.o[1] - W.m.o[1], w.m.o[2] - W.m.o[2]};
				for (int a = 0; a < 3; ++a)
					for (int b2 = a; b2 < 3; ++b2)
						W.m.s2[a][b2] += w.m.s2[a][b2] + w.m.s1[a] * dO[b2] + dO[a] * w.m.s1[b2] + double(w.m.n) * dO[a] * dO[b2];
				for (int a = 0; a < 3; ++a)
					W.m.s1[a] += w.m.s1[a] + double(w.m.n) * dO[a];
				W.m.n += w.m.n;
				double nn[3], cc[3];
				if (W.m.fit(nn, cc, W.n))
					for (int k = 0; k < 3; ++k)
						W.n[k] = nn[k], W.c[k] = cc[k];
				W.zmin = std::min(W.zmin, w.zmin), W.zmax = std::max(W.zmax, w.zmax);
				W.size += w.size;
				W.regions.insert(W.regions.end(), w.regions.begin(), w.regions.end());
				done = true;
				break;
			}
		if (!done)
			merged.push_back(std::move(w));
	}
	// a room wall rises high enough above the floor (furniture, skirting, a suspended ceiling may
	// hide its bottom or top); low partitions / wardrobes / parapets are not room walls
	const double roomH = R.ceiling.ok ? hCeil - hFloor : 2.5;
	for (const Wall& W : merged)
	{
		if (W.zmax < hFloor + std::min(p.minWallHeight, 0.6 * roomH))
			continue;
		if (W.zmin > hFloor + 0.5 * roomH)
			continue;
		if (R.ceiling.ok && W.zmax < hCeil - std::max(0.3, 0.3 * roomH))
			continue;
		Plane P;
		P.ok = true;
		for (int k = 0; k < 3; ++k)
			P.n[k] = W.n[k], P.c[k] = W.c[k];
		for (int32_t r : W.regions)
			for (uint32_t k = seg.offsets[size_t(r)]; k < seg.offsets[size_t(r) + 1]; ++k)
				P.members.push_back(seg.members[k]);
		R.candidates.push_back(std::move(P));
	}
	if (!p.ceiling)
		R.ceiling = Plane{};
	Room S = roomFromWalls(index, R.floor, R.ceiling, R.candidates, click, p);
	S.candidates = std::move(R.candidates);
	return S;
}

Room roomFromWalls(const Index& index, const Plane& floor, const Plane& ceiling, const std::vector<Plane>& walls, const float click[3], const RoomParams& p)
{
	Room R;
	R.floor = floor;
	R.ceiling = ceiling;
	const float* X = index.xyz();
	const double px = click[0], py = click[1];
	// plan lines + extents along the wall (normals toward the click)
	struct Line
	{
		double n2[2], u[2], c[2], s0, s1;
	};
	std::vector<Line> lines;
	std::vector<size_t> lineWall;
	for (size_t i = 0; i < walls.size(); ++i)
	{
		const Plane& W = walls[i];
		const double h = std::hypot(W.n[0], W.n[1]);
		if (!(h > 0.5))
			continue;
		Line L;
		L.n2[0] = W.n[0] / h, L.n2[1] = W.n[1] / h;
		if ((px - W.c[0]) * L.n2[0] + (py - W.c[1]) * L.n2[1] < 0)
			L.n2[0] = -L.n2[0], L.n2[1] = -L.n2[1];
		L.u[0] = -L.n2[1], L.u[1] = L.n2[0];
		L.c[0] = W.c[0], L.c[1] = W.c[1];
		L.s0 = 1e300, L.s1 = -1e300;
		for (uint32_t k : W.members)
		{
			const float* Q = X + 3 * size_t(k);
			const double s = (Q[0] - L.c[0]) * L.u[0] + (Q[1] - L.c[1]) * L.u[1];
			L.s0 = std::min(L.s0, s), L.s1 = std::max(L.s1, s);
		}
		if (W.members.empty())
			L.s0 = -1e6, L.s1 = 1e6;
		if (L.s1 - L.s0 < p.minWallLength)
			continue;
		lines.push_back(L);
		lineWall.push_back(i);
	}
	R.wallsFound = lines.size();
	if (lines.size() < 3)
	{
		R.error = "too few walls";
		for (size_t i : lineWall)
			R.walls.push_back(walls[i]);
		return R;
	}
	// rays: nearest wall facing the click in every direction
	std::vector<int> hit(size_t(p.rays), -1);
	for (int k = 0; k < p.rays; ++k)
	{
		const double a = 2 * kPi * k / p.rays, dx = std::cos(a), dy = std::sin(a);
		double best = 1e300;
		for (size_t i = 0; i < lines.size(); ++i)
		{
			const Line& L = lines[i];
			const double den = L.n2[0] * dx + L.n2[1] * dy;
			if (den >= -1e-9)
				continue;
			const double t = (L.n2[0] * (L.c[0] - px) + L.n2[1] * (L.c[1] - py)) / den;
			if (t <= 0 || t >= best)
				continue;
			const double s = (px + t * dx - L.c[0]) * L.u[0] + (py + t * dy - L.c[1]) * L.u[1];
			if (s < L.s0 - 0.25 || s > L.s1 + 0.25)
				continue;
			best = t;
			hit[size_t(k)] = int(i);
		}
	}
	std::vector<int> count(lines.size(), 0);
	for (int h : hit)
		if (h >= 0)
			++count[size_t(h)];
	std::vector<int> seq;
	for (int h : hit)
	{
		if (h < 0 || count[size_t(h)] < p.minRays)
			continue;
		if (seq.empty() || seq.back() != h)
			seq.push_back(h);
	}
	while (seq.size() > 1 && seq.front() == seq.back())
		seq.pop_back();
	for (int i : seq)
		R.walls.push_back(walls[lineWall[size_t(i)]]);
	if (seq.size() < 3)
	{
		R.error = "too few walls";
		return R;
	}
	// a direction no wall closes (an open passage, a missing wall): reported, the outline is still
	// closed by the neighbouring walls
	size_t open = 0;
	for (int h : hit)
		open += h < 0;
	R.openRays = double(open) / double(p.rays);
	std::vector<const Plane*> sides;
	for (const Plane& W : R.walls)
		sides.push_back(&W);
	R.shape = closedShape(sides, R.floor, R.ceiling.ok ? &R.ceiling : nullptr, false, 10.0, &index);
	if (!R.shape.ok)
	{
		R.error = R.shape.error;
		return R;
	}
	R.ok = true;
	return R;
}

// ===================================================================================== openings
Openings findOpenings(const Index& index, const Plane& wall, const OpeningParams& p)
{
	Openings O;
	if (!wall.ok || wall.members.size() < 100)
	{
		O.error = "plane too small";
		return O;
	}
	if (std::fabs(wall.n[2]) > 0.5)
	{
		O.error = "not a wall";
		return O;
	}
	const float* X = index.xyz();
	// wall frame: u horizontal along the wall, v up the wall, n toward the room (the normals point
	// toward the scanner)
	const double* n = wall.n;
	double u[3] = {-n[1], n[0], 0.0};
	{
		const double l = std::hypot(u[0], u[1]);
		u[0] /= l, u[1] /= l;
	}
	const double v[3] = {n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]};
	for (int k = 0; k < 3; ++k)
		O.origin[k] = wall.c[k], O.u[k] = u[k], O.v[k] = v[k];
	auto toUV = [&](const float* Q, double& a, double& b, double& d) {
		const double q[3] = {Q[0] - wall.c[0], Q[1] - wall.c[1], Q[2] - wall.c[2]};
		a = dot3(q, u), b = dot3(q, v), d = dot3(q, n);
	};
	double a0 = 1e300, a1 = -1e300, b0 = 1e300, b1 = -1e300;
	for (size_t i = 0; i < wall.members.size(); ++i)
	{
		double a, b, d;
		toUV(X + 3 * size_t(wall.members[i]), a, b, d);
		a0 = std::min(a0, a), a1 = std::max(a1, a), b0 = std::min(b0, b), b1 = std::max(b1, b);
	}
	// the wall's points: every point on the plane inside its extent (not only the clicked segment:
	// a lintel or a narrow pier the segmentation split off would otherwise open the hole to a side)
	std::vector<std::array<double, 2>> wp;
	{
		const float* Nw = index.normals();
		const double tol = std::max(0.02, 2.0 * wall.rms);
		for (size_t j = 0; j < index.size(); ++j)
		{
			double a, b, d;
			toUV(X + 3 * j, a, b, d);
			if (a < a0 || a > a1 || b < b0 || b > b1 || std::fabs(d) > tol)
				continue;
			if (Nw && std::fabs(Nw[3 * j] * n[0] + Nw[3 * j + 1] * n[1] + Nw[3 * j + 2] * n[2]) < 0.85)
				continue;
			wp.push_back({a, b});
		}
	}
	const double cell = p.cell;
	const int W = int((a1 - a0) / cell) + 1, H = int((b1 - b0) / cell) + 1;
	if (W < 3 || H < 3 || double(W) * H > 2.5e7)
	{
		O.error = "wall too small or too large";
		return O;
	}
	std::vector<uint8_t> occ(size_t(W) * size_t(H), 0);
	auto cellOf = [&](double a, double b, int& i, int& j) {
		i = std::min(W - 1, std::max(0, int((a - a0) / cell)));
		j = std::min(H - 1, std::max(0, int((b - b0) / cell)));
	};
	for (const auto& q : wp)
	{
		int i, j;
		cellOf(q[0], q[1], i, j);
		occ[size_t(j) * size_t(W) + size_t(i)] = 1;
	}
	// close single-cell sampling gaps (a cell with occupied left+right or up+down neighbours)
	{
		std::vector<uint8_t> o2(occ);
		for (int j = 1; j + 1 < H; ++j)
			for (int i = 1; i + 1 < W; ++i)
			{
				const size_t k = size_t(j) * size_t(W) + size_t(i);
				if (!occ[k] && ((occ[k - 1] && occ[k + 1]) || (occ[k - size_t(W)] && occ[k + size_t(W)])))
					o2[k] = 1;
			}
		occ.swap(o2);
	}
	// evidence behind / in front of the wall for every cell
	std::vector<uint32_t> behind(occ.size(), 0), front(occ.size(), 0);
	const float* Nn = index.normals();
	for (size_t j = 0; j < index.size(); ++j)
	{
		double a, b, d;
		toUV(X + 3 * j, a, b, d);
		if (a < a0 || a > a1 || b < b0 || b > b1 || std::fabs(d) <= p.depth || d > p.maxFront)
			continue; // in front: only what is close enough to shadow the wall (not the opposite wall)
		// floors / ceilings / sills seen in the hole say nothing about it (normal along the wall's v)
		const double nv = Nn[3 * j] * v[0] + Nn[3 * j + 1] * v[1] + Nn[3 * j + 2] * v[2];
		if (std::fabs(nv) > 0.8)
			continue;
		int ci, cj;
		cellOf(a, b, ci, cj);
		(d < 0 ? behind : front)[size_t(cj) * size_t(W) + size_t(ci)]++;
	}
	// holes: 4-connected empty components not touching the left / right / top border
	std::vector<int32_t> comp(occ.size(), -1);
	std::vector<size_t> stack;
	int nc = 0;
	for (size_t s = 0; s < occ.size(); ++s)
	{
		if (occ[s] || comp[s] >= 0)
			continue;
		int i0 = W, i1 = -1, j0 = H, j1 = -1;
		size_t cells = 0;
		uint64_t nb = 0, nf = 0;
		bool touchSide = false, touchTop = false;
		stack.assign(1, s);
		comp[s] = nc;
		while (!stack.empty())
		{
			const size_t k = stack.back();
			stack.pop_back();
			const int i = int(k % size_t(W)), j = int(k / size_t(W));
			i0 = std::min(i0, i), i1 = std::max(i1, i), j0 = std::min(j0, j), j1 = std::max(j1, j);
			++cells;
			nb += behind[k], nf += front[k];
			touchSide |= (i == 0 || i == W - 1);
			touchTop |= (j == H - 1);
			const int di[4] = {1, -1, 0, 0}, dj[4] = {0, 0, 1, -1};
			for (int t = 0; t < 4; ++t)
			{
				const int ii = i + di[t], jj = j + dj[t];
				if (ii < 0 || jj < 0 || ii >= W || jj >= H)
					continue;
				const size_t kk = size_t(jj) * size_t(W) + size_t(ii);
				if (!occ[kk] && comp[kk] < 0)
				{
					comp[kk] = nc;
					stack.push_back(kk);
				}
			}
		}
		++nc;
#ifdef EDGE_DEBUG
		fprintf(stderr, "comp %d cells %zu i %d-%d j %d-%d side %d top %d nb %llu nf %llu\n", nc, cells, i0, i1, j0, j1, touchSide, touchTop, (unsigned long long)nb, (unsigned long long)nf);
#endif
		double ou0 = a0 + i0 * cell, ou1 = a0 + (i1 + 1) * cell, ov0 = b0 + j0 * cell, ov1 = b0 + (j1 + 1) * cell;
		if (ou1 - ou0 < p.minWidth || ov1 - ov0 < p.minHeight)
		{
			if (cells >= 4)
				++O.rejSmall;
			continue;
		}
		++O.holes;
		if (touchSide || touchTop)
		{
			++O.rejBorder;
			continue;
		}
		// a hole mostly empty inside its bounding box (not an L-shaped occlusion pattern)
		if (double(cells) < 0.6 * double(i1 - i0 + 1) * double(j1 - j0 + 1))
		{
			++O.rejShape;
			continue;
		}
		const double share = (nb + nf) ? double(nb) / double(nb + nf) : 0.0;
		const bool nothing = (nb + nf) == 0;
		if (!nothing && share < p.minBehind)
		{
			++O.rejShadow;
			continue; // shadow of something in front of the wall
		}
		// refine the edges from the wall points framing the hole
		const double mu = 0.5 * (ou0 + ou1), mv = 0.5 * (ov0 + ov1), reach = 2.5 * cell;
		double L = ou0 - reach, Rr = ou1 + reach, B = ov0 - reach, T = ov1 + reach;
		double eL = -1e300, eR = 1e300, eB = -1e300, eT = 1e300;
		for (const auto& q : wp)
		{
			if (q[1] > ov0 + cell && q[1] < ov1 - cell)
			{
				if (q[0] >= L && q[0] < mu)
					eL = std::max(eL, q[0]);
				if (q[0] <= Rr && q[0] > mu)
					eR = std::min(eR, q[0]);
			}
			if (q[0] > ou0 + cell && q[0] < ou1 - cell)
			{
				if (q[1] >= B && q[1] < mv)
					eB = std::max(eB, q[1]);
				if (q[1] <= T && q[1] > mv)
					eT = std::min(eT, q[1]);
			}
		}
		Opening op;
		op.u0 = eL > -1e299 ? eL : ou0;
		op.u1 = eR < 1e299 ? eR : ou1;
		op.v0 = eB > -1e299 ? eB : ov0;
		op.v1 = eT < 1e299 ? eT : ov1;
		const bool atBottom = j0 == 0;
		if (atBottom)
			op.v0 = b0; // a door reaches the bottom of the wall
		op.width = op.u1 - op.u0;
		op.height = op.v1 - op.v0;
		op.sill = op.v0 - b0;
		op.door = atBottom || op.sill < 0.10;
		op.behindShare = share;
		op.uncertain = nothing;
		const double uv[4][2] = {{op.u0, op.v0}, {op.u1, op.v0}, {op.u1, op.v1}, {op.u0, op.v1}};
		for (int k = 0; k < 4; ++k)
			for (int d = 0; d < 3; ++d)
				op.corners[size_t(k)][size_t(d)] = wall.c[d] + uv[k][0] * u[d] + uv[k][1] * v[d];
		O.list.push_back(op);
	}
	std::sort(O.list.begin(), O.list.end(), [](const Opening& a, const Opening& b) { return a.u0 < b.u0; });
	O.ok = true;
	return O;
}

// ===================================================================================== floor plan
FloorPlan floorPlan(const Index& index, const Segmentation& seg, const float click[3], const FloorPlanParams& p)
{
	FloorPlan F;
	if (!seg.valid())
	{
		F.error = "no segmentation";
		return F;
	}
	const int32_t fr = regionAt(index, seg, click);
	if (fr < 0)
	{
		F.error = "click on the floor";
		return F;
	}
	const Plane floor = planeFromRegion(index, seg, fr, click, 0);
	if (!floor.ok || std::fabs(floor.n[2]) < 0.866)
	{
		F.error = "click on the floor";
		return F;
	}
	const double hFloor = floor.c[2] - (floor.n[0] * (click[0] - floor.c[0]) + floor.n[1] * (click[1] - floor.c[1])) / floor.n[2];
	const double hc = hFloor + p.cutAbove;
	F.floorZ = hFloor;
	F.cutZ = hc;
	const float* X = index.xyz();
	const float* Nn = index.normals();
	std::vector<std::vector<Vertex>> segs;
	for (size_t r = 0; r < seg.regionCount(); ++r)
	{
		const uint32_t b = seg.offsets[r], e = seg.offsets[r + 1];
		if (e - b < 30)
			continue;
		// vertical surfaces crossing the cut
		double ns[3] = {0, 0, 0};
		const float* n0 = Nn + 3 * size_t(seg.members[b]);
		Moments m;
		const float* O = X + 3 * size_t(seg.members[b]);
		m.o[0] = O[0], m.o[1] = O[1], m.o[2] = O[2];
		std::vector<uint32_t> band;
		for (uint32_t k = b; k < e; ++k)
		{
			const uint32_t j = seg.members[k];
			const float* nk = Nn + 3 * size_t(j);
			const double s = (nk[0] * n0[0] + nk[1] * n0[1] + nk[2] * n0[2]) < 0 ? -1.0 : 1.0;
			for (int d = 0; d < 3; ++d)
				ns[d] += s * nk[d];
			m.add(X + 3 * size_t(j));
			if (std::fabs(X[3 * size_t(j) + 2] - hc) <= p.band)
				band.push_back(j);
		}
		const double l = std::sqrt(dot3(ns, ns));
		if (!(l > 0) || std::fabs(ns[2] / l) > 0.25 || band.size() < 10)
			continue;
		const double ref[3] = {ns[0] / l, ns[1] / l, ns[2] / l};
		double n[3], cc[3];
		if (!m.fit(n, cc, ref))
			continue;
		const double a = std::hypot(n[0], n[1]);
		const double nh[2] = {n[0] / a, n[1] / a}, u[2] = {-nh[1], nh[0]};
		// the wall's line at the cut height
		const double t = -n[2] * (hc - cc[2]) / a;
		const double p0[2] = {cc[0] + nh[0] * t, cc[1] + nh[1] * t};
		std::vector<double> s;
		s.reserve(band.size());
		for (uint32_t j : band)
			s.push_back((X[3 * size_t(j)] - p0[0]) * u[0] + (X[3 * size_t(j) + 1] - p0[1]) * u[1]);
		std::sort(s.begin(), s.end());
		// runs without a gap (doors split the wall)
		size_t k0 = 0;
		for (size_t k = 1; k <= s.size(); ++k)
			if (k == s.size() || s[k] - s[k - 1] > p.gap)
			{
				const double s0 = s[k0], s1 = s[k - 1];
				if (s1 - s0 >= p.minLength)
					segs.push_back({Vertex{p0[0] + u[0] * s0, p0[1] + u[1] * s0, hc}, Vertex{p0[0] + u[0] * s1, p0[1] + u[1] * s1, hc}});
				k0 = k;
			}
	}
	F.segments = segs.size();
	if (segs.empty())
	{
		F.error = "no walls at the cut";
		return F;
	}
	JoinParams jp;
	jp.maxExtend = p.joinDist;
	jp.maxSkew = 0.02;
	jp.minAngleDeg = 20.0;
	jp.chain = true;
	const JoinResult J = joinEdges(segs, jp);
	F.lines = J.lines;
	F.closed = J.closed;
	F.corners = J.corners;
	F.ok = true;
	return F;
}

// ===================================================================================== spot heights
std::vector<Vertex> spotGrid(const Index& index, double spacing, double radius, size_t minPoints)
{
	std::vector<Vertex> out;
	if (!index.hasGround() || spacing <= 0 || radius <= 0)
		return out;
	const float* X = index.xyz();
	double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
	std::vector<uint32_t> g;
	for (size_t i = 0; i < index.size(); ++i)
		if (index.isGround(uint32_t(i)))
		{
			g.push_back(uint32_t(i));
			for (int d = 0; d < 2; ++d)
				lo[d] = std::min(lo[d], double(X[3 * i + d])), hi[d] = std::max(hi[d], double(X[3 * i + d]));
		}
	if (g.empty())
		return out;
	// 2D buckets of the terrain points (cell = radius)
	const int nx = int((hi[0] - lo[0]) / radius) + 1, ny = int((hi[1] - lo[1]) / radius) + 1;
	if (double(nx) * ny > 5e7)
		return out;
	std::vector<uint32_t> start(size_t(nx) * size_t(ny) + 1, 0), items(g.size());
	auto cellOf = [&](uint32_t i) { return size_t(int((X[3 * size_t(i) + 1] - lo[1]) / radius)) * size_t(nx) + size_t(int((X[3 * size_t(i)] - lo[0]) / radius)); };
	for (uint32_t i : g)
		start[cellOf(i) + 1]++;
	for (size_t k = 1; k < start.size(); ++k)
		start[k] += start[k - 1];
	std::vector<uint32_t> fill(start.begin(), start.end() - 1);
	for (uint32_t i : g)
		items[fill[cellOf(i)]++] = i;
	// nodes on multiples of the spacing
	const double x0 = std::ceil(lo[0] / spacing) * spacing, y0 = std::ceil(lo[1] / spacing) * spacing;
	std::vector<float> z;
	for (double y = y0; y <= hi[1]; y += spacing)
		for (double x = x0; x <= hi[0]; x += spacing)
		{
			z.clear();
			const int cx = int((x - lo[0]) / radius), cy = int((y - lo[1]) / radius);
			for (int dy = -1; dy <= 1; ++dy)
				for (int dx = -1; dx <= 1; ++dx)
				{
					const int xx = cx + dx, yy = cy + dy;
					if (xx < 0 || yy < 0 || xx >= nx || yy >= ny)
						continue;
					const size_t k = size_t(yy) * size_t(nx) + size_t(xx);
					for (uint32_t q = start[k]; q < start[k + 1]; ++q)
					{
						const float* P = X + 3 * size_t(items[q]);
						if (std::hypot(P[0] - x, P[1] - y) <= radius)
							z.push_back(P[2]);
					}
				}
			if (z.size() < minPoints)
				continue;
			std::nth_element(z.begin(), z.begin() + long(z.size() / 2), z.end());
			out.push_back(Vertex{x, y, z[z.size() / 2]});
		}
	return out;
}

// =====================================================================================
// straight segments and arcs

namespace
{
//! circle through a and b (in plan) fitted to the points between them (algebraic least squares on
//! the one free parameter: the position of the centre on the bisector); returns the max deviation
//! and the bulge, or a negative deviation when no proper arc fits (> 180 deg, too tight)
double fitArc(const std::vector<Vertex>& P, size_t i, size_t j, double minRadius, double& bulge)
{
	const double ax = P[i][0], ay = P[i][1], bx = P[j][0], by = P[j][1];
	const double dx = bx - ax, dy = by - ay, L = std::hypot(dx, dy);
	if (L < 1e-6 || j < i + 2)
		return -1;
	const double h = 0.5 * L, mx = 0.5 * (ax + bx), my = 0.5 * (ay + by);
	const double nx = -dy / L, ny = dx / L; // left normal of a -> b
	double sde = 0, see = 0, side = 0;
	for (size_t k = i + 1; k < j; ++k)
	{
		const double px = P[k][0] - mx, py = P[k][1] - my;
		const double d = px * px + py * py - h * h, e = 2 * (nx * px + ny * py);
		sde += d * e, see += e * e, side += nx * px + ny * py;
	}
	if (see < 1e-12)
		return -1;
	const double s = sde / see; // centre = m + s n
	const double R = std::sqrt(h * h + s * s);
	if (R < minRadius)
		return -1;
	const double cx = mx + s * nx, cy = my + s * ny;
	// the arc lies on the side of the points: its middle at m + sigma n
	const double sigma = side > 0 ? s + R : s - R;
	if (std::fabs(sigma) > h * (1 + 1e-9)) // more than a half circle
		return -1;
	double worst = 0;
	// points must lie on the arc between a and b (not on the rest of the circle)
	const double a0 = std::atan2(ay - cy, ax - cx), a1 = std::atan2(by - cy, bx - cx);
	const double am = std::atan2(my + sigma * ny - cy, mx + sigma * nx - cx);
	auto between = [&](double t) {
		// angle t inside the arc from a0 through am to a1
		auto norm = [](double x) {
			while (x < 0)
				x += 2 * 3.14159265358979;
			while (x >= 2 * 3.14159265358979)
				x -= 2 * 3.14159265358979;
			return x;
		};
		const double sm = norm(am - a0), s1 = norm(a1 - a0), st = norm(t - a0);
		return sm <= s1 ? st <= s1 + 1e-9 : (st >= s1 - 1e-9 || st < 1e-9);
	};
	for (size_t k = i + 1; k < j; ++k)
	{
		const double r = std::hypot(P[k][0] - cx, P[k][1] - cy);
		if (!between(std::atan2(P[k][1] - cy, P[k][0] - cx)))
			return -1;
		worst = std::max(worst, std::fabs(r - R));
	}
	bulge = -sigma / h; // arc bulging to the right of a -> b is counter-clockwise
	return worst;
}

//! max deviation of the points between i and j from the straight segment (in plan) and in height
//! from linear interpolation along it
double fitLine(const std::vector<Vertex>& P, size_t i, size_t j)
{
	const double ax = P[i][0], ay = P[i][1], bx = P[j][0], by = P[j][1];
	const double dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
	double worst = 0;
	for (size_t k = i + 1; k < j; ++k)
	{
		const double t = L2 > 0 ? std::max(0.0, std::min(1.0, ((P[k][0] - ax) * dx + (P[k][1] - ay) * dy) / L2)) : 0;
		worst = std::max(worst, std::hypot(P[k][0] - (ax + t * dx), P[k][1] - (ay + t * dy)));
	}
	return worst;
}

//! height deviation from linear interpolation along the path length
double heightDev(const std::vector<Vertex>& P, size_t i, size_t j)
{
	double total = 0;
	for (size_t k = i + 1; k <= j; ++k)
		total += std::hypot(P[k][0] - P[k - 1][0], P[k][1] - P[k - 1][1]);
	double s = 0, worst = 0;
	for (size_t k = i + 1; k < j; ++k)
	{
		s += std::hypot(P[k][0] - P[k - 1][0], P[k][1] - P[k - 1][1]);
		const double z = total > 0 ? P[i][2] + (P[j][2] - P[i][2]) * s / total : P[i][2];
		worst = std::max(worst, std::fabs(P[k][2] - z));
	}
	return worst;
}
} // namespace

std::vector<ArcVertex> fitLinesArcs(const std::vector<Vertex>& pts, double tol, double minRadius)
{
	std::vector<ArcVertex> out;
	if (pts.size() < 2)
	{
		for (const Vertex& p : pts)
			out.push_back({p, 0});
		return out;
	}
	const size_t n = pts.size();
	const double ztol = std::max(tol, 0.01);
	size_t i = 0;
	while (i + 1 < n)
	{
		// the longest straight piece and the longest arc from i
		size_t jl = i + 1;
		while (jl + 1 < n && fitLine(pts, i, jl + 1) <= tol && heightDev(pts, i, jl + 1) <= ztol)
			++jl;
		size_t ja = 0;
		double bulgeA = 0;
		for (size_t j = i + 2; j < n; ++j)
		{
			double b = 0;
			const double d = fitArc(pts, i, j, minRadius, b);
			if (d < 0 || d > tol || heightDev(pts, i, j) > ztol)
			{
				if (j > jl + 3) // a little beyond the last good arc: stop
					break;
				continue;
			}
			ja = j, bulgeA = b;
		}
		// an arc only where it saves vertices (and is not practically straight)
		if (ja > jl + 2 && std::fabs(bulgeA) > 1e-3)
		{
			out.push_back({pts[i], bulgeA});
			i = ja;
		}
		else
		{
			out.push_back({pts[i], 0});
			i = jl;
		}
	}
	out.push_back({pts[n - 1], 0});
	return out;
}

std::vector<Vertex> densifyArcs(const std::vector<ArcVertex>& v, bool closed, double maxChordErr)
{
	std::vector<Vertex> out;
	const size_t n = v.size();
	if (n == 0)
		return out;
	const size_t segs = closed ? n : n - 1;
	for (size_t k = 0; k < segs; ++k)
	{
		const Vertex& a = v[k].p;
		const Vertex& b = v[(k + 1) % n].p;
		out.push_back(a);
		const double bu = v[k].bulge;
		if (std::fabs(bu) < 1e-9)
			continue;
		const double dx = b[0] - a[0], dy = b[1] - a[1], L = std::hypot(dx, dy);
		if (L < 1e-9)
			continue;
		const double theta = 4 * std::atan(bu); // signed included angle, > 0 = counter-clockwise
		const double R = L / (2 * std::sin(std::fabs(theta) / 2));
		// centre: from the chord midpoint along the left normal (ccw) by R cos(theta/2)
		const double mx = 0.5 * (a[0] + b[0]), my = 0.5 * (a[1] + b[1]);
		const double nx = -dy / L, ny = dx / L;
		const double off = R * std::cos(std::fabs(theta) / 2) * (theta > 0 ? 1 : -1);
		const double cx = mx + off * nx, cy = my + off * ny;
		const double a0 = std::atan2(a[1] - cy, a[0] - cx);
		const double step = 2 * std::acos(std::max(-1.0, std::min(1.0, 1 - maxChordErr / R)));
		const int m = std::max(2, int(std::ceil(std::fabs(theta) / std::max(step, 1e-3))));
		for (int q = 1; q < m; ++q)
		{
			const double t = double(q) / m;
			const double ang = a0 + theta * t;
			out.push_back({cx + R * std::cos(ang), cy + R * std::sin(ang), a[2] + (b[2] - a[2]) * t});
		}
	}
	if (!closed)
		out.push_back(v.back().p);
	return out;
}

std::vector<ArcVertex> reversedArcs(const std::vector<ArcVertex>& v)
{
	std::vector<ArcVertex> r(v.size());
	const size_t n = v.size();
	for (size_t k = 0; k < n; ++k)
	{
		r[k].p = v[n - 1 - k].p;
		// the segment from r[k] to r[k+1] is v's segment from n-2-k to n-1-k, traversed backwards
		r[k].bulge = (k + 1 < n) ? -v[n - 2 - k].bulge : 0;
	}
	return r;
}

} // namespace edgecore
