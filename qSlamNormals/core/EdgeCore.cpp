#include "EdgeCore.h"

#include "SymEigen3.h"
#include "nanoflann.hpp"

#include <cstdio>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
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
	return i;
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

bool segment(const Index& index, const GrowParams& p, Segmentation& seg, const std::function<bool(double)>& progress)
{
	seg = Segmentation{};
	const size_t m = index.size();
	if (m < 3)
		return false;
	GrowParams gp = p;
	gp.maxRange = 0; // a region is the whole surface; the range is applied per click
	Grower g(index, *index.d->tree, gp);
	const float* Nn = index.normals();
	std::vector<uint8_t> taken(m, 0), tried(m, 0);
	std::vector<int32_t> label(m, -1);
	std::vector<std::vector<uint32_t>> regions;
	std::vector<uint32_t> idx(12);
	std::vector<float> d2(12);
	size_t done = 0;
	auto lastReport = std::chrono::steady_clock::now();
	for (size_t i = 0; i < m; ++i)
	{
		if (taken[i] || tried[i])
			continue;
		tried[i] = 1;
		// a good seed: most of its nearest neighbours share its normal
		const size_t f = index.d->tree->knnSearch(index.xyz() + 3 * i, 12, idx.data(), d2.data());
		const double ni[3] = {Nn[3 * i], Nn[3 * i + 1], Nn[3 * i + 2]};
		size_t agree = 0;
		for (size_t a = 0; a < f; ++a)
			agree += g.normalOk(idx[a], ni) ? 1 : 0;
		if (agree * 10 < f * 8)
			continue;
		double n[3], c[3];
		std::vector<uint32_t> mem = g.grow(uint32_t(i), taken, n, c);
		if (mem.size() < 30)
		{
			for (uint32_t j : mem)
			{
				taken[j] = 0; // let a real surface take these points later
				tried[j] = 1;
			}
			continue;
		}
		const int32_t id = int32_t(regions.size());
		for (uint32_t j : mem)
			label[j] = id;
		done += mem.size();
		regions.push_back(std::move(mem));
		if (progress && std::chrono::steady_clock::now() - lastReport > std::chrono::milliseconds(200))
		{
			lastReport = std::chrono::steady_clock::now();
			if (!progress(double(i) / double(m)))
				return false;
		}
	}
	seg.params = p;
	seg.label = std::move(label);
	seg.offsets.reserve(regions.size() + 1);
	seg.offsets.push_back(0);
	seg.members.reserve(done);
	for (auto& r : regions)
	{
		seg.members.insert(seg.members.end(), r.begin(), r.end());
		seg.offsets.push_back(uint32_t(seg.members.size()));
		std::vector<uint32_t>().swap(r);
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
	const size_t ns = std::max<size_t>(1, size_t(std::ceil((s1 - s0) / std::max(0.01, step))));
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
	Shape S = closedShape(sides, base, top, autoOrder, minAngleDeg);
	if (!S.ok)
		return S;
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

// ===================================================================================== closed shapes
Shape closedShape(const std::vector<const Plane*>& sides, const Plane& base, const Plane* top, bool autoOrder, double minAngleDeg)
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
	if (autoOrder)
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
	auto loop = [&](const Plane& P, std::vector<Vertex>& out) {
		for (size_t i = 0; i < k; ++i)
		{
			const Plane& A = *sides[size_t(s.order[i])];
			const Plane& B = *sides[size_t(s.order[(i + 1) % k])];
			if (std::fabs(dot3(A.n, B.n)) > cosMin)
			{
				s.error = "neighbouring sides parallel";
				s.badA = s.order[i], s.badB = s.order[(i + 1) % k];
				return false;
			}
			double x[3];
			if (!solve3(A.n, dot3(A.n, A.c), B.n, dot3(B.n, B.c), P.n, dot3(P.n, P.c), x))
			{
				s.error = "neighbouring sides parallel";
				s.badA = s.order[i], s.badB = s.order[(i + 1) % k];
				return false;
			}
			out.push_back(Vertex{x[0], x[1], x[2]});
		}
		return true;
	};
	if (!loop(base, s.bottom) || (top && !loop(*top, s.top)))
		return s;
	// 2D checks: simple polygon, area, angles
	std::vector<std::array<double, 2>> q(k);
	for (size_t i = 0; i < k; ++i)
		q[i] = {dot3(s.bottom[i].data(), e1), dot3(s.bottom[i].data(), e2)};
	auto cross2 = [](const std::array<double, 2>& o, const std::array<double, 2>& a, const std::array<double, 2>& b) {
		return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
	};
	for (size_t i = 0; i < k; ++i)
		for (size_t j = i + 1; j < k; ++j)
		{
			if (j == i + 1 || (i == 0 && j == k - 1))
				continue; // adjacent edges
			const auto &a = q[i], &b = q[(i + 1) % k], &c = q[j], &d = q[(j + 1) % k];
			const double d1 = cross2(a, b, c), d2 = cross2(a, b, d), d3 = cross2(c, d, a), d4 = cross2(c, d, b);
			if (((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0)))
			{
				s.error = "outline crosses itself";
				return s;
			}
		}
	double area2 = 0;
	for (size_t i = 0; i < k; ++i)
	{
		const auto &a = q[i], &b = q[(i + 1) % k];
		area2 += a[0] * b[1] - a[1] * b[0];
		const double L = std::hypot(b[0] - a[0], b[1] - a[1]);
		s.sideLengths.push_back(L);
		s.perimeter += L;
	}
	s.area = std::fabs(area2) / 2.0;
	s.corners.resize(k);
	for (size_t i = 0; i < k; ++i)
		s.corners[i] = int(i);
	const double orient = area2 >= 0 ? 1.0 : -1.0;
	for (size_t i = 0; i < k; ++i)
	{
		const auto &p0 = q[(i + k - 1) % k], &p1 = q[i], &p2 = q[(i + 1) % k];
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
	// candidate walls: vertical regions facing the click, tall enough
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
			for (int d = 0; d < 3; ++d)
				ns[d] += Nn[3 * size_t(seg.members[k]) + d];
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
		// facing the click, reaching from near the floor up to the wall height
		if ((px - w.c[0]) * w.n[0] + (py - w.c[1]) * w.n[1] <= 0)
			continue;
		if (w.zmin > hFloor + 0.5 || w.zmax < hFloor + p.minWallHeight)
			continue;
		if (R.ceiling.ok && w.zmax < hCeil - 0.3)
			continue; // wardrobes / partitions that stop below the ceiling are not room walls
		w.size = double(e - b);
		w.regions.push_back(int32_t(r));
		cand.push_back(std::move(w));
	}
	// merge coplanar pieces (a wall split by a passage or a column), biggest first
	std::sort(cand.begin(), cand.end(), [](const Wall& a, const Wall& b) { return a.size > b.size; });
	const double cosMerge = std::cos(p.mergeAngleDeg * kPi / 180.0);
	std::vector<Wall> walls;
	for (Wall& w : cand)
	{
		bool merged = false;
		for (Wall& W : walls)
			if (dot3(w.n, W.n) > cosMerge && std::fabs((w.c[0] - W.c[0]) * W.n[0] + (w.c[1] - W.c[1]) * W.n[1] + (w.c[2] - W.c[2]) * W.n[2]) < p.mergeOffset)
			{
				// moments relative to different origins: shift w's sums onto W's origin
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
				merged = true;
				break;
			}
		if (!merged)
			walls.push_back(std::move(w));
	}
	// plan lines + extents along the wall
	struct Line
	{
		double n2[2], u[2], c[2], s0, s1;
	};
	std::vector<Line> lines;
	std::vector<size_t> lineWall;
	for (size_t i = 0; i < walls.size(); ++i)
	{
		const Wall& W = walls[i];
		const double h = std::hypot(W.n[0], W.n[1]);
		Line L;
		L.n2[0] = W.n[0] / h, L.n2[1] = W.n[1] / h;
		L.u[0] = -L.n2[1], L.u[1] = L.n2[0];
		L.c[0] = W.c[0], L.c[1] = W.c[1];
		L.s0 = 1e300, L.s1 = -1e300;
		for (int32_t r : W.regions)
			for (uint32_t k = seg.offsets[size_t(r)]; k < seg.offsets[size_t(r) + 1]; ++k)
			{
				const float* Q = X + 3 * size_t(seg.members[k]);
				const double s = (Q[0] - L.c[0]) * L.u[0] + (Q[1] - L.c[1]) * L.u[1];
				L.s0 = std::min(L.s0, s), L.s1 = std::max(L.s1, s);
			}
		if (L.s1 - L.s0 < p.minWallLength)
			continue;
		lines.push_back(L);
		lineWall.push_back(i);
	}
	if (lines.size() < 3)
	{
		R.error = "too few walls";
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
			if (den >= -1e-9) // must run against the normal (toward the face)
				continue;
			const double t = (L.n2[0] * (L.c[0] - px) + L.n2[1] * (L.c[1] - py)) / den;
			if (t <= 0 || t >= best)
				continue;
			const double s = (px + t * dx - L.c[0]) * L.u[0] + (py + t * dy - L.c[1]) * L.u[1];
			if (s < L.s0 - 0.10 || s > L.s1 + 0.10)
				continue;
			best = t;
			hit[size_t(k)] = int(i);
		}
	}
	std::vector<int> count(lines.size(), 0);
	for (int h : hit)
		if (h >= 0)
			++count[size_t(h)];
	// cyclic sequence of walls, rare hits dropped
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
	if (seq.size() < 3)
	{
		R.error = "too few walls";
		return R;
	}
	for (int i : seq)
	{
		const Wall& W = walls[lineWall[size_t(i)]];
		Plane P;
		P.ok = true;
		for (int k = 0; k < 3; ++k)
			P.n[k] = W.n[k], P.c[k] = W.c[k];
		R.walls.push_back(P);
	}
	if (!p.ceiling)
		R.ceiling = Plane{};
	std::vector<const Plane*> sides;
	for (const Plane& W : R.walls)
		sides.push_back(&W);
	R.shape = closedShape(sides, R.floor, R.ceiling.ok ? &R.ceiling : nullptr, false);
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
	// wall frame: u horizontal along the wall, v up the wall, n toward the room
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
	std::vector<std::array<double, 2>> wp(wall.members.size());
	for (size_t i = 0; i < wall.members.size(); ++i)
	{
		double a, b, d;
		toUV(X + 3 * size_t(wall.members[i]), a, b, d);
		wp[i] = {a, b};
		a0 = std::min(a0, a), a1 = std::max(a1, a), b0 = std::min(b0, b), b1 = std::max(b1, b);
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
		if (touchSide || touchTop)
			continue;
		double ou0 = a0 + i0 * cell, ou1 = a0 + (i1 + 1) * cell, ov0 = b0 + j0 * cell, ov1 = b0 + (j1 + 1) * cell;
		if (ou1 - ou0 < p.minWidth || ov1 - ov0 < p.minHeight)
			continue;
		// a hole mostly empty inside its bounding box (not an L-shaped occlusion pattern)
		if (double(cells) < 0.6 * double(i1 - i0 + 1) * double(j1 - j0 + 1))
			continue;
		const double share = (nb + nf) ? double(nb) / double(nb + nf) : 0.0;
		const bool nothing = (nb + nf) == 0;
		if (!nothing && share < p.minBehind)
			continue; // shadow of something in front of the wall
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

} // namespace edgecore
