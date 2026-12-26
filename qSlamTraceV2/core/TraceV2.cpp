#include "TraceV2.h"
#include "WireNet.h"

#include "SymEigen3.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <queue>
#include <limits>
#include <map>
#include <set>

namespace v2
{
namespace
{
//! V2_DEBUG=1: every probe on stderr (development)
bool debugOn()
{
	static const bool on = std::getenv("V2_DEBUG") != nullptr;
	return on;
}
constexpr double kPi = 3.14159265358979323846;
const float NaNf = std::numeric_limits<float>::quiet_NaN();

inline Vertex add(const Vertex& a, const Vertex& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
inline Vertex sub(const Vertex& a, const Vertex& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline Vertex mul(const Vertex& a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }
inline double dot(const Vertex& a, const Vertex& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline double norm(const Vertex& a) { return std::sqrt(dot(a, a)); }
inline Vertex unit(const Vertex& a)
{
	const double n = norm(a);
	return n > 1e-12 ? mul(a, 1.0 / n) : Vertex{1, 0, 0};
}

//! cues the mode may use
int modeCues(Mode m)
{
	switch (m)
	{
	case MODE_EDGE:
		return (1 << CUE_SHAPE) | (1 << CUE_SLOPE);
	case MODE_MARKING:
	case MODE_BOUNDARY:
		return (1 << CUE_INTENSITY) | (1 << CUE_COLOR);
	default:
		return 0xF;
	}
}

// ------------------------------------------------------------------------------------- section

struct Geometry
{
	double half, up, down; //!< template window
	double cell, cellB;
	int extraA = 0, extraB = 0; //!< search margin (bins)
	double slab = 0.05;
	double slabMax = 0.05; //!< a sparse section grows up to this (half thickness)
	int na() const { return 2 * int(std::ceil(half / cell)) + 1; }
	int nbT() const { return int(std::ceil((up + down) / cellB)) + 1; }
};

struct Section
{
	int na = 0, nb = 0, ca = 0; //!< bins across (with the margin), up/down, centre bin
	std::array<std::vector<float>, CH_COUNT> ch, mask;
	std::vector<float> surf;
	size_t points = 0;
	double slab = 0;  //!< the half thickness used
	float balance = 1; //!< points ahead / behind along the line (min / max): low = the section hangs over an end
};

Section measure(const PointSource& src, const Vertex& c, const Vertex& dir, const Geometry& G)
{
	Section S;
	Vertex h, v;
	edgecore::sectionFrame(dir, h, v);
	const Vertex t = unit(dir);
	const int naT = G.na();
	S.na = naT + 2 * G.extraA;
	S.ca = S.na / 2;
	S.nb = G.nbT() + 2 * G.extraB;
	const double halfA = (S.na / 2) * G.cell + 0.5 * G.cell;
	const double b0 = -G.down - G.extraB * G.cellB; // bottom of the shape raster
	const double b1 = G.up + G.extraB * G.cellB;
	const double slabMax = std::max(G.slab, G.slabMax);
	std::vector<edgecore::TracePt> pts;
	src.query(c, std::sqrt(slabMax * slabMax + halfA * halfA + std::max(b1 * b1, b0 * b0)) + G.cell, pts);
	// per across bin: the points (b, attributes)
	struct P
	{
		float t, b, i, L, rg, yb;
		int ia;
		bool ahead;
	};
	std::vector<P> cand;
	cand.reserve(pts.size());
	for (const auto& q : pts)
	{
		const Vertex d = {q.x - c[0], q.y - c[1], q.z - c[2]};
		const double tt = std::fabs(dot(d, t));
		if (tt > slabMax)
			continue;
		const double a = dot(d, h), b = dot(d, v);
		if (b < b0 || b > b1)
			continue;
		const int ia = int(std::lround(a / G.cell)) + S.ca;
		if (ia < 0 || ia >= S.na)
			continue;
		const float L = (float(q.r) + q.g + q.b) / 3.f;
		cand.push_back({float(tt), float(b), q.i, L, float(q.r) - float(q.g), float(q.b) - 0.5f * (float(q.r) + float(q.g)), ia, dot(d, t) > 0});
	}
	// a sparse cloud (far from the trajectory): a thicker slice until most bins of the window have points
	double slab = G.slab;
	for (;;)
	{
		std::vector<char> filled(size_t(S.na), 0);
		for (const P& q : cand)
			if (q.t <= slab)
				filled[size_t(q.ia)] = 1;
		int nf = 0, nw = 0;
		for (int ia = S.ca - naT / 2; ia <= S.ca + naT / 2; ++ia)
			if (ia >= 0 && ia < S.na)
				nf += filled[size_t(ia)], ++nw;
		if (nf >= 0.8 * nw || slab >= slabMax - 1e-9)
			break;
		slab = std::min(slabMax, 2 * slab);
	}
	S.slab = slab;
	{
		size_t na = 0, nb = 0;
		for (const P& q : cand)
			if (q.t <= slab)
				(q.ahead ? na : nb)++;
		S.balance = float(std::min(na, nb)) / float(std::max<size_t>(1, std::max(na, nb)));
	}
	std::vector<std::vector<P>> bins(size_t(S.na));
	S.ch[CH_SHAPE].assign(size_t(S.na) * size_t(S.nb), 0.f);
	for (const P& q : cand)
	{
		if (q.t > slab)
			continue;
		const int ib = std::min(S.nb - 1, std::max(0, int((q.b - b0) / G.cellB)));
		S.ch[CH_SHAPE][size_t(q.ia) * size_t(S.nb) + size_t(ib)] += 1.f;
		bins[size_t(q.ia)].push_back(q);
		++S.points;
	}
	// shape: soft occupancy (sqrt of the count, so dense surfaces do not drown thin ones)
	for (float& x : S.ch[CH_SHAPE])
		x = std::sqrt(x);
	// a light [1 2 1] blur both ways: sparse points still give a continuous shape
	{
		auto& A = S.ch[CH_SHAPE];
		std::vector<float> B(A.size(), 0.f);
		for (int i = 0; i < S.na; ++i)
			for (int k = 0; k < S.nb; ++k)
			{
				float sum = 0, w = 0;
				for (int di = -1; di <= 1; ++di)
					for (int dk = -1; dk <= 1; ++dk)
					{
						const int ii = i + di, kk = k + dk;
						if (ii < 0 || ii >= S.na || kk < 0 || kk >= S.nb)
							continue;
						const float ww = float((2 - std::abs(di)) * (2 - std::abs(dk)));
						sum += ww * A[size_t(ii) * size_t(S.nb) + size_t(kk)], w += ww;
					}
				B[size_t(i) * size_t(S.nb) + size_t(k)] = sum / w;
			}
		A.swap(B);
	}
	S.mask[CH_SHAPE].assign(S.ch[CH_SHAPE].size(), 1.f);
	for (int k = CH_SLOPE; k < CH_COUNT; ++k)
		S.ch[size_t(k)].assign(size_t(S.na), NaNf), S.mask[size_t(k)].assign(size_t(S.na), 0.f);
	S.surf.assign(size_t(S.na), NaNf);
	// surface attributes: the lowest layer of every bin (a car or a branch above does not count)
	for (int ia = 0; ia < S.na; ++ia)
	{
		auto& B = bins[size_t(ia)];
		if (B.empty())
			continue;
		std::vector<float> bs;
		for (const P& q : B)
			bs.push_back(q.b);
		std::nth_element(bs.begin(), bs.begin() + std::ptrdiff_t(bs.size() / 5), bs.end());
		const float low = bs[bs.size() / 5];
		double si = 0, sL = 0, srg = 0, syb = 0, sb = 0;
		int n = 0;
		for (const P& q : B)
			if (q.b <= low + 0.04f)
				si += q.i, sL += q.L, srg += q.rg, syb += q.yb, sb += q.b, ++n;
		if (!n)
			continue;
		S.surf[size_t(ia)] = float(sb / n);
		S.ch[CH_INT][size_t(ia)] = float(si / n);
		S.ch[CH_L][size_t(ia)] = float(sL / n);
		S.ch[CH_RG][size_t(ia)] = float(srg / n);
		S.ch[CH_YB][size_t(ia)] = float(syb / n);
		for (int k = CH_INT; k < CH_COUNT; ++k)
			S.mask[size_t(k)][size_t(ia)] = 1.f;
	}
	// short gaps between bins (sparse points) interpolated from the neighbours
	{
		const int maxGap = std::max(2, int(std::lround(0.04 / G.cell)));
		auto fill = [&](std::vector<float>& X, std::vector<float>* M) {
			int last = -1;
			for (int ia = 0; ia < S.na; ++ia)
			{
				if (std::isnan(X[size_t(ia)]))
					continue;
				if (last >= 0 && ia - last > 1 && ia - last - 1 <= maxGap)
					for (int k = last + 1; k < ia; ++k)
					{
						const float f = float(k - last) / float(ia - last);
						X[size_t(k)] = X[size_t(last)] + f * (X[size_t(ia)] - X[size_t(last)]);
						if (M)
							(*M)[size_t(k)] = 1.f;
					}
				last = ia;
			}
		};
		fill(S.surf, nullptr);
		for (int k = CH_INT; k < CH_COUNT; ++k)
			fill(S.ch[size_t(k)], &S.mask[size_t(k)]);
	}
	// slope of the surface across the line (what the normals show in the section), -1 .. 1
	const int w = std::max(1, int(std::lround(0.02 / G.cell)));
	for (int ia = w; ia + w < S.na; ++ia)
	{
		const float s0 = S.surf[size_t(ia - w)], s1 = S.surf[size_t(ia + w)];
		if (std::isnan(s0) || std::isnan(s1))
			continue;
		S.ch[CH_SLOPE][size_t(ia)] = float(std::atan2(double(s1 - s0), 2 * w * G.cell) / (0.5 * kPi));
		S.mask[CH_SLOPE][size_t(ia)] = 1.f;
	}
	return S;
}

// ------------------------------------------------------------------------------------- matching

//! normalised cross-correlation of the template (1D) with the section shifted by d bins
float ncc1(const std::vector<float>& T, const std::vector<float>& Tm, const Section& S, int ch, int d, int caT)
{
	const auto& X = S.ch[size_t(ch)];
	const auto& Xm = S.mask[size_t(ch)];
	double st = 0, ss = 0, stt = 0, sss = 0, sts = 0;
	int n = 0, nT = 0;
	for (int k = 0; k < int(T.size()); ++k)
	{
		if (Tm[size_t(k)] < 0.5f)
			continue;
		++nT;
		const int j = k - caT + S.ca + d;
		if (j < 0 || j >= S.na || Xm[size_t(j)] < 0.5f)
			continue;
		const double a = T[size_t(k)], b = X[size_t(j)];
		st += a, ss += b, stt += a * a, sss += b * b, sts += a * b, ++n;
	}
	if (n < 8 || n < nT / 2)
		return NaNf;
	const double va = stt - st * st / n, vb = sss - ss * ss / n;
	if (va <= 1e-12 || vb <= 1e-12)
		return NaNf;
	// the contrast must be alike too: a 1 cm dip in the road is not a 1 m wall, though the correlation
	// alone cannot tell (a seam between scanner passes changes intensity by less than 3x)
	const double r = std::sqrt(vb / va), rr = std::min(r, 1.0 / r);
	if (rr < 0.3)
		return NaNf;
	return float((sts - st * ss / n) / std::sqrt(va * vb) * std::min(1.0, rr / 0.5));
}

//! 2D shape: NCC over (da, db); the best db for every da
float ncc2(const Template& T, const Section& S, int da, int db)
{
	const auto& X = S.ch[CH_SHAPE];
	const auto& A = T.ch[CH_SHAPE];
	const int caT = T.na / 2;
	const int offB = (S.nb - T.nb) / 2 + db;
	double st = 0, ss = 0, stt = 0, sss = 0, sts = 0;
	int n = 0;
	for (int i = 0; i < T.na; ++i)
	{
		const int j = i - caT + S.ca + da;
		if (j < 0 || j >= S.na)
			continue;
		for (int k = 0; k < T.nb; ++k)
		{
			const int kk = k + offB;
			if (kk < 0 || kk >= S.nb)
				continue;
			const double a = A[size_t(i) * size_t(T.nb) + size_t(k)], b = X[size_t(j) * size_t(S.nb) + size_t(kk)];
			st += a, ss += b, stt += a * a, sss += b * b, sts += a * b, ++n;
		}
	}
	if (n < 20)
		return NaNf;
	const double va = stt - st * st / n, vb = sss - ss * ss / n;
	if (va <= 1e-12 || vb <= 1e-12)
		return NaNf;
	return float((sts - st * ss / n) / std::sqrt(va * vb));
}

struct Match
{
	bool good = false;
	float conf = 0, sharp = 0;
	double da = 0, db = 0; //!< metres
	std::array<float, CUE_COUNT> w{}, peak{};
	std::array<double, CUE_COUNT> cueDa{};
	size_t points = 0;
	bool noPoints = false;
	std::vector<double> extra; //!< profile: group offsets (dx..., dy...)
	bool stop = false;         //!< the follower stops here (a wire: another conductor joins / crosses)
	std::string stopWhy;
};

//! matches the template at a station: the combined best shift within +-gate bins
Match matchAt(const PointSource& src, const Template& T, const Vertex& c, const Vertex& dir, double gate, const Params& p, const Geometry& Gbase)
{
	Match M;
	Geometry G = Gbase;
	G.extraA = std::max(1, int(std::ceil(gate / G.cell)));
	G.extraB = std::max(2, int(std::ceil(std::max(0.03, 0.5 * gate) / G.cellB)));
	const Section S = measure(src, c, dir, G);
	M.points = S.points;
	if (S.points < 15)
	{
		M.noPoints = true;
		return M;
	}
	// a section made thicker for a sparse cloud that has points only on one side hangs over the end
	if (S.slab > G.slab * 1.01 && S.balance < 0.35f)
		return M;
	const int ns = G.extraA, nsb = G.extraB;
	const int nd = 2 * ns + 1;
	std::array<std::vector<float>, CUE_COUNT> curve;
	std::vector<int> bestDb(size_t(nd), 0);
	const int caT = T.na / 2;
	// cues
	for (int cue = 0; cue < CUE_COUNT; ++cue)
	{
		if (!T.usable[size_t(cue)])
			continue;
		curve[size_t(cue)].assign(size_t(nd), NaNf);
		for (int d = -ns; d <= ns; ++d)
		{
			float v = NaNf;
			if (cue == CUE_SHAPE)
			{
				float best = -2.f;
				int bb = 0;
				for (int db = -nsb; db <= nsb; ++db)
				{
					const float x = ncc2(T, S, d, db);
					if (!std::isnan(x) && x > best)
						best = x, bb = db;
				}
				if (best > -2.f)
					v = best, bestDb[size_t(d + ns)] = bb;
			}
			else if (cue == CUE_COLOR)
			{
				// lightness and the two colour opponents, each by its structure in the template
				double s = 0, w = 0;
				for (int ch : {CH_L, CH_RG, CH_YB})
				{
					const float x = ncc1(T.ch[size_t(ch)], T.mask[size_t(ch)], S, ch, d, caT);
					if (std::isnan(x))
						continue;
					const double wc = ch == CH_L ? 1.0 : 0.5;
					s += wc * x, w += wc;
				}
				if (w > 0)
					v = float(s / w);
			}
			else
			{
				const int ch = cue == CUE_SLOPE ? CH_SLOPE : CH_INT;
				v = ncc1(T.ch[size_t(ch)], T.mask[size_t(ch)], S, ch, d, caT);
			}
			curve[size_t(cue)][size_t(d + ns)] = v;
		}
	}
	// weights: peak height, sharpness (best against the best elsewhere), reliability, structure
	std::array<float, CUE_COUNT> w{};
	double wsum = 0;
	for (int cue = 0; cue < CUE_COUNT; ++cue)
	{
		const auto& C = curve[size_t(cue)];
		if (C.empty())
			continue;
		int k1 = -1;
		float p1 = -2.f;
		for (int k = 0; k < nd; ++k)
			if (!std::isnan(C[size_t(k)]) && C[size_t(k)] > p1)
				p1 = C[size_t(k)], k1 = k;
		if (k1 < 0 || p1 < 0.25f)
			continue;
		float p2 = -1.f;
		const int excl = std::max(2, int(std::lround(0.025 / G.cell)));
		for (int k = 0; k < nd; ++k)
			if (std::abs(k - k1) > excl && !std::isnan(C[size_t(k)]))
				p2 = std::max(p2, C[size_t(k)]);
		const float sharp = p2 < -0.5f ? 0.5f : std::clamp((p1 - p2) / std::max(0.05f, 1.f - p2), 0.f, 1.f);
		M.peak[size_t(cue)] = p1;
		M.cueDa[size_t(cue)] = (k1 - ns) * G.cell;
		if (sharp < 0.05f)
			continue;
		w[size_t(cue)] = p1 * p1 * sharp * std::max(0.15f, T.rel[size_t(cue)]) * std::min(1.f, T.snr[size_t(cue)] / 3.f);
		wsum += w[size_t(cue)];
	}
	if (wsum <= 1e-9)
		return M;
	// combined curve
	std::vector<double> F(size_t(nd), -2.0);
	for (int k = 0; k < nd; ++k)
	{
		double s = 0, ww = 0;
		for (int cue = 0; cue < CUE_COUNT; ++cue)
		{
			if (w[size_t(cue)] <= 0)
				continue;
			const float x = curve[size_t(cue)][size_t(k)];
			if (std::isnan(x))
				continue;
			s += w[size_t(cue)] * x, ww += w[size_t(cue)];
		}
		if (ww > 0.5 * wsum)
			F[size_t(k)] = s / ww;
	}
	int kb = -1;
	for (int k = 0; k < nd; ++k)
		if (F[size_t(k)] > -1.5 && (kb < 0 || F[size_t(k)] > F[size_t(kb)]))
			kb = k;
	if (kb < 0)
		return M;
	double off = 0;
	if (kb > 0 && kb + 1 < nd && F[size_t(kb - 1)] > -1.5 && F[size_t(kb + 1)] > -1.5)
	{
		const double y0 = F[size_t(kb - 1)], y1 = F[size_t(kb)], y2 = F[size_t(kb + 1)], den = y0 - 2 * y1 + y2;
		if (den < -1e-9)
			off = std::clamp(0.5 * (y0 - y2) / den, -0.5, 0.5);
	}
	float p2 = -1.f;
	const int excl = std::max(2, int(std::lround(0.025 / G.cell)));
	for (int k = 0; k < nd; ++k)
		if (std::abs(k - kb) > excl && F[size_t(k)] > -1.5)
			p2 = std::max(p2, float(F[size_t(k)]));
	M.conf = float(F[size_t(kb)]);
	M.sharp = p2 < -0.5f ? 0.5f : std::clamp((M.conf - p2) / std::max(0.05f, 1.f - p2), 0.f, 1.f);
	M.da = (kb - ns + off) * G.cell;
	for (int cue = 0; cue < CUE_COUNT; ++cue)
		M.w[size_t(cue)] = float(w[size_t(cue)] / wsum);
	// vertical: the surface the line lies on (the bins whose template height is the line's height) -
	// a lowered kerb at a driveway keeps its foot on the road; the shape decides only where there is
	// no such surface (a wall, an overhang)
	{
		const int j0 = int(std::lround(M.da / G.cell)) + S.ca;
		const int caT2 = T.na / 2;
		float hT = NaNf;
		for (int k = -3; k <= 3; ++k)
		{
			const int it = caT2 + k;
			if (it >= 0 && it < T.na && !T.surf.empty() && !std::isnan(T.surf[size_t(it)]) && (std::isnan(hT) || std::fabs(T.surf[size_t(it)]) < std::fabs(hT)))
				hT = T.surf[size_t(it)];
		}
		std::vector<float> dz;
		const int r = std::max(2, int(std::lround(0.10 / G.cell)));
		if (!std::isnan(hT))
			for (int k = -r; k <= r; ++k)
			{
				const int it = caT2 + k, is = j0 + k;
				if (it < 0 || it >= T.na || is < 0 || is >= S.na)
					continue;
				const float a = T.surf[size_t(it)], b = S.surf[size_t(is)];
				if (std::isnan(a) || std::isnan(b) || std::fabs(a - hT) > 0.02f)
					continue;
				dz.push_back(b - a);
			}
		if (dz.size() >= 3)
		{
			std::nth_element(dz.begin(), dz.begin() + std::ptrdiff_t(dz.size() / 2), dz.end());
			M.db = dz[dz.size() / 2];
		}
		else if (T.usable[CUE_SHAPE] && M.w[CUE_SHAPE] > 0.2f)
			M.db = bestDb[size_t(kb)] * G.cellB;
	}
	M.good = M.conf >= float(p.minConf) && M.sharp >= 0.2f;
	// the cues that agree here must stand for enough of what defined the line at the clicks: a colour
	// pattern in the road alone is not a 1 m wall that was found by its shape and slope
	double wr = 0;
	for (float x : T.wref)
		wr += x;
	if (M.good && wr > 0.5)
	{
		double support = 0;
		for (int cue = 0; cue < CUE_COUNT; ++cue)
			if (M.peak[size_t(cue)] >= 0.4f && std::fabs(M.cueDa[size_t(cue)] - M.da) <= 2.5 * G.cell)
				support += T.wref[size_t(cue)] / wr;
		M.good = support >= p.minSupport;
	}
	return M;
}

Geometry geometryOf(const Template& T)
{
	Geometry G;
	G.half = T.half, G.up = T.up, G.down = T.down, G.cell = T.cell, G.cellB = T.cellB, G.slab = T.slab, G.slabMax = T.slabMax;
	return G;
}

//! the agreement of every cue with the result (cues that keep disagreeing lose weight)
void updateReliability(Template& T, const Match& M)
{
	for (int cue = 0; cue < CUE_COUNT; ++cue)
	{
		if (!T.usable[size_t(cue)] || M.peak[size_t(cue)] <= 0)
			continue;
		const bool agree = std::fabs(M.cueDa[size_t(cue)] - M.da) <= 2.5 * T.cell;
		T.rel[size_t(cue)] = std::clamp(0.85f * T.rel[size_t(cue)] + 0.15f * (agree ? 1.f : 0.f), 0.1f, 1.f);
	}
}

// ------------------------------------------------------------------------------------- following

struct Follow
{
	std::vector<Station> st;
	std::string stop;
	size_t probes = 0;
	int gaps = 0;
};

//! heading (plan angle) and grade of a direction
void headingOf(const Vertex& d, double& theta, double& grade)
{
	theta = std::atan2(d[1], d[0]);
	const double hz = std::hypot(d[0], d[1]);
	grade = hz > 1e-9 ? d[2] / hz : 0.0;
}

Vertex dirOf(double theta, double grade)
{
	return unit({std::cos(theta), std::sin(theta), grade});
}

//! measures at a predicted point: (centre, direction, lateral window, confidence needed)
using Prober = std::function<Match(const Vertex&, const Vertex&, double, double)>;

Follow follow(const Vertex& start, const Vertex& dirIn, const Params& p, int piece0, const std::vector<Vertex>& history, const Prober& probe,
              const std::function<void(const Match&)>& onAccept)
{
	Follow R;
	Vertex pos = start;
	double theta, grade, kappa = 0;
	headingOf(unit(dirIn), theta, grade);
	double s = std::min(p.stepMax, std::max(p.stepMin, 0.25));
	double len = 0;
	int piece = piece0;
	std::vector<Vertex> recent(history); // accepted positions in travel order (the known line first)
	if (recent.empty() || norm(sub(recent.back(), pos)) > 1e-6)
		recent.push_back(pos);
	const double maxTurn = p.maxTurnDeg * kPi / 180.0;
	auto predict = [&](double step) {
		const double thMid = theta + 0.5 * kappa * step;
		const Vertex d = dirOf(thMid, grade);
		return std::make_pair(add(pos, mul(d, step)), dirOf(theta + kappa * step, grade));
	};
	// accepts a measured station at predicted point c (direction dir)
	// a weak match (a section only partly on the line, at an end or by an obstacle) moves the point
	// across only partly: the along-line position stays, the rest comes from the line so far
	auto place = [&](const Vertex& c, const Vertex& dir, const Match& M) {
		Vertex h, v;
		edgecore::sectionFrame(dir, h, v);
		const double w = std::clamp((M.conf - p.minConf) / 0.15, 0.0, 1.0);
		return add(c, add(mul(h, w * M.da), mul(v, w * M.db)));
	};
	auto turnTooSharp = [&](const Vertex& q) {
		// heading of the last ~0.3 m against the new piece
		Vertex ref = recent.front();
		double acc = 0;
		for (size_t k = recent.size(); k-- > 1;)
		{
			acc += norm(sub(recent[k], recent[k - 1]));
			if (acc >= 0.3)
			{
				ref = recent[k - 1];
				break;
			}
		}
		const Vertex last = recent.back();
		if (norm(sub(last, ref)) < 0.1 || norm(sub(q, last)) < 0.05)
			return false;
		double t0, g0, t1, g1;
		headingOf(unit(sub(last, ref)), t0, g0);
		headingOf(unit(sub(q, last)), t1, g1);
		// a short step is noisy in direction: allow more
		const double allow = maxTurn + std::atan2(0.006, norm(sub(q, last)));
		return std::fabs(std::remainder(t1 - t0, 2 * kPi)) > allow;
	};
	auto accept = [&](const Vertex& q, const Match& M, double step) {
		const Vertex d = sub(q, pos);
		double th, gr;
		headingOf(unit(d), th, gr);
		const double dTh = std::remainder(th - theta, 2 * kPi);
		if (step >= 0.15)
			kappa = std::clamp(0.7 * kappa + 0.3 * dTh / step, -0.6, 0.6);
		// heading follows the measured one, weighted by the step (short steps are noisy)
		const double wgt = std::clamp(step / 0.3, 0.1, 0.8);
		theta = theta + wgt * dTh;
		grade = (1 - wgt) * grade + wgt * gr;
		len += norm(d);
		pos = q;
		recent.push_back(q);
		if (recent.size() > 400)
			recent.erase(recent.begin());
		Station S;
		S.pos = q;
		S.dir = dirOf(theta, grade);
		S.conf = M.conf;
		S.w = M.w;
		S.piece = piece;
		S.extra = M.extra;
		S.sharp = M.sharp;
		S.doubt = M.conf < float(p.minConf) + 0.08f || M.sharp < 0.25f;
		R.st.push_back(S);
		onAccept(M);
	};
	while (len < p.maxLength)
	{
		if (p.maxStations >= 0 && int(R.st.size()) >= p.maxStations)
		{
			R.stop = "steps";
			break;
		}
		const auto [c, dir] = predict(s);
		const double gate = p.search * (1.0 + s / 0.5);
		const Match M = probe(c, dir, gate, p.minConf);
		++R.probes;
		if (M.stop)
		{
			R.stop = M.stopWhy;
			break;
		}
		if (debugOn())
			fprintf(stderr, "  probe s %.3f at %.2f %.2f %.2f conf %.2f sharp %.2f da %.3f db %.3f good %d pts %zu\n", s, c[0], c[1], c[2], M.conf, M.sharp, M.da, M.db, int(M.good), M.points);
		bool ok = M.good, clipped = false;
		Vertex q{0, 0, 0};
		if (ok)
		{
			// a short step cannot move the line far across: a little more is clipped, much more is wrong
			const double lim = std::max(0.006, 0.5 * s * std::tan(maxTurn));
			const double mv = p.vSlack > 0 ? std::fabs(M.da) : std::hypot(M.da, M.db);
			Match Mc = M;
			if (mv > 3 * lim)
				ok = false;
			else if (mv > lim)
			{
				Mc.da *= lim / mv, clipped = true;
				if (p.vSlack <= 0)
					Mc.db *= lim / mv;
			}
			if (ok)
			{
				q = place(c, dir, Mc);
				ok = !turnTooSharp(q);
			}
		}
		if (ok)
		{
			accept(q, M, s);
			if (clipped)
				R.st.back().doubt = true;
			// longer again when the line is clear and straight
			if (M.conf > p.minConf + 0.15 && std::fabs(kappa) * s < 0.05)
				s = std::min(p.stepMax, s * 1.6);
			continue;
		}
		if (s > p.stepMin * 1.01)
		{
			s = std::max(p.stepMin, 0.5 * s); // closer: the end (or the bad spot) is found by halving
			continue;
		}
		// here the line ends within stepMin - or an obstacle / gap starts: look ahead
		if (M.noPoints && p.maxGap <= 0)
		{
			R.stop = "no points";
			break;
		}
		// heading and curvature for the jump: a parabola through the trace behind the end (up to 8 m);
		// the curvature counts only when it is clearly above the noise of the stations
		{
			std::vector<Vertex> back;
			double acc = 0;
			back.push_back(pos);
			for (size_t k = recent.size(); k-- > 1 && acc < 8.0;)
			{
				acc += norm(sub(recent[k], recent[k - 1]));
				back.push_back(recent[k - 1]);
			}
			if (acc > 0.3)
			{
				const Vertex chord = sub(pos, back.back());
				double t0, g0;
				headingOf(unit(chord), t0, g0);
				const double ux = std::cos(t0), uy = std::sin(t0);
				// least squares y = a + b s + c s^2
				double S[5] = {0, 0, 0, 0, 0}, Y[3] = {0, 0, 0};
				for (const Vertex& q : back)
				{
					const double dx = q[0] - pos[0], dy = q[1] - pos[1];
					const double ss = dx * ux + dy * uy, yy = -dx * uy + dy * ux;
					double sp = 1;
					for (int e = 0; e < 5; ++e)
						S[e] += sp, sp *= ss;
					Y[0] += yy, Y[1] += yy * ss, Y[2] += yy * ss * ss;
				}
				double bq = 0, cq = 0;
				const int n = int(back.size());
				bool curved = false;
				if (n >= 6 && acc >= 1.5)
				{
					// 3x3 normal equations (Cramer)
					const double A[3][3] = {{S[0], S[1], S[2]}, {S[1], S[2], S[3]}, {S[2], S[3], S[4]}};
					auto det3 = [](const double M[3][3]) {
						return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
					};
					const double D = det3(A);
					if (std::fabs(D) > 1e-12)
					{
						double sol[3];
						for (int c = 0; c < 3; ++c)
						{
							double M[3][3];
							for (int r = 0; r < 3; ++r)
								for (int q = 0; q < 3; ++q)
									M[r][q] = q == c ? Y[r] : A[r][q];
							sol[c] = det3(M) / D;
						}
						double res = 0;
						for (const Vertex& q : back)
						{
							const double dx = q[0] - pos[0], dy = q[1] - pos[1];
							const double ss = dx * ux + dy * uy, yy = -dx * uy + dy * ux;
							const double e = yy - (sol[0] + sol[1] * ss + sol[2] * ss * ss);
							res += e * e;
						}
						const double sigma = std::sqrt(res / std::max(1, n - 3)) + 0.003;
						// the bow the curvature makes over the stretch against the noise
						if (std::fabs(sol[2]) * 0.25 * acc * acc > 4 * sigma)
							bq = sol[1], cq = sol[2], curved = true;
						else
						{
							bq = 0;
							// straight: the line through the stations
							double s1 = 0, s2 = 0, sy = 0, ssy = 0;
							for (const Vertex& q : back)
							{
								const double dx = q[0] - pos[0], dy = q[1] - pos[1];
								const double ss = dx * ux + dy * uy, yy = -dx * uy + dy * ux;
								s1 += ss, s2 += ss * ss, sy += yy, ssy += ss * yy;
							}
							const double dd = n * s2 - s1 * s1;
							if (dd > 1e-12)
								bq = (n * ssy - s1 * sy) / dd;
						}
					}
				}
				theta = t0 + std::atan(bq);
				grade = g0;
				kappa = curved ? std::clamp(2 * cq, -0.3, 0.3) : 0.0;
			}
			else
				kappa = 0;
		}
		const double probeStep = std::clamp(0.5 * p.stepMax, 0.1, 0.5);
		double found = -1;
		Match MF;
		Vertex cF{0, 0, 0}, dF{1, 0, 0};
		double lastBad = s;
		for (double d = std::max(2 * p.stepMin, probeStep); d <= p.maxGap + 1e-9; d += probeStep)
		{
			const auto [cc, dd] = predict(d);
			const Match X = probe(cc, dd, p.search + 0.03 * d, std::min(0.95, p.minConf + 0.1));
			++R.probes;
			if (debugOn())
				fprintf(stderr, "   ahead %.2f at %.2f %.2f conf %.2f sharp %.2f good %d\n", d, cc[0], cc[1], X.conf, X.sharp, int(X.good));
			if (X.good && !turnTooSharp(place(cc, dd, X)))
			{
				found = d, MF = X, cF = cc, dF = dd;
				break;
			}
			lastBad = d;
		}
		if (found < 0)
		{
			R.stop = M.noPoints ? "no points" : "end";
			break;
		}
		// the start of the next good stretch: halve between the last bad and the good probe, along the
		// chord to the found point (its lateral position is measured) with a narrow window
		const Vertex qF = place(cF, dF, MF);
		const Vertex u = unit(sub(qF, pos));
		const double dF2 = norm(sub(qF, pos));
		double lo = std::min(lastBad, dF2 - p.stepMin), hi = dF2;
		Vertex qBest = qF;
		while (hi - lo > p.stepMin)
		{
			const double mid = 0.5 * (lo + hi);
			const Vertex cc = add(pos, mul(u, mid));
			const Match X = probe(cc, u, p.search, std::min(0.95, p.minConf + 0.1));
			++R.probes;
			if (X.good)
				hi = mid, MF = X, qBest = place(cc, u, X);
			// (the chord is measured at both of its ends, so a weak start point can lean on it)
			else
				lo = mid;
		}
		++R.gaps;
		if (p.keepGaps)
			++piece;
		accept(qBest, MF, hi);
		if (!R.st.empty())
			R.st.back().bridged = !p.keepGaps; // the stretch before it was not measured
		s = std::min(p.stepMax, std::max(p.stepMin, 0.25));
	}
	if (R.stop.empty())
		R.stop = "max length";
	return R;
}

//! the line's prober: the template matched at the point, the reliabilities updated on acceptance
Follow followLine(const PointSource& src, Template& T, const Vertex& start, const Vertex& dir, const Params& p, int piece0, const std::vector<Vertex>& history)
{
	const Geometry G = geometryOf(T);
	return follow(
	    start, dir, p, piece0, history,
	    [&](const Vertex& c, const Vertex& d, double gate, double minConf) {
		    Params q = p;
		    q.minConf = minConf;
		    if (minConf > p.minConf + 1e-6) // a jump over a gap: most of what defines the line must be there
			    q.minSupport = std::max(p.minSupport, 0.5);
		    return matchAt(src, T, c, d, gate, q, G);
	    },
	    [&](const Match& M) { updateReliability(T, M); });
}

void finish(Result& R, const Template& T)
{
	R.ok = R.st.size() >= 2;
	if (!R.ok && R.error.empty())
		R.error = "too short";
	R.length = 0;
	for (size_t k = 1; k < R.st.size(); ++k)
		R.length += norm(sub(R.st[k].pos, R.st[k - 1].pos));
	R.meanW = {};
	size_t n = 0;
	for (const Station& s : R.st)
		if (!s.bridged && s.conf > 0)
		{
			for (int c = 0; c < CUE_COUNT; ++c)
				R.meanW[size_t(c)] += s.w[size_t(c)];
			++n;
		}
	if (n)
		for (float& w : R.meanW)
			w /= float(n);
	int maxPiece = 0;
	for (const Station& s : R.st)
		maxPiece = std::max(maxPiece, s.piece);
	R.pieces = maxPiece + 1;
	(void)T;
}
} // namespace

const char* cueName(int c)
{
	switch (c)
	{
	case CUE_SHAPE:
		return "tvar";
	case CUE_SLOPE:
		return "sklon (normály)";
	case CUE_INTENSITY:
		return "intenzita";
	case CUE_COLOR:
		return "farba";
	default:
		return "?";
	}
}

Template Template::mirrored() const
{
	Template M = *this;
	for (int c = 0; c < CH_COUNT; ++c)
	{
		if (c == CH_SHAPE)
		{
			for (int i = 0; i < na; ++i)
				for (int k = 0; k < nb; ++k)
					M.ch[CH_SHAPE][size_t(i) * size_t(nb) + size_t(k)] = ch[CH_SHAPE][size_t(na - 1 - i) * size_t(nb) + size_t(k)];
			continue;
		}
		const int ch = c;
		std::reverse(M.ch[size_t(ch)].begin(), M.ch[size_t(ch)].end());
		std::reverse(M.mask[size_t(ch)].begin(), M.mask[size_t(ch)].end());
	}
	std::reverse(M.surf.begin(), M.surf.end());
	// the slope changes its sign when seen from the other side
	for (float& x : M.ch[CH_SLOPE])
		x = -x;
	M.dir0 = mul(dir0, -1);
	return M;
}

// ------------------------------------------------------------------------------------- smoothing

void smoothStations(std::vector<Station>& st)
{
	const size_t n = st.size();
	if (n < 4)
		return;
	std::vector<Vertex> out(n);
	for (size_t k = 0; k < n; ++k)
		out[k] = st[k].pos;
	// a run: stations of one piece without a bridged gap inside
	auto sameRun = [&](size_t a, size_t b) {
		const size_t lo = std::min(a, b), hi = std::max(a, b);
		for (size_t k = lo + 1; k <= hi; ++k)
			if (st[k].piece != st[lo].piece || st[k].bridged || st[k].manual || (st[k].kink && k < hi))
				return false;
		return !st[lo].manual;
	};
	for (size_t k = 0; k < n; ++k)
	{
		if (st[k].manual || st[k].kink)
			continue;
		if (st[k].bridged && k + 1 < n && !sameRun(k, k + 1))
			continue;
		// neighbours within 1 m along the run (at most 4 each side)
		std::vector<size_t> nb{k};
		double acc = 0;
		for (size_t j = k; j-- > 0 && nb.size() < 5;)
		{
			if (!sameRun(j, k))
				break;
			acc += norm(sub(st[j + 1].pos, st[j].pos));
			if (acc > 1.0)
				break;
			nb.push_back(j);
		}
		const size_t left = nb.size() - 1;
		acc = 0;
		for (size_t j = k + 1; j < n && nb.size() < left + 5; ++j)
		{
			if (!sameRun(k, j))
				break;
			acc += norm(sub(st[j].pos, st[j - 1].pos));
			if (acc > 1.0)
				break;
			nb.push_back(j);
		}
		if (nb.size() < 3)
			continue;
		// local frame: along the direction of the neighbours, across in plan, up
		const size_t first = *std::min_element(nb.begin(), nb.end()), last = *std::max_element(nb.begin(), nb.end());
		Vertex u = sub(st[last].pos, st[first].pos);
		u[2] = 0;
		if (norm(u) < 1e-6)
			continue;
		u = unit(u);
		const Vertex w = {-u[1], u[0], 0};
		// a parabola (also at an end: evaluated at the edge of its window, not beyond); with only 3 points
		// it would pass through them, so nothing to smooth
		if (nb.size() < 4)
			continue;
		const bool quad = true;
		double S[5] = {0, 0, 0, 0, 0}, Yy[3] = {0, 0, 0}, Yz[3] = {0, 0, 0};
		for (size_t j : nb)
		{
			const Vertex d = sub(st[j].pos, st[k].pos);
			const double ss = dot(d, u), yy = dot(d, w), zz = d[2];
			const double wt = std::max(0.05, double(st[j].conf)) * (j == k ? 1.0 : 1.0);
			double sp = wt;
			for (int e = 0; e < 5; ++e)
				S[e] += sp, sp *= ss;
			Yy[0] += wt * yy, Yy[1] += wt * yy * ss, Yy[2] += wt * yy * ss * ss;
			Yz[0] += wt * zz, Yz[1] += wt * zz * ss, Yz[2] += wt * zz * ss * ss;
		}
		double ay = 0, az = 0; // the fitted value at s = 0 (the station itself)
		if (quad)
		{
			const double A[3][3] = {{S[0], S[1], S[2]}, {S[1], S[2], S[3]}, {S[2], S[3], S[4]}};
			auto det3 = [](const double M[3][3]) {
				return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
			};
			const double D = det3(A);
			if (std::fabs(D) < 1e-14)
				continue;
			auto solve0 = [&](const double Y[3]) {
				double M[3][3];
				for (int r = 0; r < 3; ++r)
					for (int q = 0; q < 3; ++q)
						M[r][q] = q == 0 ? Y[r] : A[r][q];
				return det3(M) / D;
			};
			ay = solve0(Yy), az = solve0(Yz);
		}
		else
		{
			const double D = S[0] * S[2] - S[1] * S[1];
			if (std::fabs(D) < 1e-14)
				continue;
			ay = (Yy[0] * S[2] - S[1] * Yy[1]) / D;
			az = (Yz[0] * S[2] - S[1] * Yz[1]) / D;
		}
		// only noise is removed: a larger move would be a real bend the window cannot follow
		if (std::hypot(ay, az) > 0.025)
			st[k].doubt = true; // the station stands out of its neighbours
		if (std::hypot(ay, az) > 0.05)
			continue;
		out[k] = add(st[k].pos, add(mul(w, ay), Vertex{0, 0, az}));
	}
	for (size_t k = 0; k < n; ++k)
		st[k].pos = out[k];
}

// ------------------------------------------------------------------------------------- learning

Template learn(const PointSource& src, const Vertex& a, const Vertex& b, const Params& p)
{
	Template T;
	const Vertex ab = sub(b, a);
	const double L = norm(ab);
	if (L < 0.08)
	{
		T.error = "clicks too close";
		return T;
	}
	const Vertex dir = unit(ab);
	T.dir0 = dir;
	// point spacing at the clicks (points within 25 cm, as if on a surface): sparse clouds get coarser bins
	{
		std::vector<double> sp;
		std::vector<edgecore::TracePt> q;
		for (double f : {0.0, 0.5, 1.0})
		{
			const double r = 0.25;
			src.query(add(a, mul(ab, f)), r, q);
			if (q.size() >= 5)
				sp.push_back(std::sqrt(kPi * r * r / double(q.size())));
		}
		if (!sp.empty())
		{
			std::sort(sp.begin(), sp.end());
			T.spacing = sp[sp.size() / 2];
		}
	}
	T.cell = std::clamp(0.7 * T.spacing, std::max(0.005, p.cell), 0.03);
	T.half = std::max(0.05, p.halfWidth);
	T.up = p.up > 0 ? p.up : T.half;
	T.down = p.down > 0 ? p.down : T.half;
	// a tall section gets coarser vertical bins (speed)
	T.cellB = std::max(T.cell, (T.up + T.down) / 60.0);
	T.slab = p.slab > 0 ? p.slab : std::max(0.02, 2.5 * T.cell);
	// sparse parts further along (away from the trajectory) let a section grow along the line
	T.slabMax = p.slab > 0 ? p.slab : std::clamp(std::max(4 * T.slab, 0.10), T.slab, 0.15);
	const Geometry G = geometryOf(T);
	T.na = G.na();
	T.nb = G.nbT();
	Vertex h, v;
	edgecore::sectionFrame(dir, h, v);
	const int nSt = std::clamp(int(L / 0.05), 3, 15);
	auto collect = [&](const Vertex& shift, std::vector<Section>& out) {
		out.clear();
		for (int k = 0; k < nSt; ++k)
		{
			const double t = (k + 0.5) / nSt;
			out.push_back(measure(src, add(add(a, mul(ab, t)), shift), dir, G));
		}
	};
	std::vector<Section> S;
	collect({0, 0, 0}, S);
	auto average = [&]() {
		for (int ch = 0; ch < CH_COUNT; ++ch)
		{
			const size_t n = S[0].ch[size_t(ch)].size();
			T.ch[size_t(ch)].assign(n, 0.f);
			T.mask[size_t(ch)].assign(n, 0.f);
			std::vector<int> cnt(n, 0);
			for (const Section& X : S)
				for (size_t k = 0; k < n; ++k)
					if (X.mask[size_t(ch)][k] > 0.5f)
						T.ch[size_t(ch)][k] += X.ch[size_t(ch)][k], ++cnt[k];
			for (size_t k = 0; k < n; ++k)
				if (cnt[k] >= std::max<int>(1, int(S.size()) / 2))
					T.ch[size_t(ch)][k] /= float(cnt[k]), T.mask[size_t(ch)][k] = 1.f;
				else
					T.ch[size_t(ch)][k] = 0.f;
		}
		T.surf.assign(size_t(T.na), NaNf);
		for (int k = 0; k < T.na; ++k)
		{
			std::vector<float> v;
			for (const Section& X : S)
				if (!std::isnan(X.surf[size_t(k)]))
					v.push_back(X.surf[size_t(k)]);
			if (v.size() * 2 >= S.size())
			{
				std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
				T.surf[size_t(k)] = v[v.size() / 2];
			}
		}
	};
	average();
	size_t pts = 0;
	for (const Section& X : S)
		pts += X.points;
	if (pts < 50)
	{
		T.error = "no points";
		return T;
	}
	// mode: where exactly the line is in the section (the clicks are only roughly on it)
	const int c0 = T.na / 2;
	// the click may be off the line by some centimetres (on the kerb top, beside the paint): look up to 12 cm
	// away, nearer candidates preferred
	const int reach = std::max(2, int(std::lround(0.12 / T.cell)));
	auto nearW = [&](int k) { return 1.0f - 0.5f * float(std::abs(k - c0)) / float(reach); };
	double shiftA = 0, shiftB = 0;
	// auto: a height step near the click means an edge, otherwise the contrast (marking / boundary)
	Mode mode = p.mode;
	double stepH = 0;
	int kStep = -1;
	{
		for (int k = std::max(1, c0 - reach); k <= std::min(T.na - 2, c0 + reach); ++k)
		{
			const float s0 = T.surf[size_t(k - 1)], s1 = T.surf[size_t(k + 1)];
			if (!std::isnan(s0) && !std::isnan(s1) && std::fabs(s1 - s0) * nearW(k) > stepH)
				stepH = std::fabs(s1 - s0) * nearW(k), kStep = k;
		}
		// the full height of the step (a sloped face spreads it over several bins)
		if (kStep >= 0)
		{
			const int r = std::max(2, int(std::lround(0.05 / T.cell)));
			float lo = std::numeric_limits<float>::max(), hi = -lo;
			for (int k = kStep - r; k <= kStep + r; ++k)
				if (k >= 0 && k < T.na && !std::isnan(T.surf[size_t(k)]))
					lo = std::min(lo, T.surf[size_t(k)]), hi = std::max(hi, T.surf[size_t(k)]);
			stepH = hi - lo;
		}
	}
	// a vertical face near the click (a wall whose top is above the window has no step in the surface,
	// but its points stand on top of each other)
	double faceH = 0;
	{
		const double b0 = -T.down;
		for (int k = std::max(0, c0 - reach); k <= std::min(T.na - 1, c0 + reach); ++k)
		{
			const float sk = T.surf[size_t(k)];
			if (std::isnan(sk))
				continue;
			float colMax = 0;
			for (int ib = 0; ib < T.nb; ++ib)
				colMax = std::max(colMax, T.ch[CH_SHAPE][size_t(k) * size_t(T.nb) + size_t(ib)]);
			if (colMax <= 0)
				continue;
			int top = -1;
			for (int ib = 0; ib < T.nb; ++ib)
				if (T.ch[CH_SHAPE][size_t(k) * size_t(T.nb) + size_t(ib)] > 0.3f * colMax)
					top = ib;
			// occupied all the way up from the surface: count the continuous run
			const int ib0 = std::clamp(int((sk - b0) / T.cellB), 0, T.nb - 1);
			int ib = ib0;
			while (ib + 1 < T.nb && T.ch[CH_SHAPE][size_t(k) * size_t(T.nb) + size_t(ib + 1)] > 0.15f * colMax)
				++ib;
			if (top >= 0)
				faceH = std::max(faceH, (ib - ib0) * T.cellB);
		}
	}
	if (mode == MODE_AUTO)
		mode = stepH >= 0.03 || faceH >= 0.10 ? MODE_EDGE : MODE_BOUNDARY; // markings have their own tool
	T.mode = mode;
	if (mode == MODE_EDGE && kStep >= 0 && stepH >= 0.02)
	{
		// the foot: the low surface level meets the face. A sloped face: a line through the face bins;
		// a vertical one sits in one bin, so the half-height crossing marks it
		const float sl = T.surf[size_t(std::max(0, kStep - 1))], sh = T.surf[size_t(std::min(T.na - 1, kStep + 1))];
		const int toLow = sl < sh ? -1 : 1;
		const int r0 = std::max(2, int(std::lround(0.03 / T.cell))), r1 = std::max(r0 + 2, int(std::lround(0.10 / T.cell)));
		auto level = [&](int side) {
			std::vector<float> v;
			for (int d = r0; d <= r1; ++d)
			{
				const int k = kStep + side * d;
				if (k >= 0 && k < T.na && !std::isnan(T.surf[size_t(k)]))
					v.push_back(T.surf[size_t(k)]);
			}
			if (v.empty())
				return NaNf;
			std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
			return v[v.size() / 2];
		};
		const float low = level(toLow), high = level(-toLow);
		if (!std::isnan(low) && !std::isnan(high) && high - low >= 0.02f)
		{
			const float H = high - low;
			double sy = 0, sz = 0, syy = 0, syz = 0;
			int n = 0;
			for (int k = kStep - r1; k <= kStep + r1; ++k)
				if (k >= 0 && k < T.na && !std::isnan(T.surf[size_t(k)]) && T.surf[size_t(k)] > low + 0.2f * H && T.surf[size_t(k)] < low + 0.8f * H)
				{
					const double y = (k - c0) * T.cell, z = T.surf[size_t(k)];
					sy += y, sz += z, syy += y * y, syz += y * z, ++n;
				}
			double footY = NaNf;
			const double den = n * syy - sy * sy;
			if (n >= 3 && den > 1e-12)
			{
				const double bb = (n * syz - sy * sz) / den, aa = (sz - bb * sy) / n;
				if (std::fabs(bb) > 0.2)
					footY = (low - aa) / bb;
			}
			if (std::isnan(footY))
			{
				// a vertical face: the centroid of the points at mid-height of the face (the shape raster)
				const double b0 = -T.down;
				double sw = 0, swy = 0;
				for (int k = kStep - r0; k <= kStep + r0; ++k)
				{
					if (k < 0 || k >= T.na)
						continue;
					for (int ib = 0; ib < T.nb; ++ib)
					{
						const double bz = b0 + (ib + 0.5) * T.cellB;
						if (bz < low + 0.3 * H || bz > low + 0.7 * H)
							continue;
						const double c = double(T.ch[CH_SHAPE][size_t(k) * size_t(T.nb) + size_t(ib)]);
						sw += c * c, swy += c * c * (k - c0) * T.cell;
					}
				}
				if (sw > 3)
					footY = swy / sw;
			}
			if (std::isnan(footY))
			{
				// half-height crossing between neighbouring bins, walking from the low side up
				const float mid = low + 0.5f * H;
				for (int k = kStep + toLow * r1; k != kStep - toLow * r1; k -= toLow)
				{
					const int n2 = k - toLow;
					if (k < 0 || k >= T.na || n2 < 0 || n2 >= T.na)
						continue;
					const float z0 = T.surf[size_t(k)], z1 = T.surf[size_t(n2)];
					if (std::isnan(z0) || std::isnan(z1) || !(z0 < mid && z1 >= mid))
						continue;
					const double f = (mid - z0) / std::max(1e-6f, z1 - z0);
					footY = ((k - c0) + f * (n2 - k)) * T.cell;
					break;
				}
			}
			if (!std::isnan(footY))
			{
				shiftA = footY;
				shiftB = low;
			}
		}
	}
	else if (mode == MODE_MARKING || mode == MODE_BOUNDARY)
	{
		// the stronger of intensity / lightness
		auto contrastOf = [&](int ch) {
			std::vector<float> v;
			for (int k = 0; k < T.na; ++k)
				if (T.mask[size_t(ch)][size_t(k)] > 0.5f)
					v.push_back(T.ch[size_t(ch)][size_t(k)]);
			if (v.size() < 10)
				return 0.0;
			std::vector<float> dd;
			for (int k = 1; k < T.na; ++k)
				if (T.mask[size_t(ch)][size_t(k)] > 0.5f && T.mask[size_t(ch)][size_t(k - 1)] > 0.5f)
					dd.push_back(std::fabs(T.ch[size_t(ch)][size_t(k)] - T.ch[size_t(ch)][size_t(k - 1)]));
			std::sort(v.begin(), v.end());
			const double lo = v[v.size() / 10], hi = v[v.size() * 9 / 10];
			double noise = 1e-6;
			if (!dd.empty())
			{
				std::nth_element(dd.begin(), dd.begin() + std::ptrdiff_t(dd.size() / 2), dd.end());
				noise = std::max(1e-6, double(dd[dd.size() / 2]));
			}
			return (hi - lo) / noise;
		};
		const int ch = src.hasIntensity() && (!src.hasColor() || contrastOf(CH_INT) >= contrastOf(CH_L)) ? CH_INT : CH_L;
		const auto& X = T.ch[size_t(ch)];
		const auto& Xm = T.mask[size_t(ch)];
		std::vector<float> v;
		for (int k = 0; k < T.na; ++k)
			if (Xm[size_t(k)] > 0.5f)
				v.push_back(X[size_t(k)]);
		if (v.size() >= 10)
		{
			std::sort(v.begin(), v.end());
			const float bg = v[v.size() / 2];
			if (mode == MODE_MARKING)
			{
				// the paint is the extreme run that contains the click (or is nearest to it)
				int kc = -1;
				float best = 0;
				for (int k = c0 - reach; k <= c0 + reach; ++k)
					if (k >= 0 && k < T.na && Xm[size_t(k)] > 0.5f && std::fabs(X[size_t(k)] - bg) * nearW(k) > best)
						best = std::fabs(X[size_t(k)] - bg) * nearW(k), kc = k;
				if (kc >= 0)
				{
					const float pol = X[size_t(kc)] > bg ? 1.f : -1.f;
					const float thr = bg + 0.5f * (X[size_t(kc)] - bg);
					int l = kc, r = kc;
					while (l > 0 && Xm[size_t(l - 1)] > 0.5f && pol * (X[size_t(l - 1)] - thr) > 0)
						--l;
					while (r + 1 < T.na && Xm[size_t(r + 1)] > 0.5f && pol * (X[size_t(r + 1)] - thr) > 0)
						++r;
					// the edges between bins: where the profile crosses the threshold
					auto cross = [&](int in, int out) {
						if (out < 0 || out >= T.na || Xm[size_t(out)] < 0.5f)
							return double(in) + 0.5 * (out - in);
						const double a = X[size_t(in)] - thr, b = X[size_t(out)] - thr;
						const double f = std::fabs(a - b) > 1e-9 ? a / (a - b) : 0.5;
						return in + std::clamp(f, 0.0, 1.0) * (out - in);
					};
					const double el = cross(l, l - 1), er = cross(r, r + 1);
					shiftA = (0.5 * (el + er) - c0) * T.cell;
					T.width = (er - el) * T.cell;
				}
			}
			else
			{
				int kb = -1;
				float best = 0;
				for (int k = std::max(1, c0 - reach); k <= std::min(T.na - 2, c0 + reach); ++k)
					if (Xm[size_t(k - 1)] > 0.5f && Xm[size_t(k + 1)] > 0.5f && std::fabs(X[size_t(k + 1)] - X[size_t(k - 1)]) > best)
						best = std::fabs(X[size_t(k + 1)] - X[size_t(k - 1)]), kb = k;
				if (kb >= 0)
					shiftA = (kb - c0) * T.cell;
			}
		}
		}
	if (debugOn())
		fprintf(stderr, "learn: spacing %.4f cell %.4f slab %.3f mode %d kStep %d stepH %.3f faceH %.3f shiftA %.4f shiftB %.4f\n", T.spacing, T.cell, T.slab, int(mode), kStep, stepH, faceH, shiftA, shiftB);
	if (p.fixedAnchor)
		shiftA = shiftB = 0; // picked exactly in the cross-sections
	T.anchorA = shiftA, T.anchorB = shiftB;
	if (std::fabs(shiftA) > 1e-9 || std::fabs(shiftB) > 1e-9)
	{
		collect(add(mul(h, shiftA), mul(v, shiftB)), S);
		average();
	}
	// how usable every cue is: structure of the template against the noise between the stations
	const int allowed = modeCues(p.mode) & p.useCues; // auto keeps all cues: the weights decide
	for (int cue = 0; cue < CUE_COUNT; ++cue)
	{
		T.usable[size_t(cue)] = false;
		T.snr[size_t(cue)] = 0;
		T.rel[size_t(cue)] = 1.f;
		if (!(allowed & (1 << cue)))
			continue;
		if (cue == CUE_INTENSITY && !src.hasIntensity())
			continue;
		if (cue == CUE_COLOR && !src.hasColor())
			continue;
		const int ch = cue == CUE_SHAPE ? CH_SHAPE : cue == CUE_SLOPE ? CH_SLOPE : cue == CUE_INTENSITY ? CH_INT : CH_L;
		const auto& X = T.ch[size_t(ch)];
		const auto& Xm = T.mask[size_t(ch)];
		double m = 0, m2 = 0;
		int n = 0;
		for (size_t k = 0; k < X.size(); ++k)
			if (Xm[k] > 0.5f)
				m += X[k], m2 += double(X[k]) * X[k], ++n;
		if (n < 8)
			continue;
		const double sd = std::sqrt(std::max(0.0, m2 / n - (m / n) * (m / n)));
		// noise: spread of the same bin over the learn stations
		double nz = 0;
		int nn = 0;
		for (size_t k = 0; k < X.size(); ++k)
		{
			if (Xm[k] < 0.5f)
				continue;
			double s = 0, s2 = 0;
			int c = 0;
			for (const Section& Sx : S)
				if (Sx.mask[size_t(ch)][k] > 0.5f)
					s += Sx.ch[size_t(ch)][k], s2 += double(Sx.ch[size_t(ch)][k]) * Sx.ch[size_t(ch)][k], ++c;
			if (c >= 2)
				nz += std::sqrt(std::max(0.0, s2 / c - (s / c) * (s / c))), ++nn;
		}
		const double noise = nn ? nz / nn : 0.0;
		T.snr[size_t(cue)] = float(sd / std::max(noise / std::sqrt(double(std::max<size_t>(1, S.size()))), 1e-6 + 0.02 * sd));
		T.usable[size_t(cue)] = T.snr[size_t(cue)] >= 1.5f;
		// the cue must tell positions across the line apart: compare the template with itself shifted
		// (flat ground has the same shape everywhere, a uniform colour has no edge)
		if (T.usable[size_t(cue)])
		{
			Section self;
			self.na = T.na, self.nb = T.nb, self.ca = T.na / 2;
			self.ch = T.ch, self.mask = T.mask;
			const int s0 = std::max(2, int(std::lround(0.03 / T.cell))), s1 = std::max(s0 + 1, int(std::lround(std::max(0.06, p.search) / T.cell)));
			float worst = -1.f;
			for (int d = s0; d <= s1; ++d)
				for (int sg : {-1, 1})
				{
					float x = NaNf;
					if (cue == CUE_SHAPE)
					{
						for (int db = -2; db <= 2; ++db)
						{
							const float y = ncc2(T, self, sg * d, db);
							if (!std::isnan(y))
								x = std::isnan(x) ? y : std::max(x, y);
						}
					}
					else if (cue == CUE_COLOR)
						x = ncc1(T.ch[CH_L], T.mask[CH_L], self, CH_L, sg * d, T.na / 2);
					else
						x = ncc1(T.ch[size_t(ch)], T.mask[size_t(ch)], self, ch, sg * d, T.na / 2);
					if (!std::isnan(x))
						worst = std::max(worst, x);
				}
			T.distinct[size_t(cue)] = 1.f - std::max(0.f, worst);
			if (worst > 0.95f)
				T.usable[size_t(cue)] = false;
		}
	}
	bool any = false;
	for (bool u : T.usable)
		any = any || u;
	if (!any)
	{
		T.error = "no usable property";
		return T;
	}
	T.ok = true;
	return T;
}

// ------------------------------------------------------------------------------------- tracing

Result trace(const PointSource& src, Template& tpl, const Vertex& a, const Vertex& b, const Params& p)
{
	Result R;
	if (!tpl.ok)
	{
		R.error = tpl.error.empty() ? "no template" : tpl.error;
		return R;
	}
	const Geometry G = geometryOf(tpl);
	const Vertex dir = unit(sub(b, a));
	// the clicked stretch: stations from a to b
	std::vector<Station> mid;
	const double L = norm(sub(b, a));
	const int n = std::max(2, int(std::ceil(L / std::min(p.stepMax, 0.25))) + 1);
	// the stretch between the clicks, moved to where the learning found the line
	Vertex h0, v0;
	edgecore::sectionFrame(unit(sub(b, a)), h0, v0);
	const Vertex anchor = add(mul(h0, tpl.anchorA), mul(v0, tpl.anchorB));
	for (int k = 0; k < n; ++k)
	{
		const Vertex c = add(add(a, mul(sub(b, a), double(k) / (n - 1))), anchor);
		const Match M = matchAt(src, tpl, c, dir, p.search, p, G);
		++R.probes;
		if (!M.good)
			continue;
		Vertex h, v;
		edgecore::sectionFrame(dir, h, v);
		Station S;
		S.pos = add(c, add(mul(h, M.da), mul(v, M.db)));
		S.dir = dir;
		S.conf = M.conf;
		S.w = M.w;
		mid.push_back(S);
	}
	if (mid.empty())
	{
		R.error = "line not found at the clicks";
		return R;
	}
	tpl.wref = {};
	for (const Station& m : mid)
		for (int c = 0; c < CUE_COUNT; ++c)
			tpl.wref[size_t(c)] += m.w[size_t(c)] / float(mid.size());
	// forward from the last good station
	std::vector<Vertex> histF, histB;
	for (const Station& m : mid)
		histF.push_back(m.pos);
	histB.assign(histF.rbegin(), histF.rend());
	Follow F = followLine(src, tpl, mid.back().pos, dir, p, 0, histF);
	R.probes += F.probes;
	R.stopFront = F.stop;
	// back from the first one (seen from the other side)
	Follow B;
	if (p.both)
	{
		Template M = tpl.mirrored();
		B = followLine(src, M, mid.front().pos, mul(dir, -1), p, 0, histB);
		R.probes += B.probes;
		R.stopBack = B.stop;
		for (int c = 0; c < CUE_COUNT; ++c)
			tpl.rel[size_t(c)] = 0.5f * (tpl.rel[size_t(c)] + M.rel[size_t(c)]);
	}
	else
		R.stopBack = "start";
	// pieces: back ones get negative numbers first, then renumbered
	int backPieces = 0;
	for (const Station& s : B.st)
		backPieces = std::max(backPieces, s.piece);
	// the back part reversed; a "bridged" flag means a gap before the station in travel order, so it
	// moves to the next station
	bool gapBefore = false;
	for (auto it = B.st.rbegin(); it != B.st.rend(); ++it)
	{
		Station s = *it;
		const bool g = s.bridged;
		s.dir = mul(s.dir, -1);
		s.piece = backPieces - s.piece;
		s.bridged = gapBefore;
		gapBefore = g;
		R.st.push_back(s);
	}
	for (size_t k = 0; k < mid.size(); ++k)
	{
		Station s = mid[k];
		s.piece = backPieces;
		s.bridged = k == 0 && gapBefore;
		R.st.push_back(s);
	}
	for (Station s : F.st)
	{
		s.piece += backPieces;
		R.st.push_back(s);
	}
	R.measured = R.st.size();
	if (p.smooth)
		smoothStations(R.st);
	if (std::getenv("V2_DOUBT"))
		for (auto [i, j] : doubtStretches(R.st, p.minConf))
			fprintf(stderr, "  DOUBT %.2f %.2f -> %.2f %.2f (%zu st)%s idx %zu/%zu conf %.2f sharp %.2f\n", R.st[i].pos[0], R.st[i].pos[1], R.st[j].pos[0], R.st[j].pos[1], j - i + 1, R.st[j].bridged ? " gap" : "", i, R.st.size(), R.st[i].conf, R.st[i].sharp);
	finish(R, tpl);
	return R;
}

ClickCheck checkClick(const PointSource& src, const Template& tpl, const Vertex& end, const Vertex& endDir, const Vertex& click, bool atFront, const Params& p)
{
	ClickCheck C;
	const Template T = atFront ? tpl : tpl.mirrored();
	const Vertex d = sub(click, end);
	const double dist = norm(d);
	Vertex dir = unit(endDir);
	if (dist > 0.3)
	{
		// the continuation goes towards the click; a click far to the side is not a continuation
		const Vertex dc = unit(d);
		double t0, g0, t1, g1;
		headingOf(dir, t0, g0);
		headingOf(dc, t1, g1);
		if (std::fabs(std::remainder(t1 - t0, 2 * kPi)) > 75.0 * kPi / 180.0)
		{
			C.why = "the click is not ahead of the end";
			return C;
		}
		dir = dc;
	}
	const Match M = matchAt(src, T, click, dir, std::max(0.05, 2 * p.search), p, geometryOf(T));
	C.conf = M.conf;
	if (!M.good)
	{
		C.why = M.noPoints ? "no points at the click" : "the click does not match the line";
		return C;
	}
	Vertex h, v;
	edgecore::sectionFrame(dir, h, v);
	C.snapped = add(click, add(mul(h, M.da), mul(v, M.db)));
	C.ok = true;
	return C;
}

Result extend(const PointSource& src, Template& tpl, const Vertex& end, const Vertex& snapped, bool atFront, const Params& p, const std::vector<Vertex>& history)
{
	Result R;
	Template T = atFront ? tpl : tpl.mirrored();
	const Vertex dir = unit(sub(snapped, end));
	// back from the click towards the old end (no jumps): the next piece from its real start, not
	// from the click
	{
		Template Tb = T.mirrored();
		Params pb = p;
		pb.maxGap = 0;
		pb.maxLength = std::max(0.0, norm(sub(snapped, end)) - 2 * p.stepMin);
		if (pb.maxLength > p.stepMin)
		{
			Follow Bk = followLine(src, Tb, snapped, mul(dir, -1), pb, 0, {});
			R.probes += Bk.probes;
			for (auto it = Bk.st.rbegin(); it != Bk.st.rend(); ++it)
			{
				Station s = *it;
				s.dir = mul(s.dir, -1);
				s.bridged = R.st.empty();
				s.piece = 0;
				R.st.push_back(s);
			}
		}
	}
	Station s0;
	s0.pos = snapped;
	s0.dir = dir;
	s0.conf = 1;
	s0.bridged = R.st.empty(); // the stretch from the old end to the first new station was not measured
	R.st.push_back(s0);
	std::vector<Vertex> hist(history);
	hist.push_back(end);
	Follow F = followLine(src, T, snapped, dir, p, 0, hist);
	R.probes += F.probes;
	R.stopFront = F.stop;
	for (const Station& s : F.st)
		R.st.push_back(s);
	for (int c = 0; c < CUE_COUNT; ++c)
		tpl.rel[size_t(c)] = T.rel[size_t(c)];
	R.measured = R.st.size();
	finish(R, T);
	R.ok = R.st.size() >= 1;
	return R;
}

// ------------------------------------------------------------------------------------- editing

namespace
{
void renumber(std::vector<Station>& st)
{
	std::vector<int> orig(st.size());
	for (size_t k = 0; k < st.size(); ++k)
		orig[k] = st[k].piece;
	int cur = 0;
	for (size_t k = 0; k < st.size(); ++k)
	{
		if (k && orig[k] != orig[k - 1])
			++cur;
		st[k].piece = cur;
	}
}

//! a template for a line drawn by hand: learned from its last two vertices at that end
bool ensureTemplate(const PointSource& src, Template& tpl, const std::vector<Station>& st, bool atFront, const Params& p, std::string& why)
{
	if (tpl.ok)
		return true;
	if (st.size() < 2)
	{
		why = "too short";
		return false;
	}
	// the last stretch of at least 20 cm at that end, in the travel order of the line
	const size_t e = atFront ? st.size() - 1 : 0;
	size_t o = e;
	for (size_t j = 1; j < st.size(); ++j)
	{
		o = atFront ? e - j : j;
		if (norm(sub(st[o].pos, st[e].pos)) >= 0.2)
			break;
	}
	Vertex a = st[o].pos, b = st[e].pos;
	if (!atFront)
		std::swap(a, b); // learn in the travel order (a -> b towards the front)
	Params q = p;
	q.fixedAnchor = true; // the vertices are on the line
	tpl = learn(src, a, b, q);
	if (!tpl.ok)
	{
		why = tpl.error;
		return false;
	}
	return true;
}

//! one way of measuring stations, seen travelling one way along `st` (a line: the template, a profile:
//! the profile with its group offsets)
struct Side
{
	Prober probe;
	std::function<void(const Match&)> onAccept = [](const Match&) {};
	std::function<void(const Station&)> start = [](const Station&) {}; //!< the state at an existing station
	std::function<void(Station&)> store = [](Station&) {};             //!< a new station -> the convention of `st`
	std::function<void()> done = [] {};                                 //!< after following
};
//! forward = towards the front of `st`; q = the parameters of the probes
using SideMaker = std::function<bool(bool forward, const Params& q, Side& side, std::string& why)>;

SideMaker lineSides(const PointSource& src, Template& tpl, const std::vector<Station>& st)
{
	return [&src, &tpl, &st](bool fwd, const Params& q, Side& S, std::string& why) {
		if (!ensureTemplate(src, tpl, st, fwd, q, why))
			return false;
		auto T = std::make_shared<Template>(fwd ? tpl : tpl.mirrored());
		auto G = std::make_shared<Geometry>(geometryOf(*T));
		S.probe = [&src, T, G, q](const Vertex& c, const Vertex& d, double gate, double minConf) {
			Params r = q;
			r.minConf = minConf;
			if (minConf > q.minConf + 1e-6) // a jump over a gap: most of what defines the line must be there
				r.minSupport = std::max(q.minSupport, 0.5);
			return matchAt(src, *T, c, d, gate, r, *G);
		};
		S.onAccept = [T](const Match& M) { updateReliability(*T, M); };
		S.done = [&tpl, T] {
			for (int c = 0; c < CUE_COUNT; ++c)
				tpl.rel[size_t(c)] = 0.5f * (tpl.rel[size_t(c)] + T->rel[size_t(c)]);
		};
		return true;
	};
}

bool advanceG(const SideMaker& mk, std::vector<Station>& st, bool atFront, const Params& p, std::string& why)
{
	if (st.empty())
	{
		why = "no line";
		return false;
	}
	Side S;
	if (!mk(atFront, p, S, why))
		return false;
	const Station E = atFront ? st.back() : st.front();
	Vertex dir = atFront ? E.dir : mul(E.dir, -1);
	if (st.size() >= 2)
	{
		const Station& F = atFront ? st[st.size() - 2] : st[1];
		if (norm(sub(E.pos, F.pos)) > 0.05)
			dir = unit(sub(E.pos, F.pos));
	}
	std::vector<Vertex> hist;
	if (atFront)
		for (size_t k = 0; k + 1 < st.size(); ++k)
			hist.push_back(st[k].pos);
	else
		for (size_t k = st.size(); k-- > 1;)
			hist.push_back(st[k].pos);
	S.start(E);
	Follow F = follow(E.pos, dir, p, 0, hist, S.probe, S.onAccept);
	if (F.st.empty())
	{
		why = F.stop.empty() ? "end" : F.stop;
		return false;
	}
	for (Station& s : F.st)
		S.store(s);
	const int endPiece = E.piece;
	if (atFront)
		for (Station s : F.st)
		{
			s.piece += endPiece;
			st.push_back(s);
		}
	else
	{
		// reversed into the travel order; a gap flag means "a gap before the station" in travel order, so it
		// moves to the next station (the old end gets the flag of the first new one)
		std::vector<Station> add;
		bool gapBefore = false;
		for (auto it = F.st.rbegin(); it != F.st.rend(); ++it)
		{
			Station s = *it;
			const bool g = s.bridged;
			s.dir = mul(s.dir, -1);
			s.piece = endPiece - s.piece; // the nearest new stations continue the end's piece (renumbered below)
			s.bridged = gapBefore;
			gapBefore = g;
			add.push_back(s);
		}
		st.front().bridged = gapBefore;
		st.insert(st.begin(), add.begin(), add.end());
	}
	renumber(st);
	S.done();
	why = F.stop;
	return true;
}

bool correctAtG(const SideMaker& mk, std::vector<Station>& st, const Vertex& click, bool towardFront, const Params& p, std::string& why)
{
	if (st.size() < 2)
	{
		why = "too short";
		return false;
	}
	// the station nearest the click (in plan)
	size_t k = 0;
	double best = 1e300;
	for (size_t j = 0; j < st.size(); ++j)
	{
		const double d = std::hypot(st[j].pos[0] - click[0], st[j].pos[1] - click[1]);
		if (d < best)
			best = d, k = j;
	}
	Side S;
	if (!mk(towardFront, p, S, why))
		return false;
	// seen in the direction of the correction
	std::vector<Station> work = st;
	if (!towardFront)
	{
		std::vector<bool> f(work.size());
		for (size_t j = 0; j < work.size(); ++j)
			f[j] = work[j].bridged;
		for (size_t j = 0; j < work.size(); ++j)
			work[j].bridged = j + 1 < work.size() ? f[j + 1] : false;
		std::reverse(work.begin(), work.end());
		for (Station& s : work)
			s.dir = mul(s.dir, -1);
		k = st.size() - 1 - k;
	}
	// the direction from the good part before (the station at the click may itself be the wrong one)
	Vertex dir = k > 0 ? work[k - 1].dir : work[k].dir;
	for (size_t j = k; j-- > 0;)
		if (norm(sub(click, work[j].pos)) > 0.3)
		{
			Vertex d = sub(click, work[j].pos);
			d[2] = 0;
			if (norm(d) > 1e-6)
				dir = unit(d);
			break;
		}
	S.start(k > 0 ? work[k - 1] : work[k]);
	const Match M = S.probe(click, dir, std::max(0.05, 2 * p.search), p.minConf);
	if (!M.good)
	{
		why = M.noPoints ? "no points at the click" : "the click does not match the line";
		return false;
	}
	S.onAccept(M);
	Vertex h, v;
	edgecore::sectionFrame(dir, h, v);
	Station s0 = work[k];
	s0.pos = add(click, add(mul(h, M.da), mul(v, M.db)));
	s0.conf = M.conf, s0.w = M.w, s0.bridged = false, s0.manual = false, s0.doubt = false, s0.sharp = M.sharp;
	s0.extra = M.extra;
	S.store(s0);
	std::vector<Vertex> hist;
	for (size_t j = 0; j < k; ++j)
		hist.push_back(work[j].pos);
	Params q = p;
	if (q.maxStations < 0)
		q.maxStations = 400;
	Follow F = follow(s0.pos, dir, q, 0, hist, S.probe, S.onAccept);
	for (Station& s : F.st)
		S.store(s);
	// where the new stations meet the old remainder again (3 in a row within 2 cm)
	std::vector<Vertex> oldRest;
	for (size_t j = k + 1; j < work.size(); ++j)
		oldRest.push_back(work[j].pos);
	auto distToOld = [&](const Vertex& q2, size_t& at) {
		double bd = 1e300;
		for (size_t j = 0; j + 1 < oldRest.size(); ++j)
		{
			const Vertex ab = sub(oldRest[j + 1], oldRest[j]);
			const double L2 = dot(ab, ab);
			const double t = L2 > 1e-12 ? std::clamp(dot(sub(q2, oldRest[j]), ab) / L2, 0.0, 1.0) : 0.0;
			const double d = norm(sub(q2, add(oldRest[j], mul(ab, t))));
			if (d < bd)
				bd = d, at = j + 1;
		}
		return bd;
	};
	size_t joinNew = F.st.size(), joinOld = oldRest.size();
	int run = 0;
	for (size_t j = 0; j < F.st.size(); ++j)
	{
		size_t at = 0;
		if (!oldRest.empty() && distToOld(F.st[j].pos, at) < 0.02)
		{
			if (++run >= 3)
			{
				joinNew = j + 1;
				joinOld = at;
				break;
			}
		}
		else
			run = 0;
	}
	std::vector<Station> out(work.begin(), work.begin() + std::ptrdiff_t(k));
	s0.piece = work[k].piece;
	out.push_back(s0);
	for (size_t j = 0; j < joinNew; ++j)
	{
		Station s = F.st[j];
		s.piece += work[k].piece;
		out.push_back(s);
	}
	for (size_t j = k + 1 + joinOld; j < work.size(); ++j)
		out.push_back(work[j]);
	if (!towardFront)
	{
		// back to the travel order: the gap before a station (in the reversed order) is the gap before
		// the previous one in travel order
		std::vector<bool> f(out.size());
		for (size_t j = 0; j < out.size(); ++j)
			f[j] = out[j].bridged;
		for (size_t j = 0; j < out.size(); ++j)
			out[j].bridged = j + 1 < out.size() ? f[j + 1] : false;
		std::reverse(out.begin(), out.end());
		for (Station& s : out)
			s.dir = mul(s.dir, -1);
	}
	st.swap(out);
	renumber(st);
	why = joinNew < F.st.size() || joinOld < oldRest.size() ? "rejoined" : F.stop;
	return true;
}

std::vector<CornerOption> cornerOptionsG(const SideMaker& mk, const std::vector<Station>& st, bool atFront, const Params& p);
bool takeCornerG(const SideMaker& mk, std::vector<Station>& st, bool atFront, const CornerOption& o, const Params& p, std::string& why);
} // namespace

void renumberPieces(std::vector<Station>& st)
{
	renumber(st);
}

bool advance(const PointSource& src, Template& tpl, std::vector<Station>& st, bool atFront, const Params& p, std::string& why)
{
	return advanceG(lineSides(src, tpl, st), st, atFront, p, why);
}

bool correctAt(const PointSource& src, Template& tpl, std::vector<Station>& st, const Vertex& click, bool towardFront, const Params& p, std::string& why)
{
	return correctAtG(lineSides(src, tpl, st), st, click, towardFront, p, why);
}

// ------------------------------------------------------------------------------------- uncertain stretches, editing

std::vector<std::pair<size_t, size_t>> doubtStretches(const std::vector<Station>& st, double minConf, double join)
{
	std::vector<std::pair<size_t, size_t>> out;
	const size_t n = st.size();
	std::vector<char> f(n, 0);
	for (size_t k = 0; k < n; ++k)
	{
		if (st[k].manual || st[k].reviewed)
			continue;
		if (st[k].doubt)
			f[k] = 1;
		// a bridged gap lies before the station: both its ends
		if (st[k].bridged && k > 0 && st[k - 1].piece == st[k].piece)
			f[k] = 1, f[k - 1] = (st[k - 1].manual || st[k - 1].reviewed) ? f[k - 1] : 1;
	}
	double along = 0, lastAt = -1e9;
	for (size_t k = 0; k < n; ++k)
	{
		if (k)
			along += norm(sub(st[k].pos, st[k - 1].pos));
		if (!f[k])
			continue;
		const bool overGap = st[k].bridged && !out.empty() && out.back().second + 1 == k;
		if (!out.empty() && (along - lastAt <= join || overGap) && st[out.back().second].piece == st[k].piece)
			out.back().second = k;
		else
			out.push_back({k, k});
		lastAt = along;
	}
	// one doubtful station alone is noise unless it is really weak; the very ends are seen anyway
	out.erase(std::remove_if(out.begin(), out.end(),
	                         [&](const std::pair<size_t, size_t>& r) {
		                         if (r.first != r.second)
			                         return false;
		                         const Station& s = st[r.first];
		                         if (r.first == 0 || r.first + 1 == n)
			                         return true;
		                         return !(s.conf < minConf + 0.04 || s.sharp < 0.2f);
	                         }),
	          out.end());
	return out;
}

void moveVertex(std::vector<Station>& st, size_t k, const Vertex& P, double radius)
{
	if (k >= st.size())
		return;
	const Vertex delta = sub(P, st[k].pos);
	std::vector<Vertex> orig(st.size());
	for (size_t j = 0; j < st.size(); ++j)
		orig[j] = st[j].pos;
	auto shift = [&](size_t j, double w) {
		st[j].pos = add(orig[j], mul(delta, w));
		st[j].manual = true;
		st[j].doubt = false;
	};
	shift(k, 1.0);
	if (radius > 0)
	{
		double acc = 0;
		for (size_t j = k; j-- > 0;)
		{
			if (st[j].piece != st[k].piece || st[j].manual || st[j + 1].bridged)
				break;
			acc += norm(sub(orig[j + 1], orig[j]));
			if (acc >= radius)
				break;
			shift(j, 1.0 - acc / radius);
		}
		acc = 0;
		for (size_t j = k + 1; j < st.size(); ++j)
		{
			if (st[j].piece != st[k].piece || st[j].manual || st[j].bridged)
				break;
			acc += norm(sub(orig[j], orig[j - 1]));
			if (acc >= radius)
				break;
			shift(j, 1.0 - acc / radius);
		}
	}
}

void deleteVertex(std::vector<Station>& st, size_t k)
{
	if (k >= st.size())
		return;
	if (k + 1 < st.size() && st[k + 1].piece == st[k].piece)
		st[k + 1].bridged = st[k + 1].bridged || st[k].bridged;
	st.erase(st.begin() + std::ptrdiff_t(k));
	renumber(st);
}

bool splitAt(std::vector<Station>& st, size_t k)
{
	if (k == 0 || k + 1 >= st.size() || st[k - 1].piece != st[k].piece || st[k + 1].piece != st[k].piece)
		return false;
	Station c = st[k];
	c.bridged = false;
	st.insert(st.begin() + std::ptrdiff_t(k + 1), c);
	for (size_t j = k + 1; j < st.size(); ++j)
		++st[j].piece;
	renumber(st);
	return true;
}

void deletePiece(std::vector<Station>& st, size_t k)
{
	if (k >= st.size())
		return;
	const int piece = st[k].piece;
	st.erase(std::remove_if(st.begin(), st.end(), [piece](const Station& s) { return s.piece == piece; }), st.end());
	renumber(st);
}

// ------------------------------------------------------------------------------------- around the corner

namespace
{
std::vector<CornerOption> cornerOptionsG(const SideMaker& mk, const std::vector<Station>& st, bool atFront, const Params& p)
{
	std::vector<CornerOption> out;
	if (st.size() < 2)
		return out;
	Params q = p;
	q.minSupport = std::max(p.minSupport, 0.5);
	Side S;
	std::string why;
	if (!mk(atFront, q, S, why))
		return out;
	const size_t e = atFront ? st.size() - 1 : 0;
	const Vertex E = st[e].pos;
	// the direction at the end: from ~0.3 m back (same piece)
	size_t o = e;
	for (size_t j = 1; j < st.size(); ++j)
	{
		const size_t c = atFront ? e - j : j;
		if (st[c].piece != st[e].piece)
			break;
		o = c;
		if (norm(sub(st[c].pos, E)) >= 0.3)
			break;
	}
	if (o == e)
		return out;
	double th0, gr0;
	headingOf(unit(sub(E, st[o].pos)), th0, gr0);
	const Vertex d0 = dirOf(th0, 0);
	auto nearOld = [&](const Vertex& q) {
		for (const Station& s : st)
			if (std::hypot(s.pos[0] - q[0], s.pos[1] - q[1]) < 0.15)
				return true;
		return false;
	};
	struct Cand
	{
		double th = 0;
		float score = -1;
		Vertex q1{0, 0, 0}, q2{0, 0, 0};
		std::vector<double> extra;
	};
	std::vector<Cand> cs;
	S.start(st[e]);
	for (int deg = -150; deg <= 150; deg += 5)
	{
		Cand C;
		C.th = deg;
		if (std::abs(deg) < 20)
		{
			cs.push_back(C);
			continue;
		}
		const Vertex d = dirOf(th0 + deg * kPi / 180.0, gr0 * std::cos(deg * kPi / 180.0));
		Vertex h, v;
		edgecore::sectionFrame(d, h, v);
		for (double t : {0.0, 0.15, 0.30, 0.45})
		{
			const Vertex Ct = add(E, mul(d0, t));
			const Vertex c1 = add(Ct, mul(d, 0.35)), c2 = add(Ct, mul(d, 0.75));
			const Match M1 = S.probe(c1, d, 0.10, p.minConf);
			if (!M1.good)
				continue;
			const Match M2 = S.probe(c2, d, 0.10, p.minConf);
			if (!M2.good)
				continue;
			const Vertex q1 = add(c1, add(mul(h, M1.da), mul(v, M1.db)));
			const Vertex q2 = add(c2, add(mul(h, M2.da), mul(v, M2.db)));
			const Vertex dq = sub(q2, q1);
			if (norm(dq) < 0.2 || dot(unit(dq), d) < std::cos(15.0 * kPi / 180.0) || nearOld(q1) || nearOld(q2))
				continue;
			const float sc = 0.5f * (M1.conf + M2.conf);
			if (sc > C.score)
				C.score = sc, C.q1 = q1, C.q2 = q2, C.extra = M1.extra;
		}
		cs.push_back(C);
	}
	// local maxima of the score over the turn, at least 25 deg apart
	std::vector<size_t> idx;
	for (size_t i = 0; i < cs.size(); ++i)
	{
		if (cs[i].score < float(p.minConf))
			continue;
		const float l = i ? cs[i - 1].score : -1, r = i + 1 < cs.size() ? cs[i + 1].score : -1;
		if (cs[i].score >= l && cs[i].score >= r)
			idx.push_back(i);
	}
	std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return cs[a].score > cs[b].score; });
	for (size_t i : idx)
	{
		const Cand& C = cs[i];
		bool far = true;
		for (const CornerOption& x : out)
			if (std::fabs(std::remainder((x.turnDeg - C.th) * kPi / 180.0, 2 * kPi)) < 25.0 * kPi / 180.0 || norm(sub(x.start, C.q1)) < 0.1)
				far = false;
		if (!far)
			continue;
		CornerOption O;
		O.start = C.q1, O.ahead = C.q2, O.conf = C.score;
		{
			Station tmp;
			tmp.extra = C.extra;
			S.store(tmp);
			O.extra = tmp.extra;
		}
		O.dir = unit(sub(C.q2, C.q1));
		double th1, g1;
		headingOf(O.dir, th1, g1);
		O.turnDeg = std::remainder(th1 - th0, 2 * kPi) * 180.0 / kPi;
		// the corner: the old direction and the new line intersected in plan
		const double ax = d0[0], ay = d0[1], bx = std::cos(th1), by = std::sin(th1);
		const double det = ax * (-by) - ay * (-bx);
		O.corner = E;
		if (std::fabs(det) > 0.2)
		{
			const double rx = C.q1[0] - E[0], ry = C.q1[1] - E[1];
			const double a = (rx * (-by) - ry * (-bx)) / det; // along the old direction
			const double b = (ax * ry - ay * rx) / det;       // along the new one from q1 (negative = before it)
			if (a > 0.0 && a < 0.8 && b < 0.05 && b > -1.0)
			{
				// the height: both lines extended to the corner (a wire's support is a peak between two sags)
				const double zA = E[2] + gr0 * a, zB = C.q1[2] + g1 * b;
				O.corner = {E[0] + ax * a, E[1] + ay * a, 0.5 * (zA + zB)};
			}
		}
		out.push_back(O);
		if (out.size() >= 3)
			break;
	}
	return out;
}

bool takeCornerG(const SideMaker& mk, std::vector<Station>& st, bool atFront, const CornerOption& o, const Params& p, std::string& why)
{
	if (st.empty())
	{
		why = "no line";
		return false;
	}
	const Station& E = atFront ? st.back() : st.front();
	std::vector<Station> add2;
	if (norm(sub(o.corner, E.pos)) > 0.02)
	{
		Station c;
		c.pos = o.corner;
		c.manual = true;
		c.conf = 1;
		c.piece = E.piece;
		c.dir = atFront ? o.dir : mul(o.dir, -1);
		c.extra = E.extra;
		add2.push_back(c);
	}
	Station s;
	s.pos = o.start;
	s.conf = o.conf;
	s.piece = E.piece;
	s.dir = atFront ? o.dir : mul(o.dir, -1);
	s.manual = true; // measured, but the smoothing must not pull it round the corner
	s.extra = o.extra;
	add2.push_back(s);
	if (atFront)
		st.insert(st.end(), add2.begin(), add2.end());
	else
		st.insert(st.begin(), add2.rbegin(), add2.rend());
	std::string w2;
	if (!advanceG(mk, st, atFront, p, w2))
		why = w2.empty() ? "end" : w2;
	else
		why = w2;
	return true;
}
} // namespace

std::vector<CornerOption> cornerOptions(const PointSource& src, const Template& tplIn, const std::vector<Station>& st, bool atFront, const Params& p)
{
	Template tpl = tplIn;
	return cornerOptionsG(lineSides(src, tpl, st), st, atFront, p);
}

bool takeCorner(const PointSource& src, Template& tpl, std::vector<Station>& st, bool atFront, const CornerOption& o, const Params& p, std::string& why)
{
	return takeCornerG(lineSides(src, tpl, st), st, atFront, o, p, why);
}

// ------------------------------------------------------------------------------------- profile

namespace
{
using edgecore::VecFit;
using edgecore::VecProfile;

std::vector<double> packGroups(const VecFit& f)
{
	std::vector<double> e(f.gx);
	e.insert(e.end(), f.gy.begin(), f.gy.end());
	e.push_back(f.rot);
	return e;
}
VecFit unpackGroups(const std::vector<double>& e, size_t nG)
{
	VecFit f;
	f.ok = true;
	if (e.size() == 2 * nG + 1)
	{
		f.gx.assign(e.begin(), e.begin() + std::ptrdiff_t(nG));
		f.gy.assign(e.begin() + std::ptrdiff_t(nG), e.end() - 1);
		f.rot = e.back();
	}
	else
		f.gx.assign(nG, 0.0), f.gy.assign(nG, 0.0);
	return f;
}

//! how much better the fit is at its place than shifted across (height and groups free): flat
//! ground fits a profile with a lowered group anywhere, a kerb only where its face is
double profileSharpness(const std::vector<edgecore::SectionPt>& pts, const VecProfile& P, const VecFit& f, double tol)
{
	const double d = std::max(0.05, 0.15 * P.extent());
	// the same shape (groups held at the fitted offsets): only its height may adapt when shifted
	VecProfile Pl = P;
	for (size_t k = 0; k < Pl.groups.size(); ++k)
	{
		const double gx = k < f.gx.size() ? f.gx[k] : 0.0, gy = k < f.gy.size() ? f.gy[k] : 0.0;
		Pl.groups[k].dxMin = Pl.groups[k].dxMax = gx;
		Pl.groups[k].dyMin = Pl.groups[k].dyMax = gy;
	}
	Pl.tiltMin = Pl.tiltMax = f.rot;
	double other = 0, otherCost = 1e300;
	const double own = edgecore::fitVecProfile(pts, Pl, f, 0.0, 0.0, tol, false).cost;
	for (int sg : {-1, 1})
	{
		VecFit g = f;
		g.da = f.da + sg * d;
		const VecFit h = edgecore::fitVecProfile(pts, Pl, g, 0.0, 0.03, tol, false);
		if (h.ok)
			other = std::max(other, h.coverage), otherCost = std::min(otherCost, h.cost);
	}
	const double rmsOk = std::clamp(1.5 - f.rms / tol, 0.0, 1.0); // a loose fit is less sure
	// a low step (a kerb of 2 - 5 cm) hardly changes what is covered, but the points then lie worse
	double y0 = 1e300, y1 = -1e300;
	for (const auto& q : edgecore::vecApply(P, f))
		y0 = std::min(y0, q[1]), y1 = std::max(y1, q[1]);
	const double low = !P.partial && y1 - y0 < 0.07 && otherCost < 1e299 && otherCost > 0 ? std::clamp(1.0 - own / otherCost, 0.0, 1.0) : 0.0;
	return rmsOk * std::max(0.7 * low, std::clamp((f.coverage - other) / std::max(0.05, 1.0 - other), 0.0, 1.0));
}

//! the object as it looked where the profile was put by hand, found in a section
Match fitRefAt(const PointSource& src, const VecProfile& P, const VecFit& prev, const Vertex& c, const Vertex& dir, double gate, double minCov, double slab)
{
	Match M;
	const edgecore::VecRef& R = *P.ref;
	double e = 0.1;
	for (const auto& q : R.pts)
		e = std::max(e, double(std::max(std::fabs(q[0]), std::fabs(q[1]))));
	const auto pts = edgecore::sectionPoints(src, c, dir, e + gate + 0.08, std::max(slab, 0.05));
	M.points = pts.size();
	if (pts.size() < 10)
	{
		M.noPoints = true;
		return M;
	}
	VecFit init = prev;
	init.da = init.db = 0;
	const edgecore::RefFit f = edgecore::fitVecRef(pts, R, init, gate);
	if (!f.ok)
		return M;
	// measured against the likeness at the places it was learnt from: less than ~60 % of it is something else
	M.conf = float(std::clamp(1.0 - 1.45 * (1.0 - f.score / R.expect), 0.0, 1.0));
	M.sharp = float(f.sharp);
	M.da = f.da, M.db = f.db;
	init.rot = f.rot;
	M.extra = packGroups(init);
	M.good = M.conf >= float(minCov) && M.sharp >= 0.2f;
	M.w = {};
	M.w[CUE_SHAPE] = 1.f;
	return M;
}

Match fitAt(const PointSource& src, const VecProfile& Pin, const VecFit& prevIn, const Vertex& c, const Vertex& dir, double gate, double minCov, double slab, double tol)
{
	if (Pin.ref)
		return fitRefAt(src, Pin, prevIn, c, dir, gate, minCov, slab);
	const VecProfile& P = Pin;
	VecFit prev = prevIn;
	const bool hand = P.hand != std::array<double, 3>{0, 0, 0};
	double ha = 0, hb = 0; // the drawn shape lies here when the hand-placed one is at the predicted place
	if (hand)
	{
		prev.rot -= P.hand[2];
		ha = -(std::cos(prev.rot) * P.hand[0] - std::sin(prev.rot) * P.hand[1]);
		hb = -(std::sin(prev.rot) * P.hand[0] + std::cos(prev.rot) * P.hand[1]);
	}
	Match M;
	const double half = P.extent() + gate + 0.08;
	// a sparse cloud: a thicker slice until the profile has enough points along it
	std::vector<edgecore::SectionPt> pts = edgecore::sectionPoints(src, c, dir, half, slab);
	double size = 0; // (two rails: what is of them, not the space between)
	for (size_t k = 0; k < P.segments(); ++k)
		if (!P.v[k].gap)
			size += std::hypot(P.v[(k + 1) % P.v.size()].x - P.v[k].x, P.v[(k + 1) % P.v.size()].y - P.v[k].y);
	const size_t want = size_t(std::max(40.0, 2.0 * (std::min(size, P.extent()) + 0.1) / 0.01));
	for (double s2 = 2 * slab; pts.size() < want && s2 <= 0.12 + 1e-9; s2 *= 2)
		pts = edgecore::sectionPoints(src, c, dir, half, s2);
	M.points = pts.size();
	if (pts.size() < 10)
	{
		M.noPoints = true;
		return M;
	}
	VecFit init = prev;
	init.da = ha, init.db = hb;
	VecFit f;
	if (P.cutGroup > 0 && size_t(P.cutGroup) <= P.groups.size() && size_t(P.cutGroup) <= init.gy.size())
	{
		// The top cut off lower (an end piece). Seen from one side, the body sunk or tilted a little fits its beginning
		// about as well as the lowered top does; but it stands on the same road: on an end piece only the height of the
		// top is measured (and the place across), the rest goes on as it was
		const size_t g = size_t(P.cutGroup - 1);
		const double was = init.gy[g], lowest = P.groups[g].dyMin;
		double full = 0;
		for (const auto& q : P.v)
			full = std::max(full, q.y);
		VecProfile Q = P;
		Q.groups[g].dyMin = Q.groups[g].dyMax = std::min(0.0, was);
		const VecFit same = edgecore::fitVecProfile(pts, Q, init, gate, gate, tol, gate > 0.08); // the top as it was
		Q.groups[g].dyMin = std::max(lowest, was - 0.2), Q.groups[g].dyMax = std::min(0.0, was + 0.2);
		for (size_t k = 0; k < Q.groups.size(); ++k)
			if (k != g)
			{
				Q.groups[k].dxMin = Q.groups[k].dxMax = init.gx[k];
				Q.groups[k].dyMin = Q.groups[k].dyMax = init.gy[k];
			}
		Q.tiltMin = Q.tiltMax = init.rot;
		const VecFit ramp = edgecore::fitVecProfile(pts, Q, init, std::min(gate, 0.05), 0.004, tol, false);
		// (low down only the slope at the foot is left: too little to measure the rest)
		const bool still = same.ok && std::fabs(same.db - init.db) < 0.012 && std::fabs(same.rot - init.rot) < 0.012 && full + was > 0.45;
		if (still && (!ramp.ok || std::fabs(ramp.gy[g] - was) < 0.02))
		{
			f = same;
			if (ramp.ok && (was < -0.012 || ramp.gy[g] < -0.012)) // a gentle slope
				f.gy[g] = std::clamp(ramp.gy[g] + ramp.db - same.db, lowest, 0.0);
		}
		else if (ramp.ok && (!same.ok || (ramp.coverage > same.coverage - 0.05 && (was < -0.03 || (ramp.gy[g] < -0.02 && ramp.cost < 1.1 * same.cost)))))
			f = ramp;
		else
			f = same;
		if (f.ok && f.gy[g] > -0.008)
			f.gy[g] = 0;
	}
	else
		f = edgecore::fitVecProfile(pts, P, init, gate, gate, tol, gate > 0.08);
	if (!f.ok)
		return M;
	M.conf = float(f.coverage);
	if (P.partial) // measured against what was seen at the clicks: less than ~60 % of it is something else
		M.conf = float(std::max(0.0, 1.0 - 1.45 * (1.0 - f.coverage)));
	M.sharp = float(profileSharpness(pts, P, f, tol));
	M.da = f.da, M.db = f.db;
	VecFit g = f;
	if (hand)
	{
		M.da += std::cos(f.rot) * P.hand[0] - std::sin(f.rot) * P.hand[1];
		M.db += std::sin(f.rot) * P.hand[0] + std::cos(f.rot) * P.hand[1];
		g.rot += P.hand[2];
	}
	M.extra = packGroups(g);
	M.good = M.conf >= float(minCov) && M.sharp >= 0.2f;
	M.w = {};
	M.w[CUE_SHAPE] = 1.f;
	return M;
}
//! every vertex of the profile at every station; the direction from the neighbours (smooth)
void buildSections(ProfileResult& R, const VecProfile& P)
{
	const size_t nG = P.groups.size();
	R.section.clear();
	R.length = 0;
	for (size_t k = 0; k < R.st.size(); ++k)
	{
		size_t k0 = k == 0 ? 0 : k - 1, k1 = std::min(R.st.size() - 1, k + 1);
		// neighbours a few centimetres away (an end found by halving) say little about the direction: up to
		// 0.4 m each way, as long as the line does not turn there
		{
			const Vertex u = unit(sub(R.st[k1].pos, R.st[k0].pos));
			auto on = [&](size_t i, size_t j) {
				const Vertex w = sub(R.st[j].pos, R.st[i].pos);
				return R.st[i].piece == R.st[j].piece && (norm(w) < 0.06 || norm(sub(R.st[k1].pos, R.st[k0].pos)) < 0.06 || dot(unit(w), u) > 0.9);
			};
			while (k0 > 0 && norm(sub(R.st[k].pos, R.st[k0].pos)) < 0.4 && on(k0 - 1, k0))
				--k0;
			while (k1 + 1 < R.st.size() && norm(sub(R.st[k].pos, R.st[k1].pos)) < 0.4 && on(k1, k1 + 1))
				++k1;
		}
		Vertex d = R.st.size() > 1 && R.st[k0].piece == R.st[k1].piece ? sub(R.st[k1].pos, R.st[k0].pos) : R.st[k].dir;
		if (norm(d) < 1e-6)
			d = R.st[k].dir;
		Vertex h, v;
		edgecore::sectionFrame(unit(d), h, v);
		VecFit shape = unpackGroups(R.st[k].extra, nG);
		shape.da = 0, shape.db = 0;
		const auto V = edgecore::vecApply(P, shape);
		std::vector<Vertex> sec;
		for (const auto& q : V)
			sec.push_back(add(R.st[k].pos, add(mul(h, q[0]), mul(v, q[1]))));
		R.section.push_back(sec);
		if (k)
			R.length += norm(sub(R.st[k].pos, R.st[k - 1].pos));
	}
	int maxPiece = 0;
	for (const Station& s : R.st)
		maxPiece = std::max(maxPiece, s.piece);
	R.pieces = maxPiece + 1;
}
} // namespace

namespace
{
//! where on the profile a click may have landed: its vertices and points every ~15 cm between them
//! (profile coordinates, with the shape of `f`), none closer than 6 cm to another one
std::vector<std::array<double, 2>> clickPoints(const VecProfile& P, VecFit f)
{
	f.da = f.db = 0;
	const auto V = edgecore::vecApply(P, f);
	std::vector<std::array<double, 2>> out;
	auto put = [&](double x, double y) {
		for (const auto& q : out)
			if (std::hypot(q[0] - x, q[1] - y) < 0.06)
				return;
		out.push_back({x, y});
	};
	for (size_t k = 0; k < V.size(); ++k)
	{
		const bool before = (k > 0 || P.closed) && !P.v[k ? k - 1 : V.size() - 1].gap, after = (k + 1 < V.size() || P.closed) && !P.v[k].gap;
		if (before || after) // (the axis of a track is no place to click on)
			put(V[k][0], V[k][1]);
	}
	for (size_t k = 0; k < P.segments(); ++k)
	{
		const auto &p = V[k], &q = V[(k + 1) % V.size()];
		const int n = P.v[k].gap ? 1 : std::max(1, int(std::ceil(std::hypot(q[0] - p[0], q[1] - p[1]) / 0.15)));
		for (int i = 1; i < n; ++i)
			put(p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n);
	}
	return out;
}

//! how far from a click on the profile its other points may be
double reachOf(const VecProfile& P)
{
	double x0 = 0, x1 = 0, y0 = 0, y1 = 0;
	for (const auto& q : P.v)
		x0 = std::min(x0, q.x), x1 = std::max(x1, q.x), y0 = std::min(y0, q.y), y1 = std::max(y1, q.y);
	double g = 0;
	for (const auto& q : P.groups)
		if (P.cutGroup <= 0 || &q != &P.groups[size_t(P.cutGroup - 1)]) // (only lower)
			g = std::max({g, std::fabs(q.dxMin), std::fabs(q.dxMax), std::fabs(q.dyMin), std::fabs(q.dyMax)});
	return std::max(x1 - x0, y1 - y0) + g;
}

bool symmetric(const VecProfile& P)
{
	if (!P.groups.empty())
		return false;
	for (const auto& q : P.v)
	{
		bool has = false;
		for (const auto& r : P.v)
			has = has || (std::fabs(q.x + r.x) < 1e-4 && std::fabs(q.y - r.y) < 1e-4);
		if (!has)
			return false;
	}
	return true;
}

//! of the parts of the profile (split at its gaps: the two rails) the one least seen
double leastPart(const std::vector<edgecore::SectionPt>& pts, const VecProfile& P, const VecFit& f, double tol)
{
	const auto s = edgecore::vecSegmentsSeen(pts, P, f, tol);
	double least = 1, seen = 0, len = 0;
	for (size_t k = 0; k <= P.segments(); ++k)
	{
		if (k == P.segments() || P.v[k].gap)
		{
			if (len > 0)
				least = std::min(least, seen / len);
			seen = len = 0;
			continue;
		}
		const auto &p = P.v[k], &q = P.v[(k + 1) % P.v.size()];
		const double L = std::hypot(q.x - p.x, q.y - p.y);
		seen += s[k] * L, len += L;
	}
	return least;
}

struct Placed
{
	bool ok = false;
	VecProfile P;
	VecFit fit;
	bool mirrored = false;
	double score = -1;
};
//! the profile put onto a section round a click: the click may be anywhere on the object, the profile
//! either way round; `search`: how far from the click the profile's origin is also looked for
Placed placeProfile(const std::vector<edgecore::SectionPt>& pts, const VecProfile& Pin, double search, bool allowMirror, double tol)
{
	Placed best;
	// the rough places are tried with a part of the points
	std::vector<edgecore::SectionPt> few;
	{
		const double reach = reachOf(Pin) + 0.2;
		for (const auto& q : pts)
			if (std::fabs(q.a) < reach && std::fabs(q.b) < reach)
				few.push_back(q);
		const size_t want = Pin.empty.empty() ? 700 : 3000; // (small shapes: few points on them anyway)
		if (few.size() > want)
		{
			std::vector<edgecore::SectionPt> t;
			for (double k = 0; k < double(few.size()); k += double(few.size()) / double(want))
				t.push_back(few[size_t(k)]);
			few.swap(t);
		}
	}
	const double minShare = !Pin.empty.empty() ? 0.5 : Pin.partial ? 0.28 : 0.3;
	const bool gaps = std::any_of(Pin.v.begin(), Pin.v.end(), [](const edgecore::VecVertex& q) { return q.gap; });
	for (int m = 0; m < (allowMirror && !symmetric(Pin) ? 2 : 1); ++m)
	{
		const VecProfile Q = m ? Pin.mirrored() : Pin;
		std::vector<VecFit> cand;
		cand.push_back(edgecore::fitVecProfile(pts, Q, VecFit{}, search, search, tol, search > 0.08));
		if (search > 0.08)
		{
			std::vector<VecFit> rough;
			for (const auto& c : clickPoints(Q, VecFit{}))
			{
				if (std::hypot(c[0], c[1]) < 0.15)
					continue; // the search round the origin covers it
				VecFit f0;
				f0.da = -c[0], f0.db = -c[1];
				const VecFit f = edgecore::fitVecProfile(few, Q, f0, 0.12, 0.12, tol, true);
				if (f.ok && f.coverage >= minShare)
					rough.push_back(f);
			}
			if (!Q.empty.empty())
			{
				// a small shape in the middle of rough ground (a rail; the click perhaps on its web or foot):
				// the best place in a wide window is easily a piece of the ground, so many narrow ones,
				// round every part of the profile
				std::vector<std::array<double, 2>> parts;
				for (const auto& c : clickPoints(Q, VecFit{}))
					if (std::none_of(parts.begin(), parts.end(), [&](const auto& q) { return std::hypot(q[0] - c[0], q[1] - c[1]) < 0.15; }))
						parts.push_back(c);
				for (const auto& c : parts)
					for (double da = -search + 0.06; da <= search; da += 0.12)
						for (double db = -0.06; db <= search; db += 0.12)
						{
							VecFit f0;
							f0.da = da - c[0], f0.db = db - c[1];
							const VecFit f = edgecore::fitVecProfile(few, Q, f0, 0.06, 0.06, tol, true);
							if (f.ok && f.coverage >= minShare)
								rough.push_back(f);
						}
			}
			std::sort(rough.begin(), rough.end(), [](const VecFit& a, const VecFit& b) { return a.coverage > b.coverage; });
			std::vector<VecFit> tried;
			for (size_t k = 0; k < rough.size() && tried.size() < 4; ++k)
			{
				const VecFit& r = rough[k];
				if (std::any_of(tried.begin(), tried.end(), [&](const VecFit& q) { return std::hypot(q.da - r.da, q.db - r.db) < 0.01 && std::fabs(q.rot - r.rot) < 0.01 && q.gx == r.gx && q.gy == r.gy; }))
					continue;
				tried.push_back(r);
				cand.push_back(edgecore::fitVecProfile(pts, Q, r, 0.03, 0.03, tol, false));
			}
		}
		for (const VecFit& f : cand)
		{
			if (!f.ok)
				continue;
			const double sh = profileSharpness(pts, Q, f, tol);
			double cov = f.coverage;
			if (gaps) // both rails have to be there, not one of them and some ballast
				cov = std::min(cov, 1.3 * leastPart(pts, Q, f, tol));
			// (a shape alike from both sides: the side seen is the one with the origin)
			const double score = cov * (0.3 + sh) + 0.01 * edgecore::vecSegmentsSeen(pts, Q, f, tol).front();
			if (cov >= minShare && sh >= 0.2 && score > best.score)
				best.score = score, best.fit = f, best.P = Q, best.mirrored = m == 1, best.ok = true;
		}
	}
	return best;
}

//! a profile normally seen only in part: what is not seen at the clicks is not asked for on the way
//! (`fits`: the sections at the clicks and the profile in them); false = too little of it is seen
bool learnSeen(VecProfile& P, const std::vector<std::pair<std::vector<edgecore::SectionPt>, VecFit>>& fits, double tol)
{
	P.unseen.clear();
	P.expect = 1;
	if (!P.partial)
		return true;
	const size_t n = P.segments();
	std::vector<double> share(n, 0.0);
	for (const auto& [pts, f] : fits)
	{
		const auto s = edgecore::vecSegmentsSeen(pts, P, f, tol);
		for (size_t k = 0; k < n; ++k)
			share[k] = std::max(share[k], s[k]);
	}
	P.unseen.assign(n, 0);
	double seenLen = 0, len = 0, asked = 0;
	for (size_t k = 0; k < n; ++k)
	{
		if (P.v[k].gap)
			continue;
		const auto &p = P.v[k], &q = P.v[(k + 1) % P.v.size()];
		const double L = std::hypot(q.x - p.x, q.y - p.y);
		len += L;
		if (share[k] < 0.5)
			P.unseen[k] = 1;
		else
			asked += L, seenLen += share[k] * L;
	}
	if (asked < 0.05 || seenLen < 0.38 * len)
		return false;
	P.expect = std::clamp(seenLen / asked, 0.5, 1.0);
	return true;
}
} // namespace

namespace
{
void refineCut(const PointSource& src, const VecProfile& P, std::vector<Station>& st, const Params& p, double slab, double tol);
}

ProfileResult traceProfile(const PointSource& src, const VecProfile& Pin, const Vertex& a, const Vertex& b, const Params& p, double tol, double placeSearch, bool allowMirror)
{
	ProfileResult R;
	if (Pin.v.size() < 2)
	{
		R.error = "profile has fewer than 2 vertices";
		return R;
	}
	const Vertex ab = sub(b, a);
	if (norm(ab) < 0.08)
	{
		R.error = "clicks too close";
		return R;
	}
	Vertex dir = unit(ab);
	const double slab = p.slab > 0 ? p.slab : 0.03;
	const size_t nG = Pin.groups.size();
	const bool anywhere = placeSearch > 0.08; // rough clicks: each of them anywhere on the object
	if (anywhere && std::fabs(dir[2]) > 0.15)
	{
		dir[2] = 0; // one click low on the object, the other one high
		if (norm(dir) < 0.3)
		{
			R.error = "clicks too close";
			return R;
		}
		dir = unit(dir);
	}
	// placement at b: as drawn or mirrored, whichever fits better
	VecProfile P = Pin;
	VecFit best;
	Vertex oa0 = a, ob = b; // the profile's origin at both clicks
	{
		const double half = std::max(Pin.extent(), anywhere ? reachOf(Pin) : 0.0) + placeSearch + 0.1;
		auto pts = edgecore::sectionPoints(src, b, dir, half, 0.06);
		if (pts.size() < 20)
		{
			R.error = "no points";
			return R;
		}
		// as high as drawn first; lowered (the clicks on an end piece) only when that does not fit
		VecProfile full = Pin;
		if (Pin.cutGroup > 0)
			full.groups[size_t(Pin.cutGroup - 1)].dyMin = 0;
		Placed B = placeProfile(pts, full, placeSearch, allowMirror, tol);
		if (Pin.cutGroup > 0 && (!B.ok || B.fit.coverage < 0.8))
		{
			const Placed L = placeProfile(pts, Pin, placeSearch, allowMirror, tol);
			if (L.ok && (!B.ok || L.score > 1.15 * B.score))
				B = L;
		}
		if (B.ok && Pin.cutGroup > 0)
			B.P.groups[size_t(Pin.cutGroup - 1)].dyMin = Pin.groups[size_t(Pin.cutGroup - 1)].dyMin;
		if (!B.ok || (!Pin.partial && B.fit.coverage < p.minConf))
		{
			R.placeCoverage = B.fit.coverage;
			R.error = "not found";
			return R;
		}
		P = B.P, best = B.fit, R.mirrored = B.mirrored;
		auto originOf = [&](const Vertex& c, const VecFit& f) {
			Vertex h, v;
			edgecore::sectionFrame(dir, h, v);
			return add(c, add(mul(h, f.da), mul(v, f.db)));
		};
		ob = originOf(b, best);
		oa0 = originOf(a, best);
		std::vector<std::pair<std::vector<edgecore::SectionPt>, VecFit>> at{{pts, best}};
		VecFit firstA;
		if (anywhere)
		{
			// the first click may be on another part of the object than the second one: placed there too, the
			// direction is then the one between the two origins
			auto pa = edgecore::sectionPoints(src, a, dir, half, 0.06);
			const Placed A = pa.size() >= 20 ? placeProfile(pa, P, placeSearch, false, tol) : Placed{};
			if (A.ok && A.fit.coverage >= 0.6 * best.coverage)
			{
				const Vertex qa = originOf(a, A.fit), d = sub(ob, qa);
				const Vertex dn = unit(d);
				if (norm(d) > 0.08 && dot(dn, dir) > std::cos(40.0 * kPi / 180.0) && std::fabs(dn[2]) < 0.25)
				{
					dir = dn, oa0 = qa;
					// both again in sections across the true direction
					auto again = [&](Vertex& o, VecFit f, std::vector<edgecore::SectionPt>& q) {
						f.da = f.db = 0;
						q = edgecore::sectionPoints(src, o, dir, half, std::max(slab, 0.03));
						const VecFit g = edgecore::fitVecProfile(q, P, f, 0.05, 0.05, tol, false);
						if (!g.ok)
							return f;
						o = originOf(o, g);
						return g;
					};
					const VecFit fa = again(oa0, A.fit, pa);
					best = again(ob, best, pts);
					// (the shift is in the origins now, the sections are round the old ones)
					at = {{pts, best}, {pa, fa}};
					firstA = fa;
				}
			}
		}
		R.placeCoverage = best.coverage;
		// what is seen here - then the fit again without the rest, which pulled it aside
		for (int k = 0; k < (Pin.partial ? 3 : 1); ++k)
		{
			if (!learnSeen(P, at, tol))
			{
				R.error = "not found";
				return R;
			}
			if (k == 2 || !Pin.partial)
				break;
			for (auto& [q, f] : at)
			{
				VecProfile whole = P;
				whole.expect = 1;
				const VecFit g = edgecore::fitVecProfile(q, whole, f, 0.03, 0.03, tol, false);
				if (g.ok)
					f = g;
			}
		}
		if (Pin.partial)
		{
			// (the origins: moved as the fits did)
			Vertex h, v;
			edgecore::sectionFrame(dir, h, v);
			const VecFit& nb = at[0].second;
			ob = add(ob, add(mul(h, nb.da - best.da), mul(v, nb.db - best.db)));
			const VecFit& na = at.back().second;
			if (at.size() == 2)
				oa0 = add(oa0, add(mul(h, na.da - firstA.da), mul(v, na.db - firstA.db)));
			else
				oa0 = add(oa0, add(mul(h, nb.da - best.da), mul(v, nb.db - best.db)));
			best = nb;
		}
	}
	const VecProfile Mp = P.mirrored();
	auto toForward = [](const VecFit& f) { return edgecore::vecFlip(f); };
	// the clicked stretch: stations from a to b
	std::vector<Station> mid;
	{
		Vertex h, v;
		edgecore::sectionFrame(dir, h, v);
		const double L = norm(sub(ob, oa0));
		const int n = std::max(2, int(std::ceil(L / std::min(p.stepMax, 0.25))) + 1);
		VecFit prev = best;
		for (int k = 0; k < n; ++k)
		{
			const Vertex c = add(oa0, mul(sub(ob, oa0), double(k) / (n - 1)));
			const Match M = fitAt(src, P, prev, c, dir, p.search, p.minConf, slab, tol);
			++R.probes;
			if (!M.good)
				continue;
			Station S;
			S.pos = add(c, add(mul(h, M.da), mul(v, M.db)));
			S.dir = dir;
			S.conf = M.conf;
			S.w = M.w;
			S.extra = M.extra;
			prev = unpackGroups(M.extra, nG);
			mid.push_back(S);
		}
	}
	if (mid.empty())
	{
		R.error = "not found";
		return R;
	}
	std::vector<Vertex> histF, histB;
	for (const Station& m : mid)
		histF.push_back(m.pos);
	histB.assign(histF.rbegin(), histF.rend());
	// forward
	VecFit prevF = unpackGroups(mid.back().extra, nG);
	Follow F = follow(
	    mid.back().pos, dir, p, 0, histF,
	    [&](const Vertex& c, const Vertex& d, double gate, double minCov) { return fitAt(src, P, prevF, c, d, gate, minCov, slab, tol); },
	    [&](const Match& M) { prevF = unpackGroups(M.extra, nG); });
	R.probes += F.probes;
	R.stopFront = F.stop;
	// back, seen from the other side (mirrored profile, mirrored group offsets)
	Follow B;
	if (p.both)
	{
		VecFit prevB = toForward(unpackGroups(mid.front().extra, nG));
		B = follow(
		    mid.front().pos, mul(dir, -1), p, 0, histB,
		    [&](const Vertex& c, const Vertex& d, double gate, double minCov) { return fitAt(src, Mp, prevB, c, d, gate, minCov, slab, tol); },
		    [&](const Match& M) { prevB = unpackGroups(M.extra, nG); });
		R.probes += B.probes;
		R.stopBack = B.stop;
		for (Station& s : B.st)
		{
			VecFit f = unpackGroups(s.extra, nG);
			f = toForward(f);
			s.extra = packGroups(f);
		}
	}
	else
		R.stopBack = "start";
	// stations in travel order (as for a line)
	int backPieces = 0;
	for (const Station& s : B.st)
		backPieces = std::max(backPieces, s.piece);
	bool gapBefore = false;
	for (auto it = B.st.rbegin(); it != B.st.rend(); ++it)
	{
		Station s = *it;
		const bool g = s.bridged;
		s.dir = mul(s.dir, -1);
		s.piece = backPieces - s.piece;
		s.bridged = gapBefore;
		gapBefore = g;
		R.st.push_back(s);
	}
	for (size_t k = 0; k < mid.size(); ++k)
	{
		Station s = mid[k];
		s.piece = backPieces;
		s.bridged = k == 0 && gapBefore;
		R.st.push_back(s);
	}
	for (Station s : F.st)
	{
		s.piece += backPieces;
		R.st.push_back(s);
	}
	refineCut(src, P, R.st, p, slab, tol);
	R.followed = P.followed();
	R.used = P;
	buildSections(R, P);
	int maxPiece = 0;
	for (const Station& s : R.st)
		maxPiece = std::max(maxPiece, s.piece);
	R.pieces = maxPiece + 1;
	R.ok = R.st.size() >= 2;
	if (!R.ok)
		R.error = "too short";
	return R;
}

namespace
{
//! more stations where the top starts or stops being lowered (an end piece): between two far ones the edge would run
//! straight past the corner
void refineCut(const PointSource& src, const VecProfile& P, std::vector<Station>& st, const Params& p, double slab, double tol)
{
	const size_t nG = P.groups.size();
	if (P.cutGroup <= 0 || size_t(P.cutGroup) > nG || P.ref)
		return;
	const size_t g = size_t(P.cutGroup - 1);
	// where the object ends the last section holds only a part of it: a top that drops there steeper than any end piece
	// is not one
	auto stub = [&](const Station& end, const Station& before) {
		const double drop = unpackGroups(before.extra, nG).gy[g] - unpackGroups(end.extra, nG).gy[g];
		return drop > 0.04 && drop > norm(sub(end.pos, before.pos)) && end.conf < before.conf - 0.1;
	};
	while (st.size() > 3 && !st.back().hand && stub(st.back(), st[st.size() - 2]))
		st.pop_back();
	while (st.size() > 3 && !st.front().hand && stub(st.front(), st[1]))
	{
		st.erase(st.begin());
		st.front().bridged = false;
	}
	for (int round = 0; round < 2; ++round)
	{
		std::vector<double> slope(st.size(), 0.0); // of the lowering, station k -> k + 1
		auto low = [&](size_t k) { return unpackGroups(st[k].extra, nG).gy[g]; };
		auto joined = [&](size_t k) { return !st[k + 1].bridged && st[k + 1].piece == st[k].piece; };
		for (size_t k = 0; k + 1 < st.size(); ++k)
			slope[k] = joined(k) ? (low(k + 1) - low(k)) / std::max(0.05, norm(sub(st[k + 1].pos, st[k].pos))) : 0;
		std::vector<Station> out;
		bool any = false;
		for (size_t k = 0; k < st.size(); ++k)
		{
			out.push_back(st[k]);
			if (k + 1 >= st.size() || !joined(k) || norm(sub(st[k + 1].pos, st[k].pos)) < 0.15)
				continue;
			const bool corner = (k > 0 && std::fabs(slope[k] - slope[k - 1]) > 0.03) || (k + 2 < st.size() && std::fabs(slope[k + 1] - slope[k]) > 0.03);
			if (!corner)
				continue;
			const Vertex c = mul(add(st[k].pos, st[k + 1].pos), 0.5), d = unit(add(st[k].dir, st[k + 1].dir));
			VecFit f = unpackGroups(st[k].extra, nG);
			const VecFit e = unpackGroups(st[k + 1].extra, nG);
			for (size_t i = 0; i < nG; ++i)
				f.gx[i] = 0.5 * (f.gx[i] + e.gx[i]), f.gy[i] = 0.5 * (f.gy[i] + e.gy[i]);
			f.rot = 0.5 * (f.rot + e.rot);
			const Match M = fitAt(src, P, f, c, d, 0.03, p.minConf, slab, tol);
			if (!M.good)
				continue;
			Vertex h, v;
			edgecore::sectionFrame(d, h, v);
			Station s = st[k];
			s.pos = add(c, add(mul(h, M.da), mul(v, M.db)));
			s.dir = d, s.conf = M.conf, s.sharp = M.sharp, s.extra = M.extra, s.w = M.w;
			s.bridged = s.manual = s.hand = s.doubt = s.reviewed = false;
			out.push_back(s);
			any = true;
		}
		st.swap(out);
		if (!any)
			break;
	}
}

//! what is followed from hand-placed profiles: the drawn shape where the points fit it well there (with the small
//! shift the user gave it), else the object as it looks round the placed profile
bool learnByHand(const PointSource& src, VecProfile& P, const std::vector<HandPlace>& places, double slab, double tol)
{
	P.ref.reset();
	P.hand = {0, 0, 0};
	P.unseen.clear();
	P.expect = 1;
	const double half = reachOf(P) + 0.3;
	// the drawn shape
	std::vector<std::pair<std::vector<edgecore::SectionPt>, VecFit>> at;
	std::array<double, 3> sum{0, 0, 0}, lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
	for (const HandPlace& h : places)
	{
		auto pts = edgecore::sectionPoints(src, h.pos, h.dir, half, std::max(slab, 0.03));
		if (pts.size() < 20)
			break;
		VecFit init = h.shape;
		init.da = init.db = 0;
		VecFit f = edgecore::fitVecProfile(pts, P, init, 0.012, 0.012, tol, false);
		if (f.ok && P.partial) // (only one side of it seen: how well that one fits)
		{
			VecProfile Q = P;
			if (!learnSeen(Q, {{pts, f}}, tol))
				break;
			f = edgecore::fitVecProfile(pts, Q, f, 0.005, 0.005, tol, false);
		}
		const double sh = f.ok ? profileSharpness(pts, P, f, tol) : 0;
		if (debugOn())
			fprintf(stderr, "  by hand: coverage %.2f rms %.4f sharp %.2f off %.4f %.4f rot %.4f\n", f.coverage, f.rms, sh, f.da, f.db, f.rot);
		// (hand = the placed profile seen from the fitted one)
		const double c = std::cos(f.rot), n = std::sin(f.rot);
		const std::array<double, 3> d = {-(c * f.da + n * f.db), -(-n * f.da + c * f.db), h.shape.rot - f.rot};
		if (!f.ok || f.coverage < 0.75 || sh < 0.35 || f.rms > 0.6 * tol || std::hypot(d[0], d[1]) > 0.008 || std::fabs(d[2]) > 0.026)
			break;
		for (size_t k = 0; k < 3; ++k)
			sum[k] += d[k], lo[k] = std::min(lo[k], d[k]), hi[k] = std::max(hi[k], d[k]);
		at.push_back({std::move(pts), f});
	}
	if (at.size() == places.size() && hi[0] - lo[0] < 0.006 && hi[1] - lo[1] < 0.006)
	{
		VecProfile Q = P;
		if (learnSeen(Q, at, tol))
		{
			P = Q;
			for (size_t k = 0; k < 3; ++k)
				P.hand[k] = sum[k] / double(places.size());
			if (std::hypot(P.hand[0], P.hand[1]) < 0.001 && std::fabs(P.hand[2]) < 0.003)
				P.hand = {0, 0, 0};
			return true;
		}
	}
	// what it looks like
	std::vector<std::vector<edgecore::SectionPt>> sec;
	std::vector<VecFit> fits;
	for (const HandPlace& h : places)
	{
		sec.push_back(edgecore::sectionPoints(src, h.pos, h.dir, half, 0.08));
		fits.push_back(h.shape);
	}
	auto R = edgecore::makeVecRef(P, sec, fits);
	if (!R)
		return false;
	// how alike the sections beside the places are
	std::vector<double> like;
	for (const HandPlace& h : places)
		for (double s : {-0.45, -0.3, -0.15, 0.15, 0.3, 0.45})
		{
			const auto pts = edgecore::sectionPoints(src, add(h.pos, mul(h.dir, s)), h.dir, half, 0.05);
			VecFit init = h.shape;
			init.da = init.db = 0;
			const edgecore::RefFit f = edgecore::fitVecRef(pts, *R, init, 0.02);
			if (f.ok)
				like.push_back(f.score);
		}
	double e = 0.6;
	if (like.size() >= 3)
	{
		std::sort(like.begin(), like.end());
		e = like[like.size() * 2 / 3];
	}
	auto R2 = std::make_shared<edgecore::VecRef>(*R);
	R2->expect = std::clamp(e, 0.35, 1.0);
	P.ref = R2;
	return true;
}

VecFit between(const VecFit& a, const VecFit& b, double t)
{
	VecFit f = a;
	for (size_t k = 0; k < f.gx.size() && k < b.gx.size(); ++k)
		f.gx[k] += t * (b.gx[k] - a.gx[k]), f.gy[k] += t * (b.gy[k] - a.gy[k]);
	f.rot += t * (b.rot - a.rot);
	return f;
}
} // namespace

ProfileResult traceProfileByHand(const PointSource& src, const VecProfile& Pin, const std::vector<HandPlace>& placesIn, const Params& p, double tol, double lenBack, double lenFront)
{
	ProfileResult R;
	VecProfile P = Pin;
	const size_t nG = P.groups.size();
	if (placesIn.empty() || P.v.size() < 2)
	{
		R.error = "no profile";
		return R;
	}
	std::vector<HandPlace> places = placesIn;
	for (HandPlace& h : places)
	{
		h.dir = unit(h.dir);
		h.shape.gx.resize(nG, 0.0), h.shape.gy.resize(nG, 0.0);
	}
	const double slab = p.slab > 0 ? p.slab : 0.03;
	if (!learnByHand(src, P, places, slab, tol))
	{
		R.error = "no points";
		return R;
	}
	R.placeCoverage = P.ref ? P.ref->expect : 1.0;
	const VecProfile Mp = P.mirrored();
	if (places.size() > 1) // the direction at the places, from one to the next (rough clicks gave it)
		for (size_t i = 0; i < places.size(); ++i)
		{
			const Vertex d = sub(places[std::min(i + 1, places.size() - 1)].pos, places[i ? i - 1 : 0].pos);
			if (norm(d) > 0.3 && norm(d) < 3 && dot(unit(d), places[i].dir) > 0.7)
				places[i].dir = unit(d);
		}
	else
	{
		// a single place: where the object is a little before and behind it
		HandPlace& H = places[0];
		Vertex dir = H.dir;
		for (double t : {0.25, 0.5, 1.0})
		{
			Vertex q[2];
			bool ok = true;
			for (int k = 0; k < 2 && ok; ++k)
			{
				const Vertex c = add(H.pos, mul(dir, k ? t : -t));
				const Match M = fitAt(src, P, H.shape, c, dir, 0.04 + 0.05 * t, p.minConf, slab, tol);
				ok = M.good;
				Vertex h, v;
				edgecore::sectionFrame(dir, h, v);
				q[k] = add(c, add(mul(h, M.da), mul(v, M.db)));
			}
			if (!ok)
				break;
			dir = unit(sub(q[1], q[0]));
		}
		if (dot(dir, H.dir) > 0.8)
			H.dir = dir;
	}
	auto stationOf = [&](const HandPlace& h) {
		Station s;
		s.pos = h.pos, s.dir = h.dir, s.conf = 1, s.sharp = 1;
		s.w[CUE_SHAPE] = 1.f;
		s.extra = packGroups(h.shape);
		s.manual = s.hand = true;
		return s;
	};
	auto run = [&](const HandPlace& from, bool fwd, double len, const std::vector<Vertex>& hist, int maxSt) {
		auto prev = std::make_shared<VecFit>(fwd ? from.shape : edgecore::vecFlip(from.shape));
		Params q = p;
		q.maxStations = maxSt;
		if (len >= 0)
			q.maxLength = std::min(q.maxLength, len);
		const VecProfile& Q = fwd ? P : Mp;
		Follow F = follow(
		    from.pos, fwd ? from.dir : mul(from.dir, -1), q, 0, hist, [&, prev](const Vertex& c, const Vertex& d, double gate, double minCov) { return fitAt(src, Q, *prev, c, d, gate, minCov, slab, tol); },
		    [&, prev](const Match& M) { *prev = unpackGroups(M.extra, nG); });
		R.probes += F.probes;
		if (!fwd)
			for (Station& s : F.st)
				s.extra = packGroups(edgecore::vecFlip(unpackGroups(s.extra, nG)));
		return F;
	};
	// between the places
	std::vector<Station> mid{stationOf(places[0])};
	for (size_t i = 0; i + 1 < places.size(); ++i)
	{
		const HandPlace &A = places[i], &B = places[i + 1];
		const double L = norm(sub(B.pos, A.pos));
		bool joined = false, gapAfter = false;
		// far apart: followed from the one to the other, if it arrives there
		if (L > 2.5)
			for (int way = 0; way < 2 && !joined; ++way)
			{
				const Follow F = run(way ? B : A, way == 0, 1.05 * L + 1, {}, -1);
				const Vertex goal = way ? A.pos : B.pos;
				size_t at = F.st.size();
				for (size_t k = 0; k + 1 < F.st.size() && at == F.st.size(); ++k)
				{
					const Vertex u = sub(F.st[k + 1].pos, F.st[k].pos), w = sub(goal, F.st[k].pos);
					const double t = dot(w, u) / std::max(1e-12, dot(u, u));
					if (t >= 0 && t <= 1 && norm(sub(w, mul(u, t))) < 0.05)
						at = k;
				}
				if (at == F.st.size())
					continue;
				std::vector<Station> add2(F.st.begin(), F.st.begin() + std::ptrdiff_t(at) + 1);
				while (!add2.empty() && norm(sub(add2.back().pos, goal)) < 0.08)
					add2.pop_back();
				if (way)
				{
					std::reverse(add2.begin(), add2.end());
					for (Station& s : add2)
					{
						s.dir = mul(s.dir, -1);
						std::swap(s.bridged, gapAfter);
					}
				}
				for (Station& s : add2)
					s.piece = 0, mid.push_back(s);
				joined = true;
			}
		if (!joined)
		{
			// step by step along a smooth curve through both; where the object is not seen the curve itself
			const int n = std::max(1, int(std::ceil(L / std::min(p.stepMax, 0.25))));
			const Vertex ta = mul(A.dir, L), tb = mul(B.dir, L);
			Vertex off{0, 0, 0}; // how far off the curve the object was at the last station
			for (int k = 1; k < n; ++k)
			{
				const double t = double(k) / n, t2 = t * t, t3 = t2 * t;
				Vertex c = add(add(mul(A.pos, 2 * t3 - 3 * t2 + 1), mul(ta, t3 - 2 * t2 + t)), add(mul(B.pos, -2 * t3 + 3 * t2), mul(tb, t3 - t2)));
				const Vertex d = unit(add(mul(A.dir, 1 - t), mul(B.dir, t)));
				const double fade = std::min(1.0, double(n - k) / 3.0);
				const Vertex guess = add(c, mul(off, fade));
				const VecFit f = between(A.shape, B.shape, t);
				const Match M = fitAt(src, P, f, guess, d, std::min(p.search, 0.05), p.minConf, slab, tol);
				++R.probes;
				Station s;
				s.dir = d;
				s.pos = guess;
				s.extra = packGroups(f);
				if (M.good)
				{
					Vertex h, v;
					edgecore::sectionFrame(d, h, v);
					s.pos = add(guess, add(mul(h, M.da), mul(v, M.db)));
					off = sub(s.pos, c);
					s.conf = M.conf, s.sharp = M.sharp, s.w = M.w, s.extra = M.extra;
				}
				else
					s.doubt = true, s.conf = 0;
				mid.push_back(s);
			}
		}
		mid.push_back(stationOf(B));
		mid.back().bridged = gapAfter;
	}
	std::vector<Vertex> histF, histB;
	for (const Station& s : mid)
		histF.push_back(s.pos);
	histB.assign(histF.rbegin(), histF.rend());
	const Follow F = run(places.back(), true, lenFront, histF, p.maxStations);
	R.stopFront = F.stop;
	Follow B;
	R.stopBack = "start";
	if (p.both)
	{
		B = run(places.front(), false, lenBack, histB, p.maxStations);
		R.stopBack = B.stop;
	}
	int backPieces = 0;
	for (const Station& s : B.st)
		backPieces = std::max(backPieces, s.piece);
	bool gapBefore = false;
	for (auto it = B.st.rbegin(); it != B.st.rend(); ++it)
	{
		Station s = *it;
		const bool g = s.bridged;
		s.dir = mul(s.dir, -1);
		s.piece = backPieces - s.piece;
		s.bridged = gapBefore;
		gapBefore = g;
		R.st.push_back(s);
	}
	for (size_t k = 0; k < mid.size(); ++k)
	{
		Station s = mid[k];
		s.piece = backPieces;
		s.bridged = s.bridged || (k == 0 && gapBefore);
		R.st.push_back(s);
	}
	for (Station s : F.st)
	{
		s.piece += backPieces;
		R.st.push_back(s);
	}
	refineCut(src, P, R.st, p, slab, tol);
	R.followed = P.followed();
	R.used = P;
	buildSections(R, P);
	R.ok = R.st.size() >= 2 || places.size() == 1; // (stepping: the one place, then the arrow)
	return R;
}

bool refitProfileByHand(const PointSource& src, ProfileResult& R, const std::vector<HandPlace>& at, const Params& p, double tol, std::string& why)
{
	if (R.st.empty() || at.empty())
	{
		why = "no profile";
		return false;
	}
	// how far along the line a point is
	std::vector<double> s(R.st.size(), 0.0);
	for (size_t k = 1; k < s.size(); ++k)
		s[k] = s[k - 1] + norm(sub(R.st[k].pos, R.st[k - 1].pos));
	std::vector<std::pair<double, HandPlace>> all;
	for (const HandPlace& h : at)
	{
		size_t n = 0;
		for (size_t k = 1; k < s.size(); ++k)
			if (norm(sub(R.st[k].pos, h.pos)) < norm(sub(R.st[n].pos, h.pos)))
				n = k;
		all.push_back({s[n] + dot(sub(h.pos, R.st[n].pos), unit(R.st[n].dir)), h});
	}
	const size_t nNew = all.size();
	for (size_t k = 0; k < s.size(); ++k)
		if (R.st[k].hand && std::all_of(all.begin(), all.begin() + std::ptrdiff_t(nNew), [&](const auto& a) { return std::fabs(s[k] - a.first) > 0.15; })) // (the same place set again replaces it)
			all.push_back({s[k], HandPlace{R.st[k].pos, R.st[k].dir, unpackGroups(R.st[k].extra, R.used.groups.size())}});
	std::sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
	std::vector<HandPlace> places;
	for (const auto& a : all)
		places.push_back(a.second);
	Params q = p;
	q.both = true;
	double lb = -1, lf = -1;
	if (q.maxStations >= 0) // stepping: as far as it was
		q.maxStations = -1, lb = std::max(0.0, all.front().first), lf = std::max(0.0, s.back() - all.back().first);
	ProfileResult N = traceProfileByHand(src, R.used, places, q, tol, lb, lf);
	if (!N.ok || N.st.size() < 2)
	{
		why = N.error.empty() ? "too short" : N.error;
		return false;
	}
	N.mirrored = R.mirrored;
	N.probes += R.probes;
	// the line went on beyond an obstacle by a click: again from the first place there where the object is found
	for (int front = 0; front < 2; ++front)
	{
		const Vertex end = front ? N.st.back().pos : N.st.front().pos, out = front ? N.st.back().dir : mul(N.st.front().dir, -1);
		int tries = 0;
		for (size_t i = 0; i < s.size() && tries < 6; ++i)
		{
			const Station& o = R.st[front ? i : s.size() - 1 - i];
			const double ahead = dot(sub(o.pos, end), out);
			if (ahead < 1.0 || o.bridged)
				continue;
			if (dot(sub(o.pos, end), sub(o.pos, end)) > 4 * ahead * ahead)
				continue; // (somewhere else)
			++tries;
			std::string w;
			const ProfileResult X = extendProfile(src, N, o.pos, front == 1, q, tol, w);
			if (X.ok)
			{
				N = X;
				break;
			}
		}
	}
	R = N;
	return true;
}

ProfileResult extendProfile(const PointSource& src, const ProfileResult& cur, const Vertex& click, bool atFront, const Params& p, double tol, std::string& why)
{
	ProfileResult R = cur;
	R.ok = false;
	if (cur.st.size() < 2)
	{
		why = "no profile";
		return R;
	}
	const VecProfile& P = cur.used;
	const size_t nG = P.groups.size();
	const Station& E = atFront ? cur.st.back() : cur.st.front();
	const Vertex endDir = atFront ? E.dir : mul(E.dir, -1);
	// seen from the end looking outwards: at the back the profile is mirrored
	const VecProfile Q = atFront ? P : P.mirrored();
	auto flip = [](const VecFit& f) { return edgecore::vecFlip(f); };
	VecFit prev = unpackGroups(E.extra, nG);
	if (!atFront)
		prev = flip(prev);
	const double slab = p.slab > 0 ? p.slab : 0.03;
	// the click may be on any part of the object: the origin is where the profile then fits best
	Match M;
	Vertex from = click, dir = unit(endDir);
	bool ahead = false;
	{
		Vertex h, v;
		edgecore::sectionFrame(unit(endDir), h, v);
		auto places = clickPoints(Q, prev);
		places.insert(places.begin(), {0.0, 0.0});
		for (size_t k = 0; k < places.size(); ++k)
		{
			const auto& c = places[k];
			if (k && std::hypot(c[0], c[1]) < 0.06)
				continue;
			const Vertex o = add(click, add(mul(h, -c[0]), mul(v, -c[1])));
			const Vertex d = sub(o, E.pos);
			Vertex dd = unit(endDir);
			if (norm(d) > 0.3)
			{
				double t0, g0, t1, g1;
				headingOf(dd, t0, g0);
				headingOf(unit(d), t1, g1);
				if (std::fabs(std::remainder(t1 - t0, 2 * kPi)) > 75.0 * kPi / 180.0 || (k && std::fabs(g1 - g0) > 0.2))
					continue;
				dd = unit(d);
			}
			ahead = true;
			const Match X = fitAt(src, Q, prev, o, dd, std::max(0.05, 2 * p.search), p.minConf, slab, tol);
			if (k == 0 || (X.good && (!M.good || X.conf * X.sharp > 1.1 * M.conf * M.sharp)))
				M = X, from = o, dir = dd;
		}
	}
	if (!ahead)
	{
		why = "the click is not ahead of the end";
		return R;
	}
	if (!M.good)
	{
		why = M.noPoints ? "no points at the click" : "the profile does not fit at the click";
		return R;
	}
	Vertex h, v;
	edgecore::sectionFrame(dir, h, v);
	const Vertex snapped = add(from, add(mul(h, M.da), mul(v, M.db)));
	std::vector<Vertex> hist;
	if (atFront)
		for (const Station& s : cur.st)
			hist.push_back(s.pos);
	else
		for (auto it = cur.st.rbegin(); it != cur.st.rend(); ++it)
			hist.push_back(it->pos);
	prev = unpackGroups(M.extra, nG);
	Follow F = follow(
	    snapped, dir, p, 0, hist,
	    [&](const Vertex& c, const Vertex& dd, double gate, double minCov) { return fitAt(src, Q, prev, c, dd, gate, minCov, slab, tol); },
	    [&](const Match& X) { prev = unpackGroups(X.extra, nG); });
	// back from the click towards the old end (no jumps): the object from where it starts again
	std::vector<Station> add2;
	{
		const VecProfile Qb = Q.mirrored();
		VecFit pb = flip(unpackGroups(M.extra, nG));
		Params q = p;
		q.maxGap = 0;
		q.maxLength = std::max(0.0, norm(sub(snapped, E.pos)) - 2 * p.stepMin);
		if (q.maxLength > p.stepMin)
		{
			Follow Bk = follow(
			    snapped, mul(dir, -1), q, 0, {},
			    [&](const Vertex& c, const Vertex& dd, double gate, double minCov) { return fitAt(src, Qb, pb, c, dd, gate, minCov, slab, tol); },
			    [&](const Match& X) { pb = unpackGroups(X.extra, nG); });
			R.probes += Bk.probes;
			for (auto it = Bk.st.rbegin(); it != Bk.st.rend(); ++it)
			{
				Station s = *it;
				s.dir = mul(s.dir, -1);
				s.extra = packGroups(flip(unpackGroups(s.extra, nG)));
				s.piece = 0;
				s.bridged = add2.empty();
				add2.push_back(s);
			}
		}
	}
	Station s0;
	s0.pos = snapped;
	s0.dir = dir;
	s0.conf = M.conf;
	s0.w = M.w;
	s0.extra = M.extra;
	s0.bridged = add2.empty(); // the stretch from the old end to the first new station was not measured
	add2.push_back(s0);
	for (const Station& s : F.st)
		add2.push_back(s);
	int lastPiece = 0;
	for (const Station& s : cur.st)
		lastPiece = std::max(lastPiece, s.piece);
	if (atFront)
	{
		for (Station s : add2)
		{
			s.piece += lastPiece;
			R.st.push_back(s);
		}
		R.stopFront = F.stop;
	}
	else
	{
		// new stations go before the old ones; old pieces move up by the new ones
		int newPieces = 0;
		for (const Station& s : add2)
			newPieces = std::max(newPieces, s.piece);
		std::vector<Station> st;
		bool gapBefore = false;
		for (auto it = add2.rbegin(); it != add2.rend(); ++it)
		{
			Station s = *it;
			const bool g = s.bridged;
			s.dir = mul(s.dir, -1);
			s.piece = newPieces - s.piece;
			s.bridged = gapBefore;
			gapBefore = g;
			VecFit f = flip(unpackGroups(s.extra, nG));
			s.extra = packGroups(f);
			st.push_back(s);
		}
		for (size_t k = 0; k < cur.st.size(); ++k)
		{
			Station s = cur.st[k];
			s.piece += newPieces;
			if (k == 0)
				s.bridged = gapBefore; // the unmeasured stretch from the click back to the old end
			st.push_back(s);
		}
		R.st = st;
		R.stopBack = F.stop;
	}
	R.probes += F.probes;
	buildSections(R, P);
	R.ok = true;
	return R;
}


// ------------------------------------------------------------------------------------- profile: editing

namespace
{
VecFit flipFit(const VecFit& f)
{
	return edgecore::vecFlip(f);
}

SideMaker profileSides(const PointSource& src, const VecProfile& P, double tol)
{
	return [&src, P, tol](bool fwd, const Params& q, Side& S, std::string&) {
		const size_t nG = P.groups.size();
		auto Q = std::make_shared<VecProfile>(fwd ? P : P.mirrored());
		auto prev = std::make_shared<VecFit>(unpackGroups({}, nG));
		const double slab = q.slab > 0 ? q.slab : 0.03;
		S.probe = [&src, Q, prev, slab, tol](const Vertex& c, const Vertex& d, double gate, double minCov) {
			return fitAt(src, *Q, *prev, c, d, gate, minCov, slab, tol);
		};
		S.onAccept = [prev, nG](const Match& M) { *prev = unpackGroups(M.extra, nG); };
		S.start = [prev, nG, fwd](const Station& s) {
			VecFit f = unpackGroups(s.extra, nG);
			*prev = fwd ? f : flipFit(f);
		};
		S.store = [nG, fwd](Station& s) {
			if (!fwd)
				s.extra = packGroups(flipFit(unpackGroups(s.extra, nG)));
		};
		return true;
	};
}
} // namespace

void rebuildProfile(ProfileResult& R)
{
	renumber(R.st);
	buildSections(R, R.used);
	R.ok = R.st.size() >= 2;
}

bool advanceProfile(const PointSource& src, ProfileResult& R, bool atFront, const Params& p, double tol, std::string& why)
{
	const bool ok = advanceG(profileSides(src, R.used, tol), R.st, atFront, p, why);
	rebuildProfile(R);
	if (ok)
		(atFront ? R.stopFront : R.stopBack) = why;
	return ok;
}

bool correctProfileAt(const PointSource& src, ProfileResult& R, const Vertex& click, bool towardFront, const Params& p, double tol, std::string& why)
{
	const bool ok = correctAtG(profileSides(src, R.used, tol), R.st, click, towardFront, p, why);
	rebuildProfile(R);
	return ok;
}

std::vector<CornerOption> profileCornerOptions(const PointSource& src, const ProfileResult& R, bool atFront, const Params& p, double tol)
{
	return cornerOptionsG(profileSides(src, R.used, tol), R.st, atFront, p);
}

bool takeProfileCorner(const PointSource& src, ProfileResult& R, bool atFront, const CornerOption& o, const Params& p, double tol, std::string& why)
{
	const bool ok = takeCornerG(profileSides(src, R.used, tol), R.st, atFront, o, p, why);
	rebuildProfile(R);
	if (ok)
		(atFront ? R.stopFront : R.stopBack) = why;
	return ok;
}

bool addProfileStation(const PointSource& src, ProfileResult& R, const Vertex& click, bool atFront, const Params& p, double tol, std::string& why)
{
	if (R.st.empty())
	{
		why = "no profile";
		return false;
	}
	const Station E = atFront ? R.st.back() : R.st.front();
	Vertex dir = atFront ? E.dir : mul(E.dir, -1);
	Vertex d = sub(click, E.pos);
	d[2] = 0;
	if (norm(d) > 0.05)
		dir = unit(d);
	Side S;
	profileSides(src, R.used, tol)(atFront, p, S, why);
	S.start(E);
	const Match M = S.probe(click, dir, 0.10, p.minConf);
	if (!M.good)
	{
		why = M.noPoints ? "no points at the click" : "the profile does not fit at the click";
		return false;
	}
	Vertex h, v;
	edgecore::sectionFrame(dir, h, v);
	Station s;
	s.pos = add(click, add(mul(h, M.da), mul(v, M.db)));
	s.dir = atFront ? dir : mul(dir, -1);
	s.conf = M.conf, s.sharp = M.sharp, s.w = M.w;
	s.extra = M.extra;
	S.store(s);
	s.manual = true;
	s.piece = E.piece;
	if (atFront)
		R.st.push_back(s);
	else
		R.st.insert(R.st.begin(), s);
	rebuildProfile(R);
	return true;
}

// ------------------------------------------------------------------------------------- profile from a section

namespace
{
struct Grid
{
	double x0 = 0, y0 = 0, cell = 0.01;
	int nx = 0, ny = 0;
	std::vector<int> cnt;
	std::vector<double> sx, sy;
	std::vector<char> occ;
	std::vector<double> cost;
	int at(double x, double y) const
	{
		const int ix = int(std::floor((x - x0) / cell)), iy = int(std::floor((y - y0) / cell));
		return ix < 0 || iy < 0 || ix >= nx || iy >= ny ? -1 : iy * nx + ix;
	}
	std::array<double, 2> centre(int i) const
	{
		const int ix = i % nx, iy = i / nx;
		if (cnt[size_t(i)] > 0)
			return {sx[size_t(i)] / cnt[size_t(i)], sy[size_t(i)] / cnt[size_t(i)]};
		return {x0 + (ix + 0.5) * cell, y0 + (iy + 0.5) * cell};
	}
};
struct Paths
{
	std::vector<double> d;   //!< weighted
	std::vector<double> len; //!< metres along the best path
	std::vector<int> par;
};
Paths dijkstra(const Grid& G, int src)
{
	Paths P;
	const size_t n = G.cnt.size();
	P.d.assign(n, 1e300), P.len.assign(n, 1e300), P.par.assign(n, -1);
	using Q = std::pair<double, int>;
	std::priority_queue<Q, std::vector<Q>, std::greater<Q>> pq;
	P.d[size_t(src)] = 0, P.len[size_t(src)] = 0;
	pq.push({0, src});
	while (!pq.empty())
	{
		auto [dd, i] = pq.top();
		pq.pop();
		if (dd > P.d[size_t(i)])
			continue;
		const int ix = i % G.nx, iy = i / G.nx;
		for (int oy = -1; oy <= 1; ++oy)
			for (int ox = -1; ox <= 1; ++ox)
			{
				if (!ox && !oy)
					continue;
				const int jx = ix + ox, jy = iy + oy;
				if (jx < 0 || jy < 0 || jx >= G.nx || jy >= G.ny)
					continue;
				const int j = jy * G.nx + jx;
				if (!G.occ[size_t(j)])
					continue;
				const double step = (ox && oy ? std::sqrt(2.0) : 1.0) * G.cell;
				const double nd = dd + step * 0.5 * (G.cost[size_t(i)] + G.cost[size_t(j)]);
				if (nd < P.d[size_t(j)])
				{
					P.d[size_t(j)] = nd;
					P.len[size_t(j)] = P.len[size_t(i)] + step;
					P.par[size_t(j)] = i;
					pq.push({nd, j});
				}
			}
	}
	return P;
}
//! cells from the source of `P` to `to` (both included)
std::vector<int> pathTo(const Paths& P, int to)
{
	std::vector<int> r;
	for (int i = to; i >= 0; i = P.par[size_t(i)])
		r.push_back(i);
	std::reverse(r.begin(), r.end());
	return r;
}
using P2 = std::array<double, 2>;
double segDist(const P2& p, const P2& a, const P2& b)
{
	const double dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy;
	const double t = L2 > 1e-18 ? std::clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2, 0.0, 1.0) : 0.0;
	return std::hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
}
void dp(const std::vector<P2>& L, size_t i, size_t j, double tol, std::vector<char>& keep)
{
	if (j <= i + 1)
		return;
	double best = -1;
	size_t k = i;
	for (size_t m = i + 1; m < j; ++m)
	{
		const double d = segDist(L[m], L[i], L[j]);
		if (d > best)
			best = d, k = m;
	}
	if (best > tol)
	{
		keep[k] = 1;
		dp(L, i, k, tol, keep);
		dp(L, k, j, tol, keep);
	}
}
} // namespace

bool profileFromSection(const std::vector<edgecore::SectionPt>& pts, const std::vector<std::array<double, 2>>& picks, edgecore::VecProfile& out,
                        std::array<double, 2>& origin, std::string& why, double margin, double tol)
{
	if (picks.size() < 2)
	{
		why = "fewer than 2 points";
		return false;
	}
	double px0 = 1e300, px1 = -1e300, py0 = 1e300, py1 = -1e300;
	for (const auto& q : picks)
		px0 = std::min(px0, q[0]), px1 = std::max(px1, q[0]), py0 = std::min(py0, q[1]), py1 = std::max(py1, q[1]);
	for (int r = 1; r <= 3; ++r)
	{
		Grid G;
		G.cell = 0.01;
		G.x0 = px0 - margin - 0.05, G.y0 = py0 - margin - 0.3;
		G.nx = int(std::ceil((px1 + margin + 0.05 - G.x0) / G.cell));
		G.ny = int(std::ceil((py1 + margin + 0.3 - G.y0) / G.cell));
		const size_t n = size_t(G.nx) * size_t(G.ny);
		G.cnt.assign(n, 0), G.sx.assign(n, 0), G.sy.assign(n, 0);
		for (const auto& q : pts)
		{
			const int i = G.at(q.a, q.b);
			if (i < 0)
				continue;
			++G.cnt[size_t(i)], G.sx[size_t(i)] += q.a, G.sy[size_t(i)] += q.b;
		}
		// connectivity of a sparse or thin outline: dilated by r cells; the dense middle is cheaper
		G.occ.assign(n, 0);
		G.cost.assign(n, 1e9);
		for (int iy = 0; iy < G.ny; ++iy)
			for (int ix = 0; ix < G.nx; ++ix)
			{
				int dens = 0;
				bool nearPt = false;
				for (int oy = -r; oy <= r; ++oy)
					for (int ox = -r; ox <= r; ++ox)
					{
						const int jx = ix + ox, jy = iy + oy;
						if (jx < 0 || jy < 0 || jx >= G.nx || jy >= G.ny)
							continue;
						const int c = G.cnt[size_t(jy * G.nx + jx)];
						if (c > 0)
							nearPt = true;
						if (std::abs(ox) <= 1 && std::abs(oy) <= 1)
							dens += c;
					}
				const size_t i = size_t(iy * G.nx + ix);
				G.occ[i] = nearPt;
				G.cost[i] = 1.0 + 4.0 / (1.0 + dens) + (G.cnt[i] ? 0.0 : 2.0);
			}
		// the picks on the outline
		std::vector<int> pc;
		bool off = false;
		for (const auto& q : picks)
		{
			int best = -1;
			double bd = 1e300;
			const int c0 = G.at(q[0], q[1]);
			if (c0 < 0)
			{
				off = true;
				break;
			}
			const int R2 = 4;
			for (int oy = -R2; oy <= R2; ++oy)
				for (int ox = -R2; ox <= R2; ++ox)
				{
					const int jx = c0 % G.nx + ox, jy = c0 / G.nx + oy;
					if (jx < 0 || jy < 0 || jx >= G.nx || jy >= G.ny)
						continue;
					const int j = jy * G.nx + jx;
					if (!G.cnt[size_t(j)])
						continue;
					const auto c = G.centre(j);
					const double d = std::hypot(c[0] - q[0], c[1] - q[1]);
					if (d < bd)
						bd = d, best = j;
				}
			if (best < 0)
			{
				off = true;
				break;
			}
			pc.push_back(best);
		}
		if (off)
		{
			why = "a point is off the section";
			return false;
		}
		// order along the outline: from the pick farthest (along the outline) from the leftmost one
		size_t left = 0;
		for (size_t k = 1; k < picks.size(); ++k)
			if (picks[k][0] < picks[left][0])
				left = k;
		const Paths fromLeft = dijkstra(G, pc[left]);
		bool connected = true;
		for (int c : pc)
			connected = connected && fromLeft.d[size_t(c)] < 1e299;
		if (!connected)
			continue; // a wider dilation
		size_t end0 = left;
		for (size_t k = 0; k < pc.size(); ++k)
			if (fromLeft.len[size_t(pc[k])] > fromLeft.len[size_t(pc[end0])])
				end0 = k;
		std::vector<Paths> from(picks.size());
		from[end0] = dijkstra(G, pc[end0]);
		std::vector<size_t> order(picks.size());
		for (size_t k = 0; k < order.size(); ++k)
			order[k] = k;
		std::sort(order.begin(), order.end(), [&](size_t i, size_t j) { return from[end0].len[size_t(pc[i])] < from[end0].len[size_t(pc[j])]; });
		for (size_t k : order)
			if (from[k].d.empty())
				from[k] = dijkstra(G, pc[k]);
		// the outline as cells, with the fixed vertices (picks) marked
		std::vector<P2> L;
		std::vector<char> fixed;
		auto addCells = [&](const std::vector<int>& cells, bool skipFirst, bool skipLast) {
			for (size_t m = skipFirst ? 1 : 0; m + (skipLast ? 1 : 0) < cells.size(); ++m)
				L.push_back(G.centre(cells[m])), fixed.push_back(0);
		};
		auto extension = [&](size_t endPick, size_t nextPick) {
			// beyond an end pick, `margin` along the outline, away from the neighbouring pick
			const Paths& A = from[endPick];
			const Paths& B = from[nextPick];
			const double dAB = B.len[size_t(pc[endPick])];
			int bestC = -1;
			double bestB = -1;
			for (size_t c = 0; c < A.len.size(); ++c)
				if (A.len[c] >= margin - 1e-9 && A.len[c] <= margin + 2 * G.cell && G.cnt[c] && B.len[c] > dAB + 0.5 * margin && B.len[c] > bestB)
					bestB = B.len[c], bestC = int(c);
			return bestC < 0 ? std::vector<int>{} : pathTo(A, bestC);
		};
		{
			std::vector<int> e = extension(order.front(), order[1]);
			std::reverse(e.begin(), e.end()); // outer end -> the first pick
			addCells(e, false, true);
		}
		for (size_t k = 0; k < order.size(); ++k)
		{
			L.push_back(picks[order[k]]), fixed.push_back(1);
			if (k + 1 < order.size())
				addCells(pathTo(from[order[k]], pc[order[k + 1]]), true, true);
		}
		addCells(extension(order.back(), order[order.size() - 2]), true, false);
		// simplified between the fixed vertices (and the outer ends)
		std::vector<char> keep(L.size(), 0);
		keep.front() = keep.back() = 1;
		for (size_t m = 0; m < L.size(); ++m)
			if (fixed[m])
				keep[m] = 1;
		for (size_t i = 0, j = 1; j < L.size(); ++j)
			if (keep[j])
			{
				dp(L, i, j, tol, keep);
				i = j;
			}
		std::vector<P2> V;
		std::vector<char> F;
		for (size_t m = 0; m < L.size(); ++m)
			if (keep[m])
				V.push_back(L[m]), F.push_back(fixed[m]);
		// a profile needs a shape: flat ground fits anywhere across
		double dev = 0;
		for (const auto& q : V)
			dev = std::max(dev, segDist(q, V.front(), V.back()));
		if (dev < 0.02)
		{
			why = "flat";
			return false;
		}
		origin = picks[order.front()];
		out = edgecore::VecProfile();
		out.cutEnds = true; // (the margins beyond the outer picks: the surface goes on there)
		out.name = "z rezu";
		for (size_t m = 0; m < V.size(); ++m)
		{
			edgecore::VecVertex vv;
			vv.x = V[m][0] - origin[0];
			vv.y = V[m][1] - origin[1];
			vv.follow = F[m] != 0;
			out.v.push_back(vv);
		}
		return true;
	}
	why = "the points are not connected in the section";
	return false;
}

// ======================================================================================= overhead wires

namespace
{
using P2w = std::array<double, 2>;

//! the cluster of a conductor in a section: mean shift (radius r) from a start
bool meanShift(const std::vector<P2w>& q, double r, double& x, double& y, size_t& n)
{
	for (int it = 0; it < 15; ++it)
	{
		double sx = 0, sy = 0;
		n = 0;
		for (const auto& p : q)
			if (std::hypot(p[0] - x, p[1] - y) <= r)
				sx += p[0], sy += p[1], ++n;
		if (n < 2)
			return false;
		const double nx = sx / double(n), ny = sy / double(n);
		const double mv = std::hypot(nx - x, ny - y);
		x = nx, y = ny;
		if (mv < 0.0005)
			break;
	}
	return true;
}

struct WireMode
{
	double x = 0, y = 0;
	size_t core = 0, ann = 0;
	float conf = 0;
};

//! compact clusters (conductors) among section points within `gate` of (0, 0)
std::vector<WireMode> wireModes(const std::vector<P2w>& q, const WireTpl& T, double gate, size_t maxStarts = 16)
{
	const double r = T.radius;
	std::vector<P2w> starts{{0, 0}};
	{
		// dense cells as further starts
		const double c = 2 * r;
		std::vector<std::pair<int, P2w>> cells;
		std::vector<std::pair<long long, int>> key;
		for (const auto& p : q)
			key.push_back({(long long)(std::floor(p[0] / c)) * 100003LL + (long long)(std::floor(p[1] / c)), 0});
		std::sort(key.begin(), key.end());
		for (size_t i = 0; i < key.size();)
		{
			size_t j = i;
			while (j < key.size() && key[j].first == key[i].first)
				++j;
			const long long k = key[i].first;
			long long ix = k / 100003LL, iy = k % 100003LL;
			if (iy < 0)
				iy += 100003LL, --ix;
			if (iy > 50000)
				iy -= 100003LL, ++ix;
			cells.push_back({int(j - i), {(double(ix) + 0.5) * c, (double(iy) + 0.5) * c}});
			i = j;
		}
		std::sort(cells.begin(), cells.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
		for (size_t i = 0; i < cells.size() && starts.size() < maxStarts; ++i)
			if (cells[i].first >= 2 && std::hypot(cells[i].second[0], cells[i].second[1]) <= gate + r)
				starts.push_back(cells[i].second);
	}
	std::vector<WireMode> modes;
	for (const auto& s0 : starts)
	{
		double x = s0[0], y = s0[1];
		size_t n = 0;
		if (!meanShift(q, r, x, y, n))
			continue;
		bool dup = false;
		for (const auto& m : modes)
			if (std::hypot(m.x - x, m.y - y) < r)
				dup = true;
		if (dup)
			continue;
		WireMode m;
		m.x = x, m.y = y;
		for (const auto& p : q)
		{
			const double d = std::hypot(p[0] - x, p[1] - y);
			if (d <= r)
				++m.core;
			else if (d <= 4 * r)
				++m.ann;
		}
		const double fill = std::min(1.0, double(m.core) / std::max(2.0, 0.5 * T.expect));
		const double iso = double(m.core) / (double(m.core) + 0.5 * double(m.ann));
		m.conf = float(fill * iso);
		modes.push_back(m);
	}
	return modes;
}

std::vector<P2w> wireSection(const PointSource& src, const WireTpl& T, const Vertex& c, const Vertex& dir, double win, Vertex& h, Vertex& v, double winV = -1)
{
	if (winV < 0)
		winV = win;
	edgecore::sectionFrame(dir, h, v);
	const Vertex t = unit(dir);
	std::vector<edgecore::TracePt> pts;
	src.query(c, std::sqrt(T.slab * T.slab + win * win + winV * winV), pts);
	std::vector<P2w> q;
	q.reserve(pts.size());
	for (const edgecore::TracePt& p : pts)
	{
		const Vertex d = {p.x - c[0], p.y - c[1], p.z - c[2]};
		if (std::fabs(dot(d, t)) > T.slab)
			continue;
		const double x = dot(d, h), y = dot(d, v);
		if (std::fabs(x) <= win && std::fabs(y) <= winV)
			q.push_back({x, y});
	}
	return q;
}

Match wireAt(const PointSource& src, const WireTpl& T, const Vertex& c, const Vertex& dir, double gate, double minConf, double vSlack = 0)
{
	Match M;
	Vertex h, v;
	const std::vector<P2w> q = wireSection(src, T, c, dir, gate + 4 * T.radius, h, v, gate + 4 * T.radius + vSlack);
	M.points = q.size();
	if (q.size() < 3)
	{
		M.noPoints = true;
		return M;
	}
	const auto modes = wireModes(q, T, gate + vSlack);
	// the nearest good one (a conductor beside it is taken only when clearly better)
	int best = -1, second = -1;
	double bs = -1, ss = -1;
	for (size_t i = 0; i < modes.size(); ++i)
	{
		// the height may change more than the side (a support's kink): reachable within the slack, but the
		// nearer conductor still preferred (a registration arm, a cantilever just above the contact wire)
		const double d = std::hypot(modes[i].x, std::max(0.0, std::fabs(modes[i].y) - vSlack));
		if (d > gate + T.radius)
			continue;
		const double dp = std::hypot(modes[i].x, modes[i].y * gate / (gate + vSlack));
		const double sc = modes[i].conf * std::exp(-0.5 * (dp / std::max(gate, 1e-3)) * (dp / std::max(gate, 1e-3)));
		if (sc > bs)
			ss = bs, second = best, bs = sc, best = int(i);
		else if (sc > ss)
			ss = sc, second = int(i);
	}
	if (best < 0)
		return M;
	const WireMode& B = modes[size_t(best)];
	M.da = B.x, M.db = B.y;
	M.conf = B.conf;
	M.sharp = second >= 0 ? float(std::clamp(1.0 - ss / std::max(bs, 1e-9), 0.0, 1.0)) : 1.0f;
	// a second conductor right beside it (< 25 cm) and nearly as good: ambiguous
	if (second >= 0 && std::hypot(modes[size_t(second)].x - B.x, modes[size_t(second)].y - B.y) > 0.25)
		M.sharp = std::max(M.sharp, 0.5f);
	// another conductor within 45 cm (a crossing, an overlap, a wire splitting off to its anchor): a wider
	// section of its own
	int other = -1;
	std::vector<WireMode> wide;
	if (T.forks)
	{
		Vertex h2, v2w;
		const std::vector<P2w> q2 = wireSection(src, T, c, dir, 0.6, h2, v2w, 0.6);
		if (q2.size() >= 6)
			wide = wireModes(q2, T, 0.6, 24);
		for (size_t i = 0; i < wide.size(); ++i)
		{
			if (wide[i].conf < 0.55f || wide[i].core < 3)
				continue;
			const double d = std::hypot(wide[i].x - B.x, wide[i].y - B.y);
			if (d >= std::max(0.06, 2.5 * T.radius) && d <= 0.6 && (other < 0 || d < std::hypot(wide[size_t(other)].x - B.x, wide[size_t(other)].y - B.y)))
				other = int(i);
		}
	}
	if (T.mid && other >= 0)
	{
		// through the middle of the two
		M.da = 0.5 * (B.x + wide[size_t(other)].x);
		M.db = 0.5 * (B.y + wide[size_t(other)].y);
		M.conf = std::min(B.conf, wide[size_t(other)].conf);
	}
	M.w[0] = 1;
	M.good = M.conf >= minConf && B.core >= 3;
	M.extra = {double(B.core), other >= 0 ? 1.0 : 0.0};
	if (other >= 0 && T.forks && !T.forkMuted && !T.mid && T.otherRun >= 2)
	{
		M.stop = true;
		M.stopWhy = "fork";
	}
	return M;
}

SideMaker wireSides(const PointSource& src, WireTpl& T)
{
	return [&src, &T](bool, const Params& q, Side& S, std::string&) {
		auto W = std::make_shared<WireTpl>(T);
		const double vs = q.vSlack;
		S.probe = [&src, W, vs](const Vertex& c, const Vertex& d, double gate, double minConf) { return wireAt(src, *W, c, d, gate, minConf, vs); };
		S.onAccept = [W](const Match& M) {
			if (!M.extra.empty())
				W->expect = std::max(3.0, 0.9 * W->expect + 0.1 * M.extra[0]);
			const bool other = M.extra.size() > 1 && M.extra[1] > 0.5;
			if (other)
				++W->otherRun, W->aloneRun = 0;
			else
				++W->aloneRun, W->otherRun = 0;
			if (W->aloneRun >= 4)
				W->forkMuted = false, W->mid = false;
		};
		S.store = [](Station& s) { s.extra.clear(); };
		S.done = [&T, W] {
			T.expect = W->expect;
			T.forkMuted = W->forkMuted, T.mid = W->mid;
			T.otherRun = W->otherRun, T.aloneRun = W->aloneRun;
		};
		return true;
	};
}

double sideStep(const Vertex& a, const Vertex& b)
{
	return std::hypot(b[0] - a[0], b[1] - a[1]);
}
} // namespace

Params wireLineParams(const WireParams& wp)
{
	Params p;
	p.mode = MODE_EDGE;
	p.stepMax = wp.stepMax;
	p.stepMin = 0.05;
	p.search = 0.05;
	p.maxGap = wp.maxGap;
	p.maxLength = wp.maxLength;
	p.minConf = wp.minConf;
	p.maxTurnDeg = wp.maxTurnDeg;
	p.both = wp.both;
	p.keepGaps = false;
	p.smooth = wp.smooth;
	p.maxStations = wp.maxStations;
	p.vSlack = 0.25;
	return p;
}

WireTpl learnWire(const PointSource& src, const Vertex& click, const WireParams& wp)
{
	WireTpl T;
	std::vector<edgecore::TracePt> pts;
	src.query(click, 0.9, pts);
	if (pts.size() < 8)
	{
		T.error = "no points";
		return T;
	}
	auto V = [](const edgecore::TracePt& q) { return Vertex{q.x, q.y, q.z}; };
	// the nearest point to the click
	size_t i0 = 0;
	double d0 = 1e300;
	for (size_t i = 0; i < pts.size(); ++i)
	{
		const double d = norm(sub(V(pts[i]), click));
		if (d < d0)
			d0 = d, i0 = i;
	}
	if (d0 > 0.15)
	{
		T.error = "no points at the click";
		return T;
	}
	Vertex c = V(pts[i0]), d{1, 0, 0};
	bool have = false;
	std::vector<Vertex> sel;
	double lMin = 0, lMax = 0, rms = 0;
	double ev[3] = {0, 0, 0};
	for (int it = 0; it < 5; ++it)
	{
		sel.clear();
		const double tol = it < 2 ? 0.06 : 0.035;
		for (const edgecore::TracePt& p : pts)
		{
			const Vertex q = V(p);
			const Vertex r = sub(q, c);
			if (!have)
			{
				if (norm(r) <= 0.15)
					sel.push_back(q);
				continue;
			}
			const double a = dot(r, d);
			if (std::fabs(a) > 0.8)
				continue;
			if (norm(sub(r, mul(d, a))) <= tol)
				sel.push_back(q);
		}
		if (sel.size() < 6)
		{
			T.error = "not a wire";
			return T;
		}
		Vertex m{0, 0, 0};
		for (const Vertex& q : sel)
			m = add(m, q);
		m = mul(m, 1.0 / double(sel.size()));
		double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
		for (const Vertex& q : sel)
		{
			const Vertex r = sub(q, m);
			for (int a = 0; a < 3; ++a)
				for (int b = 0; b < 3; ++b)
					A[a][b] += r[size_t(a)] * r[size_t(b)];
		}
		double W[3][3];
		slamnrm::eigenSym3(A, ev, W);
		d = unit(Vertex{W[0][2], W[1][2], W[2][2]});
		// keep the line through the click's neighbourhood
		c = add(m, mul(d, dot(sub(c, m), d)));
		have = true;
	}
	lMin = 1e300, lMax = -1e300, rms = 0;
	for (const Vertex& q : sel)
	{
		const Vertex r = sub(q, c);
		const double a = dot(r, d);
		lMin = std::min(lMin, a), lMax = std::max(lMax, a);
		const double e = norm(sub(r, mul(d, a)));
		rms += e * e;
	}
	rms = std::sqrt(rms / double(sel.size()));
	const double lin = ev[2] / std::max(1e-12, ev[1] + ev[0]);
	if (lin < 25 || lMax - lMin < 0.6 || std::fabs(d[2]) > 0.6)
	{
		T.error = "not a wire";
		return T;
	}
	if (d[0] < 0 || (d[0] == 0 && d[1] < 0))
		d = mul(d, -1);
	T.at = add(c, mul(d, dot(sub(click, c), d)));
	T.dir = d;
	T.radius = wp.radius > 0 ? wp.radius : std::clamp(2.5 * rms + 0.01, 0.02, 0.08);
	T.perMetre = double(sel.size()) / std::max(0.3, lMax - lMin);
	T.slab = std::clamp(7.0 / T.perMetre, 0.05, 0.5);
	T.expect = std::max(3.0, T.perMetre * 2 * T.slab);
	T.ok = true;
	return T;
}

namespace
{
// ---- WireTpl::memory: the same editing with followWire (WireNet.h)

double lengthOf(const std::vector<Station>& st)
{
	double L = 0;
	for (size_t k = 1; k < st.size(); ++k)
		L += norm(sub(st[k].pos, st[k - 1].pos));
	return L;
}

Result traceMemory(const PointSource& src, const WireTpl& T, const WireParams& wp)
{
	Result R;
	Station s0;
	s0.pos = T.at, s0.dir = T.dir;
	s0.conf = 1;
	s0.w[0] = 1;
	R.st = {s0};
	R.stopFront = followWire(src, T, R.st, T.dir, wp);
	R.stopBack = "start";
	if (wp.both)
	{
		reverseStations(R.st);
		R.stopBack = followWire(src, T, R.st, mul(T.dir, -1), wp);
		reverseStations(R.st);
	}
	if (wp.smooth)
		smoothStations(R.st);
	R.measured = R.st.size();
	R.ok = R.st.size() >= 2;
	if (!R.ok)
		R.error = "too short";
	R.length = lengthOf(R.st);
	return R;
}

bool advanceMemory(const PointSource& src, const WireTpl& T, std::vector<Station>& st, bool atFront, const WireParams& wp, std::string& why)
{
	if (st.empty())
	{
		why = "no line";
		return false;
	}
	const size_t before = st.size();
	if (!atFront)
		reverseStations(st);
	why = followWire(src, T, st, st.back().dir, wp);
	if (!atFront)
		reverseStations(st);
	return st.size() > before;
}

//! the wire goes through the click and is followed again from there; where it comes back to the old
//! stations, those stay
bool correctMemory(const PointSource& src, const WireTpl& T, std::vector<Station>& st, const Vertex& click, bool towardFront, const WireParams& wp, std::string& why)
{
	if (st.size() < 2)
	{
		why = "too short";
		return false;
	}
	const WireTpl C = learnWire(src, click, wp);
	if (!C.ok)
	{
		why = C.error == "not a wire" ? "the click does not match the line" : C.error;
		return false;
	}
	std::vector<Station> work = st;
	if (!towardFront)
		reverseStations(work);
	size_t k = 0;
	for (size_t j = 1; j < work.size(); ++j)
		if (sideStep(work[j].pos, click) < sideStep(work[k].pos, click))
			k = j;
	const Vertex along = work[k].dir;
	Station s0 = work[k];
	s0.pos = C.at;
	s0.dir = dot(C.dir, along) < 0 ? mul(C.dir, -1) : C.dir;
	s0.conf = 1;
	s0.bridged = s0.manual = s0.doubt = false;
	s0.sharp = 1;
	// off the old stations: the stretch before the click may be wrong as well, nothing is predicted from it
	s0.kink = k > 0 && norm(sub(work[k].pos, C.at)) > 0.05;
	std::vector<Station> neu(work.begin(), work.begin() + std::ptrdiff_t(k));
	neu.push_back(s0);
	WireParams q = wp;
	q.maxStations = -1;
	why = followWire(src, T, neu, s0.dir, q);
	auto near = [&](const Vertex& a, size_t& at) {
		double best = 1e300;
		for (size_t j = k + 1; j < work.size(); ++j)
		{
			const double d = norm(sub(work[j].pos, a));
			if (d < best)
				best = d, at = j;
		}
		if (best > 1.0 || at + 1 >= work.size())
			return false;
		const Vertex u = unit(sub(work[at + 1].pos, work[at].pos)), r = sub(a, work[at].pos);
		return norm(sub(r, mul(u, dot(r, u)))) < 0.02;
	};
	size_t run = 0;
	for (size_t j = k + 1; j < neu.size(); ++j)
	{
		size_t at = 0;
		run = near(neu[j].pos, at) ? run + 1 : 0;
		if (run < 3)
			continue;
		while (at < work.size() && dot(sub(work[at].pos, neu[j].pos), neu[j].dir) < 0.1)
			++at;
		neu.resize(j + 1);
		neu.insert(neu.end(), work.begin() + std::ptrdiff_t(at), work.end());
		why = "rejoined";
		break;
	}
	if (!towardFront)
		reverseStations(neu);
	st = std::move(neu);
	return true;
}
} // namespace

Result traceWire(const PointSource& src, WireTpl& T, const WireParams& wp)
{
	Result R;
	if (!T.ok)
	{
		R.error = T.error.empty() ? "not a wire" : T.error;
		return R;
	}
	if (T.memory)
		return traceMemory(src, T, wp);
	const Params p = wireLineParams(wp);
	Side S;
	std::string why;
	wireSides(src, T)(true, p, S, why);
	// re-centred at the click
	Station s0;
	s0.pos = T.at;
	s0.dir = T.dir;
	s0.conf = 1;
	s0.sharp = 1;
	{
		const Match M = S.probe(T.at, T.dir, 0.05, 0.0);
		if (M.good || M.conf > 0)
		{
			Vertex h, v;
			edgecore::sectionFrame(T.dir, h, v);
			s0.pos = add(T.at, add(mul(h, M.da), mul(v, M.db)));
			s0.conf = M.conf;
		}
	}
	const bool muted0 = T.forkMuted;
	Follow F = follow(s0.pos, T.dir, p, 0, {}, S.probe, S.onAccept);
	S.done();
	Follow B;
	if (wp.both)
	{
		// the other way from the click as from the start
		T.forkMuted = muted0, T.otherRun = 0, T.aloneRun = 0, T.mid = false;
		Side S2;
		wireSides(src, T)(false, p, S2, why);
		B = follow(s0.pos, mul(T.dir, -1), p, 0, {}, S2.probe, S2.onAccept);
		S2.done();
		R.stopBack = B.stop;
	}
	else
		R.stopBack = "start";
	R.stopFront = F.stop;
	R.probes = F.probes + B.probes;
	int backPieces = 0;
	for (const Station& s : B.st)
		backPieces = std::max(backPieces, s.piece);
	bool gapBefore = false;
	for (auto it = B.st.rbegin(); it != B.st.rend(); ++it)
	{
		Station s = *it;
		const bool g = s.bridged;
		s.dir = mul(s.dir, -1);
		s.piece = backPieces - s.piece;
		s.bridged = gapBefore;
		gapBefore = g;
		s.extra.clear();
		R.st.push_back(s);
	}
	s0.piece = backPieces;
	s0.bridged = gapBefore;
	R.st.push_back(s0);
	for (Station s : F.st)
	{
		s.piece += backPieces;
		s.extra.clear();
		R.st.push_back(s);
	}
	renumber(R.st);
	R.measured = R.st.size();
	// from here on (stepping, going on from an end) forks stop the wire
	T.forkMuted = false, T.otherRun = 0, T.aloneRun = 0, T.mid = false;
	if (wp.smooth)
		smoothStations(R.st);
	R.ok = R.st.size() >= 2;
	if (!R.ok)
		R.error = "too short";
	R.length = 0;
	for (size_t k = 1; k < R.st.size(); ++k)
		R.length += norm(sub(R.st[k].pos, R.st[k - 1].pos));
	R.pieces = R.st.empty() ? 0 : R.st.back().piece + 1;
	return R;
}

bool advanceWire(const PointSource& src, WireTpl& T, std::vector<Station>& st, bool atFront, const WireParams& wp, std::string& why)
{
	if (T.memory)
		return advanceMemory(src, T, st, atFront, wp, why);
	return advanceG(wireSides(src, T), st, atFront, wireLineParams(wp), why);
}

bool correctWireAt(const PointSource& src, WireTpl& T, std::vector<Station>& st, const Vertex& click, bool towardFront, const WireParams& wp, std::string& why)
{
	if (T.memory)
		return correctMemory(src, T, st, click, towardFront, wp, why);
	return correctAtG(wireSides(src, T), st, click, towardFront, wireLineParams(wp), why);
}

std::vector<CornerOption> wireCornerOptions(const PointSource& src, const WireTpl& T, const std::vector<Station>& st, bool atFront, const WireParams& wp)
{
	WireTpl W = T;
	return cornerOptionsG(wireSides(src, W), st, atFront, wireLineParams(wp));
}

bool takeWireCorner(const PointSource& src, WireTpl& T, std::vector<Station>& st, bool atFront, const CornerOption& o, const WireParams& wp, std::string& why)
{
	if (T.memory)
	{
		Params p = wireLineParams(wp);
		p.maxStations = 0;
		(atFront ? st.back() : st.front()).kink = true;
		if (!takeCornerG(wireSides(src, T), st, atFront, o, p, why))
			return false;
		advanceMemory(src, T, st, atFront, wp, why);
		return true;
	}
	return takeCornerG(wireSides(src, T), st, atFront, o, wireLineParams(wp), why);
}

// ------------------------------------------------------------------------------------- wire shape

namespace
{
//! the point of the polyline (stations) at plan distance `s` from its start
Vertex atPlan(const std::vector<Station>& st, const std::vector<double>& cum, double s)
{
	if (s <= cum.front())
		return st.front().pos;
	if (s >= cum.back())
		return st.back().pos;
	const size_t k = size_t(std::upper_bound(cum.begin(), cum.end(), s) - cum.begin());
	const double t = (s - cum[k - 1]) / std::max(1e-9, cum[k] - cum[k - 1]);
	return add(st[k - 1].pos, mul(sub(st[k].pos, st[k - 1].pos), t));
}
} // namespace

WireShape wireShape(const std::vector<Station>& st, double minSpan)
{
	WireShape W;
	const size_t n = st.size();
	if (n < 2)
		return W;
	std::vector<double> cum(n, 0);
	for (size_t k = 1; k < n; ++k)
		cum[k] = cum[k - 1] + sideStep(st[k - 1].pos, st[k].pos);
	const double L = cum.back();
	// a support: the direction in plan breaks (zigzag of a contact wire, an angle) and / or the slope
	// jumps up (the wire hangs from it on both sides); measured over +-5 m (+-a quarter span at most)
	const double w = std::clamp(0.25 * minSpan, 2.0, 5.0);
	// the direction in plan and the slope of one side: the median over pairs of stations far enough apart, so
	// that a few stations off the wire make no support
	auto side = [&](size_t k, bool ahead, double& dir, double& slope) {
		std::vector<size_t> id{k};
		if (ahead)
			for (size_t j = k + 1; j < n && cum[j] <= cum[k] + w + 1e-9; ++j)
				id.push_back(j);
		else
			for (size_t j = k; j-- > 0 && cum[j] >= cum[k] - w - 1e-9;)
				id.insert(id.begin(), j);
		const Vertex A = atPlan(st, cum, ahead ? cum[k] : cum[k] - w), B = atPlan(st, cum, ahead ? cum[k] + w : cum[k]);
		const double base = std::atan2(B[1] - A[1], B[0] - A[0]);
		std::vector<double> d, g;
		for (size_t i = 0; i < id.size(); ++i)
			for (size_t j = i + 1; j < id.size(); ++j)
			{
				const double len = cum[id[j]] - cum[id[i]];
				if (len < 0.45 * w)
					continue;
				const Vertex &P = st[id[i]].pos, &Q = st[id[j]].pos;
				d.push_back(std::remainder(std::atan2(Q[1] - P[1], Q[0] - P[0]) - base, 2 * kPi));
				g.push_back((Q[2] - P[2]) / len);
			}
		if (d.size() < 3)
		{
			dir = base, slope = (B[2] - A[2]) / w;
			return;
		}
		const auto mid = std::ptrdiff_t(d.size() / 2);
		std::nth_element(d.begin(), d.begin() + mid, d.end());
		std::nth_element(g.begin(), g.begin() + mid, g.end());
		dir = base + d[size_t(mid)], slope = g[size_t(mid)];
	};
	std::vector<double> score(n, 0);
	for (size_t k = 0; k < n; ++k)
	{
		if (cum[k] < w || cum[k] > L - w)
			continue;
		double t0 = 0, g0 = 0, t1 = 0, g1 = 0;
		side(k, false, t0, g0);
		side(k, true, t1, g1);
		const double kinkPlan = std::fabs(std::remainder(t1 - t0, 2 * kPi)) * 180.0 / kPi;
		const double kinkZ = std::max(0.0, g0 - g1); // up then down
		score[k] = kinkPlan / 0.5 + kinkZ / 0.006;
	}
	// local maxima, strongest first, at least minSpan apart
	std::vector<size_t> cand;
	for (size_t k = 1; k + 1 < n; ++k)
		if (score[k] >= 1.0 && score[k] >= score[k - 1] && score[k] >= score[k + 1])
			cand.push_back(k);
	std::sort(cand.begin(), cand.end(), [&](size_t a, size_t b) { return score[a] > score[b]; });
	std::vector<size_t> sup;
	for (size_t k : cand)
	{
		bool farOk = cum[k] >= 0.5 * minSpan && cum[k] <= L - 0.5 * minSpan;
		for (size_t j : sup)
			farOk = farOk && std::fabs(cum[j] - cum[k]) >= minSpan;
		if (farOk)
			sup.push_back(k);
	}
	return wireShapeWith(st, sup);
}

WireShape wireShapeWith(const std::vector<Station>& st, std::vector<size_t> sup)
{
	WireShape W;
	const size_t n = st.size();
	if (n < 2)
		return W;
	std::vector<double> cum(n, 0);
	for (size_t k = 1; k < n; ++k)
		cum[k] = cum[k - 1] + sideStep(st[k - 1].pos, st[k].pos);
	sup.push_back(0);
	sup.push_back(n - 1);
	sup.erase(std::remove_if(sup.begin(), sup.end(), [n](size_t k) { return k >= n; }), sup.end());
	std::sort(sup.begin(), sup.end());
	sup.erase(std::unique(sup.begin(), sup.end()), sup.end());
	W.supports = sup;
	for (size_t i = 0; i + 1 < sup.size(); ++i)
	{
		WireSpan S;
		S.a = sup[i], S.b = sup[i + 1];
		S.length = cum[S.b] - cum[S.a];
		// parabola z(s) through the measured stations of the span
		double Sx[5] = {0, 0, 0, 0, 0}, Y[3] = {0, 0, 0};
		int m = 0;
		const double s0 = cum[S.a];
		for (size_t k = S.a; k <= S.b; ++k)
		{
			if (st[k].bridged)
				continue;
			const double x = cum[k] - s0, z = st[k].pos[2];
			double xp = 1;
			for (int e = 0; e < 5; ++e)
				Sx[e] += xp, xp *= x;
			Y[0] += z, Y[1] += z * x, Y[2] += z * x * x;
			++m;
		}
		const Vertex Pa = st[S.a].pos, Pb = st[S.b].pos;
		auto chordZ = [&](double x) { return Pa[2] + (Pb[2] - Pa[2]) * x / std::max(1e-9, S.length); };
		double best = 0;
		S.lowest = Pa[2] < Pb[2] ? Pa : Pb;
		if (m >= 5 && S.length > 1.0)
		{
			const double A[3][3] = {{Sx[0], Sx[1], Sx[2]}, {Sx[1], Sx[2], Sx[3]}, {Sx[2], Sx[3], Sx[4]}};
			auto det3 = [](const double M[3][3]) {
				return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
			};
			const double D = det3(A);
			if (std::fabs(D) > 1e-12)
			{
				double sol[3];
				for (int c = 0; c < 3; ++c)
				{
					double M2[3][3];
					for (int r = 0; r < 3; ++r)
						for (int q = 0; q < 3; ++q)
							M2[r][q] = q == c ? Y[r] : A[r][q];
					sol[c] = det3(M2) / D;
				}
				S.fitted = true;
				double zLow = 1e300, xLow = 0;
				for (double x = 0; x <= S.length + 1e-9; x += std::max(0.1, S.length / 200))
				{
					const double z = sol[0] + sol[1] * x + sol[2] * x * x;
					best = std::max(best, chordZ(x) - z);
					if (z < zLow)
						zLow = z, xLow = x;
				}
				S.lowest = atPlan(st, cum, s0 + xLow);
				S.lowest[2] = zLow;
			}
		}
		if (!S.fitted)
			for (size_t k = S.a; k <= S.b; ++k)
			{
				best = std::max(best, chordZ(cum[k] - s0) - st[k].pos[2]);
				if (st[k].pos[2] < S.lowest[2])
					S.lowest = st[k].pos;
			}
		S.sag = best;
		W.spans.push_back(S);
	}
	return W;
}


// ------------------------------------------------------------------------------------- drawn output

std::vector<size_t> simplify3(const std::vector<Vertex>& L, double tolH, double tolV, const std::vector<char>& fixed)
{
	std::vector<size_t> out;
	const size_t n = L.size();
	if (n <= 2)
	{
		for (size_t i = 0; i < n; ++i)
			out.push_back(i);
		return out;
	}
	std::vector<char> keep(n, 0);
	keep.front() = keep.back() = 1;
	for (size_t i = 0; i < n && i < fixed.size(); ++i)
		if (fixed[i])
			keep[i] = 1;
	// how far a vertex leaves the chord: in plan against tolH, in height against tolV (the larger ratio)
	auto off = [&](size_t i, size_t a, size_t b) {
		const Vertex &P = L[i], &A = L[a], &B = L[b];
		const double dx = B[0] - A[0], dy = B[1] - A[1], L2 = dx * dx + dy * dy;
		double t = L2 > 1e-12 ? ((P[0] - A[0]) * dx + (P[1] - A[1]) * dy) / L2 : 0.0;
		t = std::clamp(t, 0.0, 1.0);
		const double h = std::hypot(P[0] - A[0] - t * dx, P[1] - A[1] - t * dy);
		const double v = std::fabs(P[2] - (A[2] + t * (B[2] - A[2])));
		return std::max(h / std::max(tolH, 1e-9), v / std::max(tolV, 1e-9));
	};
	std::vector<std::pair<size_t, size_t>> stack;
	for (size_t i = 0, j = 1; j < n; ++j)
		if (keep[j])
			stack.push_back({i, j}), i = j;
	while (!stack.empty())
	{
		auto [a, b] = stack.back();
		stack.pop_back();
		double best = 1.0;
		size_t bi = a;
		for (size_t i = a + 1; i < b; ++i)
		{
			const double d = off(i, a, b);
			if (d > best)
				best = d, bi = i;
		}
		if (bi != a)
		{
			keep[bi] = 1;
			stack.push_back({a, bi});
			stack.push_back({bi, b});
		}
	}
	for (size_t i = 0; i < n; ++i)
		if (keep[i])
			out.push_back(i);
	return out;
}

namespace
{
//! banded (3 off-diagonals) symmetric positive definite system, solved in place (LDL^T)
bool solveBanded(std::vector<std::array<double, 4>>& M, std::vector<double>& y)
{
	const size_t n = M.size();
	for (size_t i = 0; i < n; ++i)
	{
		// M[i][k] = the element (i, i - k)
		for (size_t k = std::min<size_t>(3, i); k >= 1; --k)
		{
			double v = M[i][k];
			for (size_t q = k + 1; q <= std::min<size_t>(3, i); ++q)
				if (q - k <= 3)
					v -= M[i][q] * M[i - q][0] * M[i - k][q - k];
			M[i][k] = v / M[i - k][0];
		}
		double d = M[i][0];
		for (size_t k = 1; k <= std::min<size_t>(3, i); ++k)
			d -= M[i][k] * M[i][k] * M[i - k][0];
		if (!(d > 0))
			return false;
		M[i][0] = d;
	}
	for (size_t i = 0; i < n; ++i)
		for (size_t k = 1; k <= std::min<size_t>(3, i); ++k)
			y[i] -= M[i][k] * y[i - k];
	for (size_t i = 0; i < n; ++i)
		y[i] /= M[i][0];
	for (size_t i = n; i-- > 0;)
		for (size_t k = 1; k <= 3 && i + k < n; ++k)
			y[i] -= M[i + k][k] * y[i + k];
	return true;
}

//! the smoothest curve through noisy values: a polynomial of degree order - 1 (a straight line in plan, a
//! parabola in height) where it explains them, else as little bent as they ask for. x ascending; w = 0 a node
//! only (a gap), w > 1 held (ends, vertices by hand). A value counts as followed when no stretch of 3 m is
//! off by more than half the tolerance and what its noise explains, and no three stations in a row are clearly off;
//! one or two stations off (a clamp, another wire) are ignored.
std::vector<double> smoothCurve(const std::vector<double>& x, const std::vector<double>& y, const std::vector<double>& w, int order, double tol)
{
	const size_t n = x.size();
	std::vector<double> f = y;
	std::vector<size_t> meas;
	for (size_t i = 0; i < n; ++i)
		if (w[i] > 0)
			meas.push_back(i);
	if (n < size_t(order) + 1 || meas.size() < size_t(order) + 2)
	{
		// too few: straight between the measured ones
		size_t q = 0;
		for (size_t i = 0; i < n && !meas.empty(); ++i)
		{
			while (q + 1 < meas.size() && x[meas[q + 1]] < x[i])
				++q;
			const size_t a = meas[q], b = meas[std::min(q + 1, meas.size() - 1)];
			const double t = x[b] > x[a] ? std::clamp((x[i] - x[a]) / (x[b] - x[a]), 0.0, 1.0) : 0.0;
			f[i] = y[a] + t * (y[b] - y[a]);
		}
		return f;
	}
	auto median = [](std::vector<double> v) {
		std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
		return v[v.size() / 2];
	};
	// the noise of one station: how it stands out of its two neighbours
	std::vector<double> d2;
	for (size_t k = 1; k + 1 < meas.size(); ++k)
	{
		const size_t a = meas[k - 1], i = meas[k], b = meas[k + 1];
		const double t = (x[i] - x[a]) / std::max(1e-9, x[b] - x[a]);
		d2.push_back(std::fabs(y[i] - y[a] - t * (y[b] - y[a])));
	}
	const double noise = std::max(0.001, 1.4826 / 1.22 * median(d2));

	std::vector<double> rob(n, 1.0);
	// lambda < 0: the polynomial itself
	auto fit = [&](double lambda) -> bool {
		std::fill(rob.begin(), rob.end(), 1.0);
		for (int it = 0; it < 5; ++it)
		{
			if (lambda < 0)
			{
				const double xm = 0.5 * (x.front() + x.back()), xs = std::max(1e-6, 0.5 * (x.back() - x.front()));
				double A[3][4] = {};
				for (size_t i : meas)
				{
					const double u = (x[i] - xm) / xs, ww = w[i] * rob[i], b[3] = {1, u, u * u};
					for (int r = 0; r < order; ++r)
					{
						for (int c = 0; c < order; ++c)
							A[r][c] += ww * b[r] * b[c];
						A[r][3] += ww * b[r] * y[i];
					}
				}
				for (int p = 0; p < order; ++p)
				{
					int piv = p;
					for (int r = p + 1; r < order; ++r)
						if (std::fabs(A[r][p]) > std::fabs(A[piv][p]))
							piv = r;
					std::swap(A[p], A[piv]);
					if (std::fabs(A[p][p]) < 1e-12)
						return false;
					for (int r = 0; r < order; ++r)
						if (r != p)
						{
							const double m = A[r][p] / A[p][p];
							for (int c = p; c < 4; ++c)
								A[r][c] -= m * A[p][c];
						}
				}
				for (size_t i = 0; i < n; ++i)
				{
					const double u = (x[i] - xm) / xs;
					double v = 0, up = 1;
					for (int r = 0; r < order; ++r)
						v += up * A[r][3] / A[r][r], up *= u;
					f[i] = v;
				}
			}
			else
			{
				std::vector<std::array<double, 4>> M(n, std::array<double, 4>{0, 0, 0, 0});
				std::vector<double> b(n, 0.0);
				for (size_t i : meas)
					M[i][0] += w[i] * rob[i], b[i] += w[i] * rob[i] * y[i];
				const size_t o = size_t(order);
				for (size_t i = 0; i + o < n; ++i)
				{
					// the divided difference of this order over the nodes i .. i + order
					double c[4] = {0, 0, 0, 0};
					for (size_t j = 0; j <= o; ++j)
					{
						double p = 1;
						for (size_t q = 0; q <= o; ++q)
							if (q != j)
								p *= x[i + j] - x[i + q];
						c[j] = 1.0 / p;
					}
					const double ww = lambda * (x[i + o] - x[i]) / double(o);
					for (size_t j = 0; j <= o; ++j)
						for (size_t q = 0; q <= j; ++q)
							M[i + j][j - q] += ww * c[j] * c[q];
				}
				if (!solveBanded(M, b))
					return false;
				f = b;
			}
			// stations off the curve lose their weight; never the held ones, nor three and more in a row on one
			// side (that is where the wire goes)
			std::vector<double> r;
			for (size_t i : meas)
				r.push_back(std::fabs(y[i] - f[i]));
			const double s = 4.0 * std::max(noise, 1.4826 * median(r));
			for (size_t i : meas)
			{
				const double q = std::fabs(y[i] - f[i]) / s;
				rob[i] = w[i] > 1 ? 1.0 : q < 1 ? (1 - q * q) * (1 - q * q) + 1e-6 : 1e-6;
			}
			for (size_t a = 0, b; a < meas.size(); a = b)
			{
				const double ra = y[meas[a]] - f[meas[a]];
				for (b = a + 1; b < meas.size() && std::fabs(ra) > 0.5 * s && std::fabs(y[meas[b]] - f[meas[b]]) > 0.5 * s && (y[meas[b]] > f[meas[b]]) == (ra > 0);)
					++b;
				if (b - a >= 3)
					for (size_t j = a; j < b; ++j)
						rob[meas[j]] = 1.0;
			}
		}
		return true;
	};
	auto follows = [&]() {
		size_t a = 0;
		std::vector<double> r;
		const double off = std::max(1.5 * tol, 3.0 * noise);
		int row = 0;
		double sign = 0;
		for (size_t i : meas)
		{
			const double d = y[i] - f[i];
			row = std::fabs(d) <= off ? 0 : d * sign > 0 ? row + 1 : 1;
			sign = d;
			if (row >= 3)
				return false;
		}
		for (size_t k = 0; k < meas.size(); ++k)
		{
			while (x[meas[k]] - x[meas[a]] > 3.0)
				++a;
			if (k + 1 - a < 5)
				continue;
			r.clear();
			for (size_t j = a; j <= k; ++j)
				r.push_back(y[meas[j]] - f[meas[j]]);
			if (std::fabs(median(r)) > 0.5 * tol + 3.0 * noise / std::sqrt(double(r.size())))
				return false;
		}
		return true;
	};
	if (fit(-1) && follows())
		return f;
	std::vector<double> last = f;
	for (double lambda = 1e6; lambda > 1e-3; lambda /= 5)
		if (fit(lambda))
		{
			last = f;
			if (follows())
				return f;
		}
	return last;
}
//! the station within 1.2 m of k where two straight stretches (5 m each side) meet best: a support a station or
//! two beside the real bend would cut its corner
size_t sharpestAt(const std::vector<Station>& st, size_t k, size_t lo, size_t hi)
{
	if (st[k].manual)
		return k;
	// how far the stations of one side are from their own line (each at most 3 cm: a few are off anyway)
	auto cost = [&](size_t j, bool ahead) {
		std::vector<size_t> id;
		for (size_t q = j;; ahead ? ++q : --q)
		{
			if (sideStep(st[j].pos, st[q].pos) > 5.0)
				break;
			if (!st[q].bridged)
				id.push_back(q);
			if (q == (ahead ? hi : lo))
				break;
		}
		if (id.size() < 5)
			return -1.0;
		Vertex u = sub(st[id.back()].pos, st[id.front()].pos);
		u[2] = 0;
		const double len = norm(u);
		if (len < 1.5)
			return -1.0;
		u = mul(u, 1.0 / len);
		double sum = 0;
		for (int c = 0; c < 2; ++c)
		{
			std::vector<double> x, y, g, r;
			for (size_t q : id)
			{
				const Vertex d = sub(st[q].pos, st[id.front()].pos);
				x.push_back(d[0] * u[0] + d[1] * u[1]);
				y.push_back(c == 0 ? d[1] * u[0] - d[0] * u[1] : d[2]);
			}
			for (size_t a = 0; a < x.size(); ++a)
				for (size_t b = a + 1; b < x.size(); ++b)
					if (std::fabs(x[b] - x[a]) > 0.4 * len)
						g.push_back((y[b] - y[a]) / (x[b] - x[a]));
			if (g.empty())
				return -1.0;
			auto median = [](std::vector<double> v) {
				std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
				return v[v.size() / 2];
			};
			const double m = median(g);
			for (size_t a = 0; a < x.size(); ++a)
				r.push_back(y[a] - m * x[a]);
			const double o = median(r);
			for (double q : r)
				sum += std::min(std::fabs(q - o), 0.03);
		}
		return sum / double(id.size());
	};
	size_t best = k;
	double bc = 1e300;
	for (size_t j = lo + 1; j < hi; ++j)
	{
		if (sideStep(st[j].pos, st[k].pos) > 1.2)
			continue;
		const double a = cost(j, false), b = cost(j, true);
		if (a >= 0 && b >= 0 && a + b < bc - (j == k ? 0 : 1e-9))
			bc = a + b, best = j;
	}
	return best;
}
} // namespace

std::vector<Vertex> wireDrawn(const std::vector<Station>& st, const WireShape& W, int mode, double tol, double spacing)
{
	std::vector<Vertex> out;
	if (st.size() < 3 || W.supports.size() < 2)
	{
		for (const auto& s : st)
			out.push_back(s.pos);
		return out;
	}
	tol = std::max(tol, 0.001);
	// the curve may break at the supports and where the wire was seen to break its direction (a registration
	// arm between two supports): not rounded off there
	std::vector<size_t> brk;
	std::vector<char> isSup;
	for (size_t i = 0; i < W.supports.size(); ++i)
	{
		if (i)
			for (size_t k = W.supports[i - 1] + 1; k < W.supports[i]; ++k)
				if (st[k].kink && sideStep(st[brk.back()].pos, st[k].pos) >= 2.5 && sideStep(st[k].pos, st[W.supports[i]].pos) >= 2.5)
					brk.push_back(k), isSup.push_back(0);
		brk.push_back(W.supports[i]), isSup.push_back(1);
	}
	for (size_t i = 1; i + 1 < brk.size(); ++i)
		brk[i] = sharpestAt(st, brk[i], brk[i - 1], brk[i + 1]);
	// per span: its nodes along it - the stations, and further ones every 0.5 m over the gaps
	struct Span
	{
		std::vector<double> x, w;
		std::array<std::vector<double>, 3> v, f; //!< along the chord, across it, height
		std::vector<char> hand;
		Vertex A{0, 0, 0};
		double ux = 1, uy = 0;
		Vertex at(size_t i) const { return {A[0] + ux * f[0][i] - uy * f[1][i], A[1] + uy * f[0][i] + ux * f[1][i], f[2][i]}; }
	};
	std::vector<Span> spans;
	for (size_t i = 0; i + 1 < brk.size(); ++i)
	{
		const size_t a = brk[i], b = brk[i + 1];
		Span S;
		S.A = st[a].pos;
		const double dx = st[b].pos[0] - S.A[0], dy = st[b].pos[1] - S.A[1], L = std::hypot(dx, dy);
		if (L > 1e-9)
			S.ux = dx / L, S.uy = dy / L;
		for (size_t k = a; k <= b; ++k)
		{
			const double px = st[k].pos[0] - S.A[0], py = st[k].pos[1] - S.A[1];
			const Vertex q = {S.ux * px + S.uy * py, -S.uy * px + S.ux * py, st[k].pos[2]};
			const double step = S.x.empty() ? 1.0 : q[0] - S.v[0].back();
			if (!S.x.empty() && step < 0.02 && k != b)
				continue; // on the spot or back: noise along the wire
			if (!S.x.empty())
			{
				// nodes over a gap
				const int fill = int(std::ceil(std::max(step, 0.0) / 0.75)) - 1;
				const double x0 = S.x.back();
				const Vertex p0 = {S.v[0].back(), S.v[1].back(), S.v[2].back()};
				for (int j = 1; j <= fill; ++j)
				{
					const double t = double(j) / (fill + 1);
					S.x.push_back(x0 + t * step);
					S.w.push_back(0);
					S.hand.push_back(0);
					for (size_t c = 0; c < 3; ++c)
						S.v[c].push_back(p0[c] + t * (q[c] - p0[c]));
				}
			}
			S.x.push_back(S.x.empty() ? 0.0 : std::max(q[0], S.x.back() + 0.01));
			S.w.push_back(st[k].bridged && !st[k].manual ? 0.0 : st[k].manual ? 1e3 : 1.0);
			S.hand.push_back(st[k].manual);
			for (size_t c = 0; c < 3; ++c)
				S.v[c].push_back(q[c]);
		}
		spans.push_back(std::move(S));
	}
	auto run = [&](Span& S) {
		S.f[0] = S.v[0];
		S.f[1] = smoothCurve(S.x, S.v[1], S.w, 2, tol);
		S.f[2] = smoothCurve(S.x, S.v[2], S.w, 3, tol);
	};
	for (Span& S : spans)
		run(S);
	// a break: where the curves of both sides come to it, then both held there
	std::vector<Vertex> sup(spans.size() + 1);
	for (size_t i = 0; i <= spans.size(); ++i)
	{
		Vertex q{0, 0, 0};
		int m = 0;
		auto take = [&](const Vertex& p) { q = add(q, p), ++m; };
		if (i > 0)
			take(spans[i - 1].at(spans[i - 1].x.size() - 1));
		if (i < spans.size())
			take(spans[i].at(0));
		sup[i] = st[brk[i]].manual ? st[brk[i]].pos : mul(q, 1.0 / m);
	}
	std::vector<Vertex> dense;
	std::vector<char> fixed;
	size_t from = 0; // the last support in `dense`
	for (size_t i = 0; i < spans.size(); ++i)
	{
		Span& S = spans[i];
		const size_t n = S.x.size();
		for (size_t e : {size_t(0), n - 1})
		{
			const Vertex& p = e ? sup[i + 1] : sup[i];
			const double px = p[0] - S.A[0], py = p[1] - S.A[1];
			S.v[0][e] = S.ux * px + S.uy * py;
			S.v[1][e] = -S.uy * px + S.ux * py;
			S.v[2][e] = p[2];
			S.w[e] = 1e4;
		}
		run(S);
		std::vector<Vertex> span;
		std::vector<char> spanFixed;
		for (size_t k = 0; k < n; ++k)
		{
			span.push_back(k == 0 ? sup[i] : k + 1 == n ? sup[i + 1] : S.at(k));
			spanFixed.push_back((k == 0 && isSup[i]) || (k + 1 == n && isSup[i + 1]) || S.hand[k]);
		}
		if (mode == 1 && spacing > 0)
		{
			// about every `spacing` metres along the span, plus the fixed points
			const double L = S.x.back() - S.x.front();
			const int nP = std::max(1, int(std::lround(L / spacing)));
			int next = 1;
			for (size_t k = 1; k + 1 < n && next < nP; ++k)
				if (S.x[k] - S.x.front() >= L * next / nP)
					spanFixed[k] = 1, ++next;
		}
		for (size_t k = 0; k < n; ++k)
			if (dense.empty() || k > 0)
				dense.push_back(span[k]), fixed.push_back(spanFixed[k]);
		if (isSup[i + 1])
		{
			// from support to support: the lowest point, where the wire really hangs below both
			size_t low = from;
			for (size_t k = from; k < dense.size(); ++k)
				if (dense[k][2] < dense[low][2])
					low = k;
			if (sideStep(dense[from], dense[low]) > 2.0 && sideStep(dense[low], dense.back()) > 2.0 && std::min(dense[from][2], dense.back()[2]) - dense[low][2] > tol)
				fixed[low] = 1;
			from = dense.size() - 1;
		}
	}
	if (mode == 1)
	{
		for (size_t k = 0; k < dense.size(); ++k)
			if (fixed[k])
				out.push_back(dense[k]);
		return out;
	}
	for (size_t i : simplify3(dense, tol, tol, fixed))
		out.push_back(dense[i]);
	return out;
}

bool heightAboveGround(const PointSource& src, const Vertex& at, double& h, Vertex& ground, double r, double maxDrop)
{
	bool found = false;
	double zLow = 1e300;
	std::vector<edgecore::TracePt> pts;
	for (double dz = 0.3; dz <= maxDrop; dz += 1.5 * r)
	{
		pts.clear();
		src.query({at[0], at[1], at[2] - dz}, 1.6 * r, pts);
		for (const edgecore::TracePt& p : pts)
			if (std::hypot(p.x - at[0], p.y - at[1]) <= r && p.z < at[2] - 0.15 && p.z < zLow)
			{
				zLow = p.z, found = true;
				ground = {p.x, p.y, p.z};
			}
		// below the lowest point found, a column empty for 8 m: that was the ground (an arm or a cantilever
		// under the wire is a few metres above it, the column goes on down to the ground)
		if (found && at[2] - dz < zLow - 8.0)
			break;
	}
	if (found)
		h = at[2] - zLow;
	return found;
}

bool findWireAbove(const PointSource& src, const WireTpl& T, const std::vector<Station>& st, Vertex& seed, double maxUp)
{
	if (st.size() < 2)
		return false;
	struct Hit
	{
		double x, y;
		size_t k;
	};
	std::vector<Hit> hits;
	double acc = 1e9;
	size_t tried = 0;
	for (size_t k = 0; k < st.size(); ++k)
	{
		if (k)
			acc += sideStep(st[k - 1].pos, st[k].pos);
		if (acc < 6.0 || st[k].bridged)
			continue;
		acc = 0;
		++tried;
		Vertex h, v;
		const Vertex c = add(st[k].pos, Vertex{0, 0, 0.5 * (0.3 + maxUp)});
		WireTpl W = T;
		const std::vector<P2w> q0 = wireSection(src, W, c, st[k].dir, 0.5 * (maxUp - 0.3) + 0.6, h, v);
		std::vector<P2w> q;
		for (const auto& p : q0)
			if (std::fabs(p[0]) <= 0.6 && p[1] >= -0.5 * (maxUp - 0.3) && p[1] <= 0.5 * (maxUp - 0.3))
				q.push_back(p);
		if (q.size() < 3)
			continue;
		auto modes = wireModes(q, W, 0.5 * (maxUp - 0.3) + 0.6);
		// the most conductor-like one (not a dropper: a dropper is a vertical streak, its iso is low)
		int best = -1;
		for (size_t i = 0; i < modes.size(); ++i)
			if (modes[i].conf >= 0.5 && std::fabs(modes[i].x) <= 0.6 && (best < 0 || modes[i].conf > modes[size_t(best)].conf))
				best = int(i);
		if (best >= 0)
			hits.push_back({modes[size_t(best)].x, modes[size_t(best)].y + 0.5 * (0.3 + maxUp), k});
	}
	if (hits.size() < 3 || double(hits.size()) < 0.4 * double(tried))
		return false;
	// the consistent height above (median), the hit nearest to it
	std::vector<double> ys;
	for (const auto& h : hits)
		ys.push_back(h.y);
	std::nth_element(ys.begin(), ys.begin() + std::ptrdiff_t(ys.size() / 2), ys.end());
	const double med = ys[ys.size() / 2];
	size_t agree = 0;
	const Hit* bh = nullptr;
	for (const auto& h : hits)
		if (std::fabs(h.y - med) < 0.4)
		{
			++agree;
			if (!bh || std::fabs(h.y - med) < std::fabs(bh->y - med))
				bh = &h;
		}
	if (!bh || agree < 3)
		return false;
	Vertex hh, vv;
	edgecore::sectionFrame(st[bh->k].dir, hh, vv);
	seed = add(st[bh->k].pos, add(mul(hh, bh->x), mul(vv, bh->y)));
	return true;
}

std::vector<Dropper> findDroppers(const PointSource& src, const std::vector<Station>& low, const std::vector<Station>& high, double minGap)
{
	std::vector<Dropper> out;
	if (low.size() < 2 || high.size() < 2)
		return out;
	// the messenger's point above a point in plan: the nearest point of its polyline
	auto highAt = [&](const Vertex& q, Vertex& m) {
		double bd = 1e300;
		for (size_t j = 0; j + 1 < high.size(); ++j)
		{
			const Vertex a = high[j].pos, b = high[j + 1].pos;
			const double dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy;
			const double t = L2 > 1e-12 ? std::clamp(((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / L2, 0.0, 1.0) : 0.0;
			const Vertex pp = add(a, mul(sub(b, a), t));
			const double d = std::hypot(q[0] - pp[0], q[1] - pp[1]);
			if (d < bd)
				bd = d, m = pp;
		}
		return bd;
	};
	struct Cand
	{
		double s;
		Vertex at, top;
		double fill;
		std::vector<Vertex> pts;
	};
	std::vector<Cand> cs;
	double s = 0;
	std::vector<edgecore::TracePt> pts;
	for (size_t k = 0; k + 1 < low.size(); ++k)
	{
		const Vertex a = low[k].pos, b = low[k + 1].pos;
		const double L = sideStep(a, b);
		for (double t = 0; t < L; t += 0.1)
		{
			const Vertex q = add(a, mul(sub(b, a), t / std::max(L, 1e-9)));
			Vertex m{0, 0, 0};
			if (highAt(q, m) > 1.6 || m[2] - q[2] < 0.3)
				continue;
			// the dropper runs from the contact wire up to the messenger (slanted when the messenger is not
			// right above it): points within 4 cm of that segment, without 8 cm at both ends
			const Vertex d = sub(m, q);
			const double len = norm(d);
			const Vertex u = mul(d, 1.0 / len);
			const double t0 = 0.08, t1 = len - 0.08;
			const int nb = std::max(1, int((t1 - t0) / 0.05));
			std::vector<char> occ(size_t(nb), 0);
			pts.clear();
			src.query(add(q, mul(d, 0.5)), 0.5 * len + 0.05, pts);
			std::vector<Vertex> on;
			for (const auto& p : pts)
			{
				const Vertex r = {p.x - q[0], p.y - q[1], p.z - q[2]};
				const double tt = dot(r, u);
				if (tt < t0 || tt > t1 || norm(sub(r, mul(u, tt))) > 0.04)
					continue;
				occ[size_t(std::min(nb - 1, int((tt - t0) / 0.05)))] = 1;
				on.push_back({p.x, p.y, p.z});
			}
			int filled = 0;
			for (char o : occ)
				filled += o;
			const double fill = double(filled) / nb;
			if (fill >= 0.5)
				cs.push_back({s + t, q, m, fill, std::move(on)});
		}
		s += L;
	}
	// one dropper per group (the best one), groups at least minGap apart
	for (size_t i = 0; i < cs.size();)
	{
		size_t j = i, best = i;
		while (j < cs.size() && cs[j].s - cs[i].s < 0.5)
		{
			if (cs[j].fill > cs[best].fill)
				best = j;
			++j;
		}
		if (out.empty() || sideStep(out.back().bottom, cs[best].at) >= minGap)
		{
			// the dropper's own line: through its points (centroid + main direction), from the height of
			// the contact wire to the height of the messenger
			const Cand& C = cs[best];
			Dropper D;
			D.bottom = C.at, D.top = C.top;
			if (C.pts.size() >= 5)
			{
				Vertex c{0, 0, 0};
				for (const auto& q : C.pts)
					c = add(c, q);
				c = mul(c, 1.0 / double(C.pts.size()));
				double S[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
				for (const auto& q : C.pts)
				{
					const Vertex r = sub(q, c);
					for (int a = 0; a < 3; ++a)
						for (int b = 0; b < 3; ++b)
							S[a][b] += r[a] * r[b];
				}
				Vertex u = unit(sub(C.top, C.at));
				for (int it = 0; it < 30; ++it)
				{
					Vertex w{0, 0, 0};
					for (int a = 0; a < 3; ++a)
						for (int b = 0; b < 3; ++b)
							w[a] += S[a][b] * u[b];
					if (norm(w) < 1e-12)
						break;
					u = unit(w);
				}
				if (u[2] < 0)
					u = mul(u, -1.0);
				if (u[2] > 0.5)
				{
					auto atZ = [&](double z) { return add(c, mul(u, (z - c[2]) / u[2])); };
					const Vertex b = atZ(C.at[2]), t = atZ(C.top[2]);
					// stays the measured one when the fit leaves the wires by more than 10 cm in plan
					if (std::hypot(b[0] - C.at[0], b[1] - C.at[1]) < 0.1 && std::hypot(t[0] - C.top[0], t[1] - C.top[1]) < 0.1)
						D.bottom = b, D.top = t;
				}
			}
			D.length = norm(sub(D.top, D.bottom));
			D.tiltDeg = std::atan2(std::hypot(D.top[0] - D.bottom[0], D.top[1] - D.bottom[1]), std::max(1e-9, D.top[2] - D.bottom[2])) * 180.0 / kPi;
			out.push_back(D);
		}
		i = j;
	}
	return out;
}


std::vector<Station> clipAlong(const std::vector<Station>& wire, const std::vector<Station>& ref, double margin, double side)
{
	std::vector<Station> out;
	if (ref.size() < 2)
		return wire;
	std::vector<double> cum(ref.size(), 0);
	for (size_t k = 1; k < ref.size(); ++k)
		cum[k] = cum[k - 1] + sideStep(ref[k - 1].pos, ref[k].pos);
	const double L = cum.back();
	for (const Station& s : wire)
	{
		// the nearest point of ref in plan, and how far along it lies (before the start / past the end: negative / > L)
		double bd = 1e300, along = 0;
		for (size_t k = 0; k + 1 < ref.size(); ++k)
		{
			const Vertex &A = ref[k].pos, &B = ref[k + 1].pos;
			const double dx = B[0] - A[0], dy = B[1] - A[1], L2 = dx * dx + dy * dy;
			double t = L2 > 1e-12 ? ((s.pos[0] - A[0]) * dx + (s.pos[1] - A[1]) * dy) / L2 : 0.0;
			// the first and the last segment run on beyond the ends
			const double lo = k == 0 ? -1e9 : 0.0, hi = k + 2 == ref.size() ? 1e9 : 1.0;
			t = std::clamp(t, lo, hi);
			const double d = std::hypot(s.pos[0] - A[0] - t * dx, s.pos[1] - A[1] - t * dy);
			if (d < bd)
				bd = d, along = cum[k] + t * std::sqrt(L2);
		}
		if (bd <= side && along >= -margin && along <= L + margin)
			out.push_back(s);
	}
	renumber(out);
	return out;
}

std::vector<Vertex> wiresAbove(const PointSource& src, const WireTpl& T, const std::vector<Station>& st, double maxUp, double side)
{
	std::vector<Vertex> out;
	if (st.size() < 2)
		return out;
	struct Hit
	{
		double x, y;
		size_t k;
		float conf;
	};
	std::vector<std::vector<Hit>> per; // per sampled place
	double acc = 1e9;
	const double halfY = 0.5 * (maxUp - 0.3);
	for (size_t k = 0; k < st.size(); ++k)
	{
		if (k)
			acc += sideStep(st[k - 1].pos, st[k].pos);
		if (acc < 5.0 || st[k].bridged)
			continue;
		acc = 0;
		Vertex h, v;
		const Vertex c = add(st[k].pos, Vertex{0, 0, 0.5 * (0.3 + maxUp)});
		WireTpl W = T;
		const std::vector<P2w> q0 = wireSection(src, W, c, st[k].dir, side + 0.1, h, v, halfY + 0.1);
		std::vector<P2w> q;
		for (const auto& p : q0)
			if (std::fabs(p[0]) <= side && p[1] >= -halfY && p[1] <= halfY)
				q.push_back(p);
		std::vector<Hit> hs;
		if (q.size() >= 3)
			for (const auto& m : wireModes(q, W, side + halfY, 48))
				if (m.conf >= 0.5 && std::fabs(m.x) <= side)
					hs.push_back({m.x, m.y + 0.5 * (0.3 + maxUp), k, m.conf});
		per.push_back(hs);
	}
	if (per.size() < 3)
		return out;
	// candidates: hits agreeing (within 0.3 m across, 0.4 m in height) over the places
	struct Cand
	{
		double x, y;
		int n;
		Hit best;
	};
	std::vector<Cand> cs;
	for (const auto& hs : per)
		for (const auto& h : hs)
		{
			Cand* c = nullptr;
			for (auto& e : cs)
				if (std::fabs(e.x - h.x) < 0.3 && std::fabs(e.y - h.y) < 0.4)
					c = &e;
			if (!c)
			{
				cs.push_back({h.x, h.y, 0, h});
				c = &cs.back();
			}
			c->x = (c->x * c->n + h.x) / (c->n + 1);
			c->y = (c->y * c->n + h.y) / (c->n + 1);
			++c->n;
			if (std::hypot(h.x - c->x, h.y - c->y) < std::hypot(c->best.x - c->x, c->best.y - c->y))
				c->best = h;
		}
	std::sort(cs.begin(), cs.end(), [](const Cand& a, const Cand& b) { return a.n > b.n; });
	for (const auto& c : cs)
	{
		if (c.n < 3 || double(c.n) < 0.3 * double(per.size()))
			continue;
		Vertex hh, vv;
		edgecore::sectionFrame(st[c.best.k].dir, hh, vv);
		out.push_back(add(st[c.best.k].pos, add(mul(hh, c.best.x), mul(vv, c.best.y))));
		if (out.size() >= 4)
			break;
	}
	return out;
}

WireFork wireFork(const PointSource& src, const WireTpl& T, const std::vector<Station>& st, bool atFront)
{
	WireFork F;
	if (st.size() < 2)
		return F;
	const Station& E = atFront ? st.back() : st.front();
	// the direction out of the end: over the last ~3 m
	Vertex ref = E.pos;
	{
		double a = 0;
		for (size_t j = 1; j < st.size() && a < 3.0; ++j)
		{
			const Station& s = atFront ? st[st.size() - 1 - j] : st[j];
			a += sideStep(s.pos, ref);
			ref = s.pos;
		}
	}
	Vertex d = sub(E.pos, ref);
	if (norm(d) < 0.3)
		d = atFront ? E.dir : mul(E.dir, -1);
	d = unit(d);
	F.at = E.pos;
	Vertex h, v;
	edgecore::sectionFrame(d, h, v);
	// conductors in sections every metre ahead (2..12 m), 1.5 m to either side, 0.6 m up and down
	struct Tr
	{
		std::vector<std::array<double, 3>> p; // s, x, y
	};
	std::vector<Tr> tracks;
	WireTpl W = T;
	for (double sAhead = 1.0; sAhead <= 12.01; sAhead += 1.0)
	{
		const Vertex c = add(E.pos, mul(d, sAhead));
		Vertex hh, vv;
		// up to 1.5 m up: a wire leaving to its anchor rises steeply
		const auto q = wireSection(src, W, c, d, 1.6, hh, vv, 1.6);
		std::vector<WireMode> ms;
		if (q.size() >= 3)
			for (const auto& m : wireModes(q, W, 2.2, 64))
				if (m.conf >= 0.5 && m.core >= 3 && m.y >= -1.0 && m.y <= 1.5 && std::fabs(m.x) <= 1.5)
					ms.push_back(m);
		std::vector<char> used(ms.size(), 0);
		for (auto& t : tracks)
		{
			// the track's expected place: straight on from its last two points
			const auto& a = t.p.back();
			double ex = a[1], ey = a[2];
			if (t.p.size() >= 2)
			{
				const auto& b = t.p[t.p.size() - 2];
				const double r = (sAhead - a[0]) / std::max(1e-9, a[0] - b[0]);
				ex += r * (a[1] - b[1]), ey += r * (a[2] - b[2]);
			}
			int best = -1;
			double bd = 0.25 + 0.1 * (sAhead - a[0]);
			for (size_t i = 0; i < ms.size(); ++i)
			{
				const double dd = std::hypot(ms[i].x - ex, ms[i].y - ey);
				if (!used[i] && dd < bd)
					bd = dd, best = int(i);
			}
			if (best >= 0)
			{
				used[size_t(best)] = 1;
				t.p.push_back({sAhead, ms[size_t(best)].x, ms[size_t(best)].y});
			}
		}
		// new tracks only near the end (a fork starts there)
		if (sAhead <= 3.01)
			for (size_t i = 0; i < ms.size(); ++i)
				if (!used[i] && std::hypot(ms[i].x, ms[i].y) <= 0.6 + 0.2 * sAhead)
				{
					// from the wire's end when it starts there (a split), else on its own
					if (std::hypot(ms[i].x, ms[i].y) <= 0.08 * sAhead + 0.03)
						tracks.push_back({{{0.0, 0.0, 0.0}, {sAhead, ms[i].x, ms[i].y}}});
					else
						tracks.push_back({{{sAhead, ms[i].x, ms[i].y}}});
				}
	}
	// the same conductor found twice: the longer track stays
	std::sort(tracks.begin(), tracks.end(), [](const Tr& a, const Tr& b) { return a.p.size() > b.p.size(); });
	std::vector<Tr> kept;
	for (const auto& t : tracks)
	{
		bool dup = false;
		for (const auto& k : kept)
		{
			int same = 0, all = 0;
			for (const auto& a : t.p)
			{
				if (a[0] <= 0)
					continue;
				++all;
				for (const auto& b : k.p)
					if (std::fabs(a[0] - b[0]) < 0.1 && std::hypot(a[1] - b[1], a[2] - b[2]) < 0.1)
					{
						++same;
						break;
					}
			}
			dup = dup || 2 * same > all;
		}
		if (!dup)
			kept.push_back(t);
	}
	for (const auto& t : kept)
	{
		if (t.p.size() < 5)
			continue;
		WireBranch B;
		for (size_t i = t.p[0][0] > 0 ? 0 : 1; i < t.p.size(); ++i)
		{
			B.pts.push_back(add(E.pos, add(mul(d, t.p[i][0]), add(mul(h, t.p[i][1]), mul(v, t.p[i][2])))));
			B.along.push_back(t.p[i][0]);
		}
		// its own direction: a straight line through its points (in plan against the wire, + = left)
		{
			double sa = 0, sl = 0, saa = 0, sal = 0;
			const double m = double(B.pts.size());
			for (size_t i = 0; i < B.pts.size(); ++i)
			{
				const Vertex w = sub(B.pts[i], E.pos);
				const double a = d[0] * w[0] + d[1] * w[1], l = d[0] * w[1] - d[1] * w[0];
				sa += a, sl += l, saa += a * a, sal += a * l;
			}
			const double den = m * saa - sa * sa;
			const double slope = den > 1e-9 ? (m * sal - sa * sl) / den : 0.0;
			B.turnDeg = std::atan(slope) * 180.0 / kPi;
		}
		B.rise = B.pts.back()[2] - E.pos[2];
		{
			// its grade: height against the distance along
			double sa = 0, sz = 0, saa = 0, saz = 0;
			const double m = double(B.pts.size());
			for (size_t i = 0; i < B.pts.size(); ++i)
			{
				const double a = B.along[i], z = B.pts[i][2] - E.pos[2];
				sa += a, sz += z, saa += a * a, saz += a * z;
			}
			const double den = m * saa - sa * sa;
			B.gradeDeg = den > 1e-9 ? std::atan((m * saz - sa * sz) / den) * 180.0 / kPi : 0.0;
		}
		F.branches.push_back(B);
	}
	std::sort(F.branches.begin(), F.branches.end(), [](const WireBranch& a, const WireBranch& b) { return std::fabs(a.turnDeg) < std::fabs(b.turnDeg); });
	if (F.branches.size() >= 2)
	{
		// in space: the turn in plan and the grade of each
		auto vec = [](const WireBranch& b) {
			const double t = b.turnDeg * kPi / 180, g = b.gradeDeg * kPi / 180;
			return Vertex{std::cos(g) * std::cos(t), std::cos(g) * std::sin(t), std::sin(g)};
		};
		F.angleDeg = std::acos(std::clamp(dot(vec(F.branches[0]), vec(F.branches[1])), -1.0, 1.0)) * 180.0 / kPi;
	}
	// a crossing: the other conductor was beside the wire behind the end too (a split starts at the end)
	int behind = 0, tried = 0;
	for (double sB = 2.0; sB <= 6.01; sB += 2.0)
	{
		const Vertex c = sub(E.pos, mul(d, sB));
		Vertex hh, vv;
		const auto q = wireSection(src, W, c, d, 1.6, hh, vv, 0.7);
		if (q.size() < 3)
			continue;
		++tried;
		for (const auto& m : wireModes(q, W, 2.0, 48))
			if (m.conf >= 0.5 && m.core >= 3 && std::hypot(m.x, m.y) > std::max(0.06, 2.5 * T.radius) && std::fabs(m.y) <= 0.6 && std::fabs(m.x) <= 1.5)
			{
				++behind;
				break;
			}
	}
	F.crossing = tried >= 2 && behind >= tried - 1 && F.branches.size() >= 2;
	return F;
}

bool takeWireBranch(const PointSource& src, WireTpl& T, std::vector<Station>& st, bool atFront, const WireFork& F, int branch, bool mid,
                    const WireParams& wp, std::string& why)
{
	if (st.empty() || F.branches.empty())
	{
		why = "no branch";
		return false;
	}
	std::vector<Vertex> path;
	if (mid && F.branches.size() >= 2)
	{
		// the middle of the two while they are within 0.6 m of each other, then on along the first
		const WireBranch &A = F.branches[0], &B = F.branches[1];
		bool together = true;
		for (size_t i = 0; i < A.pts.size(); ++i)
		{
			const Vertex* b = nullptr;
			for (size_t j = 0; j < B.pts.size(); ++j)
				if (std::fabs(B.along[j] - A.along[i]) < 0.3)
					b = &B.pts[j];
			if (together && b && norm(sub(*b, A.pts[i])) <= 0.6)
				path.push_back(mul(add(A.pts[i], *b), 0.5));
			else
			{
				together = false;
				path.push_back(A.pts[i]);
			}
		}
	}
	else
	{
		const size_t b = size_t(std::clamp(branch, 0, int(F.branches.size()) - 1));
		path = F.branches[b].pts;
	}
	if (path.empty())
	{
		why = "no branch";
		return false;
	}
	if (T.memory)
		(atFront ? st.back() : st.front()).kink = true;
	const Station E = atFront ? st.back() : st.front();
	std::vector<Station> add2;
	Vertex prev = E.pos;
	for (const Vertex& q : path)
	{
		Station s;
		s.pos = q;
		s.conf = 1;
		s.piece = E.piece;
		const Vertex dd = unit(sub(q, prev));
		s.dir = atFront ? dd : mul(dd, -1);
		s.manual = true;
		add2.push_back(s);
		prev = q;
	}
	if (atFront)
		st.insert(st.end(), add2.begin(), add2.end());
	else
		st.insert(st.begin(), add2.rbegin(), add2.rend());
	renumber(st);
	// on along it: forks muted until the wire is alone again; through the middle while both are there
	T.forkMuted = true, T.otherRun = 0, T.aloneRun = 0, T.mid = false;
	std::string w2;
	if (!advanceWire(src, T, st, atFront, wp, w2))
		why = w2.empty() ? "end" : w2;
	else
		why = w2;
	return true;
}

namespace
{
//! a circle through 2D points (algebraic fit): centre, radius, rms of the distances to it, the arc it covers
struct Circle
{
	double cx = 0, cy = 0, r = 0, rms = 1e9, arcDeg = 0;
	bool ok = false;
};
Circle fitCircle(const std::vector<P2w>& q)
{
	Circle C;
	if (q.size() < 6)
		return C;
	double mx = 0, my = 0;
	for (const auto& p : q)
		mx += p[0], my += p[1];
	mx /= double(q.size()), my /= double(q.size());
	// Kasa: x^2 + y^2 + D x + E y + F = 0, in coordinates about the mean
	double S[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, Y[3] = {0, 0, 0};
	for (const auto& p : q)
	{
		const double x = p[0] - mx, y = p[1] - my, w = -(x * x + y * y);
		const double v[3] = {x, y, 1};
		for (int i = 0; i < 3; ++i)
		{
			for (int j = 0; j < 3; ++j)
				S[i][j] += v[i] * v[j];
			Y[i] += v[i] * w;
		}
	}
	auto det3 = [](const double M[3][3]) {
		return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
	};
	const double D = det3(S);
	if (std::fabs(D) < 1e-15)
		return C;
	double sol[3];
	for (int k = 0; k < 3; ++k)
	{
		double M[3][3];
		for (int i = 0; i < 3; ++i)
			for (int j = 0; j < 3; ++j)
				M[i][j] = j == k ? Y[i] : S[i][j];
		sol[k] = det3(M) / D;
	}
	const double cx = -sol[0] / 2, cy = -sol[1] / 2, r2 = cx * cx + cy * cy - sol[2];
	if (r2 <= 0)
		return C;
	C.cx = cx + mx, C.cy = cy + my, C.r = std::sqrt(r2);
	double ss = 0;
	std::vector<double> ang;
	for (const auto& p : q)
	{
		const double d = std::hypot(p[0] - C.cx, p[1] - C.cy) - C.r;
		ss += d * d;
		ang.push_back(std::atan2(p[1] - C.cy, p[0] - C.cx));
	}
	C.rms = std::sqrt(ss / double(q.size()));
	// the arc covered: 360 minus the largest gap between the angles
	std::sort(ang.begin(), ang.end());
	double gap = ang.front() + 2 * kPi - ang.back();
	for (size_t i = 1; i < ang.size(); ++i)
		gap = std::max(gap, ang[i] - ang[i - 1]);
	C.arcDeg = (2 * kPi - gap) * 180.0 / kPi;
	C.ok = true;
	return C;
}

bool roundSection(const Circle& C)
{
	// (a square's points sit on a circle within ~ 0.1 r: a lattice is not taken for a round pole)
	return C.ok && C.r >= 0.06 && C.r <= 0.4 && C.rms <= std::max(0.01, 0.045 * C.r) && C.arcDeg >= 70;
}

//! a cross-section of a structure (points in plan): its kind, centre and size
struct PoleSection
{
	int kind = Pole::OTHER;
	double cx = 0, cy = 0;
	double cx2 = 0, cy2 = 0; //!< double: the second circle
	double d = 0;            //!< round: diameter
	double a = 0, b = 0;     //!< lattice / other: sides of its rectangle
	double ext = 0;
};
PoleSection classifySection(const std::vector<P2w>& q)
{
	PoleSection S;
	if (q.empty())
		return S;
	// the rectangle: oriented by the dominant direction of the point pairs (mod 90 deg), its bounds in that frame
	double best = 0, bestScore = -1;
	for (int k = 0; k < 18; ++k)
	{
		const double th = k * 5.0 * kPi / 180;
		const double c = std::cos(th), sn = std::sin(th);
		double u0 = 1e300, u1 = -1e300, v0 = 1e300, v1 = -1e300;
		for (const auto& p : q)
		{
			const double u = c * p[0] + sn * p[1], v = -sn * p[0] + c * p[1];
			u0 = std::min(u0, u), u1 = std::max(u1, u), v0 = std::min(v0, v), v1 = std::max(v1, v);
		}
		const double score = -(u1 - u0) * (v1 - v0); // the smallest box
		if (bestScore < -1e299 || score > bestScore || k == 0)
			if (k == 0 || score > bestScore)
				bestScore = score, best = th;
	}
	const double c = std::cos(best), sn = std::sin(best);
	double u0 = 1e300, u1 = -1e300, v0 = 1e300, v1 = -1e300;
	for (const auto& p : q)
	{
		const double u = c * p[0] + sn * p[1], v = -sn * p[0] + c * p[1];
		u0 = std::min(u0, u), u1 = std::max(u1, u), v0 = std::min(v0, v), v1 = std::max(v1, v);
	}
	S.a = u1 - u0, S.b = v1 - v0;
	S.ext = std::max(S.a, S.b);
	{
		const double uc = 0.5 * (u0 + u1), vc = 0.5 * (v0 + v1);
		S.cx = c * uc - sn * vc, S.cy = sn * uc + c * vc;
	}
	// round: a circle through the points (its centre is the pole's even if the scanner saw one side only)
	const Circle C = fitCircle(q);
	if (roundSection(C))
	{
		S.kind = Pole::ROUND, S.cx = C.cx, S.cy = C.cy, S.d = 2 * C.r;
		return S;
	}
	// double round: split along the long side at the widest gap, a circle each
	if (S.ext >= 0.3 && S.ext <= 2.0 && q.size() >= 12)
	{
		const bool alongU = S.a >= S.b;
		std::vector<std::pair<double, size_t>> t;
		for (size_t i = 0; i < q.size(); ++i)
			t.push_back({alongU ? c * q[i][0] + sn * q[i][1] : -sn * q[i][0] + c * q[i][1], i});
		std::sort(t.begin(), t.end());
		size_t cut = t.size() / 2;
		double g = 0;
		for (size_t i = t.size() / 5; i + 1 < t.size() - t.size() / 5; ++i)
			if (t[i + 1].first - t[i].first > g)
				g = t[i + 1].first - t[i].first, cut = i + 1;
		std::vector<P2w> A, B;
		for (size_t i = 0; i < t.size(); ++i)
			(i < cut ? A : B).push_back(q[t[i].second]);
		const Circle CA = fitCircle(A), CB = fitCircle(B);
		if (roundSection(CA) && roundSection(CB) && std::hypot(CA.cx - CB.cx, CA.cy - CB.cy) > CA.r + CB.r - 0.02 &&
		    std::max(CA.r, CB.r) < 1.6 * std::min(CA.r, CB.r))
		{
			S.kind = Pole::DOUBLE_ROUND;
			S.cx = CA.cx, S.cy = CA.cy, S.cx2 = CB.cx, S.cy2 = CB.cy;
			S.d = CA.r + CB.r;
			return S;
		}
	}
	// lattice: a box 0.25..1.6 m with its inside (mostly) empty
	if (S.ext >= 0.25 && S.ext <= 1.6 && std::min(S.a, S.b) >= 0.2)
	{
		int inside = 0;
		const double uc = 0.5 * (u0 + u1), vc = 0.5 * (v0 + v1);
		for (const auto& p : q)
		{
			const double u = c * p[0] + sn * p[1], v = -sn * p[0] + c * p[1];
			if (std::fabs(u - uc) < 0.3 * S.a && std::fabs(v - vc) < 0.3 * S.b)
				++inside;
		}
		if (inside < 0.1 * double(q.size()))
		{
			S.kind = Pole::LATTICE;
			return S;
		}
	}
	return S;
}

//! the points of a structure's cross-section at height z (+-dz) within rad of (cx, cy)
std::vector<P2w> sectionAt(const PointSource& src, double cx, double cy, double z, double rad, double dz)
{
	std::vector<edgecore::TracePt> q;
	src.query({cx, cy, z}, std::hypot(rad, dz), q);
	std::vector<P2w> out;
	for (const edgecore::TracePt& p : q)
		if (std::hypot(p.x - cx, p.y - cy) <= rad && std::fabs(p.z - z) <= dz)
			out.push_back({p.x, p.y});
	return out;
}
} // namespace

bool portalAt(const PointSource& src, const Vertex& sup, const Vertex& wireDir, Portal& out)
{
	Vertex t = wireDir;
	t[2] = 0;
	if (norm(t) < 1e-6)
		return false;
	t = unit(t);
	const Vertex hl = {-t[1], t[0], 0}; // across, in plan
	// points above the wire within 0.6 m along it: occupancy in (across, height) cells of 0.25 m
	// the points above the wire across it: small spheres along the line (one big sphere would bring the ground)
	std::vector<edgecore::TracePt> pts;
	{
		std::vector<edgecore::TracePt> q;
		for (double xa = -15.0; xa <= 15.01; xa += 1.0)
			for (double zc : {1.25, 3.15, 5.05})
			{
				q.clear();
				src.query(add(add(sup, mul(hl, xa)), Vertex{0, 0, zc}), std::sqrt(0.5 * 0.5 + 0.6 * 0.6 + 0.95 * 0.95) + 0.01, q);
				pts.insert(pts.end(), q.begin(), q.end());
			}
	}
	const double cell = 0.25, reachX = 15.0;
	const int nx = int(2 * reachX / cell), nz = int(6.0 / cell);
	std::vector<char> occ(size_t(nx * nz), 0);
	std::vector<float> zTop(size_t(nx * nz), -1e30f);
	for (const auto& p : pts)
	{
		const Vertex r = {p.x - sup[0], p.y - sup[1], p.z - sup[2]};
		if (std::fabs(dot(r, t)) > 0.6 || r[2] < 0.3 || r[2] >= 6.0)
			continue;
		const int ix = int(std::floor((dot(r, hl) + reachX) / cell)), iz = int(std::floor(r[2] / cell));
		if (ix >= 0 && ix < nx && iz >= 0 && iz < nz)
			occ[size_t(iz * nx + ix)] = 1, zTop[size_t(iz * nx + ix)] = std::max(zTop[size_t(iz * nx + ix)], float(p.z));
	}
	// the beam: the height band with the longest run across over the wire (gaps up to 0.75 m bridged)
	// (from 1.2 m above the wire: below are the cantilevers and registration arms along the wire's height)
	struct Run
	{
		int iz, a, b;
	};
	std::vector<Run> runs;
	for (int iz = int(1.2 / cell); iz + 1 < nz; ++iz)
	{
		auto at = [&](int ix) { return occ[size_t(iz * nx + ix)] || occ[size_t((iz + 1) * nx + ix)]; };
		const int x0 = nx / 2;
		// grow from the wire both ways
		int a = -1;
		for (int ix = x0 - 6; ix <= x0 + 6; ++ix)
			if (at(ix))
			{
				a = ix;
				break;
			}
		if (a < 0)
			continue;
		int lo = a, hi = a, gap = 0;
		for (int ix = a; ix < nx; ++ix)
			if (at(ix))
				hi = ix, gap = 0;
			else if (++gap > 3)
				break;
		gap = 0;
		for (int ix = a; ix >= 0; --ix)
			if (at(ix))
				lo = ix, gap = 0;
			else if (++gap > 3)
				break;
		runs.push_back({iz, lo, hi});
	}
	// the highest of the longest ones (a frame has its beam on top)
	int longest = 0;
	for (const Run& r : runs)
		longest = std::max(longest, r.b - r.a);
	int bz = -1, ba = 0, bb = 0;
	for (const Run& r : runs)
		if (r.b - r.a >= 0.9 * longest)
			bz = r.iz, ba = r.a, bb = r.b;
	if (bz < 0 || (bb - ba + 1) * cell < 5.0)
		return false;
	// its bottom row: down through the rows as long as they span it too
	while (bz > int(1.2 / cell))
	{
		int n = 0;
		for (int ix = ba; ix <= bb; ++ix)
			n += occ[size_t((bz - 1) * nx + ix)];
		if (2 * n < bb - ba + 1)
			break;
		--bz;
	}
	// its top: up through the rows occupied over at least half the run
	double beamZ = sup[2] + (bz + 1) * cell;
	bool inBeam = false;
	for (int iz = bz; iz < nz; ++iz)
	{
		int n = 0;
		float zt = -1e30f;
		for (int ix = ba; ix <= bb; ++ix)
			if (occ[size_t(iz * nx + ix)])
				++n, zt = std::max(zt, zTop[size_t(iz * nx + ix)]);
		if (2 * n < bb - ba + 1)
		{
			if (inBeam || iz > bz + 1)
				break;
			continue;
		}
		inBeam = true;
		beamZ = zt;
	}
	// a leg near each end of the beam: a column from below the beam down to the ground
	auto leg = [&](int ixEnd, int towards, Vertex& foot, Vertex& top) {
		double bestH = 0;
		bool ok = false;
		for (int k = 0; k <= 6; ++k)
		{
			const double xa = (ixEnd + towards * k + 0.5) * cell - reachX;
			const Vertex c = add(sup, mul(hl, xa));
			double zLow = 1e300;
			int empty = 0, filled = 0, total = 0;
			for (double z = beamZ - 0.3; z > beamZ - 25; z -= 0.4)
			{
				std::vector<edgecore::TracePt> q;
				src.query({c[0], c[1], z}, 0.45, q);
				bool any = false;
				for (const auto& p : q)
				{
					const Vertex r = {p.x - c[0], p.y - c[1], 0};
					if (std::fabs(dot(r, t)) <= 0.6 && std::fabs(dot(r, hl)) <= 0.2 && std::fabs(p.z - z) <= 0.2)
						any = true, zLow = std::min(zLow, double(p.z));
				}
				++total;
				if (any)
					++filled, empty = 0;
				else if (++empty >= 4)
					break;
			}
			if (zLow > 1e299)
				continue;
			const double H = beamZ - zLow;
			if (H >= 4.0 && double(filled) / total >= 0.6 && H > bestH)
			{
				bestH = H, ok = true;
				foot = {c[0], c[1], zLow};
				top = {c[0], c[1], beamZ};
			}
		}
		return ok;
	};
	Portal P;
	if (!leg(ba, +1, P.footA, P.topA) || !leg(bb, -1, P.footB, P.topB))
		return false;
	P.span = sideStep(P.footA, P.footB);
	P.height = beamZ - std::min(P.footA[2], P.footB[2]);
	if (P.span < 4.0)
		return false;
	// the legs: what they are (round, lattice...) and where exactly (the centre of the cross-section)
	auto legKind = [&](Vertex& foot, Vertex& top) {
		const double z = std::min(foot[2] + 2.5, 0.5 * (foot[2] + top[2]));
		const PoleSection T = classifySection(sectionAt(src, foot[0], foot[1], z, 0.9, 0.5));
		if (T.kind != Pole::OTHER || T.ext > 0)
		{
			const double cx = T.kind == Pole::DOUBLE_ROUND ? 0.5 * (T.cx + T.cx2) : T.cx, cy = T.kind == Pole::DOUBLE_ROUND ? 0.5 * (T.cy + T.cy2) : T.cy;
			if (std::hypot(cx - foot[0], cy - foot[1]) < 0.9)
				foot[0] = top[0] = cx, foot[1] = top[1] = cy;
		}
		return T.kind;
	};
	P.kindA = legKind(P.footA, P.topA);
	P.kindB = legKind(P.footB, P.topB);
	P.span = sideStep(P.footA, P.footB);
	out = P;
	return true;
}


const char* poleKindName(int kind)
{
	switch (kind)
	{
	case Pole::ROUND:
		return "okrúhly betónový";
	case Pole::LATTICE:
		return "mrežový";
	case Pole::DOUBLE_ROUND:
		return "dvojitý okrúhly";
	default:
		return "iný";
	}
}

namespace
{
struct SlabPt
{
	double x, y;
	float zc; //!< the slice's centre height there (2.5 m below the wire)
};

//! the slice points (zc +- 1 m) within `reach` of (cx, cy), from small spheres over 2 m cells (a big sphere would
//! bring millions of ground points); cells already done are skipped
void addSlab(const PointSource& src, double cx, double cy, double zc, double reach, std::set<std::pair<long long, long long>>& done, std::vector<SlabPt>& out)
{
	const double a = 2.0, r = std::sqrt(2 * 1.0 * 1.0 + 1.0 * 1.0) + 0.01;
	const long long i0 = (long long)std::floor((cx - reach) / a), i1 = (long long)std::floor((cx + reach) / a);
	const long long j0 = (long long)std::floor((cy - reach) / a), j1 = (long long)std::floor((cy + reach) / a);
	std::vector<edgecore::TracePt> q;
	for (long long i = i0; i <= i1; ++i)
		for (long long j = j0; j <= j1; ++j)
		{
			const double x0 = double(i) * a, y0 = double(j) * a;
			// the cell touches the disc?
			const double nx = std::clamp(cx, x0, x0 + a), ny = std::clamp(cy, y0, y0 + a);
			if (std::hypot(nx - cx, ny - cy) > reach || !done.insert({i, j}).second)
				continue;
			q.clear();
			src.query({x0 + 0.5 * a, y0 + 0.5 * a, zc}, r, q);
			for (const edgecore::TracePt& p : q)
				if (p.x >= x0 && p.x < x0 + a && p.y >= y0 && p.y < y0 + a && std::fabs(p.z - zc) <= 1.0)
					out.push_back({p.x, p.y, float(zc)});
		}
}

std::vector<Pole> polesFromSlab(const PointSource& src, const std::vector<SlabPt>& pts, const std::vector<Vertex>& skip)
{
	std::vector<Pole> out;
	const double cell = 0.1;
	auto key = [cell](double x, double y) {
		return std::make_pair((long long)std::floor(x / cell), (long long)std::floor(y / cell));
	};
	// cells -> index; connected groups (one empty cell bridged: a lattice is open)
	std::map<std::pair<long long, long long>, int> cellIdx;
	std::vector<std::pair<long long, long long>> cells;
	for (const SlabPt& p : pts)
	{
		const auto k = key(p.x, p.y);
		if (cellIdx.emplace(k, int(cells.size())).second)
			cells.push_back(k);
	}
	std::vector<int> grp(cells.size(), -1);
	int ng = 0;
	for (size_t i = 0; i < cells.size(); ++i)
	{
		if (grp[i] >= 0)
			continue;
		std::vector<size_t> stack{i};
		grp[i] = ng;
		while (!stack.empty())
		{
			const size_t u = stack.back();
			stack.pop_back();
			for (int ox = -2; ox <= 2; ++ox)
				for (int oy = -2; oy <= 2; ++oy)
				{
					auto it = cellIdx.find({cells[u].first + ox, cells[u].second + oy});
					if (it != cellIdx.end() && grp[size_t(it->second)] < 0)
						grp[size_t(it->second)] = ng, stack.push_back(size_t(it->second));
				}
		}
		++ng;
	}
	std::vector<std::vector<P2w>> gpts(static_cast<size_t>(ng));
	std::vector<double> gzc(static_cast<size_t>(ng), 0);
	for (const SlabPt& p : pts)
	{
		const int g = grp[size_t(cellIdx[key(p.x, p.y)])];
		gpts[size_t(g)].push_back({p.x, p.y});
		gzc[size_t(g)] = p.zc;
	}
	// a lattice mast with sparse bracing falls apart into its corners: neighbouring small groups whose union is a
	// hollow box up to 1.6 m become one
	{
		std::vector<PoleSection> gs(gpts.size());
		std::vector<std::array<double, 2>> gc(gpts.size(), {0, 0});
		for (size_t g = 0; g < gpts.size(); ++g)
			if (gpts[g].size() >= 3 && gpts[g].size() < 200000)
			{
				gs[g] = classifySection(gpts[g]);
				for (const auto& q : gpts[g])
					gc[g][0] += q[0], gc[g][1] += q[1];
				gc[g][0] /= double(gpts[g].size()), gc[g][1] /= double(gpts[g].size());
			}
			else
				gs[g].ext = 1e9;
		for (size_t g = 0; g < gpts.size(); ++g)
		{
			if (gpts[g].size() < 3 || gs[g].ext > 1.0 || gs[g].kind == Pole::ROUND)
				continue;
			for (size_t h = 0; h < gpts.size(); ++h)
			{
				if (h == g || gpts[h].size() < 3 || gs[h].ext > 1.0 || gs[h].kind == Pole::ROUND || std::hypot(gc[g][0] - gc[h][0], gc[g][1] - gc[h][1]) > 1.6)
					continue;
				std::vector<P2w> u = gpts[g];
				u.insert(u.end(), gpts[h].begin(), gpts[h].end());
				const PoleSection U = classifySection(u);
				if (U.kind == Pole::LATTICE && U.ext <= 1.6)
				{
					gpts[g] = std::move(u);
					gpts[h].clear();
					gs[g] = U;
					h = size_t(-1); // again: more corners may join
				}
			}
		}
	}
	for (size_t g = 0; g < gpts.size(); ++g)
	{
		const std::vector<P2w>& gp = gpts[g];
		if (gp.size() < 6)
			continue;
		{
			// too wide (a tree crown, a wall): a quick extent check before classifying
			double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
			for (const auto& q : gp)
				x0 = std::min(x0, q[0]), x1 = std::max(x1, q[0]), y0 = std::min(y0, q[1]), y1 = std::max(y1, q[1]);
			if (std::max(x1 - x0, y1 - y0) > 2.0)
				continue;
		}
		const PoleSection Sx = classifySection(gp);
		if (Sx.ext > 2.0)
			continue;
		{
			bool known = false;
			for (const Vertex& k : skip)
				known = known || std::hypot(k[0] - Sx.cx, k[1] - Sx.cy) < 0.8;
			if (known)
				continue;
		}
		const Vertex c = {Sx.cx, Sx.cy, gzc[g]};
		const double cx = Sx.cx, cy = Sx.cy;
		const double rad = Sx.kind == Pole::DOUBLE_ROUND ? 0.5 * std::hypot(Sx.cx2 - Sx.cx, Sx.cy2 - Sx.cy) + 0.5 * Sx.d + 0.1 : std::max(0.25, 0.5 * Sx.ext + 0.1);
		const double ccx = Sx.kind == Pole::DOUBLE_ROUND ? 0.5 * (Sx.cx + Sx.cx2) : cx, ccy = Sx.kind == Pole::DOUBLE_ROUND ? 0.5 * (Sx.cy + Sx.cy2) : cy;
		// the column (read once): occupied every 0.4 m from the slice down to the ground and up to the top
		std::vector<edgecore::TracePt> col;
		src.queryColumn(ccx, ccy, rad, c[2] - 30.2, c[2] + 15.2, col);
		// 5 cm bins: the lowest point in each
		const double zb0 = c[2] - 30.2;
		std::vector<float> binMin(size_t(45.4 / 0.05) + 2, 1e30f);
		for (const edgecore::TracePt& p : col)
		{
			const long b = long((p.z - zb0) / 0.05);
			if (b >= 0 && size_t(b) < binMin.size())
				binMin[size_t(b)] = std::min(binMin[size_t(b)], p.z);
		}
		auto occupied = [&](double z, double& zMin) {
			bool any = false;
			const long b0 = long((z - 0.2 - zb0) / 0.05), b1 = long((z + 0.2 - zb0) / 0.05);
			for (long b = std::max(0L, b0); b <= b1 && size_t(b) < binMin.size(); ++b)
				if (binMin[size_t(b)] < 1e29f && std::fabs(binMin[size_t(b)] - z) <= 0.25)
					any = true, zMin = std::min(zMin, double(binMin[size_t(b)]));
			return any;
		};
		double zMin = 1e300, foot = c[2], top = c[2];
		{
			// quick: a pole reaches at least 1 m above the slice centre and goes on below it
			double t1 = 1e300, t2 = 1e300;
			if (!(occupied(c[2] + 0.8, t1) || occupied(c[2] + 1.0, t1)) || !(occupied(c[2] - 1.2, t2) || occupied(c[2] - 1.6, t2)))
				continue;
		}
		{
			// quick: a pole reaches at least 1 m above the slice centre and goes on below it
			double t1 = 1e300, t2 = 1e300;
			if (!(occupied(c[2] + 0.8, t1) || occupied(c[2] + 1.0, t1)) || !(occupied(c[2] - 1.2, t2) || occupied(c[2] - 1.6, t2)))
				continue;
		}
		int filled = 0, total = 0, emptyRun = 0;
		for (double z = c[2]; z > c[2] - 30; z -= 0.4)
		{
			++total;
			if (occupied(z, zMin))
				++filled, emptyRun = 0, foot = z;
			else if (++emptyRun >= 5)
				break;
		}
		emptyRun = 0;
		double dummy = 1e300;
		for (double z = c[2] + 0.4; z < c[2] + 15; z += 0.4)
		{
			++total;
			if (occupied(z, dummy))
				++filled, emptyRun = 0, top = z + 0.2;
			else if (++emptyRun >= 3)
				break;
		}
		Pole P;
		P.kind = Sx.kind;
		P.foot = {cx, cy, zMin < 1e299 ? std::min(zMin, foot) : foot};
		P.top = {cx, cy, top};
		if (Sx.kind == Pole::DOUBLE_ROUND)
			P.foot2 = {Sx.cx2, Sx.cy2, P.foot[2]}, P.diameter = Sx.d;
		else if (Sx.kind == Pole::ROUND)
			P.diameter = Sx.d;
		else
			P.sizeA = Sx.a, P.sizeB = Sx.b;
		if (Sx.kind != Pole::DOUBLE_ROUND)
		{
			// the axis: the centre of the cross-section (circle / box of the same kind) every 0.5 m from the foot up to
			// the slice (above it the cantilevers and fittings pull it aside), a straight line through them
			std::vector<std::array<double, 3>> cen;
			for (double z = P.foot[2] + 0.75; z <= c[2] + 0.75; z += 0.5)
			{
				std::vector<P2w> q;
				for (const edgecore::TracePt& p : col)
					if (std::fabs(p.z - z) <= 0.2)
						q.push_back({p.x, p.y});
				if (q.size() < 6)
					continue;
				const PoleSection T = classifySection(q);
				if (T.kind == Sx.kind && std::hypot(T.cx - cx, T.cy - cy) < 0.25)
					cen.push_back({z, T.cx, T.cy});
			}
			if (cen.size() >= 6 && cen.back()[0] - cen.front()[0] >= 2.0)
			{
				double sz = 0, sx = 0, sy = 0, szz = 0, szx = 0, szy = 0;
				for (const auto& e : cen)
					sz += e[0], sx += e[1], sy += e[2], szz += e[0] * e[0], szx += e[0] * e[1], szy += e[0] * e[2];
				const double n = double(cen.size()), den = n * szz - sz * sz;
				if (den > 1e-9)
				{
					double bx = (n * szx - sz * sx) / den, by = (n * szy - sz * sy) / den;
					const double ax = (sx - bx * sz) / n, ay = (sy - by * sz) / n;
					double rr = 0;
					for (const auto& e : cen)
						rr += std::pow(e[1] - ax - bx * e[0], 2) + std::pow(e[2] - ay - by * e[0], 2);
					// only a clean axis (the centres on a line within 2 cm)
					if (std::sqrt(rr / n) <= 0.02)
					{
						P.foot[0] = ax + bx * P.foot[2], P.foot[1] = ay + by * P.foot[2];
						P.top[0] = ax + bx * P.top[2], P.top[1] = ay + by * P.top[2];
						P.tilt = std::hypot(P.top[0] - P.foot[0], P.top[1] - P.foot[1]);
						P.tiltDir = std::atan2(P.top[1] - P.foot[1], P.top[0] - P.foot[0]);
					}
				}
			}
		}
		P.height = P.top[2] - P.foot[2];
		P.width = Sx.kind == Pole::ROUND ? Sx.d : Sx.ext;
		P.lattice = Sx.kind == Pole::LATTICE;
		P.fill = total ? double(filled) / total : 0;
		// a pole stands on the ground and reaches near the wire (2.5 m above the slice)
		if (P.height >= 4.0 && P.fill >= 0.6 && P.top[2] >= c[2] + 2.5 - 1.5)
			out.push_back(P);
	}
	// two round poles side by side (up to 1.2 m apart, alike): one double pole
	for (size_t i = 0; i < out.size(); ++i)
		for (size_t j = i + 1; j < out.size(); ++j)
		{
			Pole &A = out[i], &B = out[j];
			if (A.kind != Pole::ROUND || B.kind != Pole::ROUND)
				continue;
			const double d = std::hypot(A.foot[0] - B.foot[0], A.foot[1] - B.foot[1]);
			if (d <= 1.2 && d > 0.5 * (A.diameter + B.diameter) && std::max(A.diameter, B.diameter) < 1.6 * std::min(A.diameter, B.diameter) &&
			    std::fabs(A.height - B.height) < 2.0)
			{
				A.kind = Pole::DOUBLE_ROUND;
				A.foot2 = B.foot;
				A.diameter = 0.5 * (A.diameter + B.diameter);
				A.width = d + A.diameter;
				A.height = std::max(A.height, B.height);
				A.top[2] = std::max(A.top[2], B.top[2]);
				out.erase(out.begin() + std::ptrdiff_t(j));
				--j;
			}
		}
	return out;
}
} // namespace

std::vector<Pole> polesNear(const PointSource& src, const Vertex& at, double reach)
{
	return polesNearSkip(src, at, reach, {});
}

std::vector<Pole> polesNearSkip(const PointSource& src, const Vertex& at, double reach, const std::vector<Vertex>& skip)
{
	// a slice 1.5..3.5 m below the wire: poles, masts, portal legs cut there (trees too, but wide)
	std::set<std::pair<long long, long long>> done;
	std::vector<SlabPt> pts;
	addSlab(src, at[0], at[1], at[2] - 2.5, reach, done, pts);
	pts.erase(std::remove_if(pts.begin(), pts.end(), [&](const SlabPt& p) { return std::hypot(p.x - at[0], p.y - at[1]) > reach; }), pts.end());
	std::vector<Pole> out = polesFromSlab(src, pts, skip);
	std::sort(out.begin(), out.end(), [&](const Pole& a, const Pole& b) { return sideStep(a.foot, at) < sideStep(b.foot, at); });
	return out;
}

std::vector<WireMast> mastsAlong(const PointSource& src, const std::vector<Station>& st, double reach)
{
	std::vector<WireMast> out;
	if (st.size() < 2)
		return out;
	// the slice along the whole wire at once (each 2 m cell once), its structures
	std::vector<Pole> all;
	{
		std::set<std::pair<long long, long long>> done;
		std::vector<SlabPt> pts;
		double acc = 1e9;
		for (size_t k = 0; k < st.size(); ++k)
		{
			if (k)
				acc += sideStep(st[k - 1].pos, st[k].pos);
			if (acc < 2.0 && k + 1 != st.size())
				continue;
			acc = 0;
			addSlab(src, st[k].pos[0], st[k].pos[1], st[k].pos[2] - 2.5, reach, done, pts);
		}
		for (const Pole& P : polesFromSlab(src, pts, {}))
		{
			bool dup = false;
			for (const Pole& q : all)
				dup = dup || std::hypot(q.foot[0] - P.foot[0], q.foot[1] - P.foot[1]) < 0.6;
			if (!dup)
				all.push_back(P);
		}
	}
	for (const Pole& P : all)
	{
		// the nearest station in plan (not beyond the ends)
		size_t j = 0;
		double bd = 1e300;
		for (size_t k = 0; k < st.size(); ++k)
		{
			const double d = std::hypot(st[k].pos[0] - P.foot[0], st[k].pos[1] - P.foot[1]);
			if (d < bd)
				bd = d, j = k;
		}
		if (bd > reach)
			continue;
		const Vertex& W = st[j].pos;
		{
			// beyond an end of the wire: not its mast
			const Vertex d = st[j].dir;
			const double along = (P.foot[0] - W[0]) * d[0] + (P.foot[1] - W[1]) * d[1];
			if ((j == 0 && along < -2.0) || (j + 1 == st.size() && along > 2.0))
				continue;
		}
		WireMast M;
		M.pole = P;
		M.station = j;
		M.lateral = bd;
		// does it hold this wire? a portal beam over it with a leg here, or a cantilever / bracket: something
		// along the line from the mast to the wire, at the wire's height up to 2.5 m above it
		Portal Pt;
		if (portalAt(src, W, st[j].dir, Pt) &&
		    (std::hypot(Pt.footA[0] - P.foot[0], Pt.footA[1] - P.foot[1]) < 1.2 || std::hypot(Pt.footB[0] - P.foot[0], Pt.footB[1] - P.foot[1]) < 1.2))
			M.portal = true;
		else
		{
			int occ = 0, n = 0;
			const double L = bd;
			for (double t = 0.4; t <= L - 0.3; t += 0.25)
			{
				const double f = t / L;
				const double x = P.foot[0] + f * (W[0] - P.foot[0]), y = P.foot[1] + f * (W[1] - P.foot[1]);
				std::vector<edgecore::TracePt> q;
				src.query({x, y, W[2] + 1.0}, std::hypot(0.6, 1.7), q);
				bool any = false;
				for (const auto& p : q)
					if (std::hypot(p.x - x, p.y - y) <= 0.6 && p.z >= W[2] - 0.5 && p.z <= W[2] + 2.5)
						any = true;
				++n;
				occ += any;
			}
			if (n > 0 && occ < 0.7 * n)
				continue;
		}
		out.push_back(M);
	}
	std::sort(out.begin(), out.end(), [](const WireMast& a, const WireMast& b) { return a.station < b.station; });
	return out;
}

WireShape wireShapeMasts(const std::vector<Station>& st, const std::vector<WireMast>& masts)
{
	const WireShape K = wireShape(st);
	if (masts.empty())
		return K;
	std::vector<double> cum(st.size(), 0);
	for (size_t k = 1; k < st.size(); ++k)
		cum[k] = cum[k - 1] + sideStep(st[k - 1].pos, st[k].pos);
	std::vector<size_t> sup;
	for (const WireMast& M : masts)
		sup.push_back(M.station);
	for (size_t k : K.supports)
	{
		bool near = false;
		for (const WireMast& M : masts)
			near = near || std::fabs(cum[k] - cum[M.station]) < 4.0;
		if (!near)
			sup.push_back(k);
	}
	// two masts holding the wire at one place (a portal's legs, a mast each side): one support
	std::sort(sup.begin(), sup.end());
	std::vector<size_t> merged;
	for (size_t k : sup)
		if (merged.empty() || cum[k] - cum[merged.back()] >= 4.0)
			merged.push_back(k);
	return wireShapeWith(st, merged);
}

} // namespace v2
