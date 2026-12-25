#include "LineCore.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <thread>
#include <unordered_set>

namespace edgecore
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

inline double dot(const Vertex& a, const Vertex& b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline Vertex sub(const Vertex& a, const Vertex& b)
{
	return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline Vertex add(const Vertex& a, const Vertex& b)
{
	return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
inline Vertex mul(const Vertex& a, double s)
{
	return {a[0] * s, a[1] * s, a[2] * s};
}
inline Vertex cross(const Vertex& a, const Vertex& b)
{
	return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline double norm(const Vertex& a)
{
	return std::sqrt(dot(a, a));
}
inline Vertex unit(const Vertex& a)
{
	const double l = norm(a);
	return l > 0 ? mul(a, 1.0 / l) : Vertex{1, 0, 0};
}
inline double dist(const Vertex& a, const Vertex& b)
{
	return norm(sub(a, b));
}
inline double angleBetween(const Vertex& a, const Vertex& b)
{
	return std::acos(std::max(-1.0, std::min(1.0, dot(a, b))));
}

struct Frame
{
	Vertex t, h, v;
	explicit Frame(const Vertex& dir)
	{
		t = unit(dir);
		const Vertex ref = std::fabs(t[2]) < 0.95 ? Vertex{0, 0, 1} : Vertex{1, 0, 0};
		v = unit(sub(ref, mul(t, dot(ref, t))));
		h = cross(t, v);
	}
	Vertex at(const Vertex& c, double a, double b) const { return add(c, add(mul(h, a), mul(v, b))); }
};

//! weight of every channel in the combined score (colour = 3 channels sharing one weight)
std::vector<double> channelWeights(int flags)
{
	std::vector<double> w;
	if (flags & CH_GEOMETRY)
		w.push_back(1.0);
	if (flags & CH_INTENSITY)
		w.push_back(1.0);
	if (flags & CH_COLOR)
		w.insert(w.end(), {1.0 / 3, 1.0 / 3, 1.0 / 3});
	return w;
}

struct Raster
{
	int n = 0;
	float cell = 0.01f;
	std::vector<std::vector<float>> ch;
	size_t points = 0;
};

void blur(std::vector<float>& g, int n)
{
	const float k[5] = {0.06f, 0.24f, 0.40f, 0.24f, 0.06f};
	std::vector<float> tmp(g.size(), 0.f);
	for (int y = 0; y < n; ++y)
		for (int x = 0; x < n; ++x)
		{
			float s = 0;
			for (int d = -2; d <= 2; ++d)
				s += k[d + 2] * g[size_t(y) * size_t(n) + size_t(std::min(n - 1, std::max(0, x + d)))];
			tmp[size_t(y) * size_t(n) + size_t(x)] = s;
		}
	for (int y = 0; y < n; ++y)
		for (int x = 0; x < n; ++x)
		{
			float s = 0;
			for (int d = -2; d <= 2; ++d)
				s += k[d + 2] * tmp[size_t(std::min(n - 1, std::max(0, y + d))) * size_t(n) + size_t(x)];
			g[size_t(y) * size_t(n) + size_t(x)] = s;
		}
}

//! cross-section image(s) of the cloud across the line at `c` (slab of +-slabHalf along it); the
//! window is +-half across and +up / -down vertically (0 = +-half), in a square raster
Raster crossSection(const PointSource& src, const Vertex& c, const Frame& F, double slabHalf, double half, float cell, int flags, double up = 0,
                    double down = 0)
{
	Raster R;
	R.cell = cell;
	const double vUp = up > 0 ? up : half, vDown = down > 0 ? down : half;
	const double ext = std::max(half, std::max(vUp, vDown));
	const bool limited = up > 0 || down > 0;
	R.n = 2 * int(std::ceil(ext / cell)) + 1;
	const size_t nn = size_t(R.n) * size_t(R.n);
	std::vector<float> occ(nn, 0.f), si(nn, 0.f), sr(nn, 0.f), sg(nn, 0.f), sb(nn, 0.f);
	std::vector<TracePt> pts;
	src.query(c, std::sqrt(slabHalf * slabHalf + half * half + ext * ext) + cell, pts);
	const double c0 = double(R.n / 2);
	for (const TracePt& p : pts)
	{
		const Vertex q = {p.x - c[0], p.y - c[1], p.z - c[2]};
		if (std::fabs(dot(q, F.t)) > slabHalf)
			continue;
		if (limited)
		{
			const double qa = dot(q, F.h), qb = dot(q, F.v);
			if (std::fabs(qa) > half || qb > vUp || qb < -vDown)
				continue;
		}
		const double a = dot(q, F.h) / cell + c0, b = dot(q, F.v) / cell + c0;
		const int ia = int(std::floor(a)), ib = int(std::floor(b));
		if (ia < 0 || ib < 0 || ia + 1 >= R.n || ib + 1 >= R.n)
			continue;
		const float fa = float(a - ia), fb = float(b - ib);
		const size_t k[4] = {size_t(ib) * size_t(R.n) + size_t(ia), size_t(ib) * size_t(R.n) + size_t(ia + 1), size_t(ib + 1) * size_t(R.n) + size_t(ia),
		                     size_t(ib + 1) * size_t(R.n) + size_t(ia + 1)};
		const float w[4] = {(1 - fa) * (1 - fb), fa * (1 - fb), (1 - fa) * fb, fa * fb};
		for (int q4 = 0; q4 < 4; ++q4)
		{
			occ[k[q4]] += w[q4];
			si[k[q4]] += w[q4] * p.i;
			sr[k[q4]] += w[q4] * p.r;
			sg[k[q4]] += w[q4] * p.g;
			sb[k[q4]] += w[q4] * p.b;
		}
		++R.points;
	}
	blur(occ, R.n);
	// attribute images: blurred weighted mean, empty cells = mean of the observed ones (neutral)
	auto attr = [&](std::vector<float>& s) {
		blur(s, R.n);
		double m = 0, w = 0;
		for (size_t k = 0; k < nn; ++k)
			if (occ[k] > 1e-3f)
				m += s[k], w += occ[k];
		const float mean = w > 0 ? float(m / w) : 0.f;
		std::vector<float> out(nn);
		for (size_t k = 0; k < nn; ++k)
			out[k] = occ[k] > 0.05f ? s[k] / occ[k] : mean;
		return out;
	};
	if (flags & CH_GEOMETRY)
	{
		// density saturation: dense patches (close to the scanner) must not dominate the shape
		float mx = 0;
		for (float v : occ)
			mx = std::max(mx, v);
		std::vector<float> g(nn);
		for (size_t k = 0; k < nn; ++k)
			g[k] = mx > 0 ? std::sqrt(occ[k] / mx) : 0.f;
		R.ch.push_back(std::move(g));
	}
	if (flags & CH_INTENSITY)
		R.ch.push_back(attr(si));
	if (flags & CH_COLOR)
	{
		R.ch.push_back(attr(sr));
		R.ch.push_back(attr(sg));
		R.ch.push_back(attr(sb));
	}
	return R;
}

bool normalise(std::vector<float>& g)
{
	double s = 0, s2 = 0;
	for (float v : g)
		s += v;
	const double m = s / double(std::max<size_t>(1, g.size()));
	for (float& v : g)
	{
		v = float(v - m);
		s2 += double(v) * v;
	}
	if (s2 <= 1e-12)
		return false;
	const float inv = float(1.0 / std::sqrt(s2));
	for (float& v : g)
		v *= inv;
	return true;
}

struct Match
{
	double da = 0, db = 0;
	float score = -1;
	int ia = 0, ib = 0;
};

//! NCC map of template T (tn x tn, zero-mean unit-norm) over S (sn x sn) for all shifts
void nccMap(const std::vector<float>& T, int tn, const std::vector<float>& S, int sn, int x0s, int y0s, int maxShift, std::vector<float>& map, double weight,
            const std::vector<float>* Wm = nullptr)
{
	if (Wm && Wm->size() == T.size())
	{
		// weighted NCC: T = W * Tc (Tc centred with the weights, sum W Tc^2 = 1)
		const int w = 2 * maxShift + 1;
		double sumW = 0;
		for (float v : *Wm)
			sumW += v;
		for (int sy = 0; sy < w; ++sy)
			for (int sx = 0; sx < w; ++sx)
			{
				double cc = 0, sW = 0, sW2 = 0;
				for (int y = 0; y < tn; ++y)
				{
					const int yy = y0s + sy + y;
					if (yy < 0 || yy >= sn)
						continue;
					const float* tr = &T[size_t(y) * size_t(tn)];
					const float* wr = &(*Wm)[size_t(y) * size_t(tn)];
					const float* srow = &S[size_t(yy) * size_t(sn)];
					for (int x = 0; x < tn; ++x)
					{
						const int xx = x0s + sx + x;
						if (xx < 0 || xx >= sn)
							continue;
						const double s = srow[xx];
						cc += double(tr[x]) * s;
						sW += double(wr[x]) * s;
						sW2 += double(wr[x]) * s * s;
					}
				}
				const double varS = sW2 - sW * sW / sumW;
				map[size_t(sy) * size_t(w) + size_t(sx)] += float(varS > 1e-9 ? weight * cc / std::sqrt(varS) : 0.0);
			}
		return;
	}
	// integral images of the searched window
	const int wn = tn + 2 * maxShift;
	std::vector<double> I(size_t(wn + 1) * size_t(wn + 1), 0.0), I2(size_t(wn + 1) * size_t(wn + 1), 0.0);
	for (int y = 0; y < wn; ++y)
		for (int x = 0; x < wn; ++x)
		{
			const int sx = x0s + x, sy = y0s + y;
			const double v = (sx >= 0 && sy >= 0 && sx < sn && sy < sn) ? S[size_t(sy) * size_t(sn) + size_t(sx)] : 0.0;
			const size_t k = size_t(y + 1) * size_t(wn + 1) + size_t(x + 1);
			I[k] = v + I[k - 1] + I[k - size_t(wn + 1)] - I[k - size_t(wn + 1) - 1];
			I2[k] = v * v + I2[k - 1] + I2[k - size_t(wn + 1)] - I2[k - size_t(wn + 1) - 1];
		}
	auto rect = [&](const std::vector<double>& A, int x, int y) {
		const size_t W = size_t(wn + 1);
		return A[size_t(y + tn) * W + size_t(x + tn)] - A[size_t(y) * W + size_t(x + tn)] - A[size_t(y + tn) * W + size_t(x)] + A[size_t(y) * W + size_t(x)];
	};
	const double N = double(tn) * tn;
	const int w = 2 * maxShift + 1;
	for (int sy = 0; sy < w; ++sy)
		for (int sx = 0; sx < w; ++sx)
		{
			const double sum = rect(I, sx, sy), sum2 = rect(I2, sx, sy);
			const double var = sum2 - sum * sum / N;
			double s = 0;
			if (var > 1e-9)
			{
				double cc = 0;
				for (int y = 0; y < tn; ++y)
				{
					const int yy = y0s + sy + y;
					if (yy < 0 || yy >= sn)
						continue;
					const float* tr = &T[size_t(y) * size_t(tn)];
					for (int x = 0; x < tn; ++x)
					{
						const int xx = x0s + sx + x;
						if (xx >= 0 && xx < sn)
							cc += double(tr[x]) * S[size_t(yy) * size_t(sn) + size_t(xx)];
					}
				}
				s = cc / std::sqrt(var);
			}
			map[size_t(sy) * size_t(w) + size_t(sx)] += float(weight * s);
		}
}

//! best match of the template channels (tn x tn) centred inside the section (sn >= tn)
Match bestMatch(const std::vector<std::vector<float>>& T, int tn, const Raster& S, const std::vector<double>& wch, int centreA = 0, int centreB = 0, int maxShiftIn = -1,
                const std::vector<float>* Wm = nullptr, std::vector<float>* mapOut = nullptr, int* mapWidth = nullptr)
{
	Match M;
	const int sn = S.n;
	const int maxShift = maxShiftIn >= 0 ? maxShiftIn : (sn - tn) / 2;
	if (maxShift < 0 || T.empty() || T.size() != S.ch.size())
		return M;
	const int w = 2 * maxShift + 1;
	std::vector<float> map(size_t(w) * size_t(w), 0.f);
	double wsum = 0;
	const int x0s = (sn - tn) / 2 - maxShift + centreA, y0s = (sn - tn) / 2 - maxShift + centreB;
	for (size_t c = 0; c < T.size(); ++c)
	{
		nccMap(T[c], tn, S.ch[c], sn, x0s, y0s, maxShift, map, wch[c], Wm);
		wsum += wch[c];
	}
	for (float& v : map)
		v = float(v / wsum);
	if (mapOut)
		*mapOut = map;
	if (mapWidth)
		*mapWidth = w;
	for (int sy = 0; sy < w; ++sy)
		for (int sx = 0; sx < w; ++sx)
			if (map[size_t(sy) * size_t(w) + size_t(sx)] > M.score)
				M.score = map[size_t(sy) * size_t(w) + size_t(sx)], M.ia = sx - maxShift, M.ib = sy - maxShift;
	auto at = [&](int sx, int sy) {
		sx = std::max(-maxShift, std::min(maxShift, sx));
		sy = std::max(-maxShift, std::min(maxShift, sy));
		return double(map[size_t(sy + maxShift) * size_t(w) + size_t(sx + maxShift)]);
	};
	double fx = 0, fy = 0;
	if (std::abs(M.ia) < maxShift)
	{
		const double l = at(M.ia - 1, M.ib), c = at(M.ia, M.ib), r = at(M.ia + 1, M.ib), den = l - 2 * c + r;
		if (den < -1e-9)
			fx = std::max(-0.5, std::min(0.5, 0.5 * (l - r) / den));
	}
	if (std::abs(M.ib) < maxShift)
	{
		const double l = at(M.ia, M.ib - 1), c = at(M.ia, M.ib), r = at(M.ia, M.ib + 1), den = l - 2 * c + r;
		if (den < -1e-9)
			fy = std::max(-0.5, std::min(0.5, 0.5 * (l - r) / den));
	}
	M.da = (M.ia + fx + centreA) * S.cell;
	M.db = (M.ib + fy + centreB) * S.cell;
	return M;
}

//! template-sized window of S at a (sub-cell) shift in cells, bilinear
std::vector<float> window(const std::vector<float>& S, int sn, int tn, double sx, double sy)
{
	const int maxShift = (sn - tn) / 2;
	std::vector<float> out(size_t(tn) * size_t(tn));
	auto at = [&](int x, int y) {
		x = std::max(0, std::min(sn - 1, x));
		y = std::max(0, std::min(sn - 1, y));
		return S[size_t(y) * size_t(sn) + size_t(x)];
	};
	const int ix = int(std::floor(sx)), iy = int(std::floor(sy));
	const float fx = float(sx - ix), fy = float(sy - iy);
	for (int y = 0; y < tn; ++y)
		for (int x = 0; x < tn; ++x)
		{
			const int X0 = maxShift + ix + x, Y0 = maxShift + iy + y;
			out[size_t(y) * size_t(tn) + size_t(x)] =
			    (1 - fx) * (1 - fy) * at(X0, Y0) + fx * (1 - fy) * at(X0 + 1, Y0) + (1 - fx) * fy * at(X0, Y0 + 1) + fx * fy * at(X0 + 1, Y0 + 1);
		}
	return out;
}

//! weights of the template cells: most near the anchors
std::vector<float> anchorMask(int n, float cell, const std::vector<std::array<double, 2>>& anchors, double sigma)
{
	std::vector<float> w(size_t(n) * size_t(n), 1.f);
	if (sigma <= 0 || anchors.empty())
		return w;
	const double c0 = double(n / 2);
	for (int y = 0; y < n; ++y)
		for (int x = 0; x < n; ++x)
		{
			double best = 0;
			for (const auto& a : anchors)
			{
				const double dx = (x - c0) * cell - a[0], dy = (y - c0) * cell - a[1];
				best = std::max(best, std::exp(-(dx * dx + dy * dy) / (2 * sigma * sigma)));
			}
			w[size_t(y) * size_t(n) + size_t(x)] = float(0.25 + 0.75 * best);
		}
	return w;
}

//! template for the weighted NCC: W * Tc, Tc centred with the weights, sum W Tc^2 = 1
std::vector<std::vector<float>> weighted(const std::vector<std::vector<float>>& raw, const std::vector<float>& mask)
{
	std::vector<std::vector<float>> out = raw;
	double sw = 0;
	for (float v : mask)
		sw += v;
	for (auto& c : out)
	{
		double m = 0;
		for (size_t k = 0; k < c.size(); ++k)
			m += mask[k] * c[k];
		m /= std::max(1e-12, sw);
		double v2 = 0;
		for (size_t k = 0; k < c.size(); ++k)
			v2 += mask[k] * (c[k] - m) * (c[k] - m);
		const double inv = v2 > 1e-12 ? 1.0 / std::sqrt(v2) : 0.0;
		for (size_t k = 0; k < c.size(); ++k)
			c[k] = float(mask[k] * (c[k] - m) * inv);
	}
	return out;
}

//! one station: the matched origin and the anchors (refined locally when there are several)
struct StationFit
{
	bool ok = false;
	float score = 0, conf = 0;
	Vertex origin{0, 0, 0};
	std::vector<Vertex> anchors;
	Match M;
	Raster S;
};

StationFit fitStation(const PointSource& src, const LineTemplate& tpl, const Vertex& pred, const Frame& F, const LineTraceParams& p, double search,
                      const std::vector<std::array<double, 2>>* curOff = nullptr)
{
	StationFit R;
	const double slabHalf = 0.5 * std::max(double(p.step), 0.12);
	R.S = crossSection(src, pred, F, slabHalf, tpl.half + search, tpl.cell, tpl.channels, tpl.up > 0 ? tpl.up + search : 0,
	                   tpl.down > 0 ? tpl.down + search : 0);
	if (R.S.points < 10)
		return R;
	const std::vector<double> wch = channelWeights(tpl.channels);
	R.M = bestMatch(tpl.ch, tpl.n, R.S, wch, 0, 0, -1, tpl.mask.empty() ? nullptr : &tpl.mask);
	if (R.M.score <= 0)
		return R;
	R.score = R.M.score;
	R.conf = R.M.score / tpl.selfScore;
	R.origin = F.at(pred, R.M.da, R.M.db);
	R.ok = true;
	// anchors: with one anchor the global match is the answer; with several each one is refined
	// in a +-3 cm window with its own +-4 cm patch of the template
	const int pr = 4, sr = 3; // cells
	const int pn = 2 * pr + 1;
	for (size_t ai = 0; ai < tpl.anchors.size(); ++ai)
	{
		const auto& an = tpl.anchors[ai];
		// where the anchor is now relative to the origin (it may drift: a lowered curb)
		const std::array<double, 2> off = (curOff && curOff->size() == tpl.anchors.size()) ? (*curOff)[ai] : an;
		Vertex P = F.at(R.origin, off[0], off[1]);
		if (tpl.anchors.size() > 1 && ai < tpl.patches.size() && !tpl.patches[ai].empty())
		{
			const std::vector<std::vector<float>>& patch = tpl.patches[ai];
			const bool inside = true;
			if (inside)
			{
				// centre of the patch in S: shift of the station + anchor offset
				const int cA = int(std::lround((R.M.da + off[0]) / R.S.cell)), cB = int(std::lround((R.M.db + off[1]) / R.S.cell));
				// bestMatch centres on the middle of S; the template there is pn wide
				const Match L = bestMatch(patch, pn, R.S, wch, cA, cB, sr);
				if (L.score > 0.3f)
					P = F.at(pred, L.da, L.db);
			}
		}
		R.anchors.push_back(P);
	}
	return R;
}

} // namespace

// =====================================================================================
// point sources

void IndexSource::query(const Vertex& c, double r, std::vector<TracePt>& out) const
{
	out.clear();
	std::vector<uint32_t> ids;
	const float P[3] = {float(c[0]), float(c[1]), float(c[2])};
	m_idx.radius(P, float(r), ids);
	const float* X = m_idx.xyz();
	out.reserve(ids.size());
	for (uint32_t i : ids)
	{
		TracePt t;
		t.x = X[3 * size_t(i)], t.y = X[3 * size_t(i) + 1], t.z = X[3 * size_t(i) + 2];
		out.push_back(t);
	}
}

TileSource::TileSource(Access a, double voxel, double tile, size_t maxTiles)
    : m_a(std::move(a))
    , m_voxel(std::max(0.002, voxel))
    , m_tile(std::max(1.0, tile))
    , m_runs(m_a.xyz, m_a.n, m_tile)
    , m_gn(int(std::ceil(std::max(1.0, tile) / 0.25)))
    , m_maxTiles(std::max<size_t>(9, maxTiles))
{
}


bool TileSource::runsUsable() const
{
	return m_runs.usable();
}

void TileSource::forEachIn(double x0, double y0, double x1, double y1, const std::function<void(size_t)>& f) const
{
	m_runs.forEachIn(x0, y0, x1, y1, f);
}

void TileSource::build(int tx, int ty) const
{
	// the tile and its missing neighbours together
	std::vector<std::pair<int, int>> want;
	for (int dy = -1; dy <= 1; ++dy)
		for (int dx = -1; dx <= 1; ++dx)
			if (!m_tiles.count(key(tx + dx, ty + dy)))
				want.push_back({tx + dx, ty + dy});
	if (want.empty())
		return;
	// make room (least recently used first)
	while (m_tiles.size() + want.size() > m_maxTiles && !m_tiles.empty())
	{
		auto oldest = m_tiles.begin();
		for (auto it = m_tiles.begin(); it != m_tiles.end(); ++it)
			if (it->second.lastUse < oldest->second.lastUse)
				oldest = it;
		m_tiles.erase(oldest);
	}
	std::unordered_map<int64_t, size_t> slot;
	for (size_t i = 0; i < want.size(); ++i)
		slot[key(want[i].first, want[i].second)] = i;
	// (voxel key, point) per tile; sorted afterwards, one point per 1 cm voxel is kept
	std::vector<std::vector<std::pair<uint64_t, size_t>>> keyed(want.size());
	const float* X = m_a.xyz;
	auto take = [&](size_t i, size_t s, int ix, int iy) {
		if (m_a.skip && m_a.skip(i))
			return;
		const double x = X[3 * i], y = X[3 * i + 1], z = X[3 * i + 2];
		const uint64_t vx = uint64_t(int64_t(std::floor((x - ix * m_tile) / m_voxel)) & 0xFFFFF);
		const uint64_t vy = uint64_t(int64_t(std::floor((y - iy * m_tile) / m_voxel)) & 0xFFFFF);
		const uint64_t vz = uint64_t((int64_t(std::floor(z / m_voxel)) + (int64_t(1) << 23)) & 0xFFFFFF);
		keyed[s].push_back({(vx << 44) | (vy << 24) | vz, i});
	};
	const bool runs = runsUsable();
	if (!runs)
	{
		// unordered cloud: the candidates are found by a parallel scan
		const unsigned nt = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
		std::vector<std::vector<size_t>> cand(nt);
		auto work = [&](unsigned t) {
			const size_t i0 = m_a.n * t / nt, i1 = m_a.n * (t + 1) / nt;
			for (size_t i = i0; i < i1; ++i)
			{
				const int ix = int(std::floor(X[3 * i] / m_tile)), iy = int(std::floor(X[3 * i + 1] / m_tile));
				if (ix >= tx - 1 && ix <= tx + 1 && iy >= ty - 1 && iy <= ty + 1 && slot.count(key(ix, iy)))
					cand[t].push_back(i);
			}
		};
		std::vector<std::thread> th;
		for (unsigned t = 1; t < nt; ++t)
			th.emplace_back(work, t);
		work(0);
		for (auto& t : th)
			t.join();
		for (const auto& C : cand)
			for (size_t i : C)
			{
				const int ix = int(std::floor(X[3 * i] / m_tile)), iy = int(std::floor(X[3 * i + 1] / m_tile));
				take(i, slot[key(ix, iy)], ix, iy);
			}
	}
	// every tile in its own thread: points of its runs, one per voxel, sorted by grid cell
	std::vector<Tile> built(want.size());
	auto finish = [&](size_t s) {
		if (runs)
		{
			if (const auto* runsOfTile = m_runs.runsOfTile(want[s].first, want[s].second))
				for (const auto& r : *runsOfTile)
					for (size_t i = r.first; i < r.second; ++i)
						take(i, s, want[s].first, want[s].second);
		}
		auto& K = keyed[s];
		std::sort(K.begin(), K.end());
		std::vector<TracePt> P;
		P.reserve(K.size());
		for (size_t k = 0; k < K.size(); ++k)
		{
			if (k > 0 && K[k].first == K[k - 1].first)
				continue;
			const size_t i = K[k].second;
			TracePt t;
			t.x = X[3 * i], t.y = X[3 * i + 1], t.z = X[3 * i + 2];
			if (m_a.intensity)
				t.i = m_a.intensity(i);
			if (m_a.color)
			{
				uint8_t col[3];
				m_a.color(i, col);
				t.r = col[0], t.g = col[1], t.b = col[2];
			}
			P.push_back(t);
		}
		std::vector<std::pair<uint64_t, size_t>>().swap(K);
		Tile& T = built[s];
		const double x0 = want[s].first * m_tile, y0 = want[s].second * m_tile;
		const double gc = m_tile / m_gn;
		auto cellOf = [&](const TracePt& p) {
			const int cx = std::min(m_gn - 1, std::max(0, int((p.x - x0) / gc))), cy = std::min(m_gn - 1, std::max(0, int((p.y - y0) / gc)));
			return size_t(cy) * size_t(m_gn) + size_t(cx);
		};
		T.start.assign(size_t(m_gn) * size_t(m_gn) + 1, 0);
		std::vector<uint32_t> cell(P.size());
		for (size_t k = 0; k < P.size(); ++k)
			cell[k] = uint32_t(cellOf(P[k])), T.start[cell[k] + 1]++;
		for (size_t k = 1; k < T.start.size(); ++k)
			T.start[k] += T.start[k - 1];
		T.pts.resize(P.size());
		std::vector<uint32_t> fill(T.start.begin(), T.start.end() - 1);
		for (size_t k = 0; k < P.size(); ++k)
			T.pts[fill[cell[k]]++] = P[k];
	};
	{
		std::vector<std::thread> th;
		for (size_t s = 1; s < want.size(); ++s)
			th.emplace_back(finish, s);
		finish(0);
		for (auto& t : th)
			t.join();
	}
	for (size_t s = 0; s < want.size(); ++s)
	{
		built[s].lastUse = ++m_clock;
		m_tiles[key(want[s].first, want[s].second)] = std::move(built[s]);
		++m_built;
	}
}

void TileSource::query(const Vertex& c, double r, std::vector<TracePt>& out) const
{
	out.clear();
	const int tx0 = int(std::floor((c[0] - r) / m_tile)), tx1 = int(std::floor((c[0] + r) / m_tile));
	const int ty0 = int(std::floor((c[1] - r) / m_tile)), ty1 = int(std::floor((c[1] + r) / m_tile));
	const double r2 = r * r, gc = m_tile / m_gn;
	for (int ty = ty0; ty <= ty1; ++ty)
		for (int tx = tx0; tx <= tx1; ++tx)
		{
			auto it = m_tiles.find(key(tx, ty));
			if (it == m_tiles.end())
			{
				build(tx, ty);
				it = m_tiles.find(key(tx, ty));
				if (it == m_tiles.end())
					continue;
			}
			Tile& T = it->second;
			T.lastUse = ++m_clock;
			const double x0 = tx * m_tile, y0 = ty * m_tile;
			const int cx0 = std::max(0, int((c[0] - r - x0) / gc)), cx1 = std::min(m_gn - 1, int((c[0] + r - x0) / gc));
			const int cy0 = std::max(0, int((c[1] - r - y0) / gc)), cy1 = std::min(m_gn - 1, int((c[1] + r - y0) / gc));
			for (int cy = cy0; cy <= cy1; ++cy)
				for (int cx = cx0; cx <= cx1; ++cx)
				{
					const size_t k = size_t(cy) * size_t(m_gn) + size_t(cx);
					for (uint32_t j = T.start[k]; j < T.start[k + 1]; ++j)
					{
						const TracePt& p = T.pts[j];
						const double dx = p.x - c[0], dy = p.y - c[1], dz = p.z - c[2];
						if (dx * dx + dy * dy + dz * dz <= r2)
							out.push_back(p);
					}
				}
		}
}

void TileSource::queryColumn(double cx, double cy, double r, double z0, double z1, std::vector<TracePt>& out) const
{
	out.clear();
	const int tx0 = int(std::floor((cx - r) / m_tile)), tx1 = int(std::floor((cx + r) / m_tile));
	const int ty0 = int(std::floor((cy - r) / m_tile)), ty1 = int(std::floor((cy + r) / m_tile));
	const double r2 = r * r, gc = m_tile / m_gn;
	for (int ty = ty0; ty <= ty1; ++ty)
		for (int tx = tx0; tx <= tx1; ++tx)
		{
			auto it = m_tiles.find(key(tx, ty));
			if (it == m_tiles.end())
			{
				build(tx, ty);
				it = m_tiles.find(key(tx, ty));
				if (it == m_tiles.end())
					continue;
			}
			Tile& T = it->second;
			T.lastUse = ++m_clock;
			const double x0 = tx * m_tile, y0 = ty * m_tile;
			const int cx0 = std::max(0, int((cx - r - x0) / gc)), cx1 = std::min(m_gn - 1, int((cx + r - x0) / gc));
			const int cy0 = std::max(0, int((cy - r - y0) / gc)), cy1 = std::min(m_gn - 1, int((cy + r - y0) / gc));
			for (int gy = cy0; gy <= cy1; ++gy)
				for (int gx = cx0; gx <= cx1; ++gx)
				{
					const size_t k = size_t(gy) * size_t(m_gn) + size_t(gx);
					for (uint32_t j = T.start[k]; j < T.start[k + 1]; ++j)
					{
						const TracePt& p = T.pts[j];
						const double dx = p.x - cx, dy = p.y - cy;
						if (p.z >= z0 && p.z <= z1 && dx * dx + dy * dy <= r2)
							out.push_back(p);
					}
				}
		}
}

// =====================================================================================
// line tracing

// =====================================================================================
// features: corner of two surfaces / step of intensity or colour, measured in a cross-section

namespace
{
struct LP
{
	double a, b; //!< across, up relative to the centre
	float i;
	uint8_t r, g, bl;
};

std::vector<LP> localPoints(const PointSource& src, const Vertex& c, const Frame& F, double slabHalf, double R)
{
	std::vector<TracePt> pts;
	src.query(c, std::sqrt(slabHalf * slabHalf + 2 * R * R), pts);
	std::vector<LP> out;
	out.reserve(pts.size());
	for (const TracePt& p : pts)
	{
		const Vertex q = {p.x - c[0], p.y - c[1], p.z - c[2]};
		if (std::fabs(dot(q, F.t)) > slabHalf)
			continue;
		const double a = dot(q, F.h), b = dot(q, F.v);
		if (std::fabs(a) > R || std::fabs(b) > R)
			continue;
		out.push_back(LP{a, b, p.i, p.r, p.g, p.b});
	}
	return out;
}

struct Line2
{
	double c[2], u[2]; //!< centroid, direction
	double res = 0;    //!< sum of squared perpendicular distances
	size_t n = 0;
};

bool fitLine2(const std::vector<std::array<double, 2>>& P, const std::vector<char>& sel, char which, Line2& L)
{
	double sx = 0, sy = 0;
	size_t n = 0;
	for (size_t k = 0; k < P.size(); ++k)
		if (sel[k] == which)
			sx += P[k][0], sy += P[k][1], ++n;
	if (n < 6)
		return false;
	const double mx = sx / double(n), my = sy / double(n);
	double xx = 0, xy = 0, yy = 0;
	for (size_t k = 0; k < P.size(); ++k)
		if (sel[k] == which)
		{
			const double dx = P[k][0] - mx, dy = P[k][1] - my;
			xx += dx * dx, xy += dx * dy, yy += dy * dy;
		}
	const double tr = xx + yy, det = xx * yy - xy * xy;
	const double l1 = 0.5 * tr + std::sqrt(std::max(0.0, 0.25 * tr * tr - det)), l2 = tr - l1;
	double ux = xy, uy = l1 - xx;
	if (std::fabs(ux) + std::fabs(uy) < 1e-12)
		ux = xx >= yy ? 1 : 0, uy = xx >= yy ? 0 : 1;
	const double ul = std::hypot(ux, uy);
	L.c[0] = mx, L.c[1] = my, L.u[0] = ux / ul, L.u[1] = uy / ul;
	L.res = std::max(0.0, l2);
	L.n = n;
	return true;
}

double perp(const Line2& L, const std::array<double, 2>& p)
{
	return std::fabs((p[0] - L.c[0]) * L.u[1] - (p[1] - L.c[1]) * L.u[0]);
}

double angleDeg2(const double a[2], const double b[2])
{
	return std::acos(std::max(-1.0, std::min(1.0, a[0] * b[0] + a[1] * b[1]))) * 180.0 / kPi;
}

//! two lines through the points around (ga, gb): their intersection, if it is a real corner
//! (>= 20 deg, small residuals, both surfaces reaching away from it); with `ref` the arms must point
//! like the reference ones (within 25 deg)
bool fitCorner(const std::vector<std::array<double, 2>>& all, double ga, double gb, double R, const FeatureModel* ref, double& ca, double& cb, FeatureModel& out)
{
	std::vector<std::array<double, 2>> P;
	for (const auto& p : all)
		if (std::hypot(p[0] - ga, p[1] - gb) <= R)
			P.push_back(p);
	if (P.size() < 20)
		return false;
	std::vector<char> sel(P.size());
	double bestCost = 1e300;
	std::vector<char> bestSel;
	for (int deg = 0; deg < 180; deg += 10)
	{
		const double ux = std::cos(deg * kPi / 180.0), uy = std::sin(deg * kPi / 180.0);
		for (size_t k = 0; k < P.size(); ++k)
			sel[k] = ((P[k][0] - ga) * uy - (P[k][1] - gb) * ux) > 0 ? 1 : 0;
		Line2 A, B;
		if (!fitLine2(P, sel, 0, A) || !fitLine2(P, sel, 1, B))
			continue;
		const double cost = A.res + B.res;
		if (cost < bestCost)
			bestCost = cost, bestSel = sel;
	}
	if (bestSel.empty())
		return false;
	sel = bestSel;
	Line2 A, B;
	// k-lines; points far from both lines (another surface in the circle: the top of a low kerb,
	// a gutter, grass) are left out (2)
	for (int it = 0; it < 5; ++it)
	{
		if (!fitLine2(P, sel, 0, A) || !fitLine2(P, sel, 1, B))
			return false;
		const double na = double(std::max<size_t>(A.n, 2)), nb = double(std::max<size_t>(B.n, 2));
		const double tol = it < 1 ? 1e9 : std::max(0.006, 3.0 * std::sqrt((A.res + B.res) / (na + nb)));
		for (size_t k = 0; k < P.size(); ++k)
		{
			const double da = perp(A, P[k]), db = perp(B, P[k]);
			sel[k] = std::min(da, db) > tol ? 2 : (da <= db ? 0 : 1);
		}
	}
	if (!fitLine2(P, sel, 0, A) || !fitLine2(P, sel, 1, B))
		return false;
	if (double(A.n + B.n) < 0.55 * double(P.size()))
		return false;
	const double ang = std::acos(std::min(1.0, std::fabs(A.u[0] * B.u[0] + A.u[1] * B.u[1]))) * 180.0 / kPi;
	if (ang < 20)
		return false;
	const double rms = std::sqrt((A.res + B.res) / double(A.n + B.n));
	if (rms > 0.008)
		return false;
	// intersection
	const double den = A.u[0] * B.u[1] - A.u[1] * B.u[0];
	if (std::fabs(den) < 1e-9)
		return false;
	const double s = ((B.c[0] - A.c[0]) * B.u[1] - (B.c[1] - A.c[1]) * B.u[0]) / den;
	ca = A.c[0] + s * A.u[0], cb = A.c[1] + s * A.u[1];
	if (std::hypot(ca - ga, cb - gb) > 0.8 * R)
		return false;
	// arms point from the corner toward their points, and the points must reach away from it
	FeatureModel M;
	M.kind = FEAT_CORNER;
	M.strength = ang;
	for (int side = 0; side < 2; ++side)
	{
		const Line2& L = side ? B : A;
		double mx = 0, ext = 0;
		size_t n = 0;
		for (size_t k = 0; k < P.size(); ++k)
			if (sel[k] == side)
			{
				const double t = (P[k][0] - ca) * L.u[0] + (P[k][1] - cb) * L.u[1];
				mx += t, ++n, ext = std::max(ext, std::fabs(t));
			}
		const double sg = mx >= 0 ? 1 : -1;
		double* arm = side ? M.arm2 : M.arm1;
		arm[0] = sg * L.u[0], arm[1] = sg * L.u[1];
		if (ext < 0.5 * R)
			return false;
	}
	if (ref && ref->kind == FEAT_CORNER)
	{
		const double s1 = std::max(angleDeg2(M.arm1, ref->arm1), angleDeg2(M.arm2, ref->arm2));
		const double s2 = std::max(angleDeg2(M.arm1, ref->arm2), angleDeg2(M.arm2, ref->arm1));
		if (std::min(s1, s2) > 25)
			return false;
		if (s2 < s1)
			std::swap(M.arm1, M.arm2);
	}
	out = M;
	return true;
}

double medianOf(std::vector<double>& v)
{
	if (v.empty())
		return 0;
	std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
	return v[v.size() / 2];
}

//! a step of intensity / colour across the line on the surface around (ga, gb)
bool fitEdge(const std::vector<LP>& all, double ga, double gb, int channel, const FeatureModel* ref, double& ea, double& eb, FeatureModel& out)
{
	const double R = 0.05, H = 0.06;
	std::vector<const LP*> P;
	for (const LP& p : all)
		if (std::fabs(p.a - ga) <= R + 0.04 && std::fabs(p.b - gb) <= H)
			P.push_back(&p);
	if (P.size() < 30)
		return false;
	// colour: the direction of the change in RGB (from the reference, or measured here)
	double axis[3] = {0, 0, 0};
	if (channel == CH_COLOR)
	{
		if (ref && ref->kind == FEAT_EDGE)
			std::copy(ref->axis, ref->axis + 3, axis);
		else
		{
			double l[3] = {0, 0, 0}, r[3] = {0, 0, 0};
			size_t nl = 0, nr = 0;
			for (const LP* p : P)
			{
				double* s = p->a < ga ? l : r;
				(p->a < ga ? nl : nr)++;
				s[0] += p->r, s[1] += p->g, s[2] += p->bl;
			}
			if (!nl || !nr)
				return false;
			double n = 0;
			for (int k = 0; k < 3; ++k)
				axis[k] = r[k] / double(nr) - l[k] / double(nl), n += axis[k] * axis[k];
			n = std::sqrt(n);
			if (n < 1e-6)
				return false;
			for (double& v : axis)
				v /= n;
		}
	}
	auto value = [&](const LP* p) { return channel == CH_COLOR ? axis[0] * p->r + axis[1] * p->g + axis[2] * p->bl : double(p->i); };
	double best = -1e300, bestX = ga, bestT = 0, bestD = 0;
	std::vector<double> L, Rv;
	for (double x = ga - 0.04; x <= ga + 0.04 + 1e-9; x += 0.0025)
	{
		L.clear(), Rv.clear();
		for (const LP* p : P)
		{
			if (p->a >= x - R && p->a < x)
				L.push_back(value(p));
			else if (p->a > x && p->a <= x + R)
				Rv.push_back(value(p));
		}
		if (L.size() < 8 || Rv.size() < 8)
			continue;
		const double ml = medianOf(L), mr = medianOf(Rv);
		std::vector<double> dl(L.size()), dr(Rv.size());
		for (size_t k = 0; k < L.size(); ++k)
			dl[k] = std::fabs(L[k] - ml);
		for (size_t k = 0; k < Rv.size(); ++k)
			dr[k] = std::fabs(Rv[k] - mr);
		const double noise = std::max(0.5 * (medianOf(dl) + medianOf(dr)), 0.5);
		const double d = mr - ml;
		const double score = (ref && ref->kind == FEAT_EDGE) ? ref->sign * d : std::fabs(d);
		if (score / noise > best)
			best = score / noise, bestX = x, bestT = std::fabs(d) / noise, bestD = d;
	}
	const double need = (ref && ref->kind == FEAT_EDGE) ? std::max(0.8, 0.35 * ref->strength) : 1.5;
	if (!(best >= need))
		return false;
	// a narrow stripe (road marking, joint) is not a step: past the edge the values come back.
	// Its centre is followed by the profile match, not one of its edges.
	{
		std::vector<double> lo, hi;
		const double s = bestD >= 0 ? 1 : -1; // + side has the higher values
		for (const LP& p : all)
		{
			if (std::fabs(p.b - gb) > H)
				continue;
			const double u = s * (p.a - bestX);
			if (u > 0.07 && u <= 0.16)
				hi.push_back(value(&p));
			else if (u < -0.07 && u >= -0.16)
				lo.push_back(value(&p));
		}
		const double d = std::fabs(bestD);
		double nearHi = 0, nearLo = 0;
		{
			std::vector<double> h1, l1;
			for (const LP& p : all)
				if (std::fabs(p.b - gb) <= H)
				{
					const double u = s * (p.a - bestX);
					if (u > 0 && u <= R)
						h1.push_back(value(&p));
					else if (u < 0 && u >= -R)
						l1.push_back(value(&p));
				}
			if (h1.size() < 5 || l1.size() < 5)
				return false;
			nearHi = medianOf(h1), nearLo = medianOf(l1);
		}
		if (hi.size() >= 8 && medianOf(hi) - nearLo < 0.5 * d)
			return false; // a bright stripe: the high side drops back
		if (lo.size() >= 8 && nearHi - medianOf(lo) < 0.5 * d)
			return false; // a dark stripe: the low side rises back
	}
	std::vector<double> zb;
	for (const LP* p : P)
		if (std::fabs(p->a - bestX) <= 0.01)
			zb.push_back(p->b);
	if (zb.size() < 3)
		return false;
	ea = bestX, eb = medianOf(zb);
	out = FeatureModel{};
	out.kind = FEAT_EDGE;
	out.channel = channel;
	std::copy(axis, axis + 3, out.axis);
	out.sign = bestD >= 0 ? 1 : -1;
	out.strength = bestT;
	return true;
}

//! a painted stripe (or a dark joint) around ga: binned profile across, the band of other values that
//! contains ga; its edges at half the contrast. Centre -> (ea, eb), width / polarity / contrast -> out
bool fitStripe(const std::vector<LP>& all, double ga, double gb, int channel, const FeatureModel* ref, double& ea, double& eb, FeatureModel& out)
{
	const double H = 0.06, bin = 0.01, half = 0.34;
	const int nb = int(2 * half / bin);
	std::vector<std::vector<double>> B(nb);
	auto value = [&](const LP& p) { return channel == CH_COLOR ? double(p.r) + p.g + p.bl : double(p.i); };
	for (const LP& p : all)
	{
		if (std::fabs(p.b - gb) > H)
			continue;
		const int k = int(std::floor((p.a - ga + half) / bin));
		if (k >= 0 && k < nb)
			B[k].push_back(value(p));
	}
	std::vector<double> m(nb, std::nan(""));
	std::vector<double> dev;
	for (int k = 0; k < nb; ++k)
		if (B[k].size() >= 2)
		{
			m[k] = medianOf(B[k]);
			for (double v : B[k])
				dev.push_back(std::fabs(v - m[k]));
		}
	if (dev.size() < 20)
		return false;
	const double noise = std::max(medianOf(dev), 0.5);
	auto level = [&](double a0, double a1) {
		std::vector<double> v;
		for (int k = 0; k < nb; ++k)
		{
			const double a = -half + (k + 0.5) * bin;
			if (a >= a0 && a <= a1 && !std::isnan(m[k]))
				v.push_back(m[k]);
		}
		return v.size() >= 2 ? medianOf(v) : std::nan("");
	};
	const double c = level(-0.02, 0.02);
	if (std::isnan(c))
		return false;
	// walk out from the centre to where the values reach the surroundings
	const int c0 = nb / 2;
	// (structured / worn paint has short dips: the edge is where the values stay outside for 3 cm)
	auto walk = [&](int dirk, double thr, double pol, double& edge) {
		int last = c0, firstOut = -1, run = 0;
		for (int k = c0; k >= 0 && k < nb; k += dirk)
		{
			if (std::isnan(m[k]))
				continue;
			if (pol * (m[k] - thr) < 0)
			{
				if (firstOut < 0)
					firstOut = k;
				if (++run >= 3)
				{
					// interpolate between the last inside bin and the first outside one
					const double a1 = -half + (last + 0.5) * bin, a2 = -half + (firstOut + 0.5) * bin;
					const double v1 = m[last], v2 = m[firstOut];
					const double f = std::fabs(v1 - v2) > 1e-9 ? (v1 - thr) / (v1 - v2) : 0.5;
					edge = a1 + std::clamp(f, 0.0, 1.0) * (a2 - a1);
					return true;
				}
			}
			else
				last = k, firstOut = -1, run = 0;
		}
		return false;
	};
	// surroundings: beyond the stripe on both sides (its width is not known yet: the far parts)
	double bestScore = 0;
	bool ok = false;
	for (int pass = 0; pass < 2; ++pass)
	{
		const double outer = ref && ref->kind == FEAT_STRIPE ? std::min(half - 0.02, 0.5 * ref->width + 0.06) : (pass ? 0.12 : 0.30);
		const double l = level(-half, -outer), r = level(outer, half);
		if (std::isnan(l) || std::isnan(r))
			continue;
		const double bg = 0.5 * (l + r);
		const double pol = c > bg ? 1.0 : -1.0;
		if (ref && ref->kind == FEAT_STRIPE && pol != ref->polarity)
			continue;
		const double contrast = std::min(pol * (c - l), pol * (c - r));
		if (contrast <= 0)
			continue;
		// threshold: Otsu on the bin levels around (best split paint / surface), if it lies between
		// the two levels; else halfway (worn paint makes the centre level unreliable)
		double thr = 0.5 * (c + bg);
		{
			std::vector<double> v;
			for (int k = 0; k < nb; ++k)
				if (!std::isnan(m[k]))
					v.push_back(m[k]);
			std::sort(v.begin(), v.end());
			double best = -1, sum = 0, sumAll = 0;
			for (double x : v)
				sumAll += x;
			for (size_t k = 0; k + 1 < v.size(); ++k)
			{
				sum += v[k];
				const double w0 = double(k + 1), w1 = double(v.size() - k - 1);
				const double m0 = sum / w0, m1 = (sumAll - sum) / w1;
				const double between = w0 * w1 * (m0 - m1) * (m0 - m1);
				if (between > best && v[k + 1] > v[k])
					best = between, thr = 0.5 * (v[k] + v[k + 1]);
			}
			if (pol * (thr - bg) <= 0.15 * contrast || pol * (c - thr) <= 0.15 * contrast)
				thr = 0.5 * (c + bg);
		}
		double eL = 0, eR = 0;
		if (!walk(-1, thr, pol, eL) || !walk(+1, thr, pol, eR))
			continue;
		const double w = eR - eL;
		const double t = contrast / noise;
		if (w < 0.04 || w > 0.6 || t < (ref && ref->kind == FEAT_STRIPE ? std::max(1.0, 0.35 * ref->strength) : 2.0))
			continue;
		if (ref && ref->kind == FEAT_STRIPE && std::fabs(w - ref->width) > std::max(0.04, 0.4 * ref->width))
			continue;
		if (t > bestScore)
		{
			bestScore = t, ok = true;
			ea = ga + 0.5 * (eL + eR);
			out = FeatureModel{};
			out.kind = FEAT_STRIPE;
			out.channel = channel;
			out.width = w;
			out.polarity = pol;
			out.strength = t;
		}
		if (ref)
			break;
	}
	if (!ok)
		return false;
	std::vector<double> zb;
	for (const LP& p : all)
		if (std::fabs(p.a - ea) <= 0.5 * out.width && std::fabs(p.b - gb) <= H)
			zb.push_back(p.b);
	if (zb.size() < 3)
		return false;
	eb = medianOf(zb);
	return true;
}

std::vector<std::array<double, 2>> ab(const std::vector<LP>& P)
{
	std::vector<std::array<double, 2>> out(P.size());
	for (size_t k = 0; k < P.size(); ++k)
		out[k] = {P[k].a, P[k].b};
	return out;
}

//! the feature at `pos` (cross-section across F): corner (geometry) or edge (intensity / colour);
//! `ref` = the seed's model (tracking) or null (detection at a click). Moves `pos` onto it.
bool measureFeature(const PointSource& src, Vertex& pos, const Frame& F, int channels, const FeatureModel* ref, FeatureModel& found, double radius = 0.06,
                    int only = -1)
{
	if (only == FEAT_NONE)
		return false;
	const double slabHalf = 0.035; // stations are 10 cm apart: a 7 cm slab averages the surface
	const std::vector<LP> P = localPoints(src, pos, F, slabHalf, std::max(radius, 0.1));
	if (P.size() < 20)
		return false;
	double a = 0, b = 0;
	const bool tryCorner = ref ? ref->kind == FEAT_CORNER : (channels & CH_GEOMETRY) != 0 && (only < 0 || only == FEAT_CORNER);
	if (tryCorner && fitCorner(ab(P), 0, 0, radius, ref, a, b, found))
	{
		pos = F.at(pos, a, b);
		return true;
	}
	if (ref && ref->kind != FEAT_EDGE && ref->kind != FEAT_STRIPE)
		return false;
	if (!ref && only == FEAT_CORNER)
		return false;
	std::vector<LP> W;
	for (int ch : {CH_INTENSITY, CH_COLOR})
	{
		if (ref ? ref->channel != ch : !(channels & ch))
			continue;
		if (W.empty())
			W = localPoints(src, pos, F, 0.05, 0.36);
		// a stripe around the point (painted line: its centre), else a step (lawn / asphalt)
		if ((ref ? ref->kind == FEAT_STRIPE : (only < 0 || only == FEAT_STRIPE)) && fitStripe(W, 0, 0, ch, ref, a, b, found))
		{
			pos = F.at(pos, a, b);
			return true;
		}
		if ((ref ? ref->kind == FEAT_EDGE : (only < 0 || only == FEAT_EDGE)) && fitEdge(W, 0, 0, ch, ref, a, b, found))
		{
			pos = F.at(pos, a, b);
			return true;
		}
	}
	return false;
}
} // namespace

bool sectionCornerFit(const std::vector<SectionPt>& pts, double a, double b, double radius, std::array<double, 2>& out, FeatureModel* model)
{
	std::vector<std::array<double, 2>> P;
	P.reserve(pts.size());
	for (const SectionPt& p : pts)
		P.push_back({p.a, p.b});
	double ca = 0, cb = 0;
	FeatureModel M;
	if (!fitCorner(P, a, b, radius, nullptr, ca, cb, M))
		return false;
	out = {ca, cb};
	if (model)
		*model = M;
	return true;
}

LineTemplate makeLineTemplate(const PointSource& src, const Vertex& a, const Vertex& b, const LineTraceParams& p, const std::vector<std::array<double, 2>>& anchors)
{
	LineTemplate T;
	T.cell = p.cell;
	T.half = p.halfWidth;
	T.up = p.up, T.down = p.down;
	T.channels = p.channels;
	if (!(T.channels & CH_INTENSITY) || !src.hasIntensity())
		T.channels &= ~CH_INTENSITY;
	if (!(T.channels & CH_COLOR) || !src.hasColor())
		T.channels &= ~CH_COLOR;
	if (!T.channels)
		T.channels = CH_GEOMETRY;
	T.anchors = anchors.empty() ? std::vector<std::array<double, 2>>{{0.0, 0.0}} : anchors;
	if (dist(a, b) < 0.02)
	{
		T.error = "points too close";
		return T;
	}
	// the clicks onto the feature: corner of two surfaces, or a step of intensity / colour
	Vertex sa = a, sb = b;
	T.features.assign(T.anchors.size(), FeatureModel{});
	if (anchors.empty())
	{
		const Frame F0(sub(b, a));
		Vertex pa = a, pb = b;
		FeatureModel fa, fb;
		if (measureFeature(src, pa, F0, T.channels, nullptr, fa, 0.06, p.forceFeature) && measureFeature(src, pb, F0, T.channels, &fa, fb) && fa.kind == fb.kind &&
		    dist(pa, a) < 0.06 && dist(pb, b) < 0.06)
		{
			sa = pa, sb = pb;
			T.features[0] = fa;
		}
	}
	else
	{
		const Frame F0(sub(b, a));
		const Vertex m0 = mul(add(a, b), 0.5);
		for (size_t k = 0; k < T.anchors.size(); ++k)
		{
			Vertex q = F0.at(m0, T.anchors[k][0], T.anchors[k][1]);
			const Vertex q0 = q;
			FeatureModel f;
			// the points were picked in the section (with its own snapping): they stay; the feature
			// is followed only if it is right there (small profiles - a rail head - have several
			// corners within a few cm)
			if (measureFeature(src, q, F0, T.channels, nullptr, f, 0.04, p.forceFeature) && dist(q, q0) < 0.01)
				T.features[k] = f;
		}
	}
	T.seedA = sa, T.seedB = sb;
	const double L = dist(sa, sb);
	const Frame F(sub(sb, sa));
	const double slab = std::max(0.06, 0.5 * L);
	const Vertex mid = mul(add(sa, sb), 0.5);
	Raster R = crossSection(src, mid, F, slab, p.halfWidth, p.cell, T.channels, p.up, p.down);
	if (R.points < 20)
	{
		T.error = "too few points";
		return T;
	}
	T.n = R.n;
	T.raw = R.ch;
	// the common cross-section is weighted around the first (primary) anchor; the others are
	// refined locally and may drift against it
	T.mask = anchorMask(R.n, R.cell, {T.anchors.front()}, p.anchorSigma);
	T.ch = weighted(R.ch, T.mask);
	// local patches of the anchors (the shape of a corner does not change along the line)
	{
		const int pr = 4, pn = 2 * pr + 1, c0 = T.n / 2;
		for (const auto& an : T.anchors)
		{
			std::vector<std::vector<float>> patch;
			const int ax = c0 + int(std::lround(an[0] / T.cell)), ay = c0 + int(std::lround(an[1] / T.cell));
			bool inside = ax - pr >= 0 && ay - pr >= 0 && ax + pr < T.n && ay + pr < T.n;
			for (size_t ch = 0; ch < T.raw.size() && inside; ++ch)
			{
				std::vector<float> q(size_t(pn) * size_t(pn));
				for (int y = 0; y < pn; ++y)
					for (int x = 0; x < pn; ++x)
						q[size_t(y) * size_t(pn) + size_t(x)] = T.raw[ch][size_t(ay - pr + y) * size_t(T.n) + size_t(ax - pr + x)];
				if (!normalise(q))
					inside = false;
				patch.push_back(std::move(q));
			}
			T.patches.push_back(inside ? patch : std::vector<std::vector<float>>{});
		}
	}
	for (const auto& c : T.ch)
	{
		double s2 = 0;
		for (float v : c)
			s2 += double(v) * v;
		if (s2 <= 0)
		{
			T.error = "empty cross-section";
			return T;
		}
	}
	// reference: how well the template matches the section at its own end
	const std::vector<double> wch = channelWeights(T.channels);
	const double slabHalf = 0.5 * std::max(double(p.step), 0.12);
	Raster S = crossSection(src, sb, F, slabHalf, p.halfWidth + p.search, p.cell, T.channels, p.up > 0 ? p.up + p.search : 0,
	                        p.down > 0 ? p.down + p.search : 0);
	const Match M = bestMatch(T.ch, T.n, S, wch, 0, 0, -1, &T.mask);
	T.selfScore = std::max(0.2f, M.score);
	T.ok = true;
	return T;
}

ChannelChoice chooseLineChannels(const PointSource& src, const Vertex& a, const Vertex& b, const LineTraceParams& p, const std::vector<std::array<double, 2>>& anchors)
{
	ChannelChoice R;
	const double L = dist(a, b);
	if (L < 0.02)
		return R;
	const Vertex t = mul(sub(b, a), 1.0 / L);
	const Frame F(t);
	const double slabHalf = 0.5 * std::max(double(p.step), 0.12);
	const int flags[3] = {CH_GEOMETRY, CH_INTENSITY, CH_COLOR};
	const bool avail[3] = {true, src.hasIntensity(), src.hasColor()};
	// a short template at one click, compared with the section at the other click:
	// a good channel is (1) the same along the line and (2) has one clear position across it
	auto probe = [&](const Vertex& from, const Vertex& to, int f, float& score, float& unique) {
		LineTraceParams q = p;
		q.channels = f;
		const Vertex e = add(from, mul(t, std::min(0.12, 0.5 * L)));
		const LineTemplate T = makeLineTemplate(src, from, e, q, anchors);
		score = 0, unique = 0;
		if (!T.ok || T.channels != f)
			return;
		const Raster S = crossSection(src, to, F, slabHalf, T.half + p.search, T.cell, f, T.up > 0 ? T.up + p.search : 0, T.down > 0 ? T.down + p.search : 0);
		if (S.points < 10)
			return;
		std::vector<float> map;
		int w = 0;
		const Match M = bestMatch(T.ch, T.n, S, channelWeights(f), 0, 0, -1, T.mask.empty() ? nullptr : &T.mask, &map, &w);
		if (M.score <= 0 || w <= 0)
			return;
		// the best score at least 3 cells away from the peak: a ridge (flat ground in the
		// geometry channel slides sideways) makes the position ambiguous
		const int ms = (w - 1) / 2;
		float second = 0;
		for (int sy = 0; sy < w; ++sy)
			for (int sx = 0; sx < w; ++sx)
				if (std::max(std::abs(sx - ms - M.ia), std::abs(sy - ms - M.ib)) >= 3)
					second = std::max(second, map[size_t(sy) * size_t(w) + size_t(sx)]);
		score = M.score;
		unique = std::max(0.f, (M.score - second) / std::max(1e-3f, M.score));
	};
	for (int k = 0; k < 3; ++k)
		R.available[k] = avail[k];
	// 1) a feature found at both clicks decides: a corner in the shape (wall foot / top, kerb)
	//    is the most exact; otherwise the clearest step in intensity or colour (lawn / asphalt)
	if (anchors.empty())
	{
		float feat[3] = {0, 0, 0};
		const Vertex mid = mul(add(a, b), 0.5);
		for (int k = 0; k < 3; ++k)
		{
			if (!avail[k])
				continue;
			FeatureModel fa, fb, fm;
			Vertex pa = a, pb = b, pm = mid;
			if (!measureFeature(src, pa, F, flags[k], nullptr, fa) || !measureFeature(src, pb, F, flags[k], &fa, fb))
				continue;
			// the same feature at both: close to the clicks, the line between them stays on it
			if (dist(pa, a) > 0.06 || dist(pb, b) > 0.06)
				continue;
			const bool midOk = L < 0.15 || measureFeature(src, pm, F, flags[k], &fa, fm, 0.05);
			if (fa.kind == FEAT_CORNER)
				feat[k] = midOk ? 10.f : 5.f; // a corner beats any colour edge
			else
				feat[k] = float(std::min(fa.strength, fb.strength)) * (midOk ? 1.f : 0.5f);
			R.feature[k] = feat[k];
		}
		int pick = -1;
		if (feat[0] >= 5.f)
			pick = 0;
		else
		{
			// intensity is not fooled by shadows: prefer it unless colour is clearly stronger
			// (SLAM colour comes from a camera: shadows and a few cm of misregistration;
			//  the laser intensity edge sits where the surface really changes)
			const float fi = feat[1], fc = feat[2];
			if (fi >= 2.f)
				pick = 1;
			else if (fc >= 2.5f)
				pick = 2;
			else if (fi >= 1.5f)
				pick = 1;
		}
		if (pick >= 0)
		{
			R.channels = flags[pick];
			R.byFeature = true;
			for (int k = 0; k < 3; ++k)
				R.quality[k] = k == 0 ? std::min(1.f, feat[0] / 10.f) : std::min(1.f, feat[k] / 6.f);
			return R;
		}
	}
	// 2) otherwise: template consistency along the line x a unique position across it
	float best = 0;
	for (int k = 0; k < 3; ++k)
	{
		if (!avail[k])
			continue;
		float s1 = 0, u1 = 0, s2 = 0, u2 = 0;
		probe(a, b, flags[k], s1, u1);
		probe(b, a, flags[k], s2, u2);
		R.consistency[k] = 0.5f * (std::max(0.f, s1) + std::max(0.f, s2));
		R.uniqueness[k] = 0.5f * (u1 + u2);
		R.quality[k] = R.consistency[k] * std::min(1.f, R.uniqueness[k] / 0.5f);
		best = std::max(best, R.quality[k]);
	}
	R.channels = 0;
	for (int k = 0; k < 3; ++k)
		if (R.available[k] && R.quality[k] > 0.15f && R.quality[k] >= 0.75f * best)
			R.channels |= flags[k];
	if (!R.channels)
		R.channels = CH_GEOMETRY;
	return R;
}

LineTemplate mirroredTemplate(const LineTemplate& t)
{
	LineTemplate m = t;
	auto flip = [&](std::vector<std::vector<float>>& chs, const std::vector<std::vector<float>>& from) {
		for (size_t c = 0; c < chs.size(); ++c)
			for (int y = 0; y < t.n; ++y)
				for (int x = 0; x < t.n; ++x)
					chs[c][size_t(y) * size_t(t.n) + size_t(x)] = from[c][size_t(y) * size_t(t.n) + size_t(t.n - 1 - x)];
	};
	flip(m.ch, t.ch);
	flip(m.raw, t.raw);
	if (!t.mask.empty())
	{
		std::vector<std::vector<float>> mk{t.mask}, mo{t.mask};
		flip(mo, mk);
		m.mask = mo[0];
	}
	for (auto& a : m.anchors)
		a[0] = -a[0];
	for (auto& f : m.features)
	{
		f.arm1[0] = -f.arm1[0], f.arm2[0] = -f.arm2[0];
		f.sign = -f.sign;
	}
	std::swap(m.seedA, m.seedB);
	const int pn = 9;
	for (auto& patch : m.patches)
		for (auto& q : patch)
		{
			std::vector<float> o = q;
			for (int y = 0; y < pn; ++y)
				for (int x = 0; x < pn; ++x)
					q[size_t(y) * size_t(pn) + size_t(x)] = o[size_t(y) * size_t(pn) + size_t(pn - 1 - x)];
		}
	return m;
}

float snapToLine(const PointSource& src, const LineTemplate& tpl, const Vertex& dir, const LineTraceParams& p, Vertex& point)
{
	if (!tpl.ok)
		return 0;
	const Frame F(dir);
	const StationFit S = fitStation(src, tpl, point, F, p, 1.5 * double(p.search));
	if (!S.ok)
		return 0;
	point = S.origin;
	return S.conf;
}

LineTraceResult traceLine(const PointSource& src, LineTemplate& tpl, const Vertex& from, const Vertex& dirIn, const LineTraceParams& p,
                          const Vertex* stopNear, double forceLength)
{
	LineTraceResult R;
	R.lines.resize(tpl.anchors.size());
	if (!tpl.ok)
	{
		R.stop = "no template";
		return R;
	}
	const double step = std::max(0.02, double(p.step));
	const double maxTurn = double(p.maxTurnDeg) * kPi / 180.0, cornerTurn = double(p.cornerTurnDeg) * kPi / 180.0;
	Vertex c = from, t = unit(dirIn);
	std::vector<Vertex> hist{from};
	double gap = 0, forced = 0;
	size_t lastGood = 0;
	std::vector<std::array<double, 2>> curOff = tpl.anchors;
	// statistics of the line so far (ideas from LiDAR curb detection: a new station must agree with
	// what the line has been doing - Gaussian-process style gating, self-adaptive thresholds)
	//  - confidence: the threshold adapts to how well this line matches (noisy cloud lower, clean higher)
	//  - residual: distance of a station from the predicted path; a lone jump is rejected
	//  - density: points per section relative to the start (SLAM: sparser away from the trajectory)
	std::vector<float> confHist;
	std::vector<double> resHist, ptsHist;
	int outlierRun = 0;
	double basePts = 0, dens = 1.0;
	auto medianOfCopy = [](std::vector<double> v) {
		if (v.empty())
			return 0.0;
		std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
		return v[v.size() / 2];
	};
	auto minScoreNow = [&]() {
		if (confHist.size() < 10)
			return double(p.minScore);
		std::vector<double> c(confHist.end() - std::ptrdiff_t(std::min<size_t>(confHist.size(), 30)), confHist.end());
		const double med = medianOfCopy(c);
		std::vector<double> dv;
		for (double v : c)
			dv.push_back(std::fabs(v - med));
		const double sig = 1.4826 * medianOfCopy(dv);
		return std::clamp(med - 4 * sig - 0.1, 0.8 * double(p.minScore), double(p.minScore) + 0.15);
	};
	// dashed line: a painted stripe may stop and go on after a gap (the path is predicted with the
	// curvature of the line so far)
	const bool dashed = p.dashGap > 0 && templateFeature(tpl) == FEAT_STRIPE;
	bool inDash = false;
	// path across a gap: y(s) = g0 + g1 s + g2 s^2 across the last direction, fitted to the line so far
	// (across earlier gaps too: dashes 6 m long are too short for the curvature alone)
	Vertex go{0, 0, 0}, gu{1, 0, 0}, gn{0, 1, 0};
	double g[3] = {0, 0, 0}, gz[2] = {0, 0}, gs = 0;
	auto gapPoint = [&](double sAlong, Vertex& tan) {
		const double y = g[0] + g[1] * sAlong + g[2] * sAlong * sAlong, dy = g[1] + 2 * g[2] * sAlong;
		tan = unit(Vertex{gu[0] + dy * gn[0], gu[1] + dy * gn[1], gz[1]});
		return Vertex{go[0] + gu[0] * sAlong + gn[0] * y, go[1] + gu[1] * sAlong + gn[1] * y, go[2] + gz[0] + gz[1] * sAlong};
	};
	auto startGap = [&]() {
		const Vertex last = hist.back();
		Vertex u = unit(Vertex{t[0], t[1], 0});
		go = last, gu = u, gn = Vertex{-u[1], u[0], 0};
		std::vector<std::array<double, 3>> q; // s, y, z
		double smin = 0;
		for (size_t k = hist.size(); k-- > 0;)
		{
			const Vertex d = sub(hist[k], last);
			const double sk = d[0] * gu[0] + d[1] * gu[1];
			if (sk < -40.0)
				break;
			q.push_back({sk, d[0] * gn[0] + d[1] * gn[1], d[2]});
			smin = std::min(smin, sk);
		}
		const int deg = smin < -4.0 ? 2 : 1; // a 6 m dash already shows the curvature of a ramp
		// least squares (weights: recent stations more)
		double A[3][3] = {{0}}, b[3] = {0}, Az[2][2] = {{0}}, bz[2] = {0};
		for (const auto& e : q)
		{
			const double w = std::exp(e[0] / 20.0), f[3] = {1, e[0], e[0] * e[0]};
			for (int i = 0; i <= deg; ++i)
			{
				b[i] += w * f[i] * e[1];
				for (int j = 0; j <= deg; ++j)
					A[i][j] += w * f[i] * f[j];
			}
			for (int i = 0; i < 2; ++i)
			{
				bz[i] += w * f[i] * e[2];
				for (int j = 0; j < 2; ++j)
					Az[i][j] += w * f[i] * f[j];
			}
		}
		g[0] = g[1] = g[2] = 0;
		gz[0] = gz[1] = 0;
		if (q.size() >= 5)
		{
			// Gauss elimination (2x2 or 3x3)
			const int n = deg + 1;
			for (int i = 0; i < n; ++i)
			{
				int piv = i;
				for (int r = i + 1; r < n; ++r)
					if (std::fabs(A[r][i]) > std::fabs(A[piv][i]))
						piv = r;
				std::swap(A[i], A[piv]);
				std::swap(b[i], b[piv]);
				if (std::fabs(A[i][i]) < 1e-12)
					return;
				for (int r = i + 1; r < n; ++r)
				{
					const double f = A[r][i] / A[i][i];
					for (int c2 = i; c2 < n; ++c2)
						A[r][c2] -= f * A[i][c2];
					b[r] -= f * b[i];
				}
			}
			for (int i = n; i-- > 0;)
			{
				double v = b[i];
				for (int c2 = i + 1; c2 < n; ++c2)
					v -= A[i][c2] * g[c2];
				g[i] = v / A[i][i];
			}
			const double det = Az[0][0] * Az[1][1] - Az[0][1] * Az[1][0];
			if (std::fabs(det) > 1e-12)
				gz[0] = (bz[0] * Az[1][1] - bz[1] * Az[0][1]) / det, gz[1] = (Az[0][0] * bz[1] - Az[1][0] * bz[0]) / det;
		}
		gs = 0;
	};
	while (true)
	{
		if (R.length > double(p.maxLength))
		{
			R.stop = "max length";
			break;
		}
		Vertex gapTan = t;
		const Vertex pred = inDash ? gapPoint(gs + step, gapTan) : add(c, mul(t, step));
		const Frame F(inDash ? gapTan : t);
		// across a gap the prediction gets less sure with the distance: wider search
		const double searchNow = std::min(0.35, double(p.search) * std::min(dens, 2.0));
		StationFit S = fitStation(src, tpl, pred, F, p, inDash ? std::max(std::min(0.35, 0.12 + 0.015 * gap), searchNow) : searchNow, &curOff);
		float width = 0;
		const bool forcing = forced < forceLength;
		bool accept = S.ok && ((S.conf >= minScoreNow() && S.score >= 0.4f) || (forcing && S.score > 0.1f));
		// local density (for the next station; the first stations give the reference)
		if (S.S.points > 0)
		{
			if (basePts == 0)
			{
				ptsHist.push_back(double(S.S.points));
				if (ptsHist.size() >= 5)
					basePts = medianOfCopy(ptsHist);
			}
			else
				dens = std::clamp(std::sqrt(basePts / double(S.S.points)), 1.0, 3.0);
		}
		const double snapTol = 0.03 * dens;
		// the line sits on the feature: every followed point is re-measured in the section
		// (corner of the two surfaces / step of intensity or colour) - no drift of the template
		if (accept)
		{
			int withFeature = 0, lost = 0;
			for (size_t an = 0; an < S.anchors.size() && an < tpl.features.size(); ++an)
			{
				if (tpl.features[an].kind == FEAT_NONE)
					continue;
				++withFeature;
				Vertex q = S.anchors[an];
				FeatureModel f;
				if (measureFeature(src, q, F, tpl.channels, &tpl.features[an], f, 0.06 * dens) && dist(q, S.anchors[an]) <= (inDash ? 0.06 : snapTol))
				{
					if (tpl.anchors.size() == 1)
						S.origin = add(S.origin, sub(q, S.anchors[an]));
					S.anchors[an] = q;
					if (an == 0 && f.kind == FEAT_STRIPE)
						width = float(f.width);
				}
				else
					++lost;
			}
			// no feature is there (any more): only a very clear match of the whole profile goes on
			// (several lines at once: one of them may fade out, e.g. a curb lowered at a driveway)
			// (single line from clicks in the cloud only: with lines picked in the section the user
			//  defined the profile, it is followed by the match of the whole profile)
			if (tpl.anchors.size() == 1 && withFeature && lost == withFeature && !forcing && S.conf < 0.72f)
				accept = false;
			// across a dash gap only the paint itself is taken
			if (inDash && lost)
				accept = false;
		}
		Vertex nd = t;
		double turn = 0;
		if (accept)
		{
			const size_t back = std::min<size_t>(hist.size() - 1, 3);
			nd = unit(sub(S.origin, hist[hist.size() - 1 - back]));
			turn = angleBetween(nd, t);
			// a sharp turn with a weakening match is a corner (or another feature): not rounded off
			if (!forcing && (turn > maxTurn || (turn > cornerTurn && S.conf < 0.8f)))
				accept = false;
		}
		// a lone jump off the path (the neighbouring edge, a car, a shadow) is not taken; three
		// consistent ones in a row are a real shift of the line
		if (accept && !forcing && !inDash && hist.size() >= 6)
		{
			const Vertex d = sub(S.origin, c);
			const Vertex perp = sub(d, mul(t, dot(d, t)));
			const double r = std::sqrt(dot(perp, perp));
			std::vector<double> recent(resHist.end() - std::ptrdiff_t(std::min<size_t>(resHist.size(), 30)), resHist.end());
			const double lim = std::max(0.015 * dens, 4.0 * medianOfCopy(recent));
			if (resHist.size() >= 5 && r > lim && ++outlierRun < 3)
				accept = false;
			else
			{
				if (r <= lim)
					outlierRun = 0;
				else
					outlierRun = 0, resHist.clear(); // the line moved: start the statistics again
				resHist.push_back(r);
			}
		}
		if (accept)
		{
			const Vertex q = S.origin;
			if (inDash)
			{
				R.breaks.push_back(R.pts.size());
				inDash = false;
				gap = 0;
			}
			if (gap > 0)
			{
				// the lost stretch: linearly interpolated (origin and every anchor)
				const size_t k0 = lastGood, k1 = R.pts.size();
				const Vertex a = lastGood ? R.pts[lastGood - 1] : from;
				for (size_t k = k0; k < k1; ++k)
				{
					const double f = double(k - k0 + 1) / double(k1 - k0 + 1);
					R.pts[k] = add(a, mul(sub(q, a), f));
					for (size_t an = 0; an < R.lines.size(); ++an)
					{
						const Vertex aa = lastGood ? R.lines[an][lastGood - 1] : F.at(from, tpl.anchors[an][0], tpl.anchors[an][1]);
						R.lines[an][k] = add(aa, mul(sub(S.anchors[an], aa), f));
					}
				}
				gap = 0;
			}
			const double stepLen = dist(c, q);
			R.length += stepLen;
			if (forcing)
				forced += stepLen;
			c = q;
			R.pts.push_back(q);
			for (size_t an = 0; an < R.lines.size(); ++an)
			{
				R.lines[an].push_back(S.anchors[an]);
				const Vertex d = sub(S.anchors[an], q);
				curOff[an] = {dot(d, F.h), dot(d, F.v)};
			}
			R.score.push_back(S.conf);
			R.width.push_back(width);
			if (!forcing)
				confHist.push_back(S.conf);
			lastGood = R.pts.size();
			hist.push_back(q);
			t = nd;
			// template update: slow while the match is strong, faster while the profile drifts (a
			// lowered curb, a changing edge) but is still clearly recognised
			const float rate = S.conf > 0.9f ? p.adapt : (S.conf >= p.minScore + 0.05f ? 4.0f * p.adapt : 0.f);
			if (rate > 0 && !forcing)
			{
				std::vector<std::vector<float>> w(tpl.ch.size());
				bool ok = true;
				for (size_t ch = 0; ch < tpl.ch.size() && ok; ++ch)
					w[ch] = window(S.S.ch[ch], S.S.n, tpl.n, S.M.da / double(S.S.cell), S.M.db / double(S.S.cell));
				// the measured template drifts slowly toward the new section, the weighted one is rebuilt
				for (size_t ch = 0; ch < tpl.ch.size() && !tpl.raw.empty(); ++ch)
					for (size_t k = 0; k < w[ch].size(); ++k)
						tpl.raw[ch][k] = (1 - rate) * tpl.raw[ch][k] + rate * w[ch][k];
				if (!tpl.raw.empty())
					tpl.ch = weighted(tpl.raw, tpl.mask);
			}
			if (stopNear && R.length > 2.0 && dist(q, *stopNear) < 1.5 * step)
			{
				R.stop = "closed";
				break;
			}
		}
		else
		{
			gap += step;
			if (dashed && gap > double(p.maxGap) + 1e-9 && gap <= double(p.dashGap) + 1e-9 && lastGood > 0)
			{
				// between two dashes: no stations, the path goes on with the curvature so far
				if (!inDash)
				{
					R.pts.resize(lastGood);
					for (auto& L : R.lines)
						L.resize(lastGood);
					R.score.resize(lastGood);
					R.width.resize(lastGood);
					inDash = true;
					startGap();
					// from the last station on the paint (the stations since were placeholders)
					gs = gap - step;
				}
				else
					gs += step;
				c = pred;
				t = gapTan;
				R.length += step;
				continue;
			}
			if (inDash || gap > double(p.maxGap) + 1e-9)
			{
				R.pts.resize(lastGood);
				for (auto& L : R.lines)
					L.resize(lastGood);
				R.score.resize(lastGood);
				R.width.resize(lastGood);
				R.stop = inDash ? "end of paint" : !S.ok && S.S.points < 10 ? "no points" : (turn > maxTurn ? "turn" : "lost");
				R.stopScore = S.conf;
				R.stopTurnDeg = float(turn * 180.0 / kPi);
				break;
			}
			R.length += step;
			c = pred;
			R.pts.push_back(pred);
			for (size_t an = 0; an < R.lines.size(); ++an)
				R.lines[an].push_back(F.at(pred, curOff[an][0], curOff[an][1]));
			R.score.push_back(S.conf);
			R.width.push_back(0);
		}
	}
	// a "dash" of a few stations after a gap is a speck of paint, not the next dash
	if (!R.breaks.empty())
	{
		std::vector<size_t> st{0};
		st.insert(st.end(), R.breaks.begin(), R.breaks.end());
		st.push_back(R.pts.size());
		LineTraceResult C = R;
		C.pts.clear(), C.score.clear(), C.width.clear(), C.breaks.clear();
		for (auto& L : C.lines)
			L.clear();
		for (size_t pc = 0; pc + 1 < st.size(); ++pc)
		{
			if (pc > 0 && st[pc + 1] - st[pc] < 5)
				continue;
			if (pc > 0)
				C.breaks.push_back(C.pts.size());
			for (size_t k = st[pc]; k < st[pc + 1]; ++k)
			{
				C.pts.push_back(R.pts[k]), C.score.push_back(R.score[k]), C.width.push_back(R.width[k]);
				for (size_t an = 0; an < R.lines.size(); ++an)
					C.lines[an].push_back(R.lines[an][k]);
			}
		}
		R = std::move(C);
	}
	R.length = 0;
	Vertex prev = from;
	for (const Vertex& q : R.pts)
		R.length += dist(prev, q), prev = q;
	return R;
}

bool stripeAt(const PointSource& src, const LineTemplate& tpl, size_t an, const Vertex& pos, const Vertex& dir, Vertex& centre, double& width)
{
	if (an >= tpl.features.size() || tpl.features[an].kind != FEAT_STRIPE)
		return false;
	Vertex q = pos;
	FeatureModel f;
	if (!measureFeature(src, q, Frame(unit(dir)), tpl.channels, &tpl.features[an], f, 0.06) || f.kind != FEAT_STRIPE)
		return false;
	centre = q, width = f.width;
	return true;
}

Vertex stripeEnd(const PointSource& src, const LineTemplate& tpl, const Vertex& last, const Vertex& dirIn, double maxLook, bool* found)
{
	if (found)
		*found = false;
	if (tpl.features.empty() || tpl.features[0].kind != FEAT_STRIPE)
		return last;
	const FeatureModel& ref = tpl.features[0];
	const Vertex dir = unit(dirIn);
	const Frame F(dir);
	// profile along the axis: 1 cm bins of the paint's middle; the end where it falls to half way
	// between the paint and the surface beside it
	const double back = 0.3, half = 0.5 * ref.width;
	std::vector<TracePt> pts;
	src.query(add(last, mul(dir, 0.5 * (maxLook - back))), 0.5 * (maxLook + back) + half + 0.25, pts);
	const int nb = int((maxLook + back) / 0.01) + 1;
	std::vector<std::vector<double>> B(nb);
	std::vector<double> paint, beside;
	struct WV
	{
		double w, v;
	};
	std::vector<WV> across; // the paint's position across (the last station may sit off its middle)
	for (const TracePt& q : pts)
	{
		const Vertex d = {q.x - last[0], q.y - last[1], q.z - last[2]};
		const double s = dot(d, F.t), w = dot(d, F.h), z = dot(d, F.v);
		if (std::fabs(z) > 0.06 || s < -back || s > maxLook)
			continue;
		const double v = ref.channel == CH_COLOR ? double(q.r) + q.g + q.b : double(q.i);
		if (s < -0.05 && std::fabs(w) <= half + 0.06)
			across.push_back({w, v});
		if (std::fabs(w) <= 0.4 * half)
		{
			B[std::min(nb - 1, int((s + back) / 0.01))].push_back(v);
			if (s < -0.05)
				paint.push_back(v);
		}
		else if (std::fabs(w) >= half + 0.04 && std::fabs(w) <= half + 0.2 && s < 0)
			beside.push_back(v);
	}
	if (paint.size() < 10 || beside.size() < 10)
		return last;
	const double lp = medianOf(paint), lb = medianOf(beside), thr = 0.5 * (lp + lb), pol = lp > lb ? 1 : -1;
	std::vector<double> m(nb, std::nan(""));
	for (int k = 0; k < nb; ++k)
		if (B[k].size() >= 2)
			m[k] = medianOf(B[k]);
	int lastIn = int((back - 0.05) / 0.01);
	if (lastIn < 0 || lastIn >= nb)
		return last;
	int out = -1, outRun = 0;
	for (int k = lastIn; k < nb; ++k)
	{
		if (std::isnan(m[k]))
			continue;
		if (pol * (m[k] - thr) >= 0)
		{
			lastIn = k, outRun = 0, out = -1;
			continue;
		}
		if (out < 0)
			out = k;
		if (++outRun >= 3)
			break;
	}
	double sEnd;
	if (out < 0)
		return last; // still paint at the end of the look: the end is not here
	else
	{
		const double v1 = m[lastIn], v2 = m[out];
		const double f = std::fabs(v1 - v2) > 1e-9 ? std::clamp((v1 - thr) / (v1 - v2), 0.0, 1.0) : 0.5;
		const double s1 = -back + (lastIn + 0.5) * 0.01, s2 = -back + (out + 0.5) * 0.01;
		sEnd = s1 + f * (s2 - s1);
	}
	// middle of the paint across: between its two edges (half way values)
	double wc = 0;
	{
		std::vector<double> in;
		for (const WV& e : across)
			if (pol * (e.v - thr) > 0)
				in.push_back(e.w);
		if (in.size() >= 10)
		{
			std::sort(in.begin(), in.end());
			wc = 0.5 * (in[in.size() / 20] + in[in.size() - 1 - in.size() / 20]);
			if (std::fabs(wc) > 0.04)
				wc = 0;
		}
	}
	if (found)
		*found = true;
	return add(add(last, mul(dir, sEnd)), mul(F.h, wc));
}

ProfilePlacement placeProfile(const PointSource& src, const LineTemplate& preset, const Vertex& a, const Vertex& b, double search)
{
	ProfilePlacement P;
	if (!preset.ok || preset.n <= 0 || dist(a, b) < 0.02)
		return P;
	const Vertex dir = unit(sub(b, a));
	const Frame F(dir);
	const double slabHalf = 0.06;
	const Raster S = crossSection(src, b, F, slabHalf, preset.half + search, preset.cell, preset.channels, preset.up > 0 ? preset.up + search : 0,
	                              preset.down > 0 ? preset.down + search : 0);
	if (S.points < 10)
		return P;
	const std::vector<double> wch = channelWeights(preset.channels);
	const LineTemplate mir = mirroredTemplate(preset);
	for (int m = 0; m < 2; ++m)
	{
		const LineTemplate& T = m ? mir : preset;
		const Match M = bestMatch(T.ch, T.n, S, wch, 0, 0, -1, T.mask.empty() ? nullptr : &T.mask);
		const float conf = M.score / std::max(1e-3f, T.selfScore);
		if (M.score > 0 && conf > P.confidence)
		{
			P.confidence = conf;
			P.mirrored = m == 1;
			P.tpl = T;
			P.origin = F.at(b, M.da, M.db);
		}
	}
	if (P.confidence <= 0)
		return P;
	P.tpl.seedB = P.origin;
	P.tpl.seedA = sub(P.origin, sub(b, a));
	P.ok = true;
	return P;
}

std::string templateToText(const LineTemplate& t)
{
	std::ostringstream o;
	o.precision(7);
	o << "SNTPL 1\n" << t.n << ' ' << t.cell << ' ' << t.half << ' ' << t.channels << ' ' << t.selfScore << '\n';
	auto vec = [&](const std::vector<float>& v) {
		o << v.size();
		for (float x : v)
			o << ' ' << x;
		o << '\n';
	};
	o << t.ch.size() << '\n';
	for (const auto& c : t.ch)
		vec(c);
	o << t.raw.size() << '\n';
	for (const auto& c : t.raw)
		vec(c);
	vec(t.mask);
	o << t.anchors.size() << '\n';
	for (const auto& a : t.anchors)
		o << a[0] << ' ' << a[1] << '\n';
	o << t.patches.size() << '\n';
	for (const auto& pa : t.patches)
	{
		o << pa.size() << '\n';
		for (const auto& c : pa)
			vec(c);
	}
	o << t.features.size() << '\n';
	for (const auto& f : t.features)
		o << f.kind << ' ' << f.arm1[0] << ' ' << f.arm1[1] << ' ' << f.arm2[0] << ' ' << f.arm2[1] << ' ' << f.channel << ' ' << f.axis[0] << ' ' << f.axis[1] << ' ' << f.axis[2]
		  << ' ' << f.sign << ' ' << f.strength << ' ' << f.width << ' ' << f.polarity << '\n';
	if (t.up > 0 || t.down > 0)
		o << "VW " << t.up << ' ' << t.down << '\n';
	return o.str();
}

bool templateFromText(const std::string& s, LineTemplate& t)
{
	std::istringstream in(s);
	std::string magic;
	int ver = 0;
	in >> magic >> ver;
	if (magic != "SNTPL" || ver != 1)
		return false;
	LineTemplate T;
	in >> T.n >> T.cell >> T.half >> T.channels >> T.selfScore;
	auto vec = [&](std::vector<float>& v) {
		size_t n = 0;
		in >> n;
		if (!in || n > 4000000)
			return false;
		v.resize(n);
		for (float& x : v)
			in >> x;
		return bool(in);
	};
	size_t nc = 0;
	in >> nc;
	if (!in || nc > 3)
		return false;
	T.ch.resize(nc);
	for (auto& c : T.ch)
		if (!vec(c))
			return false;
	in >> nc;
	if (!in || nc > 3)
		return false;
	T.raw.resize(nc);
	for (auto& c : T.raw)
		if (!vec(c))
			return false;
	if (!vec(T.mask))
		return false;
	size_t na = 0;
	in >> na;
	if (!in || na > 64)
		return false;
	T.anchors.resize(na);
	for (auto& a : T.anchors)
		in >> a[0] >> a[1];
	in >> na;
	if (!in || na > 64)
		return false;
	T.patches.resize(na);
	for (auto& pa : T.patches)
	{
		size_t k = 0;
		in >> k;
		if (!in || k > 3)
			return false;
		pa.resize(k);
		for (auto& c : pa)
			if (!vec(c))
				return false;
	}
	in >> na;
	if (!in || na > 64)
		return false;
	T.features.resize(na);
	for (auto& f : T.features)
		in >> f.kind >> f.arm1[0] >> f.arm1[1] >> f.arm2[0] >> f.arm2[1] >> f.channel >> f.axis[0] >> f.axis[1] >> f.axis[2] >> f.sign >> f.strength >> f.width >> f.polarity;
	if (!in || T.n <= 0 || T.ch.empty() || T.ch[0].size() != size_t(T.n) * size_t(T.n))
		return false;
	std::string tag;
	if (in >> tag && tag == "VW")
		in >> T.up >> T.down;
	T.ok = true;
	t = std::move(T);
	return true;
}

Vertex lineDirectionAt(const PointSource& src, const LineTemplate& tpl, const Vertex& point, const Vertex& approx, const LineTraceParams& p, double maxTurnDeg,
                       float* confidence)
{
	if (confidence)
		*confidence = 0;
	if (!tpl.ok)
		return unit(approx);
	const double look = std::max(0.15, 2.0 * double(p.step));
	const Vertex a0 = unit(approx);
	const double h0 = std::atan2(a0[1], a0[0]), hz = std::hypot(a0[0], a0[1]);
	float best = -1;
	Vertex bestDir = a0;
	for (double d = -maxTurnDeg; d <= maxTurnDeg + 1e-9; d += 5.0)
	{
		const double ang = h0 + d * kPi / 180.0;
		const Vertex dir = unit(Vertex{std::cos(ang) * hz, std::sin(ang) * hz, a0[2]});
		const Frame F(dir);
		const StationFit S = fitStation(src, tpl, add(point, mul(dir, look)), F, p, double(p.search));
		if (S.ok && S.score > best)
		{
			best = S.score;
			bestDir = unit(sub(S.origin, point));
		}
	}
	if (confidence)
		*confidence = best > 0 ? best / tpl.selfScore : 0.f;
	return bestDir;
}

bool lineCorner(const Vertex& a, const Vertex& da, const Vertex& b, const Vertex& db, Vertex& corner, double& s, double& t)
{
	const Vertex w = sub(a, b);
	const double A = dot(da, da), B = dot(da, db), C = dot(db, db), D = dot(da, w), E = dot(db, w);
	const double den = A * C - B * B;
	if (den < 1e-9 * A * C)
		return false;
	s = (B * E - C * D) / den;
	t = (A * E - B * D) / den;
	corner = mul(add(add(a, mul(da, s)), add(b, mul(db, t))), 0.5);
	return true;
}

LineExtension extendLine(const PointSource& src, LineTemplate& tpl, const Vertex& E, const Vertex& endDir, Vertex Q, const LineTraceParams& p)
{
	LineExtension X;
	X.lines.resize(tpl.anchors.size());
	const double gapLen = dist(E, Q);
	if (gapLen < 1e-3)
		return X;
	const Vertex approx = unit(sub(Q, E));
	X.snapConfidence = snapToLine(src, tpl, approx, p, Q);
	const Vertex d2 = lineDirectionAt(src, tpl, Q, approx, p, 90.0);
	// anchors at Q
	const StationFit atQ = fitStation(src, tpl, Q, Frame(d2), p, 0.02);
	std::vector<Vertex> qAnch;
	for (size_t an = 0; an < tpl.anchors.size(); ++an)
		qAnch.push_back(atQ.ok ? atQ.anchors[an] : Frame(d2).at(Q, tpl.anchors[an][0], tpl.anchors[an][1]));
	// fill the stretch between E and Q from Q backwards (mirrored template)
	LineTemplate back = mirroredTemplate(tpl);
	LineTraceParams pb = p;
	pb.maxLength = float(gapLen + 0.5);
	pb.adapt = 0;
	const LineTraceResult B = traceLine(src, back, Q, mul(d2, -1.0), pb);
	size_t nFill = 0;
	for (const Vertex& q : B.pts)
	{
		if (dot(sub(q, E), approx) <= 0.5 * double(p.step))
			break;
		++nFill;
	}
	// a sharp change of direction: corner where the two legs meet (per anchor)
	const double ang = angleBetween(unit(endDir), d2);
	if (ang > 25.0 * kPi / 180.0)
	{
		const Vertex start = nFill ? B.pts[nFill - 1] : Q;
		Vertex C;
		double s = 0, t = 0;
		if (lineCorner(E, unit(endDir), start, d2, C, s, t) && s > -0.3 && s < gapLen + 1.0 && t < 0.3 && t > -(gapLen + 1.0))
		{
			X.pts.push_back(C);
			X.corner = true;
			// anchors: corner of each anchor line (anchor offsets kept across the corner)
			for (size_t an = 0; an < tpl.anchors.size(); ++an)
			{
				const Vertex Ea = add(E, sub(Frame(endDir).at(E, tpl.anchors[an][0], tpl.anchors[an][1]), E));
				const Vertex Sa = nFill ? B.lines[an][nFill - 1] : qAnch[an];
				Vertex Ca;
				double s2 = 0, t2 = 0;
				X.lines[an].push_back(lineCorner(Ea, unit(endDir), Sa, d2, Ca, s2, t2) ? Ca : C);
			}
		}
	}
	for (size_t k = nFill; k-- > 0;)
	{
		X.pts.push_back(B.pts[k]);
		for (size_t an = 0; an < tpl.anchors.size(); ++an)
			X.lines[an].push_back(B.lines[an][k]);
	}
	X.pts.push_back(Q);
	for (size_t an = 0; an < tpl.anchors.size(); ++an)
		X.lines[an].push_back(qAnch[an]);
	X.forward = traceLine(src, tpl, Q, d2, p);
	X.pts.insert(X.pts.end(), X.forward.pts.begin(), X.forward.pts.end());
	for (size_t an = 0; an < tpl.anchors.size(); ++an)
		X.lines[an].insert(X.lines[an].end(), X.forward.lines[an].begin(), X.forward.lines[an].end());
	X.ok = true;
	return X;
}

// =====================================================================================
// cross-section view

void sectionFrame(const Vertex& dir, Vertex& h, Vertex& v)
{
	const Frame F(dir);
	h = F.h;
	v = F.v;
}

std::vector<SectionPt> sectionPoints(const PointSource& src, const Vertex& centre, const Vertex& dir, double half, double slabHalf)
{
	const Frame F(dir);
	std::vector<TracePt> pts;
	src.query(centre, std::sqrt(slabHalf * slabHalf + 2 * half * half), pts);
	std::vector<SectionPt> out;
	out.reserve(pts.size());
	for (const TracePt& p : pts)
	{
		const Vertex q = {p.x - centre[0], p.y - centre[1], p.z - centre[2]};
		if (std::fabs(dot(q, F.t)) > slabHalf)
			continue;
		const double a = dot(q, F.h), b = dot(q, F.v);
		if (std::fabs(a) > half || std::fabs(b) > half)
			continue;
		out.push_back(SectionPt{float(a), float(b), p.i, p.r, p.g, p.b});
	}
	return out;
}

std::array<double, 2> sectionCorner(const std::vector<SectionPt>& pts, double a, double b, double radius)
{
	std::vector<std::array<double, 2>> near;
	double best = 1e300;
	std::array<double, 2> nearest = {a, b};
	for (const SectionPt& p : pts)
	{
		const double d = std::hypot(p.a - a, p.b - b);
		if (d < best)
			best = d, nearest = {p.a, p.b};
		if (d <= radius)
			near.push_back({p.a, p.b});
	}
	if (near.size() < 6)
		return nearest;
	// chord between the two most distant points of the neighbourhood
	size_t i0 = 0, i1 = 0;
	double far = -1;
	for (size_t i = 0; i < near.size(); i += std::max<size_t>(1, near.size() / 200))
		for (size_t j = i + 1; j < near.size(); j += std::max<size_t>(1, near.size() / 200))
		{
			const double d = std::hypot(near[i][0] - near[j][0], near[i][1] - near[j][1]);
			if (d > far)
				far = d, i0 = i, i1 = j;
		}
	const double ux = near[i1][0] - near[i0][0], uy = near[i1][1] - near[i0][1], ul = std::hypot(ux, uy);
	if (!(ul > 0))
		return nearest;
	double bestD = -1;
	std::array<double, 2> knee = nearest;
	for (const auto& q : near)
	{
		const double d = std::fabs((q[0] - near[i0][0]) * uy - (q[1] - near[i0][1]) * ux) / ul;
		if (d > bestD)
			bestD = d, knee = q;
	}
	return bestD > 0.005 ? knee : nearest;
}


std::vector<double> stepHeights(const PointSource& src, const std::vector<Vertex>& line, double reach)
{
	std::vector<double> out(line.size(), std::nan(""));
	for (size_t k = 0; k < line.size(); ++k)
	{
		const size_t ka = k ? k - 1 : 0, kb = std::min(line.size() - 1, k + 1);
		if (ka == kb)
			continue;
		Vertex d = sub(line[kb], line[ka]);
		d[2] = 0;
		if (std::sqrt(dot(d, d)) < 1e-6)
			continue;
		const std::vector<SectionPt> P = sectionPoints(src, line[k], unit(d), reach + 0.05, 0.05);
		std::vector<double> L, R;
		for (const SectionPt& q : P)
		{
			if (std::fabs(q.b) > 1.0)
				continue;
			if (q.a < -0.05 && q.a > -reach)
				L.push_back(q.b);
			else if (q.a > 0.05 && q.a < reach)
				R.push_back(q.b);
		}
		if (L.size() < 5 || R.size() < 5)
			continue;
		auto med = [](std::vector<double>& v) {
			std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
			return v[v.size() / 2];
		};
		out[k] = std::fabs(med(R) - med(L));
	}
	return out;
}

} // namespace edgecore
