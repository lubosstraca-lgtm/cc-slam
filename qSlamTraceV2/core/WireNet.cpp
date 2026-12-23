#include "WireNet.h"

#include "Parallel.h"
#include "SymEigen3.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace v2
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kVoxel = 0.02;  //!< (m) points are thinned to
constexpr double kRadius = 0.03; //!< (m) the wire's points lie this close to its axis
constexpr double kStep = 0.5;    //!< (m) between stations
constexpr double kMemory = 8.0;  //!< (m) of the wire the prediction comes from
constexpr double kSlab = 0.25;   //!< (m) half thickness of a section

Vertex operator+(const Vertex& a, const Vertex& b)
{
	return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
Vertex operator-(const Vertex& a, const Vertex& b)
{
	return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
Vertex operator*(const Vertex& a, double s)
{
	return {a[0] * s, a[1] * s, a[2] * s};
}
double dot(const Vertex& a, const Vertex& b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
double norm(const Vertex& a)
{
	return std::sqrt(dot(a, a));
}
Vertex unit(const Vertex& a)
{
	const double n = norm(a);
	return n > 1e-12 ? a * (1.0 / n) : Vertex{1, 0, 0};
}
double degCos(double deg)
{
	return std::cos(deg * kPi / 180.0);
}

// ------------------------------------------------------------------------------------------- points

//! points in cells of 25 cm: either all given at once, or loaded from a point source where asked for
class Cells
{
public:
	using Pt = std::array<float, 3>;
	static constexpr double kCell = 0.25;

	Cells() = default;
	explicit Cells(const PointSource& src)
	    : m_src(&src)
	{
	}

	static uint64_t key(int64_t x, int64_t y, int64_t z)
	{
		constexpr int64_t o = int64_t(1) << 20;
		return (uint64_t(x + o) << 42) | (uint64_t(y + o) << 21) | uint64_t(z + o);
	}
	static uint64_t keyOf(double x, double y, double z, double cell)
	{
		return key(int64_t(std::floor(x / cell)), int64_t(std::floor(y / cell)), int64_t(std::floor(z / cell)));
	}

	//! adds points (no two calls may share a cell); they are reordered by cell
	void add(std::vector<Pt>& pts) const
	{
		std::vector<std::pair<uint64_t, uint32_t>> k(pts.size());
		for (size_t i = 0; i < pts.size(); ++i)
			k[i] = {keyOf(pts[i][0], pts[i][1], pts[i][2], kCell), uint32_t(i)};
		std::sort(k.begin(), k.end());
		const size_t base = m_pts.size();
		m_pts.reserve(base + pts.size());
		for (size_t i = 0; i < k.size();)
		{
			size_t j = i;
			for (; j < k.size() && k[j].first == k[i].first; ++j)
				m_pts.push_back(pts[k[j].second]);
			m_cells[k[i].first] = {uint32_t(base + i), uint32_t(base + j)};
			i = j;
		}
	}

	size_t size() const { return m_pts.size(); }
	Vertex at(size_t i) const { return {m_pts[i][0], m_pts[i][1], m_pts[i][2]}; }

	//! points in the 27 cells around q
	size_t around(const Vertex& q) const
	{
		load(q, 2 * kCell);
		int64_t c[3];
		for (size_t a = 0; a < 3; ++a)
			c[a] = int64_t(std::floor(q[a] / kCell));
		size_t n = 0;
		for (int x = -1; x <= 1; ++x)
			for (int y = -1; y <= 1; ++y)
				for (int z = -1; z <= 1; ++z)
				{
					const auto it = m_cells.find(key(c[0] + x, c[1] + y, c[2] + z));
					if (it != m_cells.end())
						n += it->second.second - it->second.first;
				}
		return n;
	}

	//! f(index, point - q) for the points within r of q
	template <class F>
	void ball(const Vertex& q, double r, F&& f) const
	{
		load(q, r);
		int64_t a[3], b[3];
		for (size_t i = 0; i < 3; ++i)
			a[i] = int64_t(std::floor((q[i] - r) / kCell)), b[i] = int64_t(std::floor((q[i] + r) / kCell));
		for (int64_t x = a[0]; x <= b[0]; ++x)
			for (int64_t y = a[1]; y <= b[1]; ++y)
				for (int64_t z = a[2]; z <= b[2]; ++z)
				{
					const auto it = m_cells.find(key(x, y, z));
					if (it == m_cells.end())
						continue;
					for (uint32_t i = it->second.first; i < it->second.second; ++i)
					{
						const Vertex d = {m_pts[i][0] - q[0], m_pts[i][1] - q[1], m_pts[i][2] - q[2]};
						if (dot(d, d) <= r * r)
							f(i, d);
					}
				}
	}

private:
	//! blocks of 8 cells (2 m) are read from the source at the first touch
	void load(const Vertex& q, double r) const
	{
		if (!m_src)
			return;
		constexpr double kBlock = 8 * kCell;
		int64_t a[3], b[3];
		for (size_t i = 0; i < 3; ++i)
			a[i] = int64_t(std::floor((q[i] - r) / kBlock)), b[i] = int64_t(std::floor((q[i] + r) / kBlock));
		for (int64_t x = a[0]; x <= b[0]; ++x)
			for (int64_t y = a[1]; y <= b[1]; ++y)
				for (int64_t z = a[2]; z <= b[2]; ++z)
				{
					if (!m_blocks.insert(key(x, y, z)).second)
						continue;
					const Vertex c = {(double(x) + 0.5) * kBlock, (double(y) + 0.5) * kBlock, (double(z) + 0.5) * kBlock};
					m_src->query(c, 0.5 * kBlock * 1.7321, m_buf);
					struct Sum
					{
						double x = 0, y = 0, z = 0;
						int n = 0;
					};
					std::unordered_map<uint64_t, Sum> vox;
					for (const edgecore::TracePt& p : m_buf)
					{
						if (int64_t(std::floor(p.x / kBlock)) != x || int64_t(std::floor(p.y / kBlock)) != y || int64_t(std::floor(p.z / kBlock)) != z)
							continue;
						Sum& s = vox[keyOf(p.x - c[0], p.y - c[1], p.z - c[2], kVoxel)];
						s.x += p.x, s.y += p.y, s.z += p.z, ++s.n;
					}
					std::vector<Pt> pts;
					pts.reserve(vox.size());
					for (const auto& v : vox)
						pts.push_back({float(v.second.x / v.second.n), float(v.second.y / v.second.n), float(v.second.z / v.second.n)});
					// a mean rounded over the block's border would replace the neighbour's cell
					pts.erase(std::remove_if(pts.begin(), pts.end(),
					                         [&](const Pt& p) {
						                         return int64_t(std::floor(p[0] / kBlock)) != x || int64_t(std::floor(p[1] / kBlock)) != y ||
						                                int64_t(std::floor(p[2] / kBlock)) != z;
					                         }),
					          pts.end());
					add(pts);
				}
	}

	const PointSource* m_src = nullptr;
	mutable std::vector<Pt> m_pts;
	mutable std::unordered_map<uint64_t, std::pair<uint32_t, uint32_t>> m_cells;
	mutable std::unordered_set<uint64_t> m_blocks;
	mutable std::vector<edgecore::TracePt> m_buf;
};

// ------------------------------------------------------------------------------------- a piece of wire

//! a short thin straight piece through a point
struct Stick
{
	bool ok = false;
	Vertex p{0, 0, 0}, d{1, 0, 0};
	double alone = 0; //!< share of its points among those within 15 cm
	int n = 0;
};

Stick stickAt(const Cells& G, const Vertex& q, double half = 0.5)
{
	Stick S;
	if (G.around(q) > 700)
		return S; // a wall, a crown, a beam
	std::vector<Vertex> N;
	G.ball(q, half, [&](uint32_t, const Vertex& d) { N.push_back(d); });
	if (N.size() < 8)
		return S;
	Vertex c{0, 0, 0}, d{1, 0, 0};
	bool have = false;
	double tol = 0;
	auto off = [&](const Vertex& x) {
		const Vertex r = x - c;
		return norm(r - d * dot(r, d));
	};
	auto in = [&](const Vertex& x) { return have ? off(x) <= tol : norm(x) <= 0.2; };
	double rms = 0;
	for (int it = 0; it < 4; ++it)
	{
		tol = it < 2 ? 0.06 : kRadius;
		Vertex m{0, 0, 0};
		int n = 0;
		for (const Vertex& x : N)
			if (in(x))
				m = m + x, ++n;
		if (n < 6)
			return S;
		m = m * (1.0 / n);
		double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
		for (const Vertex& x : N)
		{
			if (!in(x))
				continue;
			const Vertex r = x - m;
			for (size_t a = 0; a < 3; ++a)
				for (size_t b = 0; b < 3; ++b)
					A[a][b] += r[a] * r[b];
		}
		double ev[3], W[3][3];
		slamnrm::eigenSym3(A, ev, W);
		d = unit({W[0][2], W[1][2], W[2][2]});
		c = m;
		have = true;
		rms = std::sqrt(std::max(0.0, ev[0] + ev[1]) / n);
	}
	int core = 0, near = 0;
	double lo = 1e9, hi = -1e9;
	for (const Vertex& x : N)
	{
		const double e = off(x), a = dot(x - c, d);
		if (e <= kRadius)
			++core, lo = std::min(lo, a), hi = std::max(hi, a);
		else if (e <= 0.15)
			++near;
	}
	S.p = q + c;
	S.d = d;
	S.n = core;
	S.alone = double(core) / std::max(1, core + near);
	S.ok = core >= 8 && hi - lo > 1.4 * half && rms < 0.018 && std::fabs(d[2]) < 0.6 && S.alone > 0.6;
	return S;
}

//! the wire found in a section
struct Hit
{
	bool ok = false;
	Vertex p{0, 0, 0};
	int n = 0;
	double alone = 0;
};

//! the compact cluster nearest to the predicted point `c` in a section across `d`
Hit hitAt(const Cells& G, const Vertex& c, const Vertex& d, double gate, double slab, int minN = 3)
{
	Hit H;
	const double R = std::max(gate + kRadius, 0.13);
	std::vector<Vertex> q;
	G.ball(c, std::hypot(R, slab), [&](uint32_t, const Vertex& x) {
		const double a = dot(x, d);
		if (std::fabs(a) > slab)
			return;
		const Vertex e = x - d * a;
		if (norm(e) <= R)
			q.push_back(e);
	});
	if (int(q.size()) < minN)
		return H;
	std::vector<Vertex> starts{{0, 0, 0}};
	for (size_t i = 0; i < q.size(); i += std::max<size_t>(1, q.size() / 24))
		if (norm(q[i]) <= gate + kRadius)
			starts.push_back(q[i]);
	double best = -1;
	for (Vertex m : starts)
	{
		int n = 0;
		for (int it = 0; it < 8; ++it)
		{
			Vertex t{0, 0, 0};
			n = 0;
			for (const Vertex& x : q)
				if (norm(x - m) <= kRadius)
					t = t + x, ++n;
			if (n < minN)
				break;
			t = t * (1.0 / n);
			const double mv = norm(t - m);
			m = t;
			if (mv < 3e-4)
				break;
		}
		const double off = norm(m);
		if (n < minN || off > gate)
			continue;
		int near = 0;
		for (const Vertex& x : q)
		{
			const double e = norm(x - m);
			if (e > kRadius && e <= 0.1)
				++near;
		}
		const double alone = double(n) / (n + 0.5 * near);
		const double score = std::min(1.0, n / 8.0) * (0.3 + alone) * std::exp(-0.5 * off * off / (0.2 * gate * gate + 1e-6));
		if (score > best)
			best = score, H.ok = true, H.p = c + m, H.n = n, H.alone = alone;
	}
	return H;
}

// ----------------------------------------------------------------------------------------- prediction

//! least squares y = c0 + c1 s (+ c2 s^2)
void fitPoly(const std::vector<double>& s, const std::vector<double>& y, bool quad, double c[3])
{
	double S[5] = {0, 0, 0, 0, 0}, Y[3] = {0, 0, 0};
	for (size_t i = 0; i < s.size(); ++i)
	{
		double t = 1;
		for (int e = 0; e < 5; ++e)
		{
			S[e] += t;
			if (e < 3)
				Y[e] += t * y[i];
			t *= s[i];
		}
	}
	c[0] = c[1] = c[2] = 0;
	if (quad)
	{
		const double A = S[0], B = S[1], C = S[2], D = S[3], E = S[4];
		const double det = A * (C * E - D * D) - B * (B * E - C * D) + C * (B * D - C * C);
		if (std::fabs(det) > 1e-9)
		{
			c[0] = (Y[0] * (C * E - D * D) - B * (Y[1] * E - D * Y[2]) + C * (Y[1] * D - C * Y[2])) / det;
			c[1] = (A * (Y[1] * E - Y[2] * D) - Y[0] * (B * E - C * D) + C * (B * Y[2] - Y[1] * C)) / det;
			c[2] = (A * (C * Y[2] - D * Y[1]) - B * (B * Y[2] - C * Y[1]) + Y[0] * (B * D - C * C)) / det;
			return;
		}
	}
	const double det = S[0] * S[2] - S[1] * S[1];
	if (std::fabs(det) < 1e-9)
	{
		c[0] = Y[0] / std::max(1.0, S[0]);
		return;
	}
	c[0] = (Y[0] * S[2] - Y[1] * S[1]) / det;
	c[1] = (S[0] * Y[1] - S[1] * Y[0]) / det;
}

//! where the wire goes on: fitted to the stations behind the end (back to the last kink at most)
struct Prediction
{
	Vertex o{0, 0, 0};               //!< the end
	double ux = 1, uy = 0;           //!< direction in plan
	double side[3] = {0, 0, 0}, up[3] = {0, 0, 0};
	double length = 0;               //!< (m) of the wire it comes from
	Vertex pos(double s) const
	{
		const double e = side[0] + s * (side[1] + s * side[2]), z = up[0] + s * (up[1] + s * up[2]);
		return {o[0] + ux * s - uy * e, o[1] + uy * s + ux * e, o[2] + z};
	}
	Vertex dir(double s) const
	{
		const double e = side[1] + 2 * side[2] * s, z = up[1] + 2 * up[2] * s;
		return unit({ux - uy * e, uy + ux * e, z});
	}
};

Prediction predict(const std::vector<Station>& st, size_t from, const Vertex& d0, double memory)
{
	Prediction P;
	P.o = st.back().pos;
	size_t i = st.size() - 1;
	while (i > from && P.length < memory)
	{
		P.length += norm(st[i].pos - st[i - 1].pos);
		--i;
	}
	const Vertex d = P.length > 0.4 ? unit(st.back().pos - st[i].pos) : d0;
	const double h = std::max(1e-6, std::hypot(d[0], d[1]));
	P.ux = d[0] / h, P.uy = d[1] / h;
	P.up[1] = d[2] / h;
	if (P.length <= 0.4)
		return P;
	std::vector<double> s, e, z;
	for (size_t k = i; k < st.size(); ++k)
	{
		const Vertex r = st[k].pos - P.o;
		s.push_back(r[0] * P.ux + r[1] * P.uy);
		e.push_back(-r[0] * P.uy + r[1] * P.ux);
		z.push_back(r[2]);
	}
	const bool enough = P.length > 3 && s.size() >= 6;
	fitPoly(s, e, false, P.side);
	fitPoly(s, z, enough, P.up);
	if (enough)
	{
		// curved in plan only when a straight line does not fit (wind, a pulled-off contact wire)
		double r2 = 0;
		for (size_t k = 0; k < s.size(); ++k)
		{
			const double t = e[k] - P.side[0] - P.side[1] * s[k];
			r2 += t * t;
		}
		if (std::sqrt(r2 / double(s.size())) > 0.012)
			fitPoly(s, e, true, P.side);
	}
	return P;
}

// ------------------------------------------------------------------------------------------ following

class Follower
{
public:
	Follower(const Cells& G, double maxGap, double maxTurnDeg)
	    : m_G(G)
	    , m_maxGap(maxGap)
	    , m_maxTurn(std::clamp(maxTurnDeg, 5.0, 60.0))
	{
	}

	//! all wires at once: points belong to the wire that took them first
	void useClaims() { m_claim.assign(m_G.size(), -1); }
	//! share of the points around `c` taken by other wires than `self`
	double claimed(const Vertex& c, int self) const
	{
		int n = 0, k = 0;
		m_G.ball(c, kRadius + 0.01, [&](uint32_t i, const Vertex&) {
			++n;
			if (m_claim[i] >= 0 && m_claim[i] != self)
				++k;
		});
		return n ? double(k) / n : 0.0;
	}
	//! the other wire holding most points around `c`
	int owner(const Vertex& c, int self) const
	{
		std::unordered_map<int, int> n;
		m_G.ball(c, kRadius + 0.01, [&](uint32_t i, const Vertex&) {
			if (m_claim[i] >= 0 && m_claim[i] != self)
				++n[m_claim[i]];
		});
		int best = -1, most = 0;
		for (const auto& k : n)
			if (k.second > most)
				best = k.first, most = k.second;
		return best;
	}
	bool taken(size_t i) const { return m_claim[i] >= 0; }
	void take(size_t i, int id) { m_claim[i] = id; }
	void takeAlong(const std::vector<Station>& st, int id)
	{
		for (size_t i = 1; i < st.size(); ++i)
		{
			if (st[i].bridged)
				continue;
			const Vertex a = st[i - 1].pos, u = st[i].pos - a;
			const int k = std::max(1, int(norm(u) / 0.04));
			for (int j = 0; j <= k; ++j)
				m_G.ball(a + u * (double(j) / k), kRadius + 0.01, [&](uint32_t q, const Vertex&) {
					if (m_claim[q] < 0)
						m_claim[q] = id;
				});
		}
	}

	bool askAtForks = false; //!< stop when two ways on at a kink are about as good
	bool skipFork = false;   //!< ... but not at the first one (already looked at)
	int maxStations = -1;    //!< new stations, < 0 = no limit
	double maxLength = 5000;
	int joinWire = -1;       //!< after "join": the wire it lies on and where it came to it
	Vertex joinAt{0, 0, 0};

	//! `from`: the station the memory starts at (the last kink); `self`: its number when wires are claimed
	std::string go(std::vector<Station>& st, Vertex d, size_t from, int self = -1)
	{
		const size_t n0 = st.size();
		size_t shared = 0;
		double length = 0;
		while (length < maxLength)
		{
			if (maxStations >= 0 && int(st.size() - n0) >= maxStations)
				return "steps";
			const Vertex last = st.back().pos;
			Station s;
			s.w[0] = 1;
			s.piece = st.back().piece;
			bool ok = nextStation(st, from, d, s) || sparseStation(st, from, d, s);
			if (!ok)
			{
				Vertex np, nd;
				bool unclear = false;
				if (kinkAhead(st, from, d, np, nd, unclear))
				{
					if (unclear && askAtForks && !skipFork)
						return "fork";
					skipFork = false;
					st.back().kink = true;
					from = st.size() - 1;
					d = nd;
					s.pos = np;
					s.conf = 0.6f;
					ok = true;
				}
				else
					ok = overGap(st, from, d, s);
			}
			if (!ok)
				return "end";
			const double step = norm(s.pos - last);
			if (step < 0.05)
				return "end";
			s.dir = unit(s.pos - last);
			length += step;
			st.push_back(s);
			if (m_claim.empty())
				continue;
			// on another wire for ten stations: the end is where it joined
			shared = claimed(s.pos, self) > 0.7 ? shared + 1 : 0;
			if (shared >= 10)
			{
				joinAt = st[std::max(n0, st.size() - shared)].pos;
				joinWire = owner(s.pos, self);
				st.resize(std::max(n0, st.size() - shared));
				return "join";
			}
		}
		return "max length";
	}

private:
	static void set(Station& s, const Hit& H)
	{
		s.pos = H.p;
		s.conf = float(H.alone);
	}

	//! half a metre on; the prediction from 8 m, then from the last metres only
	bool nextStation(const std::vector<Station>& st, size_t from, const Vertex& d, Station& s) const
	{
		for (const double memory : {kMemory, 2.5, 1.0})
		{
			const Prediction P = predict(st, from, d, memory);
			for (const double a : {kStep, 0.25, 1.0})
			{
				const double gate = P.length > 2 ? 0.022 + 0.012 * a : 0.03 + 0.04 * a;
				const Hit H = hitAt(m_G, P.pos(a), P.dir(a), gate, kSlab * std::min(1.0, 2 * a));
				if (H.ok && H.alone > 0.35)
				{
					set(s, H);
					return true;
				}
			}
			if (P.length < memory)
				break;
		}
		return false;
	}

	//! few points per metre (far from the scanner): longer sections, only along a well known direction
	bool sparseStation(const std::vector<Station>& st, size_t from, const Vertex& d, Station& s) const
	{
		const Prediction P = predict(st, from, d, kMemory);
		if (P.length <= 4)
			return false;
		for (const double a : {1.0, 1.5, 2.5})
		{
			const Hit H = hitAt(m_G, P.pos(a), P.dir(a), 0.03 + 0.012 * a, 0.75, 3);
			if (H.ok && H.alone > 0.6)
			{
				set(s, H);
				return true;
			}
		}
		return false;
	}

	//! a support: the wire goes on from the end in another direction
	bool kinkAhead(const std::vector<Station>& st, size_t from, const Vertex& d0, Vertex& np, Vertex& nd, bool& unclear) const
	{
		const Prediction P = predict(st, from, d0, 2.5);
		const Vertex end = st.back().pos, d = P.dir(0);
		struct Way
		{
			double cost;
			Vertex p, d;
		};
		std::vector<Way> ways;
		double best = 1e9;
		for (const double s : {0.5, 0.8, 1.2, 1.8, 2.5})
		{
			const double R = s * std::tan(m_maxTurn * kPi / 180.0) + 0.05;
			std::vector<Vertex> q;
			m_G.ball(end + d * s, std::hypot(R, 0.08), [&](uint32_t i, const Vertex& x) {
				if (std::fabs(dot(x, d)) < 0.08)
					q.push_back(m_G.at(i));
			});
			std::vector<Vertex> tried;
			for (size_t i = 0; i < q.size(); i += std::max<size_t>(1, q.size() / 60))
			{
				bool dup = false;
				for (const Vertex& t : tried)
					dup = dup || norm(t - q[i]) < 0.04;
				if (dup)
					continue;
				tried.push_back(q[i]);
				const Stick S = stickAt(m_G, q[i], 0.35);
				if (!S.ok)
					continue;
				const Vertex u = dot(S.d, d) < 0 ? S.d * -1.0 : S.d;
				const double ca = dot(u, d);
				if (ca < degCos(m_maxTurn))
					continue;
				// the piece must start at the end of the wire
				const Vertex r = end - S.p;
				const double off = norm(r - u * dot(r, u));
				if (off > 0.03 + 0.04 * s)
					continue;
				Way w;
				w.cost = std::acos(std::min(1.0, ca)) * 180.0 / kPi / 10.0 + off / 0.03 + 0.4 * s;
				w.p = S.p + u * dot(q[i] - S.p, u);
				w.d = u;
				if (norm(w.p - end) <= 0.1)
					continue;
				ways.push_back(w);
				best = std::min(best, w.cost);
			}
			if (best < 2.5)
				break;
		}
		if (ways.empty())
			return false;
		std::sort(ways.begin(), ways.end(), [](const Way& a, const Way& b) { return a.cost < b.cost; });
		np = ways[0].p, nd = ways[0].d;
		unclear = false;
		for (const Way& w : ways)
			unclear = unclear || (w.cost < ways[0].cost + m_unclearCost && dot(w.d, nd) < degCos(m_unclearDeg));
		return true;
	}

	//! an unseen stretch (a tree, a support, a shadow): a piece in the same direction lying on the prediction
	bool overGap(const std::vector<Station>& st, size_t from, const Vertex& d, Station& s) const
	{
		const Prediction P = predict(st, from, d, kMemory);
		for (double a = 1.5; a <= m_maxGap; a += 0.4)
		{
			if (P.length < 1.5 && a > 3)
				break;
			const Hit H = hitAt(m_G, P.pos(a), P.dir(a), std::min(0.4, 0.04 + 0.02 * a), kSlab, 4);
			bool ok = H.ok && H.alone >= 0.5;
			if (ok)
			{
				const Stick S = stickAt(m_G, H.p);
				ok = S.ok && std::fabs(dot(S.d, P.dir(a))) >= degCos(4 + 0.3 * a);
			}
			if (ok)
				set(s, H);
			else if (P.length > 6 && a <= 10)
			{
				// far from the scanner: a few points with nothing around them, right where the wire should be
				const Hit F = hitAt(m_G, P.pos(a), P.dir(a), 0.04 + 0.012 * a, 0.75, 4);
				ok = F.ok && F.alone > 0.8;
				if (ok)
					set(s, F);
			}
			if (!ok)
				continue;
			s.bridged = true;
			return true;
		}
		return false;
	}

	const Cells& m_G;
	double m_maxGap, m_maxTurn;
	double m_unclearCost = 0.6, m_unclearDeg = 3.0;
	std::vector<int> m_claim;
};

//! the station the memory starts at: the last kink (or the last corner of a line placed by hand)
size_t memoryStart(const std::vector<Station>& st)
{
	for (size_t i = st.size() - 1; i-- > 0;)
		if (st[i].kink)
			return i;
	return 0;
}
} // namespace

void reverseStations(std::vector<Station>& st)
{
	std::reverse(st.begin(), st.end());
	for (size_t i = st.size(); i-- > 1;)
		st[i].bridged = st[i - 1].bridged;
	if (!st.empty())
		st[0].bridged = false;
	for (Station& s : st)
		s.dir = s.dir * -1.0;
}

std::string followWire(const PointSource& src, const WireTpl& T, std::vector<Station>& st, const Vertex& dir, const WireParams& wp)
{
	if (st.empty())
		return "end";
	const Cells G(src);
	Follower F(G, wp.maxGap, wp.maxTurnDeg);
	F.maxLength = wp.maxLength;
	F.maxStations = wp.maxStations;
	F.askAtForks = true;
	const size_t n0 = st.size();
	std::string why = F.go(st, dir, memoryStart(st));
	while (why == "fork")
	{
		// asked only when both ways really are wires going on
		if (wireFork(src, T, st, true).branches.size() >= 2)
			break;
		F.skipFork = true;
		if (wp.maxStations >= 0)
			F.maxStations = wp.maxStations - int(st.size() - n0);
		const size_t before = st.size();
		why = F.go(st, st.size() > 1 ? unit(st.back().pos - st[st.size() - 2].pos) : dir, memoryStart(st));
		if (st.size() == before)
			break;
	}
	return why;
}

// -------------------------------------------------------------------------------------------- all wires

namespace
{
int threadsOf(int t)
{
	return t > 0 ? t : int(std::max(1u, std::thread::hardware_concurrency()));
}

//! the ground's height on a coarse raster: the lowest level with a real share of the cell's points
class Ground
{
public:
	Ground(const float* xyz, size_t n, int threads, const slamkit::Progress& progress)
	{
		std::array<float, 4> box{1e30f, 1e30f, -1e30f, -1e30f};
		std::mutex mtx;
		slamkit::parallelFor(n, threads, "Rozsah mračna", {}, [&](size_t a, size_t b) {
			std::array<float, 4> q{1e30f, 1e30f, -1e30f, -1e30f};
			for (size_t i = a; i < b; ++i)
			{
				const float x = xyz[3 * i], y = xyz[3 * i + 1];
				q[0] = std::min(q[0], x), q[1] = std::min(q[1], y);
				q[2] = std::max(q[2], x), q[3] = std::max(q[3], y);
			}
			std::lock_guard<std::mutex> lk(mtx);
			box[0] = std::min(box[0], q[0]), box[1] = std::min(box[1], q[1]);
			box[2] = std::max(box[2], q[2]), box[3] = std::max(box[3], q[3]);
		});
		m_x0 = box[0], m_y0 = box[1];
		const double sx = std::max(0.0, double(box[2]) - m_x0), sy = std::max(0.0, double(box[3]) - m_y0);
		while ((sx / m_cell + 1) * (sy / m_cell + 1) > 3e7)
			m_cell *= 1.5;
		m_w = int(sx / m_cell) + 1, m_h = int(sy / m_cell) + 1;

		// the lowest point of each cell, then the points in levels of 25 cm above it (every fourth point)
		const size_t nc = size_t(m_w) * size_t(m_h);
		std::vector<std::atomic<float>> low(nc);
		for (auto& v : low)
			v.store(1e30f, std::memory_order_relaxed);
		slamkit::parallelFor(n, threads, "Výška terénu", progress, [&](size_t a, size_t b) {
			for (size_t i = (a + 3) / 4 * 4; i < b; i += 4)
			{
				std::atomic<float>& c = low[cellOf(xyz + 3 * i)];
				const float z = xyz[3 * i + 2];
				float o = c.load(std::memory_order_relaxed);
				while (z < o && !c.compare_exchange_weak(o, z, std::memory_order_relaxed))
				{
				}
			}
		});
		constexpr size_t kLevels = 64;
		constexpr float kLevel = 0.25f;
		std::vector<uint32_t> slot(nc, UINT32_MAX);
		uint32_t used = 0;
		for (size_t c = 0; c < nc; ++c)
			if (low[c].load(std::memory_order_relaxed) < 1e29f)
				slot[c] = used++;
		std::vector<std::atomic<uint32_t>> hist(size_t(used) * kLevels);
		for (auto& v : hist)
			v.store(0, std::memory_order_relaxed);
		slamkit::parallelFor(n, threads, "Výška terénu", progress, [&](size_t a, size_t b) {
			for (size_t i = (a + 3) / 4 * 4; i < b; i += 4)
			{
				const size_t c = cellOf(xyz + 3 * i);
				const float dz = xyz[3 * i + 2] - low[c].load(std::memory_order_relaxed);
				const size_t l = std::min(kLevels - 1, size_t(std::max(0.0f, dz / kLevel)));
				hist[size_t(slot[c]) * kLevels + l].fetch_add(1, std::memory_order_relaxed);
			}
		});
		std::vector<float> g(nc, 1e30f);
		for (size_t c = 0; c < nc; ++c)
		{
			if (slot[c] == UINT32_MAX)
				continue;
			const std::atomic<uint32_t>* h = &hist[size_t(slot[c]) * kLevels];
			uint32_t total = 0, acc = 0;
			for (size_t l = 0; l < kLevels; ++l)
				total += h[l].load(std::memory_order_relaxed);
			if (total < 20)
				continue;
			const uint32_t need = std::max<uint32_t>(5, total / 200);
			for (size_t l = 0; l < kLevels; ++l)
			{
				acc += h[l].load(std::memory_order_relaxed);
				if (acc >= need)
				{
					g[c] = low[c].load(std::memory_order_relaxed) + kLevel * float(l);
					break;
				}
			}
		}
		// never far above the lower part of its surroundings (a roof, a cell with wires only)
		m_z = g;
		std::vector<float> v;
		for (int y = 0; y < m_h; ++y)
			for (int x = 0; x < m_w; ++x)
			{
				v.clear();
				for (int b = std::max(0, y - 3); b <= std::min(m_h - 1, y + 3); ++b)
					for (int a = std::max(0, x - 3); a <= std::min(m_w - 1, x + 3); ++a)
						if (g[index(a, b)] < 1e29f)
							v.push_back(g[index(a, b)]);
				if (v.empty())
					continue;
				const auto q = v.begin() + std::ptrdiff_t(v.size() / 5);
				std::nth_element(v.begin(), q, v.end());
				float& z = m_z[index(x, y)];
				if (z < 1e29f)
					z = std::min(z, *q + 1.0f);
			}
		// steeper than 45 degrees only where a wire hangs over ground the scan did not reach
		spread(1.0f, false);
		// no ground scanned: as high as the nearest known one, a little higher with the distance
		spread(0.3f, true);
	}

	//! (m) above the ground, < 0 where it is not known
	float above(const float* p) const
	{
		const float g = m_z[cellOf(p)];
		return g > 1e29f ? -1.0f : p[2] - g;
	}

private:
	//! no cell higher than its neighbours by more than `slope`; `fill`: only the cells without a height get one
	void spread(float slope, bool fill)
	{
		const std::vector<char> known = [&] {
			std::vector<char> k(m_z.size());
			for (size_t c = 0; c < k.size(); ++c)
				k[c] = m_z[c] < 1e29f;
			return k;
		}();
		const float d1 = slope * float(m_cell), d2 = d1 * 1.4142f;
		auto pass = [&](int x, int y, int s) {
			const size_t c = index(x, y);
			if (bool(known[c]) == fill)
				return;
			const int n[4][2] = {{x - s, y}, {x - s, y - s}, {x, y - s}, {x + s, y - s}};
			for (int k = 0; k < 4; ++k)
				if (n[k][0] >= 0 && n[k][0] < m_w && n[k][1] >= 0 && n[k][1] < m_h)
					if (const float z = m_z[index(n[k][0], n[k][1])]; z < 1e29f)
						m_z[c] = std::min(m_z[c], z + (k % 2 ? d2 : d1));
		};
		for (int y = 0; y < m_h; ++y)
			for (int x = 0; x < m_w; ++x)
				pass(x, y, 1);
		for (int y = m_h; y-- > 0;)
			for (int x = m_w; x-- > 0;)
				pass(x, y, -1);
	}
	size_t index(int x, int y) const { return size_t(y) * size_t(m_w) + size_t(x); }
	size_t cellOf(const float* p) const
	{
		const int x = std::clamp(int((p[0] - m_x0) / m_cell), 0, m_w - 1);
		const int y = std::clamp(int((p[1] - m_y0) / m_cell), 0, m_h - 1);
		return index(x, y);
	}
	double m_x0 = 0, m_y0 = 0, m_cell = 2.0;
	int m_w = 1, m_h = 1;
	std::vector<float> m_z;
};

//! the mean of the points of a 2 cm voxel
struct Voxel
{
	uint64_t key = 0;
	double x = 0, y = 0, z = 0;
	uint32_t n = 0;
};

//! voxels sorted by key, equal keys summed up
void mergeVoxels(std::vector<Voxel>& v)
{
	std::sort(v.begin(), v.end(), [](const Voxel& a, const Voxel& b) { return a.key < b.key; });
	size_t m = 0;
	for (size_t i = 0; i < v.size();)
	{
		Voxel s = v[i++];
		for (; i < v.size() && v[i].key == s.key; ++i)
			s.x += v[i].x, s.y += v[i].y, s.z += v[i].z, s.n += v[i].n;
		v[m++] = s;
	}
	v.resize(m);
}

//! the points above the ground, thinned
void loadHigh(const float* xyz, size_t n, const NetParams& p, int threads, const slamkit::Progress& progress, Cells& G)
{
	const Ground ground(xyz, n, threads, progress);
	std::vector<Voxel> all;
	std::mutex mtx;
	// bigger blocks than parallelFor's: neighbouring points of the scan share voxels
	constexpr size_t kBlock = size_t(1) << 18;
	const size_t blocks = (n + kBlock - 1) / kBlock;
	std::atomic<size_t> next{0}, done{0};
	std::atomic<bool> stop{false};
	auto work = [&](bool report) {
		std::vector<Voxel> mine;
		size_t limit = size_t(1) << 20;
		for (size_t b = next++; b < blocks && !stop; b = next++)
		{
			for (size_t i = b * kBlock; i < std::min(n, (b + 1) * kBlock); ++i)
			{
				const float* q = xyz + 3 * i;
				if (ground.above(q) >= p.minHeight)
					mine.push_back({Cells::keyOf(q[0], q[1], q[2], kVoxel), q[0], q[1], q[2], 1});
			}
			if (mine.size() > limit)
			{
				mergeVoxels(mine);
				limit = std::max(limit, 2 * mine.size());
			}
			++done;
			if (report && progress && !progress("Body nad terénom", double(done) / double(blocks)))
				stop = true;
		}
		mergeVoxels(mine);
		std::lock_guard<std::mutex> lk(mtx);
		all.insert(all.end(), mine.begin(), mine.end());
	};
	std::vector<std::thread> pool;
	for (int t = 1; t < threads; ++t)
		pool.emplace_back(work, false);
	work(true);
	for (auto& t : pool)
		t.join();
	if (stop)
		throw slamkit::Cancelled{};
	mergeVoxels(all);
	std::vector<Cells::Pt> pts;
	pts.reserve(all.size());
	for (const Voxel& v : all)
		pts.push_back({float(v.x / v.n), float(v.y / v.n), float(v.z / v.n)});
	std::vector<Voxel>().swap(all);
	G.add(pts);
}

//! points beside the wire (6 - 34 cm) against those on it: an edge of a beam or a sheet has many
double clutter(const Cells& G, const std::vector<Station>& st)
{
	std::vector<double> c;
	for (size_t i = 1; i < st.size(); ++i)
	{
		if (st[i].bridged)
			continue;
		const Vertex u = unit(st[i].pos - st[i - 1].pos);
		int on = 0, beside = 0;
		G.ball(st[i].pos, 0.4, [&](uint32_t, const Vertex& x) {
			const double a = dot(x, u);
			if (std::fabs(a) > 0.2)
				return;
			const double e = norm(x - u * a);
			if (e <= kRadius + 0.01)
				++on;
			else if (e > 0.06 && e <= 0.34)
				++beside;
		});
		c.push_back(double(beside) / std::max(1, on));
	}
	if (c.empty())
		return 0;
	const auto q = c.begin() + std::ptrdiff_t(c.size() * 6 / 10);
	std::nth_element(c.begin(), q, c.end());
	return *q;
}
} // namespace

namespace
{
//! an end that came to another wire
struct Join
{
	size_t wire = 0; //!< whose end
	size_t to = 0;   //!< the wire it lies on
	Vertex at{0, 0, 0};
};

//! two pieces of one wire: one could be followed past a support only from the other side, so its end
//! came exactly to the end of the piece found before
void joinPieces(std::vector<NetWire>& wires, const std::vector<Join>& joins)
{
	std::vector<size_t> in(wires.size()); // which wire a piece is now in
	for (size_t i = 0; i < in.size(); ++i)
		in[i] = i;
	for (const Join& J : joins)
	{
		const size_t a = in[J.to], b = in[J.wire];
		if (a == b || wires[a].st.size() < 2 || wires[b].st.size() < 2)
			continue;
		NetWire &A = wires[a], &B = wires[b];
		const double d0 = norm(A.st.front().pos - J.at), d1 = norm(A.st.back().pos - J.at);
		if (std::min(d0, d1) > 3.0)
			continue; // it came to the wire somewhere along it
		// the end of B may have changed by an earlier joining
		const double e0 = norm(B.st.front().pos - J.at), e1 = norm(B.st.back().pos - J.at);
		if (std::min(e0, e1) > 12.0)
			continue;
		if (d0 < d1)
			reverseStations(A.st), std::swap(A.joinA, A.joinB);
		if (e1 < e0)
			reverseStations(B.st), std::swap(B.joinA, B.joinB);
		A.st.back().kink = true;
		B.st.front().bridged = norm(B.st.front().pos - A.st.back().pos) > 1.5;
		A.st.insert(A.st.end(), B.st.begin(), B.st.end());
		A.joinB = B.joinB;
		B.st.clear();
		A.length = 0;
		for (size_t i = 1; i < A.st.size(); ++i)
			A.length += norm(A.st[i].pos - A.st[i - 1].pos);
		for (size_t& i : in)
			if (i == b)
				i = a;
	}
	wires.erase(std::remove_if(wires.begin(), wires.end(), [](const NetWire& w) { return w.st.empty(); }), wires.end());
}
} // namespace

WireNet findWires(const float* xyz, size_t n, const NetParams& p, const slamkit::Progress& progress)
{
	WireNet N;
	if (!xyz || n == 0)
		return N;
	const int threads = threadsOf(p.threads);
	auto part = [&](double a, double b) {
		return slamkit::Progress([&progress, a, b](const char* s, double f) { return !progress || progress(s, a + (b - a) * f); });
	};
	Cells G;
	loadHigh(xyz, n, p, threads, part(0.0, 0.3), G);
	N.points = G.size();

	// short straight pieces, one per 15 cm
	std::vector<uint32_t> place;
	{
		std::unordered_set<uint64_t> seen;
		for (size_t i = 0; i < G.size(); ++i)
		{
			const Vertex q = G.at(i);
			if (seen.insert(Cells::keyOf(q[0], q[1], q[2], 0.15)).second)
				place.push_back(uint32_t(i));
		}
	}
	std::vector<Stick> sticks(place.size());
	slamkit::parallelFor(place.size(), threads, "Hľadanie tenkých čiar", part(0.3, 0.9), [&](size_t a, size_t b) {
		for (size_t i = a; i < b; ++i)
			sticks[i] = stickAt(G, G.at(place[i]));
	});
	std::vector<uint32_t> order;
	for (size_t i = 0; i < sticks.size(); ++i)
		if (sticks[i].ok && sticks[i].alone > 0.85)
			order.push_back(uint32_t(i));
	auto value = [&](uint32_t i) { return sticks[i].alone * std::min(60, sticks[i].n); };
	std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
		const double va = value(a), vb = value(b);
		return va != vb ? va > vb : a < b;
	});
	N.seeds = order.size();

	// the clearest piece first; what a wire took is not looked at again
	constexpr int kNoWire = 1 << 30;
	Follower F(G, p.maxGap, p.maxTurnDeg);
	F.useClaims();
	std::vector<Join> joins;
	const slamkit::Progress follow = part(0.9, 1.0);
	size_t count = 0;
	for (const uint32_t o : order)
	{
		if (++count % 64 == 0 && !follow("Sledovanie vodičov", double(count) / double(order.size())))
			throw slamkit::Cancelled{};
		const Stick& S = sticks[o];
		if (F.taken(place[o]) || F.claimed(S.p, -1) > 0.3)
			continue;
		const int id = int(N.wires.size());
		Station s;
		s.pos = S.p, s.dir = S.d, s.conf = 1;
		s.w[0] = 1;
		NetWire W;
		W.st = {s};
		std::vector<Join> met;
		auto join = [&](const std::string& why) {
			if (why != "join")
				return false;
			if (F.joinWire >= 0 && F.joinWire < id)
				met.push_back({size_t(id), size_t(F.joinWire), F.joinAt});
			return true;
		};
		W.joinA = join(F.go(W.st, S.d, 0, id));
		reverseStations(W.st);
		const Vertex back = W.st.size() > 1 ? unit(W.st.back().pos - W.st[W.st.size() - 2].pos) : S.d * -1.0;
		W.joinB = join(F.go(W.st, back, memoryStart(W.st), id));
		double bridged = 0, alone = 0;
		for (size_t i = 1; i < W.st.size(); ++i)
		{
			const double l = norm(W.st[i].pos - W.st[i - 1].pos);
			W.length += l;
			bridged += W.st[i].bridged ? l : 0.0;
			alone += l * double(W.st[i].conf);
		}
		const bool good = W.length >= (W.joinA && W.joinB ? 0.8 : 1.0) * p.minLength && bridged < 0.5 * W.length && alone > 0.85 * W.length &&
		                  ((W.joinA && W.joinB) || clutter(G, W.st) < 0.6);
		F.takeAlong(W.st, good ? id : kNoWire);
		F.take(place[o], good ? id : kNoWire);
		if (!good)
			continue;
		N.wires.push_back(std::move(W));
		joins.insert(joins.end(), met.begin(), met.end());
	}
	joinPieces(N.wires, joins);
	return N;
}

void classifyWires(const PointSource& src, std::vector<NetWire>& wires, const slamkit::Progress& progress)
{
	// the point of a wire nearest in plan
	auto beside = [](const std::vector<Station>& st, const Vertex& q, Vertex& at) {
		double best = 1e300;
		for (size_t j = 0; j + 1 < st.size(); ++j)
		{
			const Vertex a = st[j].pos, u = st[j + 1].pos - a;
			const double L2 = u[0] * u[0] + u[1] * u[1];
			const double t = L2 > 1e-12 ? std::clamp(((q[0] - a[0]) * u[0] + (q[1] - a[1]) * u[1]) / L2, 0.0, 1.0) : 0.0;
			const Vertex c = a + u * t;
			const double d = std::hypot(q[0] - c[0], q[1] - c[1]);
			if (d < best)
				best = d, at = c;
		}
		return best;
	};
	// (m) of `low` running under `high`
	auto under = [&](const NetWire& low, const NetWire& high) {
		double L = 0;
		for (size_t i = 1; i < low.st.size(); ++i)
		{
			Vertex m{0, 0, 0};
			const Vertex& q = low.st[i].pos;
			if (beside(high.st, q, m) < 1.5 && m[2] - q[2] > 0.3 && m[2] - q[2] < 2.5)
				L += norm(q - low.st[i - 1].pos);
		}
		return L;
	};
	const size_t n = wires.size();
	for (NetWire& w : wires)
		w.kind = w.joinA && w.joinB && w.length < 25 ? NetKind::STITCH : NetKind::CONDUCTOR, w.partner = -1, w.droppers.clear();
	struct Pair
	{
		size_t low, high;
		std::vector<Dropper> droppers;
	};
	std::vector<Pair> pairs;
	for (size_t i = 0; i < n; ++i)
	{
		if (progress && !progress("Trolej, nosné laná a vešiaky", double(i) / double(n)))
			throw slamkit::Cancelled{};
		if (wires[i].kind == NetKind::STITCH)
			continue;
		for (size_t j = 0; j < n; ++j)
		{
			if (j == i || wires[j].kind == NetKind::STITCH)
				continue;
			const double L = under(wires[i], wires[j]);
			if (L < 5 || L < 0.3 * std::min(wires[i].length, wires[j].length))
				continue;
			Pair P{i, j, findDroppers(src, wires[i].st, clipAlong(wires[j].st, wires[i].st))};
			if (P.droppers.size() >= 2)
				pairs.push_back(std::move(P));
		}
	}
	// the pair with the most droppers first; a wire is either a contact wire or a messenger. A long contact
	// wire may hang on two messengers one after the other
	std::stable_sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.droppers.size() > b.droppers.size(); });
	for (Pair& P : pairs)
	{
		NetWire &low = wires[P.low], &high = wires[P.high];
		if (low.kind == NetKind::MESSENGER || high.kind == NetKind::CONTACT)
			continue;
		if (low.partner >= 0 && P.droppers.size() < 3)
			continue;
		if (low.partner < 0)
			low.partner = int(P.high);
		if (high.partner < 0)
			high.partner = int(P.low);
		low.kind = NetKind::CONTACT, high.kind = NetKind::MESSENGER;
		const std::vector<Dropper> have = low.droppers;
		for (const Dropper& D : P.droppers)
			if (std::none_of(have.begin(), have.end(), [&](const Dropper& q) { return norm(q.bottom - D.bottom) < 1.0; }))
				low.droppers.push_back(D);
	}
	// numbered along the wire
	for (NetWire& w : wires)
	{
		std::vector<std::pair<size_t, Dropper>> at;
		for (const Dropper& D : w.droppers)
		{
			size_t k = 0;
			for (size_t i = 1; i < w.st.size(); ++i)
				if (norm(w.st[i].pos - D.bottom) < norm(w.st[k].pos - D.bottom))
					k = i;
			at.push_back({k, D});
		}
		std::stable_sort(at.begin(), at.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
		for (size_t i = 0; i < at.size(); ++i)
			w.droppers[i] = at[i].second;
	}
	// a stitch wire belongs to the wire nearest to its ends
	for (NetWire& w : wires)
	{
		if (w.kind != NetKind::STITCH)
			continue;
		double best = 1.0;
		for (size_t j = 0; j < n; ++j)
		{
			if (wires[j].kind == NetKind::STITCH)
				continue;
			Vertex a{0, 0, 0}, b{0, 0, 0};
			const double da = beside(wires[j].st, w.st.front().pos, a), db = beside(wires[j].st, w.st.back().pos, b);
			const double d = std::max(std::hypot(da, a[2] - w.st.front().pos[2]), std::hypot(db, b[2] - w.st.back().pos[2]));
			if (d < best)
				best = d, w.partner = int(j);
		}
	}
}

} // namespace v2
