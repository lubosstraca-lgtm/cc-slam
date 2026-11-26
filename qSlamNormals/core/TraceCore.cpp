#include "TraceCore.h"
#include "SymEigen3.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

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
//! rotates unit vector `from` toward unit vector `to` by at most maxAngle (radians)
Vertex limitTurn(const Vertex& from, const Vertex& to, double maxAngle)
{
	const double c = std::max(-1.0, std::min(1.0, dot(from, to)));
	const double ang = std::acos(c);
	if (ang <= maxAngle || ang < 1e-9)
		return to;
	// slerp
	const double t = maxAngle / ang, s = std::sin(ang);
	return unit(add(mul(from, std::sin((1 - t) * ang) / s), mul(to, std::sin(t * ang) / s)));
}

// ------------------------------------------------------------------ cross-sections
struct Frame
{
	Vertex t, h, v; //!< along, across (horizontal-ish), up-ish
	explicit Frame(const Vertex& dir)
	{
		t = unit(dir);
		const Vertex ref = std::fabs(t[2]) < 0.95 ? Vertex{0, 0, 1} : Vertex{1, 0, 0};
		v = unit(sub(ref, mul(t, dot(ref, t))));
		h = cross(t, v);
	}
};

struct Raster
{
	int n = 0;      //!< n x n, centre cell n/2
	float cell = 0.01f;
	std::vector<float> g;
	size_t points = 0;
};

//! occupancy image of the cloud across the line at `c` (slab of +-slabHalf along it)
Raster crossSection(const Index& idx, const Vertex& c, const Frame& F, double slabHalf, double half, float cell)
{
	Raster R;
	R.cell = cell;
	R.n = 2 * int(std::ceil(half / cell)) + 1;
	R.g.assign(size_t(R.n) * size_t(R.n), 0.f);
	const float P[3] = {float(c[0]), float(c[1]), float(c[2])};
	std::vector<uint32_t> ids;
	idx.radius(P, float(std::sqrt(slabHalf * slabHalf + 2 * half * half)) + cell, ids);
	const float* X = idx.xyz();
	const double c0 = double(R.n / 2);
	for (uint32_t i : ids)
	{
		const Vertex q = {X[3 * size_t(i)] - c[0], X[3 * size_t(i) + 1] - c[1], X[3 * size_t(i) + 2] - c[2]};
		if (std::fabs(dot(q, F.t)) > slabHalf)
			continue;
		const double a = dot(q, F.h) / cell + c0, b = dot(q, F.v) / cell + c0;
		const int ia = int(std::floor(a)), ib = int(std::floor(b));
		if (ia < 0 || ib < 0 || ia + 1 >= R.n || ib + 1 >= R.n)
			continue;
		const float fa = float(a - ia), fb = float(b - ib);
		R.g[size_t(ib) * size_t(R.n) + size_t(ia)] += (1 - fa) * (1 - fb);
		R.g[size_t(ib) * size_t(R.n) + size_t(ia + 1)] += fa * (1 - fb);
		R.g[size_t(ib + 1) * size_t(R.n) + size_t(ia)] += (1 - fa) * fb;
		R.g[size_t(ib + 1) * size_t(R.n) + size_t(ia + 1)] += fa * fb;
		++R.points;
	}
	// blur (surfaces are thin lines in the cross-section; a little width makes the match smooth)
	const float k[5] = {0.06f, 0.24f, 0.40f, 0.24f, 0.06f};
	std::vector<float> tmp(R.g.size(), 0.f);
	const int n = R.n;
	for (int y = 0; y < n; ++y)
		for (int x = 0; x < n; ++x)
		{
			float s = 0;
			for (int d = -2; d <= 2; ++d)
				s += k[d + 2] * R.g[size_t(y) * size_t(n) + size_t(std::min(n - 1, std::max(0, x + d)))];
			tmp[size_t(y) * size_t(n) + size_t(x)] = s;
		}
	for (int y = 0; y < n; ++y)
		for (int x = 0; x < n; ++x)
		{
			float s = 0;
			for (int d = -2; d <= 2; ++d)
				s += k[d + 2] * tmp[size_t(std::min(n - 1, std::max(0, y + d))) * size_t(n) + size_t(x)];
			R.g[size_t(y) * size_t(n) + size_t(x)] = s;
		}
	// a density saturation: dense patches (close to the scanner) must not dominate the shape
	float mx = 0;
	for (float v : R.g)
		mx = std::max(mx, v);
	if (mx > 0)
		for (float& v : R.g)
			v = std::sqrt(v / mx);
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
	double da = 0, db = 0; //!< shift of the template centre in the section (m), across / up
	float score = -1;
	int ia = 0, ib = 0;    //!< integer shift (cells)
};

//! best normalised cross-correlation of template T (tn x tn) inside section S (sn x sn, sn >= tn)
Match bestMatch(const std::vector<float>& T, int tn, const Raster& S)
{
	Match M;
	const int sn = S.n, maxShift = (sn - tn) / 2;
	if (maxShift < 0)
		return M;
	// integral images of S and S^2
	std::vector<double> I((sn + 1) * size_t(sn + 1), 0.0), I2((sn + 1) * size_t(sn + 1), 0.0);
	for (int y = 0; y < sn; ++y)
		for (int x = 0; x < sn; ++x)
		{
			const double v = S.g[size_t(y) * size_t(sn) + size_t(x)];
			I[size_t(y + 1) * size_t(sn + 1) + size_t(x + 1)] = v + I[size_t(y) * size_t(sn + 1) + size_t(x + 1)] + I[size_t(y + 1) * size_t(sn + 1) + size_t(x)] -
			                                                    I[size_t(y) * size_t(sn + 1) + size_t(x)];
			I2[size_t(y + 1) * size_t(sn + 1) + size_t(x + 1)] = v * v + I2[size_t(y) * size_t(sn + 1) + size_t(x + 1)] +
			                                                     I2[size_t(y + 1) * size_t(sn + 1) + size_t(x)] - I2[size_t(y) * size_t(sn + 1) + size_t(x)];
		}
	auto rect = [&](const std::vector<double>& A, int x0, int y0) {
		const int x1 = x0 + tn, y1 = y0 + tn;
		return A[size_t(y1) * size_t(sn + 1) + size_t(x1)] - A[size_t(y0) * size_t(sn + 1) + size_t(x1)] - A[size_t(y1) * size_t(sn + 1) + size_t(x0)] +
		       A[size_t(y0) * size_t(sn + 1) + size_t(x0)];
	};
	const int w = 2 * maxShift + 1;
	std::vector<float> sc(size_t(w) * size_t(w), -1.f);
	const double N = double(tn) * tn;
	for (int sy = -maxShift; sy <= maxShift; ++sy)
		for (int sx = -maxShift; sx <= maxShift; ++sx)
		{
			const int x0 = maxShift + sx, y0 = maxShift + sy;
			const double sum = rect(I, x0, y0), sum2 = rect(I2, x0, y0);
			const double var = sum2 - sum * sum / N;
			if (var <= 1e-9)
				continue;
			double cc = 0;
			for (int y = 0; y < tn; ++y)
			{
				const float* tr = &T[size_t(y) * size_t(tn)];
				const float* srow = &S.g[size_t(y0 + y) * size_t(sn) + size_t(x0)];
				for (int x = 0; x < tn; ++x)
					cc += double(tr[x]) * srow[x];
			}
			const float s = float(cc / std::sqrt(var));
			sc[size_t(sy + maxShift) * size_t(w) + size_t(sx + maxShift)] = s;
			if (s > M.score)
				M.score = s, M.ia = sx, M.ib = sy;
		}
	// sub-cell refinement (parabola)
	auto at = [&](int sx, int sy) {
		sx = std::max(-maxShift, std::min(maxShift, sx));
		sy = std::max(-maxShift, std::min(maxShift, sy));
		return double(sc[size_t(sy + maxShift) * size_t(w) + size_t(sx + maxShift)]);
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
	M.da = (M.ia + fx) * S.cell;
	M.db = (M.ib + fy) * S.cell;
	return M;
}

//! template-sized window of S at a (sub-cell) shift in cells, bilinear (for template updates:
//! an integer window would let the template creep by up to half a cell per update)
std::vector<float> window(const Raster& S, int tn, double sx, double sy)
{
	const int maxShift = (S.n - tn) / 2;
	std::vector<float> out(size_t(tn) * size_t(tn));
	auto at = [&](int x, int y) {
		x = std::max(0, std::min(S.n - 1, x));
		y = std::max(0, std::min(S.n - 1, y));
		return S.g[size_t(y) * size_t(S.n) + size_t(x)];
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

} // namespace

// =====================================================================================
// line tracing

LineTemplate makeLineTemplate(const Index& idx, const Vertex& a, const Vertex& b, const LineTraceParams& p)
{
	LineTemplate T;
	T.cell = p.cell;
	T.half = p.halfWidth;
	const double L = dist(a, b);
	if (L < 0.02)
	{
		T.error = "points too close";
		return T;
	}
	const Frame F(sub(b, a));
	// along the whole clicked segment (at least 12 cm): the more of the feature, the steadier
	const double slab = std::max(0.06, 0.5 * L);
	const Vertex mid = mul(add(a, b), 0.5);
	Raster R = crossSection(idx, mid, F, slab, p.halfWidth, p.cell);
	if (R.points < 20)
	{
		T.error = "too few points";
		return T;
	}
	T.n = R.n;
	T.g = R.g;
	if (!normalise(T.g))
	{
		T.error = "empty cross-section";
		return T;
	}
	// how well does the template match the section at its own end (reference for the confidence)
	const double slabHalf = 0.5 * std::max(double(p.step), 0.12);
	Raster S = crossSection(idx, b, F, slabHalf, p.halfWidth + p.search, p.cell);
	const Match M = bestMatch(T.g, T.n, S);
	T.selfScore = std::max(0.2f, M.score);
	T.ok = true;
	return T;
}

LineTemplate mirroredTemplate(const LineTemplate& t)
{
	LineTemplate m = t;
	for (int y = 0; y < t.n; ++y)
		for (int x = 0; x < t.n; ++x)
			m.g[size_t(y) * size_t(t.n) + size_t(x)] = t.g[size_t(y) * size_t(t.n) + size_t(t.n - 1 - x)];
	return m;
}

float snapToLine(const Index& idx, const LineTemplate& tpl, const Vertex& dir, const LineTraceParams& p, Vertex& point)
{
	if (!tpl.ok)
		return 0;
	const Frame F(dir);
	const double slabHalf = 0.5 * std::max(double(p.step), 0.12);
	const Raster S = crossSection(idx, point, F, slabHalf, tpl.half + 1.5 * p.search, tpl.cell);
	if (S.points < 10)
		return 0;
	const Match M = bestMatch(tpl.g, tpl.n, S);
	if (M.score <= 0)
		return 0;
	point = add(point, add(mul(F.h, M.da), mul(F.v, M.db)));
	return M.score / tpl.selfScore;
}

LineTraceResult traceLine(const Index& idx, LineTemplate& tpl, const Vertex& from, const Vertex& dirIn, const LineTraceParams& p,
                          const Vertex* stopNear)
{
	LineTraceResult R;
	if (!tpl.ok)
	{
		R.stop = "no template";
		return R;
	}
	const double step = std::max(0.02, double(p.step));
	const double slabHalf = 0.5 * std::max(step, 0.12);
	const double maxTurn = double(p.maxTurnDeg) * kPi / 180.0;
	Vertex c = from, t = unit(dirIn);
	std::vector<Vertex> hist{from}; // confident positions for the direction estimate
	double gap = 0;
	size_t lastGood = 0;           // index in R.pts of the last confident station (+1; 0 = start)
	while (true)
	{
		if (R.length > double(p.maxLength))
		{
			R.stop = "max length";
			break;
		}
		const Vertex pred = add(c, mul(t, step));
		const Frame F(t);
		const Raster S = crossSection(idx, pred, F, slabHalf, tpl.half + p.search, tpl.cell);
		Match M;
		if (S.points >= 10)
			M = bestMatch(tpl.g, tpl.n, S);
		const float conf = M.score > 0 ? M.score / tpl.selfScore : 0.f;
		bool accept = conf >= p.minScore && M.score >= 0.4f;
		Vertex q = pred, nd = t;
		if (accept)
		{
			q = add(pred, add(mul(F.h, M.da), mul(F.v, M.db)));
			const size_t back = std::min<size_t>(hist.size() - 1, 3);
			nd = unit(sub(q, hist[hist.size() - 1 - back]));
			// a sharper turn than allowed is a corner (or another feature): do not round it off
			if (std::acos(std::max(-1.0, std::min(1.0, dot(nd, t)))) > maxTurn)
				accept = false;
		}
		if (accept)
		{
			// bridge a lost stretch: the stations in it get linearly interpolated
			if (gap > 0)
			{
				const Vertex a = lastGood ? R.pts[lastGood - 1] : from;
				const size_t k0 = lastGood, k1 = R.pts.size();
				for (size_t k = k0; k < k1; ++k)
				{
					const double f = double(k - k0 + 1) / double(k1 - k0 + 1);
					R.pts[k] = add(a, mul(sub(q, a), f));
				}
				gap = 0;
			}
			R.length += dist(c, q);
			c = q;
			R.pts.push_back(q);
			R.score.push_back(conf);
			lastGood = R.pts.size();
			hist.push_back(q);
			t = nd;
			// slow template update with confident sections
			if (conf > 0.8f && p.adapt > 0)
			{
				std::vector<float> w = window(S, tpl.n, M.da / double(S.cell), M.db / double(S.cell));
				if (normalise(w))
				{
					for (size_t i = 0; i < w.size(); ++i)
						tpl.g[i] = (1 - p.adapt) * tpl.g[i] + p.adapt * w[i];
					normalise(tpl.g);
				}
			}
			if (stopNear && R.length > 2.0 && dist(q, *stopNear) < 1.5 * step)
			{
				R.stop = "closed";
				break;
			}
		}
		else
		{
			// lost: go on straight, give up after maxGap
			gap += step;
			if (gap > double(p.maxGap) + 1e-9)
			{
				R.pts.resize(lastGood);
				R.score.resize(lastGood);
				R.stop = S.points < 10 ? "no points" : "lost";
				break;
			}
			R.length += step;
			c = pred;
			R.pts.push_back(pred);
			R.score.push_back(conf);
		}
	}
	// length of what is kept
	R.length = 0;
	Vertex prev = from;
	for (const Vertex& q : R.pts)
		R.length += dist(prev, q), prev = q;
	return R;
}

Vertex lineDirectionAt(const Index& idx, const LineTemplate& tpl, const Vertex& point, const Vertex& approx, const LineTraceParams& p, double maxTurnDeg,
                       float* confidence)
{
	if (confidence)
		*confidence = 0;
	if (!tpl.ok)
		return unit(approx);
	const double look = std::max(0.15, 2.0 * double(p.step));
	const double slabHalf = 0.5 * std::max(double(p.step), 0.12);
	const Vertex a0 = unit(approx);
	// rotation around the vertical (lines are mostly near-horizontal; their slope comes from the match)
	const double h0 = std::atan2(a0[1], a0[0]), hz = std::hypot(a0[0], a0[1]);
	float best = -1;
	Vertex bestDir = a0;
	for (double d = -maxTurnDeg; d <= maxTurnDeg + 1e-9; d += 5.0)
	{
		const double ang = h0 + d * kPi / 180.0;
		const Vertex dir = unit(Vertex{std::cos(ang) * hz, std::sin(ang) * hz, a0[2]});
		const Frame F(dir);
		const Vertex pred = add(point, mul(dir, look));
		const Raster S = crossSection(idx, pred, F, slabHalf, tpl.half + p.search, tpl.cell);
		if (S.points < 10)
			continue;
		const Match M = bestMatch(tpl.g, tpl.n, S);
		if (M.score > best)
		{
			best = M.score;
			bestDir = unit(sub(add(pred, add(mul(F.h, M.da), mul(F.v, M.db))), point));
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

LineExtension extendLine(const Index& idx, LineTemplate& tpl, const Vertex& E, const Vertex& endDir, Vertex Q, const LineTraceParams& p)
{
	LineExtension X;
	const double gapLen = dist(E, Q);
	if (gapLen < 1e-3)
		return X;
	const Vertex approx = unit(sub(Q, E));
	X.snapConfidence = snapToLine(idx, tpl, approx, p, Q);
	const Vertex d2 = lineDirectionAt(idx, tpl, Q, approx, p, 90.0);
	// fill the stretch between E and Q from Q backwards (with the mirrored template)
	LineTemplate back = mirroredTemplate(tpl);
	LineTraceParams pb = p;
	pb.maxLength = float(gapLen + 0.5);
	pb.adapt = 0;
	const LineTraceResult B = traceLine(idx, back, Q, mul(d2, -1.0), pb);
	std::vector<Vertex> fill;
	const Vertex u = approx;
	for (const Vertex& q : B.pts)
	{
		if (dot(sub(q, E), u) <= 0.5 * double(p.step))
			break; // reached (or passed) the end of the line
		fill.push_back(q);
	}
	std::reverse(fill.begin(), fill.end());
	// a sharp change of direction: corner where the two legs meet
	const double ang = std::acos(std::max(-1.0, std::min(1.0, dot(unit(endDir), d2))));
	if (ang > 25.0 * kPi / 180.0)
	{
		const Vertex start = fill.empty() ? Q : fill.front();
		Vertex C;
		double s = 0, t = 0;
		if (lineCorner(E, unit(endDir), start, d2, C, s, t) && s > -0.3 && s < gapLen + 1.0 && t < 0.3 && t > -(gapLen + 1.0))
		{
			X.pts.push_back(C);
			X.corner = true;
		}
	}
	X.pts.insert(X.pts.end(), fill.begin(), fill.end());
	X.pts.push_back(Q);
	X.forward = traceLine(idx, tpl, Q, d2, p);
	X.pts.insert(X.pts.end(), X.forward.pts.begin(), X.forward.pts.end());
	X.ok = true;
	return X;
}

// =====================================================================================
// pipes

namespace
{

struct Circle
{
	double cx = 0, cy = 0, r = 0, rms = 0;
	bool ok = false;
};

Circle fitCircle(const std::vector<std::array<double, 2>>& q)
{
	Circle C;
	if (q.size() < 6)
		return C;
	// algebraic (Kasa): x^2 + y^2 + D x + E y + F = 0
	double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, b[3] = {0, 0, 0};
	for (const auto& p : q)
	{
		const double z = p[0] * p[0] + p[1] * p[1];
		const double row[3] = {p[0], p[1], 1};
		for (int i = 0; i < 3; ++i)
		{
			for (int j = 0; j < 3; ++j)
				A[i][j] += row[i] * row[j];
			b[i] -= row[i] * z;
		}
	}
	const double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
	                   A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
	if (std::fabs(det) < 1e-18)
		return C;
	auto solve = [&](int col) {
		double B[3][3];
		for (int i = 0; i < 3; ++i)
			for (int j = 0; j < 3; ++j)
				B[i][j] = j == col ? b[i] : A[i][j];
		return (B[0][0] * (B[1][1] * B[2][2] - B[1][2] * B[2][1]) - B[0][1] * (B[1][0] * B[2][2] - B[1][2] * B[2][0]) +
		        B[0][2] * (B[1][0] * B[2][1] - B[1][1] * B[2][0])) /
		       det;
	};
	const double D = solve(0), E = solve(1), Fc = solve(2);
	C.cx = -D / 2, C.cy = -E / 2;
	const double r2 = C.cx * C.cx + C.cy * C.cy - Fc;
	if (r2 <= 0)
		return C;
	C.r = std::sqrt(r2);
	// geometric refinement (Gauss-Newton)
	for (int it = 0; it < 15; ++it)
	{
		double JtJ[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, Jtr[3] = {0, 0, 0};
		for (const auto& p : q)
		{
			const double dx = p[0] - C.cx, dy = p[1] - C.cy, d = std::max(1e-12, std::hypot(dx, dy));
			const double res = d - C.r;
			const double J[3] = {-dx / d, -dy / d, -1};
			for (int i = 0; i < 3; ++i)
			{
				for (int j = 0; j < 3; ++j)
					JtJ[i][j] += J[i] * J[j];
				Jtr[i] += J[i] * res;
			}
		}
		// solve JtJ delta = -Jtr
		const double dt = JtJ[0][0] * (JtJ[1][1] * JtJ[2][2] - JtJ[1][2] * JtJ[2][1]) - JtJ[0][1] * (JtJ[1][0] * JtJ[2][2] - JtJ[1][2] * JtJ[2][0]) +
		                  JtJ[0][2] * (JtJ[1][0] * JtJ[2][1] - JtJ[1][1] * JtJ[2][0]);
		if (std::fabs(dt) < 1e-18)
			break;
		double delta[3];
		for (int col = 0; col < 3; ++col)
		{
			double B[3][3];
			for (int i = 0; i < 3; ++i)
				for (int j = 0; j < 3; ++j)
					B[i][j] = j == col ? -Jtr[i] : JtJ[i][j];
			delta[col] = (B[0][0] * (B[1][1] * B[2][2] - B[1][2] * B[2][1]) - B[0][1] * (B[1][0] * B[2][2] - B[1][2] * B[2][0]) +
			              B[0][2] * (B[1][0] * B[2][1] - B[1][1] * B[2][0])) /
			             dt;
		}
		C.cx += delta[0], C.cy += delta[1], C.r += delta[2];
		if (std::fabs(delta[0]) + std::fabs(delta[1]) + std::fabs(delta[2]) < 1e-7)
			break;
	}
	if (!(C.r > 0))
		return C;
	double s2 = 0;
	for (const auto& p : q)
	{
		const double res = std::hypot(p[0] - C.cx, p[1] - C.cy) - C.r;
		s2 += res * res;
	}
	C.rms = std::sqrt(s2 / double(q.size()));
	C.ok = true;
	return C;
}

struct CylFit
{
	bool ok = false;
	Vertex c{0, 0, 0}, a{0, 0, 1};
	double r = 0, rms = 0;
	size_t count = 0;
	std::string why;
	std::vector<uint32_t> inliers;
};

//! axis direction from the normals of points (smallest eigenvector of sum n n^T); spread = how
//! much the normals turn around the axis (0 = a plane)
bool axisFromNormals(const Index& idx, const std::vector<uint32_t>& ids, Vertex& a, double& spread)
{
	const float* N = idx.normals();
	if (!N || ids.size() < 6)
		return false;
	double M[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
	for (uint32_t i : ids)
	{
		const float* n = N + 3 * size_t(i);
		for (int r = 0; r < 3; ++r)
			for (int c = 0; c < 3; ++c)
				M[r][c] += double(n[r]) * n[c];
	}
	double w[3], V[3][3];
	slamnrm::eigenSym3(M, w, V);
	const double s = w[0] + w[1] + w[2];
	if (!(s > 0))
		return false;
	a = unit(Vertex{V[0][0], V[1][0], V[2][0]});
	spread = w[1] / s;
	return true;
}

//! cylinder fit of the points around c (|along| <= halfLen) with axis `a`; gate = keep only points
//! within `gate` of the previous surface (radius r0 around c), 0 = no gate
CylFit fitAt(const Index& idx, const Vertex& c, const Vertex& a, double halfLen, double searchR, double r0, double gate, bool refineAxis)
{
	CylFit F;
	const float P[3] = {float(c[0]), float(c[1]), float(c[2])};
	std::vector<uint32_t> ids, sel;
	idx.radius(P, float(std::sqrt(halfLen * halfLen + searchR * searchR)), ids);
	const float* X = idx.xyz();
	Vertex ax = unit(a);
	for (int pass = 0; pass < (refineAxis ? 2 : 1); ++pass)
	{
		sel.clear();
		for (uint32_t i : ids)
		{
			const Vertex q = {X[3 * size_t(i)] - c[0], X[3 * size_t(i) + 1] - c[1], X[3 * size_t(i) + 2] - c[2]};
			const double along = dot(q, ax);
			if (std::fabs(along) > halfLen)
				continue;
			const double rad = norm(sub(q, mul(ax, along)));
			if (rad > searchR)
				continue;
			if (gate > 0 && std::fabs(rad - r0) > gate)
				continue;
			sel.push_back(i);
		}
		if (refineAxis && pass == 0)
		{
			Vertex na;
			double spread = 0;
			if (axisFromNormals(idx, sel, na, spread) && spread > 0.03)
				ax = dot(na, ax) < 0 ? mul(na, -1.0) : na;
		}
	}
	if (sel.size() < 12)
	{
		F.why = "few points";
		return F;
	}
	// cross-section basis
	const Vertex ref = std::fabs(ax[2]) < 0.9 ? Vertex{0, 0, 1} : Vertex{1, 0, 0};
	const Vertex e1 = unit(cross(ax, ref)), e2 = cross(ax, e1);
	std::vector<std::array<double, 2>> q2;
	q2.reserve(sel.size());
	for (uint32_t i : sel)
	{
		const Vertex q = {X[3 * size_t(i)] - c[0], X[3 * size_t(i) + 1] - c[1], X[3 * size_t(i) + 2] - c[2]};
		q2.push_back({dot(q, e1), dot(q, e2)});
	}
	Circle C = fitCircle(q2);
	if (!C.ok)
	{
		F.why = "no circle";
		return F;
	}
	// one robust pass: drop points far from the circle
	{
		std::vector<double> res;
		for (const auto& p : q2)
			res.push_back(std::fabs(std::hypot(p[0] - C.cx, p[1] - C.cy) - C.r));
		std::vector<double> r = res;
		std::nth_element(r.begin(), r.begin() + long(r.size() / 2), r.end());
		const double lim = std::max(0.003, 3.0 * 1.4826 * r[r.size() / 2]);
		std::vector<std::array<double, 2>> k2;
		std::vector<uint32_t> kept;
		for (size_t i = 0; i < q2.size(); ++i)
			if (res[i] <= lim)
				k2.push_back(q2[i]), kept.push_back(sel[i]);
		if (k2.size() >= 12 && k2.size() < q2.size())
		{
			Circle C2 = fitCircle(k2);
			if (C2.ok)
				C = C2, sel.swap(kept);
		}
	}
	F.c = add(c, add(mul(e1, C.cx), mul(e2, C.cy)));
	F.a = ax;
	F.r = C.r;
	F.rms = C.rms;
	F.count = sel.size();
	F.inliers = std::move(sel);
	F.ok = true;
	return F;
}

bool acceptable(const CylFit& F, const PipeParams& p)
{
	return F.ok && F.r >= double(p.minRadius) && F.r <= double(p.maxRadius) && F.rms <= std::max(0.005, 0.12 * F.r);
}

struct Track
{
	std::vector<Vertex> c;
	std::vector<double> r;
	std::string stop;
	double endReach = 0; //!< how far beyond the last station (along the travel) the surface points reach
	Vertex endDir{1, 0, 0};
};

Track follow(const Index& idx, const CylFit& start, const Vertex& dir, double r0, const PipeParams& p, std::vector<uint8_t>& mark)
{
	Track T;
	const double step = std::max(0.03, std::min(0.3, r0));
	const double halfLen = std::max(0.06, 1.2 * r0);
	const double tol = p.tolerance > 0 ? double(p.tolerance) : std::max(0.01, 0.1 * r0);
	const double maxTurn = double(p.maxTurnDeg) * kPi / 180.0;
	Vertex c = start.c, a = dot(start.a, dir) < 0 ? mul(start.a, -1.0) : start.a;
	double gap = 0, len = 0;
	size_t lastGood = 0;
	std::string why;
	while (len < double(p.maxLength))
	{
		const Vertex pred = add(c, mul(a, step));
		CylFit F = fitAt(idx, pred, a, halfLen, r0 + 4 * tol, r0, 3 * tol, true);
		bool good = acceptable(F, p) && std::fabs(F.r - r0) <= double(p.radiusChange) * r0;
		if (good)
		{
			Vertex na = dot(F.a, a) < 0 ? mul(F.a, -1.0) : F.a;
			if (std::acos(std::max(-1.0, std::min(1.0, dot(na, a)))) > maxTurn)
			{
				good = false;
				why = "turn";
			}
			else
			{
				// keep the station on the travel line: the fit centre moves only across the axis
				const Vertex q = F.c;
				if (gap > 0)
				{
					const Vertex s = lastGood ? T.c[lastGood - 1] : start.c;
					const size_t k0 = lastGood, k1 = T.c.size();
					for (size_t k = k0; k < k1; ++k)
						T.c[k] = add(s, mul(sub(q, s), double(k - k0 + 1) / double(k1 - k0 + 1)));
					gap = 0;
				}
				len += dist(c, q);
				c = q;
				// constant-curvature prediction: the next direction turns as much again as the last one
				const Vertex turned = unit(add(na, sub(na, a)));
				a = limitTurn(na, turned, 0.5 * maxTurn);
				T.c.push_back(q);
				T.r.push_back(F.r);
				lastGood = T.c.size();
				const float* X = idx.xyz();
				double reach = -1e9;
				for (uint32_t i : F.inliers)
				{
					mark[i] = 1;
					reach = std::max(reach, (X[3 * size_t(i)] - q[0]) * na[0] + (X[3 * size_t(i) + 1] - q[1]) * na[1] + (X[3 * size_t(i) + 2] - q[2]) * na[2]);
				}
				T.endReach = reach;
				T.endDir = na;
				continue;
			}
		}
		else
			why = !F.ok ? "end" : (std::fabs(F.r - r0) > double(p.radiusChange) * r0 ? "radius" : "end");
		gap += step;
		if (gap > double(p.maxGap) + 1e-9)
		{
			T.c.resize(lastGood);
			T.r.resize(lastGood);
			T.stop = why;
			// the last fit covers half a slab beyond its station: end the axis where the surface ends
			if (!T.c.empty() && T.endReach < halfLen)
				T.c.back() = add(T.c.back(), mul(T.endDir, std::max(-halfLen, T.endReach)));
			return T;
		}
		len += step;
		c = pred;
		T.c.push_back(pred);
		T.r.push_back(r0);
	}
	T.c.resize(lastGood);
	T.r.resize(lastGood);
	T.stop = "max length";
	return T;
}

} // namespace

Pipe tracePipe(const Index& idx, const float click[3], const PipeParams& p)
{
	Pipe out;
	if (!idx.normals())
	{
		out.error = "no normals";
		return out;
	}
	const Vertex P = {click[0], click[1], click[2]};
	// unknown size: try growing neighbourhoods, the first consistent cylinder wins
	CylFit best;
	for (double r : {0.04, 0.07, 0.12, 0.2, 0.35, 0.6, 1.0})
	{
		if (r > 2.0 * double(p.maxRadius) + 0.05)
			break;
		std::vector<uint32_t> ids;
		idx.radius(click, float(r), ids);
		Vertex a;
		double spread = 0;
		if (!axisFromNormals(idx, ids, a, spread) || spread < 0.03)
			continue; // flat here (or too few points): look wider
		CylFit F = fitAt(idx, P, a, r, r, 0, 0, false);
		if (!acceptable(F, p) || F.r > 1.6 * r)
			continue; // the neighbourhood sees too little of the arc
		// refine around the found axis with a proper slab and gate
		const double tol = p.tolerance > 0 ? double(p.tolerance) : std::max(0.01, 0.1 * F.r);
		CylFit G = fitAt(idx, F.c, F.a, std::max(0.06, 1.2 * F.r), F.r + 4 * tol, F.r, 3 * tol, true);
		if (acceptable(G, p) && std::fabs(G.r - F.r) < 0.3 * F.r)
		{
			best = G;
			break;
		}
	}
	if (!best.ok)
	{
		out.error = "no cylinder";
		return out;
	}
	std::vector<uint8_t> mark(idx.size(), 0);
	for (uint32_t i : best.inliers)
		mark[i] = 1;
	const Track fw = follow(idx, best, best.a, best.r, p, mark);
	const Track bw = follow(idx, best, mul(best.a, -1.0), best.r, p, mark);
	for (size_t k = bw.c.size(); k-- > 0;)
		out.axis.push_back(bw.c[k]), out.radii.push_back(bw.r[k]);
	out.axis.push_back(best.c);
	out.radii.push_back(best.r);
	for (size_t k = 0; k < fw.c.size(); ++k)
		out.axis.push_back(fw.c[k]), out.radii.push_back(fw.r[k]);
	out.stopA = bw.stop;
	out.stopB = fw.stop;
	if (out.axis.size() < 2)
	{
		// a short piece: at least the slab of the first fit
		const double h = std::max(0.06, 1.2 * best.r);
		out.axis = {add(best.c, mul(best.a, -h)), add(best.c, mul(best.a, h))};
		out.radii = {best.r, best.r};
	}
	// ends: the axis runs half a slab beyond the last stations (the fit there covers that much)
	std::vector<double> rr = out.radii;
	std::nth_element(rr.begin(), rr.begin() + long(rr.size() / 2), rr.end());
	out.radius = rr[rr.size() / 2];
	out.rms = best.rms;
	for (size_t k = 1; k < out.axis.size(); ++k)
		out.length += dist(out.axis[k - 1], out.axis[k]);
	for (size_t i = 0; i < mark.size(); ++i)
		if (mark[i])
			out.members.push_back(uint32_t(i));
	out.ok = true;
	return out;
}

} // namespace edgecore
