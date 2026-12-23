#include "ScannerPath.h"

#include "Parallel.h"

namespace slamnrm
{
double percentile(std::vector<double> v, double p)
{
	if (v.empty())
		return 0;
	size_t k = std::min(v.size() - 1, size_t(p / 100.0 * double(v.size() - 1) + 0.5));
	std::nth_element(v.begin(), v.begin() + k, v.end());
	return v[k];
}

double timeUnitsPerSecond(const std::function<double(size_t)>& time, size_t m, size_t total)
{
	const size_t step = std::max<size_t>(1, m / 200000);
	std::vector<double> t;
	t.reserve(m / step + 1);
	for (size_t i = 0; i < m; i += step)
		t.push_back(time(i));
	if (t.size() < 3)
		return 1.0;
	std::sort(t.begin(), t.end());
	// the median gap, not span / count: the scanner may have left the area and come back
	std::vector<double> gap;
	gap.reserve(t.size());
	for (size_t i = 1; i < t.size(); ++i)
		gap.push_back(t[i] - t[i - 1]);
	double g = percentile(gap, 50);
	if (!(g > 0)) // coarse time stamps (one per packet): the average then
		g = (t.back() - t.front()) / double(t.size());
	if (!(g > 0))
		return 1.0;
	const double rate = double(total) / double(t.size()) / g; // points per time unit
	for (double u : {1.0, 1e3, 1e6})
		if (rate * u >= 3e3)
			return u;
	return 1e9;
}

bool pathFromBins(const float* W, size_t m, const std::function<double(size_t)>& time, size_t total, Traj& tr, Report& rep)
{
	double tmin = 1e300, tmax = -1e300;
	for (size_t i = 0; i < m; i += 7)
	{
		const double q = time(i);
		tmin = std::min(tmin, q), tmax = std::max(tmax, q);
	}
	rep.timeUnits = timeUnitsPerSecond(time, m, total);
	double bw = 0.5 * rep.timeUnits;
	if (!(tmax > tmin))
		return false;
	while ((tmax - tmin) / bw > 2e6)
		bw *= 2;
	const size_t nb = size_t((tmax - tmin) / bw) + 1;
	if (nb < 10)
		return false;
	std::vector<double> sx(nb, 0), sy(nb, 0), sz(nb, 0), cnt(nb, 0);
	for (size_t i = 0; i < m; ++i)
	{
		const double f = (time(i) - tmin) / bw;
		if (!(f >= 0) || f >= double(nb))
			continue;
		const size_t k = size_t(f);
		sx[k] += W[3 * i], sy[k] += W[3 * i + 1], sz[k] += W[3 * i + 2], cnt[k] += 1;
	}
	Trajectory P;
	for (size_t k = 0; k < nb; ++k)
	{
		// smoothed over the neighbouring bins
		double a = 0, bx = 0, by = 0, bz = 0;
		for (size_t j = k > 0 ? k - 1 : 0; j <= std::min(nb - 1, k + 1); ++j)
			a += cnt[j], bx += sx[j], by += sy[j], bz += sz[j];
		if (cnt[k] < 20 || a <= 0)
			continue;
		P.t.push_back(tmin + (double(k) + 0.5) * bw);
		P.x.push_back(bx / a), P.y.push_back(by / a), P.z.push_back(bz / a);
	}
	return P.t.size() >= 10 && tr.fromInput(P);
}

void orientByFreeSpace(const float* W, size_t m, float* N, float* cosv, int threads, const Progress& progress)
{
	// free-space test: a surface is seen from the empty side. Along +n and -n the occupied
	// cells of a 10 cm grid are counted (0.15..1.5 m); the normal goes to the emptier side.
	// The evidence weight feeds the sign consensus, which settles the undecided points.
	double mn[3] = {1e300, 1e300, 1e300}, mx[3] = {-1e300, -1e300, -1e300};
	for (size_t i = 0; i < m; ++i)
		for (int d = 0; d < 3; ++d)
			mn[d] = std::min(mn[d], double(W[3 * i + d])), mx[d] = std::max(mx[d], double(W[3 * i + d]));
	double g = 0.1;
	size_t dim[3];
	for (;;)
	{
		for (int d = 0; d < 3; ++d)
			dim[d] = size_t((mx[d] - mn[d]) / g) + 1;
		if (double(dim[0]) * double(dim[1]) * double(dim[2]) <= 2e9)
			break;
		g *= 1.5;
	}
	std::vector<uint8_t> occ((dim[0] * dim[1] * dim[2] + 7) / 8, 0);
	auto cell = [&](double x, double y, double z, size_t& k) {
		const double fx = (x - mn[0]) / g, fy = (y - mn[1]) / g, fz = (z - mn[2]) / g;
		if (fx < 0 || fy < 0 || fz < 0 || fx >= double(dim[0]) || fy >= double(dim[1]) || fz >= double(dim[2]))
			return false;
		k = (size_t(fz) * dim[1] + size_t(fy)) * dim[0] + size_t(fx);
		return true;
	};
	for (size_t i = 0; i < m; ++i)
	{
		size_t k;
		if (cell(W[3 * i], W[3 * i + 1], W[3 * i + 2], k))
			occ[k >> 3] |= uint8_t(1u << (k & 7));
	}
	auto occupied = [&](double x, double y, double z) {
		size_t k;
		return cell(x, y, z, k) && (occ[k >> 3] >> (k & 7) & 1);
	};
	const int steps = int(1.5 / g);
	// tie-breaker: centroid of the points in a +-1.5 m box (summed-volume tables, 0.5 m grid)
	const double G = std::max(0.5, g);
	const int R = int(std::lround(1.5 / G));
	const size_t sx = size_t((mx[0] - mn[0]) / G) + 2, sy = size_t((mx[1] - mn[1]) / G) + 2, sz = size_t((mx[2] - mn[2]) / G) + 2;
	std::vector<float> S(sx * sy * sz * 4, 0.f);
	auto at = [&](size_t x, size_t y, size_t z) { return &S[((z * sy + y) * sx + x) * 4]; };
	for (size_t i = 0; i < m; ++i)
	{
		float* a = at(std::min(sx - 1, size_t((W[3 * i] - mn[0]) / G) + 1), std::min(sy - 1, size_t((W[3 * i + 1] - mn[1]) / G) + 1),
		              std::min(sz - 1, size_t((W[3 * i + 2] - mn[2]) / G) + 1));
		a[0] += 1.f, a[1] += float(W[3 * i] - mn[0]), a[2] += float(W[3 * i + 1] - mn[1]), a[3] += float(W[3 * i + 2] - mn[2]);
	}
	for (size_t z = 0; z < sz; ++z)
		for (size_t y = 0; y < sy; ++y)
			for (size_t x = 1; x < sx; ++x)
				for (int k = 0; k < 4; ++k)
					at(x, y, z)[k] += at(x - 1, y, z)[k];
	for (size_t z = 0; z < sz; ++z)
		for (size_t y = 1; y < sy; ++y)
			for (size_t x = 0; x < sx; ++x)
				for (int k = 0; k < 4; ++k)
					at(x, y, z)[k] += at(x, y - 1, z)[k];
	for (size_t z = 1; z < sz; ++z)
		for (size_t y = 0; y < sy; ++y)
			for (size_t x = 0; x < sx; ++x)
				for (int k = 0; k < 4; ++k)
					at(x, y, z)[k] += at(x, y, z - 1)[k];
	auto massDir = [&](const double P[3], const double n3[3]) {
		const long cx = long((P[0] - mn[0]) / G) + 1, cy = long((P[1] - mn[1]) / G) + 1, cz = long((P[2] - mn[2]) / G) + 1;
		const size_t x0 = size_t(std::max(0L, cx - R - 1)), x1 = size_t(std::min(long(sx) - 1, cx + R));
		const size_t y0 = size_t(std::max(0L, cy - R - 1)), y1 = size_t(std::min(long(sy) - 1, cy + R));
		const size_t z0 = size_t(std::max(0L, cz - R - 1)), z1 = size_t(std::min(long(sz) - 1, cz + R));
		double v[4];
		for (int k = 0; k < 4; ++k)
			v[k] = double(at(x1, y1, z1)[k]) - at(x0, y1, z1)[k] - at(x1, y0, z1)[k] - at(x1, y1, z0)[k] + at(x0, y0, z1)[k] + at(x0, y1, z0)[k] +
			       at(x1, y0, z0)[k] - at(x0, y0, z0)[k];
		if (!(v[0] > 0))
			return 0.0;
		const double r[3] = {v[1] / v[0] + mn[0] - P[0], v[2] / v[0] + mn[1] - P[1], v[3] / v[0] + mn[2] - P[2]};
		const double len = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
		return (n3[0] * r[0] + n3[1] * r[1] + n3[2] * r[2]) / std::max(len, 1e-9);
	};
	slamkit::parallelFor(m, threads, "orientation", progress, [&](size_t b, size_t e) {
		for (size_t i = b; i < e; ++i)
		{
			const double P[3] = {W[3 * i], W[3 * i + 1], W[3 * i + 2]};
			const double n3[3] = {N[3 * i], N[3 * i + 1], N[3 * i + 2]};
			int hit[2] = {0, 0};
			double firstHit[2] = {2.0, 2.0};
			for (int side = 0; side < 2; ++side)
			{
				const double sgn = side == 0 ? 1.0 : -1.0;
				for (int s = 2; s <= steps; ++s)
				{
					const double t = sgn * (double(s) * g);
					if (occupied(P[0] + n3[0] * t, P[1] + n3[1] * t, P[2] + n3[2] * t))
					{
						if (hit[side] == 0)
							firstHit[side] = std::fabs(t);
						++hit[side];
					}
				}
			}
			// the clearly emptier side wins, otherwise the side of the local mass
			double d = double(hit[1] - hit[0]) / double(std::max(1, steps - 1));
			if (std::abs(hit[1] - hit[0]) < 2)
			{
				const double dm = massDir(P, n3);
				d = std::fabs(dm) > 0.05 ? 0.5 * dm : 0.2 * (firstHit[0] - firstHit[1]);
			}
			if (std::fabs(d) < 1e-3)
				d = n3[2] >= 0 ? 1e-3 : -1e-3; // no evidence: up
			if (d < 0)
				for (int k = 0; k < 3; ++k)
					N[3 * i + k] = -N[3 * i + k];
			cosv[i] = float(std::min(1.0, std::fabs(d)));
		}
	});
}
} // namespace slamnrm
