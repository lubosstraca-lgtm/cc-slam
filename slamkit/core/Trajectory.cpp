#include "Trajectory.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>

namespace slamkit
{

bool Trajectory::prepare()
{
	const size_t m = std::min({t.size(), x.size(), y.size(), z.size()});
	std::vector<size_t> ord(m);
	std::iota(ord.begin(), ord.end(), size_t(0));
	std::stable_sort(ord.begin(), ord.end(), [this](size_t a, size_t b) { return t[a] < t[b]; });
	std::vector<double> T, X, Y, Z;
	T.reserve(m), X.reserve(m), Y.reserve(m), Z.reserve(m);
	for (size_t i : ord)
	{
		if (!std::isfinite(t[i]) || !std::isfinite(x[i]) || !std::isfinite(y[i]) || !std::isfinite(z[i]))
			continue;
		if (!T.empty() && t[i] <= T.back())
			continue;
		T.push_back(t[i]), X.push_back(x[i]), Y.push_back(y[i]), Z.push_back(z[i]);
	}
	t.swap(T), x.swap(X), y.swap(Y), z.swap(Z);
	if (t.size() < 2)
		return false;
	std::vector<double> dt(t.size() - 1);
	for (size_t i = 0; i + 1 < t.size(); ++i)
		dt[i] = t[i + 1] - t[i];
	std::nth_element(dt.begin(), dt.begin() + dt.size() / 2, dt.end());
	maxGap = 20.0 * dt[dt.size() / 2];
	return true;
}

bool Trajectory::poseAt(double tq, size_t& hint, double out[3]) const
{
	const size_t m = t.size();
	if (m < 2 || !(tq >= t.front()) || !(tq <= t.back()))
		return false;
	size_t i = hint;
	if (!(i + 1 < m && t[i] <= tq && tq <= t[i + 1]))
	{
		if (i + 2 < m && t[i + 1] <= tq && tq <= t[i + 2])
			++i;
		else
		{
			const auto it = std::upper_bound(t.begin(), t.end(), tq);
			i = size_t(std::max<std::ptrdiff_t>(1, it - t.begin()) - 1);
			if (i + 1 >= m)
				i = m - 2;
		}
	}
	hint = i;
	const double dt = t[i + 1] - t[i];
	if (dt > maxGap)
		return false;
	const double a = dt > 0 ? (tq - t[i]) / dt : 0.0;
	out[0] = x[i] + (x[i + 1] - x[i]) * a;
	out[1] = y[i] + (y[i + 1] - y[i]) * a;
	out[2] = z[i] + (z[i + 1] - z[i]) * a;
	return true;
}

} // namespace slamkit
