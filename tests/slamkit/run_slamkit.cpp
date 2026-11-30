// slamkit engine tests: run index (ordered and unordered cloud), trajectory, voxel thinning
#include "RunIndex.h"
#include "Trajectory.h"
#include "Voxel.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <random>
#include <vector>

#define CHECK(c)                                                                                                                                     \
	do                                                                                                                                               \
	{                                                                                                                                                \
		if (!(c))                                                                                                                                    \
		{                                                                                                                                            \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c);                                                                                 \
			return 1;                                                                                                                                \
		}                                                                                                                                            \
	} while (0)

static size_t bruteNearest(const std::vector<float>& X, const double q[3], double r)
{
	size_t bi = SIZE_MAX;
	double best = r * r;
	for (size_t i = 0; i < X.size() / 3; ++i)
	{
		const double dx = X[3 * i] - q[0], dy = X[3 * i + 1] - q[1], dz = X[3 * i + 2] - q[2];
		const double d = dx * dx + dy * dy + dz * dz;
		if (d <= best)
			best = d, bi = i;
	}
	return bi;
}

int main()
{
	std::mt19937 rng(7);
	std::uniform_real_distribution<float> U(-0.05f, 0.05f);
	// a "walk" through a 60 x 40 m area: points in time order (like SLAM)
	std::vector<float> X;
	for (int s = 0; s < 4000; ++s)
	{
		const double t = s * 0.01, x = 30 + 25 * std::cos(t), y = 20 + 15 * std::sin(1.3 * t);
		for (int k = 0; k < 50; ++k)
			X.insert(X.end(), {float(x + U(rng)), float(y + U(rng)), float(U(rng) * 40)});
	}
	const size_t n = X.size() / 3;
	slamkit::RunIndex idx(X.data(), n, 6.0);
	CHECK(idx.usable());
	size_t inBox = 0, inBoxBrute = 0;
	idx.forEachIn(10, 10, 20, 25, [&](size_t) { ++inBox; });
	for (size_t i = 0; i < n; ++i)
		inBoxBrute += X[3 * i] >= 10 && X[3 * i] <= 20 && X[3 * i + 1] >= 10 && X[3 * i + 1] <= 25;
	CHECK(inBox == inBoxBrute);
	for (int k = 0; k < 200; ++k)
	{
		const size_t j = (size_t(k) * 997) % n;
		const double q[3] = {X[3 * j] + 0.01, X[3 * j + 1] - 0.01, X[3 * j + 2]};
		CHECK(idx.nearest(q, 0.1) == bruteNearest(X, q, 0.1));
	}
	// unordered cloud: the index gives up, queries scan
	std::vector<float> Y(X.size());
	std::vector<size_t> perm(n);
	for (size_t i = 0; i < n; ++i)
		perm[i] = i;
	std::shuffle(perm.begin(), perm.end(), rng);
	for (size_t i = 0; i < n; ++i)
		for (int d = 0; d < 3; ++d)
			Y[3 * i + d] = X[3 * perm[i] + d];
	slamkit::RunIndex idy(Y.data(), n, 6.0);
	CHECK(!idy.usable());
	const double q[3] = {Y[30], Y[31], Y[32]};
	CHECK(idy.nearest(q, 0.05) == bruteNearest(Y, q, 0.05));

	// trajectory
	slamkit::Trajectory T;
	for (int i = 10; i >= 0; --i)
		T.t.push_back(i), T.x.push_back(2 * i), T.y.push_back(0), T.z.push_back(1);
	T.t.push_back(5), T.x.push_back(99), T.y.push_back(9), T.z.push_back(9); // duplicate time: dropped
	CHECK(T.prepare());
	CHECK(T.size() == 11);
	size_t hint = 0;
	double P[3];
	CHECK(T.poseAt(2.5, hint, P) && std::fabs(P[0] - 5) < 1e-12);
	CHECK(!T.poseAt(11, hint, P));

	// voxels: one representative per occupied voxel
	const std::vector<uint32_t> rep = slamkit::voxelRepresentatives(X.data(), n, 0.5f);
	CHECK(!rep.empty() && rep.size() < n);
	std::printf("slamkit: %zu points, %zu in box, %zu voxels - OK\n", n, inBox, rep.size());
	return 0;
}
