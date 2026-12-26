#pragma once
// A camera for the tests of the highlighter: the points are drawn into a depth buffer like in the 3D view
// of CloudCompare and the stroke reads the visible ones from it.

#include "BrushCore.h"

#include <algorithm>
#include <cmath>
#include <random>
#include <thread>
#include <vector>

namespace testcam
{
using brush::Vertex;

inline Vertex sub(const Vertex& a, const Vertex& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline double dot(const Vertex& a, const Vertex& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline Vertex cross(const Vertex& a, const Vertex& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
inline Vertex unit(const Vertex& a)
{
	const double l = std::sqrt(dot(a, a));
	return {a[0] / l, a[1] / l, a[2] / l};
}

struct Camera
{
	Vertex eye, fwd, right, up;
	double f = 1000; //!< pixels
	int w = 1600, h = 900;
	std::vector<float> depth;
	std::vector<uint32_t> who;

	Camera(const Vertex& from, const Vertex& to, double fovDeg = 50, int W = 1600, int H = 900)
	    : eye(from)
	    , w(W)
	    , h(H)
	{
		fwd = unit(sub(to, from));
		const Vertex z = std::fabs(fwd[2]) > 0.99 ? Vertex{0, 1, 0} : Vertex{0, 0, 1};
		right = unit(cross(fwd, z));
		up = cross(right, fwd);
		f = 0.5 * w / std::tan(0.5 * fovDeg * 3.14159265358979 / 180);
	}
	bool project(const Vertex& p, double& x, double& y, double* d = nullptr) const
	{
		const Vertex r = sub(p, eye);
		const double z = dot(r, fwd);
		if (z < 0.05)
			return false;
		x = 0.5 * w + f * dot(r, right) / z;
		y = 0.5 * h - f * dot(r, up) / z;
		if (d)
			*d = z;
		return true;
	}
	//! draws the points (size px x px)
	void draw(const float* xyz, size_t n, int size = 2)
	{
		depth.assign(size_t(w) * size_t(h), 1e30f);
		who.assign(size_t(w) * size_t(h), 0xffffffffu);
		for (size_t i = 0; i < n; ++i)
		{
			const float* p = xyz + 3 * i;
			double x, y, d;
			if (!project({p[0], p[1], p[2]}, x, y, &d) || x < 0 || y < 0 || x >= w || y >= h)
				continue;
			for (int a = 0; a < size; ++a)
				for (int b = 0; b < size; ++b)
				{
					const int u = int(x) + a, v = int(y) + b;
					if (u < w && v < h && float(d) < depth[size_t(v) * size_t(w) + size_t(u)])
						depth[size_t(v) * size_t(w) + size_t(u)] = float(d), who[size_t(v) * size_t(w) + size_t(u)] = uint32_t(i);
				}
		}
	}
	//! a stroke along a path given in space, drawn by an unsteady hand
	brush::Stroke stroke(const std::vector<Vertex>& path, const float* xyz, double radius = 12, double shake = 4, unsigned seed = 1) const
	{
		std::vector<std::array<double, 2>> px;
		for (const Vertex& p : path)
		{
			double x, y;
			if (project(p, x, y))
				px.push_back({x, y});
		}
		return strokePx(px, xyz, radius, shake, seed);
	}
	brush::Stroke strokePx(const std::vector<std::array<double, 2>>& px, const float* xyz, double radius = 12, double shake = 4, unsigned seed = 1) const
	{
		std::mt19937 rng(seed);
		std::uniform_real_distribution<double> U(0, 6.2831853);
		const double p1 = U(rng), p2 = U(rng), p3 = U(rng), p4 = U(rng);
		brush::Stroke S;
		S.radiusPx = radius;
		double s = 0;
		for (size_t i = 0; i + 1 < px.size(); ++i)
		{
			const double dx = px[i + 1][0] - px[i][0], dy = px[i + 1][1] - px[i][1], L = std::hypot(dx, dy);
			for (double t = 0; t < L; t += 5)
			{
				const double q = (s + t);
				const double o = shake * (0.6 * std::sin(q / 45 + p1) + 0.4 * std::sin(q / 17 + p2)), o2 = shake * (0.6 * std::sin(q / 45 + p3) + 0.4 * std::sin(q / 17 + p4));
				S.px.push_back({px[i][0] + dx * t / L + o, px[i][1] + dy * t / L + o2});
			}
			s += L;
		}
		// the visible points under the brush, on a grid of 3 pixels
		std::vector<char> done(size_t(w) * size_t(h), 0);
		std::vector<std::array<int, 2>> empty;
		size_t asked = 0;
		auto read = [&](int u, int v, std::vector<brush::Stroke::Hit>& to) {
			if (u >= w || v >= h || who[size_t(v) * size_t(w) + size_t(u)] == 0xffffffffu)
				return false;
			const float* p = xyz + 3 * size_t(who[size_t(v) * size_t(w) + size_t(u)]);
			to.push_back({{p[0], p[1], p[2]}, double(u), double(v)});
			return true;
		};
		for (const auto& q : S.px)
			for (double a = -radius; a <= radius; a += 3)
				for (double b = -radius; b <= radius; b += 3)
				{
					const int u = int((q[0] + a) / 3) * 3, v = int((q[1] + b) / 3) * 3;
					if (u < 0 || v < 0 || u >= w || v >= h || std::hypot(u - q[0], v - q[1]) > radius)
						continue;
					const size_t k = size_t(v) * size_t(w) + size_t(u);
					if (done[k])
						continue;
					done[k] = 1, ++asked;
					if (!read(u, v, S.hits))
						empty.push_back({u, v});
				}
		// mostly the sky: the pixels between too (as the tool does)
		if (double(empty.size()) > 0.6 * double(asked))
			for (const auto& e : empty)
				for (int o = 1; o < 9; ++o)
					if (read(e[0] + o % 3, e[1] + o / 3, S.thin))
						break;
		const Camera* C = this;
		S.project = [C](const Vertex& p, double& x, double& y) { return C->project(p, x, y); };
		double x = 0, y = 0;
		for (const auto& q : S.px)
			x += q[0] / double(S.px.size()), y += q[1] / double(S.px.size());
		const double a = (x - 0.5 * w) / f, b = (0.5 * h - y) / f;
		S.view = unit({fwd[0] + a * right[0] + b * up[0], fwd[1] + a * right[1] + b * up[1], fwd[2] + a * right[2] + b * up[2]});
		return S;
	}
};
} // namespace testcam
