#pragma once
// More synthetic scenes, for the terrain from layers: raised garden with reflections under it, steep cut, stairs
// and ramp, parked cars and a hedge, underpass with a bridge, mounds around trees, a room with a ceiling,
// small dense shrubs on a terrace.
#include "scenes.h"

#include <algorithm>

namespace scenes
{

//! grass: with probability q a point up to `height` above the terrain
inline void grass(Builder& b, double x, double y, double q, double height)
{
	if (b.U(0, 1) >= q)
		return;
	double nx, ny, nz;
	b.randomDir(nx, ny, nz);
	b.add(x, y, b.s.terrain(x, y) + b.U(0.03, height), nx, ny, nz, C_LOW);
}

//! shrub / hedge: a closed box of leaves (dense top and sides)
inline void shrub(Builder& b, double x0, double y0, double dx, double dy, double height, double density)
{
	const double top = dx * dy, side = 2 * (dx + dy) * height;
	const int m = int(density * (2 * top + side));
	for (int i = 0; i < m; ++i)
	{
		double x, y, z, nx, ny, nz;
		if (b.U(0, 1) < top / (top + side))
			x = x0 + b.U(0, dx), y = y0 + b.U(0, dy), z = height - b.U(0, 0.15);
		else
		{
			const double in = b.U(0, 0.12);
			const bool far = b.U(0, 1) < 0.5;
			z = b.U(0.05, height);
			if (b.U(0, 1) < 0.5)
				x = x0 + b.U(0, dx), y = far ? y0 + dy - in : y0 + in;
			else
				y = y0 + b.U(0, dy), x = far ? x0 + dx - in : x0 + in;
		}
		b.randomDir(nx, ny, nz);
		b.add(x, y, b.s.terrain(x, y) + z, nx, ny, nz, C_OBJECT);
	}
}

//! box object (car part, shed, plinth): top at `top` and the sides from `bottom` above the terrain
inline void box(Builder& b, double x0, double y0, double dx, double dy, double bottom, double top)
{
	const double h = 0.035;
	for (double x = x0; x <= x0 + dx; x += h)
		for (double y = y0; y <= y0 + dy; y += h)
			b.add(x, y, b.s.terrain(x, y) + top, 0, 0, 1, C_OBJECT);
	for (double z = bottom; z <= top; z += h)
	{
		for (double t = 0; t <= dx; t += h)
			for (int k = 0; k < 2; ++k)
				b.add(x0 + t, y0 + k * dy, b.s.terrain(x0 + t, y0 + k * dy) + z, 0, k ? 1 : -1, 0, C_OBJECT);
		for (double t = 0; t <= dy; t += h)
			for (int k = 0; k < 2; ++k)
				b.add(x0 + k * dx, y0 + t, b.s.terrain(x0 + k * dx, y0 + t) + z, k ? 1 : -1, 0, 0, C_OBJECT);
	}
}

//! walk from (x0, y0) to (x1, y1), scanner 1.4 m above `floor`
inline void walk(Scene& s, double x0, double y0, double x1, double y1, const std::function<double(double, double)>& floor)
{
	const int m = std::max(1, int(std::hypot(x1 - x0, y1 - y0) / 0.2));
	for (int i = 0; i <= m; ++i)
	{
		const double a = double(i) / m, x = x0 + a * (x1 - x0), y = y0 + a * (y1 - y0);
		s.traj.push_back({x, y, floor(x, y) + 1.4});
	}
}

// ------------------------------------------------------------------ garden behind a 1.3 m wall, nobody walked in it;
// sparse reflections at street level under it (real scans of streets have them)
inline Scene garden()
{
	Scene s;
	s.name = "garden behind wall";
	s.terrain = [](double x, double y) {
		return x < 8 ? 0.01 * x : 1.3 + 0.08 * (x - 8) + 0.15 * std::sin(y / 3) * std::min(1.0, (x - 8) / 3);
	};
	Builder b(s, 51);
	const double h = 0.035;
	for (double x = 0; x <= 20; x += h)
		for (double y = 0; y <= 12; y += h)
		{
			b.ground(x, y);
			if (x > 8)
				grass(b, x, y, 0.25, 0.10);
		}
	for (double y = 0; y <= 12; y += h)
		for (double z = 0.02; z < 1.25; z += h)
			b.add(8 + b.U(-0.02, 0.02), y, 0.08 + z, -1, b.U(-0.3, 0.3), b.U(-0.3, 0.3), C_OBJECT);
	for (int i = 0; i < 9000; ++i)
		b.add(b.U(8.3, 18), b.U(0, 12), 0.08 + b.U(-0.02, 0.04), 0, 0, 1, C_NOISE);
	shrub(b, 17, 2, 1, 8, 1.6, 900);
	walk(s, 4, 0.5, 4, 11.5, s.terrain);
	return s;
}

// ------------------------------------------------------------------ road with a ditch and a steep grassy cut (1 : inv)
inline Scene cut(double inv)
{
	Scene s;
	s.name = inv > 1.1 ? "cut 1:1.2" : "cut 1:1";
	s.terrain = [inv](double x, double) {
		if (x < 6)
			return 0.02 * x;
		if (x < 6.6)
			return 0.12 - (x - 6) / 1.2;
		const double t = (x - 7.1) / inv;
		return t < 0 ? -0.38 : (t < 4.5 ? -0.38 + t : 4.12 + 0.03 * (x - 7.1 - 4.5 * inv));
	};
	Builder b(s, 52);
	const double h = 0.035;
	for (double x = 0; x <= 20; x += h)
	{
		const double slope = std::fabs(s.terrain(x + 0.01, 0) - s.terrain(x, 0)) / 0.01, hy = h / std::sqrt(1 + slope * slope);
		for (double y = 0; y <= 20; y += hy)
		{
			b.ground(x, y);
			if (x > 6)
				grass(b, x, y, 0.35, 0.15);
		}
	}
	for (int i = 0; i < 14; ++i)
	{
		const double x = b.U(8, 17), y = b.U(1, 18);
		shrub(b, x, y, 0.8, 0.8, b.U(0.5, 1.3), 700);
	}
	walk(s, 3, 1, 3, 19, s.terrain);
	return s;
}

// ------------------------------------------------------------------ stairs, a ramp beside them and a retaining wall
inline Scene stairs()
{
	Scene s;
	s.name = "stairs and ramp";
	s.terrain = [](double x, double y) {
		if (y < 4)
			return 0.16 * std::max(0.0, std::min(9.0, std::floor((x - 6) / 0.30) + 1));
		if (y < 8)
			return x < 4 ? 0.0 : std::min(1.44, (x - 4) * 0.18);
		return x < 8 ? 0.0 : 1.44;
	};
	Builder b(s, 53, 0.004f);
	const double h = 0.03;
	auto ramp = [](double x) { return std::min(1.44, (x - 4) * 0.18); };
	for (double x = 0; x <= 16; x += h)
		for (double y = 0; y <= 12; y += h)
			b.ground(x, y);
	for (double y = 0; y < 4; y += h)
		for (int k = 0; k < 9; ++k)
			for (double z = 0.01; z < 0.155; z += 0.03)
				b.add(6 + 0.3 * k, y, 0.16 * k + z, -1, 0, 0, C_LOW);
	for (double y = 8; y <= 12; y += h)
		for (double z = 0.02; z < 1.42; z += h)
			b.add(8, y, z, -1, 0, 0, C_OBJECT);
	for (double x = 8; x < 12; x += h)
		for (double z = ramp(x) + 0.02; z < 1.44; z += h)
			b.add(x, 8, z, 0, -1, 0, C_OBJECT);
	for (double x = 4; x < 8; x += h)
		for (double z = 0.02; z < ramp(x); z += h)
			b.add(x, 8, z, 0, 1, 0, C_OBJECT);
	walk(s, 1, 2, 15, 2, s.terrain);
	walk(s, 1, 6, 15, 6, s.terrain);
	return s;
}

// ------------------------------------------------------------------ yard: parked cars, hedge, garage, plinth, bench
inline Scene yard()
{
	Scene s;
	s.name = "yard with cars";
	s.terrain = [](double x, double y) { return 0.015 * x + 0.02 * y + (x > 12 && x < 14 ? 0.12 : 0.0); };
	Builder b(s, 54);
	const double h = 0.035;
	for (double x = 0; x <= 24; x += h)
		for (double y = 0; y <= 18; y += h)
		{
			const bool hedge = x > 20 && x < 21.2 && y > 1 && y < 15, garage = x > 15 && x < 19 && y > 12;
			bool car = false;
			for (int i = 0; i < 4; ++i)
				car |= x > 1 && x < 5.4 && y > 1 + 3 * i && y < 2.8 + 3 * i;
			if (hedge || garage || (car && b.U(0, 1) > 0.08)) // little is seen under a car
				continue;
			b.ground(x, y);
			if (x > 14)
				grass(b, x, y, 0.2, 0.08);
		}
	for (int i = 0; i < 4; ++i)
	{
		const double y = 1 + 3 * i;
		box(b, 1, y, 1.2, 1.8, 0.35, 0.95);
		box(b, 2.2, y, 2.2, 1.8, 0.35, 1.45);
		box(b, 4.4, y, 1, 1.8, 0.35, 1.0);
	}
	shrub(b, 20, 1, 1.2, 14, 1.3, 1500);
	box(b, 15, 12, 4, 6, 0, 2.4);
	box(b, 8, 8, 1.5, 0.5, 0, 0.45);
	box(b, 8, 3, 2, 2, 0, 0.35);
	walk(s, 1, 0.5, 23, 0.5, s.terrain);
	walk(s, 10.5, 1, 10.5, 17, s.terrain);
	return s;
}

// ------------------------------------------------------------------ road under a bridge, both walked: two terrains
inline Scene bridge()
{
	Scene s;
	s.name = "underpass and bridge";
	s.terrain = [](double, double) { return 0.0; };
	Builder b(s, 56, 0.005f);
	const double h = 0.035;
	for (double x = 0; x <= 24; x += h)
		for (double y = 0; y <= 14; y += h)
			b.ground(x, y);
	for (double y = 0; y <= 14; y += h)
	{
		for (double x = 8; x <= 16; x += h)
		{
			b.add(x, y, 5.2, 0, 0, 1, C_GROUND);
			b.add(x, y, 4.6, 0, 0, -1, C_OBJECT);
		}
		for (double z = 4.6; z < 5.2; z += h)
		{
			b.add(8, y, z, -1, 0, 0, C_OBJECT);
			b.add(16, y, z, 1, 0, 0, C_OBJECT);
		}
	}
	walk(s, 1, 7, 23, 7, s.terrain);
	walk(s, 12, 1, 12, 13, [](double, double) { return 5.2; });
	return s;
}

// ------------------------------------------------------------------ terrace with small dense shrubs (20-35 cm): the
// leaves hide the ground, so the lowest points there are the shrub. Two steps beside them are terrain
inline Scene smallShrubs()
{
	Scene s;
	s.name = "small shrubs";
	s.terrain = [](double x, double y) {
		if (y < 6)
			return 0.0;
		if (x > 14 && x < 15 && y < 6.8)
			return y < 6.4 ? 0.4 : 0.8; // steps up to the terrace
		return 1.2 + 0.04 * (y - 6);
	};
	Builder b(s, 47, 0.003f);
	struct Bush
	{
		double x, y, r, height;
	};
	std::vector<Bush> bushes;
	for (int i = 0; i < 12; ++i)
		bushes.push_back({1.2 + 1.5 * i + (i > 7 ? 1.0 : 0.0), 7.0 + 1.3 * (i % 3), 0.28 + 0.03 * (i % 5), 0.20 + 0.03 * (i % 6)});
	auto covered = [&bushes](double x, double y) {
		for (const Bush& q : bushes)
			if (std::hypot(x - q.x, y - q.y) < 0.92 * q.r)
				return true;
		return false;
	};
	for (double x = 0; x <= 20; x += 0.035)
		for (double y = 0; y <= 12; y += 0.035)
			if (!covered(x, y))
				b.ground(x, y);
	for (double x = 0; x <= 20; x += 0.035) // the wall under the terrace
		for (double z = 0.05; z < 1.2; z += 0.035)
			if (!(x > 14 && x < 15))
				b.add(x, 6, z, 0, -1, 0, C_OBJECT);
	for (const Bush& q : bushes)
	{
		// a dome of leaves with steep sides, 8 cm thick
		const int m = int(6000 * q.r * q.r * 3);
		for (int i = 0; i < m; ++i)
		{
			const double a = b.U(0, 6.2831853), t = std::sqrt(b.U(0, 1)), r = q.r * t;
			const double x = q.x + r * std::cos(a), y = q.y + r * std::sin(a);
			const double up = q.height * std::sqrt(std::max(0.0, 1 - std::pow(t, 6))), z = std::max(0.02, up - b.U(0, 0.08));
			double nx, ny, nz;
			b.randomDir(nx, ny, nz);
			nx = 0.5 * nx + t * std::cos(a), ny = 0.5 * ny + t * std::sin(a), nz = 0.5 * nz + 1.2 * (1 - 0.6 * t);
			const double l = std::sqrt(nx * nx + ny * ny + nz * nz);
			b.add(x, y, s.terrain(x, y) + z, nx / l, ny / l, nz / l, C_OBJECT);
		}
	}
	walk(s, 1, 3, 19, 3, s.terrain);
	return s;
}

// ------------------------------------------------------------------ park: trees standing on mounds of soil and roots
inline Scene mounds()
{
	Scene s;
	s.name = "mounds under trees";
	static const double C[4][3] = {{5, 5, 1.7}, {13, 6, 1.4}, {6, 14, 2.0}, {14, 14, 1.6}}; // x, y, radius
	s.terrain = [](double x, double y) {
		double z = 0.02 * x;
		for (const auto& c : C)
		{
			const double r = std::hypot(x - c[0], y - c[1]) / c[2];
			if (r < 1)
				z += 0.45 * (0.5 + 0.5 * std::cos(3.14159265 * r));
		}
		return z;
	};
	Builder b(s, 57);
	const double h = 0.035;
	for (double x = 0; x <= 20; x += h)
		for (double y = 0; y <= 20; y += h)
		{
			bool trunk = false;
			for (const auto& c : C)
				trunk |= std::hypot(x - c[0], y - c[1]) < 0.25;
			if (trunk)
				continue;
			b.ground(x, y);
			grass(b, x, y, 0.15, 0.08);
		}
	for (const auto& c : C)
		for (double z = 0.05; z < 6; z += h)
			for (double a = 0; a < 6.283; a += 0.14)
				b.add(c[0] + 0.25 * std::cos(a), c[1] + 0.25 * std::sin(a), s.terrain(c[0], c[1]) + z, std::cos(a), std::sin(a), 0, C_OBJECT);
	walk(s, 10, 1, 10, 19, s.terrain);
	return s;
}

} // namespace scenes
