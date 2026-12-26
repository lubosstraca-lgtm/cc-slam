#pragma once
// Openings of a wall marked by hand: the wall seen from the front (occupancy of its plane), the hole under a click,
// a side of a rectangle put on the edge of the wall's points. Pure C++17.

#include "EdgeCore.h"

#include <array>
#include <vector>

namespace edgecore
{

class WallImage
{
public:
	//! frame of a wall (the same as in findOpenings): u to the right seen from the room / street, v up, n toward the
	//! viewer; the extent is that of the wall's points. False when the plane is not a wall.
	bool setFrame(const Index& idx, const Plane& wall);
	void toWall(const float P[3], double& u, double& v, double& d) const;
	Vertex toCloud(double u, double v) const;

	//! points of the wall itself (all points of the cloud near its plane, not only one per 2 cm)
	void setPoints(std::vector<std::array<float, 2>> uv);
	const std::vector<std::array<float, 2>>& points() const { return m_pts; }

	double u0() const { return m_a0; }
	double u1() const { return m_a1; }
	double v0() const { return m_b0; }
	double v1() const { return m_b1; }
	double tolerance() const { return m_tol; } //!< (m) a point this close to the plane belongs to the wall

	//! the opening under a click: the rectangle around it that the wall's points do not fill. A few stray points in
	//! the hole do not matter. False when the click is on the wall, the hole is smaller than
	//! `minSize` or runs out of the wall to a side or to the top.
	bool holeAt(double u, double v, double minSize, Opening& out) const;

	enum Side
	{
		S_LEFT = 0,
		S_RIGHT,
		S_BOTTOM,
		S_TOP
	};
	//! the edge of the wall's points nearest to a side of a rectangle: the side lies at `at` and runs from `lo` to
	//! `hi` along the other axis. Returns `at` when there is no clear edge within `reach`.
	double snap(Side s, double at, double lo, double hi, double reach) const;
	void snapAll(Opening& o, double reach) const;

	//! size, corners, sill and kind (door = down to the foot of the wall) from u0 .. v1
	void finish(Opening& o) const;
	//! the rectangle of an opening found in another frame of the same wall
	void fromCorners(Opening& o) const;

private:
	bool filled(int i, int j) const { return m_occ[size_t(j) * size_t(m_w) + size_t(i)] != 0; }

	double m_o[3] = {0, 0, 0}, m_u[3] = {1, 0, 0}, m_v[3] = {0, 0, 1}, m_n[3] = {0, 1, 0};
	double m_a0 = 0, m_a1 = 0, m_b0 = 0, m_b1 = 0, m_tol = 0.02;
	std::vector<std::array<float, 2>> m_pts;
	double m_cell = 0.04;
	int m_w = 0, m_h = 0;
	std::vector<uint8_t> m_occ;
};

} // namespace edgecore
