#pragma once
// Edges as intersections of two planes grown from clicked seed points.
//
// Pure C++17 (no CloudCompare / Qt). Works on a "working cloud" (one representative point per
// voxel, with its normal) so that one kd-tree serves every click of an interactive session.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace edgecore
{

struct GrowParams
{
	float angleDeg = 10.0f;   //!< normal of an accepted point within this of the plane normal
	float distTol = 0.02f;    //!< (m) accepted point within this of the current plane
	float stepRadius = 0.0f;  //!< (m) neighbourhood used to grow; 0 = 3 x working spacing
	float maxRange = 0.0f;    //!< (m) max distance from the seed; 0 = unlimited
	bool signedNormals = true; //!< normals are oriented: the two faces of a thin wall stay apart
	size_t maxPoints = 0;      //!< 0 = unlimited
};

struct Plane
{
	bool ok = false;
	std::string error;
	double n[3] = {0, 0, 1}; //!< unit normal (oriented like the seed normal)
	double c[3] = {0, 0, 0}; //!< centroid
	double rms = 0;           //!< residual RMS (m)
	std::vector<uint32_t> members; //!< working-cloud indices of the plane's points
};

struct EdgeParams
{
	float band = 0.10f;     //!< (m) points of each plane within this of the line give support
	float bin = 0.05f;      //!< (m) support histogram resolution along the line
	float maxGap = 0.30f;   //!< (m) gaps up to this are bridged; longer ones split the edge
	float minLength = 0.10f; //!< (m) shorter pieces are dropped
	float minAngleDeg = 15.0f; //!< planes closer to parallel than this are refused
	bool split = true;       //!< false = one segment over the whole support
};

struct Segment
{
	double a[3], b[3];
	double length() const;
};

struct Edge
{
	bool ok = false;
	std::string error;
	double point[3] = {0, 0, 0}; //!< a point of the infinite line
	double dir[3] = {1, 0, 0};   //!< unit direction
	double angleDeg = 0;         //!< angle between the planes (0..90)
	std::vector<Segment> segments;
};

struct Plane;
struct GrowParams;

//! working cloud + kd-tree, built once per interactive session
class Index
{
public:
	Index();
	~Index();
	Index(const Index&) = delete;
	Index& operator=(const Index&) = delete;

	//! xyz / normals: n x 3 packed; copied. `spacing` = voxel of the working cloud (informative)
	bool build(const float* xyz, const float* normals, size_t n, float spacing, int threads = 0);
	size_t size() const;
	float spacing() const;
	const float* xyz() const;
	const float* normals() const;
	//! nearest working point to P
	uint32_t nearest(const float P[3]) const;

	struct Impl;

private:
	std::unique_ptr<Impl> d;
	friend Plane growPlane(const Index&, const float*, const GrowParams&);
};

//! grows a plane from the working point nearest to `seedXYZ`
Plane growPlane(const Index& idx, const float seedXYZ[3], const GrowParams& p);

//! intersection line of two planes, clipped to where both planes have points near it
Edge intersect(const Index& idx, const Plane& A, const Plane& B, const EdgeParams& p);

} // namespace edgecore
