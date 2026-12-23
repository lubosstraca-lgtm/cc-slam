#pragma once
// Terrain from layers: every column of the grid keeps ALL horizontal surfaces in it (street, lawn, bridge
// deck, roof, ceiling), not only the lowest point as GroundCore does. The layers are joined into smooth
// surfaces and each surface is accepted or rejected as a whole:
//  - walked on (under the trajectory), its height over the terrain around it, its size,
//  - seen from above or from below (GPS time + trajectory): ceilings and the undersides of balconies go,
//  - a sparse layer under a firm one is a likely reflection: it never decides, it can only confirm.
// So raised gardens behind walls, terrace edges, an underpass with its bridge and slopes up to 60 deg
// come out right. Soft surfaces (grass, shrubs) follow their lower envelope.
//
// Needs coordinates only; normals and the GPS time of the points are optional.
// Pure C++17 (no CloudCompare / Qt). Tests: tests/ground/run_layers.cpp.

#include "GroundCore.h"

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

namespace terrainlayers
{

struct Params
{
	double cell = 0.20;         //!< (m) grid of the model; voxels are 1/4 of it, planes are fitted in 1/2 of it
	double maxSlopeDeg = 60.0;  //!< steeper flat surfaces are walls
	double smooth = 0.06;       //!< (m) largest deviation from a smooth continuation between neighbouring cells
	double kerb = 0.22;         //!< (m) a step that can still be terrain (kerb, stairs)
	double minLevelArea = 25.0; //!< (m2) smallest raised surface kept as terrain when nobody walked on it
	double maxLevelDrop = 2.5;  //!< (m) a surface higher above its surroundings that was not walked on is a roof
	double tolUp = 0.08;        //!< (m) terrain points up to this above the model (firm surfaces: from their roughness)
	double tolDown = 0.12;      //!< (m) and this below it
	double window = 6.0;        //!< (m) surroundings of the soft surface filter
	double softStep = 0.20;     //!< (m) a soft cell higher over its surroundings is no terrain (shrub, lying trunk)
	int threads = 0;            //!< 0 = all
	const std::vector<std::array<double, 3>>* trajectory = nullptr; //!< optional, in the frame of the points
	const uint8_t* exclude = nullptr;                               //!< optional: non-zero = the point takes no part
	//! optional: GPS time of the points and of the trajectory (the same clock) = from which side a surface was seen
	std::function<double(size_t)> time;
	const std::vector<double>* trajectoryTime = nullptr; //!< ascending
	//! optional: z of the unit normal of point i; leaves out the points of vertical faces at edges
	groundcore::NormalZ normalZ;
};

//! ground, height above ground and the terrain model (dtm: the lowest terrain of every cell)
groundcore::Result classify(const float* xyz, size_t n, const Params& p, const groundcore::External* external = nullptr,
                            const groundcore::Progress& progress = {});

} // namespace terrainlayers
