#pragma once
// normals from a pyramid of voxels (internal header of qSlamNormals/core)

#include "ScannerPath.h"

namespace slamnrm
{
//! the Pyramid method; `tr` holds the scanner path when in.trajectory is set. Throws slamkit::Cancelled / bad_alloc
bool computePyramid(const Input& in, const Params& p, Traj& tr, Output& out, Report& rep, const Progress& progress);
} // namespace slamnrm
