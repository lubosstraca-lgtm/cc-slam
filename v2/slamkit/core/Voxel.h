#pragma once
// slamkit: voxel thinning of a point cloud (pure C++17)

#include "Progress.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace slamkit
{
//! one representative (lowest input index) per voxel of size `spacing` (0 = every point), in a
//! spatially coherent order. Memory-light: points are first bucketed by a coarse XY column
//! (counting sort, 4 bytes / point), voxels are then de-duplicated per column.
//! `owner` (if not null) receives, for every input point, the working index of its voxel's
//! representative. threads <= 0 = hardware concurrency. Throws Cancelled when `progress` cancels.
std::vector<uint32_t> voxelRepresentatives(const float* xyz, size_t n, float spacing, int threads = 0, const Progress& progress = {},
                                           std::vector<uint32_t>* owner = nullptr);
} // namespace slamkit
