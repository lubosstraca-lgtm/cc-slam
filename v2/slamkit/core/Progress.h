#pragma once
// slamkit – shared code of the SLAM plugins for CloudCompare (pure C++17, no CloudCompare / Qt)

#include <functional>

namespace slamkit
{
//! progress callback: stage text, fraction 0..1; returns false to cancel
using Progress = std::function<bool(const char* stage, double fraction)>;

//! thrown by parallelFor when the progress callback cancels
struct Cancelled
{
};
} // namespace slamkit
