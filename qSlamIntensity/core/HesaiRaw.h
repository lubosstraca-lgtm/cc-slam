#pragma once
// Raw lidar stream of an OmniSLAM project (data/lidar1.ls = pcap of Hesai XT32 UDP packets) -> the
// azimuth of the XT32 head (direction of the shot relative to the scanner housing) at any GPS time of
// the exported cloud. Pure C++17 (no CloudCompare / Qt).
//
// Verified on two projects (OmniSLAM SW 3.4.9 and 3.4.25, firmware 2.5.0): the GPS time of a point in
// the exported LAS/LAZ (microseconds) equals the firing time of its return from the packet clock
//   t = (h*3600 + m*60 + s)*1e6 + us + 3.28 - 50*(8 - block) + 0.28 + 52.44 + 1.512*channel
// (100 % of the points matched to 0.0001 us, intensity = raw reflectivity byte for byte).
// CloudCompare keeps the GPS time as float32 relative to the first value (+-32 us over ~1000 s), so the
// channel cannot be resolved inside CloudCompare, but the block (50 us) and its azimuth can (< 0.2 deg).

#include "Progress.h"

#include <cstdint>
#include <string>
#include <vector>

namespace intnorm
{

//! packet index of the raw XT32 stream
struct RawLidar
{
	std::vector<double> T;        //!< packet clock (us of the day, unwrapped over midnight), ascending
	std::vector<uint16_t> az;     //!< 8 block azimuths per packet (0.01 deg)
	std::vector<std::string> files;
	uint64_t bytes = 0;
	size_t skipped = 0;           //!< records that are not XT32 packets (other sensors, broken)

	bool empty() const { return T.empty(); }
	size_t packets() const { return T.size(); }
	//! time span covered (LAS time base, us)
	double firstTime() const;
	double lastTime() const;
	//! azimuth of the XT32 block that fired at GPS time t (LAS time base, us); false outside / in a gap
	bool azimuthAt(double t, float& azDeg, size_t* hint = nullptr) const;
};

//! the raw lidar files of an OmniSLAM project folder (the project folder, its data folder or a folder
//! with the files themselves): lidar1.ls, or the parts lidar_parts/lidar1_partNN.ls in order. Empty
//! if none found.
std::vector<std::string> findRawFiles(const std::string& folder);

//! reads the packets of the files (one continuous stream: a part may end inside a record);
//! false + error if nothing usable was found
bool loadRaw(const std::vector<std::string>& files, RawLidar& out, std::string& error, const slamkit::Progress& progress = {});

// timing constants of the XT32 (single return, 10 Hz): see the header comment
constexpr double kBlockUs = 50.0;
constexpr double kChannelUs = 1.512;
constexpr double kLasOffsetUs = 3.28 + 0.28 + 52.44; //!< block 8 (last) relative to the packet clock

} // namespace intnorm
