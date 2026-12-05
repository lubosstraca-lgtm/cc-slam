// SLAM intensity normalisation on a real cloud (console, needs data: built only by run_all.sh).
//   intensity_file <cloud.bin> <trajectory.csv> [raw folder|-] [out.bin]
// cloud.bin: uint64 n, double origin[3], float xyz[3n] (relative to origin), double time[n], float I[n]
// trajectory.csv: time,x,y,z (OmniSLAM process/output/trajectory.csv, global coordinates)
// raw folder: OmniSLAM project folder with data/lidar1.ls (or data/lidar_parts/*.ls), '-' = none
// out.bin: float Intensity_norm[n], float azimuth[n], uint8 edge[n]
#include "HesaiRaw.h"
#include "IntensityCore.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace intnorm;

int main(int argc, char** argv)
{
	if (argc < 3)
	{
		std::fprintf(stderr, "usage: %s cloud.bin trajectory.csv [raw folder|-] [out.bin]\n", argv[0]);
		return 2;
	}
	auto t0 = std::chrono::steady_clock::now();
	auto secs = [&]() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
	std::FILE* fp = std::fopen(argv[1], "rb");
	if (!fp)
		return 2;
	uint64_t n = 0;
	double origin[3];
	if (std::fread(&n, 8, 1, fp) != 1 || std::fread(origin, 8, 3, fp) != 3)
		return 2;
	std::vector<float> xyz(3 * n), I(n);
	std::vector<double> time(n);
	if (std::fread(xyz.data(), 4, 3 * n, fp) != 3 * n || std::fread(time.data(), 8, n, fp) != n || std::fread(I.data(), 4, n, fp) != n)
		return 2;
	std::fclose(fp);
	slamkit::Trajectory T;
	{
		std::ifstream in(argv[2]);
		std::string line;
		while (std::getline(in, line))
		{
			for (char& c : line)
				if (c == ',' || c == ';')
					c = ' ';
			std::istringstream s(line);
			double t, x, y, z;
			if (s >> t >> x >> y >> z)
				T.t.push_back(t), T.x.push_back(x - origin[0]), T.y.push_back(y - origin[1]), T.z.push_back(z - origin[2]);
		}
	}
	if (!T.prepare())
	{
		std::fprintf(stderr, "bad trajectory\n");
		return 2;
	}
	RawLidar raw;
	bool haveRaw = false;
	std::string err;
	if (argc > 3 && std::strcmp(argv[3], "-") != 0)
	{
		const auto files = findRawFiles(argv[3]);
		haveRaw = loadRaw(files, raw, err);
		std::printf("raw: %zu files, %zu packets, %.1f-%.1f s, %s (%.1f s)\n", files.size(), raw.packets(), raw.firstTime() / 1e6, raw.lastTime() / 1e6,
		            haveRaw ? "ok" : err.c_str(), secs());
	}
	CloudData cd;
	cd.n = n;
	cd.xyz = xyz.data();
	cd.intensity = I.data();
	cd.time = [&time](size_t i) { return time[i]; };
	cd.traj = &T;
	Params p;
	std::vector<CloudData> clouds{cd};
	std::vector<Geometry> geom(1);
	if (!computeGeometry(cd, p, geom[0], err))
	{
		std::fprintf(stderr, "geometry: %s\n", err.c_str());
		return 1;
	}
	std::printf("geometry: %zu points, %zu planar (%.1f s)\n", size_t(n), geom[0].planarPoints, secs());
	Model m;
	Report rep;
	if (!fit(clouds, geom, haveRaw ? &raw : nullptr, p, m, rep, err))
	{
		std::fprintf(stderr, "fit: %s\n", err.c_str());
		return 1;
	}
	std::printf("fit (%.1f s):\n%s", secs(), rep.log.c_str());
	std::vector<Output> outs(1);
	apply(cd, geom[0], haveRaw ? &raw : nullptr, m, p, outs[0]);
	const double s = finishScale(clouds, outs, m);
	std::printf("apply: posed %zu of %zu, housing edge %zu, scale %.3f (%.1f s)\n", outs[0].posed, size_t(n), outs[0].edgeCount, s, secs());
	if (argc > 4)
	{
		std::FILE* fo = std::fopen(argv[4], "wb");
		std::fwrite(outs[0].intensity.data(), 4, n, fo);
		std::fwrite(outs[0].azimuth.data(), 4, n, fo);
		std::fwrite(outs[0].edge.data(), 1, n, fo);
		std::fclose(fo);
	}
	return 0;
}
