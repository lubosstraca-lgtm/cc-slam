// Test harness: treeseg_cli in.bin out_prefix [key=value ...]
// in.bin: uint64 n, then n*3 double (x,y,z)
// in.f32: uint64 n, 3 double origin, then n*3 float (x,y,z relative to the origin)
#include "../qTreeSeg/core/TreeSegCore.h"
#include "../qTreeSeg/core/TreeSegDxf.h"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv)
{
	if (argc < 3)
	{
		std::cerr << "usage: treeseg_cli in.bin out_prefix [param=value ...]\n";
		return 1;
	}
	std::ifstream fin(argv[1], std::ios::binary);
	uint64_t n = 0;
	fin.read(reinterpret_cast<char*>(&n), 8);
	// float local coordinates (like CloudCompare), offset restored afterwards
	double o[3] = {0, 0, 0};
	std::vector<float> f(n * 3);
	{
		std::string in = argv[1];
		if (in.size() > 4 && in.substr(in.size() - 4) == ".f32")
		{
			fin.read(reinterpret_cast<char*>(o), 24);
			fin.read(reinterpret_cast<char*>(f.data()), n * 12);
		}
		else
		{
			std::vector<double> xyz(n * 3);
			fin.read(reinterpret_cast<char*>(xyz.data()), n * 3 * sizeof(double));
			o[0] = o[1] = o[2] = 1e300;
			for (size_t i = 0; i < n; ++i)
				for (int d = 0; d < 3; ++d)
					o[d] = std::min(o[d], xyz[3 * i + d]);
			for (size_t i = 0; i < n * 3; ++i)
				f[i] = float(xyz[i] - o[i % 3]);
		}
	}
	treeseg::Params p;
	std::string dxfPath;
	std::vector<double> groundXyz;
	std::vector<float> intens; // intensity= file with one uint8 per point
	size_t tileMax = 0;
	double overlap = 10.0;
	for (int i = 3; i < argc; ++i)
	{
		std::string a = argv[i];
		auto e = a.find('=');
		std::string k = a.substr(0, e);
		if (k == "dxf")
		{
			dxfPath = a.substr(e + 1);
			continue;
		}
		if (k == "tile")
		{
			tileMax = size_t(std::stod(a.substr(e + 1)));
			continue;
		}
		if (k == "overlap")
		{
			overlap = std::stod(a.substr(e + 1));
			continue;
		}
		if (k == "intensity")
		{
			std::ifstream g(a.substr(e + 1), std::ios::binary);
			std::vector<uint8_t> b((std::istreambuf_iterator<char>(g)), std::istreambuf_iterator<char>());
			intens.assign(b.begin(), b.end());
			continue;
		}
		if (k == "ground")
		{
			std::ifstream g(a.substr(e + 1), std::ios::binary);
			uint64_t gn = 0;
			g.read(reinterpret_cast<char*>(&gn), 8);
			groundXyz.resize(gn * 3);
			g.read(reinterpret_cast<char*>(groundXyz.data()), gn * 24);
			continue;
		}
		double v = std::stod(a.substr(e + 1));
#define P(name) if (k == #name) p.name = decltype(p.name)(v);
		P(voxelSize) P(dtmCell) P(dtmWindow) P(dtmMaxStep) P(groundTolerance) P(stemSampling) P(stemMinH) P(stemMaxH) P(normalRadius)
		P(minVerticality) P(minStemLength) P(maxStemBaseH) P(maxStemWidth) P(stemMergeDist) P(stemMergeGap) P(graphRadius) P(graphK)
		P(gapPenalty) P(descentMin) P(descentRounds) P(stemDuplicateDist) P(understoryHeight) P(understoryDist) P(minTreeHeight) P(detectStemlessTrees) P(numThreads) P(wallFilter) P(wallMinWidth) P(wallMinHeight) P(wallTolerance)
		P(aerial) P(topMergeDip) P(topMergeRel)
#undef P
	}
	auto t0 = std::chrono::steady_clock::now();
	for (size_t i = 0; i < groundXyz.size(); ++i)
		groundXyz[i] -= o[i % 3];
	treeseg::ExternalGround eg;
	eg.xyz = groundXyz.data();
	eg.n = groundXyz.size() / 3;
	auto prog = [](int pct, const std::string& m) {
		std::cerr << "\r[" << pct << "%] " << m << "            " << std::flush;
		return true;
	};
	treeseg::Result r;
	if (tileMax > 0)
	{
		r = treeseg::segmentTiled(f.data(), n, p, tileMax, overlap, prog, eg.n ? &eg : nullptr, intens.size() == n ? intens.data() : nullptr);
		std::ofstream sf(std::string(argv[2]) + "_seams.txt");
		sf.precision(12);
		for (size_t k = 0; k < r.tileSeams.size(); ++k)
			for (auto& v : r.tileSeams[k])
				sf << k << " " << v[0] + o[0] << " " << v[1] + o[1] << " " << v[2] + o[2] << "\n";
	}
	else
		r = treeseg::segment(f.data(), n, p, prog, eg.n ? &eg : nullptr, intens.size() == n ? intens.data() : nullptr);
	for (auto& t : r.trees)
	{
		t.x += o[0];
		t.y += o[1];
		t.z += o[2];
	}
	double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	std::cerr << "\n" << r.log << "Time: " << s << " s\n";
	std::string pre = argv[2];
	std::ofstream(pre + "_id.bin", std::ios::binary).write(reinterpret_cast<const char*>(r.treeId.data()), n * 4);
	std::ofstream(pre + "_cls.bin", std::ios::binary).write(reinterpret_cast<const char*>(r.cls.data()), n);
	std::ofstream(pre + "_hag.bin", std::ios::binary).write(reinterpret_cast<const char*>(r.hag.data()), n * 4);
	if (!r.wall.empty())
		std::ofstream(pre + "_wall.bin", std::ios::binary).write(reinterpret_cast<const char*>(r.wall.data()), n);
	std::ofstream(pre + "_trees.csv") << treeseg::treesToCSV(r.trees);
	if (!dxfPath.empty())
	{
		t0 = std::chrono::steady_clock::now();
		treeseg::AnalysisParams ap;
		if (getenv("SHRUB_MINH"))
			ap.shrubMinHeight = atof(getenv("SHRUB_MINH"));
		if (getenv("SHRUB_MERGE"))
			ap.shrubMergeDist = atof(getenv("SHRUB_MERGE"));
		auto an = treeseg::analyzeTrees(f.data(), n, r.treeId.data(), r.cls.data(), ap, nullptr, eg.n ? &eg : nullptr);
		std::cerr << an.log << "Analysis time: " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s\n";
		std::vector<treeseg::TreeInfo> ti;
		for (auto& g : an.trees)
			ti.push_back(g.info);
		std::ofstream(pre + "_trees2.csv") << treeseg::treesToCSV(ti);
		std::string err;
		treeseg::DxfOptions o;
		if (!treeseg::writeDXF(dxfPath, an, o, nullptr, err))
			std::cerr << err << "\n";
	}
	return 0;
}
