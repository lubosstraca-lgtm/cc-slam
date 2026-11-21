// Test harness: treeseg_cli in.bin out_prefix [key=value ...]
// in.bin: uint64 n, then n*3 double (x,y,z)
#include "../qTreeSeg/core/TreeSegCore.h"
#include "../qTreeSeg/core/TreeSegDxf.h"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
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
	std::ifstream f(argv[1], std::ios::binary);
	uint64_t n = 0;
	f.read(reinterpret_cast<char*>(&n), 8);
	std::vector<double> xyz(n * 3);
	f.read(reinterpret_cast<char*>(xyz.data()), n * 3 * sizeof(double));
	treeseg::Params p;
	std::string dxfPath;
	std::vector<double> groundXyz;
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
		P(gapPenalty) P(descentMin) P(descentRounds) P(stemDuplicateDist) P(understoryHeight) P(understoryDist) P(minTreeHeight) P(detectStemlessTrees) P(numThreads)
#undef P
	}
	auto t0 = std::chrono::steady_clock::now();
	treeseg::ExternalGround eg;
	eg.xyz = groundXyz.data();
	eg.n = groundXyz.size() / 3;
	auto r = treeseg::segment(
	    xyz.data(), n, p,
	    [](int pct, const std::string& m) {
		    std::cerr << "\r[" << pct << "%] " << m << "            " << std::flush;
		    return true;
	    },
	    eg.n ? &eg : nullptr);
	double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	std::cerr << "\n" << r.log << "Time: " << s << " s\n";
	std::string pre = argv[2];
	std::ofstream(pre + "_id.bin", std::ios::binary).write(reinterpret_cast<const char*>(r.treeId.data()), n * 4);
	std::ofstream(pre + "_cls.bin", std::ios::binary).write(reinterpret_cast<const char*>(r.cls.data()), n);
	std::ofstream(pre + "_hag.bin", std::ios::binary).write(reinterpret_cast<const char*>(r.hag.data()), n * 4);
	std::ofstream(pre + "_trees.csv") << treeseg::treesToCSV(r.trees);
	if (!dxfPath.empty())
	{
		t0 = std::chrono::steady_clock::now();
		treeseg::AnalysisParams ap;
		auto an = treeseg::analyzeTrees(xyz.data(), n, r.treeId.data(), r.cls.data(), ap);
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
