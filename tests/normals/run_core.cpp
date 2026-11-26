// standalone test driver: reads raw binaries, runs slamnrm::compute, writes normals
// usage: run_core xyz.f32 time.f64 traj.f64(t,x,y,z rows) out_prefix [workSpacing]
#include "SlamNormalsCore.h"
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <vector>
template <class T> std::vector<T> readAll(const char* f)
{
	std::ifstream s(f, std::ios::binary | std::ios::ate);
	size_t sz = size_t(s.tellg());
	s.seekg(0);
	std::vector<T> v(sz / sizeof(T));
	s.read(reinterpret_cast<char*>(v.data()), sz);
	return v;
}
int main(int argc, char** argv)
{
	auto xyz = readAll<float>(argv[1]);
	auto tm = readAll<double>(argv[2]);
	auto tr = readAll<double>(argv[3]);
	slamnrm::Trajectory T;
	for (size_t i = 0; i + 3 < tr.size(); i += 4)
	{
		T.t.push_back(tr[i]); T.x.push_back(tr[i + 1]); T.y.push_back(tr[i + 2]); T.z.push_back(tr[i + 3]);
	}
	slamnrm::Input in;
	in.xyz = xyz.data(); in.n = xyz.size() / 3; in.time = [&tm](size_t i) { return tm[i]; }; in.trajectory = getenv("NOTRAJ") ? nullptr : &T;
	slamnrm::Params p;
	if (argc > 5) p.workSpacing = float(atof(argv[5]));
	if (argc > 6) p.consensusK = atoi(argv[6]);
	if (argc > 7) p.consensusIters = atoi(argv[7]);
	slamnrm::Output out; slamnrm::Report rep;
	bool ok = slamnrm::compute(in, p, out, rep, [](const char*, double) { return true; });
	std::cout << "ok=" << ok << " err=" << rep.error << " n=" << rep.nInput << " work=" << rep.nWork << " suspects=" << rep.nSuspect
	          << " flips=" << rep.nConsensusFlips << " inside=" << rep.timeInside << " rangeP50=" << rep.rangeP50 << " rangeP99=" << rep.rangeP99
	          << " trajDt=" << rep.trajDtMedian << " sec=" << rep.seconds << "\n";
	for (auto& s : rep.stageSeconds) std::cout << "  " << s.first << ": " << s.second << " s\n";
	if (!ok) return 1;
	std::string pre = argv[4];
	std::ofstream(pre + "_n.f32", std::ios::binary).write(reinterpret_cast<char*>(out.normals.data()), out.normals.size() * 4);
	std::ofstream(pre + "_c.f32", std::ios::binary).write(reinterpret_cast<char*>(out.curvature.data()), out.curvature.size() * 4);
	return 0;
}
