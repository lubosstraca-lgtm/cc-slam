// deviation test on the synthetic sagging floor: run_dev xyz.f32 n.f32 spacing seed(x y z)
#include "EdgeCore.h"
#include <cstdio>
#include <cstdlib>
#include <fstream>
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
int main(int, char** argv)
{
	auto xyz = readAll<float>(argv[1]);
	auto nrm = readAll<float>(argv[2]);
	edgecore::Index idx;
	idx.build(xyz.data(), nrm.data(), xyz.size() / 3, float(atof(argv[3])));
	edgecore::GrowParams gp;
	gp.followShape = true;
	float s[3] = {float(atof(argv[4])), float(atof(argv[5])), float(atof(argv[6]))};
	auto P = edgecore::growPlane(idx, s, gp);
	for (auto ref : {edgecore::Reference::BestFit, edgecore::Reference::LevelOrPlumb})
	{
		auto D = edgecore::deviationFromPlane(idx, P.members, P.n, ref);
		printf("ok=%d n=%zu horiz=%d tilt=%.2f mm/m mean=%.1f rms=%.1f min=%.1f max=%.1f p5=%.1f p50=%.1f p95=%.1f share<=2/5/10/20=%.2f/%.2f/%.2f/%.2f >20=%.2f\n", D.ok, P.members.size(),
		       D.horizontal, D.tiltMmPerM, D.mean * 1000, D.rms * 1000, D.minv * 1000, D.maxv * 1000, D.p5 * 1000, D.p50 * 1000, D.p95 * 1000, D.share[0], D.share[1], D.share[2],
		       D.share[3], D.share[4]);
		const float* m = idx.xyz() + 3 * size_t(P.members[D.argMin]);
		printf("   min at %.3f %.3f %.3f\n", m[0], m[1], m[2]);
	}
}
