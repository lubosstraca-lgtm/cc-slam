// GCP detection on a binary dump: n x (x y z intensity time) doubles, coordinates relative to the GCP
#include "GcpCore.h"

#include <cstdio>
#include <vector>

int main(int argc, char** argv)
{
	if (argc < 2)
		return 1;
	FILE* f = std::fopen(argv[1], "rb");
	if (!f)
		return 1;
	std::vector<double> a;
	double b[5];
	while (std::fread(b, sizeof(double), 5, f) == 5)
		a.insert(a.end(), b, b + 5);
	std::fclose(f);
	const size_t n = a.size() / 5;
	std::vector<double> xyz(3 * n), t(n);
	std::vector<float> I(n);
	for (size_t i = 0; i < n; ++i)
		xyz[3 * i] = a[5 * i], xyz[3 * i + 1] = a[5 * i + 1], xyz[3 * i + 2] = a[5 * i + 2], I[i] = float(a[5 * i + 3]), t[i] = a[5 * i + 4];
	gcp::Points P;
	P.xyz = xyz.data(), P.intensity = I.data(), P.time = t.data(), P.n = n;
	const double seed[3] = {0, 0, 0};
	for (int type : {gcp::TARGET_CHECKER, gcp::TARGET_SURFACE})
	{
		const gcp::Detection d = gcp::detect(P, gcp::Target(type), seed, gcp::Params());
		std::printf("%s ok=%d %s centre %.1f %.1f %.1f mm, sigma %.1f mm, score %.2f, size %.0f mm, angle %.0f, points %d, passes %d, plane rms %.1f mm\n",
		            type == 0 ? "checker" : "surface", d.ok, d.message.c_str(), d.c[0] * 1000, d.c[1] * 1000, d.c[2] * 1000, d.sigma * 1000,
		            d.score, d.size * 1000, d.angle, d.points, d.passes, d.planeRms * 1000);
	}
	return 0;
}
