// "Kostra budovy": synthetic houses with known corners, tops and feet; the estimated parts and their layer in DXF
#include "EdgeCore.h"
#include "EdgeDxf.h"
#include "WallFrame.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>
using namespace edgecore;

static int g_failed = 0;
static void check(bool ok, const char* scene, const char* what, double value)
{
	printf("%-8s %-24s %-42s %.3f\n", ok ? "ok" : "FAILED", scene, what, value);
	g_failed += !ok;
}

struct Scene
{
	const char* name;
	double pipe = 0;    //!< (m) the ends of the long walls are hidden behind drain pipes
	double shrub = 0;   //!< (m) shrubs in front of a part of every wall up to this height
	double bow = 0;     //!< (m) bowed walls
	bool gable = false; //!< the short walls end in a gable
	double hidden = 0;  //!< (m) up to this height nothing was seen within half a metre of one corner (hedge, car)
};

static const double LX = 12, LY = 8, H = 6, SLOPE = 0.02;
struct Side
{
	double p[2], u[2], n[2], L;
};
static const Side SIDE[4] = {{{0, 0}, {1, 0}, {0, -1}, LX}, {{LX, 0}, {0, 1}, {1, 0}, LY}, {{LX, LY}, {-1, 0}, {0, 1}, LX}, {{0, LY}, {0, -1}, {-1, 0}, LY}};

static void run(const Scene& o)
{
	std::mt19937 rng(7);
	auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
	auto G = [&](double s) { return std::normal_distribution<double>(0, s)(rng); };
	const double rot = 0.4, cr = std::cos(rot), sr = std::sin(rot), h = 0.025;
	std::vector<float> xyz, nrm;
	std::vector<uint8_t> ground;
	auto add = [&](double x, double y, double z, double nx, double ny, double nz, bool terrain) {
		xyz.push_back(float(cr * x - sr * y));
		xyz.push_back(float(sr * x + cr * y));
		xyz.push_back(float(z));
		nx += G(0.05), ny += G(0.05), nz += G(0.05);
		const double l = std::sqrt(nx * nx + ny * ny + nz * nz);
		nrm.push_back(float((cr * nx - sr * ny) / l));
		nrm.push_back(float((sr * nx + cr * ny) / l));
		nrm.push_back(float(nz / l));
		ground.push_back(terrain ? 1 : 0);
	};
	auto terrainZ = [](double x) { return SLOPE * x; };
	auto bow = [&](int k, double s) { return o.bow * 4 * (s / SIDE[k].L) * (1 - s / SIDE[k].L); };
	auto top = [&](int k, double s) { return o.gable && k % 2 ? H + 0.6 * std::min(s, SIDE[k].L - s) : H; };
	for (int k = 0; k < 4; ++k)
	{
		const Side& w = SIDE[k];
		for (double s0 = h / 2; s0 < w.L; s0 += h)
			for (double z0 = h / 2; z0 < top(k, s0); z0 += h)
			{
				const double s = s0 + U(-0.4, 0.4) * h, z = z0 + U(-0.4, 0.4) * h;
				const double d = bow(k, s) + G(0.003);
				const double x = w.p[0] + s * w.u[0] + d * w.n[0], y = w.p[1] + s * w.u[1] + d * w.n[1];
				if (z > top(k, s) || z < terrainZ(x))
					continue;
				if (o.pipe > 0 && k % 2 == 0 && std::min(s, w.L - s) < o.pipe)
					continue;
				if (o.shrub > 0 && s > w.L * 0.2 && s < w.L * 0.5 && z < o.shrub)
					continue;
				if (s > 0.8 && s < w.L - 0.8 && std::fmod(s, 3.0) > 1 && std::fmod(s, 3.0) < 2.2 && ((z > 1 && z < 2.4) || (z > 3.8 && z < 5.2)))
					continue; // window
				if ((k == 0 ? s > w.L - 0.5 : k == 1 && s < 0.5) && z < o.hidden)
					continue;
				add(x, y, z, w.n[0], w.n[1], 0, false);
			}
	}
	for (double x = -3; x < LX + 3; x += 2 * h)
		for (double y = -3; y < LY + 3; y += 2 * h)
			if (x < 0 || y < 0 || x > LX || y > LY)
				add(x, y, terrainZ(x) + G(0.003), -SLOPE, 0, 1, true);

	Index I;
	I.build(xyz.data(), nrm.data(), xyz.size() / 3, h);
	I.setGround(ground);
	Segmentation S;
	segment(I, GrowParams(), S);
	wallframe::Scene Q;
	const bool built = Q.build(I, S);
	check(built && Q.surf.size() >= 4, o.name, "vertical surfaces", double(Q.surf.size()));
	const wallframe::Params P;

	auto regionOf = [&](int k) {
		const double s = SIDE[k].L * 0.5 + 0.2;
		for (double z = 2.5; z < 3.7; z += 0.05)
		{
			const double x = SIDE[k].p[0] + s * SIDE[k].u[0] + bow(k, s) * SIDE[k].n[0], y = SIDE[k].p[1] + s * SIDE[k].u[1] + bow(k, s) * SIDE[k].n[1];
			const float q[3] = {float(cr * x - sr * y), float(sr * x + cr * y), float(z)};
			const int r = regionAt(I, S, q);
			if (Q.isWall(r))
				return r;
		}
		return -1;
	};

	// from every wall the walk around the house finds the same four walls
	int closedFrom = 0;
	for (int k = 0; k < 4; ++k)
	{
		bool closed = false;
		const std::vector<int32_t> c = wallframe::chain(Q, regionOf(k), P, &closed);
		closedFrom += closed && c.size() == 4;
	}
	check(closedFrom == 4, o.name, "whole house from one click, start walls", closedFrom);

	std::vector<wallframe::Wall> W;
	for (int k = 0; k < 4; ++k)
		W.push_back(wallframe::makeWall(Q, {regionOf(k)}, P));
	const wallframe::Frame F = wallframe::frame(Q, W, P, wallframe::BottomMode::Terrain);
	check(F.corners == 4, o.name, "corners", double(F.corners));

	double found = 0, worst = 0, estimated = 0, topErr = 0, topLen = 0, footErr = 0, footLen = 0;
	auto local = [&](const wallframe::V3& p) { return std::array<double, 3>{cr * p[0] + sr * p[1], -sr * p[0] + cr * p[1], p[2]}; };
	for (const wallframe::Piece& e : F.pieces)
		for (size_t i = 0; i + 1 < e.p.size(); ++i)
		{
			const auto a = local(e.p[i]), b = local(e.p[i + 1]);
			const double len = std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
			if (e.kind == wallframe::Kind::Corner)
			{
				found += len;
				estimated += e.estimated ? len : 0;
				for (const auto& q : {a, b})
				{
					double d = 1e9;
					for (const Side& w : SIDE)
						d = std::min(d, std::hypot(q[0] - w.p[0], q[1] - w.p[1]));
					worst = std::max(worst, d);
				}
			}
			else
			{
				const int n = std::max(1, int(len / 0.1));
				for (int j = 0; j <= n; ++j)
				{
					const double t = double(j) / n, x = a[0] + t * (b[0] - a[0]), y = a[1] + t * (b[1] - a[1]), z = a[2] + t * (b[2] - a[2]);
					if (e.kind == wallframe::Kind::Foot)
						footErr = std::max(footErr, std::fabs(z - terrainZ(x)));
					else if (e.kind == wallframe::Kind::Top)
					{
						const double zt = e.a % 2 ? top(e.a, y) : H;
						topErr = std::max(topErr, std::fabs(z - zt));
					}
				}
				(e.kind == wallframe::Kind::Foot ? footLen : topLen) += len;
			}
		}
	double cornerTruth = 0, topTruth = 0;
	for (int k = 0; k < 4; ++k)
	{
		cornerTruth += H - terrainZ(SIDE[k].p[0]);
		topTruth += o.gable && k % 2 ? SIDE[k].L * std::hypot(1, 0.6) : SIDE[k].L;
	}
	check(found > 0.98 * cornerTruth && found < 1.02 * cornerTruth, o.name, "corner length / truth", found / cornerTruth);
	check(worst < (o.bow > 0 ? 0.03 : 0.01), o.name, "corner position, worst (m)", worst);
	check(topLen > 0.95 * topTruth && topLen < 1.05 * topTruth, o.name, "top length / truth", topLen / topTruth);
	check(topErr < 0.05, o.name, "top height, worst (m)", topErr);
	check(footLen > (o.shrub > 0 ? 0.55 : 0.9) * 2 * (LX + LY), o.name, "foot on the terrain, length (m)", footLen);
	check(footErr < 0.05, o.name, "foot height, worst (m)", footErr);
	if (o.hidden > 0) // drawn down to the foot, but marked as an estimate
		check(std::fabs(estimated - (o.hidden - terrainZ(LX))) < 0.1, o.name, "estimated part of the corners (m)", estimated);
	else
		check(estimated < 0.3, o.name, "estimated part of the corners (m)", estimated);
}

static void dxfDashed()
{
	std::vector<edgedxf::Layer> layers(2);
	layers[0].name = "ZVISLE_HRANY";
	layers[1].name = "HRANY_ODHAD";
	layers[1].dashed = true;
	std::vector<edgedxf::Polyline> pl(2);
	pl[0].layer = "ZVISLE_HRANY";
	pl[0].pts = {{0, 0, 0}, {0, 0, 5}};
	pl[1].layer = "HRANY_ODHAD";
	pl[1].pts = {{1, 0, 0}, {1, 0, 5}, {1, 2, 5}};
	const std::string t = edgedxf::build(pl, layers, edgedxf::Options());
	auto count = [&](const std::string& s) {
		int n = 0;
		for (size_t p = t.find(s); p != std::string::npos; p = t.find(s, p + 1))
			++n;
		return n;
	};
	check(count("DASHED") >= 2, "DXF", "dashed line type defined and used", count("DASHED"));
	check(count("\nLINE\n") == 2 && count("\nPOLYLINE\n") == 1, "DXF", "estimated parts as single lines", count("\nLINE\n"));
}

int main()
{
	std::vector<Scene> scenes(5);
	scenes[0].name = "plain house";
	scenes[1].name = "drain pipes 25 cm";
	scenes[1].pipe = 0.25;
	scenes[2].name = "shrubs, bowed walls";
	scenes[2].shrub = 2, scenes[2].bow = 0.02;
	scenes[3].name = "gable";
	scenes[3].gable = true;
	scenes[4].name = "hidden corner";
	scenes[4].hidden = 1.2;
	for (const Scene& s : scenes)
		run(s);
	dxfDashed();
	printf(g_failed ? "building frame: %d checks FAILED\n" : "building frame: all checks ok\n", g_failed);
	return g_failed ? 1 : 0;
}
