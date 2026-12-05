// Tests of the SLAM intensity normalisation engine (qSlamIntensity/core): raw XT32 pcap reader (records,
// parts split inside a record, azimuth lookup) and the fit on a synthetic multi-pass scene with known
// range / incidence / housing curves.
#include "HesaiRaw.h"
#include "IntensityCore.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <random>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using namespace intnorm;

static int failures = 0;
#define CHECK(cond, ...)                                                                                                                   \
	do                                                                                                                                     \
	{                                                                                                                                      \
		if (!(cond))                                                                                                                       \
		{                                                                                                                                  \
			std::printf("FAIL %s:%d: %s  ", __FILE__, __LINE__, #cond);                                                                    \
			std::printf(__VA_ARGS__);                                                                                                      \
			std::printf("\n");                                                                                                             \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

static void put16(std::vector<uint8_t>& b, size_t at, uint16_t v)
{
	b[at] = uint8_t(v), b[at + 1] = uint8_t(v >> 8);
}
static void put32(std::vector<uint8_t>& b, size_t at, uint32_t v)
{
	for (int k = 0; k < 4; ++k)
		b[at + size_t(k)] = uint8_t(v >> (8 * k));
}

//! synthetic XT32 stream: packet k at clock T0 + 400 k us, block azimuth 0.18 deg per block
static std::vector<uint8_t> makePcap(int packets, double T0us, int otherEvery, int brokenAt = -1)
{
	std::vector<uint8_t> f(24, 0);
	put32(f, 0, 0xA1B2C3D4u);
	for (int k = 0; k < packets; ++k)
	{
		if (otherEvery && k % otherEvery == 0)
		{
			// a foreign record (e.g. a GPS packet on another port): skipped
			std::vector<uint8_t> r(16 + 42 + 512, 0x11);
			put32(r, 8, 42 + 512), put32(r, 12, 42 + 512);
			f.insert(f.end(), r.begin(), r.end());
		}
		std::vector<uint8_t> r(16 + 42 + 1080, 0);
		put32(r, 8, 42 + 1080), put32(r, 12, 42 + 1080);
		const size_t p = 16 + 42;
		r[p] = 0xEE, r[p + 1] = 0xFF, r[p + 2] = 6, r[p + 3] = 1, r[p + 6] = 32, r[p + 7] = 8;
		for (int b = 0; b < 8; ++b)
		{
			const uint16_t az = uint16_t(std::lround(std::fmod((k * 8 + b) * 18.0, 36000.0)));
			put16(r, p + 12 + size_t(b) * 130, az);
			for (int c = 0; c < 32; ++c)
				put16(r, p + 12 + size_t(b) * 130 + 2 + size_t(c) * 4, uint16_t(1000 + c)), r[p + 12 + size_t(b) * 130 + 4 + size_t(c) * 4] = 20;
		}
		double T = T0us + 400.0 * k;
		if (k == brokenAt)
			T = 51788.69636e6; // a broken clock (seen in real data)
		long long sec = (long long)(T / 1e6);
		const uint32_t us = uint32_t(std::llround(T - double(sec) * 1e6));
		const size_t t = p + 1052;
		r[t + 10] = 0x37;
		sec %= 86400; // clock of the day
		r[t + 16] = uint8_t(sec / 3600), r[t + 17] = uint8_t((sec / 60) % 60), r[t + 18] = uint8_t(sec % 60);
		put32(r, t + 19, us);
		f.insert(f.end(), r.begin(), r.end());
	}
	return f;
}

static void testRaw()
{
	const fs::path dir = fs::temp_directory_path() / "slam_intnorm_test";
	fs::remove_all(dir);
	fs::create_directories(dir / "proj" / "data" / "lidar_parts");
	const double T0 = 151.0e6; // device clock 00:02:31
	const int P = 5000;
	std::vector<uint8_t> pcap = makePcap(P, T0, 97);
	// whole file and parts split at odd places (inside records)
	{
		std::FILE* fp = std::fopen((dir / "lidar1.ls").string().c_str(), "wb");
		std::fwrite(pcap.data(), 1, pcap.size(), fp);
		std::fclose(fp);
		size_t cut[] = {0, 777777, 2000001, 4111111, pcap.size()};
		for (int k = 0; k < 4; ++k)
		{
			char name[64];
			std::snprintf(name, sizeof(name), "lidar1_part%02d.ls", k + 1);
			fp = std::fopen((dir / "proj" / "data" / "lidar_parts" / name).string().c_str(), "wb");
			std::fwrite(pcap.data() + cut[k], 1, cut[k + 1] - cut[k], fp);
			std::fclose(fp);
		}
	}
	for (int variant = 0; variant < 2; ++variant)
	{
		const std::vector<std::string> files = variant == 0 ? std::vector<std::string>{(dir / "lidar1.ls").string()}
		                                                    : findRawFiles((dir / "proj").string());
		CHECK(variant == 0 || files.size() == 4, "parts found %zu", files.size());
		RawLidar raw;
		std::string err;
		CHECK(loadRaw(files, raw, err), "%s", err.c_str());
		CHECK(raw.packets() == size_t(P), "packets %zu", raw.packets());
		CHECK(raw.skipped == size_t((P + 96) / 97), "skipped %zu", raw.skipped);
		// a return of packet k, block b, channel c fires at T + 56.0 - 50 (8 - b) + 1.512 c (LAS time base)
		int bad = 0;
		size_t hint = 0;
		for (int k = 1; k < P; k += 13)
			for (int b = 0; b < 8; ++b)
				for (int c : {0, 17, 31})
				{
					const double t = T0 + 400.0 * k + kLasOffsetUs - 50.0 * (8 - b) + kChannelUs * c;
					float az = -1;
					const bool ok = raw.azimuthAt(t + 0.01, az, (k % 2) ? &hint : nullptr);
					const float want = float(std::fmod((k * 8 + b) * 18.0, 36000.0) * 0.01);
					if (!ok || std::fabs(az - want) > 1e-3f)
						++bad;
				}
		CHECK(bad == 0, "azimuth lookup: %d wrong (variant %d)", bad, variant);
		float az;
		CHECK(!raw.azimuthAt(T0 - 1e6, az), "before the stream");
		CHECK(!raw.azimuthAt(T0 + 400.0 * P + 1e6, az), "after the stream");
		std::printf("raw %s: %zu packets, %zu foreign records, azimuth lookup ok\n", variant == 0 ? "lidar1.ls" : "4 parts", raw.packets(), raw.skipped);
	}
	// a broken packet inside, and a stream over midnight
	{
		const double Tm = 86400e6 - 0.8e6;
		std::vector<uint8_t> pc = makePcap(P, Tm, 0, 1234);
		std::FILE* fp = std::fopen((dir / "midnight.ls").string().c_str(), "wb");
		std::fwrite(pc.data(), 1, pc.size(), fp);
		std::fclose(fp);
		RawLidar raw;
		std::string err;
		CHECK(loadRaw({(dir / "midnight.ls").string()}, raw, err), "%s", err.c_str());
		CHECK(raw.packets() == size_t(P - 1), "packets %zu (broken one dropped)", raw.packets());
		CHECK(std::fabs(raw.lastTime() - (Tm + 400.0 * (P - 1) + kLasOffsetUs)) < 1.0, "continuous over midnight: %.0f", raw.lastTime());
		int bad = 0;
		for (int k = 2; k < P; k += 7)
		{
			if (k == 1234)
				continue;
			float az = -1;
			const double t = Tm + 400.0 * k + kLasOffsetUs - 50.0 * 3 + 0.5;
			if (!raw.azimuthAt(t, az) || std::fabs(az - float(std::fmod((k * 8 + 5) * 18.0, 36000.0) * 0.01)) > 1e-3f)
				++bad;
		}
		CHECK(bad == 0, "azimuth over midnight / broken packet: %d wrong", bad);
		std::printf("raw over midnight with a broken packet: %zu packets, ok\n", raw.packets());
	}
	fs::remove_all(dir);
}

// ---------------------------------------------------------------------------------------------
// synthetic scene: floor 10 x 10 m and a wall, 3 passes along different lines; intensity =
// reflectivity texture * range curve * incidence curve * housing (azimuth) * lognormal noise

static double fRange(double R)
{
	return R < 1.5 ? 0.45 + 0.55 * (R - 0.5) / 1.0 : 1.0 - 0.01 * (R - 1.5);
}
static double fCos(double c)
{
	return 0.3 + 0.7 * std::pow(c, 0.8);
}
static double fAz(double az)
{
	if (az < 70)
		return std::max(0.05, (az - 40) / 30.0);
	if (az > 290)
		return std::max(0.05, (320 - az) / 30.0);
	return 1.0;
}
static double rho(double x, double y, double z)
{
	return 30.0 * (1.0 + 0.35 * std::sin(1.7 * x) * std::cos(1.3 * y) + 0.2 * std::sin(2.9 * z + 0.5 * x));
}

static void testFit()
{
	std::mt19937 rng(5);
	std::normal_distribution<double> nrm(0.0, 1.0);
	std::uniform_real_distribution<double> uni(0.0, 1.0);
	// trajectory: 3 passes of 12 s, 1 m/s, sensor 1.6 m above the floor, 10 Hz, time in us
	slamkit::Trajectory T;
	struct Pass
	{
		double x0, y0, x1, y1, t0;
	};
	const Pass passes[] = {{-1, 2, 11, 3, 0}, {11, 8, -1, 6, 100e6}, {5, -1, 4, 11, 200e6}};
	for (const Pass& ps : passes)
		for (int k = 0; k <= 120; ++k)
		{
			const double f = k / 120.0;
			T.t.push_back(ps.t0 + k * 1e5);
			T.x.push_back(ps.x0 + f * (ps.x1 - ps.x0));
			T.y.push_back(ps.y0 + f * (ps.y1 - ps.y0));
			T.z.push_back(1.6);
		}
	CHECK(T.prepare(), "trajectory");
	// raw lidar: XT32 head azimuth rotates at 10 Hz (packets every 400 us)
	RawLidar raw;
	const double T0 = -1e6;
	for (double t = T0; t < 330e6; t += 400.0)
	{
		raw.T.push_back(t);
		for (int b = 0; b < 8; ++b)
		{
			const double tb = t + kLasOffsetUs - 50.0 * (8 - b);
			raw.az.push_back(uint16_t(std::fmod((tb - T0) * 360.0 / 1e5 * 100.0, 36000.0)));
		}
	}
	std::vector<float> xyz, I;
	std::vector<double> time;
	auto addPoint = [&](double x, double y, double z, double nx, double ny, double nz) {
		// one observation per pass that sees the point within 8 m
		for (int pi = 0; pi < 3; ++pi)
		{
			if (uni(rng) > 0.6)
				continue;
			// time: a random moment of the pass
			const double tt = passes[pi].t0 + uni(rng) * 12e6;
			double pos[3];
			size_t h = 0;
			if (!T.poseAt(tt, h, pos))
				continue;
			const double dx = x - pos[0], dy = y - pos[1], dz = z - pos[2];
			const double R = std::sqrt(dx * dx + dy * dy + dz * dz);
			if (R > 12 || R < 0.5)
				continue;
			const double c = std::fabs(dx * nx + dy * ny + dz * nz) / R;
			float az = 0;
			raw.azimuthAt(tt, az);
			const double v = rho(x, y, z) * fRange(R) * fCos(c) * fAz(az) * std::exp(0.1 * nrm(rng));
			const double q = std::round(v);
			if (q < 1)
				continue;
			xyz.push_back(float(x + 0.002 * nrm(rng) * nx)), xyz.push_back(float(y + 0.002 * nrm(rng) * ny)), xyz.push_back(float(z + 0.002 * nrm(rng) * nz));
			time.push_back(tt);
			I.push_back(float(q));
		}
	};
	for (double x = 0; x < 10; x += 0.012)
		for (double y = 0; y < 10; y += 0.012)
			addPoint(x + 0.004 * uni(rng), y + 0.004 * uni(rng), 0.0, 0, 0, 1);
	for (double x = 0; x < 10; x += 0.012)
		for (double z = 0; z < 3; z += 0.012)
			addPoint(x + 0.004 * uni(rng), 10.0, z + 0.004 * uni(rng), 0, -1, 0);
	CloudData cd;
	cd.n = I.size();
	cd.xyz = xyz.data();
	cd.intensity = I.data();
	cd.time = [&time](size_t i) { return time[i]; };
	cd.traj = &T;
	Params p;
	p.threads = 2;
	std::vector<CloudData> clouds{cd};
	std::vector<Geometry> geom(1);
	std::string err;
	CHECK(computeGeometry(cd, p, geom[0], err), "%s", err.c_str());
	CHECK(geom[0].planarPoints > cd.n * 9 / 10, "planar %zu of %zu", geom[0].planarPoints, cd.n);
	for (int withRaw = 0; withRaw < 2; ++withRaw)
	{
		p.useAzimuth = withRaw == 1;
		Model m;
		Report rep;
		const bool ok = fit(clouds, geom, withRaw ? &raw : nullptr, p, m, rep, err);
		CHECK(ok, "%s", err.c_str());
		if (!ok)
			continue;
		std::printf("synthetic %s: %zu points, pairs %zu, noise %.3f, before %.3f, after %.3f (%.0f %%)\n", withRaw ? "with raw" : "no raw ", cd.n,
		            rep.pairs, rep.noise, rep.before, rep.after, 100 * rep.explained());
		// incidence: k(0.5)/k(1) and range f(1)/f(3) close to the truth
		auto rel = [](const std::vector<double>& k, const std::vector<double>& c, double a, double b) {
			auto at = [&](double v) {
				size_t j = 0;
				while (j + 2 < k.size() && k[j + 1] < v)
					++j;
				const double w = (v - k[j]) / (k[j + 1] - k[j]);
				return c[j] * (1 - w) + c[j + 1] * w;
			};
			return std::exp(at(a) - at(b));
		};
		const double kc = rel(m.kC, m.cC, 0.5, 1.0), kt = fCos(0.5) / fCos(1.0);
		const double fr = rel(m.kR, m.cR, std::log(1.0), std::log(3.0)), ft = fRange(1.0) / fRange(3.0);
		CHECK(std::fabs(kc / kt - 1) < 0.08, "incidence 0.5: %.3f vs %.3f", kc, kt);
		CHECK(std::fabs(fr / ft - 1) < 0.10, "range 1 m: %.3f vs %.3f", fr, ft);
		if (withRaw)
		{
			CHECK(m.hasAz, "azimuth used");
			const double a55 = rel(m.kA, m.cA, 55, 180);
			CHECK(std::fabs(a55 / fAz(55) - 1) < 0.15, "housing 55 deg: %.3f vs %.3f", a55, fAz(55));
			CHECK(rep.after < 0.6 * rep.before, "after %.3f before %.3f", rep.after, rep.before);
			CHECK(rep.explained() > 0.85, "explained %.2f", rep.explained());
			// apply + scale: the median stays, the spread of the same spot between passes drops
			std::vector<Output> outs(1);
			apply(cd, geom[0], &raw, m, p, outs[0]);
			const double s = finishScale(clouds, outs, m);
			CHECK(outs[0].posed == cd.n, "posed %zu", outs[0].posed);
			CHECK(s > 0.2 && s < 5, "scale %.3f", s);
			CHECK(outs[0].edgeCount > 0, "edge points");
			std::printf("  curves:\n%s", m.describe().c_str());
		}
		else
			CHECK(!m.hasAz, "no azimuth without raw data");
	}
}

int main()
{
	testRaw();
	testFit();
	if (failures)
	{
		std::printf("%d failure(s)\n", failures);
		return 1;
	}
	std::printf("intensity: all tests passed\n");
	return 0;
}
