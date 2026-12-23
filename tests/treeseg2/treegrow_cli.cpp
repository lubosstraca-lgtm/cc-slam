// treegrow_cli in.f32 out_prefix [key=value]: terrain + TreeGrow; writes _id/_cls/_hag.bin and _trees.csv (as treeseg_cli)
#include "TreeTerrain.h"
#include "TreeGrow.h"
#include <chrono>
#include <fstream>
#include <iostream>
int main(int argc, char** argv)
{
	if (argc < 3) return 1;
	std::ifstream f(argv[1], std::ios::binary); uint64_t n = 0; double o[3];
	f.read(reinterpret_cast<char*>(&n), 8); f.read(reinterpret_cast<char*>(o), 24);
	std::vector<float> x(n * 3); f.read(reinterpret_cast<char*>(x.data()), std::streamsize(n * 12));
	treegrow::Params p;
	for (int i = 3; i < argc; ++i)
	{
		const std::string a = argv[i]; const auto e = a.find('='); const std::string k = a.substr(0, e); const double v = std::stod(a.substr(e + 1));
		if (k == "voxel") p.voxel = v; else if (k == "minHeight") p.minHeight = v; else if (k == "stemSpread") p.stemSpread = v; else if (k == "topProminence") p.topProminence = v; else return 1;
	}
	const std::string pre = argv[2];
	const auto t0 = std::chrono::steady_clock::now();
	std::vector<uint8_t> g; std::vector<float> h;
	{
		// the terrain does not depend on the tree parameters: cached between runs
		std::ifstream c(std::string(argv[1]) + ".gnd", std::ios::binary);
		g.resize(n); h.resize(n);
		if (c) { c.read(reinterpret_cast<char*>(g.data()), std::streamsize(n)); c.read(reinterpret_cast<char*>(h.data()), std::streamsize(n * 4)); }
		else
		{
			treeterrain::Params gp; gp.useNormals = false;
			auto G = treeterrain::classify(x.data(), n, {}, gp);
			if (!G.ok) { std::cerr << G.error << "\n"; return 1; }
			g = G.ground; h = G.hag;
			std::ofstream w(std::string(argv[1]) + ".gnd", std::ios::binary);
			w.write(reinterpret_cast<const char*>(g.data()), std::streamsize(n)); w.write(reinterpret_cast<const char*>(h.data()), std::streamsize(n * 4));
		}
	}
	auto r = treegrow::segment(x.data(), n, h.data(), g.data(), p);
	if (!r.ok) { std::cerr << r.error << "\n"; return 1; }
	std::cout << r.log << "time " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s\n";
	std::vector<uint8_t> c(n);
	for (size_t i = 0; i < n; ++i) c[i] = g[i] ? 1 : r.structure[i] ? 2 : r.treeId[i] ? 4 : 0;
	std::ofstream(pre + "_id.bin", std::ios::binary).write(reinterpret_cast<const char*>(r.treeId.data()), std::streamsize(n * 4));
	std::ofstream(pre + "_cls.bin", std::ios::binary).write(reinterpret_cast<const char*>(c.data()), std::streamsize(n));
	std::ofstream(pre + "_hag.bin", std::ios::binary).write(reinterpret_cast<const char*>(h.data()), std::streamsize(n * 4));
	std::ofstream t(pre + "_trees.csv"); t.precision(12);
	t << "ID;X;Y;Height_m;kind;uncertain;note\n";
	for (auto& q : r.trees) t << q.id << ';' << q.x + o[0] << ';' << q.y + o[1] << ';' << q.height << ';' << int(q.kind) << ';' << q.uncertain << ';' << q.note << "\n";
}
