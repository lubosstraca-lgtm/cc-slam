// synthetic test of joinEdges + DXF writer
#include "EdgeCore.h"
#include "EdgeDxf.h"
#include <cstdio>
#include <iostream>
int main()
{
	using V = edgecore::Vertex;
	// square room 4 x 3 m, edges stop short / overshoot at the corners, one wall split by a door
	std::vector<std::vector<V>> L = {
	    {V{0.1, 0, 0}, V{3.8, 0, 0}},          // south: short at both ends
	    {V{4.0, 0.2, 0}, V{4.0, 3.15, 0.01}},  // east: short / overshoot
	    {V{4.1, 3.0, 0}, V{2.5, 3.0, 0}},      // north part 1 (overshoot east)
	    {V{1.6, 3.0, 0}, V{0.05, 3.0, 0}},     // north part 2 (door 1.6..2.5 stays open)
	    {V{0, 2.9, 0}, V{0, 0.3, 0}},          // west
	};
	edgecore::JoinParams jp;
	auto R = edgecore::joinEdges(L, jp);
	std::cout << "corners " << R.corners << ", lines " << R.lines.size() << "\n";
	for (size_t i = 0; i < R.lines.size(); ++i)
	{
		std::cout << (R.closed[i] ? " closed" : " open") << ":";
		for (auto& v : R.lines[i])
			printf(" (%.3f,%.3f,%.3f)", v[0], v[1], v[2]);
		std::cout << "\n";
	}
	// closed square -> one loop
	std::vector<std::vector<V>> S = {{V{0.05, 0, 0}, V{1.95, 0, 0}}, {V{2, 0.05, 0}, V{2, 1.95, 0}}, {V{1.95, 2, 0}, V{0.05, 2, 0}}, {V{0, 1.95, 0}, V{0, 0.05, 0}}};
	auto R2 = edgecore::joinEdges(S, jp);
	std::cout << "square: corners " << R2.corners << ", lines " << R2.lines.size() << ", closed " << R2.closed[0] << ", vertices " << R2.lines[0].size() << "\n";
	std::vector<edgedxf::Polyline> pl;
	for (size_t i = 0; i < R.lines.size(); ++i)
	{
		edgedxf::Polyline p;
		p.layer = "HRANY";
		p.closed = R.closed[i];
		for (auto& v : R.lines[i])
			p.pts.push_back({v[0] - 261300.0, v[1] - 1208700.0, v[2] + 271.3});
		pl.push_back(p);
	}
	std::string err;
	edgedxf::Options o;
	bool ok = edgedxf::write("/tmp/test3d.dxf", pl, {{"HRANY", 1}}, o, err);
	o.flat = true;
	ok &= edgedxf::write("/tmp/test2d.dxf", pl, {{"HRANY", 1}}, o, err);
	std::cout << "dxf " << ok << " " << err << "\n";
}
