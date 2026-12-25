#pragma once
// Overhead wires V2, the second way of following them: the prediction comes from the last metres of the
// wire (a straight line in plan, a parabola in height), not from the last step, so a crossing or a wire
// running beside does not pull it away; at a support's kink the memory starts again. Used for a click
// (WireTpl::memory) and for all the wires of a cloud at once.

#include "Progress.h"
#include "TraceV2.h"

#include <cstddef>
#include <string>
#include <vector>

namespace v2
{

//! follows a wire from the end of `st` (at least one station; `dir` = the direction of travel, used until
//! the stations give one). The stations are appended in the travel order (`bridged` = a gap before the
//! station). Returns why it stopped: "end", "fork" (two ways on at a kink, neither clearly better),
//! "steps" (wp.maxStations), "max length"
std::string followWire(const PointSource& src, const WireTpl& T, std::vector<Station>& st, const Vertex& dir, const WireParams& wp);
//! the same wire in the other travel order (`bridged` always means a gap before the station)
void reverseStations(std::vector<Station>& st);

struct NetParams
{
	double minHeight = 3.5;   //!< (m) above the ground: lower points are left out
	double minLength = 10.0;  //!< (m) shorter pieces are left out (hanging on other wires with both ends: 80 % of it)
	double maxGap = 15.0;     //!< (m) unseen stretch crossed
	double maxTurnDeg = 25.0; //!< sharper kink at a support = the wire ends there
	int threads = 0;          //!< 0 = all cores
};

enum class NetKind
{
	CONTACT = 0, //!< a contact wire: droppers up to its messenger
	MESSENGER,   //!< the messenger over a contact wire
	STITCH,      //!< a short auxiliary wire hanging on another one at a support
	CONDUCTOR    //!< any other wire
};

struct NetWire
{
	std::vector<Station> st;
	NetKind kind = NetKind::CONDUCTOR;
	int partner = -1;             //!< contact: its (main) messenger; messenger, stitch: the wire it belongs to
	double length = 0;            //!< (m)
	std::vector<Dropper> droppers; //!< contact: up to its messenger
	bool joinA = false, joinB = false; //!< the first / last station lies on another wire
};

struct WireNet
{
	std::vector<NetWire> wires;
	size_t points = 0;     //!< points above the ground (2 cm voxels)
	size_t seeds = 0;      //!< places looking like a wire
};

//! every wire of a cloud (n x 3 floats). Throws slamkit::Cancelled.
WireNet findWires(const float* xyz, size_t n, const NetParams& p, const slamkit::Progress& progress = {});

//! what the wires are: a messenger runs 0.3 - 2.5 m above its contact wire and is joined to it by droppers
//! (points from `src`); a short piece hanging on other wires with both ends is a stitch wire
void classifyWires(const PointSource& src, std::vector<NetWire>& wires, const slamkit::Progress& progress = {});

} // namespace v2
