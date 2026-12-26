#pragma once
// Permanent height clip ("orez"): clipping planes z >= bottom and z <= top on every cloud and mesh
// of the DB. Unlike the CloudCompare clipping box it stays on while the SLAM tools are used, so a
// roof or a ceiling can be cut away and the rooms below clicked. The tools pick through the depth
// buffer while it is on (CloudCompare's own point picking ignores clipping planes).

//
// Next to it the clips by an outline ("orez útvarom", window in ShapeClip.h): boundary = only the inside
// stays, mask = the inside is hidden. They need no plane limit: the hidden points get the bit kHiddenBit in
// the visibility table of the cloud, which CloudCompare honours when it draws and picks. Tools that fill
// the table themselves call applyTo() afterwards; their own values (POINT_HIDDEN) stay.

#include "ClipRegion.h"

#include <QIcon>
#include <QString>

#include <vector>

class ccMainAppInterface;
class ccHObject;
class ccPointCloud;

namespace slamclip
{
struct State
{
	bool on = false;
	bool useBottom = true, useTop = true;
	double bottom = 0, top = 0; //!< global heights
	double storey = 2.4;        //!< height of a storey for "storey from click"
	bool initialised = false;
};
State& state();
bool active();
//! (re)applies the clip to every cloud / mesh of the DB (or removes it when off)
void apply(ccMainAppInterface* app);
//! the clip planes of one entity (clouds and meshes only)
void applyTo(ccHObject* obj);
//! a global height passes the clip
bool passes(double globalZ);
//! change counter of the shared state (the toolbar resyncs when another DLL moved it)
int revision();
//! sets the clip from a click: mode 1 top, 2 bottom, 3 storey (bottom 0.2 m under the click)
void setFromClick(int mode, double globalZ);
//! moves the clip a storey up (+1) or down (-1)
void shiftStorey(int dir);

// ---- clips by an outline
struct ShapeClip
{
	int id = 0;
	QString name;
	bool on = true;
	bool mask = false;          //!< false: boundary (keeps the inside), true: mask (hides the inside)
	slamkit::ClipRegion region; //!< in global coordinates
};
struct Shapes
{
	bool on = true; //!< false: the whole cloud is shown for a while, the list stays as it is
	int nextId = 1;
	std::vector<ShapeClip> clips;
	bool any(bool mask) const
	{
		for (const ShapeClip& c : clips)
			if (on && c.on && c.mask == mask)
				return true;
		return false;
	}
};
constexpr unsigned char kHiddenBit = 0x40;
//! the list shared by all plugin DLLs; after a change call setShapes
Shapes shapes();
void setShapes(ccMainAppInterface* app, const Shapes& s);
bool shapesActive();
int shapesRevision();
//! the point is hidden by an outline (the height is tested by passes())
bool hiddenByShape(const ccPointCloud* cloud, unsigned index);
//! the points of a line or of a label: results stay whole, only clouds and meshes are clipped
bool verticesOfLine(ccPointCloud* cloud);

//! a click for the clip requested from the toolbar (any SLAM tool takes it): 0 none, else mode.
//! kDrawing: an outline is being drawn, clicks do not belong to the tools
constexpr int kDrawing = 99;
int pendingPick();
void setPendingPick(int mode);
//! the "Orez výšky" toolbar of the main window (created once, shared by all SLAM plugins); call
//! from getActions (before CloudCompare restores the window layout)
void installToolBar(ccMainAppInterface* app, const QIcon& icon);
} // namespace slamclip
