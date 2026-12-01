#pragma once
// Permanent height clip ("orez"): clipping planes z >= bottom and z <= top on every cloud and mesh
// of the DB. Unlike the CloudCompare clipping box it stays on while the SLAM tools are used, so a
// roof or a ceiling can be cut away and the rooms below clicked. The tools pick through the depth
// buffer while it is on (CloudCompare's own point picking ignores clipping planes).

#include <QIcon>
#include <QWidget>

#include <functional>

class ccMainAppInterface;
class ccHObject;
class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;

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
//! change counter of the shared state (a panel / toolbar of another DLL resyncs when it moves)
int revision();
//! sets the clip from a click: mode 1 top, 2 bottom, 3 storey (bottom 0.2 m under the click)
void setFromClick(int mode, double globalZ);
//! moves the clip a storey up (+1) or down (-1)
void shiftStorey(int dir);
//! a click for the clip requested from the toolbar (any SLAM tool takes it): 0 none, else mode
int pendingPick();
void setPendingPick(int mode);
//! the "Orez výšky" toolbar of the main window (created once, shared by all SLAM plugins); call
//! from getActions (before CloudCompare restores the window layout)
void installToolBar(ccMainAppInterface* app, const QIcon& icon);

//! controls of the clip; `pickRequest(mode)` (1 top, 2 bottom, 3 storey) asks the owner to take the
//! next click for it (empty = no click buttons)
class Panel : public QWidget
{
public:
	Panel(ccMainAppInterface* app, std::function<void(int)> pickRequest, QWidget* parent = nullptr);
	void syncFromState();
	//! a click of the owner for a pending pick request (global height)
	void takeClick(int mode, double globalZ);

private:
	void changed();
	ccMainAppInterface* m_app;
	QCheckBox* m_on = nullptr;
	QCheckBox* m_useBottom = nullptr;
	QCheckBox* m_useTop = nullptr;
	QDoubleSpinBox* m_bottom = nullptr;
	QDoubleSpinBox* m_top = nullptr;
	QDoubleSpinBox* m_storey = nullptr;
	QLabel* m_info = nullptr;
	bool m_sync = false;
	int m_rev = -1;
};
} // namespace slamclip
