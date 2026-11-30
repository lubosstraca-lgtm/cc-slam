#pragma once
// Permanent height clip ("orez"): clipping planes z >= bottom and z <= top on every cloud and mesh
// of the DB. Unlike the CloudCompare clipping box it stays on while the SLAM tools are used, so a
// roof or a ceiling can be cut away and the rooms below clicked. The tools pick through the depth
// buffer while it is on (CloudCompare's own point picking ignores clipping planes).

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
};
} // namespace slamclip
