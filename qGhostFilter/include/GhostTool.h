#pragma once

#include "GhostCore.h"

// CloudCompare
#include <CCGeom.h>
#include <ccOverlayDialog.h>

// std
#include <vector>

class ccMainAppInterface;
class ccPointCloud;
class ccHObject;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;

//! Interactive ghost filter in the 3D view:
//!  1. click 2 points on the wall with the mirror (or 1 point on a water surface / 3 points of any plane)
//!  2. the ray-crossing map of that plane opens: draw (or auto-detect) the mirror outline
//!  3. points whose scanner ray passed through the outline get the mirror's id in the "Ghost" field
class GhostTool : public ccOverlayDialog
{
	Q_OBJECT

public:
	GhostTool(ccMainAppInterface* app, QWidget* parent);
	~GhostTool() override;

	void setCloud(ccPointCloud* pc);

	bool linkWith(ccGLWindowInterface* win) override;
	bool start() override;
	void stop(bool accepted) override;

private:
	enum PlaneType
	{
		P_VERTICAL = 0,
		P_HORIZONTAL,
		P_GENERAL
	};
	struct Mirror
	{
		int id = 0;
		unsigned polylineID = 0;
		size_t count = 0;
	};

	void onItemPicked(ccHObject* entity, unsigned subEntityID, int x, int y, const CCVector3& P, const CCVector3d& uvw);
	void onShortcut(int key);
	int clicksNeeded() const;
	void resetClicks();
	void updateInfo();
	void showMarks();
	void fillTrajectories();
	bool ensureTrajectory(QString& error);
	void runPlane();
	void applyGhosts(const ghost::Plane& plane, const ghost::Polygon& poly, const ghost::FilterParams& fp, const ghost::FilterResult& res);
	void undoLast();
	void splitClouds();
	ccHObject* resultGroup();
	int nextMirrorId() const;
	void loadSettings();
	void saveSettings() const;
	QString tag() const;

	ccMainAppInterface* m_app;
	ccPointCloud* m_cloud = nullptr;
	std::vector<CCVector3d> m_clicks; //!< local coordinates of the cloud
	ccPointCloud* m_marks = nullptr;  //!< clicked points shown in the view

	// trajectory in the local frame of the cloud (cached)
	ghost::Trajectory m_traj;
	unsigned m_trajID = 0;
	unsigned m_trajSize = 0;
	QString m_cloudTimeField;

	std::vector<Mirror> m_mirrors; //!< created in this session (for undo)
	unsigned m_groupID = 0;

	// UI
	QLabel* m_title = nullptr;
	QComboBox* m_trajCombo = nullptr;
	QComboBox* m_planeType = nullptr;
	QDoubleSpinBox* m_window = nullptr;
	QLabel* m_info = nullptr;
	QLabel* m_status = nullptr;
	QPushButton* m_btnUndo = nullptr;
	QPushButton* m_btnSplit = nullptr;
};
