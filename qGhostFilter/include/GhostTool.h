#pragma once

#include "GhostCore.h"
#include "RunIndex.h"
#include "ScreenPick.h"
#include "SlamClip.h"

// CloudCompare
#include <CCGeom.h>
#include <ccOverlayDialog.h>

// std
#include <memory>
#include <set>
#include <utility>
#include <vector>

namespace slamkit
{
namespace win
{
class InfoBox;
class Section;
class SettingsDialog;
} // namespace win
} // namespace slamkit
class ccMainAppInterface;
class QButtonGroup;
class QScrollArea;
class ccPointCloud;
class ccPolyline;
class ccHObject;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QSpinBox;

//! Interactive ghost filter in the 3D view:
//!  1. a section: a line drawn in plan view (2 clicks, no point picking), or picked points
//!  2. the ray-crossing map of that plane: outline one or more mirrors (or let it suggest them)
//!  3. points whose scanner ray passed through an outline get the mirror's id in the "Ghost" field
//!     (optionally also a LAS class), they can be hidden, split off, or the last mirror undone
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

protected:
	//! keyboard while the tool runs (installed application-wide): H, Ctrl+Z, Esc, Backspace;
	//! Delete and Backspace never reach CloudCompare's "Delete" action meanwhile
	bool eventFilter(QObject* obj, QEvent* e) override;

private:
	enum PlaneType
	{
		P_LINE = 0,   //!< vertical plane from a line drawn in plan view (screen clicks)
		P_VERTICAL,   //!< vertical plane through 2 picked points
		P_HORIZONTAL, //!< horizontal plane through 1 picked point
		P_GENERAL,    //!< plane through 3 picked points
		P_GHOSTS,     //!< picked ghost points: rays shown, the mirror plane estimated
		P_NONE        //!< no plane (reflections under the terrain)
	};
	//! the buttons at the top of the window
	enum Mode
	{
		M_MIRROR = 0,
		M_WATER,
		M_BELOW
	};
	int planeType() const;
	void setPlaneType(int type);
	void openSettings();
	void fitPanel();
	struct Mirror
	{
		int id = 0;
		size_t count = 0;
	};

	//! a single click in the 3D view (slamkit::ClickDetector): plan line, depth-buffer pick or ghost point
	void onClick(int x, int y);
	bool screenToGround(int x, int y, CCVector3d& P, bool& fromAbove) const;
	void addClick(const CCVector3d& P);
	int clicksNeeded() const;
	void resetClicks();
	void removeLastClick();
	void applyInteraction();
	void updateInfo();
	void showMarks();
	void fillTrajectories();
	bool ensureTrajectory(QString& error);
	bool makeInput(ghost::Input& in, QString& error);
	void runPlane();
	void openMap(ghost::Input& in, const ghost::Plane& plane, const ghost::MapParams& mp, const std::vector<std::array<double, 2>>& marks,
	             const QString& planeText);
	void estimateFromGhosts();
	void showRay(uint32_t index);
	void clearRays();
	void showPlaneShape(const ghost::Plane& plane, double u0, double u1, double v0, double v1);
	void refreshMirrorList();
	void deleteMirrors(const std::set<int>& ids);
	void zoomToMirror(int id);
	std::vector<ccPolyline*> outlinesOfCloud() const;
	long long showPreview(const ghost::Plane& plane, const std::vector<ghost::Region>& regions, const ghost::FilterParams& fp);
	void clearPreview();
	void applyGhosts(const ghost::Plane& plane, const std::vector<ghost::Region>& regions, const ghost::FilterParams& fp,
	                 const ghost::FilterResult& res);
	ccPolyline* makeOutline(const ghost::Plane& plane, const ghost::Region& region, const ghost::FilterParams& fp, int id, size_t count);
	void undoLast();
	//! reflections under the terrain (wet road, puddle, glass): points deeper than a limit under the
	//! ground (HeightAboveGround from the terrain plugin), optionally only the dark ones; no
	//! trajectory needed (idea: Patchwork++ reflected-noise removal)
	void belowGround();
	void splitClouds();
	void applySavedOutlines();
	void updateVisibility();
	ccHObject* resultGroup();
	int nextMirrorId() const;
	void loadSettings();
	void saveSettings() const;

	ccMainAppInterface* m_app;
	ccPointCloud* m_cloud = nullptr;
	std::vector<CCVector3d> m_clicks; //!< local coordinates of the cloud
	ccPointCloud* m_marks = nullptr;  //!< clicked points shown in the view
	ccPointCloud* m_preview = nullptr; //!< preview of the ghosts (red)
	std::vector<uint32_t> m_clickIdx;  //!< point index of each click (picking modes), or UINT32_MAX
	std::vector<ccPolyline*> m_rays;   //!< scanner -> clicked ghost (window's own DB)
	ccPointCloud* m_rayScanners = nullptr;
	ccPolyline* m_planeShape = nullptr; //!< estimated mirror plane (window's own DB)
	double m_zRef = 0;                //!< height of the plan-view clicks

	// screen click (press + release without dragging)
	slamkit::ClickDetector* m_clicker = nullptr;
	QComboBox* m_profile = nullptr; //!< job profile (slamkit/cc/JobProfile.h)
	void applyProfile(int profile);
	slamclip::Panel* m_clipPanel = nullptr; //!< permanent height clip (slamkit/cc/SlamClip.h)
	int m_clipPick = 0;                     //!< the next click sets the clip (mode of the panel)
	//! runs of the cloud per 6 m tile: the clicked ghost point is found without CloudCompare's slow
	//! point picking (built at the first ghost click)
	std::unique_ptr<slamkit::RunIndex> m_runIdx;

	// trajectory in the local frame of the cloud (cached)
	ghost::Trajectory m_traj;
	unsigned m_trajID = 0;
	unsigned m_trajSize = 0;
	QString m_cloudTimeField;

	std::vector<Mirror> m_mirrors; //!< created in this session (for Ctrl+Z)
	unsigned m_groupID = 0;
	bool m_mapOpen = false;
	bool m_keyFilter = false;

	// UI
	QWidget* m_content = nullptr;
	QScrollArea* m_scroll = nullptr;
	slamkit::win::SettingsDialog* m_settings = nullptr;
	slamkit::win::Section* m_listSec = nullptr;
	QButtonGroup* m_modes = nullptr;
	QLabel* m_planeLabel = nullptr;
	QLabel* m_trajLabel = nullptr;
	QPushButton* m_btnDrop = nullptr;
	QLabel* m_title = nullptr;
	QComboBox* m_trajCombo = nullptr;
	QComboBox* m_planeType = nullptr;
	QCheckBox* m_snap = nullptr;
	QDoubleSpinBox* m_window = nullptr;
	QPushButton* m_btnTop = nullptr;
	slamkit::win::InfoBox* m_info = nullptr;
	QCheckBox* m_hide = nullptr;
	QCheckBox* m_classify = nullptr;
	QSpinBox* m_class = nullptr;
	QPushButton* m_btnUndo = nullptr;
	QPushButton* m_btnSplit = nullptr;
	QPushButton* m_btnBelow = nullptr;
	QPushButton* m_btnApplySaved = nullptr;
	QPushButton* m_btnEstimate = nullptr;
	QPushButton* m_btnClearRays = nullptr;
	QListWidget* m_mirrorList = nullptr;
	QPushButton* m_btnDelete = nullptr;
	QPushButton* m_btnZoom = nullptr;
};
