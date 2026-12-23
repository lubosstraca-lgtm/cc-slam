#pragma once

// CloudCompare
#include <CCGeom.h>
#include <ccColorTypes.h>
#include <ccOverlayDialog.h>

#include "RunIndex.h"
#include "ScreenPick.h"
#include "SlamClip.h"

#include <memory>

// Qt
#include <QString>

// std
#include <map>
#include <set>
#include <unordered_map>
#include <vector>

class ccMainAppInterface;
namespace treeseg
{
struct Params;
}
class ccPointCloud;
class ccPolyline;
class ccHObject;
class QCheckBox;
class QKeyEvent;
class QComboBox;
class QDoubleSpinBox;
class TreeLabelsDrawable;
class QLabel;
class QPushButton;
class QSpinBox;
class QToolButton;
class QScrollArea;
namespace slamkit
{
namespace win
{
class InfoBox;
class SettingsDialog;
} // namespace win
} // namespace slamkit
namespace CCCoreLib
{
class ScalarField;
}

//! Interactive tree editor (overlay tool in the 3D view)
/** - pick a tree by clicking, previous / next, zoom
	- view: everything / trees only / active tree / active tree + neighbours
	- polygon (like the Trim / Segment tool): points inside or outside go to the active tree, a new tree or are unassigned
	- merge by clicking on another tree
	- automatic split, renumbering, undo
**/
class TreeEditTool : public ccOverlayDialog
{
	Q_OBJECT

public:
	TreeEditTool(ccMainAppInterface* app, QWidget* parent);
	~TreeEditTool() override;

	//! sets the edited cloud (must have a TreeID scalar field)
	bool setCloud(ccPointCloud* pc);

	bool linkWith(ccGLWindowInterface* win) override;
	bool start() override;
	void stop(bool accepted) override;

protected:
	bool eventFilter(QObject* obj, QEvent* e) override;

private:
	enum Mode
	{
		MODE_PICK,
		MODE_MERGE,
		MODE_POLYGON
	};
	enum View
	{
		VIEW_ALL = 0,
		VIEW_TREES = 1,
		VIEW_ACTIVE = 2,
		VIEW_NEIGHBOURS = 3,
		VIEW_SURROUNDING = 4 // active tree + all points around it (unassigned too), without terrain
	};
	struct TreeStat
	{
		std::vector<unsigned> idx;
		double minX = 1e300, minY = 1e300, minZ = 1e300, maxX = -1e300, maxY = -1e300, maxZ = -1e300;
		double topX = 0, topY = 0; // position of the highest point
	};
	struct Change
	{
		QString what;
		std::vector<unsigned> idx;
		std::vector<float> oldId, oldCls;
		int oldActive = 0;
		std::set<int> oldReviewed;
		std::map<int, int> remap; // renumbering (old -> new id)
	};
	//! stem / parameters of a tree from the last analysis (cloud coordinates)
	struct Geom
	{
		double height = 0, dbh = 0;
		CCVector3d dbhC;
		std::vector<CCVector3d> axis;
	};

	// mouse / picking
	void onItemPicked(ccHObject* entity, unsigned subEntityID, int x, int y, const CCVector3& P, const CCVector3d& uvw);
	//! a click: depth buffer + run index -> onItemPicked (no slow point picking of CloudCompare)
	void onFastClick(int x, int y);
	void onLeftClick(int x, int y);
	void onRightClick(int x, int y);
	void onMouseMoved(int x, int y, Qt::MouseButtons buttons);
	bool editorKey(const QKeyEvent* k) const;
	void handleKey(const QKeyEvent* k);

	void setMode(Mode m);
	void openSettings();
	void fitPanel();
	void clearPolygon();
	bool polygonReady() const;

	// edits
	void assignPolygon(int target); // target: >0 tree id, 0 unassigned, -1 new tree
	void setOutside(bool outside);
	void mergeInto(int otherId);
	void autoSplit();
	void deleteActiveTree();
	void renumber();
	void undo();
	void beginChange(Change& c, const QString& what);
	void record(Change& c, unsigned i);
	void commit(Change& c, bool markDirty = true);
	void forgetTree(int id);

	// stems & parameters
	bool recomputeTrees(std::set<int> ids, bool redetect, const treeseg::Params* params = nullptr);
	void recompute();
	void resegment();
	//! position of the trunk base (stem axis, stem points or the lowest metre of the tree)
	bool trunkXY(int id, double& x, double& y) const;
	static constexpr double kTrunkGroundR = 1.5; // [m] terrain this close to the trunk can be given to the tree
	std::vector<char> polygonSelection(bool outside, bool heightFilter) const;
	void updatePreview();

	// reviewed trees (stored in the cloud's metadata)
	void toggleReviewed();
	void loadReviewed();
	void saveReviewed();

	// reference data: on Hotovo the cleaned cloud (TreeID / TreeClass) + a JSON with the reviewed trees
	// are saved to the reference folder (later: evaluation of V1 / V2, training of the point classifier)
	static QString referenceDir();
	void chooseReferenceDir();
	bool saveReference(size_t edits, size_t trees);

	// state & display
	int idAt(unsigned i) const;
	int clsAt(unsigned i) const;
	void rebuildStats();
	void setActive(int id, bool zoom);
	void stepActive(int delta);
	void zoomToActive();
	void updateColors();
	void updateVisibility();
	void updateInfo(const QString& msg = QString());
	void refresh();
	ccColor::Rgba treeColor(int id) const;
	std::set<int> visibleTrees() const;
	void updateLabels();

	// quality control
	bool computeQC();
	void nextSuspicious();
	static QString qcText(uint32_t flags);

	ccMainAppInterface* m_app;
	ccPointCloud* m_cloud = nullptr;
	slamkit::ClickDetector* m_clicker = nullptr;
	std::unique_ptr<slamkit::RunIndex> m_runIdx; //!< runs of the cloud per 6 m tile (built at the first click)
	size_t m_runIdxSize = 0;
	slamclip::Panel* m_clipPanel = nullptr; //!< permanent height clip (slamkit/cc/SlamClip.h)
	int m_clipPick = 0;
	CCCoreLib::ScalarField* m_sfId = nullptr;
	CCCoreLib::ScalarField* m_sfCls = nullptr;

	// original display
	bool m_hadColors = false;
	bool m_wasEnabled = true; // the cloud may be hidden (separate tree clouds shown instead)
	std::vector<ccColor::Rgba> m_colorBackup;

	std::map<int, TreeStat> m_trees;
	int m_active = 0;
	Mode m_mode = MODE_PICK;
	std::vector<Change> m_undo;

	// polygon
	ccPointCloud* m_polyVertices = nullptr;
	ccPolyline* m_poly = nullptr;
	bool m_polyRunning = false;

	// quality control
	std::map<int, uint32_t> m_qc;
	bool m_qcValid = false;
	int m_lastQcTree = 0;
	std::vector<float> m_hag; // height above ground per point (polygon height filter)
	std::map<int, Geom> m_geom;
	std::set<int> m_dirty;    // trees changed since their last analysis
	std::set<int> m_reviewed; // trees marked as checked by the user
	std::set<int> m_reviewedAtStart; // to see whether anything changed in this session
	bool m_outside = false;   // polygon acts on the points outside
	std::set<QWidget*> m_topLevel; // windows filtered by ccOverlayDialog
	std::vector<std::pair<ccHObject*, bool>> m_locks; // objects locked while editing (and their previous state)

	// preview of the stem axis and the DBH circle of the active tree
	ccPolyline* m_axisLine = nullptr;
	ccPolyline* m_dbhCircle = nullptr;

	TreeLabelsDrawable* m_labels = nullptr;

	// UI
	QLabel* m_info;
	QLabel* m_qcInfo;
	QPushButton* m_btnNextQc;
	QPushButton* m_btnRecalc; //!< shown when trees were changed
	QCheckBox* m_showNumbers;
	QCheckBox* m_showStem;
	QToolButton* m_btnInside;
	QToolButton* m_btnOutside;
	QPushButton* m_btnReviewed;
	QCheckBox* m_hLimit;
	QDoubleSpinBox* m_hFrom;
	QDoubleSpinBox* m_hTo;
	slamkit::win::InfoBox* m_status;
	slamkit::win::SettingsDialog* m_settings = nullptr;
	QWidget* m_content = nullptr;
	QScrollArea* m_scroll = nullptr;
	QWidget* m_polyBox = nullptr; //!< shown while a polygon is drawn
	QComboBox* m_view;
	QDoubleSpinBox* m_surround;
	QToolButton* m_btnPick;
	QToolButton* m_btnMerge;
	QToolButton* m_btnPoly;
	QPushButton* m_btnToActive;
	QPushButton* m_btnToNew;
	QPushButton* m_btnToUncl;
	QPushButton* m_btnUndo;
	QCheckBox* m_saveRef;
	QSpinBox* m_splitParts;
};
