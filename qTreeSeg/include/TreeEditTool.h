#pragma once

// CloudCompare
#include <CCGeom.h>
#include <ccColorTypes.h>
#include <ccOverlayDialog.h>

// Qt
#include <QString>

// std
#include <map>
#include <set>
#include <unordered_map>
#include <vector>

class ccMainAppInterface;
class ccPointCloud;
class ccPolyline;
class ccHObject;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class TreeLabelsDrawable;
class QLabel;
class QPushButton;
class QSpinBox;
class QToolButton;
namespace CCCoreLib
{
class ScalarField;
}

//! Interactive tree editor (overlay tool in the 3D view)
/** - pick a tree by clicking, previous / next, zoom
	- view: everything / trees only / active tree / active tree + neighbours
	- polygon (like the Segment tool): points inside go to the active tree, a new tree or understory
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
	};

	// mouse / picking
	void onItemPicked(ccHObject* entity, unsigned subEntityID, int x, int y, const CCVector3& P, const CCVector3d& uvw);
	void onLeftClick(int x, int y);
	void onRightClick(int x, int y);
	void onMouseMoved(int x, int y, Qt::MouseButtons buttons);
	void onShortcut(int key);

	void setMode(Mode m);
	void clearPolygon();
	bool polygonReady() const;

	// edits
	void assignPolygon(int target); // target: >0 tree id, 0 understory, -1 new tree
	void mergeInto(int otherId);
	void autoSplit();
	void deleteActiveTree();
	void renumber();
	void undo();
	void beginChange(Change& c, const QString& what);
	void record(Change& c, unsigned i);
	void commit(Change& c);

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

	TreeLabelsDrawable* m_labels = nullptr;

	// UI
	QLabel* m_info;
	QLabel* m_qcInfo;
	QPushButton* m_btnNextQc;
	QCheckBox* m_showNumbers;
	QCheckBox* m_hLimit;
	QDoubleSpinBox* m_hFrom;
	QDoubleSpinBox* m_hTo;
	QLabel* m_status;
	QComboBox* m_view;
	QDoubleSpinBox* m_surround;
	QToolButton* m_btnPick;
	QToolButton* m_btnMerge;
	QToolButton* m_btnPoly;
	QPushButton* m_btnToActive;
	QPushButton* m_btnToNew;
	QPushButton* m_btnToUnder;
	QPushButton* m_btnUndo;
	QSpinBox* m_splitParts;
};
