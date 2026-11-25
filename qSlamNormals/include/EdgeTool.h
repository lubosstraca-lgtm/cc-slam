#pragma once

#include "EdgeCore.h"

// CloudCompare
#include <CCGeom.h>
#include <ccOverlayDialog.h>

// std
#include <array>
#include <memory>
#include <vector>

class ccMainAppInterface;
class ccPointCloud;
class ccPolyline;
class ccHObject;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QRadioButton;
class QTimer;
class QWidget;

//! Interactive tool in the 3D view:
//!  - edge: click a point of one plane, then of another -> their intersection (straight or traced)
//!  - shape: click floor / ceiling + side planes of one or more objects -> closed outlines / prisms
//! Planar surfaces are segmented once when the tool starts, so a click only looks its surface up.
class EdgeTool : public ccOverlayDialog
{
	Q_OBJECT

public:
	EdgeTool(ccMainAppInterface* app, QWidget* parent);
	~EdgeTool() override;

	//! cloud to work on + its working index (built by the caller)
	void setCloud(ccPointCloud* pc, std::shared_ptr<edgecore::Index> index);

	bool linkWith(ccGLWindowInterface* win) override;
	bool start() override;
	void stop(bool accepted) override;

private:
	struct ShapePlane
	{
		edgecore::Plane plane;
		int group = 0; //!< manual object number (sides only)
	};

	// picking
	void onItemPicked(ccHObject* entity, unsigned subEntityID, int x, int y, const CCVector3& P, const CCVector3d& uvw);
	void onShortcut(int key);
	bool pickPlane(const float click[3], edgecore::Plane& out);

	// segmentation
	int segSlot() const; //!< 0 = rigid planes, 1 = shape-following (traced edges)
	bool segmentationCurrent(int slot) const;
	bool ensureSegmentation();

	// parameters / modes
	edgecore::GrowParams growParams() const;
	edgecore::EdgeParams edgeParams() const;
	bool traced() const;
	bool edgeMode() const;
	bool shapeMode() const;
	bool roomMode() const;
	bool openMode() const;
	bool devMode() const;
	bool terrainActive() const;
	void updatePanels();
	bool manualObjects() const;
	void onToolChanged();

	// edge
	void resetPicks(bool keepFirst);
	void addEdge(const edgecore::Edge& e, const edgecore::Plane& A, const edgecore::Plane& B);

	// shape
	void addShapePlane(edgecore::Plane&& pl);
	void removeShapePlane(int index);
	void removeLastShapePlane();
	void removeSelectedShapePlane();
	void nextObject();
	void closeShape();
	bool makeShape(const std::vector<int>& sideIdx, QString& summary, QString& error);
	bool emitShape(const edgecore::Shape& S, const edgecore::Plane& base, const edgecore::Plane* top, const QString& kindName, QString& summary);
	void makeRoom(const float click[3]);
	void makeOpenings(const edgecore::Plane& wall);
	void updateShapeInfo(const QString& extra = QString());
	void refreshPlaneList();
	void rebuildShapePreviews();
	QString planeLabel(int index) const;

	// previews / hover
	void showPreview(int which, const edgecore::Plane* plane);
	void clearPreviews();
	void highlightPreview(int which);
	void setHoverRegion(int region);

	// results
	ccHObject* resultGroup(bool& isNew);
	void addResult(ccHObject* obj, bool groupIsNew, ccHObject* group);
	void undoLast();
	void joinCorners();
	void makeDeviation(const edgecore::Plane& pl);
	void saveReport();
	void exportDxf();
	void pushResult(std::vector<unsigned> ids, int kind, std::vector<unsigned> hidden = {});

	// cursor
	void onMouseMoved(int x, int y, Qt::MouseButtons buttons);
	void updateCursor();
	void updateHover();
	void hideCursor(bool redraw = true);

	void setInfo(const QString& text);
	void refresh();
	void loadSettings();
	void saveSettings() const;

	ccMainAppInterface* m_app;
	ccPointCloud* m_cloud = nullptr;
	std::shared_ptr<edgecore::Index> m_index;

	edgecore::Segmentation m_seg[2];
	std::vector<std::array<float, 3>> m_regionNormal[2]; //!< mean normal of every region

	// edge state
	int m_step = 0; //!< 0 = waiting for plane A, 1 = waiting for plane B
	edgecore::Plane m_A;

	// shape state
	std::vector<ShapePlane> m_planes;
	int m_currentGroup = 1;

	std::vector<ccPointCloud*> m_preview; //!< plane previews (edge: A, B; shape: one per plane)
	ccPointCloud* m_hover = nullptr;      //!< surface under the cursor
	int m_hoverRegion = -1;
	int m_pendingHover = -1;

	unsigned m_groupID = 0;                     //!< results group in the DB (looked up by id: the user may delete it)
	std::vector<std::vector<unsigned>> m_edges; //!< ids of every created result (for undo)
	std::vector<int> m_resultKind;              //!< parallel to m_edges: 0 edge, 1 shape, 2 joined corners
	std::vector<std::vector<unsigned>> m_hiddenBy; //!< parallel to m_edges: objects hidden by that result
	int m_counter = 0;
	int m_shapeCounter = 0;

	// UI
	QLabel* m_info = nullptr;
	QDoubleSpinBox* m_angle = nullptr;
	QDoubleSpinBox* m_dist = nullptr;
	QDoubleSpinBox* m_range = nullptr;
	QDoubleSpinBox* m_gap = nullptr;
	QCheckBox* m_split = nullptr;
	QCheckBox* m_keepFirst = nullptr;
	QCheckBox* m_showPlanes = nullptr;
	QRadioButton* m_modeStraight = nullptr;
	QRadioButton* m_modeTraced = nullptr;
	QDoubleSpinBox* m_tol = nullptr;
	QDoubleSpinBox* m_stepLen = nullptr;
	QCheckBox* m_cursorOn = nullptr;
	QCheckBox* m_hoverOn = nullptr;
	QCheckBox* m_terrainOn = nullptr;
	QLabel* m_cursorLine1 = nullptr;
	QLabel* m_cursorLine2 = nullptr;
	QComboBox* m_tool = nullptr;
	QWidget* m_roomPanel = nullptr;
	QDoubleSpinBox* m_minWall = nullptr;
	QCheckBox* m_roomCeiling = nullptr;
	QWidget* m_openPanel = nullptr;
	QDoubleSpinBox* m_openMin = nullptr;
	int m_openCounter = 0;
	QWidget* m_devPanel = nullptr;
	QRadioButton* m_refFit = nullptr;
	QRadioButton* m_refLevel = nullptr;
	QString m_lastReport;
	int m_devCounter = 0;
	QWidget* m_edgePanel = nullptr;
	QWidget* m_shapePanel = nullptr;
	QCheckBox* m_clickOrder = nullptr;
	QRadioButton* m_objAuto = nullptr;
	QRadioButton* m_objManual = nullptr;
	QPushButton* m_btnNextObj = nullptr;
	QListWidget* m_list = nullptr;
	QDoubleSpinBox* m_joinDist = nullptr;

	// cursor (2D overlay at the snapped point): cross, arrow shaft + head, ring + inner mark
	enum CursorPart
	{
		C_CROSS_H,
		C_CROSS_V,
		C_SHAFT,
		C_HEAD,
		C_RING,
		C_DOT,
		C_X1,
		C_X2,
		C_COUNT
	};
	QTimer* m_cursorTimer = nullptr;
	QTimer* m_hoverTimer = nullptr;
	int m_mouseX = 0, m_mouseY = 0;
	ccPolyline* m_cursor[C_COUNT] = {};
	bool m_cursorShown = false;
};
