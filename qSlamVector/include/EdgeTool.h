#pragma once

#include "ProfileView.h"
#include "WallHoles.h"
#include "EdgeCore.h"
#include "LineCore.h"
#include "TraceCore.h"
#include "WallFrame.h"
#include "WireCore.h"
#include "KeyGuard.h"

// CloudCompare
#include <CCGeom.h>
#include <ccOverlayDialog.h>

// std
#include <array>
#include <functional>
#include <memory>
#include <vector>

class ccMainAppInterface;
class ccPointCloud;
class ccPolyline;
class ccHObject;
class QCheckBox;
class QComboBox;
class QAction;
#include <QStringList>
#include <QKeySequence>
#include <QList>
class QDialog;
class QSpinBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QRadioButton;
class QTimer;
class QWidget;
class QAbstractButton;
class QButtonGroup;
class QGridLayout;
class QToolButton;
namespace slamkit
{
namespace win
{
class InfoBox;
class Section;
class SettingsDialog;
} // namespace win
} // namespace slamkit

//! Interactive tool in the 3D view:
//!  - edge: click a point of one plane, then of another -> their intersection (straight or traced)
//!  - shape: click floor / ceiling + side planes of one or more objects -> closed outlines / prisms
//! Planar surfaces are segmented once when the tool starts, so a click only looks its surface up.
class EdgeTool : public ccOverlayDialog
{
	Q_OBJECT

public:
	//! the tool families (separate menu entries)
	enum Family
	{
		F_PLANES = 0, //!< edges, shapes, rooms, openings, floor plan
		F_LINES,      //!< line tracing, sections, spot heights
		F_PIPES,      //!< pipes / cylinders
		F_DEV         //!< deviation from a plane
	};

	EdgeTool(ccMainAppInterface* app, QWidget* parent);
	~EdgeTool() override;

	//! which family of tools the panel offers (before start())
	void setFamily(int family);
	int family() const { return m_family; }
	//! the family works without planar segmentation (no normals needed)
	//! pipes / poles / prisms need only the direction of the normals: estimated in the working cloud when it has none
	static bool familyNeedsNormals(int family) { return family != F_LINES && family != F_PIPES; }

	//! cloud to work on + its working index (built by the caller)
	//! rep[j] = cloud point of working point j (for terrain flags from the cloud's scalar fields)
	void setCloud(ccPointCloud* pc, std::shared_ptr<edgecore::Index> index, std::shared_ptr<const std::vector<uint32_t>> rep);

	bool linkWith(ccGLWindowInterface* win) override;
	bool start() override;
	void stop(bool accepted) override;

private:
	enum ToolId
	{
		T_EDGE = 0,
		T_SHAPE,
		T_ROOM,
		T_OPEN,
		T_DEV,
		T_TRACE,
		T_PIPE,
		T_PLAN,    //!< floor plan of a storey in one click
		T_SECTION, //!< section: 2 clicks -> profile window (measure, digitise)
		T_SPOT,    //!< spot heights (click / grid)
		T_WIRE,    //!< overhead wire: click -> conductor (catenary), clearance
		T_SIGN,    //!< sign boards: click -> plate outline, or all in the cloud
		T_POLE,    //!< standing pole: round (steps, tapers) / lattice / square -> 3D solids
		T_BEAM,    //!< beam in any direction (timber, steel profile, truss girder) -> 3D box
		T_FRAME    //!< wireframe of a building from marked walls (or proposed from one click)
	};
	struct TraceState
	{
		std::vector<edgecore::Vertex> pts;              //!< template origin per station, end to end
		std::vector<std::vector<edgecore::Vertex>> lines; //!< per followed point (anchor), same stations
		std::vector<float> score;                       //!< confidence per station
		int seedA = 0, seedB = 0;          //!< the two clicked points in pts
		int stage = 0;                     //!< 0 first click, 1 second click, 2 line active, 3 trimmed (waiting for a direction)
		int waitEnd = 1;                   //!< 0 = front, 1 = back
		bool manual = false;               //!< vertices clicked by hand
		edgecore::LineTemplate tplF;       //!< template for travelling toward the back end
		edgecore::LineTemplate tplB;       //!< ... toward the front end
		edgecore::Vertex p1{{0, 0, 0}};
		edgecore::Vertex q1{{0, 0, 0}};    //!< second rough click (section pick)
		std::string stop[2];               //!< why each end stopped: [0] front, [1] back
		float stopScore[2] = {0, 0}, stopTurn[2] = {0, 0};
	};
	struct ShapePlane
	{
		edgecore::Plane plane;
		int group = 0; //!< manual object number (sides only)
	};

	// picking
	void onItemPicked(ccHObject* entity, unsigned subEntityID, int x, int y, const CCVector3& P, const CCVector3d& uvw);
	// fast picking: a click (press + release without moving) is taken from the depth buffer, not
	// from CloudCompare's point picking (which goes through all points of the cloud)
	void onLeftPress(int x, int y);
	void onButtonReleased();
	void onClickTimer();
	void handleClick(const float click[3]);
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
	int currentTool() const;
	bool exterior() const;
	bool traceMode() const;
	bool pipeMode() const;
	void fillTools(int preferTool);
	void fillGroundFields();
	void applyGroundSource();
	// line tracing
	edgecore::LineTraceParams traceParams() const;
	//! what the line follows (m_trWhat): 0 auto, 1 surface edge, 2 marking, 3 intensity / colour step, 4 saved profile
	int traceWhat() const;
	bool tracePresetOn() const;
	edgecore::PointSource* traceSource();
	// saved profiles
	void presetFill(const QString& select = QString());
	void presetSave();
	void presetDelete();
	void presetExport();
	void presetImport();
	bool presetLoad(edgecore::LineTemplate& t) const;
	// wires / signs
	void wireClick(const float click[3]);
	void signClick(const float click[3]);
	void signFindAll();
	ccHObject* signObject(const edgecore::SignBoard& B, int number);
	bool traceAuto() const;
	bool tracePickSection() const;
	void fillTraceFields();
	void traceClick(const float click[3]);
	void traceStart(const edgecore::Vertex& a, const edgecore::Vertex& b, const std::vector<std::array<double, 2>>& anchors, double halfWidth);
	//! a drawn profile (ProfileEditor library) placed at the clicks and traced
	void traceVecStart(const edgecore::Vertex& a, const edgecore::Vertex& b);
	void openProfileEditor();
	void fillVecProfiles(const QString& select = QString());
	void openSectionPicker();
	void traceContinue(int end, const edgecore::Vertex& Q);
	void traceForce();
	void traceAddVertex(const edgecore::Vertex& Q);
	bool traceTemplateFromEnd(int end);
	void traceTrim(size_t seg, double t);
	void tracePushUndo();
	bool traceUndo();
	void traceFinish();
	void traceDiscard();
	void traceShow();
	void traceInfo(const QString& head);
	void joinToExisting(std::vector<edgecore::ArcVertex>& A, bool& closed, double tol, std::vector<unsigned>& hidden, QStringList& joined);
	//! all lines of the layer LINIE: pieces whose ends face each other across a gap (same direction,
	//! small offset) are joined into one polyline; the pieces are hidden (Backspace = back)
	void joinFragments();
	QString traceStopText(int end) const;
	// sections, floor plan, spot heights
	void sectionClick(const float click[3]);
	void openProfile(const edgecore::Vertex& a, const edgecore::Vertex& b);
	void makeFloorPlan(const float click[3]);
	void spotClick(const float click[3]);
	void spotGridRun();
	// planes: merging of coplanar pieces
	edgecore::Plane withCoplanarParts(edgecore::Plane P);
	bool mergeRequested() const;
	// pipes
	void makePole(const float click[3]);
	void makeBeam(const float click[3]);
	void makePipe(const float click[3]);
	void makePrism(const float click[3]);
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
	void roomAddWall(edgecore::Plane&& wall);
	void roomRemoveWall(int index);
	void roomRecompute();
	void roomEmit(const edgecore::Room& R);
	//! found by itself, or marked in the window of the wall (openingMode); `click` = where the wall was clicked,
	//! `sameWall` = the wall of the last result with a piece added
	void makeOpenings(const edgecore::Plane& wall, const float click[3], bool sameWall);
	//! 0 auto, 1 the found ones and more by hand in the window, 2 by hand from an empty wall
	int openingMode() const;
	QString openingHint() const;
	//! all points of the cloud at a wall into `img`; for drawing: those of the wall and those up to 60 cm beside it
	void wallPoints(edgecore::WallImage& img, std::vector<ProfileView::Pt>* front, std::vector<ProfileView::Pt>* around) const;
	//! the window of the wall m_lastPlane; `known` = the wall whose openings are changed (-1 = a new one)
	void openOpeningWindow(int known, const QString& diag);
	void emitOpenings(const edgecore::Plane& wall, const std::vector<edgecore::Opening>& list, int known, const QString& diag);
	//! the wall with openings a click belongs to, -1 = none (removed results are forgotten here)
	int openingsAt(const float click[3], const double n[3]);
	bool openingsAlive(size_t i) const;
	// wireframe of a building (core/WallFrame)
	struct FrameWall
	{
		std::vector<int32_t> marked; //!< surfaces clicked by the user (Shift + click adds one)
		wallframe::Wall wall;
	};
	bool ensureWallScene();
	void frameClick(const float click[3]);
	//! adds the walls found around the building from the wall `from`; false = none
	bool frameAddNeighbours(size_t from, QString& note);
	int frameFind(int32_t region) const; //!< the wall that has the surface, -1 = none
	void frameChanged(const QString& note = QString());
	QString frameHint() const;
	void frameRemoveWall(int index);
	void frameFinish();
	void frameReset();
	//! measured parts into their layers, estimated ones dashed into HRANY_ODHAD; ids of the new objects
	std::vector<unsigned> addPieces(const std::vector<wallframe::Piece>& pieces, const QString& number, bool edgeLayer);
	//! "Hrana z 2 rovín" with the corner of the wireframe; false = not two walls (the usual edge is used)
	bool addWallCorner(const float click[3]);
	void updateShapeInfo(const QString& extra = QString());
	void refreshPlaneList();
	void rebuildShapePreviews();
	QString planeLabel(int index) const;
	QString planeText(const edgecore::Plane& P, int number, int group) const;

	// previews / hover
	void showPreview(int which, const edgecore::Plane* plane);
	void clearPreviews();
	void highlightPreview(int which);
	void setHoverRegion(int region);

	// results
	ccHObject* resultGroup(bool& isNew);
	void addResult(ccHObject* obj, bool groupIsNew, ccHObject* group);
	void addResults(const std::vector<ccHObject*>& objs, bool groupIsNew, ccHObject* group);
	void undoLast();
	void removeResult(size_t index, bool decrement);
	void refreshResults();
	void openSettings();
	//! the panel is as tall as its content, at most as the 3D view (then it scrolls)
	void fitPanel();
	//! CloudCompare's own Delete shortcut (deletes the selected entity!) is switched off while a tool is open
	void blockAppDelete(bool block);
	//! the main button can be used / not, number of the results
	void updateActions();
	void mainAction();
	void joinCorners();
	void makeDeviation(const edgecore::Plane& pl);
	void saveReport();
	void exportDxf();
	void pushResult(std::vector<unsigned> ids, int kind, std::vector<unsigned> hidden = {});
	void removeSelectedItem();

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
	std::shared_ptr<const std::vector<uint32_t>> m_rep;
	int m_family = F_PLANES;
	TraceState m_tr;
	std::vector<TraceState> m_trUndo;
	std::vector<ccPolyline*> m_trLines;
	ccPointCloud* m_trMark = nullptr;
	ccPointCloud* m_trScoreCloud = nullptr;
	std::shared_ptr<edgecore::PointSource> m_trSrc;
	QString m_trSrcKey;
	// section tool
	int m_secStage = 0;
	edgecore::Vertex m_secA{{0, 0, 0}};
	int m_secCounter = 0;
	// spot heights
	unsigned m_spotHolder = 0;
	int m_spotCounter = 0;
	int m_planCounter = 0;
	// room being edited (last emitted room, replaced when walls are added / removed)
	edgecore::Room m_room;
	std::vector<edgecore::Plane> m_roomWalls; //!< the walls of the edited room (found + added by hand)
	bool m_roomActive = false;
	float m_roomClick[3] = {0, 0, 0};
	std::vector<unsigned> m_roomResultIds;
	// openings / deviation: the last picked wall (Shift+click adds pieces to it)
	edgecore::Plane m_lastPlane;
	struct WallOpenings
	{
		edgecore::Plane wall;
		std::vector<edgecore::Opening> list;
		std::vector<unsigned> ids; //!< the result in the DB tree
	};
	std::vector<WallOpenings> m_openWalls;
	int m_lineCounter = 0;
	int m_pipeCounter = 0;

	edgecore::Segmentation m_seg[2];
	std::vector<std::array<float, 3>> m_regionNormal[2]; //!< mean normal of every region

	// wireframe
	wallframe::Scene m_wallScene;         //!< of m_seg[0]
	bool m_wallSceneValid = false;
	std::vector<FrameWall> m_frameWalls;
	std::vector<FrameWall> m_frameLast;   //!< walls of the last wireframe (given back by Backspace)
	int m_frameCounter = 0;

	// edge state
	int m_step = 0; //!< 0 = waiting for plane A, 1 = waiting for plane B
	edgecore::Plane m_A;
	std::vector<int32_t> m_regionsA; //!< its surfaces (rigid segmentation)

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
	std::vector<QString> m_resultName;             //!< parallel to m_edges: label in the results list
	int m_counter = 0;
	int m_shapeCounter = 0;

	// UI
	slamkit::win::InfoBox* m_info = nullptr;
	QString m_infoHtml;                       //!< its text (the box itself may show other colours)
	QLabel* m_title = nullptr;                //!< name of the family in the head
	QPushButton* m_btnMain = nullptr;         //!< the green action of the tool (hidden when a click does it all)
	QPushButton* m_btnUndo = nullptr;
	QPushButton* m_btnDrop = nullptr;
	QPushButton* m_btnPause = nullptr;
	QPushButton* m_btnRemove = nullptr;
	QPushButton* m_btnFragments = nullptr;
	QWidget* m_joinRow = nullptr;
	slamkit::win::Section* m_resultSec = nullptr;
	std::function<void()> m_defaults;         //!< sets the settings to their default values
	QDoubleSpinBox* m_angle = nullptr;
	QDoubleSpinBox* m_dist = nullptr;
	QDoubleSpinBox* m_range = nullptr;
	QDoubleSpinBox* m_gap = nullptr;
	QCheckBox* m_split = nullptr;
	QCheckBox* m_keepFirst = nullptr;
	QCheckBox* m_showPlanes = nullptr;
	QToolButton* m_modeStraight = nullptr;
	QToolButton* m_modeTraced = nullptr;
	QDoubleSpinBox* m_tol = nullptr;
	QDoubleSpinBox* m_stepLen = nullptr;
	QCheckBox* m_cursorOn = nullptr;
	QCheckBox* m_hoverOn = nullptr;
	QCheckBox* m_terrainOn = nullptr;
	QLabel* m_cursorLine1 = nullptr;
	QLabel* m_cursorLine2 = nullptr;
	QWidget* m_toolRow = nullptr;
	QGridLayout* m_toolGrid = nullptr;
	QButtonGroup* m_tools = nullptr; //!< the tools offered now, id = ToolId
	QToolButton* m_modeInt = nullptr;
	QComboBox* m_profile = nullptr; //!< job profile (slamkit/cc/JobProfile.h)
	QToolButton* m_modeExt = nullptr;
	int m_toolInt = 0, m_toolExt = 0;   //!< last tool per mode
	QComboBox* m_groundField = nullptr;
	QDoubleSpinBox* m_groundValue = nullptr;
	QLabel* m_groundInfo = nullptr;
	QWidget* m_tracePanel = nullptr;
	QToolButton* m_trAuto = nullptr;
	QToolButton* m_trManual = nullptr;
	QToolButton* m_trPickCloud = nullptr;
	QToolButton* m_trPickSection = nullptr;
	QComboBox* m_secMode = nullptr;    //!< section: box between the clicks / plane through the whole cloud
	QString m_lastMarkingType; //!< type of the marking of the line being saved (name of its holder)
	QComboBox* m_trVec = nullptr;      //!< drawn profile from the library (what == 5)
	QWidget* m_trVecRow = nullptr;
	edgecore::Vertex m_lastClickA{{0, 0, 0}}, m_lastClickB{{0, 0, 0}}; //!< last two trace clicks (section for the editor)
	bool m_hasLastClicks = false;
	QComboBox* m_trWhat = nullptr;     //!< what is followed: auto / surface edge / marking / intensity step / saved profile
	QLabel* m_trWhatInfo = nullptr;
	QWidget* m_trPresetRow = nullptr;
	QWidget* m_trPickRow = nullptr;
	QComboBox* m_trVMode = nullptr;    //!< section height: as wide / custom / tall
	QDoubleSpinBox* m_trUp = nullptr;
	QDoubleSpinBox* m_trDown = nullptr;
	QComboBox* m_trChannels = nullptr;
	QCheckBox* m_trSharp = nullptr; //!< surface edge: also the edge sharpness field (SN Curvature) as a channel
	bool traceSharpOn() const;
	QComboBox* m_trDir = nullptr;
	QComboBox* m_trShape = nullptr;    //!< output: polyline / straight segments + arcs
	QCheckBox* m_trJoinOn = nullptr;   //!< join the ends to existing lines
	QCheckBox* m_trDash = nullptr;     //!< painted line: go on across gaps (dashed lines)
	QDoubleSpinBox* m_trDashGap = nullptr;
	QComboBox* m_trPaint = nullptr;    //!< painted line result: axis / outline / both
	QComboBox* m_trPreset = nullptr;   //!< saved profile (guardrail, rail...) to look for; 0 = learn from the clicks
	QDoubleSpinBox* m_trJoinTol = nullptr;
	QComboBox* m_trIntField = nullptr;
	QPushButton* m_trForce = nullptr;
	QDoubleSpinBox* m_trForceLen = nullptr;
	QWidget* m_trAutoBox = nullptr;
	QDoubleSpinBox* m_trStep = nullptr;
	QDoubleSpinBox* m_trHalf = nullptr;
	QDoubleSpinBox* m_trConf = nullptr;
	QDoubleSpinBox* m_trGap = nullptr;
	QDoubleSpinBox* m_trTol = nullptr;
	QWidget* m_pipePanel = nullptr;
	QComboBox* m_beamSize = nullptr;      //!< beams: 0 measured, 1 given (width x height)
	QDoubleSpinBox* m_beamW = nullptr;     //!< beams: given width (cm)
	QWidget* m_beamDims = nullptr;         //!< beams: the row with the given size
	QDoubleSpinBox* m_beamH = nullptr;     //!< beams: given height (cm)
	QCheckBox* m_beamTwo = nullptr;        //!< beams: 2 clicks (start, end) give the direction
	bool m_beamHasFirst = false;
	float m_beamFirst[3] = {0, 0, 0};
	int m_beamCounter = 0;
	QComboBox* m_pipeShape = nullptr; //!< poles: 0 automatic (round / lattice / box from slices), 1 solid square column (from its faces)
	QCheckBox* m_pipeArms = nullptr;  //!< vertical column: arms at the top (lamp arm, traction cantilever)
	QCheckBox* m_pipeWires = nullptr; //!< ... and the wires hanging at the ends of the arms
	//! arms (and wires) of a vertical pole into `holder`; text for the panel
	QString addPoleArms(ccHObject* holder, const edgecore::Vertex& base, const edgecore::Vertex& top, double radius);
	QDoubleSpinBox* m_pipeMax = nullptr;
	QDoubleSpinBox* m_pipeGap = nullptr;
	QDoubleSpinBox* m_wireRadius = nullptr;
	QDoubleSpinBox* m_wireGap = nullptr;
	QCheckBox* m_wireClear = nullptr;
	int m_wireCounter = 0;
	QDoubleSpinBox* m_signMinInt = nullptr;
	QDoubleSpinBox* m_signMinArea = nullptr;
	int m_signCounter = 0;
	QWidget* m_planPanel = nullptr;
	QDoubleSpinBox* m_planCut = nullptr;
	QDoubleSpinBox* m_planGap = nullptr;
	QWidget* m_sectionPanel = nullptr;
	QDoubleSpinBox* m_secSlab = nullptr;
	QWidget* m_spotPanel = nullptr;
	QDoubleSpinBox* m_spotGrid = nullptr;
	QDoubleSpinBox* m_spotRadius = nullptr;
	QCheckBox* m_spotFromGround = nullptr;
	QSpinBox* m_spotDecimals = nullptr;
	QWidget* m_selPanel = nullptr;
	QWidget* m_listBox = nullptr;
	QLabel* m_selTitle = nullptr;
	QListWidget* m_results = nullptr;
	QCheckBox* m_mergeAuto = nullptr;
	QToolButton* m_mergeNext = nullptr;
	slamkit::win::SettingsDialog* m_settingsDlg = nullptr; //!< all pages; openSettings() shows those of the tool
	QWidget* m_content = nullptr;
	class QScrollArea* m_scroll = nullptr;
	slamkit::DeleteGuard m_delGuard; //!< CloudCompare's Delete shortcut is off while the panel is open
	slamkit::KeyCatcher* m_keyCatch = nullptr; //!< keys of the tool wherever the focus is (not in a text field)
	bool m_paused = false;                       //!< Space: clicks in the view trace nothing, no cursor / hover
	void setPaused(bool paused);
	QString m_infoBeforePause; //!< the hint shown again after the pause
	QTimer* m_clickTimer = nullptr;
	qint64 m_pressTime = 0;
	int m_pressX = 0, m_pressY = 0;
	bool m_pressed = false, m_pressMoved = false, m_skipRelease = false;
	//! the last point found under the resting cursor (what is highlighted): used when the depth
	//! buffer has nothing at the click (CloudCompare redraws with fewer points while the button is down)
	float m_lastHit[3] = {0, 0, 0};
	int m_lastHitX = 0, m_lastHitY = 0;
	bool m_lastHitValid = false; //!< the next click sets the clip: 1 top, 2 bottom, 3 storey
	QWidget* m_modeRow = nullptr;
	QDoubleSpinBox* m_minWall = nullptr;
	QCheckBox* m_roomCeiling = nullptr;
	QDoubleSpinBox* m_openMin = nullptr;
	int m_openCounter = 0;
	QWidget* m_devPanel = nullptr;
	QToolButton* m_refFit = nullptr;
	QToolButton* m_refLevel = nullptr;
	QString m_lastReport;
	int m_devCounter = 0;
	QWidget* m_edgePanel = nullptr;
	QWidget* m_straightRow = nullptr;  //!< Priamka / Lomená
	QWidget* m_tolRow = nullptr;       //!< Lomená: step of the measuring, tolerance
	QWidget* m_splitRow = nullptr;     //!< an edge is split at the gaps longer than…
	QWidget* m_planeRow = nullptr;     //!< display of the planes, their pieces
	QWidget* m_precisionRow = nullptr; //!< which points belong to a plane
	QWidget* m_roomPanel = nullptr;
	QWidget* m_openPanel = nullptr;
	QToolButton* m_openAuto = nullptr;
	QToolButton* m_openHalf = nullptr;
	QToolButton* m_openManual = nullptr;
	QPushButton* m_openEdit = nullptr;
	QWidget* m_trOutBox = nullptr;     //!< how a traced line is saved
	QWidget* m_shapePanel = nullptr;
	QWidget* m_framePanel = nullptr;
	QToolButton* m_frameManual = nullptr;
	QToolButton* m_frameAuto = nullptr;
	QComboBox* m_frameBottom = nullptr;
	QCheckBox* m_frameEstimated = nullptr;
	QCheckBox* m_cornerNew = nullptr; //!< edge of 2 walls: also past a drain pipe / shrub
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
