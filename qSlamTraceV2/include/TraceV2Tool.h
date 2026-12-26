#pragma once
// Line tracing V2 in the 3D view: two clicks on a line (or on an object with a drawn profile) ->
// traced both ways; a click beyond an end continues the line only where the click matches it;
// Enter keeps it ("SLAM – cloud" / LINIE, ZNACENIE, PROFILY), Esc throws it away, Backspace undoes.

#include "KeyGuard.h"
#include "ScreenPick.h"
#include "TraceV2.h"
#include "WireNet.h"

#include <ccOverlayDialog.h>

#include <QColor>
#include <QVariantMap>

#include <memory>
#include <string>
#include <vector>

namespace slamkit
{
namespace win
{
class InfoBox;
class SettingsDialog;
} // namespace win
} // namespace slamkit
class ccMainAppInterface;
class ccPointCloud;
class ccPolyline;
class ccHObject;
class QCheckBox;
class QComboBox;
class QDialog;
class QDoubleSpinBox;
class QGridLayout;
class QLabel;
class QPushButton;
class QScrollArea;
class QWidget;

class TraceV2Tool : public ccOverlayDialog
{
	Q_OBJECT

public:
	//! the line tool (edges, boundaries, drawn profiles) or the marking tool (road markings only)
	enum Kind
	{
		K_LINES = 0,
		K_MARKING,
		K_WIRE //!< overhead wires: contact wire + messenger, power lines, supports
	};
	TraceV2Tool(ccMainAppInterface* app, QWidget* parent, Kind kind = K_LINES);
	~TraceV2Tool() override;

	void setCloud(ccPointCloud* pc);

	bool linkWith(ccGLWindowInterface* win) override;
	bool start() override;
	void stop(bool accepted) override;

	//! GUI test (env SLAMKIT_TRACEV2_TEST_*): clicks given in cloud coordinates, then optionally
	//! Enter, a summary file and exit
	void runTestScript();

private:
	enum What
	{
		W_AUTO = 0,
		W_EDGE,
		W_MARKING,
		W_BOUNDARY,
		W_PROFILE,
		W_WIRE
	};
	//! the line being traced (not yet in the DB)
	struct Current
	{
		bool active = false;
		bool profile = false;
		v2::Template tpl;        //!< line: the learned template (travel a -> b)
		v2::Result line;         //!< line: stations end to end
		v2::ProfileResult prof;  //!< profile: stations + every vertex
		v2::Mode mode = v2::MODE_AUTO;
		QString profileName;
		std::vector<std::string> notes; //!< continuations refused etc. (for the info)
		int seedIdx = 0;                 //!< a station of the clicked stretch (corrections run away from it)
		QString extraTxt;                //!< kerb height / marking type (info and the result name)
		QVariantMap extraMeta;           //!< the same for the metadata of the result
		bool fromSection = false;        //!< profile: from points picked in the section (lines, not a profile object)
		bool wire = false;               //!< an overhead wire (the line's stations, its own template)
		v2::WireTpl wtpl;
		// wire: supports added / removed by hand (P), the messenger picked by hand (L), forks met on the way,
		// branches traced as well ("both")
		std::vector<edgecore::Vertex> supAdd, supDel;
		bool upManual = false;
		edgecore::Vertex upSeed{0, 0, 0};
		struct ForkMark
		{
			edgecore::Vertex at{0, 0, 0};
			bool crossing = false;
			double angle = 0;
		};
		std::vector<ForkMark> forks;
		std::vector<std::vector<v2::Station>> branches;
		// a wire found with all the others: what it is, its messenger, droppers and masts are known already
		bool fromNet = false;
		v2::NetKind kind = v2::NetKind::CONDUCTOR;
		std::vector<v2::Station> upSt;
		std::vector<v2::Dropper> drops;
		std::vector<v2::WireMast> masts;
	};

	void onClick(int x, int y);
	void handlePoint(const edgecore::Vertex& P);
	void onShortcut(int key);

	//! several points picked in the section: a profile followed as one object
	struct SeedProfile
	{
		bool on = false;
		edgecore::VecProfile P;
		edgecore::Vertex oa{0, 0, 0}, ob{0, 0, 0}; //!< the profile origin at both sections
	};
	void traceNew(const edgecore::Vertex& a, const edgecore::Vertex& b, bool fixedAnchor = false, const SeedProfile* sp = nullptr);
	//! the two cross-sections side by side (at both clicks): the exact points are picked there (one point =
	//! a line, more points = a profile through them, filled into `sp`)
	bool pickSeedInSections(edgecore::Vertex& a, edgecore::Vertex& b, SeedProfile* sp = nullptr);
	//! the profile put onto the points by hand in cross-sections: for a new object at the clicks a, b ...
	void traceByHand(const edgecore::Vertex& a, const edgecore::Vertex& b);
	void fitByHand(); //!< ... G: the followed object put right, or the clicks where the profile was not found
	void saveProfile(const QString& forcedName = QString()); //!< the current profile (e.g. from the section) into the library
	void addManualVertex(const edgecore::Vertex& P);
	void stepOn();          //!< arrow up: follow on at the active end (stepping: a few stations)
	void dropLastVertex();  //!< arrow down: the last vertex at the active end
	void pushUndo() { m_undo.push_back(m_cur); }
	bool correctNear(const edgecore::Vertex& P, bool& handled);
	void setEditMode(int m);
	// stage C: editing, uncertain stretches, around the corner
	void editClick(const edgecore::Vertex& P);     //!< mode Úpravy: select a vertex / move the selected one
	void selectVertex(int k, bool zoom = false);
	void deleteSelected();                         //!< Delete
	void splitSelected();                          //!< S
	void deleteSelectedPiece();                    //!< X
	void nextDoubt();                              //!< N: the next uncertain stretch (selected, view zoomed on it)
	void acceptDoubt();                            //!< V: the selected uncertain stretch is all right
	void showCorners();                            //!< R: directions round the corner at the active end
	void takeCornerOption(int i);                  //!< 1 / 2 / 3
	void afterEdit(const QString& msg);
	void zoomTo(size_t a, size_t b);
	std::vector<std::pair<size_t, size_t>> doubts() const;
	// a line or a profile alike
	std::vector<v2::Station>& stRef();
	void rebuildCur();                              //!< length, pieces (a profile: its cross-sections) after an edit
	edgecore::Vertex markPos(size_t k) const;       //!< where station k is shown (a profile: its first followed vertex)
	int nearestStation(const edgecore::Vertex& P, double& dist, int* vertex = nullptr) const;
	edgecore::Vertex originAt(const edgecore::Vertex& click) const; //!< a profile: its origin for a click on one of its vertices
	void addProfileStationAt(const edgecore::Vertex& P);           //!< manual mode with a profile
	QString modeHint() const;
	QString startHint() const;
	// overhead wires
	v2::WireParams wireParams() const;
	void startWire(const edgecore::Vertex& P);
	void wireClick(const edgecore::Vertex& P);
	bool extendWire(const edgecore::Vertex& P); //!< a click ahead of an end of the wire: it goes on from there
	ccHObject* commitWire(QString& layer, QString& report);
	void setFollowing(v2::WireTpl& T) const; //!< how a crossing is handled (the choice in the panel)
	// all the wires at once: found, looked over (some left out, split, joined, their kind changed), saved
	struct Net
	{
		bool active = false;
		std::vector<v2::NetWire> wires;
		std::vector<char> on;
	};
	void findAllWires();
	void netClick(const edgecore::Vertex& P);
	bool netKey(int key);              //!< false: not a key of this mode
	void netAdd(const edgecore::Vertex& P); //!< a wire that was not found: followed from the click
	void netSplit();                   //!< S: at the clicked place
	void netJoin(int other);           //!< J: the selected one with `other`, by their nearest ends
	void netSave();
	void netChanged(const QString& msg = QString());
	int netNearest(const edgecore::Vertex& P, double& dist, size_t* station = nullptr) const;
	void previewNet();
	QString netSummary() const;
	//! supports (from the masts when given, else the kinks) with the ones set by hand
	v2::WireShape wireShapeCur(const std::vector<v2::Station>& st, const std::vector<v2::WireMast>* masts = nullptr) const;
	void showFork(bool atFront);   //!< the wire stopped at a fork: its branches offered (1..4)
	void takeFork(int i);
	void toggleSupport();          //!< P: a support at the selected vertex on / off
	std::vector<edgecore::Vertex> wireDrawnOf(const std::vector<v2::Station>& st) const; //!< the drawn line of a wire piece
	void fillWireTable(const QList<QStringList>& rows, const std::vector<edgecore::Vertex>& at);
	void zoomAt(const edgecore::Vertex& P, double margin = 3.0);
	void exportWireCsv(QString path = QString());
	void continueAt(const edgecore::Vertex& P);
	void commit();
	void discard();
	bool undo();

	v2::Params params() const;
	int what() const;
	edgecore::PointSource* source();
	void fillFields();
	void fillProfiles(const QString& select = QString()); //!< own and ready-made profiles; `select`: key of the item
	void noteProfile();
	void profilePicked();
	void editProfile();
	void updateUi();
	void loadSettings(bool defaults = false); //!< defaults: the values of the settings dialog as shipped
	void openSettings();
	void updateActions(); //!< the buttons for what can be done now
	void saveSettings() const;

	//! end to end positions of the current line (both kinds)
	const std::vector<v2::Station>& stations() const;
	void showPreview();
	void clearPreview();
	void setInfo(const QString& html);
	QString summary() const;
	static QString stopText(const std::string& s);
	static QString whyText(const std::string& s);
	void fitPanel();

	QString settingsGroup() const
	{
		return m_kind == K_MARKING ? QStringLiteral("qSlamTraceV2Mark") : m_kind == K_WIRE ? QStringLiteral("qSlamTraceV2Wire") : QStringLiteral("qSlamTraceV2");
	}
	//! a polyline for the result, straightened as chosen (straight stretches / arcs), with the DXF arcs kept
	ccPolyline* outputPolyline(const std::vector<edgecore::Vertex>& L, bool closed, const QString& name, const QColor& color, const QString& layer,
	                           const std::vector<char>* fixed = nullptr) const;
	mutable int m_outVerts = 0; //!< vertices of the output (real ones: arcs counted by their vertices) since the last reset
	void updateExtras();

	Kind m_kind = K_LINES;
	ccMainAppInterface* m_app = nullptr;
	ccPointCloud* m_cloud = nullptr;
	std::shared_ptr<edgecore::TileSource> m_src;
	QString m_srcKey;

	Current m_cur;
	std::vector<Current> m_undo;          //!< states of the current line before each change
	//! what was committed at once (Backspace removes the last one), with the counts before it
	struct Done
	{
		std::vector<unsigned> ids;
		size_t poles = 0;
		int rows = 0;
	};
	std::vector<Done> m_done;
	int m_stage = 0;                      //!< 0 first click, 1 second click, 2 line active
	int m_editMode = 0;                   //!< 0 auto, 1 stepping, 2 manual (vertices by hand), 3 editing
	int m_sel = -1;                       //!< selected vertex (editing)
	int m_selVi = -1;                     //!< profile: the vertex of the cross-section picked with it
	QWidget* m_saveRow = nullptr;          //!< "save as a profile" (shown for a profile)
	std::vector<v2::CornerOption> m_corners; //!< options round the corner being offered (R)
	bool m_forkOn = false;                   //!< a fork being offered (1..4)
	bool m_forkFront = true;
	v2::WireFork m_fork;
	bool m_pickUp = false;                   //!< L: the next click is the messenger
	Net m_net;                               //!< all the wires, being looked over
	std::vector<Net> m_netUndo;
	int m_netSel = -1;                       //!< the clicked wire ...
	edgecore::Vertex m_netAt{0, 0, 0};       //!< ... and where
	bool m_netJoin = false;                  //!< J: the next click is the wire to join with
	bool m_busy = false;                     //!< a search over the whole cloud is running (its progress shown)
	bool m_netEsc = false;                   //!< Esc pressed once
	bool m_activeFront = true;            //!< the end the arrows and manual vertices work at
	edgecore::Vertex m_first{0, 0, 0};
	bool m_missed = false;                //!< the profile was not found at these clicks: it may be put there by hand
	edgecore::Vertex m_missA{0, 0, 0}, m_missB{0, 0, 0};
	unsigned m_groupID = 0;
	int m_counter = 0;

	// preview (in the window's own DB)
	std::vector<ccPolyline*> m_prevLines;
	ccPointCloud* m_prevMarks = nullptr;

	slamkit::ClickDetector* m_clicker = nullptr;
	slamkit::DeleteGuard m_delGuard;
	slamkit::KeyCatcher* m_keyCatch = nullptr; //!< the keys of the tool wherever the focus is
	bool m_paused = false;                     //!< Space: clicks in the view trace nothing
	QCheckBox* m_followEnd = nullptr;          //!< stepping: the view follows the active end
	edgecore::Vertex m_followed{1e300, 0, 0};  //!< where the view was last moved to
	void followEnd();
	void setPaused(bool paused);
	QString m_infoBeforePause; //!< the hint shown again after the pause

	// panel
	QScrollArea* m_scroll = nullptr;
	QWidget* m_content = nullptr;
	QComboBox* m_what = nullptr;
	QWidget* m_profileBox = nullptr;
	QComboBox* m_profile = nullptr;
	QCheckBox* m_handFit = nullptr; //!< after the second click the profile is put onto the points by hand
	QLabel* m_profileNote = nullptr; //!< dimensions of a ready-made profile, where to click
	QComboBox* m_profileOut = nullptr;
	QWidget* m_markBox = nullptr;
	QComboBox* m_markOut = nullptr;
	QDoubleSpinBox* m_stepMax = nullptr;
	QDoubleSpinBox* m_stepMin = nullptr;
	QDoubleSpinBox* m_half = nullptr;
	QDoubleSpinBox* m_search = nullptr;
	QDoubleSpinBox* m_gap = nullptr;
	QDoubleSpinBox* m_conf = nullptr;
	QDoubleSpinBox* m_turn = nullptr;
	QDoubleSpinBox* m_simplify = nullptr;
	QComboBox* m_align = nullptr;
	QDoubleSpinBox* m_simplifyV = nullptr;
	QWidget* m_whatRow = nullptr;
	// wires
	QDoubleSpinBox* m_wRadius = nullptr;
	QDoubleSpinBox* m_wReach = nullptr;
	QCheckBox* m_wAbove = nullptr;
	QCheckBox* m_wDroppers = nullptr;
	QCheckBox* m_wPoles = nullptr;
	QCheckBox* m_wHeight = nullptr;
	QComboBox* m_wForks = nullptr;       //!< at a crossing: 0 passes by itself, 1 always stops, 2 never stops
	QDoubleSpinBox* m_netMin = nullptr;    //!< all wires: the shortest one
	QDoubleSpinBox* m_netHeight = nullptr; //!< all wires: above the ground
	QComboBox* m_wOut = nullptr;
	QDoubleSpinBox* m_wSpacing = nullptr;
	QDoubleSpinBox* m_wTol = nullptr;      //!< how far the drawn wire may be from its real shape
	QCheckBox* m_keepSt = nullptr;         //!< the measured stations beside the result (hidden)
	class QTableWidget* m_wTable = nullptr;
	std::vector<edgecore::Vertex> m_wTableAt;
	std::vector<char> m_wTableSpan; //!< rows of spans (shown in italics)
	QLabel* m_wSummary = nullptr;
	std::vector<edgecore::Vertex> m_polesDone; //!< supports already saved (not twice for the next wire)
	QStringList m_wireRows;                     //!< measurements of the saved wires (CSV)
	int m_wireCount = 0;
	QDoubleSpinBox* m_tol = nullptr;
	QCheckBox* m_both = nullptr;
	QCheckBox* m_pieces = nullptr;
	QCheckBox* m_smooth = nullptr;
	QCheckBox* m_seedSec = nullptr;
	QDoubleSpinBox* m_stepCount = nullptr;
	class QButtonGroup* m_modeGroup = nullptr;
	QCheckBox* m_cue[v2::CUE_COUNT] = {nullptr, nullptr, nullptr, nullptr};
	QComboBox* m_intField = nullptr;
	slamkit::win::InfoBox* m_info = nullptr;
	slamkit::win::SettingsDialog* m_settings = nullptr;  //!< what is set once
	QWidget* m_traceBox = nullptr;  //!< what to trace and how
	QWidget* m_stepRow = nullptr;   //!< stepping: how much one arrow adds
	QWidget* m_measBox = nullptr;   //!< wires: the table and the CSV
	QWidget* m_actBox = nullptr;
	QGridLayout* m_actGrid = nullptr;
	std::vector<QPushButton*> m_actBtn;
	QPushButton* m_bSave = nullptr;
	QPushButton* m_bUndo = nullptr;
	QPushButton* m_bDrop = nullptr;
	QPushButton* m_bPause = nullptr;
};
