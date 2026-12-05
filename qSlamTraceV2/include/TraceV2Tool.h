#pragma once
// Line tracing V2 in the 3D view: two clicks on a line (or on an object with a drawn profile) ->
// traced both ways; a click beyond an end continues the line only where the click matches it;
// Enter keeps it ("SLAM – cloud" / LINIE, ZNACENIE, PROFILY), Esc throws it away, Backspace undoes.

#include "KeyGuard.h"
#include "ScreenPick.h"
#include "TraceV2.h"

#include <ccOverlayDialog.h>

#include <QColor>
#include <QVariantMap>

#include <memory>
#include <string>
#include <vector>

class ccMainAppInterface;
class ccPointCloud;
class ccPolyline;
class ccHObject;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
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
		K_MARKING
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
		W_PROFILE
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
	};

	void onClick(int x, int y);
	void handlePoint(const edgecore::Vertex& P);
	void onShortcut(int key);

	void traceNew(const edgecore::Vertex& a, const edgecore::Vertex& b, bool fixedAnchor = false);
	//! the two cross-sections side by side (at both clicks): the exact points are picked there
	bool pickSeedInSections(edgecore::Vertex& a, edgecore::Vertex& b);
	void addManualVertex(const edgecore::Vertex& P);
	void stepOn();          //!< arrow up: follow on at the active end (stepping: a few stations)
	void dropLastVertex();  //!< arrow down: the last vertex at the active end
	void pushUndo() { m_undo.push_back(m_cur); }
	bool correctNear(const edgecore::Vertex& P, bool& handled);
	void setEditMode(int m);
	QString modeHint() const;
	void continueAt(const edgecore::Vertex& P);
	void commit();
	void discard();
	bool undo();

	v2::Params params() const;
	int what() const;
	edgecore::PointSource* source();
	void fillFields();
	void fillProfiles();
	void editProfile();
	void updateUi();
	void loadSettings();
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

	QString settingsGroup() const { return m_kind == K_MARKING ? QStringLiteral("qSlamTraceV2Mark") : QStringLiteral("qSlamTraceV2"); }
	//! a polyline for the result, straightened as chosen (straight stretches / arcs), with the DXF arcs kept
	ccPolyline* outputPolyline(const std::vector<edgecore::Vertex>& L, bool closed, const QString& name, const QColor& color, const QString& layer) const;
	void updateExtras();

	Kind m_kind = K_LINES;
	ccMainAppInterface* m_app = nullptr;
	ccPointCloud* m_cloud = nullptr;
	std::shared_ptr<edgecore::TileSource> m_src;
	QString m_srcKey;

	Current m_cur;
	std::vector<Current> m_undo;          //!< states of the current line before each change
	std::vector<unsigned> m_done;         //!< committed holders (Backspace removes the last one)
	int m_stage = 0;                      //!< 0 first click, 1 second click, 2 line active
	int m_editMode = 0;                   //!< 0 auto, 1 stepping, 2 manual (vertices by hand)
	bool m_activeFront = true;            //!< the end the arrows and manual vertices work at
	edgecore::Vertex m_first{0, 0, 0};
	unsigned m_groupID = 0;
	int m_counter = 0;

	// preview (in the window's own DB)
	std::vector<ccPolyline*> m_prevLines;
	ccPointCloud* m_prevMarks = nullptr;

	slamkit::ClickDetector* m_clicker = nullptr;
	slamkit::DeleteGuard m_delGuard;

	// panel
	QScrollArea* m_scroll = nullptr;
	QWidget* m_content = nullptr;
	QComboBox* m_what = nullptr;
	QWidget* m_profileBox = nullptr;
	QComboBox* m_profile = nullptr;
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
	QWidget* m_whatRow = nullptr;
	QDoubleSpinBox* m_tol = nullptr;
	QCheckBox* m_both = nullptr;
	QCheckBox* m_pieces = nullptr;
	QCheckBox* m_smooth = nullptr;
	QCheckBox* m_seedSec = nullptr;
	QDoubleSpinBox* m_stepCount = nullptr;
	class QButtonGroup* m_modeGroup = nullptr;
	QCheckBox* m_cue[v2::CUE_COUNT] = {nullptr, nullptr, nullptr, nullptr};
	QComboBox* m_intField = nullptr;
	QLabel* m_info = nullptr;
	QLabel* m_result = nullptr;
};
