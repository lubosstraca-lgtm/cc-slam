#pragma once
// SLAM find: window of the drawing by example

#include "KeyGuard.h"
#include "PatternFind.h"
#include "ScreenPick.h"

#include <CCGeom.h>

#include <ccOverlayDialog.h>

#include <map>
#include <memory>
#include <vector>

class ccGLWindowInterface;
class ccHObject;
class ccMainAppInterface;
class ccPointCloud;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QScrollArea;
class QSpinBox;
class QTableWidget;
class QToolButton;

namespace slamkit
{
namespace win
{
class InfoBox;
class SettingsDialog;
} // namespace win
} // namespace slamkit

//! window in the corner of the 3D view (slamkit/cc/ToolWindow.h)
class FindTool : public ccOverlayDialog
{
public:
	explicit FindTool(ccMainAppInterface* app, QWidget* parent = nullptr);
	~FindTool() override;

	//! the cloud that is searched; false if it has no points
	bool setCloud(ccPointCloud* cloud);
	bool start() override;
	void stop(bool accepted) override;

private:
	enum State
	{
		S_NO = 0,
		S_YES = 1,
		S_DRAWN = 2
	};
	struct Item
	{
		patfind::Hit hit;
		patfind::Placed placed;
		std::vector<uint32_t> points; //!< for the display
		int state = S_NO;
		bool byHand = false; //!< decided by the user, the limit does not change it
	};
	struct Drawn
	{
		double x, y, z, reach;
		unsigned holder; //!< unique ID of the result in the DB
	};

	// the example
	void onClick(int x, int y);
	void onKey(int key);
	void setKind(int kind);
	void regionChanged();
	void showRegion();
	void remake();
	void newExample();
	// the search and the list
	void find();
	void applyLimit();
	void place();
	void decide(int state);
	void step(int by);
	void fillTable();
	void fillRow(int row);
	void rowChanged();
	void count();
	void zoomTo(int row);
	// the results
	void draw();
	void undoDraw();
	void exportCsv();
	void exportDxf();

	void showPreview();
	void clearPreview();
	bool cloudOpen();
	bool ensureFinder();
	void openSettings();
	void loadSettings(bool defaults = false);
	void saveSettings() const;
	void info(const QString& html);
	void guide();
	void fitPanel();
	QString exampleText() const;

	ccMainAppInterface* m_app;
	ccPointCloud* m_cloud = nullptr;
	unsigned m_cloudId = 0;
	std::unique_ptr<patfind::Finder> m_finder;
	unsigned m_finderSize = 0;
	int m_clipRevision = -1, m_shapeRevision = -1; //!< the clips the finder was built with

	int m_stage = 0; //!< 0 nothing marked, 1 example marked, 2 results
	patfind::Region m_region;
	patfind::Example m_example;
	patfind::Figure m_figure;
	double m_click[3] = {0, 0, 0};
	bool m_keepRadius = false; //!< the radius was set by hand (FLAT)
	bool m_filling = false;    //!< the fields are being filled by the program
	std::vector<Item> m_items;
	std::vector<Drawn> m_drawn;
	std::vector<unsigned> m_undo; //!< results drawn in this session (unique IDs), the last one goes first
	int m_counter = 0;            //!< of the examples drawn

	QWidget* m_content = nullptr;
	QScrollArea* m_scroll = nullptr;
	QLabel* m_cloudInfo = nullptr;
	slamkit::win::InfoBox* m_info = nullptr;
	slamkit::win::SettingsDialog* m_settings = nullptr;
	QToolButton* m_bShape = nullptr;
	QToolButton* m_bFlat = nullptr;
	QDoubleSpinBox* m_radius = nullptr;
	QDoubleSpinBox* m_bottom = nullptr; //!< above the ground
	QDoubleSpinBox* m_top = nullptr;
	QWidget* m_heights = nullptr;
	QWidget* m_marked = nullptr; //!< size of the example
	QPushButton* m_bFind = nullptr;
	QPushButton* m_bNew = nullptr;
	QWidget* m_results = nullptr;
	QSpinBox* m_limit = nullptr;
	QTableWidget* m_table = nullptr;
	QLabel* m_count = nullptr;
	QCheckBox* m_zoom = nullptr;
	QComboBox* m_layer = nullptr;
	QToolButton* m_dPoint = nullptr;
	QToolButton* m_dOutline = nullptr;
	QToolButton* m_dAxis = nullptr;
	QComboBox* m_outline = nullptr;
	QPushButton* m_bDraw = nullptr;
	QPushButton* m_bUndo = nullptr;
	QPushButton* m_bCsv = nullptr;
	QSpinBox* m_lowest = nullptr;
	QSpinBox* m_most = nullptr;
	QSpinBox* m_decimals = nullptr;

	slamkit::ClickDetector* m_clicker = nullptr;
	slamkit::KeyCatcher* m_keys = nullptr;
	slamkit::DeleteGuard m_deleteGuard;

	ccHObject* m_marks = nullptr;       //!< lines and numbers (own DB of the 3D view)
	ccPointCloud* m_colored = nullptr;  //!< points of the example / of the found objects
	ccGLWindowInterface* m_previewWin = nullptr;
};
