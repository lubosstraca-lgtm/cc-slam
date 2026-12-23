#pragma once
// SLAM check: control of a SLAM cloud on ground control points (GCP)

#include "GcpCore.h"
#include "GcpIO.h"
#include "RunIndex.h"
#include "ScreenPick.h"

#include <CCGeom.h>

#include <ccOverlayDialog.h>

#include <QPointer>

#include <map>
#include <memory>
#include <vector>

class ccMainAppInterface;
class ccPointCloud;
class ccHObject;
class ccGLWindowInterface;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QTableWidget;
class QPushButton;

namespace slamkit
{
namespace win
{
class InfoBox;
class SettingsDialog;
} // namespace win
} // namespace slamkit
class QScrollArea;

//! window in the corner of the 3D view (slamkit/cc/ToolWindow.h)
class GcpTool : public ccOverlayDialog
{
public:
	explicit GcpTool(ccMainAppInterface* app, QWidget* parent = nullptr);
	~GcpTool() override;

	//! the clouds to check (the selected ones); returns false if none has points
	bool setClouds(const std::vector<ccPointCloud*>& clouds);

	struct Gcp
	{
		QString name;
		bool hasRef = false;           //!< coordinates from the field (otherwise only a found target)
		double c1 = 0, c2 = 0, z = 0;  //!< file coordinates
		bool hasZ = false;
		CCVector3d ref;                //!< global cloud coordinates of the field point (or the click)
		int target = gcp::TARGET_CHECKER;
		int dims = 3;                  //!< 1 = height only, 2 = position only, 3 = both
		int state = 0;                 //!< 0 not searched, 1 found, 2 manual, 3 not found, 4 doubtful
		int cover = -1;                //!< cloud points at the field point: -1 unknown, 0 outside the clouds, 1 inside
		bool manualSet = false;
		CCVector3d manual;             //!< global, clicked centre
		gcp::Detection det;
		CCVector3d found;              //!< global centre
	};

	void stop(bool accepted) override;

private:
	void loadFile();
	void addByClick();
	void removeSelected();
	void runSelected(bool all);
	void manualCentre();
	void zoomTo(int row);
	void onClick(int x, int y);
	void refreshTable();
	void refreshRow(int row);
	void refreshSummary();
	void showImage(int row);
	void updateMarkers();
	void exportCsv();
	void exportDxf();
	void exportPdf();
	QString summaryHtml() const;
	gcp::Params params() const;
	bool residuals(const Gcp& g, double& d1, double& d2, double& dz) const;
	bool fails(const Gcp& g) const;
	//! which field points lie in the clouds (a point with no cloud points around it = outside the scan)
	void updateCoverage();
	//! listed in the table / summary / exports (the "only in the clouds" filter)
	bool shown(const Gcp& g) const;
	QString stateText(const Gcp& g) const;
	ccGLWindowInterface* window() const;
	void loadSettings(bool defaults = false);
	void openSettings();
	void applyWidth();
	void fitPanel();
	void info(const QString& html);
	//! false (and says so) if a cloud was closed while the window is open
	bool cloudsOpen();
	//! the next step, by the state of the points
	void guide();
	void saveSettings() const;

	ccMainAppInterface* m_app;
	std::vector<ccPointCloud*> m_clouds;
	std::vector<unsigned> m_cloudIds; //!< unique IDs of m_clouds
	std::map<ccPointCloud*, std::unique_ptr<slamkit::RunIndex>> m_index;
	std::vector<Gcp> m_gcps;
	gcpio::Mapping m_map;
	bool m_hasMap = false;

	QComboBox* m_profile = nullptr;
	QComboBox* m_target = nullptr;
	QComboBox* m_dims = nullptr;
	QDoubleSpinBox* m_search = nullptr;
	QDoubleSpinBox* m_square = nullptr;
	QDoubleSpinBox* m_mark = nullptr;
	QDoubleSpinBox* m_tolXY = nullptr;
	QDoubleSpinBox* m_tolZ = nullptr;
	QCheckBox* m_onlyInCloud = nullptr;
	QTableWidget* m_table = nullptr;
	QLabel* m_image = nullptr;
	QLabel* m_detail = nullptr;
	QLabel* m_summary = nullptr;
	slamkit::win::InfoBox* m_status = nullptr;
	slamkit::win::SettingsDialog* m_settings = nullptr;
	QWidget* m_content = nullptr;
	QScrollArea* m_scroll = nullptr;
	QWidget* m_results = nullptr; //!< table, selected point, summary (hidden without points)
	QLabel* m_cloudInfo = nullptr;
	QCheckBox* m_wide = nullptr;
	QComboBox* m_selTarget = nullptr; //!< of the selected points
	QComboBox* m_selDims = nullptr;
	QWidget* m_selected = nullptr;    //!< image and tools of the selected point
	std::vector<QPushButton*> m_needPoints; //!< enabled once there are points
	bool m_noIntensity = false;

	slamkit::ClickDetector* m_clicker = nullptr;
	int m_pickMode = 0; //!< 1 = add a point, 2 = manual centre of the selected row
	QPointer<QObject> m_winGuard;
	ccHObject* m_group = nullptr; //!< markers being built
	unsigned m_groupID = 0;       //!< markers in the DB (unique ID)
};
