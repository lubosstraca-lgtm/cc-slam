#pragma once
// SLAM panorámy - dokovateľné okno: stanoviská z camera.csv, prehliadač, prepojenie s 3D,
// čiary z CloudCompare (DXF, výstupy SLAM pluginov) v panoráme, zákryt a meranie z mračna

#include "PanoCore.h"
#include "PanoView.h"

#include <QDockWidget>
#include <QPointer>

#include <deque>
#include <map>
#include <memory>
#include <set>
#include <vector>

class ccMainAppInterface;
class ccHObject;
class ccPointCloud;
class ccPolyline;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QSpinBox;
class QTimer;
class QToolButton;

namespace slamkit
{
class ClickDetector;
}

class PanoDock : public QDockWidget
{
	Q_OBJECT
public:
	PanoDock(ccMainAppInterface* app, QWidget* parent);
	~PanoDock() override;

	//! dialóg na výber camera.csv; true ak sa načítalo
	bool askLoad();
	bool loadCsv(const QString& path);
	bool hasStations() const { return !m_st.empty(); }

	//! automatický test (Linux / vývojár): SLAMKIT_PANO_TEST="camera.csv;index;yaw;pitch;fov;out.png"
	//! načíta stanoviská, nastaví pohľad, počká na panorámu a hĺbku, uloží okno, odmeria bod v strede
	//! a vzdialenosť k bodu vpravo, uloží 3D okno (out_3d.png) a ukončí CloudCompare
	void runTest(const QString& spec);

protected:
	void hideEvent(QHideEvent*) override;
	void showEvent(QShowEvent*) override;

private:
	// stanoviská a obrázky
	void setStation(int i, bool keepView = true);
	void requestImage(int i, bool current);
	QString imagePath(int i) const;
	void prefetchAround(int i);
	void updateHud();

	// 3D
	void createEntities(const QString& csvPath);
	ccHObject* liveEntity(unsigned id) const;
	void updateCone();
	void setClick3D(bool on);
	void onClick3D(int x, int y);

	// mračno a čiary
	void refillCloudCombo();
	void prepareCloud();
	ccPointCloud* depthCloud() const;
	bool gatherLines(bool force);
	void rebuildOverlay();
	void applyDepthResult(int station, std::shared_ptr<panocore::DepthMap> dm, std::vector<panocore::VisPiece> pieces, unsigned gen);

	// interakcia v panoráme
	void onClicked(QPointF pos, Qt::KeyboardModifiers mods);
	void onDoubleClicked(QPointF pos);
	void onNavigate(int key);
	void onContextMenu(QPointF pos, QPoint global);
	bool pickAt(const QPointF& pos, panocore::Vec3& P) const;
	void addPointToDB(const panocore::Vec3& P);
	void lookAt(const panocore::Vec3& P);

	ccMainAppInterface* m_app = nullptr;
	PanoView* m_view = nullptr;

	// stanoviská
	std::vector<panocore::Station> m_st;
	QString m_csvDir;
	int m_cur = -1;
	unsigned m_gen = 0; //!< zmena stanoviska / prekrytia (zahodí neaktuálne výsledky z vlákien)

	// cache panorám (LRU)
	std::map<int, std::shared_ptr<const PanoLevels>> m_cache;
	std::deque<int> m_lru;
	std::set<int> m_loading;

	// entity v DB
	unsigned m_groupId = 0, m_stationsId = 0, m_coneId = 0, m_pointsId = 0;
	QTimer* m_coneTimer = nullptr;

	// mračno pre zákryt a meranie
	unsigned m_cloudId = 0;
	size_t m_cloudSize = 0;
	std::shared_ptr<panocore::GridIndex> m_grid;
	std::shared_ptr<panocore::DepthMap> m_depth; //!< pre m_cur
	int m_depthStation = -1;

	// čiary
	struct Lines
	{
		std::vector<std::vector<panocore::Vec3>> pts;
		std::vector<char> closed;
		std::vector<PanoView::LineStyle> styles;
		size_t signature = 0;
	};
	std::shared_ptr<const Lines> m_lines;
	QTimer* m_watchTimer = nullptr;

	// merania
	std::vector<PanoView::Marker> m_markers;
	bool m_haveLast = false;
	panocore::Vec3 m_last{0, 0, 0};

	// klik v 3D
	slamkit::ClickDetector* m_clicker = nullptr;
	bool m_click3D = false;

	// ovládanie
	QSpinBox* m_spin = nullptr;
	QLabel* m_info = nullptr;
	QComboBox* m_cloudCombo = nullptr;
	QToolButton* m_prepBtn = nullptr;
	QCheckBox* m_chkLines = nullptr;
	QComboBox* m_hiddenCombo = nullptr;
	QCheckBox* m_chkDots = nullptr;
	QDoubleSpinBox* m_radius = nullptr;
	QCheckBox* m_chkCone = nullptr;
	QToolButton* m_click3DBtn = nullptr;
	QLabel* m_status = nullptr;
};
