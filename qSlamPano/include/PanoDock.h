#pragma once
// SLAM panorámy - okno (dok / samostatné / celá obrazovka): stanoviská z camera.csv, prehliadač,
// prepojenie s 3D, vrstvy (fotka, mračno zo stanoviska, čiary), kresba, pasport, štetec klasifikácie,
// GCP, rozmazanie, export pohľadu a fotodokumentácie

#include "PanoCore.h"
#include "PanoView.h"

#include <QColor>
#include <QDockWidget>
#include <QPointer>

#include <atomic>
#include <deque>
#include <map>
#include <memory>
#include <set>
#include <vector>

class ccMainAppInterface;
class ccHObject;
class ccPointCloud;
class ccPolyline;
class QButtonGroup;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QScrollArea;
class QSlider;
class QSpinBox;
class QSplitter;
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

	//! automatický test (Linux / vývojár), pozri qSlamPano.cpp a docs/pano.md
	void runTest(const QString& spec);

protected:
	void hideEvent(QHideEvent*) override;
	void showEvent(QShowEvent*) override;
	bool eventFilter(QObject* o, QEvent* e) override;

private:
	enum Tool
	{
		T_MEASURE = 0,
		T_DRAW,
		T_EDIT,
		T_OBJECT,
		T_BRUSH,
		T_BLUR
	};
	enum Need
	{
		N_LOCAL = 1,  //!< lokálne mračno + hĺbka (nové stanovisko, dosah, rozlíšenie)
		N_IMAGE = 2,  //!< obraz mračna (farby, veľkosť bodu)
		N_PIECES = 4  //!< čiary (zákryt, odchýlky)
	};

	// ---- okno (PanoDock.cpp)
	QWidget* buildSidePanel();
	QWidget* buildToolBar();
	void toggleFullscreen();
	void setTool(int tool);
	void updateHud();
	void status(const QString& msg);

	// ---- stanoviská, obrázky
	void setStation(int i);
	void requestImage(int i, bool current);
	QString imagePath(int i) const;
	void prefetchAround(int i);
	std::shared_ptr<const PanoLevels> loadImageNow(int i);

	// ---- 3D
	void createEntities(const QString& csvPath);
	ccHObject* liveEntity(unsigned id) const;
	ccHObject* ensureGroup(unsigned& id, const QString& name, bool results);
	void updateCone();
	void setClick3D(bool on);
	void onClick3D(int x, int y);
	void lookAt(const panocore::Vec3& P);

	// ---- mračno, vrstvy
	void refillCloudCombo();
	void refillColorCombo();
	void prepareCloud();
	ccPointCloud* depthCloud() const;
	size_t indexLimit() const;
	int cloudResolution() const;
	void updateMemoryLabel();
	void applyColorModeTo3D();
	bool gatherLines(bool force);
	void gatherBlur();
	void refreshObjects();
	void refreshMap();
	//! prepočet údajov stanoviska na pozadí (Need)
	void requestData(int need);
	void scheduleData(int need);

	// ---- nástroje (PanoTools.cpp)
	void onClicked(QPointF pos, Qt::KeyboardModifiers mods);
	void onDoubleClicked(QPointF pos);
	void onHovered(QPointF pos, Qt::KeyboardModifiers mods);
	bool onPress(QPointF pos, Qt::MouseButton b, Qt::KeyboardModifiers mods);
	void onDragged(QPointF pos, Qt::KeyboardModifiers mods);
	void onReleased(QPointF pos, Qt::KeyboardModifiers mods);
	void onCommand(int key, Qt::KeyboardModifiers mods);
	void onNavigate(int key);
	void onContextMenu(QPointF pos, QPoint global);
	bool pickAt(const QPointF& pos, panocore::Vec3& P) const;
	//! bod pre kresbu: prichytenie (vrchol, čiara), obmedzenie (vodorovne, zvislo, pravouhlo), mračno
	bool drawPoint(const QPointF& pos, panocore::Vec3& P, QString* how = nullptr) const;
	void measure(const panocore::Vec3& P, bool distance);
	void updateDraft(bool preview, const panocore::Vec3& p);
	void finishDraft(bool closed);
	bool hotVertex(const QPointF& pos, int& line, int& vertex) const;
	void updateHandles(const QPointF& pos);
	void moveVertex(unsigned id, unsigned vertex, const panocore::Vec3& P, bool record);
	void addObject(const panocore::Vec3& P);
	void addObjectData(const panocore::Vec3& P, const QString& type, const QString& id, const QString& note);
	void editObject(ccPointCloud* pc, unsigned idx);
	bool objectAt(const QPointF& pos, ccPointCloud*& pc, unsigned& idx) const;
	void paintAt(const QPointF& pos);
	void endStroke();
	void undo();
	void addBlur2D(const std::vector<panocore::Vec3>& camDirs);
	void addBlur3D(const panocore::Vec3& P, double size);
	void removeBlurAt(const QPointF& pos);
	void saveBlur2D();
	void loadBlur2D();
	void loadGcp();
	void addPointToDB(const panocore::Vec3& P);

	// ---- export (PanoExport.cpp)
	void exportView();
	void exportPasport();
	void exportDrawing();
	void exportPhotoDoc();
	struct ViewExport
	{
		int w = 1920, h = 1080;
		bool overlays = true, blur = true, mask = false, caption = true;
	};
	bool exportViewTo(const QString& path, const ViewExport& opt);
	bool exportPasportTo(const QString& csvPath);
	bool exportDrawingTo(const QString& dxfPath);
	bool exportPhotoDocTo(const QString& pdfPath);
	void detectPlates();
	QString captionFor(int station) const;

	ccMainAppInterface* m_app = nullptr;
	QWidget* m_body = nullptr;
	QWidget* m_fsWin = nullptr;
	PanoView* m_view = nullptr;
	QSplitter* m_split = nullptr;
	QScrollArea* m_side = nullptr;

	// stanoviská
	std::vector<panocore::Station> m_st;
	QString m_csvDir;
	int m_cur = -1;
	unsigned m_gen = 0;

	// cache panorám (LRU)
	std::map<int, std::shared_ptr<const PanoLevels>> m_cache;
	std::deque<int> m_lru;
	std::set<int> m_loading;

	// entity v DB
	unsigned m_groupId = 0, m_stationsId = 0, m_coneId = 0, m_pointsId = 0;
	unsigned m_drawId = 0, m_pasportId = 0, m_blurId = 0;
	QTimer* m_coneTimer = nullptr;

	// mračno
	unsigned m_cloudId = 0;
	size_t m_cloudSize = 0;
	std::shared_ptr<panocore::GridIndex> m_grid;
	int m_dataStation = -1;
	std::shared_ptr<panocore::LocalCloud> m_lc;
	std::shared_ptr<panocore::DepthMap> m_depth;
	std::shared_ptr<const panocore::CloudImage> m_cimg;
	std::vector<panocore::VisPiece> m_pieces;
	unsigned m_dataGen = 0;
	int m_jobs = 0; //!< bežiace výpočty na pozadí
	std::shared_ptr<std::atomic<unsigned>> m_genShared = std::make_shared<std::atomic<unsigned>>(0u);
	int m_pendingNeed = 0;
	QTimer* m_dataTimer = nullptr;
	//! štetec: lokálne body zoradené podľa riadku panorámy
	std::vector<uint32_t> m_rowOrder, m_rowStart;
	int m_rowH = 0;

	// čiary
	struct Lines
	{
		std::vector<std::vector<panocore::Vec3>> pts;
		std::vector<char> closed;
		std::vector<PanoView::LineStyle> styles;
		std::vector<unsigned> ids; //!< uniqueID polyline
		size_t signature = 0;
	};
	std::shared_ptr<const Lines> m_lines;
	std::vector<std::vector<panocore::Vec3>> m_blurWorld;
	std::vector<unsigned> m_blurWorldIds;
	std::map<int, std::vector<std::vector<panocore::Vec3>>> m_blur2d; //!< index panorámy -> smery v kamere
	QTimer* m_watchTimer = nullptr;

	// nástroje
	int m_tool = T_MEASURE;
	std::vector<PanoView::Marker> m_markers;
	bool m_haveLast = false;
	panocore::Vec3 m_last{0, 0, 0};
	std::vector<panocore::Vec3> m_draft;
	int m_editLine = -1, m_editVertex = -1;
	bool m_editDrag = false;
	struct EditUndo
	{
		unsigned id;
		unsigned vertex;
		panocore::Vec3 old;
	};
	std::vector<EditUndo> m_editUndo;
	std::vector<std::vector<std::pair<uint32_t, float>>> m_brushUndo;
	std::vector<std::pair<uint32_t, float>> m_stroke;
	std::set<uint32_t> m_strokeSet;
	bool m_painting = false;
	QPointF m_rectStart;
	bool m_rectDrag = false;
	std::vector<panocore::NamedPoint> m_gcp;
	QColor m_drawColor = QColor(0, 230, 255);
	std::shared_ptr<PanoView::MapData> m_map;

	// klik v 3D
	slamkit::ClickDetector* m_clicker = nullptr;
	bool m_click3D = false;

	// ovládanie
	QSpinBox* m_spin = nullptr;
	QLabel* m_info = nullptr;
	QToolButton* m_click3DBtn = nullptr;
	QCheckBox* m_chkCone = nullptr;
	QToolButton* m_panelBtn = nullptr;
	QToolButton* m_fsBtn = nullptr;
	QButtonGroup* m_tools = nullptr;
	QLabel* m_status = nullptr;
	QLabel* m_toolHint = nullptr;
	// fotka
	QCheckBox* m_chkPhoto = nullptr;
	QSlider* m_photoOp = nullptr;
	QCheckBox* m_chkMask = nullptr;
	QSpinBox* m_maskAngle = nullptr;
	// mračno
	QComboBox* m_cloudCombo = nullptr;
	QToolButton* m_prepBtn = nullptr;
	QComboBox* m_density = nullptr;
	QLabel* m_memLabel = nullptr;
	QComboBox* m_resCombo = nullptr;
	QCheckBox* m_chkCloud = nullptr;
	QSlider* m_cloudOp = nullptr;
	QComboBox* m_colorCombo = nullptr;
	QDoubleSpinBox* m_pointSize = nullptr;
	QCheckBox* m_chkSync3D = nullptr;
	QDoubleSpinBox* m_radius = nullptr;
	QComboBox* m_localMax = nullptr;
	// čiary
	QCheckBox* m_chkLines = nullptr;
	QComboBox* m_hiddenCombo = nullptr;
	QCheckBox* m_chkDev = nullptr;
	QDoubleSpinBox* m_tol1 = nullptr;
	QDoubleSpinBox* m_tol2 = nullptr;
	// kresba
	QComboBox* m_layerCombo = nullptr;
	QToolButton* m_colorBtn = nullptr;
	QCheckBox* m_chkSnap = nullptr;
	QComboBox* m_constraint = nullptr;
	// pasport
	QComboBox* m_typeCombo = nullptr;
	// klasifikácia
	QComboBox* m_classCombo = nullptr;
	QSpinBox* m_brushSize = nullptr;
	// GCP
	QComboBox* m_gcpCombo = nullptr;
	QCheckBox* m_chkGcp = nullptr;
	// rozmazanie
	QCheckBox* m_chkBlur = nullptr;
	QSpinBox* m_blurSize = nullptr;
	// zobrazenie
	QCheckBox* m_chkMap = nullptr;
};
