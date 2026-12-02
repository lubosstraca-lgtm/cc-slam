#include "PanoDock.h"

#include "BuildInfo.h"
#include "CCCompat.h"
#include "RunProgress.h"
#include "ScreenPick.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccGLWindowSignalEmitter.h>
#include <ccHObject.h>
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>

// Qt
#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDesktopServices>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QHideEvent>
#include <QShowEvent>
#include <QImageReader>
#include <QLabel>
#include <QMainWindow>
#include <QMenu>
#include <QMessageBox>
#include <QPointer>
#include <QSettings>
#include <QSpinBox>
#include <QThreadPool>
#include <QTimer>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>

using namespace panocore;

namespace
{
const char* kMeta = "SlamPano";
constexpr double kDeg = kPi / 180.0;
constexpr size_t kCacheSize = 5;
constexpr size_t kMaxIndexedPoints = 60000000; // 240 MB indexu
constexpr int kDepthCells = 1800;             // 0.2° na bunku

QString tag()
{
	return QStringLiteral("[SLAM panorámy] ");
}

QString fmt(double v, int dec = 3)
{
	return QString::number(v, 'f', dec);
}

//! azimut od +Y (sever v zobrazení S-JTSK so zápornými súradnicami), v smere hodín
double azimuthDeg(double yaw)
{
	double a = 90.0 - yaw / kDeg;
	a = std::fmod(a, 360.0);
	if (a < 0)
		a += 360.0;
	return a;
}

std::shared_ptr<PanoLevels> loadLevels(const QString& path, QString& err)
{
	QImageReader rd(path);
	rd.setAutoTransform(false);
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
	QImageReader::setAllocationLimit(2048); // MB; panorámy 11k x 5.5k a viac
#endif
	QImage img = rd.read();
	if (img.isNull())
	{
		err = rd.errorString();
		return nullptr;
	}
	auto lv = std::make_shared<PanoLevels>();
	lv->level.push_back(img.convertToFormat(QImage::Format_RGB32));
	for (int k = 0; k < 2; ++k)
	{
		const QImage& src = lv->level.back();
		if (src.width() < 512)
			break;
		PanoImage pi{reinterpret_cast<const uint32_t*>(src.constBits()), src.width(), src.height(), int(src.bytesPerLine() / 4)};
		std::vector<uint32_t> half;
		int W2 = 0, H2 = 0;
		halve(pi, half, W2, H2);
		QImage dst(W2, H2, QImage::Format_RGB32);
		for (int y = 0; y < H2; ++y)
			std::copy(half.begin() + std::ptrdiff_t(y) * W2, half.begin() + std::ptrdiff_t(y + 1) * W2, reinterpret_cast<uint32_t*>(dst.scanLine(y)));
		lv->level.push_back(dst);
	}
	return lv;
}

CCVector3 toPC(const CCVector3d& d)
{
	return CCVector3(PointCoordinateType(d.x), PointCoordinateType(d.y), PointCoordinateType(d.z));
}

bool isOurs(const ccHObject* e)
{
	for (const ccHObject* p = e; p; p = p->getParent())
		if (p->hasMetaData(kMeta))
			return true;
	return false;
}
} // namespace

PanoDock::PanoDock(ccMainAppInterface* app, QWidget* parent)
    : QDockWidget("SLAM panorámy", parent)
    , m_app(app)
{
	setObjectName("SlamPanoDock");
	setAllowedAreas(Qt::AllDockWidgetAreas);

	auto* body = new QWidget(this);
	auto* lay = new QVBoxLayout(body);
	lay->setContentsMargins(4, 4, 4, 4);
	lay->setSpacing(4);

	// riadok 1: stanoviská
	auto* row1 = new QHBoxLayout();
	auto* loadBtn = new QToolButton(body);
	loadBtn->setText("camera.csv…");
	loadBtn->setToolTip("Načítať stanoviská panorám: output/camera.csv z OmniSLAM Mapper\n(panorámy output/camera/*_pano.jpg)\n" +
	                    slamkit::buildInfo());
	connect(loadBtn, &QToolButton::clicked, this, [this]() { askLoad(); });
	row1->addWidget(loadBtn);
	auto* prevBtn = new QToolButton(body);
	prevBtn->setText("◀");
	prevBtn->setToolTip("Predošlá panoráma (←)");
	connect(prevBtn, &QToolButton::clicked, this, [this]() { onNavigate(Qt::Key_Left); });
	row1->addWidget(prevBtn);
	m_spin = new QSpinBox(body);
	m_spin->setToolTip("Číslo panorámy (stĺpec index v camera.csv)");
	m_spin->setKeyboardTracking(false);
	m_spin->setEnabled(false);
	row1->addWidget(m_spin);
	auto* nextBtn = new QToolButton(body);
	nextBtn->setText("▶");
	nextBtn->setToolTip("Ďalšia panoráma (→)");
	connect(nextBtn, &QToolButton::clicked, this, [this]() { onNavigate(Qt::Key_Right); });
	row1->addWidget(nextBtn);
	m_info = new QLabel(body);
	row1->addWidget(m_info, 1);
	m_click3DBtn = new QToolButton(body);
	m_click3DBtn->setText("Klik v 3D → panoráma");
	m_click3DBtn->setCheckable(true);
	m_click3DBtn->setToolTip("Klikni bod v 3D okne: otvorí sa najbližšia panoráma natočená na ten bod");
	connect(m_click3DBtn, &QToolButton::toggled, this, [this](bool on) { setClick3D(on); });
	row1->addWidget(m_click3DBtn);
	m_chkCone = new QCheckBox("Smer v 3D", body);
	m_chkCone->setChecked(true);
	m_chkCone->setToolTip("V 3D okne ukazuje stanovisko a smer pohľadu (oranžový výsek)");
	connect(m_chkCone, &QCheckBox::toggled, this, [this](bool) { updateCone(); });
	row1->addWidget(m_chkCone);
	lay->addLayout(row1);

	// riadok 2: mračno a prekrytie
	auto* row2 = new QHBoxLayout();
	row2->addWidget(new QLabel("Mračno:", body));
	m_cloudCombo = new QComboBox(body);
	m_cloudCombo->setToolTip("Mračno pre zákryt čiar, body v panoráme a meranie klikom");
	m_cloudCombo->setSizeAdjustPolicy(QComboBox::AdjustToContents);
	row2->addWidget(m_cloudCombo);
	m_prepBtn = new QToolButton(body);
	m_prepBtn->setText("Pripraviť");
	m_prepBtn->setToolTip("Zaindexuje mračno (pri 10 GB pár sekúnd). Potom sa čiary za stenami zobrazia\n"
	                      "čiarkovane a klikom do panorámy sa meria bod mračna.");
	connect(m_prepBtn, &QToolButton::clicked, this, [this]() { prepareCloud(); });
	row2->addWidget(m_prepBtn);
	m_chkLines = new QCheckBox("Čiary", body);
	m_chkLines->setChecked(true);
	m_chkLines->setToolTip("Viditeľné polyline z CloudCompare: DXF (File → Open), výsledky SLAM vektorizácie, TreeSeg, …");
	connect(m_chkLines, &QCheckBox::toggled, this, [this](bool on) { m_view->setLinesVisible(on); });
	row2->addWidget(m_chkLines);
	m_hiddenCombo = new QComboBox(body);
	m_hiddenCombo->addItem("zakryté čiarkovane");
	m_hiddenCombo->addItem("zakryté skryť");
	m_hiddenCombo->addItem("zakryté plnou");
	m_hiddenCombo->setToolTip("Časti čiar za stenou / objektom podľa mračna");
	connect(m_hiddenCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) { m_view->setHiddenMode(i); });
	row2->addWidget(m_hiddenCombo);
	m_chkDots = new QCheckBox("Body mračna", body);
	m_chkDots->setToolTip("Body mračna premietnuté do panorámy vo farbách ako v 3D (RGB alebo aktívne skalárne pole,\n"
	                      "napr. Classification) – kontrola klasifikácie a zarovnania");
	connect(m_chkDots, &QCheckBox::toggled, this, [this](bool on) { m_view->setDotsVisible(on); });
	row2->addWidget(m_chkDots);
	row2->addWidget(new QLabel("Dosah", body));
	m_radius = new QDoubleSpinBox(body);
	m_radius->setRange(5, 500);
	m_radius->setValue(60);
	m_radius->setSuffix(" m");
	m_radius->setDecimals(0);
	m_radius->setToolTip("Čiary a body mračna do tejto vzdialenosti od stanoviska");
	connect(m_radius, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) {
		m_depthStation = -1;
		rebuildOverlay();
	});
	row2->addWidget(m_radius);
	row2->addStretch(1);
	lay->addLayout(row2);

	m_view = new PanoView(body);
	lay->addWidget(m_view, 1);
	m_status = new QLabel(body);
	m_status->setTextInteractionFlags(Qt::TextSelectableByMouse);
	m_status->setWordWrap(true);
	lay->addWidget(m_status);
	setWidget(body);

	connect(m_spin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int v) {
		if (m_st.empty())
			return;
		int best = -1;
		for (size_t i = 0; i < m_st.size(); ++i)
			if (best < 0 || std::abs(m_st[i].index - v) < std::abs(m_st[size_t(best)].index - v))
				best = int(i);
		if (best >= 0 && best != m_cur)
			setStation(best);
	});
	connect(m_view, &PanoView::viewChanged, this, [this]() {
		updateHud();
		if (m_coneTimer && !m_coneTimer->isActive())
			m_coneTimer->start();
	});
	connect(m_view, &PanoView::clicked, this, &PanoDock::onClicked);
	connect(m_view, &PanoView::doubleClicked, this, &PanoDock::onDoubleClicked);
	connect(m_view, &PanoView::navigate, this, &PanoDock::onNavigate);
	connect(m_view, &PanoView::contextMenuAt, this, &PanoDock::onContextMenu);

	m_coneTimer = new QTimer(this);
	m_coneTimer->setSingleShot(true);
	m_coneTimer->setInterval(250);
	connect(m_coneTimer, &QTimer::timeout, this, &PanoDock::updateCone);

	// zmeny v DB (nové DXF, výsledky vektorizácie, nové mračno)
	m_watchTimer = new QTimer(this);
	m_watchTimer->setInterval(1500);
	connect(m_watchTimer, &QTimer::timeout, this, [this]() {
		if (!isVisible())
			return;
		refillCloudCombo();
		if (!m_st.empty() && gatherLines(false))
			rebuildOverlay();
	});
	m_watchTimer->start();

	m_clicker = new slamkit::ClickDetector(this);
	m_clicker->onClick = [this](int x, int y) { onClick3D(x, y); };

	refillCloudCombo();
	m_status->setText("Ovládanie: ťahaj = rozhliadnutie, koliesko = zoom, ←/→ predošlá / ďalšia panoráma, ↑/↓ vpred / vzad v smere "
	                  "pohľadu, klik = bod mračna (Shift+klik = vzdialenosť), dvojklik = prejsť tam, pravé tlačidlo = menu.");
}

PanoDock::~PanoDock()
{
	setClick3D(false);
}

void PanoDock::hideEvent(QHideEvent* e)
{
	if (m_click3DBtn && m_click3DBtn->isChecked())
		m_click3DBtn->setChecked(false);
	QDockWidget::hideEvent(e);
	QTimer::singleShot(0, this, [this]() { updateCone(); });
}

void PanoDock::showEvent(QShowEvent* e)
{
	QDockWidget::showEvent(e);
	QTimer::singleShot(0, this, [this]() {
		refillCloudCombo();
		updateCone();
	});
}

// ---------------------------------------------------------------------------------------------
// načítanie

bool PanoDock::askLoad()
{
	QSettings s;
	s.beginGroup("qSlamPano");
	const QString start = s.value("lastCsv", QDir::homePath()).toString();
	const QString path = QFileDialog::getOpenFileName(this, "Stanoviská panorám (OmniSLAM Mapper: output/camera.csv)", start,
	                                                  "camera.csv (camera*.csv);;CSV (*.csv);;Všetky súbory (*.*)");
	if (path.isEmpty())
		return false;
	s.setValue("lastCsv", path);
	return loadCsv(path);
}

bool PanoDock::loadCsv(const QString& path)
{
	QFile f(path);
	if (!f.open(QIODevice::ReadOnly))
	{
		QMessageBox::warning(this, "SLAM panorámy", "Súbor sa nedá otvoriť:\n" + path);
		return false;
	}
	const QByteArray data = f.readAll();
	std::vector<Station> st;
	std::string err;
	if (!parseCameraCsv(std::string(data.constData(), size_t(data.size())), st, err))
	{
		QMessageBox::warning(this, "SLAM panorámy", "camera.csv sa nedá načítať: " + QString::fromStdString(err));
		return false;
	}
	m_st = std::move(st);
	m_csvDir = QFileInfo(path).absolutePath();
	m_cache.clear();
	m_lru.clear();
	m_loading.clear();
	m_depth.reset();
	m_depthStation = -1;
	m_markers.clear();
	m_haveLast = false;
	m_view->setMarkers(m_markers);

	// kontrola: existuje prvá panoráma a je ekvirektangulárna (2:1)?
	const QString first = imagePath(0);
	QImageReader probe(first);
	const QSize sz = probe.size();
	if (!QFileInfo::exists(first))
		m_app->dispToConsole(tag() + "Panoráma " + first + " neexistuje – skontroluj priečinok camera vedľa camera.csv",
		                     ccMainAppInterface::WRN_CONSOLE_MESSAGE);
	else if (sz.isValid() && std::abs(sz.width() - 2 * sz.height()) > 4)
		QMessageBox::warning(this, "SLAM panorámy",
		                     QString("Obrázky nemajú pomer 2:1 (%1 x %2) – nie sú to ekvirektangulárne panorámy.\n"
		                             "Použi output/camera.csv (nie output/original/camera_0.csv s fisheye snímkami).")
		                         .arg(sz.width())
		                         .arg(sz.height()));

	int lo = m_st.front().index, hi = lo;
	for (const Station& s : m_st)
	{
		lo = std::min(lo, s.index);
		hi = std::max(hi, s.index);
	}
	m_spin->blockSignals(true);
	m_spin->setRange(lo, hi);
	m_spin->setEnabled(true);
	m_spin->blockSignals(false);

	createEntities(path);
	m_app->dispToConsole(tag() + QString("%1 panorám z %2 (%3)").arg(m_st.size()).arg(path, slamkit::buildInfo()));

	// mračno: ak je v DB a ešte nie je pripravené, zaindexuje sa hneď
	refillCloudCombo();
	gatherLines(true);
	if (!m_grid && m_cloudCombo->count() > 0)
		prepareCloud();

	// prvé stanovisko, pohľad v smere jazdy
	setStation(0, false);
	if (m_st.size() > 1)
	{
		const Vec3 d = sub(m_st[1].C, m_st[0].C);
		m_view->setDirection(std::atan2(d[1], d[0]), 0);
	}
	show();
	raise();
	return true;
}

QString PanoDock::imagePath(int i) const
{
	if (i < 0 || i >= int(m_st.size()))
		return {};
	const QString rel = QString::fromStdString(m_st[size_t(i)].file);
	const QDir dir(m_csvDir);
	QString p = dir.filePath(rel);
	if (QFileInfo::exists(p))
		return p;
	const QString base = QFileInfo(rel).fileName();
	for (const QString& alt : {dir.filePath("camera/" + base), dir.filePath(base)})
		if (QFileInfo::exists(alt))
			return alt;
	return p;
}

void PanoDock::requestImage(int i, bool current)
{
	if (i < 0 || i >= int(m_st.size()))
		return;
	auto it = m_cache.find(i);
	if (it != m_cache.end())
	{
		m_lru.erase(std::remove(m_lru.begin(), m_lru.end(), i), m_lru.end());
		m_lru.push_back(i);
		if (current)
			m_view->setImage(it->second);
		return;
	}
	if (m_loading.count(i))
		return;
	m_loading.insert(i);
	const QString path = imagePath(i);
	QPointer<PanoDock> self(this);
	const QString csvDir = m_csvDir;
	QThreadPool::globalInstance()->start([self, i, path, csvDir]() {
		QString err;
		std::shared_ptr<const PanoLevels> lv = loadLevels(path, err);
		QMetaObject::invokeMethod(
		    qApp,
		    [self, i, lv, err, path, csvDir]() {
			    if (!self || self->m_csvDir != csvDir)
				    return;
			    self->m_loading.erase(i);
			    if (!lv)
			    {
				    if (i == self->m_cur)
					    self->m_view->setMessage("Panorámu sa nepodarilo načítať:\n" + path + "\n" + err);
				    return;
			    }
			    self->m_cache[i] = lv;
			    self->m_lru.push_back(i);
			    // LRU: zahodí najstaršie okrem aktuálnej
			    while (self->m_lru.size() > kCacheSize)
			    {
				    auto old = std::find_if(self->m_lru.begin(), self->m_lru.end(), [&](int k) { return k != self->m_cur; });
				    if (old == self->m_lru.end())
					    break;
				    self->m_cache.erase(*old);
				    self->m_lru.erase(old);
			    }
			    if (i == self->m_cur)
				    self->m_view->setImage(lv);
		    },
		    Qt::QueuedConnection);
	});
}

void PanoDock::prefetchAround(int i)
{
	requestImage(i + 1, false);
	requestImage(i - 1, false);
	const int fwd = stationToward(m_st, i, m_view->yaw());
	if (fwd >= 0)
		requestImage(fwd, false);
}

void PanoDock::setStation(int i, bool keepView)
{
	if (i < 0 || i >= int(m_st.size()))
		return;
	(void)keepView; // pohľad (azimut, sklon) sa drží vo svete, pri prechode sa nemení
	m_cur = i;
	++m_gen;
	if (m_depthStation != i)
		m_depth.reset();
	auto it = m_cache.find(i);
	m_view->setMessage(QString());
	m_view->setStation(m_st[size_t(i)], it != m_cache.end() ? it->second : nullptr);
	m_view->setMarkers(m_markers);
	requestImage(i, true);
	prefetchAround(i);
	m_spin->blockSignals(true);
	m_spin->setValue(m_st[size_t(i)].index);
	m_spin->blockSignals(false);
	updateHud();
	updateCone();
	rebuildOverlay();
}

void PanoDock::updateHud()
{
	if (m_cur < 0)
	{
		m_view->setHud({}, {});
		return;
	}
	const Station& s = m_st[size_t(m_cur)];
	m_info->setText(QString("%1 / %2  %3").arg(m_cur + 1).arg(m_st.size()).arg(QString::fromStdString(s.file)));
	const QString top = QString("Panoráma %1   ·   X %2  Y %3  Z %4\nazimut %5°   sklon %6°   zorné pole %7°")
	                        .arg(s.index)
	                        .arg(fmt(s.C[0], 2), fmt(s.C[1], 2), fmt(s.C[2], 2))
	                        .arg(fmt(azimuthDeg(m_view->yaw()), 1), fmt(m_view->pitch() / kDeg, 1), fmt(m_view->fov() / kDeg, 0));
	QString bottom;
	if (!m_grid)
		bottom = "Bez pripraveného mračna: čiary bez zákrytu, meranie klikom nefunguje (Mračno → Pripraviť)";
	m_view->setHud(top, bottom);
}

// ---------------------------------------------------------------------------------------------
// entity v 3D

ccHObject* PanoDock::liveEntity(unsigned id) const
{
	if (!id || !m_app || !m_app->dbRootObject())
		return nullptr;
	return m_app->dbRootObject()->find(id);
}

void PanoDock::createEntities(const QString& csvPath)
{
	if (ccHObject* old = liveEntity(m_groupId))
		m_app->removeFromDB(old);
	m_groupId = m_stationsId = m_coneId = m_pointsId = 0;
	if (m_st.empty())
		return;

	// posun ako mračno v DB (ak súradnice sedia), inak zaokrúhlené prvé stanovisko
	const Vec3& C0 = m_st.front().C;
	CCVector3d shift(-std::floor(C0[0] / 1000.0) * 1000.0, -std::floor(C0[1] / 1000.0) * 1000.0, 0.0);
	double scale = 1.0;
	if (ccHObject* root = m_app->dbRootObject())
	{
		ccHObject::Container clouds;
		root->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, true);
		for (ccHObject* e : clouds)
		{
			auto* pc = ccHObjectCaster::ToPointCloud(e);
			if (!pc || isOurs(pc))
				continue;
			const CCVector3d s = pc->getGlobalShift();
			const double k = pc->getGlobalScale();
			if (std::abs((C0[0] + s.x) * k) < 1e5 && std::abs((C0[1] + s.y) * k) < 1e5)
			{
				shift = s;
				scale = k;
				break;
			}
		}
	}
	auto local = [&](const Vec3& G) {
		return CCVector3(PointCoordinateType((G[0] + shift.x) * scale), PointCoordinateType((G[1] + shift.y) * scale),
		                 PointCoordinateType((G[2] + shift.z) * scale));
	};

	auto* group = new ccHObject("Panorámy – " + QFileInfo(csvPath).dir().dirName() + " (" + QString::number(m_st.size()) + ")");
	group->setMetaData(kMeta, true);
	group->setMetaData("SlamPano.csv", csvPath);

	auto* st = new ccPointCloud("Stanoviská panorám");
	st->setGlobalShift(shift);
	st->setGlobalScale(scale);
	if (st->reserve(unsigned(m_st.size())))
		for (const Station& s : m_st)
			st->addPoint(local(s.C));
	cccompat::setScalarFieldFn(st, "Index panorámy", m_st.size(), [this](size_t i) { return double(m_st[i].index); });
	cccompat::setScalarFieldFn(st, "Čas (timestamp)", m_st.size(), [this](size_t i) { return m_st[i].time; });
	st->setColor(ccColor::Rgba(255, 210, 0, 255));
	st->showColors(true);
	st->showSF(false);
	st->setPointSize(5);
	st->setMetaData(kMeta, true);
	group->addChild(st);

	// trajektória panorám
	{
		auto* vert = new ccPointCloud("vertices");
		vert->setGlobalShift(shift);
		vert->setGlobalScale(scale);
		if (vert->reserve(unsigned(m_st.size())))
			for (const Station& s : m_st)
				vert->addPoint(local(s.C));
		vert->setEnabled(false);
		auto* pl = new ccPolyline(vert);
		if (pl->reserve(vert->size()))
			pl->addPointIndex(0, vert->size());
		pl->addChild(vert);
		pl->setGlobalShift(shift);
		pl->setGlobalScale(scale);
		pl->setColor(ccColor::Rgb(255, 230, 120));
		pl->showColors(true);
		pl->setWidth(1);
		pl->setName("Trajektória panorám");
		pl->setMetaData(kMeta, true);
		group->addChild(pl);
	}
	// výsek pohľadu
	{
		auto* vert = new ccPointCloud("vertices");
		vert->setGlobalShift(shift);
		vert->setGlobalScale(scale);
		vert->reserve(3);
		for (int k = 0; k < 3; ++k)
			vert->addPoint(local(C0));
		vert->setEnabled(false);
		auto* pl = new ccPolyline(vert);
		pl->reserve(3);
		pl->addPointIndex(0, 3);
		pl->setClosed(true);
		pl->addChild(vert);
		pl->setGlobalShift(shift);
		pl->setGlobalScale(scale);
		pl->setColor(ccColor::Rgb(255, 120, 0));
		pl->showColors(true);
		pl->setWidth(3);
		pl->setName("Smer pohľadu");
		pl->setMetaData(kMeta, true);
		group->addChild(pl);
		m_coneId = pl->getUniqueID();
	}
	m_app->addToDB(group, false, true, false, true);
	m_groupId = group->getUniqueID();
	m_stationsId = st->getUniqueID();
}

void PanoDock::updateCone()
{
	auto* pl = ccHObjectCaster::ToPolyline(liveEntity(m_coneId));
	if (!pl || m_cur < 0)
		return;
	const bool on = m_chkCone->isChecked() && isVisible();
	if (pl->isEnabled() != on)
		pl->setEnabled(on);
	if (on)
	{
		auto* v = static_cast<ccPointCloud*>(pl->getAssociatedCloud());
		const Vec3& C = m_st[size_t(m_cur)].C;
		const double yaw = m_view->yaw(), h = std::min(170 * kDeg, m_view->hfov());
		const double L = 12.0;
		const Vec3 pts[3] = {C, add(C, {L * std::cos(yaw + h / 2), L * std::sin(yaw + h / 2), 0}),
		                     add(C, {L * std::cos(yaw - h / 2), L * std::sin(yaw - h / 2), 0})};
		for (unsigned k = 0; k < 3 && k < v->size(); ++k)
			*const_cast<CCVector3*>(v->getPointPersistentPtr(k)) = toPC(v->toLocal3d(CCVector3d(pts[k][0], pts[k][1], pts[k][2])));
		v->invalidateBoundingBox();
	}
	m_app->redrawAll(false);
}

void PanoDock::setClick3D(bool on)
{
	if (on == m_click3D)
		return;
	ccGLWindowInterface* win = m_app ? m_app->getActiveGLWindow() : nullptr;
	if (on)
	{
		if (!win)
		{
			if (m_click3DBtn)
				m_click3DBtn->setChecked(false);
			return;
		}
		m_click3D = true;
		m_clicker->attach(win);
		win->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA | slamkit::ClickDetector::interactionFlags());
		m_status->setText("Klikni bod v 3D okne – otvorí sa najbližšia panoráma natočená naň.");
	}
	else
	{
		m_click3D = false;
		m_clicker->attach(nullptr);
		if (win)
			win->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
	}
}

void PanoDock::onClick3D(int x, int y)
{
	ccGLWindowInterface* win = m_app->getActiveGLWindow();
	auto* st = ccHObjectCaster::ToPointCloud(liveEntity(m_stationsId));
	if (!win || m_st.empty())
		return;
	CCVector3d Pl;
	if (!slamkit::depthPick(win, x, y, Pl))
	{
		m_status->setText("Pod kurzorom v 3D nie je bod.");
		return;
	}
	const CCVector3d G = st ? st->toGlobal3d(Pl) : Pl;
	const Vec3 P{G.x, G.y, G.z};
	const int i = nearestStation(m_st, P);
	if (i < 0)
		return;
	m_markers.push_back({P, "z 3D"});
	if (m_markers.size() > 30)
		m_markers.erase(m_markers.begin());
	setStation(i);
	lookAt(P);
	const double d = norm(sub(P, m_st[size_t(i)].C));
	m_status->setText(QString("Bod z 3D: %1  %2  %3 – panoráma %4 vo vzdialenosti %5 m")
	                      .arg(fmt(P[0]), fmt(P[1]), fmt(P[2]))
	                      .arg(m_st[size_t(i)].index)
	                      .arg(fmt(d, 1)));
	raise();
}

void PanoDock::lookAt(const Vec3& P)
{
	if (m_cur < 0)
		return;
	const Vec3 d = sub(P, m_st[size_t(m_cur)].C);
	m_view->setDirection(std::atan2(d[1], d[0]), std::atan2(d[2], std::hypot(d[0], d[1])));
}

// ---------------------------------------------------------------------------------------------
// mračno a čiary

void PanoDock::refillCloudCombo()
{
	ccHObject* root = m_app ? m_app->dbRootObject() : nullptr;
	std::vector<std::pair<unsigned, QString>> items;
	unsigned largest = 0;
	unsigned largestSize = 0;
	if (root)
	{
		ccHObject::Container clouds;
		root->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, true);
		for (ccHObject* e : clouds)
		{
			auto* pc = ccHObjectCaster::ToPointCloud(e);
			if (!pc || isOurs(pc) || pc->size() < 100)
				continue;
			if (pc->getParent() && pc->getParent()->isA(CC_TYPES::POLY_LINE))
				continue; // vrcholy čiar
			items.push_back({pc->getUniqueID(), QString("%1 (%2 M)").arg(pc->getName()).arg(pc->size() / 1e6, 0, 'f', 1)});
			if (pc->size() > largestSize)
			{
				largestSize = pc->size();
				largest = pc->getUniqueID();
			}
		}
	}
	// bez zmeny nič
	bool same = int(items.size()) == m_cloudCombo->count();
	for (size_t i = 0; same && i < items.size(); ++i)
		same = m_cloudCombo->itemData(int(i)).toUInt() == items[i].first && m_cloudCombo->itemText(int(i)) == items[i].second;
	if (same)
		return;
	const unsigned keep = m_cloudId ? m_cloudId : (m_cloudCombo->count() ? m_cloudCombo->currentData().toUInt() : largest);
	m_cloudCombo->blockSignals(true);
	m_cloudCombo->clear();
	int sel = -1;
	for (size_t i = 0; i < items.size(); ++i)
	{
		m_cloudCombo->addItem(items[i].second, items[i].first);
		if (items[i].first == keep)
			sel = int(i);
		if (sel < 0 && items[i].first == largest)
			sel = int(i);
	}
	if (sel >= 0)
		m_cloudCombo->setCurrentIndex(sel);
	m_cloudCombo->blockSignals(false);
	m_prepBtn->setEnabled(!items.empty());
	// pripravené mračno zmizlo z DB
	if (m_grid && !depthCloud())
	{
		m_grid.reset();
		m_depth.reset();
		m_depthStation = -1;
		m_cloudId = 0;
		rebuildOverlay();
		updateHud();
	}
}

ccPointCloud* PanoDock::depthCloud() const
{
	auto* pc = ccHObjectCaster::ToPointCloud(liveEntity(m_cloudId));
	if (!pc || pc->size() != m_cloudSize)
		return nullptr;
	return pc;
}

void PanoDock::prepareCloud()
{
	const unsigned id = m_cloudCombo->currentData().toUInt();
	auto* pc = ccHObjectCaster::ToPointCloud(liveEntity(id));
	if (!pc || pc->size() == 0)
		return;
	CloudRef ref;
	ref.xyz = reinterpret_cast<const float*>(pc->getPoint(0));
	ref.n = pc->size();
	const CCVector3d s = pc->getGlobalShift();
	ref.shift = {s.x, s.y, s.z};
	ref.scale = pc->getGlobalScale();
	auto grid = std::make_shared<GridIndex>();
	QString err;
	bool ok = false;
	const bool done = slamkit::runWithProgress(
	    m_app->getMainWindow(), "Indexujem mračno pre panorámy…",
	    [&](const slamkit::Progress& pr) {
		    ok = grid->build(ref, kMaxIndexedPoints, [&](double f) { return pr("Indexujem mračno", f); });
	    },
	    err, "SLAM panorámy");
	if (!done || !ok)
	{
		if (!err.isEmpty())
			m_app->dispToConsole(tag() + err, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	m_grid = grid;
	m_cloudId = id;
	m_cloudSize = pc->size();
	m_depth.reset();
	m_depthStation = -1;
	m_app->dispToConsole(tag() + QString("Mračno %1 pripravené (%2 bodov%3)")
	                                 .arg(pc->getName())
	                                 .arg(grid->indexedPoints())
	                                 .arg(grid->stride() > 1 ? QString(", každý %1. bod").arg(grid->stride()) : QString()));
	updateHud();
	rebuildOverlay();
}

bool PanoDock::gatherLines(bool force)
{
	ccHObject* root = m_app ? m_app->dbRootObject() : nullptr;
	if (!root)
		return false;
	ccHObject::Container all;
	root->filterChildren(all, true, CC_TYPES::POLY_LINE, true);
	std::vector<ccPolyline*> use;
	size_t sig = 1469598103934665603ull;
	auto mix = [&sig](size_t v) { sig = (sig ^ v) * 1099511628211ull; };
	for (ccHObject* e : all)
	{
		ccPolyline* pl = ccHObjectCaster::ToPolyline(e);
		if (!pl || pl->is2DMode() || pl->size() < 2 || !pl->isBranchEnabled() || isOurs(pl))
			continue;
		use.push_back(pl);
		mix(pl->getUniqueID());
		mix(pl->size());
		mix(pl->isClosed() ? 1 : 0);
		const ccColor::Rgb& c = pl->getColor();
		mix((size_t(c.r) << 16) | (size_t(c.g) << 8) | c.b);
		mix(size_t(pl->getWidth() * 10));
		if (pl->getAssociatedCloud())
		{
			// posun vrcholov (úprava čiary)
			const CCVector3* p0 = pl->getPoint(0);
			const CCVector3* p1 = pl->getPoint(pl->size() - 1);
			mix(size_t(std::llround((p0->x + p1->x) * 1000.0)));
			mix(size_t(std::llround((p0->y + p1->z) * 1000.0)));
		}
	}
	if (!force && m_lines && m_lines->signature == sig)
		return false;
	auto L = std::make_shared<Lines>();
	L->signature = sig;
	for (ccPolyline* pl : use)
	{
		std::vector<Vec3> pts;
		pts.reserve(pl->size());
		for (unsigned k = 0; k < pl->size(); ++k)
		{
			const CCVector3d G = pl->toGlobal3d(*pl->getPoint(k));
			pts.push_back({G.x, G.y, G.z});
		}
		L->pts.push_back(std::move(pts));
		L->closed.push_back(pl->isClosed() ? 1 : 0);
		const ccColor::Rgb& c = pl->getColor();
		PanoView::LineStyle s;
		s.color = QColor(c.r, c.g, c.b);
		if (s.color.lightness() < 40)
			s.color = QColor(255, 255, 255);
		s.width = std::max(2.0f, float(pl->getWidth()));
		L->styles.push_back(s);
	}
	m_lines = L;
	return true;
}

void PanoDock::rebuildOverlay()
{
	if (m_cur < 0)
		return;
	if (!m_lines)
		gatherLines(true);
	const std::shared_ptr<const Lines> lines = m_lines;
	const Station st = m_st[size_t(m_cur)];
	const double radius = m_radius->value();
	const unsigned gen = ++m_gen;
	const std::shared_ptr<GridIndex> grid = depthCloud() ? m_grid : nullptr;

	if (!grid)
	{
		std::vector<VisPiece> pieces;
		splitByVisibility(lines->pts, lines->closed, st.C, radius, nullptr, pieces);
		m_view->setLines(std::move(pieces), lines->styles);
		m_view->setDots({});
		return;
	}
	// hneď bez zákrytu (ak pre stanovisko ešte nie je hĺbka), zákryt dorobí vlákno
	std::shared_ptr<DepthMap> have = (m_depth && m_depthStation == m_cur) ? m_depth : nullptr;
	if (!have)
	{
		std::vector<VisPiece> pieces;
		splitByVisibility(lines->pts, lines->closed, st.C, radius, nullptr, pieces);
		m_view->setLines(std::move(pieces), lines->styles);
	}
	QPointer<PanoDock> self(this);
	const int station = m_cur;
	QThreadPool::globalInstance()->start([self, grid, have, lines, st, radius, gen, station]() {
		std::shared_ptr<DepthMap> dm = have;
		if (!dm)
		{
			dm = std::make_shared<DepthMap>();
			dm->build(*grid, st.C, std::max(radius, 30.0), kDepthCells);
		}
		std::vector<VisPiece> pieces;
		splitByVisibility(lines->pts, lines->closed, st.C, radius, dm.get(), pieces);
		QMetaObject::invokeMethod(
		    qApp,
		    [self, station, dm, pieces, gen]() mutable {
			    if (self)
				    self->applyDepthResult(station, dm, std::move(pieces), gen);
		    },
		    Qt::QueuedConnection);
	});
}

void PanoDock::applyDepthResult(int station, std::shared_ptr<DepthMap> dm, std::vector<VisPiece> pieces, unsigned gen)
{
	if (gen != m_gen || station != m_cur || !m_lines)
		return;
	m_depth = dm;
	m_depthStation = station;
	m_view->setLines(std::move(pieces), m_lines->styles);

	// body mračna vo farbách ako v 3D
	std::vector<PanoView::Dot> dots;
	ccPointCloud* pc = depthCloud();
	if (pc && dm)
	{
		const bool sf = pc->hasDisplayedScalarField();
		const bool rgb = !sf && pc->hasColors() && pc->colorsShown();
		const double r = std::max(1.0, m_radius->value());
		dots.reserve(dm->cells().size());
		for (const DepthMap::Cell& c : dm->cells())
		{
			QRgb col;
			if (c.id >= pc->size())
				continue;
			if (sf)
			{
				const ccColor::Rgb* p = pc->getPointScalarValueColor(c.id);
				if (!p)
					continue;
				col = qRgb(p->r, p->g, p->b);
			}
			else if (rgb)
			{
				const ccColor::Rgba& p = pc->getPointColor(c.id);
				col = qRgb(p.r, p.g, p.b);
			}
			else
			{
				const double dist = std::sqrt(double(c.d[0]) * c.d[0] + double(c.d[1]) * c.d[1] + double(c.d[2]) * c.d[2]);
				col = QColor::fromHsvF(std::min(0.8, 0.8 * dist / r), 1.0, 1.0).rgb();
			}
			dots.push_back({{c.d[0], c.d[1], c.d[2]}, col & 0xFFFFFFu});
		}
	}
	m_view->setDots(std::move(dots));
}

// ---------------------------------------------------------------------------------------------
// interakcia

bool PanoDock::pickAt(const QPointF& pos, Vec3& P) const
{
	if (!m_depth || m_depthStation != m_cur || !depthCloud())
		return false;
	uint32_t id = 0;
	return m_depth->pick(m_view->rayAt(pos), id, P);
}

void PanoDock::onClicked(QPointF pos, Qt::KeyboardModifiers mods)
{
	if (m_cur < 0)
		return;
	Vec3 P;
	if (!pickAt(pos, P))
	{
		const Vec3 d = m_view->rayAt(pos);
		m_status->setText(QString("Smer: azimut %1°, sklon %2°. %3")
		                      .arg(fmt(azimuthDeg(std::atan2(d[1], d[0])), 2), fmt(std::atan2(d[2], std::hypot(d[0], d[1])) / kDeg, 2))
		                      .arg(m_grid ? QString("Pod kurzorom nie je bod mračna (v dosahu).") : QString("Na meranie vyber mračno a stlač Pripraviť.")));
		return;
	}
	const double dist = norm(sub(P, m_st[size_t(m_cur)].C));
	QString msg;
	QString label;
	if ((mods & Qt::ShiftModifier) && m_haveLast)
	{
		const Vec3 d = sub(P, m_last);
		const double d3 = norm(d), dh = std::hypot(d[0], d[1]);
		label = QString("%1 m").arg(fmt(d3, 3));
		msg = QString("Vzdialenosť: šikmá %1 m, vodorovná %2 m, prevýšenie %3 m   (bod %4  %5  %6)")
		          .arg(fmt(d3), fmt(dh), fmt(d[2]))
		          .arg(fmt(P[0]), fmt(P[1]), fmt(P[2]));
		QGuiApplication::clipboard()->setText(fmt(d3));
	}
	else
	{
		label = QString("Z %1").arg(fmt(P[2], 2));
		msg = QString("Bod: X %1  Y %2  Z %3   (%4 m od stanoviska; skopírované do schránky, Shift+klik = vzdialenosť)")
		          .arg(fmt(P[0]), fmt(P[1]), fmt(P[2]))
		          .arg(fmt(dist, 2));
		QGuiApplication::clipboard()->setText(QString("%1\t%2\t%3").arg(fmt(P[0]), fmt(P[1]), fmt(P[2])));
	}
	m_last = P;
	m_haveLast = true;
	m_markers.push_back({P, label});
	if (m_markers.size() > 30)
		m_markers.erase(m_markers.begin());
	m_view->setMarkers(m_markers);
	m_status->setText(msg);
	m_app->dispToConsole(tag() + msg);
}

void PanoDock::onDoubleClicked(QPointF pos)
{
	if (m_cur < 0)
		return;
	Vec3 P;
	if (pickAt(pos, P))
	{
		int j = nearestStation(m_st, P);
		if (j == m_cur)
		{
			const Vec3 d = sub(P, m_st[size_t(m_cur)].C);
			j = stationToward(m_st, m_cur, std::atan2(d[1], d[0]));
		}
		if (j >= 0 && j != m_cur)
		{
			setStation(j);
			lookAt(P);
		}
		return;
	}
	const Vec3 d = m_view->rayAt(pos);
	const int j = stationToward(m_st, m_cur, std::atan2(d[1], d[0]));
	if (j >= 0)
		setStation(j);
}

void PanoDock::onNavigate(int key)
{
	if (m_cur < 0)
		return;
	int j = -1;
	switch (key)
	{
	case Qt::Key_Left:
	case Qt::Key_PageUp:
		j = m_cur - 1;
		break;
	case Qt::Key_Right:
	case Qt::Key_PageDown:
		j = m_cur + 1;
		break;
	case Qt::Key_Up:
		j = stationToward(m_st, m_cur, m_view->yaw());
		break;
	case Qt::Key_Down:
		j = stationToward(m_st, m_cur, m_view->yaw() + kPi);
		break;
	default:
		break;
	}
	if (j >= 0 && j < int(m_st.size()))
		setStation(j);
}

void PanoDock::addPointToDB(const Vec3& P)
{
	auto* group = liveEntity(m_groupId);
	auto* st = ccHObjectCaster::ToPointCloud(liveEntity(m_stationsId));
	if (!group || !st)
		return;
	auto* pts = ccHObjectCaster::ToPointCloud(liveEntity(m_pointsId));
	const bool fresh = !pts;
	if (fresh)
	{
		pts = new ccPointCloud("Body z panorám");
		pts->copyGlobalShiftAndScale(*st);
		pts->setPointSize(8);
		pts->setMetaData(kMeta, true);
	}
	if (!pts->reserve(pts->size() + 1))
		return;
	pts->addPoint(toPC(pts->toLocal3d(CCVector3d(P[0], P[1], P[2]))));
	pts->invalidateBoundingBox();
	if (fresh)
	{
		group->addChild(pts);
		m_app->addToDB(pts, false, true, false, true);
		m_pointsId = pts->getUniqueID();
	}
	m_app->redrawAll(false);
}

void PanoDock::onContextMenu(QPointF pos, QPoint global)
{
	if (m_cur < 0)
		return;
	Vec3 P;
	const bool have = pickAt(pos, P);
	QMenu menu(this);
	QAction* aCopy = menu.addAction("Kopírovať súradnice bodu");
	QAction* aAdd = menu.addAction("Pridať bod do CloudCompare (Body z panorám)");
	aCopy->setEnabled(have);
	aAdd->setEnabled(have);
	menu.addSeparator();
	QAction* aClear = menu.addAction("Zmazať značky");
	QAction* aOpen = menu.addAction("Otvoriť panorámu v prehliadači obrázkov");
	QAction* aRefresh = menu.addAction("Obnoviť čiary");
	QAction* a = menu.exec(global);
	if (!a)
		return;
	if (a == aCopy)
		QGuiApplication::clipboard()->setText(QString("%1\t%2\t%3").arg(fmt(P[0]), fmt(P[1]), fmt(P[2])));
	else if (a == aAdd)
		addPointToDB(P);
	else if (a == aClear)
	{
		m_markers.clear();
		m_haveLast = false;
		m_view->setMarkers(m_markers);
	}
	else if (a == aOpen)
		QDesktopServices::openUrl(QUrl::fromLocalFile(imagePath(m_cur)));
	else if (a == aRefresh)
	{
		gatherLines(true);
		rebuildOverlay();
	}
}

// ---------------------------------------------------------------------------------------------
// automatický test

void PanoDock::runTest(const QString& spec)
{
	const QStringList t = spec.split(';');
	if (t.size() < 6 || !loadCsv(t[0]))
	{
		fprintf(stderr, "[Pano test] bad spec or csv\n");
		qApp->exit(2);
		return;
	}
	int idx = -1;
	for (size_t i = 0; i < m_st.size(); ++i)
		if (m_st[i].index == t[1].toInt())
			idx = int(i);
	if (idx < 0)
	{
		fprintf(stderr, "[Pano test] station %s not found\n", qPrintable(t[1]));
		qApp->exit(2);
		return;
	}
	m_chkDots->setChecked(!qgetenv("SLAMKIT_PANO_TEST_DOTS").isEmpty());
	setStation(idx);
	m_view->setFov(t[4].toDouble() * kDeg);
	m_view->setDirection(t[2].toDouble() * kDeg, t[3].toDouble() * kDeg);
	const QString out = t[5];
	auto tries = std::make_shared<int>(0);
	auto poll = std::make_shared<std::function<void()>>();
	*poll = [this, out, tries, poll]() {
		const bool img = m_cache.count(m_cur) > 0;
		const bool depth = !m_grid || m_depthStation == m_cur;
		if ((!img || !depth) && ++*tries < 150)
		{
			QTimer::singleShot(200, this, *poll);
			return;
		}
		fprintf(stderr, "[Pano test] image %d depth %d grid %d lines %zu\n", int(img), int(depth), int(bool(m_grid)),
		        m_lines ? m_lines->pts.size() : size_t(0));
		const QPointF c(m_view->width() / 2.0, m_view->height() / 2.0);
		onClicked(c, Qt::NoModifier);
		fprintf(stderr, "[Pano test] click: %s\n", qPrintable(m_status->text()));
		onClicked(c + QPointF(m_view->width() / 6.0, m_view->height() / 8.0), Qt::ShiftModifier);
		fprintf(stderr, "[Pano test] shift+click: %s\n", qPrintable(m_status->text()));
		m_view->repaint();
		grab().save(out);
		updateCone();
		QTimer::singleShot(1500, this, [this, out]() {
			if (QMainWindow* mw = m_app->getMainWindow())
				mw->grab().save(QString(out).replace(".png", "_3d.png"));
			fprintf(stderr, "[Pano test] done\n");
			qApp->exit(0);
		});
	};
	QTimer::singleShot(500, this, *poll);
}
