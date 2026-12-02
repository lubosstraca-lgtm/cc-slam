#include "PanoDock.h"
#include "PanoShared.h"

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
#include <ScalarField.h>

// Qt
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHideEvent>
#include <QImageReader>
#include <QKeyEvent>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPointer>
#include <QPushButton>
#include <QScreen>
#include <QScrollArea>
#include <QSettings>
#include <QShowEvent>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QThreadPool>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <functional>

using namespace panocore;
using namespace panoshared;

namespace
{
constexpr size_t kCacheSize = 5;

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

QSlider* slider(int value, QWidget* parent)
{
	auto* s = new QSlider(Qt::Horizontal, parent);
	s->setRange(0, 100);
	s->setValue(value);
	return s;
}

//! farba podľa režimu (vo vlákne): rgb, intenzita, klasifikácia, výška, pole, jedna farba
struct ColorSpec
{
	int kind = 5; //!< 0 rgb, 1 intenzita (sivá), 2 klasifikácia, 3 výška, 4 pole (škála), 5 jedna farba
	const unsigned char* rgba = nullptr;
	const CCCoreLib::ScalarField* sf = nullptr;
	uint32_t one = 0xD0D0D0;
};

std::vector<uint32_t> computeColors(const LocalCloud& lc, const ColorSpec& cs)
{
	const size_t n = lc.size();
	std::vector<uint32_t> out(n, 0xFF000000u);
	auto pct = [](std::vector<float> v, double a, double b, float& lo, float& hi) {
		if (v.empty())
		{
			lo = 0, hi = 1;
			return;
		}
		const size_t ia = size_t(a * (v.size() - 1)), ib = size_t(b * (v.size() - 1));
		std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(ia), v.end());
		lo = v[ia];
		std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(ib), v.end());
		hi = v[ib];
		if (hi <= lo)
			hi = lo + 1;
	};
	switch (cs.kind)
	{
	case 0:
		if (!cs.rgba)
			break;
		for (size_t i = 0; i < n; ++i)
		{
			const unsigned char* c = cs.rgba + 4 * size_t(lc.id(i));
			out[i] = (uint32_t(c[0]) << 16) | (uint32_t(c[1]) << 8) | c[2];
		}
		break;
	case 1:
	case 4:
	{
		if (!cs.sf)
			break;
		std::vector<float> sample;
		for (size_t i = 0; i < n; i += std::max<size_t>(1, n / 50000))
		{
			const float v = cs.sf->getValue(lc.id(i));
			if (std::isfinite(v))
				sample.push_back(v);
		}
		float lo, hi;
		pct(sample, 0.02, 0.98, lo, hi);
		for (size_t i = 0; i < n; ++i)
		{
			const float v = cs.sf->getValue(lc.id(i));
			if (!std::isfinite(v))
				continue;
			const double t = std::min(1.0, std::max(0.0, double(v - lo) / double(hi - lo)));
			if (cs.kind == 1)
			{
				const uint32_t g = uint32_t(std::lround(t * 255));
				out[i] = (g << 16) | (g << 8) | g;
			}
			else
				out[i] = rampColor(t);
		}
		break;
	}
	case 2:
		if (!cs.sf)
			break;
		for (size_t i = 0; i < n; ++i)
		{
			const float v = cs.sf->getValue(lc.id(i));
			if (std::isfinite(v))
				out[i] = classColor(int(std::lround(v)));
		}
		break;
	case 3:
	{
		std::vector<float> sample;
		for (size_t i = 0; i < n; i += std::max<size_t>(1, n / 50000))
			sample.push_back(lc.relPtr(i)[2]);
		float lo, hi;
		pct(sample, 0.02, 0.98, lo, hi);
		for (size_t i = 0; i < n; ++i)
			out[i] = rampColor((lc.relPtr(i)[2] - lo) / (hi - lo));
		break;
	}
	default:
		std::fill(out.begin(), out.end(), cs.one);
	}
	return out;
}
} // namespace

// =============================================================================================
// okno

PanoDock::PanoDock(ccMainAppInterface* app, QWidget* parent)
    : QDockWidget("SLAM panorámy", parent)
    , m_app(app)
{
	setObjectName("SlamPanoDock");
	setAllowedAreas(Qt::AllDockWidgetAreas);

	m_body = new QWidget(this);
	auto* lay = new QVBoxLayout(m_body);
	lay->setContentsMargins(3, 3, 3, 3);
	lay->setSpacing(3);
	lay->addWidget(buildToolBar());

	m_split = new QSplitter(Qt::Horizontal, m_body);
	m_view = new PanoView(m_split);
	m_split->addWidget(m_view);
	m_side = new QScrollArea(m_split);
	m_side->setWidgetResizable(true);
	m_side->setWidget(buildSidePanel());
	m_side->setMinimumWidth(330);
	m_split->addWidget(m_side);
	m_split->setStretchFactor(0, 1);
	m_split->setStretchFactor(1, 0);
	m_split->setSizes({900, 340});
	lay->addWidget(m_split, 1);

	// nástroje dole
	auto* bottom = new QHBoxLayout();
	m_tools = new QButtonGroup(m_body);
	m_tools->setExclusive(true);
	const struct
	{
		int id;
		const char* text;
		const char* tip;
	} tools[] = {{T_MEASURE, "Merať", "Klik = bod mračna (súradnice do schránky), Shift+klik = vzdialenosť, dvojklik = prejsť tam"},
	             {T_DRAW, "Kresliť", "Klik = vrchol (na mračno, prichytí sa na vrcholy a čiary), Backspace = späť,\n"
	                                 "Enter / dvojklik = koniec, C = uzavrieť, Esc = zrušiť"},
	             {T_EDIT, "Upraviť", "Ťahaj vrchol čiary (aj DXF) na nové miesto v mračne; Shift = výška ostane; Ctrl+Z = späť"},
	             {T_OBJECT, "Objekt", "Klik = objekt pasportu (typ, číslo, poznámka); pravé tlačidlo na objekte = upraviť / zmazať"},
	             {T_BRUSH, "Štetec", "Ťahaj = zmena triedy (Classification) viditeľných bodov pod štetcom; Ctrl+Z = späť"},
	             {T_BLUR, "Rozmazať", "Klik = kruh len v tejto panoráme, ťahanie = obdĺžnik, Shift+klik = štvorec v priestore\n"
	                                  "(vo všetkých panorámach); pravé tlačidlo na oblasti = zmazať"}};
	for (const auto& t : tools)
	{
		auto* b = new QToolButton(m_body);
		b->setText(t.text);
		b->setToolTip(t.tip);
		b->setCheckable(true);
		b->setChecked(t.id == T_MEASURE);
		m_tools->addButton(b, t.id);
		bottom->addWidget(b);
	}
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
	connect(m_tools, &QButtonGroup::idClicked, this, [this](int id) { setTool(id); });
#else
	connect(m_tools, QOverload<int>::of(&QButtonGroup::buttonClicked), this, [this](int id) { setTool(id); });
#endif
	m_toolHint = new QLabel(m_body);
	m_toolHint->setStyleSheet("color: gray;");
	bottom->addWidget(m_toolHint, 1);
	lay->addLayout(bottom);
	m_status = new QLabel(m_body);
	m_status->setTextInteractionFlags(Qt::TextSelectableByMouse);
	m_status->setWordWrap(true);
	lay->addWidget(m_status);
	setWidget(m_body);

	connect(m_view, &PanoView::viewChanged, this, [this]() {
		updateHud();
		if (m_coneTimer && !m_coneTimer->isActive())
			m_coneTimer->start();
	});
	connect(m_view, &PanoView::clicked, this, &PanoDock::onClicked);
	connect(m_view, &PanoView::doubleClicked, this, &PanoDock::onDoubleClicked);
	connect(m_view, &PanoView::hovered, this, &PanoDock::onHovered);
	connect(m_view, &PanoView::dragged, this, &PanoDock::onDragged);
	connect(m_view, &PanoView::released, this, &PanoDock::onReleased);
	connect(m_view, &PanoView::navigate, this, &PanoDock::onNavigate);
	connect(m_view, &PanoView::command, this, &PanoDock::onCommand);
	connect(m_view, &PanoView::contextMenuAt, this, &PanoDock::onContextMenu);
	connect(m_view, &PanoView::mapClicked, this, [this](double x, double y) {
		const int i = nearestStation(m_st, {x, y, m_cur >= 0 ? m_st[size_t(m_cur)].C[2] : 0.0});
		if (i >= 0)
			setStation(i);
	});
	m_view->onPress = [this](QPointF p, Qt::MouseButton b, Qt::KeyboardModifiers m) { return onPress(p, b, m); };

	m_coneTimer = new QTimer(this);
	m_coneTimer->setSingleShot(true);
	m_coneTimer->setInterval(250);
	connect(m_coneTimer, &QTimer::timeout, this, &PanoDock::updateCone);
	m_dataTimer = new QTimer(this);
	m_dataTimer->setSingleShot(true);
	m_dataTimer->setInterval(120);
	connect(m_dataTimer, &QTimer::timeout, this, [this]() {
		const int need = m_pendingNeed;
		m_pendingNeed = 0;
		requestData(need);
	});

	// zmeny v DB (nové DXF, výsledky vektorizácie, nové mračno, objekty)
	m_watchTimer = new QTimer(this);
	m_watchTimer->setInterval(1500);
	connect(m_watchTimer, &QTimer::timeout, this, [this]() {
		if (!m_body->isVisible())
			return;
		refillCloudCombo();
		if (m_st.empty())
			return;
		if (gatherLines(false))
			scheduleData(N_PIECES);
		gatherBlur();
		refreshObjects();
	});
	m_watchTimer->start();

	m_clicker = new slamkit::ClickDetector(this);
	m_clicker->onClick = [this](int x, int y) { onClick3D(x, y); };

	refillCloudCombo();
	setTool(T_MEASURE);
	status("Ťahaj = rozhliadnutie, koliesko = zoom, ←/→ predošlá / ďalšia, ↑/↓ vpred / vzad, F11 = celá obrazovka, "
	       "dvojklik = prejsť tam, mapka vľavo dole = klik na miesto.");
}

PanoDock::~PanoDock()
{
	setClick3D(false);
	if (m_fsWin)
		m_fsWin->deleteLater();
}

QWidget* PanoDock::buildToolBar()
{
	auto* bar = new QWidget(m_body);
	auto* row = new QHBoxLayout(bar);
	row->setContentsMargins(0, 0, 0, 0);
	auto* loadBtn = new QToolButton(bar);
	loadBtn->setText("camera.csv…");
	loadBtn->setToolTip("Načítať stanoviská panorám: output/camera.csv z OmniSLAM Mapper\n" + slamkit::buildInfo());
	connect(loadBtn, &QToolButton::clicked, this, [this]() { askLoad(); });
	row->addWidget(loadBtn);
	auto* prevBtn = new QToolButton(bar);
	prevBtn->setText("◀");
	prevBtn->setToolTip("Predošlá panoráma (←)");
	connect(prevBtn, &QToolButton::clicked, this, [this]() { onNavigate(Qt::Key_Left); });
	row->addWidget(prevBtn);
	m_spin = new QSpinBox(bar);
	m_spin->setToolTip("Číslo panorámy (stĺpec index v camera.csv)");
	m_spin->setKeyboardTracking(false);
	m_spin->setEnabled(false);
	connect(m_spin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int v) {
		int best = -1;
		for (size_t i = 0; i < m_st.size(); ++i)
			if (best < 0 || std::abs(m_st[i].index - v) < std::abs(m_st[size_t(best)].index - v))
				best = int(i);
		if (best >= 0 && best != m_cur)
			setStation(best);
	});
	row->addWidget(m_spin);
	auto* nextBtn = new QToolButton(bar);
	nextBtn->setText("▶");
	nextBtn->setToolTip("Ďalšia panoráma (→)");
	connect(nextBtn, &QToolButton::clicked, this, [this]() { onNavigate(Qt::Key_Right); });
	row->addWidget(nextBtn);
	m_info = new QLabel(bar);
	row->addWidget(m_info, 1);
	m_click3DBtn = new QToolButton(bar);
	m_click3DBtn->setText("Klik v 3D → panoráma");
	m_click3DBtn->setCheckable(true);
	m_click3DBtn->setToolTip("Klikni bod v 3D okne: otvorí sa najbližšia panoráma natočená na ten bod");
	connect(m_click3DBtn, &QToolButton::toggled, this, [this](bool on) { setClick3D(on); });
	row->addWidget(m_click3DBtn);
	m_chkCone = new QCheckBox("Smer v 3D", bar);
	m_chkCone->setChecked(true);
	m_chkCone->setToolTip("V 3D okne ukazuje stanovisko a smer pohľadu (oranžový výsek)");
	connect(m_chkCone, &QCheckBox::toggled, this, [this](bool) { updateCone(); });
	row->addWidget(m_chkCone);
	auto* expBtn = new QToolButton(bar);
	expBtn->setText("Export…");
	expBtn->setToolTip("Uložiť pohľad do JPG / PNG / PDF (s kresbou, rozmazaním a popisom)");
	connect(expBtn, &QToolButton::clicked, this, [this]() { exportView(); });
	row->addWidget(expBtn);
	auto* winBtn = new QToolButton(bar);
	winBtn->setText("Okno");
	winBtn->setToolTip("Prepnúť medzi samostatným oknom a zadokovaním v CloudCompare");
	connect(winBtn, &QToolButton::clicked, this, [this]() { setFloating(!isFloating()); });
	row->addWidget(winBtn);
	m_fsBtn = new QToolButton(bar);
	m_fsBtn->setText("Celá obrazovka");
	m_fsBtn->setToolTip("Celá obrazovka (F11, späť F11 / Esc); na monitore, kde je okno");
	connect(m_fsBtn, &QToolButton::clicked, this, [this]() { toggleFullscreen(); });
	row->addWidget(m_fsBtn);
	m_panelBtn = new QToolButton(bar);
	m_panelBtn->setText("Panel");
	m_panelBtn->setCheckable(true);
	m_panelBtn->setChecked(true);
	m_panelBtn->setToolTip("Zobraziť / skryť panel vrstiev a nástrojov (M)");
	connect(m_panelBtn, &QToolButton::toggled, this, [this](bool on) { m_side->setVisible(on); });
	row->addWidget(m_panelBtn);
	return bar;
}

QWidget* PanoDock::buildSidePanel()
{
	auto* panel = new QWidget();
	auto* v = new QVBoxLayout(panel);
	v->setContentsMargins(4, 4, 4, 4);
	auto group = [&](const QString& title) {
		auto* g = new QGroupBox(title, panel);
		auto* f = new QFormLayout(g);
		f->setContentsMargins(6, 4, 6, 4);
		v->addWidget(g);
		return f;
	};
	QSettings st;
	st.beginGroup("qSlamPano");

	// ---- fotka
	{
		QFormLayout* f = group("Fotka");
		m_chkPhoto = new QCheckBox("zobraziť", panel);
		m_chkPhoto->setChecked(true);
		m_photoOp = slider(100, panel);
		auto apply = [this]() { m_view->setPhoto(m_chkPhoto->isChecked(), m_photoOp->value() / 100.0); };
		connect(m_chkPhoto, &QCheckBox::toggled, this, apply);
		connect(m_photoOp, &QSlider::valueChanged, this, apply);
		f->addRow(m_chkPhoto, m_photoOp);
		m_chkMask = new QCheckBox("maska nosiča pod", panel);
		m_chkMask->setToolTip("Spodok panorámy (auto, operátor) sa skryje – v exporte, v okne podľa voľby");
		m_maskAngle = new QSpinBox(panel);
		m_maskAngle->setRange(-89, 0);
		m_maskAngle->setValue(st.value("maskAngle", -35).toInt());
		m_maskAngle->setSuffix("°");
		auto applyMask = [this]() {
			m_view->setMask(m_chkMask->isChecked(), m_maskAngle->value() * kPi / 180.0);
			QSettings s;
			s.setValue("qSlamPano/maskAngle", m_maskAngle->value());
		};
		connect(m_chkMask, &QCheckBox::toggled, this, applyMask);
		connect(m_maskAngle, QOverload<int>::of(&QSpinBox::valueChanged), this, applyMask);
		f->addRow(m_chkMask, m_maskAngle);
	}
	// ---- mračno
	{
		QFormLayout* f = group("Mračno");
		auto* row = new QHBoxLayout();
		m_cloudCombo = new QComboBox(panel);
		m_cloudCombo->setToolTip("Mračno pre zobrazenie, zákryt čiar, odchýlky, meranie a štetec");
		row->addWidget(m_cloudCombo, 1);
		m_prepBtn = new QToolButton(panel);
		m_prepBtn->setText("Pripraviť");
		m_prepBtn->setToolTip("Zaindexuje mračno v zvolenej hustote");
		connect(m_prepBtn, &QToolButton::clicked, this, [this]() { prepareCloud(); });
		row->addWidget(m_prepBtn);
		f->addRow(row);
		m_density = new QComboBox(panel);
		for (const auto& d : {std::make_pair("plná hustota", 0), std::make_pair("max. 200 mil. bodov", 200), std::make_pair("max. 100 mil. bodov", 100),
		                      std::make_pair("max. 60 mil. bodov", 60), std::make_pair("max. 30 mil. bodov", 30), std::make_pair("max. 10 mil. bodov", 10)})
			m_density->addItem(d.first, d.second);
		m_density->setCurrentIndex(st.value("density", 0).toInt());
		m_density->setToolTip("Koľko bodov sa zaindexuje (4 B / bod). Plná hustota = presné meranie a štetec na všetky body.\n"
		                      "Zmena sa prejaví po Pripraviť.");
		connect(m_density, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
			QSettings s;
			s.setValue("qSlamPano/density", i);
			updateMemoryLabel();
		});
		f->addRow("Index", m_density);
		m_memLabel = new QLabel(panel);
		m_memLabel->setStyleSheet("color: gray;");
		f->addRow(m_memLabel);
		m_localMax = new QComboBox(panel);
		for (const auto& d : {std::make_pair("všetky (max. 80 mil.)", 80), std::make_pair("max. 40 mil.", 40), std::make_pair("max. 20 mil.", 20),
		                      std::make_pair("max. 5 mil.", 5)})
			m_localMax->addItem(d.first, d.second);
		m_localMax->setCurrentIndex(st.value("localMax", 1).toInt());
		m_localMax->setToolTip("Body okolo stanoviska (do Dosahu) – 16 B / bod; viac = hustejší obraz mračna");
		connect(m_localMax, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
			QSettings s;
			s.setValue("qSlamPano/localMax", i);
			scheduleData(N_LOCAL);
		});
		f->addRow("Okolo stan.", m_localMax);
		m_resCombo = new QComboBox(panel);
		for (const auto& d : {std::make_pair("0,2°", 1800), std::make_pair("0,1°", 3600), std::make_pair("0,06° (ako fotka)", 5760),
		                      std::make_pair("0,05°", 7200)})
			m_resCombo->addItem(d.first, d.second);
		m_resCombo->setCurrentIndex(st.value("res", 1).toInt());
		m_resCombo->setToolTip("Rozlíšenie mračna v panoráme (obraz mračna, zákryt, meranie)");
		connect(m_resCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
			QSettings s;
			s.setValue("qSlamPano/res", i);
			scheduleData(N_LOCAL);
		});
		f->addRow("Rozlíšenie", m_resCombo);
		m_radius = new QDoubleSpinBox(panel);
		m_radius->setRange(5, 500);
		m_radius->setValue(st.value("radius", 60.0).toDouble());
		m_radius->setSuffix(" m");
		m_radius->setDecimals(0);
		m_radius->setToolTip("Mračno a čiary do tejto vzdialenosti od stanoviska");
		connect(m_radius, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double r) {
			QSettings s;
			s.setValue("qSlamPano/radius", r);
			scheduleData(N_LOCAL);
		});
		f->addRow("Dosah", m_radius);
		m_chkCloud = new QCheckBox("zobraziť", panel);
		m_chkCloud->setToolTip("Mračno zo stanoviska ako súvislý obraz (so zákrytom). S vypnutou fotkou = len mračno.");
		m_cloudOp = slider(100, panel);
		auto apply = [this]() {
			m_view->setCloudLayer(m_chkCloud->isChecked(), m_cloudOp->value() / 100.0);
			if (m_chkCloud->isChecked() && !m_cimg)
				scheduleData(N_IMAGE);
		};
		connect(m_chkCloud, &QCheckBox::toggled, this, apply);
		connect(m_cloudOp, &QSlider::valueChanged, this, apply);
		f->addRow(m_chkCloud, m_cloudOp);
		m_colorCombo = new QComboBox(panel);
		m_colorCombo->setToolTip("Farba bodov v panoráme");
		connect(m_colorCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
			applyColorModeTo3D();
			scheduleData(N_IMAGE);
		});
		f->addRow("Farba", m_colorCombo);
		m_pointSize = new QDoubleSpinBox(panel);
		m_pointSize->setRange(0.3, 6);
		m_pointSize->setSingleStep(0.25);
		m_pointSize->setValue(st.value("pointSize", 1.5).toDouble());
		m_pointSize->setToolTip("Veľkosť bodu (1 = 2 cm v priestore; bližšie body sú väčšie)");
		connect(m_pointSize, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double v) {
			QSettings s;
			s.setValue("qSlamPano/pointSize", v);
			scheduleData(N_IMAGE);
		});
		f->addRow("Veľkosť bodu", m_pointSize);
		m_chkSync3D = new QCheckBox("farbu prepnúť aj v 3D", panel);
		m_chkSync3D->setToolTip("Zmena farby prepne aj zobrazenie mračna v 3D okne (RGB / skalárne pole)");
		connect(m_chkSync3D, &QCheckBox::toggled, this, [this](bool on) {
			if (on)
				applyColorModeTo3D();
		});
		f->addRow(m_chkSync3D);
	}
	// ---- čiary
	{
		QFormLayout* f = group("Čiary a výkresy");
		m_chkLines = new QCheckBox("zobraziť", panel);
		m_chkLines->setChecked(true);
		m_chkLines->setToolTip("Viditeľné polyline v DB: DXF (File → Open), vektorizácia, TreeSeg, kresba z panorám");
		connect(m_chkLines, &QCheckBox::toggled, this, [this](bool on) { m_view->setLinesVisible(on); });
		m_hiddenCombo = new QComboBox(panel);
		m_hiddenCombo->addItems({"zakryté čiarkovane", "zakryté skryť", "zakryté plnou"});
		connect(m_hiddenCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) { m_view->setHiddenMode(i); });
		f->addRow(m_chkLines, m_hiddenCombo);
		m_chkDev = new QCheckBox("farba podľa odchýlky od mračna", panel);
		m_chkDev->setToolTip("Kontrola výkresu: každých 50 cm čiary sa zmeria vzdialenosť k najbližšiemu bodu mračna");
		m_tol1 = new QDoubleSpinBox(panel);
		m_tol2 = new QDoubleSpinBox(panel);
		for (QDoubleSpinBox* t : {m_tol1, m_tol2})
		{
			t->setRange(0.5, 100);
			t->setDecimals(1);
			t->setSuffix(" cm");
		}
		m_tol1->setValue(st.value("tol1", 3.0).toDouble());
		m_tol2->setValue(st.value("tol2", 10.0).toDouble());
		auto apply = [this]() {
			m_view->setDeviationMode(m_chkDev->isChecked(), m_tol1->value() / 100.0, m_tol2->value() / 100.0);
			QSettings s;
			s.setValue("qSlamPano/tol1", m_tol1->value());
			s.setValue("qSlamPano/tol2", m_tol2->value());
		};
		connect(m_chkDev, &QCheckBox::toggled, this, [this, apply](bool) {
			apply();
			scheduleData(N_PIECES);
		});
		connect(m_tol1, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, apply);
		connect(m_tol2, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, apply);
		f->addRow(m_chkDev);
		auto* trow = new QHBoxLayout();
		trow->addWidget(new QLabel("zelená ≤", panel));
		trow->addWidget(m_tol1);
		trow->addWidget(new QLabel("oranž. ≤", panel));
		trow->addWidget(m_tol2);
		f->addRow(trow);
	}
	// ---- kresba
	{
		QFormLayout* f = group("Kresba");
		m_layerCombo = new QComboBox(panel);
		m_layerCombo->setEditable(true);
		m_layerCombo->addItems(drawLayers());
		m_layerCombo->setCurrentText(st.value("layer", "LINIE").toString());
		m_layerCombo->setToolTip("Vrstva DXF. Vrstvy zo zoznamu exportuje aj DXF export vektorizácie,\n"
		                         "vlastné vrstvy exportuje „Export kresby“ tu.");
		f->addRow("Vrstva", m_layerCombo);
		m_colorBtn = new QToolButton(panel);
		auto paintBtn = [this]() { m_colorBtn->setStyleSheet(QString("background-color: %1;").arg(m_drawColor.name())); };
		m_drawColor = QColor(st.value("drawColor", "#00e6ff").toString());
		paintBtn();
		connect(m_colorBtn, &QToolButton::clicked, this, [this, paintBtn]() {
			const QColor c = QColorDialog::getColor(m_drawColor, this, "Farba kresby");
			if (c.isValid())
			{
				m_drawColor = c;
				QSettings s;
				s.setValue("qSlamPano/drawColor", c.name());
				paintBtn();
			}
		});
		m_constraint = new QComboBox(panel);
		m_constraint->addItems({"voľne (na mračno)", "vodorovne (Z 1. bodu)", "zvislo", "pravouhlo"});
		m_constraint->setToolTip("Obmedzenie ďalšieho vrcholu");
		auto* crow = new QHBoxLayout();
		crow->addWidget(m_colorBtn);
		crow->addWidget(m_constraint, 1);
		f->addRow("Farba", crow);
		m_chkSnap = new QCheckBox("prichytiť na vrcholy a čiary", panel);
		m_chkSnap->setChecked(true);
		f->addRow(m_chkSnap);
		auto* exp = new QPushButton("Export kresby do DXF…", panel);
		connect(exp, &QPushButton::clicked, this, [this]() { exportDrawing(); });
		f->addRow(exp);
	}
	// ---- pasport
	{
		QFormLayout* f = group("Pasport objektov");
		m_typeCombo = new QComboBox(panel);
		m_typeCombo->setEditable(true);
		m_typeCombo->addItems(st.value("types", defaultTypes()).toStringList());
		m_typeCombo->setToolTip("Typ objektu pre nástroj Objekt (nový typ napíš, uloží sa)");
		f->addRow("Typ", m_typeCombo);
		auto* r = new QVBoxLayout();
		auto* e1 = new QPushButton("Export CSV / DXF…", panel);
		connect(e1, &QPushButton::clicked, this, [this]() { exportPasport(); });
		auto* e2 = new QPushButton("Fotodokumentácia PDF…", panel);
		e2->setToolTip("Pre každý objekt strana s výrezom z najbližšej panorámy a údajmi");
		connect(e2, &QPushButton::clicked, this, [this]() { exportPhotoDoc(); });
		r->addWidget(e1);
		r->addWidget(e2);
		f->addRow(r);
	}
	// ---- klasifikácia
	{
		QFormLayout* f = group("Štetec klasifikácie");
		m_classCombo = new QComboBox(panel);
		m_classCombo->setEditable(true);
		for (const auto& c : classList())
			m_classCombo->addItem(c);
		m_classCombo->setCurrentIndex(st.value("brushClass", 7).toInt());
		m_classCombo->setToolTip("Trieda (číslo na začiatku), ktorú štetec zapíše do poľa Classification");
		f->addRow("Trieda", m_classCombo);
		m_brushSize = new QSpinBox(panel);
		m_brushSize->setRange(3, 300);
		m_brushSize->setValue(20);
		m_brushSize->setSuffix(" px");
		connect(m_brushSize, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int r) { m_view->setBrush(m_tool == T_BRUSH, r); });
		f->addRow("Polomer", m_brushSize);
	}
	// ---- GCP
	{
		QFormLayout* f = group("GCP / vlícovacie body");
		auto* r = new QHBoxLayout();
		auto* b = new QPushButton("Načítať súbor…", panel);
		b->setToolTip("Textový súbor: číslo X Y Z (oddeľovač ; , tab medzera). Poradie osí a znamienka sa určia\n"
		              "podľa stanovísk. Body zo SLAM kontroly (skupina GCP kontrola) sa zobrazia vždy.");
		connect(b, &QPushButton::clicked, this, [this]() { loadGcp(); });
		m_chkGcp = new QCheckBox("zobraziť", panel);
		m_chkGcp->setChecked(true);
		connect(m_chkGcp, &QCheckBox::toggled, this, [this](bool) { refreshObjects(); });
		r->addWidget(b);
		r->addWidget(m_chkGcp);
		f->addRow(r);
		m_gcpCombo = new QComboBox(panel);
		m_gcpCombo->setToolTip("Prejsť na panorámu najbližšiu k bodu");
		connect(m_gcpCombo, QOverload<int>::of(&QComboBox::activated), this, [this](int i) {
			if (i < 0 || i >= int(m_gcp.size()))
				return;
			const Vec3 P{m_gcp[size_t(i)].a, m_gcp[size_t(i)].b, m_gcp[size_t(i)].z};
			const int s = nearestStation(m_st, P);
			if (s >= 0)
			{
				setStation(s);
				lookAt(P);
				m_view->setFov(40 * kPi / 180);
			}
		});
		f->addRow("Prejsť na", m_gcpCombo);
	}
	// ---- rozmazanie
	{
		QFormLayout* f = group("Rozmazanie (GDPR)");
		m_chkBlur = new QCheckBox("rozmazávať aj v okne", panel);
		m_chkBlur->setChecked(true);
		m_chkBlur->setToolTip("V exporte sa rozmazáva vždy");
		connect(m_chkBlur, &QCheckBox::toggled, this, [this](bool) { gatherBlur(); });
		f->addRow(m_chkBlur);
		auto* b = new QPushButton("Nájsť ŠPZ v mračne", panel);
		b->setToolTip("Tabuľky ŠPZ sú retroreflexné: v intenzite LiDARu svietia ako malé zvislé obdĺžniky\n"
		              "0,3–0,75 × 0,08–0,3 m nízko nad terénom. Nájdené sa rozmažú vo všetkých panorámach\n"
		              "(skupina Rozmazanie – dajú sa skontrolovať, zmazať, doplniť nástrojom Rozmazať).");
		connect(b, &QPushButton::clicked, this, [this]() { detectPlates(); });
		f->addRow(b);
		m_blurSize = new QSpinBox(panel);
		m_blurSize->setRange(5, 400);
		m_blurSize->setValue(40);
		m_blurSize->setSuffix(" px");
		m_blurSize->setToolTip("Polomer kruhu pre klik nástrojom Rozmazať (tvár)");
		f->addRow("Kruh", m_blurSize);
	}
	// ---- zobrazenie
	{
		QFormLayout* f = group("Zobrazenie");
		m_chkMap = new QCheckBox("mapka (koliesko nad mapkou = mierka)", panel);
		m_chkMap->setChecked(true);
		connect(m_chkMap, &QCheckBox::toggled, this, [this](bool) { refreshMap(); });
		f->addRow(m_chkMap);
	}
	v->addStretch(1);
	updateMemoryLabel();
	return panel;
}

void PanoDock::toggleFullscreen()
{
	if (!m_fsWin)
	{
		m_fsWin = new QWidget(nullptr, Qt::Window);
		m_fsWin->setWindowTitle("SLAM panorámy");
		auto* l = new QVBoxLayout(m_fsWin);
		l->setContentsMargins(0, 0, 0, 0);
		m_fsWin->installEventFilter(this);
	}
	if (!m_fsWin->isVisible())
	{
		QScreen* scr = window() ? window()->screen() : nullptr;
		m_fsWin->layout()->addWidget(m_body);
		m_body->show();
		if (scr)
			m_fsWin->setGeometry(scr->geometry());
		m_fsWin->showFullScreen();
		m_fsBtn->setText("Späť (F11)");
		m_view->setFocus();
	}
	else
	{
		setWidget(m_body);
		m_body->show();
		m_fsWin->hide();
		m_fsBtn->setText("Celá obrazovka");
		m_view->setFocus();
	}
}

bool PanoDock::eventFilter(QObject* o, QEvent* e)
{
	if (o == m_fsWin && e->type() == QEvent::Close)
	{
		QTimer::singleShot(0, this, [this]() {
			if (m_body->parent() != this)
			{
				setWidget(m_body);
				m_body->show();
				m_fsBtn->setText("Celá obrazovka");
			}
		});
	}
	return QDockWidget::eventFilter(o, e);
}

void PanoDock::setTool(int tool)
{
	if (m_tool == T_DRAW && tool != T_DRAW)
		m_draft.clear();
	if (m_painting)
		endStroke();
	m_tool = tool;
	if (QAbstractButton* b = m_tools->button(tool))
		b->setChecked(true);
	m_view->setBrush(tool == T_BRUSH, m_brushSize->value());
	m_view->setHandles({}, -1);
	m_view->setDraft(m_draft, false, {0, 0, 0}, false);
	m_view->setRectPreview(false, {});
	if (QAbstractButton* b = m_tools->button(tool))
		m_toolHint->setText(b->toolTip().section('\n', 0, 0));
	if (tool == T_BRUSH && (!m_grid || m_grid->stride() > 1 || (m_lc && m_lc->thinned())))
		status("Štetec potrebuje mračno v plnej hustote: Index = plná hustota, Okolo stan. = všetky, Pripraviť.");
	if (tool == T_BRUSH && m_chkCloud && !m_cimg)
		scheduleData(N_IMAGE);
	m_view->setFocus();
}

void PanoDock::status(const QString& msg)
{
	m_status->setText(msg);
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
	m_view->setHud(top, m_grid ? QString() : QString("Bez pripraveného mračna: meranie, zákryt a obraz mračna nefungujú (Mračno → Pripraviť)"));
}

// =============================================================================================
// načítanie a stanoviská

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
	m_lc.reset();
	m_depth.reset();
	m_cimg.reset();
	m_dataStation = -1;
	m_markers.clear();
	m_haveLast = false;
	m_draft.clear();
	m_blur2d.clear();
	m_view->setMarkers(m_markers);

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
	loadBlur2D();
	m_app->dispToConsole(tag() + QString("%1 panorám z %2 (%3)").arg(m_st.size()).arg(path, slamkit::buildInfo()));

	refillCloudCombo();
	gatherLines(true);
	gatherBlur();
	if (!m_grid && m_cloudCombo->count() > 0)
		prepareCloud();

	setStation(0);
	if (m_st.size() > 1)
	{
		const Vec3 d = sub(m_st[1].C, m_st[0].C);
		m_view->setDirection(std::atan2(d[1], d[0]), 0);
	}
	refreshMap();
	refreshObjects();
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

std::shared_ptr<const PanoLevels> PanoDock::loadImageNow(int i)
{
	auto it = m_cache.find(i);
	if (it != m_cache.end())
		return it->second;
	QString err;
	return loadLevels(imagePath(i), err);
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

void PanoDock::setStation(int i)
{
	if (i < 0 || i >= int(m_st.size()))
		return;
	m_cur = i;
	++m_gen;
	auto it = m_cache.find(i);
	m_view->setMessage(QString());
	m_view->setStation(m_st[size_t(i)], it != m_cache.end() ? it->second : nullptr);
	m_cimg.reset();
	m_view->setMarkers(m_markers);
	requestImage(i, true);
	prefetchAround(i);
	m_spin->blockSignals(true);
	m_spin->setValue(m_st[size_t(i)].index);
	m_spin->blockSignals(false);
	updateHud();
	updateCone();
	gatherBlur();
	refreshMap();
	requestData(N_LOCAL);
}

// =============================================================================================
// entity v 3D

ccHObject* PanoDock::liveEntity(unsigned id) const
{
	if (!id || !m_app || !m_app->dbRootObject())
		return nullptr;
	return m_app->dbRootObject()->find(id);
}

ccHObject* PanoDock::ensureGroup(unsigned& id, const QString& name, bool results)
{
	if (ccHObject* g = liveEntity(id))
		return g;
	auto* g = new ccHObject(name);
	if (results)
		g->setMetaData("SN_results", true); // DXF export vektorizácie
	else
		g->setMetaData(kMeta, true);
	m_app->addToDB(g, false, true, false, true);
	id = g->getUniqueID();
	return g;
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

	// skupiny z predošlého načítania (kresba, pasport, rozmazanie) ostávajú v DB - nájsť ich
	if (ccHObject* root = m_app->dbRootObject())
	{
		ccHObject::Container all;
		root->filterChildren(all, true, CC_TYPES::HIERARCHY_OBJECT, false);
		for (ccHObject* o : all)
		{
			const QString role = o->getMetaData("SlamPano.role").toString();
			if (role == "draw" && !liveEntity(m_drawId))
				m_drawId = o->getUniqueID();
			else if (role == "pasport" && !liveEntity(m_pasportId))
				m_pasportId = o->getUniqueID();
			else if (role == "blur" && !liveEntity(m_blurId))
				m_blurId = o->getUniqueID();
		}
	}
}

void PanoDock::updateCone()
{
	auto* pl = ccHObjectCaster::ToPolyline(liveEntity(m_coneId));
	if (!pl || m_cur < 0)
		return;
	const bool on = m_chkCone->isChecked() && (isVisible() || (m_fsWin && m_fsWin->isVisible()));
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
		status("Klikni bod v 3D okne – otvorí sa najbližšia panoráma natočená naň.");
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
		status("Pod kurzorom v 3D nie je bod.");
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
	status(QString("Bod z 3D: %1  %2  %3 – panoráma %4 vo vzdialenosti %5 m")
	           .arg(fmt(P[0]), fmt(P[1]), fmt(P[2]))
	           .arg(m_st[size_t(i)].index)
	           .arg(fmt(norm(sub(P, m_st[size_t(i)].C)), 1)));
	raise();
}

void PanoDock::lookAt(const Vec3& P)
{
	if (m_cur < 0)
		return;
	const Vec3 d = sub(P, m_st[size_t(m_cur)].C);
	m_view->setDirection(std::atan2(d[1], d[0]), std::atan2(d[2], std::hypot(d[0], d[1])));
}

// =============================================================================================
// mračno a vrstvy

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
				continue;
			items.push_back({pc->getUniqueID(), QString("%1 (%2 M)").arg(pc->getName()).arg(pc->size() / 1e6, 0, 'f', 1)});
			if (pc->size() > largestSize)
			{
				largestSize = pc->size();
				largest = pc->getUniqueID();
			}
		}
	}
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
	updateMemoryLabel();
	if (m_grid && !depthCloud())
	{
		m_grid.reset();
		m_lc.reset();
		m_depth.reset();
		m_cimg.reset();
		m_dataStation = -1;
		m_cloudId = 0;
		m_view->setCloudImage(nullptr);
		requestData(N_PIECES);
		updateHud();
	}
}

void PanoDock::refillColorCombo()
{
	ccPointCloud* pc = depthCloud();
	const QString keep = m_colorCombo->currentData().toString();
	m_colorCombo->blockSignals(true);
	m_colorCombo->clear();
	if (pc)
	{
		if (pc->hasColors())
			m_colorCombo->addItem("RGB", "rgb");
		for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
		{
			const QString name = QString::fromStdString(pc->getScalarFieldName(int(i)));
			const QString low = name.toLower();
			if (low == "intensity" || low == "intenzita")
				m_colorCombo->addItem("Intenzita", "int:" + name);
			else if (low == "classification")
				m_colorCombo->addItem("Klasifikácia", "cls:" + name);
		}
		m_colorCombo->addItem("Výška", "z");
		for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
		{
			const QString name = QString::fromStdString(pc->getScalarFieldName(int(i)));
			m_colorCombo->addItem("Pole: " + name, "sf:" + name);
		}
	}
	m_colorCombo->addItem("Jedna farba", "one");
	int idx = m_colorCombo->findData(keep);
	if (idx < 0 && pc)
	{
		// ako v 3D
		if (pc->hasDisplayedScalarField())
		{
			for (int k = 0; k < m_colorCombo->count() && idx < 0; ++k)
			{
				const QString d = m_colorCombo->itemData(k).toString();
				const int si = d.contains(':') ? pc->getScalarFieldIndexByName(d.section(':', 1).toStdString()) : -1;
				if (si >= 0 && cccompat::rawPtr(pc->getScalarField(si)) == cccompat::rawPtr(pc->getCurrentDisplayedScalarField()))
					idx = k;
			}
		}
		else if (pc->hasColors())
			idx = m_colorCombo->findData("rgb");
	}
	m_colorCombo->setCurrentIndex(std::max(0, idx));
	m_colorCombo->blockSignals(false);
}

void PanoDock::applyColorModeTo3D()
{
	ccPointCloud* pc = depthCloud();
	if (!pc || !m_chkSync3D->isChecked())
		return;
	const QString d = m_colorCombo->currentData().toString();
	if (d == "rgb")
	{
		pc->showSF(false);
		pc->showColors(true);
	}
	else if (d.contains(':'))
	{
		const int si = pc->getScalarFieldIndexByName(d.section(':', 1).toStdString());
		if (si >= 0)
		{
			pc->setCurrentDisplayedScalarField(si);
			pc->showSF(true);
			pc->showColors(false);
		}
	}
	m_app->updateUI();
	m_app->redrawAll(false);
}

ccPointCloud* PanoDock::depthCloud() const
{
	auto* pc = ccHObjectCaster::ToPointCloud(liveEntity(m_cloudId));
	if (!pc || pc->size() != m_cloudSize)
		return nullptr;
	return pc;
}

size_t PanoDock::indexLimit() const
{
	const int m = m_density->currentData().toInt();
	return m <= 0 ? size_t(4000000000ull) : size_t(m) * 1000000;
}

int PanoDock::cloudResolution() const
{
	return m_resCombo->currentData().toInt();
}

void PanoDock::updateMemoryLabel()
{
	auto* pc = ccHObjectCaster::ToPointCloud(liveEntity(m_cloudCombo->currentData().toUInt()));
	if (!pc)
	{
		m_memLabel->setText(QString());
		return;
	}
	const double n = std::min<double>(pc->size(), double(indexLimit()));
	QString s = QString("index ≈ %1 MB (%2 mil. bodov z %3)").arg(n * 4 / 1e6, 0, 'f', 0).arg(n / 1e6, 0, 'f', 1).arg(pc->size() / 1e6, 0, 'f', 1);
	if (m_grid && depthCloud() == pc)
		s += m_grid->stride() > 1 ? QString(", pripravené: každý %1. bod").arg(m_grid->stride()) : QString(", pripravené: plná hustota");
	m_memLabel->setText(s);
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
	const size_t limit = indexLimit();
	const bool done = slamkit::runWithProgress(
	    m_app->getMainWindow(), "Indexujem mračno pre panorámy…",
	    [&](const slamkit::Progress& pr) { ok = grid->build(ref, limit, [&](double f) { return pr("Indexujem mračno", f); }); }, err,
	    "SLAM panorámy");
	if (!done || !ok)
	{
		if (!err.isEmpty())
			m_app->dispToConsole(tag() + err, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	m_grid = grid;
	m_cloudId = id;
	m_cloudSize = pc->size();
	m_lc.reset();
	m_depth.reset();
	m_cimg.reset();
	m_dataStation = -1;
	m_app->dispToConsole(tag() + QString("Mračno %1 pripravené (%2 bodov%3)")
	                                 .arg(pc->getName())
	                                 .arg(grid->indexedPoints())
	                                 .arg(grid->stride() > 1 ? QString(", každý %1. bod").arg(grid->stride()) : QString(", plná hustota")));
	refillColorCombo();
	updateMemoryLabel();
	updateHud();
	requestData(N_LOCAL);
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
		const CCVector3* p0 = pl->getPoint(0);
		const CCVector3* p1 = pl->getPoint(pl->size() - 1);
		mix(size_t(std::llround((p0->x + p1->x) * 1000.0)));
		mix(size_t(std::llround((p0->y + p1->z) * 1000.0)));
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
		L->ids.push_back(pl->getUniqueID());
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

void PanoDock::gatherBlur()
{
	m_blurWorld.clear();
	m_blurWorldIds.clear();
	if (ccHObject* g = liveEntity(m_blurId))
	{
		ccHObject::Container pls;
		g->filterChildren(pls, true, CC_TYPES::POLY_LINE, true);
		for (ccHObject* e : pls)
		{
			ccPolyline* pl = ccHObjectCaster::ToPolyline(e);
			if (!pl || !pl->isEnabled() || pl->size() < 3)
				continue;
			std::vector<Vec3> pts;
			for (unsigned k = 0; k < pl->size(); ++k)
			{
				const CCVector3d G = pl->toGlobal3d(*pl->getPoint(k));
				pts.push_back({G.x, G.y, G.z});
			}
			m_blurWorld.push_back(pts);
			m_blurWorldIds.push_back(pl->getUniqueID());
		}
	}
	std::vector<std::vector<Vec3>> cam;
	if (m_cur >= 0)
	{
		auto it = m_blur2d.find(m_st[size_t(m_cur)].index);
		if (it != m_blur2d.end())
			cam = it->second;
	}
	m_view->setBlur(m_chkBlur->isChecked(), m_blurWorld, cam);
}

void PanoDock::refreshObjects()
{
	std::vector<PanoView::Marker> obj;
	if (ccHObject* g = liveEntity(m_pasportId))
	{
		for (unsigned c = 0; c < g->getChildrenNumber(); ++c)
		{
			auto* pc = ccHObjectCaster::ToPointCloud(g->getChild(c));
			if (!pc || !pc->isEnabled())
				continue;
			const QStringList ids = pc->getMetaData("SlamPano.ids").toStringList();
			const QColor col = typeColor(pc->getMetaData("SlamPano.type").toString());
			for (unsigned i = 0; i < pc->size(); ++i)
			{
				const CCVector3d G = pc->toGlobal3d(*pc->getPoint(i));
				PanoView::Marker m;
				m.P = {G.x, G.y, G.z};
				m.label = (int(i) < ids.size() ? ids[int(i)] + " " : QString()) + pc->getMetaData("SlamPano.type").toString();
				m.color = col;
				m.shape = 1;
				obj.push_back(m);
			}
		}
	}
	if (m_chkGcp->isChecked())
	{
		for (const NamedPoint& p : m_gcp)
		{
			PanoView::Marker m;
			m.P = {p.a, p.b, p.z};
			m.label = QString::fromStdString(p.name);
			m.color = QColor(255, 200, 0);
			m.shape = 2;
			obj.push_back(m);
		}
		// výsledky SLAM kontroly (skupina „GCP kontrola“)
		if (ccHObject* root = m_app->dbRootObject())
		{
			ccHObject::Container clouds;
			root->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, true);
			for (ccHObject* e : clouds)
			{
				auto* pc = ccHObjectCaster::ToPointCloud(e);
				if (!pc || !pc->isEnabled() || !pc->getName().startsWith("GCP –") || !pc->getParent() ||
				    !pc->getParent()->getName().startsWith("GCP kontrola"))
					continue;
				for (unsigned i = 0; i < pc->size() && i < 5000; ++i)
				{
					const CCVector3d G = pc->toGlobal3d(*pc->getPoint(i));
					PanoView::Marker m;
					m.P = {G.x, G.y, G.z};
					m.shape = 3;
					if (pc->hasColors())
					{
						const ccColor::Rgba& c = pc->getPointColor(i);
						m.color = QColor(c.r, c.g, c.b);
					}
					obj.push_back(m);
				}
			}
		}
	}
	m_view->setObjects(obj);
	if (m_map)
	{
		auto map = std::make_shared<PanoView::MapData>(*m_map);
		map->objects.clear();
		map->objectColors.clear();
		for (const auto& m : obj)
		{
			map->objects.push_back(m.P);
			map->objectColors.push_back(m.color);
		}
		m_map = map;
		m_view->setMap(m_chkMap->isChecked(), m_map);
	}
}

void PanoDock::refreshMap()
{
	auto map = std::make_shared<PanoView::MapData>();
	for (const Station& s : m_st)
		map->stations.push_back(s.C);
	map->cur = m_cur;
	if (m_map)
	{
		map->objects = m_map->objects;
		map->objectColors = m_map->objectColors;
	}
	m_map = map;
	m_view->setMap(m_chkMap->isChecked(), m_map);
}

// =============================================================================================
// údaje stanoviska na pozadí

void PanoDock::scheduleData(int need)
{
	m_pendingNeed |= need;
	m_dataTimer->start();
}

void PanoDock::requestData(int need)
{
	if (m_cur < 0)
		return;
	if (!m_lines)
		gatherLines(true);
	const std::shared_ptr<const Lines> lines = m_lines;
	const Station st = m_st[size_t(m_cur)];
	const double radius = m_radius->value();
	const unsigned gen = ++m_dataGen;
	ccPointCloud* pc = depthCloud();
	const std::shared_ptr<GridIndex> grid = pc ? m_grid : nullptr;
	if (!grid)
	{
		std::vector<VisPiece> pieces;
		splitByVisibility(lines->pts, lines->closed, st.C, radius, nullptr, pieces);
		m_pieces = pieces;
		m_view->setLines(std::move(pieces), lines->styles);
		m_view->setCloudImage(nullptr);
		return;
	}
	const bool dev = m_chkDev->isChecked();
	if (m_dataStation != m_cur || !m_lc || !m_depth || (dev && !m_lc->hasVoxels()))
		need |= N_LOCAL;
	if (need & N_LOCAL)
	{
		need |= N_IMAGE | N_PIECES;
		// hneď čiary bez zákrytu
		std::vector<VisPiece> pieces;
		splitByVisibility(lines->pts, lines->closed, st.C, radius, nullptr, pieces);
		m_view->setLines(std::move(pieces), lines->styles);
	}
	const bool wantImage = (need & N_IMAGE) && (m_chkCloud->isChecked() || m_tool == T_BRUSH);
	// farby (snímka ukazovateľov do mračna, čítajú sa vo vlákne)
	ColorSpec cs;
	const QString mode = m_colorCombo->currentData().toString();
	if (mode == "rgb" && pc->hasColors())
	{
		cs.kind = 0;
		cs.rgba = reinterpret_cast<const unsigned char*>(&pc->getPointColor(0));
	}
	else if (mode == "z")
		cs.kind = 3;
	else if (mode.contains(':'))
	{
		cs.sf = cccompat::sfByName(pc, mode.section(':', 1).toStdString());
		cs.kind = mode.startsWith("int:") ? 1 : mode.startsWith("cls:") ? 2 : 4;
		if (!cs.sf)
			cs.kind = 5;
	}
	const std::shared_ptr<LocalCloud> haveLc = (need & N_LOCAL) ? nullptr : m_lc;
	const std::shared_ptr<DepthMap> haveDm = (need & N_LOCAL) ? nullptr : m_depth;
	const int res = cloudResolution();
	const size_t localMax = size_t(m_localMax->currentData().toInt()) * 1000000;
	const double size = m_pointSize->value();
	m_genShared->store(gen);
	const std::shared_ptr<std::atomic<unsigned>> genShared = m_genShared;
	QPointer<PanoDock> self(this);
	const int station = m_cur;
	static QThreadPool* pool = []() {
		auto* p = new QThreadPool();
		p->setMaxThreadCount(1);
		return p;
	}();
	++m_jobs;
	pool->start([self, grid, lines, st, radius, gen, station, need, haveLc, haveDm, res, localMax, cs, size, dev, wantImage, genShared]() {
		// staršia požiadavka (rýchle prepínanie stanovísk) sa nepočíta
		if (genShared->load() != gen)
		{
			QMetaObject::invokeMethod(
			    qApp,
			    [self]() {
				    if (self)
					    --self->m_jobs;
			    },
			    Qt::QueuedConnection);
			return;
		}
		std::shared_ptr<LocalCloud> lc = haveLc;
		std::shared_ptr<DepthMap> dm = haveDm;
		if (!lc)
		{
			lc = std::make_shared<LocalCloud>();
			lc->build(*grid, st.C, radius, localMax);
			if (dev)
				lc->buildVoxels(0.1);
			dm = std::make_shared<DepthMap>();
			dm->build(*lc, res);
		}
		std::shared_ptr<CloudImage> img;
		if (wantImage)
		{
			img = std::make_shared<CloudImage>();
			img->build(*lc, st, res, computeColors(*lc, cs), size);
		}
		std::vector<VisPiece> pieces;
		const bool doPieces = (need & N_PIECES) != 0;
		if (doPieces)
		{
			splitByVisibility(lines->pts, lines->closed, st.C, radius, dm.get(), pieces);
			if (dev && lc->hasVoxels())
			{
				std::vector<VisPiece> d;
				deviationPieces(pieces, *lc, 0.5, 0.5, d);
				pieces.swap(d);
			}
		}
		QMetaObject::invokeMethod(
		    qApp,
		    [self, gen, station, lc, dm, img, pieces, doPieces, wantImage, lines]() mutable {
			    if (self)
				    --self->m_jobs;
			    if (!self || gen != self->m_dataGen || station != self->m_cur)
				    return;
			    if (self->m_lc != lc)
			    {
				    self->m_rowOrder.clear();
				    self->m_rowStart.clear();
			    }
			    self->m_lc = lc;
			    self->m_depth = dm;
			    self->m_dataStation = station;
			    if (wantImage)
			    {
				    self->m_cimg = img;
				    self->m_view->setCloudImage(img);
			    }
			    if (doPieces)
			    {
				    self->m_pieces = pieces;
				    self->m_view->setLines(std::move(pieces), lines->styles);
			    }
			    if (lc->thinned())
				    self->status(QString("Okolo stanoviska je viac bodov ako limit – zriedené na %1 mil. (Mračno → Okolo stan.)")
				                     .arg(lc->size() / 1e6, 0, 'f', 1));
		    },
		    Qt::QueuedConnection);
	});
}
