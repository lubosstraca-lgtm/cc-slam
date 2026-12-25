#include "ShowInView.h"
#include "FindTool.h"

#include "ArcMeta.h"
#include "BuildInfo.h"
#include "CCCompat.h"
#include "CloudUtil.h"
#include "EdgeExport.h"
#include "RunProgress.h"
#include "SlamClip.h"
#include "ToolWindow.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObject.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>

// Qt
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMessageBox>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QSettings>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTableWidget>
#include <QTextStream>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>

namespace win = slamkit::win;

namespace
{
const char* kTag = "[Podľa vzoru] ";
const char* kGroup = "qSlamFind";
constexpr double kPi = 3.14159265358979323846;

QString u8(const char* s)
{
	return QString::fromUtf8(s);
}

const ccColor::Rgb kExample(0, 220, 255), kYes(60, 220, 90), kNo(235, 80, 70), kDrawn(90, 140, 255), kActive(255, 235, 60);

ccColor::Rgb colorOf(int state)
{
	return state == 2 ? kDrawn : state == 1 ? kYes : kNo;
}

QString stateText(int state)
{
	return state == 2 ? u8("zakreslené") : state == 1 ? u8("áno") : u8("nie");
}

ccPolyline* polyline(const std::vector<std::array<double, 3>>& L, bool closed, const QString& name, const ccColor::Rgb& color, const ccPointCloud& ref, int width = 2)
{
	if (L.size() < 2)
		return nullptr;
	auto* vert = new ccPointCloud("vertices");
	if (!vert->reserve(unsigned(L.size())))
	{
		delete vert;
		return nullptr;
	}
	for (const auto& p : L)
		vert->addPoint(CCVector3(PointCoordinateType(p[0]), PointCoordinateType(p[1]), PointCoordinateType(p[2])));
	vert->copyGlobalShiftAndScale(ref);
	vert->setEnabled(false);
	auto* pl = new ccPolyline(vert);
	pl->addChild(vert);
	if (!pl->reserve(unsigned(L.size())))
	{
		delete pl;
		return nullptr;
	}
	pl->addPointIndex(0, unsigned(L.size()));
	pl->setClosed(closed);
	pl->copyGlobalShiftAndScale(ref);
	pl->setColor(color);
	pl->showColors(true);
	pl->setWidth(PointCoordinateType(width));
	pl->setName(name);
	return pl;
}

std::vector<std::array<double, 3>> ring(double x, double y, double z, double r)
{
	std::vector<std::array<double, 3>> L;
	for (int k = 0; k < 48; ++k)
		L.push_back({x + r * std::cos(2 * kPi * k / 48), y + r * std::sin(2 * kPi * k / 48), z});
	return L;
}

std::vector<std::array<double, 3>> lifted(std::vector<std::array<double, 3>> L, double dz)
{
	for (auto& p : L)
		p[2] += dz;
	return L;
}
} // namespace

FindTool::FindTool(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle(u8("Kreslenie podľa vzoru"));
	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(6);
	auto button = [](const char* text, const char* tip) {
		auto* b = new QPushButton(u8(text));
		b->setToolTip(u8(tip));
		b->setFocusPolicy(Qt::NoFocus);
		b->setAutoDefault(false);
		return b;
	};
	auto meters = [](double lo, double hi, double step, const char* tip) {
		auto* s = new QDoubleSpinBox;
		s->setRange(lo, hi), s->setSingleStep(step), s->setDecimals(2), s->setSuffix(" m"), s->setToolTip(u8(tip));
		s->setKeyboardTracking(false);
		return s;
	};
	auto number = [](int lo, int hi, const QString& suffix, const char* tip) {
		auto* s = new QSpinBox;
		s->setRange(lo, hi), s->setSuffix(suffix), s->setToolTip(u8(tip));
		s->setKeyboardTracking(false);
		return s;
	};

	// ---- the settings: what is set once per job
	m_settings = new win::SettingsDialog(windowTitle(), this, [this]() {
		const std::function<void()> keep = win::snapshot(m_content, false); // what is chosen in the window itself stays
		loadSettings(true);
		keep();
	});
	{
		auto* f = m_settings->page(u8("Hľadanie"));
		m_lowest = number(30, 90, " %", "Menej podobné miesta sa do zoznamu vôbec nedostanú");
		f->addRow(u8("V zozname od podobnosti:"), m_lowest);
		m_most = number(50, 5000, "", "Najviac nájdených miest v zozname");
		m_most->setSingleStep(100);
		f->addRow(u8("Najviac nájdených:"), m_most);
		m_decimals = number(0, 3, "", "Počet desatinných miest výšky pri bode v DXF a v CSV");
		f->addRow(u8("Desatinné miesta výšky:"), m_decimals);
	}

	// ---- head
	auto* hd = win::head(
	    windowTitle(), [this]() { openSettings(); }, u8("Koľko nájdených miest sa ukáže, desatinné miesta výšky."), [this]() { stop(true); },
	    u8("Ukončí nástroj. Zakreslené objekty ostanú."));
	hd->setToolTip(slamkit::buildInfo());
	v->addWidget(hd);
	m_cloudInfo = new win::Hint(QString());
	v->addWidget(m_cloudInfo);

	// ---- the example
	{
		auto* row = new QHBoxLayout;
		row->setSpacing(4);
		m_bShape = win::toggle(u8("Stojí v priestore"), u8("Stĺpik, lampa, značka, ker, stĺp…: porovnáva sa tvar a prázdne miesto okolo"));
		m_bFlat = win::toggle(u8("Vzor na ploche"), u8("Poklop, vpust, čiara, šípka, dlaždica…: porovnáva sa kresba v intenzite a jemný tvar povrchu"));
		row->addWidget(m_bShape), row->addWidget(m_bFlat);
		v->addLayout(row);
		connect(m_bShape, &QToolButton::clicked, this, [this]() { setKind(patfind::KIND_SHAPE); });
		connect(m_bFlat, &QToolButton::clicked, this, [this]() { setKind(patfind::KIND_FLAT); });
	}
	m_info = new win::InfoBox;
	v->addWidget(m_info);

	m_marked = new QWidget;
	{
		auto* f = new QFormLayout(m_marked);
		f->setContentsMargins(0, 0, 0, 0);
		m_radius = meters(0.05, 15, 0.05, "Polomer vyznačeného miesta. Má v ňom byť celý objekt a čo najmenej okolia.\nKlávesy + a − ho menia o desatinu.");
		f->addRow(u8("Polomer:"), m_radius);
		m_heights = new QWidget;
		auto* r = new QHBoxLayout(m_heights);
		r->setContentsMargins(0, 0, 0, 0);
		m_bottom = meters(-1, 60, 0.1, "Spodok objektu nad terénom (0 = stojí na zemi)");
		m_top = meters(0, 80, 0.1, "Vrch objektu nad terénom");
		r->addWidget(m_bottom, 1), r->addWidget(new QLabel(u8("až"))), r->addWidget(m_top, 1);
		f->addRow(u8("Nad terénom:"), m_heights);
	}
	v->addWidget(m_marked);
	for (QDoubleSpinBox* s : {m_radius, m_bottom, m_top})
		connect(s, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, s](double) {
			if (m_filling)
				return;
			m_keepRadius |= s == m_radius;
			regionChanged();
		});

	{
		auto* row = new QHBoxLayout;
		row->setSpacing(4);
		m_bFind = win::primary(u8("Nájsť všetky"), u8("Prehľadá celé mračno (okrem skrytého orezom). Enter"));
		m_bFind->setMinimumHeight(27);
		m_bFind->setFocusPolicy(Qt::NoFocus);
		m_bFind->setAutoDefault(false);
		m_bNew = button("Nový vzor", "Zahodí zoznam nájdených a čaká na klik na iný objekt. Zakreslené ostane.");
		row->addWidget(m_bFind, 1), row->addWidget(m_bNew);
		v->addLayout(row);
		connect(m_bFind, &QPushButton::clicked, this, &FindTool::find);
		connect(m_bNew, &QPushButton::clicked, this, &FindTool::newExample);
	}

	// ---- the list
	m_results = new QWidget;
	auto* rl = new QVBoxLayout(m_results);
	rl->setContentsMargins(0, 0, 0, 0);
	rl->setSpacing(6);
	rl->addWidget(win::line());
	{
		auto* row = new QHBoxLayout;
		row->setSpacing(4);
		row->addWidget(new QLabel(u8("Brať od podobnosti:")));
		m_limit = number(0, 100, " %", "Objekty podobné aspoň takto majú „áno“, ostatné „nie“.\nČo si rozhodol ručne, to sa nemení.");
		row->addWidget(m_limit);
		auto* here = button("Áno až po vybraný", "Posunie hranicu podobnosti na vybraný riadok");
		row->addWidget(here, 1);
		rl->addLayout(row);
		connect(m_limit, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) {
			if (!m_filling)
				applyLimit();
		});
		connect(here, &QPushButton::clicked, this, [this]() {
			const int r = m_table->currentRow();
			if (r < 0 || r >= int(m_items.size()))
				return;
			m_items[size_t(r)].byHand = false;
			const int limit = int(std::floor(100 * m_items[size_t(r)].hit.score));
			if (limit == m_limit->value())
				applyLimit();
			else
				m_limit->setValue(limit);
		});
	}
	m_table = new QTableWidget(0, 4);
	m_table->setHorizontalHeaderLabels({u8("Č."), u8("Zhoda"), u8("Výška"), u8("Kresliť")});
	m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
	m_table->setSelectionMode(QAbstractItemView::SingleSelection);
	m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
	m_table->setFocusPolicy(Qt::NoFocus);
	m_table->verticalHeader()->setVisible(false);
	m_table->verticalHeader()->setDefaultSectionSize(22);
	m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
	m_table->setFixedHeight(200);
	m_table->setToolTip(u8("Zoradené od najpodobnejších, prvý je vzor. Výška je výška päty (stredu). Dvojklik prepne áno / nie."));
	rl->addWidget(m_table);
	connect(m_table, &QTableWidget::currentCellChanged, this, [this](int row, int, int before, int) {
		if (!m_filling && row != before)
			rowChanged();
	});
	connect(m_table, &QTableWidget::cellDoubleClicked, this, [this](int row, int) {
		if (row < 0 || row >= int(m_items.size()) || m_items[size_t(row)].state == S_DRAWN)
			return;
		m_items[size_t(row)].state = m_items[size_t(row)].state == S_YES ? S_NO : S_YES, m_items[size_t(row)].byHand = true;
		fillRow(row), count(), showPreview();
	});
	{
		auto* row = new QHBoxLayout;
		row->setSpacing(4);
		auto* yes = button("✓ Áno (Enter)", "Vybraný objekt sa zakreslí, prejde na ďalší");
		auto* no = button("✕ Nie (Delete)", "Vybraný objekt sa nezakreslí, prejde na ďalší");
		m_zoom = new QCheckBox(u8("Približovať"));
		m_zoom->setToolTip(u8("Pri prechádzaní zoznamu (šípky hore a dole) sa pohľad presunie na vybraný objekt"));
		m_zoom->setFocusPolicy(Qt::NoFocus);
		row->addWidget(yes, 1), row->addWidget(no, 1), row->addWidget(m_zoom);
		rl->addLayout(row);
		connect(yes, &QPushButton::clicked, this, [this]() { decide(S_YES); });
		connect(no, &QPushButton::clicked, this, [this]() { decide(S_NO); });
	}

	// ---- the drawing
	rl->addWidget(win::line());
	{
		auto* f = new QFormLayout;
		f->setContentsMargins(0, 0, 0, 0);
		m_layer = new QComboBox;
		m_layer->setEditable(true);
		m_layer->addItems({"POKLOPY", "VPUSTE", "STLPIKY", "LAMPY", "ZNACKY", "STROMY", "ZNACENIE", "OBJEKTY"});
		m_layer->setToolTip(u8("Vrstva výkresu. Názov môžeš napísať aj vlastný."));
		f->addRow(u8("Vrstva:"), m_layer);
		auto* what = new QHBoxLayout;
		what->setSpacing(4);
		m_dPoint = win::toggle(u8("Bod"), u8("Bod v päte (pri vzore na ploche v strede) s výškou"));
		m_dOutline = win::toggle(u8("Obrys"), u8("Pôdorysný obrys: prierez stĺpa, inak celý objekt. Rozmery sú zo vzoru."));
		m_dAxis = win::toggle(u8("Os"), u8("Zvislá os od päty po vrch objektu"));
		m_outline = new QComboBox;
		m_outline->addItems({u8("tvar sám"), u8("kruh"), u8("obdĺžnik")});
		m_outline->setToolTip(u8("Tvar obrysu"));
		what->addWidget(m_dPoint, 1), what->addWidget(m_dOutline, 1), what->addWidget(m_dAxis, 1), what->addWidget(m_outline);
		f->addRow(u8("Zakresliť:"), what);
		rl->addLayout(f);
		for (QToolButton* b : {m_dPoint, m_dOutline, m_dAxis})
			connect(b, &QToolButton::clicked, this, [this]() { count(), showPreview(); });
		connect(m_outline, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
			if (!m_filling && m_stage > 0)
				place(), guide(), showPreview();
		});
	}
	m_count = new QLabel;
	m_count->setWordWrap(true);
	rl->addWidget(m_count);
	{
		auto* row = new QHBoxLayout;
		row->setSpacing(4);
		m_bDraw = win::primary(u8("Zakresliť"), u8("Objekty s „áno“ sa zakreslia do vrstvy a pribudnú medzi výsledky v strome"));
		m_bDraw->setMinimumHeight(27);
		m_bDraw->setFocusPolicy(Qt::NoFocus);
		m_bDraw->setAutoDefault(false);
		row->addWidget(m_bDraw, 1);
		rl->addLayout(row);
		connect(m_bDraw, &QPushButton::clicked, this, &FindTool::draw);
	}
	v->addWidget(m_results);
	{
		auto* row = new QHBoxLayout;
		row->setSpacing(4);
		m_bUndo = button("Vrátiť zakreslenie", "Odstráni naposledy zakreslené objekty");
		m_bCsv = button("CSV…", "Zoznam súradníc objektov s „áno“ a zakreslených");
		auto* dxf = button("DXF…", "Export všetkých výsledkov kreslenia (aj z ostatných nástrojov SLAM)");
		row->addWidget(m_bUndo), row->addStretch(), row->addWidget(m_bCsv), row->addWidget(dxf);
		v->addLayout(row);
		connect(m_bUndo, &QPushButton::clicked, this, &FindTool::undoDraw);
		connect(m_bCsv, &QPushButton::clicked, this, &FindTool::exportCsv);
		connect(dxf, &QPushButton::clicked, this, &FindTool::exportDxf);
	}

	m_scroll = win::wrap(this, m_content);
	m_content->setMinimumWidth(win::kWidth);

	m_clicker = new slamkit::ClickDetector(this);
	m_clicker->onClick = [this](int x, int y) { onClick(x, y); };
	m_keys = new slamkit::KeyCatcher(this);
	loadSettings();
}

FindTool::~FindTool()
{
	m_keys->release();
	m_clicker->attach(nullptr);
	clearPreview();
}

// ------------------------------------------------------------------------------------------- window

bool FindTool::setCloud(ccPointCloud* cloud)
{
	if (!cloud || cloud->size() == 0)
		return false;
	if (m_cloud == cloud && m_cloudId == cloud->getUniqueID() && m_stage > 0)
		return true; // the same one again: the work goes on
	m_cloud = cloud;
	m_cloudId = cloud->getUniqueID();
	m_finder.reset();
	m_items.clear();
	m_drawn.clear();
	m_undo.clear();
	m_cloudInfo->setText(u8("Mračno: ") + cloud->getName());
	newExample();
	return true;
}

bool FindTool::start()
{
	if (!m_associatedWin || !m_cloud)
		return false;
	m_clicker->attach(m_associatedWin);
	m_associatedWin->setUnclosable(true);
	m_associatedWin->setPickingMode(ccGLWindowInterface::NO_PICKING);
	m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA | slamkit::ClickDetector::interactionFlags());
	m_deleteGuard.engage(m_app ? m_app->getMainWindow() : nullptr);
	showPreview();
	const bool ok = ccOverlayDialog::start();
	m_keys->engage({int(Qt::Key_Escape), int(Qt::Key_Return), int(Qt::Key_Enter), int(Qt::Key_Delete), int(Qt::Key_Up), int(Qt::Key_Down), int(Qt::Key_Plus), int(Qt::Key_Minus)},
	               [this](int k) { onKey(k); });
	guide();
	return ok;
}

void FindTool::stop(bool accepted)
{
	m_keys->release();
	m_deleteGuard.release();
	saveSettings();
	clearPreview();
	m_clicker->attach(nullptr);
	if (m_associatedWin)
	{
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->setUnclosable(false);
		m_associatedWin->redraw(false, false);
	}
	// the index of a big cloud takes memory
	m_finder.reset();
	m_items.clear();
	m_stage = 0;
	ccOverlayDialog::stop(accepted);
}

void FindTool::fitPanel()
{
	win::fit(this, m_scroll, m_content, m_associatedWin ? m_associatedWin->qtHeight() : 0);
}

void FindTool::info(const QString& html)
{
	m_info->setHtml(html);
	fitPanel();
	// widgets shown for the first time get their final size only once they are on the screen
	QTimer::singleShot(0, this, [this]() { fitPanel(); });
}

QString FindTool::exampleText() const
{
	const patfind::Figure& f = m_figure;
	auto m = [](double x) { return QString::number(x, 'f', 2); };
	QString t;
	if (m_example.kind == patfind::KIND_FLAT)
	{
		t = f.round ? u8("Kruh s priemerom <b>%1 m</b>").arg(m(f.length)) : u8("Obdĺžnik <b>%1 × %2 m</b>").arg(m(f.length), m(f.width));
		t += m_example.usesIntensity && m_example.usesRelief ? u8(", porovná sa intenzita aj povrch.")
		     : m_example.usesIntensity                      ? u8(", porovná sa intenzita.")
		                                                    : u8(", porovná sa povrch.");
	}
	else
	{
		t = u8("Výška <b>%1 m</b>, ").arg(m(m_region.z1 - m_region.z0));
		t += f.pole ? u8("stĺp ") : u8("obrys ");
		t += f.round ? u8("s priemerom %1 m.").arg(m(f.length)) : u8("%1 × %2 m.").arg(m(f.length), m(f.width));
	}
	return t;
}

void FindTool::guide()
{
	m_marked->setVisible(m_stage == 1);
	m_heights->setVisible(m_region.kind != patfind::KIND_FLAT);
	if (auto* f = qobject_cast<QFormLayout*>(m_marked->layout()))
		if (QWidget* l = f->labelForField(m_heights))
			l->setVisible(m_region.kind != patfind::KIND_FLAT);
	m_bFind->setVisible(m_stage < 2);
	m_bFind->setEnabled(m_stage == 1 && m_example.error.empty());
	m_bNew->setVisible(m_stage > 0);
	m_results->setVisible(m_stage == 2);
	m_bCsv->setEnabled(m_stage == 2 && !m_items.empty());
	m_bUndo->setEnabled(!m_undo.empty());
	for (QToolButton* b : {m_bShape, m_bFlat})
	{
		b->setVisible(m_stage < 2);
		b->setEnabled(m_stage == 1);
		b->setChecked(m_stage == 1 && (b == m_bFlat) == (m_region.kind == patfind::KIND_FLAT));
	}
	if (m_stage == 0)
		info(u8("<b>Klikni na jeden objekt</b>, ktorý sa má nájsť všade: poklop, stĺpik, lampu, značku, čiaru na ceste."));
	else if (m_stage == 1)
	{
		if (m_example.error == "few")
			info(u8("<font color='#c03030'>Vo vyznačenom mieste je málo bodov.</font> Zväčši polomer alebo klikni inde."));
		else if (m_example.error == "plain")
			info(u8("<font color='#c03030'>Plocha sa tu ničím nelíši od okolia</font>, ani intenzitou, ani povrchom. Zväčši polomer alebo klikni inde."));
		else
			info(exampleText() + u8("<br>Ak vyznačenie nesedí na objekt, uprav <b>polomer</b> alebo klikni znova. Potom <b>Nájsť všetky</b>."));
	}
	else if (m_items.size() <= 1)
		info(u8("Nič podobné sa nenašlo. Skús vyznačiť iný kus, alebo menší polomer bez okolia."));
	else
		info(u8("Nájdených <b>%1</b> miest, od najpodobnejších. Prejdi ich šípkou dole: <b>Enter</b> = áno, <b>Delete</b> = nie. "
		        "Klik na objekt v mračne ho vyberie v zozname.")
		         .arg(m_items.size()));
}

void FindTool::openSettings()
{
	saveSettings();
	if (m_settings->run())
		saveSettings();
	else
		loadSettings();
}

void FindTool::loadSettings(bool defaults)
{
	QSettings s;
	// the defaults: a group nothing is ever written to
	s.beginGroup(defaults ? QString("%1Defaults").arg(kGroup) : QString(kGroup));
	m_filling = true;
	m_lowest->setValue(s.value("lowest", 45).toInt());
	m_most->setValue(s.value("most", 1000).toInt());
	m_decimals->setValue(s.value("decimals", 2).toInt());
	m_layer->setCurrentText(s.value("layer", "OBJEKTY").toString());
	m_dPoint->setChecked(s.value("point", true).toBool());
	m_dOutline->setChecked(s.value("outline", true).toBool());
	m_dAxis->setChecked(s.value("axis", false).toBool());
	m_outline->setCurrentIndex(s.value("shape", 0).toInt());
	m_zoom->setChecked(s.value("zoom", true).toBool());
	m_filling = false;
}

void FindTool::saveSettings() const
{
	QSettings s;
	s.beginGroup(kGroup);
	s.setValue("lowest", m_lowest->value());
	s.setValue("most", m_most->value());
	s.setValue("decimals", m_decimals->value());
	s.setValue("layer", m_layer->currentText());
	s.setValue("point", m_dPoint->isChecked());
	s.setValue("outline", m_dOutline->isChecked());
	s.setValue("axis", m_dAxis->isChecked());
	s.setValue("shape", m_outline->currentIndex());
	s.setValue("zoom", m_zoom->isChecked());
}

bool FindTool::cloudOpen()
{
	ccHObject* root = m_app->dbRootObject();
	if (m_cloud && root && root->find(m_cloudId) == m_cloud)
		return true;
	m_cloud = nullptr;
	m_finder.reset();
	m_items.clear();
	m_stage = 0;
	clearPreview();
	guide();
	info(u8("<font color='#c03030'>Mračno už nie je otvorené.</font> Vyber iné a spusti nástroj znova."));
	return false;
}

bool FindTool::ensureFinder()
{
	if (!cloudOpen())
		return false;
	// other clips than before: other points are searched
	if (m_finder && m_finderSize == m_cloud->size() && m_clipRevision == slamclip::revision() && m_shapeRevision == slamclip::shapesRevision())
		return true;
	m_finder.reset();
	m_finderSize = m_cloud->size();
	m_clipRevision = slamclip::revision(), m_shapeRevision = slamclip::shapesRevision();
	const ccPointCloud* pc = m_cloud;
	std::function<float(size_t)> intensity;
	if (CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, "Intensity"))
		intensity = [sf](size_t i) {
			const float x = float(sf->getValue(unsigned(i)));
			return std::isfinite(x) ? x : 0.f;
		};
	else if (pc->hasColors())
		intensity = [pc](size_t i) {
			const ccColor::Rgba& c = pc->getPointColor(unsigned(i));
			return 0.3f * float(c.r) + 0.59f * float(c.g) + 0.11f * float(c.b);
		};
	const bool heights = slamclip::active(), shapes = slamclip::shapesActive();
	std::function<bool(size_t)> skip;
	if (heights || shapes)
		skip = [pc, heights, shapes](size_t i) {
			return (shapes && slamclip::hiddenByShape(pc, unsigned(i))) || (heights && !slamclip::passes(pc->toGlobal3d(*pc->getPoint(unsigned(i))).z));
		};
	auto finder = std::make_unique<patfind::Finder>(reinterpret_cast<const float*>(pc->getPoint(0)), size_t(pc->size()), intensity, skip);
	QString error;
	const bool ok = slamkit::runWithProgress(
	    this, u8("Príprava mračna"), [&finder](const slamkit::Progress& progress) { finder->prepare(0, progress); }, error, windowTitle());
	if (!ok)
	{
		if (!error.isEmpty())
			info(u8("<font color='#c03030'>%1.</font>").arg(error.toHtmlEscaped()));
		return false;
	}
	m_finder = std::move(finder);
	return true;
}

// ------------------------------------------------------------------------------------------- example

void FindTool::newExample()
{
	m_stage = 0;
	m_items.clear();
	m_example = patfind::Example();
	m_keepRadius = false;
	fillTable();
	guide();
	showPreview();
}

void FindTool::onClick(int x, int y)
{
	if (slamclip::pendingPick() || !ensureFinder()) // the click belongs to the toolbar "Orez výšky"
		return;
	// only the points of this cloud, not another entity, a mark of this tool or the symbol of the pivot
	CCVector3d P;
	const double near0 = std::max(0.05, 4 * double(m_associatedWin->computeActualPixelSize()));
	if (!slamkit::depthPick(m_associatedWin, x, y, P, [this, near0](const CCVector3d& Q) { return m_finder->pointNear(Q.x, Q.y, Q.z, near0); }))
		return;
	if (m_stage == 2)
	{
		// a found object is selected in the list
		int best = -1;
		double least = std::max(m_region.radius, 0.5 * std::max(m_figure.length, m_figure.width)) + 0.2;
		for (size_t k = 0; k < m_items.size(); ++k)
		{
			const patfind::Hit& h = m_items[k].hit;
			if (m_example.kind == patfind::KIND_SHAPE && (P.z < h.z - 0.5 || P.z > h.z + (m_region.z1 - m_region.z0) + 0.5))
				continue;
			const double d = std::hypot(P.x - h.x, P.y - h.y);
			if (d < least)
				least = d, best = int(k);
		}
		if (best < 0)
		{
			info(u8("Tu sa nič nenašlo. Ak je to rovnaký objekt, zníž v Nastaveniach podobnosť zoznamu, alebo ho označ ako <b>Nový vzor</b>."));
			return;
		}
		const bool zoom = m_zoom->isChecked();
		m_zoom->setChecked(false); // it is in the view already
		m_table->selectRow(best);
		m_zoom->setChecked(zoom);
		guide();
		return;
	}
	m_click[0] = P.x, m_click[1] = P.y, m_click[2] = P.z;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const double radius = m_region.radius;
	patfind::Region R = m_finder->suggest(m_click);
	if (R.kind == patfind::KIND_FLAT && m_keepRadius)
		R.radius = radius, R.x = P.x, R.y = P.y;
	else
		m_keepRadius = false;
	m_region = R;
	m_stage = 1;
	remake();
	QApplication::restoreOverrideCursor();
	showRegion();
	guide();
	showPreview();
}

void FindTool::remake()
{
	m_example = m_finder->makeExample(m_region);
	m_figure = m_example.error.empty() ? m_finder->figure(m_example, m_outline->currentIndex()) : patfind::Figure();
}

void FindTool::showRegion()
{
	m_filling = true;
	m_radius->setValue(m_region.radius);
	m_bottom->setValue(m_region.z0 - m_region.ground);
	m_top->setValue(m_region.z1 - m_region.ground);
	m_filling = false;
}

void FindTool::setKind(int kind)
{
	if (m_stage != 1 || !ensureFinder())
	{
		guide();
		return;
	}
	if (m_region.kind != kind)
	{
		m_region.kind = kind;
		m_region.x = m_click[0], m_region.y = m_click[1];
		if (kind == patfind::KIND_FLAT)
		{
			m_region.z0 = m_region.z1 = m_region.ground = m_click[2], m_region.onGround = true, m_region.radius = 0.45;
			// the size of the pattern by itself, when the click is on the ground
			const patfind::Region R = m_finder->suggest(m_click);
			if (R.kind == patfind::KIND_FLAT)
				m_region = R;
		}
		else
			m_region.z0 = m_region.ground, m_region.z1 = m_region.ground + std::max(0.5, m_click[2] - m_region.ground + 0.3), m_region.onGround = true;
		m_keepRadius = false;
		remake();
		showRegion();
	}
	guide();
	showPreview();
}

void FindTool::regionChanged()
{
	if (m_stage != 1 || !ensureFinder())
		return;
	m_region.radius = m_radius->value();
	if (m_region.kind == patfind::KIND_SHAPE)
	{
		m_region.z0 = m_region.ground + m_bottom->value();
		m_region.z1 = m_region.ground + std::max(m_top->value(), m_bottom->value() + 0.05);
		m_region.onGround = m_bottom->value() < 0.25;
	}
	QApplication::setOverrideCursor(Qt::WaitCursor);
	remake();
	QApplication::restoreOverrideCursor();
	guide();
	showPreview();
}

void FindTool::onKey(int key)
{
	switch (key)
	{
	case Qt::Key_Escape:
		if (m_stage == 1)
			newExample();
		break;
	case Qt::Key_Return:
	case Qt::Key_Enter:
		if (m_stage == 1 && m_bFind->isEnabled())
			find();
		else if (m_stage == 2)
			decide(S_YES);
		break;
	case Qt::Key_Delete:
		if (m_stage == 2)
			decide(S_NO);
		break;
	case Qt::Key_Up:
	case Qt::Key_Down:
		if (m_stage == 2)
			step(key == Qt::Key_Down ? 1 : -1);
		break;
	case Qt::Key_Plus:
	case Qt::Key_Minus:
		if (m_stage == 1)
			m_radius->setValue(m_radius->value() * (key == Qt::Key_Plus ? 1.1 : 1 / 1.1));
		break;
	default:
		break;
	}
}

// ------------------------------------------------------------------------------------------- search

void FindTool::find()
{
	if (m_stage != 1 || !m_example.error.empty() || !ensureFinder())
		return;
	remake(); // the clips may have changed since the click
	if (!m_example.error.empty())
	{
		guide();
		return;
	}
	patfind::Params P;
	P.minScore = m_lowest->value() / 100.0;
	P.maxHits = size_t(m_most->value());
	std::vector<Item> items;
	QString error;
	const bool ok = slamkit::runWithProgress(
	    this, u8("Hľadám podobné v celom mračne"),
	    [&](const slamkit::Progress& progress) {
		    const std::vector<patfind::Hit> hits = m_finder->search(m_example, P, progress);
		    const size_t most = hits.empty() ? 1 : std::max<size_t>(200, std::min<size_t>(20000, 1500000 / hits.size()));
		    std::vector<std::vector<uint32_t>> pts = m_finder->pointsOf(m_example, hits, most);
		    const std::vector<patfind::Placed> placed = m_finder->place(m_example, m_figure, hits);
		    for (size_t k = 0; k < hits.size(); ++k)
		    {
			    Item it;
			    it.hit = hits[k];
			    it.placed = placed[k];
			    it.points = std::move(pts[k]);
			    items.push_back(std::move(it));
		    }
	    },
	    error, windowTitle());
	if (!ok)
	{
		if (!error.isEmpty())
			info(u8("<font color='#c03030'>%1.</font>").arg(error.toHtmlEscaped()));
		return;
	}
	if (!cloudOpen())
		return;
	m_items = std::move(items);
	m_stage = 2;
	// what is already in the drawing (another example of the same thing) is not offered again
	ccHObject* root = m_app->dbRootObject();
	m_drawn.erase(std::remove_if(m_drawn.begin(), m_drawn.end(), [&](const Drawn& d) { return !root || !root->find(d.holder); }), m_drawn.end());
	for (Item& it : m_items)
		for (const Drawn& d : m_drawn)
			if (std::hypot(d.x - it.placed.foot[0], d.y - it.placed.foot[1]) < std::min(d.reach, 0.5 * std::max(m_figure.width, 0.2)) && std::fabs(d.z - it.placed.foot[2]) < 1.0)
				it.state = S_DRAWN;
	std::vector<double> scores;
	for (const Item& it : m_items)
		scores.push_back(it.hit.score);
	m_filling = true;
	m_limit->setValue(int(std::ceil(100 * patfind::naturalCut(scores, P.minScore))));
	m_filling = false;
	m_app->dispToConsole(u8(kTag) + u8("Vzor: %1 Nájdených miest: %2.").arg(exampleText().remove("<b>").remove("</b>")).arg(m_items.size()));
	fillTable();
	applyLimit();
	guide();
	if (!m_items.empty())
	{
		const bool zoom = m_zoom->isChecked();
		m_zoom->setChecked(false); // the view stays until the user goes through the list
		m_table->selectRow(0);
		m_zoom->setChecked(zoom);
	}
	showPreview();
}

void FindTool::place()
{
	if (m_stage == 0 || !m_example.error.empty() || !ensureFinder())
		return;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	m_figure = m_finder->figure(m_example, m_outline->currentIndex());
	std::vector<patfind::Hit> hits;
	for (const Item& it : m_items)
		hits.push_back(it.hit);
	const std::vector<patfind::Placed> placed = m_finder->place(m_example, m_figure, hits);
	for (size_t k = 0; k < placed.size(); ++k)
		if (m_items[k].state != S_DRAWN)
			m_items[k].placed = placed[k];
	QApplication::restoreOverrideCursor();
}

void FindTool::applyLimit()
{
	for (Item& it : m_items)
		if (!it.byHand && it.state != S_DRAWN)
			it.state = it.hit.score * 100 >= m_limit->value() ? S_YES : S_NO;
	for (int r = 0; r < int(m_items.size()); ++r)
		fillRow(r);
	count();
	showPreview();
}

void FindTool::fillTable()
{
	m_filling = true;
	m_table->setRowCount(int(m_items.size()));
	for (int r = 0; r < int(m_items.size()); ++r)
	{
		for (int c = 0; c < 4; ++c)
		{
			auto* it = new QTableWidgetItem;
			it->setTextAlignment(Qt::AlignCenter);
			m_table->setItem(r, c, it);
		}
		fillRow(r);
	}
	m_filling = false;
}

void FindTool::fillRow(int r)
{
	if (r < 0 || r >= int(m_items.size()) || !m_table->item(r, 3) || !m_cloud)
		return;
	const Item& it = m_items[size_t(r)];
	const CCVector3d G = m_cloud->toGlobal3d(CCVector3d(it.placed.foot[0], it.placed.foot[1], it.placed.foot[2]));
	m_table->item(r, 0)->setText(QString::number(r + 1));
	m_table->item(r, 1)->setText(u8("%1 %").arg(100 * it.hit.score, 0, 'f', 0));
	m_table->item(r, 2)->setText(QString::number(G.z, 'f', m_decimals->value()));
	QTableWidgetItem* s = m_table->item(r, 3);
	s->setText(stateText(it.state));
	const bool dark = win::dark(this);
	s->setForeground(it.state == S_DRAWN ? QColor(dark ? "#82b1ff" : "#1f5f9f") : it.state == S_YES ? QColor(dark ? "#81c784" : "#1f7a40") : QColor(dark ? "#ff8a80" : "#c03030"));
	QFont f = m_table->font();
	f.setBold(it.byHand);
	s->setFont(f);
}

void FindTool::count()
{
	int yes = 0, drawn = 0;
	for (const Item& it : m_items)
		yes += it.state == S_YES, drawn += it.state == S_DRAWN;
	QString t = u8("Áno: <b>%1</b> z %2").arg(yes).arg(m_items.size());
	if (drawn)
		t += u8(", už zakreslené: %1").arg(drawn);
	m_count->setText(t + ".");
	const bool any = m_dPoint->isChecked() || m_dOutline->isChecked() || (m_dAxis->isChecked() && m_example.kind == patfind::KIND_SHAPE);
	m_dAxis->setEnabled(m_example.kind == patfind::KIND_SHAPE);
	m_bDraw->setText(yes ? u8("Zakresliť %1").arg(yes) : u8("Zakresliť"));
	m_bDraw->setEnabled(yes > 0 && any);
}

void FindTool::rowChanged()
{
	const int r = m_table->currentRow();
	if (r >= 0 && m_zoom->isChecked())
		zoomTo(r);
	showPreview();
}

void FindTool::step(int by)
{
	const int r = std::max(0, std::min(int(m_items.size()) - 1, m_table->currentRow() + by));
	if (r != m_table->currentRow())
		m_table->selectRow(r);
	else if (r >= 0 && r < int(m_items.size()))
		rowChanged();
}

void FindTool::decide(int state)
{
	const int r = m_table->currentRow();
	if (r < 0 || r >= int(m_items.size()))
		return;
	Item& it = m_items[size_t(r)];
	if (it.state != S_DRAWN)
		it.state = state, it.byHand = true;
	fillRow(r);
	count();
	step(1);
}

void FindTool::zoomTo(int r)
{
	if (!m_associatedWin || r < 0 || r >= int(m_items.size()))
		return;
	const Item& it = m_items[size_t(r)];
	const double h = m_example.kind == patfind::KIND_SHAPE ? m_region.z1 - m_region.z0 : 0;
	const double m = std::max({0.8, 0.75 * h, 1.6 * m_region.radius});
	const double x = it.hit.x, y = it.hit.y, z = it.hit.z + 0.5 * h;
	ccBBox box(CCVector3(float(x - m), float(y - m), float(z - m)), CCVector3(float(x + m), float(y + m), float(z + m)), true);
	m_associatedWin->updateConstellationCenterAndZoom(&box);
}

// ------------------------------------------------------------------------------------------- preview

void FindTool::clearPreview()
{
	if (m_previewWin)
	{
		if (m_marks)
			m_previewWin->removeFromOwnDB(m_marks);
		if (m_colored)
			m_previewWin->removeFromOwnDB(m_colored);
	}
	delete m_marks;
	delete m_colored;
	m_marks = nullptr, m_colored = nullptr, m_previewWin = nullptr;
}

void FindTool::showPreview()
{
	clearPreview();
	if (!m_associatedWin || !m_cloud || !started())
	{
		if (m_associatedWin && m_cloud && m_stage == 0)
			m_associatedWin->redraw(false, false);
		return;
	}
	m_marks = new ccHObject("SLAM find");
	const ccPointCloud& ref = *m_cloud;
	auto line = [&](const std::vector<std::array<double, 3>>& L, bool closed, const ccColor::Rgb& c, int width) {
		if (ccPolyline* pl = polyline(L, closed, "", c, ref, width))
			m_marks->addChild(pl);
	};
	auto label = [&](const std::array<double, 3>& p, const QString& text, const ccColor::Rgb& c) {
		auto* one = new ccPointCloud(text);
		if (one->reserve(1))
		{
			one->addPoint(CCVector3(PointCoordinateType(p[0]), PointCoordinateType(p[1]), PointCoordinateType(p[2])));
			one->setColor(ccColor::Rgba(c.r, c.g, c.b, 255));
			one->showColors(true);
			one->setPointSize(4);
			one->showNameIn3D(true);
		}
		m_marks->addChild(one);
	};
	const bool flat = m_region.kind == patfind::KIND_FLAT;
	size_t total = 0;
	if (m_stage == 1)
		total = std::min<size_t>(m_example.points.size(), 300000);
	else if (m_stage == 2)
		for (const Item& it : m_items)
			total += it.points.size();
	if (total && !(flat && m_stage == 1))
	{
		m_colored = new ccPointCloud("SLAM find points");
		if (m_colored->reserve(unsigned(total)) && m_colored->reserveTheRGBTable())
		{
			if (m_stage == 1)
			{
				const double by = double(m_example.points.size()) / double(total);
				for (size_t k = 0; k < total; ++k)
				{
					m_colored->addPoint(*m_cloud->getPoint(m_example.points[size_t(double(k) * by)]));
					m_colored->addColor(kExample);
				}
			}
			else
				for (int r = 0; r < int(m_items.size()); ++r)
				{
					const ccColor::Rgb c = r == m_table->currentRow() ? kActive : colorOf(m_items[size_t(r)].state);
					for (uint32_t i : m_items[size_t(r)].points)
						m_colored->addPoint(*m_cloud->getPoint(i)), m_colored->addColor(c);
				}
			m_colored->showColors(true);
			m_colored->setPointSize(4);
		}
		else
		{
			delete m_colored;
			m_colored = nullptr;
		}
	}
	if (m_stage == 1)
	{
		const patfind::Region& R = m_region;
		std::vector<std::array<double, 3>> low = ring(R.x, R.y, R.z0, R.radius);
		if (flat)
			for (auto& p : low)
				p[2] = m_finder->heightAt(p[0], p[1], p[2]);
		line(lifted(low, 0.03), true, kExample, 2);
		if (!flat)
		{
			line(ring(R.x, R.y, R.z1, R.radius), true, kExample, 2);
			for (int k = 0; k < 4; ++k)
			{
				const double x = R.x + R.radius * std::cos(k * kPi / 2), y = R.y + R.radius * std::sin(k * kPi / 2);
				line({{x, y, R.z0}, {x, y, R.z1}}, false, kExample, 1);
			}
		}
		if (m_example.error.empty())
		{
			patfind::Hit h;
			h.x = R.x, h.y = R.y, h.z = R.z0, h.height = R.z1 - R.z0;
			const patfind::Placed P = m_finder->place(m_example, m_figure, h);
			line(lifted(P.outline, 0.03), true, kActive, 3);
		}
	}
	else if (m_stage == 2)
	{
		for (int r = 0; r < int(m_items.size()); ++r)
		{
			const Item& it = m_items[size_t(r)];
			const bool active = r == m_table->currentRow();
			// the refused ones far down the list would only be in the way
			if (!active && it.state == S_NO && !it.byHand && r > 300)
				continue;
			const ccColor::Rgb c = active ? kActive : colorOf(it.state);
			line(lifted(it.placed.outline, 0.03), true, c, active ? 4 : it.state == S_NO ? 1 : 3);
			if (!active && it.state == S_NO)
				continue; // no pin, no number: the picture stays readable
			std::array<double, 3> top = it.placed.top;
			if (flat)
				top[2] += std::max(0.5, std::min(1.5, m_figure.length)); // a pin, to be seen from the side too
			else
				top[2] += 0.3;
			line({it.placed.foot, top}, false, c, active ? 3 : 2);
			if (active || r < 200)
				label(top, QString::number(r + 1), c);
		}
	}
	m_previewWin = m_associatedWin;
	for (ccHObject* o : {m_marks, static_cast<ccHObject*>(m_colored)})
		if (o)
		{
			o->setDisplay_recursive(m_previewWin);
			m_previewWin->addToOwnDB(o);
		}
	m_previewWin->redraw(false, false);
}

// ------------------------------------------------------------------------------------------- results

void FindTool::draw()
{
	if (m_stage != 2 || !cloudOpen())
		return;
	QString layer = m_layer->currentText().trimmed().toUpper();
	layer.replace(QRegularExpression("[^\\w\\-]+", QRegularExpression::UseUnicodePropertiesOption), "_");
	if (layer.isEmpty())
		layer = "OBJEKTY";
	m_layer->setCurrentText(layer);
	saveSettings();
	const bool flat = m_example.kind == patfind::KIND_FLAT;
	const bool point = m_dPoint->isChecked(), outline = m_dOutline->isChecked(), axis = m_dAxis->isChecked() && !flat;

	// the results of all SLAM tools of this cloud together
	const QString groupName = u8("SLAM – %1").arg(m_cloud->getName());
	ccHObject* group = nullptr;
	for (ccHObject* g : edgeexport::resultGroups(m_app))
		if (g->getName() == groupName)
			group = g;
	const bool groupNew = !group;
	if (groupNew)
	{
		group = new ccHObject(groupName);
		group->setMetaData("SN_results", true);
	}
	auto* holder = new ccHObject;
	holder->setMetaData("SN_layer", layer);
	ccPointCloud* points = nullptr;
	const ccColor::Rgb color(255, 200, 0);
	int n = 0;
	std::vector<Drawn> drawn;
	for (int r = 0; r < int(m_items.size()); ++r)
	{
		Item& it = m_items[size_t(r)];
		if (it.state != S_YES)
			continue;
		++n;
		const patfind::Placed& P = it.placed;
		const QString name = QString("%1 %2").arg(layer).arg(r + 1);
		auto tagged = [&](ccPolyline* pl) {
			if (!pl)
				return;
			pl->setMetaData("SN_layer", layer);
			pl->setMetaData("SN_similarity", it.hit.score);
			holder->addChild(pl);
		};
		if (outline)
		{
			ccPolyline* pl = polyline(P.outline, true, name + u8(" obrys"), color, *m_cloud);
			if (pl && P.round)
			{
				// a true circle in the export: four quarters
				std::vector<edgecore::ArcVertex> arcs;
				for (int k = 0; k < 4; ++k)
				{
					const double a = k * kPi / 2;
					arcs.push_back({{P.foot[0] + P.radius * std::cos(a), P.foot[1] + P.radius * std::sin(a), P.foot[2]}, std::tan(kPi / 8)});
				}
				pl->setMetaData("SN_arcs", arcmeta::encode(arcs));
			}
			tagged(pl);
		}
		if (axis)
			tagged(polyline({P.foot, P.top}, false, name + u8(" os"), color, *m_cloud));
		if (point)
		{
			if (!points)
			{
				points = new ccPointCloud(u8("body"));
				points->copyGlobalShiftAndScale(*m_cloud);
			}
			if (points->reserve(points->size() + 1))
				points->addPoint(CCVector3(PointCoordinateType(P.foot[0]), PointCoordinateType(P.foot[1]), PointCoordinateType(P.foot[2])));
		}
		it.state = S_DRAWN;
		drawn.push_back({P.foot[0], P.foot[1], P.foot[2], std::max(0.1, 0.5 * m_figure.length), holder->getUniqueID()});
	}
	if (points)
	{
		points->setColor(ccColor::Rgba(color.r, color.g, color.b, 255));
		points->showColors(true);
		points->setPointSize(7);
		points->setMetaData("SN_layer", layer);
		points->setMetaData("SN_decimals", m_decimals->value());
		holder->addChild(points);
	}
	if (!n || !holder->getChildrenNumber())
	{
		delete holder;
		if (groupNew)
			delete group;
		return;
	}
	++m_counter;
	holder->setName(u8("Podľa vzoru %1: %2 (%3)").arg(m_counter).arg(layer).arg(n));
	// into the sublayer of its DXF layer, so the layer panel and the DXF export see it
	bool subNew = false;
	ccHObject* sub = edgeexport::sublayer(group, layer, subNew);
	ccHObject* target = sub ? sub : group;
	target->addChild(holder);
	for (ccHObject *g = target, *root = m_app->dbRootObject(); g && g != root; g = g->getParent())
		g->setEnabled(true);
	slamkit::addToDBShown(m_app, groupNew ? group : subNew ? sub : holder, m_cloud, m_associatedWin, false, true, false, true);
	m_drawn.insert(m_drawn.end(), drawn.begin(), drawn.end());
	m_undo.push_back(holder->getUniqueID());
	const QString msg = u8("Zakreslené: %1 × do vrstvy %2.").arg(n).arg(layer);
	m_app->dispToConsole(u8(kTag) + msg);
	for (int r = 0; r < int(m_items.size()); ++r)
		fillRow(r);
	count();
	guide();
	info(u8("<b>%1</b><br>Nájdeš ich v strome v skupine „%2“. Pokračuj v zozname, alebo stlač <b>Nový vzor</b>.").arg(msg, groupName.toHtmlEscaped()));
	showPreview();
	m_app->updateUI();
}

void FindTool::undoDraw()
{
	ccHObject* root = m_app->dbRootObject();
	while (!m_undo.empty())
	{
		const unsigned id = m_undo.back();
		m_undo.pop_back();
		ccHObject* o = root ? root->find(id) : nullptr;
		if (!o)
			continue; // deleted in the tree by the user
		// back to "yes" what was drawn there
		for (Item& it : m_items)
			for (const Drawn& d : m_drawn)
				if (d.holder == id && it.state == S_DRAWN && std::hypot(d.x - it.placed.foot[0], d.y - it.placed.foot[1]) < 0.02)
					it.state = S_YES;
		m_drawn.erase(std::remove_if(m_drawn.begin(), m_drawn.end(), [id](const Drawn& d) { return d.holder == id; }), m_drawn.end());
		// the groups that would stay empty go too
		while (o->getParent() && o->getParent() != root && o->getParent()->getChildrenNumber() == 1)
			o = o->getParent();
		m_app->removeFromDB(o);
		break;
	}
	for (int r = 0; r < int(m_items.size()); ++r)
		fillRow(r);
	if (m_stage == 2)
		count();
	guide();
	showPreview();
}

void FindTool::exportCsv()
{
	if (!cloudOpen() || m_items.empty())
		return;
	QSettings s;
	const QString path = QFileDialog::getSaveFileName(this, "CSV", s.value(QString("%1/dir").arg(kGroup)).toString() + "/" + m_layer->currentText().toLower() + ".csv", "CSV (*.csv)");
	if (path.isEmpty())
		return;
	s.setValue(QString("%1/dir").arg(kGroup), QFileInfo(path).absolutePath());
	QFile f(path);
	if (!f.open(QIODevice::WriteOnly | QIODevice::Text))
	{
		QMessageBox::warning(this, "CSV", u8("Súbor sa nedá zapísať:\n%1").arg(path));
		return;
	}
	QTextStream t(&f);
	const bool flat = m_example.kind == patfind::KIND_FLAT;
	t << (flat ? "cislo;x;y;z;natocenie_st;podobnost_pct;vrstva\n" : "cislo;x;y;z;vyska_objektu;natocenie_st;podobnost_pct;vrstva\n");
	int n = 0;
	for (int r = 0; r < int(m_items.size()); ++r)
	{
		const Item& it = m_items[size_t(r)];
		if (it.state == S_NO)
			continue;
		++n;
		const CCVector3d G = m_cloud->toGlobal3d(CCVector3d(it.placed.foot[0], it.placed.foot[1], it.placed.foot[2]));
		t << r + 1 << ';' << QString::number(G.x, 'f', 3) << ';' << QString::number(G.y, 'f', 3) << ';' << QString::number(G.z, 'f', 3) << ';';
		if (!flat)
			t << QString::number(it.placed.top[2] - it.placed.foot[2], 'f', 2) << ';';
		t << QString::number(it.hit.yaw * 180 / kPi, 'f', 0) << ';' << QString::number(100 * it.hit.score, 'f', 0) << ';' << m_layer->currentText() << '\n';
	}
	m_app->dispToConsole(u8(kTag) + u8("CSV: %1 objektov, %2").arg(n).arg(path));
}

void FindTool::exportDxf()
{
	edgeexport::exportDxfDialog(m_app->getMainWindow(), m_app, edgeexport::resultGroups(m_app));
}
