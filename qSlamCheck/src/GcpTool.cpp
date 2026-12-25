#include "ShowInView.h"
#include "GcpTool.h"

#include "BuildInfo.h"
#include "CCCompat.h"
#include "CloudUtil.h"
#include "DgnExport.h"
#include "JobProfile.h"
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
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontMetrics>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QImage>
#include <QInputDialog>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPdfWriter>
#include <QPixmap>
#include <QPushButton>
#include <QScrollBar>
#include <QSettings>
#include <QTableWidget>
#include <QTextDocument>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <cmath>

namespace
{
const char* kTag = "[SLAM kontrola] ";

QStringList targetNames()
{
	return {QString::fromUtf8("Šachovnica"), QString::fromUtf8("Svetlá značka / fólia"), QString::fromUtf8("Ručne"),
	        QString::fromUtf8("Len výška (povrch)")};
}
QStringList dimNames()
{
	return {"1D", "2D", "3D"};
}
QString stateName(int s)
{
	static const char* n[] = {"—", "nájdený", "ručne", "nenájdený", "skontroluj"};
	return QString::fromUtf8(n[std::max(0, std::min(4, s))]);
}

//! points of the clouds around a global position, relative to it
struct Extract
{
	std::vector<double> xyz, t;
	std::vector<float> I;
	bool hasI = false, hasT = false;
};
} // namespace

namespace win = slamkit::win;

GcpTool::GcpTool(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle(QString::fromUtf8("Kontrola na GCP"));
	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(6);
	auto button = [](const char* text, const char* tip = "") {
		auto* b = new QPushButton(QString::fromUtf8(text));
		b->setToolTip(QString::fromUtf8(tip));
		b->setFocusPolicy(Qt::NoFocus);
		b->setAutoDefault(false);
		return b;
	};
	auto spin = [](double lo, double hi, double step, int dec, const QString& suf, const QString& tip) {
		auto* s = new QDoubleSpinBox;
		s->setRange(lo, hi), s->setSingleStep(step), s->setDecimals(dec), s->setSuffix(suf), s->setToolTip(tip);
		return s;
	};

	// ---- the settings: what is set once per job
	m_settings = new win::SettingsDialog(windowTitle(), this, [this]() {
		const std::function<void()> keep = win::snapshot(m_content, false); // what is chosen in the window itself stays
		loadSettings(true);
		keep();
	});
	{
		auto* f = m_settings->page(QString::fromUtf8("Hľadanie terčov"));
		m_profile = new QComboBox;
		m_profile->addItems(slamkit::profileNames());
		connect(m_profile, QOverload<int>::of(&QComboBox::activated), this, [this](int k) { m_search->setValue(k == slamkit::PROFILE_INTERIOR ? 0.3 : 0.5); });
		f->addRow(QString::fromUtf8("Profil zákazky:"), m_profile);
		m_search = spin(0.1, 3.0, 0.05, 2, " m", QString::fromUtf8("Terč sa hľadá v tomto okolí zadanej súradnice"));
		f->addRow(QString::fromUtf8("Hľadať do:"), m_search);
		m_square = spin(0.0, 0.5, 0.01, 3, " m", QString::fromUtf8("Strana jedného poľa šachovnice; 0 = automaticky (7,5 – 30 cm)"));
		m_square->setSpecialValueText(QString::fromUtf8("automaticky"));
		f->addRow(QString::fromUtf8("Pole šachovnice:"), m_square);
		m_mark = spin(0.02, 0.5, 0.01, 3, " m", QString::fromUtf8("Priemer kruhu / strana fólie"));
		f->addRow(QString::fromUtf8("Značka, fólia:"), m_mark);
		m_tolXY = spin(0.001, 1.0, 0.005, 3, " m", QString::fromUtf8("Najväčší dovolený rozdiel polohy (mračno – terén)"));
		m_tolZ = spin(0.001, 1.0, 0.005, 3, " m", QString::fromUtf8("Najväčší dovolený rozdiel výšky (mračno – terén)"));
		m_onlyInCloud = new QCheckBox(QString::fromUtf8("Len body v rozsahu mračna"));
		m_onlyInCloud->setChecked(true);
		m_onlyInCloud->setToolTip(QString::fromUtf8("Body zo súboru, pri ktorých nie sú žiadne body mračna (napr. GCP celého 10 km úseku pri skene 500 m),\n"
		                                            "sa nezobrazia v tabuľke, nehľadajú sa a nie sú v súhrne ani v exportoch (CSV, DXF, PDF)."));
		f->addRow(m_onlyInCloud);
	}

	// ---- head
	auto* hd = win::head(
	    windowTitle(), [this]() { openSettings(); }, QString::fromUtf8("Profil zákazky, okolie hľadania, rozmery terčov."), [this]() { stop(true); },
	    QString::fromUtf8("Ukončí nástroj. Body a výsledky ostanú, kým je CloudCompare otvorený."));
	hd->setToolTip(slamkit::buildInfo());
	v->addWidget(hd);
	m_cloudInfo = new win::Hint(QString());
	v->addWidget(m_cloudInfo);

	// ---- the points
	auto* top = new QHBoxLayout;
	top->setSpacing(4);
	auto* bLoad = button("Načítať body…", "TXT / CSV z terénu: číslo, Y, X, Z (oddeľovač ; , tabulátor alebo medzery)");
	auto* bAdd = button("Pridať klikom", "Bod bez súradníc z terénu: klikni približne na terč – nájde sa jeho stred (napr. na vyskúšanie)");
	auto* bDel = button("Odstrániť", "Odstráni vybrané body zo zoznamu");
	top->addWidget(bLoad, 1), top->addWidget(bAdd, 1), top->addWidget(bDel, 1);
	v->addLayout(top);
	connect(bLoad, &QPushButton::clicked, this, &GcpTool::loadFile);
	connect(bAdd, &QPushButton::clicked, this, &GcpTool::addByClick);
	connect(bDel, &QPushButton::clicked, this, &GcpTool::removeSelected);

	// ---- what the new points are, what passes
	m_target = new QComboBox;
	m_target->addItems(targetNames());
	m_target->setToolTip(QString::fromUtf8("Typ cieľa pre nové body. Zvoľ ho pred načítaním; pri vybranom bode sa dá zmeniť pod tabuľkou."));
	m_dims = new QComboBox;
	m_dims->addItems({QString::fromUtf8("1D – len výška"), QString::fromUtf8("2D – len poloha"), QString::fromUtf8("3D – poloha aj výška")});
	m_dims->setToolTip(QString::fromUtf8("Čo sa kontroluje pri nových bodoch. Pri vybranom bode sa dá zmeniť pod tabuľkou."));
	{
		auto* f = new QFormLayout;
		f->setContentsMargins(0, 0, 0, 0);
		auto* r1 = new QHBoxLayout;
		for (QComboBox* c : {m_target, m_dims})
		{
			c->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
			c->setMinimumContentsLength(8);
			r1->addWidget(c, 1);
		}
		f->addRow(QString::fromUtf8("Nové body:"), r1);
		auto* r2 = new QHBoxLayout;
		r2->addWidget(new QLabel(QString::fromUtf8("poloha")));
		r2->addWidget(m_tolXY, 1);
		r2->addWidget(new QLabel(QString::fromUtf8("výška")));
		r2->addWidget(m_tolZ, 1);
		f->addRow(QString::fromUtf8("Tolerancia:"), r2);
		v->addLayout(f);
	}

	m_status = new win::InfoBox;
	v->addWidget(m_status);

	auto* bAll = win::primary(QString::fromUtf8("Vyhľadať všetky"), QString::fromUtf8("Nájde stredy terčov všetkých bodov podľa intenzity a porovná ich so súradnicami z terénu"));
	bAll->setFocusPolicy(Qt::NoFocus), bAll->setAutoDefault(false), bAll->setMinimumHeight(27);
	v->addWidget(bAll);

	// ---- table, the selected point
	m_results = new QWidget;
	auto* rl = new QVBoxLayout(m_results);
	rl->setContentsMargins(0, 0, 0, 0);
	rl->setSpacing(6);
	m_table = new QTableWidget(0, 11);
	m_table->setHorizontalHeaderLabels({QString::fromUtf8("Bod"), "Typ", "Kontrola", "Stav", "dY", "dX", "dZ", QString::fromUtf8("dPoloha"), "d3D",
	                                    QString::fromUtf8("σ mm"), QString::fromUtf8("Skóre")});
	m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::Fixed);
	m_table->horizontalHeader()->setHighlightSections(false); // bold, wider
	m_table->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
	m_table->verticalHeader()->setVisible(false);
	m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
	m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
	m_table->setToolTip(QString::fromUtf8("Odchýlky v mm (mračno – terén). Dvojklik = priblížiť. Výber viacerých: Ctrl / Shift."));
	rl->addWidget(m_table);
	m_wide = new QCheckBox(QString::fromUtf8("Celá tabuľka (všetky stĺpce)"));
	m_wide->setFocusPolicy(Qt::NoFocus);
	auto* under = new QHBoxLayout;
	under->addWidget(m_wide, 1);
	under->addWidget(new win::Hint(QString::fromUtf8("odchýlky v mm")));
	rl->addLayout(under);
	connect(m_wide, &QCheckBox::toggled, this, [this](bool) { applyWidth(); });

	m_selected = new QWidget;
	auto* selBox = new QVBoxLayout(m_selected);
	selBox->setContentsMargins(0, 0, 0, 0);
	selBox->setSpacing(6);
	auto* sel = new QHBoxLayout;
	m_image = new QLabel;
	m_image->setFixedSize(150, 150);
	m_image->setScaledContents(true);
	m_image->setAlignment(Qt::AlignCenter);
	m_image->setStyleSheet("background:#202020");
	m_image->setToolTip(QString::fromUtf8("Intenzita na rovine terča (normalizovaná po prechodoch):\nčervený krížik = súradnica z terénu, zelený = nájdený stred"));
	sel->addWidget(m_image, 0, Qt::AlignTop);
	auto* side = new QVBoxLayout;
	side->setSpacing(4);
	m_detail = new QLabel;
	m_detail->setWordWrap(true);
	side->addWidget(m_detail);
	m_selTarget = new QComboBox;
	m_selTarget->addItems(targetNames());
	m_selTarget->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
	m_selTarget->setToolTip(QString::fromUtf8("Typ cieľa vybraných bodov"));
	side->addWidget(m_selTarget);
	m_selDims = new QComboBox;
	m_selDims->addItems({QString::fromUtf8("1D – len výška"), QString::fromUtf8("2D – len poloha"), QString::fromUtf8("3D – poloha aj výška")});
	m_selDims->setToolTip(QString::fromUtf8("Čo sa kontroluje pri vybraných bodoch"));
	side->addWidget(m_selDims);
	side->addStretch();
	sel->addLayout(side, 1);
	selBox->addLayout(sel);
	connect(m_selTarget, QOverload<int>::of(&QComboBox::activated), this, [this](int k) {
		for (const QModelIndex& i : m_table->selectionModel()->selectedRows())
			if (i.row() < int(m_gcps.size()))
				m_gcps[size_t(i.row())].target = k, m_gcps[size_t(i.row())].state = 0, refreshRow(i.row());
		refreshSummary();
		showImage(m_table->currentRow());
	});
	connect(m_selDims, QOverload<int>::of(&QComboBox::activated), this, [this](int k) {
		for (const QModelIndex& i : m_table->selectionModel()->selectedRows())
			if (i.row() < int(m_gcps.size()))
				m_gcps[size_t(i.row())].dims = k + 1, refreshRow(i.row());
		refreshSummary();
	});
	connect(m_table, &QTableWidget::currentCellChanged, this, [this](int r, int, int, int) { showImage(r); });
	connect(m_table, &QTableWidget::cellDoubleClicked, this, [this](int r, int) { zoomTo(r); });

	auto* act = new QHBoxLayout;
	act->setSpacing(4);
	auto* bSel = button("Vyhľadať vybrané");
	auto* bMan = button("Kliknúť stred", "Pri vybranom bode: ďalší klik do 3D okna je jeho stred (prirodzený bod, šachta, roh…)");
	auto* bZoom = button("Priblížiť", "Priblíži vybraný bod v 3D okne");
	act->addWidget(bSel, 1), act->addWidget(bMan, 1), act->addWidget(bZoom, 1);
	selBox->addLayout(act);
	rl->addWidget(m_selected);
	connect(bAll, &QPushButton::clicked, this, [this]() { runSelected(true); });
	connect(bSel, &QPushButton::clicked, this, [this]() { runSelected(false); });
	connect(bMan, &QPushButton::clicked, this, &GcpTool::manualCentre);
	connect(bZoom, &QPushButton::clicked, this, [this]() { zoomTo(m_table->currentRow()); });

	m_summary = new QLabel;
	m_summary->setWordWrap(true);
	m_summary->setTextFormat(Qt::RichText);
	rl->addWidget(m_summary);
	v->addWidget(m_results);

	// ---- export
	v->addWidget(win::line());
	auto* end = new QHBoxLayout;
	end->setSpacing(4);
	auto* bPdf = button("Protokol PDF…");
	auto* bCsv = button("CSV…");
	auto* bDxf = button("DXF…");
	m_needPoints = {bPdf, bCsv, bDxf, bAll, bDel};
	end->addWidget(bPdf), end->addWidget(bCsv), end->addWidget(bDxf), end->addStretch();
	v->addLayout(end);
	connect(bCsv, &QPushButton::clicked, this, &GcpTool::exportCsv);
	connect(bDxf, &QPushButton::clicked, this, &GcpTool::exportDxf);
	connect(bPdf, &QPushButton::clicked, this, &GcpTool::exportPdf);

	m_scroll = win::wrap(this, m_content);

	connect(m_onlyInCloud, &QCheckBox::toggled, this, [this](bool) {
		refreshTable();
		updateMarkers();
	});
	for (QDoubleSpinBox* s : {m_tolXY, m_tolZ})
		connect(s, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { refreshTable(); });

	// Esc in the main window ends the pending click, not the tool
	addOverriddenShortcut(Qt::Key_Escape);
	connect(this, &ccOverlayDialog::shortcutTriggered, this, [this](int key) {
		if (key == Qt::Key_Escape && m_pickMode)
		{
			m_pickMode = 0;
			guide();
		}
	});

	m_clicker = new slamkit::ClickDetector(this);
	m_clicker->onClick = [this](int x, int y) { onClick(x, y); };
	loadSettings();
	m_wide->setChecked(QSettings().value("qSlamCheck/wide", false).toBool());
	applyWidth();
	refreshTable();
	showImage(-1);
}

void GcpTool::applyWidth()
{
	const bool wide = m_wide->isChecked();
	QSettings().setValue("qSlamCheck/wide", wide);
	for (int c : {1, 2, 8, 9, 10})
		m_table->setColumnHidden(c, !wide);
	m_content->setMinimumWidth(wide ? 760 : win::kWidth);
	fitPanel();
	if (m_app)
		m_app->updateOverlayDialogsPlacement(); // the window grows to the left
}

void GcpTool::fitPanel()
{
	win::fit(this, m_scroll, m_content, m_associatedWin ? m_associatedWin->qtHeight() : 0);
}

void GcpTool::info(const QString& html)
{
	m_status->setHtml(html);
	fitPanel();
	// widgets shown for the first time get their final size only once they are on the screen
	QTimer::singleShot(0, this, [this]() { fitPanel(); });
}

void GcpTool::guide()
{
	bool open = false, any = false;
	for (const Gcp& g : m_gcps)
		if (shown(g))
			any = true, open |= g.state == 0 && g.cover != 0;
	QString t;
	if (m_gcps.empty())
		t = QString::fromUtf8("<b>Načítaj body</b> z terénu (TXT, CSV), alebo <b>pridaj klikom</b> bod na terči.");
	else if (!any)
		t = QString::fromUtf8("<font color='#c03030'>Žiadny z načítaných bodov nie je v rozsahu mračna.</font> Skontroluj poradie súradníc a mračno.");
	else if (open)
		t = QString::fromUtf8("Stlač <b>Vyhľadať všetky</b>. Stredy terčov sa nájdu podľa intenzity.");
	else
		t = QString::fromUtf8("Hotovo. Klik na riadok ukáže bod, dvojklik ho priblíži. Zlý stred oprav cez <b>Kliknúť stred</b>.");
	if (m_noIntensity)
		t += QString::fromUtf8("<br><font color='#c03030'>Mračno nemá intenzitu</font>, dajú sa použiť len ručné body a výšky.");
	info(t);
}

void GcpTool::openSettings()
{
	saveSettings();
	const int profile = m_profile->currentIndex();
	if (m_settings->run())
	{
		saveSettings();
		if (m_profile->currentIndex() != profile)
			slamkit::setJobProfile(cloudsOpen() ? m_clouds.front() : nullptr, m_profile->currentIndex());
	}
	else
	{
		loadSettings();
		m_profile->setCurrentIndex(profile);
	}
	refreshTable();
}

void GcpTool::stop(bool accepted)
{
	saveSettings();
	m_pickMode = 0;
	m_clicker->attach(nullptr);
	if (m_associatedWin)
	{
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
	}
	ccOverlayDialog::stop(accepted);
}

GcpTool::~GcpTool()
{
	if (m_clicker)
		m_clicker->attach(nullptr);
}

void GcpTool::loadSettings(bool defaults)
{
	QSettings s;
	// the defaults: a group nothing is ever written to
	s.beginGroup(defaults ? "qSlamCheckDefaults" : "qSlamCheck");
	m_target->setCurrentIndex(s.value("target", 0).toInt());
	m_dims->setCurrentIndex(s.value("dims", 2).toInt());
	m_search->setValue(s.value("search", 0.4).toDouble());
	m_square->setValue(s.value("square", 0.0).toDouble());
	m_mark->setValue(s.value("mark", 0.06).toDouble());
	m_tolXY->setValue(s.value("tolXY", 0.03).toDouble());
	m_tolZ->setValue(s.value("tolZ", 0.03).toDouble());
	m_onlyInCloud->setChecked(s.value("onlyInCloud", true).toBool());
}

void GcpTool::saveSettings() const
{
	QSettings s;
	s.beginGroup("qSlamCheck");
	s.setValue("target", m_target->currentIndex());
	s.setValue("dims", m_dims->currentIndex());
	s.setValue("search", m_search->value());
	s.setValue("square", m_square->value());
	s.setValue("mark", m_mark->value());
	s.setValue("tolXY", m_tolXY->value());
	s.setValue("tolZ", m_tolZ->value());
	s.setValue("onlyInCloud", m_onlyInCloud->isChecked());
}

gcp::Params GcpTool::params() const
{
	gcp::Params p;
	p.searchRadius = m_search->value();
	p.checkerSquare = m_square->value();
	p.markSize = m_mark->value();
	return p;
}

ccGLWindowInterface* GcpTool::window() const
{
	return m_associatedWin ? m_associatedWin : m_app ? m_app->getActiveGLWindow() : nullptr;
}

bool GcpTool::setClouds(const std::vector<ccPointCloud*>& clouds)
{
	m_clouds.clear();
	m_cloudIds.clear();
	for (ccPointCloud* pc : clouds)
		if (pc && pc->size() > 0)
			m_clouds.push_back(pc), m_cloudIds.push_back(pc->getUniqueID());
	m_index.clear();
	if (m_clouds.empty())
		return false;
	m_profile->setCurrentIndex(slamkit::jobProfile(m_clouds.front()));
	QString names;
	for (ccPointCloud* pc : m_clouds)
		names += (names.isEmpty() ? "" : ", ") + pc->getName();
	updateCoverage();
	const bool hasI = cccompat::sfByName(m_clouds.front(), "Intensity") != nullptr;
	m_noIntensity = !hasI;
	m_cloudInfo->setText((m_clouds.size() > 1 ? QString::fromUtf8("Mračná: ") : QString::fromUtf8("Mračno: ")) + names);
	refreshTable();
	guide();
	if (ccGLWindowInterface* w = window())
	{
		m_clicker->attach(w);
		w->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA | slamkit::ClickDetector::interactionFlags());
		w->setPickingMode(ccGLWindowInterface::NO_PICKING);
	}
	return true;
}

bool GcpTool::cloudsOpen()
{
	ccHObject* root = m_app->dbRootObject();
	bool all = !m_clouds.empty();
	for (unsigned id : m_cloudIds)
		all = all && root && root->find(id);
	if (all)
		return true;
	m_clouds.clear(), m_cloudIds.clear(), m_index.clear();
	m_pickMode = 0;
	info(QString::fromUtf8("<font color='#c03030'>Mračno už nie je otvorené.</font> Vyber iné a spusti nástroj znova."));
	return false;
}

// ------------------------------------------------------------------------------------------- coverage

void GcpTool::updateCoverage()
{
	const double r = std::max(0.5, m_search->value());
	for (Gcp& g : m_gcps)
	{
		if (!g.hasRef)
		{
			g.cover = 1;
			continue;
		}
		g.cover = 0;
		for (ccPointCloud* pc : m_clouds)
		{
			const CCVector3d L = pc->toLocal3d(g.ref);
			CCVector3 mn, mx;
			pc->getBoundingBox(mn, mx);
			if (L.x < mn.x - r || L.x > mx.x + r || L.y < mn.y - r || L.y > mx.y + r)
				continue;
			auto& ix = m_index[pc];
			if (!ix)
				ix = std::make_unique<slamkit::RunIndex>(reinterpret_cast<const float*>(pc->getPoint(0)), pc->size(), 6.0);
			size_t n = 0;
			ix->forEachIn(L.x - r, L.y - r, L.x + r, L.y + r, [&n](size_t) { ++n; });
			if (n >= 20)
			{
				g.cover = 1;
				break;
			}
		}
	}
}

bool GcpTool::shown(const Gcp& g) const
{
	return !m_onlyInCloud || !m_onlyInCloud->isChecked() || g.cover != 0;
}

QString GcpTool::stateText(const Gcp& g) const
{
	return g.state == 0 && g.cover == 0 ? QString::fromUtf8("mimo mračna") : stateName(g.state);
}

// ------------------------------------------------------------------------------------------- input

void GcpTool::loadFile()
{
	QSettings s;
	const QString path = QFileDialog::getOpenFileName(this, QString::fromUtf8("Body GCP z terénu"), s.value("qSlamCheck/dir").toString(),
	                                                  QString::fromUtf8("Text (*.txt *.csv *.xyz *.dat);;Všetko (*)"));
	if (path.isEmpty() || !cloudsOpen())
		return;
	s.setValue("qSlamCheck/dir", QFileInfo(path).absolutePath());
	double box[4] = {1e300, 1e300, -1e300, -1e300};
	for (ccPointCloud* pc : m_clouds)
	{
		CCVector3 mn, mx;
		pc->getBoundingBox(mn, mx);
		const CCVector3d a = pc->toGlobal3d(mn), b = pc->toGlobal3d(mx);
		box[0] = std::min(box[0], a.x), box[1] = std::min(box[1], a.y), box[2] = std::max(box[2], b.x), box[3] = std::max(box[3], b.y);
	}
	std::vector<gcpio::Row> rows;
	gcpio::Mapping map;
	if (!gcpio::importDialog(this, path, box, rows, map))
		return;
	m_map = map;
	m_hasMap = true;
	for (const gcpio::Row& r : rows)
	{
		Gcp g;
		g.name = r.name, g.hasRef = true, g.c1 = r.c1, g.c2 = r.c2, g.z = r.z, g.hasZ = r.hasZ;
		double x, y;
		map.toCloud(r.c1, r.c2, x, y);
		g.ref = CCVector3d(x, y, r.hasZ ? r.z : 0.0);
		g.target = m_target->currentIndex();
		g.dims = r.hasZ ? m_dims->currentIndex() + 1 : 2;
		m_gcps.push_back(g);
	}
	m_table->setHorizontalHeaderItem(4, new QTableWidgetItem("d" + map.name1));
	m_table->setHorizontalHeaderItem(5, new QTableWidgetItem("d" + map.name2));
	updateCoverage();
	int inside = 0;
	for (const Gcp& g : m_gcps)
		inside += g.hasRef && g.cover != 0;
	m_app->dispToConsole(QString(kTag) + QString::fromUtf8("Načítaných %1 bodov z %2, v rozsahu mračna %3").arg(rows.size()).arg(QFileInfo(path).fileName()).arg(inside));
	refreshTable();
	updateMarkers();
	guide();
}

void GcpTool::addByClick()
{
	m_pickMode = 1;
	info(QString::fromUtf8("Klikni do 3D okna približne na terč (bez súradníc z terénu – nájde sa len jeho stred). Esc = zrušiť."));
}

void GcpTool::manualCentre()
{
	if (m_table->currentRow() < 0)
		return;
	m_pickMode = 2;
	info(QString::fromUtf8("Klikni do 3D okna na stred bodu <b>%1</b>. Esc = zrušiť.").arg(m_gcps[size_t(m_table->currentRow())].name));
}

void GcpTool::removeSelected()
{
	std::vector<int> rows;
	for (const QModelIndex& i : m_table->selectionModel()->selectedRows())
		rows.push_back(i.row());
	std::sort(rows.rbegin(), rows.rend());
	for (int r : rows)
		if (r >= 0 && r < int(m_gcps.size()))
			m_gcps.erase(m_gcps.begin() + r);
	refreshTable();
	updateMarkers();
	showImage(m_table->currentRow());
	guide();
}

void GcpTool::onClick(int x, int y)
{
	if (!m_pickMode || slamclip::pendingPick() || !cloudsOpen()) // or the click belongs to the toolbar "Orez výšky"
		return;
	CCVector3d L;
	if (!slamkit::depthPick(window(), x, y, L))
	{
		info(QString::fromUtf8("Pod kliknutím nie je žiadny bod."));
		return;
	}
	const CCVector3d G = m_clouds.front()->toGlobal3d(L);
	if (m_pickMode == 1)
	{
		Gcp g;
		g.name = QString("K%1").arg(m_gcps.size() + 1);
		g.ref = G;
		g.target = m_target->currentIndex() == gcp::TARGET_MANUAL ? gcp::TARGET_CHECKER : m_target->currentIndex();
		g.dims = 3;
		m_gcps.push_back(g);
		refreshTable();
		m_table->selectRow(int(m_gcps.size()) - 1);
		runSelected(false);
	}
	else if (m_pickMode == 2)
	{
		const int r = m_table->currentRow();
		if (r >= 0 && r < int(m_gcps.size()))
		{
			Gcp& g = m_gcps[size_t(r)];
			g.manual = G, g.manualSet = true, g.target = gcp::TARGET_MANUAL;
			runSelected(false);
		}
	}
	m_pickMode = 0;
	guide();
}

// ------------------------------------------------------------------------------------------- search

void GcpTool::runSelected(bool all)
{
	std::vector<int> rows;
	if (all)
	{
		for (int r = 0; r < int(m_gcps.size()); ++r)
			if (shown(m_gcps[size_t(r)]) && m_gcps[size_t(r)].cover != 0)
				rows.push_back(r);
	}
	else
		for (const QModelIndex& i : m_table->selectionModel()->selectedRows())
			rows.push_back(i.row());
	if (rows.empty() || !cloudsOpen())
		return;
	const gcp::Params P = params();
	const double box = P.searchRadius + 0.35;
	// what the worker needs, per cloud
	struct Src
	{
		ccPointCloud* pc;
		slamkit::RunIndex* idx;
		CCCoreLib::ScalarField* I;
		CCCoreLib::ScalarField* T;
	};
	std::vector<Src> src;
	for (ccPointCloud* pc : m_clouds)
	{
		auto& ix = m_index[pc];
		if (!ix)
			ix = std::make_unique<slamkit::RunIndex>(reinterpret_cast<const float*>(pc->getPoint(0)), pc->size(), 6.0);
		const QString tf = slamkit::guessTimeField(pc);
		src.push_back({pc, ix.get(), cccompat::sfByName(pc, "Intensity"), tf.isEmpty() ? nullptr : cccompat::sfByName(pc, tf.toStdString())});
	}
	QString error;
	const bool ok = slamkit::runWithProgress(
	    this, QString::fromUtf8("Hľadanie %1 bodov").arg(rows.size()),
	    [&](const slamkit::Progress& progress) {
		    for (size_t k = 0; k < rows.size(); ++k)
		    {
			    if (!progress("GCP", double(k) / double(rows.size())))
				    throw slamkit::Cancelled{};
			    Gcp& g = m_gcps[size_t(rows[k])];
			    const CCVector3d C = g.target == gcp::TARGET_MANUAL && g.manualSet ? g.manual : g.ref;
			    Extract e;
			    e.hasI = e.hasT = true;
			    for (const Src& s : src)
			    {
				    s.idx->build();
				    const CCVector3d L = s.pc->toLocal3d(C);
				    s.idx->forEachIn(L.x - box, L.y - box, L.x + box, L.y + box, [&](size_t i) {
					    const CCVector3* p = s.pc->getPoint(unsigned(i));
					    const double dz = p->z - L.z;
					    if (g.hasRef && g.hasZ && std::fabs(dz) > 1.5)
						    return; // another storey
					    e.xyz.insert(e.xyz.end(), {p->x - L.x, p->y - L.y, dz});
					    e.I.push_back(s.I ? float(s.I->getValue(unsigned(i))) : 0.f);
					    e.t.push_back(s.T ? double(s.T->getValue(unsigned(i))) : 0.0);
				    });
				    e.hasI &= s.I != nullptr, e.hasT &= s.T != nullptr;
			    }
			    gcp::Points pts;
			    pts.xyz = e.xyz.data(), pts.n = e.I.size();
			    pts.intensity = e.hasI ? e.I.data() : nullptr;
			    pts.time = e.hasT ? e.t.data() : nullptr;
			    double seed[3] = {0, 0, 0};
			    if (!(g.hasRef && g.hasZ) && pts.n)
			    {
				    // no height given: the surface at the point
				    double z = 0, rms = 0;
				    int cnt = 0;
				    if (gcp::surfaceHeight(pts, 0, 0, 0.15, z, rms, cnt))
					    seed[2] = z;
			    }
			    g.det = gcp::detect(pts, gcp::Target(g.target), seed, P);
			    if (g.target == gcp::TARGET_MANUAL)
			    {
				    // the clicked point itself is the centre (on the surface where it was clicked)
				    g.det.ok = g.manualSet;
				    g.det.c[0] = g.det.c[1] = g.det.c[2] = 0;
				    g.det.message = g.manualSet ? std::string() : std::string("klikni stred ručne");
			    }
			    g.found = CCVector3d(C.x + g.det.c[0], C.y + g.det.c[1], C.z + g.det.c[2]);
			    if (g.target == gcp::TARGET_SURFACE)
				    g.found = CCVector3d(g.ref.x, g.ref.y, C.z + g.det.c[2]);
			    g.state = g.det.ok ? (g.target == gcp::TARGET_MANUAL ? 2 : 1) : (g.det.score > 0 && g.target == gcp::TARGET_CHECKER ? 4 : 3);
		    }
	    },
	    error, QString::fromUtf8("SLAM kontrola"));
	if (!ok && !error.isEmpty())
		m_app->dispToConsole(QString(kTag) + error, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
	refreshTable();
	updateMarkers();
	if (all)
	{
		// the first point out of the tolerance (or not found) is the one to look at
		int first = -1;
		for (int r : rows)
			if (first < 0 && (fails(m_gcps[size_t(r)]) || m_gcps[size_t(r)].state >= 3))
				first = r;
		if (first >= 0)
			m_table->selectRow(first);
	}
	if (m_table->currentRow() >= 0)
		showImage(m_table->currentRow());
	guide();
}

// ------------------------------------------------------------------------------------------- results

bool GcpTool::residuals(const Gcp& g, double& d1, double& d2, double& dz) const
{
	if (!g.hasRef || !(g.state == 1 || g.state == 2 || g.state == 4))
		return false;
	const double dx = g.found.x - g.ref.x, dy = g.found.y - g.ref.y;
	if (m_hasMap)
		m_map.fromCloud(dx, dy, d1, d2);
	else
		d1 = dx, d2 = dy;
	dz = g.hasZ ? g.found.z - g.ref.z : 0.0;
	return true;
}

bool GcpTool::fails(const Gcp& g) const
{
	double d1, d2, dz;
	if (!residuals(g, d1, d2, dz))
		return false;
	const bool xy = (g.dims & 2) && std::hypot(d1, d2) > m_tolXY->value();
	const bool z = (g.dims & 1) && g.hasZ && std::fabs(dz) > m_tolZ->value();
	return xy || z;
}

void GcpTool::refreshTable()
{
	m_table->setRowCount(int(m_gcps.size()));
	for (int r = 0; r < int(m_gcps.size()); ++r)
	{
		refreshRow(r);
		m_table->setRowHidden(r, !shown(m_gcps[size_t(r)]));
	}
	refreshSummary();
}

void GcpTool::refreshRow(int r)
{
	Gcp& g = m_gcps[size_t(r)];
	auto set = [&](int c, const QString& t, const QColor& bg = QColor()) {
		auto* it = new QTableWidgetItem(t);
		if (c >= 4)
			it->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
		if (bg.isValid())
			it->setBackground(bg), it->setForeground(QColor(25, 25, 25)); // readable in the dark style too
		m_table->setItem(r, c, it);
	};
	set(0, g.name);
	auto* tc = new QComboBox;
	tc->addItems(targetNames());
	tc->setCurrentIndex(g.target);
	connect(tc, QOverload<int>::of(&QComboBox::activated), this, [this, r](int k) {
		if (r < int(m_gcps.size()))
			m_gcps[size_t(r)].target = k, m_gcps[size_t(r)].state = 0, refreshRow(r), refreshSummary();
	});
	m_table->setCellWidget(r, 1, tc);
	auto* dc = new QComboBox;
	dc->addItems(dimNames());
	dc->setCurrentIndex(std::max(0, std::min(2, g.dims - 1)));
	dc->setToolTip(QString::fromUtf8("1D = len výška, 2D = len poloha, 3D = poloha aj výška"));
	connect(dc, QOverload<int>::of(&QComboBox::activated), this, [this, r](int k) {
		if (r < int(m_gcps.size()))
			m_gcps[size_t(r)].dims = k + 1, refreshRow(r), refreshSummary();
	});
	m_table->setCellWidget(r, 2, dc);
	const bool bad = fails(g);
	const QColor col = g.state == 0 && g.cover == 0 ? QColor(215, 215, 215) : g.state == 3 ? QColor(255, 220, 160) : (g.state == 4 ? QColor(255, 240, 150) : (g.state ? (bad ? QColor(255, 170, 170) : QColor(190, 240, 190)) : QColor()));
	set(3, stateText(g) + (bad ? QString::fromUtf8(" ✗") : QString()), col);
	double d1, d2, dz;
	if (residuals(g, d1, d2, dz))
	{
		const bool xy = g.dims & 2, z = (g.dims & 1) && g.hasZ;
		auto mm = [](double v) { return QString::number(v * 1000, 'f', 1); };
		set(4, xy ? mm(d1) : QString());
		set(5, xy ? mm(d2) : QString());
		set(6, z ? mm(dz) : QString());
		set(7, xy ? mm(std::hypot(d1, d2)) : QString());
		set(8, xy && z ? mm(std::sqrt(d1 * d1 + d2 * d2 + dz * dz)) : QString());
	}
	else
		for (int c = 4; c <= 8; ++c)
			set(c, QString());
	set(9, g.state ? QString::number(g.det.sigma * 1000, 'f', 1) : QString());
	set(10, g.state && g.target <= gcp::TARGET_MARK ? QString::number(g.det.score, 'f', 2) : QString());
}

void GcpTool::refreshSummary()
{
	m_summary->setText(m_gcps.empty() ? QString() : summaryHtml());
	m_results->setVisible(!m_gcps.empty());
	for (QPushButton* b : m_needPoints)
		b->setEnabled(!m_gcps.empty());
	// the columns: CloudCompare's dark and light styles pad the header, ResizeToContents cut its texts
	const QFontMetrics fm(m_table->font());
	for (int c = 0; c < m_table->columnCount(); ++c)
	{
		int w = fm.horizontalAdvance(m_table->horizontalHeaderItem(c)->text()) + 28;
		for (int r = 0; r < m_table->rowCount(); ++r)
			if (const QWidget* cell = m_table->cellWidget(r, c))
				w = std::max(w, cell->sizeHint().width());
			else if (const QTableWidgetItem* it = m_table->item(r, c))
				w = std::max(w, fm.horizontalAdvance(it->text()) + 14);
		m_table->setColumnWidth(c, w);
	}
	// as high as the points need, long lists scroll
	int h = m_table->horizontalHeader()->sizeHint().height() + 2 * m_table->frameWidth() + 2;
	for (int r = 0; r < m_table->rowCount(); ++r)
		if (!m_table->isRowHidden(r))
			h += m_table->rowHeight(r);
	if (m_table->horizontalScrollBar()->maximum() > 0)
		h += m_table->horizontalScrollBar()->sizeHint().height();
	m_table->setFixedHeight(std::max(90, std::min(h, 250)));
	fitPanel();
}

QString GcpTool::summaryHtml() const
{
	std::vector<double> h1, h2, hz;
	int found = 0, notFound = 0, bad = 0, total = 0, allRef = 0, inside = 0;
	for (const Gcp& g : m_gcps)
		if (g.hasRef)
			++allRef, inside += g.cover != 0;
	for (const Gcp& g : m_gcps)
	{
		if (!g.hasRef || !shown(g))
			continue;
		++total;
		double d1, d2, dz;
		if (!residuals(g, d1, d2, dz))
		{
			notFound += g.state == 3;
			continue;
		}
		++found;
		bad += fails(g);
		if (g.dims & 2)
			h1.push_back(d1), h2.push_back(d2);
		if ((g.dims & 1) && g.hasZ)
			hz.push_back(dz);
	}
	if (!total)
		return QString::fromUtf8("Bez bodov z terénu – nájdené stredy sa dajú exportovať (CSV / DXF).");
	auto stat = [](const std::vector<double>& v, double& mean, double& rms, double& mx) {
		mean = rms = mx = 0;
		for (double x : v)
			mean += x, rms += x * x, mx = std::max(mx, std::fabs(x));
		if (!v.empty())
			mean /= double(v.size()), rms = std::sqrt(rms / double(v.size()));
	};
	double m1, r1, x1, m2, r2, x2, mz, rz, xz;
	stat(h1, m1, r1, x1), stat(h2, m2, r2, x2), stat(hz, mz, rz, xz);
	std::vector<double> hp;
	for (size_t k = 0; k < h1.size(); ++k)
		hp.push_back(std::hypot(h1[k], h2[k]));
	double mp, rp, xp;
	stat(hp, mp, rp, xp);
	const QString n1 = m_hasMap ? m_map.name1 : "x", n2 = m_hasMap ? m_map.name2 : "y";
	auto mm = [](double v) { return QString::number(v * 1000, 'f', 1); };
	QString s;
	if (inside < allRef)
		s += QString::fromUtf8("Z <b>%1</b> bodov zo súboru je <b>%2</b> v rozsahu mračna%3.<br>")
		         .arg(allRef)
		         .arg(inside)
		         .arg(m_onlyInCloud->isChecked() ? QString::fromUtf8(" (ostatné sa nekontrolujú)") : QString::fromUtf8(" (zobrazené sú všetky)"));
	s += QString::fromUtf8("<b>%1</b> bodov, nájdených %2, nenájdených %3, <b>nad toleranciou %4</b><br>").arg(total).arg(found).arg(notFound).arg(bad);
	if (!h1.empty())
		s += QString::fromUtf8("Poloha (%1 b.): posun d%2 %3 / d%4 %5 mm, RMS d%2 %6 / d%4 %7 mm, RMS polohy %8 mm, max %9 mm<br>")
		         .arg(h1.size())
		         .arg(n1, mm(m1), n2, mm(m2), mm(r1), mm(r2), mm(rp), mm(xp));
	if (!hz.empty())
		s += QString::fromUtf8("Výška (%1 b.): posun %2 mm, RMS %3 mm, max %4 mm").arg(hz.size()).arg(mm(mz), mm(rz), mm(xz));
	return s;
}

void GcpTool::showImage(int r)
{
	if (r < 0 || r >= int(m_gcps.size()))
	{
		m_image->clear(), m_detail->clear();
		m_selected->setVisible(false);
		fitPanel();
		return;
	}
	m_selected->setVisible(true);
	const Gcp& g = m_gcps[size_t(r)];
	m_selTarget->setCurrentIndex(g.target);
	m_selDims->setCurrentIndex(std::max(0, std::min(2, g.dims - 1)));
	const gcp::Detection& d = g.det;
	QString t = QString("<b>%1</b> – %2").arg(g.name, stateText(g));
	if (!d.message.empty())
		t += "<br>" + QString::fromStdString(d.message);
	if (g.state)
	{
		t += QString::fromUtf8("<br>bodov %1, prechodov %2, rovina RMS %3 mm").arg(d.points).arg(d.passes).arg(d.planeRms * 1000, 0, 'f', 1);
		if (g.target == gcp::TARGET_CHECKER && d.size > 0)
			t += QString::fromUtf8("<br>pole %1 mm, natočenie %2°").arg(d.size * 1000, 0, 'f', 0).arg(d.angle, 0, 'f', 0);
	}
	m_detail->setText(t);
	fitPanel();
	if (d.imgN <= 0 || d.img.empty())
	{
		m_image->setText(QString::fromUtf8("<span style='color:#aaa'>bez obrazu</span>"));
		return;
	}
	std::vector<float> s(d.img.begin(), d.img.end());
	std::sort(s.begin(), s.end());
	const float lo = s[size_t(0.02 * double(s.size() - 1))], hi = s[size_t(0.98 * double(s.size() - 1))];
	const int N = d.imgN;
	QImage img(N, N, QImage::Format_RGB888);
	for (int j = 0; j < N; ++j)
	{
		uchar* line = img.scanLine(N - 1 - j); // v up
		for (int i = 0; i < N; ++i)
		{
			const float v = (d.img[size_t(j) * N + i] - lo) / std::max(1e-6f, hi - lo);
			const uchar c = uchar(std::max(0.f, std::min(1.f, v)) * 255);
			line[3 * i] = line[3 * i + 1] = line[3 * i + 2] = c;
		}
	}
	QPixmap pm = QPixmap::fromImage(img.scaled(240, 240, Qt::KeepAspectRatio, Qt::SmoothTransformation));
	QPainter p(&pm);
	const double k = 240.0 / N;
	auto cross = [&](double i, double j, const QColor& c) {
		const double x = (i + 0.5) * k, y = (N - 0.5 - j) * k;
		p.setPen(QPen(c, 2));
		p.drawLine(QPointF(x - 8, y), QPointF(x + 8, y));
		p.drawLine(QPointF(x, y - 8), QPointF(x, y + 8));
	};
	cross(N / 2.0 - 0.5, N / 2.0 - 0.5, QColor(255, 60, 60));
	if (g.state == 1 || g.state == 4)
		cross(d.imgCentre[0], d.imgCentre[1], QColor(60, 255, 120));
	p.end();
	m_image->setPixmap(pm);
}

void GcpTool::zoomTo(int r)
{
	ccGLWindowInterface* w = window();
	if (!w || r < 0 || r >= int(m_gcps.size()) || !cloudsOpen())
		return;
	const Gcp& g = m_gcps[size_t(r)];
	const CCVector3d L = m_clouds.front()->toLocal3d(g.state ? g.found : g.ref);
	w->setPivotPoint(L, true, false);
	w->setCameraFocalToFitWidth(1.5);
	CCVector3d cam = w->getViewportParameters().getCameraCenter();
	cam.x = L.x, cam.y = L.y;
	w->setCameraPos(cam);
	w->redraw();
}

void GcpTool::updateMarkers()
{
	if (!m_app || !cloudsOpen())
		return;
	ccPointCloud* ref = m_clouds.front();
	// the markers of the previous run (if still in the DB - the user may have deleted them)
	if (m_groupID)
		if (ccHObject* old = m_app->dbRootObject() ? m_app->dbRootObject()->find(m_groupID) : nullptr)
			m_app->removeFromDB(old);
	m_groupID = 0;
	if (m_gcps.empty())
		return;
	m_group = new ccHObject(QString::fromUtf8("GCP kontrola"));
	auto* meas = new ccPointCloud(QString::fromUtf8("GCP – terén"));
	auto* fnd = new ccPointCloud(QString::fromUtf8("GCP – nájdené v mračne"));
	for (ccPointCloud* c : {meas, fnd})
	{
		c->setGlobalShift(ref->getGlobalShift());
		c->setGlobalScale(ref->getGlobalScale());
		c->reserve(unsigned(m_gcps.size()));
		c->setPointSize(9);
	}
	meas->reserveTheRGBTable(), fnd->reserveTheRGBTable();
	for (const Gcp& g : m_gcps)
	{
		if (!shown(g))
			continue;
		if (g.hasRef)
		{
			meas->addPoint(ref->toLocal3pc<double>(g.ref));
			meas->addColor(ccColor::Rgb(255, 60, 60));
		}
		if (g.state == 1 || g.state == 2 || g.state == 4)
		{
			fnd->addPoint(ref->toLocal3pc<double>(g.found));
			fnd->addColor(fails(g) ? ccColor::Rgb(255, 160, 0) : ccColor::Rgb(60, 220, 90));
			if (g.hasRef)
			{
				// error vector (true size)
				auto* vc = new ccPointCloud("v");
				vc->setGlobalShift(ref->getGlobalShift());
				vc->addPoint(ref->toLocal3pc<double>(g.ref));
				vc->addPoint(ref->toLocal3pc<double>(g.found));
				auto* pl = new ccPolyline(vc);
				pl->addPointIndex(0, 2);
				pl->setName(g.name);
				pl->setColor(ccColor::Rgb(255, 255, 0));
				pl->showColors(true);
				pl->setWidth(2);
				pl->addChild(vc);
				vc->setEnabled(false);
				m_group->addChild(pl);
			}
		}
	}
	for (ccPointCloud* c : {meas, fnd})
	{
		c->showColors(true);
		if (c->size())
			m_group->addChild(c);
		else
			delete c;
	}
	slamkit::addToDBShown(m_app, m_group, nullptr, nullptr, false, true, false, true);
	m_groupID = m_group->getUniqueID();
	m_group = nullptr;
	m_app->refreshAll();
}

// ------------------------------------------------------------------------------------------- export

void GcpTool::exportCsv()
{
	QSettings s;
	const QString path = QFileDialog::getSaveFileName(this, "CSV", s.value("qSlamCheck/dir").toString() + "/gcp_kontrola.csv", "CSV (*.csv)");
	if (path.isEmpty())
		return;
	QFile f(path);
	if (!f.open(QIODevice::WriteOnly | QIODevice::Text))
		return;
	QTextStream ts(&f);
	const QString n1 = m_hasMap ? m_map.name1 : "x", n2 = m_hasMap ? m_map.name2 : "y";
	ts << QString::fromUtf8("bod;typ;kontrola;stav;%1_teren;%2_teren;Z_teren;%1_mracno;%2_mracno;Z_mracno;d%1_mm;d%2_mm;dZ_mm;dPoloha_mm;d3D_mm;sigma_mm;skore;bodov;nad_toleranciou\n").arg(n1, n2);
	auto num = [](double v, int dec) { return QString::number(v, 'f', dec); };
	for (const Gcp& g : m_gcps)
	{
		if (!shown(g))
			continue;
		double c1 = 0, c2 = 0, f1 = 0, f2 = 0;
		if (m_hasMap)
			m_map.fromCloud(g.ref.x, g.ref.y, c1, c2), m_map.fromCloud(g.found.x, g.found.y, f1, f2);
		else
			c1 = g.ref.x, c2 = g.ref.y, f1 = g.found.x, f2 = g.found.y;
		const bool has = g.state == 1 || g.state == 2 || g.state == 4;
		double d1 = 0, d2 = 0, dz = 0;
		const bool res = residuals(g, d1, d2, dz);
		QStringList c{g.name, targetNames()[g.target], dimNames()[std::max(0, std::min(2, g.dims - 1))], stateText(g)};
		c << (g.hasRef ? num(c1, 3) : QString()) << (g.hasRef ? num(c2, 3) : QString()) << (g.hasRef && g.hasZ ? num(g.ref.z, 3) : QString());
		c << (has ? num(f1, 3) : QString()) << (has ? num(f2, 3) : QString()) << (has ? num(g.found.z, 3) : QString());
		c << (res ? num(d1 * 1000, 1) : QString()) << (res ? num(d2 * 1000, 1) : QString()) << (res && g.hasZ ? num(dz * 1000, 1) : QString());
		c << (res ? num(std::hypot(d1, d2) * 1000, 1) : QString()) << (res && g.hasZ ? num(std::sqrt(d1 * d1 + d2 * d2 + dz * dz) * 1000, 1) : QString());
		c << (has ? num(g.det.sigma * 1000, 1) : QString()) << (has ? num(g.det.score, 2) : QString()) << QString::number(g.det.points)
		  << (fails(g) ? "ano" : "");
		ts << c.join(';') << "\n";
	}
	m_app->dispToConsole(QString(kTag) + "CSV: " + path);
}

void GcpTool::exportDxf()
{
	QSettings s;
	const QString path = QFileDialog::getSaveFileName(this, "DXF", s.value("qSlamCheck/dir").toString() + "/gcp_kontrola.dxf", "DXF (*.dxf)");
	if (path.isEmpty())
		return;
	QFile f(path);
	if (!f.open(QIODevice::WriteOnly | QIODevice::Text))
		return;
	QTextStream ts(&f);
	auto g2 = [&](int code, const QString& v) { ts << code << "\n" << v << "\n"; };
	auto num = [](double v) { return QString::number(v, 'f', 4); };
	g2(0, "SECTION"), g2(2, "ENTITIES");
	auto point = [&](const char* layer, const CCVector3d& P) {
		g2(0, "POINT"), g2(8, layer), g2(10, num(P.x)), g2(20, num(P.y)), g2(30, num(P.z));
	};
	auto text = [&](const char* layer, const CCVector3d& P, const QString& t) {
		g2(0, "TEXT"), g2(8, layer), g2(10, num(P.x + 0.05)), g2(20, num(P.y + 0.05)), g2(30, num(P.z)), g2(40, "0.10"), g2(1, t);
	};
	for (const Gcp& g : m_gcps)
	{
		if (!shown(g))
			continue;
		const bool has = g.state == 1 || g.state == 2 || g.state == 4;
		if (g.hasRef)
			point("GCP_TEREN", g.ref), text("GCP_CISLO", g.ref, g.name);
		if (has)
			point("GCP_MRACNO", g.found);
		if (has && g.hasRef)
		{
			g2(0, "LINE"), g2(8, "GCP_VEKTOR"), g2(10, num(g.ref.x)), g2(20, num(g.ref.y)), g2(30, num(g.ref.z)), g2(11, num(g.found.x)),
			    g2(21, num(g.found.y)), g2(31, num(g.found.z));
			double d1, d2, dz;
			if (residuals(g, d1, d2, dz))
				text("GCP_ODCHYLKA", g.ref + CCVector3d(0, -0.15, 0),
				     QString::fromUtf8("%1/%2/%3 mm").arg(d1 * 1000, 0, 'f', 0).arg(d2 * 1000, 0, 'f', 0).arg(dz * 1000, 0, 'f', 0));
		}
	}
	g2(0, "ENDSEC"), g2(0, "EOF");
	ts.flush();
	f.close();
	m_app->dispToConsole(QString(kTag) + "DXF: " + path);
	slamkit::dgnui::afterDxfExport(this, m_app, path);
}

void GcpTool::exportPdf()
{
	QSettings s;
	const QString path = QFileDialog::getSaveFileName(this, QString::fromUtf8("Protokol"), s.value("qSlamCheck/dir").toString() + "/gcp_protokol.pdf",
	                                                  "PDF (*.pdf)");
	if (path.isEmpty())
		return;
	const QString n1 = m_hasMap ? m_map.name1 : "x", n2 = m_hasMap ? m_map.name2 : "y";
	QString names;
	cloudsOpen(); // forgets clouds closed meanwhile
	for (ccPointCloud* pc : m_clouds)
		names += (names.isEmpty() ? "" : ", ") + pc->getName().toHtmlEscaped();
	QString h = "<html><body style='font-family:sans-serif;font-size:9pt'>";
	h += QString::fromUtf8("<h2>Kontrola SLAM mračna na vlícovacích bodoch</h2><p>Mračná: %1<br>Dátum: %2<br>Tolerancia: poloha %3 mm, výška %4 mm<br>"
	                       "Rozdiel = mračno − terén.</p>")
	         .arg(names, QDateTime::currentDateTime().toString("d. M. yyyy H:mm"))
	         .arg(m_tolXY->value() * 1000, 0, 'f', 0)
	         .arg(m_tolZ->value() * 1000, 0, 'f', 0);
	h += "<p>" + summaryHtml() + "</p>";
	h += "<table border='1' cellspacing='0' cellpadding='3'><tr style='background:#ddd'><th>Bod</th><th>Typ</th><th>Kontrola</th><th>Stav</th>";
	h += QString("<th>d%1 mm</th><th>d%2 mm</th><th>dZ mm</th><th>dPoloha mm</th><th>d3D mm</th><th>σ mm</th></tr>").arg(n1, n2);
	for (const Gcp& g : m_gcps)
	{
		if (!shown(g))
			continue;
		double d1, d2, dz;
		const bool res = residuals(g, d1, d2, dz);
		const bool xy = res && (g.dims & 2), z = res && (g.dims & 1) && g.hasZ;
		auto mm = [](double v) { return QString::number(v * 1000, 'f', 1); };
		const QString bg = fails(g) ? " style='background:#fbb'" : "";
		h += QString("<tr%1><td>%2</td><td>%3</td><td>%4</td><td>%5</td>").arg(bg, g.name.toHtmlEscaped(), targetNames()[g.target],
		                                                                   dimNames()[std::max(0, std::min(2, g.dims - 1))], stateText(g));
		h += QString("<td align=right>%1</td><td align=right>%2</td><td align=right>%3</td><td align=right>%4</td><td align=right>%5</td><td align=right>%6</td></tr>")
		         .arg(xy ? mm(d1) : QString(), xy ? mm(d2) : QString(), z ? mm(dz) : QString(), xy ? mm(std::hypot(d1, d2)) : QString(),
		              xy && z ? mm(std::sqrt(d1 * d1 + d2 * d2 + dz * dz)) : QString(), g.state ? mm(g.det.sigma) : QString());
	}
	h += "</table><p style='color:#666'>" + slamkit::buildInfo().toHtmlEscaped() + "</p></body></html>";
	QPdfWriter pdf(path);
	pdf.setPageSize(QPageSize(QPageSize::A4));
	pdf.setPageMargins(QMarginsF(15, 15, 15, 15), QPageLayout::Millimeter);
	pdf.setResolution(150);
	QTextDocument doc;
	doc.setHtml(h);
	doc.setPageSize(QSizeF(pdf.width(), pdf.height()));
	doc.print(&pdf);
	m_app->dispToConsole(QString(kTag) + QString::fromUtf8("Protokol: ") + path);
}
