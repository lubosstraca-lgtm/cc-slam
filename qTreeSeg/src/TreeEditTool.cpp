#include "TreeEditTool.h"
#include "ToolWindow.h"
#include "ScreenPick.h"
#include "SlamClip.h"

#include <QApplication>
#include "TreeSegCore.h"
#include "TreeSegUtils.h"
#include "TreeSegDialog.h"
#include "BuildInfo.h"
#include "JobProfile.h"

// CloudCompare
#include <CCConst.h>
#include <ManualSegmentationTools.h>
#include <ccBBox.h>
#include <ccGLWindowInterface.h>
#include <ccGLWindowSignalEmitter.h>
#include <ccGenericGLDisplay.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccScalarField.h>
#include <FileIOFilter.h>

// Qt
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QSettings>
#include <QStandardPaths>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QTextEdit>
#include <QMainWindow>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <cmath>
#include <set>
#include <thread>

namespace
{
QToolButton* modeButton(const QString& text, const QString& tip)
{
	return slamkit::win::toggle(text, tip);
}

QPushButton* button(const QString& text, const QString& tip)
{
	auto* b = new QPushButton(text);
	b->setToolTip(tip);
	b->setAutoDefault(false);
	return b;
}

ccColor::Rgba hsv(double h, double s, double v)
{
	h = std::fmod(h, 1.0) * 6.0;
	int i = int(h);
	double f = h - i, p = v * (1 - s), q = v * (1 - s * f), t = v * (1 - s * (1 - f));
	double r, g, b;
	switch (i % 6)
	{
	case 0: r = v; g = t; b = p; break;
	case 1: r = q; g = v; b = p; break;
	case 2: r = p; g = v; b = t; break;
	case 3: r = p; g = q; b = v; break;
	case 4: r = t; g = p; b = v; break;
	default: r = v; g = p; b = q; break;
	}
	return ccColor::Rgba(ColorCompType(r * 255), ColorCompType(g * 255), ColorCompType(b * 255), ccColor::MAX);
}
} // namespace

//! tree numbers drawn in the 3D view (2D overlay at the top of each tree)
class TreeLabelsDrawable : public ccHObject
{
public:
	struct Item
	{
		CCVector3 P;
		int id;
		int state; // 0 normal, 1 active, 2 flagged by QC, 3 reviewed
	};
	TreeLabelsDrawable() : ccHObject("TreeSeg numbers") {}
	std::vector<Item> items;
	bool enabledLabels = true;

protected:
	void drawMeOnly(CC_DRAW_CONTEXT& context) override
	{
		if (!enabledLabels || !MACRO_Draw2D(context) || !MACRO_Foreground(context) || !context.display || items.empty())
			return;
		ccGLCameraParameters cam;
		context.display->getGLCameraParameters(cam);
		QFont font = context.display->getTextDisplayFont();
		font.setBold(true);
		const ccColor::Rgba white(255, 255, 255, 255), yellow(255, 255, 0, 255), red(255, 80, 80, 255), green(90, 230, 90, 255);
		for (const Item& it : items)
		{
			CCVector3d Q;
			bool inside = false;
			cam.project(it.P, Q, &inside);
			if (!inside)
				continue;
			const ccColor::Rgba& c = it.state == 1 ? yellow : (it.state == 2 ? red : (it.state == 3 ? green : white));
			context.display->displayText(QString::number(it.id), int(Q.x), int(Q.y), ccGenericGLDisplay::ALIGN_HMIDDLE | ccGenericGLDisplay::ALIGN_VMIDDLE, 0.55f,
			                             &c, &font);
		}
	}
};

namespace win = slamkit::win;

TreeEditTool::TreeEditTool(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle("Editor stromov");

	m_info = new QLabel;
	QFont f = m_info->font();
	f.setBold(true);
	m_info->setFont(f);
	m_info->setWordWrap(true);
	m_qcInfo = new QLabel;
	m_qcInfo->setWordWrap(true);
	m_qcInfo->setTextFormat(Qt::RichText);
	m_btnNextQc = button("Ďalší podozrivý (Q)", "Prejsť na ďalší strom, ktorý kontrola kvality označila (zoradené podľa závažnosti)");
	auto* recalcQc = m_btnRecalc = button("Prepočítať zmenené stromy", "Po úpravách: u zmenených stromov znova nájde kmeň (body stien a plotov vyradí),\n"
	                                      "prepočíta výšku, DBH, os kmeňa a kontrolu kvality.");
	m_showNumbers = new QCheckBox("Čísla stromov");
	m_showNumbers->setChecked(true);
	m_showStem = new QCheckBox("Os kmeňa a DBH");
	m_showStem->setChecked(true);
	m_showStem->setToolTip("Os kmeňa (červená) a kruh DBH (modrý) aktívneho stromu tak, ako pôjdu do DXF");
	m_hLimit = new QCheckBox("Len výška");
	m_hLimit->setToolTip("Polygón zoberie len body v tomto rozsahu výšky nad terénom (napr. bez podrastu)");
	m_hFrom = new QDoubleSpinBox;
	m_hTo = new QDoubleSpinBox;
	for (QDoubleSpinBox* sp : {m_hFrom, m_hTo})
	{
		sp->setRange(-5.0, 200.0);
		sp->setDecimals(1);
		sp->setSingleStep(0.5);
		sp->setSuffix(" m");
		sp->setEnabled(false);
	}
	m_hFrom->setValue(2.0);
	m_hTo->setValue(100.0);
	connect(m_hLimit, &QCheckBox::toggled, m_hFrom, &QWidget::setEnabled);
	connect(m_hLimit, &QCheckBox::toggled, m_hTo, &QWidget::setEnabled);
	m_status = new win::InfoBox;

	auto* prev = button("◀", "Predchádzajúci strom (PageUp)");
	auto* next = button("▶", "Ďalší strom (PageDown)");
	auto* zoom = button("Priblížiť (F)", "Priblížiť na aktívny strom");
	prev->setMaximumWidth(36);
	next->setMaximumWidth(36);

	m_view = new QComboBox;
	m_view->addItems({"Všetko", "Len stromy", "Len aktívny strom", "Aktívny strom + susedia", "Aktívny strom + okolie"});
	m_view->setToolTip("Ktoré body sú zobrazené. Polygón mení len zobrazené body.\n"
	                   "Okolie: všetky body do zadanej vzdialenosti od aktívneho stromu (aj nepriradené a podrast, bez terénu) –\n"
	                   "napr. na doplnenie chýbajúcej časti koruny polygónom a tlačidlom Aktívny strom.");
	m_surround = new QDoubleSpinBox;
	m_surround->setRange(0.5, 50.0);
	m_surround->setDecimals(1);
	m_surround->setSingleStep(1.0);
	m_surround->setValue(5.0);
	m_surround->setSuffix(" m");
	m_surround->setToolTip("Šírka okolia okolo aktívneho stromu");
	m_surround->setVisible(false);

	m_btnPick = modeButton("Vybrať strom", "Klik na bod stromu = aktívny strom. Kamera sa dá otáčať. (Medzerník: prepnúť na polygón)");
	m_btnPoly = modeButton("Polygón", "Ľavý klik = bod polygónu, pravý klik = uzavrieť, Esc = zrušiť.\n"
	                                  "Kamera je počas kreslenia zamknutá – medzerník prepína polygón a otáčanie (ako Trim v CloudCompare).");
	m_btnMerge = modeButton("Pripojiť", "Klik na iný strom ho pripojí k aktívnemu stromu");
	auto* modes = new QButtonGroup(this);
	modes->setExclusive(true);
	modes->addButton(m_btnPick);
	modes->addButton(m_btnPoly);
	modes->addButton(m_btnMerge);

	m_btnInside = modeButton("Vnútri", "Akcia platí pre body vnútri polygónu (Tab prepína)");
	m_btnOutside = modeButton("Vonku", "Akcia platí pre body aktívneho stromu mimo polygónu (Tab prepína); susedné stromy sa nemenia.\n"
	                                    "Napr. obkresliť korunu a kmeň a Nezaradené odstráni zo stromu stenu alebo živý plot,\n"
	                                    "Nový strom oddelí zvyšok ako samostatný strom.");
	auto* sides = new QButtonGroup(this);
	sides->setExclusive(true);
	sides->addButton(m_btnInside);
	sides->addButton(m_btnOutside);
	m_btnInside->setChecked(true);
	m_btnToActive = button("Aktívny strom (1)", "Body priradiť aktívnemu stromu");
	m_btnToNew = button("Nový strom (2)", "Z bodov vytvoriť nový strom");
	m_btnToUncl = button("Nezaradené (3)", "Body nepatria žiadnemu stromu: TreeID 0, TreeClass 0 (stena, plot, kríky, …). Kláves 3 alebo Delete.");

	m_splitParts = new QSpinBox;
	m_splitParts->setRange(0, 20);
	m_splitParts->setSpecialValueText("auto");
	m_splitParts->setToolTip("Počet častí (auto = citlivejšia detekcia kmeňov)");
	auto* split = button("Rozdeliť strom", "Automaticky rozdeliť aktívny strom");
	auto* renum = button("Prečíslovať všetky stromy…", "Prečíslovať všetky stromy podľa polohy");
	auto* delTree = button("Zrušiť strom (Del)", "Aktívny strom prestane byť stromom: body budú nezaradené (TreeID 0, TreeClass 0), nie podrast. (Delete)\n"
	                                      "Napr. stĺp, budova alebo iný objekt, ktorý nie je strom ani podrast.");
	auto* stemBtn = button("Kmeň a koruna znova (R)", "Aktívny strom: s nastaviteľnými parametrami segmentácie znova nájde kmeň\n"
	                                                 "a body stromu rozdelí na kmeň a korunu (TreeClass). Body stromu ani TreeID sa nemenia,\n"
	                                                 "terén okolo sa použije len na výšku nad terénom. Ctrl+Z vráti.");
	m_btnReviewed = button("✓ Skontrolovaný (K)", "Označiť aktívny strom ako skontrolovaný – Ďalší podozrivý ho preskočí.\n"
	                                             "Uloží sa do mračna (metadata, formát BIN).");
	m_btnReviewed->setCheckable(true);
	m_btnUndo = button("Späť (Ctrl+Z)", "Vrátiť poslednú úpravu (Ctrl+Z)");
	auto* done = win::primary("Hotovo", "Ukončiť editor (úpravy zostanú v TreeID)");
	done->setAutoDefault(false);
	m_saveRef = new QCheckBox("Uložiť ako referenciu");
	m_saveRef->setChecked(QSettings().value("qTreeSegEditor/saveReference", true).toBool());
	auto* refDir = new QToolButton;
	refDir->setText("…");
	auto refTip = [this, refDir]() {
		const QString t = QString("Pri Hotovo (ak boli úpravy) sa celé mračno s opravenými TreeID / TreeClass uloží\n"
		                          "ako referenčné dáta (LAZ + JSON so skontrolovanými stromami) do priečinka:\n%1\n"
		                          "Z nich sa bude overovať presnosť segmentácie a učiť TreeSeg V2.\n"
		                          "Ďalšie uloženie toho istého mračna súbor prepíše.")
		                      .arg(QDir::toNativeSeparators(referenceDir()));
		m_saveRef->setToolTip(t);
		refDir->setToolTip("Priečinok referenčných dát:\n" + QDir::toNativeSeparators(referenceDir()));
	};
	refTip();
	connect(m_saveRef, &QCheckBox::toggled, this, [](bool on) { QSettings().setValue("qTreeSegEditor/saveReference", on); });
	connect(refDir, &QToolButton::clicked, this, [this, refTip]() {
		chooseReferenceDir();
		refTip();
	});

	// ---- the settings: what is set once
	m_settings = new win::SettingsDialog(QString::fromUtf8("Editor stromov"), this, [this]() {
		m_showNumbers->setChecked(true);
		m_showStem->setChecked(true);
		m_saveRef->setChecked(true);
	});
	{
		auto* f1 = m_settings->page(QString::fromUtf8("Zobrazenie a referencia"));
		f1->addRow(m_showNumbers);
		f1->addRow(m_showStem);
		auto* r = new QHBoxLayout;
		r->addWidget(m_saveRef);
		r->addWidget(refDir);
		r->addStretch();
		f1->addRow(r);
	}

	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(6);
	v->addWidget(win::head(QString::fromUtf8("Editor stromov"), [this]() { openSettings(); },
	                       QString::fromUtf8("Čísla stromov, os kmeňa a DBH v 3D okne, ukladanie referencie.")));

	// ---- the active tree, going through the trees
	v->addWidget(m_info);
	v->addWidget(m_qcInfo);
	v->addWidget(recalcQc);
	auto* nav = new QHBoxLayout;
	nav->setSpacing(4);
	nav->addWidget(prev);
	nav->addWidget(next);
	nav->addWidget(zoom, 1);
	nav->addWidget(m_btnReviewed, 1);
	v->addLayout(nav);
	v->addWidget(m_btnNextQc);
	auto* view = new QHBoxLayout;
	view->addWidget(new QLabel("Zobraziť:"));
	view->addWidget(m_view, 1);
	view->addWidget(m_surround);
	v->addLayout(view);

	// ---- way of working, what to do now
	auto* mode = new QHBoxLayout;
	mode->setSpacing(4);
	mode->addWidget(m_btnPick);
	mode->addWidget(m_btnPoly);
	mode->addWidget(m_btnMerge);
	v->addLayout(mode);
	v->addWidget(m_status);

	// ---- the polygon (only while drawing one)
	m_polyBox = new QWidget;
	{
		auto* pv = new QVBoxLayout(m_polyBox);
		pv->setContentsMargins(0, 0, 0, 0);
		pv->setSpacing(6);
		auto* side = new QHBoxLayout;
		side->setSpacing(4);
		side->addWidget(new QLabel("Body (Tab):"));
		side->addWidget(m_btnInside);
		side->addWidget(m_btnOutside);
		pv->addLayout(side);
		auto* hRow = new QHBoxLayout;
		hRow->addWidget(m_hLimit);
		hRow->addWidget(m_hFrom, 1);
		hRow->addWidget(new QLabel("–"));
		hRow->addWidget(m_hTo, 1);
		pv->addLayout(hRow);
		pv->addWidget(new QLabel("Vybrané body patria do:"));
		auto* poly = new QHBoxLayout;
		poly->setSpacing(4);
		poly->addWidget(m_btnToActive, 1);
		poly->addWidget(m_btnToNew, 1);
		poly->addWidget(m_btnToUncl, 1);
		pv->addLayout(poly);
	}
	m_polyBox->setVisible(false);
	v->addWidget(m_polyBox);

	// ---- back, end
	v->addWidget(win::line());
	auto* end = new QHBoxLayout;
	end->addWidget(done, 1);
	end->addWidget(m_btnUndo);
	v->addLayout(end);

	// ---- what is needed now and then
	auto* tools = new QWidget;
	{
		auto* tl = new QVBoxLayout(tools);
		tl->setContentsMargins(0, 0, 0, 0);
		tl->setSpacing(4);
		tl->addWidget(stemBtn);
		auto* r1 = new QHBoxLayout;
		r1->addWidget(split, 1);
		r1->addWidget(new QLabel("na častí:"));
		r1->addWidget(m_splitParts);
		tl->addLayout(r1);
		tl->addWidget(delTree);
		tl->addWidget(renum);
	}
	v->addWidget(new win::Section(QString::fromUtf8("Úpravy stromu"), tools, "qTreeSegEditor/open_tree", true, [this]() { fitPanel(); }));
	// permanent height clip shared with the other SLAM plugins (e.g. look under the canopy)
	m_clipPanel = new slamclip::Panel(m_app, [this](int mode) {
		m_clipPick = mode;
		updateInfo(mode == 3 ? QString::fromUtf8("Klikni na terén – orez sa nastaví okolo neho.")
		                     : QString::fromUtf8("Klikni bod, ktorého výška bude %1 orezu.").arg(mode == 1 ? "vrch" : "spodok"));
	});
	v->addWidget(new win::Section(QString::fromUtf8("Orez výšky (napr. pohľad pod koruny)"), m_clipPanel, "qTreeSegEditor/open_clip", false, [this]() { fitPanel(); }));

	m_content->setMinimumWidth(win::kWidth);
	m_scroll = win::wrap(this, m_content);

	connect(prev, &QPushButton::clicked, this, [this]() { stepActive(-1); });
	connect(next, &QPushButton::clicked, this, [this]() { stepActive(+1); });
	connect(zoom, &QPushButton::clicked, this, &TreeEditTool::zoomToActive);
	connect(m_view, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int v) {
		m_surround->setVisible(v == VIEW_SURROUNDING);
		updateVisibility();
		refresh();
	});
	connect(m_surround, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) {
		if (m_view->currentIndex() == VIEW_SURROUNDING)
		{
			updateVisibility();
			refresh();
		}
	});
	connect(m_btnPick, &QToolButton::clicked, this, [this]() { setMode(MODE_PICK); });
	connect(m_btnPoly, &QToolButton::clicked, this, [this]() { setMode(MODE_POLYGON); });
	connect(m_btnMerge, &QToolButton::clicked, this, [this]() { setMode(MODE_MERGE); });
	connect(m_btnToActive, &QPushButton::clicked, this, [this]() { assignPolygon(m_active); });
	connect(m_btnToNew, &QPushButton::clicked, this, [this]() { assignPolygon(-1); });
	connect(m_btnToUncl, &QPushButton::clicked, this, [this]() { assignPolygon(0); });
	connect(m_btnInside, &QToolButton::clicked, this, [this]() { setOutside(false); });
	connect(m_btnOutside, &QToolButton::clicked, this, [this]() { setOutside(true); });
	connect(stemBtn, &QPushButton::clicked, this, &TreeEditTool::resegment);
	connect(m_btnReviewed, &QPushButton::clicked, this, &TreeEditTool::toggleReviewed);
	connect(m_showStem, &QCheckBox::toggled, this, [this](bool) {
		updatePreview();
		refresh();
	});
	connect(split, &QPushButton::clicked, this, &TreeEditTool::autoSplit);
	connect(delTree, &QPushButton::clicked, this, &TreeEditTool::deleteActiveTree);
	connect(m_btnNextQc, &QPushButton::clicked, this, &TreeEditTool::nextSuspicious);
	connect(recalcQc, &QPushButton::clicked, this, &TreeEditTool::recompute);
	connect(m_showNumbers, &QCheckBox::toggled, this, [this](bool on) {
		if (m_labels)
			m_labels->enabledLabels = on;
		refresh();
	});
	connect(renum, &QPushButton::clicked, this, &TreeEditTool::renumber);
	connect(m_btnUndo, &QPushButton::clicked, this, &TreeEditTool::undo);
	connect(done, &QPushButton::clicked, this, [this]() { stop(true); });

	// keyboard: handled in eventFilter (Space, Tab, 1/2/3, K, F, Q, Ctrl+Z, PageUp/PageDown, Esc).
	// The buttons don't take the focus, so the keys always reach the editor.
	for (QAbstractButton* b : m_content->findChildren<QAbstractButton*>())
		b->setFocusPolicy(Qt::NoFocus);
	m_view->setFocusPolicy(Qt::NoFocus);

	m_polyVertices = new ccPointCloud("TreeEdit polygon vertices");
	m_poly = new ccPolyline(m_polyVertices);
	m_poly->addChild(m_polyVertices);
	m_poly->setForeground(true);
	m_poly->setColor(ccColor::yellow);
	m_poly->showColors(true);
	m_poly->set2DMode(true);
	m_poly->setWidth(2);
	m_labels = new TreeLabelsDrawable;
	m_labels->setVisible(true);

	auto makeLine = [](const char* name, const ccColor::Rgb& col) {
		auto* v = new ccPointCloud(QString(name) + " vertices");
		auto* l = new ccPolyline(v);
		l->addChild(v);
		l->setName(name);
		l->setColor(col);
		l->showColors(true);
		l->setWidth(3);
		l->setVisible(false);
		return l;
	};
	m_axisLine = makeLine("TreeSeg stem axis", ccColor::red);
	m_dbhCircle = makeLine("TreeSeg DBH", ccColor::Rgb(0, 200, 255));
}

void TreeEditTool::fitPanel()
{
	win::fit(this, m_scroll, m_content, m_associatedWin ? m_associatedWin->qtHeight() : 0);
}

void TreeEditTool::openSettings()
{
	const bool numbers = m_showNumbers->isChecked(), stem = m_showStem->isChecked(), ref = m_saveRef->isChecked();
	if (m_settings->run())
		return;
	m_showNumbers->setChecked(numbers);
	m_showStem->setChecked(stem);
	m_saveRef->setChecked(ref);
}

TreeEditTool::~TreeEditTool()
{
	delete m_poly; // owns the vertices
	delete m_labels;
	delete m_axisLine;
	delete m_dbhCircle;
}

bool TreeEditTool::setCloud(ccPointCloud* pc)
{
	if (m_processing || !pc)
		return false;
	int idx = pc->getScalarFieldIndexByName("TreeID");
	if (idx < 0)
		return false;
	m_cloud = pc;
	m_sfId = rawPtr(pc->getScalarField(idx));
	int c = pc->getScalarFieldIndexByName("TreeClass");
	m_sfCls = c >= 0 ? rawPtr(pc->getScalarField(c)) : nullptr;
	m_undo.clear();
	m_active = 0;
	return true;
}

bool TreeEditTool::linkWith(ccGLWindowInterface* win)
{
	if (m_associatedWin && m_associatedWin != win)
		m_associatedWin->signalEmitter()->disconnect(this);
		if (m_clicker)
			m_clicker->attach(nullptr);
	if (!ccOverlayDialog::linkWith(win))
		return false;
	return true;
}

// ------------------------------------------------------------------ start / stop

bool TreeEditTool::start()
{
	if (!m_associatedWin || !m_cloud)
		return false;

	ccPointCloud* pc = m_cloud;
	const unsigned n = pc->size();

	// the edited cloud (and the folders above it) can't be deleted while the editor is open
	// (CloudCompare refuses to delete locked objects: Delete key, toolbar, menu Edit)
	m_locks.clear();
	for (ccHObject* o = pc; o && o->getParent(); o = o->getParent())
	{
		m_locks.emplace_back(o, o->isLocked());
		o->setLocked(true);
	}

	pc->pushDisplayState();
	m_hadColors = pc->hasColors();
	m_colorBackup.clear();
	if (m_hadColors)
	{
		try
		{
			m_colorBackup.resize(n);
		}
		catch (const std::bad_alloc&)
		{
			pc->popDisplayState();
			m_app->dispToConsole("[TreeSeg] Nedostatok pamäte pre editor", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return false;
		}
		for (unsigned i = 0; i < n; ++i)
			m_colorBackup[i] = pc->getPointColor(i);
	}
	else if (!pc->resizeTheRGBTable(false))
	{
		pc->popDisplayState();
		m_app->dispToConsole("[TreeSeg] Nedostatok pamäte pre editor", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return false;
	}
	pc->showColors(true);
	pc->showSF(false);
	// a hidden cloud can't be picked: show it while editing
	m_wasEnabled = pc->isEnabled();
	pc->setEnabled(true);
	pc->resetVisibilityArray();

	ccGLWindowSignalEmitter* em = m_associatedWin->signalEmitter();
	// clicks: depth buffer + run index (instantaneous on a large cloud, through the height clip),
	// instead of CloudCompare's point picking
	if (!m_clicker)
	{
		m_clicker = new slamkit::ClickDetector(this);
		m_clicker->onClick = [this](int x, int y) { onFastClick(x, y); };
	}
	m_clicker->attach(m_associatedWin);
	connect(em, &ccGLWindowSignalEmitter::leftButtonClicked, this, &TreeEditTool::onLeftClick);
	connect(em, &ccGLWindowSignalEmitter::rightButtonClicked, this, &TreeEditTool::onRightClick);
	connect(em, &ccGLWindowSignalEmitter::mouseMoved, this, &TreeEditTool::onMouseMoved);

	m_associatedWin->setUnclosable(true);
	m_associatedWin->addToOwnDB(m_poly);
	m_associatedWin->addToOwnDB(m_labels);
	m_topLevel.clear();
	for (QWidget* w : QApplication::topLevelWidgets())
		m_topLevel.insert(w);
	qApp->installEventFilter(this);
	m_associatedWin->addToOwnDB(m_axisLine);
	m_associatedWin->addToOwnDB(m_dbhCircle);
	clearPolygon();
	loadReviewed();
	m_reviewedAtStart = m_reviewed;
	m_dirty.clear();
	m_geom.clear();

	// height above ground (polygon height filter)
	{
		int hi = pc->getScalarFieldIndexByName("HeightAboveGround");
		m_hag.assign(n, 0.f);
		if (hi >= 0)
		{
			CCCoreLib::ScalarField* hs = rawPtr(pc->getScalarField(hi));
			for (unsigned i = 0; i < n; ++i)
				m_hag[i] = hs->getValue(i);
		}
		else
		{
			std::vector<uint8_t> cls(n);
			for (unsigned i = 0; i < n; ++i)
				cls[i] = uint8_t(clsAt(i));
			treeseg::AnalysisParams ap;
			QString err;
			const float* f = reinterpret_cast<const float*>(pc->getPoint(0));
			runWithProgress(m_app->getMainWindow(), "Editor stromov: výška nad terénom",
			                [&](const treeseg::ProgressFn&) { m_hag = treeseg::heightAboveGround(f, n, m_sfCls ? cls.data() : nullptr, ap); }, err);
			if (m_hag.size() != n)
				m_hag.assign(n, 0.f);
		}
	}

	rebuildStats();
	computeQC();
	if (m_active == 0 && !m_trees.empty())
		m_active = m_trees.begin()->first;
	setMode(MODE_PICK);
	updateColors();
	updateVisibility();
	updateInfo("Klikni na strom, alebo použi ◀ ▶.");
	refresh();
	return ccOverlayDialog::start();
}

void TreeEditTool::stop(bool accepted)
{
	for (auto& l : m_locks)
		l.first->setLocked(l.second);
	m_locks.clear();
	if (m_associatedWin)
	{
		m_associatedWin->signalEmitter()->disconnect(this);
		if (m_clicker)
			m_clicker->attach(nullptr);
		m_associatedWin->doReleaseMouse();
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->removeFromOwnDB(m_poly);
		m_associatedWin->removeFromOwnDB(m_labels);
		qApp->removeEventFilter(this);
		m_associatedWin->removeFromOwnDB(m_axisLine);
		m_associatedWin->removeFromOwnDB(m_dbhCircle);
		m_associatedWin->setUnclosable(false);
		m_associatedWin->displayNewMessage(QString(), ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 0, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
	}
	if (m_cloud)
	{
		ccPointCloud* pc = m_cloud;
		if (m_hadColors && m_colorBackup.size() == pc->size())
		{
			for (unsigned i = 0; i < pc->size(); ++i)
				pc->setPointColor(i, m_colorBackup[i]);
			pc->colorsHaveChanged();
		}
		else if (!m_hadColors)
			pc->unallocateColors();
		std::vector<ccColor::Rgba>().swap(m_colorBackup);
		pc->unallocateVisibilityArray();
		pc->popDisplayState();
		pc->setEnabled(m_wasEnabled);
		if (m_sfId)
			m_sfId->computeMinAndMax();
		if (m_sfCls)
			m_sfCls->computeMinAndMax();
		int idx = pc->getScalarFieldIndexByName("TreeID");
		if (idx >= 0)
		{
			pc->setCurrentDisplayedScalarField(idx);
			pc->showSF(true);
		}
		pc->prepareDisplayForRefresh();
		m_app->dispToConsole(QString("[TreeSeg] Editor ukončený, %1 úprav").arg(m_undo.size()));
		if (accepted && m_saveRef && m_saveRef->isChecked() && (!m_undo.empty() || m_reviewed != m_reviewedAtStart))
			saveReference(m_undo.size(), m_trees.size());
	}
	m_undo.clear();
	m_trees.clear();
	m_qc.clear();
	m_qcValid = false;
	m_geom.clear();
	m_dirty.clear();
	std::vector<float>().swap(m_hag);
	if (m_labels)
		m_labels->items.clear();
	// a full redraw: the refresh asked for above is lost when the reference is saved in between
	if (m_associatedWin)
		m_associatedWin->redraw();
	ccOverlayDialog::stop(accepted);
}

// ------------------------------------------------------------------ helpers

int TreeEditTool::idAt(unsigned i) const
{
	ScalarType v = m_sfId->getValue(i);
	return std::isfinite(v) ? int(std::lround(v)) : 0;
}

int TreeEditTool::clsAt(unsigned i) const
{
	if (!m_sfCls)
		return idAt(i) > 0 ? treeseg::CLS_CROWN : treeseg::CLS_UNCLASSIFIED;
	ScalarType v = m_sfCls->getValue(i);
	return std::isfinite(v) ? int(std::lround(v)) : 0;
}

void TreeEditTool::rebuildStats()
{
	m_trees.clear();
	const unsigned n = m_cloud->size();
	for (unsigned i = 0; i < n; ++i)
	{
		int id = idAt(i);
		if (id <= 0)
			continue;
		TreeStat& T = m_trees[id];
		T.idx.push_back(i);
		const CCVector3* P = m_cloud->getPoint(i);
		T.minX = std::min<double>(T.minX, P->x);
		T.minY = std::min<double>(T.minY, P->y);
		T.minZ = std::min<double>(T.minZ, P->z);
		T.maxX = std::max<double>(T.maxX, P->x);
		T.maxY = std::max<double>(T.maxY, P->y);
		if (P->z > T.maxZ)
		{
			T.topX = P->x;
			T.topY = P->y;
		}
		T.maxZ = std::max<double>(T.maxZ, P->z);
	}
	if (m_active > 0 && !m_trees.count(m_active))
		m_active = m_trees.empty() ? 0 : m_trees.begin()->first;
}

ccColor::Rgba TreeEditTool::treeColor(int id) const
{
	// golden-ratio hue sequence: neighbouring numbers get distinct colours
	double h = std::fmod(0.11 + id * 0.6180339887, 1.0);
	double s = 0.55 + 0.4 * std::fmod(id * 0.37, 1.0);
	double v = 0.75 + 0.25 * std::fmod(id * 0.53, 1.0);
	return hsv(h, s, v);
}

void TreeEditTool::updateColors()
{
	const unsigned n = m_cloud->size();
	const ccColor::Rgba ground(170, 150, 120, ccColor::MAX), under(95, 115, 95, ccColor::MAX), uncl(200, 200, 200, ccColor::MAX),
	    active(255, 255, 0, ccColor::MAX);
	std::unordered_map<int, ccColor::Rgba> cache;
	for (unsigned i = 0; i < n; ++i)
	{
		int id = idAt(i);
		ccColor::Rgba c;
		if (id > 0)
		{
			if (id == m_active)
				c = active;
			else
			{
				auto it = cache.find(id);
				if (it == cache.end())
					it = cache.emplace(id, treeColor(id)).first;
				c = it->second;
			}
		}
		else
		{
			int k = clsAt(i);
			c = (k == treeseg::CLS_GROUND) ? ground : (k == treeseg::CLS_UNDERSTORY ? under : uncl);
		}
		m_cloud->setPointColor(i, c);
	}
	m_cloud->colorsHaveChanged();
}

std::set<int> TreeEditTool::visibleTrees() const
{
	std::set<int> shown;
	int view = m_view->currentIndex();
	if ((view == VIEW_ACTIVE || view == VIEW_NEIGHBOURS || view == VIEW_SURROUNDING) && (m_active <= 0 || !m_trees.count(m_active)))
		view = VIEW_TREES;
	if (view == VIEW_ACTIVE || view == VIEW_NEIGHBOURS || view == VIEW_SURROUNDING)
	{
		shown.insert(m_active);
		if (view == VIEW_NEIGHBOURS || view == VIEW_SURROUNDING)
		{
			const TreeStat& A = m_trees.at(m_active);
			const double m = view == VIEW_SURROUNDING ? m_surround->value() : 1.0;
			for (auto& kv : m_trees)
			{
				const TreeStat& B = kv.second;
				if (B.maxX >= A.minX - m && B.minX <= A.maxX + m && B.maxY >= A.minY - m && B.minY <= A.maxY + m)
					shown.insert(kv.first);
			}
		}
	}
	else
		for (auto& kv : m_trees)
			shown.insert(kv.first);
	return shown;
}

bool TreeEditTool::trunkXY(int id, double& x, double& y) const
{
	auto g = m_geom.find(id);
	if (g != m_geom.end() && !g->second.axis.empty() && !m_dirty.count(id))
	{
		x = g->second.axis.front().x;
		y = g->second.axis.front().y;
		return true;
	}
	auto t = m_trees.find(id);
	if (t == m_trees.end() || t->second.idx.empty())
		return false;
	// stem points, otherwise the lowest metre of the tree
	double sx = 0, sy = 0;
	size_t cnt = 0;
	for (int pass = 0; pass < 2 && cnt == 0; ++pass)
		for (unsigned i : t->second.idx)
		{
			const CCVector3* P = m_cloud->getPoint(i);
			if (pass == 0 ? clsAt(i) == treeseg::CLS_STEM : P->z <= t->second.minZ + 1.0)
			{
				sx += P->x;
				sy += P->y;
				++cnt;
			}
		}
	if (!cnt)
		return false;
	x = sx / cnt;
	y = sy / cnt;
	return true;
}

void TreeEditTool::updateVisibility()
{
	auto& vis = m_cloud->getTheVisibilityArray();
	const unsigned n = m_cloud->size();
	if (vis.size() != n)
		m_cloud->resetVisibilityArray();
	int view = m_view->currentIndex();
	if ((view == VIEW_ACTIVE || view == VIEW_NEIGHBOURS || view == VIEW_SURROUNDING) && (m_active <= 0 || !m_trees.count(m_active)))
		view = VIEW_TREES;
	const std::set<int> shown = visibleTrees();
	double bx0 = 0, by0 = 0, bx1 = 0, by1 = 0, tx = 0, ty = 0;
	bool trunk = false;
	if (view == VIEW_SURROUNDING)
	{
		trunk = trunkXY(m_active, tx, ty);
		const TreeStat& A = m_trees.at(m_active);
		const double m = m_surround->value();
		bx0 = A.minX - m;
		by0 = A.minY - m;
		bx1 = A.maxX + m;
		by1 = A.maxY + m;
	}
	for (unsigned i = 0; i < n; ++i)
	{
		bool v = true;
		if (view == VIEW_TREES)
			v = idAt(i) > 0;
		else if (view == VIEW_ACTIVE || view == VIEW_NEIGHBOURS)
			v = shown.count(idAt(i)) > 0;
		else if (view == VIEW_SURROUNDING)
		{
			const CCVector3* P = m_cloud->getPoint(i);
			v = P->x >= bx0 && P->x <= bx1 && P->y >= by0 && P->y <= by1;
			// terrain only right at the trunk (the base of the trunk can be classified as ground)
			if (v && clsAt(i) == treeseg::CLS_GROUND)
				v = trunk && std::hypot(P->x - tx, P->y - ty) <= kTrunkGroundR;
		}
		vis[i] = v ? CCCoreLib::POINT_VISIBLE : CCCoreLib::POINT_HIDDEN;
	}
	updateLabels();
}

void TreeEditTool::updateLabels()
{
	if (!m_labels)
		return;
	m_labels->items.clear();
	for (int id : visibleTrees())
	{
		auto it = m_trees.find(id);
		if (it == m_trees.end())
			continue;
		const TreeStat& T = it->second;
		int state = (id == m_active) ? 1 : (m_reviewed.count(id) ? 3 : ((m_qc.count(id) && treeseg::qcNeedsReview(m_qc[id])) ? 2 : 0));
		m_labels->items.push_back({CCVector3(PointCoordinateType(T.topX), PointCoordinateType(T.topY), PointCoordinateType(T.maxZ + 0.5)), id, state});
	}
}

void TreeEditTool::updateInfo(const QString& msg)
{
	if (m_active > 0 && m_trees.count(m_active))
	{
		const TreeStat& T = m_trees[m_active];
		auto g = m_geom.find(m_active);
		QString t = QString("Strom %1").arg(m_active);
		if (g != m_geom.end() && !m_dirty.count(m_active))
		{
			t += QString("  ·  výška %1 m").arg(g->second.height, 0, 'f', 1);
			t += g->second.dbh > 0 ? QString("  ·  DBH %1 cm").arg(g->second.dbh * 100, 0, 'f', 0) : QString("  ·  bez DBH");
		}
		else
			t += QString("  ·  výška ~%1 m").arg(T.maxZ - T.minZ, 0, 'f', 1);
		t += QString("  ·  %1 bodov").arg(T.idx.size());
		if (m_reviewed.count(m_active))
			t += "  ✓";
		m_info->setText(t);
	}
	else
		m_info->setText(QString("Žiadny aktívny strom (%1 stromov)").arg(m_trees.size()));
	if (!msg.isNull())
		m_status->setHtml(msg);
	{
		int nFlagged = 0, nOpen = 0;
		for (auto& kv : m_qc)
			if (treeseg::qcNeedsReview(kv.second) && m_trees.count(kv.first))
			{
				++nFlagged;
				nOpen += !m_reviewed.count(kv.first);
			}
		uint32_t f = (m_active > 0 && m_qc.count(m_active)) ? m_qc[m_active] : 0;
		QString t;
		if (!m_dirty.empty())
			t = QString("Zmenené stromy: %1 – kmeň, výška a DBH ešte nie sú prepočítané.").arg(m_dirty.size());
		else if (f && !m_reviewed.count(m_active))
			t = "⚠ " + qcText(f);
		m_qcInfo->setText(win::themed("<span style='color:#c03030'>" + t + "</span>", this));
		m_qcInfo->setVisible(!t.isEmpty());
		m_btnRecalc->setVisible(!m_dirty.empty());
		m_btnNextQc->setText(QString("Ďalší podozrivý strom (Q), ostáva %1 z %2").arg(nOpen).arg(nFlagged));
		m_btnReviewed->setChecked(m_active > 0 && m_reviewed.count(m_active));
		m_btnReviewed->setEnabled(m_active > 0);
	}
	bool ready = polygonReady();
	m_btnToActive->setEnabled(ready && m_active > 0);
	m_btnToNew->setEnabled(ready);
	m_btnToUncl->setEnabled(ready);
	m_btnUndo->setEnabled(!m_undo.empty());
	m_btnUndo->setToolTip(QString("Vrátiť poslednú úpravu (Ctrl+Z), úprav: %1").arg(m_undo.size()));
	fitPanel();
	// widgets shown for the first time get their final size only once they are on the screen
	QTimer::singleShot(0, this, [this]() { fitPanel(); });
}

void TreeEditTool::refresh()
{
	m_cloud->prepareDisplayForRefresh();
	if (m_associatedWin)
		m_associatedWin->redraw(false, true);
}

void TreeEditTool::setActive(int id, bool zoom)
{
	m_active = id;
	updateColors();
	int view = m_view->currentIndex();
	if (view == VIEW_ACTIVE || view == VIEW_NEIGHBOURS)
		updateVisibility();
	else
		updateLabels();
	updateInfo(QString());
	updatePreview();
	if (zoom)
		zoomToActive();
	refresh();
}

void TreeEditTool::stepActive(int delta)
{
	if (m_trees.empty())
		return;
	auto it = m_trees.find(m_active);
	if (it == m_trees.end())
		it = m_trees.begin();
	else if (delta > 0)
	{
		++it;
		if (it == m_trees.end())
			it = m_trees.begin();
	}
	else
	{
		if (it == m_trees.begin())
			it = m_trees.end();
		--it;
	}
	setActive(it->first, true);
}

void TreeEditTool::zoomToActive()
{
	if (!m_associatedWin || m_active <= 0 || !m_trees.count(m_active))
		return;
	const TreeStat& T = m_trees[m_active];
	ccBBox box(CCVector3(PointCoordinateType(T.minX), PointCoordinateType(T.minY), PointCoordinateType(T.minZ)),
	           CCVector3(PointCoordinateType(T.maxX), PointCoordinateType(T.maxY), PointCoordinateType(T.maxZ)), true);
	m_associatedWin->updateConstellationCenterAndZoom(&box);
	m_associatedWin->redraw();
}

// ------------------------------------------------------------------ modes & mouse

void TreeEditTool::setMode(Mode m)
{
	clearPolygon();
	m_mode = m;
	m_btnPick->setChecked(m == MODE_PICK);
	m_btnPoly->setChecked(m == MODE_POLYGON);
	m_btnMerge->setChecked(m == MODE_MERGE);
	m_polyBox->setVisible(m == MODE_POLYGON);
	if (!m_associatedWin)
		return;
	if (m == MODE_POLYGON)
	{
		m_associatedWin->setPickingMode(ccGLWindowInterface::NO_PICKING);
		m_associatedWin->setInteractionMode(ccGLWindowInterface::INTERACT_SEND_ALL_SIGNALS);
		m_associatedWin->displayNewMessage(QString("Polygón (%1): ľavý klik = bod, pravý klik = uzavrieť, Esc = zrušiť, medzerník = otáčanie")
		                                       .arg(m_outside ? "VONKU" : "vnútri"),
		                                   ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 3600, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		updateInfo("Nakresli polygón. Kamera je zamknutá – medzerník prepne na otáčanie.");
	}
	else
	{
		m_associatedWin->doReleaseMouse();
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA | slamkit::ClickDetector::interactionFlags());
		m_associatedWin->setPickingMode(ccGLWindowInterface::NO_PICKING);
		m_associatedWin->displayNewMessage(m == MODE_PICK ? "Editor stromov: klik = výber stromu, medzerník = polygón" : "Editor stromov: klik na strom = pripojiť k aktívnemu",
		                                   ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 3600, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		updateInfo(m == MODE_PICK ? "Klikni na strom." : QString("Klikni na strom, ktorý sa má pripojiť k stromu %1.").arg(m_active));
	}
	m_associatedWin->redraw(true, false);
}

void TreeEditTool::onFastClick(int x, int y)
{
	if (!m_cloud || m_mode == MODE_POLYGON)
		return;
	CCVector3d P;
	if (!slamkit::depthPick(m_associatedWin, x, y, P))
	{
		updateInfo("Pod kliknutím nie je žiadny bod.");
		return;
	}
	if (m_clipPick || slamclip::pendingPick()) // this click sets the height clip
	{
		const int mode = m_clipPick ? m_clipPick : slamclip::pendingPick();
		m_clipPick = 0;
		m_clipPanel->takeClick(mode, m_cloud->toGlobal3d(P).z);
		return;
	}
	if (!m_runIdx || m_runIdxSize != m_cloud->size())
	{
		QApplication::setOverrideCursor(Qt::WaitCursor);
		m_runIdx = std::make_unique<slamkit::RunIndex>(reinterpret_cast<const float*>(m_cloud->getPoint(0)), m_cloud->size(), 6.0);
		m_runIdx->build();
		m_runIdxSize = m_cloud->size();
		QApplication::restoreOverrideCursor();
	}
	const double q[3] = {P.x, P.y, P.z};
	size_t idx = m_runIdx->nearest(q, 0.05);
	if (idx == SIZE_MAX)
		idx = m_runIdx->nearest(q, 0.2);
	if (idx == SIZE_MAX)
	{
		updateInfo("Klikni na bod mračna, ktoré sa upravuje.");
		return;
	}
	onItemPicked(m_cloud, unsigned(idx), x, y, *m_cloud->getPoint(unsigned(idx)), CCVector3d());
}

void TreeEditTool::onItemPicked(ccHObject* entity, unsigned subEntityID, int, int, const CCVector3&, const CCVector3d&)
{
	if (entity != m_cloud || subEntityID >= m_cloud->size())
		return;
	int id = idAt(subEntityID);
	if (m_mode == MODE_PICK)
	{
		if (id <= 0)
		{
			updateInfo(clsAt(subEntityID) == treeseg::CLS_GROUND ? "To je terén." : "Tento bod nepatrí žiadnemu stromu.");
			return;
		}
		setActive(id, false);
	}
	else if (m_mode == MODE_MERGE)
	{
		if (m_active <= 0)
			updateInfo("Najprv vyber aktívny strom.");
		else if (id <= 0)
			updateInfo("Tento bod nepatrí žiadnemu stromu.");
		else if (id == m_active)
			updateInfo("To je aktívny strom – klikni na iný.");
		else
			mergeInto(id);
	}
}

void TreeEditTool::clearPolygon()
{
	m_polyRunning = false;
	if (m_polyVertices)
		m_polyVertices->clear();
	if (m_poly)
		m_poly->clear();
	if (m_associatedWin)
		m_associatedWin->redraw(true, false);
}

bool TreeEditTool::polygonReady() const { return m_mode == MODE_POLYGON && !m_polyRunning && m_polyVertices && m_polyVertices->size() >= 3; }

void TreeEditTool::onLeftClick(int x, int y)
{
	if (m_mode != MODE_POLYGON || !m_associatedWin)
		return;
	QPointF pos2D = m_associatedWin->toCenteredGLCoordinates(x, y);
	CCVector3 P(PointCoordinateType(pos2D.x()), PointCoordinateType(pos2D.y()), 0);
	if (!m_polyRunning)
	{
		m_polyVertices->clear();
		m_poly->clear();
		if (!m_polyVertices->reserve(2))
			return;
		m_polyVertices->addPoint(P);
		m_polyVertices->addPoint(P); // floating last point
		m_poly->addPointIndex(0, 2);
		m_poly->setClosed(false);
		m_polyRunning = true;
	}
	else
	{
		unsigned vc = m_polyVertices->size();
		if (!m_polyVertices->reserve(vc + 1))
			return;
		*const_cast<CCVector3*>(m_polyVertices->getPointPersistentPtr(vc - 1)) = P;
		m_polyVertices->addPoint(P);
		m_poly->addPointIndex(vc);
		m_poly->setClosed(true);
	}
	m_polyVertices->invalidateBoundingBox();
	m_associatedWin->doGrabMouse();
	m_associatedWin->redraw(true, false);
	updateInfo(QString());
}

void TreeEditTool::onMouseMoved(int x, int y, Qt::MouseButtons)
{
	if (m_mode != MODE_POLYGON || !m_polyRunning || !m_associatedWin)
		return;
	unsigned vc = m_polyVertices->size();
	if (vc < 2)
		return;
	QPointF pos2D = m_associatedWin->toCenteredGLCoordinates(x, y);
	*const_cast<CCVector3*>(m_polyVertices->getPointPersistentPtr(vc - 1)) = CCVector3(PointCoordinateType(pos2D.x()), PointCoordinateType(pos2D.y()), 0);
	m_polyVertices->invalidateBoundingBox();
	m_associatedWin->redraw(true, false);
}

void TreeEditTool::onRightClick(int, int)
{
	if (m_mode != MODE_POLYGON || !m_polyRunning || !m_associatedWin)
		return;
	unsigned vc = m_polyVertices->size();
	// remove the floating point
	if (vc >= 2)
	{
		m_polyVertices->resize(vc - 1);
		m_poly->resize(m_poly->size() - 1);
	}
	m_polyRunning = false;
	m_associatedWin->doReleaseMouse();
	if (m_polyVertices->size() < 3)
	{
		clearPolygon();
		updateInfo("Polygón musí mať aspoň 3 body.");
		return;
	}
	m_poly->setClosed(true);
	m_associatedWin->redraw(true, false);
	updateInfo(QString("Polygón hotový – body %1: 1 → aktívny strom %2, 2 → nový strom, 3 → nezaradené. Tab = vnútri / vonku.")
	               .arg(m_outside ? "VONKU" : "vnútri")
	               .arg(m_active));
}

void TreeEditTool::setOutside(bool outside)
{
	m_outside = outside;
	m_btnInside->setChecked(!outside);
	m_btnOutside->setChecked(outside);
	m_poly->setColor(outside ? ccColor::Rgb(255, 120, 0) : ccColor::yellow);
	if (m_mode == MODE_POLYGON && m_associatedWin)
	{
		m_associatedWin->displayNewMessage(QString("Polygón (%1): ľavý klik = bod, pravý klik = uzavrieť, Esc = zrušiť, medzerník = otáčanie")
		                                       .arg(m_outside ? "VONKU" : "vnútri"),
		                                   ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 3600, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		m_associatedWin->redraw(true, false);
	}
	updateInfo(outside ? "Polygón platí pre body aktívneho stromu VONKU." : "Polygón platí pre zobrazené body vnútri.");
}

bool TreeEditTool::editorKey(const QKeyEvent* k) const
{
	const Qt::KeyboardModifiers mods = k->modifiers() & ~Qt::KeypadModifier;
	switch (k->key())
	{
	case Qt::Key_Z:
		return mods == Qt::ControlModifier;
	case Qt::Key_Space:
	case Qt::Key_Tab:
	case Qt::Key_1:
	case Qt::Key_2:
	case Qt::Key_3:
	case Qt::Key_K:
	case Qt::Key_R:
	case Qt::Key_F:
	case Qt::Key_Q:
	case Qt::Key_PageUp:
	case Qt::Key_PageDown:
	case Qt::Key_Escape:
	case Qt::Key_Delete:
		return mods == Qt::NoModifier;
	default:
		return false;
	}
}

void TreeEditTool::handleKey(const QKeyEvent* k)
{
	switch (k->key())
	{
	case Qt::Key_Escape:
		clearPolygon();
		updateInfo("Polygón zrušený.");
		break;
	case Qt::Key_Space:
		setMode(m_mode == MODE_POLYGON ? MODE_PICK : MODE_POLYGON);
		break;
	case Qt::Key_Tab:
		setOutside(!m_outside);
		break;
	case Qt::Key_1:
		if (polygonReady() && m_active > 0)
			assignPolygon(m_active);
		break;
	case Qt::Key_2:
		if (polygonReady())
			assignPolygon(-1);
		break;
	case Qt::Key_3:
		if (polygonReady())
			assignPolygon(0);
		break;
	case Qt::Key_Delete:
		// never CloudCompare's "delete entity" while editing: polygon -> unassigned, otherwise delete the active tree
		if (polygonReady())
			assignPolygon(0);
		else if (m_active > 0)
			deleteActiveTree();
		else
			updateInfo("Delete: nakresli polygón alebo vyber strom.");
		break;
	case Qt::Key_K:
		toggleReviewed();
		break;
	case Qt::Key_R:
		resegment();
		break;
	case Qt::Key_F:
		zoomToActive();
		break;
	case Qt::Key_Q:
		nextSuspicious();
		break;
	case Qt::Key_Z:
		undo();
		break;
	case Qt::Key_PageUp:
		stepActive(-1);
		break;
	case Qt::Key_PageDown:
		stepActive(+1);
		break;
	default:
		break;
	}
}

bool TreeEditTool::eventFilter(QObject* obj, QEvent* e)
{
	if (m_processing && (e->type() == QEvent::ShortcutOverride || e->type() == QEvent::KeyPress))
	{
		auto* k = static_cast<QKeyEvent*>(e);
		// application-wide filter: the keys work wherever the focus is in the main window (3D view, DB tree, ...),
		// except while typing a value or when another window / dialog is active
		QWidget* fw = QApplication::focusWidget();
		const bool typing = qobject_cast<QLineEdit*>(fw) || qobject_cast<QAbstractSpinBox*>(fw) || qobject_cast<QTextEdit*>(fw) ||
		                    qobject_cast<QPlainTextEdit*>(fw);
		const bool ourWindow = !QApplication::activeModalWidget() && !QApplication::activePopupWidget() &&
		                       (!QApplication::activeWindow() || QApplication::activeWindow() == m_app->getMainWindow() ||
		                        QApplication::activeWindow() == window());
		if (!typing && ourWindow && editorKey(k))
		{
			if (e->type() == QEvent::ShortcutOverride)
				e->accept(); // CloudCompare's own shortcuts must not take these keys
			else if (!k->isAutoRepeat() || k->key() == Qt::Key_PageUp || k->key() == Qt::Key_PageDown)
				handleKey(k);
			return true;
		}
	}
	// the base class handles only the top-level windows it was installed on (not every object of the application)
	if (!obj->isWidgetType() || !m_topLevel.count(static_cast<QWidget*>(obj)))
		return false;
	return ccOverlayDialog::eventFilter(obj, e);
}

// ------------------------------------------------------------------ edits

void TreeEditTool::beginChange(Change& c, const QString& what)
{
	c.what = what;
	c.oldActive = m_active;
	c.oldReviewed = m_reviewed;
}

void TreeEditTool::record(Change& c, unsigned i)
{
	c.idx.push_back(i);
	c.oldId.push_back(m_sfId->getValue(i));
	c.oldCls.push_back(m_sfCls ? m_sfCls->getValue(i) : 0.f);
}

void TreeEditTool::commit(Change& c, bool markDirty)
{
	if (c.idx.empty())
	{
		updateInfo("Nič sa nezmenilo.");
		return;
	}
	QString what = c.what;
	size_t cnt = c.idx.size();
	if (markDirty)
		for (size_t k = 0; k < c.idx.size(); ++k)
		{
			int a = std::isfinite(c.oldId[k]) ? int(std::lround(c.oldId[k])) : 0, b = idAt(c.idx[k]);
			if (a > 0)
				m_dirty.insert(a);
			if (b > 0)
				m_dirty.insert(b);
		}
	m_undo.push_back(std::move(c));
	m_sfId->computeMinAndMax();
	if (m_sfCls)
		m_sfCls->computeMinAndMax();
	rebuildStats();
	for (auto it = m_dirty.begin(); it != m_dirty.end();)
		it = m_trees.count(*it) ? std::next(it) : m_dirty.erase(it);
	m_qcValid = m_dirty.empty();
	updateColors();
	updateVisibility();
	updateInfo(QString("%1 (%2 bodov)").arg(what).arg(cnt));
	m_app->dispToConsole("[TreeSeg] " + what);
	updatePreview();
	refresh();
}

void TreeEditTool::forgetTree(int id)
{
	m_dirty.erase(id);
	m_geom.erase(id);
	m_qc.erase(id);
	if (m_reviewed.erase(id))
		saveReviewed();
}

std::vector<char> TreeEditTool::polygonSelection(bool outside, bool heightFilter) const
{
	const unsigned n = m_cloud->size();
	std::vector<char> sel(n, 0);
	if (!polygonReady() || !m_associatedWin)
		return sel;
	ccGLCameraParameters camera;
	m_associatedWin->getGLCameraParameters(camera);
	const double half_w = camera.viewport[2] / 2.0, half_h = camera.viewport[3] / 2.0;
	std::vector<CCVector2> poly;
	for (unsigned k = 0; k < m_polyVertices->size(); ++k)
	{
		const CCVector3* v = m_polyVertices->getPoint(k);
		poly.emplace_back(v->x, v->y);
	}
	const auto& vis = m_cloud->getTheVisibilityArray();
	const bool useH = heightFilter && m_hLimit->isChecked() && m_hag.size() == n;
	const float hFrom = float(m_hFrom->value()), hTo = float(m_hTo->value());
	const int active = m_active;
	unsigned th = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
	std::vector<std::thread> pool;
	unsigned chunk = (n + th - 1) / th;
	for (unsigned t = 0; t < th; ++t)
		pool.emplace_back([&, t]() {
			unsigned b = t * chunk, e = std::min(n, b + chunk);
			for (unsigned i = b; i < e; ++i)
			{
				// only the displayed points; outside: only the active tree is trimmed (neighbours stay intact)
				if (!vis.empty() && vis[i] != CCCoreLib::POINT_VISIBLE)
					continue;
				if (outside && idAt(i) != active)
					continue;
				if (useH && (m_hag[i] < hFrom || m_hag[i] > hTo))
					continue;
				CCVector3d Q;
				bool inFrustum = false;
				camera.project(*m_cloud->getPoint(i), Q, &inFrustum);
				bool in = false;
				if (inFrustum)
				{
					CCVector2 p(PointCoordinateType(Q.x - half_w), PointCoordinateType(Q.y - half_h));
					in = CCCoreLib::ManualSegmentationTools::isPointInsidePoly(p, poly);
				}
				sel[i] = (in != outside) ? 1 : 0;
			}
		});
	for (auto& t : pool)
		t.join();
	return sel;
}

void TreeEditTool::assignPolygon(int target)
{
	if (!polygonReady() || !m_associatedWin)
		return;
	const unsigned n = m_cloud->size();
	const bool outside = m_outside;
	const int active = m_active;
	if (outside && (active <= 0 || !m_trees.count(active)))
	{
		updateInfo("Vonku platí pre body aktívneho stromu – najprv vyber strom.");
		return;
	}
	const std::vector<char> sel = polygonSelection(outside, true);
	int newId = target;
	QString what;
	const QString where = outside ? QString("stromu %1 mimo polygónu").arg(active) : QString("v polygóne");
	if (target < 0)
	{
		newId = (m_trees.empty() ? 0 : m_trees.rbegin()->first) + 1;
		what = QString("Nový strom %1 (body %2)").arg(newId).arg(where);
	}
	else if (target == 0)
		what = QString("Body %1 nezaradené").arg(where);
	else
		what = QString("Body %1 priradené stromu %2").arg(where).arg(target);

	// terrain points in the polygon (e.g. the base of the trunk classified as ground) go to the tree too,
	// but only right at its trunk: the polygon cuts through the whole depth of the view
	double tx = 0, ty = 0;
	bool trunk = false;
	if (newId > 0 && m_trees.count(newId))
		trunk = trunkXY(newId, tx, ty);
	else if (newId > 0)
	{
		// new tree: the lowest metre of the selected (non-ground) points
		double zmin = 1e300, sx = 0, sy = 0;
		size_t cnt = 0;
		for (unsigned i = 0; i < n; ++i)
			if (sel[i] && clsAt(i) != treeseg::CLS_GROUND)
				zmin = std::min<double>(zmin, m_cloud->getPoint(i)->z);
		for (unsigned i = 0; i < n; ++i)
			if (sel[i] && clsAt(i) != treeseg::CLS_GROUND)
			{
				const CCVector3* P = m_cloud->getPoint(i);
				if (P->z <= zmin + 1.0)
				{
					sx += P->x;
					sy += P->y;
					++cnt;
				}
			}
		if (cnt)
		{
			tx = sx / cnt;
			ty = sy / cnt;
			trunk = true;
		}
	}
	size_t nGround = 0;

	Change c;
	beginChange(c, what);
	for (unsigned i = 0; i < n; ++i)
	{
		if (!sel[i])
			continue;
		int k = clsAt(i);
		if (k == treeseg::CLS_GROUND)
		{
			if (newId <= 0 || !trunk)
				continue; // "unassigned" never changes the terrain
			const CCVector3* P = m_cloud->getPoint(i);
			if (std::hypot(P->x - tx, P->y - ty) > kTrunkGroundR)
				continue;
			++nGround;
		}
		int id = idAt(i);
		if (newId > 0)
		{
			if (id == newId)
				continue;
			record(c, i);
			m_sfId->setValue(i, ScalarType(newId));
			// a point taken from elsewhere is crown until the stem is found again (Prepočítať)
			if (m_sfCls && k != treeseg::CLS_CROWN)
				m_sfCls->setValue(i, ScalarType(treeseg::CLS_CROWN));
		}
		else
		{
			if (id == 0 && k == treeseg::CLS_UNCLASSIFIED)
				continue;
			record(c, i);
			m_sfId->setValue(i, 0);
			if (m_sfCls)
				m_sfCls->setValue(i, ScalarType(treeseg::CLS_UNCLASSIFIED));
		}
	}
	clearPolygon();
	if (target < 0 && !c.idx.empty())
		m_active = newId;
	if (nGround)
		c.what += QString(" – z toho terén pri kmeni %1 b.").arg(nGround);
	commit(c);
	// like Trim in CloudCompare: the polygon is done, the camera can rotate again (Space = next polygon)
	const QString msg = m_status->text();
	setMode(MODE_PICK);
	updateInfo(msg + "  (medzerník = ďalší polygón)");
}

void TreeEditTool::deleteActiveTree()
{
	auto it = m_trees.find(m_active);
	if (it == m_trees.end())
	{
		updateInfo("Najprv vyber strom (režim Vybrať, klik na strom)");
		return;
	}
	const int id = m_active;
	Change c;
	beginChange(c, QString("Strom %1 zrušený (body nezaradené)").arg(id));
	for (unsigned i : it->second.idx)
	{
		record(c, i);
		m_sfId->setValue(i, 0);
		if (m_sfCls)
			m_sfCls->setValue(i, ScalarType(treeseg::CLS_UNCLASSIFIED));
	}
	// next tree becomes active
	auto nx = std::next(it);
	m_active = nx != m_trees.end() ? nx->first : (it != m_trees.begin() ? std::prev(it)->first : 0);
	commit(c);
	forgetTree(id);
	updateInfo(QString());
}

void TreeEditTool::mergeInto(int otherId)
{
	auto it = m_trees.find(otherId);
	if (it == m_trees.end() || m_active <= 0)
		return;
	Change c;
	beginChange(c, QString("Strom %1 pripojený k stromu %2").arg(otherId).arg(m_active));
	for (unsigned i : it->second.idx)
	{
		record(c, i);
		m_sfId->setValue(i, ScalarType(m_active));
	}
	commit(c);
	forgetTree(otherId);
	updateInfo(QString());
}

void TreeEditTool::autoSplit()
{
	if (m_active <= 0 || !m_trees.count(m_active))
	{
		updateInfo("Najprv vyber strom.");
		return;
	}
	const TreeStat& T = m_trees[m_active];
	const unsigned n = m_cloud->size();
	std::vector<unsigned> idx;
	std::vector<uint8_t> isTree;
	std::vector<double> xyz;
	for (unsigned i = 0; i < n; ++i)
	{
		const CCVector3* P = m_cloud->getPoint(i);
		bool t = idAt(i) == m_active;
		bool g = clsAt(i) == treeseg::CLS_GROUND && P->x > T.minX - 2 && P->x < T.maxX + 2 && P->y > T.minY - 2 && P->y < T.maxY + 2;
		if (t || g)
		{
			idx.push_back(i);
			isTree.push_back(t ? 1 : 0);
			xyz.push_back(P->x);
			xyz.push_back(P->y);
			xyz.push_back(P->z);
		}
	}
	treeseg::Params p = savedSegmentationParams(m_app->getMainWindow());
	std::vector<int32_t> parts;
	std::string log;
	QString error;
	const int nParts = m_splitParts->value();
	bool ok = runWithProgress(this, QString("Rozdeľovanie stromu %1").arg(m_active),
	                          [&](const treeseg::ProgressFn&) { parts = treeseg::splitTree(xyz.data(), idx.size(), isTree.data(), nParts, p, log); }, error);
	for (const QString& l : QString::fromStdString(log).split('\n', Qt::SkipEmptyParts))
		m_app->dispToConsole("[TreeSeg] " + l);
	if (!ok || parts.size() != idx.size())
	{
		updateInfo("Rozdelenie zlyhalo. " + error);
		return;
	}
	int maxId = m_trees.empty() ? 0 : m_trees.rbegin()->first;
	int maxPart = 0;
	for (auto v : parts)
		maxPart = std::max(maxPart, int(v));
	if (maxPart == 0)
	{
		updateInfo(QString("Strom %1 sa nepodarilo rozdeliť.").arg(m_active));
		return;
	}
	QStringList ids;
	ids << QString::number(m_active);
	for (int k = 1; k <= maxPart; ++k)
		ids << QString::number(maxId + k);
	Change c;
	beginChange(c, QString("Strom %1 rozdelený na: %2").arg(m_active).arg(ids.join(", ")));
	for (size_t k = 0; k < idx.size(); ++k)
		if (parts[k] > 0)
		{
			record(c, idx[k]);
			m_sfId->setValue(idx[k], ScalarType(maxId + parts[k]));
		}
	commit(c);
}

void TreeEditTool::renumber()
{
	bool ok = false;
	int start = QInputDialog::getInt(this, "Prečíslovať stromy", "Číslovať od (podľa polohy: zo severu na juh, zo západu na východ):",
	                                 m_trees.empty() ? 1 : m_trees.begin()->first, 1, 9999999, 1, &ok);
	if (!ok)
		return;
	std::vector<int> old;
	std::map<int, std::pair<double, double>> centre;
	for (auto& kv : m_trees)
	{
		old.push_back(kv.first);
		CCVector3d a = m_cloud->toGlobal3d(CCVector3d(0.5 * (kv.second.minX + kv.second.maxX), 0.5 * (kv.second.minY + kv.second.maxY), 0));
		centre[kv.first] = {a.x, a.y};
	}
	std::sort(old.begin(), old.end(), [&](int a, int b) {
		long ra = long(std::floor(-centre[a].second / 5.0)), rb = long(std::floor(-centre[b].second / 5.0));
		if (ra != rb)
			return ra < rb;
		return centre[a].first < centre[b].first;
	});
	std::map<int, int> to;
	for (size_t k = 0; k < old.size(); ++k)
		to[old[k]] = start + int(k);
	Change c;
	beginChange(c, QString("Prečíslované stromy %1–%2").arg(start).arg(start + int(old.size()) - 1));
	for (auto& kv : m_trees)
	{
		int nid = to[kv.first];
		if (nid == kv.first)
			continue;
		for (unsigned i : kv.second.idx)
		{
			record(c, i);
			m_sfId->setValue(i, ScalarType(nid));
		}
	}
	if (m_active > 0)
		m_active = to[m_active];
	for (auto it = to.begin(); it != to.end();)
		it = it->first == it->second ? to.erase(it) : std::next(it);
	c.remap = to;
	auto remapKeys = [&](auto& m) {
		std::decay_t<decltype(m)> r;
		for (auto& kv : m)
		{
			auto t = to.find(kv.first);
			r[t != to.end() ? t->second : kv.first] = kv.second;
		}
		m.swap(r);
	};
	auto remapSet = [&](std::set<int>& m) {
		std::set<int> r;
		for (int v : m)
		{
			auto t = to.find(v);
			r.insert(t != to.end() ? t->second : v);
		}
		m.swap(r);
	};
	remapKeys(m_qc);
	remapKeys(m_geom);
	remapSet(m_dirty);
	remapSet(m_reviewed);
	saveReviewed();
	commit(c, false);
}

void TreeEditTool::undo()
{
	if (m_undo.empty())
		return;
	Change c = std::move(m_undo.back());
	m_undo.pop_back();
	for (size_t k = 0; k < c.idx.size(); ++k)
	{
		if (c.remap.empty())
		{
			int a = idAt(c.idx[k]), b = std::isfinite(c.oldId[k]) ? int(std::lround(c.oldId[k])) : 0;
			if (a > 0)
				m_dirty.insert(a);
			if (b > 0)
				m_dirty.insert(b);
		}
		m_sfId->setValue(c.idx[k], c.oldId[k]);
		if (m_sfCls)
			m_sfCls->setValue(c.idx[k], c.oldCls[k]);
	}
	if (!c.remap.empty())
	{
		// renumbering undone: move the per-tree data back to the old numbers
		std::map<int, int> back;
		for (auto& kv : c.remap)
			back[kv.second] = kv.first;
		auto remapKeys = [&](auto& m) {
			std::decay_t<decltype(m)> r;
			for (auto& kv : m)
			{
				auto t = back.find(kv.first);
				r[t != back.end() ? t->second : kv.first] = kv.second;
			}
			m.swap(r);
		};
		remapKeys(m_qc);
		remapKeys(m_geom);
		std::set<int> d;
		for (int v : m_dirty)
			d.insert(back.count(v) ? back[v] : v);
		m_dirty.swap(d);
	}
	m_reviewed = c.oldReviewed;
	saveReviewed();
	m_active = c.oldActive;
	m_sfId->computeMinAndMax();
	if (m_sfCls)
		m_sfCls->computeMinAndMax();
	rebuildStats();
	for (auto it = m_dirty.begin(); it != m_dirty.end();)
		it = m_trees.count(*it) ? std::next(it) : m_dirty.erase(it);
	m_qcValid = m_dirty.empty();
	updateColors();
	updateVisibility();
	updatePreview();
	updateInfo("Vrátené: " + c.what);
	m_app->dispToConsole("[TreeSeg] Vrátené: " + c.what);
	refresh();
}

// ------------------------------------------------------------------ quality control

QString TreeEditTool::qcText(uint32_t f)
{
	QStringList t;
	if (f & treeseg::QC_MULTI_TOP)
		t << "viac vrcholov koruny (možné zliatie stromov)";
	if (f & treeseg::QC_WIDE_CROWN)
		t << "koruna široká na danú výšku (možné zliatie)";
	if (f & treeseg::QC_FRAGMENT)
		t << "malý fragment";
	if (f & treeseg::QC_DBH_HEIGHT)
		t << "DBH nesedí s výškou";
	if (f & treeseg::QC_NO_STEM)
		t << "nenájdený kmeň";
	if (f & treeseg::QC_LEAN)
		t << "veľký náklon kmeňa";
	if (f & treeseg::QC_EDGE)
		t << "na okraji mračna (neúplný)";
	return t.join(", ");
}

bool TreeEditTool::computeQC()
{
	const unsigned n = m_cloud->size();
	std::vector<int32_t> ids(n);
	std::vector<uint8_t> cls(n);
	for (unsigned i = 0; i < n; ++i)
	{
		ids[i] = idAt(i);
		cls[i] = uint8_t(clsAt(i));
	}
	const float* xyzf = reinterpret_cast<const float*>(m_cloud->getPoint(0));
	treeseg::AnalysisParams ap;
	ap.computeSkeleton = false;
	ap.crownLayerStep = 0;
	treeseg::Analysis an;
	QString err;
	bool ok = runWithProgress(m_app->getMainWindow(), "Kontrola kvality stromov",
	                          [&](const treeseg::ProgressFn& pf) { an = treeseg::analyzeTrees(xyzf, n, ids.data(), m_sfCls ? cls.data() : nullptr, ap, pf); },
	                          err);
	if (!ok || an.cancelled)
		return false;
	m_qc.clear();
	m_geom.clear();
	int flagged = 0;
	for (auto& g : an.trees)
	{
		m_qc[g.info.id] = g.info.qc;
		flagged += treeseg::qcNeedsReview(g.info.qc);
		Geom ge;
		ge.height = g.info.height;
		ge.dbh = g.info.dbh;
		ge.dbhC = CCVector3d(g.info.dbhX, g.info.dbhY, g.info.dbhZ);
		for (auto& a : g.axis)
			ge.axis.emplace_back(a[0], a[1], a[2]);
		m_geom[g.info.id] = ge;
	}
	m_dirty.clear();
	m_qcValid = true;
	m_app->dispToConsole(QString("[TreeSeg] Kontrola kvality: %1 z %2 stromov na kontrolu").arg(flagged).arg(an.trees.size()));
	return true;
}

void TreeEditTool::nextSuspicious()
{
	if (m_qc.empty() && !computeQC())
		return;
	std::vector<std::pair<int, int>> list; // (-severity, id)
	for (auto& kv : m_qc)
		if (treeseg::qcNeedsReview(kv.second) && m_trees.count(kv.first) && !m_reviewed.count(kv.first))
			list.push_back({-treeseg::qcSeverity(kv.second), kv.first});
	if (list.empty())
	{
		updateInfo("Žiadne neskontrolované podozrivé stromy.");
		updateLabels();
		refresh();
		return;
	}
	std::sort(list.begin(), list.end());
	// next after the active one in this order
	// continue from the last tree reached with this button, otherwise start with the most severe
	size_t k = 0;
	if (m_active == m_lastQcTree)
	{
		auto cur = std::find_if(list.begin(), list.end(), [&](const std::pair<int, int>& e) { return e.second == m_active; });
		if (cur != list.end())
			k = (size_t(cur - list.begin()) + 1) % list.size();
	}
	m_lastQcTree = list[k].second;
	setActive(list[k].second, true);
	updateInfo(QString("Podozrivý strom %1 z %2").arg(k + 1).arg(list.size()));
}

// ------------------------------------------------------------------ stems & parameters

void TreeEditTool::recompute()
{
	if (!m_dirty.empty())
	{
		recomputeTrees(m_dirty, true);
		return;
	}
	if (computeQC())
	{
		updateLabels();
		updateInfo("Kontrola kvality prepočítaná.");
		updatePreview();
		refresh();
	}
}

bool TreeEditTool::recomputeTrees(std::set<int> ids, bool redetect, const treeseg::Params* params)
{
	for (auto it = ids.begin(); it != ids.end();)
		it = m_trees.count(*it) ? std::next(it) : ids.erase(it);
	if (ids.empty())
		return true;
	const unsigned n = m_cloud->size();

	// only the points of the tree (cleaned by the user, nothing is added or removed) and the terrain
	// around it (2 m, read only) for the heights above ground
	struct Sub
	{
		int id;
		double x0, y0, x1, y1;
		std::vector<unsigned> idx;
		std::vector<uint8_t> isTree;
		// results
		treeseg::StemRedetection sr;
		bool hasGeom = false;
		treeseg::TreeGeometry geom;
	};
	std::vector<Sub> subs;
	std::map<int, size_t> subOf;
	for (int id : ids)
	{
		const TreeStat& T = m_trees[id];
		Sub s;
		s.id = id;
		s.x0 = T.minX - 2;
		s.y0 = T.minY - 2;
		s.x1 = T.maxX + 2;
		s.y1 = T.maxY + 2;
		subOf[id] = subs.size();
		subs.push_back(std::move(s));
	}
	for (unsigned i = 0; i < n; ++i)
	{
		const int id = idAt(i);
		auto it = id > 0 ? subOf.find(id) : subOf.end();
		if (it != subOf.end())
		{
			subs[it->second].idx.push_back(i);
			subs[it->second].isTree.push_back(1);
			continue;
		}
		if (id > 0)
			continue; // other trees
		if (m_sfCls && clsAt(i) != treeseg::CLS_GROUND)
			continue;
		const CCVector3* P = m_cloud->getPoint(i);
		for (Sub& s : subs)
			if (P->x >= s.x0 && P->x <= s.x1 && P->y >= s.y0 && P->y <= s.y1)
			{
				s.idx.push_back(i);
				s.isTree.push_back(0);
			}
	}

	const treeseg::Params p = params ? *params : savedSegmentationParams(m_app->getMainWindow());
	std::string log;
	QString err;
	bool ok = runWithProgress(
	    m_app->getMainWindow(), redetect ? "Prepočet kmeňov a parametrov stromov" : "Parametre stromov",
	    [&](const treeseg::ProgressFn& pf) {
		    for (size_t k = 0; k < subs.size(); ++k)
		    {
			    Sub& s = subs[k];
			    if (pf && !pf(int(100.0 * k / subs.size()), "Strom " + std::to_string(s.id)))
				    return;
			    const size_t m = s.idx.size();
			    std::vector<double> xyz(3 * m);
			    std::vector<int32_t> tid(m);
			    std::vector<uint8_t> cls(m);
			    for (size_t q = 0; q < m; ++q)
			    {
				    const CCVector3* P = m_cloud->getPoint(s.idx[q]);
				    xyz[3 * q] = P->x;
				    xyz[3 * q + 1] = P->y;
				    xyz[3 * q + 2] = P->z;
				    tid[q] = s.isTree[q] ? s.id : 0;
				    if (s.isTree[q])
					    cls[q] = uint8_t(m_sfCls ? clsAt(s.idx[q]) : int(treeseg::CLS_CROWN));
				    else
					    cls[q] = uint8_t(m_sfCls ? clsAt(s.idx[q]) : int(treeseg::CLS_GROUND));
			    }
			    if (redetect)
			    {
				    s.sr = treeseg::redetectStem(xyz.data(), m, s.isTree.data(), p);
				    log += "Strom " + std::to_string(s.id) + ": " + s.sr.log;
				    if (s.sr.stemFound)
					    for (size_t q = 0; q < m; ++q)
						    if (s.isTree[q])
							    cls[q] = s.sr.cls[q];
			    }
			    treeseg::AnalysisParams ap;
			    ap.computeSkeleton = false;
			    ap.crownLayerStep = 0;
			    treeseg::Analysis an = treeseg::analyzeTrees(xyz.data(), m, tid.data(), cls.data(), ap);
			    for (auto& g : an.trees)
				    if (g.info.id == s.id)
				    {
					    s.geom = g;
					    s.hasGeom = true;
				    }
		    }
	    },
	    err);
	for (const QString& l : QString::fromStdString(log).split('\n', Qt::SkipEmptyParts))
		m_app->dispToConsole("[TreeSeg] " + l);
	if (!ok)
	{
		updateInfo("Prepočet zlyhal alebo bol zrušený. " + err);
		return false;
	}

	// apply the new stem / crown classes (TreeID stays as it is)
	Change c;
	size_t noStem = 0, nStem = 0, nCrown = 0;
	beginChange(c, QString("%1 (%2 %3)").arg(redetect ? "Kmene prepočítané" : "Parametre prepočítané").arg(subs.size()).arg(subs.size() == 1 ? "strom" : "stromov"));
	for (Sub& s : subs)
	{
		if (!redetect)
			continue;
		noStem += !s.sr.stemFound;
		for (size_t q = 0; q < s.idx.size(); ++q)
		{
			if (!s.isTree[q])
				continue;
			const unsigned i = s.idx[q];
			if (!s.sr.stemFound)
				continue;
			(s.sr.cls[q] == treeseg::CLS_STEM ? nStem : nCrown)++;
			if (m_sfCls && clsAt(i) != s.sr.cls[q])
			{
				record(c, i);
				m_sfCls->setValue(i, ScalarType(s.sr.cls[q]));
			}
		}
	}
	// parameters and quality flags of these trees
	for (Sub& s : subs)
	{
		m_dirty.erase(s.id);
		if (!s.hasGeom)
		{
			m_geom.erase(s.id);
			continue;
		}
		Geom g;
		g.height = s.geom.info.height;
		g.dbh = s.geom.info.dbh;
		g.dbhC = CCVector3d(s.geom.info.dbhX, s.geom.info.dbhY, s.geom.info.dbhZ);
		for (auto& a : s.geom.axis)
			g.axis.emplace_back(a[0], a[1], a[2]);
		m_geom[s.id] = g;
		// "edge of the data" needs the whole cloud: keep the flag from the last full check
		uint32_t q = s.geom.info.qc & ~uint32_t(treeseg::QC_EDGE);
		auto old = m_qc.find(s.id);
		if (old != m_qc.end())
			q |= old->second & treeseg::QC_EDGE;
		m_qc[s.id] = q;
	}
	m_qcValid = m_dirty.empty();
	QString msg = c.what;
	if (redetect && subs.size() == 1 && !noStem)
		msg += QString(": kmeň %1 b., koruna %2 b.").arg(nStem).arg(nCrown);
	if (noStem)
		msg += QString(", bez nájdeného kmeňa: %1 (triedy ponechané)").arg(noStem);
	c.what = msg;
	if (!c.idx.empty())
		commit(c, false); // logs the message
	else
	{
		updateColors();
		updateLabels();
		m_app->dispToConsole("[TreeSeg] " + msg);
	}
	updatePreview();
	updateInfo(msg);
	refresh();
	return true;
}

void TreeEditTool::updatePreview()
{
	if (!m_axisLine || !m_dbhCircle)
		return;
	auto setLine = [](ccPolyline* l, const std::vector<CCVector3>& pts, bool closed) {
		auto* v = static_cast<ccPointCloud*>(l->getAssociatedCloud());
		v->clear();
		l->clear();
		if (pts.size() < 2 || !v->reserve(unsigned(pts.size())) || !l->reserve(unsigned(pts.size())))
		{
			l->setVisible(false);
			return;
		}
		for (auto& P : pts)
			v->addPoint(P);
		l->addPointIndex(0, unsigned(pts.size()));
		l->setClosed(closed);
		v->invalidateBoundingBox();
		l->invalidateBoundingBox();
		l->setVisible(true);
	};
	std::vector<CCVector3> axis, circle;
	auto it = m_geom.find(m_active);
	if (m_showStem->isChecked() && it != m_geom.end() && !m_dirty.count(m_active))
	{
		const Geom& g = it->second;
		for (auto& a : g.axis)
			axis.emplace_back(PointCoordinateType(a.x), PointCoordinateType(a.y), PointCoordinateType(a.z));
		if (g.dbh > 0)
			for (int k = 0; k < 48; ++k)
			{
				double t = 6.283185307179586 * k / 48;
				circle.emplace_back(PointCoordinateType(g.dbhC.x + 0.5 * g.dbh * std::cos(t)), PointCoordinateType(g.dbhC.y + 0.5 * g.dbh * std::sin(t)),
				                    PointCoordinateType(g.dbhC.z));
			}
	}
	setLine(m_axisLine, axis, false);
	setLine(m_dbhCircle, circle, true);
}

// ------------------------------------------------------------------ reviewed trees

static const char* kReviewedKey = "TreeSeg.ReviewedTrees";

void TreeEditTool::loadReviewed()
{
	m_reviewed.clear();
	if (!m_cloud)
		return;
	for (const QString& t : m_cloud->getMetaData(kReviewedKey).toString().split(',', Qt::SkipEmptyParts))
	{
		bool ok = false;
		int id = t.trimmed().toInt(&ok);
		if (ok && id > 0)
			m_reviewed.insert(id);
	}
}

void TreeEditTool::saveReviewed()
{
	if (!m_cloud)
		return;
	QStringList l;
	for (int id : m_reviewed)
		l << QString::number(id);
	if (l.isEmpty())
		m_cloud->removeMetaData(kReviewedKey);
	else
		m_cloud->setMetaData(kReviewedKey, l.join(','));
}

void TreeEditTool::toggleReviewed()
{
	if (m_active <= 0 || !m_trees.count(m_active))
	{
		updateInfo("Najprv vyber strom.");
		return;
	}
	const bool on = !m_reviewed.count(m_active);
	if (on)
		m_reviewed.insert(m_active);
	else
		m_reviewed.erase(m_active);
	saveReviewed();
	updateLabels();
	updateInfo(QString("Strom %1 %2").arg(m_active).arg(on ? "označený ako skontrolovaný." : "už nie je označený ako skontrolovaný."));
	refresh();
}

// ------------------------------------------------------------------ reference data

QString TreeEditTool::referenceDir()
{
	const QString def = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation) + "/TreeSeg referencia";
	const QString d = QSettings().value("qTreeSegEditor/referenceDir").toString();
	return d.isEmpty() ? def : d;
}

void TreeEditTool::chooseReferenceDir()
{
	QDir().mkpath(referenceDir());
	const QString d = QFileDialog::getExistingDirectory(this, "Priečinok referenčných dát TreeSeg", referenceDir());
	if (!d.isEmpty())
		QSettings().setValue("qTreeSegEditor/referenceDir", d);
}

bool TreeEditTool::saveReference(size_t edits, size_t trees)
{
	ccPointCloud* pc = m_cloud;
	if (!pc || pc->size() == 0)
		return false;
	const QString dir = referenceDir();
	if (!QDir().mkpath(dir))
	{
		m_app->dispToConsole("[TreeSeg] Referencia: priečinok sa nedá vytvoriť: " + QDir::toNativeSeparators(dir), ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return false;
	}

	// file name: <file / folder above the cloud>_<cloud>_<points> (a crop of the same cloud gets its own file)
	QString name = pc->getName();
	if (ccHObject* parent = pc->getParent())
		if (parent->getParent() && !parent->getName().isEmpty() && parent->getName() != name)
		{
			// CloudCompare names the file group "p1a.laz (E:/data/zahorska)"
			QString file = parent->getName();
			file.remove(QRegularExpression(R"(\s*\([^()]*\)\s*$)"));
			const QString stem = QFileInfo(file).completeBaseName();
			if (!name.startsWith(stem)) // "p1a.laz" + cloud "p1a" -> just "p1a"
				name = stem + "_" + name;
		}
	name.replace(QRegularExpression(R"([\\/:*?"<>|\s]+)"), "_");
	if (name.isEmpty())
		name = "mracno";
	name = name.left(80) + "_" + QString::number(pc->size());
	const QString base = QDir(dir).filePath(name);

	// LAZ (all scalar fields as extra bytes), else CloudCompare BIN
	QString file = base + ".laz";
	FileIOFilter::Shared filter = FileIOFilter::FindBestFilterForExtension("laz");
	if (!filter)
	{
		file = base + ".bin";
		filter = FileIOFilter::FindBestFilterForExtension("bin");
	}
	FileIOFilter::SaveParameters sp;
	sp.alwaysDisplaySaveDialog = false;
	sp.parentWidget = m_app->getMainWindow();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const CC_FILE_ERROR se = filter ? FileIOFilter::SaveToFile(pc, file, sp, filter) : CC_FERR_UNKNOWN_FILE;
	QApplication::restoreOverrideCursor();
	if (se != CC_FERR_NO_ERROR)
	{
		m_app->dispToConsole("[TreeSeg] Referencia sa nepodarila uložiť: " + QDir::toNativeSeparators(file), ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return false;
	}

	// JSON next to it: which trees were checked, how many sessions / edits, coordinates
	QJsonObject prev;
	{
		QFile f(base + ".json");
		if (f.open(QIODevice::ReadOnly))
			prev = QJsonDocument::fromJson(f.readAll()).object();
	}
	QJsonObject j;
	j["format"] = "TreeSeg reference 1";
	j["cloud"] = pc->getName();
	if (pc->getParent())
		j["parent"] = pc->getParent()->getName();
	j["points"] = double(pc->size());
	j["file"] = QFileInfo(file).fileName();
	j["saved"] = QDateTime::currentDateTime().toString(Qt::ISODate);
	j["firstSaved"] = prev.contains("firstSaved") ? prev.value("firstSaved") : j.value("saved");
	j["plugin"] = "TreeSeg " + slamkit::buildInfo();
	j["profile"] = slamkit::profileNames().value(slamkit::jobProfile(pc));
	const CCVector3d sh = pc->getGlobalShift();
	j["globalShift"] = QJsonArray{sh.x, sh.y, sh.z};
	j["globalScale"] = pc->getGlobalScale();
	j["trees"] = double(trees);
	QJsonArray rev;
	for (int id : m_reviewed)
		rev.append(id);
	j["reviewed"] = rev;
	j["reviewedCount"] = rev.size();
	j["edits"] = double(edits);
	j["editsTotal"] = prev.value("editsTotal").toDouble() + double(edits);
	j["sessions"] = prev.value("sessions").toInt() + 1;
	QJsonArray fields;
	for (unsigned k = 0; k < pc->getNumberOfScalarFields(); ++k)
		fields.append(QString::fromStdString(std::string(pc->getScalarFieldName(int(k))))); // const char* (alpha) or std::string (beta)
	j["fields"] = fields;
	j["classes"] = QJsonObject{{"TreeClass", "0 nezaradené, 1 terén, 2 podrast, 3 kmeň, 4 koruna"}};
	{
		QFile f(base + ".json");
		if (f.open(QIODevice::WriteOnly | QIODevice::Truncate))
			f.write(QJsonDocument(j).toJson(QJsonDocument::Indented));
	}
	m_app->dispToConsole(QString("[TreeSeg] Referenčné dáta uložené: %1 (%2 stromov, %3 skontrolovaných)")
	                         .arg(QDir::toNativeSeparators(file))
	                         .arg(trees)
	                         .arg(rev.size()));
	return true;
}

// ------------------------------------------------------------------ stem and crown of the active tree again

void TreeEditTool::resegment()
{
	if (m_active <= 0 || !m_trees.count(m_active))
	{
		updateInfo("Kmeň a koruna znova: najprv vyber strom.");
		return;
	}
	TreeSegDialog dlg(m_app->getMainWindow());
	dlg.setRegionMode(QString("Kmeň a koruna znova – strom %1 (%2 bodov)").arg(m_active).arg(m_trees[m_active].idx.size()));
	if (dlg.exec() != QDialog::Accepted)
		return;
	const treeseg::Params p = dlg.params();
	recomputeTrees({m_active}, true, &p);
}
