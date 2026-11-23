#include "TreeEditTool.h"
#include "TreeSegCore.h"
#include "TreeSegUtils.h"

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

// Qt
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QMainWindow>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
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
	auto* b = new QToolButton;
	b->setText(text);
	b->setToolTip(tip);
	b->setCheckable(true);
	b->setToolButtonStyle(Qt::ToolButtonTextOnly);
	b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
	return b;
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
		int state; // 0 normal, 1 active, 2 flagged by QC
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
		const ccColor::Rgba white(255, 255, 255, 255), yellow(255, 255, 0, 255), red(255, 80, 80, 255);
		for (const Item& it : items)
		{
			CCVector3d Q;
			bool inside = false;
			cam.project(it.P, Q, &inside);
			if (!inside)
				continue;
			const ccColor::Rgba& c = it.state == 1 ? yellow : (it.state == 2 ? red : white);
			context.display->displayText(QString::number(it.id), int(Q.x), int(Q.y), ccGenericGLDisplay::ALIGN_HMIDDLE | ccGenericGLDisplay::ALIGN_VMIDDLE, 0.55f,
			                             &c, &font);
		}
	}
};

TreeEditTool::TreeEditTool(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle("Editor stromov");

	m_info = new QLabel;
	QFont f = m_info->font();
	f.setBold(true);
	m_info->setFont(f);
	m_qcInfo = new QLabel;
	m_qcInfo->setWordWrap(true);
	m_qcInfo->setStyleSheet("color: #d03030;");
	m_btnNextQc = button("Ďalší podozrivý", "Prejsť na ďalší strom, ktorý kontrola kvality označila (zoradené podľa závažnosti)");
	auto* recalcQc = button("Prepočítať", "Znova spustiť kontrolu kvality (po úpravách)");
	m_showNumbers = new QCheckBox("Čísla stromov v 3D");
	m_showNumbers->setChecked(true);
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
	m_status = new QLabel;
	m_status->setWordWrap(true);
	m_status->setMinimumWidth(260);
	QFont sf = m_status->font();
	sf.setPointSizeF(sf.pointSizeF() * 0.9);
	m_status->setFont(sf);

	auto* prev = button("◀", "Predchádzajúci strom (PageUp)");
	auto* next = button("▶", "Ďalší strom (PageDown)");
	auto* zoom = button("Priblížiť", "Priblížiť na aktívny strom");
	prev->setMaximumWidth(36);
	next->setMaximumWidth(36);

	m_view = new QComboBox;
	m_view->addItems({"Všetko", "Len stromy", "Len aktívny strom", "Aktívny strom + susedia", "Aktívny strom + okolie"});
	m_view->setToolTip("Ktoré body sú zobrazené. Polygón mení len zobrazené body.\n"
	                   "Okolie: všetky body do zadanej vzdialenosti od aktívneho stromu (aj nepriradené a podrast, bez terénu) –\n"
	                   "napr. na doplnenie chýbajúcej časti koruny polygónom a tlačidlom → Aktívny.");
	m_surround = new QDoubleSpinBox;
	m_surround->setRange(0.5, 50.0);
	m_surround->setDecimals(1);
	m_surround->setSingleStep(1.0);
	m_surround->setValue(5.0);
	m_surround->setSuffix(" m");
	m_surround->setToolTip("Šírka okolia okolo aktívneho stromu");
	m_surround->setEnabled(false);

	m_btnPick = modeButton("Vybrať", "Klik na bod stromu = aktívny strom");
	m_btnPoly = modeButton("Polygón", "Ľavý klik = bod polygónu, pravý klik = uzavrieť (Esc = zrušiť). Kamera je počas kreslenia zamknutá.");
	m_btnMerge = modeButton("Pripojiť", "Klik na iný strom ho pripojí k aktívnemu stromu");
	auto* modes = new QButtonGroup(this);
	modes->setExclusive(true);
	modes->addButton(m_btnPick);
	modes->addButton(m_btnPoly);
	modes->addButton(m_btnMerge);

	m_btnToActive = button("→ Aktívny", "Body v polygóne priradiť aktívnemu stromu");
	m_btnToNew = button("→ Nový strom", "Z bodov v polygóne vytvoriť nový strom");
	m_btnToUnder = button("→ Podrast", "Body v polygóne preradiť do podrastu");

	m_splitParts = new QSpinBox;
	m_splitParts->setRange(0, 20);
	m_splitParts->setSpecialValueText("auto");
	m_splitParts->setToolTip("Počet častí (auto = citlivejšia detekcia kmeňov)");
	auto* split = button("Rozdeliť", "Automaticky rozdeliť aktívny strom");
	auto* renum = button("Prečíslovať…", "Prečíslovať všetky stromy podľa polohy");
	auto* delTree = button("Zrušiť strom", "Aktívny strom prestane byť stromom: body budú nezaradené (TreeID 0, TreeClass 0), nie podrast.\n"
	                                      "Napr. stĺp, budova alebo iný objekt, ktorý nie je strom ani podrast.");
	m_btnUndo = button("Späť", "Vrátiť poslednú úpravu");
	auto* done = button("Hotovo", "Ukončiť editor (úpravy zostanú v TreeID)");

	auto line = [&]() {
		auto* l = new QFrame;
		l->setFrameShape(QFrame::HLine);
		l->setFrameShadow(QFrame::Sunken);
		return l;
	};

	auto* nav = new QHBoxLayout;
	nav->addWidget(prev);
	nav->addWidget(next);
	nav->addWidget(zoom, 1);
	auto* view = new QHBoxLayout;
	view->addWidget(new QLabel("Zobraziť:"));
	view->addWidget(m_view, 1);
	view->addWidget(m_surround);
	auto* mode = new QHBoxLayout;
	mode->addWidget(m_btnPick);
	mode->addWidget(m_btnPoly);
	mode->addWidget(m_btnMerge);
	auto* poly = new QHBoxLayout;
	poly->addWidget(m_btnToActive);
	poly->addWidget(m_btnToNew);
	poly->addWidget(m_btnToUnder);
	auto* more = new QHBoxLayout;
	more->addWidget(split);
	more->addWidget(m_splitParts);
	more->addWidget(delTree);
	more->addStretch();
	more->addWidget(renum);
	auto* end = new QHBoxLayout;
	end->addWidget(m_btnUndo);
	end->addStretch();
	end->addWidget(done);

	auto* qcRow = new QHBoxLayout;
	qcRow->addWidget(m_btnNextQc, 1);
	qcRow->addWidget(recalcQc);
	auto* hRow = new QHBoxLayout;
	hRow->addWidget(m_hLimit);
	hRow->addWidget(m_hFrom);
	hRow->addWidget(new QLabel("–"));
	hRow->addWidget(m_hTo);

	auto* v = new QVBoxLayout(this);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(5);
	v->addWidget(m_info);
	v->addWidget(m_qcInfo);
	v->addLayout(nav);
	v->addLayout(view);
	v->addWidget(m_showNumbers);
	v->addLayout(qcRow);
	v->addWidget(line());
	v->addLayout(mode);
	v->addLayout(poly);
	v->addLayout(hRow);
	v->addWidget(line());
	v->addLayout(more);
	v->addLayout(end);
	v->addWidget(m_status);

	connect(prev, &QPushButton::clicked, this, [this]() { stepActive(-1); });
	connect(next, &QPushButton::clicked, this, [this]() { stepActive(+1); });
	connect(zoom, &QPushButton::clicked, this, &TreeEditTool::zoomToActive);
	connect(m_view, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int v) {
		m_surround->setEnabled(v == VIEW_SURROUNDING);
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
	connect(m_btnToUnder, &QPushButton::clicked, this, [this]() { assignPolygon(0); });
	connect(split, &QPushButton::clicked, this, &TreeEditTool::autoSplit);
	connect(delTree, &QPushButton::clicked, this, &TreeEditTool::deleteActiveTree);
	connect(m_btnNextQc, &QPushButton::clicked, this, &TreeEditTool::nextSuspicious);
	connect(recalcQc, &QPushButton::clicked, this, [this]() {
		if (computeQC())
		{
			updateLabels();
			updateInfo(QString());
			refresh();
		}
	});
	connect(m_showNumbers, &QCheckBox::toggled, this, [this](bool on) {
		if (m_labels)
			m_labels->enabledLabels = on;
		refresh();
	});
	connect(renum, &QPushButton::clicked, this, &TreeEditTool::renumber);
	connect(m_btnUndo, &QPushButton::clicked, this, &TreeEditTool::undo);
	connect(done, &QPushButton::clicked, this, [this]() { stop(true); });

	addOverriddenShortcut(Qt::Key_Escape);
	addOverriddenShortcut(Qt::Key_PageUp);
	addOverriddenShortcut(Qt::Key_PageDown);
	connect(this, &ccOverlayDialog::shortcutTriggered, this, &TreeEditTool::onShortcut);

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
}

TreeEditTool::~TreeEditTool()
{
	delete m_poly; // owns the vertices
	delete m_labels;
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
	connect(em, &ccGLWindowSignalEmitter::itemPicked, this, &TreeEditTool::onItemPicked);
	connect(em, &ccGLWindowSignalEmitter::leftButtonClicked, this, &TreeEditTool::onLeftClick);
	connect(em, &ccGLWindowSignalEmitter::rightButtonClicked, this, &TreeEditTool::onRightClick);
	connect(em, &ccGLWindowSignalEmitter::mouseMoved, this, &TreeEditTool::onMouseMoved);

	m_associatedWin->setUnclosable(true);
	m_associatedWin->addToOwnDB(m_poly);
	m_associatedWin->addToOwnDB(m_labels);
	clearPolygon();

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
	if (m_associatedWin)
	{
		m_associatedWin->signalEmitter()->disconnect(this);
		m_associatedWin->doReleaseMouse();
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->removeFromOwnDB(m_poly);
		m_associatedWin->removeFromOwnDB(m_labels);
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
	}
	m_undo.clear();
	m_trees.clear();
	m_qc.clear();
	m_qcValid = false;
	std::vector<float>().swap(m_hag);
	if (m_labels)
		m_labels->items.clear();
	if (m_app)
		m_app->refreshAll();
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
	double bx0 = 0, by0 = 0, bx1 = 0, by1 = 0;
	if (view == VIEW_SURROUNDING)
	{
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
			v = P->x >= bx0 && P->x <= bx1 && P->y >= by0 && P->y <= by1 && clsAt(i) != treeseg::CLS_GROUND;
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
		int state = (id == m_active) ? 1 : ((m_qcValid && m_qc.count(id) && treeseg::qcNeedsReview(m_qc[id])) ? 2 : 0);
		m_labels->items.push_back({CCVector3(PointCoordinateType(T.topX), PointCoordinateType(T.topY), PointCoordinateType(T.maxZ + 0.5)), id, state});
	}
}

void TreeEditTool::updateInfo(const QString& msg)
{
	if (m_active > 0 && m_trees.count(m_active))
	{
		const TreeStat& T = m_trees[m_active];
		m_info->setText(QString("Strom %1   ·   výška ~%2 m   ·   %3 bodov").arg(m_active).arg(T.maxZ - T.minZ, 0, 'f', 1).arg(T.idx.size()));
	}
	else
		m_info->setText(QString("Žiadny aktívny strom (%1 stromov)").arg(m_trees.size()));
	if (!msg.isNull())
		m_status->setText(msg);
	{
		int nFlagged = 0;
		for (auto& kv : m_qc)
			nFlagged += treeseg::qcNeedsReview(kv.second);
		uint32_t f = (m_active > 0 && m_qc.count(m_active)) ? m_qc[m_active] : 0;
		QString t;
		if (!m_qcValid)
			t = "Kontrola kvality nie je aktuálna – stlač Prepočítať.";
		else if (f)
			t = "⚠ " + qcText(f);
		m_qcInfo->setText(t);
		m_qcInfo->setVisible(!t.isEmpty());
		m_btnNextQc->setText(m_qcValid ? QString("Ďalší podozrivý (%1)").arg(nFlagged) : QString("Ďalší podozrivý"));
	}
	bool ready = polygonReady();
	m_btnToActive->setEnabled(ready && m_active > 0);
	m_btnToNew->setEnabled(ready);
	m_btnToUnder->setEnabled(ready);
	m_btnUndo->setEnabled(!m_undo.empty());
	m_btnUndo->setText(m_undo.empty() ? "Späť" : QString("Späť (%1)").arg(m_undo.size()));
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
	if (!m_associatedWin)
		return;
	if (m == MODE_POLYGON)
	{
		m_associatedWin->setPickingMode(ccGLWindowInterface::NO_PICKING);
		m_associatedWin->setInteractionMode(ccGLWindowInterface::INTERACT_SEND_ALL_SIGNALS);
		m_associatedWin->displayNewMessage("Polygón: ľavý klik = bod, pravý klik = uzavrieť, Esc = zrušiť", ccGLWindowInterface::UPPER_CENTER_MESSAGE,
		                                   false, 3600, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		updateInfo("Nakresli polygón. Kamera je zamknutá – na otáčanie prepni na 'Vybrať'.");
	}
	else
	{
		m_associatedWin->doReleaseMouse();
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
		m_associatedWin->setPickingMode(ccGLWindowInterface::POINT_PICKING);
		m_associatedWin->displayNewMessage(m == MODE_PICK ? "Editor stromov: klik = výber stromu" : "Editor stromov: klik na strom = pripojiť k aktívnemu",
		                                   ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 3600, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		updateInfo(m == MODE_PICK ? "Klikni na strom." : QString("Klikni na strom, ktorý sa má pripojiť k stromu %1.").arg(m_active));
	}
	m_associatedWin->redraw(true, false);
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
	updateInfo(QString("Polygón hotový – priraď body: aktívnemu stromu %1, novému stromu alebo podrastu.").arg(m_active));
}

void TreeEditTool::onShortcut(int key)
{
	switch (key)
	{
	case Qt::Key_Escape:
		clearPolygon();
		updateInfo("Polygón zrušený.");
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

// ------------------------------------------------------------------ edits

void TreeEditTool::beginChange(Change& c, const QString& what)
{
	c.what = what;
	c.oldActive = m_active;
}

void TreeEditTool::record(Change& c, unsigned i)
{
	c.idx.push_back(i);
	c.oldId.push_back(m_sfId->getValue(i));
	c.oldCls.push_back(m_sfCls ? m_sfCls->getValue(i) : 0.f);
}

void TreeEditTool::commit(Change& c)
{
	if (c.idx.empty())
	{
		updateInfo("Nič sa nezmenilo.");
		return;
	}
	QString what = c.what;
	size_t cnt = c.idx.size();
	m_undo.push_back(std::move(c));
	m_qcValid = false;
	m_sfId->computeMinAndMax();
	if (m_sfCls)
		m_sfCls->computeMinAndMax();
	rebuildStats();
	updateColors();
	updateVisibility();
	updateInfo(QString("%1 (%2 bodov)").arg(what).arg(cnt));
	m_app->dispToConsole("[TreeSeg] " + what);
	refresh();
}

void TreeEditTool::assignPolygon(int target)
{
	if (!polygonReady() || !m_associatedWin)
		return;
	ccGLCameraParameters camera;
	m_associatedWin->getGLCameraParameters(camera);
	const double half_w = camera.viewport[2] / 2.0, half_h = camera.viewport[3] / 2.0;
	std::vector<CCVector2> poly;
	for (unsigned k = 0; k < m_polyVertices->size(); ++k)
	{
		const CCVector3* v = m_polyVertices->getPoint(k);
		poly.emplace_back(v->x, v->y);
	}
	const unsigned n = m_cloud->size();
	const auto& vis = m_cloud->getTheVisibilityArray();
	const bool useH = m_hLimit->isChecked() && m_hag.size() == n;
	const float hFrom = float(m_hFrom->value()), hTo = float(m_hTo->value());
	std::vector<char> inside(n, 0);
	{
		unsigned th = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
		std::vector<std::thread> pool;
		unsigned chunk = (n + th - 1) / th;
		for (unsigned t = 0; t < th; ++t)
			pool.emplace_back([&, t]() {
				unsigned b = t * chunk, e = std::min(n, b + chunk);
				for (unsigned i = b; i < e; ++i)
				{
					if (!vis.empty() && vis[i] != CCCoreLib::POINT_VISIBLE)
						continue;
					if (useH && (m_hag[i] < hFrom || m_hag[i] > hTo))
						continue;
					CCVector3d Q;
					bool inFrustum = false;
					camera.project(*m_cloud->getPoint(i), Q, &inFrustum);
					if (!inFrustum)
						continue;
					CCVector2 p(PointCoordinateType(Q.x - half_w), PointCoordinateType(Q.y - half_h));
					if (CCCoreLib::ManualSegmentationTools::isPointInsidePoly(p, poly))
						inside[i] = 1;
				}
			});
		for (auto& t : pool)
			t.join();
	}
	int newId = target;
	QString what;
	if (target < 0)
	{
		newId = (m_trees.empty() ? 0 : m_trees.rbegin()->first) + 1;
		what = QString("Nový strom %1").arg(newId);
	}
	else if (target == 0)
		what = "Body preradené do podrastu";
	else
		what = QString("Body priradené stromu %1").arg(target);

	Change c;
	beginChange(c, what);
	for (unsigned i = 0; i < n; ++i)
	{
		if (!inside[i])
			continue;
		int k = clsAt(i);
		if (k == treeseg::CLS_GROUND)
			continue; // terrain is never changed by the polygon
		int id = idAt(i);
		if (newId > 0)
		{
			if (id == newId)
				continue;
			record(c, i);
			m_sfId->setValue(i, ScalarType(newId));
			if (m_sfCls && (k == treeseg::CLS_UNDERSTORY || k == treeseg::CLS_UNCLASSIFIED))
				m_sfCls->setValue(i, ScalarType(treeseg::CLS_CROWN));
		}
		else
		{
			if (id == 0 && k == treeseg::CLS_UNDERSTORY)
				continue;
			record(c, i);
			m_sfId->setValue(i, 0);
			if (m_sfCls)
				m_sfCls->setValue(i, ScalarType(treeseg::CLS_UNDERSTORY));
		}
	}
	clearPolygon();
	if (target < 0 && !c.idx.empty())
		m_active = newId;
	commit(c);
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
	commit(c);
}

void TreeEditTool::undo()
{
	if (m_undo.empty())
		return;
	Change c = std::move(m_undo.back());
	m_undo.pop_back();
	for (size_t k = 0; k < c.idx.size(); ++k)
	{
		m_sfId->setValue(c.idx[k], c.oldId[k]);
		if (m_sfCls)
			m_sfCls->setValue(c.idx[k], c.oldCls[k]);
	}
	m_active = c.oldActive;
	m_qcValid = false;
	m_sfId->computeMinAndMax();
	if (m_sfCls)
		m_sfCls->computeMinAndMax();
	rebuildStats();
	updateColors();
	updateVisibility();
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
	int flagged = 0;
	for (auto& g : an.trees)
	{
		m_qc[g.info.id] = g.info.qc;
		flagged += treeseg::qcNeedsReview(g.info.qc);
	}
	m_qcValid = true;
	m_app->dispToConsole(QString("[TreeSeg] Kontrola kvality: %1 z %2 stromov na kontrolu").arg(flagged).arg(an.trees.size()));
	return true;
}

void TreeEditTool::nextSuspicious()
{
	if (!m_qcValid && !computeQC())
		return;
	std::vector<std::pair<int, int>> list; // (-severity, id)
	for (auto& kv : m_qc)
		if (treeseg::qcNeedsReview(kv.second) && m_trees.count(kv.first))
			list.push_back({-treeseg::qcSeverity(kv.second), kv.first});
	if (list.empty())
	{
		updateInfo("Kontrola kvality nenašla žiadne podozrivé stromy.");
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
