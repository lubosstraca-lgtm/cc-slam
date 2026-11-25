#include "EdgeTool.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccGLWindowSignalEmitter.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>

// Qt
#include <QApplication>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QButtonGroup>
#include <QPushButton>
#include <QRadioButton>
#include <QSettings>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace
{
const char* kGroup = "qSlamNormals/EdgeTool";

//! the depth-buffer read under the cursor is protected in ccGLWindowInterface: a pointer to it can
//! legally be formed through a derived class (never instantiated) and then called on any window
struct GLWinAccess : ccGLWindowInterface
{
	static auto click3DPos()
	{
		return &GLWinAccess::getClick3DPos;
	}
};

QString tag()
{
	return QStringLiteral("[Hrany] ");
}

QString errorSk(const std::string& e)
{
	if (e == "planes nearly parallel")
		return "Roviny sú takmer rovnobežné (alebo obe kliknutia padli na tú istú rovinu) – klikni na inú plochu, ďalej od hrany.";
	if (e == "no points near the line" || e == "planes do not meet")
		return "Roviny sa nestretávajú – pri priesečníku nemajú body (napr. dve vzdialené steny). Skús iné plochy.";
	if (e == "only pieces shorter than the minimum length")
		return "Spoločný úsek rovín je kratší ako 10 cm.";
	if (e == "plane too small")
		return "Z kliknutého bodu sa nedala vytvoriť rovina (malá alebo členitá plocha) – klikni na rovnú časť plochy.";
	if (e == "seed has no normal")
		return "Kliknutý bod nemá normálu.";
	return QString::fromStdString(e);
}
} // namespace

EdgeTool::EdgeTool(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle("Hrana z dvoch rovín");

	m_info = new QLabel;
	m_info->setWordWrap(true);
	m_info->setMinimumWidth(280);

	auto spin = [](double lo, double hi, double val, int dec, double stepv, const QString& suffix, const QString& tip) {
		auto* s = new QDoubleSpinBox;
		s->setRange(lo, hi);
		s->setDecimals(dec);
		s->setSingleStep(stepv);
		s->setValue(val);
		s->setSuffix(suffix);
		s->setToolTip(tip);
		return s;
	};
	m_angle = spin(1, 45, 10, 0, 1, " °", "Bod patrí rovine, ak jeho normála zviera s normálou roviny menší uhol");
	m_dist = spin(0.2, 20, 2, 1, 0.5, " cm", "Bod patrí rovine, ak je od nej bližšie ako táto hodnota");
	m_range = spin(0, 500, 0, 1, 1, " m", "Rovina sa rozrastá len do tejto vzdialenosti od kliknutého bodu\n"
	                                     "(napr. pri dlhej alebo mierne zakrivenej stene). 0 = bez obmedzenia.");
	m_range->setSpecialValueText("bez limitu");
	m_gap = spin(0, 20, 0.3, 2, 0.1, " m", "Medzery v hrane (chýbajúce body jednej z rovín) do tejto dĺžky sa premostia,\n"
	                                       "dlhšie (napr. dvere) hranu rozdelia");
	m_split = new QCheckBox("Rozdeliť hranu pri otvoroch");
	m_split->setChecked(true);
	m_keepFirst = new QCheckBox("Ponechať prvú rovinu (hrana) / podlahu a strop (útvar)");
	m_showPlanes = new QCheckBox("Zobraziť roviny");
	m_showPlanes->setChecked(true);

	m_modeStraight = new QRadioButton("Priamka – priesečník celých rovín");
	m_modeStraight->setToolTip("Každá plocha sa nahradí jednou rovinou, hrana je ich priesečník: jedna úsečka (alebo viac, ak ju prerušia\n"
	                           "otvory). Najpresnejšie pre rovné steny a podlahy.");
	m_modeTraced = new QRadioButton("Lomená – sleduje skutočný tvar hrany");
	m_modeTraced->setToolTip("Plochy sa rozrastú aj po prehnutej/zvlnenej časti a hrana sa zmeria v krokoch pozdĺž priesečníka\n"
	                         "(lokálne roviny pri hrane). Vrchol pribudne tam, kde sa skutočná hrana odkloní viac ako o toleranciu.");
	auto* modeGroup = new QButtonGroup(this);
	modeGroup->addButton(m_modeStraight);
	modeGroup->addButton(m_modeTraced);
	m_modeStraight->setChecked(true);
	m_tol = spin(0, 50, 2, 1, 0.5, " cm", "Vrchol sa pridá tam, kde sa skutočná hrana odchyľuje od lomenej čiary viac ako o túto hodnotu.\n"
	                                     "0 = vrchol v každom kroku merania.");
	m_stepLen = spin(5, 200, 25, 0, 5, " cm", "Vzdialenosť meraní pozdĺž hrany = najkratšia možná strana lomenej čiary");
	auto updateMode = [this]() {
		m_tol->setEnabled(m_modeTraced->isChecked());
		m_stepLen->setEnabled(m_modeTraced->isChecked());
	};
	connect(m_modeTraced, &QRadioButton::toggled, this, updateMode);
	connect(m_modeTraced, &QRadioButton::toggled, this, [this](bool) {
		if (m_processing)
			resetPicks(false); // planes are grown differently in the two modes
	});

	m_cursorOn = new QCheckBox("3D kurzor prichytený na mračno");
	m_cursorOn->setChecked(true);
	m_cursorInfo = new QLabel;
	m_cursorInfo->setWordWrap(true);
	{
		QFont f = m_cursorInfo->font();
		f.setPointSizeF(f.pointSizeF() * 0.9);
		m_cursorInfo->setFont(f);
	}
	m_cursorTimer = new QTimer(this);
	m_cursorTimer->setSingleShot(true);
	m_cursorTimer->setInterval(15);
	connect(m_cursorTimer, &QTimer::timeout, this, &EdgeTool::updateCursor);
	connect(m_cursorOn, &QCheckBox::toggled, this, [this](bool on) {
		if (!on)
			hideCursor();
	});

	m_toolEdge = new QRadioButton("Hrana z 2 rovín");
	m_toolEdge->setToolTip("Klik na prvú a druhú rovinu → ich priesečník");
	m_toolShape = new QRadioButton("Útvar z viacerých rovín");
	m_toolShape->setToolTip("Klikni podlahu (a strop) a bočné roviny okolo objektu (napr. 4 steny stĺpa), potom Enter:\n"
	                        "rohy = priesečníky susedných bočných rovín s podlahou/stropom → uzavretý obrys, so stropom hranol.");
	auto* toolGroup = new QButtonGroup(this);
	toolGroup->addButton(m_toolEdge);
	toolGroup->addButton(m_toolShape);
	m_toolEdge->setChecked(true);
	connect(m_toolShape, &QRadioButton::toggled, this, [this](bool) { onToolChanged(); });

	m_clickOrder = new QCheckBox("Poradie strán podľa klikania (nekonvexný tvar)");
	m_clickOrder->setToolTip("Inak sa bočné roviny zoradia automaticky dookola stredu (stačí pre stĺpy a konvexné miestnosti).\n"
	                         "Pri tvare L a pod. klikaj steny postupne dookola a zapni túto voľbu.");
	auto* btnClose = new QPushButton("Uzavrieť útvar (Enter)");
	auto* btnRemove = new QPushButton("Odobrať rovinu");
	btnRemove->setToolTip("Odobrať naposledy pridanú rovinu (Backspace)");
	connect(btnClose, &QPushButton::clicked, this, &EdgeTool::closeShape);
	connect(btnRemove, &QPushButton::clicked, this, &EdgeTool::removeLastShapePlane);
	m_shapePanel = new QWidget;
	{
		auto* sv = new QVBoxLayout(m_shapePanel);
		sv->setContentsMargins(0, 0, 0, 0);
		sv->addWidget(m_clickOrder);
		auto* sb = new QHBoxLayout;
		sb->addWidget(btnClose);
		sb->addWidget(btnRemove);
		sv->addLayout(sb);
	}

	auto* modeBox = new QVBoxLayout;
	modeBox->setSpacing(2);
	modeBox->addWidget(m_modeStraight);
	modeBox->addWidget(m_modeTraced);
	auto* traceForm = new QFormLayout;
	traceForm->setContentsMargins(18, 0, 0, 0);
	traceForm->addRow("Tolerancia zlomu:", m_tol);
	traceForm->addRow("Krok merania:", m_stepLen);
	modeBox->addLayout(traceForm);

	auto* form = new QFormLayout;
	form->addRow("Uhol normál:", m_angle);
	form->addRow("Vzdialenosť od roviny:", m_dist);
	form->addRow("Max. dosah:", m_range);
	form->addRow("Premostiť medzery do:", m_gap);

	auto* btnNew = new QPushButton("Nová hrana");
	btnNew->setToolTip("Zabudnúť vybrané roviny a začať od prvej (Esc)");
	auto* btnUndo = new QPushButton("Späť");
	btnUndo->setToolTip("Odstrániť poslednú vytvorenú hranu");
	auto* btnDone = new QPushButton("Hotovo");

	auto* line = new QFrame;
	line->setFrameShape(QFrame::HLine);
	line->setFrameShadow(QFrame::Sunken);

	auto* buttons = new QHBoxLayout;
	buttons->addWidget(btnNew);
	buttons->addWidget(btnUndo);
	buttons->addStretch();
	buttons->addWidget(btnDone);

	auto* v = new QVBoxLayout(this);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(5);
	auto* toolRow = new QHBoxLayout;
	toolRow->addWidget(m_toolEdge);
	toolRow->addWidget(m_toolShape);
	v->addLayout(toolRow);
	v->addWidget(m_info);
	v->addWidget(line);
	m_edgePanel = new QWidget;
	modeBox->setContentsMargins(0, 0, 0, 0);
	m_edgePanel->setLayout(modeBox);
	v->addWidget(m_edgePanel);
	v->addWidget(m_shapePanel);
	auto* line2 = new QFrame;
	line2->setFrameShape(QFrame::HLine);
	line2->setFrameShadow(QFrame::Sunken);
	v->addWidget(line2);
	v->addLayout(form);
	v->addWidget(m_split);
	v->addWidget(m_keepFirst);
	v->addWidget(m_showPlanes);
	v->addWidget(m_cursorOn);
	v->addWidget(m_cursorInfo);
	v->addLayout(buttons);

	connect(btnNew, &QPushButton::clicked, this, [this]() { resetPicks(false); });
	connect(btnUndo, &QPushButton::clicked, this, &EdgeTool::undoLast);
	connect(btnDone, &QPushButton::clicked, this, [this]() { stop(true); });
	connect(m_split, &QCheckBox::toggled, m_gap, &QWidget::setEnabled);
	connect(m_showPlanes, &QCheckBox::toggled, this, [this](bool on) {
		for (ccPointCloud* p : m_preview)
			if (p)
				p->setVisible(on);
		refresh();
	});
	connect(m_keepFirst, &QCheckBox::toggled, this, [this](bool on) {
		if (!on && m_step == 1 && m_A.ok)
			setInfo("Klikni na bod <b>druhej</b> roviny.");
	});

	addOverriddenShortcut(Qt::Key_Escape);
	addOverriddenShortcut(Qt::Key_Return);
	addOverriddenShortcut(Qt::Key_Enter);
	addOverriddenShortcut(Qt::Key_Backspace);
	connect(this, &ccOverlayDialog::shortcutTriggered, this, &EdgeTool::onShortcut);

	for (int k = 0; k < 3; ++k)
	{
		auto* vert = new ccPointCloud("cursor vertices");
		vert->reserve(2);
		vert->addPoint(CCVector3(0, 0, 0));
		vert->addPoint(CCVector3(0, 0, 0));
		auto* pl = new ccPolyline(vert);
		pl->reserve(2);
		pl->addPointIndex(0, 2);
		pl->setClosed(false);
		pl->addChild(vert);
		pl->set2DMode(true);
		pl->setForeground(true);
		pl->setColor(k == 2 ? ccColor::Rgba(255, 140, 0, 255) : ccColor::Rgba(255, 230, 0, 255));
		pl->showColors(true);
		pl->setWidth(k == 2 ? 3 : 2);
		pl->setVisible(false);
		m_cursor[k] = pl;
	}
	loadSettings();
	updateMode();
	m_shapePanel->setVisible(shapeMode());
	m_edgePanel->setVisible(!shapeMode());
}

EdgeTool::~EdgeTool()
{
	clearPreviews();
	for (ccPolyline* pl : m_cursor)
		delete pl; // owns its vertices
}

void EdgeTool::setCloud(ccPointCloud* pc, std::shared_ptr<edgecore::Index> index)
{
	m_cloud = pc;
	m_index = std::move(index);
	m_groupID = 0;
	m_edges.clear();
	m_edgeIsShape.clear();
	m_counter = 0;
	m_shapeCounter = 0;
}

bool EdgeTool::linkWith(ccGLWindowInterface* win)
{
	if (m_associatedWin && m_associatedWin != win)
		m_associatedWin->signalEmitter()->disconnect(this);
	return ccOverlayDialog::linkWith(win);
}

bool EdgeTool::start()
{
	if (!m_associatedWin || !m_cloud || !m_index)
		return false;
	ccGLWindowSignalEmitter* em = m_associatedWin->signalEmitter();
	connect(em, &ccGLWindowSignalEmitter::itemPicked, this, &EdgeTool::onItemPicked);
	connect(em, &ccGLWindowSignalEmitter::mouseMoved, this, &EdgeTool::onMouseMoved);
	m_associatedWin->setUnclosable(true);
	m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA | ccGLWindowInterface::INTERACT_SIG_MOUSE_MOVED);
	for (ccPolyline* pl : m_cursor)
		m_associatedWin->addToOwnDB(pl);
	m_associatedWin->setPickingMode(ccGLWindowInterface::POINT_PICKING);
	resetPicks(false);
	onToolChanged();
	return ccOverlayDialog::start();
}

void EdgeTool::stop(bool accepted)
{
	saveSettings();
	clearPreviews();
	m_cursorTimer->stop();
	hideCursor(false);
	if (m_associatedWin)
	{
		m_associatedWin->signalEmitter()->disconnect(this);
		for (ccPolyline* pl : m_cursor)
			m_associatedWin->removeFromOwnDB(pl);
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->setUnclosable(false);
		m_associatedWin->displayNewMessage(QString(), ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 0, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		m_associatedWin->redraw(false, false);
	}
	if (!m_edges.empty())
		m_app->dispToConsole(tag() + QString("Vytvorených hrán: %1").arg(m_edges.size()));
	ccOverlayDialog::stop(accepted);
}

void EdgeTool::onShortcut(int key)
{
	if (key == Qt::Key_Escape)
		resetPicks(false);
	else if (shapeMode() && (key == Qt::Key_Return || key == Qt::Key_Enter))
		closeShape();
	else if (shapeMode() && key == Qt::Key_Backspace)
		removeLastShapePlane();
}

edgecore::GrowParams EdgeTool::growParams() const
{
	edgecore::GrowParams g;
	g.angleDeg = float(m_angle->value());
	g.distTol = float(m_dist->value() / 100.0);
	g.maxRange = float(m_range->value());
	g.signedNormals = true;
	g.followShape = traced();
	return g;
}

bool EdgeTool::traced() const
{
	return m_modeTraced->isChecked();
}

edgecore::EdgeParams EdgeTool::edgeParams() const
{
	edgecore::EdgeParams e;
	e.maxGap = float(m_gap->value());
	e.split = m_split->isChecked();
	return e;
}

void EdgeTool::setInfo(const QString& text)
{
	m_info->setText(text);
}

void EdgeTool::refresh()
{
	if (m_associatedWin)
		m_associatedWin->redraw(false, false);
}

void EdgeTool::resetPicks(bool keepFirst)
{
	if (shapeMode())
	{
		m_shapePlanes.clear();
		clearPreviews();
		updateShapeInfo();
		refresh();
		return;
	}
	if (keepFirst && m_A.ok)
	{
		m_step = 1;
		if (m_preview.size() > 1)
			showPreview(1, nullptr);
		setInfo("Prvá rovina zostáva. Klikni na bod <b>ďalšej</b> roviny (Esc = nová hrana).");
	}
	else
	{
		m_step = 0;
		m_A = edgecore::Plane{};
		clearPreviews();
		setInfo("Klikni na bod <b>prvej</b> roviny.");
	}
	refresh();
}

void EdgeTool::clearPreviews()
{
	for (ccPointCloud*& p : m_preview)
		if (p)
		{
			if (m_associatedWin)
				m_associatedWin->removeFromOwnDB(p);
			delete p;
			p = nullptr;
		}
	m_preview.clear();
}

void EdgeTool::showPreview(int which, const edgecore::Plane* plane)
{
	if (which < 0)
		return;
	if (size_t(which) >= m_preview.size())
		m_preview.resize(size_t(which) + 1, nullptr);
	ccPointCloud*& slot = m_preview[size_t(which)];
	if (slot)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(slot);
		delete slot;
		slot = nullptr;
	}
	if (!plane || plane->members.empty() || !m_associatedWin)
		return;
	auto* pc = new ccPointCloud(QString("Rovina %1").arg(which + 1));
	if (!pc->reserve(unsigned(plane->members.size())))
	{
		delete pc;
		return;
	}
	const float* X = m_index->xyz();
	for (uint32_t j : plane->members)
		pc->addPoint(CCVector3(X[3 * j], X[3 * j + 1], X[3 * j + 2]));
	pc->copyGlobalShiftAndScale(*m_cloud);
	static const ccColor::Rgba palette[] = {ccColor::Rgba(40, 110, 255, 255), ccColor::Rgba(40, 200, 80, 255), ccColor::Rgba(230, 60, 200, 255),
	                                        ccColor::Rgba(0, 200, 220, 255),  ccColor::Rgba(240, 150, 30, 255), ccColor::Rgba(150, 90, 230, 255),
	                                        ccColor::Rgba(120, 200, 40, 255), ccColor::Rgba(230, 70, 70, 255)};
	pc->setColor(palette[size_t(which) % 8]);
	pc->showColors(true);
	pc->setPointSize(2);
	pc->setVisible(m_showPlanes->isChecked());
	m_associatedWin->addToOwnDB(pc);
	slot = pc;
}

void EdgeTool::onItemPicked(ccHObject* entity, unsigned subEntityID, int, int, const CCVector3& P, const CCVector3d&)
{
	if (!entity || !m_index)
		return;
	if (entity != m_cloud && std::find(m_preview.begin(), m_preview.end(), entity) == m_preview.end())
		return;
	(void)subEntityID;
	const float seed[3] = {P.x, P.y, P.z};

	edgecore::GrowParams gp = growParams();
	if (shapeMode())
		gp.followShape = false; // a closed shape is built from whole planes
	QApplication::setOverrideCursor(Qt::WaitCursor);
	edgecore::Plane pl = edgecore::growPlane(*m_index, seed, gp);
	QApplication::restoreOverrideCursor();
	if (!pl.ok)
	{
		if (shapeMode())
			updateShapeInfo(QString("<font color='#c03030'>%1</font>").arg(errorSk(pl.error)));
		else
			setInfo(errorSk(pl.error));
		return;
	}
	if (shapeMode())
	{
		m_shapePlanes.push_back(std::move(pl));
		showPreview(int(m_shapePlanes.size()) - 1, &m_shapePlanes.back());
		updateShapeInfo();
		refresh();
		return;
	}
	const QString planeTxt = QString("%1 bodov, RMS %2 mm").arg(pl.members.size()).arg(pl.rms * 1000.0, 0, 'f', 1);

	if (m_step == 0)
	{
		m_A = std::move(pl);
		showPreview(0, &m_A);
		showPreview(1, nullptr);
		m_step = 1;
		setInfo(QString("Rovina A: %1.<br>Klikni na bod <b>druhej</b> roviny.").arg(planeTxt));
		refresh();
		return;
	}

	showPreview(1, &pl);
	edgecore::TraceParams tp;
	tp.enabled = traced();
	tp.tolerance = float(m_tol->value() / 100.0);
	tp.step = float(m_stepLen->value() / 100.0);
	edgecore::Edge e = edgecore::intersect(*m_index, m_A, pl, edgeParams(), tp);
	if (!e.ok)
	{
		setInfo(QString("Rovina B: %1.<br><font color='#c03030'>%2</font>").arg(planeTxt, errorSk(e.error)));
		refresh();
		return;
	}
	addEdge(e, m_A, pl);
	if (m_keepFirst->isChecked())
		resetPicks(true);
	else
	{
		m_step = 0;
		m_A = edgecore::Plane{};
	}
	refresh();
}

void EdgeTool::addEdge(const edgecore::Edge& e, const edgecore::Plane& A, const edgecore::Plane& B)
{
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	++m_counter;
	double total = 0;
	std::vector<unsigned> ids;
	std::vector<ccPolyline*> created;
	size_t nVert = 0;
	for (size_t s = 0; s < e.lines.size(); ++s)
	{
		const std::vector<edgecore::Vertex>& L = e.lines[s];
		if (L.size() < 2)
			continue;
		auto* vert = new ccPointCloud("vertices");
		if (!vert->reserve(unsigned(L.size())))
		{
			delete vert;
			continue;
		}
		double len = 0;
		for (size_t k = 0; k < L.size(); ++k)
		{
			vert->addPoint(CCVector3(PointCoordinateType(L[k][0]), PointCoordinateType(L[k][1]), PointCoordinateType(L[k][2])));
			if (k)
				len += std::sqrt((L[k][0] - L[k - 1][0]) * (L[k][0] - L[k - 1][0]) + (L[k][1] - L[k - 1][1]) * (L[k][1] - L[k - 1][1]) +
				                 (L[k][2] - L[k - 1][2]) * (L[k][2] - L[k - 1][2]));
		}
		vert->copyGlobalShiftAndScale(*m_cloud);
		vert->setEnabled(false);
		auto* pl = new ccPolyline(vert);
		if (!pl->reserve(unsigned(L.size())))
		{
			delete pl;
			delete vert;
			continue;
		}
		pl->addPointIndex(0, unsigned(L.size()));
		pl->setClosed(false);
		pl->addChild(vert);
		pl->copyGlobalShiftAndScale(*m_cloud);
		pl->setColor(ccColor::red);
		pl->showColors(true);
		pl->setWidth(2);
		total += len;
		nVert += L.size();
		pl->setName(e.lines.size() > 1 ? QString("Hrana %1.%2 (%3 m)").arg(m_counter).arg(s + 1).arg(len, 0, 'f', 3)
		                               : QString("Hrana %1 (%2 m)").arg(m_counter).arg(len, 0, 'f', 3));
		group->addChild(pl);
		ids.push_back(pl->getUniqueID());
		created.push_back(pl);
	}
	if (ids.empty())
	{
		if (newGroup)
		{
			delete group;
			m_groupID = 0;
		}
		setInfo("Nedostatok pamäte.");
		return;
	}
	if (newGroup)
		m_app->addToDB(group, false, true, false, false);
	else
		for (ccPolyline* pl : created)
			m_app->addToDB(pl, false, true, false, false);
	m_edges.push_back(ids);
	m_edgeIsShape.push_back(false);

	QString msg = QString("Hrana %1: %2 m, %3 %4, uhol rovín %5°")
	                  .arg(m_counter)
	                  .arg(total, 0, 'f', 3)
	                  .arg(e.lines.size())
	                  .arg(e.lines.size() == 1 ? "úsek" : (e.lines.size() < 5 ? "úseky" : "úsekov"))
	                  .arg(e.angleDeg, 0, 'f', 2);
	if (traced())
		msg += QString(", lomená: %1 vrcholov, max. odchýlka od priamky %2 cm (zmerané %3 z %4 miest)")
		           .arg(nVert)
		           .arg(e.maxDeviation * 100.0, 0, 'f', 1)
		           .arg(e.stationsOk)
		           .arg(e.stations);
	else
		msg += QString(", RMS rovín %1 / %2 mm").arg(A.rms * 1000.0, 0, 'f', 1).arg(B.rms * 1000.0, 0, 'f', 1);
	m_app->dispToConsole(tag() + msg);
	setInfo(msg + "<br>" + (m_keepFirst->isChecked() ? QString() : QString("Klikni na bod <b>prvej</b> roviny ďalšej hrany.")));
}

ccHObject* EdgeTool::resultGroup(bool& isNew)
{
	ccHObject* root = m_app->dbRootObject();
	ccHObject* group = (m_groupID && root) ? root->find(m_groupID) : nullptr;
	isNew = !group;
	if (isNew)
	{
		group = new ccHObject(QString("Hrany – %1").arg(m_cloud->getName()));
		m_groupID = group->getUniqueID();
	}
	return group;
}

void EdgeTool::addResult(ccHObject* obj, bool groupIsNew, ccHObject* group)
{
	if (groupIsNew)
		m_app->addToDB(group, false, true, false, false);
	else
		m_app->addToDB(obj, false, true, false, false);
}

void EdgeTool::undoLast()
{
	if (m_edges.empty())
		return;
	ccHObject* root = m_app->dbRootObject();
	for (unsigned id : m_edges.back())
		if (ccHObject* o = root ? root->find(id) : nullptr)
			m_app->removeFromDB(o, true);
	m_edges.pop_back();
	const bool wasShape = m_edgeIsShape.back();
	m_edgeIsShape.pop_back();
	if (wasShape)
		--m_shapeCounter;
	else
		--m_counter;
	if (shapeMode())
		updateShapeInfo(wasShape ? "Posledný útvar odstránený." : "Posledná hrana odstránená.");
	else
		setInfo(QString("%1 Klikni na bod %2 roviny.").arg(wasShape ? "Posledný útvar odstránený." : "Posledná hrana odstránená.", m_step == 0 ? "prvej" : "druhej"));
	refresh();
}

void EdgeTool::loadSettings()
{
	QSettings st;
	st.beginGroup(kGroup);
	m_angle->setValue(st.value("angle", m_angle->value()).toDouble());
	m_dist->setValue(st.value("distCm", m_dist->value()).toDouble());
	m_range->setValue(st.value("range", m_range->value()).toDouble());
	m_gap->setValue(st.value("gap", m_gap->value()).toDouble());
	m_split->setChecked(st.value("split", m_split->isChecked()).toBool());
	m_keepFirst->setChecked(st.value("keepFirst", m_keepFirst->isChecked()).toBool());
	m_showPlanes->setChecked(st.value("showPlanes", m_showPlanes->isChecked()).toBool());
	(st.value("traced", false).toBool() ? m_modeTraced : m_modeStraight)->setChecked(true);
	m_tol->setValue(st.value("tolCm", m_tol->value()).toDouble());
	m_stepLen->setValue(st.value("stepCm", m_stepLen->value()).toDouble());
	m_cursorOn->setChecked(st.value("cursor", m_cursorOn->isChecked()).toBool());
	(st.value("shapeTool", false).toBool() ? m_toolShape : m_toolEdge)->setChecked(true);
	m_clickOrder->setChecked(st.value("clickOrder", false).toBool());
	st.endGroup();
	m_gap->setEnabled(m_split->isChecked());
}

void EdgeTool::saveSettings() const
{
	QSettings st;
	st.beginGroup(kGroup);
	st.setValue("angle", m_angle->value());
	st.setValue("distCm", m_dist->value());
	st.setValue("range", m_range->value());
	st.setValue("gap", m_gap->value());
	st.setValue("split", m_split->isChecked());
	st.setValue("keepFirst", m_keepFirst->isChecked());
	st.setValue("showPlanes", m_showPlanes->isChecked());
	st.setValue("traced", m_modeTraced->isChecked());
	st.setValue("tolCm", m_tol->value());
	st.setValue("stepCm", m_stepLen->value());
	st.setValue("cursor", m_cursorOn->isChecked());
	st.setValue("shapeTool", m_toolShape->isChecked());
	st.setValue("clickOrder", m_clickOrder->isChecked());
	st.endGroup();
}

// ------------------------------------------------------------------ 3D cursor

void EdgeTool::onMouseMoved(int x, int y, Qt::MouseButtons buttons)
{
	if (!m_cursorOn->isChecked())
		return;
	if (buttons != Qt::NoButton) // camera is being moved
	{
		m_cursorTimer->stop();
		if (m_cursorShown)
			hideCursor(false); // the view redraws anyway
		return;
	}
	m_mouseX = x;
	m_mouseY = y;
	if (!m_cursorTimer->isActive())
		m_cursorTimer->start();
}

void EdgeTool::hideCursor(bool redraw)
{
	for (ccPolyline* pl : m_cursor)
		if (pl)
			pl->setVisible(false);
	m_cursorInfo->clear();
	if (m_cursorShown && redraw && m_associatedWin)
		m_associatedWin->redraw(true, false);
	m_cursorShown = false;
}

void EdgeTool::updateCursor()
{
	if (!m_associatedWin || !m_index || !m_cloud || !m_cursorOn->isChecked())
		return;
	const double dpr = m_associatedWin->getDevicePixelRatio();
	CCVector3d P;
	if (!(m_associatedWin->*GLWinAccess::click3DPos())(int(m_mouseX * dpr), int(m_mouseY * dpr), P, false))
	{
		hideCursor();
		return;
	}
	// snap to the nearest working point (and take its normal)
	const float q[3] = {float(P.x), float(P.y), float(P.z)};
	const uint32_t j = m_index->nearest(q);
	const float* S = m_index->xyz() + 3 * size_t(j);
	const float* Nn = m_index->normals() + 3 * size_t(j);
	const double dx = S[0] - P.x, dy = S[1] - P.y, dz = S[2] - P.z;
	if (dx * dx + dy * dy + dz * dz > 0.15 * 0.15) // nothing of this cloud under the cursor
	{
		hideCursor();
		return;
	}

	ccGLCameraParameters cam;
	m_associatedWin->getGLCameraParameters(cam);
	CCVector3d s2, t2;
	const CCVector3d Sd(S[0], S[1], S[2]);
	if (!cam.project(Sd, s2))
	{
		hideCursor();
		return;
	}
	const double cx = s2.x - m_associatedWin->glWidth() / 2.0, cy = s2.y - m_associatedWin->glHeight() / 2.0;
	const double arm = 9.0 * dpr;
	auto setLine = [](ccPolyline* pl, double x0, double y0, double x1, double y1) {
		auto* v = static_cast<ccPointCloud*>(pl->getAssociatedCloud());
		*const_cast<CCVector3*>(v->getPointPersistentPtr(0)) = CCVector3(PointCoordinateType(x0), PointCoordinateType(y0), 0);
		*const_cast<CCVector3*>(v->getPointPersistentPtr(1)) = CCVector3(PointCoordinateType(x1), PointCoordinateType(y1), 0);
		v->invalidateBoundingBox();
		pl->setVisible(true);
	};
	setLine(m_cursor[0], cx - arm, cy, cx + arm, cy);
	setLine(m_cursor[1], cx, cy - arm, cx, cy + arm);
	// normal tick, constant length on screen
	const CCVector3d Td(S[0] + 0.1 * Nn[0], S[1] + 0.1 * Nn[1], S[2] + 0.1 * Nn[2]);
	bool tick = false;
	if (cam.project(Td, t2))
	{
		const double ex = t2.x - s2.x, ey = t2.y - s2.y, el = std::sqrt(ex * ex + ey * ey);
		if (el > 0.5)
		{
			const double L = 28.0 * dpr / el;
			setLine(m_cursor[2], cx, cy, cx + ex * L, cy + ey * L);
			tick = true;
		}
	}
	if (!tick)
		m_cursor[2]->setVisible(false);
	m_cursorShown = true;

	const CCVector3d G = m_cloud->toGlobal3d(CCVector3(S[0], S[1], S[2]));
	const double nz = std::fabs(double(Nn[2]));
	const QString kind = nz > 0.9 ? (Nn[2] > 0 ? "vodorovná, hore" : "vodorovná, dole") : (nz < 0.2 ? "zvislá" : "šikmá");
	m_cursorInfo->setText(QString("Kurzor: %1  %2  %3  (%4)").arg(G.x, 0, 'f', 3).arg(G.y, 0, 'f', 3).arg(G.z, 0, 'f', 3).arg(kind));
	m_associatedWin->redraw(true, false);
}

// ------------------------------------------------------------------ closed shape

bool EdgeTool::shapeMode() const
{
	return m_toolShape && m_toolShape->isChecked();
}

void EdgeTool::onToolChanged()
{
	if (!m_shapePanel)
		return;
	m_shapePanel->setVisible(shapeMode());
	m_edgePanel->setVisible(!shapeMode());
	m_shapePlanes.clear();
	m_step = 0;
	m_A = edgecore::Plane{};
	clearPreviews();
	if (shapeMode())
		updateShapeInfo();
	else
		setInfo("Klikni na bod <b>prvej</b> roviny.");
	if (m_associatedWin)
	{
		m_associatedWin->displayNewMessage(shapeMode() ? "Útvar: klikaj podlahu/strop a bočné roviny, Enter = uzavrieť" : "Hrana z dvoch rovín: klikni na prvú, potom na druhú rovinu",
		                                   ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 3600, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		refresh();
	}
	adjustSize();
}

void EdgeTool::updateShapeInfo(const QString& extra)
{
	int nh = 0, ns = 0;
	for (const auto& P : m_shapePlanes)
		(std::fabs(P.n[2]) > 0.866 ? nh : ns)++;
	QString t = QString("Roviny: %1 vodorovné (podlaha/strop), %2 bočné.<br>").arg(nh).arg(ns);
	if (nh == 0)
		t += "Klikni na <b>podlahu</b> (prípadne aj strop) a na bočné roviny okolo objektu.";
	else if (ns < 3)
		t += QString("Klikni ešte aspoň %1 bočné roviny.").arg(3 - ns);
	else
		t += "Pridaj ďalšie roviny alebo <b>Enter</b> = uzavrieť útvar.";
	if (!extra.isEmpty())
		t += "<br>" + extra;
	setInfo(t);
}

void EdgeTool::removeLastShapePlane()
{
	if (!shapeMode() || m_shapePlanes.empty())
		return;
	m_shapePlanes.pop_back();
	showPreview(int(m_shapePlanes.size()), nullptr);
	updateShapeInfo();
	refresh();
}

void EdgeTool::closeShape()
{
	if (!shapeMode())
		return;
	// classify: horizontal planes = base (lower) / top, the others are the sides
	std::vector<int> horiz, sideIdx;
	for (size_t i = 0; i < m_shapePlanes.size(); ++i)
		(std::fabs(m_shapePlanes[i].n[2]) > 0.866 ? horiz : sideIdx).push_back(int(i));
	if (horiz.empty())
	{
		updateShapeInfo("<font color='#c03030'>Chýba vodorovná rovina (podlaha alebo strop).</font>");
		return;
	}
	if (horiz.size() > 2)
	{
		updateShapeInfo("<font color='#c03030'>Viac ako 2 vodorovné roviny – odober nadbytočnú (Backspace).</font>");
		return;
	}
	if (sideIdx.size() < 3)
	{
		updateShapeInfo("<font color='#c03030'>Treba aspoň 3 bočné roviny.</font>");
		return;
	}
	const edgecore::Plane* base = &m_shapePlanes[size_t(horiz[0])];
	const edgecore::Plane* top = horiz.size() > 1 ? &m_shapePlanes[size_t(horiz[1])] : nullptr;
	if (top && top->c[2] < base->c[2])
		std::swap(base, top);
	std::vector<const edgecore::Plane*> sides;
	for (int i : sideIdx)
		sides.push_back(&m_shapePlanes[size_t(i)]);

	const edgecore::Shape S = edgecore::closedShape(sides, *base, top, !m_clickOrder->isChecked());
	if (!S.ok)
	{
		QString why;
		const int a = S.badA >= 0 ? sideIdx[size_t(S.badA)] + 1 : 0, b = S.badB >= 0 ? sideIdx[size_t(S.badB)] + 1 : 0;
		if (S.error == "side parallel to base")
			why = QString("Rovina č. %1 je takmer rovnobežná s podlahou/stropom.").arg(a);
		else if (S.error == "neighbouring sides parallel")
			why = QString("Susedné roviny č. %1 a %2 sú takmer rovnobežné – chýba medzi nimi rovina, alebo skús poradie podľa klikania.").arg(a).arg(b);
		else if (S.error == "outline crosses itself")
			why = "Obrys sa kríži – pri nekonvexnom tvare zapni „Poradie strán podľa klikania“ a klikaj steny postupne dookola.";
		else
			why = QString::fromStdString(S.error);
		updateShapeInfo(QString("<font color='#c03030'>%1</font>").arg(why));
		return;
	}

	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	++m_shapeCounter;
	auto makeLine = [this](const std::vector<edgecore::Vertex>& L, bool closed, const QString& name) -> ccPolyline* {
		auto* vert = new ccPointCloud("vertices");
		if (!vert->reserve(unsigned(L.size())))
		{
			delete vert;
			return nullptr;
		}
		for (const auto& p : L)
			vert->addPoint(CCVector3(PointCoordinateType(p[0]), PointCoordinateType(p[1]), PointCoordinateType(p[2])));
		vert->copyGlobalShiftAndScale(*m_cloud);
		vert->setEnabled(false);
		auto* pl = new ccPolyline(vert);
		if (!pl->reserve(unsigned(L.size())))
		{
			delete pl;
			delete vert;
			return nullptr;
		}
		pl->addPointIndex(0, unsigned(L.size()));
		pl->setClosed(closed);
		pl->addChild(vert);
		pl->copyGlobalShiftAndScale(*m_cloud);
		pl->setColor(ccColor::Rgba(255, 60, 200, 255));
		pl->showColors(true);
		pl->setWidth(2);
		pl->setName(name);
		return pl;
	};
	QString lens;
	for (double L : S.sideLengths)
		lens += QString("%1 × ").arg(L, 0, 'f', 3);
	lens.chop(3);
	double height = 0;
	if (top)
	{
		const double* c0 = base->c;
		height = std::fabs((top->c[0] - c0[0]) * base->n[0] + (top->c[1] - c0[1]) * base->n[1] + (top->c[2] - c0[2]) * base->n[2]);
	}
	auto* shape = new ccHObject(top ? QString("Útvar %1 (%2 m, výška %3 m)").arg(m_shapeCounter).arg(lens).arg(height, 0, 'f', 3)
	                                : QString("Útvar %1 (%2 m)").arg(m_shapeCounter).arg(lens));
	if (ccPolyline* b = makeLine(S.bottom, true, "Obrys dole"))
		shape->addChild(b);
	if (top)
	{
		if (ccPolyline* t = makeLine(S.top, true, "Obrys hore"))
			shape->addChild(t);
		for (size_t i = 0; i < S.bottom.size(); ++i)
			if (ccPolyline* e = makeLine({S.bottom[i], S.top[i]}, false, QString("Zvislá hrana %1").arg(i + 1)))
				shape->addChild(e);
	}
	group->addChild(shape);
	addResult(shape, newGroup, group);
	m_edges.push_back({shape->getUniqueID()});
	m_edgeIsShape.push_back(true);

	QString angles;
	for (double a : S.cornerAnglesDeg)
		angles += QString("%1°, ").arg(a, 0, 'f', 1);
	angles.chop(2);
	const QString msg = QString("Útvar %1: strany %2 m, uhly %3, obvod %4 m, plocha %5 m²%6")
	                        .arg(m_shapeCounter)
	                        .arg(lens, angles)
	                        .arg(S.perimeter, 0, 'f', 3)
	                        .arg(S.area, 0, 'f', 3)
	                        .arg(top ? QString(", výška %1 m").arg(height, 0, 'f', 3) : QString());
	m_app->dispToConsole(tag() + msg);

	// next object: keep the horizontal planes when asked (floor + ceiling + next column)
	if (m_keepFirst->isChecked())
	{
		std::vector<edgecore::Plane> keep;
		for (int i : horiz)
			keep.push_back(std::move(m_shapePlanes[size_t(i)]));
		m_shapePlanes = std::move(keep);
	}
	else
		m_shapePlanes.clear();
	clearPreviews();
	for (size_t i = 0; i < m_shapePlanes.size(); ++i)
		showPreview(int(i), &m_shapePlanes[i]);
	updateShapeInfo(msg);
	refresh();
}
