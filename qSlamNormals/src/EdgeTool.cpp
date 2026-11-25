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
#include <QPushButton>
#include <QSettings>
#include <QVBoxLayout>

#include <cmath>

namespace
{
const char* kGroup = "qSlamNormals/EdgeTool";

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
	m_keepFirst = new QCheckBox("Ponechať prvú rovinu (napr. podlaha + postupne steny)");
	m_showPlanes = new QCheckBox("Zobraziť roviny");
	m_showPlanes->setChecked(true);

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
	v->addWidget(m_info);
	v->addWidget(line);
	v->addLayout(form);
	v->addWidget(m_split);
	v->addWidget(m_keepFirst);
	v->addWidget(m_showPlanes);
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
	connect(this, &ccOverlayDialog::shortcutTriggered, this, &EdgeTool::onShortcut);
	loadSettings();
}

EdgeTool::~EdgeTool()
{
	clearPreviews();
}

void EdgeTool::setCloud(ccPointCloud* pc, std::shared_ptr<edgecore::Index> index)
{
	m_cloud = pc;
	m_index = std::move(index);
	m_groupID = 0;
	m_edges.clear();
	m_counter = 0;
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
	m_associatedWin->setUnclosable(true);
	m_associatedWin->setPickingMode(ccGLWindowInterface::POINT_PICKING);
	m_associatedWin->displayNewMessage("Hrana z dvoch rovín: klikni na bod prvej roviny, potom druhej", ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 3600,
	                                   ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
	resetPicks(false);
	return ccOverlayDialog::start();
}

void EdgeTool::stop(bool accepted)
{
	saveSettings();
	clearPreviews();
	if (m_associatedWin)
	{
		m_associatedWin->signalEmitter()->disconnect(this);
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
}

edgecore::GrowParams EdgeTool::growParams() const
{
	edgecore::GrowParams g;
	g.angleDeg = float(m_angle->value());
	g.distTol = float(m_dist->value() / 100.0);
	g.maxRange = float(m_range->value());
	g.signedNormals = true;
	return g;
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
	if (keepFirst && m_A.ok)
	{
		m_step = 1;
		if (m_preview[1])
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
}

void EdgeTool::showPreview(int which, const edgecore::Plane* plane)
{
	ccPointCloud*& slot = m_preview[which];
	if (slot)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(slot);
		delete slot;
		slot = nullptr;
	}
	if (!plane || plane->members.empty() || !m_associatedWin)
		return;
	auto* pc = new ccPointCloud(which == 0 ? "Rovina A" : "Rovina B");
	if (!pc->reserve(unsigned(plane->members.size())))
	{
		delete pc;
		return;
	}
	const float* X = m_index->xyz();
	for (uint32_t j : plane->members)
		pc->addPoint(CCVector3(X[3 * j], X[3 * j + 1], X[3 * j + 2]));
	pc->copyGlobalShiftAndScale(*m_cloud);
	pc->setColor(which == 0 ? ccColor::Rgba(40, 110, 255, 255) : ccColor::Rgba(40, 200, 80, 255));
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
	if (entity != m_cloud && entity != m_preview[0] && entity != m_preview[1])
		return;
	(void)subEntityID;
	const float seed[3] = {P.x, P.y, P.z};

	QApplication::setOverrideCursor(Qt::WaitCursor);
	edgecore::Plane pl = edgecore::growPlane(*m_index, seed, growParams());
	QApplication::restoreOverrideCursor();
	if (!pl.ok)
	{
		setInfo(errorSk(pl.error));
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
	edgecore::Edge e = edgecore::intersect(*m_index, m_A, pl, edgeParams());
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
	ccHObject* root = m_app->dbRootObject();
	ccHObject* group = (m_groupID && root) ? root->find(m_groupID) : nullptr;
	const bool newGroup = !group;
	if (newGroup)
	{
		group = new ccHObject(QString("Hrany – %1").arg(m_cloud->getName()));
		m_groupID = group->getUniqueID();
	}
	++m_counter;
	double total = 0;
	std::vector<unsigned> ids;
	std::vector<ccPolyline*> created;
	for (size_t s = 0; s < e.segments.size(); ++s)
	{
		const edgecore::Segment& sg = e.segments[s];
		auto* vert = new ccPointCloud("vertices");
		if (!vert->reserve(2))
		{
			delete vert;
			continue;
		}
		vert->addPoint(CCVector3(PointCoordinateType(sg.a[0]), PointCoordinateType(sg.a[1]), PointCoordinateType(sg.a[2])));
		vert->addPoint(CCVector3(PointCoordinateType(sg.b[0]), PointCoordinateType(sg.b[1]), PointCoordinateType(sg.b[2])));
		vert->copyGlobalShiftAndScale(*m_cloud);
		vert->setEnabled(false);
		auto* pl = new ccPolyline(vert);
		if (!pl->reserve(2))
		{
			delete pl;
			delete vert;
			continue;
		}
		pl->addPointIndex(0, 2);
		pl->setClosed(false);
		pl->addChild(vert);
		pl->copyGlobalShiftAndScale(*m_cloud);
		pl->setColor(ccColor::red);
		pl->showColors(true);
		pl->setWidth(2);
		const double len = sg.length();
		total += len;
		pl->setName(e.segments.size() > 1 ? QString("Hrana %1.%2 (%3 m)").arg(m_counter).arg(s + 1).arg(len, 0, 'f', 3)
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

	const QString msg = QString("Hrana %1: %2 m v %3 úsekoch, uhol rovín %4°, RMS rovín %5 / %6 mm")
	                        .arg(m_counter)
	                        .arg(total, 0, 'f', 3)
	                        .arg(e.segments.size())
	                        .arg(e.angleDeg, 0, 'f', 2)
	                        .arg(A.rms * 1000.0, 0, 'f', 1)
	                        .arg(B.rms * 1000.0, 0, 'f', 1);
	m_app->dispToConsole(tag() + msg);
	setInfo(msg + "<br>" + (m_keepFirst->isChecked() ? QString() : QString("Klikni na bod <b>prvej</b> roviny ďalšej hrany.")));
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
	--m_counter;
	setInfo(QString("Posledná hrana odstránená. Klikni na bod %1 roviny.").arg(m_step == 0 ? "prvej" : "druhej"));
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
	st.endGroup();
}
