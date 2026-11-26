#include "GhostTool.h"
#include "CCCompat.h"
#include "CrossMapDialog.h"
#include "GhostUtil.h"

// CloudCompare
#include <ReferenceCloud.h>
#include <ccGLWindowInterface.h>
#include <ccGLWindowSignalEmitter.h>
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccScalarField.h>

// Qt
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <cmath>

namespace
{
const char* kGhostField = "Ghost";

QString fmtCount(uint64_t n)
{
	return QString("%L1").arg(qulonglong(n));
}
} // namespace

GhostTool::GhostTool(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle("Ghosty");
	auto* main = new QVBoxLayout(this);
	main->setContentsMargins(8, 8, 8, 8);

	m_title = new QLabel;
	m_title->setWordWrap(true);
	main->addWidget(m_title);

	auto* form = new QFormLayout;
	m_trajCombo = new QComboBox;
	m_trajCombo->setToolTip("Trajektória z toho istého spracovania ako mračno (bod = poloha skenera, pole GPS času)");
	form->addRow("Trajektória:", m_trajCombo);
	m_planeType = new QComboBox;
	m_planeType->addItem("Zvislá – 2 body na stene");
	m_planeType->addItem("Vodorovná – 1 bod na hladine");
	m_planeType->addItem("Všeobecná – 3 body roviny");
	m_planeType->setToolTip("Zvislá: zrkadlo, okno, sklenená stena (2 kliky na stenu vedľa zrkadla alebo na rám)\n"
	                        "Vodorovná: vodná hladina, lesklá podlaha (1 klik na úroveň hladiny)\n"
	                        "Všeobecná: šikmé sklo, strešné okno (3 kliky)");
	form->addRow("Rovina:", m_planeType);
	m_window = new QDoubleSpinBox;
	m_window->setRange(0.5, 50);
	m_window->setDecimals(1);
	m_window->setValue(4.0);
	m_window->setSuffix(" m");
	m_window->setToolTip("Mapa prechodov pokryje rovinu do tejto vzdialenosti od kliknutých bodov");
	form->addRow("Okno mapy:", m_window);
	main->addLayout(form);

	m_info = new QLabel;
	m_info->setWordWrap(true);
	m_info->setMinimumWidth(300);
	main->addWidget(m_info);
	m_status = new QLabel;
	m_status->setWordWrap(true);
	main->addWidget(m_status);

	auto* row = new QHBoxLayout;
	m_btnUndo = new QPushButton("Späť");
	m_btnUndo->setToolTip("Zruší posledné zrkadlo (body sa vrátia, obrys sa zmaže)");
	m_btnSplit = new QPushButton("Rozdeliť");
	m_btnSplit->setToolTip("Vytvorí dve mračná: čisté (Ghost = 0) a ghosty (Ghost > 0); pôvodné skryje");
	auto* btnClose = new QPushButton("Zavrieť");
	row->addWidget(m_btnUndo);
	row->addWidget(m_btnSplit);
	row->addWidget(btnClose);
	main->addLayout(row);

	connect(m_planeType, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
		resetClicks();
	});
	connect(m_btnUndo, &QPushButton::clicked, this, &GhostTool::undoLast);
	connect(m_btnSplit, &QPushButton::clicked, this, &GhostTool::splitClouds);
	connect(btnClose, &QPushButton::clicked, this, [this]() { stop(true); });

	addOverriddenShortcut(Qt::Key_Escape);
	addOverriddenShortcut(Qt::Key_Backspace);
	connect(this, &ccOverlayDialog::shortcutTriggered, this, &GhostTool::onShortcut);

	loadSettings();
}

GhostTool::~GhostTool()
{
	delete m_marks; // never owned by the DB tree (only by the window's own DB while running)
}

QString GhostTool::tag() const
{
	return QStringLiteral("[Ghosty] ");
}

void GhostTool::setCloud(ccPointCloud* pc)
{
	if (pc != m_cloud)
	{
		m_mirrors.clear();
		m_groupID = 0;
		m_trajID = 0; // the trajectory is cached in the local frame of the cloud
	}
	m_cloud = pc;
	m_clicks.clear();
}

bool GhostTool::linkWith(ccGLWindowInterface* win)
{
	if (m_associatedWin && m_associatedWin != win)
		m_associatedWin->signalEmitter()->disconnect(this);
	return ccOverlayDialog::linkWith(win);
}

bool GhostTool::start()
{
	if (!m_associatedWin || !m_cloud)
		return false;
	m_cloudTimeField = ghostui::guessTimeField(m_cloud);
	if (m_cloudTimeField.isEmpty())
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty",
		                     QString("Mračno '%1' nemá pole GPS času – bez neho sa nedá zistiť poloha skenera pri meraní bodov.").arg(m_cloud->getName()));
		return false;
	}
	fillTrajectories();
	if (m_trajCombo->count() == 0)
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty",
		                     "Nie je otvorená trajektória (mračno s poľom GPS času).\nOtvor trajektóriu z toho istého spracovania a spusti nástroj znova.");
		return false;
	}
	m_title->setText(QString("<b>Ghosty – zrkadlá a odrazy</b><br>Mračno: %1 (%2 bodov)").arg(m_cloud->getName(), fmtCount(m_cloud->size())));

	if (!m_marks)
	{
		m_marks = new ccPointCloud("ghost clicks");
		m_marks->setPointSize(9);
		m_marks->showColors(true);
	}
	ccGLWindowSignalEmitter* em = m_associatedWin->signalEmitter();
	connect(em, &ccGLWindowSignalEmitter::itemPicked, this, &GhostTool::onItemPicked);
	m_associatedWin->setUnclosable(true);
	m_associatedWin->addToOwnDB(m_marks);
	m_associatedWin->setPickingMode(ccGLWindowInterface::POINT_PICKING);
	resetClicks();
	return ccOverlayDialog::start();
}

void GhostTool::stop(bool accepted)
{
	saveSettings();
	if (m_associatedWin)
	{
		m_associatedWin->signalEmitter()->disconnect(this);
		if (m_marks)
			m_associatedWin->removeFromOwnDB(m_marks);
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->setUnclosable(false);
		m_associatedWin->redraw(false, false);
	}
	ccOverlayDialog::stop(accepted);
}

// =====================================================================================

int GhostTool::clicksNeeded() const
{
	switch (m_planeType->currentIndex())
	{
	case P_HORIZONTAL:
		return 1;
	case P_GENERAL:
		return 3;
	default:
		return 2;
	}
}

void GhostTool::resetClicks()
{
	m_clicks.clear();
	showMarks();
	updateInfo();
}

void GhostTool::showMarks()
{
	if (!m_marks)
		return;
	m_marks->clear();
	if (!m_clicks.empty() && m_marks->reserve(unsigned(m_clicks.size())))
	{
		for (const CCVector3d& c : m_clicks)
			m_marks->addPoint(c.toPC());
		m_marks->setColor(ccColor::Rgba(255, 0, 255, 255));
		if (m_cloud)
			m_marks->copyGlobalShiftAndScale(*m_cloud);
	}
	if (m_associatedWin)
		m_associatedWin->redraw(false, false);
}

void GhostTool::updateInfo()
{
	const int need = clicksNeeded(), have = int(m_clicks.size());
	QString what;
	switch (m_planeType->currentIndex())
	{
	case P_HORIZONTAL:
		what = "Klikni na bod <b>na úrovni hladiny</b> (breh, okraj vody).";
		break;
	case P_GENERAL:
		what = QString("Klikni <b>%1. bod</b> roviny (3 body, nie na jednej priamke).").arg(have + 1);
		break;
	default:
		what = have == 0 ? QString("Klikni <b>1. bod</b> na stenu so zrkadlom (vľavo od zrkadla alebo na rám).")
		                 : QString("Klikni <b>2. bod</b> na tú istú stenu (vpravo od zrkadla).");
		break;
	}
	m_info->setText(QString("%1<br><small>Klik %2 / %3 · Esc = začať znova</small>").arg(what).arg(have).arg(need));

	size_t total = 0;
	for (const Mirror& m : m_mirrors)
		total += m.count;
	m_status->setText(m_mirrors.empty() ? QString()
	                                    : QString("Zrkadlá: %1, ghostov spolu: %2").arg(m_mirrors.size()).arg(fmtCount(total)));
	m_btnUndo->setEnabled(!m_mirrors.empty());
	m_btnSplit->setEnabled(m_cloud && m_cloud->getScalarFieldIndexByName(kGhostField) >= 0);
}

void GhostTool::onShortcut(int key)
{
	if (key == Qt::Key_Escape)
		resetClicks();
	else if (key == Qt::Key_Backspace && !m_clicks.empty())
	{
		m_clicks.pop_back();
		showMarks();
		updateInfo();
	}
}

void GhostTool::onItemPicked(ccHObject* entity, unsigned, int, int, const CCVector3& P, const CCVector3d&)
{
	if (!m_cloud || !entity)
		return;
	// the click in the local frame of OUR cloud (the user may click another cloud)
	CCVector3d L = P.toDouble();
	if (entity != m_cloud)
	{
		ccGenericPointCloud* other = ccHObjectCaster::ToGenericPointCloud(entity);
		if (!other)
			return;
		L = m_cloud->toLocal3d(other->toGlobal3d(P));
	}
	m_clicks.push_back(L);
	showMarks();
	updateInfo();
	if (int(m_clicks.size()) >= clicksNeeded())
		runPlane();
}

// =====================================================================================
// trajectory

void GhostTool::fillTrajectories()
{
	const unsigned keep = m_trajCombo->count() ? m_trajCombo->currentData().toUInt() : 0;
	QSettings s;
	const QString lastName = s.value("qGhostFilter/trajectory").toString();
	m_trajCombo->clear();
	int sel = -1;
	for (ccPointCloud* pc : ghostui::trajectoryCandidates(m_app, m_cloud))
	{
		m_trajCombo->addItem(QString("%1 (%2 bodov)").arg(pc->getName(), fmtCount(pc->size())), pc->getUniqueID());
		if (sel < 0 && (pc->getUniqueID() == keep || pc->getUniqueID() == m_trajID))
			sel = m_trajCombo->count() - 1;
	}
	if (sel < 0 && !lastName.isEmpty())
		for (int i = 0; i < m_trajCombo->count(); ++i)
			if (m_trajCombo->itemText(i).startsWith(lastName + " ("))
				sel = i;
	if (sel >= 0)
		m_trajCombo->setCurrentIndex(sel);
}

bool GhostTool::ensureTrajectory(QString& error)
{
	const unsigned id = m_trajCombo->currentData().toUInt();
	ccHObject* root = m_app->dbRootObject();
	ccPointCloud* traj = root ? ccHObjectCaster::ToPointCloud(root->find(id)) : nullptr;
	if (!traj)
	{
		error = "Trajektória už nie je otvorená.";
		return false;
	}
	if (id == m_trajID && traj->size() == m_trajSize && m_traj.size() >= 2)
		return true;
	const QString field = ghostui::guessTimeField(traj);
	CCCoreLib::ScalarField* tsf = cccompat::sfByName(traj, field.toStdString());
	if (!tsf)
	{
		error = QString("Trajektória '%1' nemá pole GPS času.").arg(traj->getName());
		return false;
	}
	ghost::Trajectory T;
	const unsigned m = traj->size();
	T.t.resize(m), T.x.resize(m), T.y.resize(m), T.z.resize(m);
	for (unsigned i = 0; i < m; ++i)
	{
		// trajectory in the LOCAL frame of the cloud (both may have different global shifts)
		const CCVector3d L = m_cloud->toLocal3d(traj->toGlobal3d(*traj->getPoint(i)));
		T.t[i] = tsf->getValue(i); // double, the field offset included
		T.x[i] = L.x;
		T.y[i] = L.y;
		T.z[i] = L.z;
	}
	if (!T.prepare())
	{
		error = QString("Trajektória '%1' má menej ako 2 platné polohy.").arg(traj->getName());
		return false;
	}
	m_traj = std::move(T);
	m_trajID = id;
	m_trajSize = traj->size();
	QSettings().setValue("qGhostFilter/trajectory", traj->getName());
	m_app->dispToConsole(tag() + QString("Trajektória '%1': %2 polôh, pole času '%3', mračno: pole času '%4'")
	                                 .arg(traj->getName())
	                                 .arg(m_traj.size())
	                                 .arg(field, m_cloudTimeField));
	return true;
}

// =====================================================================================
// plane -> map -> polygon -> filter

void GhostTool::runPlane()
{
	const int type = m_planeType->currentIndex();
	std::vector<CCVector3d> clicks = m_clicks;
	resetClicks(); // the next clicks start a new plane

	QString error;
	if (!ensureTrajectory(error))
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty", error);
		return;
	}
	CCCoreLib::ScalarField* tsf = cccompat::sfByName(m_cloud, m_cloudTimeField.toStdString());
	if (!tsf)
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Mračno nemá pole GPS času.");
		return;
	}

	// plane
	double a[3] = {clicks[0].x, clicks[0].y, clicks[0].z};
	ghost::Plane plane;
	QString planeText;
	const double W = m_window->value();
	ghost::MapParams mp;
	if (type == P_VERTICAL)
	{
		const double b[3] = {clicks[1].x, clicks[1].y, clicks[1].z};
		const double len = std::hypot(b[0] - a[0], b[1] - a[1]);
		if (len < 0.05 || !ghost::Plane::vertical(a, b, plane))
		{
			QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Body sú príliš blízko pri sebe (v pôdoryse). Klikni ich ďalej od seba.");
			return;
		}
		planeText = QString("Zvislá rovina cez 2 body (%1 m medzi nimi). Pohľad na stenu, u vodorovne, v = výška od stredu bodov.")
		                .arg(len, 0, 'f', 2);
		mp.uMin = -0.5 * len - W, mp.uMax = 0.5 * len + W;
		// height: the cloud's vertical extent, at most W from the clicks
		CCVector3 bbMin, bbMax;
		m_cloud->getBoundingBox(bbMin, bbMax);
		mp.vMin = std::max(-W, double(bbMin.z) - plane.o[2] - 0.1);
		mp.vMax = std::min(W, double(bbMax.z) - plane.o[2] + 0.1);
		if (mp.vMax - mp.vMin < 0.5)
			mp.vMin = -W, mp.vMax = W;
	}
	else if (type == P_HORIZONTAL)
	{
		plane = ghost::Plane::horizontal(a);
		planeText = QString("Vodorovná rovina vo výške %1 m (pôdorys, u = X, v = Y).").arg(m_cloud->toGlobal3d(clicks[0]).z, 0, 'f', 3);
		mp.uMin = -W, mp.uMax = W, mp.vMin = -W, mp.vMax = W;
	}
	else
	{
		const double b[3] = {clicks[1].x, clicks[1].y, clicks[1].z};
		const double c[3] = {clicks[2].x, clicks[2].y, clicks[2].z};
		if (!ghost::Plane::fromThree(a, b, c, plane))
		{
			QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Body ležia na jednej priamke – rovina sa nedá určiť.");
			return;
		}
		planeText = "Rovina cez 3 body.";
		mp.uMin = -W, mp.uMax = W, mp.vMin = -W, mp.vMax = W;
	}
	mp.cell = std::max(0.02, std::max(mp.uMax - mp.uMin, mp.vMax - mp.vMin) / 800.0);

	ghost::Input in;
	in.xyz = reinterpret_cast<const float*>(m_cloud->getPoint(0));
	in.n = m_cloud->size();
	in.time = [tsf](size_t i) { return double(tsf->getValue(i)); };
	in.traj = &m_traj;

	ghost::CrossMap map;
	bool built = false;
	if (!ghostui::runWithProgress(m_app->getMainWindow(), "Mapa prechodov lúčov",
	                              [&](const ghost::Progress& pr) { built = ghost::computeMap(in, plane, mp, map, pr); }, error) ||
	    !built)
	{
		if (!error.isEmpty() || !built)
			m_app->dispToConsole(tag() + "Mapa prechodov sa nevytvorila " + error, ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	if (map.posed == 0)
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty",
		                     "Žiadny bod mračna nemá polohu skenera – časy bodov ležia mimo trajektórie.\nJe vybraná správna trajektória?");
		return;
	}
	m_app->dispToConsole(tag() + QString("Mapa %1 × %2 buniek (%3 cm): prechodov %4 / %5, bodov bez polohy skenera %6")
	                                 .arg(map.nu)
	                                 .arg(map.nv)
	                                 .arg(map.cell * 100, 0, 'f', 1)
	                                 .arg(fmtCount(map.crossings[0]), fmtCount(map.crossings[1]), fmtCount(map.noPose)));

	std::vector<std::array<double, 2>> marks;
	for (const CCVector3d& c : clicks)
	{
		const double p[3] = {c.x, c.y, c.z};
		double u, v;
		plane.toUV(p, u, v);
		marks.push_back({u, v});
	}
	CrossMapDialog dlg(m_app->getMainWindow(), map, marks, planeText);
	if (!dlg.exec() || dlg.polygon().size() < 3)
		return;
	const ghost::Polygon poly = dlg.polygon();
	const ghost::FilterParams fp = dlg.filterParams();

	ghost::FilterResult res;
	bool ok = false;
	if (!ghostui::runWithProgress(m_app->getMainWindow(), "Hľadanie ghostov",
	                              [&](const ghost::Progress& pr) { ok = ghost::filterGhosts(in, plane, poly, fp, res, pr); }, error) ||
	    !ok)
	{
		m_app->dispToConsole(tag() + "Filtrovanie zrušené " + error, ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	applyGhosts(plane, poly, fp, res);
}

int GhostTool::nextMirrorId() const
{
	CCCoreLib::ScalarField* sf = cccompat::sfByName(m_cloud, kGhostField);
	int maxId = 0;
	if (sf)
		for (size_t i = 0; i < sf->size(); ++i)
		{
			const double v = sf->getValue(i);
			if (std::isfinite(v))
				maxId = std::max(maxId, int(std::lround(v)));
		}
	for (const Mirror& m : m_mirrors)
		maxId = std::max(maxId, m.id);
	return maxId + 1;
}

ccHObject* GhostTool::resultGroup()
{
	ccHObject* root = m_app->dbRootObject();
	ccHObject* group = (m_groupID && root) ? root->find(m_groupID) : nullptr;
	if (!group)
	{
		group = new ccHObject(QString("Ghosty – %1").arg(m_cloud->getName()));
		m_groupID = group->getUniqueID();
		m_app->addToDB(group, false, true, false, false);
	}
	return group;
}

void GhostTool::applyGhosts(const ghost::Plane& plane, const ghost::Polygon& poly, const ghost::FilterParams& fp,
                            const ghost::FilterResult& res)
{
	if (res.ghosts.empty())
	{
		QMessageBox::information(m_app->getMainWindow(), "Ghosty", "Obrysom neprešiel žiadny lúč k bodu za rovinou – nič sa nezmenilo.");
		return;
	}
	const size_t n = m_cloud->size();
	int idx = m_cloud->getScalarFieldIndexByName(kGhostField);
	if (idx < 0)
		idx = cccompat::addScalarFieldFn(m_cloud, kGhostField, n, [](size_t) { return 0.0; });
	CCCoreLib::ScalarField* sf = idx >= 0 ? cccompat::rawPtr(m_cloud->getScalarField(idx)) : nullptr;
	if (!sf)
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Nedostatok pamäte na pole Ghost.");
		return;
	}
	const int id = nextMirrorId();
	size_t changed = 0;
	for (uint32_t i : res.ghosts)
	{
		const double old = sf->getValue(i);
		if (std::isfinite(old) && std::lround(old) != 0)
			continue; // already a ghost of another mirror: keep its id
		sf->setValue(i, double(id));
		++changed;
	}
	sf->computeMinAndMax();
	m_cloud->setCurrentDisplayedScalarField(idx);
	m_cloud->showSF(true);
	m_cloud->prepareDisplayForRefresh();

	// the outline as a closed polyline (local frame of the cloud)
	auto* vert = new ccPointCloud("vertices");
	ccPolyline* pl = nullptr;
	if (vert->reserve(unsigned(poly.size())))
	{
		for (const auto& q : poly)
		{
			double X[3];
			plane.fromUV(q[0], q[1], X);
			vert->addPoint(CCVector3(PointCoordinateType(X[0]), PointCoordinateType(X[1]), PointCoordinateType(X[2])));
		}
		vert->copyGlobalShiftAndScale(*m_cloud);
		vert->setEnabled(false);
		pl = new ccPolyline(vert);
		if (pl->reserve(unsigned(poly.size())))
		{
			pl->addPointIndex(0, unsigned(poly.size()));
			pl->setClosed(true);
			pl->addChild(vert);
			pl->copyGlobalShiftAndScale(*m_cloud);
			pl->setColor(ccColor::Rgba(255, 0, 255, 255));
			pl->showColors(true);
			pl->setWidth(3);
			pl->setName(QString("Zrkadlo %1 (%2 bodov)").arg(id).arg(fmtCount(changed)));
			pl->setMetaData("ghost_id", id);
			pl->setMetaData("ghost_points", qulonglong(changed));
			pl->setMetaData("ghost_side", fp.side);
			pl->setMetaData("ghost_buffer_m", fp.buffer);
			pl->setMetaData("ghost_eps_m", fp.eps);
			const CCVector3d O = m_cloud->toGlobal3d(CCVector3d(plane.o[0], plane.o[1], plane.o[2]));
			pl->setMetaData("ghost_plane", QString("o %1 %2 %3 n %4 %5 %6")
			                                   .arg(O.x, 0, 'f', 4)
			                                   .arg(O.y, 0, 'f', 4)
			                                   .arg(O.z, 0, 'f', 4)
			                                   .arg(plane.n[0], 0, 'f', 6)
			                                   .arg(plane.n[1], 0, 'f', 6)
			                                   .arg(plane.n[2], 0, 'f', 6));
		}
		else
		{
			delete pl;
			pl = nullptr;
		}
	}
	else
		delete vert;

	Mirror m;
	m.id = id;
	m.count = changed;
	if (pl)
	{
		ccHObject* group = resultGroup();
		group->addChild(pl);
		m_app->addToDB(pl, false, true, false, false);
		m.polylineID = pl->getUniqueID();
	}
	m_mirrors.push_back(m);

	const QString msg = QString("Zrkadlo %1: %2 ghost bodov (%3 % mračna), hĺbka za rovinou medián %4 m, max %5 m; bodov bez polohy skenera %6")
	                        .arg(id)
	                        .arg(fmtCount(changed))
	                        .arg(100.0 * double(changed) / double(std::max<size_t>(1, n)), 0, 'f', 2)
	                        .arg(res.depthMedian, 0, 'f', 2)
	                        .arg(res.depthMax, 0, 'f', 2)
	                        .arg(fmtCount(res.noPose));
	m_app->dispToConsole(tag() + msg);
	updateInfo();
	m_app->updateUI();
	m_app->redrawAll();
}

void GhostTool::undoLast()
{
	if (m_mirrors.empty() || !m_cloud)
		return;
	const Mirror m = m_mirrors.back();
	m_mirrors.pop_back();
	if (CCCoreLib::ScalarField* sf = cccompat::sfByName(m_cloud, kGhostField))
	{
		for (size_t i = 0; i < sf->size(); ++i)
			if (std::lround(sf->getValue(i)) == m.id)
				sf->setValue(i, 0.0);
		sf->computeMinAndMax();
		m_cloud->prepareDisplayForRefresh();
	}
	ccHObject* root = m_app->dbRootObject();
	if (ccHObject* o = (root && m.polylineID) ? root->find(m.polylineID) : nullptr)
		m_app->removeFromDB(o, true);
	m_app->dispToConsole(tag() + QString("Zrkadlo %1 zrušené").arg(m.id));
	updateInfo();
	m_app->redrawAll();
}

void GhostTool::splitClouds()
{
	if (!m_cloud)
		return;
	CCCoreLib::ScalarField* sf = cccompat::sfByName(m_cloud, kGhostField);
	if (!sf)
		return;
	CCCoreLib::ReferenceCloud clean(m_cloud), ghosts(m_cloud);
	for (unsigned i = 0; i < m_cloud->size(); ++i)
	{
		const double v = sf->getValue(i);
		const bool g = std::isfinite(v) && std::lround(v) != 0;
		if (!(g ? ghosts : clean).addPointIndex(i))
		{
			QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Nedostatok pamäte.");
			return;
		}
	}
	if (ghosts.size() == 0)
	{
		QMessageBox::information(m_app->getMainWindow(), "Ghosty", "Mračno zatiaľ nemá žiadne ghosty.");
		return;
	}
	ccPointCloud* a = m_cloud->partialClone(&clean);
	ccPointCloud* b = m_cloud->partialClone(&ghosts);
	if (!a || !b)
	{
		delete a;
		delete b;
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Nedostatok pamäte na rozdelenie.");
		return;
	}
	a->setName(m_cloud->getName() + " – čisté");
	b->setName(m_cloud->getName() + " – ghosty");
	ccHObject* parent = m_cloud->getParent();
	if (parent)
	{
		parent->addChild(a);
		parent->addChild(b);
	}
	m_app->addToDB(a, false, true, false, false);
	m_app->addToDB(b, false, true, false, false);
	m_cloud->setEnabled(false);
	m_app->dispToConsole(tag() + QString("Rozdelené: čisté %1 bodov, ghosty %2 bodov (pôvodné mračno skryté)")
	                                 .arg(fmtCount(clean.size()), fmtCount(ghosts.size())));
	m_app->updateUI();
	m_app->redrawAll();
}

// =====================================================================================

void GhostTool::loadSettings()
{
	QSettings s;
	s.beginGroup("qGhostFilter");
	m_planeType->setCurrentIndex(std::max(0, std::min(2, s.value("planeType", 0).toInt())));
	m_window->setValue(s.value("window", 4.0).toDouble());
	s.endGroup();
}

void GhostTool::saveSettings() const
{
	QSettings s;
	s.beginGroup("qGhostFilter");
	s.setValue("planeType", m_planeType->currentIndex());
	s.setValue("window", m_window->value());
	s.endGroup();
}
