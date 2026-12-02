#include "qSlamGround.h"
#include "SlamUi.h"

#include "BuildInfo.h"
#include "CCCompat.h"
#include "CloudUtil.h"
#include "GroundCore.h"
#include "JobProfile.h"
#include "TreeSegCore.h"
#include "RunProgress.h"

// CloudCompare
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QMainWindow>
#include <QSettings>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

static_assert(std::is_same<PointCoordinateType, float>::value, "qSlamGround expects float point coordinates");
static_assert(sizeof(CCVector3) == 3 * sizeof(float), "qSlamGround expects packed CCVector3");

namespace
{
QString kTag()
{
	return QStringLiteral("[SLAM terén] ");
}
using slamkit::runWithProgress;
using slamkit::selectedClouds;
CCCoreLib::ScalarField* sfByName(ccPointCloud* pc, const QString& name)
{
	return cccompat::sfByName(pc, name.toStdString());
}
} // namespace

qSlamGround::qSlamGround(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamGround/info.json")
{
}

void qSlamGround::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		hasCloud |= (e && e->isA(CC_TYPES::POINT_CLOUD));
	if (m_action)
		m_action->setEnabled(hasCloud);
}

QList<QAction*> qSlamGround::getActions()
{
	if (!m_action)
	{
		m_action = new QAction("Klasifikácia terénu", this);
		m_action->setToolTip(QString::fromUtf8("Terén do poľa Classification (trieda 2) a výška nad terénom (HeightAboveGround).\n"
		                                       "Použijú ho TreeSeg, SLAM vektorizácia (päta steny, kóty) aj ďalšie pluginy.\n") +
		                     slamkit::buildInfo());
		m_action->setIcon(getIcon());
		connect(m_action, &QAction::triggered, this, &qSlamGround::doGround);
	}
	// all SLAM plugins together: menu "SLAM", toolbar "SLAM", panel "SLAM" (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, QString::fromUtf8("Terén"), 20, {m_action});
	return {m_action};
}


// =====================================================================================
// terrain classification

namespace
{

struct GroundSettings
{
	groundcore::Params p;
	ccPointCloud* external = nullptr;
	ccPointCloud* trajectory = nullptr;
	bool extClass2 = true;
	bool align = true;
	bool skipNoise = true;    //!< points of class 7 / 18 (reflections, ghosts) are never terrain
	bool legacyFields = false; //!< also "SN Ground" / "SN HAG" (older builds of SLAM normals)
	int method = 0;            //!< 0 = SLAM (levels, trajectory, normals), 1 = forest: the terrain of TreeSeg
};

bool groundDialog(QWidget* parent, ccMainAppInterface* app, ccPointCloud* pc, GroundSettings& s)
{
	QDialog dlg(parent);
	dlg.setWindowTitle("Klasifikácia terénu");
	auto* v = new QVBoxLayout(&dlg);
	auto* info = new QLabel(QString("Mračno: <b>%1</b> (%2 mil. bodov)%3")
	                            .arg(pc->getName())
	                            .arg(double(pc->size()) / 1e6, 0, 'f', 1)
	                            .arg(pc->hasNormals() ? QString() : QString("<br><font color='#c06000'>Mračno nemá normály – steny sa vylúčia len podľa výšky.</font>")));
	info->setWordWrap(true);
	v->addWidget(info);
	auto spin = [](double lo, double hi, double val, int dec, double step, const QString& suffix, const QString& tip) {
		auto* sb = new QDoubleSpinBox;
		sb->setRange(lo, hi);
		sb->setDecimals(dec);
		sb->setSingleStep(step);
		sb->setValue(val);
		sb->setSuffix(suffix);
		sb->setToolTip(tip);
		return sb;
	};
	QSettings st;
	st.beginGroup("qSlamNormals/Ground");
	auto* cell = spin(0.05, 5, st.value("cell", 0.25).toDouble(), 2, 0.05, " m", "Bunka modelu terénu");
	auto* window = spin(1, 50, st.value("window", 6.0).toDouble(), 1, 0.5, " m",
	                    "Okno robustného filtra. Objekty na teréne (autá, stánky) menšie ako asi polovica okna sa odstránia.\nVäčšie okno = odolnejšie, ale menej kopíruje ostré zmeny terénu.");
	auto* step = spin(0.05, 3, st.value("maxStep", 0.30).toDouble(), 2, 0.05, " m", "Bunka vyššia ako toto nad svojím okolím nie je terén (autá, lavičky, sokle)");
	auto* tol = spin(0.01, 1, st.value("tolerance", 0.08).toDouble(), 2, 0.01, " m", "Body najviac takto nad modelom terénu sú terén");
	auto* below = spin(0.01, 2, st.value("below", 0.20).toDouble(), 2, 0.05, " m", "… a najviac takto pod ním");
	auto* slope = spin(5, 85, st.value("maxSlope", 40.0).toDouble(), 0, 5, QString::fromUtf8("°"), "Strmšie plochy (podľa normály) nie sú terén – steny, čelá obrubníkov, schodov");
	auto* minArea = spin(1, 10000, st.value("minLevelArea", 25.0).toDouble(), 0, 5, QString::fromUtf8(" m²"),
	                     "Terén môže mať viac úrovní (oporné múry, terasy, kaskády): súvislá plocha terénu sa ponechá,\n"
	                     "ak je aspoň takto veľká alebo leží pod trajektóriou. Menšie vyvýšené plochy (strechy áut, stánky) nie sú terén.");
	auto* second = new QCheckBox(QString::fromUtf8("Druhá šanca: rampy a svahy napojené plynulo na terén"));
	second->setToolTip(QString::fromUtf8("Bunky, ktoré filter vyradil, ale na prijatý terén nadväzujú plynulo (bez schodu medzi susednými\n"
	                                     "bunkami) – rampa do garáže, strmý vjazd, okraj svahu – sa vrátia do terénu. Autá, sokle a lavice nie\n"
	                                     "(majú na okraji schod)."));
	second->setChecked(st.value("secondChance", true).toBool());
	auto* useN = new QCheckBox("Použiť normály (vylúčiť strmé plochy)");
	useN->setChecked(pc->hasNormals() && st.value("useNormals", true).toBool());
	useN->setEnabled(pc->hasNormals());
	auto* preset = new QComboBox;
	preset->addItems({QString::fromUtf8("— vlastné —"), QString::fromUtf8("Zástavba / exteriér"), QString::fromUtf8("Interiér"),
	                  QString::fromUtf8("Les (ako TreeSeg)")});
	preset->setToolTip(QString::fromUtf8("Nastaví parametre: zástavba a interiér ako doteraz v SLAM normálach, les ako terén v TreeSeg\n"
	                                     "(bunka 0,5 m, okno 3,5 m, schod 0,5 m, +0,15 m, bez malých úrovní)"));
	QObject::connect(preset, QOverload<int>::of(&QComboBox::activated), &dlg, [=](int k) {
		struct P
		{
			double cell, window, step, tol, below, slope, area;
		};
		static const P presets[] = {{0.25, 6.0, 0.30, 0.08, 0.20, 40, 25}, {0.25, 6.0, 0.30, 0.08, 0.20, 40, 25}, {0.5, 3.5, 0.5, 0.15, 0.20, 50, 2000}};
		if (k < 1 || k > 3)
			return;
		const P& q = presets[k - 1];
		cell->setValue(q.cell), window->setValue(q.window), step->setValue(q.step), tol->setValue(q.tol);
		below->setValue(q.below), slope->setValue(q.slope), minArea->setValue(q.area);
	});
	auto* method = new QComboBox;
	method->addItems({QString::fromUtf8("SLAM (úrovne, trajektória, normály)"), QString::fromUtf8("Les – terén ako TreeSeg")});
	method->setCurrentIndex(st.value("method", 0).toInt());
	method->setToolTip(QString::fromUtf8("Les: rovnaký algoritmus a výsledok ako terén v TreeSeg (bunka, okno, schod, tolerancia);\n"
	                                     "úrovne, trajektória a normály sa nepoužijú"));
	QObject::connect(preset, QOverload<int>::of(&QComboBox::activated), &dlg, [method](int k) {
		if (k >= 1)
			method->setCurrentIndex(k == 3 ? 1 : 0);
	});
	auto* skipNoise = new QCheckBox(QString::fromUtf8("Vynechať šum (triedy 7 a 18 – odrazy z Ghostov)"));
	skipNoise->setChecked(st.value("skipNoise", true).toBool());
	skipNoise->setToolTip(QString::fromUtf8("Body označené ako šum netvoria model terénu a nikdy nie sú terén (odrazy vody a zrkadiel pod terénom)"));
	auto* legacy = new QCheckBox(QString::fromUtf8("Zapísať aj „SN Ground“ / „SN HAG“ (pre staré buildy SLAM normál)"));
	legacy->setChecked(st.value("legacyFields", false).toBool());
	auto* form = new QFormLayout;
	// job profile: Interior -> Interior, Exterior / Garden -> built-up, Forest -> the terrain of TreeSeg
	auto applyProfile = [preset](int prof) {
		const int k = prof == slamkit::PROFILE_INTERIOR ? 2 : (prof == slamkit::PROFILE_FOREST ? 3 : 1);
		preset->setCurrentIndex(k);
		emit preset->activated(k);
	};
	form->addRow(QString::fromUtf8("Profil zákazky:"), slamkit::profileCombo(pc, applyProfile));
	form->addRow(QString::fromUtf8("Predvoľba:"), preset);
	form->addRow(QString::fromUtf8("Metóda:"), method);
	form->addRow("Bunka modelu:", cell);
	form->addRow("Okno filtra:", window);
	form->addRow("Max. schod terénu:", step);
	form->addRow("Tolerancia nad terénom:", tol);
	form->addRow("Tolerancia pod terénom:", below);
	form->addRow("Max. sklon terénu:", slope);
	form->addRow("Min. plocha úrovne:", minArea);
	form->addRow(useN);
	form->addRow(second);
	form->addRow(skipNoise);
	form->addRow(legacy);
	v->addLayout(form);

	auto* gExt = new QGroupBox("Terén z iného mračna (napr. letecký lidar)");
	gExt->setCheckable(true);
	gExt->setChecked(false);
	auto* fe = new QFormLayout(gExt);
	auto* extCombo = new QComboBox;
	std::vector<ccPointCloud*> others;
	if (ccHObject* root = app->dbRootObject())
	{
		ccHObject::Container all;
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
		for (ccHObject* e : all)
		{
			ccPointCloud* o = ccHObjectCaster::ToPointCloud(e);
			if (o && o != pc && o->size() >= 10)
			{
				others.push_back(o);
				extCombo->addItem(QString("%1 (%2 bodov)").arg(o->getName()).arg(o->size()));
			}
		}
	}
	auto* extC2 = new QCheckBox("Len body triedy 2 (pole „Classification“), ak ho mračno má");
	extC2->setChecked(st.value("extClass2", true).toBool());
	auto* extAlign = new QCheckBox("Dorovnať výšku na SLAM terén (medián rozdielu)");
	extAlign->setChecked(st.value("extAlign", true).toBool());
	fe->addRow("Mračno:", extCombo);
	fe->addRow(extC2);
	fe->addRow(extAlign);
	gExt->setEnabled(!others.empty());
	v->addWidget(gExt);
	auto* trajCombo = new QComboBox;
	trajCombo->addItem(QString::fromUtf8("— bez trajektórie —"));
	for (ccPointCloud* o : others)
		trajCombo->addItem(QString("%1 (%2 bodov)").arg(o->getName()).arg(o->size()));
	trajCombo->setToolTip("Trajektória skenera (mračno bodov): plochy terénu, po ktorých sa chodilo, sa ponechajú vždy –\n"
	                      "aj malé terasy a schody medzi opornými múrmi");
	{
		const QString last = st.value("trajectory", QString()).toString();
		for (int i = 1; i < trajCombo->count(); ++i)
			if (!last.isEmpty() && others[size_t(i - 1)]->getName() == last)
				trajCombo->setCurrentIndex(i);
	}
	auto* trajRow = new QFormLayout;
	trajRow->addRow("Trajektória:", trajCombo);
	v->addLayout(trajRow);
	auto* hint = new QLabel("Vnútri budov sa za terén považuje najnižšia podlaha. Pre hranu stena–terén sa používa len terén pred stenou.");
	hint->setWordWrap(true);
	v->addWidget(hint);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	if (slamkit::profileChangedFor("qSlamNormals/Ground", pc))
		applyProfile(slamkit::jobProfile(pc));
	if (dlg.exec() != QDialog::Accepted)
		return false;

	s.p.cell = cell->value();
	s.p.window = window->value();
	s.p.maxStep = step->value();
	s.p.tolerance = tol->value();
	s.p.below = below->value();
	s.p.maxSlopeDeg = slope->value();
	s.p.useNormals = useN->isChecked();
	s.p.minLevelArea = minArea->value();
	s.p.secondChance = second->isChecked();
	st.setValue("secondChance", s.p.secondChance);
	s.trajectory = trajCombo->currentIndex() > 0 ? others[size_t(trajCombo->currentIndex() - 1)] : nullptr;
	st.setValue("minLevelArea", s.p.minLevelArea);
	st.setValue("trajectory", s.trajectory ? s.trajectory->getName() : QString());
	s.external = (gExt->isChecked() && extCombo->currentIndex() >= 0 && size_t(extCombo->currentIndex()) < others.size()) ? others[size_t(extCombo->currentIndex())] : nullptr;
	s.extClass2 = extC2->isChecked();
	s.align = extAlign->isChecked();
	s.skipNoise = skipNoise->isChecked();
	s.method = method->currentIndex();
	st.setValue("method", s.method);
	s.legacyFields = legacy->isChecked();
	st.setValue("skipNoise", s.skipNoise);
	st.setValue("legacyFields", s.legacyFields);
	st.setValue("cell", s.p.cell);
	st.setValue("window", s.p.window);
	st.setValue("maxStep", s.p.maxStep);
	st.setValue("tolerance", s.p.tolerance);
	st.setValue("below", s.p.below);
	st.setValue("maxSlope", s.p.maxSlopeDeg);
	st.setValue("useNormals", s.p.useNormals);
	st.setValue("extClass2", s.extClass2);
	st.setValue("extAlign", s.align);
	st.endGroup();
	return true;
}

} // namespace

void qSlamGround::doGround()
{
	if (!m_app)
		return;
	const std::vector<ccPointCloud*> clouds = selectedClouds(m_app);
	if (clouds.empty())
	{
		m_app->dispToConsole(kTag() + "Vyber mračno bodov", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	ccPointCloud* pc = clouds.front();
	GroundSettings gs;
	if (!groundDialog(m_app->getMainWindow(), m_app, pc, gs))
		return;

	// external terrain in the local coordinates of this cloud (the clouds may have different shifts)
	std::vector<float> ext;
	if (gs.external)
	{
		ccPointCloud* e = gs.external;
		CCCoreLib::ScalarField* cls = gs.extClass2 ? sfByName(e, "Classification") : nullptr;
		ext.reserve(3 * size_t(e->size()));
		for (unsigned i = 0; i < e->size(); ++i)
		{
			if (cls && std::lround(cls->getValue(i)) != 2)
				continue;
			const CCVector3 P = pc->toLocal3pc<double>(e->toGlobal3d<PointCoordinateType>(*e->getPoint(i)));
			ext.insert(ext.end(), {P.x, P.y, P.z});
		}
		m_app->dispToConsole(kTag() + QString("Terén: externé mračno '%1', %2 bodov%3")
		                                  .arg(e->getName())
		                                  .arg(ext.size() / 3)
		                                  .arg(cls ? QString(" triedy 2") : QString()));
	}
	// trajectory in the local coordinates of this cloud (thinned out: a position every ~0.5 m is enough)
	std::vector<std::array<double, 3>> traj;
	if (gs.trajectory)
	{
		ccPointCloud* t = gs.trajectory;
		const unsigned stride = std::max(1u, t->size() / 50000);
		for (unsigned i = 0; i < t->size(); i += stride)
		{
			const CCVector3d G = t->toGlobal3d<PointCoordinateType>(*t->getPoint(i));
			const CCVector3d L = pc->toLocal3d<double>(G);
			traj.push_back({L.x, L.y, L.z});
		}
		gs.p.trajectory = &traj;
		m_app->dispToConsole(kTag() + QString("Terén: trajektória '%1', %2 polôh").arg(t->getName()).arg(traj.size()));
	}
	groundcore::External ge;
	ge.xyz = ext.empty() ? nullptr : ext.data();
	ge.n = ext.size() / 3;
	ge.alignHeight = gs.align;

	const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
	const size_t n = pc->size();
	groundcore::NormalZ nz;
	if (pc->hasNormals() && gs.p.useNormals)
		nz = [pc](size_t i) { return float(pc->getPointNormal(unsigned(i)).z); };
	// noise (reflections / ghosts, classes 7 and 18) never shapes or becomes terrain
	CCCoreLib::ScalarField* clsField = cccompat::sfByName(pc, "Classification");
	if (gs.skipNoise && clsField)
		gs.p.skip = [clsField](size_t i) {
			const long c = std::lround(clsField->getValue(unsigned(i)));
			return c == 7 || c == 18;
		};
	groundcore::Result R;
	QElapsedTimer timer;
	timer.start();
	QString error;
	const bool ok = runWithProgress(
	    m_app->getMainWindow(), QString("Klasifikácia terénu '%1'").arg(pc->getName()),
	    [&](const slamkit::Progress& progress) {
		    if (gs.method == 1)
		    {
			    // forest: exactly the terrain of TreeSeg (shared code: qTreeSeg/core)
			    treeseg::Params tp;
			    tp.dtmCell = gs.p.cell;
			    tp.dtmWindow = gs.p.window;
			    tp.dtmMaxStep = gs.p.maxStep;
			    tp.groundTolerance = gs.p.tolerance;
			    std::vector<uint8_t> skip;
			    if (gs.p.skip)
			    {
				    skip.resize(n);
				    for (size_t i = 0; i < n; ++i)
					    skip[i] = gs.p.skip(i) ? 1 : 0;
				    tp.skip = skip.data();
			    }
			    std::vector<double> extD(ext.begin(), ext.end());
			    treeseg::ExternalGround te;
			    te.xyz = extD.empty() ? nullptr : extD.data();
			    te.n = extD.size() / 3;
			    te.alignHeight = gs.align;
			    treeseg::GroundOnly g = treeseg::groundOnly(
			        xyz, n, tp, [&progress](int pct, const std::string& msg) { return progress(msg.c_str(), pct / 100.0); }, te.n ? &te : nullptr);
			    R.ok = !g.cancelled && g.error.empty();
			    R.cancelled = g.cancelled;
			    R.error = g.error;
			    R.log = g.log;
			    R.ground = std::move(g.ground);
			    R.hag = std::move(g.hag);
			    return;
		    }
		    R = groundcore::classify(xyz, n, nz, gs.p, ge.n ? &ge : nullptr, [&progress](const char* s, double f) { return progress(s, f); });
	    },
	    error, "SLAM terén");
	if (!ok || !R.ok)
	{
		const QString msg = R.cancelled ? QString("Prerušené.")
		                                : (!error.isEmpty() ? error : (R.error == "no terrain found" ? QString("Nenašiel sa žiadny terén.") : QString::fromStdString(R.error)));
		m_app->dispToConsole(kTag() + "Klasifikácia terénu: " + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	// the contract of the SLAM plugins (TreeSeg, SLAM vectorization, Ghosts...):
	//  Classification: new terrain = 2, former terrain that is not terrain any more = 1, every other
	//  class stays (vegetation 3-5, buildings 6, noise 7 / 18...); created when missing (others = 1)
	//  HeightAboveGround: height above the terrain model (m)
	// in place when the field exists (no copy of a 2-10 GB cloud's classes)
	size_t was2 = 0;
	int cIdx = pc->getScalarFieldIndexByName("Classification");
	if (clsField && cIdx >= 0)
	{
		for (size_t i = 0; i < n; ++i)
		{
			if (R.ground[i])
				clsField->setValue(unsigned(i), ScalarType(2));
			else if (std::lround(clsField->getValue(unsigned(i))) == 2)
				clsField->setValue(unsigned(i), ScalarType(1)), ++was2;
		}
		clsField->computeMinAndMax();
	}
	else
		cIdx = cccompat::setScalarFieldFn(pc, "Classification", n, [&R](size_t i) { return R.ground[i] ? 2.0f : 1.0f; });
	cccompat::setScalarFieldFn(pc, "HeightAboveGround", n, [&R](size_t i) { return R.hag[i]; });
	if (gs.legacyFields)
	{
		cccompat::setScalarFieldFn(pc, "SN Ground", n, [&R](size_t i) { return float(R.ground[i]); });
		cccompat::setScalarFieldFn(pc, "SN HAG", n, [&R](size_t i) { return R.hag[i]; });
	}
	pc->setMetaData("Ground.Source", QString("qSlamGround"));
	pc->setMetaData("Ground.Build", slamkit::buildInfo());
	pc->setMetaData("Ground.Date", QDateTime::currentDateTime().toString(Qt::ISODate));
	pc->setMetaData("Ground.Method", gs.method == 1 ? QString("Forest (TreeSeg)") : QString("SLAM"));
	pc->setMetaData("Ground.Params", QString("cell %1, window %2, step %3, +%4 / -%5 m, slope %6, level %7 m2%8")
	                                     .arg(gs.p.cell).arg(gs.p.window).arg(gs.p.maxStep).arg(gs.p.tolerance).arg(gs.p.below)
	                                     .arg(gs.p.maxSlopeDeg).arg(gs.p.minLevelArea).arg(gs.p.trajectory ? ", trajectory" : ""));
	if (cIdx >= 0)
	{
		pc->setCurrentDisplayedScalarField(cIdx);
		pc->showSF(true);
	}
	if (was2)
		m_app->dispToConsole(kTag() + QString("%1 bodov s triedou 2 už nie je terén (trieda 1)").arg(was2));
	pc->prepareDisplayForRefresh();
	for (const QString& line : QString::fromStdString(R.log).split('\n', Qt::SkipEmptyParts))
		m_app->dispToConsole(kTag() + line);
	m_app->dispToConsole(kTag() + QString("Terén: %1 z %2 bodov (%3 %), %4 s%5")
	                                  .arg(R.groundCount)
	                                  .arg(n)
	                                  .arg(100.0 * double(R.groundCount) / double(std::max<size_t>(1, n)), 0, 'f', 1)
	                                  .arg(double(timer.elapsed()) / 1000.0, 0, 'f', 1)
	                                  .arg(R.externalUsed ? QString(", externý terén posunutý o %1 m").arg(R.externalOffset, 0, 'f', 3) : QString()));
	m_app->updateUI();
	m_app->refreshAll();
}
