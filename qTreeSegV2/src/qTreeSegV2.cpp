#include "qTreeSegV2.h"
#include "SlamUi.h"

#include "BuildInfo.h"
#include "CCCompat.h"
#include "CloudUtil.h"
#include "JobProfile.h"
#include "RunProgress.h"
#include "ShowInView.h"
#include "TreeSeg2Core.h"

// CloudCompare
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QSettings>
#include <QStandardPaths>
#include <QTextStream>
#include <QToolButton>
#include <QVBoxLayout>

// std
#include <cmath>
#include <vector>

static_assert(std::is_same<PointCoordinateType, float>::value, "qTreeSegV2 expects float point coordinates");
static_assert(sizeof(CCVector3) == 3 * sizeof(float), "qTreeSegV2 expects packed CCVector3");

namespace
{
constexpr double kPi = 3.14159265358979323846; // M_PI is not standard (MSVC)

QString kTag()
{
	return QStringLiteral("[TreeSeg V2] ");
}

struct Settings
{
	treeseg2::Params p;
	bool useSlamGround = true;
	bool overwrite = false;
	bool circles = true;
	QString csv;
};

//! defaults of the job profile (interior / exterior / forest / garden)
void profileDefaults(int profile, treeseg2::Params& p)
{
	p = treeseg2::Params();
	switch (profile)
	{
	case slamkit::PROFILE_FOREST:
		p.minHeightNoStem = 3.0;
		break;
	case slamkit::PROFILE_GARDEN:
		p.minHeightNoStem = 3.0;
		break;
	default: // built-up areas: hedges, kiosks and roofs make tops without stems
		p.minHeightNoStem = 3.0;
		break;
	}
}

bool hasSlamGround(const ccPointCloud* pc)
{
	return pc && pc->getMetaData("Ground.Source").toString() == "qSlamGround" && pc->getScalarFieldIndexByName("Classification") >= 0;
}

bool settingsDialog(QWidget* parent, ccPointCloud* pc, Settings& s)
{
	QSettings st;
	st.beginGroup("qTreeSegV2");
	QDialog dlg(parent);
	dlg.setWindowTitle("TreeSeg V2 – náhľad");
	auto* v = new QVBoxLayout(&dlg);
	auto* info = new QLabel(QString("Mračno: <b>%1</b> (%2 mil. bodov)<br>"
	                                "<font color='#606060'>Nové jadro: kandidáti → kmeň → rast po konároch → stromy bez kmeňa podľa vrcholu → kontrola každého stromu. "
	                                "Neisté stromy majú značku skontrolovať.</font>")
	                            .arg(pc->getName())
	                            .arg(double(pc->size()) / 1e6, 0, 'f', 1));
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
	treeseg2::Params d;
	profileDefaults(slamkit::jobProfile(pc), d);
	auto* form = new QFormLayout;
	auto* dbh = spin(2, 100, st.value("minDbh", d.minDbh * 100).toDouble(), 0, 1, " cm",
	                 "Strom od tohto DBH (hrúbka kmeňa v 1,3 m). Viackmeňový strom podľa náhradného DBH √(Σ d²).\n"
	                 "Tenšie kmene sú kroviny / podrast.");
	auto* stemH = spin(1, 10, st.value("minHeightStem", d.minHeightStem).toDouble(), 1, 0.1, " m",
	                   "Najnižší strom s jasne viditeľným kmeňom (mladé ovocné stromy majú 1,5–3 m).");
	auto* hidden = spin(1, 30, st.value("minHeightNoStem", d.minHeightNoStem).toDouble(), 1, 0.5, " m",
	                    "Strom, ktorému nevidno kmeň (husté ihličnany), oddelí sa podľa vrcholu.\n"
	                    "Nižšie objekty bez kmeňa sú kroviny.");
	auto* cell = spin(0.1, 1.0, st.value("chmCell", d.chmCell).toDouble(), 2, 0.05, " m", "Bunka modelu výšok korún (CHM)");
	auto* profile = slamkit::profileCombo(pc, [&](int prof) {
		treeseg2::Params q;
		profileDefaults(prof, q);
		hidden->setValue(q.minHeightNoStem);
	});
	form->addRow("Profil zákazky:", profile);
	form->addRow("Strom od DBH:", dbh);
	form->addRow("Strom s kmeňom od výšky:", stemH);
	form->addRow("Strom bez naskenovaného kmeňa od:", hidden);
	form->addRow("Bunka CHM:", cell);
	v->addLayout(form);

	auto* useGround = new QCheckBox("Terén zo SLAM terénu (Classification = 2)");
	const bool slamGround = hasSlamGround(pc);
	useGround->setEnabled(slamGround);
	useGround->setChecked(slamGround && st.value("useSlamGround", true).toBool());
	useGround->setToolTip(slamGround ? QString("Mračno má terén z pluginu SLAM terén – použije sa priamo.")
	                                 : QString("Mračno nemá terén z pluginu SLAM terén – terén sa vypočíta tým istým motorom."));
	v->addWidget(useGround);
	const bool hasIds = pc->getScalarFieldIndexByName("TreeID") >= 0;
	auto* overwrite = new QCheckBox(hasIds ? "Prepísať existujúce TreeID / TreeClass" : "Zapísať TreeID / TreeClass");
	overwrite->setChecked(!hasIds || st.value("overwrite", false).toBool());
	overwrite->setEnabled(hasIds);
	overwrite->setToolTip("Zapnuté: výsledok ide do TreeID / TreeClass – editor stromov (TreeSeg) ho vie hneď upraviť.\n"
	                      "Vypnuté: výsledok ide do TreeID_V2 / TreeClass_V2 (porovnanie s V1 na tom istom mračne).");
	v->addWidget(overwrite);
	auto* circles = new QCheckBox("Kruhy DBH kmeňov a polohy stromov do DB Tree");
	circles->setChecked(st.value("circles", true).toBool());
	v->addWidget(circles);

	auto* csvRow = new QHBoxLayout;
	auto* csvEdit = new QLineEdit(st.value("csv", QString()).toString());
	csvEdit->setPlaceholderText("tabuľka stromov CSV (prázdne = neukladať)");
	auto* browse = new QToolButton;
	browse->setText("…");
	QObject::connect(browse, &QToolButton::clicked, &dlg, [&]() {
		const QString start = csvEdit->text().isEmpty() ? QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation) + "/" + pc->getName() + "_stromy_V2.csv"
		                                                : csvEdit->text();
		const QString f = QFileDialog::getSaveFileName(&dlg, "Tabuľka stromov", start, "CSV (*.csv)");
		if (!f.isEmpty())
			csvEdit->setText(f);
	});
	csvRow->addWidget(new QLabel("CSV:"));
	csvRow->addWidget(csvEdit, 1);
	csvRow->addWidget(browse);
	v->addLayout(csvRow);

	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	if (dlg.exec() != QDialog::Accepted)
		return false;

	s.p.minDbh = dbh->value() / 100.0;
	s.p.minHeightNoStem = hidden->value();
	s.p.minHeightStem = stemH->value();
	s.p.chmCell = cell->value();
	s.useSlamGround = useGround->isChecked();
	s.overwrite = overwrite->isChecked();
	s.circles = circles->isChecked();
	s.csv = csvEdit->text().trimmed();
	st.setValue("minDbh", dbh->value());
	st.setValue("minHeightNoStem", hidden->value());
	st.setValue("minHeightStem", stemH->value());
	st.setValue("chmCell", cell->value());
	st.setValue("useSlamGround", s.useSlamGround);
	st.setValue("overwrite", s.overwrite);
	st.setValue("circles", s.circles);
	st.setValue("csv", s.csv);
	st.endGroup();
	return true;
}

//! closed circle (polyline) around (x, y, z), cloud coordinates
ccPolyline* circlePolyline(ccPointCloud* pc, double x, double y, double z, double r, const QString& name, const ccColor::Rgb& col)
{
	const int N = 36;
	auto* vert = new ccPointCloud("vertices");
	if (!vert->reserve(N))
	{
		delete vert;
		return nullptr;
	}
	for (int k = 0; k < N; ++k)
	{
		const double t = 2 * kPi * k / N;
		vert->addPoint(CCVector3(PointCoordinateType(x + r * std::cos(t)), PointCoordinateType(y + r * std::sin(t)), PointCoordinateType(z)));
	}
	vert->copyGlobalShiftAndScale(*pc);
	vert->setEnabled(false);
	auto* pl = new ccPolyline(vert);
	if (!pl->reserve(N))
	{
		delete pl;
		delete vert;
		return nullptr;
	}
	pl->addPointIndex(0, N);
	pl->setClosed(true);
	pl->addChild(vert);
	pl->copyGlobalShiftAndScale(*pc);
	pl->setColor(col);
	pl->showColors(true);
	pl->setWidth(2);
	pl->setName(name);
	return pl;
}

} // namespace

qTreeSegV2::qTreeSegV2(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qTreeSegV2/info.json")
{
}

void qTreeSegV2::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		hasCloud |= (e && e->isA(CC_TYPES::POINT_CLOUD));
	if (m_action)
		m_action->setEnabled(hasCloud);
}

QList<QAction*> qTreeSegV2::getActions()
{
	if (!m_action)
	{
		m_action = new QAction("Stromy V2 – náhľad", this);
		m_action->setToolTip(QString::fromUtf8("TreeSeg V2 (náhľad): kmene zdola (kružnice v rezoch), vrcholy zhora (CHM), párovanie,\n"
		                                       "poloha pri päte kmeňa, DBH ± presnosť, skóre spoľahlivosti. Zapíše TreeID / TreeClass.\n") +
		                     slamkit::buildInfo());
		m_action->setIcon(getIcon());
		connect(m_action, &QAction::triggered, this, &qTreeSegV2::doDetect);
	}
	slamkit::ui::addActions(m_app, nullptr, QString::fromUtf8("Stromy V2 (náhľad)"), 51, {m_action});
	return {m_action};
}

void qTreeSegV2::doDetect()
{
	if (!m_app)
		return;
	const std::vector<ccPointCloud*> clouds = slamkit::selectedClouds(m_app);
	if (clouds.size() != 1)
	{
		m_app->dispToConsole(kTag() + "Vyber jedno mračno bodov", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	ccPointCloud* pc = clouds.front();
	Settings s;
	if (!settingsDialog(m_app->getMainWindow(), pc, s))
		return;
	const size_t n = pc->size();
	const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));

	std::vector<uint8_t> ground;
	if (s.useSlamGround && hasSlamGround(pc))
	{
		CCCoreLib::ScalarField* cls = cccompat::sfByName(pc, "Classification");
		ground.resize(n);
		for (size_t i = 0; i < n; ++i)
			ground[i] = std::lround(cls->getValue(unsigned(i))) == 2 ? 1 : 0;
		s.p.ground = ground.data();
	}

	treeseg2::Result R;
	QElapsedTimer timer;
	timer.start();
	QString error;
	const bool ok = slamkit::runWithProgress(
	    m_app->getMainWindow(), QString("TreeSeg V2 '%1'").arg(pc->getName()),
	    [&](const slamkit::Progress& progress) { R = treeseg2::detect(xyz, n, s.p, [&progress](const char* st, double f) { return progress(st, f); }); }, error,
	    "TreeSeg V2");
	if (!ok || !R.ok)
	{
		const QString msg = R.cancelled ? QString("Prerušené.") : (!error.isEmpty() ? error : QString::fromStdString(R.error));
		m_app->dispToConsole(kTag() + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}

	// per point fields
	const std::string idName = s.overwrite ? "TreeID" : "TreeID_V2", clsName = s.overwrite ? "TreeClass" : "TreeClass_V2";
	const int idIdx = cccompat::setScalarFieldFn(pc, idName, n, [&R](size_t i) { return float(R.treeId[i]); });
	cccompat::setScalarFieldFn(pc, clsName, n, [&R](size_t i) { return float(R.cls[i]); });
	if (pc->getScalarFieldIndexByName("HeightAboveGround") < 0)
		cccompat::setScalarFieldFn(pc, "HeightAboveGround", n, [&R](size_t i) { return R.hag[i]; });
	if (idIdx >= 0)
	{
		pc->setCurrentDisplayedScalarField(idIdx);
		pc->showSF(true);
	}
	pc->setMetaData("TreeSegV2.Build", slamkit::buildInfo());
	pc->setMetaData("TreeSegV2.Date", QDateTime::currentDateTime().toString(Qt::ISODate));
	pc->setMetaData("TreeSegV2.Params", QString("DBH %1 cm, top without stem from %2 m, CHM %3 m%4")
	                                        .arg(s.p.minDbh * 100)
	                                        .arg(s.p.minHeightNoStem)
	                                        .arg(s.p.chmCell)
	                                        .arg(s.p.ground ? ", SLAM terrain" : ""));
	pc->prepareDisplayForRefresh();

	// trees in global coordinates (table)
	auto global = [pc](double x, double y, double z) { return pc->toGlobal3d<double>(CCVector3d(x, y, z)); };
	if (!s.csv.isEmpty())
	{
		treeseg2::Result G;
		G.stems = R.stems;
		G.trees = R.trees;
		for (auto& t : G.trees)
		{
			const CCVector3d g = global(t.x, t.y, t.z);
			t.x = g.x;
			t.y = g.y;
			t.z = g.z;
		}
		const double zero[3] = {0, 0, 0};
		QFile f(s.csv);
		if (f.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text))
		{
			f.write("\xEF\xBB\xBF"); // UTF-8 BOM: Excel shows the diacritics
			f.write(QByteArray::fromStdString(treeseg2::treesToCsv(G, zero)));
			m_app->dispToConsole(kTag() + "Tabuľka stromov: " + QDir::toNativeSeparators(s.csv));
		}
		else
			m_app->dispToConsole(kTag() + "Tabuľku sa nepodarilo uložiť: " + QDir::toNativeSeparators(s.csv), ccMainAppInterface::WRN_CONSOLE_MESSAGE);
	}

	// positions and DBH circles in the DB tree
	if (s.circles && !R.trees.empty())
	{
		auto* group = new ccHObject(QString("TreeSeg V2 – %1").arg(pc->getName()));
		auto* pos = new ccPointCloud("Stromy – päta kmeňa");
		if (pos->reserve(unsigned(R.trees.size())))
		{
			for (const auto& t : R.trees)
				pos->addPoint(CCVector3(PointCoordinateType(t.x), PointCoordinateType(t.y), PointCoordinateType(t.z)));
			pos->copyGlobalShiftAndScale(*pc);
			auto field = [&](const char* name, auto fn) {
				std::vector<float> v;
				for (const auto& t : R.trees)
					v.push_back(float(fn(t)));
				return cccompat::setScalarField(pos, name, v);
			};
			field("TreeID", [](const treeseg2::Tree& t) { return t.id; });
			field("DBH_cm", [](const treeseg2::Tree& t) { return t.dbh * 100; });
			field("DBH_pm_cm", [](const treeseg2::Tree& t) { return t.dbhSigma * 100; });
			field("Height_m", [](const treeseg2::Tree& t) { return t.height; });
			field("Stems", [](const treeseg2::Tree& t) { return double(t.stems.size()); });
			field("Check", [](const treeseg2::Tree& t) { return (t.flags & treeseg2::F_CHECK) ? 1.0 : 0.0; });
			const int sc = field("Score", [](const treeseg2::Tree& t) { return t.score; });
			if (sc >= 0)
			{
				pos->setCurrentDisplayedScalarField(sc);
				pos->showSF(true);
			}
			pos->setPointSize(8);
			group->addChild(pos);
		}
		else
			delete pos;
		auto* circles = new ccHObject("Kmene – DBH v 1,3 m");
		for (const auto& t : R.trees)
			for (int si : t.stems)
			{
				const treeseg2::Stem& st = R.stems[size_t(si)];
				const bool chk = (t.flags & treeseg2::F_CHECK) != 0;
				if (ccPolyline* pl = circlePolyline(pc, st.xAt(1.3), st.yAt(1.3), st.z + 1.3, 0.5 * st.dbh,
				                                    QString("Strom %1 – DBH %2 cm").arg(t.id).arg(st.dbh * 100, 0, 'f', 1),
				                                    chk ? ccColor::Rgb(255, 140, 0) : ccColor::Rgb(0, 200, 255)))
					circles->addChild(pl);
			}
		if (circles->getChildrenNumber())
			group->addChild(circles);
		else
			delete circles;
		if (ccHObject* parent = pc->getParent())
			parent->addChild(group);
		slamkit::addToDBShown(m_app, group, pc, nullptr, false, true, false, true);
	}

	for (const QString& line : QString::fromStdString(R.log).split('\n', Qt::SkipEmptyParts))
		m_app->dispToConsole(kTag() + line);
	m_app->dispToConsole(kTag() + QString("Hotovo za %1 s, výsledok v %2 / %3")
	                                  .arg(double(timer.elapsed()) / 1000.0, 0, 'f', 1)
	                                  .arg(QString::fromStdString(idName), QString::fromStdString(clsName)));
	m_app->updateUI();
	m_app->refreshAll();
}
