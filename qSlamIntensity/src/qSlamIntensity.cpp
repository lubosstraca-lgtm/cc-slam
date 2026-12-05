#include "qSlamIntensity.h"
#include "SlamUi.h"

#include "BuildInfo.h"
#include "CCCompat.h"
#include "CloudUtil.h"
#include "HesaiRaw.h"
#include "IntensityCore.h"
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
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QTextStream>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

static_assert(std::is_same<PointCoordinateType, float>::value, "qSlamIntensity expects float point coordinates");
static_assert(sizeof(CCVector3) == 3 * sizeof(float), "qSlamIntensity expects packed CCVector3");

namespace
{
QString kTag()
{
	return QStringLiteral("[SLAM intenzita] ");
}
const char* kOutField = "Intensity_norm";

//! the most likely intensity field
QString guessIntensityField(const ccPointCloud* pc)
{
	for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
	{
		const QString n = QString::fromStdString(pc->getScalarFieldName(int(i)));
		if (n.compare("Intensity", Qt::CaseInsensitive) == 0)
			return n;
	}
	for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
	{
		const QString n = QString::fromStdString(pc->getScalarFieldName(int(i)));
		if (n.contains("intens", Qt::CaseInsensitive) && n != kOutField)
			return n;
	}
	return {};
}

//! device / software of an OmniSLAM project (data/log.txt), empty if not found
QString projectInfo(const QString& folder)
{
	for (const QString& f : {folder + "/data/log.txt", folder + "/log.txt", folder + "/../data/log.txt"})
	{
		QFile file(f);
		if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
			continue;
		QString serial, sw;
		QTextStream in(&file);
		while (!in.atEnd())
		{
			const QString line = in.readLine();
			int k = line.indexOf("device serial number:");
			if (k >= 0)
				serial = line.mid(k + 21).trimmed();
			k = line.indexOf("software version:");
			if (k >= 0)
				sw = line.mid(k + 17).trimmed();
		}
		if (!serial.isEmpty() || !sw.isEmpty())
			return QString("%1, SW %2").arg(serial, sw);
	}
	return {};
}

QString rawSummary(const QString& folder, std::vector<std::string>* filesOut = nullptr)
{
	if (folder.trimmed().isEmpty())
		return QString::fromUtf8("<i>bez surových dát – len vzdialenosť, uhol dopadu a elevácia</i>");
	const std::vector<std::string> files = intnorm::findRawFiles(QDir::fromNativeSeparators(folder).toStdString());
	if (filesOut)
		*filesOut = files;
	if (files.empty())
		return QString::fromUtf8("<font color='#c06000'>V priečinku nie je data/lidar1.ls ani data/lidar_parts/lidar1_partNN.ls</font>");
	qint64 bytes = 0;
	for (const std::string& f : files)
		bytes += QFileInfo(QString::fromStdString(f)).size();
	const QString what = files.size() == 1 ? QFileInfo(QString::fromStdString(files.front())).fileName()
	                                       : QString::fromUtf8("%1 dielov lidar1_partNN.ls").arg(files.size());
	const QString info = projectInfo(QDir::fromNativeSeparators(folder));
	return QString::fromUtf8("<font color='#2a8a2a'>%1, %2 GB</font>%3").arg(what).arg(double(bytes) / 1e9, 0, 'f', 2).arg(info.isEmpty() ? QString() : " – " + info);
}

struct Settings
{
	intnorm::Params p;
	ccPointCloud* trajectory = nullptr;
	QString intensityField;
	QString rawFolder;
	bool useRaw = false;
	bool extraFields = true;
};

bool settingsDialog(QWidget* parent, ccMainAppInterface* app, const std::vector<ccPointCloud*>& clouds, Settings& s)
{
	ccPointCloud* pc = clouds.front();
	QDialog dlg(parent);
	dlg.setWindowTitle(QString::fromUtf8("Normalizácia intenzity"));
	auto* v = new QVBoxLayout(&dlg);
	size_t total = 0;
	for (ccPointCloud* c : clouds)
		total += c->size();
	auto* info = new QLabel(QString::fromUtf8("Mračná: <b>%1</b>%2 (%3 mil. bodov)<br>"
	                                          "Rozdiely intenzity medzi prechodmi sa odhadnú z prekrytov v samotnom mračne "
	                                          "(rovnaké miesto z rôznych prechodov) a opravia. Výsledok je nové pole <b>%4</b>, "
	                                          "pôvodná intenzita ostane.")
	                            .arg(pc->getName())
	                            .arg(clouds.size() > 1 ? QString::fromUtf8(" + %1 ďalšie").arg(clouds.size() - 1) : QString())
	                            .arg(double(total) / 1e6, 0, 'f', 1)
	                            .arg(kOutField));
	info->setWordWrap(true);
	v->addWidget(info);

	QSettings st;
	st.beginGroup("qSlamIntensity");
	auto* form = new QFormLayout;
	// intensity field
	auto* field = new QComboBox;
	for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
	{
		const QString n = QString::fromStdString(pc->getScalarFieldName(int(i)));
		if (n != kOutField)
			field->addItem(n);
	}
	field->setCurrentText(guessIntensityField(pc));
	form->addRow("Pole intenzity:", field);
	// GPS time
	const QString timeField = slamkit::guessTimeField(pc);
	auto* timeLbl = new QLabel(timeField.isEmpty() ? QString::fromUtf8("<font color='#c00000'>chýba – bez GPS času to nejde</font>") : timeField);
	form->addRow(QString::fromUtf8("GPS čas:"), timeLbl);
	// trajectory
	auto* traj = new QComboBox;
	const std::vector<const ccPointCloud*> excl(clouds.begin(), clouds.end());
	const std::vector<ccPointCloud*> cands = slamkit::trajectoryCandidates(app, excl);
	for (ccPointCloud* t : cands)
		traj->addItem(QString("%1 (%2 bodov)").arg(t->getName()).arg(t->size()));
	{
		const QString last = st.value("trajectory").toString();
		for (size_t i = 0; i < cands.size(); ++i)
			if (cands[i]->getName() == last)
				traj->setCurrentIndex(int(i));
	}
	traj->setToolTip(QString::fromUtf8("Trajektória skenera z toho istého spracovania (trajectory.las / trajectory.csv načítaná ako mračno s GPS časom)"));
	form->addRow(QString::fromUtf8("Trajektória:"), traj);
	v->addLayout(form);

	// raw data
	auto* gRaw = new QGroupBox(QString::fromUtf8("Surové dáta OmniSLAM (zatienenie krytom prístroja)"));
	auto* vr = new QVBoxLayout(gRaw);
	auto* row = new QHBoxLayout;
	auto* folder = new QLineEdit;
	folder->setPlaceholderText(QString::fromUtf8("priečinok projektu OmniSLAM (s podpriečinkom data)"));
	{
		QString f = pc->getMetaData("IntensityNorm.RawFolder").toString();
		if (f.isEmpty())
			f = st.value("rawFolder").toString();
		folder->setText(QDir::toNativeSeparators(f));
	}
	auto* browse = new QPushButton(QString::fromUtf8("…"));
	browse->setFixedWidth(32);
	row->addWidget(folder);
	row->addWidget(browse);
	vr->addLayout(row);
	auto* rawStatus = new QLabel;
	rawStatus->setWordWrap(true);
	vr->addWidget(rawStatus);
	auto* useAz = new QCheckBox(QString::fromUtf8("Použiť azimut hlavy XT32 (okraje krytu, citeľne lepší výsledok)"));
	useAz->setChecked(st.value("useAzimuth", true).toBool());
	vr->addWidget(useAz);
	auto* hintRaw = new QLabel(QString::fromUtf8("Priečinok so súborom <i>data/lidar1.ls</i> (surový záznam lidaru). Mračno a trajektória musia byť z toho "
	                                             "istého projektu. Bez surových dát sa opraví len vzdialenosť, uhol dopadu a elevácia lúča."));
	hintRaw->setWordWrap(true);
	vr->addWidget(hintRaw);
	auto refreshRaw = [=]() {
		std::vector<std::string> files;
		rawStatus->setText(rawSummary(folder->text(), &files));
		useAz->setEnabled(!files.empty());
	};
	QObject::connect(folder, &QLineEdit::textChanged, &dlg, refreshRaw);
	QObject::connect(browse, &QPushButton::clicked, &dlg, [=, &dlg]() {
		const QString d = QFileDialog::getExistingDirectory(&dlg, QString::fromUtf8("Priečinok projektu OmniSLAM"), folder->text());
		if (!d.isEmpty())
			folder->setText(QDir::toNativeSeparators(d));
	});
	refreshRaw();
	v->addWidget(gRaw);

	// advanced
	auto* gAdv = new QGroupBox(QString::fromUtf8("Rozšírené"));
	gAdv->setCheckable(true);
	gAdv->setChecked(false);
	auto* fa = new QFormLayout(gAdv);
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
	auto* radius = spin(0.005, 0.1, st.value("pairRadius", 0.02).toDouble(), 3, 0.005, " m", QString::fromUtf8("Body bližšie ako toto sa berú ako to isté miesto"));
	auto* gap = spin(5, 600, st.value("minPassGap", 30.0).toDouble(), 0, 5, " s", QString::fromUtf8("Dva body sú z rôznych prechodov, ak ich GPS čas delí aspoň toto"));
	auto* voxel = spin(0.05, 0.5, st.value("voxel", 0.15).toDouble(), 2, 0.05, " m", QString::fromUtf8("Veľkosť buniek pre normály a rovinnosť (uhol dopadu)"));
	auto* pairs = new QSpinBox;
	pairs->setRange(100, 10000);
	pairs->setSingleStep(100);
	pairs->setSuffix(QString::fromUtf8(" tis."));
	pairs->setValue(st.value("maxPairsK", 1500).toInt());
	pairs->setToolTip(QString::fromUtf8("Najviac párov na vyrovnanie (viac = pomalšie, presnejšie krivky)"));
	auto* gain = spin(1.2, 10, st.value("maxGain", 3.0).toDouble(), 1, 0.5, QString::fromUtf8(" ×"),
	                  QString::fromUtf8("Najväčšie zosilnenie / zoslabenie jedného bodu (body takmer celkom zatienené krytom)"));
	auto* edgeLo = spin(0, 180, st.value("edgeLo", 65.0).toDouble(), 0, 5, QString::fromUtf8("°"), QString::fromUtf8("Azimut XT32, pod ktorým je bod na okraji krytu"));
	auto* edgeHi = spin(180, 360, st.value("edgeHi", 300.0).toDouble(), 0, 5, QString::fromUtf8("°"), QString::fromUtf8("… a nad ktorým"));
	fa->addRow(QString::fromUtf8("Rovnaké miesto do:"), radius);
	fa->addRow(QString::fromUtf8("Iný prechod po:"), gap);
	fa->addRow(QString::fromUtf8("Bunka rovín:"), voxel);
	fa->addRow(QString::fromUtf8("Počet párov:"), pairs);
	fa->addRow(QString::fromUtf8("Max. korekcia bodu:"), gain);
	fa->addRow(QString::fromUtf8("Okraj krytu: azimut pod"), edgeLo);
	fa->addRow(QString::fromUtf8("… alebo nad"), edgeHi);
	v->addWidget(gAdv);
	auto* extra = new QCheckBox(QString::fromUtf8("Zapísať aj polia xt32_azimuth a housing_edge (okraj krytu)"));
	extra->setChecked(st.value("extraFields", true).toBool());
	v->addWidget(extra);

	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	bb->button(QDialogButtonBox::Ok)->setText(QString::fromUtf8("Spustiť"));
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	bb->button(QDialogButtonBox::Ok)->setEnabled(!timeField.isEmpty() && !cands.empty() && field->count() > 0);
	if (cands.empty())
		v->insertWidget(1, new QLabel(QString::fromUtf8("<font color='#c00000'>Načítaj trajektóriu (mračno s GPS časom).</font>")));
	if (dlg.exec() != QDialog::Accepted)
		return false;

	s.trajectory = cands[size_t(std::max(0, traj->currentIndex()))];
	s.intensityField = field->currentText();
	s.rawFolder = QDir::fromNativeSeparators(folder->text().trimmed());
	s.useRaw = !s.rawFolder.isEmpty() && useAz->isChecked() && !intnorm::findRawFiles(s.rawFolder.toStdString()).empty();
	s.extraFields = extra->isChecked();
	s.p.pairRadius = radius->value();
	s.p.minPassGap = gap->value();
	s.p.voxel = voxel->value();
	s.p.maxPairs = size_t(pairs->value()) * 1000;
	s.p.maxGain = gain->value();
	s.p.edgeLo = edgeLo->value();
	s.p.edgeHi = edgeHi->value();
	s.p.useAzimuth = s.useRaw;
	st.setValue("trajectory", s.trajectory->getName());
	st.setValue("rawFolder", s.rawFolder);
	st.setValue("useAzimuth", useAz->isChecked());
	st.setValue("extraFields", s.extraFields);
	st.setValue("pairRadius", s.p.pairRadius);
	st.setValue("minPassGap", s.p.minPassGap);
	st.setValue("voxel", s.p.voxel);
	st.setValue("maxPairsK", pairs->value());
	st.setValue("maxGain", s.p.maxGain);
	st.setValue("edgeLo", s.p.edgeLo);
	st.setValue("edgeHi", s.p.edgeHi);
	st.endGroup();
	return true;
}

//! time units per second from the step of the trajectory (OmniSLAM: microseconds, 10 Hz)
double unitsPerSecond(const slamkit::Trajectory& T)
{
	std::vector<double> dt;
	for (size_t i = 1; i < T.t.size(); i += std::max<size_t>(1, T.t.size() / 2000))
		if (T.t[i] > T.t[i - 1])
			dt.push_back(T.t[i] - T.t[i - 1]);
	if (dt.empty())
		return 1e6;
	std::nth_element(dt.begin(), dt.begin() + std::ptrdiff_t(dt.size() / 2), dt.end());
	const double med = dt[dt.size() / 2];
	return med >= 1000.0 ? 1e6 : (med >= 1.0 ? 1e3 : 1.0);
}

} // namespace

qSlamIntensity::qSlamIntensity(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamIntensity/info.json")
{
}

void qSlamIntensity::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		hasCloud |= (e && e->isA(CC_TYPES::POINT_CLOUD));
	if (m_action)
		m_action->setEnabled(hasCloud);
}

QList<QAction*> qSlamIntensity::getActions()
{
	if (!m_action)
	{
		m_action = new QAction(QString::fromUtf8("Normalizácia intenzity"), this);
		m_action->setToolTip(QString::fromUtf8("Vyrovná intenzitu medzi prechodmi skenera (vzdialenosť, uhol dopadu, elevácia lúča,\n"
		                                       "zo surových dát OmniSLAM aj zatienenie krytom). Nové pole Intensity_norm.\n"
		                                       "Vyber mračno (alebo všetky diely jedného projektu) a načítaj trajektóriu.\n") +
		                     slamkit::buildInfo());
		m_action->setIcon(getIcon());
		connect(m_action, &QAction::triggered, this, &qSlamIntensity::doNormalize);
	}
	// all SLAM plugins together: menu "SLAM", toolbar "SLAM", panel "SLAM" (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, QString::fromUtf8("Intenzita"), 15, {m_action});
	return {m_action};
}

void qSlamIntensity::doNormalize()
{
	if (!m_app)
		return;
	const std::vector<ccPointCloud*> clouds = slamkit::selectedClouds(m_app);
	if (clouds.empty())
	{
		m_app->dispToConsole(kTag() + QString::fromUtf8("Vyber mračno bodov"), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	Settings s;
	if (!settingsDialog(m_app->getMainWindow(), m_app, clouds, s))
		return;

	// inputs in the GUI thread: fields, trajectory (local frame of every cloud), common frame
	const size_t nc = clouds.size();
	std::vector<CCCoreLib::ScalarField*> timeSf(nc, nullptr);
	std::vector<std::vector<float>> intensity(nc);
	std::vector<slamkit::Trajectory> traj(nc);
	std::vector<intnorm::CloudData> data(nc);
	const CCVector3d shift0 = clouds.front()->getGlobalShift();
	for (size_t ci = 0; ci < nc; ++ci)
	{
		ccPointCloud* pc = clouds[ci];
		timeSf[ci] = cccompat::sfByName(pc, slamkit::guessTimeField(pc).toStdString());
		CCCoreLib::ScalarField* isf = cccompat::sfByName(pc, s.intensityField.toStdString());
		if (!timeSf[ci] || !isf)
		{
			m_app->dispToConsole(kTag() + QString::fromUtf8("Mračno '%1' nemá GPS čas alebo pole '%2'").arg(pc->getName(), s.intensityField),
			                     ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		if (std::fabs(pc->getGlobalScale() - 1.0) > 1e-9)
		{
			m_app->dispToConsole(kTag() + QString::fromUtf8("Mračno '%1' má globálnu mierku ≠ 1, nepodporované").arg(pc->getName()),
			                     ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		if (!slamkit::loadTrajectory(s.trajectory, QString(), pc, traj[ci]))
		{
			m_app->dispToConsole(kTag() + QString::fromUtf8("Trajektóriu '%1' sa nepodarilo načítať").arg(s.trajectory->getName()),
			                     ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		const unsigned n = pc->size();
		intensity[ci].resize(n);
		for (unsigned i = 0; i < n; ++i)
			intensity[ci][i] = float(isf->getValue(i));
		intnorm::CloudData& d = data[ci];
		d.n = n;
		d.xyz = reinterpret_cast<const float*>(pc->getPoint(0));
		d.intensity = intensity[ci].data();
		CCCoreLib::ScalarField* tsf = timeSf[ci];
		d.time = [tsf](size_t i) { return double(tsf->getValue(i)); };
		d.traj = &traj[ci];
		// global = local - shift -> common frame of the first cloud = local + (shift0 - shift)
		const CCVector3d sh = pc->getGlobalShift();
		d.shift[0] = shift0.x - sh.x, d.shift[1] = shift0.y - sh.y, d.shift[2] = shift0.z - sh.z;
	}
	s.p.unitsPerSecond = unitsPerSecond(traj.front());

	intnorm::RawLidar raw;
	std::vector<intnorm::Geometry> geom(nc);
	intnorm::Model model;
	intnorm::Report report;
	std::vector<intnorm::Output> outs(nc);
	std::string err, rawErr;
	bool rawOk = false;
	QElapsedTimer timer;
	timer.start();
	QString error;
	const bool ok = slamkit::runWithProgress(
	    m_app->getMainWindow(), QString::fromUtf8("Normalizácia intenzity"),
	    [&](const slamkit::Progress& progress) {
		    if (s.useRaw)
		    {
			    rawOk = intnorm::loadRaw(intnorm::findRawFiles(s.rawFolder.toStdString()), raw, rawErr, progress);
			    if (rawOk)
			    {
				    // the raw stream must cover the cloud (same project)
				    const double toUs = 1e6 / s.p.unitsPerSecond;
				    size_t in = 0, tot = 0;
				    for (size_t ci = 0; ci < nc; ++ci)
					    for (size_t i = 0; i < data[ci].n; i += std::max<size_t>(1, data[ci].n / 20000), ++tot)
					    {
						    const double t = data[ci].time(i) * toUs;
						    in += (t >= raw.firstTime() && t <= raw.lastTime()) ? 1 : 0;
					    }
				    if (tot && double(in) < 0.9 * double(tot))
				    {
					    rawOk = false;
					    rawErr = "the raw data do not cover the GPS time of the cloud (" + std::to_string(int(100.0 * double(in) / double(tot))) +
					             " %) - another project?";
				    }
			    }
			    s.p.useAzimuth = rawOk;
		    }
		    for (size_t ci = 0; ci < nc; ++ci)
			    if (!intnorm::computeGeometry(data[ci], s.p, geom[ci], err, progress))
				    return;
		    if (!intnorm::fit(data, geom, rawOk ? &raw : nullptr, s.p, model, report, err, progress))
			    return;
		    for (size_t ci = 0; ci < nc; ++ci)
			    intnorm::apply(data[ci], geom[ci], rawOk ? &raw : nullptr, model, s.p, outs[ci], progress);
		    intnorm::finishScale(data, outs, model);
	    },
	    error, QString::fromUtf8("SLAM intenzita"));
	if (s.useRaw && !rawOk && !rawErr.empty())
		m_app->dispToConsole(kTag() + QString::fromUtf8("Surové dáta sa nepoužijú: %1").arg(QString::fromStdString(rawErr)),
		                     ccMainAppInterface::WRN_CONSOLE_MESSAGE);
	if (!ok || !err.empty())
	{
		const QString msg = !error.isEmpty() ? error : (!err.empty() ? QString::fromStdString(err) : QString::fromUtf8("Prerušené."));
		m_app->dispToConsole(kTag() + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		QMessageBox::warning(m_app->getMainWindow(), QString::fromUtf8("Normalizácia intenzity"), msg);
		return;
	}

	// results
	const QString result = QString::fromUtf8("šum %1, medzi prechodmi pred %2, po %3 (odstránené %4 % systematickej časti), párov %5%6")
	                           .arg(report.noise, 0, 'f', 3)
	                           .arg(report.before, 0, 'f', 3)
	                           .arg(report.after, 0, 'f', 3)
	                           .arg(int(std::lround(100.0 * report.explained())))
	                           .arg(report.pairs)
	                           .arg(model.hasAz ? QString::fromUtf8(", s azimutom XT32") : QString());
	for (size_t ci = 0; ci < nc; ++ci)
	{
		ccPointCloud* pc = clouds[ci];
		const intnorm::Output& o = outs[ci];
		const int idx = cccompat::setScalarField(pc, kOutField, o.intensity);
		if (s.extraFields && rawOk)
		{
			cccompat::setScalarField(pc, "xt32_azimuth", o.azimuth);
			cccompat::setScalarFieldFn(pc, "housing_edge", o.edge.size(), [&o](size_t i) { return float(o.edge[i]); });
		}
		pc->setMetaData("IntensityNorm.Source", QString("qSlamIntensity"));
		pc->setMetaData("IntensityNorm.Build", slamkit::buildInfo());
		pc->setMetaData("IntensityNorm.Date", QDateTime::currentDateTime().toString(Qt::ISODate));
		pc->setMetaData("IntensityNorm.Field", s.intensityField);
		pc->setMetaData("IntensityNorm.Result", result);
		pc->setMetaData("IntensityNorm.Curves", QString::fromStdString(model.describe()));
		pc->setMetaData("IntensityNorm.Params", QString("pair %1 m, pass gap %2 s, voxel %3 m, max gain %4, housing edge %5-%6 deg, scale %7")
		                                            .arg(s.p.pairRadius).arg(s.p.minPassGap).arg(s.p.voxel).arg(s.p.maxGain)
		                                            .arg(s.p.edgeLo).arg(s.p.edgeHi).arg(model.scale, 0, 'f', 4));
		if (rawOk)
			pc->setMetaData("IntensityNorm.RawFolder", s.rawFolder);
		if (idx >= 0)
		{
			pc->setCurrentDisplayedScalarField(idx);
			pc->showSF(true);
		}
		pc->prepareDisplayForRefresh();
		m_app->dispToConsole(kTag() + QString::fromUtf8("'%1': %2 bodov opravených z %3%4")
		                                  .arg(pc->getName())
		                                  .arg(o.posed)
		                                  .arg(pc->size())
		                                  .arg(rawOk ? QString::fromUtf8(", na okraji krytu %1 (%2 %)").arg(o.edgeCount).arg(100.0 * double(o.edgeCount) / double(std::max<size_t>(1, pc->size())), 0, 'f', 1)
		                                             : QString()));
	}
	if (rawOk)
		m_app->dispToConsole(kTag() + QString::fromUtf8("Surové dáta: %1 paketov XT32, %2–%3 s").arg(raw.packets()).arg(raw.firstTime() / 1e6, 0, 'f', 1).arg(raw.lastTime() / 1e6, 0, 'f', 1));
	for (const QString& line : QString::fromStdString(report.log).split('\n', Qt::SkipEmptyParts))
		m_app->dispToConsole(kTag() + line);
	m_app->dispToConsole(kTag() + QString::fromUtf8("Hotovo za %1 s").arg(double(timer.elapsed()) / 1000.0, 0, 'f', 1));
	m_app->updateUI();
	m_app->refreshAll();
	QMessageBox::information(m_app->getMainWindow(), QString::fromUtf8("Normalizácia intenzity"),
	                         QString::fromUtf8("Nové pole %1.\n\nRozptyl intenzity toho istého miesta (log, robustná smer. odchýlka):\n"
	                                           "  šum senzora: %2\n  medzi prechodmi pred: %3\n  po korekcii: %4\n\n"
	                                           "Odstránené %5 % systematickej časti%6.\nKrivky sú v metadátach mračna (IntensityNorm.Curves).")
	                             .arg(kOutField)
	                             .arg(report.noise, 0, 'f', 3)
	                             .arg(report.before, 0, 'f', 3)
	                             .arg(report.after, 0, 'f', 3)
	                             .arg(int(std::lround(100.0 * report.explained())))
	                             .arg(model.hasAz ? QString::fromUtf8(" (so zatienením krytom zo surových dát)") : QString::fromUtf8(" (bez surových dát)")));
}
