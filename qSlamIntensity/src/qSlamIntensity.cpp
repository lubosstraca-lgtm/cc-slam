#include "qSlamIntensity.h"
#include "SlamUi.h"

#include "BuildInfo.h"
#include "CCCompat.h"
#include "CloudUtil.h"
#include "HesaiRaw.h"
#include "IntensityWindow.h"
#include "IntensityCore.h"
#include "RunProgress.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QDateTime>
#include <QElapsedTimer>
#include <QMainWindow>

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
	// a trajectory just loaded is selected by CloudCompare
	if (m_window && m_window->started())
		m_window->refreshTrajectories();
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
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_PREPARE, 11, {m_action});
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
	ccGLWindowInterface* win = m_app->getActiveGLWindow();
	if (!win)
	{
		m_app->dispToConsole(kTag() + QString::fromUtf8("Nie je otvorené 3D okno"), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	if (!m_window)
	{
		m_window = new IntensityWindow(m_app, m_app->getMainWindow());
		m_window->run = [this](const std::vector<ccPointCloud*>& c, const IntensitySettings& s) { return normalize(c, s); };
		connect(m_window, &ccOverlayDialog::processFinished, this, [this](bool) { m_app->unregisterOverlayDialog(m_window); });
	}
	m_window->setClouds(clouds);
	if (m_window->started())
		return; // open already: now for the clouds selected this time
	m_window->linkWith(win);
	m_app->registerOverlayDialog(m_window, Qt::TopRightCorner);
	m_window->start();
	m_app->updateOverlayDialogsPlacement();
}

QString qSlamIntensity::normalize(const std::vector<ccPointCloud*>& clouds, IntensitySettings s)
{
	auto fail = [this](const QString& msg) {
		m_app->dispToConsole(kTag() + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return "<font color='#c03030'>" + msg.toHtmlEscaped() + "</font>";
	};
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
			return fail(QString::fromUtf8("Mračno '%1' nemá GPS čas alebo pole '%2'").arg(pc->getName(), s.intensityField));
		}
		if (std::fabs(pc->getGlobalScale() - 1.0) > 1e-9)
		{
			return fail(QString::fromUtf8("Mračno '%1' má globálnu mierku ≠ 1, nepodporované").arg(pc->getName()));
		}
		if (!slamkit::loadTrajectory(s.trajectory, QString(), pc, traj[ci]))
		{
			return fail(QString::fromUtf8("Trajektóriu '%1' sa nepodarilo načítať").arg(s.trajectory->getName()));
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
		return fail(msg);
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
		const int idx = cccompat::setScalarField(pc, IntensityWindow::kOutField, o.intensity);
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
	return QString::fromUtf8("<b>Hotovo.</b> Nové pole <b>%1</b>, pôvodná intenzita ostala.<br>"
	                         "Rozdiely medzi prechodmi: pred %2, po %3, šum senzora %4.<br>"
	                         "Odstránené %5 % systematickej časti%6.")
	    .arg(IntensityWindow::kOutField)
	    .arg(report.before, 0, 'f', 3)
	    .arg(report.after, 0, 'f', 3)
	    .arg(report.noise, 0, 'f', 3)
	    .arg(int(std::lround(100.0 * report.explained())))
	    .arg(model.hasAz ? QString::fromUtf8(" (so zatienením krytom zo surových dát)") : QString::fromUtf8(" (bez surových dát)"));
}
