#include "qSlamNormals.h"
#include "SlamUi.h"
#include "BuildInfo.h"
#include "CCCompat.h"
#include "CloudUtil.h"
#include "RunProgress.h"
#include "SlamNormalsCore.h"
#include "SlamNormalsDialog.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObjectCaster.h>
#include <ccNormalVectors.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QDialog>
#include <QPointer>
#include <QVBoxLayout>
#include <QVariant>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QSettings>
#include <QVBoxLayout>
#include <QDateTime>
#include <QElapsedTimer>
#include <QMainWindow>
#include <QMessageBox>
#include <QMutex>
#include <QMutexLocker>
#include <QProgressDialog>
#include <QThread>

// std
#include <algorithm>
#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>

static_assert(std::is_same<PointCoordinateType, float>::value, "qSlamNormals expects float point coordinates");
static_assert(sizeof(CCVector3) == 3 * sizeof(float), "qSlamNormals expects packed CCVector3");

qSlamNormals::qSlamNormals(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamNormals/info.json")
{
}

void qSlamNormals::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
		{
			hasCloud = true;
			break;
		}
	if (m_action)
		m_action->setEnabled(hasCloud);
}

QList<QAction*> qSlamNormals::getActions()
{
	if (!m_action)
	{
		m_action = new QAction("SLAM normály", this);
		m_action->setToolTip(getDescription() + "\n" + slamkit::buildInfo());
		m_action->setIcon(getIcon());
		connect(m_action, &QAction::triggered, this, &qSlamNormals::doCompute);
	}
	// all SLAM plugins together: menu "SLAM", toolbar "SLAM", panel "SLAM" (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, QString::fromUtf8("Normály"), 10, {m_action});
	return {m_action};
}


namespace
{

QString kTag()
{
	return QStringLiteral("[SLAM normály] ");
}




using slamkit::runWithProgress;
using slamkit::selectedClouds;

CCCoreLib::ScalarField* sfByName(ccPointCloud* pc, const QString& name)
{
	return cccompat::sfByName(pc, name.toStdString());
}

int setSF(ccPointCloud* pc, const char* name, const std::vector<float>& values)
{
	return cccompat::setScalarField(pc, name, values);
}

//! runs `job` in a worker thread behind a modal progress dialog; false if cancelled

QString errorText(const slamnrm::Report& r)
{
	using slamnrm::ErrorCode;
	switch (r.code)
	{
	case ErrorCode::MissingInput:
		return "Chýba mračno, GPS čas alebo trajektória.";
	case ErrorCode::BadTrajectory:
		return "Trajektória má menej ako 2 body alebo nulový časový rozsah.";
	case ErrorCode::ConstantTime:
		return "GPS čas bodov je konštantný – formát bodov GPS čas neobsahuje, orientácia podľa trajektórie nie je možná.";
	case ErrorCode::TimeBase:
		return QString("Časy bodov sa neprekrývajú s časmi trajektórie (v rozsahu je len %1 % bodov). Mračno a trajektória majú inú "
		               "časovú bázu (napr. GPS týždeň vs. upravený GPS čas, sekundy vs. mikrosekundy), alebo trajektória patrí k inému skenu.")
		    .arg(r.timeInside * 100.0, 0, 'f', 1);
	case ErrorCode::Range:
		return QString("Vzdialenosti bod–skener sú nereálne (99 % bodov do %1 m, medián %2 m). Trajektória je asi v inom súradnicovom "
		               "systéme alebo má iný globálny posun ako mračno. [trajektória: %3, mračno: %4]")
		    .arg(r.rangeP99, 0, 'f', 0)
		    .arg(r.rangeP50, 0, 'f', 0)
		    .arg(r.trajParts ? QString("%1 skenov").arg(r.trajParts) : QString("1 sken"))
		    .arg(r.pointRuns ? QString("%1 úsekov po skenoch").arg(r.pointRuns) : QString("body nie sú po skenoch"));
	case ErrorCode::TooFewPoints:
		return "Mračno má príliš málo bodov na zvolený počet susedov.";
	case ErrorCode::Cancelled:
		return "Prerušené.";
	case ErrorCode::OutOfMemory:
		return "Nedostatok pamäte (skús väčší pracovný voxel).";
	default:
		return QString::fromStdString(r.error);
	}
}

} // namespace

void qSlamNormals::doCompute()
{
	if (!m_app)
		return;
	const std::vector<ccPointCloud*> clouds = selectedClouds(m_app);
	if (clouds.empty())
	{
		m_app->dispToConsole(kTag() + "Vyber mračno bodov", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	SlamNormalsDialog dlg(m_app->getMainWindow(), clouds.front(), slamkit::trajectoryCandidates(m_app, {clouds.begin(), clouds.end()}, false));
	if (!dlg.exec())
		return;
	dlg.saveSettings();

	ccPointCloud* traj = dlg.trajectory();
	CCCoreLib::ScalarField* trajTime = traj ? sfByName(traj, dlg.trajectoryTimeField()) : nullptr;
	if (traj && !trajTime)
	{
		m_app->dispToConsole(kTag() + "Trajektória alebo jej pole GPS času chýba", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	const slamnrm::Params params = dlg.params();

	for (ccPointCloud* pc : clouds)
	{
		if (pc->size() == 0)
			continue;
		CCCoreLib::ScalarField* cloudTime = dlg.cloudTimeField().isEmpty() ? nullptr : sfByName(pc, dlg.cloudTimeField());
		if (!cloudTime && !dlg.cloudTimeField().isEmpty())
		{
			const QString guess = SlamNormalsDialog::guessTimeField(pc);
			cloudTime = guess.isEmpty() ? nullptr : sfByName(pc, guess);
		}
		if (!cloudTime && traj)
		{
			m_app->dispToConsole(QString("%1'%2': chýba pole GPS času – preskočené").arg(kTag(), pc->getName()), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			continue;
		}

		// trajectory in the LOCAL frame of this cloud (both may have different global shifts)
		slamnrm::Trajectory T;
		try
		{
			if (traj)
				slamkit::loadTrajectory(traj, dlg.trajectoryTimeField(), pc, T, false);
		}
		catch (const std::bad_alloc&)
		{
			m_app->dispToConsole(kTag() + "Nedostatok pamäte", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}

		slamnrm::Input in;
		in.xyz = reinterpret_cast<const float*>(pc->getPoint(0));
		in.n = pc->size();
		if (cloudTime)
			in.time = [cloudTime](size_t i) { return double(cloudTime->getValue(i)); };
		in.trajectory = traj ? &T : nullptr;

		// cheap checks first: a wrong time base or frame is reported before the long run
		slamnrm::Report check;
		if (traj && !slamnrm::checkTimeBase(in, params, check))
		{
			const QString msg = QString("'%1': %2").arg(pc->getName(), errorText(check));
			m_app->dispToConsole(kTag() + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			QMessageBox::warning(m_app->getMainWindow(), "SLAM normály", msg);
			continue;
		}

		slamnrm::Output out;
		slamnrm::Report rep;
		QString error;
		QElapsedTimer timer;
		timer.start();
		bool ok = runWithProgress(m_app->getMainWindow(), QString("Normály '%1' (%2 bodov)").arg(pc->getName()).arg(pc->size()),
		                          [&](const slamnrm::Progress& pf) { slamnrm::compute(in, params, out, rep, pf); }, error, "SLAM normály");
		if (!ok || !rep.ok || out.normals.size() != 3 * size_t(pc->size()))
		{
			const QString why = !error.isEmpty() ? error : errorText(rep);
			m_app->dispToConsole(QString("%1'%2': %3").arg(kTag(), pc->getName(), why),
			                     rep.code == slamnrm::ErrorCode::Cancelled ? ccMainAppInterface::WRN_CONSOLE_MESSAGE : ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			if (rep.code == slamnrm::ErrorCode::Cancelled || error.isEmpty() == false)
				return;
			continue;
		}

		// ---- write normals (compression in parallel, storage sequential)
		const size_t n = pc->size();
		if (!pc->hasNormals() && !pc->resizeTheNormsTable())
		{
			m_app->dispToConsole(kTag() + "Nedostatok pamäte na normály", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		{
			std::vector<CompressedNormType> idx(n);
			const unsigned nt = std::max(1u, std::thread::hardware_concurrency());
			std::vector<std::thread> pool;
			for (unsigned t = 0; t < nt; ++t)
				pool.emplace_back([&, t]() {
					for (size_t i = t; i < n; i += nt)
						idx[i] = ccNormalVectors::GetNormIndex(&out.normals[3 * i]);
				});
			for (auto& th : pool)
				th.join();
			for (size_t i = 0; i < n; ++i)
				pc->setPointNormalIndex(unsigned(i), idx[i]);
		}
		std::vector<float>().swap(out.normals);
		pc->showNormals(true);
		// new normals: tools that keep a working copy of them (SLAM vectorization) rebuild it
		pc->setMetaData("SlamNormals.Revision", QVariant(QDateTime::currentMSecsSinceEpoch()));

		int shown = -1;
		if (dlg.saveCurvature())
			shown = setSF(pc, "SN Curvature", out.curvature);
		if (dlg.saveViewCos() && traj)
		{
			int c = setSF(pc, "SN View Cos", out.viewCos);
			if (shown < 0)
				shown = c;
		}
		if (shown >= 0)
		{
			pc->setCurrentDisplayedScalarField(shown);
			pc->showSF(false); // normals shading is the main result; the SF is one click away
		}
		pc->prepareDisplayForRefresh();

		m_app->dispToConsole(QString("%1'%2': hotovo za %3 s – %4 bodov, pracovné mračno %5 bodov, hranových %6 (%7 %), "
		                             "opravených znamienok %8")
		                         .arg(kTag(), pc->getName())
		                         .arg(timer.elapsed() / 1000.0, 0, 'f', 1)
		                         .arg(rep.nInput)
		                         .arg(rep.nWork)
		                         .arg(rep.nSuspect)
		                         .arg(rep.nWork ? 100.0 * double(rep.nSuspect) / double(rep.nWork) : 0.0, 0, 'f', 1)
		                         .arg(rep.nConsensusFlips));
		if (traj)
			m_app->dispToConsole(QString("%1  časová báza OK: %2 % bodov v rozsahu trajektórie, vzdialenosť bod–skener medián %3 m / 99 % %4 m, "
			                             "krok trajektórie %5 (jednotky GPS času)%6")
			                         .arg(kTag())
			                         .arg(rep.timeInside * 100.0, 0, 'f', 1)
			                         .arg(rep.rangeP50, 0, 'f', 1)
			                         .arg(rep.rangeP99, 0, 'f', 1)
			                         .arg(rep.trajDtMedian, 0, 'g', 6)
			                         .arg(rep.trajParts ? QString(", spojené skeny: trajektória %1 častí, mračno %2").arg(rep.trajParts).arg(rep.pointRuns ? QString("%1 úsekov").arg(rep.pointRuns) : QString("bez poradia (bod k najbližšiemu skeneru)")) : QString()));
		else
			m_app->dispToConsole(kTag() + (rep.orientation == "time" ? QString("  orientácia bez trajektórie: poloha skenera odhadnutá z GPS času bodov")
			                                                         : QString("  orientácia bez trajektórie a GPS času: podľa geometrie (znamienka miestami opačné)")));
		QString stages;
		for (const auto& s : rep.stageSeconds)
			stages += QString("%1 %2 s, ").arg(QString::fromStdString(s.first)).arg(s.second, 0, 'f', 1);
		stages.chop(2);
		m_app->dispToConsole(QString("%1  %2").arg(kTag(), stages));
	}
	m_app->refreshAll();
	m_app->updateUI();
}

