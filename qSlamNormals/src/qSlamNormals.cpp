#include "qSlamNormals.h"
#include "SlamNormalsCore.h"
#include "SlamNormalsDialog.h"

// CloudCompare
#include <ccHObjectCaster.h>
#include <ccNormalVectors.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QApplication>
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
	if (!m_action)
		return;
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
		{
			hasCloud = true;
			break;
		}
	m_action->setEnabled(hasCloud);
}

QList<QAction*> qSlamNormals::getActions()
{
	if (!m_action)
	{
		m_action = new QAction("SLAM normály (trajektória)", this);
		m_action->setToolTip(getDescription());
		m_action->setIcon(getIcon());
		connect(m_action, &QAction::triggered, this, &qSlamNormals::doCompute);
	}
	return {m_action};
}

namespace
{

QString kTag()
{
	return QStringLiteral("[SLAM normály] ");
}

std::vector<ccPointCloud*> selectedClouds(ccMainAppInterface* app)
{
	std::vector<ccPointCloud*> clouds;
	for (ccHObject* e : app->getSelectedEntities())
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
			clouds.push_back(ccHObjectCaster::ToPointCloud(e));
	return clouds;
}

std::vector<ccPointCloud*> trajectoryCandidates(ccMainAppInterface* app, const std::vector<ccPointCloud*>& exclude)
{
	std::vector<ccPointCloud*> out;
	ccHObject* root = app->dbRootObject();
	if (!root)
		return out;
	ccHObject::Container all;
	root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
	for (ccHObject* e : all)
	{
		ccPointCloud* pc = ccHObjectCaster::ToPointCloud(e);
		if (pc && pc->size() >= 2 && pc->getNumberOfScalarFields() > 0 && std::find(exclude.begin(), exclude.end(), pc) == exclude.end())
			out.push_back(pc);
	}
	// likely trajectories first (by name, then the smaller clouds)
	std::stable_sort(out.begin(), out.end(), [](ccPointCloud* a, ccPointCloud* b) {
		const bool ta = a->getName().contains("traj", Qt::CaseInsensitive), tb = b->getName().contains("traj", Qt::CaseInsensitive);
		if (ta != tb)
			return ta;
		return a->size() < b->size();
	});
	return out;
}

CCCoreLib::ScalarField* sfByName(ccPointCloud* pc, const QString& name)
{
	const int idx = pc->getScalarFieldIndexByName(name.toStdString());
	return idx >= 0 ? pc->getScalarField(idx).get() : nullptr;
}

int setSF(ccPointCloud* pc, const char* name, const std::vector<float>& values)
{
	int old = pc->getScalarFieldIndexByName(name);
	if (old >= 0)
		pc->deleteScalarField(old);
	auto sf = std::make_shared<ccScalarField>(name);
	if (!sf->resizeSafe(values.size()))
		return -1;
	for (size_t i = 0; i < values.size(); ++i)
		sf->setValue(i, ScalarType(values[i]));
	sf->computeMinAndMax();
	return pc->addScalarField(sf);
}

//! runs `job` in a worker thread behind a modal progress dialog; false if cancelled
bool runWithProgress(QWidget* parent, const QString& title, const std::function<void(const slamnrm::Progress&)>& job, QString& error)
{
	QProgressDialog pdlg(title, "Zrušiť", 0, 100, parent);
	pdlg.setWindowTitle("SLAM normály");
	pdlg.setWindowModality(Qt::WindowModal);
	pdlg.setMinimumDuration(0);
	pdlg.setValue(0);

	std::atomic<int> pct{0};
	std::atomic<bool> cancel{false}, done{false};
	QMutex mtx;
	std::string stage;
	std::string err;
	slamnrm::Progress progress = [&](const char* s, double f) {
		pct = int(f * 100.0);
		{
			QMutexLocker lk(&mtx);
			stage = s;
		}
		return !cancel.load();
	};
	std::thread worker([&]() {
		try
		{
			job(progress);
		}
		catch (const std::bad_alloc&)
		{
			err = "Nedostatok pamäte";
		}
		catch (const std::exception& e)
		{
			err = std::string("Chyba: ") + e.what();
		}
		catch (...)
		{
			err = "Neznáma chyba";
		}
		done = true;
	});
	while (!done)
	{
		{
			QMutexLocker lk(&mtx);
			pdlg.setLabelText(QString("%1\n%2").arg(title, QString::fromStdString(stage)));
		}
		pdlg.setValue(std::min(99, pct.load()));
		QApplication::processEvents(QEventLoop::AllEvents, 50);
		if (pdlg.wasCanceled())
			cancel = true;
		QThread::msleep(30);
	}
	worker.join();
	pdlg.close();
	error = QString::fromStdString(err);
	return !cancel.load() && err.empty();
}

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
		               "systéme alebo má iný globálny posun ako mračno.")
		    .arg(r.rangeP99, 0, 'f', 0)
		    .arg(r.rangeP50, 0, 'f', 0);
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
	SlamNormalsDialog dlg(m_app->getMainWindow(), clouds.front(), trajectoryCandidates(m_app, clouds));
	if (!dlg.exec())
		return;
	dlg.saveSettings();

	ccPointCloud* traj = dlg.trajectory();
	CCCoreLib::ScalarField* trajTime = traj ? sfByName(traj, dlg.trajectoryTimeField()) : nullptr;
	if (!traj || !trajTime)
	{
		m_app->dispToConsole(kTag() + "Trajektória alebo jej pole GPS času chýba", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	const slamnrm::Params params = dlg.params();

	for (ccPointCloud* pc : clouds)
	{
		if (pc->size() == 0)
			continue;
		CCCoreLib::ScalarField* cloudTime = sfByName(pc, dlg.cloudTimeField());
		if (!cloudTime)
		{
			const QString guess = SlamNormalsDialog::guessTimeField(pc);
			cloudTime = guess.isEmpty() ? nullptr : sfByName(pc, guess);
		}
		if (!cloudTime)
		{
			m_app->dispToConsole(QString("%1'%2': chýba pole GPS času – preskočené").arg(kTag(), pc->getName()), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			continue;
		}

		// trajectory in the LOCAL frame of this cloud (both may have different global shifts)
		slamnrm::Trajectory T;
		try
		{
			const unsigned m = traj->size();
			T.t.resize(m), T.x.resize(m), T.y.resize(m), T.z.resize(m);
			for (unsigned i = 0; i < m; ++i)
			{
				const CCVector3d L = pc->toLocal3d(traj->toGlobal3d(*traj->getPoint(i)));
				T.t[i] = trajTime->getValue(i);
				T.x[i] = L.x;
				T.y[i] = L.y;
				T.z[i] = L.z;
			}
		}
		catch (const std::bad_alloc&)
		{
			m_app->dispToConsole(kTag() + "Nedostatok pamäte", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}

		slamnrm::Input in;
		in.xyz = reinterpret_cast<const float*>(pc->getPoint(0));
		in.n = pc->size();
		in.time = [cloudTime](size_t i) { return double(cloudTime->getValue(i)); };
		in.trajectory = &T;

		// cheap checks first: a wrong time base or frame is reported before the long run
		slamnrm::Report check;
		if (!slamnrm::checkTimeBase(in, params, check))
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
		                          [&](const slamnrm::Progress& pf) { slamnrm::compute(in, params, out, rep, pf); }, error);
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

		int shown = -1;
		if (dlg.saveCurvature())
			shown = setSF(pc, "SN Curvature", out.curvature);
		if (dlg.saveViewCos())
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
		m_app->dispToConsole(QString("%1  časová báza OK: %2 % bodov v rozsahu trajektórie, vzdialenosť bod–skener medián %3 m / 99 % %4 m, "
		                             "krok trajektórie %5 (jednotky GPS času)")
		                         .arg(kTag())
		                         .arg(rep.timeInside * 100.0, 0, 'f', 1)
		                         .arg(rep.rangeP50, 0, 'f', 1)
		                         .arg(rep.rangeP99, 0, 'f', 1)
		                         .arg(rep.trajDtMedian, 0, 'g', 6));
		QString stages;
		for (const auto& s : rep.stageSeconds)
			stages += QString("%1 %2 s, ").arg(QString::fromStdString(s.first)).arg(s.second, 0, 'f', 1);
		stages.chop(2);
		m_app->dispToConsole(QString("%1  %2").arg(kTag(), stages));
	}
	m_app->refreshAll();
	m_app->updateUI();
}
