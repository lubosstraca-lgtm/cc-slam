#include "qSlamNormals.h"
#include "SlamUi.h"
#include "BuildInfo.h"
#include "CCCompat.h"
#include "CloudUtil.h"
#include "RunProgress.h"
#include "SlamNormalsCore.h"
#include "NormalsWindow.h"

// CloudCompare
#include <ccHObjectCaster.h>
#include <ccNormalVectors.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QDateTime>
#include <QElapsedTimer>
#include <QMainWindow>
#include <QStringList>
#include <QVariant>

// std
#include <algorithm>
#include <atomic>
#include <cmath>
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
	if (m_window && m_window->started())
		m_window->refresh();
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
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_PREPARE, 10, {m_action});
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

//! how a cloud is displayed (colours or a scalar field, shading by normals): new fields and normals must
//! not change what the user is looking at. The field is kept by its name: replacing a field moves the
//! indices, and CloudCompare switches the display to a scalar field when one is deleted
class DisplayKeeper
{
public:
	explicit DisplayKeeper(const ccPointCloud* pc)
	    : m_sfShown(pc->sfShown() && pc->hasDisplayedScalarField())
	    , m_normals(pc->hasNormals() && pc->normalsShown())
	{
		const int i = pc->getCurrentDisplayedScalarFieldIndex();
		if (i >= 0)
			m_field = pc->getScalarFieldName(i);
		m_plain = !m_sfShown && !(pc->hasColors() && pc->colorsShown());
	}

	//! `other`: the field to prepare (not to show) when none was chosen before
	void restore(ccPointCloud* pc, int other) const
	{
		const int i = m_field.empty() ? -1 : pc->getScalarFieldIndexByName(m_field);
		pc->setCurrentDisplayedScalarField(i >= 0 ? i : other);
		pc->showSF(m_sfShown && i >= 0);
		// a cloud without any colours has nothing else to show than the shading
		pc->showNormals(m_normals || m_plain);
	}

private:
	std::string m_field;
	bool m_sfShown;
	bool m_normals;
	bool m_plain;
};

//! noise by the Classification field: class 7 (low noise) and 18 (high noise, reflections from the Ghosty plugin)
std::function<bool(size_t)> noiseOf(ccPointCloud* pc)
{
	CCCoreLib::ScalarField* cls = sfByName(pc, "Classification");
	if (!cls)
		return {};
	return [cls](size_t i) {
		const int c = int(std::lround(cls->getValue(i)));
		return c == 7 || c == 18;
	};
}

//! the loaded clouds that may be tiles next to `pc`: enabled, not the trajectory, their box within `strip` of its box
struct Tile
{
	ccPointCloud* cloud;
	CCVector3d shift; // from the frame of the tile to the frame of pc
	std::function<bool(size_t)> skip; // its noise points
};
std::vector<Tile> tilesAround(ccMainAppInterface* app, ccPointCloud* pc, const ccPointCloud* traj, double strip)
{
	std::vector<Tile> out;
	ccHObject* root = app ? app->dbRootObject() : nullptr;
	if (!root)
		return out;
	ccHObject::Container all;
	root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
	CCVector3 a0, a1;
	pc->getBoundingBox(a0, a1);
	for (ccHObject* e : all)
	{
		ccPointCloud* c = ccHObjectCaster::ToPointCloud(e);
		if (!c || c == pc || c == traj || !c->isEnabled() || c->size() < 1000 || c->getGlobalScale() != pc->getGlobalScale())
			continue;
		const CCVector3d shift = pc->toLocal3d(c->toGlobal3d(CCVector3d(0, 0, 0)));
		CCVector3 b0, b1;
		c->getBoundingBox(b0, b1);
		bool close = true;
		for (unsigned d = 0; d < 3; ++d)
			close = close && b0.u[d] + shift.u[d] < a1.u[d] + strip && b1.u[d] + shift.u[d] > a0.u[d] - strip;
		if (close)
			out.push_back({c, shift, {}});
	}
	return out;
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
		return "Nedostatok pamäte (skús kvalitu Rýchle alebo väčší voxel).";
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
	if (!m_window)
	{
		m_window = new NormalsWindow(m_app);
		m_window->compute = [this](const std::vector<ccPointCloud*>& c, const NormalsSettings& s) { return compute(c, s); };
	}
	if (!m_window->openFor(clouds))
		m_app->dispToConsole(kTag() + "Nie je otvorené 3D okno", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
}

QString qSlamNormals::compute(const std::vector<ccPointCloud*>& clouds, const NormalsSettings& s)
{
	// what the window shows at the end: the clouds that failed, then the sum of the rest
	QStringList failed;
	size_t nPoints = 0, nUnreliable = 0;
	int nDone = 0;
	bool cancelled = false;
	QElapsedTimer all;
	all.start();
	const auto fail = [&](const ccPointCloud* pc, const QString& msg, bool warning = false) {
		m_app->dispToConsole(kTag() + (pc ? QString("'%1': ").arg(pc->getName()) : QString()) + msg,
		                     warning ? ccMainAppInterface::WRN_CONSOLE_MESSAGE : ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		failed << "<font color='#c03030'>" + ((pc && clouds.size() > 1 ? pc->getName() + ": " : QString()) + msg).toHtmlEscaped() + "</font>";
	};
	const auto summary = [&]() {
		QStringList t = failed;
		if (nDone)
			t << QString("<b>Hotovo za %1 s.</b> %2%3 mil. bodov%4.")
			         .arg(double(all.elapsed()) / 1000.0, 0, 'f', 1)
			         .arg(clouds.size() > 1 ? QString("Mračná: %1 z %2, ").arg(nDone).arg(clouds.size()) : QString())
			         .arg(double(nPoints) / 1e6, 0, 'f', 1)
			         .arg(s.p.method == slamnrm::Method::Pyramid ? QString(", nespoľahlivých normál %1\u00a0% (zeleň, osamelé body)")
			                                                           .arg(100.0 * double(nUnreliable) / double(std::max<size_t>(1, nPoints)), 0, 'f', 1)
			                                                     : QString());
		if (cancelled)
			t << "Prerušené.";
		m_app->refreshAll();
		m_app->updateUI();
		return t.join("<br>");
	};

	ccPointCloud* traj = s.trajectory;
	CCCoreLib::ScalarField* trajTime = traj ? sfByName(traj, s.trajectoryTime) : nullptr;
	if (traj && !trajTime)
	{
		fail(nullptr, "Trajektória alebo jej pole GPS času chýba.");
		return summary();
	}
	const slamnrm::Params& params = s.p;

	for (ccPointCloud* pc : clouds)
	{
		if (pc->size() == 0)
			continue;
		CCCoreLib::ScalarField* cloudTime = s.cloudTime.isEmpty() ? nullptr : sfByName(pc, s.cloudTime);
		if (!cloudTime && !s.cloudTime.isEmpty())
		{
			const QString guess = slamkit::guessTimeField(pc);
			cloudTime = guess.isEmpty() ? nullptr : sfByName(pc, guess);
		}
		if (!cloudTime && traj)
		{
			fail(pc, "chýba pole GPS času, preskočené");
			continue;
		}

		// trajectory in the LOCAL frame of this cloud (both may have different global shifts)
		slamnrm::Trajectory T;
		try
		{
			if (traj)
				slamkit::loadTrajectory(traj, s.trajectoryTime, pc, T, false);
		}
		catch (const std::bad_alloc&)
		{
			fail(pc, "Nedostatok pamäte.");
			return summary();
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
			fail(pc, errorText(check));
			continue;
		}

		if (s.skipNoise)
			in.skip = noiseOf(pc);
		constexpr float kStrip = 0.25f;
		std::vector<Tile> tiles = s.neighbours ? tilesAround(m_app, pc, traj, kStrip) : std::vector<Tile>{};
		if (s.skipNoise)
			for (Tile& t : tiles)
				t.skip = noiseOf(t.cloud);
		std::vector<float> context;
		QStringList joined, overlapping;

		slamnrm::Output out;
		slamnrm::Report rep;
		QString error;
		QElapsedTimer timer;
		timer.start();
		bool ok = runWithProgress(m_app->getMainWindow(), QString("Normály '%1' (%2 bodov)").arg(pc->getName()).arg(pc->size()),
		                          [&](const slamnrm::Progress& pf) {
			                          for (size_t k = 0; k < tiles.size(); ++k)
			                          {
				                          if (pf && !pf("okraje susedných dlaždíc", double(k) / double(tiles.size())))
				                          {
					                          rep.code = slamnrm::ErrorCode::Cancelled;
					                          return;
				                          }
				                          const ccPointCloud* c = tiles[k].cloud;
				                          double overlap = 0;
				                          const std::vector<float> s = slamnrm::borderPoints(in.xyz, in.n, reinterpret_cast<const float*>(c->getPoint(0)), c->size(),
				                                                                             tiles[k].shift.u, kStrip,
				                                                                             tiles[k].skip, &overlap);
				                          if (!s.empty())
				                          {
					                          context.insert(context.end(), s.begin(), s.end());
					                          joined << c->getName();
				                          }
				                          else if (overlap > 0)
					                          overlapping << c->getName();
			                          }
			                          in.context = context.empty() ? nullptr : context.data();
			                          in.nContext = context.size() / 3;
			                          slamnrm::compute(in, params, out, rep, pf);
		                          },
		                          error, "SLAM normály");
		if (!ok || !rep.ok || out.normals.size() != 3 * size_t(pc->size()))
		{
			const bool stopped = error.isEmpty() && rep.code == slamnrm::ErrorCode::Cancelled;
			if (stopped)
			{
				cancelled = true;
				m_app->dispToConsole(QString("%1'%2': Prerušené.").arg(kTag(), pc->getName()), ccMainAppInterface::WRN_CONSOLE_MESSAGE);
				return summary();
			}
			fail(pc, !error.isEmpty() ? error : errorText(rep));
			if (!error.isEmpty())
				return summary();
			continue;
		}

		// ---- write normals (compression in parallel, storage sequential)
		const DisplayKeeper display(pc);
		const size_t n = pc->size();
		if (!pc->hasNormals() && !pc->resizeTheNormsTable())
		{
			fail(pc, "Nedostatok pamäte na normály.");
			return summary();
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
		if (s.normalFields)
		{
			// the names CloudCompare itself uses (Edit > Normals > Export normals to SF)
			const char* names[3] = {"Nx", "Ny", "Nz"};
			bool stored = true;
			for (size_t d = 0; d < 3 && stored; ++d)
				stored = cccompat::setScalarFieldFn(pc, names[d], n, [&out, d](size_t i) { return out.normals[3 * i + d]; }) >= 0;
			if (!stored)
				fail(pc, "Nedostatok pamäte na polia Nx, Ny, Nz. Normály v mračne sú.", true);
		}
		std::vector<float>().swap(out.normals);
		// new normals: tools that keep a working copy of them (SLAM vectorization) rebuild it
		pc->setMetaData("SlamNormals.Revision", QVariant(QDateTime::currentMSecsSinceEpoch()));

		int shown = -1;
		if (s.curvature)
			shown = setSF(pc, "SN Curvature", out.curvature);
		if (s.reliability && out.reliability.size() == n)
		{
			const int r = setSF(pc, "SN Reliability", out.reliability);
			if (shown < 0)
				shown = r;
		}
		if (s.viewCos && traj)
		{
			int c = setSF(pc, "SN View Cos", out.viewCos);
			if (shown < 0)
				shown = c;
		}
		display.restore(pc, shown);
		pc->prepareDisplayForRefresh();
		++nDone;
		nPoints += n;
		nUnreliable += rep.nUnreliable;

		const auto share = [&](size_t k) { return QString::number(rep.nInput ? 100.0 * double(k) / double(rep.nInput) : 0.0, 'f', 1); };
		if (params.method == slamnrm::Method::Pyramid)
		{
			m_app->dispToConsole(QString("%1'%2': hotovo za %3 s – %4 bodov, voxel %5 cm, na stĺpoch a rúrach %6 % bodov, nespoľahlivých normál %7 %")
			                         .arg(kTag(), pc->getName())
			                         .arg(timer.elapsed() / 1000.0, 0, 'f', 1)
			                         .arg(rep.nInput)
			                         .arg(double(params.cell) * 100.0, 0, 'g', 3)
			                         .arg(share(rep.nCylinder), share(rep.nUnreliable)));
			if (rep.nSkipped)
				m_app->dispToConsole(QString("%1  vynechaný šum (triedy 7 a 18): %2 bodov").arg(kTag()).arg(rep.nSkipped));
			if (!joined.isEmpty())
				m_app->dispToConsole(QString("%1  na okraji použitých %2 bodov z: %3").arg(kTag()).arg(in.nContext).arg(joined.join(", ")));
			if (!overlapping.isEmpty())
				m_app->dispToConsole(QString("%1  prekrýva sa, na okraji nepoužité: %2").arg(kTag(), overlapping.join(", ")));
		}
		else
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
	return summary();
}

