#include "qSlamNormals.h"
#include "CCCompat.h"
#include "EdgeCore.h"
#include "EdgeExport.h"
#include "EdgeTool.h"
#include "GroundCore.h"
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
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
		{
			hasCloud = true;
			break;
		}
	if (m_action)
		m_action->setEnabled(hasCloud);
	if (m_edgeAction)
		m_edgeAction->setEnabled(hasCloud);
	if (m_groundAction)
		m_groundAction->setEnabled(hasCloud);
}

QList<QAction*> qSlamNormals::getActions()
{
	if (!m_action)
	{
		m_action = new QAction("SLAM normály (trajektória)", this);
		m_action->setToolTip(getDescription());
		m_action->setIcon(getIcon());
		connect(m_action, &QAction::triggered, this, &qSlamNormals::doCompute);

		m_edgeAction = new QAction("Hrana z dvoch rovín", this);
		m_edgeAction->setToolTip("Klik na bod jednej roviny a na bod druhej roviny: ich priesečník sa pridá ako polyline.\n"
		                         "Mračno musí mať normály (napr. zo SLAM normál).");
		m_edgeAction->setIcon(getIcon());
		connect(m_edgeAction, &QAction::triggered, this, &qSlamNormals::doEdgeTool);

		m_dxfAction = new QAction("Export hrán do DXF…", this);
		m_dxfAction->setToolTip("Hrany a útvary (vybrané objekty, inak všetky skupiny „Hrany – …“) do DXF s vrstvami");
		m_dxfAction->setIcon(getIcon());
		connect(m_dxfAction, &QAction::triggered, this, [this]() {
			std::vector<ccHObject*> roots;
			for (ccHObject* e : m_app->getSelectedEntities())
				if (e && !e->isA(CC_TYPES::POINT_CLOUD))
					roots.push_back(e);
			if (roots.empty())
				roots = edgeexport::resultGroups(m_app);
			edgeexport::exportDxfDialog(m_app->getMainWindow(), m_app, roots);
		});
	}
	if (!m_groundAction)
	{
		m_groundAction = new QAction("Klasifikácia terénu", this);
		m_groundAction->setToolTip("Body terénu (pole „SN Ground“) a výška nad terénom („SN HAG“).\n"
		                           "Steny, obrubníky a päty fasád sa vďaka normálam za terén nepovažujú.\n"
		                           "Nástroj hrán potom kliknutie na terén berie ako nerovnú plochu (päta steny, objekt na teréne).");
		m_groundAction->setIcon(getIcon());
		connect(m_groundAction, &QAction::triggered, this, &qSlamNormals::doGround);
	}
	return {m_action, m_groundAction, m_edgeAction, m_dxfAction};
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
	return idx >= 0 ? cccompat::rawPtr(pc->getScalarField(idx)) : nullptr;
}

int setSF(ccPointCloud* pc, const char* name, const std::vector<float>& values)
{
	return cccompat::setScalarField(pc, name, values);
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
	m_edgeIndex.reset(); // normals will change: the edge tool must rebuild its index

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

void qSlamNormals::doEdgeTool()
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
	if (!pc->hasNormals())
	{
		const QString msg = QString("Mračno '%1' nemá normály – najprv spusti „SLAM normály (trajektória)“.").arg(pc->getName());
		m_app->dispToConsole(kTag() + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		QMessageBox::warning(m_app->getMainWindow(), "Hrana z dvoch rovín", msg);
		return;
	}
	ccGLWindowInterface* win = m_app->getActiveGLWindow();
	if (!win)
	{
		m_app->dispToConsole(kTag() + "Nie je otvorené 3D okno", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	if (m_edgeTool && m_edgeTool->started())
		return;

	// working index: one point per 2 cm voxel with its normal (built once per cloud)
	if (!m_edgeIndex || m_edgeIndexCloud != pc->getUniqueID() || m_edgeIndexSize != pc->size())
	{
		const float spacing = 0.02f;
		auto index = std::make_shared<edgecore::Index>();
		QString error;
		bool built = false;
		std::vector<uint32_t> rep;
		const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
		const size_t n = pc->size();
		bool ok = runWithProgress(m_app->getMainWindow(), QString("Príprava '%1' na hrany (voxel 2 cm)").arg(pc->getName()),
		                          [&](const slamnrm::Progress&) {
			                          rep = slamnrm::voxelRepresentatives(xyz, n, spacing);
			                          std::vector<float> wx(3 * rep.size()), wn(3 * rep.size());
			                          for (size_t j = 0; j < rep.size(); ++j)
			                          {
				                          const CCVector3& N = pc->getPointNormal(rep[j]);
				                          for (int d = 0; d < 3; ++d)
				                          {
					                          wx[3 * j + d] = xyz[3 * size_t(rep[j]) + d];
					                          wn[3 * j + d] = N.u[d];
				                          }
			                          }
			                          built = index->build(wx.data(), wn.data(), rep.size(), spacing);
		                          },
		                          error);
		if (!ok || !built)
		{
			m_app->dispToConsole(kTag() + "Príprava na hrany zlyhala " + error, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		m_edgeIndex = index;
		m_edgeRep = std::move(rep);
		m_edgeIndexCloud = pc->getUniqueID();
		m_edgeIndexSize = pc->size();
		m_app->dispToConsole(kTag() + QString("Hrany: pracovné mračno %1 bodov (voxel 2 cm)").arg(index->size()));
	}

	// terrain flags of the working points (from the last terrain classification of the cloud)
	if (CCCoreLib::ScalarField* gsf = sfByName(pc, "SN Ground"))
	{
		std::vector<uint8_t> flags(m_edgeRep.size(), 0);
		size_t count = 0;
		for (size_t j = 0; j < m_edgeRep.size(); ++j)
			if (m_edgeRep[j] < gsf->size() && gsf->getValue(m_edgeRep[j]) > 0.5f)
				flags[j] = 1, ++count;
		m_edgeIndex->setGround(std::move(flags));
		m_app->dispToConsole(kTag() + QString("Hrany: terén z poľa „SN Ground“ (%1 pracovných bodov)").arg(count));
	}
	else
		m_edgeIndex->setGround({});

	if (!m_edgeTool)
	{
		m_edgeTool = new EdgeTool(m_app, m_app->getMainWindow());
		connect(m_edgeTool, &ccOverlayDialog::processFinished, this, [this](bool) {
			m_app->unregisterOverlayDialog(m_edgeTool);
			m_app->updateUI();
		});
	}
	m_edgeTool->setCloud(pc, m_edgeIndex);
	m_edgeTool->linkWith(win);
	m_app->registerOverlayDialog(m_edgeTool, Qt::TopRightCorner);
	if (!m_edgeTool->start())
	{
		m_app->unregisterOverlayDialog(m_edgeTool);
		return;
	}
	m_app->updateOverlayDialogsPlacement();
}

// =====================================================================================
// terrain classification

namespace
{

struct GroundSettings
{
	groundcore::Params p;
	ccPointCloud* external = nullptr;
	bool extClass2 = true;
	bool align = true;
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
	auto* useN = new QCheckBox("Použiť normály (vylúčiť strmé plochy)");
	useN->setChecked(pc->hasNormals() && st.value("useNormals", true).toBool());
	useN->setEnabled(pc->hasNormals());
	auto* form = new QFormLayout;
	form->addRow("Bunka modelu:", cell);
	form->addRow("Okno filtra:", window);
	form->addRow("Max. schod terénu:", step);
	form->addRow("Tolerancia nad terénom:", tol);
	form->addRow("Tolerancia pod terénom:", below);
	form->addRow("Max. sklon terénu:", slope);
	form->addRow(useN);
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
	auto* hint = new QLabel("Vnútri budov sa za terén považuje najnižšia podlaha. Pre hranu stena–terén sa používa len terén pred stenou.");
	hint->setWordWrap(true);
	v->addWidget(hint);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	if (dlg.exec() != QDialog::Accepted)
		return false;

	s.p.cell = cell->value();
	s.p.window = window->value();
	s.p.maxStep = step->value();
	s.p.tolerance = tol->value();
	s.p.below = below->value();
	s.p.maxSlopeDeg = slope->value();
	s.p.useNormals = useN->isChecked();
	s.external = (gExt->isChecked() && extCombo->currentIndex() >= 0 && size_t(extCombo->currentIndex()) < others.size()) ? others[size_t(extCombo->currentIndex())] : nullptr;
	s.extClass2 = extC2->isChecked();
	s.align = extAlign->isChecked();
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

void qSlamNormals::doGround()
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
	groundcore::External ge;
	ge.xyz = ext.empty() ? nullptr : ext.data();
	ge.n = ext.size() / 3;
	ge.alignHeight = gs.align;

	const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
	const size_t n = pc->size();
	groundcore::NormalZ nz;
	if (pc->hasNormals() && gs.p.useNormals)
		nz = [pc](size_t i) { return float(pc->getPointNormal(unsigned(i)).z); };
	groundcore::Result R;
	QElapsedTimer timer;
	timer.start();
	QString error;
	const bool ok = runWithProgress(m_app->getMainWindow(), QString("Klasifikácia terénu '%1'").arg(pc->getName()),
	                                [&](const slamnrm::Progress& progress) {
		                                R = groundcore::classify(xyz, n, nz, gs.p, ge.n ? &ge : nullptr,
		                                                         [&progress](const char* s, double f) { return progress(s, f); });
	                                },
	                                error);
	if (!ok || !R.ok)
	{
		const QString msg = R.cancelled ? QString("Prerušené.")
		                                : (!error.isEmpty() ? error : (R.error == "no terrain found" ? QString("Nenašiel sa žiadny terén.") : QString::fromStdString(R.error)));
		m_app->dispToConsole(kTag() + "Klasifikácia terénu: " + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	const int gIdx = cccompat::setScalarFieldFn(pc, "SN Ground", n, [&R](size_t i) { return float(R.ground[i]); });
	cccompat::setScalarFieldFn(pc, "SN HAG", n, [&R](size_t i) { return R.hag[i]; });
	if (gIdx >= 0)
	{
		pc->setCurrentDisplayedScalarField(gIdx);
		pc->showSF(true);
	}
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
