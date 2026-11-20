#include "qTreeSeg.h"
#include "TreeSegCore.h"
#include "TreeSegDialog.h"
#include "TreeSegDxf.h"

// CloudCompare
#include <ReferenceCloud.h>
#include <ccCommandLineInterface.h>
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QApplication>
#include <QDateTime>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QMainWindow>
#include <QMessageBox>
#include <QMutex>
#include <QMutexLocker>
#include <QProgressDialog>
#include <QTextStream>
#include <QThread>

// std
#include <algorithm>
#include <atomic>
#include <functional>
#include <map>
#include <thread>

qTreeSeg::qTreeSeg(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qTreeSeg/info.json")
{
}

void qTreeSeg::onNewSelection(const ccHObject::Container& selectedEntities)
{
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
		{
			hasCloud = true;
			break;
		}
	for (QAction* a : {m_actSegment, m_actExport, m_actEdit})
		if (a)
			a->setEnabled(hasCloud);
}

QList<QAction*> qTreeSeg::getActions()
{
	if (!m_actSegment)
	{
		m_actSegment = new QAction("Segmentácia stromov", this);
		m_actSegment->setToolTip(getDescription());
		m_actSegment->setIcon(getIcon());
		connect(m_actSegment, &QAction::triggered, this, &qTreeSeg::doSegmentation);

		m_actExport = new QAction("Export DXF / CSV z TreeID", this);
		m_actExport->setToolTip("Výkres a tabuľka stromov z už segmentovaného mračna (aj po ručných úpravách)");
		m_actExport->setIcon(getIcon());
		connect(m_actExport, &QAction::triggered, this, &qTreeSeg::doExport);

		m_actEdit = new QAction("Úpravy stromov", this);
		m_actEdit->setToolTip("Zlúčiť, rozdeliť, preradiť do podrastu, prečíslovať");
		m_actEdit->setIcon(getIcon());
		connect(m_actEdit, &QAction::triggered, this, &qTreeSeg::doEdit);
	}
	return {m_actSegment, m_actExport, m_actEdit};
}

namespace
{

// diagnostic log (%TEMP%/TreeSeg_log.txt), flushed after every line
void diagLog(const QString& line)
{
	static QMutex m;
	QMutexLocker lk(&m);
	QFile f(QDir::temp().filePath("TreeSeg_log.txt"));
	if (f.open(QIODevice::Append | QIODevice::Text))
	{
		QTextStream(&f) << QDateTime::currentDateTime().toString("yyyy-MM-dd hh:mm:ss.zzz") << "  " << line << "\n";
		f.flush();
	}
}

int setSF(ccPointCloud* pc, const char* name, size_t n, const std::function<ScalarType(size_t)>& val)
{
	int old = pc->getScalarFieldIndexByName(name);
	if (old >= 0)
		pc->deleteScalarField(old);
	auto* sf = new ccScalarField(name);
	if (!sf->resizeSafe(n))
	{
		sf->release();
		return -1;
	}
	for (size_t i = 0; i < n; ++i)
		sf->setValue(i, val(i));
	sf->computeMinAndMax();
	int idx = pc->addScalarField(sf);
	if (idx < 0)
		sf->release();
	return idx;
}

CCCoreLib::ScalarField* getSF(ccPointCloud* pc, const char* name)
{
	int idx = pc->getScalarFieldIndexByName(name);
	return idx >= 0 ? pc->getScalarField(idx) : nullptr;
}

std::vector<double> localCoords(const ccPointCloud* pc)
{
	const unsigned n = pc->size();
	std::vector<double> xyz(size_t(n) * 3);
	for (unsigned i = 0; i < n; ++i)
	{
		const CCVector3* P = pc->getPoint(i);
		xyz[3 * size_t(i)] = P->x;
		xyz[3 * size_t(i) + 1] = P->y;
		xyz[3 * size_t(i) + 2] = P->z;
	}
	return xyz;
}

treeseg::CoordTransform globalTransform(const ccPointCloud* pc)
{
	return [pc](double& x, double& y, double& z) {
		CCVector3d g = pc->toGlobal3d(CCVector3d(x, y, z));
		x = g.x;
		y = g.y;
		z = g.z;
	};
}

std::vector<treeseg::TreeInfo> globalInfos(const ccPointCloud* pc, const treeseg::Analysis& a)
{
	auto T = globalTransform(pc);
	std::vector<treeseg::TreeInfo> out;
	for (auto& g : a.trees)
	{
		treeseg::TreeInfo t = g.info;
		T(t.x, t.y, t.z);
		out.push_back(t);
	}
	return out;
}

bool writeCSV(const QString& path, const std::vector<treeseg::TreeInfo>& trees)
{
	QFile f(path);
	if (!f.open(QIODevice::WriteOnly | QIODevice::Text))
		return false;
	QTextStream(&f) << QString::fromStdString(treeseg::treesToCSV(trees));
	return true;
}

void applyScalarFields(ccPointCloud* pc, const treeseg::Result& result, bool addHag, int idOffset)
{
	const size_t n = pc->size();
	if (addHag)
		setSF(pc, "HeightAboveGround", n, [&](size_t i) { return static_cast<ScalarType>(result.hag[i]); });
	setSF(pc, "TreeClass", n, [&](size_t i) { return static_cast<ScalarType>(result.cls[i]); });
	int idIdx = setSF(pc, "TreeID", n, [&](size_t i) {
		return static_cast<ScalarType>(result.treeId[i] > 0 ? result.treeId[i] + idOffset : 0);
	});
	if (idIdx >= 0)
	{
		pc->setCurrentDisplayedScalarField(idIdx);
		pc->showSF(true);
	}
}

// labels from the scalar fields of a cloud
bool readLabels(ccPointCloud* pc, std::vector<int32_t>& ids, std::vector<uint8_t>& cls, bool& hasCls)
{
	CCCoreLib::ScalarField* sid = getSF(pc, "TreeID");
	if (!sid)
		return false;
	const unsigned n = pc->size();
	ids.resize(n);
	for (unsigned i = 0; i < n; ++i)
	{
		ScalarType v = sid->getValue(i);
		ids[i] = std::isfinite(v) ? int32_t(std::lround(v)) : 0;
	}
	CCCoreLib::ScalarField* sc = getSF(pc, "TreeClass");
	hasCls = sc != nullptr;
	cls.assign(n, treeseg::CLS_CROWN);
	if (sc)
		for (unsigned i = 0; i < n; ++i)
		{
			ScalarType v = sc->getValue(i);
			cls[i] = std::isfinite(v) ? uint8_t(std::max(0L, std::min(4L, std::lround(v)))) : 0;
		}
	return true;
}

// Runs job(progress) in a worker thread while the GUI shows a progress dialog.
// Returns false if cancelled. Exceptions are reported in 'error'.
bool runWithProgress(QWidget* parent, const QString& title, const std::function<void(const treeseg::ProgressFn&)>& job, QString& error)
{
	QProgressDialog pdlg(title, "Zrušiť", 0, 100, parent);
	pdlg.setWindowTitle("TreeSeg");
	pdlg.setWindowModality(Qt::WindowModal);
	pdlg.setMinimumDuration(0);
	pdlg.setValue(0);

	std::atomic<int> pct{0};
	std::atomic<bool> cancel{false}, done{false};
	QMutex msgMutex;
	std::string msg;
	std::string err;
	treeseg::ProgressFn progress = [&](int p, const std::string& m) {
		pct = p;
		{
			QMutexLocker lk(&msgMutex);
			if (m != msg)
				diagLog(QString("  [%1%] %2").arg(p).arg(QString::fromStdString(m)));
			msg = m;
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
			err = "Nedostatok pamäte (skús väčší voxel alebo menší výrez)";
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
			QMutexLocker lk(&msgMutex);
			pdlg.setLabelText(QString("%1\n%2").arg(title, QString::fromStdString(msg)));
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

// analysis + CSV + DXF for one cloud
bool exportTrees(ccMainAppInterface* app, ccPointCloud* pc, const std::vector<int32_t>& ids, const std::vector<uint8_t>& cls, bool hasCls,
                 const treeseg::AnalysisParams& ap, const QString& csv, const QString& dxf, const treeseg::DxfOptions& dopt, QWidget* parent)
{
	std::vector<double> xyz = localCoords(pc);
	treeseg::Analysis an;
	QString error;
	auto job = [&](const treeseg::ProgressFn& pf) {
		an = treeseg::analyzeTrees(xyz.data(), pc->size(), ids.data(), hasCls ? cls.data() : nullptr, ap, pf);
	};
	bool ok;
	if (parent)
		ok = runWithProgress(parent, QString("Analýza stromov '%1'").arg(pc->getName()), job, error);
	else
	{
		job(nullptr);
		ok = !an.cancelled;
	}
	if (!ok || an.cancelled)
	{
		if (app)
			app->dispToConsole("[TreeSeg] Export prerušený " + error, ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return false;
	}
	for (const QString& line : QString::fromStdString(an.log).split('\n', Qt::SkipEmptyParts))
		if (app)
			app->dispToConsole("[TreeSeg] " + line);
	bool allOk = true;
	if (!csv.isEmpty())
	{
		bool w = writeCSV(csv, globalInfos(pc, an));
		allOk &= w;
		if (app)
			app->dispToConsole(w ? QString("[TreeSeg] Tabuľka stromov: ") + csv : QString("[TreeSeg] Nedá sa zapísať ") + csv,
			                   w ? ccMainAppInterface::STD_CONSOLE_MESSAGE : ccMainAppInterface::ERR_CONSOLE_MESSAGE);
	}
	if (!dxf.isEmpty())
	{
		std::string err;
		bool w = treeseg::writeDXF(dxf.toLocal8Bit().toStdString(), an, dopt, globalTransform(pc), err);
		allOk &= w;
		if (app)
			app->dispToConsole(w ? QString("[TreeSeg] DXF: ") + dxf : QString("[TreeSeg] DXF chyba: ") + QString::fromStdString(err),
			                   w ? ccMainAppInterface::STD_CONSOLE_MESSAGE : ccMainAppInterface::ERR_CONSOLE_MESSAGE);
	}
	return allOk;
}

QString perCloudPath(QString path, const QString& cloudName, size_t cloudCount, const QString& ext)
{
	if (cloudCount > 1)
		path.replace("." + ext, "_" + cloudName + "." + ext, Qt::CaseInsensitive);
	return path;
}

// command line:
// -TREESEG [-VOXEL v] [-MIN_TREE_HEIGHT h] [-UNDERSTORY_HEIGHT h] [-FIRST_ID n] [-CSV file] [-DXF file]
struct CommandTreeSeg : public ccCommandLineInterface::Command
{
	CommandTreeSeg() : ccCommandLineInterface::Command("TreeSeg", "TREESEG") {}

	bool process(ccCommandLineInterface& cmd) override
	{
		cmd.print("[TreeSeg]");
		if (cmd.clouds().empty())
			return cmd.error("No cloud loaded");
		treeseg::Params p;
		QString csv, dxf;
		int firstId = 1;
		while (!cmd.arguments().empty())
		{
			const QString arg = cmd.arguments().front();
			auto takeNum = [&](double& v) {
				cmd.arguments().pop_front();
				bool ok = false;
				if (!cmd.arguments().empty())
					v = cmd.arguments().takeFirst().toDouble(&ok);
				return ok;
			};
			auto takeStr = [&](QString& v) {
				cmd.arguments().pop_front();
				if (cmd.arguments().empty())
					return false;
				v = cmd.arguments().takeFirst();
				return true;
			};
			double tmp = 0;
			if (ccCommandLineInterface::IsCommand(arg, "VOXEL"))
			{
				if (!takeNum(p.voxelSize))
					return cmd.error("Invalid -VOXEL value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "MIN_TREE_HEIGHT"))
			{
				if (!takeNum(p.minTreeHeight))
					return cmd.error("Invalid -MIN_TREE_HEIGHT value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "UNDERSTORY_HEIGHT"))
			{
				if (!takeNum(p.understoryHeight))
					return cmd.error("Invalid -UNDERSTORY_HEIGHT value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "FIRST_ID"))
			{
				if (!takeNum(tmp))
					return cmd.error("Invalid -FIRST_ID value");
				firstId = std::max(1, int(tmp));
			}
			else if (ccCommandLineInterface::IsCommand(arg, "CSV"))
			{
				if (!takeStr(csv))
					return cmd.error("Missing -CSV file name");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "DXF"))
			{
				if (!takeStr(dxf))
					return cmd.error("Missing -DXF file name");
			}
			else
				break;
		}
		p.graphRadius = std::max(p.graphRadius, 2.0 * p.voxelSize);
		for (CLCloudDesc& desc : cmd.clouds())
		{
			ccPointCloud* pc = desc.pc;
			if (!pc || pc->size() == 0)
				continue;
			std::vector<double> xyz = localCoords(pc);
			treeseg::Result r = treeseg::segment(xyz.data(), pc->size(), p);
			for (const QString& line : QString::fromStdString(r.log).split('\n', Qt::SkipEmptyParts))
				cmd.print("[TreeSeg] " + line);
			if (r.cancelled || r.treeId.size() != pc->size())
				return cmd.error("Segmentation failed");
			applyScalarFields(pc, r, true, firstId - 1);
			if (!csv.isEmpty() || !dxf.isEmpty())
			{
				std::vector<int32_t> ids;
				std::vector<uint8_t> cls;
				bool hasCls = false;
				readLabels(pc, ids, cls, hasCls);
				treeseg::AnalysisParams ap;
				treeseg::DxfOptions dopt;
				if (!exportTrees(nullptr, pc, ids, cls, hasCls, ap, perCloudPath(csv, desc.basename, cmd.clouds().size(), "csv"),
				                 perCloudPath(dxf, desc.basename, cmd.clouds().size(), "dxf"), dopt, nullptr))
					return cmd.error("Export failed");
				if (!csv.isEmpty())
					cmd.print("[TreeSeg] CSV: " + perCloudPath(csv, desc.basename, cmd.clouds().size(), "csv"));
				if (!dxf.isEmpty())
					cmd.print("[TreeSeg] DXF: " + perCloudPath(dxf, desc.basename, cmd.clouds().size(), "dxf"));
			}
			desc.basename += "_TREESEG";
		}
		return true;
	}
};

std::vector<ccPointCloud*> selectedClouds(ccMainAppInterface* app)
{
	std::vector<ccPointCloud*> clouds;
	for (ccHObject* e : app->getSelectedEntities())
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
			clouds.push_back(ccHObjectCaster::ToPointCloud(e));
	return clouds;
}

} // namespace

void qTreeSeg::registerCommands(ccCommandLineInterface* cmd)
{
	if (cmd)
		cmd->registerCommand(ccCommandLineInterface::Command::Shared(new CommandTreeSeg));
}

// =====================================================================================
// segmentation

void qTreeSeg::doSegmentation()
{
	if (!m_app)
		return;
	std::vector<ccPointCloud*> clouds = selectedClouds(m_app);
	if (clouds.empty())
	{
		m_app->dispToConsole("[TreeSeg] Vyber mračno bodov", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	diagLog(QString("Segmentation started, %1 cloud(s) selected").arg(clouds.size()));
	TreeSegDialog dlg(m_app->getMainWindow());
	if (!dlg.exec())
		return;
	dlg.saveSettings();
	const treeseg::Params params = dlg.params();
	const int idOffset = dlg.firstNumber() - 1;

	for (ccPointCloud* pc : clouds)
	{
		const size_t n = pc->size();
		if (n == 0)
			continue;
		diagLog(QString("Cloud '%1': %2 points").arg(pc->getName()).arg(n));
		std::vector<double> xyz;
		try
		{
			xyz = localCoords(pc);
		}
		catch (const std::bad_alloc&)
		{
			m_app->dispToConsole("[TreeSeg] Nedostatok pamäte", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		treeseg::Result result;
		QElapsedTimer timer;
		timer.start();
		QString error;
		bool ok = runWithProgress(m_app->getMainWindow(), QString("Segmentácia '%1' (%2 bodov)").arg(pc->getName()).arg(n),
		                          [&](const treeseg::ProgressFn& pf) { result = treeseg::segment(xyz.data(), n, params, pf); }, error);
		std::vector<double>().swap(xyz);
		diagLog("Worker finished: " + QString::fromStdString(result.log).replace('\n', " | ") + error);
		for (const QString& line : QString::fromStdString(result.log).split('\n', Qt::SkipEmptyParts))
			m_app->dispToConsole("[TreeSeg] " + line);
		if (!ok || result.cancelled || result.treeId.size() != n)
		{
			m_app->dispToConsole("[TreeSeg] Segmentácia prerušená " + error, ccMainAppInterface::WRN_CONSOLE_MESSAGE);
			return;
		}
		m_app->dispToConsole(QString("[TreeSeg] Hotovo za %1 s").arg(timer.elapsed() / 1000.0, 0, 'f', 1));

		applyScalarFields(pc, result, dlg.addHeightField(), idOffset);
		m_app->dispToConsole("[TreeSeg] Scalar fieldy: TreeID (0 = bez stromu), TreeClass (1 terén, 2 podrast, 3 kmeň, 4 koruna/konáre, 0 nezaradené)");

		// separate clouds
		if (dlg.splitTrees() || dlg.exportUnderstory())
		{
			auto* group = new ccHObject(pc->getName() + " - TreeSeg");
			if (dlg.splitTrees() && !result.trees.empty())
			{
				std::vector<CCCoreLib::ReferenceCloud*> refs(result.trees.size() + 1, nullptr);
				for (size_t t = 1; t <= result.trees.size(); ++t)
					refs[t] = new CCCoreLib::ReferenceCloud(pc);
				for (unsigned i = 0; i < n; ++i)
					if (result.treeId[i] > 0)
						refs[result.treeId[i]]->addPointIndex(i);
				for (size_t t = 1; t <= result.trees.size(); ++t)
				{
					if (refs[t]->size())
					{
						ccPointCloud* tc = pc->partialClone(refs[t]);
						if (tc)
						{
							const auto& T = result.trees[t - 1];
							QString name = QString("Strom_%1 (h=%2 m").arg(int(t) + idOffset, 3, 10, QChar('0')).arg(T.height, 0, 'f', 1);
							if (T.dbh > 0)
								name += QString(", DBH=%1 cm").arg(T.dbh * 100, 0, 'f', 1);
							name += ")";
							tc->setName(name);
							tc->setColor(ccColor::Generator::Random());
							tc->showColors(true);
							tc->showSF(false);
							group->addChild(tc);
						}
					}
					delete refs[t];
				}
			}
			if (dlg.exportUnderstory())
			{
				const char* names[3] = {"Nezaradené", "Terén", "Podrast"};
				for (uint8_t c = 0; c <= 2; ++c)
				{
					CCCoreLib::ReferenceCloud ref(pc);
					for (unsigned i = 0; i < n; ++i)
						if (result.treeId[i] == 0 && result.cls[i] == c)
							ref.addPointIndex(i);
					if (ref.size() == 0)
						continue;
					ccPointCloud* oc = pc->partialClone(&ref);
					if (oc)
					{
						oc->setName(names[c]);
						oc->showSF(false);
						group->addChild(oc);
					}
				}
			}
			if (group->getChildrenNumber())
			{
				pc->setEnabled(false);
				m_app->addToDB(group);
			}
			else
				delete group;
		}

		// table + drawing (from the final labels)
		QString csv = dlg.csvPath();
		QString dxf = dlg.dxf()->exportEnabled() ? dlg.dxf()->path() : QString();
		if (!csv.isEmpty() || !dxf.isEmpty())
		{
			std::vector<int32_t> ids;
			std::vector<uint8_t> cls;
			bool hasCls = false;
			readLabels(pc, ids, cls, hasCls);
			treeseg::AnalysisParams ap;
			dlg.dxf()->applyTo(ap);
			exportTrees(m_app, pc, ids, cls, hasCls, ap, perCloudPath(csv, pc->getName(), clouds.size(), "csv"),
			            perCloudPath(dxf, pc->getName(), clouds.size(), "dxf"), dlg.dxf()->options(), m_app->getMainWindow());
		}

		int withDbh = 0;
		for (auto& t : result.trees)
			withDbh += (t.dbh > 0);
		m_app->dispToConsole(QString("[TreeSeg] %1 stromov (čísla %2–%3), DBH zmerané pri %4")
		                         .arg(result.trees.size())
		                         .arg(1 + idOffset)
		                         .arg(int(result.trees.size()) + idOffset)
		                         .arg(withDbh));
		diagLog("Cloud done");
		pc->prepareDisplayForRefresh();
	}
	m_app->refreshAll();
	m_app->updateUI();
}

// =====================================================================================
// export from existing TreeID

void qTreeSeg::doExport()
{
	if (!m_app)
		return;
	std::vector<ccPointCloud*> clouds = selectedClouds(m_app);
	if (clouds.empty())
	{
		m_app->dispToConsole("[TreeSeg] Vyber mračno bodov so scalar fieldom TreeID", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	TreeExportDialog dlg(m_app->getMainWindow());
	if (!dlg.exec())
		return;
	dlg.saveSettings();
	QString dxf = dlg.dxf()->path();
	QString csv = dlg.csvPath();
	if (dxf.isEmpty() && csv.isEmpty())
	{
		m_app->dispToConsole("[TreeSeg] Nie je zadaný súbor DXF ani CSV", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	for (ccPointCloud* pc : clouds)
	{
		std::vector<int32_t> ids;
		std::vector<uint8_t> cls;
		bool hasCls = false;
		if (!readLabels(pc, ids, cls, hasCls))
		{
			m_app->dispToConsole(QString("[TreeSeg] Mračno '%1' nemá scalar field TreeID").arg(pc->getName()), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			continue;
		}
		if (!hasCls)
			m_app->dispToConsole("[TreeSeg] Chýba TreeClass: terén sa odhadne z najnižších bodov, obrysy podrastu sa nevytvoria",
			                     ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		treeseg::AnalysisParams ap;
		dlg.dxf()->applyTo(ap);
		exportTrees(m_app, pc, ids, cls, hasCls, ap, perCloudPath(csv, pc->getName(), clouds.size(), "csv"),
		            perCloudPath(dxf, pc->getName(), clouds.size(), "dxf"), dlg.dxf()->options(), m_app->getMainWindow());
	}
}

// =====================================================================================
// manual corrections

void qTreeSeg::doEdit()
{
	if (!m_app)
		return;
	std::vector<ccPointCloud*> clouds = selectedClouds(m_app);
	if (clouds.size() != 1)
	{
		m_app->dispToConsole("[TreeSeg] Vyber jedno mračno so scalar fieldom TreeID", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	ccPointCloud* pc = clouds[0];
	CCCoreLib::ScalarField* sid = getSF(pc, "TreeID");
	if (!sid)
	{
		m_app->dispToConsole("[TreeSeg] Mračno nemá scalar field TreeID", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	CCCoreLib::ScalarField* scl = getSF(pc, "TreeClass");
	TreeEditDialog dlg(m_app->getMainWindow());
	if (!dlg.exec())
		return;
	const unsigned n = pc->size();
	auto idAt = [&](unsigned i) {
		ScalarType v = sid->getValue(i);
		return std::isfinite(v) ? int(std::lround(v)) : 0;
	};
	std::map<int, size_t> count;
	for (unsigned i = 0; i < n; ++i)
		if (idAt(i) > 0)
			++count[idAt(i)];
	auto exists = [&](int id) { return count.count(id) > 0; };
	int maxId = count.empty() ? 0 : count.rbegin()->first;
	QString msg;

	switch (dlg.operation())
	{
	case TreeEditDialog::Merge:
	{
		QList<int> ids = dlg.mergeIds();
		ids.erase(std::remove_if(ids.begin(), ids.end(), [&](int v) { return !exists(v); }), ids.end());
		if (ids.size() < 2)
		{
			m_app->dispToConsole("[TreeSeg] Zadaj aspoň dve existujúce čísla stromov", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		const int target = ids.front();
		size_t changed = 0;
		for (unsigned i = 0; i < n; ++i)
		{
			int v = idAt(i);
			if (v != target && ids.contains(v))
			{
				sid->setValue(i, ScalarType(target));
				++changed;
			}
		}
		QStringList s;
		for (int v : ids)
			s << QString::number(v);
		msg = QString("Zlúčené stromy %1 → %2 (%3 bodov)").arg(s.join(", ")).arg(target).arg(changed);
		break;
	}
	case TreeEditDialog::ToUnderstory:
	{
		QList<int> ids = dlg.understoryIds();
		size_t changed = 0;
		for (unsigned i = 0; i < n; ++i)
			if (ids.contains(idAt(i)))
			{
				sid->setValue(i, 0);
				if (scl)
					scl->setValue(i, ScalarType(treeseg::CLS_UNDERSTORY));
				++changed;
			}
		msg = QString("Do podrastu preradených %1 bodov").arg(changed);
		break;
	}
	case TreeEditDialog::Renumber:
	{
		std::vector<int> old;
		for (auto& kv : count)
			old.push_back(kv.first);
		if (dlg.renumberByPosition())
		{
			std::map<int, std::array<double, 3>> c; // sum x, sum y, count
			for (unsigned i = 0; i < n; ++i)
			{
				int v = idAt(i);
				if (v <= 0)
					continue;
				CCVector3d g = pc->toGlobal3d(CCVector3d::fromArray(pc->getPoint(i)->u));
				auto& a = c[v];
				a[0] += g.x;
				a[1] += g.y;
				a[2] += 1;
			}
			// north to south in rows of 5 m, west to east inside a row
			std::sort(old.begin(), old.end(), [&](int a, int b) {
				double ya = c[a][1] / c[a][2], yb = c[b][1] / c[b][2];
				long ra = long(std::floor(-ya / 5.0)), rb = long(std::floor(-yb / 5.0));
				if (ra != rb)
					return ra < rb;
				return c[a][0] / c[a][2] < c[b][0] / c[b][2];
			});
		}
		std::map<int, int> to;
		for (size_t k = 0; k < old.size(); ++k)
			to[old[k]] = dlg.renumberStart() + int(k);
		for (unsigned i = 0; i < n; ++i)
		{
			int v = idAt(i);
			if (v > 0)
				sid->setValue(i, ScalarType(to[v]));
		}
		msg = QString("Prečíslovaných %1 stromov (%2–%3)").arg(old.size()).arg(dlg.renumberStart()).arg(dlg.renumberStart() + int(old.size()) - 1);
		break;
	}
	case TreeEditDialog::Split:
	{
		const int id = dlg.splitId();
		if (!exists(id))
		{
			m_app->dispToConsole(QString("[TreeSeg] Strom %1 neexistuje").arg(id), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		// tree points + ground points around (terrain model)
		CCVector3 bbMin(1e30f, 1e30f, 1e30f), bbMax(-1e30f, -1e30f, -1e30f);
		for (unsigned i = 0; i < n; ++i)
			if (idAt(i) == id)
			{
				const CCVector3* P = pc->getPoint(i);
				for (int d = 0; d < 3; ++d)
				{
					bbMin.u[d] = std::min(bbMin.u[d], P->u[d]);
					bbMax.u[d] = std::max(bbMax.u[d], P->u[d]);
				}
			}
		std::vector<unsigned> idx;
		std::vector<uint8_t> isTree;
		std::vector<double> xyz;
		for (unsigned i = 0; i < n; ++i)
		{
			const CCVector3* P = pc->getPoint(i);
			bool t = idAt(i) == id;
			bool g = scl && std::lround(scl->getValue(i)) == treeseg::CLS_GROUND && P->x > bbMin.x - 2 && P->x < bbMax.x + 2 && P->y > bbMin.y - 2 &&
			         P->y < bbMax.y + 2;
			if (t || g)
			{
				idx.push_back(i);
				isTree.push_back(t ? 1 : 0);
				xyz.push_back(P->x);
				xyz.push_back(P->y);
				xyz.push_back(P->z);
			}
		}
		TreeSegDialog segDlg(m_app->getMainWindow()); // saved segmentation parameters
		treeseg::Params p = segDlg.params();
		std::vector<int32_t> parts;
		std::string log;
		QString error;
		bool ok = runWithProgress(m_app->getMainWindow(), QString("Rozdeľovanie stromu %1").arg(id),
		                          [&](const treeseg::ProgressFn&) { parts = treeseg::splitTree(xyz.data(), idx.size(), isTree.data(), dlg.splitParts(), p, log); },
		                          error);
		for (const QString& line : QString::fromStdString(log).split('\n', Qt::SkipEmptyParts))
			m_app->dispToConsole("[TreeSeg] " + line);
		if (!ok || parts.size() != idx.size())
		{
			m_app->dispToConsole("[TreeSeg] Rozdelenie zlyhalo " + error, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		int nParts = 0;
		for (size_t k = 0; k < idx.size(); ++k)
			if (parts[k] > 0)
			{
				sid->setValue(idx[k], ScalarType(maxId + parts[k]));
				nParts = std::max(nParts, parts[k]);
			}
		if (nParts == 0)
			msg = QString("Strom %1 sa nepodarilo rozdeliť").arg(id);
		else
		{
			QStringList s;
			s << QString::number(id);
			for (int k = 1; k <= nParts; ++k)
				s << QString::number(maxId + k);
			msg = QString("Strom %1 rozdelený na %2 časti: %3").arg(id).arg(nParts + 1).arg(s.join(", "));
		}
		break;
	}
	}

	sid->computeMinAndMax();
	if (scl)
		scl->computeMinAndMax();
	int idx = pc->getScalarFieldIndexByName("TreeID");
	pc->setCurrentDisplayedScalarField(idx);
	pc->showSF(true);
	pc->prepareDisplayForRefresh();
	m_app->dispToConsole("[TreeSeg] " + msg);
	m_app->refreshAll();
	m_app->updateUI();
}
