#include "qTreeSeg.h"
#include "TreeSegDialog.h"
#include "TreeSegCore.h"

// CloudCompare
#include <ReferenceCloud.h>
#include <ccCommandLineInterface.h>
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QMainWindow>
#include <QMessageBox>
#include <QProgressDialog>
#include <QTextStream>
#include <QThread>
#include <QDir>
#include <QDateTime>
#include <QMutex>
#include <QMutexLocker>

// std
#include <atomic>
#include <thread>

qTreeSeg::qTreeSeg(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qTreeSeg/info.json")
{
}

void qTreeSeg::onNewSelection(const ccHObject::Container& selectedEntities)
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

QList<QAction*> qTreeSeg::getActions()
{
	if (!m_action)
	{
		m_action = new QAction("Tree segmentation", this);
		m_action->setToolTip(getDescription());
		m_action->setIcon(getIcon());
		connect(m_action, &QAction::triggered, this, &qTreeSeg::doAction);
	}
	return {m_action};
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

void applyScalarFields(ccPointCloud* pc, const treeseg::Result& result, bool addHag)
{
	const size_t n = pc->size();
	if (addHag)
		setSF(pc, "HeightAboveGround", n, [&](size_t i) { return static_cast<ScalarType>(result.hag[i]); });
	setSF(pc, "TreeClass", n, [&](size_t i) { return static_cast<ScalarType>(result.cls[i]); });
	int idIdx = setSF(pc, "TreeID", n, [&](size_t i) { return static_cast<ScalarType>(result.treeId[i]); });
	if (idIdx >= 0)
	{
		pc->setCurrentDisplayedScalarField(idIdx);
		pc->showSF(true);
	}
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

void toGlobal(const ccPointCloud* pc, std::vector<treeseg::TreeInfo>& trees)
{
	for (auto& t : trees)
	{
		CCVector3d g = pc->toGlobal3d(CCVector3d(t.x, t.y, t.z));
		t.x = g.x;
		t.y = g.y;
		t.z = g.z;
	}
}

bool writeCSV(const QString& path, const std::vector<treeseg::TreeInfo>& trees)
{
	QFile f(path);
	if (!f.open(QIODevice::WriteOnly | QIODevice::Text))
		return false;
	QTextStream(&f) << QString::fromStdString(treeseg::treesToCSV(trees));
	return true;
}

// command line: -TREESEG [-VOXEL v] [-MIN_TREE_HEIGHT h] [-UNDERSTORY_HEIGHT h] [-CSV file]
struct CommandTreeSeg : public ccCommandLineInterface::Command
{
	CommandTreeSeg() : ccCommandLineInterface::Command("TreeSeg", "TREESEG") {}

	bool process(ccCommandLineInterface& cmd) override
	{
		cmd.print("[TreeSeg]");
		if (cmd.clouds().empty())
			return cmd.error("No cloud loaded");
		treeseg::Params p;
		QString csv;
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
			else if (ccCommandLineInterface::IsCommand(arg, "CSV"))
			{
				cmd.arguments().pop_front();
				if (cmd.arguments().empty())
					return cmd.error("Missing -CSV file name");
				csv = cmd.arguments().takeFirst();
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
			toGlobal(pc, r.trees);
			applyScalarFields(pc, r, true);
			if (!csv.isEmpty())
			{
				QString path = csv;
				if (cmd.clouds().size() > 1)
					path.replace(".csv", "_" + desc.basename + ".csv", Qt::CaseInsensitive);
				if (!writeCSV(path, r.trees))
					return cmd.error("Cannot write " + path);
				cmd.print("[TreeSeg] Tree table: " + path);
			}
			desc.basename += "_TREESEG";
		}
		return true;
	}
};
} // namespace

void qTreeSeg::registerCommands(ccCommandLineInterface* cmd)
{
	if (cmd)
		cmd->registerCommand(ccCommandLineInterface::Command::Shared(new CommandTreeSeg));
}

void qTreeSeg::doAction()
{
	if (!m_app)
		return;

	std::vector<ccPointCloud*> clouds;
	for (ccHObject* e : m_app->getSelectedEntities())
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
			clouds.push_back(ccHObjectCaster::ToPointCloud(e));
	if (clouds.empty())
	{
		m_app->dispToConsole("[TreeSeg] Select a point cloud", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}

	diagLog(QString("Tree segmentation started, %1 cloud(s) selected").arg(clouds.size()));
	TreeSegDialog dlg(m_app->getMainWindow());
	if (!dlg.exec())
		return;
	dlg.saveSettings();
	const treeseg::Params params = dlg.params();
	diagLog("Parameters accepted");

	for (ccPointCloud* pc : clouds)
	{
		const size_t n = pc->size();
		if (n == 0)
			continue;

		// local coordinates (the result positions are converted back to global)
		diagLog(QString("Cloud '%1': %2 points, copying coordinates").arg(pc->getName()).arg(n));
		std::vector<double> xyz;
		try
		{
			xyz = localCoords(pc);
		}
		catch (const std::bad_alloc&)
		{
			m_app->dispToConsole("[TreeSeg] Not enough memory", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}

		// run in a worker thread, keep the GUI alive
		QProgressDialog pdlg(QString("Segmenting '%1' (%2 points)").arg(pc->getName()).arg(n), "Cancel", 0, 100, m_app->getMainWindow());
		pdlg.setWindowTitle("TreeSeg");
		pdlg.setWindowModality(Qt::WindowModal);
		pdlg.setMinimumDuration(0);
		pdlg.setValue(0);

		std::atomic<int> pct{0};
		std::atomic<bool> cancel{false}, done{false};
		QMutex msgMutex;
		std::string msg;
		treeseg::Result result;
		QElapsedTimer timer;
		timer.start();

		std::thread worker([&]() {
			try
			{
				result = treeseg::segment(xyz.data(), n, params, [&](int p, const std::string& m) {
					pct = p;
					{
						QMutexLocker lk(&msgMutex);
						if (m != msg)
							diagLog(QString("  [%1%] %2").arg(p).arg(QString::fromStdString(m)));
						msg = m;
					}
					return !cancel.load();
				});
			}
			catch (const std::bad_alloc&)
			{
				result = treeseg::Result();
				result.log = "Not enough memory (try a larger voxel size)";
				result.cancelled = true;
			}
			catch (const std::exception& e)
			{
				result = treeseg::Result();
				result.log = std::string("Error: ") + e.what();
				result.cancelled = true;
			}
			done = true;
		});
		while (!done)
		{
			{
				QMutexLocker lk(&msgMutex);
				pdlg.setLabelText(QString("%1\n%2").arg(pc->getName(), QString::fromStdString(msg)));
			}
			pdlg.setValue(std::min(99, pct.load()));
			QApplication::processEvents(QEventLoop::AllEvents, 50);
			if (pdlg.wasCanceled())
				cancel = true;
			QThread::msleep(30);
		}
		worker.join();
		diagLog("Worker finished: " + QString::fromStdString(result.log).replace('\n', " | "));
		pdlg.close();
		std::vector<double>().swap(xyz);

		for (const QString& line : QString::fromStdString(result.log).split('\n', Qt::SkipEmptyParts))
			m_app->dispToConsole("[TreeSeg] " + line,
			                     result.cancelled ? ccMainAppInterface::WRN_CONSOLE_MESSAGE : ccMainAppInterface::STD_CONSOLE_MESSAGE);
		if (result.cancelled || result.treeId.size() != n)
			return;
		m_app->dispToConsole(QString("[TreeSeg] Finished in %1 s").arg(timer.elapsed() / 1000.0, 0, 'f', 1));

		toGlobal(pc, result.trees);

		diagLog("Writing scalar fields");
		// scalar fields
		applyScalarFields(pc, result, dlg.addHeightField());
		m_app->dispToConsole("[TreeSeg] Scalar fields: TreeID (0 = no tree), TreeClass (1 ground, 2 understory, 3 stem, 4 crown/branches, 0 unclassified)");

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
							QString name = QString("Tree_%1 (h=%2 m").arg(t, 3, 10, QChar('0')).arg(T.height, 0, 'f', 1);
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
				const char* names[3] = {"Unclassified", "Ground", "Understory"};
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

		// tree table
		QString csv = dlg.csvPath();
		if (!csv.isEmpty())
		{
			if (clouds.size() > 1)
				csv.replace(".csv", "_" + pc->getName() + ".csv", Qt::CaseInsensitive);
			if (writeCSV(csv, result.trees))
				m_app->dispToConsole("[TreeSeg] Tree table saved: " + csv);
			else
				m_app->dispToConsole("[TreeSeg] Cannot write " + csv, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		}

		int withDbh = 0;
		for (auto& t : result.trees)
			withDbh += (t.dbh > 0);
		m_app->dispToConsole(QString("[TreeSeg] %1 trees, DBH measured for %2").arg(result.trees.size()).arg(withDbh));
		diagLog("Cloud done");
		pc->prepareDisplayForRefresh();
	}
	m_app->refreshAll();
	m_app->updateUI();
}
