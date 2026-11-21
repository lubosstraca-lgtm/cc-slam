#include "qTreeSeg.h"
#include "TreeSegCore.h"
#include "TreeSegDialog.h"
#include "TreeSegDxf.h"
#include "TreeSegUtils.h"
#include "TreeEditTool.h"
#include "TreeSegReport.h"

// CloudCompare
#include <ReferenceCloud.h>
#include <ccCommandLineInterface.h>
#include <ccBBox.h>
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccScalarField.h>
#include <FileIOFilter.h>
#include <QFileInfo>
#include <ccGLWindowInterface.h>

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
	if (m_actBatch)
		m_actBatch->setEnabled(true);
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

		m_actEdit = new QAction("Editor stromov", this);
		m_actEdit->setToolTip("Interaktívne úpravy v 3D okne: výber stromu, polygón, pripojenie, rozdelenie, prečíslovanie");
		m_actEdit->setIcon(getIcon());
		connect(m_actEdit, &QAction::triggered, this, &qTreeSeg::doEdit);

		m_actBatch = new QAction("Dávkové spracovanie…", this);
		m_actBatch->setToolTip("Segmentácia a export viacerých súborov naraz");
		m_actBatch->setIcon(getIcon());
		connect(m_actBatch, &QAction::triggered, this, &qTreeSeg::doBatch);
	}
	return {m_actSegment, m_actExport, m_actEdit, m_actBatch};
}

namespace
{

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

// the cloud's local coordinates as packed floats (used in place, no copy)
const float* cloudFloats(const ccPointCloud* pc)
{
	return pc->size() ? reinterpret_cast<const float*>(pc->getPoint(0)) : nullptr;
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

// ASPRS LAS classification (scalar field 'Classification', exported to LAS/LAZ as the class of the
// point). Classes the cloud already has from 6 up (buildings, water, ...) are kept.
void writeLasClassification(ccMainAppInterface* app, ccPointCloud* pc, const std::vector<int32_t>& ids, const std::vector<uint8_t>& cls, bool hasCls,
                            const std::vector<float>* hagIn = nullptr)
{
	const size_t n = pc->size();
	if (ids.size() != n)
		return;
	std::vector<float> hagLocal;
	const std::vector<float>* hag = hagIn;
	if (!hag || hag->size() != n)
	{
		if (CCCoreLib::ScalarField* sh = getSF(pc, "HeightAboveGround"))
		{
			hagLocal.resize(n);
			for (size_t i = 0; i < n; ++i)
			{
				ScalarType v = sh->getValue(unsigned(i));
				hagLocal[i] = std::isfinite(v) ? float(v) : 1.f;
			}
		}
		else
		{
			treeseg::AnalysisParams ap;
			hagLocal = treeseg::heightAboveGround(cloudFloats(pc), n, hasCls ? cls.data() : nullptr, ap);
		}
		hag = &hagLocal;
	}
	std::vector<ScalarType> old;
	if (CCCoreLib::ScalarField* so = getSF(pc, "Classification"))
	{
		old.resize(n);
		for (size_t i = 0; i < n; ++i)
			old[i] = so->getValue(unsigned(i));
	}
	size_t count[6] = {0, 0, 0, 0, 0, 0}, kept = 0;
	setSF(pc, "Classification", n, [&](size_t i) {
		if (!old.empty() && std::isfinite(old[i]) && old[i] >= 6)
		{
			++kept;
			return old[i];
		}
		uint8_t c = treeseg::lasClass(hasCls ? cls[i] : uint8_t(ids[i] > 0 ? treeseg::CLS_CROWN : 0), ids[i], (*hag)[i]);
		count[c]++;
		return ScalarType(c);
	});
	if (app)
		app->dispToConsole(QString("[TreeSeg] LAS klasifikácia (Classification): terén 2: %1, nízka veg. 3: %2, stredná veg. 4: %3, vysoká veg. 5: %4, "
		                           "nezaradené 1: %5%6")
		                       .arg(count[2])
		                       .arg(count[3])
		                       .arg(count[4])
		                       .arg(count[5])
		                       .arg(count[1])
		                       .arg(kept ? QString(", ponechané iné triedy: %1").arg(kept) : QString()));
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

// analysis (incl. quality control -> scalar field TreeQC) + CSV + DXF + PDF for one cloud
bool exportTrees(ccMainAppInterface* app, ccPointCloud* pc, const std::vector<int32_t>& ids, const std::vector<uint8_t>& cls, bool hasCls,
                 const treeseg::AnalysisParams& ap, const QString& csv, const QString& dxf, const treeseg::DxfOptions& dopt, QWidget* parent,
                 const QString& pdf = QString(), const treeseg::ExternalGround* ground = nullptr)
{
	treeseg::Analysis an;
	QString error;
	auto job = [&](const treeseg::ProgressFn& pf) {
		an = treeseg::analyzeTrees(cloudFloats(pc), pc->size(), ids.data(), hasCls ? cls.data() : nullptr, ap, pf, ground);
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

	// quality control: per-point flags of the tree + summary
	{
		std::map<int, uint32_t> qc;
		std::vector<std::pair<int, int>> list;
		for (auto& g : an.trees)
		{
			qc[g.info.id] = g.info.qc;
			if (treeseg::qcNeedsReview(g.info.qc))
				list.push_back({-treeseg::qcSeverity(g.info.qc), g.info.id});
		}
		int old = pc->getScalarFieldIndexByName("TreeQC");
		if (old >= 0)
			pc->deleteScalarField(old);
		auto* sf = new ccScalarField("TreeQC");
		if (sf->resizeSafe(pc->size()))
		{
			for (unsigned i = 0; i < pc->size(); ++i)
			{
				auto it = qc.find(ids[i]);
				sf->setValue(i, ScalarType(it != qc.end() ? it->second : 0));
			}
			sf->computeMinAndMax();
			if (pc->addScalarField(sf) < 0)
				sf->release();
		}
		else
			sf->release();
		if (app)
		{
			std::sort(list.begin(), list.end());
			app->dispToConsole(QString("[TreeSeg] Kontrola kvality: %1 z %2 stromov na kontrolu (scalar field TreeQC, v editore 'Ďalší podozrivý')")
			                       .arg(list.size())
			                       .arg(an.trees.size()),
			                   list.empty() ? ccMainAppInterface::STD_CONSOLE_MESSAGE : ccMainAppInterface::WRN_CONSOLE_MESSAGE);
			for (size_t k = 0; k < list.size() && k < 15; ++k)
				app->dispToConsole(QString("[TreeSeg]   strom %1: %2").arg(list[k].second).arg(qcTextSk(qc[list[k].second])));
			if (list.size() > 15)
				app->dispToConsole(QString("[TreeSeg]   ... a ďalších %1").arg(list.size() - 15));
		}
	}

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
	if (!pdf.isEmpty())
	{
		QString err;
		bool w = writePdfReport(pdf, an, globalTransform(pc), pc->getName(), err);
		allOk &= w;
		if (app)
			app->dispToConsole(w ? QString("[TreeSeg] PDF report: ") + pdf : QString("[TreeSeg] PDF chyba: ") + err,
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
// -TREESEG [-VOXEL v] [-MIN_TREE_HEIGHT h] [-UNDERSTORY_HEIGHT h] [-FIRST_ID n] [-CSV file] [-DXF file] [-PDF file]
struct CommandTreeSeg : public ccCommandLineInterface::Command
{
	CommandTreeSeg() : ccCommandLineInterface::Command("TreeSeg", "TREESEG") {}

	bool process(ccCommandLineInterface& cmd) override
	{
		cmd.print("[TreeSeg]");
		if (cmd.clouds().empty())
			return cmd.error("No cloud loaded");
		treeseg::Params p;
		QString csv, dxf, pdf;
		int firstId = 1;
		double tileMillions = 20, tileOverlap = 12;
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
			else if (ccCommandLineInterface::IsCommand(arg, "TILE_POINTS"))
			{
				if (!takeNum(tileMillions))
					return cmd.error("Invalid -TILE_POINTS value (millions, 0 = off)");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "TILE_OVERLAP"))
			{
				if (!takeNum(tileOverlap))
					return cmd.error("Invalid -TILE_OVERLAP value");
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
			else if (ccCommandLineInterface::IsCommand(arg, "PDF"))
			{
				if (!takeStr(pdf))
					return cmd.error("Missing -PDF file name");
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
			treeseg::Result r = treeseg::segmentTiled(cloudFloats(pc), pc->size(), p, size_t(tileMillions * 1e6), tileOverlap);
			for (const QString& line : QString::fromStdString(r.log).split('\n', Qt::SkipEmptyParts))
				cmd.print("[TreeSeg] " + line);
			if (r.cancelled || r.treeId.size() != pc->size())
				return cmd.error("Segmentation failed");
			applyScalarFields(pc, r, true, firstId - 1);
			writeLasClassification(nullptr, pc, r.treeId, r.cls, true, &r.hag);
			{
				std::vector<int32_t> ids;
				std::vector<uint8_t> cls;
				bool hasCls = false;
				readLabels(pc, ids, cls, hasCls);
				treeseg::AnalysisParams ap;
				treeseg::DxfOptions dopt;
				if (dxf.isEmpty())
				{
					ap.computeSkeleton = false;
					ap.crownLayerStep = 0;
				}
				if (!exportTrees(nullptr, pc, ids, cls, hasCls, ap, perCloudPath(csv, desc.basename, cmd.clouds().size(), "csv"),
				                 perCloudPath(dxf, desc.basename, cmd.clouds().size(), "dxf"), dopt, nullptr,
				                 perCloudPath(pdf, desc.basename, cmd.clouds().size(), "pdf")))
					return cmd.error("Export failed");
				if (!csv.isEmpty())
					cmd.print("[TreeSeg] CSV: " + perCloudPath(csv, desc.basename, cmd.clouds().size(), "csv"));
				if (!dxf.isEmpty())
					cmd.print("[TreeSeg] DXF: " + perCloudPath(dxf, desc.basename, cmd.clouds().size(), "dxf"));
				if (!pdf.isEmpty())
					cmd.print("[TreeSeg] PDF: " + perCloudPath(pdf, desc.basename, cmd.clouds().size(), "pdf"));
			}
			desc.basename += "_TREESEG";
		}
		return true;
	}
};

// segmentation of one cloud with the settings of the dialog (external ground, tiling); false = cancelled / failed
// tile borders of a tiled segmentation (they follow the lowest canopy) as polylines on the terrain
static ccHObject* tileBorders(ccPointCloud* pc, const treeseg::Result& result)
{
	if (result.tileSeams.empty())
		return nullptr;
	auto* group = new ccHObject("Hranice dlaždíc");
	for (const auto& seam : result.tileSeams)
	{
		if (seam.size() < 2)
			continue;
		auto* vert = new ccPointCloud("vertices");
		if (!vert->reserve(unsigned(seam.size())))
		{
			delete vert;
			continue;
		}
		for (const auto& v : seam)
			vert->addPoint(CCVector3(PointCoordinateType(v[0]), PointCoordinateType(v[1]), PointCoordinateType(v[2] + 0.2)));
		vert->copyGlobalShiftAndScale(*pc);
		vert->setEnabled(false);
		auto* pl = new ccPolyline(vert);
		if (!pl->reserve(unsigned(seam.size())))
		{
			delete pl;
			delete vert;
			continue;
		}
		pl->addPointIndex(0, unsigned(seam.size()));
		pl->setClosed(false);
		pl->addChild(vert);
		pl->copyGlobalShiftAndScale(*pc);
		pl->setColor(ccColor::red);
		pl->showColors(true);
		pl->setWidth(2);
		pl->setName(QString("Hranica %1").arg(group->getChildrenNumber() + 1));
		group->addChild(pl);
	}
	if (!group->getChildrenNumber())
	{
		delete group;
		return nullptr;
	}
	return group;
}

// save a cloud without dialogs (format from the extension; LAS/LAZ export the 'Classification' field)
bool saveCloudFile(ccMainAppInterface* app, ccPointCloud* pc, const QString& outFile)
{
	FileIOFilter::SaveParameters sp;
	sp.alwaysDisplaySaveDialog = false;
	sp.parentWidget = app ? app->getMainWindow() : nullptr;
	const QString ext = QFileInfo(outFile).suffix().toLower();
	FileIOFilter::Shared filter = FileIOFilter::FindBestFilterForExtension(ext);
	CC_FILE_ERROR se = filter ? FileIOFilter::SaveToFile(pc, outFile, sp, filter) : CC_FERR_UNKNOWN_FILE;
	if (app)
	{
		if (se == CC_FERR_NO_ERROR)
			app->dispToConsole("[TreeSeg] Mračno uložené: " + outFile);
		else
			app->dispToConsole("[TreeSeg] Mračno sa nepodarilo uložiť: " + outFile + (filter ? QString() : QString(" (formát nie je dostupný)")),
			                   ccMainAppInterface::ERR_CONSOLE_MESSAGE);
	}
	return se == CC_FERR_NO_ERROR;
}

// other clouds in the DB with scalar fields: candidates for classified ground (airborne lidar)
std::vector<ccPointCloud*> groundCandidatesFor(ccMainAppInterface* app, const std::vector<ccPointCloud*>& exclude)
{
	std::vector<ccPointCloud*> c;
	if (ccHObject* root = app->dbRootObject())
	{
		ccHObject::Container all;
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
		for (ccHObject* o : all)
		{
			ccPointCloud* pc = ccHObjectCaster::ToPointCloud(o);
			if (pc && std::find(exclude.begin(), exclude.end(), pc) == exclude.end() && pc->getNumberOfScalarFields() > 0)
				c.push_back(pc);
		}
	}
	return c;
}

// ground points of a classified cloud (e.g. airborne lidar) around 'pc', in the local coordinates of 'pc'
bool collectGround(ccMainAppInterface* m_app, ccPointCloud* pc, ccPointCloud* gc, const QString& field, int groundClass, bool align,
                   std::vector<double>& groundXyz, treeseg::ExternalGround& eg)
{
	groundXyz.clear();
	eg = treeseg::ExternalGround();
	if (!gc)
		return true;
	int sfIdx = gc->getScalarFieldIndexByName(field.toStdString());
	if (sfIdx < 0)
	{
		m_app->dispToConsole(QString("[TreeSeg] Mračno '%1' nemá scalar field '%2'").arg(gc->getName(), field), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return false;
	}
	CCCoreLib::ScalarField* gsf = gc->getScalarField(sfIdx);
	ccBBox bb = pc->getOwnBB();
	const double m = 5.0;
	for (unsigned i = 0; i < gc->size(); ++i)
	{
		ScalarType v = gsf->getValue(i);
		if (!std::isfinite(v) || std::lround(v) != groundClass)
			continue;
		CCVector3d L = pc->toLocal3d(gc->toGlobal3d(*gc->getPoint(i)));
		if (L.x < bb.minCorner().x - m || L.x > bb.maxCorner().x + m || L.y < bb.minCorner().y - m || L.y > bb.maxCorner().y + m)
			continue;
		groundXyz.push_back(L.x);
		groundXyz.push_back(L.y);
		groundXyz.push_back(L.z);
	}
	eg.xyz = groundXyz.data();
	eg.n = groundXyz.size() / 3;
	eg.alignHeight = align;
	m_app->dispToConsole(QString("[TreeSeg] Terén z mračna '%1': %2 bodov triedy %3 v oblasti").arg(gc->getName()).arg(eg.n).arg(groundClass));
	if (eg.n == 0)
		m_app->dispToConsole("[TreeSeg] V oblasti mračna nie sú žiadne body terénu – použije sa terén zo SLAM mračna (skontroluj súradnice / triedu)",
		                     ccMainAppInterface::WRN_CONSOLE_MESSAGE);
	return true;
}

bool segmentOneCloud(ccMainAppInterface* m_app, ccPointCloud* pc, const TreeSegDialog& dlg, treeseg::Result& result)
{
	const size_t n = pc->size();
	const treeseg::Params params = dlg.params();
	// external ground (classified airborne lidar) in the local coordinates of this cloud
	std::vector<double> groundXyz;
	treeseg::ExternalGround eg;
	if (!collectGround(m_app, pc, dlg.groundCloud(), dlg.groundField(), dlg.groundClass(), dlg.alignGroundHeight(), groundXyz, eg))
		return false;
	QElapsedTimer timer;
	timer.start();
	QString error;
	bool ok = runWithProgress(m_app->getMainWindow(), QString("Segmentácia '%1' (%2 bodov)").arg(pc->getName()).arg(n),
	                          [&](const treeseg::ProgressFn& pf) {
		                          result = treeseg::segmentTiled(cloudFloats(pc), n, params, dlg.tilePoints(), dlg.tileOverlap(), pf, eg.n ? &eg : nullptr);
	                          },
	                          error);
	diagLog("Worker finished: " + QString::fromStdString(result.log).replace('\n', " | ") + error);
	for (const QString& line : QString::fromStdString(result.log).split('\n', Qt::SkipEmptyParts))
		m_app->dispToConsole("[TreeSeg] " + line, line.startsWith("WARNING") ? ccMainAppInterface::WRN_CONSOLE_MESSAGE : ccMainAppInterface::STD_CONSOLE_MESSAGE);
	if (!ok || result.cancelled || result.treeId.size() != n)
	{
		m_app->dispToConsole("[TreeSeg] Segmentácia prerušená " + error, ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return false;
	}
	m_app->dispToConsole(QString("[TreeSeg] Hotovo za %1 s").arg(timer.elapsed() / 1000.0, 0, 'f', 1));

	return true;
}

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
	std::vector<ccPointCloud*> groundCandidates = groundCandidatesFor(m_app, clouds);
	TreeSegDialog dlg(m_app->getMainWindow(), groundCandidates);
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
		treeseg::Result result;
		if (!segmentOneCloud(m_app, pc, dlg, result))
			return;
		applyScalarFields(pc, result, dlg.addHeightField(), idOffset);
		if (dlg.lasClassification())
			writeLasClassification(m_app, pc, result.treeId, result.cls, true, &result.hag);
		if (ccHObject* borders = tileBorders(pc, result))
		{
			borders->setName(pc->getName() + " - hranice dlaždíc");
			m_app->addToDB(borders, false, true, false, false);
			m_app->dispToConsole("[TreeSeg] Hranice dlaždíc (vedú cez najnižšie miesta medzi korunami) sú pridané ako polylínie");
		}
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

		// quality control + table + drawing + report (from the final labels)
		{
			QString csv = dlg.csvPath();
			QString dxf = dlg.dxf()->exportEnabled() ? dlg.dxf()->path() : QString();
			QString pdf = dlg.pdfPath();
			std::vector<int32_t> ids;
			std::vector<uint8_t> cls;
			bool hasCls = false;
			readLabels(pc, ids, cls, hasCls);
			treeseg::AnalysisParams ap;
			dlg.dxf()->applyTo(ap);
			if (dxf.isEmpty())
			{
				ap.computeSkeleton = false; // not needed: faster
				ap.crownLayerStep = 0;
			}
			std::vector<double> gbuf;
			treeseg::ExternalGround geg;
			if (dlg.groundCloud() && !collectGround(m_app, pc, dlg.groundCloud(), dlg.groundField(), dlg.groundClass(), dlg.alignGroundHeight(), gbuf, geg))
				geg = treeseg::ExternalGround();
			exportTrees(m_app, pc, ids, cls, hasCls, ap, perCloudPath(csv, pc->getName(), clouds.size(), "csv"),
			            perCloudPath(dxf, pc->getName(), clouds.size(), "dxf"), dlg.dxf()->options(), m_app->getMainWindow(),
			            perCloudPath(pdf, pc->getName(), clouds.size(), "pdf"), geg.n ? &geg : nullptr);
			const QString cloudPath = dlg.classifiedCloudPath();
			if (!cloudPath.isEmpty())
				saveCloudFile(m_app, pc, perCloudPath(cloudPath, pc->getName(), clouds.size(), QFileInfo(cloudPath).suffix().toLower()));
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
	TreeExportDialog dlg(m_app->getMainWindow(), groundCandidatesFor(m_app, clouds));
	if (!dlg.exec())
		return;
	dlg.saveSettings();
	QString dxf = dlg.dxf()->path();
	QString csv = dlg.csvPath();
	QString pdf = dlg.pdfPath();
	if (dxf.isEmpty() && csv.isEmpty() && pdf.isEmpty() && !dlg.lasClassification())
	{
		m_app->dispToConsole("[TreeSeg] Nie je zadaný súbor DXF, CSV ani PDF", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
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
		if (dxf.isEmpty())
		{
			ap.computeSkeleton = false;
			ap.crownLayerStep = 0;
		}
		if (dlg.lasClassification())
			writeLasClassification(m_app, pc, ids, cls, hasCls);
		if (!dxf.isEmpty() || !csv.isEmpty() || !pdf.isEmpty())
		{
			std::vector<double> gbuf;
			treeseg::ExternalGround geg;
			if (dlg.groundCloud() && !collectGround(m_app, pc, dlg.groundCloud(), dlg.groundField(), dlg.groundClass(), dlg.alignGroundHeight(), gbuf, geg))
				geg = treeseg::ExternalGround();
			exportTrees(m_app, pc, ids, cls, hasCls, ap, perCloudPath(csv, pc->getName(), clouds.size(), "csv"),
			            perCloudPath(dxf, pc->getName(), clouds.size(), "dxf"), dlg.dxf()->options(), m_app->getMainWindow(),
			            perCloudPath(pdf, pc->getName(), clouds.size(), "pdf"), geg.n ? &geg : nullptr);
		}
		pc->prepareDisplayForRefresh();
	}
	m_app->refreshAll();
	m_app->updateUI();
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
	ccGLWindowInterface* win = m_app->getActiveGLWindow();
	if (!win)
	{
		m_app->dispToConsole("[TreeSeg] Nie je otvorené 3D okno", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	if (!m_editTool)
	{
		m_editTool = new TreeEditTool(m_app, m_app->getMainWindow());
		connect(m_editTool, &ccOverlayDialog::processFinished, this, [this](bool) {
			m_app->unregisterOverlayDialog(m_editTool);
			m_app->updateUI();
		});
	}
	if (m_editTool->started())
		return;
	if (!m_editTool->setCloud(clouds[0]))
	{
		m_app->dispToConsole("[TreeSeg] Mračno nemá scalar field TreeID – najprv spusti segmentáciu", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	m_editTool->linkWith(win);
	m_app->registerOverlayDialog(m_editTool, Qt::TopRightCorner);
	if (!m_editTool->start())
	{
		m_app->unregisterOverlayDialog(m_editTool);
		return;
	}
	m_app->updateOverlayDialogsPlacement();
}

// =====================================================================================
// batch processing

void qTreeSeg::doBatch()
{
	if (!m_app)
		return;
	QWidget* mw = m_app->getMainWindow();
	// ground candidates = clouds loaded in the DB (e.g. classified airborne lidar)
	auto candidates = [this]() {
		std::vector<ccPointCloud*> c;
		if (ccHObject* root = m_app->dbRootObject())
		{
			ccHObject::Container all;
			root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
			for (ccHObject* o : all)
				if (ccPointCloud* pc = ccHObjectCaster::ToPointCloud(o))
					if (pc->getNumberOfScalarFields() > 0)
						c.push_back(pc);
		}
		return c;
	};
	TreeBatchDialog bdlg(mw);
	connect(&bdlg, &TreeBatchDialog::editSettingsRequested, this, [&]() {
		TreeSegDialog sd(&bdlg, candidates());
		sd.setWindowTitle("TreeSeg – nastavenia pre dávkové spracovanie");
		if (sd.exec())
			sd.saveSettings();
	});
	if (!bdlg.exec())
		return;
	bdlg.saveSettings();
	TreeSegDialog dlg(mw, candidates()); // stored settings, not shown
	QDir outDir(bdlg.outputFolder());
	if (!outDir.exists() && !outDir.mkpath("."))
	{
		m_app->dispToConsole("[TreeSeg] Nedá sa vytvoriť priečinok " + bdlg.outputFolder(), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	const QStringList files = bdlg.files();
	int okCount = 0;
	QElapsedTimer total;
	total.start();
	for (int f = 0; f < files.size(); ++f)
	{
		const QString& file = files[f];
		m_app->dispToConsole(QString("[TreeSeg] === Dávka %1/%2: %3").arg(f + 1).arg(files.size()).arg(file));
		FileIOFilter::LoadParameters lp;
		lp.shiftHandlingMode = ccGlobalShiftManager::NO_DIALOG_AUTO_SHIFT;
		lp.alwaysDisplayLoadDialog = false;
		lp.parentWidget = mw;
		CC_FILE_ERROR err = CC_FERR_NO_ERROR;
		ccHObject* loaded = FileIOFilter::LoadFromFile(file, lp, err, QString());
		if (!loaded || err != CC_FERR_NO_ERROR)
		{
			m_app->dispToConsole("[TreeSeg] Súbor sa nepodarilo načítať: " + file, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			delete loaded;
			continue;
		}
		ccHObject::Container clouds;
		if (loaded->isA(CC_TYPES::POINT_CLOUD))
			clouds.push_back(loaded);
		else
			loaded->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, true);
		const QString base = QFileInfo(file).completeBaseName();
		bool fileOk = !clouds.empty();
		for (size_t c = 0; c < clouds.size(); ++c)
		{
			ccPointCloud* pc = ccHObjectCaster::ToPointCloud(clouds[c]);
			if (!pc || pc->size() == 0)
				continue;
			const QString name = clouds.size() > 1 ? QString("%1_%2").arg(base).arg(c + 1) : base;
			treeseg::Result result;
			if (!segmentOneCloud(m_app, pc, dlg, result))
			{
				fileOk = false;
				if (QMessageBox::question(mw, "TreeSeg", "Segmentácia bola prerušená. Zastaviť celé dávkové spracovanie?") == QMessageBox::Yes)
				{
					delete loaded;
					m_app->dispToConsole("[TreeSeg] Dávkové spracovanie zastavené", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
					return;
				}
				continue;
			}
			applyScalarFields(pc, result, dlg.addHeightField(), dlg.firstNumber() - 1);
			if (dlg.lasClassification())
				writeLasClassification(m_app, pc, result.treeId, result.cls, true, &result.hag);
			std::vector<treeseg::TreeInfo>().swap(result.trees);
			result = treeseg::Result(); // free memory before the analysis

			std::vector<int32_t> ids;
			std::vector<uint8_t> cls;
			bool hasCls = false;
			readLabels(pc, ids, cls, hasCls);
			treeseg::AnalysisParams ap;
			dlg.dxf()->applyTo(ap);
			if (!bdlg.dxf())
			{
				ap.computeSkeleton = false;
				ap.crownLayerStep = 0;
			}
			std::vector<double> gbuf;
			treeseg::ExternalGround geg;
			if (dlg.groundCloud() && !collectGround(m_app, pc, dlg.groundCloud(), dlg.groundField(), dlg.groundClass(), dlg.alignGroundHeight(), gbuf, geg))
				geg = treeseg::ExternalGround();
			if (bdlg.csv() || bdlg.dxf() || bdlg.pdf())
				fileOk &= exportTrees(m_app, pc, ids, cls, hasCls, ap, bdlg.csv() ? outDir.filePath(name + ".csv") : QString(),
				                      bdlg.dxf() ? outDir.filePath(name + ".dxf") : QString(), dlg.dxf()->options(), mw,
				                      bdlg.pdf() ? outDir.filePath(name + ".pdf") : QString(), geg.n ? &geg : nullptr);
			if (bdlg.saveCloud())
				fileOk &= saveCloudFile(m_app, pc, outDir.filePath(name + "_treeseg." + bdlg.cloudFormat()));
		}
		delete loaded;
		okCount += fileOk;
		QApplication::processEvents();
	}
	m_app->dispToConsole(QString("[TreeSeg] Dávkové spracovanie hotové: %1 z %2 súborov bez chýb, %3 min")
	                         .arg(okCount)
	                         .arg(files.size())
	                         .arg(total.elapsed() / 60000.0, 0, 'f', 1));
}
