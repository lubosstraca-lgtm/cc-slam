#include "ShowInView.h"
#include "SlamClip.h"
#include "qTreeSeg.h"
#include "SlamUi.h"
#include "DgnExport.h"
#include "BuildInfo.h"
#include "CloudUtil.h"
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
#include <QIcon>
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
	slamkit::ui::selectionChanged(m_app);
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
		m_actSegment->setToolTip(getDescription() + "\n" + slamkit::buildInfo());
		m_actSegment->setIcon(getIcon());
		connect(m_actSegment, &QAction::triggered, this, &qTreeSeg::doSegmentation);

		m_actExport = new QAction("Export DXF / CSV z TreeID", this);
		m_actExport->setToolTip("Výkres a tabuľka stromov z už segmentovaného mračna (aj po ručných úpravách)");
		m_actExport->setIcon(QIcon(QStringLiteral(":/CC/plugin/qTreeSeg/images/export.png")));
		connect(m_actExport, &QAction::triggered, this, &qTreeSeg::doExport);

		m_actEdit = new QAction("Editor stromov", this);
		m_actEdit->setToolTip("Interaktívne úpravy v 3D okne: výber stromu, polygón, pripojenie, rozdelenie, prečíslovanie");
		m_actEdit->setIcon(QIcon(QStringLiteral(":/CC/plugin/qTreeSeg/images/edit.png")));
		connect(m_actEdit, &QAction::triggered, this, &qTreeSeg::doEdit);

		m_actBatch = new QAction("Dávkové spracovanie…", this);
		m_actBatch->setToolTip("Segmentácia a export viacerých súborov naraz");
		m_actBatch->setIcon(QIcon(QStringLiteral(":/CC/plugin/qTreeSeg/images/batch.png")));
		connect(m_actBatch, &QAction::triggered, this, &qTreeSeg::doBatch);
	}
	// all SLAM plugins together: menu "SLAM", toolbar "SLAM", panel "SLAM" (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_TERRAIN, 20, {m_actSegment, m_actEdit, m_actBatch});
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_EXPORT, 11, {m_actExport});
	slamclip::installToolBar(m_app, QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/clip.png")));
	return {m_actSegment, m_actExport, m_actEdit, m_actBatch};
}

namespace
{

int setSF(ccPointCloud* pc, const char* name, size_t n, const std::function<ScalarType(size_t)>& val)
{
	return cccompat::setScalarFieldFn(pc, name, n, val);
}

// the cloud's local coordinates as packed floats (used in place, no copy)
const float* cloudFloats(const ccPointCloud* pc)
{
	return pc->size() ? reinterpret_cast<const float*>(pc->getPoint(0)) : nullptr;
}

// one or more clouds processed as one point set (tiles of one area), in the local coordinates of the
// first cloud; a single cloud is used in place (no copy)
struct Joint
{
	std::vector<ccPointCloud*> clouds;
	std::vector<size_t> offset; // start of every cloud in the joint arrays (+ total at the end)
	std::vector<float> buf;
	const float* xyz = nullptr;
	size_t n = 0;

	explicit Joint(std::vector<ccPointCloud*> c)
	    : clouds(std::move(c))
	{
	}
	ccPointCloud* ref() const { return clouds.front(); }
	size_t count(size_t k) const { return offset[k + 1] - offset[k]; }
	QString name() const
	{
		return clouds.size() == 1 ? ref()->getName() : QString("%1 + %2").arg(ref()->getName()).arg(clouds.size() - 1);
	}
	bool build()
	{
		offset.assign(1, 0);
		n = 0;
		for (ccPointCloud* pc : clouds)
		{
			n += pc->size();
			offset.push_back(n);
		}
		if (clouds.size() == 1)
		{
			xyz = cloudFloats(ref());
			return true;
		}
		try
		{
			buf.resize(n * 3);
		}
		catch (const std::bad_alloc&)
		{
			return false;
		}
		ccPointCloud* r0 = ref();
		for (size_t k = 0; k < clouds.size(); ++k)
		{
			ccPointCloud* pc = clouds[k];
			const bool same = pc == r0 || ((pc->getGlobalShift() - r0->getGlobalShift()).norm() < 1e-9 && pc->getGlobalScale() == r0->getGlobalScale());
			float* out = buf.data() + 3 * offset[k];
			for (unsigned i = 0; i < pc->size(); ++i)
			{
				const CCVector3* P = pc->getPoint(i);
				if (same)
				{
					out[3 * i] = P->x;
					out[3 * i + 1] = P->y;
					out[3 * i + 2] = P->z;
				}
				else
				{
					CCVector3d L = r0->toLocal3d(pc->toGlobal3d(*P));
					out[3 * i] = float(L.x);
					out[3 * i + 1] = float(L.y);
					out[3 * i + 2] = float(L.z);
				}
			}
		}
		xyz = buf.data();
		return true;
	}
};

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

// off: start of this cloud in the result arrays (clouds processed together)
void applyScalarFields(ccPointCloud* pc, const treeseg::Result& result, bool addHag, int idOffset, size_t off = 0)
{
	const size_t n = pc->size();
	if (addHag)
		setSF(pc, "HeightAboveGround", n, [&](size_t i) { return static_cast<ScalarType>(result.hag[off + i]); });
	setSF(pc, "TreeClass", n, [&](size_t i) { return static_cast<ScalarType>(result.cls[off + i]); });
	int idIdx = setSF(pc, "TreeID", n, [&](size_t i) {
		return static_cast<ScalarType>(result.treeId[off + i] > 0 ? result.treeId[off + i] + idOffset : 0);
	});
	if (idIdx >= 0)
	{
		pc->setCurrentDisplayedScalarField(idIdx);
		pc->showSF(true);
	}
}

// ASPRS LAS classification (scalar field 'Classification', exported to LAS/LAZ as the class of the
// point). Classes the cloud already has from 6 up (buildings, water, ...) are kept.
// ids / cls / hag: values of this cloud's points (hag may be null: from the field or computed)
//! terrain of the SLAM ground plugin (qSlamGround) in this cloud: Classification = 2 is the
//! common terrain of all SLAM plugins (TreeSeg keeps it and never makes new class 2 points)
bool hasSlamGround(const ccPointCloud* pc)
{
	return pc && pc->getMetaData("Ground.Source").toString() == "qSlamGround" && pc->getScalarFieldIndexByName("Classification") >= 0;
}

//! per joint point: 1 = noise (Classification 7 / 18); empty when there is none
std::vector<uint8_t> noiseMask(const std::vector<ccPointCloud*>& clouds, const std::vector<size_t>& offset, size_t n)
{
	std::vector<uint8_t> mask;
	size_t count = 0;
	for (size_t k = 0; k < clouds.size(); ++k)
	{
		CCCoreLib::ScalarField* sf = getSF(clouds[k], "Classification");
		if (!sf)
			continue;
		for (size_t i = 0, m = clouds[k]->size(); i < m && offset[k] + i < n; ++i)
		{
			const long c = std::lround(sf->getValue(unsigned(i)));
			if (c == 7 || c == 18)
			{
				if (mask.empty())
					mask.assign(n, 0);
				mask[offset[k] + i] = 1;
				++count;
			}
		}
	}
	if (count)
		ccLog::Print(QString("[TreeSeg] %1 bodov šumu (trieda 7 / 18) sa vynechá zo segmentácie").arg(count));
	return mask;
}

//! the result made compatible with the other SLAM plugins:
//!  - noise (Classification 7 / 18, e.g. reflections removed by the Ghost filter) never belongs to a tree
//!  - with terrain from the SLAM ground plugin: TreeClass "terrain" = exactly its class 2 points
void applyGroundContract(ccMainAppInterface* app, const std::vector<ccPointCloud*>& clouds, const std::vector<size_t>& offset,
                         treeseg::Result& r)
{
	size_t noise = 0, fixed = 0;
	for (size_t k = 0; k < clouds.size(); ++k)
	{
		CCCoreLib::ScalarField* sf = getSF(clouds[k], "Classification");
		if (!sf)
			continue;
		const bool slamGround = hasSlamGround(clouds[k]);
		const size_t off = offset[k], m = clouds[k]->size();
		for (size_t i = 0; i < m && off + i < r.treeId.size(); ++i)
		{
			const long c = std::lround(sf->getValue(unsigned(i)));
			int32_t& id = r.treeId[off + i];
			uint8_t* cls = r.cls.size() == r.treeId.size() ? &r.cls[off + i] : nullptr;
			if (c == 7 || c == 18)
			{
				if (id > 0 || (cls && *cls))
					++noise;
				id = 0;
				if (cls)
					*cls = treeseg::CLS_UNCLASSIFIED;
				continue;
			}
			if (!slamGround || !cls)
				continue;
			if (c == 2 && id == 0 && *cls != treeseg::CLS_GROUND)
				*cls = treeseg::CLS_GROUND, ++fixed;
			else if (c != 2 && *cls == treeseg::CLS_GROUND)
				*cls = treeseg::CLS_UNCLASSIFIED, ++fixed;
		}
	}
	if (app && (noise || fixed))
		app->dispToConsole(QString("[TreeSeg] Zjednotenie s ostatnými pluginmi: %1 bodov šumu (trieda 7 / 18) vyradených zo stromov, "
		                           "%2 bodov terénu zosúladených s klasifikáciou SLAM terén")
		                       .arg(noise)
		                       .arg(fixed));
}

void writeLasClassification(ccMainAppInterface* app, ccPointCloud* pc, const int32_t* ids, const uint8_t* cls, bool hasCls,
                            const float* hagIn = nullptr)
{
	const size_t n = pc->size();
	if (!ids || n == 0)
		return;
	std::vector<float> hagLocal;
	const float* hag = hagIn;
	if (!hag)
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
			hagLocal = treeseg::heightAboveGround(cloudFloats(pc), n, hasCls ? cls : nullptr, ap);
		}
		hag = hagLocal.data();
	}
	// in place when the field exists (no copy of the classes of a large cloud)
	CCCoreLib::ScalarField* so = getSF(pc, "Classification");
	size_t count[6] = {0, 0, 0, 0, 0, 0}, kept = 0;
	// terrain of the SLAM ground plugin: its class 2 stays, TreeSeg makes no new class 2
	const bool slamGround = hasSlamGround(pc) && so;
	auto value = [&](size_t i, ScalarType old, bool hasOld) {
		if (hasOld && std::isfinite(old) && (old >= 6 || (slamGround && std::lround(old) == 2)))
		{
			++kept;
			return old;
		}
		uint8_t c = treeseg::lasClass(hasCls ? cls[i] : uint8_t(ids[i] > 0 ? treeseg::CLS_CROWN : 0), ids[i], hag[i]);
		if (slamGround && c == 2)
			c = 1;
		count[c]++;
		return ScalarType(c);
	};
	if (so && so->size() == n)
	{
		for (size_t i = 0; i < n; ++i)
			so->setValue(unsigned(i), value(i, so->getValue(unsigned(i)), true));
		so->computeMinAndMax();
	}
	else
		setSF(pc, "Classification", n, [&](size_t i) { return value(i, 0, false); });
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

// labels of all clouds of a joint point set (false if a cloud has no TreeID)
bool readLabels(const Joint& J, std::vector<int32_t>& ids, std::vector<uint8_t>& cls, bool& hasCls)
{
	ids.clear();
	cls.clear();
	hasCls = true;
	for (ccPointCloud* pc : J.clouds)
	{
		std::vector<int32_t> i1;
		std::vector<uint8_t> c1;
		bool h1 = false;
		if (!readLabels(pc, i1, c1, h1))
			return false;
		hasCls &= h1;
		ids.insert(ids.end(), i1.begin(), i1.end());
		cls.insert(cls.end(), c1.begin(), c1.end());
	}
	return true;
}

// analysis (incl. quality control -> scalar field TreeQC) + CSV + DXF + PDF for one point set
bool exportTrees(ccMainAppInterface* app, const Joint& J, const std::vector<int32_t>& ids, const std::vector<uint8_t>& cls, bool hasCls,
                 const treeseg::AnalysisParams& ap, const QString& csv, const QString& dxf, const treeseg::DxfOptions& dopt, QWidget* parent,
                 const QString& pdf = QString(), const treeseg::ExternalGround* ground = nullptr)
{
	ccPointCloud* pc = J.ref();
	treeseg::Analysis an;
	QString error;
	auto job = [&](const treeseg::ProgressFn& pf) {
		an = treeseg::analyzeTrees(J.xyz, J.n, ids.data(), hasCls ? cls.data() : nullptr, ap, pf, ground);
	};
	bool ok;
	if (parent)
		ok = runWithProgress(parent, QString("Analýza stromov '%1'").arg(J.name()), job, error);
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
		for (size_t k = 0; k < J.clouds.size(); ++k)
		{
			ccPointCloud* ck = J.clouds[k];
			const size_t off = J.offset[k];
			setSF(ck, "TreeQC", ck->size(), [&](size_t i) {
				auto it = qc.find(ids[off + i]);
				return ScalarType(it != qc.end() ? it->second : 0);
			});
			int idIdx = ck->getScalarFieldIndexByName("TreeID");
			if (idIdx >= 0)
				ck->setCurrentDisplayedScalarField(idIdx);
		}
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
			app->dispToConsole(w ? QString("[TreeSeg] Tabuľka stromov: " + csv) : QString("[TreeSeg] Nedá sa zapísať " + csv),
			                   w ? ccMainAppInterface::STD_CONSOLE_MESSAGE : ccMainAppInterface::ERR_CONSOLE_MESSAGE);
	}
	if (!dxf.isEmpty())
	{
		std::string err;
		bool w = treeseg::writeDXF(dxf.toLocal8Bit().toStdString(), an, dopt, globalTransform(pc), err);
		allOk &= w;
		if (app)
			app->dispToConsole(w ? QString("[TreeSeg] DXF: " + dxf) : QString("[TreeSeg] DXF chyba: " + QString::fromStdString(err)),
			                   w ? ccMainAppInterface::STD_CONSOLE_MESSAGE : ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		if (w && app)
			slamkit::dgnui::afterDxfExport(parent, app, dxf);
	}
	if (!pdf.isEmpty())
	{
		QString err;
		bool w = writePdfReport(pdf, an, globalTransform(pc), J.name(), err);
		allOk &= w;
		if (app)
			app->dispToConsole(w ? QString("[TreeSeg] PDF report: " + pdf) : QString("[TreeSeg] PDF chyba: " + err),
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
// -TREESEG [-VOXEL v] [-MIN_TREE_HEIGHT h] [-UNDERSTORY_HEIGHT h] [-NO_WALLS] [-FIRST_ID n] [-CSV file] [-DXF file] [-PDF file]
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
		bool joint = false;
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
			else if (ccCommandLineInterface::IsCommand(arg, "NO_WALLS"))
			{
				// keep flat vertical surfaces (walls, fences) in the segmentation
				cmd.arguments().pop_front();
				p.wallFilter = false;
				p.structureFilter = false;
				p.hedgeFilter = false;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "JOINT"))
			{
				cmd.arguments().pop_front();
				joint = true;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "AERIAL"))
			{
				// drone / airborne data: trees from their tops (must come before -VOXEL etc. to keep them)
				cmd.arguments().pop_front();
				p.aerial = true;
				p.voxelSize = 0.15;
				p.graphRadius = 0.6;
				p.understoryDist = 3.0;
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
		// point sets: every cloud alone, or all clouds together (-JOINT: tiles of one area)
		std::vector<std::vector<CLCloudDesc*>> sets;
		for (CLCloudDesc& desc : cmd.clouds())
			if (desc.pc && desc.pc->size())
			{
				if (joint && !sets.empty())
					sets.front().push_back(&desc);
				else
					sets.push_back({&desc});
			}
		for (auto& set : sets)
		{
			std::vector<ccPointCloud*> pcs;
			for (CLCloudDesc* d : set)
				pcs.push_back(d->pc);
			Joint J(pcs);
			if (!J.build())
				return cmd.error("Not enough memory");
			const QString base = set.size() > 1 ? QString(set.front()->basename + "_JOINT") : set.front()->basename;
			std::vector<float> inten;
			if (p.aerial)
			{
				bool all = true;
				for (ccPointCloud* pc : J.clouds)
					all &= getSF(pc, "Intensity") != nullptr;
				if (all)
				{
					inten.resize(J.n);
					for (size_t k = 0; k < J.clouds.size(); ++k)
					{
						CCCoreLib::ScalarField* sf = getSF(J.clouds[k], "Intensity");
						for (unsigned i = 0; i < J.clouds[k]->size(); ++i)
							inten[J.offset[k] + i] = sf->getValue(i);
					}
				}
			}
			const std::vector<uint8_t> noise = noiseMask(J.clouds, J.offset, J.n);
			if (!noise.empty())
				p.skip = noise.data();
			treeseg::Result r = treeseg::segmentTiled(J.xyz, J.n, p, size_t(tileMillions * 1e6), tileOverlap, nullptr, nullptr,
			                                          inten.empty() ? nullptr : inten.data());
			for (const QString& line : QString::fromStdString(r.log).split('\n', Qt::SkipEmptyParts))
				cmd.print("[TreeSeg] " + line);
			if (r.cancelled || r.treeId.size() != J.n)
				return cmd.error("Segmentation failed");
			applyGroundContract(nullptr, J.clouds, J.offset, r);
			for (size_t k = 0; k < J.clouds.size(); ++k)
			{
				const size_t off = J.offset[k];
				applyScalarFields(J.clouds[k], r, true, firstId - 1, off);
				writeLasClassification(nullptr, J.clouds[k], r.treeId.data() + off, r.cls.data() + off, true, r.hag.data() + off);
			}
			r = treeseg::Result();
			{
				std::vector<int32_t> ids;
				std::vector<uint8_t> cls;
				bool hasCls = false;
				readLabels(J, ids, cls, hasCls);
				treeseg::AnalysisParams ap;
				treeseg::DxfOptions dopt;
				if (dxf.isEmpty())
				{
					ap.computeSkeleton = false;
					ap.crownLayerStep = 0;
				}
				const QString c1 = perCloudPath(csv, base, sets.size(), "csv"), d1 = perCloudPath(dxf, base, sets.size(), "dxf"),
				              p1 = perCloudPath(pdf, base, sets.size(), "pdf");
				if (!exportTrees(nullptr, J, ids, cls, hasCls, ap, c1, d1, dopt, nullptr, p1))
					return cmd.error("Export failed");
				if (!csv.isEmpty())
					cmd.print("[TreeSeg] CSV: " + c1);
				if (!dxf.isEmpty())
					cmd.print("[TreeSeg] DXF: " + d1);
				if (!pdf.isEmpty())
					cmd.print("[TreeSeg] PDF: " + p1);
			}
			for (CLCloudDesc* d : set)
				d->basename += "_TREESEG";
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
bool collectGround(ccMainAppInterface* m_app, const Joint& J, ccPointCloud* gc, const QString& field, int groundClass, bool align,
                   std::vector<double>& groundXyz, treeseg::ExternalGround& eg)
{
	ccPointCloud* pc = J.ref();
	groundXyz.clear();
	eg = treeseg::ExternalGround();
	if (!gc)
		return true;
	// terrain classified in the cloud itself (SLAM ground plugin, drone data): no vertical offset
	if (std::find(J.clouds.begin(), J.clouds.end(), gc) != J.clouds.end())
		align = false;
	int sfIdx = gc->getScalarFieldIndexByName(field.toStdString());
	if (sfIdx < 0)
	{
		m_app->dispToConsole(QString("[TreeSeg] Mračno '%1' nemá scalar field '%2'").arg(gc->getName(), field), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return false;
	}
	CCCoreLib::ScalarField* gsf = rawPtr(gc->getScalarField(sfIdx));
	ccBBox bb;
	for (size_t i = 0; i < J.n; ++i)
		bb.add(CCVector3(J.xyz[3 * i], J.xyz[3 * i + 1], J.xyz[3 * i + 2]));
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

bool segmentJoint(ccMainAppInterface* m_app, const Joint& J, const TreeSegDialog& dlg, treeseg::Result& result)
{
	const size_t n = J.n;
	treeseg::Params params = dlg.params();
	// noise (Classification 7 / 18, e.g. reflections from the Ghost filter) is left out of the segmentation
	const std::vector<uint8_t> noise = noiseMask(J.clouds, J.offset, n);
	if (!noise.empty())
		params.skip = noise.data();
	// external ground (classified airborne lidar) in the local coordinates of this cloud
	std::vector<double> groundXyz;
	treeseg::ExternalGround eg;
	if (!collectGround(m_app, J, dlg.groundCloud(), dlg.groundField(), dlg.groundClass(), dlg.alignGroundHeight(), groundXyz, eg))
		return false;
	if (J.clouds.size() > 1)
		m_app->dispToConsole(QString("[TreeSeg] %1 mračien sa spracuje spolu (%2 bodov)").arg(J.clouds.size()).arg(n));
	// intensity of all clouds (aerial data: bright returns = trunks)
	std::vector<float> intensity;
	if (dlg.useIntensity() && dlg.params().aerial)
	{
		bool all = true;
		for (ccPointCloud* pc : J.clouds)
			all &= getSF(pc, "Intensity") != nullptr;
		if (all)
		{
			try
			{
				intensity.resize(n);
				for (size_t k = 0; k < J.clouds.size(); ++k)
				{
					CCCoreLib::ScalarField* sf = getSF(J.clouds[k], "Intensity");
					for (unsigned i = 0; i < J.clouds[k]->size(); ++i)
					{
						ScalarType v = sf->getValue(i);
						intensity[J.offset[k] + i] = std::isfinite(v) ? float(v) : 0.f;
					}
				}
				m_app->dispToConsole("[TreeSeg] Kmene sa hľadajú aj podľa intenzity");
			}
			catch (const std::bad_alloc&)
			{
				intensity.clear();
			}
		}
		else
			m_app->dispToConsole("[TreeSeg] Mračno nemá pole 'Intensity' – kmene sa hľadajú len podľa tvaru", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
	}
	QElapsedTimer timer;
	timer.start();
	QString error;
	bool ok = runWithProgress(m_app->getMainWindow(), QString("Segmentácia '%1' (%2 bodov)").arg(J.name()).arg(n),
	                          [&](const treeseg::ProgressFn& pf) {
		                          result = treeseg::segmentTiled(J.xyz, n, params, dlg.tilePoints(), dlg.tileOverlap(), pf, eg.n ? &eg : nullptr,
		                                                         intensity.empty() ? nullptr : intensity.data());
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

using slamkit::selectedClouds;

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
	// (the selected clouds themselves too: drone data often has its ground class already)
	std::vector<ccPointCloud*> groundCandidates = groundCandidatesFor(m_app, {});
	TreeSegDialog dlg(m_app->getMainWindow(), groundCandidates);
	dlg.setCloudCount(int(clouds.size()));
	dlg.setupProfile(clouds.front());
	if (clouds.size() == 1 && hasSlamGround(clouds.front()))
		dlg.preferClassifiedGround(clouds.front());
	if (!dlg.exec())
		return;
	dlg.saveSettings();
	const int idOffset = dlg.firstNumber() - 1;

	// clouds processed together (tiles of one area) or one by one
	std::vector<std::vector<ccPointCloud*>> groups;
	{
		std::vector<ccPointCloud*> nonEmpty;
		for (ccPointCloud* pc : clouds)
			if (pc->size())
				nonEmpty.push_back(pc);
		if (dlg.processTogether() && nonEmpty.size() > 1)
			groups.push_back(nonEmpty);
		else
			for (ccPointCloud* pc : nonEmpty)
				groups.push_back({pc});
	}

	for (const auto& grp : groups)
	{
		Joint J(grp);
		if (!J.build())
		{
			m_app->dispToConsole("[TreeSeg] Nedostatok pamäte na spojenie mračien – spracuj ich jednotlivo alebo ich najprv zrieď",
			                     ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		const size_t n = J.n;
		diagLog(QString("Point set '%1': %2 points").arg(J.name()).arg(n));
		treeseg::Result result;
		if (!segmentJoint(m_app, J, dlg, result))
			return;
		applyGroundContract(m_app, J.clouds, J.offset, result);
		for (size_t k = 0; k < J.clouds.size(); ++k)
		{
			const size_t off = J.offset[k];
			applyScalarFields(J.clouds[k], result, dlg.addHeightField(), idOffset, off);
			if (dlg.lasClassification())
				writeLasClassification(m_app, J.clouds[k], result.treeId.data() + off, result.cls.data() + off, true, result.hag.data() + off);
		}
		if (ccHObject* borders = tileBorders(J.ref(), result))
		{
			borders->setName(J.name() + " - hranice dlaždíc");
			slamkit::addToDBShown(m_app, borders, nullptr, nullptr, false, true, false, true);
			m_app->dispToConsole("[TreeSeg] Hranice dlaždíc (vedú cez najnižšie miesta medzi korunami) sú pridané ako polylínie");
		}
		m_app->dispToConsole("[TreeSeg] Scalar fieldy: TreeID (0 = bez stromu), TreeClass (1 terén, 2 podrast, 3 kmeň, 4 koruna/konáre, 0 nezaradené)");

		// separate clouds (a tree on the border of two clouds is put together)
		if (dlg.splitTrees() || dlg.exportUnderstory())
		{
			auto* group = new ccHObject(J.name() + " - TreeSeg");
			if (dlg.splitTrees() && !result.trees.empty())
			{
				std::vector<ccPointCloud*> treeClouds(result.trees.size() + 1, nullptr);
				for (size_t k = 0; k < J.clouds.size(); ++k)
				{
					ccPointCloud* pc = J.clouds[k];
					const size_t off = J.offset[k];
					std::vector<CCCoreLib::ReferenceCloud*> refs(result.trees.size() + 1, nullptr);
					for (unsigned i = 0; i < pc->size(); ++i)
					{
						const int32_t t = result.treeId[off + i];
						if (t > 0)
						{
							if (!refs[t])
								refs[t] = new CCCoreLib::ReferenceCloud(pc);
							refs[t]->addPointIndex(i);
						}
					}
					for (size_t t = 1; t <= result.trees.size(); ++t)
					{
						if (!refs[t])
							continue;
						ccPointCloud* part = pc->partialClone(refs[t]);
						delete refs[t];
						if (!part)
							continue;
						if (!treeClouds[t])
							treeClouds[t] = part;
						else
						{
							*treeClouds[t] += part;
							delete part;
						}
					}
				}
				for (size_t t = 1; t <= result.trees.size(); ++t)
				{
					ccPointCloud* tc = treeClouds[t];
					if (!tc)
						continue;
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
			if (dlg.exportUnderstory())
			{
				const char* names[3] = {"Nezaradené", "Terén", "Podrast"};
				for (size_t k = 0; k < J.clouds.size(); ++k)
				{
					ccPointCloud* pc = J.clouds[k];
					const size_t off = J.offset[k];
					for (uint8_t c = 0; c <= 2; ++c)
					{
						CCCoreLib::ReferenceCloud ref(pc);
						for (unsigned i = 0; i < pc->size(); ++i)
							if (result.treeId[off + i] == 0 && result.cls[off + i] == c)
								ref.addPointIndex(i);
						if (ref.size() == 0)
							continue;
						ccPointCloud* oc = pc->partialClone(&ref);
						if (oc)
						{
							oc->setName(J.clouds.size() > 1 ? QString("%1 – %2").arg(names[c], pc->getName()) : QString(names[c]));
							oc->showSF(false);
							group->addChild(oc);
						}
					}
				}
			}
			if (group->getChildrenNumber())
			{
				for (ccPointCloud* pc : J.clouds)
					pc->setEnabled(false);
				slamkit::addToDBShown(m_app, group, nullptr, nullptr, true, true, true, true);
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
			readLabels(J, ids, cls, hasCls);
			treeseg::AnalysisParams ap;
			dlg.dxf()->applyTo(ap);
			if (dxf.isEmpty())
			{
				ap.computeSkeleton = false; // not needed: faster
				ap.crownLayerStep = 0;
			}
			std::vector<double> gbuf;
			treeseg::ExternalGround geg;
			if (dlg.groundCloud() && !collectGround(m_app, J, dlg.groundCloud(), dlg.groundField(), dlg.groundClass(), dlg.alignGroundHeight(), gbuf, geg))
				geg = treeseg::ExternalGround();
			exportTrees(m_app, J, ids, cls, hasCls, ap, perCloudPath(csv, J.name(), groups.size(), "csv"), perCloudPath(dxf, J.name(), groups.size(), "dxf"),
			            dlg.dxf()->options(), m_app->getMainWindow(), perCloudPath(pdf, J.name(), groups.size(), "pdf"), geg.n ? &geg : nullptr);
			const QString cloudPath = dlg.classifiedCloudPath();
			if (!cloudPath.isEmpty())
				for (ccPointCloud* pc : J.clouds)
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
		diagLog("Point set done");
		for (ccPointCloud* pc : J.clouds)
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
	dlg.setCloudCount(int(clouds.size()));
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
	std::vector<std::vector<ccPointCloud*>> groups;
	{
		std::vector<ccPointCloud*> labelled;
		for (ccPointCloud* pc : clouds)
		{
			if (pc->size() && getSF(pc, "TreeID"))
				labelled.push_back(pc);
			else
				m_app->dispToConsole(QString("[TreeSeg] Mračno '%1' nemá scalar field TreeID").arg(pc->getName()), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		}
		if (dlg.processTogether() && labelled.size() > 1)
			groups.push_back(labelled);
		else
			for (ccPointCloud* pc : labelled)
				groups.push_back({pc});
	}
	for (const auto& grp : groups)
	{
		Joint J(grp);
		if (!J.build())
		{
			m_app->dispToConsole("[TreeSeg] Nedostatok pamäte na spojenie mračien", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		std::vector<int32_t> ids;
		std::vector<uint8_t> cls;
		bool hasCls = false;
		if (!readLabels(J, ids, cls, hasCls))
			continue;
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
			for (size_t k = 0; k < J.clouds.size(); ++k)
				writeLasClassification(m_app, J.clouds[k], ids.data() + J.offset[k], cls.data() + J.offset[k], hasCls);
		if (!dxf.isEmpty() || !csv.isEmpty() || !pdf.isEmpty())
		{
			std::vector<double> gbuf;
			treeseg::ExternalGround geg;
			if (dlg.groundCloud() && !collectGround(m_app, J, dlg.groundCloud(), dlg.groundField(), dlg.groundClass(), dlg.alignGroundHeight(), gbuf, geg))
				geg = treeseg::ExternalGround();
			exportTrees(m_app, J, ids, cls, hasCls, ap, perCloudPath(csv, J.name(), groups.size(), "csv"), perCloudPath(dxf, J.name(), groups.size(), "dxf"),
			            dlg.dxf()->options(), m_app->getMainWindow(), perCloudPath(pdf, J.name(), groups.size(), "pdf"), geg.n ? &geg : nullptr);
		}
		for (ccPointCloud* pc : J.clouds)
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
	bool stopAll = false;

	// segmentation + outputs of one point set (one cloud or clouds processed together);
	// names: output name of every cloud, exportName: name of the CSV / DXF / PDF
	auto processSet = [&](const std::vector<ccPointCloud*>& set, const QStringList& names, const QString& exportName) {
		Joint J(set);
		if (!J.build())
		{
			m_app->dispToConsole("[TreeSeg] Nedostatok pamäte na spojenie mračien", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return false;
		}
		treeseg::Result result;
		if (!segmentJoint(m_app, J, dlg, result))
		{
			if (QMessageBox::question(mw, "TreeSeg", "Segmentácia bola prerušená. Zastaviť celé dávkové spracovanie?") == QMessageBox::Yes)
				stopAll = true;
			return false;
		}
		applyGroundContract(m_app, J.clouds, J.offset, result);
		for (size_t k = 0; k < J.clouds.size(); ++k)
		{
			const size_t off = J.offset[k];
			applyScalarFields(J.clouds[k], result, dlg.addHeightField(), dlg.firstNumber() - 1, off);
			if (dlg.lasClassification())
				writeLasClassification(m_app, J.clouds[k], result.treeId.data() + off, result.cls.data() + off, true, result.hag.data() + off);
		}
		result = treeseg::Result(); // free memory before the analysis

		bool ok = true;
		std::vector<int32_t> ids;
		std::vector<uint8_t> cls;
		bool hasCls = false;
		readLabels(J, ids, cls, hasCls);
		treeseg::AnalysisParams ap;
		dlg.dxf()->applyTo(ap);
		if (!bdlg.dxf())
		{
			ap.computeSkeleton = false;
			ap.crownLayerStep = 0;
		}
		std::vector<double> gbuf;
		treeseg::ExternalGround geg;
		if (dlg.groundCloud() && !collectGround(m_app, J, dlg.groundCloud(), dlg.groundField(), dlg.groundClass(), dlg.alignGroundHeight(), gbuf, geg))
			geg = treeseg::ExternalGround();
		if (bdlg.csv() || bdlg.dxf() || bdlg.pdf())
			ok &= exportTrees(m_app, J, ids, cls, hasCls, ap, bdlg.csv() ? outDir.filePath(exportName + ".csv") : QString(),
			                  bdlg.dxf() ? outDir.filePath(exportName + ".dxf") : QString(), dlg.dxf()->options(), mw,
			                  bdlg.pdf() ? outDir.filePath(exportName + ".pdf") : QString(), geg.n ? &geg : nullptr);
		if (bdlg.saveCloud())
			for (size_t k = 0; k < J.clouds.size(); ++k)
				ok &= saveCloudFile(m_app, J.clouds[k], outDir.filePath(names[int(k)] + "_treeseg." + bdlg.cloudFormat()));
		return ok;
	};
	auto loadFile = [&](const QString& file, std::vector<ccPointCloud*>& out, QStringList& names) -> ccHObject* {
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
			return nullptr;
		}
		ccHObject::Container clouds;
		if (loaded->isA(CC_TYPES::POINT_CLOUD))
			clouds.push_back(loaded);
		else
			loaded->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, true);
		const QString base = QFileInfo(file).completeBaseName();
		for (size_t c = 0; c < clouds.size(); ++c)
		{
			ccPointCloud* pc = ccHObjectCaster::ToPointCloud(clouds[c]);
			if (!pc || pc->size() == 0)
				continue;
			out.push_back(pc);
			names << (clouds.size() > 1 ? QString("%1_%2").arg(base).arg(c + 1) : base);
		}
		return loaded;
	};

	if (bdlg.together() && files.size() > 1)
	{
		// all files are tiles of one area: one point set
		std::vector<ccHObject*> loadedAll;
		std::vector<ccPointCloud*> set;
		QStringList names;
		for (int f = 0; f < files.size(); ++f)
		{
			m_app->dispToConsole(QString("[TreeSeg] Načítanie %1/%2: %3").arg(f + 1).arg(files.size()).arg(files[f]));
			if (ccHObject* l = loadFile(files[f], set, names))
				loadedAll.push_back(l);
			QApplication::processEvents();
		}
		if (!set.empty())
		{
			m_app->dispToConsole(QString("[TreeSeg] === %1 súborov sa spracuje spolu").arg(loadedAll.size()));
			if (processSet(set, names, QFileInfo(files.front()).completeBaseName() + "_spolu"))
				okCount = int(loadedAll.size());
		}
		for (ccHObject* l : loadedAll)
			delete l;
	}
	else
		for (int f = 0; f < files.size() && !stopAll; ++f)
		{
			const QString& file = files[f];
			m_app->dispToConsole(QString("[TreeSeg] === Dávka %1/%2: %3").arg(f + 1).arg(files.size()).arg(file));
			std::vector<ccPointCloud*> set;
			QStringList names;
			ccHObject* loaded = loadFile(file, set, names);
			if (!loaded)
				continue;
			bool fileOk = !set.empty();
			for (size_t c = 0; c < set.size() && !stopAll; ++c)
				fileOk &= processSet({set[c]}, QStringList{names[int(c)]}, names[int(c)]);
			delete loaded;
			okCount += fileOk;
			QApplication::processEvents();
		}
	if (stopAll)
		m_app->dispToConsole("[TreeSeg] Dávkové spracovanie zastavené", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
	m_app->dispToConsole(QString("[TreeSeg] Dávkové spracovanie hotové: %1 z %2 súborov bez chýb, %3 min")
	                         .arg(okCount)
	                         .arg(files.size())
	                         .arg(total.elapsed() / 60000.0, 0, 'f', 1));
}
