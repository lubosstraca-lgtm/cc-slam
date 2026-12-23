#include "qSlamGround.h"
#include "BuildInfo.h"
#include "CCCompat.h"
#include "CloudUtil.h"
#include "DtmExport.h"
#include "GroundCore.h"
#include "GroundWindow.h"
#include "RunProgress.h"
#include "SlamUi.h"
#include "TerrainLayers.h"
#include "TreeSegCore.h"

// CloudCompare
#include <FileIOFilter.h>
#include <ccCommandLineInterface.h>
#include <ccHObjectCaster.h>
#include <ccMesh.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QDateTime>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QMainWindow>
#include <QRegularExpression>

// std
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <type_traits>
#include <vector>

static_assert(std::is_same<PointCoordinateType, float>::value, "qSlamGround expects float point coordinates");
static_assert(sizeof(CCVector3) == 3 * sizeof(float), "qSlamGround expects packed CCVector3");

namespace
{

const char* kClassField = "Classification";
const char* kHagField = "HeightAboveGround";

QString tag()
{
	return QStringLiteral("[SLAM terén] ");
}

//! console / command line output: level 0 info, 1 warning, 2 error, OUTPUT_MADE: a file or mesh
constexpr int OUTPUT_MADE = -1;
using Log = std::function<void(const QString&, int)>;

//! runs the job behind a progress dialog (parent == nullptr: directly, for the command line)
bool runJob(QWidget* parent, const QString& title, const std::function<void(const groundcore::Progress&)>& job, QString& error)
{
	if (parent)
		return slamkit::runWithProgress(
		    parent, title, [&job](const slamkit::Progress& progress) { job(progress); }, error, "SLAM terén");
	try
	{
		job({});
	}
	catch (const std::bad_alloc&)
	{
		error = "Nedostatok pamäte";
		return false;
	}
	catch (const std::exception& e)
	{
		error = QString("Chyba: ") + e.what();
		return false;
	}
	return true;
}

//! scanner positions in the local frame of a cloud
struct Positions
{
	std::vector<std::array<double, 3>> p;
	std::vector<double> t; //!< GPS time (ascending) or empty
};

//! withTime: with the GPS time of every position when the trajectory has it, otherwise (and without a time
//! field) a position every 0.2 m
Positions loadPositions(ccPointCloud* traj, const ccPointCloud* frame, bool withTime)
{
	Positions P;
	slamkit::Trajectory T;
	if (withTime && slamkit::loadTrajectory(traj, QString(), frame, T))
	{
		P.t = std::move(T.t);
		P.p.resize(P.t.size());
		for (size_t i = 0; i < P.p.size(); ++i)
			P.p[i] = {T.x[i], T.y[i], T.z[i]};
		return P;
	}
	CCVector3d last(1e300, 1e300, 1e300);
	for (unsigned i = 0; i < traj->size(); ++i)
	{
		const CCVector3d G = traj->toGlobal3d<PointCoordinateType>(*traj->getPoint(i));
		if ((G - last).norm() < 0.2)
			continue;
		last = G;
		const CCVector3d L = frame->toLocal3d<double>(G);
		P.p.push_back({L.x, L.y, L.z});
	}
	return P;
}

//! the terrain of TreeSeg (shared code) in the form of the other methods
groundcore::Result treeSegGround(const float* xyz, size_t n, const groundcore::Params& p, const groundcore::External* ext,
                                 const groundcore::Progress& progress)
{
	treeseg::Params tp;
	tp.dtmCell = p.cell;
	tp.dtmWindow = p.window;
	tp.dtmMaxStep = p.maxStep;
	tp.groundTolerance = p.tolerance;
	tp.skip = p.exclude;
	std::vector<double> xyzD;
	treeseg::ExternalGround te;
	if (ext && ext->n)
	{
		xyzD.assign(ext->xyz, ext->xyz + 3 * ext->n);
		te.xyz = xyzD.data();
		te.n = ext->n;
		te.alignHeight = ext->alignHeight;
	}
	treeseg::GroundOnly g = treeseg::groundOnly(
	    xyz, n, tp, [&progress](int pct, const std::string& msg) { return !progress || progress(msg.c_str(), pct / 100.0); }, te.n ? &te : nullptr);
	groundcore::Result R;
	R.cancelled = g.cancelled;
	R.error = g.error;
	R.log = g.log;
	R.ground = std::move(g.ground);
	R.hag = std::move(g.hag);
	R.groundCount = size_t(std::count_if(R.ground.begin(), R.ground.end(), [](uint8_t v) { return v != 0; }));
	R.ok = !R.cancelled && R.error.empty() && R.ground.size() == n && R.hag.size() == n;
	if (R.ok && !R.groundCount)
	{
		R.ok = false;
		R.error = "no terrain found";
	}
	return R;
}

QString methodName(int method)
{
	return method == METHOD_LAYERS ? QString("Layers") : (method == METHOD_TREESEG ? QString("Forest (TreeSeg)") : QString("SLAM"));
}

//! local -> global (output) coordinates of a cloud: global = local / scale - shift
dtmexport::Transform transformOf(ccPointCloud* pc)
{
	dtmexport::Transform T;
	const double s = pc->getGlobalScale();
	const CCVector3d shift = pc->getGlobalShift();
	T.scale = s != 0 ? 1.0 / s : 1.0;
	T.offset[0] = -shift.x;
	T.offset[1] = -shift.y;
	T.offset[2] = -shift.z;
	return T;
}

//! file name for one of several clouds
QString perCloud(const QString& base, ccPointCloud* pc, size_t count)
{
	if (count <= 1)
		return base;
	QString name = pc->getName();
	name.replace(QRegularExpression("[\\\\/:*?\"<>|\\s]+"), "_");
	return base + "_" + name;
}

//! points left out: their class (field Classification) is one of `classes`
std::vector<uint8_t> exclusionMask(ccPointCloud* pc, const std::set<int>& classes, size_t& count)
{
	count = 0;
	std::vector<uint8_t> m;
	CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, kClassField);
	if (!sf || classes.empty())
		return m;
	m.assign(pc->size(), 0);
	for (unsigned i = 0; i < pc->size(); ++i)
	{
		const ScalarType v = sf->getValue(i);
		if (std::isfinite(v) && classes.count(int(std::lround(v))))
		{
			m[i] = 1;
			++count;
		}
	}
	if (!count)
		m.clear();
	return m;
}

struct ClassStats
{
	size_t ground = 0, newGround = 0, demoted = 0, protectedPts = 0, excluded = 0;
	bool created = false;
};

//! ASPRS classification in the field Classification (exported to LAS / LAZ as the point class):
//! terrain -> 2, a point that had 2 and is no terrain -> 1; classes 6 and up (buildings, noise, water,
//! ...) and excluded points are kept. A missing field is created (other points 1).
ClassStats writeClassification(ccPointCloud* pc, const std::vector<uint8_t>& ground, const std::vector<uint8_t>& excl)
{
	ClassStats st;
	const size_t n = pc->size();
	CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, kClassField);
	if (!sf)
	{
		st.created = true;
		cccompat::setScalarFieldFn(pc, kClassField, n, [&](size_t i) {
			st.ground += ground[i];
			st.newGround += ground[i];
			return ground[i] ? 2.f : 1.f;
		});
		return st;
	}
	for (size_t i = 0; i < n; ++i)
	{
		if (!excl.empty() && excl[i])
		{
			++st.excluded;
			continue;
		}
		const ScalarType v = sf->getValue(unsigned(i));
		const long c = std::isfinite(v) ? std::lround(v) : 1;
		if (c >= 6)
		{
			++st.protectedPts;
			continue;
		}
		if (ground[i])
		{
			++st.ground;
			if (c != 2)
			{
				++st.newGround;
				sf->setValue(unsigned(i), ScalarType(2));
			}
		}
		else if (c == 2)
		{
			++st.demoted;
			sf->setValue(unsigned(i), ScalarType(1));
		}
		else if (!std::isfinite(v))
			sf->setValue(unsigned(i), ScalarType(1));
	}
	sf->computeMinAndMax();
	return st;
}

//! save a cloud without dialogs (format from the extension; LAS / LAZ export the field Classification)
bool saveCloudFile(ccPointCloud* pc, const QString& outFile, QWidget* parent, const Log& log)
{
	FileIOFilter::SaveParameters sp;
	sp.alwaysDisplaySaveDialog = false;
	sp.parentWidget = parent;
	const QString ext = QFileInfo(outFile).suffix().toLower();
	FileIOFilter::Shared filter = FileIOFilter::FindBestFilterForExtension(ext);
	const CC_FILE_ERROR se = filter ? FileIOFilter::SaveToFile(pc, outFile, sp, filter) : CC_FERR_UNKNOWN_FILE;
	if (se == CC_FERR_NO_ERROR)
		log("Mračno uložené: " + outFile, OUTPUT_MADE);
	else
		log("Mračno sa nepodarilo uložiť: " + outFile + (filter ? QString() : QString(" (formát nie je dostupný)")), 2);
	return se == CC_FERR_NO_ERROR;
}

//! terrain model outputs: mesh under the cloud, DXF / LandXML / ASCII grid files
void modelOutputs(ccMainAppInterface* app, ccPointCloud* pc, const groundcore::Raster& D, const DtmOutput& o, const QString& base, const Log& log)
{
	if (!o.mesh && !o.files)
		return;
	const dtmexport::Transform T = transformOf(pc);
	const dtmexport::Grid G = dtmexport::sample(D, T, o.step, o.maxDist);
	if (G.count() < 3)
	{
		log("Model terénu: žiadne body (skontroluj krok mriežky a max. vzdialenosť)", 1);
		return;
	}
	log(QString("Model terénu: mriežka %1 m, %2 bodov").arg(o.step).arg(G.count()), 0);
	const dtmexport::Tin tin = dtmexport::triangulate(G);
	if (o.files && !base.isEmpty())
	{
		std::string err;
		if (o.dxf)
		{
			std::vector<dtmexport::Contour> C;
			if (o.contour > 0)
				C = dtmexport::contours(G, o.contour, o.majorEvery, 0.02);
			dtmexport::DxfOptions d;
			d.contours = o.contour > 0;
			d.spotHeights = o.spots;
			d.spotSpacing = o.spotSpacing;
			d.tin = o.tin;
			const QString f = base + ".dxf";
			if (dtmexport::writeDxf(f.toStdString(), G, C, d, err))
				log(QString("DXF: %1 (%2 vrstevníc)").arg(f).arg(C.size()), OUTPUT_MADE);
			else
				log("DXF sa nepodarilo uložiť: " + QString::fromStdString(err), 2);
		}
		if (o.xml)
		{
			const QString f = base + ".xml";
			if (dtmexport::writeLandXml(f.toStdString(), tin, ("DTM " + pc->getName()).toStdString(), err))
				log(QString("LandXML: %1 (%2 trojuholníkov)").arg(f).arg(tin.f.size()), OUTPUT_MADE);
			else
				log("LandXML sa nepodarilo uložiť: " + QString::fromStdString(err), 2);
		}
		if (o.asc)
		{
			const QString f = base + ".asc";
			if (dtmexport::writeAsciiGrid(f.toStdString(), G, err))
				log("ASCII grid: " + f, OUTPUT_MADE);
			else
				log("ASCII grid sa nepodarilo uložiť: " + QString::fromStdString(err), 2);
		}
	}
	if (o.mesh && !tin.f.empty())
	{
		auto* vert = new ccPointCloud("vertices");
		auto* mesh = new ccMesh(vert);
		if (!vert->reserve(unsigned(tin.v.size())) || !mesh->reserve(tin.f.size()))
		{
			delete mesh;
			delete vert;
			log("Mesh terénu: nedostatok pamäte", 2);
			return;
		}
		for (const auto& v : tin.v)
			vert->addPoint(CCVector3(PointCoordinateType(T.toLocal(v[0], 0)), PointCoordinateType(T.toLocal(v[1], 1)),
			                         PointCoordinateType(T.toLocal(v[2], 2))));
		for (const auto& f : tin.f)
			mesh->addTriangle(f[0], f[1], f[2]);
		vert->copyGlobalShiftAndScale(*pc);
		const int hIdx = cccompat::setScalarFieldFn(vert, "Height", tin.v.size(), [&tin](size_t i) { return float(tin.v[i][2]); });
		if (hIdx >= 0)
			vert->setCurrentDisplayedScalarField(hIdx);
		vert->setEnabled(false);
		mesh->addChild(vert);
		mesh->setName("DTM - " + pc->getName());
		mesh->computeNormals(true);
		mesh->showNormals(true);
		mesh->showSF(hIdx >= 0);
		if (app)
		{
			pc->addChild(mesh);
			app->addToDB(mesh);
		}
		else
			delete mesh;
		log(QString("Mesh terénu: %1 trojuholníkov.").arg(tin.f.size()), OUTPUT_MADE);
	}
}

//! classification of one cloud with the settings; dtm: the terrain model (for the outputs)
bool classifyCloud(QWidget* parent, ccPointCloud* pc, const GroundSettings& s, const Log& log, groundcore::Raster& dtm, size_t* groundPoints = nullptr)
{
	const size_t n = pc->size();
	if (n == 0)
		return false;
	groundcore::Params p = s.p;

	// points left out (noise classes)
	size_t nExcl = 0;
	std::vector<uint8_t> excl;
	if (s.excludeNoise)
	{
		excl = exclusionMask(pc, s.noiseClasses, nExcl);
		if (nExcl)
			log(QString("Vynechané body (šum, triedy %1): %2").arg([&]() {
				QStringList l;
				for (int c : s.noiseClasses)
					l << QString::number(c);
				return l.join(", ");
			}())
			        .arg(nExcl),
			    0);
	}
	p.exclude = excl.empty() ? nullptr : excl.data();

	// trajectory in the local coordinates of this cloud
	Positions traj;
	if (s.trajectory && s.trajectory != pc && s.method != METHOD_TREESEG)
	{
		const bool view = s.method == METHOD_LAYERS;
		traj = loadPositions(s.trajectory, pc, view && !slamkit::guessTimeField(pc).isEmpty());
		p.trajectory = &traj.p;
		log(QString("Trajektória '%1': %2 polôh%3")
		        .arg(s.trajectory->getName())
		        .arg(traj.p.size())
		        .arg(view && traj.t.empty() ? QString(" (bez GPS času v mračne alebo trajektórii – nepoužije sa, z ktorej strany bol povrch videný)") : QString()),
		    0);
	}

	// external terrain in the local coordinates of this cloud (the clouds may have different shifts)
	std::vector<float> ext;
	groundcore::External ge;
	if (s.external && s.external != pc)
	{
		ccPointCloud* e = s.external;
		CCCoreLib::ScalarField* cls = s.extField.isEmpty() ? nullptr : cccompat::sfByName(e, s.extField.toStdString());
		if (!s.extField.isEmpty() && !cls)
			log(QString("Mračno '%1' nemá pole '%2' – použijú sa všetky body").arg(e->getName(), s.extField), 1);
		ccBBox bb = pc->getOwnBB();
		const double m = 10.0;
		for (unsigned i = 0; i < e->size(); ++i)
		{
			if (cls && std::lround(cls->getValue(i)) != s.extClass)
				continue;
			const CCVector3 P = pc->toLocal3pc<double>(e->toGlobal3d<PointCoordinateType>(*e->getPoint(i)));
			if (P.x < bb.minCorner().x - m || P.x > bb.maxCorner().x + m || P.y < bb.minCorner().y - m || P.y > bb.maxCorner().y + m)
				continue;
			ext.insert(ext.end(), {P.x, P.y, P.z});
		}
		log(QString("Externý terén '%1': %2 bodov v oblasti").arg(e->getName()).arg(ext.size() / 3), 0);
		if (ext.empty())
			log("V oblasti mračna nie sú žiadne body externého terénu (skontroluj súradnice / triedu)", 1);
		ge.xyz = ext.empty() ? nullptr : ext.data();
		ge.n = ext.size() / 3;
		ge.alignHeight = s.extAlign;
		ge.replace = s.extReplace;
	}

	const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
	groundcore::NormalZ nz;
	if (pc->hasNormals() && p.useNormals)
		nz = [pc](size_t i) { return float(pc->getPointNormal(unsigned(i)).z); };
	else
		p.useNormals = false;
	groundcore::Result R;
	QElapsedTimer timer;
	timer.start();
	QString error;
	const groundcore::External* external = ge.n ? &ge : nullptr;
	const bool ok = runJob(
	    parent, QString("Klasifikácia terénu '%1' (%2 mil. bodov)").arg(pc->getName()).arg(double(n) / 1e6, 0, 'f', 1),
	    [&](const groundcore::Progress& progress) {
		    if (s.method == METHOD_TREESEG)
			    R = treeSegGround(xyz, n, p, external, progress);
		    else if (s.method == METHOD_LAYERS)
		    {
			    terrainlayers::Params q = GroundWindow::layerParams(p);
			    q.normalZ = nz;
			    if (!traj.t.empty())
			    {
				    CCCoreLib::ScalarField* time = cccompat::sfByName(pc, slamkit::guessTimeField(pc).toStdString());
				    q.time = [time](size_t i) { return double(time->getValue(unsigned(i))); };
				    q.trajectoryTime = &traj.t;
			    }
			    R = terrainlayers::classify(xyz, n, q, external, progress);
		    }
		    else
			    R = groundcore::classify(xyz, n, nz, p, external, progress);
	    },
	    error);
	if (!ok || !R.ok)
	{
		const QString msg = R.cancelled || (!ok && error.isEmpty()) ? QString("Prerušené.")
		                                : (!error.isEmpty() ? error
		                                                    : (R.error == "no terrain found" ? QString("Nenašiel sa žiadny terén.") : QString::fromStdString(R.error)));
		log(QString("'%1': %2").arg(pc->getName(), msg), 2);
		return false;
	}
	for (const QString& line : QString::fromStdString(R.log).split('\n', Qt::SkipEmptyParts))
	{
		if (line.startsWith("WARNING: large height offset"))
			log("Výška druhého mračna sa veľmi líši, skontroluj výškové systémy oboch mračien.", 1);
		else
			log(line, line.startsWith("WARNING") ? 1 : 0);
	}

	// ---- fields
	const ClassStats cs = writeClassification(pc, R.ground, excl);
	if (s.writeHag)
		cccompat::setScalarFieldFn(pc, kHagField, n, [&R](size_t i) { return R.hag[i]; });
	if (s.writeSnGround)
	{
		cccompat::setScalarFieldFn(pc, "SN Ground", n, [&R](size_t i) { return float(R.ground[i]); });
		cccompat::setScalarFieldFn(pc, "SN HAG", n, [&R](size_t i) { return R.hag[i]; });
	}
	const int cIdx = pc->getScalarFieldIndexByName(kClassField);
	if (cIdx >= 0)
	{
		pc->setCurrentDisplayedScalarField(cIdx);
		pc->showSF(true);
	}
	// what was done, for the next tools (saved with BIN files); Ground.Source is read by TreeSeg and the SLAM panel
	pc->setMetaData("Ground.Source", QString("qSlamGround"));
	pc->setMetaData("Ground.Build", slamkit::buildInfo());
	pc->setMetaData("Ground.Date", QDateTime::currentDateTime().toString(Qt::ISODate));
	pc->setMetaData("Ground.Method", methodName(s.method));
	pc->setMetaData("Ground.Preset", s.preset);
	pc->setMetaData("Ground.Params", QString("cell %1, window %2, step %3, +%4 / -%5 m, slope %6, level %7 m2%8")
	                                     .arg(p.cell).arg(p.window).arg(p.maxStep).arg(p.tolerance).arg(p.below)
	                                     .arg(p.maxSlopeDeg).arg(p.minLevelArea).arg(p.trajectory ? ", trajectory" : ""));
	pc->prepareDisplayForRefresh();

	log(QString("'%1': terén %2 z %3 bodov (%4 %), %5 s%6")
	        .arg(pc->getName())
	        .arg(R.groundCount)
	        .arg(n)
	        .arg(100.0 * double(R.groundCount) / double(std::max<size_t>(1, n)), 0, 'f', 1)
	        .arg(double(timer.elapsed()) / 1000.0, 0, 'f', 1)
	        .arg(R.externalUsed ? QString(", externý terén posunutý o %1 m").arg(R.externalOffset, 0, 'f', 3) : QString()),
	    0);
	log(QString("Classification: trieda 2 %1 bodov (nových %2), z 2 na 1: %3, nezmenené triedy 6+: %4, vynechané: %5%6")
	        .arg(cs.ground)
	        .arg(cs.newGround)
	        .arg(cs.demoted)
	        .arg(cs.protectedPts)
	        .arg(cs.excluded)
	        .arg(cs.created ? QString(" (pole vytvorené)") : QString()),
	    0);
	if (groundPoints)
		*groundPoints = R.groundCount;
	if (s.method != METHOD_TREESEG)
		dtm = std::move(R.dtm);
	else if (s.dtm.mesh || s.dtm.files) // TreeSeg gives no raster: the model of its terrain points
		dtm = groundcore::modelFromGround(xyz, n, R.ground.data(), std::min(p.cell, 0.25), 1.0);
	return true;
}

// ------------------------------------------------------------------ command line
struct CommandSlamGround : public ccCommandLineInterface::Command
{
	CommandSlamGround()
	    : ccCommandLineInterface::Command("SLAM ground", "SLAM_GROUND")
	{
	}

	bool process(ccCommandLineInterface& cmd) override
	{
		cmd.print("[SLAM Ground]");
		if (cmd.clouds().empty())
			return cmd.error("No cloud loaded");
		GroundSettings s;
		std::unique_ptr<ccHObject> trajFile;
		const QStringList presets = GroundWindow::presetNames();
		s.preset = presets.front();
		GroundWindow::presetParams(s.preset, s.p);
		QStringList formats{"dxf", "xml"};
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
			QString str;
			if (ccCommandLineInterface::IsCommand(arg, "PRESET"))
			{
				if (!takeStr(str))
					return cmd.error("Missing -PRESET value (EXTERIOR, INTERIOR, FOREST, TREESEG)");
				const QString u = str.toUpper();
				const int k = u == "EXTERIOR" ? 0 : u == "INTERIOR" ? 1 : u == "FOREST" ? 2 : u == "TREESEG" ? 3 : -1;
				if (k < 0 || k >= presets.size())
					return cmd.error("Unknown -PRESET " + str);
				s.preset = presets[k];
				GroundWindow::presetParams(s.preset, s.p);
				if (GroundWindow::presetMethod(s.preset) >= 0)
					s.method = GroundWindow::presetMethod(s.preset);
			}
			else if (ccCommandLineInterface::IsCommand(arg, "METHOD"))
			{
				if (!takeStr(str))
					return cmd.error("Missing -METHOD value (SURFACE, LAYERS, TREESEG)");
				const QString u = str.toUpper();
				s.method = u == "SURFACE" ? METHOD_SURFACE : u == "LAYERS" ? METHOD_LAYERS : u == "TREESEG" ? METHOD_TREESEG : -1;
				if (s.method < 0)
					return cmd.error("Unknown -METHOD " + str);
			}
			else if (ccCommandLineInterface::IsCommand(arg, "TRAJECTORY"))
			{
				if (!takeStr(str))
					return cmd.error("Missing -TRAJECTORY file name");
				CC_FILE_ERROR fe = CC_FERR_NO_ERROR;
				trajFile.reset(FileIOFilter::LoadFromFile(str, cmd.fileLoadingParams(), fe));
				ccHObject::Container found;
				if (trajFile)
					trajFile->filterChildren(found, true, CC_TYPES::POINT_CLOUD, true);
				if (found.empty())
					return cmd.error("Cannot read a point cloud from the -TRAJECTORY file " + str);
				s.trajectory = ccHObjectCaster::ToPointCloud(found.front());
			}
			else if (ccCommandLineInterface::IsCommand(arg, "NO_SECOND_CHANCE"))
			{
				cmd.arguments().pop_front();
				s.p.secondChance = false;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "CELL"))
			{
				if (!takeNum(s.p.cell))
					return cmd.error("Invalid -CELL value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "WINDOW"))
			{
				if (!takeNum(s.p.window))
					return cmd.error("Invalid -WINDOW value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "MAX_STEP"))
			{
				if (!takeNum(s.p.maxStep))
					return cmd.error("Invalid -MAX_STEP value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "MAX_DROP"))
			{
				if (!takeNum(s.p.maxDrop))
					return cmd.error("Invalid -MAX_DROP value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "TOLERANCE"))
			{
				if (!takeNum(s.p.tolerance))
					return cmd.error("Invalid -TOLERANCE value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "BELOW"))
			{
				if (!takeNum(s.p.below))
					return cmd.error("Invalid -BELOW value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "MAX_SLOPE"))
			{
				if (!takeNum(s.p.maxSlopeDeg))
					return cmd.error("Invalid -MAX_SLOPE value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "MIN_LEVEL_AREA"))
			{
				if (!takeNum(s.p.minLevelArea))
					return cmd.error("Invalid -MIN_LEVEL_AREA value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "COARSE_WINDOW"))
			{
				if (!takeNum(s.p.coarseWindow))
					return cmd.error("Invalid -COARSE_WINDOW value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "NO_NORMALS"))
			{
				cmd.arguments().pop_front();
				s.p.useNormals = false;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "NO_REFINE"))
			{
				cmd.arguments().pop_front();
				s.p.refineIterations = 0;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "KEEP_NOISE"))
			{
				cmd.arguments().pop_front();
				s.excludeNoise = false;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "NOISE_CLASSES"))
			{
				if (!takeStr(str))
					return cmd.error("Missing -NOISE_CLASSES value (e.g. 7,18)");
				s.noiseClasses.clear();
				for (const QString& t : str.split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts))
					s.noiseClasses.insert(t.toInt());
			}
			else if (ccCommandLineInterface::IsCommand(arg, "NO_HAG"))
			{
				cmd.arguments().pop_front();
				s.writeHag = false;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "SN_GROUND"))
			{
				cmd.arguments().pop_front();
				s.writeSnGround = true;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "DTM"))
			{
				if (!takeStr(s.dtm.base))
					return cmd.error("Missing -DTM file name (without extension)");
				s.dtm.files = true;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "DTM_FORMATS"))
			{
				if (!takeStr(str))
					return cmd.error("Missing -DTM_FORMATS value (e.g. dxf,xml,asc)");
				formats = str.toLower().split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts);
			}
			else if (ccCommandLineInterface::IsCommand(arg, "DTM_STEP"))
			{
				if (!takeNum(s.dtm.step))
					return cmd.error("Invalid -DTM_STEP value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "DTM_MAX_DIST"))
			{
				if (!takeNum(s.dtm.maxDist))
					return cmd.error("Invalid -DTM_MAX_DIST value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "CONTOURS"))
			{
				if (!takeNum(s.dtm.contour))
					return cmd.error("Invalid -CONTOURS value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "SPOT_SPACING"))
			{
				if (!takeNum(tmp))
					return cmd.error("Invalid -SPOT_SPACING value");
				s.dtm.spots = tmp > 0;
				s.dtm.spotSpacing = tmp;
			}
			else
				break;
		}
		s.dtm.dxf = formats.contains("dxf");
		s.dtm.xml = formats.contains("xml") || formats.contains("landxml");
		s.dtm.asc = formats.contains("asc");
		const Log log = [&cmd](const QString& m, int level) { cmd.print((level == 2 ? "[SLAM terén] ERROR: " : "[SLAM terén] ") + m); };
		const size_t count = cmd.clouds().size();
		for (CLCloudDesc& desc : cmd.clouds())
		{
			if (!desc.pc || !desc.pc->size())
				continue;
			groundcore::Raster dtm;
			if (!classifyCloud(nullptr, desc.pc, s, log, dtm))
				return cmd.error("Ground classification failed");
			if (s.dtm.files)
				modelOutputs(nullptr, desc.pc, dtm, s.dtm, perCloud(s.dtm.base, desc.pc, count), log);
			desc.basename += "_GROUND";
		}
		return true;
	}
};

//! messages of a run started from a window: all to the console, errors, warnings and outputs also to the window
struct WindowLog
{
	ccMainAppInterface* app;
	QStringList text;

	Log log()
	{
		return [this](const QString& m, int level) {
			app->dispToConsole(tag() + m, level == 2   ? ccMainAppInterface::ERR_CONSOLE_MESSAGE
			                              : level == 1 ? ccMainAppInterface::WRN_CONSOLE_MESSAGE
			                                           : ccMainAppInterface::STD_CONSOLE_MESSAGE);
			if (level == 2)
				text << slamkit::win::red(m.toHtmlEscaped());
			else if (level == 1)
				text << slamkit::win::orange(m.toHtmlEscaped());
			else if (level == OUTPUT_MADE)
				// long paths may break after every folder, else they would widen the window
				text << m.toHtmlEscaped().replace(QRegularExpression("([\\\\/])"), QString("\\1") + QChar(0x200B));
		};
	}
};

} // namespace

qSlamGround::qSlamGround(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamGround/info.json")
{
}

void qSlamGround::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		hasCloud |= (e && e->isA(CC_TYPES::POINT_CLOUD));
	if (m_classifyAction)
		m_classifyAction->setEnabled(hasCloud);
	if (m_modelAction)
		m_modelAction->setEnabled(hasCloud);
	if (m_classifyWindow && m_classifyWindow->started())
		m_classifyWindow->refresh();
	if (m_modelWindow && m_modelWindow->started())
		m_modelWindow->refresh();
}

QList<QAction*> qSlamGround::getActions()
{
	if (!m_classifyAction)
	{
		m_classifyAction = new QAction("Klasifikácia terénu", this);
		m_classifyAction->setToolTip(QString("Terén do poľa Classification (trieda 2) a výška nad terénom (HeightAboveGround),\n"
		                                     "voliteľne model terénu: mesh, DXF s vrstevnicami, LandXML, ASCII grid.\n"
		                                     "Použijú ho TreeSeg, SLAM vektorizácia (päta steny, kóty) aj ďalšie pluginy.\n") +
		                             slamkit::buildInfo());
		m_classifyAction->setIcon(getIcon());
		connect(m_classifyAction, &QAction::triggered, this, &qSlamGround::doClassify);

		m_modelAction = new QAction("Model terénu z klasifikácie", this);
		m_modelAction->setToolTip("Model terénu (mesh, DXF, LandXML, ASCII grid) z bodov už klasifikovaných ako terén,\n"
		                          "napríklad po ručných úpravách alebo z leteckého lidaru");
		m_modelAction->setIcon(getIcon());
		connect(m_modelAction, &QAction::triggered, this, &qSlamGround::doModel);
	}
	// all SLAM plugins together: menu "SLAM", toolbar "SLAM", panel "SLAM" (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_TERRAIN, 10, {m_classifyAction, m_modelAction});
	return {m_classifyAction, m_modelAction};
}

void qSlamGround::registerCommands(ccCommandLineInterface* cmd)
{
	if (cmd)
		cmd->registerCommand(ccCommandLineInterface::Command::Shared(new CommandSlamGround));
}

void qSlamGround::doClassify()
{
	if (!m_app)
		return;
	std::vector<ccPointCloud*> clouds;
	for (ccPointCloud* pc : slamkit::selectedClouds(m_app))
		if (pc->size())
			clouds.push_back(pc);
	if (clouds.empty())
	{
		m_app->dispToConsole(tag() + "Vyber mračno bodov", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	if (!m_classifyWindow)
	{
		m_classifyWindow = new GroundWindow(m_app);
		m_classifyWindow->classify = [this](const std::vector<ccPointCloud*>& c, const GroundSettings& s) { return classify(c, s); };
	}
	if (!m_classifyWindow->openFor(clouds))
		m_app->dispToConsole(tag() + "Nie je otvorené 3D okno", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
}

QString qSlamGround::classify(const std::vector<ccPointCloud*>& clouds, const GroundSettings& s)
{
	WindowLog w{m_app, {}};
	const Log log = w.log();
	QElapsedTimer timer;
	timer.start();
	size_t nPoints = 0, nGround = 0;
	int nDone = 0;
	log(QString("Územie: %1, metóda: %2").arg(s.preset, methodName(s.method)), 0);
	for (ccPointCloud* pc : clouds)
	{
		groundcore::Raster dtm;
		size_t ground = 0;
		if (!classifyCloud(m_app->getMainWindow(), pc, s, log, dtm, &ground))
			continue;
		++nDone;
		nPoints += pc->size();
		nGround += ground;
		modelOutputs(m_app, pc, dtm, s.dtm, s.dtm.files ? perCloud(s.dtm.base, pc, clouds.size()) : QString(), log);
		if (!s.savePath.isEmpty())
		{
			QString path = s.savePath;
			if (clouds.size() > 1)
			{
				const QFileInfo fi(path);
				path = perCloud(fi.path() + "/" + fi.completeBaseName(), pc, clouds.size()) + "." + fi.suffix();
			}
			saveCloudFile(pc, path, m_app->getMainWindow(), log);
		}
		m_app->updateUI();
		m_app->refreshAll();
	}
	m_app->updateUI();
	m_app->refreshAll();
	if (nDone)
		w.text.prepend(QString("<b>Hotovo za %1 s.</b> %2Terén: %3\u00a0% z %4.")
		                   .arg(double(timer.elapsed()) / 1000.0, 0, 'f', 1)
		                   .arg(clouds.size() > 1 ? QString("Mračná: %1 z %2. ").arg(nDone).arg(clouds.size()) : QString())
		                   .arg(100.0 * double(nGround) / double(std::max<size_t>(1, nPoints)), 0, 'f', 1)
		                   .arg(slamkit::win::millions(nPoints)));
	return w.text.join("<br>");
}

void qSlamGround::doModel()
{
	if (!m_app)
		return;
	std::vector<ccPointCloud*> clouds;
	for (ccPointCloud* pc : slamkit::selectedClouds(m_app))
		if (pc->size() && pc->getNumberOfScalarFields() > 0)
			clouds.push_back(pc);
	if (clouds.empty())
	{
		m_app->dispToConsole(tag() + "Vyber klasifikované mračno (so skalárnym poľom, napr. Classification)", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	if (!m_modelWindow)
	{
		m_modelWindow = new ModelWindow(m_app);
		m_modelWindow->make = [this](const std::vector<ccPointCloud*>& c, const ModelSettings& s) { return makeModel(c, s); };
	}
	if (!m_modelWindow->openFor(clouds))
		m_app->dispToConsole(tag() + "Nie je otvorené 3D okno", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
}

QString qSlamGround::makeModel(const std::vector<ccPointCloud*>& clouds, const ModelSettings& s)
{
	WindowLog w{m_app, {}};
	const Log log = w.log();
	const DtmOutput& o = s.dtm;
	for (ccPointCloud* pc : clouds)
	{
		CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, s.field.toStdString());
		if (!sf)
		{
			log(QString("'%1' nemá pole '%2'").arg(pc->getName(), s.field), 2);
			continue;
		}
		const size_t n = pc->size();
		std::vector<uint8_t> g(n, 0);
		size_t ng = 0;
		for (size_t i = 0; i < n; ++i)
		{
			const ScalarType v = sf->getValue(unsigned(i));
			if (std::isfinite(v) && std::lround(v) == s.value)
			{
				g[i] = 1;
				++ng;
			}
		}
		if (ng < 3)
		{
			log(QString("'%1': v poli '%2' nie sú body s hodnotou %3").arg(pc->getName(), s.field).arg(s.value), 2);
			continue;
		}
		const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
		const groundcore::Raster D = groundcore::modelFromGround(xyz, n, g.data(), s.cell, s.maxGap);
		log(QString("'%1': model z %2 bodov terénu").arg(pc->getName()).arg(ng), 0);
		modelOutputs(m_app, pc, D, o, o.files ? perCloud(o.base, pc, clouds.size()) : QString(), log);
	}
	m_app->updateUI();
	m_app->refreshAll();
	return w.text.join("<br>");
}
