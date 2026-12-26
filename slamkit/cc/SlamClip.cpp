#include "SlamClip.h"
#include "ScreenPick.h"
#include "ShapeClip.h"

#include <QApplication>
#include <QVariantMap>

// CloudCompare
#include <ccHObject.h>
#include <ccMainAppInterface.h>
#include <ccNormalCompressor.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccShiftedObject.h>

// Qt
#include <QCheckBox>
#include <QDataStream>
#include <QFileDialog>
#include <QHash>
#include <QIODevice>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QAction>
#include <QTimer>
#include <QToolBar>
#include <QMainWindow>

#include <algorithm>
#include <limits>
#include <thread>

namespace slamclip
{

// The state is shared by every plugin DLL (each has its own copy of this code): it lives in a
// dynamic property of the application, read back when another DLL changed it (revision counter).
namespace
{
const char* kProp = "slamkit.slamclip";
const char* kPickProp = "slamkit.slamclip.pick";
const char* kShapesProp = "slamkit.slamclip.shapes";
ccMainAppInterface* s_app = nullptr;
int s_rev = -1;

void loadShared(State& s)
{
	const QVariantMap m = qApp ? qApp->property(kProp).toMap() : QVariantMap();
	const int rev = m.value("rev", -1).toInt();
	if (rev < 0 || rev == s_rev)
		return;
	s_rev = rev;
	s.on = m.value("on").toBool();
	s.useBottom = m.value("useBottom", true).toBool();
	s.useTop = m.value("useTop", true).toBool();
	s.bottom = m.value("bottom").toDouble();
	s.top = m.value("top").toDouble();
	s.storey = m.value("storey", 2.4).toDouble();
	s.initialised = m.value("initialised").toBool();
}

void saveShared(const State& s)
{
	if (!qApp)
		return;
	const int rev = qApp->property(kProp).toMap().value("rev", 0).toInt() + 1;
	QVariantMap m;
	m["rev"] = rev;
	m["on"] = s.on;
	m["useBottom"] = s.useBottom;
	m["useTop"] = s.useTop;
	m["bottom"] = s.bottom;
	m["top"] = s.top;
	m["storey"] = s.storey;
	m["initialised"] = s.initialised;
	qApp->setProperty(kProp, m);
	s_rev = rev;
}
} // namespace

State& state()
{
	static State s;
	loadShared(s);
	return s;
}

bool active()
{
	const State& s = state();
	return s.on && (s.useBottom || s.useTop);
}

bool passes(double z)
{
	const State& s = state();
	if (!active())
		return true;
	return (!s.useBottom || z >= s.bottom) && (!s.useTop || z <= s.top);
}

bool verticesOfLine(ccPointCloud* pc)
{
	if (pc->getParent() && pc->getParent()->isKindOf(CC_TYPES::POLY_LINE))
		return true;
	for (unsigned i = 0; i < pc->getChildrenNumber(); ++i)
		if (auto* pl = dynamic_cast<ccPolyline*>(pc->getChild(i)))
			if (pl->getAssociatedCloud() == static_cast<CCCoreLib::GenericIndexedCloudPersist*>(pc))
				return true;
	return false;
}

// ---- clips by an outline: shared the same way (the list as bytes + a revision)
namespace
{
void put(QDataStream& d, const slamkit::ClipRegion& r)
{
	for (double x : r.prism.m)
		d << x;
	d << r.prism.margin << quint32(r.prism.poly.size());
	for (const auto& p : r.prism.poly)
		d << p[0] << p[1];
	d << quint32(r.within.size());
	for (const auto& w : r.within)
		put(d, w);
}

void get(QDataStream& d, slamkit::ClipRegion& r)
{
	for (double& x : r.prism.m)
		d >> x;
	quint32 n = 0;
	d >> r.prism.margin >> n;
	r.prism.poly.clear();
	for (quint32 i = 0; i < n && d.status() == QDataStream::Ok; ++i)
	{
		std::array<double, 2> p{};
		d >> p[0] >> p[1];
		r.prism.poly.push_back(p);
	}
	r.prism.prepare();
	d >> n;
	r.within.clear();
	for (quint32 i = 0; i < n && d.status() == QDataStream::Ok; ++i)
	{
		r.within.emplace_back();
		get(d, r.within.back());
	}
}

//! removes our bit from the visibility table; a table that hides nothing more goes away
void clearShapes(ccPointCloud* pc)
{
	if (!pc->isVisibilityTableInstantiated())
		return;
	bool other = false;
	for (unsigned char& v : pc->getTheVisibilityArray())
	{
		v = static_cast<unsigned char>(v & ~kHiddenBit);
		other |= v != 0;
	}
	if (!other)
		pc->unallocateVisibilityArray();
}

slamkit::ClipSet clipsFor(const ccPointCloud* pc, const Shapes& s)
{
	slamkit::ClipSet out;
	const double scale = 1.0 / pc->getGlobalScale();
	const CCVector3d sh = pc->getGlobalShift();
	const double shift[3] = {-sh.x, -sh.y, -sh.z};
	for (const ShapeClip& c : s.clips)
		if (s.on && c.on)
			(c.mask ? out.hide : out.keep).push_back(c.region.forLocal(scale, shift));
	return out;
}

//! the normals of the cloud are drawn as lines. CloudCompare draws them from every point: the visibility table
//! does not hold for them, and what its shader does with clipping planes depends on the graphics card.
bool normalLines(const ccPointCloud* pc)
{
	return pc->normalsAreDrawn() && pc->hasNormals();
}

//! lines only from the points that the clips left. CloudCompare keeps its own copy of the normals for the
//! lines; it is made here while the normals of the hidden points are null, so their lines have no length.
void updateNormalLines(ccPointCloud* pc)
{
	if (!normalLines(pc))
		return;
	const auto normals = pc->normals();
	const unsigned n = pc->size();
	if (!normals || normals->size() < n)
		return;
	const auto& vis = pc->getTheVisibilityArray();
	std::vector<unsigned> hidden;
	std::vector<CompressedNormType> saved;
	if (vis.size() == n)
	{
		try
		{
			const size_t cnt = size_t(std::count_if(vis.begin(), vis.end(), [](unsigned char v) { return (v & kHiddenBit) != 0; }));
			hidden.reserve(cnt);
			saved.reserve(cnt);
		}
		catch (const std::bad_alloc&)
		{
			return; // the lines stay everywhere
		}
		for (unsigned i = 0; i < n; ++i)
			if (vis[i] & kHiddenBit)
			{
				hidden.push_back(i);
				saved.push_back(normals->getValue(i));
				normals->setValue(i, ccNormalCompressor::NULL_NORM_CODE);
			}
	}
	pc->showNormalsAsLines(true);
	for (size_t k = 0; k < hidden.size(); ++k)
		normals->setValue(hidden[k], saved[k]);
}

//! 0 = the normals are not drawn as lines, else a number that changes with them
unsigned normalLinesKey(const ccPointCloud* pc)
{
	if (!normalLines(pc))
		return 0;
	unsigned h = 2166136261u;
	const unsigned n = pc->size(), step = std::max(1u, n / 64);
	for (unsigned i = 0; i < n; i += step)
		h = (h ^ unsigned(pc->getPointNormalIndex(i))) * 16777619u;
	return h ? h : 1;
}

//! the visibility table (and planes around what is left) by the clips
void applyShapes(ccPointCloud* pc);
} // namespace

int shapesRevision()
{
	return qApp ? qApp->property(kShapesProp).toMap().value("rev", 0).toInt() : 0;
}

Shapes shapes()
{
	static Shapes s;
	static int rev = 0;
	const QVariantMap m = qApp ? qApp->property(kShapesProp).toMap() : QVariantMap();
	const int now = m.value("rev", 0).toInt();
	if (now == rev)
		return s;
	rev = now;
	s = Shapes();
	QDataStream d(m.value("data").toByteArray());
	d.setVersion(QDataStream::Qt_5_12);
	qint32 next = 1;
	quint32 n = 0;
	d >> s.on >> next >> n;
	s.nextId = next;
	for (quint32 i = 0; i < n && d.status() == QDataStream::Ok; ++i)
	{
		ShapeClip c;
		qint32 id = 0;
		d >> id >> c.name >> c.on >> c.mask;
		c.id = id;
		get(d, c.region);
		s.clips.push_back(c);
	}
	return s;
}

void setShapes(ccMainAppInterface* app, const Shapes& s)
{
	QByteArray data;
	{
		QDataStream d(&data, QIODevice::WriteOnly);
		d.setVersion(QDataStream::Qt_5_12);
		d << s.on << qint32(s.nextId) << quint32(s.clips.size());
		for (const ShapeClip& c : s.clips)
		{
			d << qint32(c.id) << c.name << c.on << c.mask;
			put(d, c.region);
		}
	}
	QVariantMap m;
	m["rev"] = shapesRevision() + 1;
	m["data"] = data;
	if (qApp)
		qApp->setProperty(kShapesProp, m);
	apply(app);
}

bool shapesActive()
{
	const Shapes s = shapes();
	return s.any(false) || s.any(true);
}

bool hiddenByShape(const ccPointCloud* pc, unsigned i)
{
	const auto& vis = pc->getTheVisibilityArray();
	return i < vis.size() && (vis[i] & kHiddenBit);
}

void applyTo(ccHObject* obj)
{
	if (!obj)
		return;
	if (!obj->isKindOf(CC_TYPES::POINT_CLOUD) && !obj->isKindOf(CC_TYPES::MESH))
		return;
	obj->removeAllClipPlanes();
	auto plane = [obj](double a, double b, double c, double d) {
		ccClipPlane p;
		p.equation = Tuple4Tpl<double>(a, b, c, d);
		obj->addClipPlanes(p);
	};
	auto* pc = dynamic_cast<ccPointCloud*>(obj);
	if (active() && !(pc && normalLines(pc))) // with the normals as lines the height goes through the table too
	{
		auto* sh = dynamic_cast<ccShiftedObject*>(obj);
		auto local = [sh](double z) { return sh ? sh->toLocal3d(CCVector3d(0, 0, z)).z : z; };
		const State& s = state();
		if (s.useBottom)
			plane(0, 0, 1, -local(s.bottom));
		if (s.useTop)
			plane(0, 0, -1, local(s.top));
	}
	if (!pc || pc->size() == 0)
		return;
	applyShapes(pc);
	updateNormalLines(pc);
}

namespace
{
void applyShapes(ccPointCloud* pc)
{
	const Shapes s = shapes();
	const bool lines = normalLines(pc), heights = lines && active();
	if (!(s.any(false) || s.any(true) || heights) || verticesOfLine(pc))
	{
		clearShapes(pc);
		return;
	}
	if (pc->getTheVisibilityArray().size() != pc->size() && !pc->resetVisibilityArray())
		return; // not enough memory: stays whole
	auto& vis = pc->getTheVisibilityArray();
	const int threads = std::max(1, std::min(32, int(std::thread::hardware_concurrency())));
	slamkit::ClipSet clips = clipsFor(pc, s);
	if (heights && state().useBottom)
		clips.bottom = pc->toLocal3d(CCVector3d(0, 0, state().bottom)).z;
	if (heights && state().useTop)
		clips.top = pc->toLocal3d(CCVector3d(0, 0, state().top)).z;
	const slamkit::ClipCount c =
	    slamkit::markClipped(reinterpret_cast<const float*>(pc->getPoint(0)), pc->size(), clips, kHiddenBit, vis.data(), threads);
	if (c.visible == pc->size())
	{
		pc->unallocateVisibilityArray(); // nothing hidden: the faster way of drawing
		return;
	}
	// planes around what is left: CloudCompare then skips the hidden parts already when it chooses what to
	// draw (a single pole of a large cloud would otherwise fill in slowly). With the height clip 6 planes,
	// the number every graphics card has.
	if (c.visible && s.any(false) && !lines)
	{
		auto plane = [pc](double a, double b, double cz, double d) {
			ccClipPlane p;
			p.equation = Tuple4Tpl<double>(a, b, cz, d);
			pc->addClipPlanes(p);
		};
		const double e = 0.01;
		plane(1, 0, 0, -(double(c.lo[0]) - e));
		plane(-1, 0, 0, double(c.hi[0]) + e);
		plane(0, 1, 0, -(double(c.lo[1]) - e));
		plane(0, -1, 0, double(c.hi[1]) + e);
	}
}
} // namespace

void apply(ccMainAppInterface* app)
{
	if (app)
		s_app = app;
	else
		app = s_app;
	saveShared(state());
	ccHObject* root = app ? app->dbRootObject() : nullptr;
	if (!root)
		return;
	ccHObject::Container all;
	root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, false);
	root->filterChildren(all, true, CC_TYPES::MESH, false);
	for (ccHObject* o : all)
	{
		applyTo(o);
		o->prepareDisplayForRefresh();
	}
	app->refreshAll();
}

namespace
{
bool s_saving = false; //!< a file is being saved: the clouds are whole

//! what the clip of a cloud was computed from
struct Seen
{
	int rev = -1, shapesRev = -1;
	unsigned size = 0;
	const void* points = nullptr;
	CCVector3d lo, shift;
	bool table = false;
	unsigned lines = 0; //!< normalLinesKey
	bool operator==(const Seen& o) const
	{
		return rev == o.rev && shapesRev == o.shapesRev && size == o.size && points == o.points && (lo - o.lo).norm2() == 0 &&
		       (shift - o.shift).norm2() == 0;
	}
};

//! clouds loaded, changed or stripped of their visibility table (by CloudCompare's scissors) since the last
//! apply() get the clip again; a cloud loaded with points hidden by a clip of another session is made whole.
//! CloudCompare writes the visibility table into BIN files, so it goes away while a file is being saved.
void syncClouds(ccMainAppInterface* app)
{
	static QHash<unsigned, Seen> seen;
	ccHObject* root = app->dbRootObject();
	if (!root)
		return;
	if (QWidget* modal = QApplication::activeModalWidget())
	{
		auto* f = qobject_cast<QFileDialog*>(modal); // the native dialog of Windows has this object too
		if (f && f->acceptMode() == QFileDialog::AcceptSave && !s_saving && (shapesActive() || active()))
		{
			s_saving = true;
			ccHObject::Container clouds;
			root->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, false);
			for (ccHObject* o : clouds)
				if (auto* pc = dynamic_cast<ccPointCloud*>(o))
					clearShapes(pc);
		}
		return; // also the progress window of the saving
	}
	if (s_saving)
	{
		s_saving = false;
		apply(app);
	}
	const bool any = shapesActive() || active();
	ccHObject::Container all;
	root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, false);
	QHash<unsigned, Seen> now;
	bool changed = false;
	for (ccHObject* o : all)
	{
		auto* pc = dynamic_cast<ccPointCloud*>(o);
		if (!pc || !pc->size())
			continue;
		Seen k;
		k.rev = revision();
		k.shapesRev = shapesRevision();
		k.size = pc->size();
		k.points = pc->getPoint(0);
		k.lo = pc->getOwnBB().minCorner().toDouble();
		k.shift = pc->getGlobalShift();
		const auto it = seen.constFind(pc->getUniqueID());
		const bool known = it != seen.constEnd();
		const bool same = known && *it == k;
		const bool lost = same && it->table && !pc->isVisibilityTableInstantiated();
		// the clips were applied when they were set; only what happened to the cloud since then matters here
		const bool cloudChanged = !known || it->size != k.size || it->points != k.points || (it->lo - k.lo).norm2() > 0 || (it->shift - k.shift).norm2() > 0;
		k.lines = normalLinesKey(pc);
		const bool linesChanged = any && known && it->lines != k.lines; // shown or hidden just now, or new normals
		if ((any && (cloudChanged || lost || linesChanged)) || (!any && !known && pc->isVisibilityTableInstantiated()))
		{
			applyTo(pc);
			pc->prepareDisplayForRefresh();
			changed = true;
		}
		k.table = any && pc->isVisibilityTableInstantiated();
		now.insert(pc->getUniqueID(), k);
	}
	seen = now;
	if (changed)
		app->refreshAll();
}
} // namespace

// =====================================================================================

int revision()
{
	return qApp ? qApp->property(kProp).toMap().value("rev", 0).toInt() : 0;
}

void setFromClick(int mode, double z)
{
	if (mode < 1 || mode > 3)
		return; // kDrawing
	State& s = state();
	if (mode == 1)
		s.top = z, s.useTop = true;
	else if (mode == 2)
		s.bottom = z, s.useBottom = true;
	else if (mode == 3)
	{
		s.bottom = z - 0.2;
		s.top = z + s.storey;
		s.useBottom = s.useTop = true;
	}
	if (s.useTop && s.useBottom && s.top < s.bottom)
		std::swap(s.top, s.bottom);
	s.on = true;
	s.initialised = true;
	setPendingPick(0);
	apply(s_app);
}

void shiftStorey(int dir)
{
	State& s = state();
	const double d = dir * s.storey;
	if (s.useBottom)
		s.bottom += d;
	if (s.useTop)
		s.top += d;
	s.on = true;
	s.initialised = true;
	apply(s_app);
}

int pendingPick()
{
	return qApp ? qApp->property(kPickProp).toInt() : 0;
}

void setPendingPick(int mode)
{
	if (qApp)
		qApp->setProperty(kPickProp, mode);
}

// =====================================================================================
// toolbar

void installToolBar(ccMainAppInterface* app, const QIcon& icon)
{
	if (!app)
		return;
	s_app = app;
	QMainWindow* mw = qobject_cast<QMainWindow*>(app->getMainWindow());
	if (!mw || mw->findChild<QToolBar*>(QStringLiteral("slamkit_cliptoolbar")))
		return;
	auto* tb = new QToolBar(QString::fromUtf8("Orez výšky"), mw);
	tb->setObjectName(QStringLiteral("slamkit_cliptoolbar"));
	tb->setToolTip(QString::fromUtf8("SLAM – orez výšky: skryje body pod spodkom / nad vrchom vo všetkých mračnách, kým ho nevypneš"));
	auto spin = [](const QString& tip) {
		auto* sp = new QDoubleSpinBox;
		sp->setRange(-100000, 100000);
		sp->setDecimals(2);
		sp->setSingleStep(0.1);
		sp->setSuffix(" m");
		sp->setToolTip(tip);
		sp->setKeyboardTracking(false);
		sp->setMinimumWidth(90);
		return sp;
	};
	QAction* on = tb->addAction(icon, QString::fromUtf8("Orez"));
	on->setCheckable(true);
	on->setToolTip(QString::fromUtf8("Zapnúť / vypnúť orez výšky (zostáva zapnutý aj pri prepínaní nástrojov)"));
	auto* useBottom = new QCheckBox(QString::fromUtf8("Spodok"));
	auto* bottom = spin(QString::fromUtf8("Výška (globálna), pod ktorou sa body skryjú"));
	auto* useTop = new QCheckBox(QString::fromUtf8("Vrch"));
	auto* top = spin(QString::fromUtf8("Výška (globálna), nad ktorou sa body skryjú"));
	auto* storey = spin(QString::fromUtf8("Výška podlažia (▲ / ▼ posunie orez o túto hodnotu, „Podlažie klikom“ ju použije)"));
	storey->setRange(0.5, 50);
	tb->addWidget(useBottom);
	tb->addWidget(bottom);
	QAction* pickBottom = tb->addAction(QString::fromUtf8("⌖"));
	pickBottom->setToolTip(QString::fromUtf8("Spodok klikom: ďalší klik v 3D okne nastaví spodok orezu"));
	tb->addSeparator();
	tb->addWidget(useTop);
	tb->addWidget(top);
	QAction* pickTop = tb->addAction(QString::fromUtf8("⌖"));
	pickTop->setToolTip(QString::fromUtf8("Vrch klikom: ďalší klik v 3D okne nastaví vrch orezu (napr. tesne pod strop)"));
	tb->addSeparator();
	tb->addWidget(new QLabel(QString::fromUtf8(" Podlažie ")));
	tb->addWidget(storey);
	QAction* down = tb->addAction(QString::fromUtf8("▼"));
	down->setToolTip(QString::fromUtf8("Orez o podlažie nižšie"));
	QAction* up = tb->addAction(QString::fromUtf8("▲"));
	up->setToolTip(QString::fromUtf8("Orez o podlažie vyššie"));
	QAction* pickStorey = tb->addAction(QString::fromUtf8("Podlažie klikom"));
	pickStorey->setToolTip(QString::fromUtf8("Klik na podlahu: spodok 0,2 m pod ňou, vrch o výšku podlažia vyššie"));
	tb->addSeparator();
	installShapeClip(app, tb);
	mw->addToolBar(Qt::TopToolBarArea, tb);

	// ---- state <-> widgets
	auto* rev = new int(-1);
	auto* sync = new bool(false);
	QObject::connect(tb, &QObject::destroyed, [rev, sync]() {
		delete rev;
		delete sync;
	});
	auto refresh = [=]() {
		State& s = state();
		if (!s.initialised)
		{
			// first use: the height range of the clouds in the DB
			double lo = std::numeric_limits<double>::max(), hi = -lo;
			ccHObject::Container clouds;
			if (app->dbRootObject())
				app->dbRootObject()->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, false);
			for (ccHObject* c : clouds)
			{
				auto* pc = static_cast<ccPointCloud*>(c);
				if (!pc->size())
					continue;
				const ccBBox bb = pc->getOwnBB();
				lo = std::min(lo, pc->toGlobal3d(bb.minCorner()).z);
				hi = std::max(hi, pc->toGlobal3d(bb.maxCorner()).z);
			}
			if (hi >= lo)
				s.bottom = lo, s.top = hi;
		}
		*sync = true;
		on->setChecked(s.on);
		useBottom->setChecked(s.useBottom);
		useTop->setChecked(s.useTop);
		bottom->setValue(s.bottom);
		top->setValue(s.top);
		storey->setValue(s.storey);
		const int p = pendingPick();
		pickBottom->setText(p == 2 ? QString::fromUtf8("klikni…") : QString::fromUtf8("⌖"));
		pickTop->setText(p == 1 ? QString::fromUtf8("klikni…") : QString::fromUtf8("⌖"));
		pickStorey->setText(p == 3 ? QString::fromUtf8("klikni na podlahu…") : QString::fromUtf8("Podlažie klikom"));
		*sync = false;
		*rev = revision();
	};
	auto changed = [=]() {
		if (*sync)
			return;
		State& s = state();
		s.on = on->isChecked();
		s.useBottom = useBottom->isChecked();
		s.useTop = useTop->isChecked();
		s.bottom = bottom->value();
		s.top = top->value();
		s.storey = storey->value();
		s.initialised = true;
		apply(app);
		refresh();
	};
	QObject::connect(on, &QAction::toggled, tb, [=](bool) { changed(); });
	for (QCheckBox* c : {useBottom, useTop})
		QObject::connect(c, &QCheckBox::toggled, tb, [=](bool) { changed(); });
	for (QDoubleSpinBox* sp : {bottom, top, storey})
		QObject::connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), tb, [=](double) { changed(); });
	QObject::connect(up, &QAction::triggered, tb, [=]() { shiftStorey(+1), refresh(); });
	QObject::connect(down, &QAction::triggered, tb, [=]() { shiftStorey(-1), refresh(); });

	// ---- clicks: a SLAM tool that is running takes the click itself (pendingPick); otherwise the
	// toolbar listens to the active 3D view for one click
	auto* clicker = new slamkit::ClickDetector(tb);
	auto* saved = new QVariantList;
	QObject::connect(tb, &QObject::destroyed, [saved]() { delete saved; });
	auto stopListening = [=]() {
		if (saved->size() == 3)
			if (auto* w = reinterpret_cast<ccGLWindowInterface*>(saved->at(0).value<quintptr>()))
			{
				w->setInteractionMode(ccGLWindowInterface::INTERACTION_FLAGS(saved->at(1).toInt()));
				w->setPickingMode(ccGLWindowInterface::PICKING_MODE(saved->at(2).toInt()));
			}
		saved->clear();
		clicker->attach(nullptr);
	};
	clicker->onClick = [=](int x, int y) {
		const int mode = pendingPick();
		ccGLWindowInterface* w = saved->size() == 3 ? reinterpret_cast<ccGLWindowInterface*>(saved->at(0).value<quintptr>()) : nullptr;
		if (mode && w)
		{
			CCVector3d P;
			if (slamkit::depthPick(w, x, y, P))
			{
				// display (local) -> global height through any shifted cloud
				ccHObject::Container clouds;
				if (app->dbRootObject())
					app->dbRootObject()->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, false);
				double gz = P.z;
				if (!clouds.empty())
					gz = static_cast<ccPointCloud*>(clouds.front())->toGlobal3d(P).z;
				setFromClick(mode, gz);
				app->dispToConsole(QString::fromUtf8("[SLAM] Orez výšky nastavený klikom: %1 m").arg(gz, 0, 'f', 2));
			}
			else
				return; // empty pixel: wait for another click
		}
		stopListening();
		refresh();
	};
	auto request = [=](int mode) {
		stopListening();
		setPendingPick(mode);
		if (ccGLWindowInterface* w = app->getActiveGLWindow())
		{
			*saved = {QVariant::fromValue(quintptr(w)), int(w->getInteractionMode()), int(w->getPickingMode())};
			w->setInteractionMode(w->getInteractionMode() | ccGLWindowInterface::MODE_TRANSFORM_CAMERA | slamkit::ClickDetector::interactionFlags());
			w->setPickingMode(ccGLWindowInterface::NO_PICKING);
			clicker->attach(w);
		}
		refresh();
	};
	QObject::connect(pickBottom, &QAction::triggered, tb, [=]() { request(2); });
	QObject::connect(pickTop, &QAction::triggered, tb, [=]() { request(1); });
	QObject::connect(pickStorey, &QAction::triggered, tb, [=]() { request(3); });

	auto* poll = new QTimer(tb);
	QObject::connect(poll, &QTimer::timeout, tb, [=]() {
		if (revision() != *rev)
			refresh();
		if (!pendingPick() && saved->size() == 3)
			stopListening(), refresh(); // taken by a tool
		syncClouds(app);
	});
	poll->start(400);
	refresh();
}

} // namespace slamclip
