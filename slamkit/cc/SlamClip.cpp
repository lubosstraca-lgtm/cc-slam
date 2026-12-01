#include "SlamClip.h"
#include "ScreenPick.h"

#include <QApplication>
#include <QVariantMap>

// CloudCompare
#include <ccHObject.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccShiftedObject.h>

// Qt
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QAction>
#include <QTimer>
#include <QToolBar>
#include <QMainWindow>

#include <algorithm>
#include <limits>

namespace slamclip
{

// The state is shared by every plugin DLL (each has its own copy of this code): it lives in a
// dynamic property of the application, read back when another DLL changed it (revision counter).
namespace
{
const char* kProp = "slamkit.slamclip";
const char* kPickProp = "slamkit.slamclip.pick";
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

void applyTo(ccHObject* obj)
{
	if (!obj)
		return;
	if (!obj->isKindOf(CC_TYPES::POINT_CLOUD) && !obj->isKindOf(CC_TYPES::MESH))
		return;
	obj->removeAllClipPlanes();
	if (!active())
		return;
	auto* sh = dynamic_cast<ccShiftedObject*>(obj);
	auto local = [sh](double z) { return sh ? sh->toLocal3d(CCVector3d(0, 0, z)).z : z; };
	const State& s = state();
	if (s.useBottom)
	{
		ccClipPlane p;
		p.equation = Tuple4Tpl<double>(0, 0, 1, -local(s.bottom));
		obj->addClipPlanes(p);
	}
	if (s.useTop)
	{
		ccClipPlane p;
		p.equation = Tuple4Tpl<double>(0, 0, -1, local(s.top));
		obj->addClipPlanes(p);
	}
}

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
		applyTo(o);
	app->refreshAll();
}

// =====================================================================================

Panel::Panel(ccMainAppInterface* app, std::function<void(int)> pickRequest, QWidget* parent)
    : QWidget(parent)
    , m_app(app)
{
	if (app)
		s_app = app;
	auto spin = [](const QString& tip) {
		auto* s = new QDoubleSpinBox;
		s->setRange(-100000, 100000);
		s->setDecimals(2);
		s->setSingleStep(0.1);
		s->setSuffix(" m");
		s->setToolTip(tip);
		return s;
	};
	m_on = new QCheckBox("Orez výšky (zostáva zapnutý)");
	m_on->setToolTip("Body nad vrchom / pod spodkom sa skryjú vo všetkých mračnách (napr. strecha, strop) a ostanú skryté,\n"
	                 "kým orez nevypneš – aj pri prepínaní nástrojov. Klikať sa dá len na viditeľné body.");
	m_useTop = new QCheckBox("Vrch");
	m_useBottom = new QCheckBox("Spodok");
	m_top = spin("Výška (globálna), nad ktorou sa body skryjú");
	m_bottom = spin("Výška (globálna), pod ktorou sa body skryjú");
	m_storey = spin("Výška podlažia: „Podlažie klikom“ nastaví spodok 0,2 m pod klik a vrch o túto hodnotu nad klik");
	m_storey->setRange(0.5, 50);
	m_info = new QLabel;
	m_info->setWordWrap(true);
	auto* v = new QVBoxLayout(this);
	v->setContentsMargins(0, 0, 0, 0);
	v->setSpacing(2);
	v->addWidget(m_on);
	auto* r1 = new QHBoxLayout;
	r1->addWidget(m_useBottom);
	r1->addWidget(m_bottom, 1);
	r1->addWidget(m_useTop);
	r1->addWidget(m_top, 1);
	v->addLayout(r1);
	if (pickRequest)
	{
		auto* r2 = new QHBoxLayout;
		auto* bTop = new QPushButton("Vrch klikom");
		bTop->setToolTip("Ďalší klik v 3D nastaví vrch orezu (napr. tesne pod strop)");
		auto* bBottom = new QPushButton("Spodok klikom");
		auto* bStorey = new QPushButton("Podlažie klikom");
		bStorey->setToolTip("Klik na podlahu: spodok 0,2 m pod ňou, vrch o výšku podlažia vyššie");
		r2->addWidget(bBottom);
		r2->addWidget(bTop);
		r2->addWidget(bStorey);
		v->addLayout(r2);
		QObject::connect(bTop, &QPushButton::clicked, this, [pickRequest]() { pickRequest(1); });
		QObject::connect(bBottom, &QPushButton::clicked, this, [pickRequest]() { pickRequest(2); });
		QObject::connect(bStorey, &QPushButton::clicked, this, [pickRequest]() { pickRequest(3); });
	}
	auto* r3 = new QHBoxLayout;
	r3->addWidget(new QLabel("Výška podlažia:"));
	r3->addWidget(m_storey);
	r3->addStretch();
	v->addLayout(r3);
	v->addWidget(m_info);
	for (QCheckBox* c : {m_on, m_useTop, m_useBottom})
		QObject::connect(c, &QCheckBox::toggled, this, [this](bool) { changed(); });
	for (QDoubleSpinBox* s : {m_top, m_bottom, m_storey})
		QObject::connect(s, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { changed(); });
	// the toolbar or another tool may change the clip: follow it
	auto* poll = new QTimer(this);
	QObject::connect(poll, &QTimer::timeout, this, [this]() {
		if (revision() != m_rev)
			syncFromState();
	});
	poll->start(400);
	syncFromState();
}

void Panel::syncFromState()
{
	State& s = state();
	if (!s.initialised && m_app)
	{
		// first use: the height range of the selected clouds (or of everything)
		double lo = std::numeric_limits<double>::max(), hi = -lo;
		ccHObject::Container sel = m_app->getSelectedEntities();
		if (sel.empty() && m_app->dbRootObject())
			sel.push_back(m_app->dbRootObject());
		for (ccHObject* o : sel)
		{
			ccHObject::Container clouds;
			if (o->isKindOf(CC_TYPES::POINT_CLOUD))
				clouds.push_back(o);
			o->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, false);
			for (ccHObject* c : clouds)
			{
				auto* pc = static_cast<ccPointCloud*>(c);
				if (!pc->size())
					continue;
				const ccBBox bb = pc->getOwnBB();
				lo = std::min(lo, pc->toGlobal3d(bb.minCorner()).z);
				hi = std::max(hi, pc->toGlobal3d(bb.maxCorner()).z);
			}
		}
		if (hi >= lo)
		{
			s.bottom = lo;
			s.top = hi;
			s.initialised = true;
		}
	}
	m_rev = revision();
	m_sync = true;
	m_on->setChecked(s.on);
	m_useTop->setChecked(s.useTop);
	m_useBottom->setChecked(s.useBottom);
	m_top->setValue(s.top);
	m_bottom->setValue(s.bottom);
	m_storey->setValue(s.storey);
	m_sync = false;
	m_info->setText(active() ? QString("<font color='#c06000'>Orez je zapnutý: viditeľné %1 – %2 m.</font>")
	                               .arg(s.useBottom ? QString::number(s.bottom, 'f', 2) : QString("…"))
	                               .arg(s.useTop ? QString::number(s.top, 'f', 2) : QString("…"))
	                         : QString());
	m_info->setVisible(active());
}

void Panel::changed()
{
	if (m_sync)
		return;
	State& s = state();
	s.on = m_on->isChecked();
	s.useTop = m_useTop->isChecked();
	s.useBottom = m_useBottom->isChecked();
	s.top = m_top->value();
	s.bottom = m_bottom->value();
	s.storey = m_storey->value();
	s.initialised = true;
	apply(m_app);
	syncFromState();
}

void Panel::takeClick(int mode, double z)
{
	setFromClick(mode, z);
	syncFromState();
}

// =====================================================================================

int revision()
{
	return qApp ? qApp->property(kProp).toMap().value("rev", 0).toInt() : 0;
}

void setFromClick(int mode, double z)
{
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
	});
	poll->start(400);
	refresh();
}

} // namespace slamclip
