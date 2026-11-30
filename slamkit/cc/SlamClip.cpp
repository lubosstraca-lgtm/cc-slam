#include "SlamClip.h"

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

#include <algorithm>
#include <limits>

namespace slamclip
{

// The state is shared by every plugin DLL (each has its own copy of this code): it lives in a
// dynamic property of the application, read back when another DLL changed it (revision counter).
namespace
{
const char* kProp = "slamkit.slamclip";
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
	r1->addWidget(m_useTop);
	r1->addWidget(m_top, 1);
	r1->addWidget(m_useBottom);
	r1->addWidget(m_bottom, 1);
	v->addLayout(r1);
	if (pickRequest)
	{
		auto* r2 = new QHBoxLayout;
		auto* bTop = new QPushButton("Vrch klikom");
		bTop->setToolTip("Ďalší klik v 3D nastaví vrch orezu (napr. tesne pod strop)");
		auto* bBottom = new QPushButton("Spodok klikom");
		auto* bStorey = new QPushButton("Podlažie klikom");
		bStorey->setToolTip("Klik na podlahu: spodok 0,2 m pod ňou, vrch o výšku podlažia vyššie");
		r2->addWidget(bTop);
		r2->addWidget(bBottom);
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
	apply(m_app);
	syncFromState();
}

} // namespace slamclip
