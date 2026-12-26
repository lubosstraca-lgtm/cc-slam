#include "HandFit.h"

#include "ProfileView.h"
#include "ToolWindow.h"

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <map>

namespace
{
constexpr double kDeg = 3.14159265358979323846 / 180.0;
using edgecore::VecFit;
using edgecore::VecProfile;

inline QPointF mousePos(const QMouseEvent* e)
{
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
	return e->position();
#else
	return QPointF(e->pos());
#endif
}

//! the section with the profile in it, which the mouse moves, turns and stretches
class HandView : public ProfileView
{
public:
	VecProfile P;
	VecFit fit;
	bool mine = false;             //!< put here by hand (drawn full), else where it is expected (dashed)
	std::function<void()> changed; //!< the profile was moved
	std::function<void(int)> step; //!< another section

	HandView()
	{
		setMinimumSize(520, 420);
	}

	void moveBy(double da, double db)
	{
		fit.da += da, fit.db += db;
		done();
	}
	void turnBy(double r)
	{
		fit.rot = std::clamp(fit.rot + r, -0.6, 0.6);
		done();
	}

protected:
	enum Grip
	{
		NONE = 0,
		MOVE,
		TURN,
		VERTEX
	};

	void done()
	{
		if (changed)
			changed();
		update();
	}
	QPointF place(double x, double y) const // profile -> section
	{
		const double c = std::cos(fit.rot), s = std::sin(fit.rot);
		return QPointF(fit.da + c * x - s * y, fit.db + s * x + c * y);
	}
	QPointF screen(const QPointF& w) const { return toScreen(w.x(), w.y()); }
	//! the outline and the rest of the object on the screen, as segments
	std::vector<std::array<QPointF, 2>> outline(bool ghost) const
	{
		std::vector<std::array<QPointF, 2>> L;
		if (ghost)
		{
			for (size_t k = 0; k + 1 < P.ghost.size(); k += 2)
				L.push_back({screen(place(P.ghost[k][0], P.ghost[k][1])), screen(place(P.ghost[k + 1][0], P.ghost[k + 1][1]))});
			return L;
		}
		const auto V = edgecore::vecApply(P, fit);
		for (size_t k = 0; k < P.segments(); ++k)
			if (!P.v[k].gap)
				L.push_back({toScreen(V[k][0], V[k][1]), toScreen(V[(k + 1) % V.size()][0], V[(k + 1) % V.size()][1])});
		return L;
	}
	//! the round grip above the profile that turns it, on the screen
	QPointF turnGrip() const
	{
		const auto V = edgecore::vecApply(P, fit);
		double x0 = 1e300, x1 = -1e300, top = 1e300;
		for (const auto& q : V)
		{
			const QPointF s = toScreen(q[0], q[1]);
			x0 = std::min(x0, s.x()), x1 = std::max(x1, s.x()), top = std::min(top, s.y());
		}
		const double x = std::clamp(0.5 * (x0 + x1), 20.0, std::max(21.0, width() - 20.0));
		return QPointF(x + 46 * std::sin(-fit.rot), std::max(24.0, top - 46));
	}
	bool stretchy(size_t k) const // a vertex with a dimension that may change
	{
		if (P.cutGroup > 0 && P.v[k].y > topY() - 1e-6)
			return true;
		const int g = P.v[k].group;
		if (g <= 0 || size_t(g) > P.groups.size())
			return false;
		const auto& G = P.groups[size_t(g - 1)];
		return G.dxMax - G.dxMin > 1e-6 || G.dyMax - G.dyMin > 1e-6;
	}
	double topY() const
	{
		double t = -1e300;
		for (const auto& q : P.v)
			t = std::max(t, q.y);
		return t;
	}
	Grip gripAt(const QPointF& m, size_t& vertex) const
	{
		if (std::hypot(m.x() - turnGrip().x(), m.y() - turnGrip().y()) < 14)
			return TURN;
		const auto V = edgecore::vecApply(P, fit);
		double best = 11;
		Grip g = NONE;
		for (size_t k = 0; k < V.size(); ++k)
		{
			if (!stretchy(k))
				continue;
			const QPointF s = toScreen(V[k][0], V[k][1]);
			const double d = std::hypot(m.x() - s.x(), m.y() - s.y());
			if (d < best)
				best = d, vertex = k, g = VERTEX;
		}
		if (g != NONE)
			return g;
		for (bool ghost : {false, true})
		{
			const auto L = outline(ghost);
			double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
			for (const auto& q : L)
			{
				for (const QPointF& p : q)
					x0 = std::min(x0, p.x()), x1 = std::max(x1, p.x()), y0 = std::min(y0, p.y()), y1 = std::max(y1, p.y());
				const QPointF d = q[1] - q[0], w = m - q[0];
				const double l2 = d.x() * d.x() + d.y() * d.y();
				const double t = l2 > 0 ? std::clamp((w.x() * d.x() + w.y() * d.y()) / l2, 0.0, 1.0) : 0.0;
				if (std::hypot(w.x() - t * d.x(), w.y() - t * d.y()) < 10)
					return MOVE;
			}
			// inside a compact shape too (not in the middle of a track)
			if (!L.empty() && x1 - x0 < 1.6 * (y1 - y0) + 40 && m.x() > x0 && m.x() < x1 && m.y() > y0 && m.y() < y1)
				return MOVE;
		}
		return NONE;
	}

	void mousePressEvent(QMouseEvent* e) override
	{
		setFocus();
		m_grip = NONE;
		if (e->button() == Qt::LeftButton)
			m_grip = gripAt(mousePos(e), m_vertex);
		if (m_grip == NONE)
		{
			ProfileView::mousePressEvent(e);
			return;
		}
		m_from = toWorld(mousePos(e));
		m_start = fit;
	}
	void mouseMoveEvent(QMouseEvent* e) override
	{
		if (m_grip == NONE)
		{
			if (!(e->buttons() & (Qt::LeftButton | Qt::RightButton | Qt::MiddleButton)))
			{
				size_t k = 0;
				const Grip g = gripAt(mousePos(e), k);
				setCursor(g == TURN ? Qt::PointingHandCursor : g == VERTEX ? Qt::PointingHandCursor : g == MOVE ? Qt::SizeAllCursor : Qt::ArrowCursor);
			}
			ProfileView::mouseMoveEvent(e);
			return;
		}
		const QPointF w = toWorld(mousePos(e)), d = w - m_from;
		fit = m_start;
		if (m_grip == MOVE)
			fit.da += d.x(), fit.db += d.y();
		else if (m_grip == TURN)
			fit.rot = std::clamp(m_start.rot - std::atan2(d.x(), std::max(0.02, std::fabs(m_from.y() - m_start.db))), -0.6, 0.6);
		else
		{
			// the pull in the frame of the profile
			const double c = std::cos(fit.rot), s = std::sin(fit.rot), x = c * d.x() + s * d.y(), y = -s * d.x() + c * d.y();
			const int g = P.v[m_vertex].group;
			if (g > 0 && size_t(g) <= P.groups.size())
			{
				const auto& G = P.groups[size_t(g - 1)];
				fit.gx[size_t(g - 1)] = std::clamp(m_start.gx[size_t(g - 1)] + x, G.dxMin, G.dxMax);
				fit.gy[size_t(g - 1)] = std::clamp(m_start.gy[size_t(g - 1)] + y, G.dyMin, G.dyMax);
			}
			if (P.cutGroup > 0 && size_t(P.cutGroup) <= P.groups.size() && P.v[m_vertex].y > topY() - 1e-6)
			{
				const size_t k = size_t(P.cutGroup - 1);
				fit.gy[k] = std::clamp(m_start.gy[k] + y, P.groups[k].dyMin, P.groups[k].dyMax);
			}
		}
		done();
	}
	void mouseReleaseEvent(QMouseEvent* e) override
	{
		if (m_grip == NONE)
			ProfileView::mouseReleaseEvent(e);
		m_grip = NONE;
	}
	void keyPressEvent(QKeyEvent* e) override
	{
		const double mm = e->modifiers() & Qt::ShiftModifier ? 0.010 : 0.001;
		switch (e->key())
		{
		case Qt::Key_Left:
			moveBy(-mm, 0);
			break;
		case Qt::Key_Right:
			moveBy(mm, 0);
			break;
		case Qt::Key_Up:
			moveBy(0, mm);
			break;
		case Qt::Key_Down:
			moveBy(0, -mm);
			break;
		case Qt::Key_Q:
			turnBy((e->modifiers() & Qt::ShiftModifier ? 1.0 : 0.1) * kDeg);
			break;
		case Qt::Key_E:
			turnBy((e->modifiers() & Qt::ShiftModifier ? -1.0 : -0.1) * kDeg);
			break;
		case Qt::Key_PageUp:
			if (step)
				step(1);
			break;
		case Qt::Key_PageDown:
			if (step)
				step(-1);
			break;
		default:
			ProfileView::keyPressEvent(e);
		}
	}
	void paintEvent(QPaintEvent* e) override
	{
		ProfileView::paintEvent(e);
		QPainter p(this);
		p.setRenderHint(QPainter::Antialiasing, true);
		const QColor c = mine ? QColor(255, 170, 0) : QColor(255, 205, 110);
		p.setPen(QPen(QColor(c.red(), c.green(), c.blue(), 150), 1.2, mine ? Qt::SolidLine : Qt::DashLine));
		for (const auto& q : outline(true))
			p.drawLine(q[0], q[1]);
		p.setPen(QPen(c, 2.2, mine ? Qt::SolidLine : Qt::DashLine));
		for (const auto& q : outline(false))
			p.drawLine(q[0], q[1]);
		const auto V = edgecore::vecApply(P, fit);
		for (size_t k = 0; k < V.size(); ++k)
		{
			const QPointF s = toScreen(V[k][0], V[k][1]);
			if (stretchy(k))
			{
				p.setPen(QPen(QColor(40, 40, 40), 1));
				p.setBrush(QColor(120, 220, 120));
				p.drawRect(QRectF(s.x() - 4.5, s.y() - 4.5, 9, 9));
			}
			else if (P.v[k].follow)
			{
				p.setPen(Qt::NoPen);
				p.setBrush(c);
				p.drawEllipse(s, 4.0, 4.0);
			}
			p.setBrush(Qt::NoBrush);
		}
		// the grip for turning
		const QPointF g = turnGrip();
		p.setPen(QPen(QColor(90, 200, 255), 2));
		p.setBrush(QColor(24, 26, 30));
		p.drawEllipse(g, 9.0, 9.0);
		p.setBrush(Qt::NoBrush);
		p.drawArc(QRectF(g.x() - 5, g.y() - 5, 10, 10), 40 * 16, 280 * 16);
	}

private:
	Grip m_grip = NONE;
	size_t m_vertex = 0;
	QPointF m_from;
	VecFit m_start;
};

unsigned heat(double t)
{
	const double r = std::clamp(1.5 - std::fabs(4 * t - 3), 0.0, 1.0), g = std::clamp(1.5 - std::fabs(4 * t - 2), 0.0, 1.0), b = std::clamp(1.5 - std::fabs(4 * t - 1), 0.0, 1.0);
	return (unsigned(r * 255) << 16) | (unsigned(g * 255) << 8) | unsigned(b * 255);
}
} // namespace

namespace handfit
{
bool run(QWidget* parent, const Input& in, Output& out)
{
	if (!in.src || in.P.v.size() < 2)
		return false;
	QDialog dlg(parent);
	dlg.setWindowTitle(QString::fromUtf8("Napasovať v reze – %1").arg(in.name));
	dlg.resize(980, 760);
	auto* v = new QVBoxLayout(&dlg);
	auto quiet = [](QWidget* w) { w->setFocusPolicy(Qt::NoFocus); }; // the arrows belong to the profile

	auto* view = new HandView;
	view->P = in.P;
	bool turned = false;
	const size_t nG = in.P.groups.size();

	// ---- where along the object
	auto* top = new QHBoxLayout;
	auto* back = new QPushButton(QString::fromUtf8("◀"));
	auto* on = new QPushButton(QString::fromUtf8("▶"));
	back->setToolTip(QString::fromUtf8("Rez o 25 cm späť (PageDown)"));
	on->setToolTip(QString::fromUtf8("Rez o 25 cm ďalej (PageUp)"));
	auto* slider = new QSlider(Qt::Horizontal);
	slider->setRange(int(std::floor(in.from * 100)), int(std::ceil(in.to * 100)));
	slider->setPageStep(100);
	auto* where = new QLabel;
	where->setMinimumWidth(190);
	for (QWidget* w : {static_cast<QWidget*>(back), static_cast<QWidget*>(on), static_cast<QWidget*>(slider)})
		quiet(w);
	back->setFixedWidth(40), on->setFixedWidth(40);
	top->addWidget(new QLabel(QString::fromUtf8("<b>Rez:</b>")));
	top->addWidget(back);
	top->addWidget(slider, 1);
	top->addWidget(on);
	top->addWidget(where);
	v->addLayout(top);
	v->addWidget(view, 1);

	// ---- the profile
	auto spin = [&](double lo, double hi, double st, int dec, const char* unit) {
		auto* s = new QDoubleSpinBox;
		s->setRange(lo, hi), s->setSingleStep(st), s->setDecimals(dec), s->setSuffix(QString::fromUtf8(unit));
		s->setFocusPolicy(Qt::ClickFocus);
		s->setKeyboardTracking(false);
		return s;
	};
	auto* rowA = new QHBoxLayout;
	auto* snap = new QPushButton(QString::fromUtf8("Pritiahnuť k bodom"));
	snap->setToolTip(QString::fromUtf8("Profil sa dotiahne na body, ktoré má do 3 cm od seba. Najprv ho teda polož približne."));
	auto* turn = new QPushButton(QString::fromUtf8("Otočiť zľava doprava"));
	turn->setToolTip(QString::fromUtf8("Zrkadlovo otočí profil (líce na druhú stranu)."));
	turn->setVisible(in.mayTurn);
	auto* rot = spin(-34, 34, 0.1, 1, "°");
	rot->setToolTip(QString::fromUtf8("Natočenie profilu (klávesy Q a E, alebo modrý krúžok nad profilom)"));
	auto* all = new QPushButton(QString::fromUtf8("Celý prvok"));
	all->setToolTip(QString::fromUtf8("Priblížiť pohľad na profil"));
	for (QPushButton* b : {snap, turn, all})
		quiet(b);
	rowA->addWidget(snap);
	rowA->addWidget(turn);
	rowA->addWidget(new QLabel(QString::fromUtf8("Natočenie:")));
	rowA->addWidget(rot);
	std::vector<std::array<QDoubleSpinBox*, 2>> dims(nG, {nullptr, nullptr});
	for (size_t g = 0; g < nG; ++g)
		for (int axis = 0; axis < 2; ++axis)
		{
			const auto& G = in.P.groups[g];
			const double lo = axis ? G.dyMin : G.dxMin, hi = axis ? G.dyMax : G.dxMax;
			if (hi - lo < 1e-6)
				continue;
			auto* s = spin(std::min(lo, -hi) * 100, std::max(hi, -lo) * 100, 0.5, 1, " cm");
			s->setToolTip(QString::fromUtf8("O koľko sa líši od nakresleného rozmeru. V reze: zelené štvorčeky."));
			QString nm = QString::fromStdString(G.name).replace('_', ' ');
			if (nm.isEmpty())
				nm = QString::fromUtf8("rozmer %1").arg(g + 1);
			rowA->addWidget(new QLabel(nm + (axis && G.dxMax - G.dxMin > 1e-6 ? QString::fromUtf8(" (hore):") : QStringLiteral(":"))));
			rowA->addWidget(s);
			dims[g][size_t(axis)] = s;
		}
	rowA->addStretch();
	rowA->addWidget(all);
	v->addLayout(rowA);
	auto* rowB = new QHBoxLayout;
	auto* thick = spin(1, 100, 5, 0, " cm");
	{
		QSettings s;
		thick->setValue(s.value("qSlamTraceV2/handThickness", 10.0).toDouble());
	}
	thick->setToolTip(QString::fromUtf8("Hrúbka zobrazeného rezu pozdĺž prvku. Pri riedkych bodoch ju zväčši."));
	auto* colour = new QComboBox;
	colour->addItem(QString::fromUtf8("výška"));
	colour->addItem(QString::fromUtf8("intenzita"));
	colour->addItem(QString::fromUtf8("RGB"));
	quiet(colour);
	auto* set = new QLabel;
	set->setTextFormat(Qt::RichText);
	auto* forget = new QPushButton(QString::fromUtf8("Zrušiť položenie tu"));
	forget->setToolTip(QString::fromUtf8("Tento rez sa nepoužije; profil sa v ňom ukáže podľa ostatných."));
	quiet(forget);
	rowB->addWidget(new QLabel(QString::fromUtf8("Hrúbka rezu:")));
	rowB->addWidget(thick);
	rowB->addWidget(new QLabel(QString::fromUtf8("Farba:")));
	rowB->addWidget(colour);
	rowB->addSpacing(12);
	rowB->addWidget(set, 1);
	rowB->addWidget(forget);
	v->addLayout(rowB);
	auto* help = new slamkit::win::Hint(QString::fromUtf8(
	    "Ťahaj profil myšou na body, modrý krúžok ho natočí, zelené štvorčeky menia rozmer. Šípky = posun o 1 mm (Shift 1 cm), Q / E = natočenie. "
	    "Koliesko = priblíženie, ťahanie mimo profilu = posun pohľadu. Stačí jeden rez; na dlhšom úseku alebo v oblúku polož profil aj v ďalšom. "
	    "Kde ho položíš, tam zostane, a ďalej sa sleduje to, ako prvok pri ňom v bodoch naozaj vyzerá."));
	help->setWordWrap(true);
	v->addWidget(help);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	slamkit::win::slovakButtons(bb, QString::fromUtf8("Sledovať odtiaľto"));
	v->addWidget(bb);
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);

	// ---- state: the profile placed at some distances (in cm); elsewhere where those put it
	std::map<int, VecFit> placed;
	int at = std::clamp(int(std::lround(in.start * 100)), slider->minimum(), slider->maximum());
	std::vector<edgecore::SectionPt> pts;
	auto expected = [&](int cm) {
		VecFit f = in.path(cm / 100.0).shape;
		if (turned)
			f = edgecore::vecFlip(f);
		f.gx.resize(nG, 0.0), f.gy.resize(nG, 0.0);
		f.da = f.db = 0;
		if (placed.empty())
			return f;
		auto hi = placed.lower_bound(cm);
		if (hi == placed.end())
			return std::prev(hi)->second;
		if (hi == placed.begin() || hi->first == cm)
			return hi->second;
		const auto lo = std::prev(hi);
		const double t = double(cm - lo->first) / double(hi->first - lo->first);
		VecFit g = lo->second;
		const VecFit& h = hi->second;
		g.da += t * (h.da - g.da), g.db += t * (h.db - g.db), g.rot += t * (h.rot - g.rot);
		for (size_t k = 0; k < nG; ++k)
			g.gx[k] += t * (h.gx[k] - g.gx[k]), g.gy[k] += t * (h.gy[k] - g.gy[k]);
		return g;
	};
	double ex0 = 1e300, ex1 = -1e300, ey0 = 1e300, ey1 = -1e300;
	auto extents = [&]() {
		ex0 = ey0 = 1e300, ex1 = ey1 = -1e300;
		for (const auto& q : view->P.v)
			ex0 = std::min(ex0, q.x), ex1 = std::max(ex1, q.x), ey0 = std::min(ey0, q.y), ey1 = std::max(ey1, q.y);
		for (const auto& q : view->P.ghost)
			ex0 = std::min(ex0, q[0]), ex1 = std::max(ex1, q[0]), ey0 = std::min(ey0, q[1]), ey1 = std::max(ey1, q[1]);
	};
	extents();
	const double half = std::max({std::fabs(ex0), std::fabs(ex1), std::fabs(ey0), std::fabs(ey1)}) * 1.3 + 0.5;
	bool filling = false;
	auto texts = [&]() {
		filling = true;
		rot->setValue(view->fit.rot / kDeg);
		for (size_t g = 0; g < nG; ++g)
			for (size_t axis = 0; axis < 2; ++axis)
				if (dims[g][axis])
					dims[g][axis]->setValue(100 * (axis ? view->fit.gy[g] : view->fit.gx[g]));
		filling = false;
		where->setText(QString::fromUtf8("<b>%1 m</b> %2").arg(at / 100.0, 0, 'f', 2).arg(in.zero));
		QStringList L;
		for (const auto& q : placed)
			L << QString("%1 m").arg(q.first / 100.0, 0, 'f', 2);
		QStringList before;
		for (const double m : in.marks)
			before << QString("%1 m").arg(m, 0, 'f', 2);
		set->setText(L.isEmpty() ? (before.isEmpty() ? QString::fromUtf8("Profil ešte nie je položený. Posuň ho na body.") : QString::fromUtf8("Skôr položený v: <b>%1</b>").arg(before.join(", "))) : QString::fromUtf8("Položený rukou v: <b>%1</b>").arg(L.join(", ")));
		forget->setEnabled(placed.count(at) > 0);
		view->mine = placed.count(at) > 0;
	};
	auto colours = [&]() {
		std::vector<ProfileView::Pt> P;
		P.reserve(pts.size());
		float lo = 1e30f, hi = -1e30f;
		const int by = colour->currentIndex();
		for (const auto& q : pts)
		{
			const float t = by == 1 ? q.i : q.b;
			lo = std::min(lo, t), hi = std::max(hi, t);
		}
		for (const auto& q : pts)
		{
			const double t = hi > lo ? std::clamp(double((by == 1 ? q.i : q.b) - lo) / double(hi - lo), 0.0, 1.0) : 0.5;
			const unsigned g = unsigned(70 + 185 * t);
			P.push_back({q.a, q.b, by == 2 ? (unsigned(q.r) << 16) | (unsigned(q.g) << 8) | unsigned(q.b2) : by == 1 ? (g << 16) | (g << 8) | g : heat(t)});
		}
		view->setPoints(std::move(P), false);
	};
	auto show = [&]() {
		const v2::HandPlace C = in.path(at / 100.0);
		pts = edgecore::sectionPoints(*in.src, C.pos, C.dir, half, 0.005 * thick->value());
		view->fit = expected(at);
		colours();
		texts();
		view->update();
	};
	auto look = [&]() {
		const double m = std::max(0.08, 0.25 * std::max(ex1 - ex0, ey1 - ey0));
		view->showPart(QRectF(QPointF(view->fit.da + ex0 - m, view->fit.db + ey0 - m), QPointF(view->fit.da + ex1 + m, view->fit.db + ey1 + 1.6 * m)));
	};
	auto go = [&](int cm) {
		at = std::clamp(cm, slider->minimum(), slider->maximum());
		slider->blockSignals(true);
		slider->setValue(at);
		slider->blockSignals(false);
		show();
	};
	view->changed = [&]() {
		placed[at] = view->fit;
		texts();
	};
	view->step = [&](int d) { go(at + 25 * d); };
	QObject::connect(back, &QPushButton::clicked, &dlg, [&] { go(at - 25); });
	QObject::connect(on, &QPushButton::clicked, &dlg, [&] { go(at + 25); });
	back->setAutoRepeat(true), on->setAutoRepeat(true);
	QObject::connect(slider, &QSlider::valueChanged, &dlg, [&](int x) { go(x); });
	QObject::connect(snap, &QPushButton::clicked, &dlg, [&] {
		VecFit f = view->fit;
		if (edgecore::snapToPoints(pts, view->P, f))
			view->fit = f, view->changed(), view->update();
		else
			set->setText(QString::fromUtf8("<font color='#c03030'>Pri profile je málo bodov.</font> Polož ho bližšie k nim, alebo zväčši hrúbku rezu."));
	});
	QObject::connect(turn, &QPushButton::clicked, &dlg, [&] {
		turned = !turned;
		view->P = view->P.mirrored();
		for (auto& q : placed)
		{
			const double a = q.second.da;
			q.second = edgecore::vecFlip(q.second);
			q.second.da = a;
		}
		extents();
		show();
	});
	QObject::connect(rot, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, [&](double x) {
		if (!filling)
			view->fit.rot = x * kDeg, view->changed(), view->update();
	});
	for (size_t g = 0; g < nG; ++g)
		for (size_t axis = 0; axis < 2; ++axis)
			if (dims[g][axis])
				QObject::connect(dims[g][axis], QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, [&, g, axis](double x) {
					if (filling)
						return;
					const auto& G = view->P.groups[g];
					(axis ? view->fit.gy[g] : view->fit.gx[g]) = axis ? std::clamp(x / 100, G.dyMin, G.dyMax) : std::clamp(x / 100, G.dxMin, G.dxMax);
					view->changed();
					view->update();
				});
	QObject::connect(all, &QPushButton::clicked, &dlg, [&] { look(); });
	QObject::connect(thick, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, [&](double) { show(); });
	QObject::connect(colour, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { colours(); });
	QObject::connect(forget, &QPushButton::clicked, &dlg, [&] {
		placed.erase(at);
		show();
	});
	go(at);
	look();
	view->setFocus();
	const bool ok = dlg.exec() == QDialog::Accepted;
	QSettings().setValue("qSlamTraceV2/handThickness", thick->value());
	if (!ok)
		return false;
	if (placed.empty()) // looked at and found right as it is
		placed[at] = view->fit;
	out.turned = turned;
	out.places.clear();
	for (const auto& q : placed)
	{
		v2::HandPlace H = in.path(q.first / 100.0);
		edgecore::Vertex h, up;
		edgecore::sectionFrame(H.dir, h, up);
		for (size_t k = 0; k < 3; ++k)
			H.pos[k] += h[k] * q.second.da + up[k] * q.second.db;
		H.shape = q.second;
		H.shape.da = H.shape.db = 0;
		H.shape.ok = true;
		out.places.push_back(H);
	}
	return true;
}
} // namespace handfit
