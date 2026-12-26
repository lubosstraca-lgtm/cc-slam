#include "MarkEditor.h"

#include <ccGLWindowInterface.h>

#include <QEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPointer>
#include <QTimer>
#include <QWheelEvent>
#include <QWidget>

#include <algorithm>
#include <cmath>

namespace
{
constexpr double kPi = 3.14159265358979323846;
using V3 = std::array<double, 3>;
V3 plus(const V3& a, const V3& b, double k)
{
	return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]};
}
double dot(const V3& a, const V3& b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
} // namespace

//! painted over the 3D view, lets the mouse through
class MarkEditor::Over : public QWidget
{
public:
	Over(QWidget* view, MarkEditor* e)
	    : QWidget(view)
	    , m_e(e)
	{
		setAttribute(Qt::WA_TransparentForMouseEvents);
		setAttribute(Qt::WA_NoSystemBackground);
		setFocusPolicy(Qt::NoFocus);
		resize(view->size());
	}
	//! the camera has moved since the last painting
	bool moved() const
	{
		ccGLCameraParameters c;
		m_e->m_win->getGLCameraParameters(c);
		return !std::equal(c.modelViewMat.data(), c.modelViewMat.data() + 16, m_cam.modelViewMat.data()) ||
		       !std::equal(c.projectionMat.data(), c.projectionMat.data() + 16, m_cam.projectionMat.data());
	}

protected:
	void paintEvent(QPaintEvent*) override
	{
		QPainter p(this);
		p.setRenderHint(QPainter::Antialiasing);
		m_e->m_win->getGLCameraParameters(m_cam);
		if (m_e->m_on)
		{
			auto draw = [&](const std::vector<Line>& lines, const QColor& color, double width) {
				for (const Line& l : lines)
					for (size_t i = 1; i < l.size(); ++i)
					{
						QPointF a, b;
						if (!m_e->onScreen(l[i - 1], a) || !m_e->onScreen(l[i], b))
							continue;
						p.setPen(QPen(QColor(0, 0, 0, 140), width + 2));
						p.drawLine(a, b);
						p.setPen(QPen(color, width));
						p.drawLine(a, b);
					}
			};
			draw(m_e->wires(), QColor(0, 220, 255), 1.8);
			draw(m_e->m_figure, QColor(255, 235, 60), 2.4);
			if (m_e->m_mode == M_HANDLES)
				for (const Handle& h : m_e->handles())
				{
					QPointF a;
					if (!m_e->onScreen(h.at, a))
						continue;
					const bool hot = m_e->m_grab.what == h.what || (m_e->m_grab.what == H_NONE && m_e->m_hover == h.what && m_e->m_hoverAt == h.at);
					const double r = hot ? 7.5 : 5.5;
					p.setPen(QPen(QColor(0, 0, 0, 220), 1.5));
					p.setBrush(hot ? QColor(255, 140, 0) : h.what == H_MOVE ? QColor(255, 255, 255) : QColor(255, 235, 60));
					if (h.what == H_MOVE || h.what == H_TURN)
						p.drawEllipse(a, r + 1, r + 1);
					else
						p.drawRect(QRectF(a.x() - r, a.y() - r, 2 * r, 2 * r));
					if (h.what == H_MOVE)
						p.drawLine(a - QPointF(4, 0), a + QPointF(4, 0)), p.drawLine(a - QPointF(0, 4), a + QPointF(0, 4));
				}
		}
		const QColor c = m_e->m_mode == M_ADD ? QColor(60, 220, 90) : QColor(235, 80, 70);
		p.setBrush(Qt::NoBrush);
		if (!m_e->m_path.empty())
		{
			QPainterPath q(m_e->m_path.front());
			for (const QPointF& v : m_e->m_path)
				q.lineTo(v);
			q.lineTo(m_e->m_path.back() + QPointF(0.1, 0));
			QColor t = c;
			t.setAlpha(110);
			p.strokePath(q, QPen(t, m_e->m_brush, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
		}
		if (m_e->m_cursorOn && m_e->m_on && m_e->m_mode != M_HANDLES)
		{
			p.setPen(QPen(QColor(0, 0, 0, 130), 3.5));
			p.drawEllipse(m_e->m_cursor, 0.5 * m_e->m_brush, 0.5 * m_e->m_brush);
			p.setPen(QPen(c, 1.8));
			p.drawEllipse(m_e->m_cursor, 0.5 * m_e->m_brush, 0.5 * m_e->m_brush);
		}
	}

private:
	MarkEditor* m_e;
	ccGLCameraParameters m_cam;
};

MarkEditor::MarkEditor(QObject* parent)
    : QObject(parent)
{
}

MarkEditor::~MarkEditor()
{
	attach(nullptr);
}

void MarkEditor::attach(ccGLWindowInterface* win)
{
	if (m_view)
	{
		m_view->removeEventFilter(this);
		m_view->unsetCursor();
	}
	delete m_over;
	m_over = nullptr, m_view = nullptr, m_win = win;
	m_grab.what = m_hover = H_NONE, m_painting = false, m_path.clear();
	if (!win)
		return;
	m_view = win->asWidget();
	if (!m_view)
	{
		m_win = nullptr;
		return;
	}
	m_view->installEventFilter(this);
	m_view->setMouseTracking(true);
	m_over = new Over(m_view, this);
	m_over->show();
}

void MarkEditor::refresh()
{
	if (m_over)
		m_over->update();
}

void MarkEditor::show(const patfind::Region* region, const std::vector<Line>& figure)
{
	m_on = region != nullptr;
	if (region)
		m_region = *region;
	m_figure = figure;
	if (!m_on)
	{
		m_grab.what = m_hover = H_NONE, m_painting = false, m_path.clear();
		if (m_view)
			m_view->unsetCursor();
	}
	refresh();
}

void MarkEditor::setMode(int mode)
{
	m_mode = mode;
	m_hover = m_grab.what = H_NONE, m_painting = false, m_path.clear();
	if (m_view)
		m_view->unsetCursor();
	refresh();
}

void MarkEditor::setBrush(double d)
{
	m_brush = std::max(6.0, std::min(160.0, d));
	refresh();
}

// ------------------------------------------------------------------------------------------- the geometry

void MarkEditor::frame(V3& a, V3& b) const
{
	const patfind::Region& R = m_region;
	const double c = std::cos(R.box ? R.dir : 0), s = std::sin(R.box ? R.dir : 0);
	V3 u{1, 0, 0}, v{0, 1, 0};
	if (R.kind == patfind::KIND_WALL)
	{
		const double l = std::hypot(R.out[0], R.out[1]);
		u = {-R.out[1] / l, R.out[0] / l, 0};
		v = {R.out[1] * u[2] - R.out[2] * u[1], R.out[2] * u[0] - R.out[0] * u[2], R.out[0] * u[1] - R.out[1] * u[0]};
	}
	for (size_t k = 0; k < 3; ++k)
		a[k] = c * u[k] + s * v[k], b[k] = -s * u[k] + c * v[k];
}

std::vector<MarkEditor::Handle> MarkEditor::handles() const
{
	const patfind::Region& R = m_region;
	V3 a, b;
	frame(a, b);
	const bool shape = R.kind == patfind::KIND_SHAPE;
	const V3 m{R.x, R.y, shape ? 0.5 * (R.z0 + R.z1) : R.ground}, up{0, 0, 1};
	std::vector<Handle> H;
	H.push_back({H_MOVE, m, {0, 0, 0}});
	auto back = [](const V3& v) { return V3{-v[0], -v[1], -v[2]}; };
	if (R.box)
	{
		H.push_back({H_LENGTH_MORE, plus(m, a, 0.5 * R.length), a}), H.push_back({H_LENGTH_LESS, plus(m, a, -0.5 * R.length), back(a)});
		H.push_back({H_WIDTH_MORE, plus(m, b, 0.5 * R.width), b}), H.push_back({H_WIDTH_LESS, plus(m, b, -0.5 * R.width), back(b)});
		if (R.kind != patfind::KIND_WALL)
			H.push_back({H_TURN, plus(m, a, 0.5 * R.length + std::max(0.12, 0.3 * std::max(R.length, R.width))), {0, 0, 0}});
	}
	else
		for (int k = 0; k < 4; ++k)
		{
			const V3 d = k == 0 ? a : k == 1 ? b : k == 2 ? back(a) : back(b);
			H.push_back({H_RADIUS, plus(m, d, R.radius), d});
		}
	if (shape)
		H.push_back({H_TOP, {R.x, R.y, R.z1}, up}), H.push_back({H_BOTTOM, {R.x, R.y, R.z0}, up});
	return H;
}

std::vector<MarkEditor::Line> MarkEditor::wires() const
{
	const patfind::Region& R = m_region;
	V3 a, b;
	frame(a, b);
	const bool shape = R.kind == patfind::KIND_SHAPE;
	std::vector<Line> out;
	auto ring = [&](double z) {
		const V3 m{R.x, R.y, z};
		Line L;
		if (R.box)
			for (int k = 0; k <= 4; ++k)
				L.push_back(plus(plus(m, a, (k % 4 == 0 || k == 3 ? -0.5 : 0.5) * R.length), b, (k % 4 < 2 ? -0.5 : 0.5) * R.width));
		else
			for (int k = 0; k <= 48; ++k)
				L.push_back(plus(plus(m, a, R.radius * std::cos(k * kPi / 24)), b, R.radius * std::sin(k * kPi / 24)));
		return L;
	};
	if (!shape)
	{
		out.push_back(ring(R.ground));
		return out;
	}
	out.push_back(ring(R.z0)), out.push_back(ring(R.z1));
	const Line low = out[0], top = out[1];
	for (size_t k = 0; k < 4; ++k)
	{
		const size_t i = R.box ? k : 12 * k;
		out.push_back({low[i], top[i]});
	}
	return out;
}

bool MarkEditor::onScreen(const V3& v, QPointF& p) const
{
	ccGLCameraParameters cam;
	m_win->getGLCameraParameters(cam);
	CCVector3d o;
	if (!cam.project(CCVector3d(v[0], v[1], v[2]), o) || o.z < 0 || o.z > 1)
		return false;
	const double r = m_win->getDevicePixelRatio();
	p = QPointF(o.x / r, (m_win->glHeight() - 1 - o.y) / r);
	return true;
}

bool MarkEditor::ray(const QPointF& p, double from[3], double dir[3]) const
{
	ccGLCameraParameters cam;
	m_win->getGLCameraParameters(cam);
	const double r = m_win->getDevicePixelRatio(), x = p.x() * r, y = m_win->glHeight() - 1 - p.y() * r;
	CCVector3d a, b;
	if (!cam.unproject(CCVector3d(x, y, 0.0), a) || !cam.unproject(CCVector3d(x, y, 1.0), b))
		return false;
	CCVector3d d = b - a;
	d.normalize();
	for (unsigned k = 0; k < 3; ++k)
		from[k] = a.u[k], dir[k] = d.u[k];
	return true;
}

int MarkEditor::hit(const QPointF& p, Handle& best) const
{
	double least = 13;
	int what = H_NONE;
	for (const Handle& h : handles())
	{
		QPointF a;
		if (!onScreen(h.at, a))
			continue;
		// looked at along its axis a handle cannot be pulled
		if (dot(h.axis, h.axis) > 0)
		{
			QPointF b;
			if (!onScreen(plus(h.at, h.axis, std::max(0.1, 0.5 * m_region.radius)), b) || std::hypot(a.x() - b.x(), a.y() - b.y()) < 4)
				continue;
		}
		const double d = std::hypot(a.x() - p.x(), a.y() - p.y()) + (h.what == H_MOVE ? 1.5 : 0);
		if (d < least)
			least = d, best = h, what = h.what;
	}
	return what;
}

void MarkEditor::drag(const QPointF& p)
{
	double o[3], d[3], o0[3], d0[3];
	if (!ray(p, o, d) || !ray(m_from, o0, d0))
		return;
	const patfind::Region& S = m_start;
	patfind::Region R = S;
	const V3 view{d[0], d[1], d[2]}, view0{d0[0], d0[1], d0[2]}, eye{o[0], o[1], o[2]}, eye0{o0[0], o0[1], o0[2]};
	const Handle& h = m_grab;
	if (h.what == H_MOVE || h.what == H_TURN)
	{
		// in the plane of the mark; looked at from the side, a standing object is moved to the sides only
		V3 n{0, 0, 1};
		if (S.kind == patfind::KIND_WALL)
			n = {S.out[0], S.out[1], S.out[2]};
		else if (std::fabs(view0[2]) < 0.35)
		{
			const double l = std::hypot(view0[0], view0[1]);
			n = {view0[0] / l, view0[1] / l, 0};
			if (h.what == H_TURN)
				return;
		}
		const double k = dot(view, n), k0 = dot(view0, n);
		if (std::fabs(k) < 0.05 || std::fabs(k0) < 0.05)
			return;
		const V3 q = plus(eye, view, (dot(h.at, n) - dot(eye, n)) / k), q0 = plus(eye0, view0, (dot(h.at, n) - dot(eye0, n)) / k0);
		if (h.what == H_TURN)
			R.dir = std::remainder(S.dir + std::atan2(q[1] - S.y, q[0] - S.x) - std::atan2(q0[1] - S.y, q0[0] - S.x), 2 * kPi);
		else
		{
			R.x += q[0] - q0[0], R.y += q[1] - q0[1];
			if (S.kind == patfind::KIND_WALL)
				R.ground = R.z0 = R.z1 = S.ground + q[2] - q0[2];
		}
	}
	else
	{
		// the place on the axis nearest to the ray
		auto along = [&](const V3& e, const V3& v) {
			const V3 w = plus(h.at, e, -1);
			const double b = dot(h.axis, v), den = 1 - b * b;
			return den < 1e-3 ? 0.0 : (b * dot(w, v) - dot(w, h.axis)) / den;
		};
		const double by = along(eye, view) - along(eye0, view0);
		const double least = 0.03;
		auto side = [&](double size, bool length) {
			const double now = std::max(least, size + by), move = 0.5 * (now - size);
			R.x += move * h.axis[0], R.y += move * h.axis[1];
			if (S.kind == patfind::KIND_WALL)
				R.ground = R.z0 = R.z1 = S.ground + move * h.axis[2];
			R.setBox(length ? now : S.length, length ? S.width : now, S.dir);
		};
		switch (h.what)
		{
		case H_LENGTH_MORE:
		case H_LENGTH_LESS:
			side(S.length, true);
			break;
		case H_WIDTH_MORE:
		case H_WIDTH_LESS:
			side(S.width, false);
			break;
		case H_RADIUS:
			R.radius = std::max(least, S.radius + by);
			break;
		case H_TOP:
			R.z1 = std::max(S.z0 + 0.05, S.z1 + by);
			break;
		case H_BOTTOM:
			R.z0 = std::min(S.z1 - 0.05, S.z0 + by);
			break;
		default:
			break;
		}
	}
	m_region = R;
	m_figure.clear(); // measured again when the button is released
	refresh();
	if (onChange)
		onChange(m_region, false);
}

// ------------------------------------------------------------------------------------------- the mouse

bool MarkEditor::eventFilter(QObject* obj, QEvent* e)
{
	if (obj != m_view || !m_over)
		return QObject::eventFilter(obj, e);
	switch (e->type())
	{
	case QEvent::Resize:
		m_over->resize(m_view->size());
		break;
	case QEvent::Leave:
		m_cursorOn = false;
		refresh();
		break;
	case QEvent::Wheel:
		if (m_on && m_mode != M_HANDLES && (static_cast<QWheelEvent*>(e)->modifiers() & Qt::ShiftModifier))
		{
			const QPoint d = static_cast<QWheelEvent*>(e)->angleDelta();
			setBrush(m_brush * (d.y() + d.x() > 0 ? 1.15 : 1 / 1.15));
			if (onBrush)
				onBrush(m_brush);
			return true;
		}
		if (m_painting || m_grab.what != H_NONE)
			return true;
		break;
	case QEvent::Paint:
		if (m_on && m_over->moved())
			QTimer::singleShot(0, m_over, [this] { refresh(); });
		break;
	case QEvent::MouseButtonPress:
	case QEvent::MouseButtonRelease:
	case QEvent::MouseButtonDblClick:
	case QEvent::MouseMove:
		return mouse(static_cast<QMouseEvent*>(e));
	default:
		break;
	}
	return false;
}

bool MarkEditor::mouse(QMouseEvent* m)
{
	if (!m_on || (paused && paused()))
		return false;
	const QPointF p(m->pos());
	const bool left = m->button() == Qt::LeftButton, turning = m->modifiers() & Qt::ControlModifier;
	if (m_grab.what != H_NONE)
	{
		if (m->type() == QEvent::MouseMove && (m->buttons() & Qt::LeftButton))
			drag(p);
		else if ((m->type() == QEvent::MouseButtonRelease && left) || m->type() == QEvent::MouseMove)
		{
			// released (perhaps outside of the window)
			const bool moved = (p - m_from).manhattanLength() > 1;
			m_grab.what = H_NONE;
			refresh();
			if (moved && onChange)
			{
				const QPointer<MarkEditor> self(this);
				const patfind::Region R = m_region;
				QTimer::singleShot(0, this, [self, R] {
					if (self && self->onChange)
						self->onChange(R, true);
				});
			}
		}
		return true;
	}
	if (m_painting)
	{
		if (m->type() == QEvent::MouseMove && (m->buttons() & Qt::LeftButton))
		{
			m_cursor = p;
			if ((p - m_path.back()).manhattanLength() >= 2)
				m_path.push_back(p);
		}
		else if (m->type() == QEvent::MouseButtonRelease && left)
		{
			m_painting = false;
			const std::vector<QPointF> path = m_path;
			m_path.clear();
			QTimer::singleShot(0, this, [this, path] {
				if (onStroke)
					onStroke(path);
			});
		}
		else if (m->type() == QEvent::MouseMove)
			m_painting = false, m_path.clear(); // released outside of the window
		refresh();
		return true;
	}
	if (m_mode != M_HANDLES)
	{
		m_cursor = p, m_cursorOn = !turning && m->buttons() == Qt::NoButton;
		refresh();
		if (left && !turning && (m->type() == QEvent::MouseButtonPress || m->type() == QEvent::MouseButtonDblClick))
		{
			m_painting = true, m_path = {p};
			return true;
		}
		return false; // with Ctrl or another button the view is turned as always
	}
	if (m->type() == QEvent::MouseMove && m->buttons() == Qt::NoButton)
	{
		Handle h{H_NONE, {0, 0, 0}, {0, 0, 0}};
		const int what = hit(p, h);
		if (what != m_hover || (what != H_NONE && h.at != m_hoverAt))
		{
			m_hover = what, m_hoverAt = h.at;
			if (what == H_NONE)
				m_view->unsetCursor();
			else
				m_view->setCursor(what == H_MOVE ? Qt::SizeAllCursor : Qt::PointingHandCursor);
			refresh();
		}
		return false;
	}
	if (left && !turning && (m->type() == QEvent::MouseButtonPress || m->type() == QEvent::MouseButtonDblClick))
	{
		Handle h{H_NONE, {0, 0, 0}, {0, 0, 0}};
		if (hit(p, h) == H_NONE)
			return false;
		m_grab = h, m_from = p, m_start = m_region;
		refresh();
		return true;
	}
	return false;
}
