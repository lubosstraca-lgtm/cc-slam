#include "ProfileView.h"

#include <QImage>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>
#include <QtGlobal>

namespace
{
//! mouse position: QMouseEvent::position() in Qt 6, pos() in Qt 5
inline QPointF mousePos(const QMouseEvent* e)
{
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
	return e->position();
#else
	return QPointF(e->pos());
#endif
}
} // namespace

#include <algorithm>
#include <cmath>
#include <cstdlib>

ProfileView::ProfileView(QWidget* parent)
    : QWidget(parent)
{
	setMouseTracking(true);
	setMinimumSize(400, 260);
	setFocusPolicy(Qt::StrongFocus);
	setCursor(Qt::CrossCursor);
}

void ProfileView::setPoints(std::vector<Pt> pts, bool refit)
{
	m_pts = std::move(pts);
	double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
	for (const Pt& p : m_pts)
	{
		lo[0] = std::min(lo[0], double(p.u)), hi[0] = std::max(hi[0], double(p.u));
		lo[1] = std::min(lo[1], double(p.v)), hi[1] = std::max(hi[1], double(p.v));
	}
	m_layer = QImage(); // drawn again
	m_extent = m_pts.empty() ? QRectF(-1, -1, 2, 2) : QRectF(QPointF(lo[0], lo[1]), QPointF(hi[0], hi[1]));
	if (refit)
		fit();
	update();
}

void ProfileView::fit()
{
	QRectF r = m_part.isNull() ? m_extent : m_part;
	if (!box.isNull())
		r = r.united(box);
	if (r.width() <= 0 || r.height() <= 0)
		r.adjust(-0.5, -0.5, 0.5, 0.5);
	if (width() < 10 || height() < 10)
	{
		m_fitPending = true;
		return;
	}
	m_fitPending = false;
	m_fitted = true;
	m_scale = 0.92 * std::min(double(width()) / r.width(), double(height()) / r.height());
	m_centre = r.center();
	update();
}

void ProfileView::showPart(const QRectF& r)
{
	m_part = r;
	fit();
}

QPointF ProfileView::toScreen(double u, double v) const
{
	return QPointF(width() / 2.0 + (u - m_centre.x()) * m_scale, height() / 2.0 - (v - m_centre.y()) * m_scale);
}

QPointF ProfileView::toWorld(const QPointF& s) const
{
	return QPointF(m_centre.x() + (s.x() - width() / 2.0) / m_scale, m_centre.y() - (s.y() - height() / 2.0) / m_scale);
}

bool ProfileView::nearestPoint(double u, double v, double px, QPointF& out) const
{
	const double r = px / m_scale;
	double best = r * r;
	bool found = false;
	for (const Pt& p : m_pts)
	{
		const double du = p.u - u, dv = p.v - v;
		const double d = du * du + dv * dv;
		if (d <= best)
			best = d, out = QPointF(p.u, p.v), found = true;
	}
	return found;
}

void ProfileView::resizeEvent(QResizeEvent*)
{
	if (m_fitPending || m_fitted) // the window got its size: the whole again, unless the user has moved the view
		fit();
}

void ProfileView::drawLayer(double g)
{
	const int W = width(), H = height();
	QImage img(W, H, QImage::Format_RGB32);
	img.fill(QColor(24, 26, 30));
	{
		QPainter gp(&img);
		gp.setPen(QColor(48, 52, 60));
		const QPointF w0 = toWorld(QPointF(0, H)), w1 = toWorld(QPointF(W, 0));
		for (double u = std::floor(w0.x() / g) * g; u <= w1.x(); u += g)
		{
			const double x = toScreen(u, 0).x();
			gp.drawLine(QPointF(x, 0), QPointF(x, H));
		}
		for (double v = std::floor(w0.y() / g) * g; v <= w1.y(); v += g)
		{
			const double y = toScreen(0, v).y();
			gp.drawLine(QPointF(0, y), QPointF(W, y));
		}
	}
	// points (2 x 2 px, or 1 px when zoomed out)
	const int ps = m_scale > (fatPoints ? 100 : 300) ? 2 : 1;
	auto* bits = reinterpret_cast<uint32_t*>(img.bits());
	const int stride = int(img.bytesPerLine() / 4);
	for (const Pt& p : m_pts)
	{
		const QPointF s = toScreen(p.u, p.v);
		const int x = int(s.x()), y = int(s.y());
		if (x < 0 || y < 0 || x + ps > W || y + ps > H)
			continue;
		const uint32_t c = 0xFF000000u | p.rgb;
		for (int dy = 0; dy < ps; ++dy)
			for (int dx = 0; dx < ps; ++dx)
				bits[size_t(y + dy) * size_t(stride) + size_t(x + dx)] = c;
	}
	m_layer = std::move(img);
	m_layerCentre = m_centre;
	m_layerScale = m_scale;
}

void ProfileView::paintEvent(QPaintEvent*)
{
	const int W = width(), H = height();
	// grid: 1-2-5 spacing, at least 40 px
	double g = 1e-3;
	for (double f : {1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0, 10000.0, 20000.0, 50000.0})
		if (1e-3 * f * m_scale >= 40)
		{
			g = 1e-3 * f;
			break;
		}
	if (m_layer.size() != QSize(W, H) || m_layerCentre != m_centre || m_layerScale != m_scale)
		drawLayer(g);

	QPainter p(this);
	p.drawImage(0, 0, m_layer);
	p.setRenderHint(QPainter::Antialiasing, true);
	// labels of the grid
	{
		p.setPen(QColor(130, 136, 150));
		QFont f = p.font();
		f.setPointSizeF(f.pointSizeF() * 0.85);
		p.setFont(f);
		const QPointF w0 = toWorld(QPointF(0, H)), w1 = toWorld(QPointF(W, 0));
		const int dec = g >= 1 ? 0 : (g >= 0.1 ? 1 : (g >= 0.01 ? 2 : 3));
		for (double u = std::floor(w0.x() / g) * g; u <= w1.x(); u += g)
			p.drawText(QPointF(toScreen(u, 0).x() + 2, H - 4), QString::number(std::fabs(u) < 1e-9 ? 0.0 : u, 'f', dec));
		for (double v = std::floor(w0.y() / g) * g; v <= w1.y(); v += g)
			p.drawText(QPointF(3, toScreen(0, v).y() - 2), QString::number(m_vLabel ? m_vLabel(v) : (std::fabs(v) < 1e-9 ? 0.0 : v), 'f', std::max(dec, m_vLabel ? 2 : dec)));
	}
	if (!box.isNull())
	{
		p.setPen(QPen(QColor(90, 160, 255, 160), 1, Qt::DashLine));
		p.setBrush(Qt::NoBrush);
		p.drawRect(QRectF(toScreen(box.left(), box.bottom()), toScreen(box.right(), box.top())));
	}
	for (const Rect& q : rects)
	{
		const QRectF s(toScreen(q.r.left(), q.r.bottom()), toScreen(q.r.right(), q.r.top()));
		const QColor c = q.draft ? QColor(255, 170, 0) : q.selected ? QColor(255, 235, 60) : QColor(0, 220, 230);
		p.setPen(QPen(c, q.selected ? 2.5 : 2));
		p.setBrush(QColor(c.red(), c.green(), c.blue(), q.selected ? 40 : 22));
		p.drawRect(s);
		p.setBrush(Qt::NoBrush);
		if (q.selected && !q.draft)
		{
			p.setBrush(c);
			p.setPen(QPen(QColor(20, 20, 20), 1));
			for (const QPointF& k : {s.topLeft(), s.topRight(), s.bottomLeft(), s.bottomRight()})
				p.drawRect(QRectF(k.x() - 5, k.y() - 5, 10, 10));
			p.setBrush(Qt::NoBrush);
		}
		if (!q.label.isEmpty())
		{
			// inside when it fits, otherwise above
			const QRectF need = p.fontMetrics().boundingRect(QRect(0, 0, 400, 100), Qt::AlignCenter, q.label);
			QRectF at = s;
			if (need.width() + 8 > s.width() || need.height() + 6 > s.height())
				at = QRectF(s.center().x() - need.width() / 2 - 4, s.top() - need.height() - 6, need.width() + 8, need.height() + 4);
			const QRectF back(at.center().x() - need.width() / 2 - 4, at.center().y() - need.height() / 2 - 2, need.width() + 8, need.height() + 4);
			p.fillRect(back, QColor(20, 22, 26, 200));
			p.setPen(c);
			p.drawText(at, Qt::AlignCenter, q.label);
		}
	}
	auto drawPoly = [&](const std::vector<QPointF>& L, const QColor& c) {
		if (L.empty())
			return;
		p.setPen(QPen(c, 2));
		QPainterPath path(toScreen(L[0].x(), L[0].y()));
		for (size_t i = 1; i < L.size(); ++i)
			path.lineTo(toScreen(L[i].x(), L[i].y()));
		p.drawPath(path);
		p.setBrush(c);
		for (const QPointF& q : L)
			p.drawEllipse(toScreen(q.x(), q.y()), 3, 3);
		p.setBrush(Qt::NoBrush);
	};
	for (const auto& L : polylines)
		drawPoly(L, QColor(0, 200, 255));
	drawPoly(current, QColor(255, 170, 0));
	if (!measure.empty())
	{
		drawPoly(measure, QColor(255, 255, 0));
		if (measure.size() == 2)
		{
			const double du = measure[1].x() - measure[0].x(), dv = measure[1].y() - measure[0].y();
			const QString t = QString::fromUtf8("Δ vodor. %1 m   Δ výška %2 m   dĺžka %3 m   sklon %4 %")
			                      .arg(std::fabs(du), 0, 'f', 3)
			                      .arg(dv, 0, 'f', 3)
			                      .arg(std::hypot(du, dv), 0, 'f', 3)
			                      .arg(std::fabs(du) > 1e-9 ? 100.0 * dv / std::fabs(du) : 0.0, 0, 'f', 1);
			const QPointF m = toScreen(0.5 * (measure[0].x() + measure[1].x()), 0.5 * (measure[0].y() + measure[1].y()));
			p.setPen(Qt::black);
			p.drawText(m + QPointF(9, -7), t);
			p.setPen(QColor(255, 255, 120));
			p.drawText(m + QPointF(8, -8), t);
		}
	}
	for (size_t i = 0; i < markers.size(); ++i)
	{
		const QPointF s = toScreen(markers[i].x(), markers[i].y());
		p.setPen(QPen(QColor(255, 60, 60), 2));
		p.drawLine(s + QPointF(-7, 0), s + QPointF(7, 0));
		p.drawLine(s + QPointF(0, -7), s + QPointF(0, 7));
		p.drawEllipse(s, 5, 5);
		p.drawText(s + QPointF(8, -6), QString::number(i + 1));
	}
	// scale bar + cursor position + hud
	p.setPen(QColor(220, 220, 220));
	if (m_mouseIn)
		p.drawText(QPointF(8, H - 22), QString("u %1 m   v %2").arg(m_mouseWorld.x(), 0, 'f', 3).arg(m_vLabel ? m_vLabel(m_mouseWorld.y()) : m_mouseWorld.y(), 0, 'f', 3));
	{
		const double barM = g, barPx = g * m_scale;
		const QPointF a(W - 20 - barPx, H - 14), b(W - 20, H - 14);
		p.setPen(QPen(QColor(230, 230, 230), 2));
		p.drawLine(a, b);
		p.drawText(QPointF(a.x(), a.y() - 4), barM >= 1 ? QString("%1 m").arg(barM) : QString("%1 cm").arg(barM * 100.0));
	}
	if (!hud.isEmpty())
	{
		p.setPen(QColor(235, 235, 235));
		p.drawText(QRectF(8, 6, W - 16, 60), Qt::AlignLeft | Qt::AlignTop | Qt::TextWordWrap, hud);
	}
}

void ProfileView::wheelEvent(QWheelEvent* e)
{
	const QPointF pos = e->position();
	const QPointF before = toWorld(pos);
	const double f = std::pow(1.0015, e->angleDelta().y());
	m_scale = std::max(0.5, std::min(1e5, m_scale * f));
	const QPointF after = toWorld(pos);
	m_centre += before - after;
	m_fitted = false;
	update();
}

void ProfileView::mousePressEvent(QMouseEvent* e)
{
	m_press = e->pos();
	m_pressCentre = m_centre;
	m_dragging = false;
	m_button = e->button();
	const QPointF w = toWorld(mousePos(e));
	m_callerDrag = m_button == Qt::LeftButton && onPress && onPress(w.x(), w.y());
}

void ProfileView::mouseMoveEvent(QMouseEvent* e)
{
	m_mouseWorld = toWorld(mousePos(e));
	m_mouseIn = true;
	if (m_button != Qt::NoButton)
	{
		const QPoint d = e->pos() - m_press;
		if (!m_dragging && (std::abs(d.x()) + std::abs(d.y()) > 4))
			m_dragging = true;
		if (m_dragging && m_callerDrag)
		{
			if (onDrag)
				onDrag(m_mouseWorld.x(), m_mouseWorld.y());
		}
		else if (m_dragging)
		{
			m_centre = m_pressCentre - QPointF(d.x() / m_scale, -d.y() / m_scale);
			m_fitted = false;
		}
	}
	if (onMove)
		onMove(m_mouseWorld.x(), m_mouseWorld.y());
	update();
}

void ProfileView::mouseReleaseEvent(QMouseEvent* e)
{
	if (!m_dragging && e->button() == m_button && onClick)
	{
		const QPointF w = toWorld(mousePos(e));
		onClick(w.x(), w.y(), e->button(), e->modifiers());
	}
	const bool drop = m_callerDrag && m_dragging && e->button() == m_button;
	m_button = Qt::NoButton;
	m_dragging = m_callerDrag = false;
	if (drop && onDrop)
	{
		const QPointF w = toWorld(mousePos(e));
		onDrop(w.x(), w.y());
	}
	update();
}
