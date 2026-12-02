#include "PanoView.h"

#include <QContextMenuEvent>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QTimer>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <thread>

using namespace panocore;

namespace
{
QPointF evPos(const QMouseEvent* e)
{
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
	return e->position();
#else
	return e->localPos();
#endif
}

constexpr double kDeg = kPi / 180.0;

void drawText(QPainter& p, const QPointF& at, const QString& text, Qt::Alignment align, const QRectF& area)
{
	QRectF r = area;
	if (align & Qt::AlignBottom)
		r.setBottom(at.y());
	else
		r.setTop(at.y());
	r.setLeft(at.x());
	p.setPen(QColor(0, 0, 0, 200));
	p.drawText(r.translated(1, 1), int(align) | Qt::TextWordWrap, text);
	p.setPen(Qt::white);
	p.drawText(r, int(align) | Qt::TextWordWrap, text);
}
} // namespace

PanoView::PanoView(QWidget* parent)
    : QWidget(parent)
    , m_settle(new QTimer(this))
{
	setFocusPolicy(Qt::StrongFocus);
	setMinimumSize(320, 200);
	setAttribute(Qt::WA_OpaquePaintEvent);
	m_view.fov = 80 * kDeg;
	m_settle->setSingleShot(true);
	m_settle->setInterval(180);
	connect(m_settle, &QTimer::timeout, this, [this]() {
		m_interacting = false;
		update();
	});
}

void PanoView::setStation(const Station& st, std::shared_ptr<const PanoLevels> img)
{
	m_st = st;
	m_hasStation = true;
	m_img = std::move(img);
	m_pieces.clear();
	m_dots.clear();
	update();
}

void PanoView::setImage(std::shared_ptr<const PanoLevels> img)
{
	m_img = std::move(img);
	update();
}

void PanoView::setMessage(const QString& msg)
{
	m_msg = msg;
	update();
}

void PanoView::setDirection(double yaw, double pitch)
{
	m_view.yaw = std::remainder(yaw, 2 * kPi);
	m_view.pitch = std::max(-89 * kDeg, std::min(89 * kDeg, pitch));
	update();
	Q_EMIT viewChanged();
}

void PanoView::setFov(double fov)
{
	m_view.fov = std::max(8 * kDeg, std::min(125 * kDeg, fov));
	update();
	Q_EMIT viewChanged();
}

double PanoView::hfov() const
{
	const double aspect = double(std::max(1, width())) / double(std::max(1, height()));
	return 2 * std::atan(std::tan(m_view.fov / 2) * aspect);
}

View PanoView::logicalView() const
{
	View v = m_view;
	v.w = std::max(1, width());
	v.h = std::max(1, height());
	return v;
}

Vec3 PanoView::rayAt(const QPointF& pos) const
{
	const Vec3 r = logicalView().ray(pos.x(), pos.y());
	return mul(r, 1.0 / norm(r));
}

void PanoView::setLines(std::vector<VisPiece> pieces, std::vector<LineStyle> styles)
{
	m_pieces = std::move(pieces);
	m_styles = std::move(styles);
	update();
}
void PanoView::setHiddenMode(int mode)
{
	m_hiddenMode = mode;
	update();
}
void PanoView::setLinesVisible(bool on)
{
	m_linesOn = on;
	update();
}
void PanoView::setDots(std::vector<Dot> dots)
{
	m_dots = std::move(dots);
	update();
}
void PanoView::setDotsVisible(bool on)
{
	m_dotsOn = on;
	update();
}
void PanoView::setMarkers(const std::vector<Marker>& m)
{
	m_markers = m;
	update();
}
void PanoView::setHud(const QString& topLeft, const QString& bottom)
{
	m_hudTop = topLeft;
	m_hudBottom = bottom;
	update();
}

void PanoView::interacted()
{
	m_interacting = true;
	m_settle->start();
}

void PanoView::paintEvent(QPaintEvent*)
{
	QPainter p(this);
	p.fillRect(rect(), QColor(20, 20, 24));
	const View lv = logicalView();
	const bool haveImg = m_hasStation && m_img && m_img->valid();

	if (haveImg)
	{
		const double dpr = devicePixelRatioF();
		const double scale = m_interacting ? 0.5 : 1.0;
		View v = m_view;
		v.w = std::max(1, int(width() * dpr * scale));
		v.h = std::max(1, int(height() * dpr * scale));
		// najmenšia úroveň, ktorej rozlíšenie ešte stačí na obrazovku
		const double needPxPerRad = 1.0 / v.radPerPixel();
		const QImage* L = &m_img->level[0];
		for (int i = int(m_img->level.size()) - 1; i >= 0; --i)
			if (m_img->level[size_t(i)].width() / (2 * kPi) >= 0.85 * needPxPerRad)
			{
				L = &m_img->level[size_t(i)];
				break;
			}
		if (m_frame.width() != v.w || m_frame.height() != v.h)
			m_frame = QImage(v.w, v.h, QImage::Format_RGB32);
		PanoImage pi{reinterpret_cast<const uint32_t*>(L->constBits()), L->width(), L->height(), int(L->bytesPerLine() / 4)};
		uint32_t* out = reinterpret_cast<uint32_t*>(m_frame.bits());
		const int ostride = int(m_frame.bytesPerLine() / 4);
		renderView(pi, m_st, v, out, ostride, int(std::max(1u, std::thread::hardware_concurrency())));

		// body mračna priamo do obrazu (rýchle aj pri miliónoch bodov)
		if (m_dotsOn && !m_dots.empty())
		{
			const Vec3 f = v.forward(), r = v.right(), u = v.up();
			const double t = std::tan(v.fov / 2), hh = v.h / 2.0;
			const int sz = std::max(1, int(std::lround(2 * dpr * scale)));
			for (const Dot& d : m_dots)
			{
				const double z = d.d[0] * f[0] + d.d[1] * f[1] + d.d[2] * f[2];
				if (z < 0.1)
					continue;
				const double px = v.w / 2.0 + (d.d[0] * r[0] + d.d[1] * r[1] + d.d[2] * r[2]) / z / t * hh;
				const double py = hh - (d.d[0] * u[0] + d.d[1] * u[1] + d.d[2] * u[2]) / z / t * hh;
				const int x0 = int(px) - sz / 2, y0 = int(py) - sz / 2;
				if (x0 < 0 || y0 < 0 || x0 + sz > v.w || y0 + sz > v.h)
					continue;
				for (int yy = y0; yy < y0 + sz; ++yy)
				{
					uint32_t* row = out + size_t(yy) * size_t(ostride);
					for (int xx = x0; xx < x0 + sz; ++xx)
						row[xx] = 0xFF000000u | d.c;
				}
			}
		}
		p.setRenderHint(QPainter::SmoothPixmapTransform, true);
		p.drawImage(QRectF(0, 0, width(), height()), m_frame);
	}

	p.setRenderHint(QPainter::Antialiasing, true);
	if (haveImg && m_linesOn && !m_pieces.empty())
	{
		// čiary zoskupené podľa štýlu a zákrytu (drawLines po dávkach)
		std::vector<std::vector<QLineF>> vis(m_styles.size()), hid(m_styles.size());
		for (const VisPiece& pc : m_pieces)
		{
			if (pc.line < 0 || size_t(pc.line) >= m_styles.size())
				continue;
			if (pc.hidden && m_hiddenMode == HIDDEN_OFF)
				continue;
			Vec3 a = sub(pc.a, m_st.C), b = sub(pc.b, m_st.C);
			if (!clipToView(lv, a, b, 0.05))
				continue;
			double ax, ay, bx, by;
			if (!lv.project(a, ax, ay, 0.0) || !lv.project(b, bx, by, 0.0))
				continue;
			const double lim = 20.0 * std::max(width(), height());
			if (std::abs(ax) > lim || std::abs(ay) > lim || std::abs(bx) > lim || std::abs(by) > lim)
				continue;
			(pc.hidden && m_hiddenMode == HIDDEN_DASHED ? hid : vis)[size_t(pc.line)].push_back(QLineF(ax, ay, bx, by));
		}
		for (size_t i = 0; i < m_styles.size(); ++i)
		{
			if (!vis[i].empty())
			{
				p.setPen(QPen(QColor(0, 0, 0, 140), m_styles[i].width + 2.0, Qt::SolidLine, Qt::RoundCap));
				p.drawLines(vis[i].data(), int(vis[i].size()));
				p.setPen(QPen(m_styles[i].color, m_styles[i].width, Qt::SolidLine, Qt::RoundCap));
				p.drawLines(vis[i].data(), int(vis[i].size()));
			}
			if (!hid[i].empty())
			{
				QColor c = m_styles[i].color;
				c.setAlpha(170);
				QPen pen(c, std::max(1.0f, m_styles[i].width * 0.8f), Qt::DashLine, Qt::FlatCap);
				p.setPen(pen);
				p.drawLines(hid[i].data(), int(hid[i].size()));
			}
		}
	}

	if (haveImg)
		for (const Marker& m : m_markers)
		{
			double x, y;
			if (!lv.project(sub(m.P, m_st.C), x, y))
				continue;
			p.setPen(QPen(Qt::black, 4));
			p.drawEllipse(QPointF(x, y), 6, 6);
			p.setPen(QPen(QColor(255, 220, 0), 2));
			p.drawEllipse(QPointF(x, y), 6, 6);
			p.drawLine(QPointF(x - 10, y), QPointF(x - 3, y));
			p.drawLine(QPointF(x + 3, y), QPointF(x + 10, y));
			p.drawLine(QPointF(x, y - 10), QPointF(x, y - 3));
			p.drawLine(QPointF(x, y + 3), QPointF(x, y + 10));
			if (!m.label.isEmpty())
				drawText(p, QPointF(x + 10, y + 4), m.label, Qt::AlignLeft | Qt::AlignTop, QRectF(0, 0, width() - 4, height()));
		}

	// stred pohľadu
	if (haveImg)
	{
		p.setPen(QPen(QColor(255, 255, 255, 120), 1));
		const QPointF c(width() / 2.0, height() / 2.0);
		p.drawLine(c + QPointF(-6, 0), c + QPointF(6, 0));
		p.drawLine(c + QPointF(0, -6), c + QPointF(0, 6));
	}

	QFont fnt = font();
	p.setFont(fnt);
	const QRectF area(8, 6, width() - 16, height() - 12);
	if (!m_hudTop.isEmpty())
		drawText(p, QPointF(8, 6), m_hudTop, Qt::AlignLeft | Qt::AlignTop, area);
	if (!m_hudBottom.isEmpty())
		drawText(p, QPointF(8, height() - 6), m_hudBottom, Qt::AlignLeft | Qt::AlignBottom, area);
	const QString msg = !m_hasStation ? QString("Načítaj panorámy: tlačidlo „camera.csv…“ (súbor output/camera.csv z OmniSLAM Mapper)")
	                    : !haveImg    ? (m_msg.isEmpty() ? QString("Načítavam panorámu…") : m_msg)
	                                  : QString();
	if (!msg.isEmpty())
	{
		p.setPen(Qt::white);
		p.drawText(rect().adjusted(20, 20, -20, -20), Qt::AlignCenter | Qt::TextWordWrap, msg);
	}
}

void PanoView::mousePressEvent(QMouseEvent* e)
{
	setFocus();
	if (e->button() == Qt::LeftButton)
	{
		m_dragging = true;
		m_moved = false;
		m_pressPos = m_lastPos = evPos(e);
	}
}

void PanoView::mouseMoveEvent(QMouseEvent* e)
{
	if (!m_dragging)
		return;
	const QPointF pos = evPos(e);
	if (!m_moved && (pos - m_pressPos).manhattanLength() < 4)
		return;
	m_moved = true;
	const QPointF d = pos - m_lastPos;
	m_lastPos = pos;
	const double rpp = 2 * std::tan(m_view.fov / 2) / std::max(1, height());
	interacted();
	setDirection(m_view.yaw + d.x() * rpp, m_view.pitch + d.y() * rpp);
}

void PanoView::mouseReleaseEvent(QMouseEvent* e)
{
	if (e->button() != Qt::LeftButton || !m_dragging)
		return;
	m_dragging = false;
	if (!m_moved)
		Q_EMIT clicked(evPos(e), e->modifiers());
	else
	{
		m_interacting = false;
		update();
	}
}

void PanoView::mouseDoubleClickEvent(QMouseEvent* e)
{
	if (e->button() == Qt::LeftButton)
		Q_EMIT doubleClicked(evPos(e));
}

void PanoView::wheelEvent(QWheelEvent* e)
{
	const double steps = e->angleDelta().y() / 120.0;
	if (steps == 0)
		return;
	interacted();
	setFov(m_view.fov * std::pow(0.88, steps));
	e->accept();
}

void PanoView::keyPressEvent(QKeyEvent* e)
{
	switch (e->key())
	{
	case Qt::Key_Left:
	case Qt::Key_Right:
	case Qt::Key_Up:
	case Qt::Key_Down:
	case Qt::Key_PageUp:
	case Qt::Key_PageDown:
		Q_EMIT navigate(e->key());
		return;
	case Qt::Key_Plus:
		setFov(m_view.fov * 0.8);
		return;
	case Qt::Key_Minus:
		setFov(m_view.fov / 0.8);
		return;
	case Qt::Key_Home:
		m_view.fov = 80 * kDeg;
		setDirection(m_view.yaw, 0);
		return;
	case Qt::Key_A:
		setDirection(m_view.yaw + 5 * kDeg, m_view.pitch);
		return;
	case Qt::Key_D:
		setDirection(m_view.yaw - 5 * kDeg, m_view.pitch);
		return;
	case Qt::Key_W:
		setDirection(m_view.yaw, m_view.pitch + 5 * kDeg);
		return;
	case Qt::Key_S:
		setDirection(m_view.yaw, m_view.pitch - 5 * kDeg);
		return;
	default:
		QWidget::keyPressEvent(e);
	}
}

void PanoView::contextMenuEvent(QContextMenuEvent* e)
{
	Q_EMIT contextMenuAt(e->pos(), e->globalPos());
}
