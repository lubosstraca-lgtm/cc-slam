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

inline uint32_t mix(uint32_t a, uint32_t b, double t)
{
	if (t >= 1.0)
		return 0xFF000000u | b;
	auto ch = [&](int s) { return uint32_t(((a >> s) & 255) * (1 - t) + ((b >> s) & 255) * t + 0.5) & 255u; };
	return 0xFF000000u | (ch(16) << 16) | (ch(8) << 8) | ch(0);
}

int threads()
{
	return int(std::max(1u, std::thread::hardware_concurrency()));
}

} // namespace

PanoView::PanoView(QWidget* parent)
    : QWidget(parent)
    , m_settle(new QTimer(this))
{
	setFocusPolicy(Qt::StrongFocus);
	setMinimumSize(320, 200);
	setAttribute(Qt::WA_OpaquePaintEvent);
	setMouseTracking(true);
	m_view.fov = 80 * kDeg;
	m_settle->setSingleShot(true);
	m_settle->setInterval(180);
	connect(m_settle, &QTimer::timeout, this, [this]() {
		m_interacting = false;
		update();
	});
}

// ---------------------------------------------------------------------------------------------
// nastavenia

void PanoView::setStation(const Station& st, std::shared_ptr<const PanoLevels> img)
{
	m_st = st;
	m_hasStation = true;
	m_img = std::move(img);
	m_cloud.reset();
	m_pieces.clear();
	update();
}
void PanoView::setImage(std::shared_ptr<const PanoLevels> img)
{
	m_img = std::move(img);
	update();
}
void PanoView::setCloudImage(std::shared_ptr<const CloudImage> img)
{
	m_cloud = std::move(img);
	update();
}
void PanoView::setMessage(const QString& msg)
{
	m_msg = msg;
	update();
}
void PanoView::setPhoto(bool on, double opacity)
{
	m_photoOn = on;
	m_photoOpacity = opacity;
	update();
}
void PanoView::setCloudLayer(bool on, double opacity)
{
	m_cloudOn = on;
	m_cloudOpacity = opacity;
	update();
}
void PanoView::setMask(bool on, double lat)
{
	m_maskOn = on;
	m_maskLat = lat;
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
	m_view.fov = std::max(5 * kDeg, std::min(125 * kDeg, fov));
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
bool PanoView::project(const Vec3& P, QPointF& px) const
{
	double x, y;
	if (!logicalView().project(sub(P, m_st.C), x, y))
		return false;
	px = QPointF(x, y);
	return true;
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
void PanoView::setDeviationMode(bool on, double tol1, double tol2)
{
	m_devOn = on;
	m_tol1 = tol1;
	m_tol2 = tol2;
	update();
}
void PanoView::setMarkers(const std::vector<Marker>& m)
{
	m_markers = m;
	update();
}
void PanoView::setObjects(const std::vector<Marker>& m)
{
	m_objects = m;
	update();
}
void PanoView::setDraft(const std::vector<Vec3>& pts, bool hasPreview, const Vec3& preview, bool closed)
{
	m_draft = pts;
	m_draftPreview = hasPreview;
	m_preview = preview;
	m_draftClosed = closed;
	update();
}
void PanoView::setHandles(const std::vector<Vec3>& pts, int hot)
{
	m_handles = pts;
	m_hot = hot;
	update();
}
void PanoView::setBrush(bool on, double radiusPx)
{
	m_brushOn = on;
	m_brushR = radiusPx;
	update();
}
void PanoView::setRectPreview(bool on, const QRectF& r)
{
	m_rectOn = on;
	m_rect = r;
	update();
}
void PanoView::setBlur(bool on, const std::vector<std::vector<Vec3>>& world, const std::vector<std::vector<Vec3>>& camDirs)
{
	m_blurOn = on;
	m_blurWorld = world;
	m_blurCam = camDirs;
	update();
}
void PanoView::setMap(bool on, std::shared_ptr<const MapData> map)
{
	m_mapOn = on;
	m_map = std::move(map);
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

// ---------------------------------------------------------------------------------------------
// skladanie obrazu

void PanoView::composeFrame(QImage& frame, const View& v, bool blur, bool mask)
{
	if (frame.width() != v.w || frame.height() != v.h || frame.format() != QImage::Format_RGB32)
		frame = QImage(v.w, v.h, QImage::Format_RGB32);
	uint32_t* out = reinterpret_cast<uint32_t*>(frame.bits());
	const int stride = int(frame.bytesPerLine() / 4);
	const size_t n = size_t(v.w) * size_t(v.h);
	const bool photo = m_photoOn && m_img && m_img->valid() && m_photoOpacity > 0.001;
	const bool cloud = m_cloudOn && m_cloud && !m_cloud->empty() && m_cloudOpacity > 0.001;

	std::vector<uint32_t> P, C;
	if (photo)
	{
		const double needPxPerRad = 1.0 / v.radPerPixel();
		const QImage* L = &m_img->level[0];
		for (int i = int(m_img->level.size()) - 1; i >= 0; --i)
			if (m_img->level[size_t(i)].width() / (2 * kPi) >= 0.85 * needPxPerRad)
			{
				L = &m_img->level[size_t(i)];
				break;
			}
		P.resize(n);
		PanoImage pi{reinterpret_cast<const uint32_t*>(L->constBits()), L->width(), L->height(), int(L->bytesPerLine() / 4)};
		renderView(pi, m_st, v, P.data(), v.w, threads(), Sample::Bilinear, mask ? m_maskLat : -10.0);
	}
	if (cloud)
	{
		C.resize(n);
		renderView(m_cloud->image(), m_st, v, C.data(), v.w, threads(), Sample::Nearest);
	}
	for (int y = 0; y < v.h; ++y)
	{
		uint32_t* row = out + size_t(y) * size_t(stride);
		for (int x = 0; x < v.w; ++x)
		{
			const size_t k = size_t(y) * size_t(v.w) + size_t(x);
			uint32_t o = 0xFF1C1C20u;
			if (photo)
			{
				if (P[k] & 0xFF000000u)
					o = mix(o, P[k], m_photoOpacity);
				else
					o = 0xFF4A4A4Eu; // maska nosiča
			}
			if (cloud && (C[k] & 0xFF000000u))
				o = mix(o, C[k], m_cloudOpacity);
			row[x] = o;
		}
	}
	if (!blur)
		return;
	// rozmazanie: polygóny vo svete a smery v kamere tohto stanoviska
	auto pixelate = [&](const std::vector<std::array<double, 2>>& poly) {
		double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18;
		for (const auto& p : poly)
		{
			x0 = std::min(x0, p[0]), x1 = std::max(x1, p[0]);
			y0 = std::min(y0, p[1]), y1 = std::max(y1, p[1]);
		}
		if (x1 < 0 || y1 < 0 || x0 >= v.w || y0 >= v.h || x1 - x0 > 4.0 * v.w)
			return;
		const int block = std::max(3, int(std::min(x1 - x0, y1 - y0) / 5));
		pixelatePolygon(out, v.w, v.h, stride, poly, block);
	};
	for (const auto& W : m_blurWorld)
	{
		std::vector<std::array<double, 2>> poly;
		bool ok = W.size() >= 3;
		for (const Vec3& p : W)
		{
			double px, py;
			if (!v.project(sub(p, m_st.C), px, py, 0.1))
			{
				ok = false;
				break;
			}
			poly.push_back({px, py});
		}
		if (ok)
			pixelate(poly);
	}
	for (const auto& D : m_blurCam)
	{
		std::vector<std::array<double, 2>> poly;
		bool ok = D.size() >= 3;
		for (const Vec3& d : D)
		{
			double px, py;
			if (!v.project(toWorld(m_st.R, d), px, py, 0.02))
			{
				ok = false;
				break;
			}
			poly.push_back({px, py});
		}
		if (ok)
			pixelate(poly);
	}
}

void PanoView::drawOverlays(QPainter& p, const View& lv, bool tools)
{
	p.setRenderHint(QPainter::Antialiasing, true);
	const int W = lv.w, H = lv.h;
	auto proj = [&](const Vec3& P, QPointF& q) {
		double x, y;
		if (!lv.project(sub(P, m_st.C), x, y))
			return false;
		q = QPointF(x, y);
		return true;
	};

	if (m_linesOn && !m_pieces.empty())
	{
		// čiary po dávkach: štýl čiary (alebo trieda odchýlky) x zakrytá
		std::vector<std::vector<QLineF>> vis(m_styles.size() + 4), hid(m_styles.size() + 4);
		const QColor devCols[4] = {QColor(40, 210, 70), QColor(255, 165, 0), QColor(235, 40, 40), QColor(200, 60, 220)};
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
			const double lim = 20.0 * std::max(W, H);
			if (std::abs(ax) > lim || std::abs(ay) > lim || std::abs(bx) > lim || std::abs(by) > lim)
				continue;
			size_t bucket = size_t(pc.line);
			if (m_devOn && pc.dev > -1.5)
				bucket = m_styles.size() + (pc.dev < 0 ? 3 : pc.dev <= m_tol1 ? 0 : pc.dev <= m_tol2 ? 1 : 2);
			(pc.hidden && m_hiddenMode == HIDDEN_DASHED ? hid : vis)[bucket].push_back(QLineF(ax, ay, bx, by));
		}
		for (size_t i = 0; i < vis.size(); ++i)
		{
			const bool dev = i >= m_styles.size();
			const QColor col = dev ? devCols[i - m_styles.size()] : m_styles[i].color;
			const float wd = dev ? 3.0f : m_styles[i].width;
			if (!vis[i].empty())
			{
				p.setPen(QPen(QColor(0, 0, 0, 140), wd + 2.0, Qt::SolidLine, Qt::RoundCap));
				p.drawLines(vis[i].data(), int(vis[i].size()));
				p.setPen(QPen(col, wd, Qt::SolidLine, Qt::RoundCap));
				p.drawLines(vis[i].data(), int(vis[i].size()));
			}
			if (!hid[i].empty())
			{
				QColor c = col;
				c.setAlpha(170);
				p.setPen(QPen(c, std::max(1.0f, wd * 0.8f), Qt::DashLine, Qt::FlatCap));
				p.drawLines(hid[i].data(), int(hid[i].size()));
			}
		}
		if (m_devOn && tools)
		{
			const QString t1 = QString::number(m_tol1 * 100, 'f', 0), t2 = QString::number(m_tol2 * 100, 'f', 0);
			const QString labels[4] = {QString("≤ %1 cm").arg(t1), QString("≤ %1 cm").arg(t2), QString("> %1 cm").arg(t2), "bez bodov"};
			QRectF box(W - 130, 8, 122, 84);
			p.setPen(Qt::NoPen);
			p.setBrush(QColor(0, 0, 0, 150));
			p.drawRoundedRect(box, 4, 4);
			for (int k = 0; k < 4; ++k)
			{
				p.setPen(QPen(devCols[k], 4));
				p.drawLine(QPointF(box.left() + 8, box.top() + 14 + 19 * k), QPointF(box.left() + 30, box.top() + 14 + 19 * k));
				p.setPen(Qt::white);
				p.drawText(QPointF(box.left() + 38, box.top() + 18 + 19 * k), labels[k]);
			}
			p.setBrush(Qt::NoBrush);
		}
	}

	auto drawMarker = [&](const Marker& m) {
		QPointF q;
		if (!proj(m.P, q) || q.x() < -50 || q.y() < -50 || q.x() > W + 50 || q.y() > H + 50)
			return;
		const double x = q.x(), y = q.y();
		switch (m.shape)
		{
		case 1:
			p.setPen(QPen(Qt::black, 4));
			p.drawEllipse(q, 7, 7);
			p.setPen(QPen(m.color, 2.5));
			p.setBrush(QColor(m.color.red(), m.color.green(), m.color.blue(), 90));
			p.drawEllipse(q, 7, 7);
			p.setBrush(Qt::NoBrush);
			break;
		case 2:
		{
			QPolygonF tri;
			tri << QPointF(x, y - 9) << QPointF(x - 8, y + 6) << QPointF(x + 8, y + 6);
			p.setPen(QPen(Qt::black, 4));
			p.drawPolygon(tri);
			p.setPen(QPen(m.color, 2));
			p.drawPolygon(tri);
			p.drawPoint(q);
			break;
		}
		case 3:
			p.setPen(Qt::NoPen);
			p.setBrush(m.color);
			p.drawEllipse(q, 3.5, 3.5);
			p.setBrush(Qt::NoBrush);
			break;
		default:
			p.setPen(QPen(Qt::black, 4));
			p.drawEllipse(q, 6, 6);
			p.setPen(QPen(m.color, 2));
			p.drawEllipse(q, 6, 6);
			p.drawLine(QPointF(x - 10, y), QPointF(x - 3, y));
			p.drawLine(QPointF(x + 3, y), QPointF(x + 10, y));
			p.drawLine(QPointF(x, y - 10), QPointF(x, y - 3));
			p.drawLine(QPointF(x, y + 3), QPointF(x, y + 10));
		}
		if (!m.label.isEmpty())
			drawText(p, QPointF(x + 10, y + 4), m.label, Qt::AlignLeft | Qt::AlignTop, QRectF(0, 0, W - 4, H));
	};
	for (const Marker& m : m_objects)
		drawMarker(m);
	for (const Marker& m : m_markers)
		drawMarker(m);

	if (!tools)
		return;
	// rozpracovaná kresba
	if (!m_draft.empty())
	{
		std::vector<Vec3> pts = m_draft;
		if (m_draftPreview)
			pts.push_back(m_preview);
		if (m_draftClosed && pts.size() > 2)
			pts.push_back(pts.front());
		p.setPen(QPen(QColor(0, 0, 0, 160), 5, Qt::SolidLine, Qt::RoundCap));
		for (int pass = 0; pass < 2; ++pass)
		{
			for (size_t i = 1; i < pts.size(); ++i)
			{
				Vec3 a = sub(pts[i - 1], m_st.C), b = sub(pts[i], m_st.C);
				if (!clipToView(lv, a, b, 0.05))
					continue;
				double ax, ay, bx, by;
				if (lv.project(a, ax, ay, 0) && lv.project(b, bx, by, 0))
					p.drawLine(QPointF(ax, ay), QPointF(bx, by));
			}
			p.setPen(QPen(QColor(0, 230, 255), 2.5, (m_draftPreview ? Qt::SolidLine : Qt::SolidLine), Qt::RoundCap));
		}
		for (const Vec3& v : m_draft)
		{
			QPointF q;
			if (proj(v, q))
			{
				p.setPen(QPen(Qt::black, 1));
				p.setBrush(QColor(0, 230, 255));
				p.drawRect(QRectF(q.x() - 3.5, q.y() - 3.5, 7, 7));
				p.setBrush(Qt::NoBrush);
			}
		}
	}
	else if (m_draftPreview)
	{
		QPointF q;
		if (proj(m_preview, q))
		{
			p.setPen(QPen(QColor(0, 230, 255), 2));
			p.drawEllipse(q, 4, 4);
		}
	}
	// vrcholy na úpravu
	for (size_t i = 0; i < m_handles.size(); ++i)
	{
		QPointF q;
		if (!proj(m_handles[i], q))
			continue;
		const bool hot = int(i) == m_hot;
		p.setPen(QPen(Qt::black, 1));
		p.setBrush(hot ? QColor(255, 60, 60) : QColor(255, 255, 255, 200));
		const double r = hot ? 5 : 3.5;
		p.drawRect(QRectF(q.x() - r, q.y() - r, 2 * r, 2 * r));
		p.setBrush(Qt::NoBrush);
	}
	if (m_brushOn && m_hasHover)
	{
		p.setPen(QPen(QColor(0, 0, 0, 170), 3));
		p.drawEllipse(m_hover, m_brushR, m_brushR);
		p.setPen(QPen(QColor(255, 255, 255), 1.5));
		p.drawEllipse(m_hover, m_brushR, m_brushR);
	}
	if (m_rectOn)
	{
		p.setPen(QPen(QColor(255, 255, 255), 1.5, Qt::DashLine));
		p.drawRect(m_rect);
	}
	// stred pohľadu
	p.setPen(QPen(QColor(255, 255, 255, 120), 1));
	const QPointF c(W / 2.0, H / 2.0);
	p.drawLine(c + QPointF(-6, 0), c + QPointF(6, 0));
	p.drawLine(c + QPointF(0, -6), c + QPointF(0, 6));
}

QRectF PanoView::mapRect() const
{
	const double s = std::min(200.0, std::min(width(), height()) * 0.32);
	return QRectF(8, height() - s - 30, s, s);
}

void PanoView::drawMap(QPainter& p)
{
	if (!m_mapOn || !m_map || m_map->cur < 0 || m_map->cur >= int(m_map->stations.size()))
		return;
	const QRectF r = mapRect();
	p.setRenderHint(QPainter::Antialiasing, true);
	p.setPen(QPen(QColor(255, 255, 255, 90), 1));
	p.setBrush(QColor(15, 15, 20, 175));
	p.drawRoundedRect(r, 5, 5);
	p.setBrush(Qt::NoBrush);
	const Vec3& C = m_map->stations[size_t(m_map->cur)];
	const double s = r.width() / (2 * m_mapRange);
	auto toMap = [&](const Vec3& P) { return QPointF(r.center().x() + (P[0] - C[0]) * s, r.center().y() - (P[1] - C[1]) * s); };
	p.save();
	p.setClipRect(r.adjusted(1, 1, -1, -1));
	// trajektória (prerušená pri skoku > 15 m)
	p.setPen(QPen(QColor(255, 210, 0), 1.5));
	const auto& S = m_map->stations;
	for (size_t i = 1; i < S.size(); ++i)
	{
		const double gap = std::hypot(S[i][0] - S[i - 1][0], S[i][1] - S[i - 1][1]);
		if (gap > 15)
			continue;
		const QPointF a = toMap(S[i - 1]), b = toMap(S[i]);
		if (!r.adjusted(-40, -40, 40, 40).contains(a) && !r.adjusted(-40, -40, 40, 40).contains(b))
			continue;
		p.drawLine(a, b);
	}
	for (size_t i = 0; i < m_map->objects.size(); ++i)
	{
		p.setPen(Qt::NoPen);
		p.setBrush(i < m_map->objectColors.size() ? m_map->objectColors[i] : QColor(0, 200, 255));
		p.drawEllipse(toMap(m_map->objects[i]), 2.5, 2.5);
	}
	// výsek pohľadu
	const double h = std::min(170 * kDeg, hfov()), L = r.width() * 0.32;
	QPolygonF cone;
	cone << r.center() << r.center() + QPointF(L * std::cos(m_view.yaw + h / 2), -L * std::sin(m_view.yaw + h / 2))
	     << r.center() + QPointF(L * std::cos(m_view.yaw - h / 2), -L * std::sin(m_view.yaw - h / 2));
	p.setPen(QPen(QColor(255, 120, 0), 1.5));
	p.setBrush(QColor(255, 120, 0, 70));
	p.drawPolygon(cone);
	p.setBrush(QColor(255, 120, 0));
	p.drawEllipse(r.center(), 4, 4);
	p.setBrush(Qt::NoBrush);
	p.restore();
	p.setPen(QColor(255, 255, 255, 200));
	p.drawText(QRectF(r.left() + 4, r.top() + 2, r.width() - 8, 16), Qt::AlignRight, QString("±%1 m").arg(m_mapRange, 0, 'f', 0));
	p.drawText(QRectF(r.left() + 4, r.top() + 2, 20, 16), Qt::AlignLeft, "N↑");
}

void PanoView::paintEvent(QPaintEvent*)
{
	QPainter p(this);
	p.fillRect(rect(), QColor(20, 20, 24));
	const View lv = logicalView();
	const bool haveImg = m_hasStation && ((m_img && m_img->valid()) || (m_cloudOn && m_cloud));
	if (haveImg)
	{
		const double dpr = devicePixelRatioF();
		const double scale = m_interacting ? 0.5 : 1.0;
		View v = m_view;
		v.w = std::max(1, int(width() * dpr * scale));
		v.h = std::max(1, int(height() * dpr * scale));
		composeFrame(m_frame, v, m_blurOn, m_maskOn);
		p.setRenderHint(QPainter::SmoothPixmapTransform, true);
		p.drawImage(QRectF(0, 0, width(), height()), m_frame);
		drawOverlays(p, lv, true);
		drawMap(p);
	}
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

QImage PanoView::renderImage(int w, int h, const ExportOptions& opt)
{
	View v = m_view;
	v.w = std::max(16, w);
	v.h = std::max(16, h);
	QImage img;
	composeFrame(img, v, opt.blur, opt.mask);
	QPainter p(&img);
	QFont fo = p.font();
	fo.setPixelSize(std::max(12, h / 55));
	p.setFont(fo);
	if (opt.overlays)
		drawOverlays(p, v, false);
	if (opt.caption && !opt.captionText.isEmpty())
	{
		QFont f = p.font();
		f.setPixelSize(std::max(12, h / 45));
		p.setFont(f);
		const int bandH = int(f.pixelSize() * 2.6);
		p.fillRect(QRect(0, h - bandH, w, bandH), QColor(0, 0, 0, 160));
		p.setPen(Qt::white);
		p.drawText(QRect(f.pixelSize() / 2, h - bandH, w - f.pixelSize(), bandH), Qt::AlignVCenter | Qt::AlignLeft | Qt::TextWordWrap, opt.captionText);
	}
	return img;
}

// ---------------------------------------------------------------------------------------------
// myš a klávesnica

void PanoView::mousePressEvent(QMouseEvent* e)
{
	setFocus();
	const QPointF pos = evPos(e);
	if (e->button() == Qt::LeftButton && m_mapOn && m_map && m_map->cur >= 0 && mapRect().contains(pos))
	{
		const QRectF r = mapRect();
		const double s = r.width() / (2 * m_mapRange);
		const Vec3& C = m_map->stations[size_t(m_map->cur)];
		Q_EMIT mapClicked(C[0] + (pos.x() - r.center().x()) / s, C[1] - (pos.y() - r.center().y()) / s);
		return;
	}
	if (e->button() == Qt::LeftButton && onPress && onPress(pos, e->button(), e->modifiers()))
	{
		m_toolDrag = true;
		m_pressPos = m_lastPos = pos;
		return;
	}
	if (e->button() == Qt::LeftButton)
	{
		m_dragging = true;
		m_moved = false;
		m_pressPos = m_lastPos = pos;
	}
}

void PanoView::mouseMoveEvent(QMouseEvent* e)
{
	const QPointF pos = evPos(e);
	m_hover = pos;
	m_hasHover = true;
	if (m_toolDrag)
	{
		Q_EMIT dragged(pos, e->modifiers());
		update();
		return;
	}
	if (!m_dragging)
	{
		Q_EMIT hovered(pos, e->modifiers());
		if (m_brushOn)
			update();
		return;
	}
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
	if (e->button() != Qt::LeftButton)
		return;
	if (m_toolDrag)
	{
		m_toolDrag = false;
		Q_EMIT released(evPos(e), e->modifiers());
		return;
	}
	if (!m_dragging)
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
	if (e->button() == Qt::LeftButton && !(m_mapOn && m_map && mapRect().contains(evPos(e))))
		Q_EMIT doubleClicked(evPos(e));
}

void PanoView::wheelEvent(QWheelEvent* e)
{
	const double steps = e->angleDelta().y() / 120.0;
	if (steps == 0)
		return;
	const QPointF pos = e->position();
	if (m_mapOn && m_map && mapRect().contains(pos))
	{
		m_mapRange = std::max(10.0, std::min(1000.0, m_mapRange * std::pow(0.8, steps)));
		update();
		e->accept();
		return;
	}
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
	case Qt::Key_Return:
	case Qt::Key_Enter:
	case Qt::Key_Escape:
	case Qt::Key_Backspace:
	case Qt::Key_Delete:
	case Qt::Key_C:
	case Qt::Key_Z:
	case Qt::Key_F11:
	case Qt::Key_M:
		Q_EMIT command(e->key(), e->modifiers());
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

void PanoView::leaveEvent(QEvent* e)
{
	m_hasHover = false;
	update();
	QWidget::leaveEvent(e);
}
