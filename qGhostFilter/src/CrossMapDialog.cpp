#include "CrossMapDialog.h"

#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QListWidget>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QRadioButton>
#include <QSettings>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

namespace
{
//! mouse position in widget coordinates (Qt 5: localPos, Qt 6: position)
inline QPointF mousePos(const QMouseEvent* e)
{
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
	return e->position();
#else
	return e->localPos();
#endif
}

const QColor kSideColor[2] = {QColor(255, 140, 0), QColor(0, 170, 255)};
const char* kSideName[2] = {"oranžová", "modrá"};

void bboxOf(const ghost::Polygon& poly, double& u0, double& u1, double& v0, double& v1)
{
	u0 = u1 = poly[0][0];
	v0 = v1 = poly[0][1];
	for (const auto& q : poly)
		u0 = std::min(u0, q[0]), u1 = std::max(u1, q[0]), v0 = std::min(v0, q[1]), v1 = std::max(v1, q[1]);
}
} // namespace

// =====================================================================================
// MapView

MapView::MapView(QWidget* parent)
    : QWidget(parent)
{
	setMouseTracking(true);
	setMinimumSize(500, 400);
	setFocusPolicy(Qt::StrongFocus);
	setCursor(Qt::CrossCursor);
}

void MapView::setMap(const ghost::CrossMap* map, const std::vector<std::array<double, 2>>& marks)
{
	m_map = map;
	m_marks = marks;
	buildImage();
	m_fitted = false;
	update();
}

void MapView::setTool(Tool t)
{
	m_tool = t;
	m_draft.clear();
	m_dragRect = false;
	update();
}

void MapView::setOutlines(const std::vector<ghost::Polygon>* outlines, const std::vector<bool>* rects, const std::vector<ghost::Polygon>* openings,
                          int selected)
{
	m_outlines = outlines;
	m_rects = rects;
	m_openings = openings;
	m_selected = selected;
	m_dragHandle = -1;
	update();
}

std::vector<QPointF> MapView::handles() const
{
	std::vector<QPointF> h;
	if (!m_outlines || m_selected < 0 || m_selected >= int(m_outlines->size()))
		return h;
	const ghost::Polygon& poly = m_dragHandle >= 0 ? m_editPoly : (*m_outlines)[size_t(m_selected)];
	for (const auto& q : poly)
		h.push_back(toScreen(q[0], q[1]));
	const bool rect = m_rects && size_t(m_selected) < m_rects->size() && (*m_rects)[size_t(m_selected)] && poly.size() == 4;
	if (rect)
		for (size_t i = 0; i < 4; ++i) // edge midpoints: bottom, right, top, left
		{
			const auto& a = poly[i];
			const auto& b = poly[(i + 1) % 4];
			h.push_back(toScreen(0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])));
		}
	return h;
}

void MapView::applyDrag(double u, double v)
{
	const bool rect = m_rects && size_t(m_selected) < m_rects->size() && (*m_rects)[size_t(m_selected)] && m_editPoly.size() == 4;
	if (!rect)
	{
		if (m_dragHandle < int(m_editPoly.size()))
			m_editPoly[size_t(m_dragHandle)] = {u, v};
		return;
	}
	// rectangle (u0 v0, u1 v0, u1 v1, u0 v1): corners move two edges, edge handles one
	double u0, u1, v0, v1;
	u0 = std::min(m_editPoly[0][0], m_editPoly[2][0]), u1 = std::max(m_editPoly[0][0], m_editPoly[2][0]);
	v0 = std::min(m_editPoly[0][1], m_editPoly[2][1]), v1 = std::max(m_editPoly[0][1], m_editPoly[2][1]);
	switch (m_dragHandle)
	{
	case 0:
		u0 = u, v0 = v;
		break;
	case 1:
		u1 = u, v0 = v;
		break;
	case 2:
		u1 = u, v1 = v;
		break;
	case 3:
		u0 = u, v1 = v;
		break;
	case 4:
		v0 = v;
		break;
	case 5:
		u1 = u;
		break;
	case 6:
		v1 = v;
		break;
	case 7:
		u0 = u;
		break;
	default:
		break;
	}
	m_editPoly = ghost::Polygon{{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
}

void MapView::cancelDraft()
{
	m_draft.clear();
	m_dragRect = false;
	update();
}

bool MapView::closeDraft()
{
	if (m_draft.size() < 3)
		return false;
	const ghost::Polygon poly = m_draft;
	m_draft.clear();
	update();
	emit outlineDrawn(poly);
	return true;
}

void MapView::removeLastVertex()
{
	if (!m_draft.empty())
	{
		m_draft.pop_back();
		update();
	}
}

void MapView::buildImage()
{
	m_img = QImage();
	if (!m_map || m_map->nu <= 0 || m_map->nv <= 0 || m_map->side[0].empty())
		return;
	const ghost::CrossMap& M = *m_map;
	uint32_t maxSec = 1, maxCross = 1;
	for (size_t k = 0; k < M.section.size(); ++k)
	{
		maxSec = std::max(maxSec, M.section[k]);
		maxCross = std::max({maxCross, M.side[0][k], M.side[1][k]});
	}
	const double ls = std::log1p(double(maxSec)), lc = std::log1p(double(maxCross));
	m_img = QImage(M.nu, M.nv, QImage::Format_RGB32);
	for (int iv = 0; iv < M.nv; ++iv)
	{
		QRgb* line = reinterpret_cast<QRgb*>(m_img.scanLine(M.nv - 1 - iv)); // v up
		for (int iu = 0; iu < M.nu; ++iu)
		{
			const size_t k = M.index(iu, iv);
			const double s = std::log1p(double(M.section[k])) / ls;
			const double a = std::log1p(double(M.side[0][k])) / lc;
			const double b = std::log1p(double(M.side[1][k])) / lc;
			double r = 22 + 150 * s, g = 22 + 150 * s, bl = 28 + 150 * s;
			r += a * kSideColor[0].red() + b * kSideColor[1].red();
			g += a * kSideColor[0].green() + b * kSideColor[1].green();
			bl += a * kSideColor[0].blue() + b * kSideColor[1].blue();
			line[iu] = qRgb(int(std::min(255.0, r)), int(std::min(255.0, g)), int(std::min(255.0, bl)));
		}
	}
}

void MapView::fitView()
{
	if (!m_map || m_map->nu <= 0)
		return;
	const ghost::CrossMap& M = *m_map;
	int iu0 = M.nu, iu1 = -1, iv0 = M.nv, iv1 = -1;
	for (int iv = 0; iv < M.nv; ++iv)
		for (int iu = 0; iu < M.nu; ++iu)
		{
			const size_t k = M.index(iu, iv);
			if (M.section[k] || M.side[0][k] || M.side[1][k])
				iu0 = std::min(iu0, iu), iu1 = std::max(iu1, iu), iv0 = std::min(iv0, iv), iv1 = std::max(iv1, iv);
		}
	if (iu1 < 0)
		iu0 = 0, iu1 = M.nu - 1, iv0 = 0, iv1 = M.nv - 1;
	const double u0 = M.u0 + iu0 * M.cell, u1 = M.u0 + (iu1 + 1) * M.cell;
	const double v0 = M.v0 + iv0 * M.cell, v1 = M.v0 + (iv1 + 1) * M.cell;
	m_cu = 0.5 * (u0 + u1);
	m_cv = 0.5 * (v0 + v1);
	m_scale = 0.92 * std::min(width() / std::max(0.1, u1 - u0), height() / std::max(0.1, v1 - v0));
	m_fitted = true;
	update();
}

QPointF MapView::toScreen(double u, double v) const
{
	return QPointF((u - m_cu) * m_scale + width() / 2.0, height() / 2.0 - (v - m_cv) * m_scale);
}

void MapView::toPlane(const QPointF& p, double& u, double& v) const
{
	u = m_cu + (p.x() - width() / 2.0) / m_scale;
	v = m_cv - (p.y() - height() / 2.0) / m_scale;
}

void MapView::resizeEvent(QResizeEvent*)
{
	if (!m_fitted)
		fitView();
}

void MapView::paintEvent(QPaintEvent*)
{
	QPainter p(this);
	p.fillRect(rect(), QColor(12, 12, 16));
	if (!m_map || m_img.isNull())
		return;
	if (!m_fitted)
		fitView();
	const ghost::CrossMap& M = *m_map;
	const QPointF a = toScreen(M.u0, M.v0 + M.nv * M.cell), b = toScreen(M.u0 + M.nu * M.cell, M.v0);
	p.setRenderHint(QPainter::SmoothPixmapTransform, false);
	p.drawImage(QRectF(a, b), m_img);
	p.setRenderHint(QPainter::Antialiasing, true);

	// clicked points (plane definition)
	p.setPen(QPen(Qt::white, 1.5));
	for (const auto& mk : m_marks)
	{
		const QPointF c = toScreen(mk[0], mk[1]);
		p.drawLine(c + QPointF(-6, 0), c + QPointF(6, 0));
		p.drawLine(c + QPointF(0, -6), c + QPointF(0, 6));
	}

	auto path = [&](const ghost::Polygon& poly, bool closed) {
		QPainterPath pp(toScreen(poly[0][0], poly[0][1]));
		for (size_t i = 1; i < poly.size(); ++i)
			pp.lineTo(toScreen(poly[i][0], poly[i][1]));
		if (closed)
			pp.closeSubpath();
		return pp;
	};
	// rejected suggestions (openings): thin grey dashed
	if (m_openings)
	{
		p.setBrush(Qt::NoBrush);
		for (const auto& poly : *m_openings)
		{
			if (poly.size() < 3)
				continue;
			p.setPen(QPen(QColor(170, 170, 170), 1, Qt::DashLine));
			p.drawPath(path(poly, true));
			double u0, u1, v0, v1;
			bboxOf(poly, u0, u1, v0, v1);
			p.drawText(toScreen(u0, v1) + QPointF(3, 13), "otvor");
		}
	}
	if (m_outlines)
	{
		QFont f = p.font();
		f.setBold(true);
		p.setFont(f);
		for (size_t i = 0; i < m_outlines->size(); ++i)
		{
			const bool sel = int(i) == m_selected;
			const auto& poly = (sel && m_dragHandle >= 0) ? m_editPoly : (*m_outlines)[i];
			if (poly.size() < 3)
				continue;
			p.setPen(QPen(sel ? QColor(255, 255, 255) : QColor(255, 235, 0), sel ? 3 : 2));
			p.setBrush(Qt::NoBrush);
			p.drawPath(path(poly, true));
			double u0, u1, v0, v1;
			bboxOf(poly, u0, u1, v0, v1);
			p.drawText(toScreen(u0, v1) + QPointF(4, 15), QString::number(i + 1));
		}
		// handles of the selected outline (drag to adjust)
		p.setPen(QPen(Qt::black, 1));
		p.setBrush(QColor(255, 255, 255));
		for (const QPointF& h : handles())
			p.drawRect(QRectF(h - QPointF(4, 4), QSizeF(8, 8)));
	}
	if (!m_draft.empty())
	{
		ghost::Polygon d = m_draft;
		double u, v;
		toPlane(m_mouse, u, v);
		d.push_back({u, v});
		p.setPen(QPen(QColor(255, 235, 0), 1.5, Qt::DashLine));
		p.setBrush(Qt::NoBrush);
		p.drawPath(path(d, false));
	}
	if (m_dragRect)
	{
		p.setPen(QPen(QColor(255, 235, 0), 1.5, Qt::DashLine));
		p.setBrush(Qt::NoBrush);
		p.drawRect(QRectF(m_dragStart, m_mouse).normalized());
	}

	// scale bar
	double len = 1.0;
	while (len * m_scale > 200)
		len /= 2;
	while (len * m_scale < 60)
		len *= 2;
	const QPointF s0(15, height() - 15), s1(15 + len * m_scale, height() - 15);
	p.setPen(QPen(Qt::white, 2));
	p.drawLine(s0, s1);
	p.drawText(s0 + QPointF(0, -6), QString("%1 m").arg(len));
}

void MapView::mousePressEvent(QMouseEvent* e)
{
	m_mouse = mousePos(e);
	if (e->button() == Qt::LeftButton && m_draft.empty())
	{
		// a handle of the selected outline: start dragging it
		const std::vector<QPointF> hs = handles();
		for (size_t i = 0; i < hs.size(); ++i)
			if (std::abs(hs[i].x() - m_mouse.x()) <= 7 && std::abs(hs[i].y() - m_mouse.y()) <= 7)
			{
				m_dragHandle = int(i);
				m_editPoly = (*m_outlines)[size_t(m_selected)];
				setCursor(Qt::SizeAllCursor);
				return;
			}
	}
	if (e->button() == Qt::LeftButton)
	{
		double u, v;
		toPlane(mousePos(e), u, v);
		if (m_tool == AUTO)
			emit autoClicked(u, v);
		else if (m_tool == RECT)
		{
			m_dragRect = true;
			m_dragStart = mousePos(e);
		}
		else if (m_tool == POLY)
		{
			m_draft.push_back({u, v});
			update();
		}
	}
	else if (e->button() == Qt::RightButton && m_tool == POLY && !m_draft.empty())
	{
		removeLastVertex();
	}
	else if (e->button() == Qt::RightButton || e->button() == Qt::MiddleButton)
	{
		m_panning = true;
		m_panStart = mousePos(e);
		setCursor(Qt::ClosedHandCursor);
	}
}

void MapView::mouseMoveEvent(QMouseEvent* e)
{
	if (m_dragHandle >= 0)
	{
		double u, v;
		toPlane(mousePos(e), u, v);
		applyDrag(u, v);
	}
	if (m_panning)
	{
		const QPointF d = mousePos(e) - m_panStart;
		m_cu -= d.x() / m_scale;
		m_cv += d.y() / m_scale;
		m_panStart = mousePos(e);
	}
	m_mouse = mousePos(e);
	double u, v;
	toPlane(m_mouse, u, v);
	emit cursorMoved(u, v);
	update();
}

void MapView::mouseReleaseEvent(QMouseEvent* e)
{
	if (m_dragHandle >= 0 && e->button() == Qt::LeftButton)
	{
		const int sel = m_selected;
		const ghost::Polygon poly = m_editPoly;
		m_dragHandle = -1;
		setCursor(Qt::CrossCursor);
		emit outlineEdited(sel, poly);
		return;
	}
	if (m_panning && (e->button() == Qt::RightButton || e->button() == Qt::MiddleButton))
	{
		m_panning = false;
		setCursor(Qt::CrossCursor);
		return;
	}
	if (m_dragRect && e->button() == Qt::LeftButton)
	{
		m_dragRect = false;
		double u0, v0, u1, v1;
		toPlane(m_dragStart, u0, v0);
		toPlane(mousePos(e), u1, v1);
		if (std::abs(u1 - u0) * m_scale > 3 && std::abs(v1 - v0) * m_scale > 3)
		{
			const double ua = std::min(u0, u1), ub = std::max(u0, u1), va = std::min(v0, v1), vb = std::max(v0, v1);
			emit outlineDrawn(ghost::Polygon{{ua, va}, {ub, va}, {ub, vb}, {ua, vb}});
		}
		update();
	}
}

void MapView::mouseDoubleClickEvent(QMouseEvent* e)
{
	if (m_tool == POLY && e->button() == Qt::LeftButton)
	{
		// the press of the double-click already added a vertex at the same spot
		if (m_draft.size() >= 2)
			m_draft.pop_back();
		closeDraft();
	}
}

void MapView::wheelEvent(QWheelEvent* e)
{
	double u, v;
	toPlane(e->position(), u, v);
	const double f = std::pow(1.0015, e->angleDelta().y());
	m_scale = std::max(5.0, std::min(20000.0, m_scale * f));
	// keep the point under the cursor fixed
	double u2, v2;
	toPlane(e->position(), u2, v2);
	m_cu += u - u2;
	m_cv += v - v2;
	update();
}

// =====================================================================================
// CrossMapDialog

CrossMapDialog::CrossMapDialog(QWidget* parent, const ghost::CrossMap& map, const std::vector<std::array<double, 2>>& marks,
                               const QString& planeText, Callbacks callbacks)
    : QDialog(parent)
    , m_map(map)
    , m_cb(std::move(callbacks))
{
	setWindowTitle("Ghosty – mapa prechodov lúčov");
	resize(1250, 820);
	auto* main = new QHBoxLayout(this);

	m_view = new MapView;
	m_view->setMap(&m_map, marks);
	main->addWidget(m_view, 1);

	auto* side = new QVBoxLayout;
	main->addLayout(side);

	auto* legend = new QLabel(QString("<b>%1</b><br>"
	                                  "Svieti tam, kadiaľ lúče skenera prešli rovinou k bodom za ňou: "
	                                  "<span style='color:#ff8c00'>■</span> z jednej strany, <span style='color:#00aaff'>■</span> z druhej, "
	                                  "sivá = body v rovine (stena, rám). <b>Zrkadlo</b> svieti jednou farbou; skutočné otvory "
	                                  "(dvere, okná, sivé čiarkované „otvor“) neoznačuj.<br>"
	                                  "Koliesko = zoom, pravé tlačidlo = posun. Klávesy: 1 / 2 / 3 = nástroj, Enter = odfiltrovať, "
	                                  "N = nový obrys, Backspace = posledný vrchol / vybraný obrys, Esc = zrušiť rozkreslený obrys.")
	                              .arg(planeText));
	legend->setWordWrap(true);
	legend->setMinimumWidth(330);
	legend->setMaximumWidth(360);
	side->addWidget(legend);

	auto* gTool = new QGroupBox("Obrysy zrkadiel");
	auto* lTool = new QVBoxLayout(gTool);
	m_toolAuto = new QRadioButton("1 · Automaticky – klik do svetlej oblasti");
	m_toolRect = new QRadioButton("2 · Obdĺžnik – ťahaj myšou");
	m_toolPoly = new QRadioButton("3 · Polygón – klikaj, dvojklik uzavrie");
	m_toolAuto->setChecked(true);
	lTool->addWidget(m_toolAuto);
	auto* fAuto = new QFormLayout;
	fAuto->setContentsMargins(18, 0, 0, 0);
	m_autoRect = new QCheckBox("ako obdĺžnik (inak obrys)");
	m_autoRect->setChecked(true);
	m_autoRect->setToolTip("Väčšina zrkadiel je obdĺžnik s hranami v osiach roviny.\nPre okrúhle zrkadlo alebo vodnú plochu vypni.");
	fAuto->addRow(m_autoRect);
	m_autoThr = new QDoubleSpinBox;
	m_autoThr->setRange(2, 90);
	m_autoThr->setValue(15);
	m_autoThr->setSuffix(" %");
	m_autoThr->setToolTip("Hranica oblasti: bunky s hustotou prechodov aspoň toľko % z maxima okolo kliknutia");
	fAuto->addRow("Prah hustoty:", m_autoThr);
	lTool->addLayout(fAuto);
	m_btnNew = new QPushButton("Nový obrys (N)");
	m_btnNew->setToolTip("Ďalší klik do svetlej oblasti začne nový obrys (inak rozširuje vybraný)");
	lTool->addWidget(m_btnNew);
	lTool->addWidget(m_toolRect);
	lTool->addWidget(m_toolPoly);
	auto* btnSuggest = new QPushButton("Navrhnúť všetky zrkadlá");
	btnSuggest->setToolTip("Nájde svetlé oblasti a odlíši zrkadlá od otvorov: body za otvorom potvrdzujú iné merania,\n"
	                       "body „za zrkadlom“ až po preklopení cez rovinu. Otvory sa ukážu sivo čiarkovane.");
	lTool->addWidget(btnSuggest);
	m_list = new QListWidget;
	m_list->setMinimumHeight(110);
	lTool->addWidget(m_list);
	auto* fSel = new QFormLayout;
	m_side = new QComboBox;
	m_side->addItem("automaticky (prevládajúca)");
	m_side->addItem("len oranžová");
	m_side->addItem("len modrá");
	m_side->addItem("obe strany");
	m_side->setToolTip("Lúče z ktorej strany roviny sa pri vybranom obryse filtrujú.\nZrkadlo: strana, z ktorej skener do zrkadla videl.");
	fSel->addRow("Lúče vybraného:", m_side);
	lTool->addLayout(fSel);
	auto* rowSel = new QHBoxLayout;
	m_btnRemove = new QPushButton("Odstrániť vybraný");
	auto* btnClear = new QPushButton("Odstrániť všetky");
	rowSel->addWidget(m_btnRemove);
	rowSel->addWidget(btnClear);
	lTool->addLayout(rowSel);
	side->addWidget(gTool);

	auto* gPar = new QGroupBox("Filter");
	auto* fPar = new QFormLayout(gPar);
	m_buffer = new QDoubleSpinBox;
	m_buffer->setRange(0, 50);
	m_buffer->setDecimals(1);
	m_buffer->setValue(5);
	m_buffer->setSuffix(" cm");
	m_buffer->setToolTip("Obrys sa zväčší o túto hodnotu (trajektória je referenčný bod zariadenia, nie stred lasera)");
	fPar->addRow("Rezerva obrysu:", m_buffer);
	m_eps = new QDoubleSpinBox;
	m_eps->setRange(0.5, 50);
	m_eps->setDecimals(1);
	m_eps->setValue(3);
	m_eps->setSuffix(" cm");
	m_eps->setToolTip("Body bližšie k rovine ako táto hodnota sa nikdy nefiltrujú (rám, stena, samotné sklo)");
	fPar->addRow("Odstup od roviny:", m_eps);
	m_grow = new QCheckBox("Dočistiť okraje");
	m_grow->setChecked(true);
	m_grow->setToolTip("Pridá ghosty, ktorých lúč prešiel tesne mimo obrysu (do 10 cm) a ležia pri už nájdených ghostoch");
	m_growRadius = new QDoubleSpinBox;
	m_growRadius->setRange(1, 20);
	m_growRadius->setDecimals(1);
	m_growRadius->setValue(5);
	m_growRadius->setSuffix(" cm");
	m_growRadius->setToolTip("Vzdialenosť k najbližšiemu ghostu (podľa hustoty mračna; pri riedkom mračne zväčši)");
	auto* rowGrow = new QHBoxLayout;
	rowGrow->addWidget(m_grow);
	rowGrow->addWidget(m_growRadius);
	fPar->addRow(rowGrow);
	side->addWidget(gPar);

	m_hint = new QLabel;
	m_hint->setWordWrap(true);
	m_hint->setMaximumWidth(360);
	side->addWidget(m_hint);
	m_info = new QLabel;
	m_info->setWordWrap(true);
	m_info->setMaximumWidth(360);
	side->addWidget(m_info);
	m_cursor = new QLabel;
	side->addWidget(m_cursor);
	side->addStretch(1);

	auto* rowBtn = new QHBoxLayout;
	m_btnPreview = new QPushButton("Náhľad v 3D");
	m_btnPreview->setToolTip("Zafarbí ghosty v 3D okne načerveno (okno sa dá otáčať), nič sa nezapíše");
	m_ok = new QPushButton("Odfiltrovať");
	m_ok->setDefault(true);
	auto* btnCancel = new QPushButton("Zrušiť");
	rowBtn->addWidget(m_btnPreview);
	rowBtn->addWidget(m_ok);
	rowBtn->addWidget(btnCancel);
	side->addLayout(rowBtn);

	connect(m_ok, &QPushButton::clicked, this, [this]() {
		if (!m_items.empty())
			accept();
	});
	connect(btnCancel, &QPushButton::clicked, this, &QDialog::reject);
	connect(m_btnPreview, &QPushButton::clicked, this, &CrossMapDialog::onPreview);
	connect(btnSuggest, &QPushButton::clicked, this, &CrossMapDialog::onSuggest);
	connect(m_btnRemove, &QPushButton::clicked, this, &CrossMapDialog::removeSelected);
	connect(btnClear, &QPushButton::clicked, this, [this]() {
		m_items.clear();
		m_selected = -1;
		refresh();
	});

	auto toolChanged = [this]() {
		m_view->setTool(m_toolAuto->isChecked() ? MapView::AUTO : m_toolRect->isChecked() ? MapView::RECT : MapView::POLY);
	};
	connect(m_toolAuto, &QRadioButton::toggled, this, toolChanged);
	connect(m_toolAuto, &QRadioButton::toggled, this, [this](bool) { refresh(); });
	connect(m_toolRect, &QRadioButton::toggled, this, toolChanged);
	connect(m_toolPoly, &QRadioButton::toggled, this, toolChanged);
	connect(m_btnNew, &QPushButton::clicked, this, &CrossMapDialog::newOutline);
	connect(m_view, &MapView::outlineDrawn, this, [this](const ghost::Polygon& p) { addOutline(p, m_toolRect->isChecked()); });
	connect(m_view, &MapView::outlineEdited, this, [this](int i, const ghost::Polygon& p) {
		if (i < 0 || i >= int(m_items.size()) || p.size() < 3)
			return;
		m_items[size_t(i)].poly = p;
		m_items[size_t(i)].suggested = false;
		refresh();
	});
	connect(m_view, &MapView::autoClicked, this, &CrossMapDialog::onAutoClick);
	connect(m_view, &MapView::cursorMoved, this, [this](double u, double v) {
		m_cursor->setText(QString("u = %1 m, v = %2 m").arg(u, 0, 'f', 2).arg(v, 0, 'f', 2));
	});
	connect(m_list, &QListWidget::currentRowChanged, this, [this](int row) {
		if (row != m_selected)
		{
			m_selected = row;
			refresh();
		}
	});
	connect(m_side, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
		if (m_blockSide || m_selected < 0 || m_selected >= int(m_items.size()))
			return;
		m_items[size_t(m_selected)].sideMode = idx;
		refresh();
	});
	connect(m_grow, &QCheckBox::toggled, m_growRadius, &QWidget::setEnabled);

	loadSettings();
	refresh();
}

void CrossMapDialog::newOutline()
{
	m_view->cancelDraft();
	m_selected = -1;
	refresh();
}

void CrossMapDialog::addOutline(const ghost::Polygon& poly, bool rect, bool suggested, double support)
{
	if (poly.size() < 3)
		return;
	Item it;
	it.poly = poly;
	it.rect = rect;
	it.suggested = suggested;
	it.support = support;
	m_items.push_back(it);
	m_selected = int(m_items.size()) - 1;
	refresh();
}

void CrossMapDialog::removeSelected()
{
	if (m_selected < 0 || m_selected >= int(m_items.size()))
		return;
	m_items.erase(m_items.begin() + m_selected);
	m_selected = std::min(m_selected, int(m_items.size()) - 1);
	refresh();
}

void CrossMapDialog::onAutoClick(double u, double v)
{
	// a click inside an outline selects it
	for (size_t i = 0; i < m_items.size(); ++i)
		if (ghost::insideOrNear(m_items[i].poly, u, v, 0.0))
		{
			m_selected = int(i);
			refresh();
			return;
		}
	const double thr = m_autoThr->value() / 100.0;
	if (m_selected >= 0 && m_selected < int(m_items.size()))
	{
		// extend the selected outline by the area at the click (its side)
		Item& it = m_items[size_t(m_selected)];
		int side = resolvedSide(it);
		if (side < 0)
		{
			const ghost::Polygon a = ghost::autoRegion(m_map, 0, u, v, thr, it.rect);
			const ghost::Polygon b = ghost::autoRegion(m_map, 1, u, v, thr, it.rect);
			side = (a.empty() ? 0 : ghost::polygonSums(m_map, a)[0]) >= (b.empty() ? 0 : ghost::polygonSums(m_map, b)[1]) ? 0 : 1;
		}
		const ghost::Polygon add = ghost::autoRegion(m_map, side, u, v, thr, it.rect);
		if (add.empty())
		{
			m_info->setText("<span style='color:#d33'>Na tomto mieste nie sú prechody z rovnakej strany ako vybraný obrys.</span>");
			return;
		}
		std::vector<std::array<double, 2>> pts(it.poly.begin(), it.poly.end());
		pts.insert(pts.end(), add.begin(), add.end());
		if (it.rect)
		{
			double u0 = pts[0][0], u1 = u0, v0 = pts[0][1], v1 = v0;
			for (const auto& q : pts)
				u0 = std::min(u0, q[0]), u1 = std::max(u1, q[0]), v0 = std::min(v0, q[1]), v1 = std::max(v1, q[1]);
			it.poly = ghost::Polygon{{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
		}
		else
			it.poly = ghost::hullOf(pts);
		it.suggested = false;
		refresh();
		return;
	}
	// a new outline from the brighter side at the click
	const ghost::Polygon a = ghost::autoRegion(m_map, 0, u, v, thr, m_autoRect->isChecked());
	const ghost::Polygon b = ghost::autoRegion(m_map, 1, u, v, thr, m_autoRect->isChecked());
	const uint64_t sa = a.empty() ? 0 : ghost::polygonSums(m_map, a)[0];
	const uint64_t sb = b.empty() ? 0 : ghost::polygonSums(m_map, b)[1];
	if (sa == 0 && sb == 0)
	{
		m_info->setText("<span style='color:#d33'>Na tomto mieste nie sú žiadne prechody lúčov.</span>");
		return;
	}
	addOutline(sa >= sb ? a : b, m_autoRect->isChecked());
}

void CrossMapDialog::onSuggest()
{
	if (!m_cb.suggest)
		return;
	std::vector<ghost::Suggestion> mirrors, openings;
	if (!m_cb.suggest(mirrors, openings))
		return;
	m_openings.clear();
	for (const auto& s : openings)
		m_openings.push_back(s.region.poly);
	int added = 0;
	for (const auto& s : mirrors)
	{
		// skip suggestions whose center lies in an existing outline
		double u0, u1, v0, v1;
		bboxOf(s.region.poly, u0, u1, v0, v1);
		bool dup = false;
		for (const Item& it : m_items)
			dup = dup || ghost::insideOrNear(it.poly, 0.5 * (u0 + u1), 0.5 * (v0 + v1), 0.0);
		if (dup)
			continue;
		Item it;
		it.poly = s.region.poly;
		it.rect = s.region.poly.size() == 4;
		it.sideMode = s.region.side == 0 ? 1 : 2;
		it.suggested = true;
		it.support = s.support;
		m_items.push_back(it);
		++added;
	}
	if (added)
		m_selected = int(m_items.size()) - 1;
	refresh();
	m_info->setText(m_info->text() +
	                QString("<br>Návrh: pridaných zrkadiel %1, vynechaných otvorov (dvere, okná) %2.").arg(added).arg(openings.size()));
}

void CrossMapDialog::onPreview()
{
	if (!m_cb.preview || m_items.empty())
		return;
	const long long n = m_cb.preview(regions(), filterParams());
	if (n >= 0)
		m_btnPreview->setText(QString("Náhľad v 3D (%L1 b.)").arg(n));
}

int CrossMapDialog::resolvedSide(const Item& it) const
{
	switch (it.sideMode)
	{
	case 1:
		return 0;
	case 2:
		return 1;
	case 3:
		return -1;
	default:
		return ghost::dominantSide(m_map, it.poly);
	}
}

void CrossMapDialog::refresh()
{
	m_outlinePolys.clear();
	m_outlineRects.clear();
	for (const Item& it : m_items)
	{
		m_outlinePolys.push_back(it.poly);
		m_outlineRects.push_back(it.rect && it.poly.size() == 4);
	}
	m_view->setOutlines(&m_outlinePolys, &m_outlineRects, &m_openings, m_selected);
	if (m_selected >= 0)
		m_hint->setText(QString("<b>Vybraný obrys %1</b> – ťahaj biele úchyty (rohy, hrany)%2. <b>N</b> = nový obrys.")
		                    .arg(m_selected + 1)
		                    .arg(m_toolAuto->isChecked() ? QString("; klik do svetlej oblasti ho rozšíri") : QString()));
	else
		m_hint->setText(m_toolAuto->isChecked() ? QString("Klik do svetlej oblasti začne <b>nový obrys</b>; ďalšie kliky ho rozširujú.")
		                                        : QString());

	m_list->blockSignals(true);
	m_list->clear();
	uint64_t total = 0;
	for (size_t i = 0; i < m_items.size(); ++i)
	{
		const Item& it = m_items[i];
		double u0, u1, v0, v1;
		bboxOf(it.poly, u0, u1, v0, v1);
		const auto s = ghost::polygonSums(m_map, it.poly);
		const int sd = resolvedSide(it);
		const uint64_t n = sd < 0 ? s[0] + s[1] : s[size_t(sd)];
		total += n;
		QString txt = QString("%1 · %2 × %3 m · %4 · ~%L5 b.")
		                  .arg(i + 1)
		                  .arg(u1 - u0, 0, 'f', 2)
		                  .arg(v1 - v0, 0, 'f', 2)
		                  .arg(sd < 0 ? QString("obe") : QString(kSideName[sd]))
		                  .arg(qulonglong(n));
		if (it.suggested)
			txt += QString(" · návrh (%1)").arg(it.support, 0, 'f', 2);
		const uint64_t lo = std::min(s[0], s[1]), hi = std::max(s[0], s[1]);
		if (hi > 0 && lo * 5 > hi)
			txt += " · pozor, obe strany";
		m_list->addItem(txt);
	}
	m_list->setCurrentRow(m_selected);
	m_list->blockSignals(false);

	m_blockSide = true;
	m_side->setEnabled(m_selected >= 0);
	if (m_selected >= 0)
		m_side->setCurrentIndex(m_items[size_t(m_selected)].sideMode);
	m_blockSide = false;
	m_btnRemove->setEnabled(m_selected >= 0);
	m_ok->setEnabled(!m_items.empty());
	m_btnPreview->setEnabled(!m_items.empty() && m_cb.preview != nullptr);
	m_btnPreview->setText("Náhľad v 3D");

	m_info->setText(QString("Body s polohou skenera: %L1, bez polohy: %L2 (nefiltrujú sa)<br>%3")
	                    .arg(qulonglong(m_map.posed))
	                    .arg(qulonglong(m_map.noPose))
	                    .arg(m_items.empty() ? QString("Označ obrys zrkadla, alebo „Navrhnúť všetky zrkadlá“.")
	                                         : QString("Obrysov: %1 → približne <b>%L2</b> bodov").arg(m_items.size()).arg(qulonglong(total))));
}

std::vector<ghost::Region> CrossMapDialog::regions() const
{
	std::vector<ghost::Region> out;
	for (const Item& it : m_items)
	{
		ghost::Region r;
		r.poly = it.poly;
		r.side = resolvedSide(it);
		out.push_back(r);
	}
	return out;
}

ghost::FilterParams CrossMapDialog::filterParams() const
{
	ghost::FilterParams p;
	p.buffer = m_buffer->value() / 100.0;
	p.eps = m_eps->value() / 100.0;
	p.growRadius = m_grow->isChecked() ? m_growRadius->value() / 100.0 : 0.0;
	saveSettings();
	return p;
}

void CrossMapDialog::keyPressEvent(QKeyEvent* e)
{
	switch (e->key())
	{
	case Qt::Key_1:
		m_toolAuto->setChecked(true);
		return;
	case Qt::Key_2:
		m_toolRect->setChecked(true);
		return;
	case Qt::Key_3:
		m_toolPoly->setChecked(true);
		return;
	case Qt::Key_N:
		newOutline();
		return;
	case Qt::Key_Return:
	case Qt::Key_Enter:
		if (m_view->hasDraft())
			m_view->closeDraft();
		else if (!m_items.empty())
			accept();
		return;
	case Qt::Key_Backspace:
		if (m_view->hasDraft())
			m_view->removeLastVertex();
		else
			removeSelected();
		return;
	case Qt::Key_Escape:
		// only cancels a drawing in progress: closing the dialog would throw the outlines away
		m_view->cancelDraft();
		return;
	case Qt::Key_Delete:
		return; // deliberately unused (in CloudCompare Delete removes the selected entity)
	default:
		QDialog::keyPressEvent(e);
	}
}

void CrossMapDialog::closeEvent(QCloseEvent* e)
{
	saveSettings();
	QDialog::closeEvent(e);
}

void CrossMapDialog::loadSettings()
{
	QSettings s;
	s.beginGroup("qGhostFilter");
	m_autoRect->setChecked(s.value("autoRect", true).toBool());
	m_autoThr->setValue(s.value("autoThreshold", 15.0).toDouble());
	m_buffer->setValue(s.value("buffer", 5.0).toDouble());
	m_eps->setValue(s.value("eps", 3.0).toDouble());
	m_grow->setChecked(s.value("grow", true).toBool());
	m_growRadius->setValue(s.value("growRadius", 5.0).toDouble());
	m_growRadius->setEnabled(m_grow->isChecked());
	const int tool = s.value("tool", 0).toInt();
	(tool == 1 ? m_toolRect : tool == 2 ? m_toolPoly : m_toolAuto)->setChecked(true);
	s.endGroup();
}

void CrossMapDialog::saveSettings() const
{
	QSettings s;
	s.beginGroup("qGhostFilter");
	s.setValue("autoRect", m_autoRect->isChecked());
	s.setValue("autoThreshold", m_autoThr->value());
	s.setValue("buffer", m_buffer->value());
	s.setValue("eps", m_eps->value());
	s.setValue("grow", m_grow->isChecked());
	s.setValue("growRadius", m_growRadius->value());
	s.setValue("tool", m_toolRect->isChecked() ? 1 : m_toolPoly->isChecked() ? 2 : 0);
	s.endGroup();
}
