#include "CrossMapDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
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

void MapView::setPolygon(const ghost::Polygon& poly)
{
	m_poly = poly;
	m_draft.clear();
	update();
	emit polygonChanged();
}

void MapView::clearPolygon()
{
	m_poly.clear();
	m_draft.clear();
	update();
	emit polygonChanged();
}

bool MapView::closePolygon()
{
	if (m_draft.size() < 3)
		return false;
	setPolygon(m_draft);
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
	for (size_t i = 0; i < m_marks.size(); ++i)
	{
		const QPointF c = toScreen(m_marks[i][0], m_marks[i][1]);
		p.drawLine(c + QPointF(-6, 0), c + QPointF(6, 0));
		p.drawLine(c + QPointF(0, -6), c + QPointF(0, 6));
		p.drawText(c + QPointF(7, -7), QString::number(i + 1));
	}

	auto drawPoly = [&](const ghost::Polygon& poly, bool closed, const QPen& pen) {
		if (poly.empty())
			return;
		QPainterPath path(toScreen(poly[0][0], poly[0][1]));
		for (size_t i = 1; i < poly.size(); ++i)
			path.lineTo(toScreen(poly[i][0], poly[i][1]));
		if (closed)
			path.closeSubpath();
		p.setPen(pen);
		p.setBrush(Qt::NoBrush);
		p.drawPath(path);
		p.setBrush(pen.color());
		for (const auto& q : poly)
			p.drawRect(QRectF(toScreen(q[0], q[1]) - QPointF(2.5, 2.5), QSizeF(5, 5)));
	};
	drawPoly(m_poly, true, QPen(QColor(255, 235, 0), 2));
	if (!m_draft.empty())
	{
		ghost::Polygon d = m_draft;
		double u, v;
		toPlane(m_mouse, u, v);
		d.push_back({u, v});
		drawPoly(d, false, QPen(QColor(255, 235, 0), 1.5, Qt::DashLine));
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
			setPolygon(ghost::Polygon{{ua, va}, {ub, va}, {ub, vb}, {ua, vb}});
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
		closePolygon();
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
                               const QString& planeText)
    : QDialog(parent)
    , m_map(map)
{
	setWindowTitle("Ghosty – mapa prechodov lúčov");
	resize(1150, 760);
	auto* main = new QHBoxLayout(this);

	m_view = new MapView;
	m_view->setMap(&m_map, marks);
	main->addWidget(m_view, 1);

	auto* side = new QVBoxLayout;
	main->addLayout(side);

	auto* legend = new QLabel(QString("<b>%1</b><br>"
	                                  "Miesta, kde lúče skenera prešli rovinou k bodom za ňou.<br>"
	                                  "<span style='color:#ff8c00'>■</span> lúče z jednej strany, "
	                                  "<span style='color:#00aaff'>■</span> z druhej, sivá = body v rovine (stena, rám).<br>"
	                                  "<b>Zrkadlo</b> svieti len jednou farbou (z druhej strany je stena). "
	                                  "Dvere a okná majú prechody z oboch strán – tie neoznačuj.<br>"
	                                  "Koliesko = zoom, pravé tlačidlo = posun.")
	                              .arg(planeText));
	legend->setWordWrap(true);
	legend->setMinimumWidth(300);
	legend->setMaximumWidth(340);
	side->addWidget(legend);

	auto* gTool = new QGroupBox("Obrys zrkadla");
	auto* lTool = new QVBoxLayout(gTool);
	m_toolAuto = new QRadioButton("Automaticky – klikni do svetlej oblasti");
	m_toolRect = new QRadioButton("Obdĺžnik – ťahaj myšou");
	m_toolPoly = new QRadioButton("Polygón – klikaj vrcholy, dvojklik uzavrie");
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
	m_autoThr->setValue(20);
	m_autoThr->setSuffix(" %");
	m_autoThr->setToolTip("Hranica oblasti: bunky s hustotou prechodov aspoň toľko % z maxima okolo kliknutia");
	fAuto->addRow("Prah hustoty:", m_autoThr);
	lTool->addLayout(fAuto);
	lTool->addWidget(m_toolRect);
	lTool->addWidget(m_toolPoly);
	auto* btnClear = new QPushButton("Vymazať obrys");
	lTool->addWidget(btnClear);
	side->addWidget(gTool);

	auto* gPar = new QGroupBox("Filter");
	auto* fPar = new QFormLayout(gPar);
	m_side = new QComboBox;
	m_side->addItem("automaticky (prevládajúca)");
	m_side->addItem("len oranžová");
	m_side->addItem("len modrá");
	m_side->addItem("obe strany");
	m_side->setToolTip("Lúče z ktorej strany roviny sa filtrujú.\nZrkadlo: strana, z ktorej skener do zrkadla videl (automaticky).");
	fPar->addRow("Lúče:", m_side);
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
	side->addWidget(gPar);

	m_info = new QLabel;
	m_info->setWordWrap(true);
	m_info->setMaximumWidth(340);
	side->addWidget(m_info);
	m_cursor = new QLabel;
	side->addWidget(m_cursor);
	side->addStretch(1);

	auto* buttons = new QDialogButtonBox;
	m_ok = buttons->addButton("Odfiltrovať", QDialogButtonBox::AcceptRole);
	buttons->addButton("Zrušiť", QDialogButtonBox::RejectRole);
	side->addWidget(buttons);
	connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
	connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

	auto toolChanged = [this]() {
		m_view->setTool(m_toolAuto->isChecked() ? MapView::AUTO : m_toolRect->isChecked() ? MapView::RECT : MapView::POLY);
	};
	connect(m_toolAuto, &QRadioButton::toggled, this, toolChanged);
	connect(m_toolRect, &QRadioButton::toggled, this, toolChanged);
	connect(m_toolPoly, &QRadioButton::toggled, this, toolChanged);
	connect(btnClear, &QPushButton::clicked, m_view, &MapView::clearPolygon);
	connect(m_view, &MapView::polygonChanged, this, &CrossMapDialog::updateInfo);
	connect(m_view, &MapView::autoClicked, this, &CrossMapDialog::onAutoClick);
	connect(m_view, &MapView::cursorMoved, this, [this](double u, double v) {
		m_cursor->setText(QString("u = %1 m, v = %2 m").arg(u, 0, 'f', 2).arg(v, 0, 'f', 2));
	});
	auto redoAuto = [this]() {
		if (m_hasAuto && m_toolAuto->isChecked())
			onAutoClick(m_lastAutoU, m_lastAutoV);
	};
	connect(m_autoRect, &QCheckBox::toggled, this, redoAuto);
	connect(m_autoThr, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, redoAuto);
	connect(m_side, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { updateInfo(); });

	loadSettings();
	updateInfo();
}

void CrossMapDialog::onAutoClick(double u, double v)
{
	m_lastAutoU = u, m_lastAutoV = v;
	m_hasAuto = true;
	// region from the side chosen by the user, otherwise the side that is brighter at the click
	int side = m_side->currentIndex() == 1 ? 0 : m_side->currentIndex() == 2 ? 1 : -2;
	if (side == -2)
	{
		const ghost::Polygon a = ghost::autoRegion(m_map, 0, u, v, m_autoThr->value() / 100.0, m_autoRect->isChecked());
		const ghost::Polygon b = ghost::autoRegion(m_map, 1, u, v, m_autoThr->value() / 100.0, m_autoRect->isChecked());
		const uint64_t sa = a.empty() ? 0 : ghost::polygonSums(m_map, a)[0];
		const uint64_t sb = b.empty() ? 0 : ghost::polygonSums(m_map, b)[1];
		if (sa == 0 && sb == 0)
		{
			m_info->setText("<span style='color:#d33'>Na tomto mieste nie sú žiadne prechody lúčov.</span>");
			return;
		}
		m_view->setPolygon(sa >= sb ? a : b);
		return;
	}
	const ghost::Polygon poly = ghost::autoRegion(m_map, side, u, v, m_autoThr->value() / 100.0, m_autoRect->isChecked());
	if (poly.empty())
	{
		m_info->setText("<span style='color:#d33'>Na tomto mieste nie sú žiadne prechody lúčov.</span>");
		return;
	}
	m_view->setPolygon(poly);
}

int CrossMapDialog::chosenSide() const
{
	switch (m_side->currentIndex())
	{
	case 1:
		return 0;
	case 2:
		return 1;
	case 3:
		return -1;
	default:
		return ghost::dominantSide(m_map, m_view->polygon());
	}
}

void CrossMapDialog::updateInfo()
{
	const ghost::Polygon& poly = m_view->polygon();
	m_ok->setEnabled(poly.size() >= 3);
	QString head = QString("Body s polohou skenera: %L1, bez polohy: %L2 (nefiltrujú sa)<br>")
	                   .arg(qulonglong(m_map.posed))
	                   .arg(qulonglong(m_map.noPose));
	if (poly.size() < 3)
	{
		m_info->setText(head + "Nakresli obrys zrkadla.");
		return;
	}
	double umin = poly[0][0], umax = umin, vmin = poly[0][1], vmax = vmin;
	for (const auto& q : poly)
		umin = std::min(umin, q[0]), umax = std::max(umax, q[0]), vmin = std::min(vmin, q[1]), vmax = std::max(vmax, q[1]);
	const auto s = ghost::polygonSums(m_map, poly);
	const int side = chosenSide();
	QString warn;
	const uint64_t lo = std::min(s[0], s[1]), hi = std::max(s[0], s[1]);
	if (hi > 0 && lo * 5 > hi)
		warn = "<br><span style='color:#d80'>Obrysom prechádzajú lúče z oboch strán – nie sú to dvere alebo okno?</span>";
	const QString sideText = side < 0 ? QString("obe strany") : QString(kSideName[side]);
	const uint64_t expected = side < 0 ? s[0] + s[1] : s[size_t(side)];
	m_info->setText(head + QString("Obrys %1 × %2 m (%3 vrcholov)<br>"
	                               "Prechody v obryse: <span style='color:#ff8c00'>%L4</span> / <span style='color:#00aaff'>%L5</span><br>"
	                               "Filtrujú sa lúče: <b>%6</b> → približne <b>%L7</b> bodov%8")
	                           .arg(umax - umin, 0, 'f', 2)
	                           .arg(vmax - vmin, 0, 'f', 2)
	                           .arg(poly.size())
	                           .arg(qulonglong(s[0]))
	                           .arg(qulonglong(s[1]))
	                           .arg(sideText)
	                           .arg(qulonglong(expected))
	                           .arg(warn));
}

const ghost::Polygon& CrossMapDialog::polygon() const
{
	return m_view->polygon();
}

ghost::FilterParams CrossMapDialog::filterParams() const
{
	ghost::FilterParams p;
	p.side = chosenSide();
	p.buffer = m_buffer->value() / 100.0;
	p.eps = m_eps->value() / 100.0;
	saveSettings();
	return p;
}

void CrossMapDialog::keyPressEvent(QKeyEvent* e)
{
	if (m_toolPoly->isChecked())
	{
		if (e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter)
		{
			if (m_view->closePolygon())
				return;
		}
		else if (e->key() == Qt::Key_Backspace)
		{
			m_view->removeLastVertex();
			return;
		}
	}
	if (e->key() == Qt::Key_Delete)
	{
		m_view->clearPolygon();
		return;
	}
	if ((e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) && m_view->polygon().size() < 3)
		return; // do not accept without a polygon
	QDialog::keyPressEvent(e);
}

void CrossMapDialog::loadSettings()
{
	QSettings s;
	s.beginGroup("qGhostFilter");
	m_autoRect->setChecked(s.value("autoRect", true).toBool());
	m_autoThr->setValue(s.value("autoThreshold", 20.0).toDouble());
	m_buffer->setValue(s.value("buffer", 5.0).toDouble());
	m_eps->setValue(s.value("eps", 3.0).toDouble());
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
	s.setValue("tool", m_toolRect->isChecked() ? 1 : m_toolPoly->isChecked() ? 2 : 0);
	s.endGroup();
}
