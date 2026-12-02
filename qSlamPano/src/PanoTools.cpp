// SLAM panorámy - nástroje v panoráme: meranie, kresba, úprava vrcholov, pasport, štetec
// klasifikácie, rozmazanie, GCP
#include "PanoDock.h"
#include "PanoShared.h"

#include "CCCompat.h"

// CloudCompare
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ScalarField.h>

// Qt
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGuiApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QSettings>
#include <QSpinBox>
#include <QToolButton>
#include <QUrl>

#include <algorithm>
#include <cmath>
#include <limits>

using namespace panocore;
using namespace panoshared;

namespace
{
//! najbližší bod úsečky ab k lúču C + t d (t > 0)
Vec3 closestOnSegment(const Vec3& C, const Vec3& d, const Vec3& a, const Vec3& b)
{
	const Vec3 u = sub(b, a), w0 = sub(a, C);
	const double A = dot(u, u), B = dot(u, d), Cc = dot(d, d), D = dot(u, w0), E = dot(d, w0);
	const double den = A * Cc - B * B;
	double s = den > 1e-12 ? (B * E - Cc * D) / den : 0.0;
	s = std::min(1.0, std::max(0.0, s));
	return add(a, mul(u, s));
}

bool inPolygon(const std::vector<QPointF>& poly, const QPointF& p)
{
	bool in = false;
	for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
		if ((poly[i].y() > p.y()) != (poly[j].y() > p.y()) &&
		    p.x() < (poly[j].x() - poly[i].x()) * (p.y() - poly[i].y()) / (poly[j].y() - poly[i].y()) + poly[i].x())
			in = !in;
	return in;
}

int classValue(const QString& text)
{
	bool ok = false;
	const int v = text.section(' ', 0, 0).toInt(&ok);
	return ok ? v : -1;
}
} // namespace

// =============================================================================================
// výber bodu

bool PanoDock::pickAt(const QPointF& pos, Vec3& P) const
{
	if (!m_depth || m_dataStation != m_cur || !depthCloud())
		return false;
	uint32_t id = 0;
	return m_depth->pick(m_view->rayAt(pos), id, P);
}

bool PanoDock::drawPoint(const QPointF& pos, Vec3& P, QString* how) const
{
	if (m_cur < 0)
		return false;
	const Vec3& C = m_st[size_t(m_cur)].C;
	const Vec3 d = m_view->rayAt(pos);
	bool have = false;
	QString h;
	// prichytenie: vrchol (10 px), potom čiara (6 px)
	if (m_chkSnap->isChecked())
	{
		double best = 10.0;
		auto tryVertex = [&](const Vec3& v) {
			QPointF q;
			if (norm(sub(v, C)) > m_radius->value() || !m_view->project(v, q))
				return;
			const double dist = std::hypot(q.x() - pos.x(), q.y() - pos.y());
			if (dist < best)
			{
				best = dist;
				P = v;
				have = true;
				h = "vrchol";
			}
		};
		if (m_lines)
			for (const auto& L : m_lines->pts)
				for (const Vec3& v : L)
					tryVertex(v);
		for (const Vec3& v : m_draft)
			tryVertex(v);
		if (!have && m_lines)
		{
			double bestL = 6.0;
			for (size_t li = 0; li < m_lines->pts.size(); ++li)
			{
				const auto& L = m_lines->pts[li];
				const size_t nseg = m_lines->closed[li] && L.size() > 2 ? L.size() : L.size() - 1;
				for (size_t k = 0; k < nseg; ++k)
				{
					const Vec3& a = L[k];
					const Vec3& b = L[(k + 1) % L.size()];
					if (norm(sub(a, C)) > m_radius->value() && norm(sub(b, C)) > m_radius->value())
						continue;
					const Vec3 q3 = closestOnSegment(C, d, a, b);
					QPointF q;
					if (!m_view->project(q3, q))
						continue;
					const double dist = std::hypot(q.x() - pos.x(), q.y() - pos.y());
					if (dist < bestL)
					{
						bestL = dist;
						P = q3;
						have = true;
						h = "čiara";
					}
				}
			}
		}
	}
	if (!have && pickAt(pos, P))
	{
		have = true;
		h = "mračno";
	}
	// obmedzenia
	const int con = m_draft.empty() ? 0 : m_constraint->currentIndex();
	if (con == 1)
	{
		const double z0 = m_draft.front()[2];
		if (have && h == "vrchol")
			P[2] = z0;
		else if (std::abs(d[2]) > 1e-6 && (z0 - C[2]) / d[2] > 0)
		{
			P = add(C, mul(d, (z0 - C[2]) / d[2]));
			have = true;
		}
		h += h.isEmpty() ? "vodorovne" : ", vodorovne";
	}
	else if (con == 2)
	{
		const Vec3& last = m_draft.back();
		// najbližší bod zvislice cez posledný vrchol k lúču
		const Vec3 Pv = closestOnSegment(C, d, add(last, {0, 0, -1000}), add(last, {0, 0, 1000}));
		P = {last[0], last[1], Pv[2]};
		have = true;
		h = "zvislo";
	}
	else if (con == 3 && have && m_draft.size() >= 2)
	{
		const Vec3& a = m_draft[m_draft.size() - 2];
		const Vec3& b = m_draft.back();
		double ux = b[0] - a[0], uy = b[1] - a[1];
		const double ul = std::hypot(ux, uy);
		if (ul > 1e-6)
		{
			ux /= ul, uy /= ul;
			const double ox = P[0] - b[0], oy = P[1] - b[1];
			const double along = ox * ux + oy * uy, across = -ox * uy + oy * ux;
			if (std::abs(along) > std::abs(across))
				P = {b[0] + along * ux, b[1] + along * uy, P[2]};
			else
				P = {b[0] - across * uy, b[1] + across * ux, P[2]};
			h += ", pravouhlo";
		}
	}
	if (how)
		*how = h;
	return have;
}

// =============================================================================================
// udalosti myši a klávesnice

bool PanoDock::onPress(QPointF pos, Qt::MouseButton, Qt::KeyboardModifiers mods)
{
	if (m_cur < 0)
		return false;
	switch (m_tool)
	{
	case T_EDIT:
	{
		int l, v;
		if (!hotVertex(pos, l, v))
			return false;
		m_editLine = l;
		m_editVertex = v;
		m_editDrag = true;
		return true;
	}
	case T_BRUSH:
		if (!m_grid || m_grid->stride() > 1 || !m_lc || m_lc->thinned() || !m_cimg)
		{
			status("Štetec potrebuje mračno v plnej hustote a jeho obraz: Index = plná hustota, Okolo stan. = všetky, Pripraviť.");
			return false;
		}
		m_painting = true;
		m_stroke.clear();
		m_strokeSet.clear();
		paintAt(pos);
		return true;
	case T_BLUR:
		m_rectStart = pos;
		m_rectDrag = false;
		Q_UNUSED(mods);
		return true;
	default:
		return false;
	}
}

void PanoDock::onDragged(QPointF pos, Qt::KeyboardModifiers mods)
{
	if (m_tool == T_EDIT && m_editDrag)
	{
		Vec3 P;
		if (pickAt(pos, P))
		{
			if ((mods & Qt::ShiftModifier) && m_lines && m_editLine < int(m_lines->pts.size()))
				P[2] = m_lines->pts[size_t(m_editLine)][size_t(m_editVertex)][2];
			m_view->setDraft({}, true, P, false);
		}
	}
	else if (m_tool == T_BRUSH && m_painting)
		paintAt(pos);
	else if (m_tool == T_BLUR)
	{
		if ((pos - m_rectStart).manhattanLength() > 6)
			m_rectDrag = true;
		if (m_rectDrag)
			m_view->setRectPreview(true, QRectF(m_rectStart, pos).normalized());
	}
}

void PanoDock::onReleased(QPointF pos, Qt::KeyboardModifiers mods)
{
	if (m_tool == T_EDIT && m_editDrag)
	{
		m_editDrag = false;
		m_view->setDraft({}, false, {0, 0, 0}, false);
		Vec3 P;
		if (m_lines && m_editLine >= 0 && m_editLine < int(m_lines->ids.size()) && pickAt(pos, P))
		{
			if (mods & Qt::ShiftModifier)
				P[2] = m_lines->pts[size_t(m_editLine)][size_t(m_editVertex)][2];
			moveVertex(m_lines->ids[size_t(m_editLine)], unsigned(m_editVertex), P, true);
		}
		else
			status("Vrchol sa nepresunul – pod kurzorom nie je bod mračna.");
	}
	else if (m_tool == T_BRUSH && m_painting)
		endStroke();
	else if (m_tool == T_BLUR)
	{
		m_view->setRectPreview(false, {});
		const Station& st = m_st[size_t(m_cur)];
		auto camDir = [&](const QPointF& q) {
			const Vec3 d = toCamera(st.R, m_view->rayAt(q));
			return mul(d, 1.0 / norm(d));
		};
		if (m_rectDrag)
		{
			const QRectF r = QRectF(m_rectStart, pos).normalized();
			std::vector<Vec3> poly;
			for (int k = 0; k < 4; ++k)
				poly.push_back(camDir(r.topLeft() + QPointF(r.width() * k / 4.0, 0)));
			for (int k = 0; k < 4; ++k)
				poly.push_back(camDir(r.topRight() + QPointF(0, r.height() * k / 4.0)));
			for (int k = 0; k < 4; ++k)
				poly.push_back(camDir(r.bottomRight() - QPointF(r.width() * k / 4.0, 0)));
			for (int k = 0; k < 4; ++k)
				poly.push_back(camDir(r.bottomLeft() - QPointF(0, r.height() * k / 4.0)));
			addBlur2D(poly);
		}
		else if (mods & Qt::ShiftModifier)
		{
			Vec3 P;
			if (pickAt(pos, P))
				addBlur3D(P, 0.6);
			else
				status("Pod kurzorom nie je bod mračna – priestorové rozmazanie potrebuje mračno.");
		}
		else
		{
			std::vector<Vec3> poly;
			const double r = m_blurSize->value();
			for (int k = 0; k < 24; ++k)
				poly.push_back(camDir(pos + QPointF(r * std::cos(2 * kPi * k / 24), r * std::sin(2 * kPi * k / 24))));
			addBlur2D(poly);
		}
		m_rectDrag = false;
	}
}

void PanoDock::onClicked(QPointF pos, Qt::KeyboardModifiers mods)
{
	if (m_cur < 0)
		return;
	if (m_tool == T_DRAW)
	{
		Vec3 P;
		QString how;
		if (!drawPoint(pos, P, &how))
		{
			status("Pod kurzorom nie je bod mračna ani čiara (pri vodorovnom obmedzení klikni pod obzor).");
			return;
		}
		m_draft.push_back(P);
		updateDraft(false, P);
		status(QString("Vrchol %1 (%2): %3  %4  %5   Enter = koniec, C = uzavrieť, Backspace = späť, Esc = zrušiť")
		           .arg(m_draft.size())
		           .arg(how, fmt(P[0]), fmt(P[1]), fmt(P[2])));
		return;
	}
	Vec3 P;
	if (!pickAt(pos, P))
	{
		const Vec3 d = m_view->rayAt(pos);
		status(QString("Smer: azimut %1°, sklon %2°. %3")
		           .arg(fmt(azimuthDeg(std::atan2(d[1], d[0])), 2), fmt(std::atan2(d[2], std::hypot(d[0], d[1])) / kDeg, 2))
		           .arg(m_grid ? QString("Pod kurzorom nie je bod mračna (v dosahu).") : QString("Na meranie vyber mračno a stlač Pripraviť.")));
		return;
	}
	if (m_tool == T_OBJECT)
		addObject(P);
	else
		measure(P, (mods & Qt::ShiftModifier) != 0);
}

void PanoDock::onDoubleClicked(QPointF pos)
{
	if (m_cur < 0)
		return;
	if (m_tool == T_DRAW)
	{
		// dvojklik pridal kliknutím ten istý vrchol dvakrát
		if (m_draft.size() >= 2 && norm(sub(m_draft.back(), m_draft[m_draft.size() - 2])) < 0.01)
			m_draft.pop_back();
		finishDraft(false);
		return;
	}
	if (m_tool != T_MEASURE)
		return;
	Vec3 P;
	if (pickAt(pos, P))
	{
		int j = nearestStation(m_st, P);
		if (j == m_cur)
		{
			const Vec3 d = sub(P, m_st[size_t(m_cur)].C);
			j = stationToward(m_st, m_cur, std::atan2(d[1], d[0]));
		}
		if (j >= 0 && j != m_cur)
		{
			setStation(j);
			lookAt(P);
		}
		return;
	}
	const Vec3 d = m_view->rayAt(pos);
	const int j = stationToward(m_st, m_cur, std::atan2(d[1], d[0]));
	if (j >= 0)
		setStation(j);
}

void PanoDock::onHovered(QPointF pos, Qt::KeyboardModifiers)
{
	if (m_tool == T_DRAW)
	{
		Vec3 P;
		const bool ok = drawPoint(pos, P);
		updateDraft(ok, P);
	}
	else if (m_tool == T_EDIT)
		updateHandles(pos);
}

void PanoDock::onCommand(int key, Qt::KeyboardModifiers mods)
{
	switch (key)
	{
	case Qt::Key_F11:
		toggleFullscreen();
		break;
	case Qt::Key_M:
		m_panelBtn->toggle();
		break;
	case Qt::Key_Escape:
		if (!m_draft.empty())
		{
			m_draft.clear();
			updateDraft(false, {0, 0, 0});
			status("Kresba zrušená.");
		}
		else if (m_fsWin && m_fsWin->isVisible())
			toggleFullscreen();
		break;
	case Qt::Key_Return:
	case Qt::Key_Enter:
		if (m_tool == T_DRAW)
			finishDraft(false);
		break;
	case Qt::Key_C:
		if (m_tool == T_DRAW && !(mods & Qt::ControlModifier))
			finishDraft(true);
		break;
	case Qt::Key_Backspace:
		if (m_tool == T_DRAW && !m_draft.empty())
		{
			m_draft.pop_back();
			updateDraft(false, {0, 0, 0});
		}
		break;
	case Qt::Key_Z:
		if (mods & Qt::ControlModifier)
			undo();
		break;
	default:
		break;
	}
}

void PanoDock::onNavigate(int key)
{
	if (m_cur < 0)
		return;
	int j = -1;
	switch (key)
	{
	case Qt::Key_Left:
	case Qt::Key_PageUp:
		j = m_cur - 1;
		break;
	case Qt::Key_Right:
	case Qt::Key_PageDown:
		j = m_cur + 1;
		break;
	case Qt::Key_Up:
		j = stationToward(m_st, m_cur, m_view->yaw());
		break;
	case Qt::Key_Down:
		j = stationToward(m_st, m_cur, m_view->yaw() + kPi);
		break;
	default:
		break;
	}
	if (j >= 0 && j < int(m_st.size()))
		setStation(j);
}

// =============================================================================================
// meranie a kresba

void PanoDock::measure(const Vec3& P, bool distance)
{
	const double dist = norm(sub(P, m_st[size_t(m_cur)].C));
	QString msg, label;
	if (distance && m_haveLast)
	{
		const Vec3 d = sub(P, m_last);
		const double d3 = norm(d), dh = std::hypot(d[0], d[1]);
		label = QString("%1 m").arg(fmt(d3, 3));
		msg = QString("Vzdialenosť: šikmá %1 m, vodorovná %2 m, prevýšenie %3 m   (bod %4  %5  %6)")
		          .arg(fmt(d3), fmt(dh), fmt(d[2]))
		          .arg(fmt(P[0]), fmt(P[1]), fmt(P[2]));
		QGuiApplication::clipboard()->setText(fmt(d3));
	}
	else
	{
		label = QString("Z %1").arg(fmt(P[2], 2));
		msg = QString("Bod: X %1  Y %2  Z %3   (%4 m od stanoviska; skopírované do schránky, Shift+klik = vzdialenosť)")
		          .arg(fmt(P[0]), fmt(P[1]), fmt(P[2]))
		          .arg(fmt(dist, 2));
		QGuiApplication::clipboard()->setText(QString("%1\t%2\t%3").arg(fmt(P[0]), fmt(P[1]), fmt(P[2])));
	}
	m_last = P;
	m_haveLast = true;
	m_markers.push_back({P, label});
	if (m_markers.size() > 30)
		m_markers.erase(m_markers.begin());
	m_view->setMarkers(m_markers);
	status(msg);
	m_app->dispToConsole(tag() + msg);
}

void PanoDock::updateDraft(bool preview, const Vec3& p)
{
	m_view->setDraft(m_draft, preview, p, false);
}

void PanoDock::finishDraft(bool closed)
{
	if (m_draft.size() < 2)
	{
		status("Na čiaru treba aspoň 2 vrcholy.");
		return;
	}
	auto* ref = ccHObjectCaster::ToPointCloud(liveEntity(m_stationsId));
	ccHObject* group = liveEntity(m_drawId);
	if (!group)
	{
		group = ensureGroup(m_drawId, "Kresba z panorám", true);
		group->setMetaData("SlamPano.role", "draw");
	}
	const QString layer = m_layerCombo->currentText().trimmed().toUpper().replace(' ', '_');
	auto* vert = new ccPointCloud("vertices");
	if (ref)
		vert->copyGlobalShiftAndScale(*ref);
	vert->reserve(unsigned(m_draft.size()));
	for (const Vec3& p : m_draft)
		vert->addPoint(toPC(vert->toLocal3d(CCVector3d(p[0], p[1], p[2]))));
	vert->setEnabled(false);
	auto* pl = new ccPolyline(vert);
	pl->reserve(vert->size());
	pl->addPointIndex(0, vert->size());
	pl->setClosed(closed && m_draft.size() > 2);
	pl->addChild(vert);
	pl->copyGlobalShiftAndScale(*vert);
	pl->setColor(ccColor::Rgb(ColorCompType(m_drawColor.red()), ColorCompType(m_drawColor.green()), ColorCompType(m_drawColor.blue())));
	pl->showColors(true);
	pl->setWidth(2);
	pl->setName(QString("%1 %2").arg(layer).arg(group->getChildrenNumber() + 1));
	pl->setMetaData("SN_layer", layer);
	group->addChild(pl);
	m_app->addToDB(pl, false, true, false, true);
	QSettings s;
	s.setValue("qSlamPano/layer", layer);
	double len = 0;
	for (size_t i = 1; i < m_draft.size(); ++i)
		len += norm(sub(m_draft[i], m_draft[i - 1]));
	status(QString("Čiara %1: %2 vrcholov, dĺžka %3 m (vrstva %4)").arg(pl->getName()).arg(m_draft.size()).arg(fmt(len, 2), layer));
	m_draft.clear();
	updateDraft(false, {0, 0, 0});
	gatherLines(true);
	scheduleData(N_PIECES);
}

bool PanoDock::hotVertex(const QPointF& pos, int& line, int& vertex) const
{
	if (!m_lines || m_cur < 0)
		return false;
	const Vec3& C = m_st[size_t(m_cur)].C;
	double best = 9.0;
	bool found = false;
	for (size_t li = 0; li < m_lines->pts.size(); ++li)
		for (size_t k = 0; k < m_lines->pts[li].size(); ++k)
		{
			const Vec3& v = m_lines->pts[li][k];
			if (norm(sub(v, C)) > m_radius->value())
				continue;
			QPointF q;
			if (!m_view->project(v, q))
				continue;
			const double d = std::hypot(q.x() - pos.x(), q.y() - pos.y());
			if (d < best)
			{
				best = d;
				line = int(li);
				vertex = int(k);
				found = true;
			}
		}
	return found;
}

void PanoDock::updateHandles(const QPointF& pos)
{
	std::vector<Vec3> h;
	int hot = -1, hl = -1, hv = -1;
	const bool have = hotVertex(pos, hl, hv);
	if (m_lines && m_cur >= 0)
	{
		const Vec3& C = m_st[size_t(m_cur)].C;
		for (size_t li = 0; li < m_lines->pts.size() && h.size() < 3000; ++li)
			for (size_t k = 0; k < m_lines->pts[li].size(); ++k)
			{
				const Vec3& v = m_lines->pts[li][k];
				if (norm(sub(v, C)) > std::min(40.0, m_radius->value()))
					continue;
				if (have && int(li) == hl && int(k) == hv)
					hot = int(h.size());
				h.push_back(v);
			}
	}
	m_view->setHandles(h, hot);
}

void PanoDock::moveVertex(unsigned id, unsigned vertex, const Vec3& P, bool record)
{
	auto* pl = ccHObjectCaster::ToPolyline(liveEntity(id));
	if (!pl || vertex >= pl->size())
		return;
	auto* cloud = dynamic_cast<ccPointCloud*>(pl->getAssociatedCloud());
	if (!cloud)
	{
		status("Túto čiaru nejde upraviť (vrcholy nie sú mračno bodov).");
		return;
	}
	const unsigned gi = pl->getPointGlobalIndex(vertex);
	const CCVector3d oldG = cloud->toGlobal3d(*cloud->getPoint(gi));
	if (record)
		m_editUndo.push_back({id, vertex, {oldG.x, oldG.y, oldG.z}});
	*const_cast<CCVector3*>(cloud->getPointPersistentPtr(gi)) = toPC(cloud->toLocal3d(CCVector3d(P[0], P[1], P[2])));
	cloud->invalidateBoundingBox();
	pl->invalidateBoundingBox();
	m_app->redrawAll(false);
	if (record)
		status(QString("Vrchol %1 čiary %2 presunutý o %3 m (Ctrl+Z = späť)")
		           .arg(vertex + 1)
		           .arg(pl->getName(), fmt(norm(sub(P, {oldG.x, oldG.y, oldG.z})), 3)));
	gatherLines(true);
	scheduleData(N_PIECES);
}

// =============================================================================================
// pasport

void PanoDock::addObject(const Vec3& P)
{
	// ďalšie číslo: najväčšie číslo v pasporte + 1
	int next = 1;
	if (ccHObject* g = liveEntity(m_pasportId))
		for (unsigned c = 0; c < g->getChildrenNumber(); ++c)
			for (const QString& id : g->getChild(c)->getMetaData("SlamPano.ids").toStringList())
			{
				QString digits;
				for (QChar ch : id)
					if (ch.isDigit())
						digits += ch;
				next = std::max(next, digits.toInt() + 1);
			}
	QDialog dlg(this);
	dlg.setWindowTitle("Objekt pasportu");
	auto* f = new QFormLayout(&dlg);
	auto* type = new QComboBox(&dlg);
	type->setEditable(true);
	for (int i = 0; i < m_typeCombo->count(); ++i)
		type->addItem(m_typeCombo->itemText(i));
	type->setCurrentText(m_typeCombo->currentText());
	auto* num = new QLineEdit(QString::number(next), &dlg);
	auto* note = new QLineEdit(&dlg);
	f->addRow("Typ", type);
	f->addRow("Číslo", num);
	f->addRow("Poznámka", note);
	f->addRow(new QLabel(QString("X %1   Y %2   Z %3").arg(fmt(P[0]), fmt(P[1]), fmt(P[2])), &dlg));
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
	connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	f->addRow(bb);
	note->setFocus();
	if (dlg.exec() != QDialog::Accepted)
		return;
	addObjectData(P, type->currentText().trimmed().isEmpty() ? QString("Iné") : type->currentText().trimmed(), num->text().trimmed(), note->text());
}

void PanoDock::addObjectData(const Vec3& P, const QString& t, const QString& id, const QString& noteText)
{
	if (m_typeCombo->findText(t) < 0)
	{
		m_typeCombo->addItem(t);
		QStringList all;
		for (int i = 0; i < m_typeCombo->count(); ++i)
			all << m_typeCombo->itemText(i);
		QSettings s;
		s.setValue("qSlamPano/types", all);
	}
	m_typeCombo->setCurrentText(t);

	ccHObject* group = liveEntity(m_pasportId);
	if (!group)
	{
		group = ensureGroup(m_pasportId, "Pasport objektov (panorámy)", false);
		group->setMetaData("SlamPano.role", "pasport");
	}
	ccPointCloud* pc = nullptr;
	for (unsigned c = 0; c < group->getChildrenNumber() && !pc; ++c)
	{
		auto* cand = ccHObjectCaster::ToPointCloud(group->getChild(c));
		if (cand && cand->getMetaData("SlamPano.type").toString() == t)
			pc = cand;
	}
	const bool fresh = !pc;
	if (fresh)
	{
		pc = new ccPointCloud(t);
		if (auto* ref = ccHObjectCaster::ToPointCloud(liveEntity(m_stationsId)))
			pc->copyGlobalShiftAndScale(*ref);
		pc->setPointSize(9);
		pc->setMetaData("SlamPano.type", t);
		pc->setMetaData(kMeta, true);
	}
	if (!pc->reserve(pc->size() + 1))
		return;
	if (!pc->hasColors() && !pc->reserveTheRGBTable())
		return;
	pc->addPoint(toPC(pc->toLocal3d(CCVector3d(P[0], P[1], P[2]))));
	const QColor col = typeColor(t);
	pc->addColor(ccColor::Rgb(ColorCompType(col.red()), ColorCompType(col.green()), ColorCompType(col.blue())));
	pc->showColors(true);
	QStringList ids = pc->getMetaData("SlamPano.ids").toStringList(), notes = pc->getMetaData("SlamPano.notes").toStringList(),
	            sts = pc->getMetaData("SlamPano.stations").toStringList();
	ids << id;
	notes << noteText;
	sts << QString::number(m_st[size_t(m_cur)].index);
	pc->setMetaData("SlamPano.ids", ids);
	pc->setMetaData("SlamPano.notes", notes);
	pc->setMetaData("SlamPano.stations", sts);
	pc->invalidateBoundingBox();
	if (fresh)
	{
		group->addChild(pc);
		m_app->addToDB(pc, false, true, false, true);
	}
	m_app->redrawAll(false);
	refreshObjects();
	status(QString("Objekt %1 %2: %3  %4  %5").arg(ids.last(), t, fmt(P[0]), fmt(P[1]), fmt(P[2])));
}

bool PanoDock::objectAt(const QPointF& pos, ccPointCloud*& out, unsigned& idx) const
{
	ccHObject* g = liveEntity(m_pasportId);
	if (!g)
		return false;
	double best = 10.0;
	bool found = false;
	for (unsigned c = 0; c < g->getChildrenNumber(); ++c)
	{
		auto* pc = ccHObjectCaster::ToPointCloud(g->getChild(c));
		if (!pc)
			continue;
		for (unsigned i = 0; i < pc->size(); ++i)
		{
			const CCVector3d G = pc->toGlobal3d(*pc->getPoint(i));
			QPointF q;
			if (!m_view->project({G.x, G.y, G.z}, q))
				continue;
			const double d = std::hypot(q.x() - pos.x(), q.y() - pos.y());
			if (d < best)
			{
				best = d;
				out = pc;
				idx = i;
				found = true;
			}
		}
	}
	return found;
}

void PanoDock::editObject(ccPointCloud* pc, unsigned idx)
{
	QStringList ids = pc->getMetaData("SlamPano.ids").toStringList(), notes = pc->getMetaData("SlamPano.notes").toStringList();
	while (ids.size() < int(pc->size()))
		ids << QString();
	while (notes.size() < int(pc->size()))
		notes << QString();
	QDialog dlg(this);
	dlg.setWindowTitle("Objekt pasportu – " + pc->getMetaData("SlamPano.type").toString());
	auto* f = new QFormLayout(&dlg);
	auto* num = new QLineEdit(ids[int(idx)], &dlg);
	auto* note = new QLineEdit(notes[int(idx)], &dlg);
	f->addRow("Číslo", num);
	f->addRow("Poznámka", note);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
	connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	f->addRow(bb);
	if (dlg.exec() != QDialog::Accepted)
		return;
	ids[int(idx)] = num->text().trimmed();
	notes[int(idx)] = note->text();
	pc->setMetaData("SlamPano.ids", ids);
	pc->setMetaData("SlamPano.notes", notes);
	refreshObjects();
}

// =============================================================================================
// štetec klasifikácie

void PanoDock::paintAt(const QPointF& pos)
{
	ccPointCloud* pc = depthCloud();
	if (!pc || !m_lc || !m_cimg || m_cur < 0)
		return;
	const int cls = classValue(m_classCombo->currentText());
	if (cls < 0 || cls > 255)
	{
		status("Trieda musí začínať číslom 0–255.");
		return;
	}
	CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, "Classification");
	if (!sf)
	{
		if (QMessageBox::question(this, "Štetec klasifikácie", "Mračno nemá pole Classification. Vytvoriť ho (všetky body 1 = neklasifikované)?") !=
		    QMessageBox::Yes)
		{
			m_painting = false;
			return;
		}
		cccompat::setScalarFieldFn(pc, "Classification", pc->size(), [](size_t) { return 1.0; });
		sf = cccompat::sfByName(pc, "Classification");
		refillColorCombo();
		if (!sf)
			return;
	}
	const Station& st = m_st[size_t(m_cur)];
	const int H = m_cimg->H, W = m_cimg->W;
	// riadkový index lokálnych bodov (podľa riadku panorámy)
	if (m_rowStart.size() != size_t(H) + 1 || m_rowH != H)
	{
		m_rowH = H;
		std::vector<uint32_t> row(m_lc->size());
		m_rowStart.assign(size_t(H) + 1, 0);
		for (size_t i = 0; i < m_lc->size(); ++i)
		{
			double u, v;
			dirToPano(toCamera(st.R, m_lc->rel(i)), W, H, u, v);
			row[i] = uint32_t(std::min(H - 1, std::max(0, int(v))));
			++m_rowStart[row[i] + 1];
		}
		for (int r = 0; r < H; ++r)
			m_rowStart[size_t(r) + 1] += m_rowStart[size_t(r)];
		m_rowOrder.resize(m_lc->size());
		std::vector<uint32_t> fill(m_rowStart.begin(), m_rowStart.end() - 1);
		for (size_t i = 0; i < m_lc->size(); ++i)
			m_rowOrder[fill[row[i]]++] = uint32_t(i);
	}
	const Vec3 dw = m_view->rayAt(pos);
	const View lv = m_view->logicalView();
	const double rho = m_brushSize->value() * lv.radPerPixel();
	const double cosR = std::cos(rho);
	double u, v;
	dirToPano(toCamera(st.R, dw), W, H, u, v);
	const int band = int(std::ceil(rho / kPi * H)) + 1;
	const int r0 = std::max(0, int(v) - band), r1 = std::min(H - 1, int(v) + band);
	const bool nearPole = r0 == 0 || r1 == H - 1;
	size_t changed = 0;
	for (int r = (nearPole ? 0 : r0); r <= (nearPole ? H - 1 : r1); ++r)
		for (uint32_t k = m_rowStart[size_t(r)]; k < m_rowStart[size_t(r) + 1]; ++k)
		{
			const uint32_t i = m_rowOrder[k];
			const Vec3 d = m_lc->rel(i);
			const double dist = norm(d);
			if (dot(d, dw) < cosR * dist)
				continue;
			const double depth = m_cimg->depthAt(st, d);
			if (depth >= 0 && dist > depth * 1.02 + 0.08)
				continue; // za viditeľným povrchom
			const uint32_t id = m_lc->id(i);
			if (m_strokeSet.count(id))
				continue;
			const float old = sf->getValue(id);
			m_strokeSet.insert(id);
			if (std::lround(old) == cls)
				continue;
			m_stroke.push_back({id, old});
			sf->setValue(id, ScalarType(cls));
			++changed;
		}
	if (changed)
		status(QString("Štetec: trieda %1 – %2 bodov v ťahu").arg(cls).arg(m_stroke.size()));
}

void PanoDock::endStroke()
{
	m_painting = false;
	ccPointCloud* pc = depthCloud();
	if (m_stroke.empty() || !pc)
		return;
	m_brushUndo.push_back(m_stroke);
	if (CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, "Classification"))
		sf->computeMinAndMax();
	pc->colorsHaveChanged();
	m_app->redrawAll(false);
	status(QString("Štetec: %1 bodov zmenených na triedu %2 (Ctrl+Z = späť)").arg(m_stroke.size()).arg(classValue(m_classCombo->currentText())));
	m_app->dispToConsole(tag() + QString("Klasifikácia: %1 bodov -> trieda %2").arg(m_stroke.size()).arg(classValue(m_classCombo->currentText())));
	m_stroke.clear();
	m_strokeSet.clear();
	scheduleData(N_IMAGE);
}

void PanoDock::undo()
{
	if (m_tool == T_BRUSH && !m_brushUndo.empty())
	{
		ccPointCloud* pc = depthCloud();
		CCCoreLib::ScalarField* sf = pc ? cccompat::sfByName(pc, "Classification") : nullptr;
		if (!sf)
			return;
		const auto stroke = m_brushUndo.back();
		m_brushUndo.pop_back();
		for (const auto& e : stroke)
			sf->setValue(e.first, e.second);
		sf->computeMinAndMax();
		pc->colorsHaveChanged();
		m_app->redrawAll(false);
		scheduleData(N_IMAGE);
		status(QString("Späť: %1 bodov vrátených").arg(stroke.size()));
		return;
	}
	if (m_tool == T_DRAW && !m_draft.empty())
	{
		m_draft.pop_back();
		updateDraft(false, {0, 0, 0});
		return;
	}
	if (!m_editUndo.empty())
	{
		const EditUndo e = m_editUndo.back();
		m_editUndo.pop_back();
		moveVertex(e.id, e.vertex, e.old, false);
		status("Späť: vrchol vrátený.");
	}
}

// =============================================================================================
// rozmazanie

void PanoDock::addBlur2D(const std::vector<Vec3>& camDirs)
{
	if (m_cur < 0)
		return;
	m_blur2d[m_st[size_t(m_cur)].index].push_back(camDirs);
	saveBlur2D();
	gatherBlur();
	status("Oblasť rozmazaná v tejto panoráme (pravé tlačidlo na nej = zmazať).");
}

void PanoDock::addBlur3D(const Vec3& P, double size)
{
	ccHObject* group = liveEntity(m_blurId);
	if (!group)
	{
		group = ensureGroup(m_blurId, "Rozmazanie (panorámy)", false);
		group->setMetaData("SlamPano.role", "blur");
	}
	const Vec3& C = m_st[size_t(m_cur)].C;
	Vec3 n = sub(C, P);
	n = mul(n, 1.0 / norm(n));
	Vec3 u = cross(n, {0, 0, 1});
	if (norm(u) < 1e-6)
		u = {1, 0, 0};
	u = mul(u, 1.0 / norm(u));
	const Vec3 v = cross(u, n);
	const double h = size / 2;
	const Vec3 c[4] = {add(P, add(mul(u, -h), mul(v, -h))), add(P, add(mul(u, h), mul(v, -h))), add(P, add(mul(u, h), mul(v, h))),
	                   add(P, add(mul(u, -h), mul(v, h)))};
	auto* ref = ccHObjectCaster::ToPointCloud(liveEntity(m_stationsId));
	auto* vert = new ccPointCloud("vertices");
	if (ref)
		vert->copyGlobalShiftAndScale(*ref);
	vert->reserve(4);
	for (const Vec3& q : c)
		vert->addPoint(toPC(vert->toLocal3d(CCVector3d(q[0], q[1], q[2]))));
	vert->setEnabled(false);
	auto* pl = new ccPolyline(vert);
	pl->reserve(4);
	pl->addPointIndex(0, 4);
	pl->setClosed(true);
	pl->addChild(vert);
	pl->copyGlobalShiftAndScale(*vert);
	pl->setColor(ccColor::Rgb(255, 0, 255));
	pl->showColors(true);
	pl->setName(QString("Rozmazanie %1").arg(group->getChildrenNumber() + 1));
	group->addChild(pl);
	m_app->addToDB(pl, false, true, false, true);
	gatherBlur();
	status("Oblasť rozmazaná vo všetkých panorámach (skupina Rozmazanie).");
}

void PanoDock::removeBlurAt(const QPointF& pos)
{
	if (m_cur < 0)
		return;
	const Station& st = m_st[size_t(m_cur)];
	auto it = m_blur2d.find(st.index);
	if (it != m_blur2d.end())
		for (size_t k = 0; k < it->second.size(); ++k)
		{
			std::vector<QPointF> poly;
			for (const Vec3& d : it->second[k])
			{
				QPointF q;
				if (m_view->project(add(st.C, toWorld(st.R, d)), q))
					poly.push_back(q);
			}
			if (poly.size() >= 3 && inPolygon(poly, pos))
			{
				it->second.erase(it->second.begin() + std::ptrdiff_t(k));
				saveBlur2D();
				gatherBlur();
				status("Rozmazanie zmazané.");
				return;
			}
		}
	for (size_t k = 0; k < m_blurWorld.size(); ++k)
	{
		std::vector<QPointF> poly;
		for (const Vec3& p : m_blurWorld[k])
		{
			QPointF q;
			if (m_view->project(p, q))
				poly.push_back(q);
		}
		if (poly.size() >= 3 && inPolygon(poly, pos))
		{
			if (ccHObject* o = liveEntity(m_blurWorldIds[k]))
				m_app->removeFromDB(o);
			gatherBlur();
			status("Rozmazanie zmazané (vo všetkých panorámach).");
			return;
		}
	}
}

void PanoDock::saveBlur2D()
{
	ccHObject* group = liveEntity(m_blurId);
	if (!group)
	{
		group = ensureGroup(m_blurId, "Rozmazanie (panorámy)", false);
		group->setMetaData("SlamPano.role", "blur");
	}
	QJsonObject root;
	for (const auto& kv : m_blur2d)
	{
		QJsonArray polys;
		for (const auto& poly : kv.second)
		{
			QJsonArray pa;
			for (const Vec3& d : poly)
				pa.append(QJsonArray{d[0], d[1], d[2]});
			polys.append(pa);
		}
		if (!polys.isEmpty())
			root.insert(QString::number(kv.first), polys);
	}
	group->setMetaData("SlamPano.blur2d:" + QFileInfo(m_csvDir).absoluteFilePath(), QString::fromUtf8(QJsonDocument(root).toJson(QJsonDocument::Compact)));
}

void PanoDock::loadBlur2D()
{
	m_blur2d.clear();
	ccHObject* group = liveEntity(m_blurId);
	if (!group)
		return;
	const QString js = group->getMetaData("SlamPano.blur2d:" + QFileInfo(m_csvDir).absoluteFilePath()).toString();
	const QJsonObject root = QJsonDocument::fromJson(js.toUtf8()).object();
	for (auto it = root.begin(); it != root.end(); ++it)
	{
		std::vector<std::vector<Vec3>> polys;
		for (const QJsonValue& pv : it.value().toArray())
		{
			std::vector<Vec3> poly;
			for (const QJsonValue& dv : pv.toArray())
			{
				const QJsonArray a = dv.toArray();
				if (a.size() == 3)
					poly.push_back({a[0].toDouble(), a[1].toDouble(), a[2].toDouble()});
			}
			polys.push_back(poly);
		}
		m_blur2d[it.key().toInt()] = polys;
	}
}

// =============================================================================================
// GCP a ponuka

void PanoDock::loadGcp()
{
	QSettings s;
	const QString path = QFileDialog::getOpenFileName(this, "Vlícovacie body (číslo X Y Z)", s.value("qSlamPano/lastGcp").toString(),
	                                                  "Text (*.txt *.csv *.xyz);;Všetky súbory (*.*)");
	if (path.isEmpty())
		return;
	s.setValue("qSlamPano/lastGcp", path);
	QFile f(path);
	if (!f.open(QIODevice::ReadOnly))
		return;
	const QByteArray data = f.readAll();
	m_gcp = parseNamedPoints(std::string(data.constData(), size_t(data.size())));
	std::string how;
	mapToStations(m_gcp, m_st, how);
	m_gcpCombo->clear();
	for (const NamedPoint& p : m_gcp)
	{
		const int st = nearestStation(m_st, {p.a, p.b, p.z});
		const double d = st >= 0 ? norm(sub({p.a, p.b, p.z}, m_st[size_t(st)].C)) : 0;
		m_gcpCombo->addItem(QString("%1 (%2 m od panorámy)").arg(QString::fromStdString(p.name)).arg(d, 0, 'f', 1));
	}
	refreshObjects();
	status(QString("%1 bodov zo súboru %2 – %3").arg(m_gcp.size()).arg(QFileInfo(path).fileName(), QString::fromStdString(how)));
}

void PanoDock::addPointToDB(const Vec3& P)
{
	auto* group = liveEntity(m_groupId);
	auto* st = ccHObjectCaster::ToPointCloud(liveEntity(m_stationsId));
	if (!group || !st)
		return;
	auto* pts = ccHObjectCaster::ToPointCloud(liveEntity(m_pointsId));
	const bool fresh = !pts;
	if (fresh)
	{
		pts = new ccPointCloud("Body z panorám");
		pts->copyGlobalShiftAndScale(*st);
		pts->setPointSize(8);
		pts->setMetaData(kMeta, true);
	}
	if (!pts->reserve(pts->size() + 1))
		return;
	pts->addPoint(toPC(pts->toLocal3d(CCVector3d(P[0], P[1], P[2]))));
	pts->invalidateBoundingBox();
	if (fresh)
	{
		group->addChild(pts);
		m_app->addToDB(pts, false, true, false, true);
		m_pointsId = pts->getUniqueID();
	}
	m_app->redrawAll(false);
}

void PanoDock::onContextMenu(QPointF pos, QPoint global)
{
	if (m_cur < 0)
		return;
	Vec3 P;
	const bool have = pickAt(pos, P);
	ccPointCloud* objPc = nullptr;
	unsigned objIdx = 0;
	const bool obj = objectAt(pos, objPc, objIdx);
	QMenu menu(this);
	QAction *aEdit = nullptr, *aDel = nullptr, *aBlurDel = nullptr;
	if (obj)
	{
		aEdit = menu.addAction("Upraviť objekt pasportu…");
		aDel = menu.addAction("Zmazať objekt pasportu");
		menu.addSeparator();
	}
	if (m_tool == T_BLUR)
	{
		aBlurDel = menu.addAction("Zmazať rozmazanie pod kurzorom");
		menu.addSeparator();
	}
	QAction* aCopy = menu.addAction("Kopírovať súradnice bodu");
	QAction* aAdd = menu.addAction("Pridať bod do CloudCompare (Body z panorám)");
	aCopy->setEnabled(have);
	aAdd->setEnabled(have);
	menu.addSeparator();
	QAction* aClear = menu.addAction("Zmazať značky meraní");
	QAction* aOpen = menu.addAction("Otvoriť panorámu v prehliadači obrázkov");
	QAction* aRefresh = menu.addAction("Obnoviť čiary");
	QAction* a = menu.exec(global);
	if (!a)
		return;
	if (a == aEdit)
		editObject(objPc, objIdx);
	else if (a == aDel)
	{
		QStringList ids = objPc->getMetaData("SlamPano.ids").toStringList(), notes = objPc->getMetaData("SlamPano.notes").toStringList(),
		            sts = objPc->getMetaData("SlamPano.stations").toStringList();
		const unsigned last = objPc->size() - 1;
		*const_cast<CCVector3*>(objPc->getPointPersistentPtr(objIdx)) = *objPc->getPoint(last);
		if (objPc->hasColors())
			objPc->setPointColor(objIdx, objPc->getPointColor(last));
		for (QStringList* l : {&ids, &notes, &sts})
			if (l->size() > int(objIdx))
			{
				if (l->size() > int(last))
					(*l)[int(objIdx)] = (*l)[int(last)];
				l->removeAt(std::min(int(l->size()) - 1, int(last)));
			}
		objPc->setMetaData("SlamPano.ids", ids);
		objPc->setMetaData("SlamPano.notes", notes);
		objPc->setMetaData("SlamPano.stations", sts);
		if (last == 0)
			m_app->removeFromDB(objPc);
		else
		{
			objPc->resize(last);
			objPc->invalidateBoundingBox();
		}
		m_app->redrawAll(false);
		refreshObjects();
	}
	else if (a == aBlurDel)
		removeBlurAt(pos);
	else if (a == aCopy)
		QGuiApplication::clipboard()->setText(QString("%1\t%2\t%3").arg(fmt(P[0]), fmt(P[1]), fmt(P[2])));
	else if (a == aAdd)
		addPointToDB(P);
	else if (a == aClear)
	{
		m_markers.clear();
		m_haveLast = false;
		m_view->setMarkers(m_markers);
	}
	else if (a == aOpen)
		QDesktopServices::openUrl(QUrl::fromLocalFile(imagePath(m_cur)));
	else if (a == aRefresh)
	{
		gatherLines(true);
		scheduleData(N_PIECES);
	}
}
