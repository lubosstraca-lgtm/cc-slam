// SLAM panorámy - export pohľadu (JPG / PNG / PDF), pasport (CSV / DXF), kresba (DXF),
// fotodokumentácia pasportu (PDF), hľadanie ŠPZ, automatický test
#include "PanoDock.h"
#include "PanoShared.h"

#include "CCCompat.h"
#include "DgnExport.h"
#include "RunProgress.h"

// CloudCompare
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ScalarField.h>

// Qt
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPdfWriter>
#include <QProgressDialog>
#include <QSettings>
#include <QSlider>
#include <QSpinBox>
#include <QTextStream>
#include <QTimer>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <unordered_map>

using namespace panocore;
using namespace panoshared;

namespace
{
//! text pre DXF R12: znaky mimo ASCII ako \U+XXXX (AutoCAD, BricsCAD, QGIS)
std::string dxfText(const QString& s)
{
	std::string out;
	for (QChar c : s)
	{
		if (c.unicode() < 128)
			out += char(c.unicode());
		else
		{
			char buf[16];
			std::snprintf(buf, sizeof(buf), "\\U+%04X", unsigned(c.unicode()));
			out += buf;
		}
	}
	return out;
}

//! názov vrstvy DXF: bez diakritiky, veľké písmená, _ namiesto medzier
std::string dxfLayer(const QString& s)
{
	const QString n = s.normalized(QString::NormalizationForm_D);
	std::string out;
	for (QChar c : n)
	{
		if (c.unicode() < 128 && (c.isLetterOrNumber() || c == '_' || c == '-'))
			out += char(c.toUpper().unicode());
		else if (c == ' ')
			out += '_';
	}
	return out.empty() ? std::string("PASPORT") : out;
}

//! ACI farba najbližšia k RGB (základné farby)
int aci(const QColor& c)
{
	const struct
	{
		int aci, r, g, b;
	} t[] = {{1, 255, 0, 0}, {2, 255, 255, 0}, {3, 0, 255, 0}, {4, 0, 255, 255}, {5, 0, 0, 255}, {6, 255, 0, 255}, {7, 255, 255, 255},
	         {8, 128, 128, 128}, {30, 255, 127, 0}, {40, 255, 191, 0}, {140, 0, 127, 255}, {150, 0, 63, 255}, {210, 255, 0, 191}};
	int best = 7;
	int bd = 1 << 30;
	for (const auto& e : t)
	{
		const int d = (e.r - c.red()) * (e.r - c.red()) + (e.g - c.green()) * (e.g - c.green()) + (e.b - c.blue()) * (e.b - c.blue());
		if (d < bd)
		{
			bd = d;
			best = e.aci;
		}
	}
	return best;
}

struct PasportRow
{
	QString id, type, note;
	Vec3 P;
	int station = -1;
};
} // namespace

QString PanoDock::captionFor(int station) const
{
	if (station < 0 || station >= int(m_st.size()))
		return {};
	const Station& s = m_st[size_t(station)];
	return QString("Panoráma %1 (%2)  ·  X %3  Y %4  Z %5  ·  azimut %6°  ·  %7")
	    .arg(s.index)
	    .arg(QFileInfo(m_csvDir).dir().dirName())
	    .arg(fmt(s.C[0], 2), fmt(s.C[1], 2), fmt(s.C[2], 2))
	    .arg(fmt(azimuthDeg(m_view->yaw()), 1))
	    .arg(QDate::currentDate().toString("dd.MM.yyyy"));
}

// =============================================================================================
// pohľad

void PanoDock::exportView()
{
	if (m_cur < 0)
		return;
	QSettings s;
	s.beginGroup("qSlamPano/export");
	QDialog dlg(this);
	dlg.setWindowTitle("Export pohľadu");
	auto* f = new QFormLayout(&dlg);
	auto* size = new QComboBox(&dlg);
	size->addItem(QString("ako okno (%1 × %2)").arg(m_view->width()).arg(m_view->height()), QSize(m_view->width(), m_view->height()));
	size->addItem(QString("2× okno (%1 × %2)").arg(2 * m_view->width()).arg(2 * m_view->height()), QSize(2 * m_view->width(), 2 * m_view->height()));
	size->addItem("Full HD 1920 × 1080", QSize(1920, 1080));
	size->addItem("4K 3840 × 2160", QSize(3840, 2160));
	size->setCurrentIndex(s.value("size", 2).toInt());
	f->addRow("Veľkosť", size);
	auto* ov = new QCheckBox("čiary, kresba, objekty, merania", &dlg);
	ov->setChecked(s.value("overlays", true).toBool());
	auto* bl = new QCheckBox("rozmazanie (ŠPZ, tváre)", &dlg);
	bl->setChecked(true);
	auto* mk = new QCheckBox("maska nosiča (auto, operátor)", &dlg);
	mk->setChecked(s.value("mask", true).toBool());
	auto* cp = new QCheckBox("popis (panoráma, súradnice, azimut, dátum)", &dlg);
	cp->setChecked(s.value("caption", true).toBool());
	for (QCheckBox* c : {ov, bl, mk, cp})
		f->addRow(c);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
	connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	f->addRow(bb);
	if (dlg.exec() != QDialog::Accepted)
		return;
	const QString def = s.value("dir", m_csvDir).toString() + QString("/panorama_%1.jpg").arg(m_st[size_t(m_cur)].index);
	const QString path = QFileDialog::getSaveFileName(this, "Export pohľadu", def, "JPEG (*.jpg);;PNG (*.png);;PDF (*.pdf)");
	if (path.isEmpty())
		return;
	s.setValue("size", size->currentIndex());
	s.setValue("overlays", ov->isChecked());
	s.setValue("mask", mk->isChecked());
	s.setValue("caption", cp->isChecked());
	s.setValue("dir", QFileInfo(path).absolutePath());
	ViewExport o;
	const QSize sz = size->currentData().toSize();
	o.w = sz.width();
	o.h = sz.height();
	o.overlays = ov->isChecked();
	o.blur = bl->isChecked();
	o.mask = mk->isChecked();
	o.caption = cp->isChecked();
	if (exportViewTo(path, o))
		status("Pohľad uložený: " + path);
	else
		QMessageBox::warning(this, "Export pohľadu", "Súbor sa nepodarilo uložiť:\n" + path);
}

bool PanoDock::exportViewTo(const QString& path, const ViewExport& o)
{
	PanoView::ExportOptions eo;
	eo.overlays = o.overlays;
	eo.blur = o.blur;
	eo.mask = o.mask;
	eo.caption = o.caption && !path.endsWith(".pdf", Qt::CaseInsensitive);
	eo.captionText = captionFor(m_cur);
	const QImage img = m_view->renderImage(o.w, o.h, eo);
	if (!path.endsWith(".pdf", Qt::CaseInsensitive))
		return img.save(path, nullptr, 92);
	QPdfWriter pdf(path);
	pdf.setPageSize(QPageSize(QPageSize::A4));
	pdf.setPageOrientation(QPageLayout::Landscape);
	pdf.setResolution(200);
	pdf.setTitle("Panoráma " + QString::number(m_st[size_t(m_cur)].index));
	QPainter p(&pdf);
	if (!p.isActive())
		return false;
	const QRect page = p.viewport();
	const int textH = page.height() / 9;
	QRect imgRect(0, 0, page.width(), page.height() - textH);
	const QSize fit = img.size().scaled(imgRect.size(), Qt::KeepAspectRatio);
	imgRect = QRect(imgRect.left() + (imgRect.width() - fit.width()) / 2, 0, fit.width(), fit.height());
	p.drawImage(imgRect, img);
	QFont f = p.font();
	f.setPointSizeF(10);
	p.setFont(f);
	p.drawText(QRect(0, imgRect.bottom() + page.height() / 60, page.width(), textH), Qt::AlignLeft | Qt::TextWordWrap, captionFor(m_cur));
	return true;
}

// =============================================================================================
// pasport

namespace
{
std::vector<PasportRow> pasportRows(ccHObject* g)
{
	std::vector<PasportRow> rows;
	if (!g)
		return rows;
	for (unsigned c = 0; c < g->getChildrenNumber(); ++c)
	{
		auto* pc = ccHObjectCaster::ToPointCloud(g->getChild(c));
		if (!pc)
			continue;
		const QStringList ids = pc->getMetaData("SlamPano.ids").toStringList(), notes = pc->getMetaData("SlamPano.notes").toStringList(),
		                  sts = pc->getMetaData("SlamPano.stations").toStringList();
		for (unsigned i = 0; i < pc->size(); ++i)
		{
			PasportRow r;
			const CCVector3d G = pc->toGlobal3d(*pc->getPoint(i));
			r.P = {G.x, G.y, G.z};
			r.type = pc->getMetaData("SlamPano.type").toString();
			r.id = int(i) < ids.size() ? ids[int(i)] : QString();
			r.note = int(i) < notes.size() ? notes[int(i)] : QString();
			r.station = int(i) < sts.size() ? sts[int(i)].toInt() : -1;
			rows.push_back(r);
		}
	}
	std::stable_sort(rows.begin(), rows.end(), [](const PasportRow& a, const PasportRow& b) {
		bool oa, ob;
		const int ia = a.id.toInt(&oa), ib = b.id.toInt(&ob);
		return oa && ob ? ia < ib : a.id < b.id;
	});
	return rows;
}
} // namespace

void PanoDock::exportPasport()
{
	if (pasportRows(liveEntity(m_pasportId)).empty())
	{
		QMessageBox::information(this, "Pasport", "Pasport je prázdny – objekty pridáš nástrojom Objekt (klik do panorámy).");
		return;
	}
	QSettings s;
	const QString path = QFileDialog::getSaveFileName(this, "Export pasportu (CSV a DXF s rovnakým menom)",
	                                                  s.value("qSlamPano/export/dir", m_csvDir).toString() + "/pasport.csv", "CSV (*.csv)");
	if (path.isEmpty())
		return;
	s.setValue("qSlamPano/export/dir", QFileInfo(path).absolutePath());
	if (exportPasportTo(path))
	{
		status("Pasport uložený: " + path + " a " + QFileInfo(path).completeBaseName() + ".dxf");
		slamkit::dgnui::afterDxfExport(this, m_app, QFileInfo(path).absolutePath() + "/" + QFileInfo(path).completeBaseName() + ".dxf");
	}
	else
		QMessageBox::warning(this, "Pasport", "Súbor sa nepodarilo uložiť:\n" + path);
}

bool PanoDock::exportPasportTo(const QString& csvPath)
{
	const std::vector<PasportRow> rows = pasportRows(liveEntity(m_pasportId));
	QFile f(csvPath);
	if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate))
		return false;
	QByteArray csv = "\xEF\xBB\xBF"; // UTF-8 BOM (Excel)
	csv += "cislo;typ;X;Y;Z;poznamka;panorama\r\n";
	for (const PasportRow& r : rows)
	{
		QString note = r.note;
		note.replace(';', ',');
		csv += QString("%1;%2;%3;%4;%5;%6;%7\r\n").arg(r.id, r.type, fmt(r.P[0]), fmt(r.P[1]), fmt(r.P[2]), note).arg(r.station).toUtf8();
	}
	f.write(csv);
	f.close();

	DxfWriter dx;
	for (const PasportRow& r : rows)
	{
		const std::string layer = "PASPORT_" + dxfLayer(r.type);
		dx.layer(layer, aci(typeColor(r.type)));
		dx.point(layer, r.P);
		dx.circle(layer, r.P, 0.25);
		dx.text(layer, add(r.P, {0.3, 0.3, 0}), 0.25, dxfText(r.id + " " + r.type + (r.note.isEmpty() ? QString() : " – " + r.note)));
	}
	QFile d(QFileInfo(csvPath).absolutePath() + "/" + QFileInfo(csvPath).completeBaseName() + ".dxf");
	if (!d.open(QIODevice::WriteOnly | QIODevice::Truncate))
		return false;
	const std::string txt = dx.str();
	d.write(txt.data(), qint64(txt.size()));
	return true;
}

// =============================================================================================
// kresba

void PanoDock::exportDrawing()
{
	ccHObject* g = liveEntity(m_drawId);
	if (!g || g->getChildrenNumber() == 0)
	{
		QMessageBox::information(this, "Export kresby", "Kresba je prázdna – čiary nakreslíš nástrojom Kresliť.");
		return;
	}
	QSettings s;
	const QString path = QFileDialog::getSaveFileName(this, "Export kresby z panorám", s.value("qSlamPano/export/dir", m_csvDir).toString() + "/kresba.dxf",
	                                                  "DXF (*.dxf)");
	if (path.isEmpty())
		return;
	s.setValue("qSlamPano/export/dir", QFileInfo(path).absolutePath());
	if (exportDrawingTo(path))
	{
		status("Kresba uložená: " + path);
		slamkit::dgnui::afterDxfExport(this, m_app, path);
	}
	else
		QMessageBox::warning(this, "Export kresby", "Súbor sa nepodarilo uložiť:\n" + path);
}

bool PanoDock::exportDrawingTo(const QString& dxfPath)
{
	ccHObject* g = liveEntity(m_drawId);
	if (!g)
		return false;
	DxfWriter dx;
	ccHObject::Container pls;
	g->filterChildren(pls, true, CC_TYPES::POLY_LINE, true);
	for (ccHObject* e : pls)
	{
		ccPolyline* pl = ccHObjectCaster::ToPolyline(e);
		if (!pl || pl->size() < 2)
			continue;
		const QString lname = pl->getMetaData("SN_layer").toString();
		const std::string layer = dxfLayer(lname.isEmpty() ? QString("KRESBA") : lname);
		const ccColor::Rgb& c = pl->getColor();
		dx.layer(layer, 7);
		std::vector<Vec3> pts;
		for (unsigned k = 0; k < pl->size(); ++k)
		{
			const CCVector3d G = pl->toGlobal3d(*pl->getPoint(k));
			pts.push_back({G.x, G.y, G.z});
		}
		dx.polyline(layer, pts, pl->isClosed(), aci(QColor(c.r, c.g, c.b)));
	}
	QFile f(dxfPath);
	if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate))
		return false;
	const std::string txt = dx.str();
	f.write(txt.data(), qint64(txt.size()));
	return true;
}

// =============================================================================================
// fotodokumentácia pasportu

void PanoDock::exportPhotoDoc()
{
	if (pasportRows(liveEntity(m_pasportId)).empty())
	{
		QMessageBox::information(this, "Fotodokumentácia", "Pasport je prázdny – objekty pridáš nástrojom Objekt (klik do panorámy).");
		return;
	}
	QSettings s;
	const QString path = QFileDialog::getSaveFileName(this, "Fotodokumentácia pasportu", s.value("qSlamPano/export/dir", m_csvDir).toString() + "/fotodokumentacia.pdf",
	                                                  "PDF (*.pdf)");
	if (path.isEmpty())
		return;
	s.setValue("qSlamPano/export/dir", QFileInfo(path).absolutePath());
	if (exportPhotoDocTo(path))
		status("Fotodokumentácia uložená: " + path);
	else
		QMessageBox::warning(this, "Fotodokumentácia", "Súbor sa nepodarilo uložiť:\n" + path);
}

bool PanoDock::exportPhotoDocTo(const QString& pdfPath)
{
	const std::vector<PasportRow> rows = pasportRows(liveEntity(m_pasportId));
	if (rows.empty() || m_st.empty())
		return false;
	// stav okna sa po exporte vráti
	const int saveStation = m_cur;
	const double saveYaw = m_view->yaw(), savePitch = m_view->pitch(), saveFov = m_view->fov();

	QPdfWriter pdf(pdfPath);
	pdf.setPageSize(QPageSize(QPageSize::A4));
	pdf.setPageOrientation(QPageLayout::Portrait);
	pdf.setResolution(200);
	pdf.setTitle("Fotodokumentácia – pasport objektov");
	QPainter p(&pdf);
	if (!p.isActive())
		return false;
	QProgressDialog prog("Fotodokumentácia…", "Zrušiť", 0, int(rows.size()), this);
	prog.setWindowModality(Qt::WindowModal);
	prog.setMinimumDuration(300);
	const QRect page = p.viewport();
	QFont f = p.font();
	bool ok = true;
	for (size_t k = 0; k < rows.size(); ++k)
	{
		prog.setValue(int(k));
		if (prog.wasCanceled())
		{
			ok = false;
			break;
		}
		const PasportRow& r = rows[k];
		// panoráma: objekt nad maskou nosiča (auto), ideálne ~8 m od kamery; prvá, ktorá sa dá načítať
		std::vector<std::pair<double, int>> cand;
		const double maskLat = m_maskAngle->value() * kDeg + 5 * kDeg;
		for (size_t j = 0; j < m_st.size(); ++j)
		{
			const Vec3 dd = sub(r.P, m_st[j].C);
			const double dist = norm(dd);
			if (dist < 1.5 || dist > 40)
				continue;
			const Vec3 dc = toCamera(m_st[j].R, dd);
			const bool aboveMask = std::asin(dc[2] / dist) >= maskLat;
			cand.push_back({std::abs(dist - 8.0) + (aboveMask ? 0.0 : 1000.0), int(j)});
		}
		std::sort(cand.begin(), cand.end());
		if (cand.empty())
			cand.push_back({0.0, nearestStation(m_st, r.P)});
		int s = -1;
		std::shared_ptr<const PanoLevels> img;
		for (size_t c = 0; c < cand.size() && c < 8 && !img; ++c)
		{
			img = loadImageNow(cand[c].second);
			if (img)
				s = cand[c].second;
		}
		if (s < 0)
			continue;
		if (k > 0)
			pdf.newPage();
		m_view->setStation(m_st[size_t(s)], img);
		m_view->setBlur(true, m_blurWorld, m_blur2d.count(m_st[size_t(s)].index) ? m_blur2d[m_st[size_t(s)].index] : std::vector<std::vector<Vec3>>());
		const Vec3 d = sub(r.P, m_st[size_t(s)].C);
		m_view->setDirection(std::atan2(d[1], d[0]), std::atan2(d[2], std::hypot(d[0], d[1])));
		const double dist = norm(d);
		m_view->setFov(std::max(25.0, std::min(80.0, 2 * std::atan(4.0 / std::max(1.0, dist)) / kDeg)) * kDeg);
		PanoView::ExportOptions eo;
		eo.overlays = true;
		eo.blur = true;
		eo.mask = m_chkMask->isChecked();
		eo.caption = false;
		const QImage shot = m_view->renderImage(1600, 1100, eo);
		// hlavička
		f.setPointSizeF(14);
		f.setBold(true);
		p.setFont(f);
		const int lh = page.height() / 40;
		p.drawText(QRect(0, 0, page.width(), 2 * lh), Qt::AlignLeft | Qt::AlignVCenter, QString("Objekt %1 – %2").arg(r.id, r.type));
		const QSize fit = shot.size().scaled(QSize(page.width(), page.height() * 55 / 100), Qt::KeepAspectRatio);
		const QRect ir(0, 2 * lh + lh / 2, fit.width(), fit.height());
		p.drawImage(ir, shot);
		f.setPointSizeF(10);
		f.setBold(false);
		p.setFont(f);
		const QStringList lines = {QString("Číslo: %1").arg(r.id),
		                           QString("Typ: %1").arg(r.type),
		                           QString("Poznámka: %1").arg(r.note),
		                           QString("X: %1   Y: %2   Z: %3").arg(fmt(r.P[0]), fmt(r.P[1]), fmt(r.P[2])),
		                           QString("Panoráma: %1 (%2), vzdialenosť %3 m").arg(m_st[size_t(s)].index).arg(QString::fromStdString(m_st[size_t(s)].file), fmt(dist, 1)),
		                           QString("Zákazka: %1   ·   %2").arg(QFileInfo(m_csvDir).dir().dirName(), QDate::currentDate().toString("dd.MM.yyyy"))};
		int y = ir.bottom() + lh;
		for (const QString& l : lines)
		{
			p.drawText(QRect(0, y, page.width(), int(lh * 1.4)), Qt::AlignLeft | Qt::AlignVCenter, l);
			y += int(lh * 1.5);
		}
	}
	p.end();
	prog.setValue(int(rows.size()));
	if (saveStation >= 0)
	{
		setStation(saveStation);
		m_view->setFov(saveFov);
		m_view->setDirection(saveYaw, savePitch);
	}
	return ok;
}

// =============================================================================================
// ŠPZ

void PanoDock::detectPlates()
{
	ccPointCloud* pc = depthCloud();
	if (!pc || !m_grid)
	{
		QMessageBox::information(this, "ŠPZ", "Najprv priprav mračno (Mračno → Pripraviť).");
		return;
	}
	CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, "Intensity");
	if (!sf)
		sf = cccompat::sfByName(pc, "Intenzita");
	if (!sf)
	{
		QMessageBox::information(this, "ŠPZ", "Mračno nemá pole Intensity – ŠPZ sa hľadajú podľa intenzity (retroreflexné tabuľky).");
		return;
	}
	std::vector<Vec3> bright;
	std::vector<Quad> plates;
	QString err;
	const std::shared_ptr<GridIndex> grid = m_grid;
	const bool done = slamkit::runWithProgress(
	    m_app->getMainWindow(), "Hľadám ŠPZ…",
	    [&](const slamkit::Progress& pr) {
		    const unsigned n = pc->size();
		    // prah: 99,7. percentil intenzity (histogram)
		    float lo = sf->getMin(), hi = sf->getMax();
		    if (!(hi > lo))
			    return;
		    const int B = 4096;
		    std::vector<size_t> hist(B, 0);
		    size_t cnt = 0;
		    for (unsigned i = 0; i < n; ++i)
		    {
			    const float v = sf->getValue(i);
			    if (!std::isfinite(v))
				    continue;
			    ++hist[size_t(std::min(B - 1, std::max(0, int((v - lo) / (hi - lo) * (B - 1)))))];
			    ++cnt;
			    if ((i & 0xFFFFF) == 0 && !pr("Intenzita", 0.4 * i / n))
				    return;
		    }
		    size_t acc = 0, b = B - 1;
		    const size_t target = size_t(cnt * 0.003);
		    for (; b > 0; --b)
		    {
			    acc += hist[b];
			    if (acc >= target)
				    break;
		    }
		    const float thr = lo + (hi - lo) * float(b) / float(B - 1);
		    for (unsigned i = 0; i < n && bright.size() < 4000000; ++i)
		    {
			    if (sf->getValue(i) >= thr)
			    {
				    const CCVector3d G = pc->toGlobal3d(*pc->getPoint(i));
				    bright.push_back({G.x, G.y, G.z});
			    }
			    if ((i & 0xFFFFF) == 0 && !pr("Jasné body", 0.4 + 0.3 * i / n))
				    return;
		    }
		    // výška terénu z mračna (5. percentil do 1,5 m), cache po 1 m
		    std::unordered_map<int64_t, double> cache;
		    auto groundZ = [&](double x, double y) {
			    const int64_t key = (int64_t(std::floor(x)) << 32) ^ int64_t(std::floor(y) + 2147483648.0);
			    auto it = cache.find(key);
			    if (it != cache.end())
				    return it->second;
			    std::vector<double> zs;
			    const CloudRef& cr = grid->cloud();
			    grid->forEachNear(x, y, 1.5, [&](uint32_t i) {
				    const Vec3 g = cr.toGlobal(i);
				    if (std::hypot(g[0] - x, g[1] - y) <= 1.5)
					    zs.push_back(g[2]);
			    });
			    double z = std::nan("");
			    if (!zs.empty())
			    {
				    const size_t k = zs.size() / 20;
				    std::nth_element(zs.begin(), zs.begin() + std::ptrdiff_t(k), zs.end());
				    z = zs[k];
			    }
			    cache[key] = z;
			    return z;
		    };
		    pr("Zhluky", 0.8);
		    plates = panocore::detectPlates(bright, groundZ);
	    },
	    err, "SLAM panorámy");
	if (!done)
		return;
	ccHObject* group = liveEntity(m_blurId);
	if (!group)
	{
		group = ensureGroup(m_blurId, "Rozmazanie (panorámy)", false);
		group->setMetaData("SlamPano.role", "blur");
	}
	// predošlé automatické ŠPZ preč
	for (int c = int(group->getChildrenNumber()) - 1; c >= 0; --c)
		if (group->getChild(unsigned(c))->getName().startsWith("ŠPZ "))
			m_app->removeFromDB(group->getChild(unsigned(c)));
	auto* ref = ccHObjectCaster::ToPointCloud(liveEntity(m_stationsId));
	int k = 0;
	for (const Quad& q : plates)
	{
		auto* vert = new ccPointCloud("vertices");
		if (ref)
			vert->copyGlobalShiftAndScale(*ref);
		vert->reserve(4);
		for (const Vec3& c : q.c)
			vert->addPoint(toPC(vert->toLocal3d(CCVector3d(c[0], c[1], c[2]))));
		vert->setEnabled(false);
		auto* pl = new ccPolyline(vert);
		pl->reserve(4);
		pl->addPointIndex(0, 4);
		pl->setClosed(true);
		pl->addChild(vert);
		pl->copyGlobalShiftAndScale(*vert);
		pl->setColor(ccColor::Rgb(255, 0, 255));
		pl->showColors(true);
		pl->setWidth(2);
		pl->setName(QString("ŠPZ %1").arg(++k));
		group->addChild(pl);
		m_app->addToDB(pl, false, true, false, true);
	}
	gatherBlur();
	const QString msg = QString("ŠPZ: %1 tabuliek z %2 jasných bodov – rozmazané vo všetkých panorámach (skupina Rozmazanie, magenta)")
	                        .arg(plates.size())
	                        .arg(bright.size());
	status(msg);
	m_app->dispToConsole(tag() + msg);
}

// =============================================================================================
// automatický test

void PanoDock::runTest(const QString& spec)
{
	const QStringList t = spec.split(';');
	if (t.size() < 6 || !loadCsv(t[0]))
	{
		fprintf(stderr, "[Pano test] bad spec or csv\n");
		qApp->exit(2);
		return;
	}
	int idx = -1;
	for (size_t i = 0; i < m_st.size(); ++i)
		if (m_st[i].index == t[1].toInt())
			idx = int(i);
	if (idx < 0)
	{
		fprintf(stderr, "[Pano test] station %s not found\n", qPrintable(t[1]));
		qApp->exit(2);
		return;
	}
	const QString out = t[5];
	QDir().mkpath(out);
	if (m_fsWin == nullptr && !isFloating())
		setFloating(true);
	resize(1500, 900);
	setStation(idx);
	m_view->setFov(t[4].toDouble() * kDeg);
	m_view->setDirection(t[2].toDouble() * kDeg, t[3].toDouble() * kDeg);

	// kroky testu, každý po dokončení výpočtov na pozadí
	struct Step
	{
		QString name;
		std::function<void()> run;
	};
	auto steps = std::make_shared<std::vector<Step>>();
	auto shot = [this, out](const QString& name) {
		m_view->repaint();
		grab().save(out + "/" + name + ".png");
		fprintf(stderr, "[Pano test] %s: %s\n", qPrintable(name), qPrintable(m_status->text()));
	};
	const QPointF c(0.5, 0.5);
	auto at = [this](double fx, double fy) { return QPointF(m_view->width() * fx, m_view->height() * fy); };
	steps->push_back({"foto", [=]() {
		                  onClicked(at(0.5, 0.5), Qt::NoModifier);
		                  onClicked(at(0.62, 0.62), Qt::ShiftModifier);
		                  shot("01_foto_meranie");
	                  }});
	steps->push_back({"mracno", [=]() {
		                  m_chkCloud->setChecked(true);
		                  m_photoOp->setValue(0);
	                  }});
	steps->push_back({"mracno shot", [=]() { shot("02_len_mracno_rgb"); }});
	steps->push_back({"klasifikacia", [=]() {
		                  const int k = m_colorCombo->findData("cls:Classification");
		                  if (k >= 0)
			                  m_colorCombo->setCurrentIndex(k);
		                  m_photoOp->setValue(60);
		                  m_cloudOp->setValue(55);
	                  }});
	steps->push_back({"klasifikacia shot", [=]() { shot("03_foto_a_klasifikacia"); }});
	steps->push_back({"odchylky", [=]() {
		                  m_chkCloud->setChecked(false);
		                  m_photoOp->setValue(100);
		                  m_chkDev->setChecked(true);
	                  }});
	steps->push_back({"odchylky shot", [=]() { shot("04_odchylky_ciar"); }});
	steps->push_back({"kresba", [=]() {
		                  m_chkDev->setChecked(false);
		                  setTool(T_DRAW);
		                  for (const QPointF& q : {at(0.35, 0.58), at(0.50, 0.55), at(0.65, 0.57)})
			                  onClicked(q, Qt::NoModifier);
		                  finishDraft(false);
		                  fprintf(stderr, "[Pano test] draw: %s\n", qPrintable(m_status->text()));
		                  setTool(T_OBJECT);
		                  Vec3 P;
		                  if (pickAt(at(0.45, 0.52), P))
			                  addObjectData(P, "Šachta", "1", "test");
		                  if (pickAt(at(0.70, 0.60), P))
			                  addObjectData(P, "Hydrant", "2", "");
		                  setTool(T_MEASURE);
	                  }});
	steps->push_back({"kresba shot", [=]() { shot("05_kresba_pasport"); }});
	steps->push_back({"stetec", [=]() {
		                  setTool(T_BRUSH);
		                  m_classCombo->setCurrentText("7 šum (nízky)");
		                  if (onPress(at(0.5, 0.75), Qt::LeftButton, Qt::NoModifier))
		                  {
			                  onDragged(at(0.55, 0.75), Qt::NoModifier);
			                  onReleased(at(0.55, 0.75), Qt::NoModifier);
		                  }
		                  fprintf(stderr, "[Pano test] brush: %s\n", qPrintable(m_status->text()));
		                  m_chkCloud->setChecked(true);
		                  m_cloudOp->setValue(70);
	                  }});
	steps->push_back({"stetec shot", [=]() {
		                  shot("06_stetec");
		                  undo();
		                  fprintf(stderr, "[Pano test] undo: %s\n", qPrintable(m_status->text()));
		                  m_chkCloud->setChecked(false);
		                  setTool(T_MEASURE);
	                  }});
	steps->push_back({"spz", [=]() {
		                  detectPlates();
		                  fprintf(stderr, "[Pano test] plates: %s\n", qPrintable(m_status->text()));
		                  setTool(T_BLUR);
		                  onPress(at(0.2, 0.3), Qt::LeftButton, Qt::NoModifier);
		                  onReleased(at(0.2, 0.3), Qt::NoModifier);
		                  setTool(T_MEASURE);
		                  m_chkMask->setChecked(true);
	                  }});
	steps->push_back({"spz shot", [=]() { shot("07_rozmazanie_maska"); }});
	steps->push_back({"spz detail", [=]() {
		                  // tabuľa najbližšie k testovaciemu stanovisku
		                  int best = -1;
		                  double bd = 1e9;
		                  for (size_t k = 0; k < m_blurWorld.size(); ++k)
		                  {
			                  Vec3 c{0, 0, 0};
			                  for (const Vec3& p : m_blurWorld[k])
				                  c = add(c, mul(p, 1.0 / m_blurWorld[k].size()));
			                  const double d = norm(sub(c, m_st[size_t(idx)].C));
			                  fprintf(stderr, "[Pano test] plate %zu: %.2f %.2f %.2f, %.1f m od testovacej panorámy\n", k, c[0], c[1], c[2], d);
			                  if (d < bd)
			                  {
				                  bd = d;
				                  best = int(k);
			                  }
		                  }
		                  if (best >= 0)
		                  {
			                  Vec3 c{0, 0, 0};
			                  for (const Vec3& p : m_blurWorld[size_t(best)])
				                  c = add(c, mul(p, 1.0 / m_blurWorld[size_t(best)].size()));
			                  setStation(idx);
			                  lookAt(c);
			                  m_view->setFov(20 * kDeg);
		                  }
	                  }});
	steps->push_back({"spz detail shot", [=]() {
		                  shot("07b_spz_detail");
		                  m_chkBlur->setChecked(false);
	                  }});
	steps->push_back({"spz detail bez", [=]() {
		                  shot("07c_spz_bez_rozmazania");
		                  m_chkBlur->setChecked(true);
	                  }});
	steps->push_back({"export", [=]() {
		                  ViewExport o;
		                  o.mask = true;
		                  fprintf(stderr, "[Pano test] export jpg %d pdf %d pasport %d kresba %d\n", int(exportViewTo(out + "/export.jpg", o)),
		                          int(exportViewTo(out + "/export.pdf", o)), int(exportPasportTo(out + "/pasport.csv")),
		                          int(exportDrawingTo(out + "/kresba.dxf")));
		                  fprintf(stderr, "[Pano test] fotodoc %d\n", int(exportPhotoDocTo(out + "/fotodokumentacia.pdf")));
	                  }});
	steps->push_back({"fullscreen", [=]() {
		                  toggleFullscreen();
		                  QTimer::singleShot(800, this, [this, out]() {
			                  m_fsWin->grab().save(out + "/08_fullscreen.png");
			                  toggleFullscreen();
		                  });
	                  }});
	steps->push_back({"3d", [=]() {
		                  if (QMainWindow* mw = m_app->getMainWindow())
			                  mw->grab().save(out + "/09_3d.png");
	                  }});
	(void)c;

	auto index = std::make_shared<size_t>(0);
	auto tries = std::make_shared<int>(0);
	auto next = std::make_shared<std::function<void()>>();
	*next = [this, steps, index, tries, next]() {
		const bool busy = m_jobs > 0 || m_dataTimer->isActive() || m_pendingNeed != 0 || !m_cache.count(m_cur) ||
		                  (m_grid && m_dataStation != m_cur);
		if (busy && ++*tries < 200)
		{
			QTimer::singleShot(150, this, *next);
			return;
		}
		*tries = 0;
		if (*index >= steps->size())
		{
			fprintf(stderr, "[Pano test] done\n");
			QTimer::singleShot(500, qApp, []() { qApp->exit(0); });
			return;
		}
		Step& s = (*steps)[(*index)++];
		s.run();
		QTimer::singleShot(400, this, *next);
	};
	QTimer::singleShot(800, this, *next);
}
