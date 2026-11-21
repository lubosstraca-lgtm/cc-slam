#include "TreeSegReport.h"

#include <QDateTime>
#include <QFileInfo>
#include <QFont>
#include <QFontMetricsF>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPainterPath>
#include <QPdfWriter>
#include <QPolygonF>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

QString qcTextSk(uint32_t f)
{
	QStringList t;
	if (f & treeseg::QC_MULTI_TOP)
		t << "viac vrcholov koruny (možné zliatie stromov)";
	if (f & treeseg::QC_WIDE_CROWN)
		t << "koruna široká na danú výšku (možné zliatie)";
	if (f & treeseg::QC_FRAGMENT)
		t << "malý fragment";
	if (f & treeseg::QC_DBH_HEIGHT)
		t << "DBH nesedí s výškou";
	if (f & treeseg::QC_NO_STEM)
		t << "nenájdený kmeň";
	if (f & treeseg::QC_LEAN)
		t << "veľký náklon kmeňa";
	if (f & treeseg::QC_EDGE)
		t << "na okraji mračna (neúplný)";
	return t.join(", ");
}

namespace
{

QString qcShort(uint32_t f)
{
	QStringList t;
	if (f & treeseg::QC_MULTI_TOP)
		t << "VV";
	if (f & treeseg::QC_WIDE_CROWN)
		t << "SK";
	if (f & treeseg::QC_FRAGMENT)
		t << "FR";
	if (f & treeseg::QC_DBH_HEIGHT)
		t << "DV";
	if (f & treeseg::QC_NO_STEM)
		t << "BK";
	if (f & treeseg::QC_LEAN)
		t << "NK";
	if (f & treeseg::QC_EDGE)
		t << "OK";
	return t.join(" ");
}

QString num(double v, int prec) { return QString::number(v, 'f', prec).replace('.', ','); }

struct Stats
{
	double mean = 0, median = 0, mn = 0, mx = 0;
	size_t n = 0;
};

Stats stats(std::vector<double> v)
{
	Stats s;
	s.n = v.size();
	if (v.empty())
		return s;
	std::sort(v.begin(), v.end());
	s.mn = v.front();
	s.mx = v.back();
	s.mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
	s.median = v.size() % 2 ? v[v.size() / 2] : 0.5 * (v[v.size() / 2 - 1] + v[v.size() / 2]);
	return s;
}

double niceStep(double range, int target)
{
	double raw = range / std::max(1, target);
	double p = std::pow(10.0, std::floor(std::log10(raw)));
	for (double m : {1.0, 2.0, 2.5, 5.0, 10.0})
		if (m * p >= raw)
			return m * p;
	return 10 * p;
}

class Report
{
public:
	Report(QPdfWriter& w) : pdf(w), p(&w)
	{
		dpm = pdf.resolution() / 25.4;
		W = pdf.width();
		H = pdf.height();
	}
	double mm(double v) const { return v * dpm; }

	void font(double pt, bool bold = false)
	{
		QFont f("Arial");
		f.setPointSizeF(pt);
		f.setBold(bold);
		p.setFont(f);
	}
	double lineH() const { return QFontMetricsF(p.font(), &pdf).height(); }

	void footer(const QString& left)
	{
		font(7.5);
		p.setPen(QColor(110, 110, 110));
		p.drawLine(QPointF(0, H - mm(6)), QPointF(W, H - mm(6)));
		p.drawText(QRectF(0, H - mm(5.5), W, mm(5)), Qt::AlignLeft | Qt::AlignVCenter, left);
		p.drawText(QRectF(0, H - mm(5.5), W, mm(5)), Qt::AlignRight | Qt::AlignVCenter, QString("strana %1").arg(page));
		p.setPen(Qt::black);
	}
	void newPage(const QString& foot)
	{
		footer(foot);
		pdf.newPage();
		++page;
	}

	void histogram(const QRectF& r, const std::vector<double>& v, double step, const QString& title, const QString& unit, const QColor& col)
	{
		font(10, true);
		p.drawText(QRectF(r.left(), r.top(), r.width(), mm(6)), Qt::AlignLeft | Qt::AlignVCenter, title);
		QRectF g(r.left() + mm(10), r.top() + mm(8), r.width() - mm(12), r.height() - mm(18));
		if (v.empty())
		{
			font(9);
			p.drawText(g, Qt::AlignCenter, "bez údajov");
			return;
		}
		double lo = std::floor(*std::min_element(v.begin(), v.end()) / step) * step;
		double hi = std::floor(*std::max_element(v.begin(), v.end()) / step) * step + step;
		int nb = std::max(1, int(std::round((hi - lo) / step)));
		std::vector<int> cnt(nb, 0);
		for (double x : v)
			cnt[std::min(nb - 1, std::max(0, int((x - lo) / step)))]++;
		int cmax = *std::max_element(cnt.begin(), cnt.end());
		double ystep = niceStep(cmax, 4);
		double ytop = std::ceil(cmax / ystep) * ystep;
		font(7);
		p.setPen(QColor(200, 200, 200));
		for (double y = 0; y <= ytop + 1e-9; y += ystep)
		{
			double yy = g.bottom() - g.height() * y / ytop;
			p.drawLine(QPointF(g.left(), yy), QPointF(g.right(), yy));
			p.setPen(Qt::black);
			p.drawText(QRectF(r.left(), yy - mm(2), mm(9), mm(4)), Qt::AlignRight | Qt::AlignVCenter, QString::number(int(y)));
			p.setPen(QColor(200, 200, 200));
		}
		p.setPen(Qt::NoPen);
		double bw = g.width() / nb;
		for (int b = 0; b < nb; ++b)
		{
			double hgt = g.height() * cnt[b] / ytop;
			p.setBrush(col);
			p.drawRect(QRectF(g.left() + b * bw + bw * 0.08, g.bottom() - hgt, bw * 0.84, hgt));
		}
		p.setBrush(Qt::NoBrush);
		p.setPen(Qt::black);
		p.drawLine(g.bottomLeft(), g.bottomRight());
		int labelEvery = std::max(1, int(std::ceil(nb / 10.0)));
		for (int b = 0; b <= nb; b += labelEvery)
			p.drawText(QRectF(g.left() + b * bw - mm(6), g.bottom() + mm(1), mm(12), mm(4)), Qt::AlignCenter, num(lo + b * step, step < 1 ? 1 : 0));
		p.drawText(QRectF(g.left(), g.bottom() + mm(5), g.width(), mm(4)), Qt::AlignCenter, unit);
	}

	QPdfWriter& pdf;
	QPainter p;
	double dpm, W, H;
	int page = 1;
};

} // namespace

bool writePdfReport(const QString& path, const treeseg::Analysis& a, const treeseg::CoordTransform& T, const QString& cloudName, QString& error)
{
	using namespace treeseg;
	// global coordinates
	struct TG
	{
		const TreeGeometry* g;
		double x, y, z;
		std::vector<QPointF> crown;
	};
	std::vector<TG> trees;
	double gx0 = 1e300, gy0 = 1e300, gx1 = -1e300, gy1 = -1e300;
	for (const auto& g : a.trees)
	{
		TG t;
		t.g = &g;
		t.x = g.info.x;
		t.y = g.info.y;
		t.z = g.info.z;
		if (T)
			T(t.x, t.y, t.z);
		for (auto& q : g.info.crown)
		{
			double x = q[0], y = q[1], z = 0;
			if (T)
				T(x, y, z);
			t.crown.push_back(QPointF(x, y));
			gx0 = std::min(gx0, x);
			gy0 = std::min(gy0, y);
			gx1 = std::max(gx1, x);
			gy1 = std::max(gy1, y);
		}
		trees.push_back(std::move(t));
	}
	std::sort(trees.begin(), trees.end(), [](const TG& l, const TG& r) { return l.g->info.id < r.g->info.id; });

	// footprint
	const Raster& D = a.dtm;
	double cellA = D.cell * D.cell;
	size_t fpCells = 0;
	for (auto m : D.mask)
		fpCells += m >= 1;
	const double area = fpCells * cellA; // m2
	double ox = D.x0, oy = D.y0, oz = 0;
	if (T)
		T(ox, oy, oz);
	for (int j = 0; j < D.ny; ++j)
		for (int i = 0; i < D.nx; ++i)
			if (D.mask[size_t(j) * D.nx + i])
			{
				gx0 = std::min(gx0, ox + i * D.cell);
				gy0 = std::min(gy0, oy + j * D.cell);
				gx1 = std::max(gx1, ox + (i + 1) * D.cell);
				gy1 = std::max(gy1, oy + (j + 1) * D.cell);
			}

	// crown cover (union of crown hulls inside the footprint, 0.5 m raster)
	double coverPct = 0;
	if (area > 0)
	{
		std::vector<uint8_t> cov(D.mask.size(), 0);
		for (const auto& t : trees)
		{
			QPolygonF poly(QVector<QPointF>(t.crown.begin(), t.crown.end()));
			QRectF bb = poly.boundingRect();
			int i0 = std::max(0, int((bb.left() - ox) / D.cell)), i1 = std::min(D.nx - 1, int((bb.right() - ox) / D.cell));
			int j0 = std::max(0, int((bb.top() - oy) / D.cell)), j1 = std::min(D.ny - 1, int((bb.bottom() - oy) / D.cell));
			for (int j = j0; j <= j1; ++j)
				for (int i = i0; i <= i1; ++i)
					if (!cov[size_t(j) * D.nx + i] && poly.containsPoint(QPointF(ox + (i + 0.5) * D.cell, oy + (j + 0.5) * D.cell), Qt::OddEvenFill))
						cov[size_t(j) * D.nx + i] = 1;
		}
		size_t c = 0;
		for (size_t k = 0; k < cov.size(); ++k)
			c += (cov[k] && D.mask[k]);
		coverPct = 100.0 * c * cellA / area;
	}

	std::vector<double> hs, ds, cbs;
	size_t withStem = 0, flagged = 0, nCon = 0, nBro = 0;
	double G = 0, V = 0;
	size_t nV = 0;
	size_t flagCount[7] = {0};
	for (const auto& t : trees)
	{
		const TreeInfo& I = t.g->info;
		hs.push_back(I.height);
		if (I.dbh > 0)
		{
			ds.push_back(I.dbh * 100);
			G += 3.14159265358979 * I.dbh * I.dbh / 4;
		}
		withStem += I.stemDetected;
		nCon += I.type == 1;
		nBro += I.type == 2;
		if (I.crownBaseHeight >= 0)
			cbs.push_back(I.crownBaseHeight);
		if (I.volume > 0)
		{
			V += I.volume;
			++nV;
		}
		flagged += qcNeedsReview(I.qc);
		for (int b = 0; b < 7; ++b)
			flagCount[b] += (I.qc >> b) & 1u;
	}
	Stats sh = stats(hs), sd = stats(ds);
	const double ha = area / 10000.0;

	QPdfWriter pdf(path);
	pdf.setPageSize(QPageSize(QPageSize::A4));
	pdf.setPageMargins(QMarginsF(15, 15, 15, 15), QPageLayout::Millimeter);
	pdf.setResolution(300);
	pdf.setTitle("Inventarizácia stromov – " + cloudName);
	pdf.setCreator("TreeSeg (CloudCompare)");
	Report R(pdf);
	if (!R.p.isActive())
	{
		error = "Nedá sa zapísať " + path;
		return false;
	}
	QPainter& p = R.p;
	const QString stamp = QDateTime::currentDateTime().toString("d. M. yyyy hh:mm");
	const QString foot = QString("TreeSeg · %1 · %2").arg(cloudName, stamp);

	// ------------------------------------------------ page 1: summary
	double y = 0;
	R.font(18, true);
	p.drawText(QRectF(0, y, R.W, R.mm(10)), Qt::AlignLeft | Qt::AlignVCenter, "Inventarizácia stromov");
	y += R.mm(10);
	R.font(10);
	p.setPen(QColor(90, 90, 90));
	p.drawText(QRectF(0, y, R.W, R.mm(6)), Qt::AlignLeft | Qt::AlignVCenter, QString("Mračno: %1   ·   vytvorené %2").arg(cloudName, stamp));
	p.setPen(Qt::black);
	y += R.mm(10);

	auto row = [&](const QString& k, const QString& v, bool bold = false) {
		R.font(10, bold);
		p.drawText(QRectF(R.mm(2), y, R.mm(80), R.mm(6)), Qt::AlignLeft | Qt::AlignVCenter, k);
		p.drawText(QRectF(R.mm(80), y, R.W - R.mm(80), R.mm(6)), Qt::AlignLeft | Qt::AlignVCenter, v);
		y += R.mm(6);
	};
	auto section = [&](const QString& t) {
		y += R.mm(2);
		R.font(12, true);
		p.drawText(QRectF(0, y, R.W, R.mm(7)), Qt::AlignLeft | Qt::AlignVCenter, t);
		y += R.mm(7.5);
		p.setPen(QColor(180, 180, 180));
		p.drawLine(QPointF(0, y - R.mm(1)), QPointF(R.W, y - R.mm(1)));
		p.setPen(Qt::black);
	};

	section("Súhrn");
	row("Počet stromov", QString::number(trees.size()), true);
	row("  z toho s nájdeným kmeňom", QString::number(withStem));
	row("Plocha územia (pôdorys mračna)", QString("%1 m²  (%2 ha)").arg(num(area, 0), num(ha, 3)));
	if (ha > 0)
		row("Počet stromov na hektár", QString("%1 ks/ha").arg(num(trees.size() / ha, 0)));
	row("Zakmenenie – pokryvnosť korún", QString("%1 %").arg(num(coverPct, 1)));
	row("Výčetná základňa G", ds.empty() ? QString("–") : QString("%1 m²  (%2 m²/ha, z %3 stromov s DBH)").arg(num(G, 2), ha > 0 ? num(G / ha, 1) : QString("–")).arg(ds.size()));

	row("Ihličnany / listnáče / neurčené", QString("%1 / %2 / %3   (odhad podľa tvaru koruny)").arg(nCon).arg(nBro).arg(trees.size() - nCon - nBro));
	row("Objem kmeňov (odhad)", nV ? QString("%1 m³  (%2 m³/ha, z %3 stromov s DBH)").arg(num(V, 2), ha > 0 ? num(V / ha, 1) : QString("–")).arg(nV) : QString("–"));
	{
		double sa = 0, sc = 0, sh = 0;
		for (const auto& sh_ : a.shrubs)
		{
			sa += sh_.area;
			sc += sh_.coverArea;
			sh = std::max(sh, sh_.maxHeight);
		}
		row("Kroviny / podrast", a.shrubs.empty() ? QString("–")
		                                          : QString("%1 pl., obal %2 m², pokryté %3 m²%4, do %5 m")
		                                                .arg(a.shrubs.size())
		                                                .arg(num(sa, 0), num(sc, 0), area > 0 ? QString(" (%1 %)").arg(num(100.0 * sc / area, 1)) : QString(), num(sh, 1)));
	}

	section("Výška stromov [m]");
	row("Priemer / medián", sh.n ? QString("%1 / %2").arg(num(sh.mean, 1), num(sh.median, 1)) : QString("–"));
	row("Minimum / maximum", sh.n ? QString("%1 / %2").arg(num(sh.mn, 1), num(sh.mx, 1)) : QString("–"));
	{
		Stats sc = stats(cbs);
		row("Nasadenie koruny – priemer / medián", sc.n ? QString("%1 / %2").arg(num(sc.mean, 1), num(sc.median, 1)) : QString("–"));
	}

	section("Hrúbka d1,3 (DBH) [cm]");
	row("Počet zmeraných", QString("%1 z %2").arg(ds.size()).arg(trees.size()));
	row("Priemer / medián", sd.n ? QString("%1 / %2").arg(num(sd.mean, 1), num(sd.median, 1)) : QString("–"));
	row("Minimum / maximum", sd.n ? QString("%1 / %2").arg(num(sd.mn, 1), num(sd.mx, 1)) : QString("–"));

	section("Kontrola kvality");
	row("Stromy na kontrolu", QString("%1 z %2").arg(flagged).arg(trees.size()), true);
	R.font(8);
	p.setPen(QColor(110, 110, 110));
	p.drawText(QRectF(R.mm(2), y, R.W, R.mm(5)), Qt::AlignLeft | Qt::AlignVCenter, "(strom len na okraji mračna sa do kontroly nepočíta, uvádza sa informatívne)");
	p.setPen(Qt::black);
	y += R.mm(5);
	const char* fl[7] = {"nenájdený kmeň (BK)", "široká koruna (SK)", "viac vrcholov koruny (VV)", "DBH nesedí s výškou (DV)", "na okraji mračna (OK)", "malý fragment (FR)", "veľký náklon kmeňa (NK)"};
	for (int b = 0; b < 7; ++b)
		if (flagCount[b])
			row(QString("  ") + fl[b], QString::number(flagCount[b]));

	y += R.mm(4);
	double hh = std::min(R.mm(70), R.H - R.mm(10) - y);
	if (hh > R.mm(40))
	{
		R.histogram(QRectF(0, y, R.W / 2 - R.mm(3), hh), ds, 5.0, "Rozdelenie hrúbok", "DBH [cm]", QColor(150, 110, 60));
		R.histogram(QRectF(R.W / 2 + R.mm(3), y, R.W / 2 - R.mm(3), hh), hs, 2.0, "Rozdelenie výšok", "výška [m]", QColor(70, 140, 70));
	}

	// ------------------------------------------------ page 2: map
	R.newPage(foot);
	R.font(14, true);
	p.drawText(QRectF(0, 0, R.W, R.mm(8)), Qt::AlignLeft | Qt::AlignVCenter, "Situácia stromov");
	if (gx1 > gx0 && gy1 > gy0)
	{
		QRectF box(R.mm(14), R.mm(12), R.W - R.mm(16), R.H - R.mm(48));
		double sc = std::min(box.width() / (gx1 - gx0), box.height() / (gy1 - gy0));
		double offX = box.left() + (box.width() - (gx1 - gx0) * sc) / 2, offY = box.top() + (box.height() - (gy1 - gy0) * sc) / 2;
		auto M = [&](double x, double y) { return QPointF(offX + (x - gx0) * sc, offY + (gy1 - y) * sc); };
		// footprint
		p.setPen(Qt::NoPen);
		p.setBrush(QColor(238, 236, 228));
		for (int j = 0; j < D.ny; ++j)
			for (int i = 0; i < D.nx; ++i)
				if (D.mask[size_t(j) * D.nx + i])
				{
					QPointF a = M(ox + i * D.cell, oy + (j + 1) * D.cell), b = M(ox + (i + 1) * D.cell, oy + j * D.cell);
					p.drawRect(QRectF(a, b).adjusted(0, 0, 0.6, 0.6));
				}
		// grid
		double step = niceStep(std::max(gx1 - gx0, gy1 - gy0), 6);
		R.font(6.5);
		p.setPen(QPen(QColor(200, 200, 200), R.mm(0.15)));
		for (double x = std::ceil(gx0 / step) * step; x <= gx1; x += step)
		{
			p.drawLine(M(x, gy0), M(x, gy1));
			p.setPen(Qt::black);
			p.drawText(QRectF(M(x, gy0).x() - R.mm(12), M(x, gy0).y() + R.mm(0.5), R.mm(24), R.mm(4)), Qt::AlignCenter, num(x, step < 1 ? 1 : 0));
			p.setPen(QPen(QColor(200, 200, 200), R.mm(0.15)));
		}
		for (double yv = std::ceil(gy0 / step) * step; yv <= gy1; yv += step)
		{
			p.drawLine(M(gx0, yv), M(gx1, yv));
			p.setPen(Qt::black);
			p.save();
			p.translate(M(gx0, yv).x() - R.mm(1), M(gx0, yv).y());
			p.rotate(-90);
			p.drawText(QRectF(-R.mm(12), -R.mm(4), R.mm(24), R.mm(4)), Qt::AlignCenter, num(yv, step < 1 ? 1 : 0));
			p.restore();
			p.setPen(QPen(QColor(200, 200, 200), R.mm(0.15)));
		}
		// crowns
		for (const auto& t : trees)
		{
			QPolygonF poly;
			for (auto& q : t.crown)
				poly << M(q.x(), q.y());
			bool f = qcNeedsReview(t.g->info.qc);
			p.setBrush(f ? QColor(230, 90, 90, 40) : QColor(90, 170, 90, 45));
			p.setPen(QPen(f ? QColor(200, 50, 50) : QColor(40, 120, 40), R.mm(0.25)));
			p.drawPolygon(poly);
		}
		// stems + numbers
		R.font(std::max(5.0, std::min(9.0, 6.0 * std::sqrt(80.0 / std::max<size_t>(1, trees.size())))), true);
		for (const auto& t : trees)
		{
			const TreeInfo& I = t.g->info;
			double r = I.dbh > 0 ? std::max(R.mm(0.6), I.dbh / 2 * sc) : R.mm(0.5);
			p.setPen(Qt::NoPen);
			p.setBrush(I.stemDetected ? QColor(120, 70, 20) : QColor(150, 150, 150));
			p.drawEllipse(M(t.x, t.y), r, r);
			p.setPen(qcNeedsReview(I.qc) ? QColor(190, 30, 30) : Qt::black);
			QPointF c = M(t.x, t.y);
			p.drawText(QRectF(c.x() + R.mm(0.8), c.y() - R.mm(4), R.mm(12), R.mm(4)), Qt::AlignLeft | Qt::AlignBottom, QString::number(I.id));
		}
		// scale bar + north arrow
		double sbm = niceStep(box.width() / sc / 5, 1);
		QPointF s0(box.left(), R.H - R.mm(26));
		p.setPen(QPen(Qt::black, R.mm(0.3)));
		p.setBrush(Qt::black);
		p.drawRect(QRectF(s0.x(), s0.y(), sbm * sc / 2, R.mm(1.2)));
		p.setBrush(Qt::white);
		p.drawRect(QRectF(s0.x() + sbm * sc / 2, s0.y(), sbm * sc / 2, R.mm(1.2)));
		R.font(7);
		p.drawText(QRectF(s0.x(), s0.y() + R.mm(1.5), sbm * sc + R.mm(10), R.mm(4)), Qt::AlignLeft, QString("0        %1 m").arg(num(sbm, sbm < 1 ? 1 : 0)));
		QPointF n0(box.right() - R.mm(6), R.H - R.mm(22));
		QPolygonF arrow;
		arrow << QPointF(n0.x(), n0.y() - R.mm(8)) << QPointF(n0.x() - R.mm(2.5), n0.y()) << QPointF(n0.x(), n0.y() - R.mm(2)) << QPointF(n0.x() + R.mm(2.5), n0.y());
		p.setBrush(Qt::black);
		p.drawPolygon(arrow);
		R.font(9, true);
		p.drawText(QRectF(n0.x() - R.mm(3), n0.y() - R.mm(13), R.mm(6), R.mm(4)), Qt::AlignCenter, "S");
		R.font(7);
		p.setPen(QColor(90, 90, 90));
		p.drawText(QRectF(box.left(), R.H - R.mm(17), box.width(), R.mm(9)), Qt::AlignLeft | Qt::TextWordWrap,
		           "Zelená: priemet koruny · Červená: strom na kontrolu (QC) · Bod: päta kmeňa (veľkosť podľa DBH, sivý = kmeň nenájdený)");
		p.setPen(Qt::black);
		p.setBrush(Qt::NoBrush);
	}

	// ------------------------------------------------ table
	R.newPage(foot);
	const QStringList hdr = {"Č.", "X", "Y", "Z", "Výška [m]", "DBH [cm]", "Ø kor. [m]", "Kor. [m²]", "Nas. [m]", "V [m³]", "Typ", "Kmeň", "QC"};
	const double cw[] = {9, 23, 24, 15, 13, 13, 13, 13, 12, 12, 9, 9, 15};
	const int lastCol = 12;
	auto drawHeader = [&](double yy) {
		R.font(7.5, true);
		double x = 0;
		p.setBrush(QColor(230, 230, 230));
		p.setPen(Qt::NoPen);
		p.drawRect(QRectF(0, yy, R.W, R.mm(5.5)));
		p.setPen(Qt::black);
		for (int c = 0; c < hdr.size(); ++c)
		{
			p.drawText(QRectF(x + R.mm(0.5), yy, R.mm(cw[c]) - R.mm(1), R.mm(5.5)), (c == 0 || c == lastCol ? Qt::AlignLeft : Qt::AlignRight) | Qt::AlignVCenter, hdr[c]);
			x += R.mm(cw[c]);
		}
		return yy + R.mm(6);
	};
	R.font(14, true);
	p.drawText(QRectF(0, 0, R.W, R.mm(8)), Qt::AlignLeft | Qt::AlignVCenter, "Zoznam stromov");
	y = drawHeader(R.mm(10));
	const double rowH = R.mm(4.6);
	int k = 0;
	for (const auto& t : trees)
	{
		if (y + rowH > R.H - R.mm(16))
		{
			R.newPage(foot);
			y = drawHeader(0);
		}
		const TreeInfo& I = t.g->info;
		if (k++ % 2)
		{
			p.setPen(Qt::NoPen);
			p.setBrush(QColor(247, 247, 247));
			p.drawRect(QRectF(0, y, R.W, rowH));
		}
		p.setPen(qcNeedsReview(I.qc) ? QColor(180, 30, 30) : Qt::black);
		R.font(7.5);
		double crownD = 2 * std::sqrt(I.crownArea / 3.14159265358979);
		QStringList v = {QString::number(I.id),
		                 num(t.x, 2),
		                 num(t.y, 2),
		                 num(t.z, 2),
		                 num(I.height, 1),
		                 I.dbh > 0 ? num(I.dbh * 100, 1) : "–",
		                 num(crownD, 1),
		                 num(I.crownArea, 1),
		                 I.crownBaseHeight >= 0 ? num(I.crownBaseHeight, 1) : "–",
		                 I.volume > 0 ? num(I.volume, 2) : "–",
		                 I.type == 1 ? "ihl" : (I.type == 2 ? "list" : "–"),
		                 I.stemDetected ? "áno" : "nie",
		                 qcShort(I.qc)};
		double x = 0;
		for (int c = 0; c < v.size(); ++c)
		{
			p.drawText(QRectF(x + R.mm(0.5), y, R.mm(cw[c]) - R.mm(1), rowH), (c == 0 || c == lastCol ? Qt::AlignLeft : Qt::AlignRight) | Qt::AlignVCenter, v[c]);
			x += R.mm(cw[c]);
		}
		y += rowH;
	}
	// QC legend
	if (y + R.mm(30) > R.H - R.mm(16))
	{
		R.newPage(foot);
		y = 0;
	}
	y += R.mm(4);
	p.setPen(Qt::black);
	R.font(8, true);
	p.drawText(QRectF(0, y, R.W, R.mm(5)), Qt::AlignLeft | Qt::AlignVCenter, "Kódy kontroly kvality (QC)");
	y += R.mm(5);
	R.font(7.5);
	const QString legend = "VV – viac oddelených vrcholov koruny (možné zliatie stromov) · SK – koruna široká na danú výšku (možné zliatie) · "
	                       "FR – malý fragment · DV – štíhlosť h/d mimo bežného rozsahu · BK – kmeň nebol nájdený (strom zo zhluku) · "
	                       "NK – náklon kmeňa nad 30° · OK – strom zasahuje k okraju mračna (môže byť neúplný). "
	                       "Súradnice v systéme mračna; DBH meraný vo výške 1,3 m nad terénom; plocha územia = pôdorys mračna. "
	                       "Nas. = výška nasadenia koruny. V = objem kmeňa odhadnutý ako π/4·d²·h·f (f = 0,45 ihličnan, 0,50 listnáč, 0,48 neurčený) – "
	                       "orientačná hodnota, nie náhrada objemových tabuliek. Typ = odhad podľa tvaru koruny (kužeľovitá koruna = ihličnan).";
	p.drawText(QRectF(0, y, R.W, R.mm(20)), Qt::AlignLeft | Qt::AlignTop | Qt::TextWordWrap, legend);
	R.footer(foot);
	p.end();
	return true;
}
