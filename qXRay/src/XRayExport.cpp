// X-ray: georeferenced top-view image of any size.
//
// The area is rendered block by block (about 4096 px wide, with a margin so that the screen-space
// shading has the same neighbourhood at the block edges), every block with the same exposure
// (locked from a few probe blocks - otherwise every block would get its own brightness), and the
// blocks are written into a tiled GeoTIFF / BigTIFF, one image (PNG / JPEG) or a set of PNG tiles,
// always with a world file in the global coordinates of the clouds.

#include "XRayExport.h"

#include "TiledTiff.h"
#include "ccXRayFilter.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObject.h>
#include <ccLog.h>
#include <ccPointCloud.h>

// Qt
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QImage>
#include <QLabel>
#include <QMessageBox>
#include <QProgressDialog>
#include <QSettings>
#include <QTextStream>

// std
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace
{
const int kTile = 512;    //!< TIFF tile
const int kBlock = 4096;  //!< block width (rendered at once)
const int kMargin = 64;   //!< rendered around a block, cut off (shading at the edges)
const double kMaxSingle = 100e6; //!< pixels of a single PNG / JPEG

struct Extent
{
	double x0 = 0, y0 = 0, x1 = 0, y1 = 0; //!< global
	bool valid() const { return x1 > x0 && y1 > y0; }
	void add(const CCVector3d& P)
	{
		if (!valid() && x0 == 0 && x1 == 0)
		{
			x0 = x1 = P.x, y0 = y1 = P.y;
			x1 += 1e-9, y1 += 1e-9;
			return;
		}
		x0 = std::min(x0, P.x), x1 = std::max(x1, P.x), y0 = std::min(y0, P.y), y1 = std::max(y1, P.y);
	}
};

//! the window footprint (global) from the current camera
bool viewCorners(ccGLWindowInterface* win, const ccGenericPointCloud* ref, CCVector3d& tl, CCVector3d& tr, CCVector3d& bl)
{
	ccGLCameraParameters cam;
	win->getGLCameraParameters(cam);
	const double vw = cam.viewport[2], vh = cam.viewport[3];
	CCVector3d a, b, c;
	if (cam.perspective || vw < 2 || vh < 2 || !cam.unproject(CCVector3d(0, vh, 0.5), a) || !cam.unproject(CCVector3d(vw, vh, 0.5), b) ||
	    !cam.unproject(CCVector3d(0, 0, 0.5), c))
		return false;
	tl = ref ? ref->toGlobal3d(a) : a, tr = ref ? ref->toGlobal3d(b) : b, bl = ref ? ref->toGlobal3d(c) : c;
	return true;
}

bool writeWorldFile(const QString& path, double A, double D, double B, double E, double C, double F)
{
	QFile wf(path);
	if (!wf.open(QIODevice::WriteOnly | QIODevice::Text))
		return false;
	QTextStream ts(&wf);
	for (double v : {A, D, B, E, C, F})
		ts << QString::number(v, 'f', 10) << "\n";
	return true;
}

QString worldExt(const QString& path)
{
	const QString e = QFileInfo(path).suffix().toLower();
	return e == "png" ? "pgw" : (e == "jpg" || e == "jpeg" ? "jgw" : "tfw");
}
QString worldPath(const QString& path)
{
	return QFileInfo(path).absolutePath() + "/" + QFileInfo(path).completeBaseName() + "." + worldExt(path);
}

std::vector<uint8_t> deflateTile(const uint8_t* data, size_t size)
{
	// qCompress: 4 bytes of length (big endian) + a zlib stream = TIFF Deflate
	const QByteArray z = qCompress(reinterpret_cast<const uchar*>(data), int(size), 6);
	if (z.size() <= 4)
		return {};
	return std::vector<uint8_t>(z.begin() + 4, z.end());
}

//! automated test (no dialogs): SLAMKIT_XRAY_TEST="area;resolution;format;path" (area 0 view,
//! 1 selected, 2 all clouds; format 0 GeoTIFF, 1 PNG, 2 JPEG, 3 PNG tiles); warnings go to stderr
bool testSpec(int& area, double& res, int& format, QString& path)
{
	const QStringList t = QString::fromLocal8Bit(qgetenv("SLAMKIT_XRAY_TEST")).split(';');
	if (t.size() < 4)
		return false;
	area = t[0].toInt(), res = t[1].toDouble(), format = t[2].toInt(), path = t[3];
	return true;
}

void xwarn(QWidget* parent, const QString& text)
{
	int a, f;
	double r;
	QString p;
	if (testSpec(a, r, f, p))
	{
		fprintf(stderr, "[X-ray test] WARNING: %s\n", text.toUtf8().constData());
		ccLog::Warning("[X-ray] " + text);
		return;
	}
	QMessageBox::warning(parent, "X-ray", text);
}
} // namespace

void xrayExportGeoImage(QWidget* parent)
{
	ccGLWindowInterface* win = xrayExportWindow();
	if (!win)
	{
		xwarn(parent, QString::fromUtf8("Nie je otvorené 3D okno."));
		return;
	}
	// clouds: the shift of the first displayed cloud gives the global coordinates (a job shares one)
	ccHObject* root = win->getSceneDB();
	ccHObject::Container clouds, selected;
	if (root)
	{
		ccHObject::Container all;
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
		for (ccHObject* o : all)
			if (o->isDisplayedIn(win))
				clouds.push_back(o);
		ccHObject::Container any;
		root->filterChildren(any, true, CC_TYPES::HIERARCHY_OBJECT, false);
		for (ccHObject* o : any)
			if (o->isSelected() && o->isDisplayedIn(win))
				selected.push_back(o);
	}
	ccPointCloud* ref = clouds.empty() ? nullptr : static_cast<ccPointCloud*>(clouds.front());
	CCVector3d tl, tr, bl;
	if (!viewCorners(win, ref, tl, tr, bl))
	{
		xwarn(parent, QString::fromUtf8("Export funguje len v ortografickom pohľade.\n"
		                                                        "Vypni perspektívu (Display → Projection / klávesa F3)."));
		return;
	}
	// candidate extents
	Extent eView, eSel, eAll;
	for (const CCVector3d& P : {tl, tr, bl, tr + bl - tl})
		eView.add(P);
	auto addBox = [](Extent& e, ccHObject* o) {
		const ccBBox bb = o->getOwnBB();
		if (!bb.isValid())
			return;
		auto* sh = dynamic_cast<ccShiftedObject*>(o);
		for (int k = 0; k < 4; ++k)
		{
			const CCVector3 c((k & 1) ? bb.maxCorner().x : bb.minCorner().x, (k & 2) ? bb.maxCorner().y : bb.minCorner().y, bb.minCorner().z);
			e.add(sh ? sh->toGlobal3d(c) : c.toDouble());
		}
	};
	for (ccHObject* o : selected)
		addBox(eSel, o);
	for (ccHObject* o : clouds)
		addBox(eAll, o);

	// ---- dialog
	QSettings st;
	st.beginGroup("qXRay/Export");
	QDialog dlg(parent);
	dlg.setWindowTitle(QString::fromUtf8("Export obrazu s world súborom"));
	auto* form = new QFormLayout(&dlg);
	auto* area = new QComboBox;
	area->addItem(QString::fromUtf8("Aktuálny pohľad"));
	area->addItem(QString::fromUtf8("Vybrané objekty (obálka)"));
	area->addItem(QString::fromUtf8("Všetky zobrazené mračná"));
	area->setToolTip(QString::fromUtf8("Vybrané objekty: napr. polylínia / obdĺžnik nakreslený v CloudCompare, alebo výrez mračna"));
	if (!eSel.valid())
		area->setItemData(1, 0, Qt::UserRole - 1); // disabled
	area->setCurrentIndex(eSel.valid() ? std::min(2, st.value("area", 0).toInt()) : (st.value("area", 0).toInt() == 2 ? 2 : 0));
	auto* res = new QDoubleSpinBox;
	res->setRange(0.001, 10.0);
	res->setDecimals(3);
	res->setSingleStep(0.005);
	res->setSuffix(QString::fromUtf8(" m/px"));
	res->setValue(st.value("resolution", 0.01).toDouble());
	auto* fmt = new QComboBox;
	fmt->addItems({QString::fromUtf8("GeoTIFF (.tif + .tfw) – ľubovoľná veľkosť"), QString::fromUtf8("PNG (.png + .pgw) – jeden obraz"),
	               QString::fromUtf8("JPEG (.jpg + .jgw) – jeden obraz"), QString::fromUtf8("PNG dlaždice (+ .pgw ku každej)")});
	fmt->setCurrentIndex(std::max(0, std::min(3, st.value("format2", 0).toInt())));
	auto* comp = new QCheckBox(QString::fromUtf8("Komprimovať TIFF (Deflate, bezstratovo)"));
	comp->setChecked(st.value("deflate", true).toBool());
	auto* info = new QLabel;
	info->setWordWrap(true);
	auto extentOf = [&]() { return area->currentIndex() == 1 ? eSel : (area->currentIndex() == 2 ? eAll : eView); };
	auto update = [&]() {
		const Extent e = extentOf();
		const double w = (e.x1 - e.x0) / res->value(), h = (e.y1 - e.y0) / res->value();
		const double mpx = w * h / 1e6;
		QString t = QString::fromUtf8("%1 × %2 m → %3 × %4 px (%5 Mpx)")
		                .arg(e.x1 - e.x0, 0, 'f', 1)
		                .arg(e.y1 - e.y0, 0, 'f', 1)
		                .arg(qint64(std::ceil(w)))
		                .arg(qint64(std::ceil(h)))
		                .arg(mpx, 0, 'f', 0);
		if (fmt->currentIndex() == 0)
			t += QString::fromUtf8(", súbor do ~%1 MB").arg(qint64(mpx * 3 * (comp->isChecked() ? 0.5 : 1.0)));
		if ((fmt->currentIndex() == 1 || fmt->currentIndex() == 2) && w * h > kMaxSingle)
			t += QString::fromUtf8("<br><b>Na jeden obraz je to priveľa (limit 100 Mpx) – použi GeoTIFF alebo dlaždice.</b>");
		info->setText(t);
		comp->setEnabled(fmt->currentIndex() == 0);
	};
	QObject::connect(res, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, [&](double) { update(); });
	QObject::connect(area, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { update(); });
	QObject::connect(fmt, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { update(); });
	QObject::connect(comp, &QCheckBox::toggled, &dlg, [&](bool) { update(); });
	update();
	form->addRow(QString::fromUtf8("Oblasť:"), area);
	form->addRow(QString::fromUtf8("Rozlíšenie:"), res);
	form->addRow(QString::fromUtf8("Formát:"), fmt);
	form->addRow(comp);
	form->addRow(info);
	auto* note = new QLabel(QString::fromUtf8("Kreslí sa pohľad zhora po blokoch (~4096 px) so spoločným jasom. Súradnice world súboru sú globálne\n"
	                                          "súradnice mračna (napr. S-JTSK). Hustotu pri jemnom rozlíšení zvýši nastavenie „Bodov na GPU“."));
	note->setWordWrap(true);
	form->addRow(note);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	form->addRow(bb);
	int tArea = 0, tFormat = 0;
	double tRes = 0;
	QString tPath;
	const bool test = testSpec(tArea, tRes, tFormat, tPath);
	if (test)
	{
		area->setCurrentIndex(tArea);
		res->setValue(tRes);
		fmt->setCurrentIndex(tFormat);
		fprintf(stderr, "[X-ray test] extent %s\n", info->text().toUtf8().constData());
	}
	else if (dlg.exec() != QDialog::Accepted)
		return;
	const Extent E = extentOf();
	const double r = res->value();
	const int format = fmt->currentIndex();
	st.setValue("area", area->currentIndex());
	st.setValue("resolution", r);
	st.setValue("format2", format);
	st.setValue("deflate", comp->isChecked());
	if (!E.valid())
		return;
	const qint64 W = qint64(std::ceil((E.x1 - E.x0) / r)), H = qint64(std::ceil((E.y1 - E.y0) / r));
	if ((format == 1 || format == 2) && double(W) * double(H) > kMaxSingle)
	{
		xwarn(parent, QString::fromUtf8("Na jeden obraz je to priveľa – použi GeoTIFF alebo PNG dlaždice."));
		return;
	}
	if (W > 4000000 || H > 4000000)
		return;

	static const char* ext[] = {"tif", "png", "jpg", "png"};
	const QString path = test ? tPath
	                          : QFileDialog::getSaveFileName(parent, QString::fromUtf8("Uložiť obraz"), st.value("dir").toString() + "/xray." + ext[format],
	                                                         QString("*.%1").arg(ext[format]));
	if (path.isEmpty())
		return;
	st.setValue("dir", QFileInfo(path).absolutePath());

	// ---- output
	xraytiff::TiledTiffWriter tiff;
	QImage canvas;
	if (format == 0)
	{
#ifdef _WIN32
		FILE* f = _wfopen(reinterpret_cast<const wchar_t*>(QDir::toNativeSeparators(path).utf16()), L"wb");
#else
		FILE* f = std::fopen(QFile::encodeName(path).constData(), "wb");
#endif
		if (!f || !tiff.open(f, uint32_t(W), uint32_t(H), kTile, comp->isChecked() ? xraytiff::Deflate(deflateTile) : xraytiff::Deflate{}))
		{
			xwarn(parent, QString::fromUtf8("Súbor sa nedá vytvoriť: %1").arg(path));
			return;
		}
		tiff.setGeo(E.x0, E.y1, r);
	}
	else if (format == 1 || format == 2)
	{
		canvas = QImage(int(W), int(H), QImage::Format_RGB888);
		if (canvas.isNull())
		{
			xwarn(parent, QString::fromUtf8("Na obraz nie je dosť pamäte – použi GeoTIFF."));
			return;
		}
		canvas.fill(Qt::black);
	}

	// ---- camera: top view, block width = kBlock + 2 margins
	const ccViewportParameters saved = win->getViewportParameters();
	win->setView(CC_TOP_VIEW, false);
	// move the view over (gx, gy) keeping the focal distance: in CloudCompare the focal distance is
	// camera z - pivot z, so pivot and camera must not end up at the same height (zero width view)
	auto aimAt = [&](double gx, double gy) {
		const ccViewportParameters vp = win->getViewportParameters();
		const double f = vp.getFocalDistance();
		CCVector3d L = ref ? ref->toLocal3d(CCVector3d(gx, gy, 0.0)) : CCVector3d(gx, gy, 0.0);
		L.z = vp.getPivotPoint().z;
		win->setPivotPoint(L, false, false);
		win->setCameraPos(CCVector3d(L.x, L.y, L.z + f));
		win->setFocalDistance(f);
	};
	// size of the view straight from the camera (pixel size x viewport): the GL matrices are only
	// updated at the next paint, so unprojecting right after a camera change gives nonsense
	const double gScale = ref && ref->getGlobalScale() > 0 ? ref->getGlobalScale() : 1.0;
	auto viewSize = [&](double& w, double& h, int& glW) {
		ccGLCameraParameters cam;
		win->getGLCameraParameters(cam);
		if (cam.perspective || cam.viewport[2] < 2 || cam.viewport[3] < 2 || !(cam.pixelSize > 0))
			return false;
		glW = cam.viewport[2];
		w = cam.pixelSize * cam.viewport[2] / gScale;
		h = cam.pixelSize * cam.viewport[3] / gScale;
		return true;
	};
	// visible area of one block: the short side of the window at least one TIFF tile + margins,
	// the long side at most ~8000 px (graphics card)
	double fitW = (kBlock + 2 * kMargin) * r, winW = 0, winH = 0;
	int glW = 1;
	bool sized = false;
	for (int it = 0; it < 8 && !sized; ++it)
	{
		win->setCameraFocalToFitWidth(fitW * gScale);
		aimAt(0.5 * (E.x0 + E.x1), 0.5 * (E.y0 + E.y1));
		if (!viewSize(winW, winH, glW))
			break;
		const double pxS = std::min(winW, winH) / r, pxL = std::max(winW, winH) / r;
		if (pxS < kTile + 2 * kMargin + 1)
			fitW *= (kTile + 2.0 * kMargin + 2) * 1.05 / std::max(1.0, pxS);
		else if (pxL > 8000)
			fitW *= 7900.0 / pxL;
		else
			sized = true;
	}
	const float zoom = float(winW / (glW * r)); // image pixel ~ r (the exact size is taken from the image)
	const int blockW = int(std::floor((winW / r - 2 * kMargin) / kTile)) * kTile;
	const int blockH = int(std::floor((winH / r - 2 * kMargin) / kTile)) * kTile;
	if (!sized || blockW < kTile || blockH < kTile)
	{
		win->setViewportParameters(saved);
		xwarn(parent,
		                     QString::fromUtf8("Blok exportu sa nepodarilo nastaviť (okno %1 × %2 m pri %3 m/px). Skús iné rozlíšenie\n"
		                                       "alebo vypni perspektívu (F3).")
		                         .arg(winW, 0, 'f', 1)
		                         .arg(winH, 0, 'f', 1)
		                         .arg(r));
		return;
	}
	const int nbx = int((W + blockW - 1) / blockW), nby = int((H + blockH - 1) / blockH);

	// one block: rendered image + its footprint (centred on the camera, top view: x right, y up)
	auto renderBlock = [&](int bx, int by, QImage& img, CCVector3d& gTL, double& sx, double& sy) {
		const double cx = E.x0 + (bx * double(blockW) + 0.5 * blockW) * r, cy = E.y1 - (by * double(blockH) + 0.5 * blockH) * r;
		aimAt(cx, cy);
		double w = 0, h = 0;
		int gw = 1;
		if (!viewSize(w, h, gw))
			return false;
		img = win->renderToImage(zoom, false, false, true).convertToFormat(QImage::Format_RGB888);
		if (img.isNull())
			return false;
		// the image covers the whole view; its aspect may differ by a pixel from the window
		sx = w / img.width();
		sy = sx;
		gTL = CCVector3d(cx - 0.5 * w, cy + 0.5 * img.height() * sy, 0.0);
		return sx > 0;
	};

	QProgressDialog prog(QString::fromUtf8("Export X-ray…"), QString::fromUtf8("Zrušiť"), 0, nbx * nby + 1, parent);
	prog.setWindowModality(Qt::WindowModal);
	prog.setMinimumDuration(0);

	// exposure: median of a few probe blocks, then locked for every block
	auto& S = ccXRayFilter::settings();
	S.lockRef = 0.f;
	{
		std::vector<float> refs;
		const int px[] = {nbx / 2, 0, nbx - 1, 0, nbx - 1}, py[] = {nby / 2, 0, 0, nby - 1, nby - 1};
		for (int k = 0; k < std::min(5, nbx * nby); ++k)
		{
			QImage img;
			CCVector3d g;
			double sx, sy;
			S.lastRef = 0.f;
			if (renderBlock(px[k], py[k], img, g, sx, sy) && S.lastRef > 0.f)
				refs.push_back(S.lastRef);
		}
		if (!refs.empty())
		{
			std::nth_element(refs.begin(), refs.begin() + std::ptrdiff_t(refs.size() / 2), refs.end());
			S.lockRef = refs[refs.size() / 2];
		}
	}
	prog.setValue(1);

	bool ok = true, cancelled = false;
	int tiles = 0;
	std::vector<uint8_t> tileBuf(size_t(kTile) * kTile * 3);
	for (int by = 0; by < nby && ok && !cancelled; ++by)
		for (int bx = 0; bx < nbx && ok && !cancelled; ++bx)
		{
			QImage img;
			CCVector3d gTL;
			double sx = 0, sy = 0;
			if (!renderBlock(bx, by, img, gTL, sx, sy))
			{
				ok = false;
				break;
			}
			// output pixel (px, py) of this block -> pixel of the rendered image (nearest)
			const qint64 bx0 = qint64(bx) * blockW, by0 = qint64(by) * blockH;
			auto sample = [&](qint64 px, qint64 py) -> const uchar* {
				const double X = E.x0 + (px + 0.5) * r, Y = E.y1 - (py + 0.5) * r;
				const int ix = int(std::floor((X - gTL.x) / sx)), iy = int(std::floor((gTL.y - Y) / sy));
				if (ix < 0 || iy < 0 || ix >= img.width() || iy >= img.height())
					return nullptr;
				return img.constScanLine(iy) + 3 * ix;
			};
			if (format == 0)
			{
				for (int ty = 0; ty < blockH / kTile && ok; ++ty)
					for (int tx = 0; tx < blockW / kTile && ok; ++tx)
					{
						const qint64 ox = bx0 + qint64(tx) * kTile, oy = by0 + qint64(ty) * kTile;
						if (ox >= W || oy >= H)
							continue;
						for (int y = 0; y < kTile; ++y)
							for (int x = 0; x < kTile; ++x)
							{
								uint8_t* d = &tileBuf[(size_t(y) * kTile + x) * 3];
								const uchar* s = (ox + x < W && oy + y < H) ? sample(ox + x, oy + y) : nullptr;
								d[0] = s ? s[0] : 0, d[1] = s ? s[1] : 0, d[2] = s ? s[2] : 0;
							}
						ok = tiff.writeTile(uint32_t(ox / kTile), uint32_t(oy / kTile), tileBuf.data());
						++tiles;
					}
			}
			else
			{
				const int bw = int(std::min<qint64>(blockW, W - bx0)), bh = int(std::min<qint64>(blockH, H - by0));
				QImage out;
				if (format == 3)
					out = QImage(bw, bh, QImage::Format_RGB888);
				for (int y = 0; y < bh; ++y)
				{
					uchar* d = format == 3 ? out.scanLine(y) : canvas.scanLine(int(by0 + y)) + 3 * bx0;
					for (int x = 0; x < bw; ++x)
					{
						const uchar* s = sample(bx0 + x, by0 + y);
						d[3 * x] = s ? s[0] : 0, d[3 * x + 1] = s ? s[1] : 0, d[3 * x + 2] = s ? s[2] : 0;
					}
				}
				if (format == 3)
				{
					const QString tp = QString("%1/%2_%3_%4.png")
					                       .arg(QFileInfo(path).absolutePath(), QFileInfo(path).completeBaseName())
					                       .arg(by + 1, 3, 10, QChar('0'))
					                       .arg(bx + 1, 3, 10, QChar('0'));
					ok = out.save(tp) && writeWorldFile(worldPath(tp), r, 0, 0, -r, E.x0 + (bx0 + 0.5) * r, E.y1 - (by0 + 0.5) * r);
					++tiles;
				}
			}
			prog.setValue(1 + by * nbx + bx + 1);
			QApplication::processEvents();
			cancelled = prog.wasCanceled();
		}
	S.lockRef = 0.f;
	win->setViewportParameters(saved);
	win->redraw();

	if (format == 0)
		ok = tiff.close() && ok;
	else if (format == 1 || format == 2)
		ok = ok && !cancelled && canvas.save(path, nullptr, format == 2 ? 92 : -1);
	if (ok && !cancelled && format != 3)
		ok = writeWorldFile(worldPath(path), r, 0, 0, -r, E.x0 + 0.5 * r, E.y1 - 0.5 * r);
	if (!ok || cancelled)
	{
		xwarn(parent,
		                     cancelled ? QString::fromUtf8("Export prerušený.")
		                               : QString::fromUtf8("Export zlyhal%1.").arg(format == 0 && !tiff.error().empty() ? ": " + QString::fromStdString(tiff.error()) : QString()));
		return;
	}
	if (test)
		fprintf(stderr, "[X-ray test] OK %lld x %lld px, %d blocks (%d x %d px), extent %.3f %.3f %.3f %.3f\n", (long long)W, (long long)H, nbx * nby, blockW, blockH,
		        E.x0, E.y0, E.x1, E.y1);
	ccLog::Print(QString::fromUtf8("[X-ray] Export %1 × %2 px, %3 m/px, %4 blokov%5: %6")
	                 .arg(W)
	                 .arg(H)
	                 .arg(r, 0, 'f', 4)
	                 .arg(nbx * nby)
	                 .arg(format == 0 ? QString(tiff.isBig() ? ", BigTIFF" : ", TIFF") : QString())
	                 .arg(path));
}
