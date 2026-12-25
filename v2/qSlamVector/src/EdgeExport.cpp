#include "EdgeExport.h"
#include "ArcMeta.h"
#include "DgnExport.h"
#include "EdgeDxf.h"

// CloudCompare
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccGenericMesh.h>
#include <ccGenericPointCloud.h>
#include <ccPolyline.h>

// Qt
#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QRadioButton>
#include <QSettings>
#include <QStringList>
#include <QVBoxLayout>

#include <map>
#include <set>

namespace edgeexport
{
namespace
{

const char* kGroup = "qSlamNormals/DxfExport";

struct LayerDef
{
	const char* name;
	const char* label;
	int color;
	bool dashed = false;
};
const LayerDef kLayers[] = {{"HRANY", "Hrany (priesečníky rovín)", 1},
                            {"HRANY_ODHAD", "Odhadnuté časti hrán (bez bodov v mračne)", 8, true},
                            {"OBRYS_DOLE", "Obrysy útvarov dole", 6},
                            {"OBRYS_HORE", "Obrysy útvarov hore", 5},
                            {"ZVISLE_HRANY", "Zvislé hrany útvarov", 3},
                            {"OTVORY", "Otvory (dvere, okná)", 4},
                            {"LINIE", "Sledované línie (obrubníky…)", 30},
                            {"ZNACENIE", "Vodorovné značenie (obrysy čiar)", 50},
                            {"VEDENIE", "Vzdušné vedenie (vodiče)", 150},
                            {"TROLEJ", "Trolejový drôt (s nosným lanom)", 150},
                            {"NOSNE_LANO", "Nosné lano trolejového vedenia", 140},
                            {"POMOCNE_LANO", "Pomocné laná pri podperách", 200},
                            {"VESIAKY", "Vešiaky medzi trolejom a nosným lanom", 8},
                            {"KRIZENIE", "Kríženia / rozdvojenia vodičov", 2},
                            {"ZNACKY", "Dopravné značky (tabule)", 7},
                            {"PROFILY", "Línie prvkov podľa profilu (zvodidlá, koľajnice)", 230},
                            {"POTRUBIA", "Osi potrubí / valcov / kužeľov", 140},
                            {"STLPY", "Hranaté stĺpy (päta a hlava)", 140},
                            {"HRANOLY", "Hranoly / nosníky (os a kváder)", 30},
                            {"VYLOZNIKY", "Výložníky stĺpov (lampy, trakčné vedenie)", 30},
                            {"PODORYS", "Pôdorys podlažia", 2},
                            {"REZY", "Rezy (digitalizované v profile)", 210},
                            {"KOTY", "Výškové kóty (body s textom)", 7},
                            {"INE", "Ostatné polylínie", 7}};

QString layerOf(const ccHObject* o)
{
	const QString l = o->getMetaData("SN_layer").toString();
	return l.isEmpty() ? QString("INE") : l;
}

//! every layer used by a polyline / tagged cloud under obj (also ones this table does not know: they are offered
//! and exported too, instead of being dropped)
void gatherLayers(const ccHObject* obj, std::set<QString>& out)
{
	if (!obj)
		return;
	if (obj->isA(CC_TYPES::POLY_LINE) || ((obj->isA(CC_TYPES::POINT_CLOUD) || obj->isKindOf(CC_TYPES::MESH)) && !obj->getMetaData("SN_layer").toString().isEmpty()))
		out.insert(layerOf(obj));
	for (unsigned i = 0; i < obj->getChildrenNumber(); ++i)
		gatherLayers(obj->getChild(i), out);
}

bool knownLayer(const QString& l)
{
	for (const auto& L : kLayers)
		if (l == L.name)
			return true;
	return false;
}

void collect(ccHObject* obj, std::vector<edgedxf::Polyline>& out, const std::set<QString>& layers, std::set<unsigned>& seen,
             std::vector<edgedxf::Point>* points = nullptr, std::vector<edgedxf::Face>* faces = nullptr)
{
	if (!obj || !obj->isEnabled() || seen.count(obj->getUniqueID()))
		return;
	seen.insert(obj->getUniqueID());
	// solids (poles, pipes): meshes tagged with a layer, every triangle a 3D face
	if (faces && obj->isKindOf(CC_TYPES::MESH) && !obj->getMetaData("SN_layer").toString().isEmpty())
	{
		auto* mesh = ccHObjectCaster::ToGenericMesh(obj);
		const QString layer = layerOf(obj);
		ccGenericPointCloud* vc = mesh ? mesh->getAssociatedCloud() : nullptr;
		if (mesh && vc && layers.count(layer))
		{
			for (unsigned t = 0; t < mesh->size(); ++t)
			{
				CCVector3 A, B, C;
				mesh->getTriangleVertices(t, A, B, C);
				edgedxf::Face F;
				F.layer = layer.toStdString();
				const CCVector3d gA = vc->toGlobal3d(A), gB = vc->toGlobal3d(B), gC = vc->toGlobal3d(C);
				F.p[0] = {gA.x, gA.y, gA.z}, F.p[1] = {gB.x, gB.y, gB.z}, F.p[2] = {gC.x, gC.y, gC.z}, F.p[3] = F.p[2];
				faces->push_back(F);
			}
		}
		return; // its vertices are not exported as points
	}
	// spot heights: clouds tagged with a layer, every point with its height as the label
	if (points && obj->isA(CC_TYPES::POINT_CLOUD) && !obj->getMetaData("SN_layer").toString().isEmpty())
	{
		auto* pc = ccHObjectCaster::ToPointCloud(obj);
		const QString layer = layerOf(obj);
		if (pc && layers.count(layer))
		{
			const int dec = obj->getMetaData("SN_decimals").isValid() ? obj->getMetaData("SN_decimals").toInt() : 2;
			for (unsigned i = 0; i < pc->size(); ++i)
			{
				const CCVector3d G = pc->toGlobal3d(*pc->getPoint(i));
				edgedxf::Point P;
				P.layer = layer.toStdString();
				P.p = {G.x, G.y, G.z};
				P.text = QString::number(G.z, 'f', dec).toStdString();
				points->push_back(std::move(P));
			}
		}
	}
	if (obj->isA(CC_TYPES::POLY_LINE))
	{
		auto* pl = ccHObjectCaster::ToPolyline(obj);
		const QString layer = layerOf(obj);
		if (pl && pl->size() >= 2 && layers.count(layer))
		{
			edgedxf::Polyline P;
			P.layer = layer.toStdString();
			P.closed = pl->isClosed();
			if (!pl->getMetaData("SN_arcs").toString().isEmpty())
			{
				// straight segments and arcs: exact vertices with bulges
				for (const edgecore::ArcVertex& a : arcmeta::read(pl))
				{
					const CCVector3d G = pl->toGlobal3d(CCVector3d(a.p[0], a.p[1], a.p[2]));
					P.pts.push_back({G.x, G.y, G.z});
					P.bulge.push_back(a.bulge);
				}
			}
			else
				for (unsigned i = 0; i < pl->size(); ++i)
				{
					const CCVector3d G = pl->toGlobal3d(*pl->getPoint(i));
					P.pts.push_back({G.x, G.y, G.z});
				}
			out.push_back(std::move(P));
		}
	}
	for (unsigned i = 0; i < obj->getChildrenNumber(); ++i)
		collect(obj->getChild(i), out, layers, seen, points, faces);
}

} // namespace

QString layerLabel(const QString& layer)
{
	for (const auto& L : kLayers)
		if (layer == L.name)
			return QString::fromUtf8(L.label);
	return QString();
}

QString layerOfTree(const ccHObject* obj)
{
	if (!obj)
		return QString("INE");
	const QString l = obj->getMetaData("SN_layer").toString();
	if (!l.isEmpty())
		return l;
	for (unsigned i = 0; i < obj->getChildrenNumber(); ++i)
	{
		const QString c = layerOfTree(obj->getChild(i));
		if (c != "INE")
			return c;
	}
	return QString("INE");
}

ccHObject* sublayer(ccHObject* group, const QString& layer, bool& created)
{
	created = false;
	if (!group)
		return nullptr;
	int order = 0, k = 0;
	for (const auto& L : kLayers)
	{
		if (layer == L.name)
			order = k;
		++k;
	}
	for (unsigned i = 0; i < group->getChildrenNumber(); ++i)
	{
		ccHObject* c = group->getChild(i);
		if (c->getMetaData("SN_sublayer").toString() == layer)
			return c;
	}
	const QString label = layerLabel(layer);
	auto* sub = new ccHObject(label.isEmpty() ? layer : QString("%1 – %2").arg(layer, label));
	sub->setMetaData("SN_sublayer", layer);
	sub->setMetaData("SN_sublayerOrder", order);
	group->addChild(sub);
	created = true;
	return sub;
}

std::vector<ccHObject*> resultGroups(ccMainAppInterface* app)
{
	std::vector<ccHObject*> out;
	ccHObject* root = app ? app->dbRootObject() : nullptr;
	if (!root)
		return out;
	ccHObject::Container all;
	root->filterChildren(all, true, CC_TYPES::HIERARCHY_OBJECT, false);
	for (ccHObject* o : all)
		if (o->getMetaData("SN_results").toBool())
			out.push_back(o);
	return out;
}

bool exportDxfDialog(QWidget* parent, ccMainAppInterface* app, const std::vector<ccHObject*>& roots)
{
	// what is there to export, per layer
	std::set<QString> allLayers;
	for (const auto& L : kLayers)
		allLayers.insert(L.name);
	for (ccHObject* r : roots)
		gatherLayers(r, allLayers);
	std::vector<QString> extraLayers;
	for (const QString& l : allLayers)
		if (!knownLayer(l))
			extraLayers.push_back(l);
	std::vector<edgedxf::Polyline> probe;
	std::vector<edgedxf::Face> probeFaces;
	std::vector<edgedxf::Point> probePts;
	{
		std::set<unsigned> seen;
		for (ccHObject* r : roots)
			collect(r, probe, allLayers, seen, &probePts, &probeFaces);
	}
	if (probe.empty() && probePts.empty() && probeFaces.empty())
	{
		QMessageBox::information(parent, "Export DXF", "Nie je čo exportovať – vo výbere nie sú žiadne viditeľné hrany, obrysy ani kóty.");
		return false;
	}
	std::map<QString, int> count;
	for (const auto& P : probe)
		++count[QString::fromStdString(P.layer)];
	for (const auto& P : probePts)
		++count[QString::fromStdString(P.layer)];
	{
		// solids: counted once per layer present (not per face)
		std::set<std::string> fl;
		for (const auto& F : probeFaces)
			fl.insert(F.layer);
		for (const auto& l : fl)
			++count[QString::fromStdString(l)];
	}

	QSettings st;
	st.beginGroup(kGroup);

	QDialog dlg(parent);
	dlg.setWindowTitle("Export DXF");
	auto* v = new QVBoxLayout(&dlg);
	auto* pathRow = new QHBoxLayout;
	auto* path = new QLineEdit(st.value("path", QString()).toString());
	auto* browse = new QPushButton("…");
	pathRow->addWidget(new QLabel("Súbor:"));
	pathRow->addWidget(path, 1);
	pathRow->addWidget(browse);
	v->addLayout(pathRow);
	QObject::connect(browse, &QPushButton::clicked, &dlg, [&]() {
		const QString f = QFileDialog::getSaveFileName(&dlg, "Export DXF", path->text(), "DXF (*.dxf)");
		if (!f.isEmpty())
			path->setText(f);
	});

	auto* gGeom = new QGroupBox("Geometria");
	auto* vg = new QVBoxLayout(gGeom);
	auto* r3d = new QRadioButton("3D (skutočné výšky)");
	auto* r2d = new QRadioButton("2D pôdorys (Z = 0, zvislé hrany sa vynechajú)");
	(st.value("flat", false).toBool() ? r2d : r3d)->setChecked(true);
	vg->addWidget(r3d);
	vg->addWidget(r2d);
	auto* snapRow = new QHBoxLayout;
	auto* snapOn = new QCheckBox("Čistá topológia: spojiť konce čiar bližšie ako");
	snapOn->setToolTip("Konce polylínií, ktoré sú blízko seba, sa zlúčia do jedného bodu a konce ležiace blízko inej čiary\n"
	                   "sa na ňu presunú (T-spoj) – výkres je potom bez medzier a presahov.");
	snapOn->setChecked(st.value("snap", true).toBool());
	auto* snapTol = new QDoubleSpinBox;
	snapTol->setRange(0.001, 1.0);
	snapTol->setDecimals(3);
	snapTol->setSingleStep(0.005);
	snapTol->setSuffix(" m");
	snapTol->setValue(st.value("snapTol", 0.03).toDouble());
	snapRow->addWidget(snapOn);
	snapRow->addWidget(snapTol);
	snapRow->addStretch();
	vg->addLayout(snapRow);
	QObject::connect(snapOn, &QCheckBox::toggled, snapTol, &QWidget::setEnabled);
	snapTol->setEnabled(snapOn->isChecked());
	v->addWidget(gGeom);

	auto* gLay = new QGroupBox("Vrstvy");
	auto* vl = new QVBoxLayout(gLay);
	std::map<QString, QCheckBox*> layerBox;
	for (const auto& L : kLayers)
	{
		const int n = count.count(L.name) ? count[L.name] : 0;
		auto* cb = new QCheckBox(QString("%1 – %2 (%3)").arg(L.name, L.label).arg(n));
		cb->setChecked(n > 0 && st.value(QString("layer_%1").arg(L.name), true).toBool());
		cb->setEnabled(n > 0);
		vl->addWidget(cb);
		layerBox[L.name] = cb;
	}
	for (const QString& l : extraLayers)
	{
		const int n = count.count(l) ? count[l] : 0;
		auto* cb = new QCheckBox(QString("%1 (%2)").arg(l).arg(n));
		cb->setChecked(n > 0 && st.value(QString("layer_%1").arg(l), true).toBool());
		cb->setEnabled(n > 0);
		vl->addWidget(cb);
		layerBox[l] = cb;
	}
	v->addWidget(gLay);
	v->addWidget(new QLabel(QString::fromUtf8("Súradnice sú globálne (pôvodný systém mračna). Exportujú sa len viditeľné vrstvy a objekty –\n"
	                                          "vrstva vypnutá v strome DB alebo v paneli SLAM (Vrstvy) sa vynechá.")));
	// DGN V8 next to the DXF (seed + levels: SLAM menu -> Export DGN V8)
	auto* dgnRow = new QHBoxLayout;
	auto* dgnOn = new QCheckBox(QString::fromUtf8("Uložiť aj DGN V8 (rovnaký názov, .dgn)"));
	dgnOn->setChecked(slamkit::dgnui::alsoDgn());
	auto* dgnSet = new QPushButton(QString::fromUtf8("Seed a hladiny…"));
	dgnRow->addWidget(dgnOn);
	dgnRow->addWidget(dgnSet);
	dgnRow->addStretch();
	v->addLayout(dgnRow);
	QObject::connect(dgnSet, &QPushButton::clicked, &dlg, [&]() {
		QStringList lays;
		for (const auto& kv : count)
			lays << kv.first;
		if (slamkit::dgnui::settingsDialog(&dlg, lays))
			dgnOn->setChecked(slamkit::dgnui::alsoDgn());
	});

	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	if (!dlg.exec())
		return false;
	slamkit::dgnui::setAlsoDgn(dgnOn->isChecked());

	QString file = path->text().trimmed();
	if (file.isEmpty())
	{
		file = QFileDialog::getSaveFileName(parent, "Export DXF", QString(), "DXF (*.dxf)");
		if (file.isEmpty())
			return false;
	}
	if (!file.endsWith(".dxf", Qt::CaseInsensitive))
		file += ".dxf";
	st.setValue("path", file);
	st.setValue("flat", r2d->isChecked());
	st.setValue("snap", snapOn->isChecked());
	st.setValue("snapTol", snapTol->value());
	std::set<QString> chosen;
	for (auto& kv : layerBox)
	{
		st.setValue(QString("layer_%1").arg(kv.first), kv.second->isChecked());
		if (kv.second->isChecked())
			chosen.insert(kv.first);
	}
	st.endGroup();

	std::vector<edgedxf::Polyline> lines;
	std::vector<edgedxf::Point> points;
	std::vector<edgedxf::Face> faces;
	{
		std::set<unsigned> seen;
		for (ccHObject* r : roots)
			collect(r, lines, chosen, seen, &points, &faces);
	}
	std::vector<edgedxf::Layer> layers;
	for (const auto& L : kLayers)
		if (chosen.count(L.name))
			layers.push_back({L.name, L.color, L.dashed});
	for (const QString& l : extraLayers)
		if (chosen.count(l))
			layers.push_back({l.toStdString(), 7});
	edgedxf::Options opt;
	opt.flat = r2d->isChecked();
	opt.snap = snapOn->isChecked() ? snapTol->value() : 0.0;
	const std::string text = edgedxf::build(lines, layers, opt, points, faces);
	QFile f(file);
	if (!f.open(QIODevice::WriteOnly) || f.write(text.data(), qint64(text.size())) != qint64(text.size()))
	{
		QMessageBox::warning(parent, "Export DXF", QString("Súbor sa nedá zapísať:\n%1").arg(file));
		return false;
	}
	f.close();
	if (app)
		app->dispToConsole(QString("[Hrany] DXF: %1 – %2 polylínií, %3 kót, %6 plôch telies (%4%5)")
		                       .arg(file)
		                       .arg(lines.size())
		                       .arg(points.size())
		                       .arg(opt.flat ? "2D pôdorys" : "3D")
		                       .arg(opt.snap > 0 ? QString(", konce spojené do %1 m").arg(opt.snap, 0, 'f', 3) : QString())
		                       .arg(opt.flat ? 0 : faces.size()));
	slamkit::dgnui::afterDxfExport(parent, app, file);
	return true;
}

} // namespace edgeexport
