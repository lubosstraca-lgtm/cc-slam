#include "EdgeExport.h"
#include "EdgeDxf.h"

// CloudCompare
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPolyline.h>

// Qt
#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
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
};
const LayerDef kLayers[] = {{"HRANY", "Hrany (priesečníky rovín)", 1},
                            {"OBRYS_DOLE", "Obrysy útvarov dole", 6},
                            {"OBRYS_HORE", "Obrysy útvarov hore", 5},
                            {"ZVISLE_HRANY", "Zvislé hrany útvarov", 3},
                            {"OTVORY", "Otvory (dvere, okná)", 4},
                            {"LINIE", "Sledované línie (obrubníky…)", 30},
                            {"POTRUBIA", "Osi potrubí / valcov", 140},
                            {"INE", "Ostatné polylínie", 7}};

QString layerOf(const ccHObject* o)
{
	const QString l = o->getMetaData("SN_layer").toString();
	return l.isEmpty() ? QString("INE") : l;
}

void collect(ccHObject* obj, std::vector<edgedxf::Polyline>& out, const std::set<QString>& layers, std::set<unsigned>& seen)
{
	if (!obj || !obj->isEnabled() || seen.count(obj->getUniqueID()))
		return;
	seen.insert(obj->getUniqueID());
	if (obj->isA(CC_TYPES::POLY_LINE))
	{
		auto* pl = ccHObjectCaster::ToPolyline(obj);
		const QString layer = layerOf(obj);
		if (pl && pl->size() >= 2 && layers.count(layer))
		{
			edgedxf::Polyline P;
			P.layer = layer.toStdString();
			P.closed = pl->isClosed();
			for (unsigned i = 0; i < pl->size(); ++i)
			{
				const CCVector3d G = pl->toGlobal3d(*pl->getPoint(i));
				P.pts.push_back({G.x, G.y, G.z});
			}
			out.push_back(std::move(P));
		}
	}
	for (unsigned i = 0; i < obj->getChildrenNumber(); ++i)
		collect(obj->getChild(i), out, layers, seen);
}

} // namespace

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
	std::vector<edgedxf::Polyline> probe;
	{
		std::set<unsigned> seen;
		for (ccHObject* r : roots)
			collect(r, probe, allLayers, seen);
	}
	if (probe.empty())
	{
		QMessageBox::information(parent, "Export DXF", "Nie je čo exportovať – vo výbere nie sú žiadne viditeľné hrany ani obrysy.");
		return false;
	}
	std::map<QString, int> count;
	for (const auto& P : probe)
		++count[QString::fromStdString(P.layer)];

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
	v->addWidget(gLay);
	v->addWidget(new QLabel("Súradnice sú globálne (pôvodný systém mračna). Skryté objekty sa neexportujú."));
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	if (!dlg.exec())
		return false;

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
	std::set<QString> chosen;
	for (auto& kv : layerBox)
	{
		st.setValue(QString("layer_%1").arg(kv.first), kv.second->isChecked());
		if (kv.second->isChecked())
			chosen.insert(kv.first);
	}
	st.endGroup();

	std::vector<edgedxf::Polyline> lines;
	{
		std::set<unsigned> seen;
		for (ccHObject* r : roots)
			collect(r, lines, chosen, seen);
	}
	std::vector<edgedxf::Layer> layers;
	for (const auto& L : kLayers)
		if (chosen.count(L.name))
			layers.push_back({L.name, L.color});
	edgedxf::Options opt;
	opt.flat = r2d->isChecked();
	const std::string text = edgedxf::build(lines, layers, opt);
	QFile f(file);
	if (!f.open(QIODevice::WriteOnly) || f.write(text.data(), qint64(text.size())) != qint64(text.size()))
	{
		QMessageBox::warning(parent, "Export DXF", QString("Súbor sa nedá zapísať:\n%1").arg(file));
		return false;
	}
	f.close();
	if (app)
		app->dispToConsole(QString("[Hrany] DXF: %1 – %2 polylínií (%3)").arg(file).arg(lines.size()).arg(opt.flat ? "2D pôdorys" : "3D"));
	return true;
}

} // namespace edgeexport
