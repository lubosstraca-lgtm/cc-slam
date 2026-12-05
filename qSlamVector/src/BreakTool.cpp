#include "BreakTool.h"

#include "BreakCore.h"
#include "BuildInfo.h"
#include "CCCompat.h"
#include "EdgeExport.h"
#include "RunProgress.h"

// CloudCompare
#include <ccHObject.h>
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccScalarField.h>

// Qt
#include <QAbstractItemView>
#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeySequence>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPointer>
#include <QPushButton>
#include <QSettings>
#include <QShortcut>
#include <QTableWidget>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace breaktool
{
namespace
{

QString kTag()
{
	return QStringLiteral("[Terénne hrany] ");
}

const char* kSettings = "qSlamVector/Breaks";

QString typeLabel(int t)
{
	switch (t)
	{
	case breakcore::TOP:
		return QString::fromUtf8("Horná hrana svahu");
	case breakcore::FOOT:
		return QString::fromUtf8("Päta svahu");
	case breakcore::DITCH:
		return QString::fromUtf8("Os priekopy");
	case breakcore::RIDGE:
		return QString::fromUtf8("Hrebeň");
	case breakcore::VALLEY:
		return QString::fromUtf8("Údolnica");
	default:
		return QString("?");
	}
}

ccColor::Rgba typeColor(int t)
{
	switch (t)
	{
	case breakcore::TOP:
		return ccColor::Rgba(230, 50, 50, 255);
	case breakcore::FOOT:
		return ccColor::Rgba(40, 110, 255, 255);
	case breakcore::DITCH:
		return ccColor::Rgba(0, 200, 220, 255);
	case breakcore::RIDGE:
		return ccColor::Rgba(240, 150, 30, 255);
	default:
		return ccColor::Rgba(40, 200, 80, 255);
	}
}

using Pts = std::vector<std::array<double, 3>>;

double lengthOf(const Pts& L, bool closed)
{
	double len = 0;
	for (size_t k = 1; k <= L.size(); ++k)
	{
		if (k == L.size() && !closed)
			break;
		const auto& a = L[k - 1];
		const auto& b = L[k % L.size()];
		len += std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2]));
	}
	return len;
}

QString lineName(int type, double len, double dh)
{
	return QString::fromUtf8("%1 – %2 m, Δh %3 m").arg(typeLabel(type)).arg(len, 0, 'f', 1).arg(dh, 0, 'f', 2);
}

//! polyline in the frame of `ref` (local coordinates of the cloud), tagged with the DXF layer of its type
ccPolyline* makeLine(const Pts& L, bool closed, int type, double dh, double angle, const ccPointCloud& ref)
{
	auto* vert = new ccPointCloud("vertices");
	if (!vert->reserve(unsigned(L.size())))
	{
		delete vert;
		return nullptr;
	}
	for (const auto& p : L)
		vert->addPoint(CCVector3(PointCoordinateType(p[0]), PointCoordinateType(p[1]), PointCoordinateType(p[2])));
	vert->copyGlobalShiftAndScale(ref);
	vert->setEnabled(false);
	auto* pl = new ccPolyline(vert);
	if (!pl->reserve(unsigned(L.size())))
	{
		delete pl;
		delete vert;
		return nullptr;
	}
	pl->addPointIndex(0, unsigned(L.size()));
	pl->setClosed(closed);
	pl->addChild(vert);
	pl->copyGlobalShiftAndScale(ref);
	pl->setColor(typeColor(type));
	pl->showColors(true);
	pl->setWidth(2);
	pl->setName(lineName(type, lengthOf(L, closed), dh));
	pl->setMetaData("SN_layer", QString(breakcore::layerName(type)));
	pl->setMetaData("TB_type", type);
	pl->setMetaData("TB_dh", dh);
	pl->setMetaData("TB_angle", angle);
	pl->setMetaData("TB_length", lengthOf(L, closed));
	return pl;
}

Pts vertices(const ccPolyline* pl)
{
	Pts L;
	for (unsigned i = 0; i < pl->size(); ++i)
	{
		const CCVector3* P = pl->getPoint(i);
		L.push_back({double(P->x), double(P->y), double(P->z)});
	}
	return L;
}

//! terrain points: Classification = 2, or the older "SN Ground" = 1
struct Terrain
{
	CCCoreLib::ScalarField* sf = nullptr;
	int value = 2;
	QString name;
	bool is(size_t i) const { return std::lround(sf->getValue(unsigned(i))) == value; }
};

Terrain findTerrain(ccPointCloud* pc, size_t& count)
{
	Terrain T;
	count = 0;
	const std::pair<const char*, int> fields[] = {{"Classification", 2}, {"SN Ground", 1}};
	for (const auto& f : fields)
	{
		CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, f.first);
		if (!sf)
			continue;
		T.sf = sf, T.value = f.second, T.name = QString("%1 = %2").arg(f.first).arg(f.second);
		for (unsigned i = 0; i < pc->size(); ++i)
			count += T.is(i);
		if (count)
			return T;
	}
	T.sf = nullptr;
	return T;
}

// ------------------------------------------------------------------------------------ settings

struct Settings
{
	breakcore::Params p;
	bool preview = false;
};

struct Preset
{
	const char* name;
	double cell, sigma, minDh, angle, length, gap, simplify;
};
const Preset kPresets[] = {{"Cesta / železnica", 0.05, 0.25, 0.30, 10, 2.0, 1.0, 0.03}, {"Prírodný terén", 0.20, 1.00, 0.50, 10, 5.0, 2.0, 0.05}};

bool settingsDialog(QWidget* parent, const ccPointCloud* pc, size_t groundCount, const QString& field, Settings& s)
{
	QSettings st;
	st.beginGroup(kSettings);
	QDialog dlg(parent);
	dlg.setWindowTitle(QString::fromUtf8("Terénne hrany"));
	auto* v = new QVBoxLayout(&dlg);
	auto* info = new QLabel(QString::fromUtf8("Mračno: <b>%1</b>, terén (%2): %3 mil. bodov")
	                            .arg(pc->getName(), field)
	                            .arg(double(groundCount) / 1e6, 0, 'f', 2));
	info->setWordWrap(true);
	v->addWidget(info);

	auto spin = [](double lo, double hi, double val, int dec, double step, const QString& suffix, const QString& tip) {
		auto* sb = new QDoubleSpinBox;
		sb->setRange(lo, hi);
		sb->setDecimals(dec);
		sb->setSingleStep(step);
		sb->setValue(val);
		sb->setSuffix(suffix);
		sb->setToolTip(tip);
		return sb;
	};
	const Preset& d = kPresets[0];
	auto* preset = new QComboBox;
	for (const Preset& p : kPresets)
		preset->addItem(QString::fromUtf8(p.name));
	preset->addItem(QString::fromUtf8("— vlastné —"));
	preset->setCurrentIndex(std::clamp(st.value("preset", 0).toInt(), 0, 2));
	preset->setToolTip(QString::fromUtf8("Cesta / železnica: ostré hrany násypov, zárezov a priekop (mierka 0,25 m).\n"
	                                     "Prírodný terén: zaoblené kopce, hrebene a údolnice (mierka 1 m)."));
	auto* cell = spin(0.01, 2, st.value("cell", d.cell).toDouble(), 2, 0.01, " m", QString::fromUtf8("Bunka modelu terénu (pri veľkom území sa zväčší sama)"));
	auto* sigma = spin(0.05, 10, st.value("sigma", d.sigma).toDouble(), 2, 0.05, " m",
	                   QString::fromUtf8("Mierka zlomu: čo sa ešte považuje za hranu.\n"
	                                     "Ostrá hrana násypu 0,2–0,3 m, zaoblený terén 1–2 m."));
	auto* minDh = spin(0.01, 20, st.value("minDh", d.minDh).toDouble(), 2, 0.05, " m",
	                   QString::fromUtf8("Najmenšia výška hrany: o koľko sa terén za hranou odkloní od pokračovania druhej strany\n"
	                                     "(pri priekope a údolnici hĺbka, pri hrebeni výška). Menšie zmeny (obrubníky, koľaje) sa ignorujú."));
	auto* angle = spin(1, 80, st.value("angle", d.angle).toDouble(), 1, 1, QString::fromUtf8("°"),
	                   QString::fromUtf8("Najmenšia zmena sklonu cez hranu"));
	auto* minLen = spin(0.1, 100, st.value("minLength", d.length).toDouble(), 1, 0.5, " m", QString::fromUtf8("Kratšie hrany sa zahodia"));
	auto* gap = spin(0, 20, st.value("maxGap", d.gap).toDouble(), 1, 0.5, " m",
	                 QString::fromUtf8("Medzery v teréne (tieň stĺpa, auto) do tejto šírky sa premostia, ak súhlasí smer aj typ hrany"));
	auto* simp = spin(0.005, 1, st.value("simplify", d.simplify).toDouble(), 3, 0.005, " m",
	                  QString::fromUtf8("Tolerancia zjednodušenia (Douglas-Peucker v 3D): vrchol pribudne, kde sa hrana odchýli viac"));
	auto apply = [=](int k) {
		if (k < 0 || k > 1)
			return;
		const Preset& q = kPresets[k];
		cell->setValue(q.cell), sigma->setValue(q.sigma), minDh->setValue(q.minDh), angle->setValue(q.angle);
		minLen->setValue(q.length), gap->setValue(q.gap), simp->setValue(q.simplify);
	};
	QObject::connect(preset, QOverload<int>::of(&QComboBox::activated), &dlg, apply);
	auto* form = new QFormLayout;
	form->addRow(QString::fromUtf8("Predvoľba:"), preset);
	form->addRow(QString::fromUtf8("Bunka modelu:"), cell);
	form->addRow(QString::fromUtf8("Mierka zlomu σ:"), sigma);
	form->addRow(QString::fromUtf8("Min. výška hrany Δh:"), minDh);
	form->addRow(QString::fromUtf8("Min. zmena sklonu:"), angle);
	form->addRow(QString::fromUtf8("Min. dĺžka:"), minLen);
	form->addRow(QString::fromUtf8("Max. medzera:"), gap);
	form->addRow(QString::fromUtf8("Zjednodušenie:"), simp);
	v->addLayout(form);
	// a hand-edited value makes the preset "own"
	for (QDoubleSpinBox* sb : {cell, sigma, minDh, angle, minLen, gap, simp})
		QObject::connect(sb, &QDoubleSpinBox::editingFinished, &dlg, [=]() {
			const int k = preset->currentIndex();
			if (k < 0 || k > 1)
				return;
			const Preset& q = kPresets[k];
			const double now[] = {cell->value(), sigma->value(), minDh->value(), angle->value(), minLen->value(), gap->value(), simp->value()};
			const double ref[] = {q.cell, q.sigma, q.minDh, q.angle, q.length, q.gap, q.simplify};
			for (int i = 0; i < 7; ++i)
				if (std::abs(now[i] - ref[i]) > 1e-9)
				{
					preset->setCurrentIndex(2);
					return;
				}
		});

	auto* gTypes = new QGroupBox(QString::fromUtf8("Typy hrán"));
	auto* vt = new QVBoxLayout(gTypes);
	QCheckBox* typeBox[breakcore::TYPE_COUNT];
	for (int t = 0; t < breakcore::TYPE_COUNT; ++t)
	{
		typeBox[t] = new QCheckBox(QString("%1 (%2)").arg(typeLabel(t), breakcore::layerName(t)));
		typeBox[t]->setChecked(st.value(QString("type%1").arg(t), true).toBool());
		vt->addWidget(typeBox[t]);
	}
	v->addWidget(gTypes);
	auto* prev = new QCheckBox(QString::fromUtf8("Vytvoriť aj mračno krivosti (náhľad na ladenie prahov)"));
	prev->setToolTip(QString::fromUtf8("Mriežka modelu terénu s poľom „Krivosť napriec“: záporná = vypuklý zlom (horná hrana, hrebeň),\n"
	                                   "kladná = vydutý zlom (päta, priekopa, údolnica)"));
	prev->setChecked(st.value("preview", false).toBool());
	v->addWidget(prev);
	auto* hint = new QLabel(QString::fromUtf8("Hrany sa hľadajú len v teréne (%1). Svahy strmšie ako <i>Max. sklon terénu</i> v SLAM teréne "
	                                          "(predvolene 40°) nie sú terén – pre strmé násypy ho pred spustením zvýš.")
	                            .arg(field));
	hint->setWordWrap(true);
	v->addWidget(hint);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, [&]() {
		bool any = false;
		for (auto* b : typeBox)
			any |= b->isChecked();
		if (!any)
		{
			QMessageBox::warning(&dlg, QString::fromUtf8("Terénne hrany"), QString::fromUtf8("Vyber aspoň jeden typ hrán."));
			return;
		}
		dlg.accept();
	});
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	if (dlg.exec() != QDialog::Accepted)
		return false;

	s.p.cell = cell->value();
	s.p.sigma = sigma->value();
	s.p.minDh = minDh->value();
	s.p.minAngleDeg = angle->value();
	s.p.minLength = minLen->value();
	s.p.maxGap = gap->value();
	s.p.simplify = simp->value();
	for (int t = 0; t < breakcore::TYPE_COUNT; ++t)
		s.p.types[t] = typeBox[t]->isChecked();
	s.preview = prev->isChecked();
	st.setValue("preset", preset->currentIndex());
	st.setValue("cell", s.p.cell);
	st.setValue("sigma", s.p.sigma);
	st.setValue("minDh", s.p.minDh);
	st.setValue("angle", s.p.minAngleDeg);
	st.setValue("minLength", s.p.minLength);
	st.setValue("maxGap", s.p.maxGap);
	st.setValue("simplify", s.p.simplify);
	for (int t = 0; t < breakcore::TYPE_COUNT; ++t)
		st.setValue(QString("type%1").arg(t), s.p.types[t]);
	st.setValue("preview", s.preview);
	st.endGroup();
	return true;
}

// ------------------------------------------------------------------------------------ review window

class Review : public QDialog
{
public:
	Review(ccMainAppInterface* app, QWidget* parent)
	    : QDialog(parent, Qt::Tool)
	    , m_app(app)
	{
		setWindowTitle(QString::fromUtf8("Terénne hrany – revízia"));
		setAttribute(Qt::WA_DeleteOnClose);
		auto* v = new QVBoxLayout(this);
		m_info = new QLabel;
		m_info->setWordWrap(true);
		v->addWidget(m_info);
		m_table = new QTableWidget(0, 5);
		m_table->setHorizontalHeaderLabels({QString::fromUtf8("Typ"), QString::fromUtf8("Dĺžka (m)"), QString::fromUtf8("Δh (m)"),
		                                    QString::fromUtf8("Zlom (°)"), QString::fromUtf8("Stav")});
		m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
		m_table->setSelectionMode(QAbstractItemView::ExtendedSelection);
		m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
		m_table->verticalHeader()->setVisible(false);
		m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
		m_table->horizontalHeader()->setStretchLastSection(true);
		m_table->setSortingEnabled(false);
		v->addWidget(m_table, 1);
		m_zoom = new QCheckBox(QString::fromUtf8("Priblížiť na vybranú hranu"));
		m_zoom->setChecked(QSettings().value(QString(kSettings) + "/reviewZoom", true).toBool());
		v->addWidget(m_zoom);

		auto* row1 = new QHBoxLayout;
		auto* acc = new QPushButton(QString::fromUtf8("Prijať"));
		acc->setToolTip(QString::fromUtf8("Označí vybrané hrany ako skontrolované (hrubšia čiara)"));
		auto* rej = new QPushButton(QString::fromUtf8("Zamietnuť"));
		rej->setToolTip(QString::fromUtf8("Vybrané hrany sa zmažú (aj kláves Delete v zozname)"));
		auto* join = new QPushButton(QString::fromUtf8("Spojiť"));
		join->setToolTip(QString::fromUtf8("Spojí dve vybrané hrany rovnakého typu (najbližšie konce)"));
		row1->addWidget(acc);
		row1->addWidget(rej);
		row1->addWidget(join);
		v->addLayout(row1);
		auto* row2 = new QHBoxLayout;
		m_type = new QComboBox;
		for (int t = 0; t < breakcore::TYPE_COUNT; ++t)
			m_type->addItem(typeLabel(t));
		auto* setType = new QPushButton(QString::fromUtf8("Zmeniť typ"));
		row2->addWidget(m_type, 1);
		row2->addWidget(setType);
		v->addLayout(row2);
		auto* row3 = new QHBoxLayout;
		auto* dxf = new QPushButton(QString::fromUtf8("Export do DXF…"));
		dxf->setToolTip(QString::fromUtf8("Viditeľné hrany do DXF (vrstvy HRANA_SVAHU, PATA_SVAHU, PRIEKOPA_OS, HREBEN, UDOLNICA)"));
		auto* close = new QPushButton(QString::fromUtf8("Zavrieť"));
		row3->addWidget(dxf);
		row3->addStretch();
		row3->addWidget(close);
		v->addLayout(row3);
		resize(460, 520);

		connect(m_table, &QTableWidget::itemSelectionChanged, this, [this]() { onSelection(); });
		connect(acc, &QPushButton::clicked, this, [this]() { accept_(); });
		connect(rej, &QPushButton::clicked, this, [this]() { reject_(); });
		auto* del = new QShortcut(QKeySequence::Delete, m_table);
		del->setContext(Qt::WidgetShortcut);
		connect(del, &QShortcut::activated, this, [this]() { reject_(); });
		connect(join, &QPushButton::clicked, this, [this]() { join_(); });
		connect(setType, &QPushButton::clicked, this, [this]() { changeType(m_type->currentIndex()); });
		connect(dxf, &QPushButton::clicked, this, [this]() {
			if (ccHObject* g = find(m_group))
				edgeexport::exportDxfDialog(this, m_app, {g});
		});
		connect(close, &QPushButton::clicked, this, &QWidget::close);
		connect(m_zoom, &QCheckBox::toggled, this, [](bool on) { QSettings().setValue(QString(kSettings) + "/reviewZoom", on); });
	}

	void setGroup(ccHObject* group, const ccPointCloud* cloud)
	{
		m_group = group ? group->getUniqueID() : 0;
		m_cloudName = cloud ? cloud->getName() : QString();
		m_shiftRef = cloud ? cloud->getUniqueID() : 0;
		rebuild();
	}

private:
	ccHObject* find(unsigned id) const
	{
		ccHObject* root = m_app ? m_app->dbRootObject() : nullptr;
		return (root && id) ? root->find(id) : nullptr;
	}

	//! the polylines of the group (all subgroups), sorted by type and length
	std::vector<ccPolyline*> lines() const
	{
		std::vector<ccPolyline*> out;
		ccHObject* g = find(m_group);
		if (!g)
			return out;
		ccHObject::Container all;
		g->filterChildren(all, true, CC_TYPES::POLY_LINE, false);
		for (ccHObject* o : all)
			if (o->getMetaData("TB_type").isValid())
				out.push_back(ccHObjectCaster::ToPolyline(o));
		std::stable_sort(out.begin(), out.end(), [](ccPolyline* a, ccPolyline* b) {
			const int ta = a->getMetaData("TB_type").toInt(), tb = b->getMetaData("TB_type").toInt();
			if (ta != tb)
				return ta < tb;
			return a->getMetaData("TB_length").toDouble() > b->getMetaData("TB_length").toDouble();
		});
		return out;
	}

	void rebuild(unsigned select = 0)
	{
		const std::vector<ccPolyline*> L = lines();
		m_table->blockSignals(true);
		m_table->clearContents();
		m_table->setRowCount(int(L.size()));
		int count[breakcore::TYPE_COUNT] = {0, 0, 0, 0, 0}, accepted = 0, selRow = -1;
		double total = 0;
		for (int r = 0; r < int(L.size()); ++r)
		{
			ccPolyline* pl = L[size_t(r)];
			const int t = std::clamp(pl->getMetaData("TB_type").toInt(), 0, breakcore::TYPE_COUNT - 1);
			const bool ok = pl->getMetaData("TB_state").toString() == "ok";
			++count[t];
			accepted += ok;
			total += pl->getMetaData("TB_length").toDouble();
			auto* it = new QTableWidgetItem(typeLabel(t));
			it->setData(Qt::UserRole, pl->getUniqueID());
			const ccColor::Rgba c = typeColor(t);
			it->setForeground(QColor(c.r, c.g, c.b));
			m_table->setItem(r, 0, it);
			m_table->setItem(r, 1, new QTableWidgetItem(QString::number(pl->getMetaData("TB_length").toDouble(), 'f', 1)));
			m_table->setItem(r, 2, new QTableWidgetItem(QString::number(pl->getMetaData("TB_dh").toDouble(), 'f', 2)));
			m_table->setItem(r, 3, new QTableWidgetItem(QString::number(pl->getMetaData("TB_angle").toDouble(), 'f', 0)));
			m_table->setItem(r, 4, new QTableWidgetItem(ok ? QString::fromUtf8("prijatá") : QString()));
			if (pl->getUniqueID() == select)
				selRow = r;
		}
		m_table->blockSignals(false);
		QString summary;
		for (int t = 0; t < breakcore::TYPE_COUNT; ++t)
			if (count[t])
				summary += QString("%1%2: %3").arg(summary.isEmpty() ? QString() : QString(", ")).arg(typeLabel(t)).arg(count[t]);
		m_info->setText(L.empty() ? QString::fromUtf8("Žiadne hrany (skupina bola zmazaná alebo je prázdna).")
		                          : QString::fromUtf8("<b>%1</b>: %2 hrán, spolu %3 m, prijatých %4.<br>%5")
		                                .arg(m_cloudName)
		                                .arg(L.size())
		                                .arg(total, 0, 'f', 0)
		                                .arg(accepted)
		                                .arg(summary));
		if (selRow >= 0)
			m_table->selectRow(selRow);
	}

	std::vector<ccPolyline*> selected() const
	{
		std::vector<ccPolyline*> out;
		const QList<QTableWidgetItem*> items = m_table->selectedItems();
		std::vector<unsigned> ids;
		for (QTableWidgetItem* it : items)
			if (it->column() == 0)
				ids.push_back(it->data(Qt::UserRole).toUInt());
		for (unsigned id : ids)
			if (ccHObject* o = find(id))
				if (o->isA(CC_TYPES::POLY_LINE))
					out.push_back(ccHObjectCaster::ToPolyline(o));
		return out;
	}

	void onSelection()
	{
		const std::vector<ccPolyline*> sel = selected();
		if (sel.empty() || !m_app)
			return;
		const ccHObject::Container current = m_app->getSelectedEntities(); // a copy: it changes below
		for (ccHObject* e : current)
			m_app->setSelectedInDB(e, false);
		for (ccPolyline* pl : sel)
		{
			pl->setEnabled(true);
			m_app->setSelectedInDB(pl, true);
		}
		if (m_zoom->isChecked())
			m_app->zoomOnSelectedEntities();
		m_app->refreshAll();
	}

	void accept_()
	{
		for (ccPolyline* pl : selected())
		{
			pl->setMetaData("TB_state", QString("ok"));
			pl->setWidth(4);
			pl->prepareDisplayForRefresh();
		}
		const int row = m_table->currentRow();
		rebuild();
		if (row + 1 < m_table->rowCount())
			m_table->selectRow(row + 1); // next one to check
		m_app->refreshAll();
	}

	void reject_()
	{
		const std::vector<ccPolyline*> sel = selected();
		if (sel.empty())
			return;
		const int row = m_table->currentRow();
		const ccHObject::Container current = m_app->getSelectedEntities();
		for (ccHObject* e : current)
			m_app->setSelectedInDB(e, false);
		for (ccPolyline* pl : sel)
			m_app->removeFromDB(pl, true);
		rebuild();
		if (m_table->rowCount() > 0)
			m_table->selectRow(std::min(row, m_table->rowCount() - 1));
		m_app->refreshAll();
	}

	//! sublayer of a type (its DXF layer) inside the result group, created when missing
	ccHObject* typeGroup(int type)
	{
		ccHObject* g = find(m_group);
		if (!g)
			return nullptr;
		bool created = false;
		ccHObject* sub = edgeexport::sublayer(g, QString(breakcore::layerName(type)), created);
		if (sub && created)
			m_app->addToDB(sub, false, true, false, false);
		if (sub)
			sub->setEnabled(true);
		return sub;
	}

	ccPointCloud* refCloud() const
	{
		ccHObject* o = find(m_shiftRef);
		return o ? ccHObjectCaster::ToPointCloud(o) : nullptr;
	}

	//! replaces `old` (removed) by a new line with the vertices L in the subgroup of `type`
	ccPolyline* replace(const std::vector<ccPolyline*>& old, const Pts& L, bool closed, int type, double dh, double angle, bool ok)
	{
		ccPointCloud tmp;
		const ccPointCloud* ref = refCloud();
		if (!ref)
		{
			// the cloud was closed: the shift of the old line is kept
			tmp.copyGlobalShiftAndScale(*old.front());
			ref = &tmp;
		}
		ccHObject* sub = typeGroup(type);
		ccPolyline* pl = sub ? makeLine(L, closed, type, dh, angle, *ref) : nullptr;
		if (!pl)
			return nullptr;
		if (ok)
		{
			pl->setMetaData("TB_state", QString("ok"));
			pl->setWidth(4);
		}
		sub->addChild(pl);
		m_app->addToDB(pl, false, true, false, false);
		const ccHObject::Container current = m_app->getSelectedEntities();
		for (ccHObject* e : current)
			m_app->setSelectedInDB(e, false);
		for (ccPolyline* o : old)
			m_app->removeFromDB(o, true);
		return pl;
	}

	void changeType(int type)
	{
		const std::vector<ccPolyline*> sel = selected();
		if (sel.empty())
			return;
		unsigned last = 0;
		for (ccPolyline* pl : sel)
		{
			if (pl->getMetaData("TB_type").toInt() == type)
				continue;
			const Pts L = vertices(pl);
			const double dh = pl->getMetaData("TB_dh").toDouble(), angle = pl->getMetaData("TB_angle").toDouble();
			const bool ok = pl->getMetaData("TB_state").toString() == "ok";
			if (ccPolyline* n = replace({pl}, L, pl->isClosed(), type, dh, angle, ok))
				last = n->getUniqueID();
		}
		rebuild(last);
		m_app->refreshAll();
	}

	void join_()
	{
		const std::vector<ccPolyline*> sel = selected();
		if (sel.size() != 2 || sel[0]->isClosed() || sel[1]->isClosed())
		{
			QMessageBox::information(this, windowTitle(), QString::fromUtf8("Vyber v zozname práve dve otvorené hrany (Ctrl + klik)."));
			return;
		}
		const int ta = sel[0]->getMetaData("TB_type").toInt(), tb = sel[1]->getMetaData("TB_type").toInt();
		if (ta != tb)
		{
			QMessageBox::information(this, windowTitle(), QString::fromUtf8("Spájať sa dajú len hrany rovnakého typu – najprv zmeň typ."));
			return;
		}
		Pts A = vertices(sel[0]), B = vertices(sel[1]);
		auto d = [](const std::array<double, 3>& p, const std::array<double, 3>& q) { return std::hypot(p[0] - q[0], p[1] - q[1]); };
		// orientation with the nearest ends: A ... -> ... B
		const double c[4] = {d(A.back(), B.front()), d(A.back(), B.back()), d(A.front(), B.front()), d(A.front(), B.back())};
		const int best = int(std::min_element(c, c + 4) - c);
		if (best == 1)
			std::reverse(B.begin(), B.end());
		else if (best == 2)
			std::reverse(A.begin(), A.end());
		else if (best == 3)
			std::swap(A, B);
		if (c[best] < 1e-6)
			B.erase(B.begin());
		A.insert(A.end(), B.begin(), B.end());
		const double la = sel[0]->getMetaData("TB_length").toDouble(), lb = sel[1]->getMetaData("TB_length").toDouble();
		const double w = la + lb > 0 ? la / (la + lb) : 0.5;
		const double dh = w * sel[0]->getMetaData("TB_dh").toDouble() + (1 - w) * sel[1]->getMetaData("TB_dh").toDouble();
		const double angle = w * sel[0]->getMetaData("TB_angle").toDouble() + (1 - w) * sel[1]->getMetaData("TB_angle").toDouble();
		const bool ok = sel[0]->getMetaData("TB_state").toString() == "ok" && sel[1]->getMetaData("TB_state").toString() == "ok";
		ccPolyline* n = replace(sel, A, false, ta, dh, angle, ok);
		if (n)
			m_app->dispToConsole(kTag() + QString::fromUtf8("Spojené: %1 (medzera %2 m)").arg(n->getName()).arg(c[best], 0, 'f', 2));
		rebuild(n ? n->getUniqueID() : 0);
		m_app->refreshAll();
	}

	ccMainAppInterface* m_app = nullptr;
	unsigned m_group = 0;
	unsigned m_shiftRef = 0;
	QString m_cloudName;
	QLabel* m_info = nullptr;
	QTableWidget* m_table = nullptr;
	QCheckBox* m_zoom = nullptr;
	QComboBox* m_type = nullptr;
};

QPointer<Review> s_review;

} // namespace

void run(ccMainAppInterface* app, ccPointCloud* pc)
{
	if (!app || !pc)
		return;
	size_t groundCount = 0;
	const Terrain T = findTerrain(pc, groundCount);
	if (!T.sf)
	{
		const QString msg = QString::fromUtf8("Mračno '%1' nemá terén (pole Classification = 2).\n"
		                                      "Najprv spusti Plugins → SLAM terén → Klasifikácia terénu.")
		                        .arg(pc->getName());
		app->dispToConsole(kTag() + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		QMessageBox::warning(app->getMainWindow(), QString::fromUtf8("Terénne hrany"), msg);
		return;
	}
	Settings s;
	if (!settingsDialog(app->getMainWindow(), pc, groundCount, T.name, s))
		return;

	const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
	const size_t n = pc->size();
	breakcore::Result R;
	QElapsedTimer timer;
	timer.start();
	QString error;
	const bool ok = slamkit::runWithProgress(app->getMainWindow(), QString::fromUtf8("Terénne hrany '%1'").arg(pc->getName()),
	                                         [&](const slamkit::Progress& progress) {
		                                         R = breakcore::detect(
		                                             xyz, n, [&T](size_t i) { return T.is(i); }, s.p, s.preview,
		                                             [&progress](const char* st, double f) { return progress(st, f); });
	                                         },
	                                         error, QString::fromUtf8("SLAM vektorizácia"));
	for (const QString& line : QString::fromStdString(R.log).split('\n', Qt::SkipEmptyParts))
		app->dispToConsole(kTag() + line);
	if (!ok || !R.ok)
	{
		const QString msg = (R.cancelled || (!ok && error.isEmpty())) ? QString::fromUtf8("Prerušené.")
		                    : !error.isEmpty()                         ? error
		                    : R.error == "no terrain"                  ? QString::fromUtf8("Príliš málo bodov terénu.")
		                                                               : QString::fromStdString(R.error);
		app->dispToConsole(kTag() + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}

	// an earlier run on the same cloud is hidden (not deleted): its lines are not exported twice
	for (ccHObject* g : edgeexport::resultGroups(app))
		if (g->getMetaData("TB_cloud").isValid() && g->getMetaData("TB_cloud").toUInt() == pc->getUniqueID() && g->isEnabled())
		{
			g->setEnabled(false);
			app->dispToConsole(kTag() + QString::fromUtf8("Predošlé terénne hrany '%1' sú skryté (neexportujú sa); ak ich netreba, zmaž ich.").arg(g->getName()));
		}

	// results: "SLAM – <cloud> – terénne hrany" (SN_results: DXF export, SLAM panel) / sublayer per DXF layer / lines
	auto* group = new ccHObject(QString::fromUtf8("SLAM – %1 – terénne hrany").arg(pc->getName()));
	group->setMetaData("SN_results", true);
	group->setMetaData("TB_cloud", pc->getUniqueID());
	group->setMetaData("TB_params", QString("cell %1, sigma %2, min dh %3, min angle %4, min length %5, gap %6, simplify %7")
	                                    .arg(R.cellUsed)
	                                    .arg(s.p.sigma)
	                                    .arg(s.p.minDh)
	                                    .arg(s.p.minAngleDeg)
	                                    .arg(s.p.minLength)
	                                    .arg(s.p.maxGap)
	                                    .arg(s.p.simplify));
	group->setMetaData("TB_build", slamkit::buildInfo());
	int count[breakcore::TYPE_COUNT] = {0, 0, 0, 0, 0};
	double total = 0;
	size_t made = 0;
	for (const breakcore::Line& L : R.lines)
	{
		ccPolyline* pl = makeLine(L.pts, L.closed, L.type, L.dh, L.angleDeg, *pc);
		if (!pl)
			continue;
		bool created = false;
		ccHObject* sub = edgeexport::sublayer(group, QString(breakcore::layerName(L.type)), created);
		(sub ? sub : group)->addChild(pl);
		total += L.length;
		++made;
		++count[L.type];
	}
	if (s.preview && R.preview.nx > 0)
	{
		const breakcore::Preview& P = R.preview;
		size_t valid = 0;
		for (size_t k = 0; k < P.curv.size(); ++k)
			valid += !std::isnan(P.curv[k]) && !std::isnan(P.z[k]);
		const size_t stride = std::max<size_t>(1, valid / 5000000 + 1);
		auto* cloud = new ccPointCloud(QString::fromUtf8("Krivosť terénu – %1").arg(pc->getName()));
		std::vector<float> values;
		if (cloud->reserve(unsigned(valid / stride + 1)))
		{
			size_t c = 0;
			for (int j = 0; j < P.ny; ++j)
				for (int i = 0; i < P.nx; ++i)
				{
					const size_t k = size_t(j) * size_t(P.nx) + size_t(i);
					if (std::isnan(P.curv[k]) || std::isnan(P.z[k]) || (c++ % stride))
						continue;
					cloud->addPoint(CCVector3(PointCoordinateType(P.x0 + (i + 0.5) * P.cell), PointCoordinateType(P.y0 + (j + 0.5) * P.cell),
					                          PointCoordinateType(P.z[k])));
					values.push_back(P.curv[k]);
				}
			cloud->copyGlobalShiftAndScale(*pc);
			const int idx = cccompat::setScalarField(cloud, "Krivost napriec (1/m)", values);
			if (idx >= 0)
			{
				cloud->setCurrentDisplayedScalarField(idx);
				cloud->showSF(true);
			}
			group->addChild(cloud);
		}
		else
			delete cloud;
	}
	app->addToDB(group, false, true, false, false);
	pc->prepareDisplayForRefresh();

	QString byType;
	for (int t = 0; t < breakcore::TYPE_COUNT; ++t)
		if (count[t])
			byType += QString("%1%2 %3").arg(byType.isEmpty() ? QString() : QString(", ")).arg(typeLabel(t)).arg(count[t]);
	app->dispToConsole(kTag() + QString::fromUtf8("%1 hrán, spolu %2 m (%3), bunka %4 m, %5 s")
	                                .arg(made)
	                                .arg(total, 0, 'f', 1)
	                                .arg(byType.isEmpty() ? QString::fromUtf8("žiadne") : byType)
	                                .arg(R.cellUsed, 0, 'f', 3)
	                                .arg(double(timer.elapsed()) / 1000.0, 0, 'f', 1));
	if (made == 0)
		app->dispToConsole(kTag() + QString::fromUtf8("Žiadna hrana nesplnila prahy – skús menšiu Min. výšku hrany alebo Min. zmenu sklonu."),
		                   ccMainAppInterface::WRN_CONSOLE_MESSAGE);

	if (!s_review)
		s_review = new Review(app, app->getMainWindow());
	s_review->setGroup(group, pc);
	s_review->show();
	s_review->raise();
	app->refreshAll();
}

} // namespace breaktool
