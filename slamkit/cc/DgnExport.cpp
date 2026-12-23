#include "DgnExport.h"

#include "DgnV8.h"
#include "DxfDgn.h"

#include <ccMainAppInterface.h>

#include <QApplication>
#include <QColor>
#include <QFile>
#include <QFont>
#include <QCheckBox>
#include <QComboBox>
#include <QCursor>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QtEndian>

#include <algorithm>
#include <map>
#include <set>

namespace slamkit
{
namespace dgnui
{
namespace
{
const char* kSeed = "slamkit/dgn/seed";
const char* kAlso = "slamkit/dgn/alsoDgn";
const char* kColors = "slamkit/dgn/colorsFromDxf";
const char* kSeen = "slamkit/dgn/seenLayers";
const char* kTag = "[DGN] ";

struct Known
{
	const char* layer;
	const char* label;
};
// the DXF layers of the SLAM plugins (TraceV2 and the panoramas add PASPORT_<type> / own names: they come
// from the exported files and are remembered)
const Known kKnown[] = {
    {"HRANY", "Vektorizácia – hrany (priesečníky rovín)"},
    {"HRANY_ODHAD", "Vektorizácia – odhadnuté časti hrán"},
    {"OBRYS_DOLE", "Vektorizácia – obrysy útvarov dole"},
    {"OBRYS_HORE", "Vektorizácia – obrysy útvarov hore"},
    {"ZVISLE_HRANY", "Vektorizácia – zvislé hrany útvarov"},
    {"OTVORY", "Vektorizácia – otvory (dvere, okná)"},
    {"PODORYS", "Vektorizácia – pôdorys podlažia"},
    {"STLPY", "Vektorizácia – hranaté stĺpy"},
    {"HRANOLY", "Vektorizácia – hranoly / nosníky"},
    {"VYLOZNIKY", "Vektorizácia – výložníky stĺpov"},
    {"VEDENIE", "Vektorizácia – vzdušné vedenie"},
    {"TROLEJ", "Vedenie V2 – trolejový drôt"},
    {"NOSNE_LANO", "Vedenie V2 – nosné lano"},
    {"POMOCNE_LANO", "Vedenie V2 – pomocné laná pri podperách"},
    {"VESIAKY", "Vedenie V2 – vešiaky"},
    {"KRIZENIE", "Vedenie V2 – kríženia / rozdvojenia"},
    {"LINIE", "Vektorizácia / sledovanie – línie (obrubníky…)"},
    {"ZNACENIE", "Vektorizácia / sledovanie – vodorovné značenie"},
    {"PROFILY", "Vektorizácia / sledovanie – línie podľa profilu"},
    {"ZNACKY", "Vektorizácia – dopravné značky"},
    {"POTRUBIA", "Vektorizácia – osi potrubí, valcov"},
    {"REZY", "Vektorizácia – rezy"},
    {"KOTY", "Vektorizácia – výškové kóty (bod + text)"},
    {"INE", "Vektorizácia – ostatné"},
    {"VRSTEVNICE", "Terén – vrstevnice"},
    {"VRSTEVNICE_HLAVNE", "Terén – hlavné vrstevnice"},
    {"TEREN_BODY", "Terén – body"},
    {"TEREN_KOTY", "Terén – kóty bodov (text)"},
    {"STROMY", "TreeSeg – stromy (značka)"},
    {"KMENE", "TreeSeg – kmene"},
    {"KMENE_DBH", "TreeSeg – hrúbka kmeňa (DBH)"},
    {"KMENE_OS", "TreeSeg – osi kmeňov"},
    {"KMENE_REZY", "TreeSeg – rezy kmeňov"},
    {"KORUNY", "TreeSeg – koruny"},
    {"KORUNY_REZY", "TreeSeg – rezy korún"},
    {"KOSTRA", "TreeSeg – kostra stromu"},
    {"POPIS", "TreeSeg – popisy stromov"},
    {"PODRAST", "TreeSeg – podrast"},
    {"PODRAST_POPIS", "TreeSeg – popis podrastu"},
    {"OCHRANNE_PASMO", "TreeSeg – ochranné pásmo"},
    {"QC_KONTROLA", "TreeSeg – kontrola kvality"},
    {"GCP_TEREN", "SLAM kontrola – bod z terénu"},
    {"GCP_CISLO", "SLAM kontrola – číslo bodu"},
    {"GCP_MRACNO", "SLAM kontrola – bod nájdený v mračne"},
    {"GCP_VEKTOR", "SLAM kontrola – vektor odchýlky"},
    {"GCP_ODCHYLKA", "SLAM kontrola – text odchýlky"},
    {"KRESBA", "Panorámy – kresba"},
    {"PASPORT", "Panorámy – pasport"},
};

// suggestions for a new seed: used only when the seed has a level of that name
const std::pair<const char*, const char*> kSuggest[] = {
    {"VRSTEVNICE", "vrstevnice"}, {"VRSTEVNICE_HLAVNE", "vrstevnice"}, {"TEREN_BODY", "teren_body"}, {"TEREN_KOTY", "body_vyska"},
    {"STLPY", "lice_stlpov"},     {"PODORYS", "budovy"},             {"OBRYS_DOLE", "budovy"},     {"OBRYS_HORE", "budovy"},
    {"GCP_CISLO", "body_cislo"},  {"GCP_TEREN", "body_znak"}};

QString labelOf(const QString& layer)
{
	for (const Known& k : kKnown)
		if (layer.compare(k.layer, Qt::CaseInsensitive) == 0)
			return QString::fromUtf8(k.label);
	if (layer.startsWith("PASPORT_", Qt::CaseInsensitive))
		return QString::fromUtf8("Panorámy – pasport");
	return QString::fromUtf8("z exportovaného DXF");
}

std::string deflateQt(const std::string& raw)
{
	const QByteArray z = qCompress(reinterpret_cast<const uchar*>(raw.data()), int(raw.size()), 6);
	return z.size() > 4 ? std::string(z.constData() + 4, size_t(z.size() - 4)) : std::string();
}

std::string inflateQt(const std::string& z)
{
	// qUncompress wants the expected size up front (big endian); it grows the buffer when the hint is short
	QByteArray in(4, '\0');
	const quint32 hint = quint32(std::min<size_t>(size_t(z.size()) * 8 + 65536, 0x7FFFFFFF));
	qToBigEndian(hint, reinterpret_cast<uchar*>(in.data()));
	in.append(z.data(), int(z.size()));
	const QByteArray out = qUncompress(in);
	return std::string(out.constData(), size_t(out.size()));
}

QString seedKey(const QString& seed)
{
	QString k = QFileInfo(seed).fileName();
	k.replace('/', '_').replace('\\', '_');
	return "slamkit/dgn/map/" + k;
}

QString mappedLevel(const QString& seed, const QString& layer)
{
	return QSettings().value(seedKey(seed) + "/" + layer.toUpper()).toString();
}

QStringList seenLayers()
{
	return QSettings().value(kSeen).toStringList();
}

void rememberLayers(const QStringList& layers)
{
	QStringList seen = seenLayers();
	for (const QString& l : layers)
	{
		bool known = false;
		for (const Known& k : kKnown)
			known |= l.compare(k.layer, Qt::CaseInsensitive) == 0;
		if (!known && !seen.contains(l.toUpper()))
			seen << l.toUpper();
	}
	QSettings().setValue(kSeen, seen);
}

//! seed levels (sorted) or an error
QStringList seedLevels(const QString& seed, QString* info)
{
	QStringList out;
	if (seed.isEmpty())
	{
		if (info)
			*info = QString::fromUtf8("<i>Vyber seed – prázdny 3D výkres DGN V8 z tvojej šablóny (hladiny, jednotky, fonty).</i>");
		return out;
	}
	dgn::SeedWriter w;
	if (!w.open(QFile::encodeName(seed).toStdString(), deflateQt, inflateQt))
	{
		if (info)
			*info = QString::fromUtf8("<span style='color:#c33'>Seed sa nedá použiť: %1</span>").arg(QString::fromStdString(w.error()));
		return out;
	}
	for (const dgn::Level& l : w.levels())
		out << QString::fromStdString(l.name);
	out.sort(Qt::CaseInsensitive);
	if (info)
		*info = QString::fromUtf8("%1 hladín, %2 UOR/m%3").arg(out.size()).arg(w.uorPerMeter())
		            .arg(w.elementCount() ? QString::fromUtf8(", už obsahuje %1 prvkov (ostanú)").arg(w.elementCount()) : QString());
	return out;
}

QString suggestion(const QString& layer, const QStringList& levels)
{
	for (const QString& l : levels)
		if (l.compare(layer, Qt::CaseInsensitive) == 0)
			return l;
	for (const auto& s : kSuggest)
		if (layer.compare(s.first, Qt::CaseInsensitive) == 0)
			for (const QString& l : levels)
				if (l.compare(QString::fromUtf8(s.second), Qt::CaseInsensitive) == 0)
					return l;
	return layer.toUpper();
}
} // namespace

bool alsoDgn()
{
	return QSettings().value(kAlso, false).toBool();
}

void setAlsoDgn(bool on)
{
	QSettings().setValue(kAlso, on);
}

QString seedPath()
{
	return QSettings().value(kSeed).toString();
}

bool settingsDialog(QWidget* parent, const QStringList& extraLayers, const QString& note)
{
	QDialog dlg(parent);
	dlg.setWindowTitle(QString::fromUtf8("DGN V8 – seed a hladiny"));
	dlg.resize(720, 640);
	auto* v = new QVBoxLayout(&dlg);
	if (!note.isEmpty())
	{
		auto* n = new QLabel(note);
		n->setWordWrap(true);
		v->addWidget(n);
	}
	auto* row = new QHBoxLayout;
	auto* path = new QLineEdit(seedPath());
	auto* browse = new QPushButton(QString::fromUtf8("…"));
	row->addWidget(new QLabel("Seed:"));
	row->addWidget(path, 1);
	row->addWidget(browse);
	v->addLayout(row);
	auto* info = new QLabel;
	info->setWordWrap(true);
	v->addWidget(info);
	auto* also = new QCheckBox(QString::fromUtf8("Pri každom exporte DXF uložiť aj DGN V8 (rovnaký názov, prípona .dgn)"));
	also->setChecked(alsoDgn());
	v->addWidget(also);
	auto* colors = new QCheckBox(QString::fromUtf8("Farby prvkov z DXF (inak farba, hrúbka a štýl podľa hladiny)"));
	colors->setChecked(QSettings().value(kColors, false).toBool());
	v->addWidget(colors);
	v->addWidget(new QLabel(QString::fromUtf8("Hladina: vyber zo seedu, alebo napíš vlastný názov – taká hladina sa v DGN vytvorí "
	                                          "(s farbou vrstvy z DXF).")));

	QStringList layers;
	for (const QString& l : extraLayers)
		if (!layers.contains(l.toUpper()))
			layers << l.toUpper();
	for (const Known& k : kKnown)
		if (!layers.contains(QString(k.layer)))
			layers << QString(k.layer);
	for (const QString& l : seenLayers())
		if (!layers.contains(l))
			layers << l;

	auto* table = new QTableWidget(layers.size(), 3);
	table->setHorizontalHeaderLabels({QString::fromUtf8("Vrstva v CC (DXF)"), QString::fromUtf8("Hladina v DGN"), QString()});
	table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
	table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
	table->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
	table->verticalHeader()->setVisible(false);
	std::vector<QComboBox*> combos;
	for (int r = 0; r < layers.size(); ++r)
	{
		auto* it = new QTableWidgetItem(layers[r]);
		it->setFlags(Qt::ItemIsEnabled);
		it->setToolTip(labelOf(layers[r]));
		if (extraLayers.contains(layers[r], Qt::CaseInsensitive))
		{
			QFont f = it->font();
			f.setBold(true);
			it->setFont(f);
		}
		table->setItem(r, 0, it);
		auto* cb = new QComboBox;
		cb->setEditable(true);
		cb->setInsertPolicy(QComboBox::NoInsert);
		table->setCellWidget(r, 1, cb);
		auto* state = new QTableWidgetItem;
		state->setFlags(Qt::ItemIsEnabled);
		table->setItem(r, 2, state);
		combos.push_back(cb);
	}
	v->addWidget(table, 1);

	QStringList levels;
	auto markRow = [&](int r) {
		const QString t = combos[size_t(r)]->currentText().trimmed();
		bool inSeed = false;
		for (const QString& l : levels)
			inSeed |= l.compare(t, Qt::CaseInsensitive) == 0;
		table->item(r, 2)->setText(t.isEmpty() ? QString() : inSeed ? QString::fromUtf8("zo seedu") : QString::fromUtf8("nová"));
		table->item(r, 2)->setForeground(inSeed ? QColor(40, 150, 40) : QColor(200, 120, 0));
	};
	auto load = [&](bool resetToSuggestions) {
		QString inf;
		levels = seedLevels(path->text().trimmed(), &inf);
		info->setText(inf);
		const QString seed = path->text().trimmed();
		for (int r = 0; r < layers.size(); ++r)
		{
			QComboBox* cb = combos[size_t(r)];
			const QString keep = cb->currentText();
			cb->blockSignals(true);
			cb->clear();
			cb->addItems(levels);
			QString cur = resetToSuggestions ? QString() : mappedLevel(seed, layers[r]);
			if (cur.isEmpty())
				cur = (!resetToSuggestions && !keep.isEmpty()) ? keep : suggestion(layers[r], levels);
			cb->setCurrentText(cur);
			cb->blockSignals(false);
			markRow(r);
		}
	};
	for (int r = 0; r < layers.size(); ++r)
		QObject::connect(combos[size_t(r)], &QComboBox::currentTextChanged, &dlg, [&, r]() { markRow(r); });
	QObject::connect(browse, &QPushButton::clicked, &dlg, [&]() {
		const QString f = QFileDialog::getOpenFileName(&dlg, QString::fromUtf8("Seed DGN V8"), path->text(), "DGN (*.dgn);;*.*");
		if (!f.isEmpty())
		{
			path->setText(f);
			load(false);
		}
	});
	QObject::connect(path, &QLineEdit::editingFinished, &dlg, [&]() { load(false); });
	load(false);

	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	auto* reset = bb->addButton(QString::fromUtf8("Predvoľby"), QDialogButtonBox::ResetRole);
	reset->setToolTip(QString::fromUtf8("Rovnaký názov ako vrstva, alebo zodpovedajúca hladina seedu, ak existuje"));
	QObject::connect(reset, &QPushButton::clicked, &dlg, [&]() { load(true); });
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	if (!dlg.exec())
		return false;

	QSettings st;
	const QString seed = path->text().trimmed();
	st.setValue(kSeed, seed);
	st.setValue(kAlso, also->isChecked());
	st.setValue(kColors, colors->isChecked());
	if (!seed.isEmpty())
		for (int r = 0; r < layers.size(); ++r)
			st.setValue(seedKey(seed) + "/" + layers[r], combos[size_t(r)]->currentText().trimmed());
	rememberLayers(extraLayers);
	return true;
}

bool convertDxf(QWidget* parent, ccMainAppInterface* app, const QString& dxfPath, const QString& dgnPath, QString* summary)
{
	auto log = [&](const QString& s, bool warn) {
		if (app)
			app->dispToConsole(kTag + s, warn ? ccMainAppInterface::WRN_CONSOLE_MESSAGE : ccMainAppInterface::STD_CONSOLE_MESSAGE);
	};
	dgn::DxfData dxf;
	std::string err;
	if (!dgn::readDxf(QFile::encodeName(dxfPath).toStdString(), dxf, &err))
	{
		QMessageBox::warning(parent, "DGN V8", QString::fromStdString(err));
		return false;
	}
	QStringList layers;
	for (const auto& l : dxf.layers())
		layers << QString::fromStdString(l.first).toUpper();
	// seed and a level for every layer of the file
	QString seed = seedPath();
	QStringList missing;
	if (!seed.isEmpty())
		for (const QString& l : layers)
			if (mappedLevel(seed, l).isEmpty())
				missing << l;
	if (seed.isEmpty() || !QFileInfo::exists(seed) || !missing.isEmpty())
	{
		const QString note = seed.isEmpty() || !QFileInfo::exists(seed)
		                         ? QString::fromUtf8("Na export do DGN V8 treba seed. Vrstvy tohto DXF sú tučne.")
		                         : QString::fromUtf8("Tieto vrstvy ešte nemajú priradenú hladinu (tučne): %1").arg(missing.join(", "));
		if (!settingsDialog(parent, layers, note))
			return false;
		seed = seedPath();
		if (seed.isEmpty())
			return false;
	}
	rememberLayers(layers);

	QApplication::setOverrideCursor(Qt::WaitCursor);
	dgn::SeedWriter w;
	bool ok = w.open(QFile::encodeName(seed).toStdString(), deflateQt, inflateQt);
	dgn::ConvertReport rep;
	if (ok)
	{
		dgn::ConvertOptions opt;
		opt.colorsFromDxf = QSettings().value(kColors, false).toBool();
		for (const QString& l : layers)
			opt.levelOf[l.toStdString()] = mappedLevel(seed, l).toStdString();
		dgn::dxfToDgn(dxf, w, opt, rep);
		ok = w.save(QFile::encodeName(dgnPath).toStdString());
	}
	QApplication::restoreOverrideCursor();
	if (!ok)
	{
		const QString e = QString::fromStdString(w.error());
		log(dgnPath + ": " + e, true);
		QMessageBox::warning(parent, "DGN V8", QString::fromUtf8("DGN sa nepodarilo uložiť:\n%1").arg(e));
		return false;
	}
	QStringList per;
	for (const auto& kv : rep.perLevel)
		per << QString("%1 %2").arg(QString::fromStdString(kv.first)).arg(kv.second);
	QStringList created;
	for (const std::string& n : rep.newLevels)
		created << QString::fromStdString(n);
	const QString s = QString::fromUtf8("%1 – %2 prvkov (%3)%4")
	                      .arg(dgnPath)
	                      .arg(rep.elements)
	                      .arg(per.join(", "))
	                      .arg(created.isEmpty() ? QString() : QString::fromUtf8("; nové hladiny: %1").arg(created.join(", ")));
	log(s, false);
	if (summary)
		*summary = s;
	return true;
}

void afterDxfExport(QWidget* parent, ccMainAppInterface* app, const QString& dxfPath)
{
	if (!alsoDgn() || dxfPath.isEmpty())
		return;
	const QFileInfo fi(dxfPath);
	convertDxf(parent, app, dxfPath, fi.absolutePath() + "/" + fi.completeBaseName() + ".dgn");
}

void convertCommand(QWidget* parent, ccMainAppInterface* app)
{
	QSettings st;
	const QStringList files = QFileDialog::getOpenFileNames(parent, QString::fromUtf8("DXF → DGN V8"), st.value("slamkit/dgn/dxfDir").toString(),
	                                                        "DXF (*.dxf)");
	if (files.isEmpty())
		return;
	st.setValue("slamkit/dgn/dxfDir", QFileInfo(files.front()).absolutePath());
	QStringList done;
	for (const QString& f : files)
	{
		const QFileInfo fi(f);
		const QString out = fi.absolutePath() + "/" + fi.completeBaseName() + ".dgn";
		if (QFileInfo::exists(out) &&
		    QMessageBox::question(parent, "DGN V8", QString::fromUtf8("Súbor už existuje, prepísať?\n%1").arg(out)) != QMessageBox::Yes)
			continue;
		QString s;
		if (convertDxf(parent, app, f, out, &s))
			done << s;
		else
			break;
	}
	if (!done.isEmpty())
		QMessageBox::information(parent, "DGN V8", QString::fromUtf8("Uložené:\n%1").arg(done.join("\n")));
}
} // namespace dgnui
} // namespace slamkit
