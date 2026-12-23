#include "GcpIO.h"
#include "ToolWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFile>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QRegularExpression>
#include <QTableWidget>
#include <QTextStream>
#include <QVBoxLayout>

#include <cmath>

namespace gcpio
{
void Mapping::toCloud(double c1, double c2, double& x, double& y) const
{
	x = swap ? c2 : c1, y = swap ? c1 : c2;
	if (negate)
		x = -x, y = -y;
}

void Mapping::fromCloud(double x, double y, double& c1, double& c2) const
{
	if (negate)
		x = -x, y = -y;
	c1 = swap ? y : x, c2 = swap ? x : y;
}

std::vector<QStringList> readTable(const QString& path, QString& error)
{
	std::vector<QStringList> out;
	QFile f(path);
	if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
	{
		error = QString::fromUtf8("Súbor sa nedá otvoriť: %1").arg(path);
		return out;
	}
	QTextStream ts(&f);
	const QRegularExpression sep("[;\\t,]|\\s+");
	while (!ts.atEnd())
	{
		QString line = ts.readLine().trimmed();
		if (line.isEmpty() || line.startsWith('#') || line.startsWith("//"))
			continue;
		// decimal comma with ; separator: "1;403988,59;..." -> keep the comma as decimal point
		if (line.contains(';'))
			line.replace(',', '.');
		QStringList t = line.split(line.contains(';') ? QRegularExpression("\\s*;\\s*") : sep, Qt::SkipEmptyParts);
		if (!t.isEmpty())
			out.push_back(t);
	}
	return out;
}

namespace
{
bool isNum(const QString& s, double* v = nullptr)
{
	bool ok = false;
	const double d = s.toDouble(&ok);
	if (v)
		*v = d;
	return ok;
}

//! how many rows fall inside the box with this mapping
int inside(const std::vector<QStringList>& t, const Mapping& m, const double box[4])
{
	int n = 0;
	for (const QStringList& r : t)
	{
		double a, b, x, y;
		if (m.col1 >= r.size() || m.col2 >= r.size() || !isNum(r[m.col1], &a) || !isNum(r[m.col2], &b))
			continue;
		m.toCloud(a, b, x, y);
		n += x >= box[0] - 20 && x <= box[2] + 20 && y >= box[1] - 20 && y <= box[3] + 20;
	}
	return n;
}
} // namespace

bool importDialog(QWidget* parent, const QString& path, const double cloudBox[4], std::vector<Row>& rows, Mapping& map)
{
	QString error;
	const std::vector<QStringList> t = readTable(path, error);
	if (t.empty())
		return false;
	int ncol = 0;
	for (const QStringList& r : t)
		ncol = std::max(ncol, int(r.size()));
	// guess: the first non-numeric (or integer) column is the name, the next three numeric ones are coordinates
	Mapping m;
	{
		const QStringList& r = t[t.size() > 1 ? 1 : 0];
		std::vector<int> num;
		for (int c = 0; c < r.size(); ++c)
			if (isNum(r[c]) && r[c].contains('.'))
				num.push_back(c);
		m.colName = 0;
		if (num.size() >= 2)
			m.col1 = num[0], m.col2 = num[1], m.colZ = num.size() >= 3 ? num[2] : -1;
	}
	// axis order and signs: the combination that puts the most points inside the clouds
	int best = -1;
	for (int k = 0; k < 4; ++k)
	{
		Mapping q = m;
		q.swap = k & 1, q.negate = k & 2;
		const int c = inside(t, q, cloudBox);
		if (c > best)
			best = c, m.swap = q.swap, m.negate = q.negate;
	}

	QDialog dlg(parent);
	dlg.setWindowTitle(QString::fromUtf8("Načítanie bodov GCP"));
	auto* v = new QVBoxLayout(&dlg);
	auto* table = new QTableWidget(std::min<int>(int(t.size()), 12), ncol);
	for (int r = 0; r < table->rowCount(); ++r)
		for (int c = 0; c < t[size_t(r)].size(); ++c)
			table->setItem(r, c, new QTableWidgetItem(t[size_t(r)][c]));
	table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
	table->setEditTriggers(QAbstractItemView::NoEditTriggers);
	table->setMinimumHeight(220);
	v->addWidget(new QLabel(QString::fromUtf8("%1 riadkov. Ukážka:").arg(t.size())));
	v->addWidget(table);
	auto* form = new QFormLayout;
	auto colCombo = [&](int sel, bool allowNone) {
		auto* c = new QComboBox;
		if (allowNone)
			c->addItem(QString::fromUtf8("— žiadny —"), -1);
		for (int k = 0; k < ncol; ++k)
			c->addItem(QString::fromUtf8("stĺpec %1").arg(k + 1), k);
		c->setCurrentIndex(c->findData(sel));
		return c;
	};
	auto* cName = colCombo(m.colName, false);
	auto* c1 = colCombo(m.col1, false);
	auto* c2 = colCombo(m.col2, false);
	auto* cz = colCombo(m.colZ, true);
	auto* order = new QComboBox;
	order->addItems({QString::fromUtf8("Y, X (S-JTSK: x mračna = Y, y mračna = X)"), QString::fromUtf8("X, Y (x mračna = 1. súradnica)")});
	// S-JTSK: x of the cloud is -Y (west), y is -X (south): column 1 (Y) -> x, i.e. no swap
	order->setCurrentIndex(m.swap ? 1 : 0);
	auto* neg = new QCheckBox(QString::fromUtf8("Zmeniť znamienka (kladné S-JTSK zo zápisníka → záporné súradnice mračna, EPSG:5514)"));
	neg->setChecked(m.negate);
	auto* fit = new QLabel;
	form->addRow(QString::fromUtf8("Číslo bodu:"), cName);
	form->addRow(QString::fromUtf8("1. súradnica:"), c1);
	form->addRow(QString::fromUtf8("2. súradnica:"), c2);
	form->addRow(QString::fromUtf8("Výška:"), cz);
	form->addRow(QString::fromUtf8("Poradie:"), order);
	form->addRow(neg);
	form->addRow(fit);
	v->addLayout(form);
	auto current = [&]() {
		Mapping q;
		q.colName = cName->currentData().toInt(), q.col1 = c1->currentData().toInt(), q.col2 = c2->currentData().toInt(), q.colZ = cz->currentData().toInt();
		q.swap = order->currentIndex() == 1;
		q.negate = neg->isChecked();
		q.name1 = q.swap ? "X" : "Y", q.name2 = q.swap ? "Y" : "X";
		return q;
	};
	auto refresh = [&]() {
		const int n = inside(t, current(), cloudBox);
		fit->setText(QString::fromUtf8("V rozsahu mračien: <b>%1 z %2</b> bodov").arg(n).arg(t.size()));
	};
	for (QComboBox* c : {cName, c1, c2, cz, order})
		QObject::connect(c, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { refresh(); });
	QObject::connect(neg, &QCheckBox::toggled, &dlg, [&](bool) { refresh(); });
	refresh();
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	slamkit::win::slovakButtons(bb, QString::fromUtf8("Načítať"));
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	if (dlg.exec() != QDialog::Accepted)
		return false;
	map = current();
	rows.clear();
	for (const QStringList& r : t)
	{
		Row row;
		double a, b, z = 0;
		if (map.col1 >= r.size() || map.col2 >= r.size() || !isNum(r[map.col1], &a) || !isNum(r[map.col2], &b))
			continue; // header, empty line
		row.name = map.colName < r.size() ? r[map.colName] : QString::number(rows.size() + 1);
		row.c1 = a, row.c2 = b;
		row.hasZ = map.colZ >= 0 && map.colZ < r.size() && isNum(r[map.colZ], &z);
		row.z = z;
		rows.push_back(row);
	}
	return !rows.empty();
}
} // namespace gcpio
