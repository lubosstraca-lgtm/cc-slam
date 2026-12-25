#include "IntensityWindow.h"

#include "BuildInfo.h"
#include "CloudUtil.h"
#include "HesaiRaw.h"
#include "ToolWindow.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>

// std
#include <algorithm>

namespace win = slamkit::win;

namespace
{
//! the most likely intensity field
QString guessIntensityField(const ccPointCloud* pc)
{
	for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
	{
		const QString n = QString::fromStdString(pc->getScalarFieldName(int(i)));
		if (n.compare("Intensity", Qt::CaseInsensitive) == 0)
			return n;
	}
	for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
	{
		const QString n = QString::fromStdString(pc->getScalarFieldName(int(i)));
		if (n.contains("intens", Qt::CaseInsensitive) && n != IntensityWindow::kOutField)
			return n;
	}
	return {};
}

//! device / software of an OmniSLAM project (data/log.txt), empty if not found
QString projectInfo(const QString& folder)
{
	for (const QString& f : {folder + "/data/log.txt", folder + "/log.txt", folder + "/../data/log.txt"})
	{
		QFile file(f);
		if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
			continue;
		QString serial, sw;
		QTextStream in(&file);
		while (!in.atEnd())
		{
			const QString line = in.readLine();
			int k = line.indexOf("device serial number:");
			if (k >= 0)
				serial = line.mid(k + 21).trimmed();
			k = line.indexOf("software version:");
			if (k >= 0)
				sw = line.mid(k + 17).trimmed();
		}
		if (!serial.isEmpty() || !sw.isEmpty())
			return QString("%1, SW %2").arg(serial, sw);
	}
	return {};
}

QString rawSummary(const QString& folder, std::vector<std::string>* filesOut = nullptr)
{
	if (folder.trimmed().isEmpty())
		return QString::fromUtf8("<font color='#606060'>Nepovinné. Bez nich sa opraví len vzdialenosť, uhol dopadu a elevácia lúča.</font>");
	const std::vector<std::string> files = intnorm::findRawFiles(QDir::fromNativeSeparators(folder).toStdString());
	if (filesOut)
		*filesOut = files;
	if (files.empty())
		return QString::fromUtf8("<font color='#c03030'>V priečinku nie je data/lidar1.ls ani data/lidar_parts/lidar1_partNN.ls</font>");
	qint64 bytes = 0;
	for (const std::string& f : files)
		bytes += QFileInfo(QString::fromStdString(f)).size();
	const QString what = files.size() == 1 ? QFileInfo(QString::fromStdString(files.front())).fileName()
	                                       : QString::fromUtf8("%1 dielov lidar1_partNN.ls").arg(files.size());
	const QString info = projectInfo(QDir::fromNativeSeparators(folder));
	return QString::fromUtf8("✓ %1, %2 GB%3").arg(what).arg(double(bytes) / 1e9, 0, 'f', 2).arg(info.isEmpty() ? QString() : " – " + info);
}
} // namespace

IntensityWindow::IntensityWindow(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle(QString::fromUtf8("Normalizácia intenzity"));
	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(6);
	auto spin = [](double lo, double hi, int dec, double step, const QString& suffix, const QString& tip) {
		auto* sb = new QDoubleSpinBox;
		sb->setRange(lo, hi);
		sb->setDecimals(dec);
		sb->setSingleStep(step);
		sb->setSuffix(suffix);
		sb->setToolTip(tip);
		return sb;
	};

	// ---- the settings
	m_settings = new win::SettingsDialog(windowTitle(), this, [this]() {
		const std::function<void()> keep = win::snapshot(m_content, true); // what is chosen in the window itself stays
		loadSettings(true);
		keep();
	});
	{
		auto* f = m_settings->page(QString::fromUtf8("Výpočet"));
		m_radius = spin(0.005, 0.1, 3, 0.005, " m", QString::fromUtf8("Body bližšie ako toto sa berú ako to isté miesto"));
		f->addRow(QString::fromUtf8("Rovnaké miesto do:"), m_radius);
		m_gap = spin(5, 600, 0, 5, " s", QString::fromUtf8("Dva body sú z rôznych prechodov, ak ich GPS čas delí aspoň toto"));
		f->addRow(QString::fromUtf8("Iný prechod po:"), m_gap);
		m_voxel = spin(0.05, 0.5, 2, 0.05, " m", QString::fromUtf8("Veľkosť buniek pre normály a rovinnosť (uhol dopadu)"));
		f->addRow(QString::fromUtf8("Bunka rovín:"), m_voxel);
		m_pairs = new QSpinBox;
		m_pairs->setRange(100, 10000);
		m_pairs->setSingleStep(100);
		m_pairs->setSuffix(QString::fromUtf8(" tis."));
		m_pairs->setToolTip(QString::fromUtf8("Najviac párov na vyrovnanie (viac = pomalšie, presnejšie krivky)"));
		f->addRow(QString::fromUtf8("Počet párov:"), m_pairs);
		m_gain = spin(1.2, 10, 1, 0.5, QString::fromUtf8(" ×"), QString::fromUtf8("Najväčšie zosilnenie / zoslabenie jedného bodu (body takmer celkom zatienené krytom)"));
		f->addRow(QString::fromUtf8("Max. korekcia bodu:"), m_gain);
	}
	{
		auto* f = m_settings->page(QString::fromUtf8("Kryt prístroja (surové dáta)"));
		m_useAz = new QCheckBox(QString::fromUtf8("Použiť azimut hlavy XT32"));
		m_useAz->setToolTip(QString::fromUtf8("Opraví zatienenie krytom prístroja, výsledok je citeľne lepší. Treba surové dáta."));
		m_edgeLo = spin(0, 180, 0, 5, QString::fromUtf8("°"), QString::fromUtf8("Azimut XT32, pod ktorým je bod na okraji krytu"));
		f->addRow(QString::fromUtf8("Okraj krytu: azimut pod"), m_edgeLo);
		m_edgeHi = spin(180, 360, 0, 5, QString::fromUtf8("°"), QString::fromUtf8("… a nad ktorým"));
		f->addRow(QString::fromUtf8("… alebo nad"), m_edgeHi);
		m_extra = new QCheckBox(QString::fromUtf8("Zapísať aj polia xt32_azimuth a housing_edge"));
		f->addRow(m_extra);
	}

	// ---- head
	auto* hd = win::head(
	    windowTitle(), [this]() { openSettings(); }, QString::fromUtf8("Parametre výpočtu, okraj krytu prístroja. Bežne ich netreba meniť."),
	    [this]() { stop(true); });
	hd->setToolTip(slamkit::buildInfo());
	v->addWidget(hd);
	m_cloudInfo = new win::Hint(QString());
	v->addWidget(m_cloudInfo);

	// ---- what the calculation needs
	auto* form = new QFormLayout;
	form->setContentsMargins(0, 0, 0, 0);
	m_traj = new QComboBox;
	m_traj->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
	m_traj->setMinimumContentsLength(14);
	m_traj->setToolTip(QString::fromUtf8("Trajektória skenera z toho istého spracovania (trajectory.las / trajectory.csv načítaná ako mračno s GPS časom)"));
	form->addRow(QString::fromUtf8("Trajektória:"), m_traj);
	m_field = new QComboBox;
	m_field->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
	m_field->setMinimumContentsLength(14);
	form->addRow(QString::fromUtf8("Intenzita z poľa:"), m_field);
	auto* row = new QHBoxLayout;
	row->setSpacing(4);
	m_folder = new QLineEdit;
	m_folder->setPlaceholderText(QString::fromUtf8("priečinok projektu OmniSLAM"));
	m_folder->setToolTip(QString::fromUtf8("Priečinok so súborom data/lidar1.ls (surový záznam lidaru).\n"
	                                       "Mračno a trajektória musia byť z toho istého projektu."));
	auto* browse = new QPushButton(QString::fromUtf8("…"));
	browse->setFixedWidth(32);
	browse->setAutoDefault(false);
	row->addWidget(m_folder, 1);
	row->addWidget(browse);
	form->addRow(QString::fromUtf8("Surové dáta:"), row);
	v->addLayout(form);
	m_rawStatus = new QLabel;
	m_rawStatus->setWordWrap(true);
	v->addWidget(m_rawStatus);
	v->addWidget(m_useAz);

	m_info = new win::InfoBox;
	v->addWidget(m_info);

	v->addWidget(win::line());
	m_run = win::primary(QString::fromUtf8("Spustiť"));
	m_run->setAutoDefault(false);
	m_run->setMinimumHeight(27); // the disabled state has another padding
	v->addWidget(m_run);

	m_content->setMinimumWidth(win::kWidth);
	m_scroll = win::wrap(this, m_content);

	connect(browse, &QPushButton::clicked, this, [this]() {
		const QString d = QFileDialog::getExistingDirectory(this, QString::fromUtf8("Priečinok projektu OmniSLAM"), m_folder->text());
		if (!d.isEmpty())
			m_folder->setText(QDir::toNativeSeparators(d));
	});
	connect(m_folder, &QLineEdit::textChanged, this, [this](const QString&) { refreshRaw(); });
	connect(m_field, QOverload<int>::of(&QComboBox::activated), this, [this](int) {
		m_result.clear();
		updateInfo();
	});
	connect(m_useAz, &QCheckBox::clicked, this, [this](bool) {
		m_result.clear();
		updateInfo();
	});
	connect(m_traj, QOverload<int>::of(&QComboBox::activated), this, [this](int) {
		m_result.clear();
		updateInfo();
	});
	connect(m_run, &QPushButton::clicked, this, [this]() { start_(); });
	addOverriddenShortcut(Qt::Key_Escape); // Esc in the main window does not close the window

	loadSettings();
}

std::vector<ccPointCloud*> IntensityWindow::clouds() const
{
	std::vector<ccPointCloud*> out;
	ccHObject* root = m_app->dbRootObject();
	for (unsigned id : m_ids)
		if (ccPointCloud* pc = root ? ccHObjectCaster::ToPointCloud(root->find(id)) : nullptr)
			out.push_back(pc);
	return out;
}

void IntensityWindow::setClouds(const std::vector<ccPointCloud*>& clouds)
{
	m_ids.clear();
	size_t total = 0;
	for (ccPointCloud* c : clouds)
		m_ids.push_back(c->getUniqueID()), total += c->size();
	ccPointCloud* pc = clouds.front();
	m_cloudInfo->setText(QString::fromUtf8("Mračno: %1%2, %3 mil. bodov")
	                         .arg(pc->getName())
	                         .arg(clouds.size() > 1 ? QString::fromUtf8(" + %1 ďalšie").arg(clouds.size() - 1) : QString())
	                         .arg(double(total) / 1e6, 0, 'f', 1));
	m_field->clear();
	for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
	{
		const QString n = QString::fromStdString(pc->getScalarFieldName(int(i)));
		if (n != kOutField)
			m_field->addItem(n);
	}
	m_field->setCurrentText(guessIntensityField(pc));
	m_hasTime = !slamkit::guessTimeField(pc).isEmpty();
	const QString folder = pc->getMetaData("IntensityNorm.RawFolder").toString();
	if (!folder.isEmpty())
		m_folder->setText(QDir::toNativeSeparators(folder));
	m_result.clear();
	refreshTrajectories();
	refreshRaw();
}

void IntensityWindow::refreshTrajectories()
{
	const std::vector<ccPointCloud*> own = clouds();
	const unsigned keep = m_traj->currentData().toUInt();
	const QString last = QSettings().value("qSlamIntensity/trajectory").toString();
	m_traj->clear();
	int sel = -1, byName = -1;
	for (ccPointCloud* t : slamkit::trajectoryCandidates(m_app, std::vector<const ccPointCloud*>(own.begin(), own.end())))
	{
		if (t->getUniqueID() == keep)
			sel = m_traj->count();
		if (byName < 0 && t->getName() == last)
			byName = m_traj->count();
		m_traj->addItem(QString("%1 (%2 bodov)").arg(t->getName()).arg(t->size()), t->getUniqueID());
	}
	if (sel >= 0 || byName >= 0)
		m_traj->setCurrentIndex(sel >= 0 ? sel : byName);
	updateInfo();
}

void IntensityWindow::refreshRaw()
{
	std::vector<std::string> files;
	m_rawStatus->setText(win::themed(rawSummary(m_folder->text(), &files), this));
	m_hasRaw = !files.empty();
	m_useAz->setVisible(m_hasRaw); // comes from the raw data
	m_result.clear();
	updateInfo();
}

void IntensityWindow::updateInfo()
{
	QString t;
	const auto red = [](const char* s) { return "<font color='#c03030'>" + QString::fromUtf8(s) + "</font>"; };
	bool ok = false;
	if (clouds().empty())
		t = red("Mračno už nie je otvorené.") + QString::fromUtf8(" Vyber iné a spusti nástroj znova.");
	else if (!m_hasTime)
		t = red("Mračno nemá GPS čas") + QString::fromUtf8(", bez neho sa prechody skenera nedajú rozlíšiť.");
	else if (m_field->count() == 0)
		t = red("Mračno nemá žiadne pole s intenzitou.");
	else if (m_traj->count() == 0)
		t = red("Chýba trajektória.") + QString::fromUtf8(" Otvor ju do CloudCompare, okno ju nájde samo.");
	else
	{
		ok = true;
		t = !m_result.isEmpty() ? m_result
		                        : QString::fromUtf8("Vyrovná rozdiely intenzity medzi prechodmi skenera. Vznikne nové pole <b>%1</b>, pôvodná intenzita ostane.").arg(kOutField);
	}
	m_run->setEnabled(ok);
	m_info->setHtml(t);
	fitPanel();
	// widgets shown for the first time get their final size only once they are on the screen
	QTimer::singleShot(0, this, [this]() { fitPanel(); });
}

void IntensityWindow::fitPanel()
{
	win::fit(this, m_scroll, m_content, m_associatedWin ? m_associatedWin->qtHeight() : 0);
}

void IntensityWindow::start_()
{
	const std::vector<ccPointCloud*> pcs = clouds();
	ccHObject* root = m_app->dbRootObject();
	IntensitySettings s;
	s.trajectory = root ? ccHObjectCaster::ToPointCloud(root->find(m_traj->currentData().toUInt())) : nullptr;
	if (pcs.size() != m_ids.size() || !s.trajectory)
	{
		refreshTrajectories(); // something was closed meanwhile: says what is missing
		if (!pcs.empty() && pcs.size() != m_ids.size())
			setClouds(pcs);
		return;
	}
	saveSettings();
	QSettings().setValue("qSlamIntensity/trajectory", s.trajectory->getName());
	s.intensityField = m_field->currentText();
	s.rawFolder = QDir::fromNativeSeparators(m_folder->text().trimmed());
	s.useRaw = m_hasRaw && m_useAz->isChecked();
	s.extraFields = m_extra->isChecked();
	s.p.pairRadius = m_radius->value();
	s.p.minPassGap = m_gap->value();
	s.p.voxel = m_voxel->value();
	s.p.maxPairs = size_t(m_pairs->value()) * 1000;
	s.p.maxGain = m_gain->value();
	s.p.edgeLo = m_edgeLo->value();
	s.p.edgeHi = m_edgeHi->value();
	s.p.useAzimuth = s.useRaw;
	m_run->setEnabled(false);
	m_result = run ? run(pcs, s) : QString();
	updateInfo();
}

void IntensityWindow::openSettings()
{
	saveSettings();
	if (m_settings->run())
	{
		saveSettings();
		m_result.clear();
	}
	else
		loadSettings();
	updateInfo();
}

void IntensityWindow::stop(bool accepted)
{
	saveSettings();
	ccOverlayDialog::stop(accepted);
}

void IntensityWindow::loadSettings(bool defaults)
{
	QSettings st;
	// the defaults: a group nothing is ever written to
	st.beginGroup(defaults ? "qSlamIntensityDefaults" : "qSlamIntensity");
	m_useAz->setChecked(st.value("useAzimuth", true).toBool());
	m_extra->setChecked(st.value("extraFields", true).toBool());
	m_radius->setValue(st.value("pairRadius", 0.02).toDouble());
	m_gap->setValue(st.value("minPassGap", 30.0).toDouble());
	m_voxel->setValue(st.value("voxel", 0.15).toDouble());
	m_pairs->setValue(st.value("maxPairsK", 1500).toInt());
	m_gain->setValue(st.value("maxGain", 3.0).toDouble());
	m_edgeLo->setValue(st.value("edgeLo", 65.0).toDouble());
	m_edgeHi->setValue(st.value("edgeHi", 300.0).toDouble());
	if (!defaults)
		m_folder->setText(QDir::toNativeSeparators(st.value("rawFolder").toString()));
}

void IntensityWindow::saveSettings() const
{
	QSettings st;
	st.beginGroup("qSlamIntensity");
	st.setValue("useAzimuth", m_useAz->isChecked());
	st.setValue("extraFields", m_extra->isChecked());
	st.setValue("pairRadius", m_radius->value());
	st.setValue("minPassGap", m_gap->value());
	st.setValue("voxel", m_voxel->value());
	st.setValue("maxPairsK", m_pairs->value());
	st.setValue("maxGain", m_gain->value());
	st.setValue("edgeLo", m_edgeLo->value());
	st.setValue("edgeHi", m_edgeHi->value());
	st.setValue("rawFolder", QDir::fromNativeSeparators(m_folder->text().trimmed()));
}
