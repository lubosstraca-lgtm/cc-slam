#include "RunWindow.h"

#include "BuildInfo.h"
#include "CloudUtil.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>

// Qt
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QMainWindow>
#include <QPushButton>
#include <QScrollArea>
#include <QTimer>
#include <QVBoxLayout>

// std
#include <algorithm>

namespace slamkit
{
namespace win
{
QDoubleSpinBox* spin(double lo, double hi, int dec, double step, const QString& suffix, const QString& tip)
{
	auto* sb = new QDoubleSpinBox;
	sb->setRange(lo, hi);
	sb->setDecimals(dec);
	sb->setSingleStep(step);
	sb->setSuffix(suffix);
	sb->setToolTip(tip);
	return sb;
}

void narrow(QComboBox* c)
{
	c->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
	c->setMinimumContentsLength(14);
}

QString red(const QString& text)
{
	return "<font color='#c03030'>" + text + "</font>";
}

QString orange(const QString& text)
{
	return "<font color='#c06000'>" + text + "</font>";
}

QString millions(size_t points)
{
	return QString::fromUtf8("%1 mil. bodov").arg(double(points) / 1e6, 0, 'f', points < 100000 ? 2 : 1);
}

// ------------------------------------------------------------------ trajectory

TrajectoryCombo::TrajectoryCombo(ccMainAppInterface* app, bool optional)
    : m_app(app)
    , m_optional(optional)
{
	narrow(this);
	QObject::connect(this, QOverload<int>::of(&QComboBox::activated), this, [this](int) { m_byHand = true; });
}

void TrajectoryCombo::refresh(const std::vector<ccPointCloud*>& own, const QString& last, bool needFields, bool guessBySize)
{
	const unsigned keep = currentData().toUInt();
	size_t total = 0;
	for (const ccPointCloud* c : own)
		total += c->size();
	std::vector<ccPointCloud*> all;
	if (needFields)
		all = trajectoryCandidates(m_app, std::vector<const ccPointCloud*>(own.begin(), own.end()), false);
	else if (ccHObject* root = m_app->dbRootObject())
	{
		ccHObject::Container v;
		root->filterChildren(v, true, CC_TYPES::POINT_CLOUD, true);
		for (ccHObject* e : v)
			if (ccPointCloud* pc = ccHObjectCaster::ToPointCloud(e); pc && pc->size() >= 2 && std::find(own.begin(), own.end(), pc) == own.end())
				all.push_back(pc);
		std::stable_sort(all.begin(), all.end(), [](ccPointCloud* a, ccPointCloud* b) {
			const bool ta = a->getName().contains("traj", Qt::CaseInsensitive), tb = b->getName().contains("traj", Qt::CaseInsensitive);
			return ta != tb ? ta : a->size() < b->size();
		});
	}
	const bool blocked = blockSignals(true);
	clear();
	if (m_optional)
		addItem(QString::fromUtf8("— bez trajektórie —"), 0u);
	int kept = -1, byLast = -1, byName = -1, bySize = -1;
	for (ccPointCloud* t : all)
	{
		const int i = count();
		if (keep && t->getUniqueID() == keep)
			kept = i;
		if (byLast < 0 && !last.isEmpty() && t->getName() == last)
			byLast = i;
		if (byName < 0 && t->getName().contains("traj", Qt::CaseInsensitive))
			byName = i;
		if (bySize < 0 && guessBySize && size_t(t->size()) * 5 < total && !guessTimeField(t).isEmpty())
			bySize = i;
		addItem(QString::fromUtf8("%1 (%2 bodov)").arg(t->getName()).arg(t->size()), t->getUniqueID());
	}
	if (keep && kept < 0)
		m_byHand = false; // the chosen one was closed
	int pick = kept;
	if (pick < 0 && !(m_byHand && m_optional))
		pick = byLast >= 0 ? byLast : (byName >= 0 ? byName : bySize);
	setCurrentIndex(pick >= 0 ? pick : (count() ? 0 : -1));
	blockSignals(blocked);
}

ccPointCloud* TrajectoryCombo::cloud() const
{
	const unsigned id = currentData().toUInt();
	ccHObject* root = m_app->dbRootObject();
	return id && root ? ccHObjectCaster::ToPointCloud(root->find(id)) : nullptr;
}

bool TrajectoryCombo::closed() const
{
	return currentData().toUInt() != 0 && !cloud();
}

// ------------------------------------------------------------------ window

RunWindow::RunWindow(ccMainAppInterface* app, const QString& name, const QString& settingsTip)
    : ccOverlayDialog(app->getMainWindow())
    , m_app(app)
{
	setWindowTitle(name);
	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(6);
	m_settings = new SettingsDialog(name, this, [this]() { loadSettings(true); });
	auto* hd = head(name, [this]() { openSettings(); }, settingsTip);
	hd->setToolTip(buildInfo());
	v->addWidget(hd);
	m_cloudInfo = new Hint(QString());
	v->addWidget(m_cloudInfo);
	m_body = new QVBoxLayout;
	m_body->setSpacing(6);
	v->addLayout(m_body);
	m_info = new InfoBox;
	v->addWidget(m_info);
	v->addWidget(line());
	auto* end = new QHBoxLayout;
	m_run = primary(QString::fromUtf8("Spustiť"));
	m_run->setAutoDefault(false);
	m_run->setMinimumHeight(27); // the disabled state has another padding
	auto* close = new QPushButton(QString::fromUtf8("Zavrieť"));
	close->setAutoDefault(false);
	end->addWidget(m_run, 1);
	end->addWidget(close);
	v->addLayout(end);
	m_content->setMinimumWidth(kWidth);
	m_scroll = wrap(this, m_content);

	QObject::connect(m_run, &QPushButton::clicked, this, [this]() { run(); });
	QObject::connect(close, &QPushButton::clicked, this, [this]() { stop(true); });
	QObject::connect(this, &ccOverlayDialog::processFinished, this, [this](bool) { m_app->unregisterOverlayDialog(this); });
	addOverriddenShortcut(Qt::Key_Escape); // Esc in the main window does not close the window
}

bool RunWindow::openFor(const std::vector<ccPointCloud*>& clouds)
{
	ccGLWindowInterface* view = m_app->getActiveGLWindow();
	if (!view || clouds.empty())
		return false;
	setClouds(clouds);
	if (started())
		return true;
	linkWith(view);
	m_app->registerOverlayDialog(this, Qt::TopRightCorner);
	start();
	m_app->updateOverlayDialogsPlacement();
	return true;
}

void RunWindow::refresh()
{
	refreshLists();
	updateInfo();
}

void RunWindow::stop(bool accepted)
{
	saveSettings();
	ccOverlayDialog::stop(accepted);
}

ccPointCloud* RunWindow::find(unsigned id) const
{
	ccHObject* root = m_app->dbRootObject();
	return id && root ? ccHObjectCaster::ToPointCloud(root->find(id)) : nullptr;
}

std::vector<ccPointCloud*> RunWindow::clouds() const
{
	std::vector<ccPointCloud*> out;
	for (unsigned id : m_ids)
		if (ccPointCloud* pc = find(id))
			out.push_back(pc);
	return out;
}

void RunWindow::setClouds(const std::vector<ccPointCloud*>& clouds)
{
	std::vector<unsigned> ids;
	size_t total = 0;
	for (ccPointCloud* c : clouds)
		ids.push_back(c->getUniqueID()), total += c->size();
	const bool other = ids != m_ids;
	m_ids = std::move(ids);
	m_cloudInfo->setText(QString::fromUtf8("Mračno: %1%2, %3")
	                         .arg(clouds.front()->getName())
	                         .arg(clouds.size() > 1 ? QString::fromUtf8(" + %1 ďalšie").arg(clouds.size() - 1) : QString())
	                         .arg(millions(total)));
	m_result.clear();
	cloudsSet(clouds, other);
	refresh();
}

void RunWindow::run()
{
	const std::vector<ccPointCloud*> pcs = clouds();
	if (pcs.size() != m_ids.size() || inputClosed())
	{
		// something was closed meanwhile: shows what is left and waits for another click
		if (!pcs.empty() && pcs.size() != m_ids.size())
			setClouds(pcs);
		else
			refresh();
		return;
	}
	saveSettings();
	m_run->setEnabled(false);
	m_result = runNow(pcs);
	updateInfo();
}

void RunWindow::openSettings()
{
	saveSettings();
	const auto back = snapshot(m_settings, true);
	if (m_settings->run())
	{
		saveSettings();
		m_result.clear();
	}
	else
	{
		loadSettings(false);
		back(); // choices that are not stored (fields, clouds)
	}
	updateInfo();
}

void RunWindow::changed()
{
	m_result.clear();
	updateInfo();
}

void RunWindow::setState(bool ok, const QString& html)
{
	m_run->setEnabled(ok);
	m_info->setHtml(html);
	fitPanel();
	// widgets shown for the first time get their final size only once they are on the screen
	QTimer::singleShot(0, this, [this]() { fitPanel(); });
}

void RunWindow::fitPanel()
{
	fit(this, m_scroll, m_content, m_associatedWin ? m_associatedWin->qtHeight() : 0);
}
} // namespace win
} // namespace slamkit
