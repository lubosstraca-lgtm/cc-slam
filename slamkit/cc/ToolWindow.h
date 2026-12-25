#pragma once
// slamkit: one look for the windows of all SLAM tools (separate windows in the top right corner of
// the 3D view). A tool window reads from top to bottom:
//   1. head: name of the tool + "Nastavenia…" + the red "Ukončiť" (the same place in every window)
//   2. way of working (toggle buttons) and every choice likely to change from one object to the next
//   3. info box: what to do now (InfoBox)
//   4. actions; the main one is green (primary)
//   5. closed sections: results, measurements…
// Only what is set once per job belongs to the SettingsDialog; its "Predvolené hodnoty" leave the panel alone. Colours follow the light / dark style of
// CloudCompare. No class here needs moc: the file is compiled into every plugin DLL.

#include <QDialog>
#include <QLabel>
#include <QString>

#include <functional>

class QDialogButtonBox;
class QFormLayout;
class QPushButton;
class QScrollArea;
class QTabWidget;
class QToolButton;

namespace slamkit
{
namespace win
{
//! width of the content of every tool window (so that a window does not jump when the tool changes)
constexpr int kWidth = 376;

//! CloudCompare runs with a dark style
bool dark(const QWidget* w = nullptr);
//! the red and the grey used in the texts of the tools, readable in the current style
QString themed(QString html, const QWidget* w = nullptr);

//! small grey explanation (follows a change of the style)
class Hint : public QLabel
{
public:
	explicit Hint(const QString& text, QWidget* parent = nullptr);

protected:
	void changeEvent(QEvent* e) override;

private:
	void restyle();
};

//! the framed text "what to do now" (rich text, wrapped)
class InfoBox : public QLabel
{
public:
	explicit InfoBox(QWidget* parent = nullptr);
	void setHtml(const QString& html);

protected:
	void changeEvent(QEvent* e) override;

private:
	QString m_html;
};

//! checkable button of a row "way of working" (blue when on; never takes the keyboard focus)
QToolButton* toggle(const QString& text, const QString& tip = QString());
//! the main action of a window (green when it can be used)
QPushButton* primary(const QString& text, const QString& tip = QString());
//! thin line above the row of the actions
QWidget* line();
//! ends the tool (red: it must be found at once)
QPushButton* endButton(const std::function<void()>& end, const QString& tip = QString());
//! head of a window: bold name, the button "Nastavenia…" (nullptr = no settings) and "Ukončiť"
QWidget* head(const QString& name, const std::function<void()>& openSettings, const QString& tip, const std::function<void()>& end, const QString& endTip = QString());

//! a section that opens / closes by its title; the state is kept in QSettings under `key`
class Section : public QWidget
{
public:
	Section(const QString& title, QWidget* body, const QString& key, bool openDefault, std::function<void()> resized = {});
	void setTitle(const QString& title);
	bool isOpen() const;

private:
	QToolButton* m_head = nullptr;
	QWidget* m_body = nullptr;
};

//! "Nastavenia – name": pages with forms, buttons Použiť / Zrušiť / Predvolené hodnoty
class SettingsDialog : public QDialog
{
public:
	SettingsDialog(const QString& name, QWidget* panel, const std::function<void()>& defaults);
	QFormLayout* page(const QString& title);
	void addPage(QWidget* w, const QString& title);
	//! pages by the order of their creation: a window with more tools shows those of the current one
	void showPage(int index, bool on);
	void selectPage(int index);
	//! modal, shown beside the panel (not over it); true = Použiť
	bool run();

private:
	QWidget* m_panel;
	QTabWidget* m_tabs;
};

//! remembers the values of all input widgets inside `root`; the returned function puts them back.
//! `all` = false: without the widgets marked by the property "slamkit_skip"
std::function<void()> snapshot(QWidget* root, bool all);

//! Slovak texts of the standard buttons (CloudCompare has no Slovak translation of Qt)
void slovakButtons(QDialogButtonBox* box, const QString& ok = QString());

//! scroll area without a frame and padding in every style of CloudCompare
QScrollArea* plainScroll(QWidget* content);
//! puts the content into a scroll area filling the window
QScrollArea* wrap(QWidget* window, QWidget* content);
//! the window as high as its content, at most as high as the 3D view (then it scrolls)
void fit(QWidget* window, QScrollArea* scroll, QWidget* content, int viewHeight);
} // namespace win
} // namespace slamkit
