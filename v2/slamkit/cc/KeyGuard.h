#pragma once
// slamkit: while a tool runs, CloudCompare's "Delete" shortcut (deletes the selected entity of the
// DB tree) is taken away, so an accidental Delete never deletes a cloud. Restored by release() or
// the destructor.

#include <QKeySequence>
#include <QList>
#include <QObject>
#include <QPointer>
#include <QSet>

#include <functional>
#include <utility>
#include <vector>

class QAction;
class QWidget;

namespace slamkit
{
class DeleteGuard
{
public:
	DeleteGuard() = default;
	~DeleteGuard() { release(); }
	DeleteGuard(const DeleteGuard&) = delete;
	DeleteGuard& operator=(const DeleteGuard&) = delete;

	//! removes the Delete (and optionally Backspace) shortcut from every action of the main window
	void engage(QWidget* mainWindow, bool backspaceToo = false);
	//! gives the shortcuts back
	void release();
	bool engaged() const { return !m_blocked.empty(); }

private:
	std::vector<std::pair<QPointer<QAction>, QList<QKeySequence>>> m_blocked;
};

//! While a tool runs, its keys reach it wherever the keyboard focus is (the 3D view, the DB tree, a button
//! of the tool panel...): the arrows would otherwise move the selection of the DB tree or switch the
//! buttons of the panel. Not while a modal dialog is open or the focus is in a text field (typing a value).
class KeyCatcher : public QObject
{
public:
	explicit KeyCatcher(QObject* parent = nullptr) : QObject(parent) {}
	~KeyCatcher() override { release(); }
	void engage(const QSet<int>& keys, std::function<void(int)> onKey);
	void release();
	//! the keys are taken only while this returns true (e.g. not in another window of the same tool)
	void setCondition(std::function<bool()> when) { m_when = std::move(when); }

protected:
	bool eventFilter(QObject* obj, QEvent* e) override;

private:
	QSet<int> m_keys;
	std::function<void(int)> m_onKey;
	std::function<bool()> m_when;
	bool m_on = false;
	quint64 m_popupKey = 0; //!< time stamp of the last key press that went to an open popup
};
} // namespace slamkit
