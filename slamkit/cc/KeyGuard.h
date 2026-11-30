#pragma once
// slamkit: while a tool runs, CloudCompare's "Delete" shortcut (deletes the selected entity of the
// DB tree) is taken away, so an accidental Delete never deletes a cloud. Restored by release() or
// the destructor.

#include <QKeySequence>
#include <QList>
#include <QPointer>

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
} // namespace slamkit
