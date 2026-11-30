#include "KeyGuard.h"

#include <QAction>
#include <QWidget>

namespace slamkit
{
void DeleteGuard::engage(QWidget* mainWindow, bool backspaceToo)
{
	if (!m_blocked.empty() || !mainWindow)
		return;
	QList<QKeySequence> keys{QKeySequence(Qt::Key_Delete)};
	if (backspaceToo)
		keys.push_back(QKeySequence(Qt::Key_Backspace));
	for (QAction* a : mainWindow->findChildren<QAction*>())
	{
		const QList<QKeySequence> own = a->shortcuts();
		QList<QKeySequence> rest = own;
		for (const QKeySequence& k : keys)
			rest.removeAll(k);
		if (rest.size() == own.size())
			continue;
		m_blocked.push_back({a, own});
		a->setShortcuts(rest);
	}
}

void DeleteGuard::release()
{
	for (auto& b : m_blocked)
		if (b.first)
			b.first->setShortcuts(b.second);
	m_blocked.clear();
}
} // namespace slamkit
