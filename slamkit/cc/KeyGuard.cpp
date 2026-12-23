#include "KeyGuard.h"
#include <QAbstractSpinBox>
#include <QPlainTextEdit>
#include <QTextEdit>
#include <QLineEdit>
#include <QKeyEvent>
#include <QApplication>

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

void KeyCatcher::engage(const QSet<int>& keys, std::function<void(int)> onKey)
{
	release();
	m_keys = keys;
	m_onKey = std::move(onKey);
	if (qApp)
	{
		qApp->installEventFilter(this);
		m_on = true;
	}
}

void KeyCatcher::release()
{
	if (m_on && qApp)
		qApp->removeEventFilter(this);
	m_on = false;
}

bool KeyCatcher::eventFilter(QObject* obj, QEvent* e)
{
	const QEvent::Type t = e->type();
	if ((t != QEvent::KeyPress && t != QEvent::ShortcutOverride) || !m_on)
		return QObject::eventFilter(obj, e);
	auto* k = static_cast<QKeyEvent*>(e);
	if (!m_keys.contains(k->key()) || (k->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier)))
		return QObject::eventFilter(obj, e);
	if (QApplication::activeModalWidget() || QApplication::activePopupWidget())
	{
		m_popupKey = quint64(k->timestamp());
		return QObject::eventFilter(obj, e);
	}
	// Enter in an open list (combo box) closes it and then travels on to its parents: still the same key press
	if (m_popupKey && quint64(k->timestamp()) == m_popupKey)
		return QObject::eventFilter(obj, e);
	if (m_when && !m_when())
		return QObject::eventFilter(obj, e);
	QWidget* f = QApplication::focusWidget();
	if (f && (qobject_cast<QLineEdit*>(f) || qobject_cast<QTextEdit*>(f) || qobject_cast<QPlainTextEdit*>(f)))
		return QObject::eventFilter(obj, e);
	// a number box holds the focus itself (not its line edit): what is typed belongs to it, Enter and Esc to the tool
	if (qobject_cast<QAbstractSpinBox*>(f) && k->key() != Qt::Key_Return && k->key() != Qt::Key_Enter && k->key() != Qt::Key_Escape)
		return QObject::eventFilter(obj, e);
	if (!obj->isWidgetType() && !obj->isWindowType())
		return QObject::eventFilter(obj, e);
	if (t == QEvent::ShortcutOverride)
	{
		e->accept(); // no application shortcut takes the key
		return true;
	}
	if (m_onKey)
		m_onKey(k->key());
	return true;
}
} // namespace slamkit
