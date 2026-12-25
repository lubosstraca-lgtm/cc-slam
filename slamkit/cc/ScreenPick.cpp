#include "ScreenPick.h"

#include <ccGLWindowInterface.h>
#include <ccGLWindowSignalEmitter.h>

#include <QDateTime>
#include <QTimer>

#include <algorithm>
#include <cstdlib>

namespace slamkit
{
namespace
{
//! the depth-buffer read under the cursor is protected in ccGLWindowInterface: a pointer to it can
//! legally be formed through a derived class (never instantiated) and then called on any window
struct GLWinAccess : ccGLWindowInterface
{
	static auto click3DPos() { return &GLWinAccess::getClick3DPos; }
};
} // namespace

bool depthPick(ccGLWindowInterface* win, int x, int y, CCVector3d& P, const std::function<bool(const CCVector3d&)>& accept, int radiusPx)
{
	if (!win)
		return false;
	const double dpr = win->getDevicePixelRatio();
	for (int r = 0; r <= radiusPx; ++r)
		for (int oy = -r; oy <= r; ++oy)
			for (int ox = -r; ox <= r; ++ox)
			{
				if (std::max(std::abs(ox), std::abs(oy)) != r)
					continue; // ring by ring, nearest pixels first
				CCVector3d D;
				if (!(win->*GLWinAccess::click3DPos())(int((x + ox) * dpr), int((y + oy) * dpr), D, false))
					continue;
				if (accept && !accept(D))
					continue;
				P = D;
				return true;
			}
	return false;
}

bool depthAt(ccGLWindowInterface* win, int glX, int glY, CCVector3d& P)
{
	return win && (win->*GLWinAccess::click3DPos())(glX, glY, P, false);
}

void pauseMessage(ccGLWindowInterface* win, bool paused)
{
	if (!win)
		return;
	// own message type: replaces only itself (the hint of the tool stays)
	if (paused)
		win->displayNewMessage(QString::fromUtf8("PAUZA – kliky nič nesledujú. Medzerník = pokračovať"), ccGLWindowInterface::UPPER_CENTER_MESSAGE, false,
		                       24 * 3600, ccGLWindowInterface::MANUAL_TRANSFORMATION_MESSAGE);
	else
		win->displayNewMessage(QStringLiteral(" "), ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 0, ccGLWindowInterface::MANUAL_TRANSFORMATION_MESSAGE);
	win->redraw(true, false);
}

ClickDetector::ClickDetector(QObject* parent)
    : QObject(parent)
    , m_timer(new QTimer(this))
{
	m_timer->setSingleShot(true);
	m_timer->setInterval(250);
	connect(m_timer, &QTimer::timeout, this, [this]() {
		if (onClick)
			onClick(m_x, m_y);
	});
}

ccGLWindowInterface::INTERACTION_FLAGS ClickDetector::interactionFlags()
{
	return ccGLWindowInterface::INTERACT_SIG_LB_CLICKED | ccGLWindowInterface::INTERACT_SIG_MOUSE_MOVED |
	       ccGLWindowInterface::INTERACT_SIG_BUTTON_RELEASED;
}

void ClickDetector::attach(ccGLWindowInterface* win)
{
	if (m_win)
		m_win->signalEmitter()->disconnect(this);
	m_win = win;
	m_timer->stop();
	m_pressed = false;
	if (!win)
		return;
	ccGLWindowSignalEmitter* em = win->signalEmitter();
	connect(em, &ccGLWindowSignalEmitter::leftButtonClicked, this, &ClickDetector::pressed);
	connect(em, &ccGLWindowSignalEmitter::mouseMoved, this, [this](int x, int y, Qt::MouseButtons) { moved(x, y); });
	connect(em, &ccGLWindowSignalEmitter::buttonReleased, this, &ClickDetector::released);
}

void ClickDetector::pressed(int x, int y)
{
	// a second press soon after a click: a double click (CloudCompare moves the pivot there)
	m_skip = m_timer->isActive();
	m_timer->stop();
	m_pressed = true;
	m_moved = false;
	m_x = x, m_y = y;
	m_t = QDateTime::currentMSecsSinceEpoch();
}

void ClickDetector::moved(int x, int y)
{
	if (m_pressed && (std::abs(x - m_x) > 4 || std::abs(y - m_y) > 4))
		m_moved = true; // a rotation, not a click
}

void ClickDetector::released()
{
	const bool click = m_pressed && !m_moved && !m_skip && QDateTime::currentMSecsSinceEpoch() - m_t < 400;
	m_pressed = false;
	m_skip = false;
	if (click)
		m_timer->start();
}
} // namespace slamkit
