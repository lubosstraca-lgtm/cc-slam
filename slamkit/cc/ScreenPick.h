#pragma once
// slamkit: fast clicking in the 3D view of large clouds.
//
// CloudCompare's point picking tests every point of the cloud (seconds on a 10 GB cloud) and
// ignores clipping planes. Here the 3D point is read from the depth buffer of the frame on the
// screen (instantaneous, and only what is visible - also through the height clip), ring by ring
// around the click when a single pixel is empty (thinned-out frames).

#include <ccGLWindowInterface.h>

#include <QObject>

#include <functional>

class ccGLWindowInterface;
class QTimer;

namespace slamkit
{
//! the visible 3D point under window pixel (x, y) (Qt logical pixels, as in the signals of
//! ccGLWindowSignalEmitter), in the local (display) coordinates. Pixels are tried ring by ring up
//! to radiusPx; `accept` may reject a candidate (e.g. too far from the cloud).
bool depthPick(ccGLWindowInterface* win, int x, int y, CCVector3d& P, const std::function<bool(const CCVector3d&)>& accept = {},
               int radiusPx = 4);

//! the visible 3D point at exactly one pixel of the depth buffer (device pixels, y down)
bool depthAt(ccGLWindowInterface* win, int glX, int glY, CCVector3d& P);

//! the "paused" banner of a tracing tool in the 3D view (Space: clicks trace nothing until Space again)
void pauseMessage(ccGLWindowInterface* win, bool paused);

//! a single left click in the 3D view (press and release without moving, not part of a double
//! click - CloudCompare moves the pivot on a double click). Needs the interaction flags
//! INTERACT_SIG_LB_CLICKED | INTERACT_SIG_MOUSE_MOVED | INTERACT_SIG_BUTTON_RELEASED.
class ClickDetector : public QObject
{
public:
	explicit ClickDetector(QObject* parent = nullptr);
	//! listens to `win` (null = stop listening)
	void attach(ccGLWindowInterface* win);
	//! called with the click position (Qt logical pixels) ~250 ms after the release
	std::function<void(int x, int y)> onClick;
	//! the interaction flags the window needs (added to MODE_TRANSFORM_CAMERA)
	static ccGLWindowInterface::INTERACTION_FLAGS interactionFlags();

private:
	void pressed(int x, int y);
	void moved(int x, int y);
	void released();
	ccGLWindowInterface* m_win = nullptr;
	QTimer* m_timer = nullptr;
	bool m_pressed = false, m_moved = false, m_skip = false;
	int m_x = 0, m_y = 0;
	qint64 m_t = 0;
};
} // namespace slamkit
