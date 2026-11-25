#pragma once

// CloudCompare
#include <ccHObject.h>

// Qt
#include <QDialog>
#include <QPointer>

// std
#include <cstdint>
#include <vector>

class ccPointCloud;
class ccGLWindowInterface;
class ccMainAppInterface;
class QCheckBox;
class QComboBox;
class QLabel;
class QCloseEvent;
class QOpenGLContext;
class QOpenGLFunctions_2_1;
class QSlider;
class QSpinBox;

//! Renders a cloud "X-ray" style: every point adds light, nothing hides anything (no depth test,
//! additive blending), so walls seen edge-on build up into bright lines. Optionally weighted by the
//! normals so that surfaces seen from the side (walls in a plan view) stand out.
class XRayEntity : public ccHObject
{
public:
	struct Settings
	{
		float intensity = 0.03f;
		int mode = 0;          //!< 0 = density, 1 = surfaces seen from the side (normals)
		float sharpness = 2.0f;
		bool useColors = false;
		int pointSize = 1;
		bool blackBackground = true;
	};

	XRayEntity(ccPointCloud* cloud, size_t maxPoints);
	~XRayEntity() override;

	Settings settings;
	ccPointCloud* cloud() const { return m_cloud; }
	size_t pointCount() const { return m_count; }
	bool hasNormals() const { return m_hasNormals; }

protected:
	void drawMeOnly(CC_DRAW_CONTEXT& context) override;
	ccBBox getOwnBB(bool withGLFeatures = false) override;

private:
	bool upload(QOpenGLFunctions_2_1* gl);
	bool buildProgram(QOpenGLFunctions_2_1* gl);
	void releaseGL();

	ccPointCloud* m_cloud;
	size_t m_maxPoints;
	size_t m_count = 0;
	bool m_hasNormals = false;
	bool m_failed = false;
	unsigned m_vbo = 0;
	unsigned m_prog = 0;
	QPointer<QOpenGLContext> m_ctx;
};

//! floating panel controlling the X-ray view of the selected clouds
class XRayPanel : public QDialog
{
public:
	XRayPanel(ccMainAppInterface* app, QWidget* parent);
	~XRayPanel() override;

	//! starts the view for these clouds in the active 3D window (replaces a running one)
	bool startFor(const std::vector<ccPointCloud*>& clouds);
	void stopView();

protected:
	void closeEvent(QCloseEvent* e) override;

private:
	void applySettings();
	void rebuild();

	ccMainAppInterface* m_app;
	ccGLWindowInterface* m_win = nullptr;
	std::vector<ccPointCloud*> m_clouds;
	std::vector<XRayEntity*> m_entities;
	std::vector<bool> m_wasVisible;

	QSlider* m_intensity = nullptr;
	QComboBox* m_mode = nullptr;
	QSlider* m_sharp = nullptr;
	QCheckBox* m_colors = nullptr;
	QSpinBox* m_pointSize = nullptr;
	QCheckBox* m_black = nullptr;
	QSpinBox* m_budget = nullptr;
	QLabel* m_info = nullptr;
};
