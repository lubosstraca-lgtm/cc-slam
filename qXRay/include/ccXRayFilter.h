#pragma once

// CloudCompare
#include <ccGlFilter.h>

// Qt
#include <QOpenGLContext>
#include <QOpenGLFunctions_2_1>
#include <QPointer>
#include <QString>
#include <QStringList>

// std
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <vector>

class ccFrameBufferObject;
class ccGLWindowInterface;
class ccHObject;

//! X-ray as a CloudCompare GL filter (Display > Shaders), built like Eye-Dome Lighting:
//!  1. every point of the visible clouds adds its weight into a floating-point image (no depth
//!     test: nothing hides anything, nothing saturates). A GL filter only receives the finished
//!     image, so the filter draws the clouds of its window itself (VBOs uploaded once).
//!  2. automatic exposure from the brightest part of the screen
//!  3. log density image, downsampled to 1/2 and 1/4
//!  4. EDL-style shading at the three scales (a pixel darkens where its neighbours are denser)
//!  5. mix of the three shadings with weights A0, A1, A2 (as edl_mix), colour, background
//!  6. polylines of the window drawn on top (edges, outlines of the vectorization tools)
class ccXRayFilter : public ccGlFilter
{
public:
	struct Settings
	{
		int weight = 0;             //!< 0 = all points alike, 1 = surfaces seen edge-on (normals)
		float sharpness = 2.0f;
		int color = 0;              //!< 0 white, 1 cloud RGB, 2 height, 3 displayed scalar field (CC colours), 4 scalar field in grey
		QString sfName;             //!< scalar field for color 4 (e.g. Intensity)
		int colorEpoch = 0;         //!< bumped to force a re-upload of the colours
		int background = 0;         //!< 0 = black, 1 = white, 2 = over the CloudCompare scene
		float exposureEV = 0.0f;
		bool autoExposure = true;
		float compression = 100.0f; //!< strength of the logarithmic mapping
		float strength = 2.0f;      //!< EDL-style shading strength (0 = off)
		float radius = 1.5f;        //!< (pixels at full scale)
		float A0 = 1.0f, A1 = 0.5f, A2 = 0.25f;
		int pointSize = 1;
		int budgetM = 20;           //!< millions of points sent to the GPU (uniformly thinned)
		bool polylines = true;      //!< draw the polylines of the window on top
		float lockRef = 0.0f;       //!< > 0: fixed exposure reference (tiled export: one brightness for all tiles)
		float lastRef = 0.0f;       //!< exposure reference of the last frame
		// colour by height: the range (real heights, as CloudCompare shows them) and the scale
		bool zAuto = true;          //!< the range from the clouds (1st - 99th percentile)
		double zLo = 0, zHi = 0;    //!< set by hand
		int zRamp = 0;              //!< 0 rainbow, 1 grey, 2 terrain
		double zDataLo = 0, zDataHi = 0, zDataMin = 0, zDataMax = 0; //!< of the shown clouds (last frame): percentiles, extent
	};
	//! shared by every window using the filter (changed from the settings panel)
	static Settings& settings();
	static void requestRedraw();

	ccXRayFilter();
	~ccXRayFilter() override;

	ccGlFilter* clone() const override;
#ifdef XRAY_CC_FILTER_SILENT
	bool init(unsigned width, unsigned height, const QString& shadersPath, QString& error, bool silent, std::function<void()>& makeCurrentCallaback) override;
#else
	bool init(unsigned width, unsigned height, const QString& shadersPath, QString& error) override;
#endif
	void shade(unsigned texDepth, unsigned texColor, ViewportParameters& parameters) override;
	unsigned getTexture() override;

private:
	struct CloudVbo
	{
		unsigned vbo = 0;
		size_t count = 0;
		unsigned size = 0;  //!< cloud size at upload (re-upload when it changes)
		int budget = 0;
		bool normals = false, colors = false;
		QString colorKey; //!< what the colours were made from (re-upload when it changes)
		bool seen = false;
	};
	bool initImpl(unsigned width, unsigned height, QString& error, bool silent);
	bool ensurePrograms();
	bool ensureTargets();
	void releaseTargets();
	ccGLWindowInterface* findWindow();

public:
	//! scalar fields of the clouds displayed in any 3D view (for the settings panel)
	static QStringList scalarFieldNames();

private:
	void quad();
	void passThrough(unsigned texColor);

	QOpenGLFunctions_2_1 m_gl;
	bool m_glOk = false;
	QPointer<QOpenGLContext> m_ctx; //!< the context the GL objects were made in
	unsigned m_w = 0, m_h = 0;
	std::unique_ptr<ccFrameBufferObject> m_acc, m_red, m_out;
	std::unique_ptr<ccFrameBufferObject> m_level[3], m_shade[3];
	unsigned m_rw = 0, m_rh = 0;
	unsigned m_progAcc = 0, m_progRed = 0, m_progLevel = 0, m_progDown = 0, m_progShade = 0, m_progMix = 0, m_progCopy = 0;
	std::map<unsigned, CloudVbo> m_vbos; //!< per cloud unique ID
	float m_ref = 1.0f;
	std::vector<float> m_readback;
	ccGLWindowInterface* m_win = nullptr;
	QString m_zKey;                //!< the clouds the height percentiles were taken from
	double m_zP1 = 0, m_zP99 = 0; //!< (local heights)
	bool m_initOnce = false; //!< the settings panel opens at the first init (when the shader is switched on)
};
