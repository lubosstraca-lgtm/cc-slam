#include "XRayView.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccMainAppInterface.h>
#include <ccNormalVectors.h>
#include <ccPointCloud.h>

// Qt
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QOpenGLContext>
#include <QOpenGLFunctions_2_1>
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
#include <QOpenGLVersionFunctionsFactory>
#endif
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QSpinBox>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>

namespace
{
const char* kGroup = "qSlamNormals/XRay";

// GLSL 1.20 (OpenGL 2.1, the profile CloudCompare draws with). The fixed-function matrices set by
// CloudCompare are used (gl_ModelViewMatrix, gl_ProjectionMatrix, gl_NormalMatrix).
const char* kVertex = R"(#version 120
attribute vec3 a_pos;
attribute vec3 a_nrm;
attribute vec4 a_col;
uniform float u_intensity;
uniform int u_mode;
uniform float u_sharp;
uniform int u_useColor;
varying vec4 v_col;
void main()
{
	vec4 eye = gl_ModelViewMatrix * vec4(a_pos, 1.0);
	gl_Position = gl_ProjectionMatrix * eye;
	float w = 1.0;
	if (u_mode == 1)
	{
		vec3 n = normalize(gl_NormalMatrix * a_nrm);
		// orthographic projection: the view direction is the same everywhere
		vec3 viewDir = (gl_ProjectionMatrix[3][3] > 0.5) ? vec3(0.0, 0.0, 1.0) : normalize(-eye.xyz);
		w = pow(max(1.0 - abs(dot(n, viewDir)), 0.0), u_sharp);
	}
	vec3 base = (u_useColor == 1) ? a_col.rgb : vec3(1.0);
	v_col = vec4(base * (u_intensity * w), 1.0);
}
)";

const char* kFragment = R"(#version 120
varying vec4 v_col;
void main()
{
	gl_FragColor = v_col;
}
)";

#pragma pack(push, 1)
struct GpuPoint
{
	float x, y, z;
	int8_t nx, ny, nz, pad;
	uint8_t r, g, b, a;
};
#pragma pack(pop)
static_assert(sizeof(GpuPoint) == 20, "packed vertex");

} // namespace

// =====================================================================================
// entity

XRayEntity::XRayEntity(ccPointCloud* cloud, size_t maxPoints)
    : ccHObject("X-ray")
    , m_cloud(cloud)
    , m_maxPoints(std::max<size_t>(1000, maxPoints))
{
	setVisible(true);
	setEnabled(true);
}

XRayEntity::~XRayEntity()
{
	releaseGL();
}

void XRayEntity::releaseGL()
{
	// GL objects can only be deleted in their own context; if it is not current any more they go
	// with the context itself
	if (m_ctx && QOpenGLContext::currentContext() == m_ctx)
	{
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
		auto* gl = QOpenGLVersionFunctionsFactory::get<QOpenGLFunctions_2_1>(m_ctx);
#else
		auto* gl = m_ctx->versionFunctions<QOpenGLFunctions_2_1>();
#endif
		if (gl)
		{
			if (m_vbo)
				gl->glDeleteBuffers(1, &m_vbo);
			if (m_prog)
				gl->glDeleteProgram(m_prog);
		}
	}
	m_vbo = m_prog = 0;
}

ccBBox XRayEntity::getOwnBB(bool)
{
	return m_cloud ? m_cloud->getOwnBB() : ccBBox();
}

bool XRayEntity::buildProgram(QOpenGLFunctions_2_1* gl)
{
	auto compile = [&](GLenum type, const char* src) -> GLuint {
		GLuint s = gl->glCreateShader(type);
		gl->glShaderSource(s, 1, &src, nullptr);
		gl->glCompileShader(s);
		GLint ok = 0;
		gl->glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
		if (!ok)
		{
			char log[1024] = {0};
			gl->glGetShaderInfoLog(s, sizeof(log) - 1, nullptr, log);
			ccLog::Warning(QString("[X-ray] shader: %1").arg(log));
			gl->glDeleteShader(s);
			return 0;
		}
		return s;
	};
	const GLuint vs = compile(GL_VERTEX_SHADER, kVertex);
	const GLuint fs = compile(GL_FRAGMENT_SHADER, kFragment);
	if (!vs || !fs)
		return false;
	m_prog = gl->glCreateProgram();
	gl->glAttachShader(m_prog, vs);
	gl->glAttachShader(m_prog, fs);
	gl->glBindAttribLocation(m_prog, 0, "a_pos");
	gl->glBindAttribLocation(m_prog, 1, "a_nrm");
	gl->glBindAttribLocation(m_prog, 2, "a_col");
	gl->glLinkProgram(m_prog);
	gl->glDeleteShader(vs);
	gl->glDeleteShader(fs);
	GLint ok = 0;
	gl->glGetProgramiv(m_prog, GL_LINK_STATUS, &ok);
	if (!ok)
	{
		char log[1024] = {0};
		gl->glGetProgramInfoLog(m_prog, sizeof(log) - 1, nullptr, log);
		ccLog::Warning(QString("[X-ray] program: %1").arg(log));
		gl->glDeleteProgram(m_prog);
		m_prog = 0;
		return false;
	}
	return true;
}

bool XRayEntity::upload(QOpenGLFunctions_2_1* gl)
{
	if (!m_cloud || m_cloud->size() == 0)
		return false;
	const size_t n = m_cloud->size();
	const size_t stride = (n + m_maxPoints - 1) / m_maxPoints;
	const size_t m = (n + stride - 1) / stride;
	m_hasNormals = m_cloud->hasNormals();
	const bool colors = m_cloud->hasColors();
	std::vector<GpuPoint> buf;
	try
	{
		buf.resize(m);
	}
	catch (const std::bad_alloc&)
	{
		ccLog::Warning("[X-ray] not enough memory");
		return false;
	}
	for (size_t k = 0, i = 0; i < n && k < m; i += stride, ++k)
	{
		const CCVector3* P = m_cloud->getPoint(unsigned(i));
		GpuPoint& g = buf[k];
		g.x = P->x, g.y = P->y, g.z = P->z;
		if (m_hasNormals)
		{
			const CCVector3& N = m_cloud->getPointNormal(unsigned(i));
			g.nx = int8_t(std::lround(std::max(-1.0f, std::min(1.0f, N.x)) * 127.0f));
			g.ny = int8_t(std::lround(std::max(-1.0f, std::min(1.0f, N.y)) * 127.0f));
			g.nz = int8_t(std::lround(std::max(-1.0f, std::min(1.0f, N.z)) * 127.0f));
		}
		else
			g.nx = g.ny = 0, g.nz = 127;
		g.pad = 0;
		if (colors)
		{
			const ccColor::Rgba& c = m_cloud->getPointColor(unsigned(i));
			g.r = c.r, g.g = c.g, g.b = c.b, g.a = 255;
		}
		else
			g.r = g.g = g.b = g.a = 255;
	}
	gl->glGenBuffers(1, &m_vbo);
	gl->glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
	gl->glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(m * sizeof(GpuPoint)), buf.data(), GL_STATIC_DRAW);
	const GLenum err = gl->glGetError();
	gl->glBindBuffer(GL_ARRAY_BUFFER, 0);
	if (err != GL_NO_ERROR)
	{
		ccLog::Warning(QString("[X-ray] GPU upload failed (GL error %1) – fewer points?").arg(err));
		gl->glDeleteBuffers(1, &m_vbo);
		m_vbo = 0;
		return false;
	}
	m_count = m;
	return true;
}

void XRayEntity::drawMeOnly(CC_DRAW_CONTEXT& context)
{
	if (!MACRO_Draw3D(context) || MACRO_EntityPicking(context) || MACRO_FastEntityPicking(context) || m_failed)
		return;
	auto* gl = context.glFunctions<QOpenGLFunctions_2_1>();
	if (!gl)
		return;
	if (m_ctx && m_ctx != context.qGLContext)
		m_vbo = m_prog = 0; // another context (window re-created): its objects are gone with it
	m_ctx = context.qGLContext;
	if (!m_prog && !buildProgram(gl))
	{
		m_failed = true;
		return;
	}
	if (!m_vbo && !upload(gl))
	{
		m_failed = true;
		return;
	}

	gl->glPushAttrib(GL_ALL_ATTRIB_BITS);
	gl->glDisable(GL_LIGHTING);
	gl->glDisable(GL_DEPTH_TEST);
	gl->glDepthMask(GL_FALSE);

	if (settings.blackBackground)
	{
		// black screen under the X-ray (drawn after the rest of the scene)
		gl->glMatrixMode(GL_PROJECTION);
		gl->glPushMatrix();
		gl->glLoadIdentity();
		gl->glMatrixMode(GL_MODELVIEW);
		gl->glPushMatrix();
		gl->glLoadIdentity();
		gl->glDisable(GL_BLEND);
		gl->glColor4f(0.f, 0.f, 0.f, 1.f);
		gl->glBegin(GL_QUADS);
		gl->glVertex2f(-1.f, -1.f);
		gl->glVertex2f(1.f, -1.f);
		gl->glVertex2f(1.f, 1.f);
		gl->glVertex2f(-1.f, 1.f);
		gl->glEnd();
		gl->glPopMatrix();
		gl->glMatrixMode(GL_PROJECTION);
		gl->glPopMatrix();
		gl->glMatrixMode(GL_MODELVIEW);
	}

	gl->glEnable(GL_BLEND);
	gl->glBlendFunc(GL_ONE, GL_ONE); // every point adds light
	gl->glPointSize(GLfloat(std::max(1, settings.pointSize)));

	gl->glUseProgram(m_prog);
	gl->glUniform1f(gl->glGetUniformLocation(m_prog, "u_intensity"), settings.intensity);
	gl->glUniform1i(gl->glGetUniformLocation(m_prog, "u_mode"), (settings.mode == 1 && m_hasNormals) ? 1 : 0);
	gl->glUniform1f(gl->glGetUniformLocation(m_prog, "u_sharp"), settings.sharpness);
	gl->glUniform1i(gl->glGetUniformLocation(m_prog, "u_useColor"), settings.useColors ? 1 : 0);

	gl->glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
	gl->glEnableVertexAttribArray(0);
	gl->glEnableVertexAttribArray(1);
	gl->glEnableVertexAttribArray(2);
	gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuPoint), reinterpret_cast<const void*>(offsetof(GpuPoint, x)));
	gl->glVertexAttribPointer(1, 3, GL_BYTE, GL_TRUE, sizeof(GpuPoint), reinterpret_cast<const void*>(offsetof(GpuPoint, nx)));
	gl->glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(GpuPoint), reinterpret_cast<const void*>(offsetof(GpuPoint, r)));
	gl->glDrawArrays(GL_POINTS, 0, GLsizei(m_count));
	gl->glDisableVertexAttribArray(0);
	gl->glDisableVertexAttribArray(1);
	gl->glDisableVertexAttribArray(2);
	gl->glBindBuffer(GL_ARRAY_BUFFER, 0);
	gl->glUseProgram(0);

	gl->glPopAttrib();
}

// =====================================================================================
// panel

XRayPanel::XRayPanel(ccMainAppInterface* app, QWidget* parent)
    : QDialog(parent, Qt::Tool)
    , m_app(app)
{
	setWindowTitle("X-ray pohľad");
	auto* v = new QVBoxLayout(this);
	m_info = new QLabel;
	m_info->setWordWrap(true);
	v->addWidget(m_info);

	auto* form = new QFormLayout;
	m_intensity = new QSlider(Qt::Horizontal);
	m_intensity->setRange(0, 150);
	m_intensity->setToolTip("Koľko svetla pridá každý bod (logaritmicky)");
	form->addRow("Intenzita:", m_intensity);
	m_mode = new QComboBox;
	m_mode->addItem("Hustota bodov");
	m_mode->addItem("Zvýrazniť plochy videné zboku (normály)");
	m_mode->setToolTip("Plochy videné zboku: bod svieti tým viac, čím viac je jeho plocha rovnobežná so smerom pohľadu –\n"
	                   "v pôdoryse vyniknú steny, podlahy a stropy takmer zmiznú.");
	form->addRow("Režim:", m_mode);
	m_sharp = new QSlider(Qt::Horizontal);
	m_sharp->setRange(1, 8);
	m_sharp->setToolTip("Ako prísne sa vyberajú plochy videné zboku");
	form->addRow("Ostrosť:", m_sharp);
	m_colors = new QCheckBox("Farby mračna (RGB)");
	form->addRow(m_colors);
	m_pointSize = new QSpinBox;
	m_pointSize->setRange(1, 6);
	form->addRow("Veľkosť bodu:", m_pointSize);
	m_black = new QCheckBox("Čierne pozadie");
	form->addRow(m_black);
	m_budget = new QSpinBox;
	m_budget->setRange(1, 200);
	m_budget->setSuffix(" mil. bodov");
	m_budget->setToolTip("Koľko bodov sa pošle do grafickej karty (rovnomerne zriedené). ~20 B na bod.");
	form->addRow("Max. bodov:", m_budget);
	v->addLayout(form);
	auto* row = new QHBoxLayout;
	auto* btnRebuild = new QPushButton("Použiť počet bodov");
	auto* btnOff = new QPushButton("Vypnúť");
	row->addWidget(btnRebuild);
	row->addStretch();
	row->addWidget(btnOff);
	v->addLayout(row);

	QSettings st;
	st.beginGroup(kGroup);
	m_intensity->setValue(st.value("intensity", 75).toInt());
	m_mode->setCurrentIndex(st.value("mode", 0).toInt());
	m_sharp->setValue(st.value("sharp", 2).toInt());
	m_colors->setChecked(st.value("colors", false).toBool());
	m_pointSize->setValue(st.value("pointSize", 1).toInt());
	m_black->setChecked(st.value("black", true).toBool());
	m_budget->setValue(st.value("budget", 15).toInt());
	st.endGroup();

	connect(m_intensity, &QSlider::valueChanged, this, [this](int) { applySettings(); });
	connect(m_mode, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { applySettings(); });
	connect(m_sharp, &QSlider::valueChanged, this, [this](int) { applySettings(); });
	connect(m_colors, &QCheckBox::toggled, this, [this](bool) { applySettings(); });
	connect(m_pointSize, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) { applySettings(); });
	connect(m_black, &QCheckBox::toggled, this, [this](bool) { applySettings(); });
	connect(btnRebuild, &QPushButton::clicked, this, [this]() { rebuild(); });
	connect(btnOff, &QPushButton::clicked, this, [this]() { close(); });
}

XRayPanel::~XRayPanel()
{
	stopView();
}

void XRayPanel::closeEvent(QCloseEvent* e)
{
	QSettings st;
	st.beginGroup(kGroup);
	st.setValue("intensity", m_intensity->value());
	st.setValue("mode", m_mode->currentIndex());
	st.setValue("sharp", m_sharp->value());
	st.setValue("colors", m_colors->isChecked());
	st.setValue("pointSize", m_pointSize->value());
	st.setValue("black", m_black->isChecked());
	st.setValue("budget", m_budget->value());
	st.endGroup();
	stopView();
	QDialog::closeEvent(e);
}

bool XRayPanel::startFor(const std::vector<ccPointCloud*>& clouds)
{
	stopView();
	m_win = m_app->getActiveGLWindow();
	if (!m_win || clouds.empty())
		return false;
	m_clouds = clouds;
	rebuild();
	return true;
}

void XRayPanel::rebuild()
{
	if (!m_win)
		return;
	// drop the current entities (keeps the clouds hidden)
	for (XRayEntity* e : m_entities)
	{
		m_win->removeFromOwnDB(e);
		delete e;
	}
	m_entities.clear();
	const bool first = m_wasVisible.empty();
	size_t total = 0;
	for (ccPointCloud* pc : m_clouds)
		total += pc->size();
	const size_t budget = size_t(m_budget->value()) * 1000000;
	bool anyNormals = false, anyColors = false;
	for (ccPointCloud* pc : m_clouds)
	{
		const size_t share = total ? std::max<size_t>(1000, size_t(double(budget) * double(pc->size()) / double(total))) : budget;
		auto* e = new XRayEntity(pc, share);
		m_win->addToOwnDB(e);
		m_entities.push_back(e);
		if (first)
			m_wasVisible.push_back(pc->isVisible());
		pc->setVisible(false); // only the X-ray is shown
		anyNormals |= pc->hasNormals();
		anyColors |= pc->hasColors();
	}
	m_mode->setEnabled(anyNormals);
	m_colors->setEnabled(anyColors);
	m_info->setText(QString("%1 mračno(á), %2 mil. bodov → do grafiky max. %3 mil.%4")
	                    .arg(m_clouds.size())
	                    .arg(double(total) / 1e6, 0, 'f', 1)
	                    .arg(m_budget->value())
	                    .arg(anyNormals ? QString() : QString("<br>Mračno nemá normály – režim plôch videných zboku nie je k dispozícii.")));
	applySettings();
}

void XRayPanel::applySettings()
{
	XRayEntity::Settings s;
	s.intensity = float(std::pow(10.0, m_intensity->value() / 50.0 - 3.0)); // 0.001 .. 1
	s.mode = m_mode->currentIndex();
	s.sharpness = float(m_sharp->value());
	s.useColors = m_colors->isChecked();
	s.pointSize = m_pointSize->value();
	s.blackBackground = m_black->isChecked();
	m_sharp->setEnabled(s.mode == 1 && m_mode->isEnabled());
	for (XRayEntity* e : m_entities)
		e->settings = s;
	if (m_win)
		m_win->redraw(false, false);
}

void XRayPanel::stopView()
{
	if (m_win)
		for (XRayEntity* e : m_entities)
			m_win->removeFromOwnDB(e);
	for (XRayEntity* e : m_entities)
		delete e;
	m_entities.clear();
	for (size_t i = 0; i < m_clouds.size() && i < m_wasVisible.size(); ++i)
		m_clouds[i]->setVisible(m_wasVisible[i]);
	m_clouds.clear();
	m_wasVisible.clear();
	if (m_win)
		m_win->redraw(false, false);
	m_win = nullptr;
}
