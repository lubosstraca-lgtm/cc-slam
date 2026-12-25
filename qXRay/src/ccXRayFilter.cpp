#include "SlamClip.h"
#include "ccXRayFilter.h"
#include "BuildInfo.h"
#include "XRayExport.h"

// CloudCompare
#include <ccFrameBufferObject.h>
#include <ccGLWindowInterface.h>
#include <ccHObject.h>
#include <ccLog.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccGenericMesh.h>
#include <ccScalarField.h>

// Qt
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QTextStream>
#include <QMessageBox>
#include <QFileInfo>
#include <QFileDialog>
#include <QFile>
#include <QDialogButtonBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QPointer>
#include <QPushButton>
#include <QSet>
#include <QSettings>
#include <QSlider>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

// std
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#ifndef GL_RGBA32F
#define GL_RGBA32F 0x8814
#endif
#ifndef GL_CURRENT_PROGRAM
#define GL_CURRENT_PROGRAM 0x8B8D
#endif
#ifndef GL_VERTEX_PROGRAM_POINT_SIZE
#define GL_VERTEX_PROGRAM_POINT_SIZE 0x8642
#endif

namespace
{
const char* kGroup = "qXRay";
constexpr int kBlock = 16;

// ------------------------------------------------------------------ shaders (GLSL 1.20)
const char* kAccVS = R"(#version 120
attribute vec3 a_pos;
attribute vec3 a_nrm;
attribute vec4 a_col;
uniform int u_weight;
uniform float u_sharp;
uniform int u_color;
uniform float u_zMin;
uniform float u_zInv;
varying vec4 v_val;
void main()
{
	vec4 eye = gl_ModelViewMatrix * vec4(a_pos, 1.0);
	gl_Position = gl_ProjectionMatrix * eye;
	gl_ClipVertex = eye; // user clip planes (a clipped cloud stays clipped in X-ray)
	float w = 1.0;
	if (u_weight == 1)
	{
		vec3 n = normalize(gl_NormalMatrix * a_nrm);
		vec3 viewDir = (gl_ProjectionMatrix[3][3] > 0.5) ? vec3(0.0, 0.0, 1.0) : normalize(-eye.xyz);
		w = pow(max(1.0 - abs(dot(n, viewDir)), 0.0), u_sharp);
	}
	vec3 c = vec3(0.0);
	if (u_color == 1)
		c = a_col.rgb;
	else if (u_color == 2)
		c = vec3(clamp((a_pos.z - u_zMin) * u_zInv, 0.0, 1.0), 0.0, 0.0);
	v_val = vec4(c * w, w);
}
)";
const char* kAccFS = R"(#version 120
varying vec4 v_val;
void main() { gl_FragColor = v_val; }
)";
const char* kQuadVS = R"(#version 120
varying vec2 v_uv;
void main()
{
	gl_Position = vec4(gl_Vertex.xy, 0.0, 1.0);
	v_uv = gl_MultiTexCoord0.xy;
}
)";
// max density per 16 x 16 block (read back for the exposure)
const char* kRedFS = R"(#version 120
uniform sampler2D u_acc;
uniform vec2 u_size;
void main()
{
	vec2 origin = floor(gl_FragCoord.xy) * 16.0;
	float m = 0.0;
	for (int j = 0; j < 16; ++j)
		for (int i = 0; i < 16; ++i)
		{
			vec2 p = origin + vec2(float(i), float(j)) + 0.5;
			if (p.x < u_size.x && p.y < u_size.y)
				m = max(m, texture2D(u_acc, p / u_size).a);
		}
	gl_FragColor = vec4(m);
}
)";
// log density, normalised (the "depth" of this EDL)
const char* kLevelFS = R"(#version 120
uniform sampler2D u_acc;
uniform float u_ref;
uniform float u_k;
varying vec2 v_uv;
void main()
{
	float a = texture2D(u_acc, v_uv).a;
	float l = log(1.0 + u_k * a / u_ref) / log(1.0 + u_k);
	gl_FragColor = vec4(l, a > 0.0 ? 1.0 : 0.0, 0.0, 1.0);
}
)";
// 2 x 2 average (half resolution)
const char* kDownFS = R"(#version 120
uniform sampler2D u_src;
uniform vec2 u_texel;
varying vec2 v_uv;
void main()
{
	vec4 s = texture2D(u_src, v_uv + vec2(-0.25, -0.25) * u_texel * 2.0) + texture2D(u_src, v_uv + vec2(0.25, -0.25) * u_texel * 2.0)
	       + texture2D(u_src, v_uv + vec2(-0.25, 0.25) * u_texel * 2.0) + texture2D(u_src, v_uv + vec2(0.25, 0.25) * u_texel * 2.0);
	gl_FragColor = 0.25 * s;
}
)";
// EDL-style obscurance of the density: a pixel darkens where its neighbours are denser
const char* kShadeFS = R"(#version 120
uniform sampler2D u_level;
uniform vec2 u_texel;
uniform float u_radius;
uniform float u_strength;
varying vec2 v_uv;
void main()
{
	float c = texture2D(u_level, v_uv).r;
	vec2 dirs[8] = vec2[8](vec2(1.0, 0.0), vec2(-1.0, 0.0), vec2(0.0, 1.0), vec2(0.0, -1.0),
	                       vec2(0.7071, 0.7071), vec2(-0.7071, 0.7071), vec2(0.7071, -0.7071), vec2(-0.7071, -0.7071));
	float s = 0.0;
	for (int i = 0; i < 8; ++i)
		s += max(0.0, texture2D(u_level, v_uv + dirs[i] * u_texel * u_radius).r - c - 0.02);
	gl_FragColor = vec4(exp(-u_strength * s), 0.0, 0.0, 1.0);
}
)";
// mix of the three scales (as edl_mix), colour and background
const char* kMixFS = R"(#version 120
uniform sampler2D u_acc;
uniform sampler2D u_level;
uniform sampler2D u_s1;
uniform sampler2D u_s2;
uniform sampler2D u_s4;
uniform sampler2D u_scene;
uniform float A0;
uniform float A1;
uniform float A2;
uniform int u_color;
uniform int u_bg;
uniform int u_ramp;
varying vec2 v_uv;
vec3 ramp(float t)
{
	t = clamp(t, 0.0, 1.0);
	if (u_ramp == 1)
		return vec3(0.12 + 0.88 * t);
	if (u_ramp == 2)
	{
		// terrain: blue - green - yellow - brown - white
		vec3 c0 = vec3(0.10, 0.30, 0.75), c1 = vec3(0.15, 0.65, 0.25), c2 = vec3(0.95, 0.90, 0.30), c3 = vec3(0.55, 0.35, 0.15), c4 = vec3(1.0);
		float u = t * 4.0;
		if (u < 1.0) return mix(c0, c1, u);
		if (u < 2.0) return mix(c1, c2, u - 1.0);
		if (u < 3.0) return mix(c2, c3, u - 2.0);
		return mix(c3, c4, u - 3.0);
	}
	return clamp(vec3(1.5 - abs(4.0 * t - 3.0), 1.5 - abs(4.0 * t - 2.0), 1.5 - abs(4.0 * t - 1.0)), 0.0, 1.0);
}
void main()
{
	vec4 t = texture2D(u_acc, v_uv);
	float l = clamp(texture2D(u_level, v_uv).r, 0.0, 1.0);
	float sh = (A0 * texture2D(u_s1, v_uv).r + A1 * texture2D(u_s2, v_uv).r + A2 * texture2D(u_s4, v_uv).r) / max(A0 + A1 + A2, 1e-6);
	float L = l * sh;
	float a = max(t.a, 1e-20);
	vec3 base = vec3(1.0);
	if (u_color == 1)
		base = t.rgb / a;
	else if (u_color == 2)
		base = ramp(t.r / a);
	vec3 bg = (u_bg == 1) ? vec3(1.0) : ((u_bg == 2) ? texture2D(u_scene, v_uv).rgb : vec3(0.0));
	vec3 fg = (u_bg == 1 && u_color == 0) ? vec3(0.0) : base;
	gl_FragColor = vec4(mix(bg, fg, L), 1.0);
}
)";
const char* kCopyFS = R"(#version 120
uniform sampler2D u_src;
varying vec2 v_uv;
void main() { gl_FragColor = vec4(texture2D(u_src, v_uv).rgb, 1.0); }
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

int s_instances = 0;

// ------------------------------------------------------------------ settings panel
//! the 3D view to export: the one the X-ray filter drew last (if it still exists), else the first visible
ccGLWindowInterface* s_lastWin = nullptr;
} // namespace

ccGLWindowInterface* xrayExportWindow()
{
	ccGLWindowInterface* first = nullptr;
	for (QWidget* w : QApplication::allWidgets())
		if (auto* win = dynamic_cast<ccGLWindowInterface*>(w))
		{
			if (win == s_lastWin)
				return win;
			if (!first && w->isVisible())
				first = win;
		}
	return first;
}

namespace
{

class Panel : public QDialog
{
public:
	explicit Panel(QWidget* parent)
	    : QDialog(parent, Qt::Tool)
	{
		setWindowTitle("X-ray – nastavenia");
		setToolTip(slamkit::buildInfo());
		auto& s = ccXRayFilter::settings();
		auto* v = new QVBoxLayout(this);
		auto* form = new QFormLayout;
		auto* weight = new QComboBox;
		weight->addItem("Všetky body rovnako (hustota)");
		weight->addItem("Plochy videné zboku (podľa normál)");
		weight->setCurrentIndex(s.weight);
		auto* sharp = new QSpinBox;
		sharp->setRange(1, 8);
		sharp->setValue(int(s.sharpness));
		auto* color = new QComboBox;
		color->addItems({"Biela", "Farby mračna (RGB)", "Podľa výšky", "Zobrazené skalárne pole (farby z CC)", "Skalárne pole sivou (napr. intenzita)"});
		color->setCurrentIndex(s.color);
		color->setToolTip("Zobrazené skalárne pole: každé mračno farbami poľa, ktoré má práve zobrazené v CC (škála a orez rozsahu z vlastností poľa).\n"
		                  "Skalárne pole sivou: vybrané pole (intenzita, Classification, SN HAG…) od tmavej po svetlú, rozsah 2–98 %%.");
		auto* sfCombo = new QComboBox;
		sfCombo->setToolTip("Pole pre zobrazenie sivou");
		auto* sfRefresh = new QPushButton(QString::fromUtf8("↻"));
		sfRefresh->setFixedWidth(28);
		sfRefresh->setToolTip("Načítať polia mračien znova a prekresliť (aj po zmene farebnej škály poľa v CC)");
		auto fillSf = [sfCombo]() {
			const QString cur = ccXRayFilter::settings().sfName;
			sfCombo->blockSignals(true);
			sfCombo->clear();
			const QStringList names = ccXRayFilter::scalarFieldNames();
			sfCombo->addItems(names);
			int sel = names.indexOf(cur);
			if (sel < 0)
				for (int i = 0; i < names.size() && sel < 0; ++i)
					if (names[i].contains("intens", Qt::CaseInsensitive))
						sel = i;
			sfCombo->setCurrentIndex(std::max(0, sel));
			sfCombo->blockSignals(false);
		};
		fillSf();
		auto* sfRow = new QHBoxLayout;
		sfRow->addWidget(sfCombo, 1);
		sfRow->addWidget(sfRefresh);
		// colour by height: the range and the scale
		auto* zAuto = new QCheckBox(QString::fromUtf8("auto"));
		zAuto->setChecked(s.zAuto);
		zAuto->setToolTip(QString::fromUtf8("Rozsah z mračien (1–99 % výšok – ojedinelé body hore / dole ho nestláčajú).\n"
		                                    "Vypni a nastav od – do: farby sa roztiahnu len na tento rozsah, nižšie / vyššie body majú krajnú farbu."));
		auto mkZ = [](double v) {
			auto* sb = new QDoubleSpinBox;
			sb->setRange(-10000, 10000);
			sb->setDecimals(2);
			sb->setSingleStep(0.1);
			sb->setSuffix(" m");
			sb->setValue(v);
			sb->setKeyboardTracking(false);
			return sb;
		};
		auto* zLo = mkZ(s.zLo);
		auto* zHi = mkZ(s.zHi);
		auto* zRow = new QHBoxLayout;
		zRow->addWidget(zAuto);
		zRow->addWidget(new QLabel(QString::fromUtf8("od")));
		zRow->addWidget(zLo, 1);
		zRow->addWidget(new QLabel(QString::fromUtf8("do")));
		zRow->addWidget(zHi, 1);
		auto* zRamp = new QComboBox;
		zRamp->addItems({QString::fromUtf8("Dúha"), QString::fromUtf8("Sivá"), QString::fromUtf8("Terén (modrá – zelená – žltá – hnedá – biela)")});
		zRamp->setCurrentIndex(std::clamp(s.zRamp, 0, 2));
		auto* zFull = new QPushButton(QString::fromUtf8("Celé mračno"));
		zFull->setToolTip(QString::fromUtf8("Od – do = od najnižšieho po najvyšší bod zobrazených mračien"));
		auto* zPct = new QPushButton(QString::fromUtf8("1–99 %"));
		zPct->setToolTip(QString::fromUtf8("Od – do = 1. až 99. percentil výšok (bez ojedinelých bodov)"));
		auto* zNar = new QPushButton(QString::fromUtf8("Užší"));
		zNar->setToolTip(QString::fromUtf8("Zúžiť rozsah na polovicu okolo stredu (jemnejšie rozlíšenie výšok)"));
		auto* zBtn = new QHBoxLayout;
		zBtn->addWidget(zRamp, 1);
		zBtn->addWidget(zPct);
		zBtn->addWidget(zFull);
		zBtn->addWidget(zNar);
		auto* zInfo = new QLabel;
		zInfo->setStyleSheet("color: gray;");
		auto* bg = new QComboBox;
		bg->addItems({"Čierne", "Biele (ako výkres)", "Scéna CloudCompare"});
		bg->setCurrentIndex(s.background);
		auto* expo = new QSlider(Qt::Horizontal);
		expo->setRange(-40, 40);
		expo->setValue(int(std::lround(s.exposureEV * 10)));
		auto* autoE = new QCheckBox("Automatický jas podľa obrazovky");
		autoE->setChecked(s.autoExposure);
		auto* comp = new QSlider(Qt::Horizontal);
		comp->setRange(0, 80);
		comp->setValue(int(std::lround(20.0 * std::log10(std::max(1.0f, s.compression)))));
		auto* strength = new QDoubleSpinBox;
		strength->setRange(0, 20);
		strength->setSingleStep(0.5);
		strength->setValue(s.strength);
		auto* radius = new QDoubleSpinBox;
		radius->setRange(0.5, 6);
		radius->setSingleStep(0.5);
		radius->setValue(s.radius);
		radius->setSuffix(" px");
		auto mkA = [](float val) {
			auto* sb = new QDoubleSpinBox;
			sb->setRange(0, 4);
			sb->setSingleStep(0.05);
			sb->setValue(val);
			return sb;
		};
		auto* a0 = mkA(s.A0);
		auto* a1 = mkA(s.A1);
		auto* a2 = mkA(s.A2);
		auto* aRow = new QHBoxLayout;
		aRow->addWidget(new QLabel("A0"));
		aRow->addWidget(a0);
		aRow->addWidget(new QLabel("A1"));
		aRow->addWidget(a1);
		aRow->addWidget(new QLabel("A2"));
		aRow->addWidget(a2);
		auto* ps = new QSpinBox;
		ps->setRange(1, 6);
		ps->setValue(s.pointSize);
		ps->setSuffix(" px");
		auto* budget = new QSpinBox;
		budget->setRange(1, 300);
		budget->setValue(s.budgetM);
		budget->setSuffix(" mil. bodov");
		budget->setToolTip("Koľko bodov sa pošle do grafickej karty (rovnomerne zriedené), ~20 B na bod");
		auto* poly = new QCheckBox("Kresliť polylínie navrch (hrany, línie, obrysy)");
		poly->setChecked(s.polylines);
		poly->setText(QString::fromUtf8("Polylínie a objekty (valce, telesá) navrch"));
		form->addRow("Váha bodu:", weight);
		form->addRow("Ostrosť výberu:", sharp);
		form->addRow("Farba:", color);
		form->addRow("Pole:", sfRow);
		form->addRow(QString::fromUtf8("Rozsah výšky:"), zRow);
		form->addRow(QString::fromUtf8("Škála výšky:"), zBtn);
		form->addRow(QString(), zInfo);
		form->addRow("Pozadie:", bg);
		form->addRow("Jas:", expo);
		form->addRow(autoE);
		form->addRow("Kompresia jasu:", comp);
		form->addRow("Tieňovanie (EDL):", strength);
		form->addRow("Polomer:", radius);
		form->addRow("Mierky 1, ½, ¼:", aRow);
		form->addRow("Veľkosť bodu:", ps);
		form->addRow("Max. bodov:", budget);
		form->addRow(poly);
		v->addLayout(form);
		auto* hint = new QLabel("X-ray sa zapína a vypína v menu <i>Display → Shaders</i> ako EDL.");
		hint->setWordWrap(true);
		v->addWidget(hint);
		auto apply = [=]() {
			auto& st = ccXRayFilter::settings();
			st.weight = weight->currentIndex();
			st.sharpness = float(sharp->value());
			st.color = color->currentIndex();
			if (sfCombo->currentIndex() >= 0)
				st.sfName = sfCombo->currentText();
			sfCombo->setEnabled(st.color == 4);
			st.background = bg->currentIndex();
			st.exposureEV = float(expo->value()) / 10.f;
			st.autoExposure = autoE->isChecked();
			st.compression = float(std::pow(10.0, comp->value() / 20.0));
			st.strength = float(strength->value());
			st.radius = float(radius->value());
			st.A0 = float(a0->value()), st.A1 = float(a1->value()), st.A2 = float(a2->value());
			st.pointSize = ps->value();
			st.budgetM = budget->value();
			st.polylines = poly->isChecked();
			st.zAuto = zAuto->isChecked();
			st.zRamp = zRamp->currentIndex();
			if (!st.zAuto)
				st.zLo = zLo->value(), st.zHi = zHi->value();
			zLo->setEnabled(st.color == 2 && !st.zAuto);
			zHi->setEnabled(st.color == 2 && !st.zAuto);
			zAuto->setEnabled(st.color == 2);
			zRamp->setEnabled(st.color == 2);
			for (auto* b : {zFull, zPct, zNar})
				b->setEnabled(st.color == 2);
			sharp->setEnabled(st.weight == 1);
			QSettings q;
			q.beginGroup(kGroup);
			q.setValue("weight", st.weight);
			q.setValue("sharp", st.sharpness);
			q.setValue("color", st.color);
			q.setValue("sfName", st.sfName);
			q.setValue("background", st.background);
			q.setValue("exposure", st.exposureEV);
			q.setValue("auto", st.autoExposure);
			q.setValue("compression", st.compression);
			q.setValue("strength", st.strength);
			q.setValue("radius", st.radius);
			q.setValue("A0", st.A0), q.setValue("A1", st.A1), q.setValue("A2", st.A2);
			q.setValue("pointSize", st.pointSize);
			q.setValue("budget", st.budgetM);
			q.setValue("polylines", st.polylines);
			q.setValue("zAuto", st.zAuto);
			q.setValue("zLo", st.zLo);
			q.setValue("zHi", st.zHi);
			q.setValue("zRamp", st.zRamp);
			q.endGroup();
			ccXRayFilter::requestRedraw();
		};
		connect(weight, QOverload<int>::of(&QComboBox::currentIndexChanged), this, apply);
		connect(sharp, QOverload<int>::of(&QSpinBox::valueChanged), this, apply);
		connect(color, QOverload<int>::of(&QComboBox::currentIndexChanged), this, apply);
		connect(sfCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, apply);
		connect(sfRefresh, &QPushButton::clicked, this, [fillSf, apply]() {
			fillSf();
			ccXRayFilter::settings().colorEpoch++;
			apply();
		});
		connect(bg, QOverload<int>::of(&QComboBox::currentIndexChanged), this, apply);
		connect(expo, &QSlider::valueChanged, this, apply);
		connect(autoE, &QCheckBox::toggled, this, apply);
		connect(comp, &QSlider::valueChanged, this, apply);
		connect(strength, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, apply);
		connect(radius, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, apply);
		for (auto* a : {a0, a1, a2})
			connect(a, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, apply);
		connect(ps, QOverload<int>::of(&QSpinBox::valueChanged), this, apply);
		connect(budget, QOverload<int>::of(&QSpinBox::valueChanged), this, apply);
		connect(poly, &QCheckBox::toggled, this, apply);
		connect(zRamp, QOverload<int>::of(&QComboBox::currentIndexChanged), this, apply);
		connect(zLo, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, apply);
		connect(zHi, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, apply);
		// the range of the clouds as soon as the shader has seen them (first frame); shown under the row
		auto setRange = [zLo, zHi, zAuto](double lo, double hi) {
			if (hi <= lo)
				return;
			zAuto->blockSignals(true);
			zAuto->setChecked(false);
			zAuto->blockSignals(false);
			zLo->blockSignals(true), zHi->blockSignals(true);
			zLo->setValue(lo), zHi->setValue(hi);
			zLo->blockSignals(false), zHi->blockSignals(false);
		};
		connect(zAuto, &QCheckBox::toggled, this, [=](bool on) {
			const auto& st = ccXRayFilter::settings();
			if (!on && !(st.zHi > st.zLo))
				setRange(st.zDataLo, st.zDataHi); // starts from what is shown
			else if (!on)
				setRange(zLo->value(), zHi->value());
			apply();
		});
		connect(zFull, &QPushButton::clicked, this, [=]() {
			setRange(ccXRayFilter::settings().zDataMin, ccXRayFilter::settings().zDataMax);
			apply();
		});
		connect(zPct, &QPushButton::clicked, this, [=]() {
			setRange(ccXRayFilter::settings().zDataLo, ccXRayFilter::settings().zDataHi);
			apply();
		});
		connect(zNar, &QPushButton::clicked, this, [=]() {
			const auto& st = ccXRayFilter::settings();
			double lo = st.zAuto ? st.zDataLo : zLo->value(), hi = st.zAuto ? st.zDataHi : zHi->value();
			const double c = 0.5 * (lo + hi), h = 0.25 * (hi - lo);
			setRange(c - h, c + h);
			apply();
		});
		auto* zTimer = new QTimer(this);
		connect(zTimer, &QTimer::timeout, this, [zInfo]() {
			const auto& st = ccXRayFilter::settings();
			zInfo->setVisible(st.color == 2);
			if (st.zDataMax > st.zDataMin)
				zInfo->setText(QString::fromUtf8("mračno %1 – %2 m (1–99 %: %3 – %4 m)")
				                   .arg(st.zDataMin, 0, 'f', 2)
				                   .arg(st.zDataMax, 0, 'f', 2)
				                   .arg(st.zDataLo, 0, 'f', 2)
				                   .arg(st.zDataHi, 0, 'f', 2));
		});
		zTimer->start(700);
		zLo->setEnabled(s.color == 2 && !s.zAuto);
		zHi->setEnabled(s.color == 2 && !s.zAuto);
		zAuto->setEnabled(s.color == 2);
		zRamp->setEnabled(s.color == 2);
		for (auto* b : {zFull, zPct, zNar})
			b->setEnabled(s.color == 2);
		sharp->setEnabled(s.weight == 1);
		sfCombo->setEnabled(s.color == 4);

		auto* exportBtn = new QPushButton(QString::fromUtf8("Export obrazu s world súborom…"));
		exportBtn->setToolTip(QString::fromUtf8("Pohľad zhora ako PNG / JPEG / TIFF v zvolenom rozlíšení + world súbor (.pgw / .jgw / .tfw)\n"
		                                        "v globálnych súradniciach – podklad na kreslenie polohopisu v CAD / GIS"));
		v->addWidget(exportBtn);
		connect(exportBtn, &QPushButton::clicked, this, [this]() { xrayExportGeoImage(this); });
	}
};
QPointer<Panel> s_panel;

//! the window's camera matrices are protected members: reached through a derived class
struct WinAccess : ccGLWindowInterface
{
	static auto projection() { return &WinAccess::getProjectionMatrix; }
	static auto modelView() { return &WinAccess::getModelViewMatrix; }
};

//! scalar fields: shared pointers in CloudCompare 2.14.beta, raw pointers in 2.14.alpha
template <class T>
T* rawSf(T* p)
{
	return p;
}
template <class T>
T* rawSf(const std::shared_ptr<T>& p)
{
	return p.get();
}

//! clipping planes of an entity are protected: reached through a derived class
struct ClipAccess : ccDrawableObject
{
	static ccClipPlaneSet ccDrawableObject::*planes() { return &ClipAccess::m_clipPlanes; }
};

QWidget* mainWindow()
{
	for (QWidget* w : QApplication::topLevelWidgets())
		if (qobject_cast<QMainWindow*>(w))
			return w;
	return nullptr;
}

} // namespace

// =====================================================================================

ccXRayFilter::Settings& ccXRayFilter::settings()
{
	static Settings s;
	static bool loaded = false;
	if (!loaded)
	{
		loaded = true;
		QSettings q;
		q.beginGroup(kGroup);
		s.weight = q.value("weight", s.weight).toInt();
		s.sharpness = q.value("sharp", s.sharpness).toFloat();
		s.color = q.value("color", s.color).toInt();
		s.sfName = q.value("sfName", s.sfName).toString();
		s.background = q.value("background", s.background).toInt();
		s.exposureEV = q.value("exposure", s.exposureEV).toFloat();
		s.autoExposure = q.value("auto", s.autoExposure).toBool();
		s.compression = q.value("compression", s.compression).toFloat();
		s.strength = q.value("strength", s.strength).toFloat();
		s.radius = q.value("radius", s.radius).toFloat();
		s.A0 = q.value("A0", s.A0).toFloat(), s.A1 = q.value("A1", s.A1).toFloat(), s.A2 = q.value("A2", s.A2).toFloat();
		s.pointSize = q.value("pointSize", s.pointSize).toInt();
		s.budgetM = q.value("budget", s.budgetM).toInt();
		s.polylines = q.value("polylines", s.polylines).toBool();
		s.zAuto = q.value("zAuto", s.zAuto).toBool();
		s.zLo = q.value("zLo", s.zLo).toDouble();
		s.zHi = q.value("zHi", s.zHi).toDouble();
		s.zRamp = q.value("zRamp", s.zRamp).toInt();
		q.endGroup();
	}
	return s;
}

QStringList ccXRayFilter::scalarFieldNames()
{
	QStringList names;
	for (QWidget* w : QApplication::allWidgets())
		if (auto* win = dynamic_cast<ccGLWindowInterface*>(w))
			if (ccHObject* root = win->getSceneDB())
			{
				ccHObject::Container all;
				root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
				for (ccHObject* o : all)
				{
					auto* pc = static_cast<ccPointCloud*>(o);
					for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
					{
						const QString n = QString::fromStdString(std::string(pc->getScalarFieldName(int(i))));
						if (!names.contains(n))
							names << n;
					}
				}
			}
	return names;
}

void ccXRayFilter::requestRedraw()
{
	for (QWidget* w : QApplication::allWidgets())
		if (auto* win = dynamic_cast<ccGLWindowInterface*>(w))
			win->redraw(false, false);
}

ccXRayFilter::ccXRayFilter()
    : ccGlFilter("X-ray")
{
	++s_instances;
}

ccXRayFilter::~ccXRayFilter()
{
	// GL objects go with the context when it is not current any more. Do not ask m_win here: CloudCompare deletes
	// the filter in ~ccGLWindowInterface, when getOpenGLContext() is already pure virtual (crash on closing)
	if (m_glOk && m_ctx && QOpenGLContext::currentContext() == m_ctx)
	{
		for (auto& kv : m_vbos)
			if (kv.second.vbo)
				m_gl.glDeleteBuffers(1, &kv.second.vbo);
		for (unsigned p : {m_progAcc, m_progRed, m_progLevel, m_progDown, m_progShade, m_progMix, m_progCopy})
			if (p)
				m_gl.glDeleteProgram(p);
	}
	releaseTargets();
	if (--s_instances <= 0 && s_panel)
		s_panel->hide();
}

ccGlFilter* ccXRayFilter::clone() const
{
	return new ccXRayFilter;
}

void ccXRayFilter::releaseTargets()
{
	m_acc.reset();
	m_red.reset();
	m_out.reset();
	for (int i = 0; i < 3; ++i)
		m_level[i].reset(), m_shade[i].reset();
}

#ifdef XRAY_CC_FILTER_SILENT
bool ccXRayFilter::init(unsigned width, unsigned height, const QString&, QString& error, bool silent, std::function<void()>&)
{
	return initImpl(width, height, error, silent);
}
#else
bool ccXRayFilter::init(unsigned width, unsigned height, const QString&, QString& error)
{
	// no 'silent' flag: the panel opens when this filter instance is initialised the first time
	return initImpl(width, height, error, m_initOnce);
}
#endif

bool ccXRayFilter::initImpl(unsigned width, unsigned height, QString& error, bool silent)
{
	m_initOnce = true;
	if (!m_glOk)
	{
		if (!m_gl.initializeOpenGLFunctions())
		{
			error = "[X-ray] OpenGL 2.1 functions not available";
			return false;
		}
		m_glOk = true;
		m_ctx = QOpenGLContext::currentContext();
	}
	m_w = std::max(1u, width);
	m_h = std::max(1u, height);
	releaseTargets();
	if (!ensureTargets() || !ensurePrograms())
	{
		error = "[X-ray] GPU does not support float frame buffers or GLSL 1.20";
		return false;
	}
	if (!silent)
	{
		if (!s_panel)
			s_panel = new Panel(mainWindow());
		s_panel->show();
		s_panel->raise();
	}
	setValid(true);
	return true;
}

bool ccXRayFilter::ensureTargets()
{
	auto make = [&](std::unique_ptr<ccFrameBufferObject>& f, unsigned w, unsigned h, GLint fmt, GLint filter) {
		f.reset(new ccFrameBufferObject);
		return f->init(std::max(1u, w), std::max(1u, h)) && f->initColor(fmt, GL_RGBA, fmt == GL_RGBA ? GL_UNSIGNED_BYTE : GL_FLOAT, filter);
	};
	m_rw = (m_w + kBlock - 1) / kBlock;
	m_rh = (m_h + kBlock - 1) / kBlock;
	bool ok = make(m_acc, m_w, m_h, GL_RGBA32F, GL_NEAREST) && make(m_red, m_rw, m_rh, GL_RGBA32F, GL_NEAREST) && make(m_out, m_w, m_h, GL_RGBA, GL_NEAREST);
	for (int i = 0; i < 3 && ok; ++i)
		ok = make(m_level[i], m_w >> i, m_h >> i, GL_RGBA32F, GL_LINEAR) && make(m_shade[i], m_w >> i, m_h >> i, GL_RGBA32F, GL_LINEAR);
	return ok;
}

bool ccXRayFilter::ensurePrograms()
{
	auto compile = [&](const char* vs, const char* fs, bool attribs, const char* name) -> unsigned {
		auto sh = [&](GLenum type, const char* src) -> GLuint {
			GLuint s = m_gl.glCreateShader(type);
			m_gl.glShaderSource(s, 1, &src, nullptr);
			m_gl.glCompileShader(s);
			GLint ok = 0;
			m_gl.glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
			if (!ok)
			{
				char log[2048] = {0};
				m_gl.glGetShaderInfoLog(s, sizeof(log) - 1, nullptr, log);
				ccLog::Warning(QString("[X-ray] shader %1: %2").arg(name, log));
				m_gl.glDeleteShader(s);
				return 0;
			}
			return s;
		};
		const GLuint v = sh(GL_VERTEX_SHADER, vs), f = sh(GL_FRAGMENT_SHADER, fs);
		if (!v || !f)
			return 0;
		GLuint p = m_gl.glCreateProgram();
		m_gl.glAttachShader(p, v);
		m_gl.glAttachShader(p, f);
		if (attribs)
		{
			m_gl.glBindAttribLocation(p, 0, "a_pos");
			m_gl.glBindAttribLocation(p, 1, "a_nrm");
			m_gl.glBindAttribLocation(p, 2, "a_col");
		}
		m_gl.glLinkProgram(p);
		m_gl.glDeleteShader(v);
		m_gl.glDeleteShader(f);
		GLint ok = 0;
		m_gl.glGetProgramiv(p, GL_LINK_STATUS, &ok);
		if (!ok)
		{
			ccLog::Warning(QString("[X-ray] program %1 does not link").arg(name));
			m_gl.glDeleteProgram(p);
			return 0;
		}
		return p;
	};
	if (!m_progAcc)
		m_progAcc = compile(kAccVS, kAccFS, true, "accumulation");
	if (!m_progRed)
		m_progRed = compile(kQuadVS, kRedFS, false, "exposure");
	if (!m_progLevel)
		m_progLevel = compile(kQuadVS, kLevelFS, false, "level");
	if (!m_progDown)
		m_progDown = compile(kQuadVS, kDownFS, false, "downsample");
	if (!m_progShade)
		m_progShade = compile(kQuadVS, kShadeFS, false, "shade");
	if (!m_progMix)
		m_progMix = compile(kQuadVS, kMixFS, false, "mix");
	if (!m_progCopy)
		m_progCopy = compile(kQuadVS, kCopyFS, false, "copy");
	return m_progAcc && m_progRed && m_progLevel && m_progDown && m_progShade && m_progMix && m_progCopy;
}

ccGLWindowInterface* ccXRayFilter::findWindow()
{
	QOpenGLContext* ctx = QOpenGLContext::currentContext();
	if (m_win && m_win->getOpenGLContext() == ctx)
		return m_win;
	m_win = nullptr;
	for (QWidget* w : QApplication::allWidgets())
		if (auto* win = dynamic_cast<ccGLWindowInterface*>(w))
			if (win->getOpenGLContext() == ctx)
			{
				m_win = win;
				break;
			}
	return m_win;
}

void ccXRayFilter::quad()
{
	m_gl.glBegin(GL_QUADS);
	m_gl.glTexCoord2f(0.f, 0.f);
	m_gl.glVertex2f(-1.f, -1.f);
	m_gl.glTexCoord2f(1.f, 0.f);
	m_gl.glVertex2f(1.f, -1.f);
	m_gl.glTexCoord2f(1.f, 1.f);
	m_gl.glVertex2f(1.f, 1.f);
	m_gl.glTexCoord2f(0.f, 1.f);
	m_gl.glVertex2f(-1.f, 1.f);
	m_gl.glEnd();
}

void ccXRayFilter::passThrough(unsigned texColor)
{
	m_out->start();
	m_gl.glViewport(0, 0, GLsizei(m_w), GLsizei(m_h));
	m_gl.glUseProgram(m_progCopy);
	m_gl.glActiveTexture(GL_TEXTURE0);
	m_gl.glBindTexture(GL_TEXTURE_2D, texColor);
	m_gl.glUniform1i(m_gl.glGetUniformLocation(m_progCopy, "u_src"), 0);
	quad();
	m_gl.glUseProgram(0);
	m_out->stop();
}

unsigned ccXRayFilter::getTexture()
{
	return m_out ? m_out->getColorTexture() : 0;
}

void ccXRayFilter::shade(unsigned, unsigned texColor, ViewportParameters&)
{
	if (!m_glOk || !m_acc || !m_progMix)
		return;
	Settings& S = settings();
	// OpenGL errors: which step raised one (written once per step and code into the console); an error already
	// pending when X-ray starts comes from the drawing before it
	auto glCheck = [this](const char* step) {
		static QSet<QString> told;
		for (int guard = 0; guard < 8; ++guard)
		{
			const GLenum e = m_gl.glGetError();
			if (e == GL_NO_ERROR)
				break;
			const QString key = QString("%1|%2").arg(step).arg(e);
			if (!told.contains(key))
			{
				told.insert(key);
				ccLog::Warning(QString("[X-ray] OpenGL chyba 0x%1 – krok: %2").arg(e, 4, 16, QChar('0')).arg(QString::fromUtf8(step)));
			}
		}
	};
	glCheck("pred X-ray (kreslenie CloudCompare)");
	// the framebuffer CloudCompare has bound (with Qt's OpenGL widget an FBO, not 0): our FBOs unbind to 0, and
	// glPopAttrib would then restore its draw buffer (a colour attachment) on framebuffer 0 = invalid operation
	GLint prevFbo = 0;
	m_gl.glGetIntegerv(0x8CA6 /*GL_FRAMEBUFFER_BINDING*/, &prevFbo);
	m_gl.glPushAttrib(GL_ALL_ATTRIB_BITS);
	m_gl.glMatrixMode(GL_PROJECTION);
	m_gl.glPushMatrix();
	m_gl.glLoadIdentity();
	m_gl.glMatrixMode(GL_MODELVIEW);
	m_gl.glPushMatrix();
	m_gl.glLoadIdentity();
	m_gl.glDisable(GL_DEPTH_TEST);
	m_gl.glDepthMask(GL_FALSE);
	m_gl.glDisable(GL_LIGHTING);
	m_gl.glDisable(GL_BLEND);
	auto restore = [&]() {
		if (QOpenGLContext* ctx = QOpenGLContext::currentContext())
			ctx->functions()->glBindFramebuffer(0x8D40 /*GL_FRAMEBUFFER*/, GLuint(prevFbo));
		m_gl.glUseProgram(0);
		m_gl.glMatrixMode(GL_PROJECTION);
		m_gl.glPopMatrix();
		m_gl.glMatrixMode(GL_MODELVIEW);
		m_gl.glPopMatrix();
		m_gl.glPopAttrib();
	};

	ccGLWindowInterface* win = findWindow();
	s_lastWin = win;
	if (!win)
	{
		passThrough(texColor);
		restore();
		return;
	}

	// ---- clouds and polylines displayed in this window
	std::vector<ccPointCloud*> clouds;
	std::vector<ccPolyline*> polylines;
	std::vector<ccGenericMesh*> meshes; //!< cylinders, boxes, shapes... (CloudCompare does not draw them under X-ray)
	for (ccHObject* root : {win->getSceneDB(), win->getOwnDB()})
	{
		if (!root)
			continue;
		ccHObject::Container all;
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
		for (ccHObject* o : all)
			if (o->isDisplayedIn(win))
				clouds.push_back(static_cast<ccPointCloud*>(o));
		if (S.polylines)
		{
			ccHObject::Container pl;
			root->filterChildren(pl, true, CC_TYPES::POLY_LINE, true);
			for (ccHObject* o : pl)
				if (o->isDisplayedIn(win))
					polylines.push_back(static_cast<ccPolyline*>(o));
			ccHObject::Container ms;
			root->filterChildren(ms, true, CC_TYPES::MESH, false);
			for (ccHObject* o : ms)
				if (o->isDisplayedIn(win))
					meshes.push_back(static_cast<ccGenericMesh*>(o));
		}
	}

	// ---- GPU copies (uploaded once; re-uploaded when the cloud or the budget changes)
	size_t total = 0;
	bool anyNormals = false;
	float zMin = 1e30f, zMax = -1e30f;
	for (ccPointCloud* pc : clouds)
	{
		total += pc->size();
		anyNormals |= pc->hasNormals();
		const ccBBox bb = pc->getOwnBB();
		if (bb.isValid())
			zMin = std::min(zMin, float(bb.minCorner().z)), zMax = std::max(zMax, float(bb.maxCorner().z));
	}
	// colour by height: the range in real heights (the first cloud's shift); automatic = 1st..99th percentile
	// of a sample (a few points far up or down - a bird, noise - do not squeeze the scale)
	if (S.color == 2 && !clouds.empty())
	{
		const ccPointCloud* ref = clouds.front();
		const double shZ = ref->getGlobalShift().z, sc = ref->getGlobalScale() > 0 ? ref->getGlobalScale() : 1.0;
		auto toGlobal = [&](double z) { return z / sc - shZ; };
		auto toLocal = [&](double z) { return (z + shZ) * sc; };
		QString key;
		for (const ccPointCloud* pc : clouds)
			key += QString("%1:%2;").arg(pc->getUniqueID()).arg(pc->size());
		if (key != m_zKey)
		{
			m_zKey = key;
			std::vector<float> zs;
			size_t all = 0;
			for (const ccPointCloud* pc : clouds)
				all += pc->size();
			const size_t step = std::max<size_t>(1, all / 200000);
			for (const ccPointCloud* pc : clouds)
				for (unsigned i = 0; i < pc->size(); i += unsigned(step))
					zs.push_back(pc->getPoint(i)->z);
			if (!zs.empty())
			{
				std::sort(zs.begin(), zs.end());
				m_zP1 = zs[zs.size() / 100], m_zP99 = zs[zs.size() - 1 - zs.size() / 100];
			}
			else
				m_zP1 = zMin, m_zP99 = zMax;
		}
		S.zDataLo = toGlobal(m_zP1), S.zDataHi = toGlobal(m_zP99);
		S.zDataMin = toGlobal(zMin), S.zDataMax = toGlobal(zMax);
		if (S.zAuto)
			zMin = float(m_zP1), zMax = float(m_zP99);
		else if (S.zHi > S.zLo)
			zMin = float(toLocal(S.zLo)), zMax = float(toLocal(S.zHi));
	}
	for (auto& kv : m_vbos)
		kv.second.seen = false;
	const size_t budget = size_t(std::max(1, S.budgetM)) * 1000000;
	// grey scale of a scalar field: one range for every cloud (2nd - 98th percentile of a sample)
	float sfLo = 0.f, sfHi = 1.f;
	if (S.color == 4)
	{
		std::vector<float> sample;
		for (ccPointCloud* pc : clouds)
		{
			const int idx = pc->getScalarFieldIndexByName(S.sfName.toStdString());
			if (idx < 0)
				continue;
			const CCCoreLib::ScalarField* sf = rawSf(pc->getScalarField(idx));
			const unsigned step = std::max(1u, pc->size() / 20000);
			for (unsigned i = 0; i < pc->size(); i += step)
			{
				const float v = float(sf->getValue(i));
				if (std::isfinite(v))
					sample.push_back(v);
			}
		}
		if (!sample.empty())
		{
			std::sort(sample.begin(), sample.end());
			sfLo = sample[size_t(0.02 * double(sample.size() - 1))];
			sfHi = sample[size_t(0.98 * double(sample.size() - 1))];
			if (!(sfHi > sfLo))
				sfHi = sfLo + 1.f;
		}
	}
	for (ccPointCloud* pc : clouds)
	{
		CloudVbo& V = m_vbos[pc->getUniqueID()];
		V.seen = true;
		const size_t share = total ? std::max<size_t>(1000, size_t(double(budget) * double(pc->size()) / double(total))) : budget;
		// what the colours come from
		const ccScalarField* shownSf = (S.color == 3) ? rawSf(pc->getCurrentDisplayedScalarField()) : nullptr;
		const int greyIdx = (S.color == 4) ? pc->getScalarFieldIndexByName(S.sfName.toStdString()) : -1;
		const CCCoreLib::ScalarField* greySf = greyIdx >= 0 ? rawSf(pc->getScalarField(greyIdx)) : nullptr;
		QString key = QString("%1|%2").arg(S.color).arg(S.colorEpoch);
		// points hidden by the clips of the SLAM tools or by a tool are left out
		const auto& vis = pc->getTheVisibilityArray();
		const bool hidden = pc->isVisibilityTableInstantiated() && vis.size() == pc->size();
		if (hidden)
			key += QString("|vis%1").arg(slamclip::shapesRevision());
		if (shownSf)
			key += QString("|%1|%2|%3").arg(quintptr(shownSf)).arg(double(shownSf->saturationRange().start())).arg(double(shownSf->saturationRange().stop()));
		if (greySf)
			key += QString("|%1|%2|%3").arg(quintptr(greySf)).arg(double(sfLo)).arg(double(sfHi));
		if (V.vbo && V.size == pc->size() && V.budget == S.budgetM && V.normals == pc->hasNormals() && V.colors == pc->hasColors() && V.colorKey == key)
			continue;
		V.colorKey = key;
		if (V.vbo)
			m_gl.glDeleteBuffers(1, &V.vbo), V.vbo = 0;
		const size_t n = pc->size();
		if (n == 0)
			continue;
		size_t shown = n;
		if (hidden)
			shown = std::max<size_t>(1, size_t(std::count(vis.begin(), vis.end(), static_cast<unsigned char>(CCCoreLib::POINT_VISIBLE))));
		const size_t stride = (shown + share - 1) / share; // the budget goes to what is seen
		const size_t m = (shown + stride - 1) / stride;
		std::vector<GpuPoint> buf;
		try
		{
			buf.resize(m);
		}
		catch (const std::bad_alloc&)
		{
			continue;
		}
		const bool nr = pc->hasNormals(), cl = pc->hasColors();
		size_t k = 0, skip = 0;
		for (size_t i = 0; i < n && k < m; i += hidden ? 1 : stride, ++k)
		{
			if (hidden && (vis[i] != CCCoreLib::POINT_VISIBLE || skip++ % stride))
			{
				--k;
				continue;
			}
			const CCVector3* P = pc->getPoint(unsigned(i));
			GpuPoint& g = buf[k];
			g.x = P->x, g.y = P->y, g.z = P->z;
			if (nr)
			{
				const CCVector3& N = pc->getPointNormal(unsigned(i));
				g.nx = int8_t(std::lround(std::max(-1.0f, std::min(1.0f, float(N.x))) * 127.0f));
				g.ny = int8_t(std::lround(std::max(-1.0f, std::min(1.0f, float(N.y))) * 127.0f));
				g.nz = int8_t(std::lround(std::max(-1.0f, std::min(1.0f, float(N.z))) * 127.0f));
			}
			else
				g.nx = g.ny = 0, g.nz = 127;
			g.pad = 0;
			g.a = 255;
			if (shownSf)
			{
				// the colours CloudCompare shows for this field; hidden values are left out
				const ccColor::Rgb* sc = shownSf->getValueColor(unsigned(i));
				if (!sc)
				{
					--k;
					continue;
				}
				g.r = sc->r, g.g = sc->g, g.b = sc->b;
			}
			else if (greySf)
			{
				const float v = float(greySf->getValue(unsigned(i)));
				const float t = std::isfinite(v) ? std::max(0.f, std::min(1.f, (v - sfLo) / (sfHi - sfLo))) : 0.f;
				g.r = g.g = g.b = uint8_t(std::lround(20.f + 235.f * t));
			}
			else if (cl)
			{
				const ccColor::Rgba& c = pc->getPointColor(unsigned(i));
				g.r = c.r, g.g = c.g, g.b = c.b;
			}
			else
				g.r = g.g = g.b = 255;
		}
		m_gl.glGenBuffers(1, &V.vbo);
		m_gl.glBindBuffer(GL_ARRAY_BUFFER, V.vbo);
		m_gl.glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(k * sizeof(GpuPoint)), buf.data(), GL_STATIC_DRAW);
		m_gl.glBindBuffer(GL_ARRAY_BUFFER, 0);
		V.count = k;
		V.size = pc->size();
		V.budget = S.budgetM;
		V.normals = nr;
		V.colors = cl;
	}
	for (auto it = m_vbos.begin(); it != m_vbos.end();)
		if (!it->second.seen)
		{
			if (it->second.vbo)
				m_gl.glDeleteBuffers(1, &it->second.vbo);
			it = m_vbos.erase(it);
		}
		else
			++it;

	glCheck("nahratie bodov do grafiky");
	const GLdouble* proj = (win->*WinAccess::projection())().data();
	const GLdouble* view = (win->*WinAccess::modelView())().data();
	const GLsizei W = GLsizei(m_w), H = GLsizei(m_h);

	// ---- 1. accumulation
	m_acc->start();
	m_gl.glViewport(0, 0, W, H);
	m_gl.glClearColor(0.f, 0.f, 0.f, 0.f);
	m_gl.glClear(GL_COLOR_BUFFER_BIT);
	m_gl.glEnable(GL_BLEND);
	m_gl.glBlendFunc(GL_ONE, GL_ONE);
	m_gl.glDisable(GL_POINT_SMOOTH);
	m_gl.glDisable(GL_VERTEX_PROGRAM_POINT_SIZE);
	m_gl.glPointSize(GLfloat(std::max(1, S.pointSize)));
	m_gl.glMatrixMode(GL_PROJECTION);
	m_gl.glLoadMatrixd(proj);
	m_gl.glMatrixMode(GL_MODELVIEW);
	m_gl.glLoadMatrixd(view);
	const int colorMode = S.color >= 3 ? 1 : S.color; // scalar field colours are baked into the vertex colours
	m_gl.glUseProgram(m_progAcc);
	m_gl.glUniform1i(m_gl.glGetUniformLocation(m_progAcc, "u_weight"), (S.weight == 1 && anyNormals) ? 1 : 0);
	m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progAcc, "u_sharp"), S.sharpness);
	m_gl.glUniform1i(m_gl.glGetUniformLocation(m_progAcc, "u_color"), colorMode);
	m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progAcc, "u_zMin"), zMin);
	m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progAcc, "u_zInv"), zMax > zMin ? 1.0f / (zMax - zMin) : 1.0f);
	m_gl.glEnableVertexAttribArray(0);
	m_gl.glEnableVertexAttribArray(1);
	m_gl.glEnableVertexAttribArray(2);
	for (ccPointCloud* pc : clouds)
	{
		const CloudVbo& V = m_vbos[pc->getUniqueID()];
		if (!V.vbo || !V.count)
			continue;
		const bool trans = pc->isGLTransEnabled();
		if (trans)
		{
			m_gl.glPushMatrix();
			m_gl.glMultMatrixf(pc->getGLTransformation().data());
		}
		// the cloud's clipping planes (e.g. the permanent clip of the SLAM tools)
		const ccClipPlaneSet& clip = pc->*ClipAccess::planes();
		const int nClip = int(std::min<size_t>(clip.size(), 6));
		for (int ci = 0; ci < nClip; ++ci)
		{
			m_gl.glClipPlane(GLenum(GL_CLIP_PLANE0 + ci), clip[size_t(ci)].equation.u);
			m_gl.glEnable(GLenum(GL_CLIP_PLANE0 + ci));
		}
		m_gl.glBindBuffer(GL_ARRAY_BUFFER, V.vbo);
		m_gl.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuPoint), reinterpret_cast<const void*>(offsetof(GpuPoint, x)));
		m_gl.glVertexAttribPointer(1, 3, GL_BYTE, GL_TRUE, sizeof(GpuPoint), reinterpret_cast<const void*>(offsetof(GpuPoint, nx)));
		m_gl.glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(GpuPoint), reinterpret_cast<const void*>(offsetof(GpuPoint, r)));
		m_gl.glDrawArrays(GL_POINTS, 0, GLsizei(V.count));
		for (int ci = 0; ci < nClip; ++ci)
			m_gl.glDisable(GLenum(GL_CLIP_PLANE0 + ci));
		if (trans)
			m_gl.glPopMatrix();
	}
	m_gl.glDisableVertexAttribArray(0);
	m_gl.glDisableVertexAttribArray(1);
	m_gl.glDisableVertexAttribArray(2);
	m_gl.glBindBuffer(GL_ARRAY_BUFFER, 0);
	m_gl.glDisable(GL_BLEND);
	m_gl.glMatrixMode(GL_PROJECTION);
	m_gl.glLoadIdentity();
	m_gl.glMatrixMode(GL_MODELVIEW);
	m_gl.glLoadIdentity();
	m_acc->stop();
	glCheck("1. akumulácia bodov");

	auto bindTex = [&](int unit, unsigned tex, unsigned prog, const char* name) {
		m_gl.glActiveTexture(GLenum(GL_TEXTURE0 + unit));
		m_gl.glBindTexture(GL_TEXTURE_2D, tex);
		m_gl.glUniform1i(m_gl.glGetUniformLocation(prog, name), unit);
	};

	// ---- 2. exposure (a tiled export locks it: every tile gets the same brightness)
	if (S.lockRef > 0.f)
		m_ref = S.lockRef;
	else if (S.autoExposure || m_ref <= 0.f)
	{
		m_red->start();
		m_gl.glViewport(0, 0, GLsizei(m_rw), GLsizei(m_rh));
		m_gl.glUseProgram(m_progRed);
		bindTex(0, m_acc->getColorTexture(), m_progRed, "u_acc");
		m_gl.glUniform2f(m_gl.glGetUniformLocation(m_progRed, "u_size"), GLfloat(W), GLfloat(H));
		quad();
		m_readback.resize(size_t(m_rw) * size_t(m_rh) * 4);
		m_gl.glPixelStorei(GL_PACK_ALIGNMENT, 4);
		// CloudCompare may leave its pixel buffer (PBO for depth picking) bound: then glReadPixels would write
		// into it at the address as an offset (invalid operation) - read into memory, restore the binding after
		GLint pbo = 0;
		m_gl.glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &pbo);
		if (pbo)
			m_gl.glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
		m_gl.glReadPixels(0, 0, GLsizei(m_rw), GLsizei(m_rh), GL_RGBA, GL_FLOAT, m_readback.data());
		if (pbo)
			m_gl.glBindBuffer(GL_PIXEL_PACK_BUFFER, GLuint(pbo));
		m_red->stop();
		std::vector<float> v;
		for (size_t i = 3; i < m_readback.size(); i += 4)
			if (m_readback[i] > 0.f)
				v.push_back(m_readback[i]);
		if (!v.empty())
		{
			const size_t k = std::min(v.size() - 1, size_t(0.95 * double(v.size())));
			std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(k), v.end());
			m_ref = std::max(v[k], 1e-6f);
		}
	}

	settings().lastRef = m_ref;

	glCheck("2. jas");
	// ---- 3. level (log density) at full, 1/2, 1/4
	m_level[0]->start();
	m_gl.glViewport(0, 0, W, H);
	m_gl.glUseProgram(m_progLevel);
	bindTex(0, m_acc->getColorTexture(), m_progLevel, "u_acc");
	m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progLevel, "u_ref"), m_ref / std::pow(2.0f, S.exposureEV));
	m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progLevel, "u_k"), std::max(0.01f, S.compression));
	quad();
	m_level[0]->stop();
	for (int i = 1; i < 3; ++i)
	{
		m_level[i]->start();
		m_gl.glViewport(0, 0, GLsizei(m_level[i]->width()), GLsizei(m_level[i]->height()));
		m_gl.glUseProgram(m_progDown);
		bindTex(0, m_level[i - 1]->getColorTexture(), m_progDown, "u_src");
		m_gl.glUniform2f(m_gl.glGetUniformLocation(m_progDown, "u_texel"), 1.f / GLfloat(m_level[i - 1]->width()), 1.f / GLfloat(m_level[i - 1]->height()));
		quad();
		m_level[i]->stop();
	}

	glCheck("3. hustota");
	// ---- 4. shading at the three scales
	for (int i = 0; i < 3; ++i)
	{
		m_shade[i]->start();
		m_gl.glViewport(0, 0, GLsizei(m_shade[i]->width()), GLsizei(m_shade[i]->height()));
		m_gl.glUseProgram(m_progShade);
		bindTex(0, m_level[i]->getColorTexture(), m_progShade, "u_level");
		m_gl.glUniform2f(m_gl.glGetUniformLocation(m_progShade, "u_texel"), 1.f / GLfloat(m_level[i]->width()), 1.f / GLfloat(m_level[i]->height()));
		m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progShade, "u_radius"), S.radius);
		m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progShade, "u_strength"), 2.0f * S.strength);
		quad();
		m_shade[i]->stop();
	}

	glCheck("4. tieňovanie");
	// ---- 5. mix
	m_out->start();
	m_gl.glViewport(0, 0, W, H);
	m_gl.glUseProgram(m_progMix);
	bindTex(0, m_acc->getColorTexture(), m_progMix, "u_acc");
	bindTex(1, m_level[0]->getColorTexture(), m_progMix, "u_level");
	bindTex(2, m_shade[0]->getColorTexture(), m_progMix, "u_s1");
	bindTex(3, m_shade[1]->getColorTexture(), m_progMix, "u_s2");
	bindTex(4, m_shade[2]->getColorTexture(), m_progMix, "u_s4");
	bindTex(5, texColor, m_progMix, "u_scene");
	m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progMix, "A0"), S.A0);
	m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progMix, "A1"), S.A1);
	m_gl.glUniform1f(m_gl.glGetUniformLocation(m_progMix, "A2"), S.A2);
	m_gl.glUniform1i(m_gl.glGetUniformLocation(m_progMix, "u_color"), colorMode);
	m_gl.glUniform1i(m_gl.glGetUniformLocation(m_progMix, "u_ramp"), S.zRamp);
	m_gl.glUniform1i(m_gl.glGetUniformLocation(m_progMix, "u_bg"), S.background);
	quad();
	m_gl.glUseProgram(0);
	for (int u = 5; u >= 0; --u)
	{
		m_gl.glActiveTexture(GLenum(GL_TEXTURE0 + u));
		m_gl.glBindTexture(GL_TEXTURE_2D, 0);
	}

	glCheck("5. zloženie farieb");
	// ---- 6. polylines and objects (meshes: cylinders, boxes...) on top
	if (!polylines.empty() || !meshes.empty())
	{
		m_gl.glMatrixMode(GL_PROJECTION);
		m_gl.glLoadMatrixd(proj);
		m_gl.glMatrixMode(GL_MODELVIEW);
		m_gl.glLoadMatrixd(view);
		for (ccPolyline* pl : polylines)
		{
			if (pl->is2DMode() || pl->size() < 2)
				continue;
			const ccColor::Rgb c = pl->getColor();
			m_gl.glColor3ub(c.r, c.g, c.b);
			m_gl.glLineWidth(std::max(1.0f, float(pl->getWidth())));
			m_gl.glBegin(pl->isClosed() ? GL_LINE_LOOP : GL_LINE_STRIP);
			for (unsigned i = 0; i < pl->size(); ++i)
			{
				const CCVector3* P = pl->getPoint(i);
				m_gl.glVertex3f(P->x, P->y, P->z);
			}
			m_gl.glEnd();
		}
		// meshes: translucent faces + outline in the object's colour
		m_gl.glEnable(GL_BLEND);
		m_gl.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
		for (ccGenericMesh* m : meshes)
		{
			const unsigned nt = m->size();
			if (nt == 0 || nt > 200000)
				continue;
			ccColor::Rgb c(0, 200, 255);
			if (m->isColorOverridden())
				c = ccColor::Rgb(m->getTempColor().r, m->getTempColor().g, m->getTempColor().b);
			else if (m->hasColors() && m->getAssociatedCloud() && m->getAssociatedCloud()->size())
				c = m->getAssociatedCloud()->getPointColor(0);
			for (int pass = 0; pass < 2; ++pass)
			{
				m_gl.glColor4ub(c.r, c.g, c.b, pass == 0 ? 70 : 230);
				m_gl.glLineWidth(1.0f);
				for (unsigned t = 0; t < nt; ++t)
				{
					CCVector3 A, B, C;
					m->getTriangleVertices(t, A, B, C);
					m_gl.glBegin(pass == 0 ? GL_TRIANGLES : GL_LINE_LOOP);
					m_gl.glVertex3f(A.x, A.y, A.z);
					m_gl.glVertex3f(B.x, B.y, B.z);
					m_gl.glVertex3f(C.x, C.y, C.z);
					m_gl.glEnd();
				}
			}
		}
		m_gl.glDisable(GL_BLEND);
	}
	glCheck("6. polylínie a objekty navrch");
	m_out->stop();
	restore();
	glCheck("koniec (obnovenie stavu)");
}
