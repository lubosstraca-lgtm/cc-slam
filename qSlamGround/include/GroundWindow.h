#pragma once
// Windows of the SLAM ground plugin in the corner of the 3D view (slamkit/cc/RunWindow.h): terrain
// classification and terrain model from a classified cloud.

#include "GroundCore.h"
#include "RunWindow.h"
#include "TerrainLayers.h"

#include <QString>

#include <functional>
#include <set>
#include <vector>

class QCheckBox;
class QFormLayout;
class QLabel;
class QLineEdit;
class QSpinBox;
class QToolButton;

//! what to make of the terrain model
struct DtmOutput
{
	bool mesh = false;         //!< mesh in CloudCompare
	bool files = false;        //!< files below
	QString base;              //!< path without extension
	bool dxf = true, xml = true, asc = false;
	double step = 1.0;         //!< (m) grid of the exported model
	double maxDist = 1.0;      //!< (m) max. distance of a node from measured terrain
	double contour = 0.5;      //!< (m) contour interval, 0 = none
	int majorEvery = 5;
	bool spots = true;
	double spotSpacing = 5.0;  //!< (m)
	bool tin = false;          //!< 3DFACE in the DXF
};

//! "write to a file": check box and the path below it; checked without a path it asks for one
class FileChoice : public QWidget
{
public:
	FileChoice(const QString& text, const QString& caption, const QString& filter, const QString& tip, std::function<void()> changed);
	bool isOn() const;
	QString path() const;
	void set(bool on, const QString& path);
	void setText(const QString& text);

private:
	void browse();

	QCheckBox* m_on = nullptr;
	QWidget* m_row = nullptr;
	QLineEdit* m_path = nullptr;
	QString m_caption, m_filter;
	std::function<void()> m_changed;
};

//! terrain model outputs of both windows: what to make (in the window), how (in the settings)
class DtmChoice
{
public:
	DtmChoice(const QString& settingsGroup, bool meshDefault);
	QWidget* outputs(std::function<void()> changed);
	void addDetails(QFormLayout* page);
	DtmOutput options() const;
	//! what is missing to write the files, empty = nothing
	QString missing() const;
	//! "mesh, súbory"
	QString summary() const;
	//! shows only the choices of what is switched on
	void updateRows();
	//! defaults: only the details
	void load(bool defaults);
	void save() const;
	void filesOff();

private:
	QString m_group;
	bool m_meshDefault;
	QCheckBox* m_mesh = nullptr;
	FileChoice* m_files = nullptr;
	QCheckBox *m_dxf = nullptr, *m_xml = nullptr, *m_asc = nullptr, *m_spots = nullptr, *m_tin = nullptr;
	QDoubleSpinBox *m_step = nullptr, *m_maxDist = nullptr, *m_contour = nullptr, *m_spotSpacing = nullptr;
	QSpinBox* m_major = nullptr;
	QWidget *m_formats = nullptr, *m_grid = nullptr; //!< rows shown with what they belong to
};

enum GroundMethod
{
	METHOD_SURFACE = 0, //!< lowest surface + window filter (GroundCore)
	METHOD_LAYERS = 1,  //!< terrain from layers (TerrainLayers), new
	METHOD_TREESEG = 2  //!< the terrain of TreeSeg (shared code)
};

struct GroundSettings
{
	int method = METHOD_SURFACE;
	groundcore::Params p;
	QString preset;
	// points left out (noise classes in the field Classification)
	bool excludeNoise = true;
	std::set<int> noiseClasses{7, 18};
	ccPointCloud* trajectory = nullptr;
	// terrain from another cloud
	ccPointCloud* external = nullptr;
	QString extField;          //!< empty: all points of the cloud
	int extClass = 2;
	bool extAlign = true;
	bool extReplace = false;
	// outputs
	bool writeHag = true;
	bool writeSnGround = false; //!< fields "SN Ground" / "SN HAG" for older builds of SLAM normals
	QString savePath;           //!< classified cloud (LAS / LAZ / BIN ...), empty = no
	DtmOutput dtm;
};

class GroundWindow : public slamkit::win::RunWindow
{
public:
	explicit GroundWindow(ccMainAppInterface* app);

	//! the calculation of the plugin: returns the text to show
	std::function<QString(const std::vector<ccPointCloud*>&, const GroundSettings&)> classify;

	//! preset values (also used by the command line)
	static bool presetParams(const QString& name, groundcore::Params& p);
	static QStringList presetNames();
	//! method a preset belongs to (-1: any, the chosen one stays)
	static int presetMethod(const QString& name);
	//! the parameters of the window for the method "layers" (its grid and filter window are fixed)
	static terrainlayers::Params layerParams(const groundcore::Params& p);

protected:
	void cloudsSet(const std::vector<ccPointCloud*>& clouds, bool other) override;
	void refreshLists() override;
	void updateInfo() override;
	bool inputClosed() const override;
	QString runNow(const std::vector<ccPointCloud*>& clouds) override;
	void loadSettings(bool defaults) override;
	void saveSettings() const override;
	void openSettings() override;

private:
	int method() const;
	void setMethod(int method);
	void applyPreset(int index);
	void markCustom();
	void applyProfile(int profile);
	void updateMethod();
	void fillExtFields();
	ccPointCloud* external() const;
	GroundSettings settings() const;

	bool m_loading = false;
	bool m_allNormals = true;
	// ---- in the window
	QComboBox* m_preset = nullptr;
	QToolButton* m_methods[3] = {nullptr, nullptr, nullptr};
	slamkit::win::TrajectoryCombo* m_traj = nullptr;
	slamkit::win::Section* m_outputs = nullptr;
	DtmChoice m_dtm;
	FileChoice* m_save = nullptr;
	// ---- settings
	QComboBox* m_profile = nullptr;
	QDoubleSpinBox *m_cell = nullptr, *m_window = nullptr, *m_step = nullptr, *m_drop = nullptr, *m_tol = nullptr, *m_below = nullptr,
	               *m_slope = nullptr, *m_minArea = nullptr, *m_coarse = nullptr;
	QCheckBox *m_useN = nullptr, *m_refine = nullptr, *m_anchors = nullptr, *m_second = nullptr;
	QCheckBox* m_noise = nullptr;
	QLineEdit* m_noiseClasses = nullptr;
	QCheckBox *m_hag = nullptr, *m_snGround = nullptr;
	QCheckBox* m_ext = nullptr;
	QComboBox *m_extCloud = nullptr, *m_extField = nullptr;
	QSpinBox* m_extClass = nullptr;
	QCheckBox *m_extAlign = nullptr, *m_extReplace = nullptr;
};

struct ModelSettings
{
	QString field;
	int value = 2;
	double cell = 0.25;
	double maxGap = 2.0;
	DtmOutput dtm;
};

//! terrain model from an already classified cloud (e.g. after manual edits)
class ModelWindow : public slamkit::win::RunWindow
{
public:
	explicit ModelWindow(ccMainAppInterface* app);

	std::function<QString(const std::vector<ccPointCloud*>&, const ModelSettings&)> make;

protected:
	void cloudsSet(const std::vector<ccPointCloud*>& clouds, bool other) override;
	void refreshLists() override {}
	void updateInfo() override;
	QString runNow(const std::vector<ccPointCloud*>& clouds) override;
	void loadSettings(bool defaults) override;
	void saveSettings() const override;

private:
	QComboBox* m_field = nullptr;
	QSpinBox* m_value = nullptr;
	QDoubleSpinBox *m_cell = nullptr, *m_gap = nullptr;
	DtmChoice m_dtm;
};
