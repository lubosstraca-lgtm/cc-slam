#pragma once

#include <ccGLPluginInterface.h>

//! X-ray shader: Display > Shaders > X-ray
class qXRay : public QObject, public ccGLPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccGLPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qXRay" FILE "../info.json")

public:
	explicit qXRay(QObject* parent = nullptr);
	~qXRay() override = default;

	ccGlFilter* getFilter() override;
};
