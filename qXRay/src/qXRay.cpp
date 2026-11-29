#include "qXRay.h"
#include "ccXRayFilter.h"

qXRay::qXRay(QObject* parent)
    : QObject(parent)
    , ccGLPluginInterface(":/CC/plugin/qXRay/info.json")
{
}

ccGlFilter* qXRay::getFilter()
{
	return new ccXRayFilter;
}
