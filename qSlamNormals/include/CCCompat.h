#pragma once
// differences between CloudCompare 2.14.alpha (Qt 5) and 2.14.beta (Qt 6) used by the plugin

#include <ccPointCloud.h>
#include <ccScalarField.h>

#include <memory>
#include <string>
#include <vector>

namespace cccompat
{

// 2.14.beta holds scalar fields in shared pointers, 2.14.alpha in raw pointers
inline CCCoreLib::ScalarField* rawPtr(CCCoreLib::ScalarField* p)
{
	return p;
}
template <class T> inline T* rawPtr(const std::shared_ptr<T>& p)
{
	return p.get();
}

//! replaces / adds a scalar field filled with `values`; returns its index (or -1) and the field
inline int setScalarField(ccPointCloud* pc, const std::string& name, const std::vector<float>& values, ccScalarField** created = nullptr)
{
	const int old = pc->getScalarFieldIndexByName(name);
	if (old >= 0)
		pc->deleteScalarField(old);
#ifdef SLAMNRM_CC_SHARED_SF
	auto sf = std::make_shared<ccScalarField>(name);
	if (!sf->resizeSafe(values.size()))
		return -1;
	for (size_t i = 0; i < values.size(); ++i)
		sf->setValue(i, ScalarType(values[i]));
	sf->computeMinAndMax();
	if (created)
		*created = sf.get();
	return pc->addScalarField(sf);
#else
	auto* sf = new ccScalarField(name.c_str());
	if (!sf->resizeSafe(values.size()))
	{
		sf->release();
		return -1;
	}
	for (size_t i = 0; i < values.size(); ++i)
		sf->setValue(i, ScalarType(values[i]));
	sf->computeMinAndMax();
	const int idx = pc->addScalarField(sf);
	if (idx < 0)
		sf->release();
	else if (created)
		*created = sf;
	return idx;
#endif
}

} // namespace cccompat
