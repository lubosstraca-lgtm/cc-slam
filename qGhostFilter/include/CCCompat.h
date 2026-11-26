#pragma once
// differences between CloudCompare 2.14.alpha (Qt 5) and 2.14.beta (Qt 6) used by the plugin

#include <ccPointCloud.h>
#include <ccScalarField.h>

#include <memory>
#include <string>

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

//! scalar field by name (nullptr if missing)
inline CCCoreLib::ScalarField* sfByName(ccPointCloud* pc, const std::string& name)
{
	const int idx = pc->getScalarFieldIndexByName(name);
	return idx >= 0 ? rawPtr(pc->getScalarField(idx)) : nullptr;
}

//! adds a scalar field of n values given by value(i); returns its index (or -1)
template <class Fn>
inline int addScalarFieldFn(ccPointCloud* pc, const std::string& name, size_t n, Fn value)
{
#ifdef GHOST_CC_SHARED_SF
	auto sf = std::make_shared<ccScalarField>(name);
	if (!sf->resizeSafe(n))
		return -1;
	for (size_t i = 0; i < n; ++i)
		sf->setValue(i, ScalarType(value(i)));
	sf->computeMinAndMax();
	return pc->addScalarField(sf);
#else
	auto* sf = new ccScalarField(name.c_str());
	if (!sf->resizeSafe(n))
	{
		sf->release();
		return -1;
	}
	for (size_t i = 0; i < n; ++i)
		sf->setValue(i, ScalarType(value(i)));
	sf->computeMinAndMax();
	const int idx = pc->addScalarField(sf);
	if (idx < 0)
		sf->release();
	return idx;
#endif
}

} // namespace cccompat
