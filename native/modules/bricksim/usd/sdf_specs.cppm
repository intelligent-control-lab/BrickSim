export module bricksim.usd.sdf_specs;

import std;
import bricksim.utils.conversions;
import bricksim.vendor;

namespace bricksim {

template <class T>
concept SdfAttrTypeGf = pxr::GfIsGfVec<T>::value || pxr::GfIsGfQuat<T>::value ||
                        pxr::GfIsGfMatrix<T>::value;

template <class T>
pxr::SdfAttributeSpecHandle
_SetAttr(const pxr::SdfPrimSpecHandle &owner, const pxr::TfToken &name,
         const T &defaultValue, const pxr::TfToken &role = {},
         pxr::SdfVariability variability = pxr::SdfVariabilityVarying,
         bool custom = false) {
	pxr::VtValue vt(defaultValue);
	pxr::SdfPath attr_path = owner->GetPath().AppendProperty(name);
	auto attr = owner->GetAttributeAtPath(attr_path);
	if (!attr) {
		attr = pxr::SdfAttributeSpec::New(
		    owner, name, pxr::SdfSchema::GetInstance().FindType(vt, role),
		    variability, custom);
	}
	// OpenUSD registers Vt casts between vector precisions but not scalar
	// quaternion precisions; match an existing quaternion attribute explicitly.
	if constexpr (pxr::GfIsGfQuat<T>::value) {
		if (attr && attr->GetValueType() != vt.GetType()) {
			auto type_name = attr->GetTypeName();
			if (type_name == pxr::SdfValueTypeNames->Quatf) {
				vt = pxr::VtValue{pxr::GfQuatf{defaultValue}};
			} else if (type_name == pxr::SdfValueTypeNames->Quath) {
				vt = pxr::VtValue{pxr::GfQuath{defaultValue}};
			} else if (type_name == pxr::SdfValueTypeNames->Quatd) {
				vt = pxr::VtValue{pxr::GfQuatd{defaultValue}};
			}
		}
	}
	if (!attr || !attr->SetDefaultValue(vt)) {
		throw std::runtime_error{
		    std::format("SetAttr: failed to author default value at <{}>",
		                attr_path.GetText())};
	}
	return attr;
}

export template <class T, typename... Args>
pxr::SdfAttributeSpecHandle SetAttr(const pxr::SdfPrimSpecHandle &owner,
                                    const pxr::TfToken &name,
                                    const T &defaultValue, Args &&...args) {
	return _SetAttr<T>(owner, name, defaultValue, std::forward<Args>(args)...);
}

export template <SdfAttrTypeGf T, class V, typename... Args>
    requires as_convertible<T, V>
pxr::SdfAttributeSpecHandle SetAttr(const pxr::SdfPrimSpecHandle &owner,
                                    const pxr::TfToken &name, V &&gfLike,
                                    Args &&...args) {
	return _SetAttr<T>(owner, name, as<T>(std::forward<V>(gfLike)),
	                   std::forward<Args>(args)...);
}

export template <SdfAttrTypeGf T, class U, typename... Args>
    requires as_convertible<T, std::initializer_list<U>>
pxr::SdfAttributeSpecHandle
SetAttr(const pxr::SdfPrimSpecHandle &owner, const pxr::TfToken &name,
        std::initializer_list<U> &&ilist, Args &&...args) {
	return _SetAttr<T>(owner, name, as<T>(ilist), std::forward<Args>(args)...);
}

// SetInfo for SdfSpec
export template <class T>
void SetInfo(const pxr::SdfSpecHandle &spec, const pxr::TfToken &key,
             const T &value) {
	spec->SetInfo(key, pxr::VtValue(value));
}

export pxr::SdfRelationshipSpecHandle
SetRelationship(const pxr::SdfPrimSpecHandle &owner, const pxr::TfToken &key,
                pxr::SdfPath target) {
	auto rel =
	    owner->GetRelationshipAtPath(owner->GetPath().AppendProperty(key));
	if (!rel) {
		rel = pxr::SdfRelationshipSpec::New(owner, key);
	}
	// Author exactly one target and override weaker list-edit opinions.
	auto targets = rel->GetTargetPathList();
	targets.ClearEditsAndMakeExplicit();
	targets.Append(target);
	return rel;
}

// XformOp names
export const pxr::TfToken xformOpTranslate("xformOp:translate");
export const pxr::TfToken xformOpOrient("xformOp:orient");
export const pxr::TfToken xformOpScale("xformOp:scale");

} // namespace bricksim
