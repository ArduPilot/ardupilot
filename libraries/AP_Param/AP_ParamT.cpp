/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "AP_Param.h"
#include <AP_Math/AP_Math.h>

// Param type template functions

#if AP_PARAM_DEFAULTS_ENABLED
// defaults are compared against the generic signed view of the value,
// so unsigned types register the signed value of the same size
template<typename T>
static float default_as_float(const T &v) { return (float)v; }
static float default_as_float(const uint8_t &v) { return (float)(int8_t)v; }
static float default_as_float(const uint16_t &v) { return (float)(int16_t)v; }
static float default_as_float(const uint32_t &v) { return (float)(int32_t)v; }
#endif

// set a parameter that is, or may be, an ENABLE param.  Only a change
// to or from zero hides or shows parameters, so only that costs a
// recount.  The value is set before the count is invalidated so that
// another thread can't count using the old value and have the result
// taken as current.
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_enable(const T &v) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
    const bool visibility_changed = (v == 0) != (_value == 0);
#pragma GCC diagnostic pop
    _value = v;
    if (visibility_changed) {
        invalidate_count();
    }
}

// Sets if the parameter is unconfigured
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_default(const T &v) {
#if AP_PARAM_DEFAULTS_ENABLED
    add_default(this, default_as_float(v));
#endif
    if (!configured()) {
        set_enable(v);
    }
}

// Sets parameter and default
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_default(const T &v) {
#if AP_PARAM_DEFAULTS_ENABLED
    add_default(this, default_as_float(v));
#endif
    set(v);
}

// Value setter - set value, tell GCS
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_notify(const T &v) {
// We do want to compare each value, even floats, since it being the same here
// is the result of previously setting it.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
    if (v != _value) {
#pragma GCC diagnostic pop
        set(v);
        notify();
    }
}

// Combined set and save
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_save(const T &v) {
    bool force = fabsf((float)(_value - v)) < FLT_EPSILON;
    set(v);
    save(force);
}

// Combined set and save, but only does the save if the value if
// different from the current ram value, thus saving us a
// scan(). This should only be used where we have not set() the
// value separately, as otherwise the value in EEPROM won't be
// updated correctly.
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_save_ifchanged(const T &v) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
    if (v == _value) {
#pragma GCC diagnostic pop
        return;
    }
    set(v);
    save(true);
}

// AP_ParamTBase types can implement AP_Param::cast_to_float
template<typename T, ap_var_type PT>
float AP_ParamTBase<T, PT>::cast_to_float(void) const {
    return (float)_value;
}

template class AP_ParamTBase<float, AP_PARAM_FLOAT>;
template class AP_ParamTBase<int8_t, AP_PARAM_INT8>;
template class AP_ParamTBase<int16_t, AP_PARAM_INT16>;
template class AP_ParamTBase<int32_t, AP_PARAM_INT32>;
template class AP_ParamTBase<uint8_t, AP_PARAM_INT8>;
template class AP_ParamTBase<uint16_t, AP_PARAM_INT16>;
template class AP_ParamTBase<uint32_t, AP_PARAM_INT32>;

// Value setter - set value, tell GCS
template<typename T, ap_var_type PT>
void AP_ParamV<T, PT>::set_and_notify(const T &v) {
    if (v != _value) {
        set(v);
        notify();
    }
}

    /// Combined set and save
template<typename T, ap_var_type PT>
void AP_ParamV<T, PT>::set_and_save(const T &v) {
    bool force = (_value != v);
    set(v);
    save(force);
}

// Combined set and save, but only does the save if the value is
// different from the current ram value, thus saving us a
// scan(). This should only be used where we have not set() the
// value separately, as otherwise the value in EEPROM won't be
// updated correctly.
template<typename T, ap_var_type PT>
void AP_ParamV<T, PT>::set_and_save_ifchanged(const T &v) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
    if (_value == v) {
#pragma GCC diagnostic pop
        return;
    }
    set(v);
    save(true);
}

template class AP_ParamV<Vector3f, AP_PARAM_VECTOR3F>;
