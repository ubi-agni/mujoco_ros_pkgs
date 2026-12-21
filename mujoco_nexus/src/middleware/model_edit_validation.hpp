#pragma once

// Private to src/middleware: the validation rules shared by the model-edit queue (middleware_core.cpp) and the
// state-edit planners (middleware_core_state_edits.cpp).

#include <mujoco_nexus/middleware/middleware_core.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace mujoco_nexus::middleware::detail {

template <typename Array>
bool AllFinite(const Array &values)
{
	return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

inline double QuatNorm(const std::array<double, 4> &q)
{
	return std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
}

/// Empty string when valid, otherwise the first offender. Reads only; the batch is all-or-nothing.
std::string ValidateModelEditBatch(const mjModel &model, const ModelEditBatch &batch);

} // namespace mujoco_nexus::middleware::detail
