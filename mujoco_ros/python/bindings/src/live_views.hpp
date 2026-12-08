#pragma once

#include <mujoco/mujoco.h>

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <functional>
#include <string>
#include <vector>

namespace mujoco_ros::python {

namespace py = pybind11;

enum class ViewKind
{
	kModel,
	kData,
	kOption,
	kStatistic
};

/// Runs `body` with Studio's live model and data while the physics thread is held; throws when none is bound.
using BorrowFn = std::function<void(const std::function<void(const mjModel *, const mjData *)> &body)>;

/// Names readable from a view, in MuJoCo's declaration order (a model view also lists `opt` and `stat`).
std::vector<std::string> ViewFieldNames(ViewKind kind);

/// Reads one field of the live struct. The value is read under the physics hold and copied out, so nothing
/// returned aliases memory a model swap can free; arrays are read-only. The GIL is released while waiting for
/// Studio. Throws py::attribute_error for an unknown field and NotImplementedError for a field not exposed yet.
py::object ReadViewField(ViewKind kind, const std::string &name, const BorrowFn &borrow);

} // namespace mujoco_ros::python
