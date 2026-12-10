#pragma once

#include <mujoco/mujoco.h>

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <functional>
#include <string>
#include <vector>

namespace mujoco_nexus::ros::python {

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

/// Runs `body` with Studio's live model and data on the physics thread, which a hold keeps parked; `edits_model`
/// marks model values as changed.
using EditFn = std::function<void(const std::function<void(mjModel *, mjData *)> &body, bool edits_model)>;

/// A write checked later: given the live model and data it validates the value and returns the store that applies
/// it, so a caller can check every staged write before it applies any.
using StagedWrite = std::function<std::function<void()>(const mjModel *, const mjData *)>;

/// Names readable from a view, in MuJoCo's declaration order (a model view also lists `opt` and `stat`).
std::vector<std::string> ViewFieldNames(ViewKind kind);

/// Reads one field of the live struct. The value is read under the physics hold and copied out, so nothing
/// returned aliases memory a model swap can free; arrays are read-only. The GIL is released while waiting for
/// Studio. Throws py::attribute_error for an unknown field and NotImplementedError for a field not exposed yet.
py::object ReadViewField(ViewKind kind, const std::string &name, const BorrowFn &borrow);

/// Stores `value` into one field of the live struct, on the physics thread through `edit`. The whole value is checked
/// first (writable field, exact shape, finite numbers, integers in range), so a rejected write changes nothing.
/// Throws std::runtime_error for a field MuJoCo derives, std::invalid_argument for a bad value, py::attribute_error
/// and NotImplementedError like ReadViewField.
void WriteViewField(ViewKind kind, const std::string &name, const py::object &value, const EditFn &edit);

/// Parses and checks `value` like WriteViewField but writes nothing: the result validates against the live
/// struct (`prepare`) and then stores. Same exceptions as WriteViewField for what can be known without a model.
StagedWrite StageViewWrite(ViewKind kind, const std::string &name, const py::object &value);

} // namespace mujoco_nexus::ros::python
