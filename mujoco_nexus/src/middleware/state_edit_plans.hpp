#pragma once

// Private to src/middleware: the pure half of a state edit. A planner reads the model, validates the request and
// returns what the physics thread must apply; it never mutates anything, so tests call it with a bare mjModel.

#include <mujoco_nexus/middleware/middleware_core.hpp>

#include <functional>

namespace mujoco_nexus::middleware::detail {

struct BodyPlan
{
	ModelEditBatch batch;
	bool writes_data = false;
};

struct GeomPlan
{
	ModelEditBatch batch;
	/// Empty when the request changes no type or size.
	std::function<void(mjSpec &)> spec_edit;
};

struct EqPlan
{
	/// Empty when no element changes.
	std::function<void(mjSpec &)> spec_edit;
	bool writes_values = false;
};

/// Throws std::invalid_argument for an unknown body, a missing free joint, non-finite values or an empty request.
BodyPlan PlanBodyState(const mjModel &model, const BodyStateEdit &edit);

/// Throws std::invalid_argument for an unknown geom, a non-primitive type or size, non-finite values or an empty
/// request.
GeomPlan PlanGeomProperties(const mjModel &model, const GeomPropertiesEdit &edit);

/// Throws std::invalid_argument for an unknown or unsupported constraint, a type mismatch or non-finite values.
EqPlan PlanEqConstraint(const mjModel &model, const EqConstraintEdit &edit);

} // namespace mujoco_nexus::middleware::detail
