#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/runtime_options.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

namespace mujoco_nexus {
namespace {

TEST(RuntimeOptions, StrongGenerationIdsAreNotInterchangeable)
{
	static_assert(!std::is_convertible_v<ModelGeneration, PluginGeneration>);
	static_assert(!std::is_convertible_v<PluginGeneration, FrameGeneration>);
	static_assert(!std::is_convertible_v<FrameGeneration, OptionsEpoch>);
	EXPECT_EQ(ModelGeneration(17).value(), 17u);
	EXPECT_EQ(PluginGeneration(23).value(), 23u);
	EXPECT_EQ(FrameGeneration(29).value(), 29u);
	EXPECT_EQ(OptionsEpoch(31).value(), 31u);
}

TEST(RuntimeOptions, ReadsAndWritesEveryNamedField)
{
	mjOption option;
	mj_defaultOption(&option);
	RuntimeOptionsSnapshot expected;
	expected.integrator            = 3;
	expected.cone                  = 0;
	expected.jacobian              = 1;
	expected.solver                = 2;
	expected.disableactuator       = 0x5;
	expected.timestep              = 0.002;
	expected.iterations            = 50;
	expected.tolerance             = 2e-8;
	expected.ls_iterations         = 7;
	expected.ls_tolerance          = 3e-4;
	expected.noslip_iterations     = 4;
	expected.noslip_tolerance      = 5e-5;
	expected.ccd_iterations        = 6;
	expected.ccd_tolerance         = 7e-6;
	expected.sdf_iterations        = 8;
	expected.sdf_initpoints        = 9;
	expected.density               = 1.2;
	expected.viscosity             = 0.3;
	expected.impratio              = 1.4;
	expected.margin                = 0.005;
	expected.gravity               = { 1.0, 2.0, 3.0 };
	expected.wind                  = { 4.0, 5.0, 6.0 };
	expected.magnetic              = { 7.0, 8.0, 9.0 };
	expected.solimp                = { 0.1, 0.9, 0.01, 0.5, 2.0 };
	expected.solref                = { 0.02, 1.0 };
	expected.friction              = { 0.1, 0.2, 0.3, 0.4, 0.5 };
	expected.constraint_disabled   = true;
	expected.equality_disabled     = true;
	expected.frictionloss_disabled = true;
	expected.limit_disabled        = true;
	expected.contact_disabled      = true;
	expected.passive_disabled      = true;
	expected.gravity_disabled      = true;
	expected.clampctrl_disabled    = true;
	expected.warmstart_disabled    = true;
	expected.filterparent_disabled = true;
	expected.actuation_disabled    = true;
	expected.refsafe_disabled      = true;
	expected.sensor_disabled       = true;
	expected.midphase_disabled     = true;
	expected.eulerdamp_disabled    = true;
	expected.override_contacts     = true;
	expected.energy                = true;
	expected.fwd_inv               = true;
	expected.inv_discrete          = true;
	expected.multiccd              = false;
	expected.island                = false;

	ASSERT_TRUE(ValidateRuntimeOptions(expected).ok());
	WriteRuntimeOptions(expected, option);
	EXPECT_EQ(ReadRuntimeOptions(option), expected);
}

TEST(RuntimeOptions, WriteKeepsFlagsThatAreNotModeled)
{
	mjOption option;
	mj_defaultOption(&option);
	const int unmodeled_disable = mjDSBL_AUTORESET | mjDSBL_NATIVECCD;
	const int unmodeled_enable  = mjENBL_SLEEP | mjENBL_DIAGEXACT | mjENBL_IPC;
	option.disableflags |= unmodeled_disable;
	option.enableflags |= unmodeled_enable;

	RuntimeOptionsSnapshot snapshot = ReadRuntimeOptions(option);
	snapshot.energy                 = true;
	snapshot.gravity_disabled       = true;
	WriteRuntimeOptions(snapshot, option);

	EXPECT_EQ(option.disableflags & unmodeled_disable, unmodeled_disable);
	EXPECT_EQ(option.enableflags & unmodeled_enable, unmodeled_enable);
	EXPECT_TRUE(option.enableflags & mjENBL_ENERGY);
	EXPECT_TRUE(option.disableflags & mjDSBL_GRAVITY);

	snapshot.energy           = false;
	snapshot.gravity_disabled = false;
	WriteRuntimeOptions(snapshot, option);
	EXPECT_FALSE(option.enableflags & mjENBL_ENERGY);
	EXPECT_FALSE(option.disableflags & mjDSBL_GRAVITY);
	EXPECT_EQ(option.disableflags & unmodeled_disable, unmodeled_disable);
}

TEST(RuntimeOptions, WriteKeepsPartiallyDisabledPassiveForces)
{
	for (const int partial : { mjDSBL_SPRING, mjDSBL_DAMPER }) {
		mjOption option;
		mj_defaultOption(&option);
		option.disableflags |= partial;

		RuntimeOptionsSnapshot snapshot = ReadRuntimeOptions(option);
		EXPECT_FALSE(snapshot.passive_disabled);
		snapshot.timestep = 0.002;
		WriteRuntimeOptions(snapshot, option);
		EXPECT_EQ(option.disableflags & (mjDSBL_SPRING | mjDSBL_DAMPER), partial);

		snapshot.passive_disabled = true;
		WriteRuntimeOptions(snapshot, option);
		EXPECT_EQ(option.disableflags & (mjDSBL_SPRING | mjDSBL_DAMPER), mjDSBL_SPRING | mjDSBL_DAMPER);

		snapshot.passive_disabled = false;
		WriteRuntimeOptions(snapshot, option);
		EXPECT_EQ(option.disableflags & (mjDSBL_SPRING | mjDSBL_DAMPER), 0);
	}
}

TEST(RuntimeOptions, DisableActuatorRoundTripsThroughOption)
{
	mjOption option;
	mj_defaultOption(&option);
	option.disableactuator = 0b1010;
	auto snapshot          = ReadRuntimeOptions(option);
	EXPECT_EQ(snapshot.disableactuator, 0b1010);
	snapshot.disableactuator = 0b0101;
	WriteRuntimeOptions(snapshot, option);
	EXPECT_EQ(option.disableactuator, 0b0101);
}

TEST(RuntimeOptions, AcceptsEveryIntegratorUpToDiscrete)
{
	for (int integrator = mjINT_EULER; integrator <= mjINT_DISCRETE; ++integrator) {
		RuntimeOptionsSnapshot value;
		value.integrator = integrator;
		EXPECT_TRUE(ValidateRuntimeOptions(value).ok()) << "integrator " << integrator;
	}
}

TEST(RuntimeOptions, IslandingIsOnByDefaultAndOnlyDisabledOnRequest)
{
	mjOption option;
	mj_defaultOption(&option);
	EXPECT_TRUE(RuntimeOptionsSnapshot{}.island);
	EXPECT_TRUE(ReadRuntimeOptions(option).island);

	RuntimeOptionsSnapshot snapshot = ReadRuntimeOptions(option);
	WriteRuntimeOptions(snapshot, option);
	EXPECT_FALSE(option.disableflags & mjDSBL_ISLAND);

	snapshot.island = false;
	WriteRuntimeOptions(snapshot, option);
	EXPECT_TRUE(option.disableflags & mjDSBL_ISLAND);
	EXPECT_FALSE(ReadRuntimeOptions(option).island);
}

TEST(RuntimeOptions, MulticcdIsOnByDefaultAndOnlyDisabledOnRequest)
{
	mjOption option;
	mj_defaultOption(&option);
	EXPECT_TRUE(RuntimeOptionsSnapshot{}.multiccd);
	EXPECT_TRUE(ReadRuntimeOptions(option).multiccd);

	RuntimeOptionsSnapshot snapshot = ReadRuntimeOptions(option);
	WriteRuntimeOptions(snapshot, option);
	EXPECT_FALSE(option.disableflags & mjDSBL_MULTICCD);

	snapshot.multiccd = false;
	WriteRuntimeOptions(snapshot, option);
	EXPECT_TRUE(option.disableflags & mjDSBL_MULTICCD);
	EXPECT_FALSE(ReadRuntimeOptions(option).multiccd);
}

TEST(RuntimeOptions, PassiveDisabledCoversSpringAndDamperTogether)
{
	mjOption option;
	mj_defaultOption(&option);
	RuntimeOptionsSnapshot snapshot = ReadRuntimeOptions(option);
	snapshot.passive_disabled       = true;
	WriteRuntimeOptions(snapshot, option);
	EXPECT_EQ(option.disableflags, mjDSBL_SPRING | mjDSBL_DAMPER | 0);
	EXPECT_TRUE(ReadRuntimeOptions(option).passive_disabled);

	// A lone spring bit leaves damper forces active, so it is not "passive disabled".
	option.disableflags = mjDSBL_SPRING;
	EXPECT_FALSE(ReadRuntimeOptions(option).passive_disabled);
}

TEST(RuntimeOptions, InvalidPatchLeavesEveryEffectiveFieldUnchanged)
{
	mjOption option;
	mj_defaultOption(&option);
	const RuntimeOptionsSnapshot before = ReadRuntimeOptions(option);

	const std::vector<RuntimeOptionInput> input = {
		{ "timestep", 0.002 },
		{ "solimp", std::string("0.9 0.95 0.001 0.5 nan") },
	};
	const auto parsed = ParseRuntimeOptionsPatch(input);
	ASSERT_FALSE(parsed.ok());
	ASSERT_TRUE(parsed.error.has_value());
	EXPECT_EQ(parsed.error->field, "solimp");
	EXPECT_EQ(ReadRuntimeOptions(option), before);
}

TEST(RuntimeOptions, ParsesAllTransportKindsAndLegacyArrayNames)
{
	const auto parsed = ParseRuntimeOptionsPatch({
	    { "integrator", std::int64_t(2) },
	    { "timestep", 0.002 },
	    { "iterations", std::int64_t(50) },
	    { "gravity", std::string("1 2 3") },
	    { "disableactuator", std::int64_t(6) },
	    { "constraint_disabled", true },
	});
	ASSERT_TRUE(parsed.ok());
	ASSERT_TRUE(parsed.patch.has_value());
	RuntimeOptionsSnapshot base;
	const auto merged = MergeRuntimeOptions(base, *parsed.patch);
	EXPECT_EQ(merged.integrator, 2);
	EXPECT_DOUBLE_EQ(merged.timestep, 0.002);
	EXPECT_EQ(merged.iterations, 50);
	EXPECT_EQ(merged.disableactuator, 6);
	EXPECT_EQ(merged.gravity, (std::array<double, 3>{ 1, 2, 3 }));
	EXPECT_TRUE(merged.constraint_disabled);
}

TEST(RuntimeOptions, RejectsInvalidDomainsWithFieldSpecificErrors)
{
	const std::vector<std::pair<std::string, RuntimeOptionsSnapshot>> cases = {
		{ "integrator",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.integrator = mjINT_DISCRETE + 1;
		     return value;
		  }() },
		{ "cone",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.cone = 2;
		     return value;
		  }() },
		{ "jacobian",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.jacobian = 3;
		     return value;
		  }() },
		{ "solver",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.solver = 3;
		     return value;
		  }() },
		{ "disableactuator",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.disableactuator = -1;
		     return value;
		  }() },
		{ "iterations",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.iterations = 0;
		     return value;
		  }() },
		{ "tolerance",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.tolerance = -1.0;
		     return value;
		  }() },
		{ "ls_iterations",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.ls_iterations = 0;
		     return value;
		  }() },
		{ "ls_tolerance",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.ls_tolerance = -0.1;
		     return value;
		  }() },
		{ "noslip_iterations",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.noslip_iterations = -1;
		     return value;
		  }() },
		{ "noslip_tolerance",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.noslip_tolerance = -1.0;
		     return value;
		  }() },
		{ "ccd_iterations",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.ccd_iterations = 0;
		     return value;
		  }() },
		{ "ccd_tolerance",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.ccd_tolerance = -1.0;
		     return value;
		  }() },
		{ "sdf_iterations",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.sdf_iterations = 0;
		     return value;
		  }() },
		{ "sdf_initpoints",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.sdf_initpoints = 0;
		     return value;
		  }() },
		{ "density",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.density = -1.0;
		     return value;
		  }() },
		{ "viscosity",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.viscosity = -1.0;
		     return value;
		  }() },
		{ "impratio",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.impratio = -1.0;
		     return value;
		  }() },
		{ "margin",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.margin = -1.0;
		     return value;
		  }() },
		{ "gravity",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.gravity[1] = std::numeric_limits<double>::quiet_NaN();
		     return value;
		  }() },
		{ "solref",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.solref = { -0.02, 1.0 };
		     return value;
		  }() },
		{ "solimp",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.solimp[0] = 1.1;
		     return value;
		  }() },
		{ "friction",
		  [] {
		     RuntimeOptionsSnapshot value;
		     value.friction[0] = -0.1;
		     return value;
		  }() },
	};
	for (const auto &[field, value] : cases) {
		const auto result = ValidateRuntimeOptions(value);
		ASSERT_FALSE(result.ok()) << field;
		ASSERT_TRUE(result.error.has_value());
		EXPECT_EQ(result.error->field, field);
	}
}

TEST(RuntimeOptions, RejectsMalformedArrayLengthsAndNonFiniteScalars)
{
	for (const auto &input : std::vector<RuntimeOptionInput>{
	         { "gravity", std::string("0 0") },
	         { "wind", std::string("0 0 0 0") },
	         { "magnetic", std::string("0 0 nan") },
	         { "solimp", std::string("0.9 0.95 0.001 0.5") },
	         { "solref", std::string("0.02") },
	         { "friction", std::string("1 1 0.005 0.0001") },
	     }) {
		const auto result = ParseRuntimeOptionsPatch({ input });
		EXPECT_FALSE(result.ok());
		EXPECT_TRUE(result.error.has_value());
	}

	RuntimeOptionsSnapshot non_finite;
	non_finite.timestep   = std::numeric_limits<double>::infinity();
	const auto validation = ValidateRuntimeOptions(non_finite);
	EXPECT_FALSE(validation.ok());
	ASSERT_TRUE(validation.error.has_value());
	EXPECT_EQ(validation.error->field, "timestep");
}

TEST(RuntimeOptions, WriteRejectsInvalidCandidateBeforeMutatingOption)
{
	mjOption option;
	mj_defaultOption(&option);
	const mjOption before          = option;
	RuntimeOptionsSnapshot invalid = ReadRuntimeOptions(option);
	invalid.solref                 = { -0.02, 1.0 };

	EXPECT_THROW(WriteRuntimeOptions(invalid, option), std::invalid_argument);
	EXPECT_EQ(std::memcmp(&option, &before, sizeof(mjOption)), 0);
}

TEST(RuntimeOptions, RejectsUnknownFieldsAndWrongTransportTypes)
{
	for (const auto &input : std::vector<RuntimeOptionInput>{
	         { "not_an_option", true },
	         { "timestep", true },
	         { "gravity", 1.0 },
	         { "integrator", true },
	         { "iterations", true },
	         { "energy", 1.0 },
	         { "cone", std::numeric_limits<std::int64_t>::max() },
	         { "disableactuator", true },
	         { "disableactuator", 1.0 },
	     }) {
		const auto result = ParseRuntimeOptionsPatch({ input });
		EXPECT_FALSE(result.ok());
		EXPECT_TRUE(result.error.has_value());
	}
}

} // namespace
} // namespace mujoco_nexus
