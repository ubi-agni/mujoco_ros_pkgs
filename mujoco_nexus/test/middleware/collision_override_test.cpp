#include <gtest/gtest.h>

#include <mujoco_nexus/collision_override.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/plugin_host.hpp>

#include <mujoco/mujoco.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace mujoco_nexus {
namespace {

constexpr char kWorld[] = R"(
<mujoco model="contact_override">
  <option timestep="0.002"/>
  <worldbody>
    <body name="claimed_a" pos="0 0 0.05">
      <freejoint/>
      <geom name="claimed_a" type="sphere" size="0.05" mass="0.1"/>
    </body>
    <body name="claimed_b" pos="0.08 0 0.05">
      <freejoint/>
      <geom name="claimed_b" type="sphere" size="0.05" mass="0.1"/>
    </body>
    <body name="control_a" pos="1 0 0.05">
      <freejoint/>
      <geom name="control_a" type="sphere" size="0.05" mass="0.1"/>
    </body>
    <body name="control_b" pos="1.08 0 0.05">
      <freejoint/>
      <geom name="control_b" type="sphere" size="0.05" mass="0.1"/>
    </body>
  </worldbody>
  <contact>
    <pair name="claimed" geom1="claimed_a" geom2="claimed_b"/>
    <pair name="control" geom1="control_a" geom2="control_b"/>
  </contact>
</mujoco>
)";

struct LoadedModel
{
	mjModel *model = nullptr;
	mjData *data   = nullptr;
	~LoadedModel()
	{
		mj_deleteData(data);
		mj_deleteModel(model);
	}
};

LoadedModel CompileWorld()
{
	char error[512] = {};
	LoadedModel loaded;
	mjSpec *spec = mj_parseXMLString(kWorld, nullptr, error, sizeof(error));
	EXPECT_NE(spec, nullptr) << error;
	loaded.model = mj_compile(spec, nullptr);
	EXPECT_NE(loaded.model, nullptr);
	mj_deleteSpec(spec);
	loaded.data = mj_makeData(loaded.model);
	EXPECT_NE(loaded.data, nullptr);
	return loaded;
}

int CountNativeContacts(const mjModel *model, const mjData *data, int g1, int g2)
{
	int count = 0;
	for (int i = 0; i < data->ncon; ++i) {
		const int a = data->contact[i].geom[0];
		const int b = data->contact[i].geom[1];
		if ((a == g1 && b == g2) || (a == g2 && b == g1)) {
			++count;
		}
	}
	(void)model;
	return count;
}

class SuppressClaimedPair final : public IGeomPairConsumer
{
public:
	explicit SuppressClaimedPair(int claimed_a, int claimed_b) : claimed_a_(claimed_a), claimed_b_(claimed_b) {}

	bool CanSuppress() const noexcept override { return true; }

	PairDisposition OnGeomPair(const mjModel *model, mjData *data, int g1, int g2, mjtNum) override
	{
		++calls_;
		orders_.push_back({ g1, g2 });
		// Reentrant distance query must still see the stock collider (not a false zero).
		mjtNum dist = mj_geomDistance(model, data, g1, g2, /*distmax=*/1.0, nullptr);
		EXPECT_GT(dist, -1.0);
		last_distance_ = dist;
		if ((g1 == claimed_a_ && g2 == claimed_b_) || (g1 == claimed_b_ && g2 == claimed_a_)) {
			++claimed_calls_;
			return PairDisposition::Suppress;
		}
		++native_calls_;
		return PairDisposition::Native;
	}

	int calls_            = 0;
	int claimed_calls_    = 0;
	int native_calls_     = 0;
	mjtNum last_distance_ = 0;
	std::vector<std::pair<int, int>> orders_;

private:
	int claimed_a_;
	int claimed_b_;
};

class SensingOnly final : public IGeomPairConsumer
{
public:
	bool CanSuppress() const noexcept override { return false; }
	PairDisposition OnGeomPair(const mjModel *, mjData *, int, int, mjtNum) override
	{
		++calls_;
		return PairDisposition::Native;
	}
	int calls_ = 0;
};

class SuppressAdapter final : public IPluginAdapter
{
public:
	explicit SuppressAdapter(IGeomPairConsumer &consumer) : consumer_(consumer) {}
	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *, mjData *, std::string &) override { return true; }
	void Control(const mjModel *, mjData *) override {}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	PluginStat Statistics() const override
	{
		PluginStat s;
		s.name = name_;
		s.type = type_;
		return s;
	}
	IGeomPairConsumer *GeomPairConsumer() noexcept override { return &consumer_; }

private:
	IGeomPairConsumer &consumer_;
	std::string name_ = "suppress";
	std::string type_ = "test/Suppress";
};

class SuppressFactory final : public IPluginAdapterFactory
{
public:
	explicit SuppressFactory(IGeomPairConsumer &consumer) : consumer_(consumer) {}
	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<IPluginAdapter>> out;
		out.push_back(std::make_unique<SuppressAdapter>(consumer_));
		return out;
	}

private:
	IGeomPairConsumer &consumer_;
};

TEST(CollisionOverride, SuppressesClaimedPairLeavesControlNative)
{
	auto loaded = CompileWorld();
	ASSERT_NE(loaded.model, nullptr);
	loaded.model->opt.enableflags &= ~mjENBL_SPECULATIVE;

	const int claimed_a = mj_name2id(loaded.model, mjOBJ_GEOM, "claimed_a");
	const int claimed_b = mj_name2id(loaded.model, mjOBJ_GEOM, "claimed_b");
	const int control_a = mj_name2id(loaded.model, mjOBJ_GEOM, "control_a");
	const int control_b = mj_name2id(loaded.model, mjOBJ_GEOM, "control_b");
	ASSERT_GE(claimed_a, 0);
	ASSERT_GE(claimed_b, 0);
	ASSERT_GE(control_a, 0);
	ASSERT_GE(control_b, 0);

	SuppressClaimedPair consumer(claimed_a, claimed_b);
	CollisionArm arm;
	arm.consumer     = &consumer;
	arm.can_suppress = true;
	CollisionOverride::Arm(&arm);

	mj_forward(loaded.model, loaded.data);

	EXPECT_GE(consumer.claimed_calls_, 1);
	EXPECT_GE(consumer.native_calls_, 1);
	EXPECT_EQ(CountNativeContacts(loaded.model, loaded.data, claimed_a, claimed_b), 0);
	EXPECT_GE(CountNativeContacts(loaded.model, loaded.data, control_a, control_b), 1);

	CollisionOverride::Disarm();
}

TEST(CollisionOverride, SuppressesOrdinaryPairsWithoutExplicitContact)
{
	constexpr char kOrdinary[] = R"(
<mujoco model="contact_override_ordinary">
  <option timestep="0.002"/>
  <worldbody>
    <body name="claimed_a" pos="0 0 0.05">
      <freejoint/>
      <geom name="claimed_a" type="sphere" size="0.05" mass="0.1"/>
    </body>
    <body name="claimed_b" pos="0.08 0 0.05">
      <freejoint/>
      <geom name="claimed_b" type="sphere" size="0.05" mass="0.1"/>
    </body>
    <body name="control_a" pos="1 0 0.05">
      <freejoint/>
      <geom name="control_a" type="sphere" size="0.05" mass="0.1"/>
    </body>
    <body name="control_b" pos="1.08 0 0.05">
      <freejoint/>
      <geom name="control_b" type="sphere" size="0.05" mass="0.1"/>
    </body>
  </worldbody>
</mujoco>
)";
	char error[512]            = {};
	LoadedModel loaded;
	mjSpec *spec = mj_parseXMLString(kOrdinary, nullptr, error, sizeof(error));
	ASSERT_NE(spec, nullptr) << error;
	loaded.model = mj_compile(spec, nullptr);
	ASSERT_NE(loaded.model, nullptr);
	mj_deleteSpec(spec);
	loaded.data = mj_makeData(loaded.model);
	ASSERT_NE(loaded.data, nullptr);
	loaded.model->opt.enableflags &= ~mjENBL_SPECULATIVE;

	const int claimed_a = mj_name2id(loaded.model, mjOBJ_GEOM, "claimed_a");
	const int claimed_b = mj_name2id(loaded.model, mjOBJ_GEOM, "claimed_b");
	const int control_a = mj_name2id(loaded.model, mjOBJ_GEOM, "control_a");
	const int control_b = mj_name2id(loaded.model, mjOBJ_GEOM, "control_b");

	SuppressClaimedPair consumer(claimed_a, claimed_b);
	CollisionArm arm{ &consumer, true };
	CollisionOverride::Arm(&arm);
	mj_forward(loaded.model, loaded.data);

	EXPECT_GE(consumer.claimed_calls_, 1);
	EXPECT_EQ(CountNativeContacts(loaded.model, loaded.data, claimed_a, claimed_b), 0);
	EXPECT_GE(CountNativeContacts(loaded.model, loaded.data, control_a, control_b), 1);
	CollisionOverride::Disarm();
}

TEST(CollisionOverride, SensingOnlyKeepsNativeContacts)
{
	auto loaded = CompileWorld();
	ASSERT_NE(loaded.model, nullptr);
	loaded.model->opt.enableflags &= ~mjENBL_SPECULATIVE;

	const int claimed_a = mj_name2id(loaded.model, mjOBJ_GEOM, "claimed_a");
	const int claimed_b = mj_name2id(loaded.model, mjOBJ_GEOM, "claimed_b");

	SensingOnly consumer;
	CollisionArm arm;
	arm.consumer     = &consumer;
	arm.can_suppress = false;
	CollisionOverride::Arm(&arm);

	mj_forward(loaded.model, loaded.data);

	EXPECT_GE(consumer.calls_, 1);
	EXPECT_GE(CountNativeContacts(loaded.model, loaded.data, claimed_a, claimed_b), 1);
	CollisionOverride::Disarm();
}

TEST(PluginHost, CanSuppressRefusedWhenSpeculativeEnabled)
{
	auto loaded = CompileWorld();
	ASSERT_NE(loaded.model, nullptr);
	loaded.model->opt.enableflags |= mjENBL_SPECULATIVE;

	SuppressClaimedPair consumer(0, 1);
	SuppressFactory factory(consumer);
	PluginHost host(factory);
	const auto report = host.LoadGeneration(loaded.model, loaded.data, ModelGeneration(1), PluginGeneration(1));
	ASSERT_EQ(report.failures.size(), 1u);
	EXPECT_EQ(report.failures.front().phase, "geom_pair_suppress");
	EXPECT_FALSE(report.geom_pairs.Acquire());
	EXPECT_EQ(host.ReadyCount(), 0u);
}

TEST(PluginHost, CanSuppressBindsWhenSpeculativeDisabled)
{
	auto loaded = CompileWorld();
	ASSERT_NE(loaded.model, nullptr);
	loaded.model->opt.enableflags &= ~mjENBL_SPECULATIVE;

	SuppressClaimedPair consumer(0, 1);
	SuppressFactory factory(consumer);
	PluginHost host(factory);
	const auto report = host.LoadGeneration(loaded.model, loaded.data, ModelGeneration(1), PluginGeneration(1));
	EXPECT_TRUE(report.failures.empty());
	ASSERT_TRUE(report.geom_pairs.Acquire());
	EXPECT_TRUE(report.geom_pairs.Acquire()->CanSuppress());
	EXPECT_EQ(host.ReadyCount(), 1u);
}

} // namespace
} // namespace mujoco_nexus
