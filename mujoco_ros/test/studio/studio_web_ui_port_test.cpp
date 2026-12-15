// Byte-level tests of mujoco::studio::WebUiPort. Dear ImGui is private to libmujoco_studio, so the Hello and Input
// fixtures are built by hand from the mujoco-studio 4.1.0 wire layout (mujoco/studio/web/ui_codec.h) and replies are
// checked by their message headers.

#include <gtest/gtest.h>

#include <studio/web/web_ui_port.h>

#include <atomic>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <latch>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using mujoco::studio::Bytes;
using mujoco::studio::UiFrameBatch;
using mujoco::studio::WebUiPort;

// MessageHeader: u32 size, u16 flags, u8 kind, u8 version.
constexpr std::size_t kHeaderFlagsOffset   = 4;
constexpr std::size_t kHeaderKindOffset    = 6;
constexpr std::size_t kHeaderVersionOffset = 7;
constexpr std::uint8_t kCodecVersion       = 1;

constexpr std::uint8_t kKindHello     = 1;
constexpr std::uint8_t kKindInput     = 2;
constexpr std::uint8_t kKindTexture   = 3;
constexpr std::uint8_t kKindDrawFrame = 4;

constexpr std::size_t kHelloSize = 8;

// Input: header, u64 keys_down[4], u32 chars[64], f32 framebuffer_scale, f32 mouse_pos[2], f32 mouse_wheel[2],
// u32 char_count, u32 mouse_down_mask, u16 screen_size[2].
constexpr std::size_t kInputSize                   = 328;
constexpr std::size_t kInputFramebufferScaleOffset = 296;
constexpr std::size_t kInputMousePosOffset         = 300;
constexpr std::size_t kInputCharCountOffset        = 316;
constexpr std::size_t kInputScreenSizeOffset       = 324;
constexpr std::uint16_t kInputRequestKeyframe      = 1u << 0;

// DrawFrame: header, u64 frame_index, ...
constexpr std::size_t kDrawFrameIndexOffset  = 8;
constexpr std::uint16_t kDrawFrameCompressed = 1u << 0;

template <typename T>
void Put(Bytes &bytes, std::size_t offset, T value)
{
	std::memcpy(bytes.data() + offset, &value, sizeof(value));
}

template <typename T>
T Get(const Bytes &bytes, std::size_t offset)
{
	T value;
	std::memcpy(&value, bytes.data() + offset, sizeof(value));
	return value;
}

Bytes Header(std::size_t size, std::uint8_t kind, std::uint16_t flags = 0)
{
	Bytes bytes(size);
	Put<std::uint32_t>(bytes, 0, static_cast<std::uint32_t>(size));
	Put<std::uint16_t>(bytes, kHeaderFlagsOffset, flags);
	Put<std::uint8_t>(bytes, kHeaderKindOffset, kind);
	Put<std::uint8_t>(bytes, kHeaderVersionOffset, kCodecVersion);
	return bytes;
}

Bytes Hello()
{
	return Header(kHelloSize, kKindHello);
}

Bytes Input(std::uint16_t flags = kInputRequestKeyframe)
{
	Bytes bytes = Header(kInputSize, kKindInput, flags);
	Put<float>(bytes, kInputFramebufferScaleOffset, 1.0f);
	Put<float>(bytes, kInputMousePosOffset, -FLT_MAX);
	Put<float>(bytes, kInputMousePosOffset + 4, -FLT_MAX);
	Put<std::uint16_t>(bytes, kInputScreenSizeOffset, 1280);
	Put<std::uint16_t>(bytes, kInputScreenSizeOffset + 2, 720);
	return bytes;
}

std::uint8_t Kind(const Bytes &message)
{
	return Get<std::uint8_t>(message, kHeaderKindOffset);
}

bool IsFullDrawFrame(const Bytes &message)
{
	return Kind(message) == kKindDrawFrame &&
	       (Get<std::uint16_t>(message, kHeaderFlagsOffset) & kDrawFrameCompressed) == 0;
}

std::uint64_t DrawFrameIndex(const Bytes &message)
{
	return Get<std::uint64_t>(message, kDrawFrameIndexOffset);
}

std::uint64_t Start(WebUiPort &port)
{
	Bytes reply;
	std::uint64_t generation = 0;
	std::string error;
	EXPECT_TRUE(port.StartSession(Hello(), &reply, &generation, &error)) << error;
	return generation;
}

const auto kNoUi = [] {};

// Pushes the browser's input, draws one frame and takes it.
UiFrameBatch DrawAndTake(WebUiPort &port)
{
	EXPECT_TRUE(port.PushInput(Input()));
	port.DriveFrame(kNoUi);
	return port.TakeMessages();
}

void ExpectStartsWithTexturesAndFullFrame(const UiFrameBatch &batch)
{
	ASSERT_GE(batch.messages.size(), 2u);
	EXPECT_EQ(Kind(batch.messages.front()), kKindTexture);
	EXPECT_TRUE(IsFullDrawFrame(batch.messages.back()));
	for (std::size_t i = 0; i + 1 < batch.messages.size(); ++i) {
		EXPECT_NE(Kind(batch.messages[i]), kKindDrawFrame) << "message " << i;
	}
	EXPECT_EQ(DrawFrameIndex(batch.messages.back()), batch.frame_index);
}

TEST(StudioWebUiPort, StartSessionRepliesToHello)
{
	WebUiPort port;
	Bytes reply;
	std::uint64_t generation = 0;
	std::string error;
	ASSERT_TRUE(port.StartSession(Hello(), &reply, &generation, &error)) << error;
	EXPECT_EQ(reply, Hello());
	EXPECT_GT(generation, 0u);
	EXPECT_TRUE(port.PushInput(Input()));

	std::uint64_t next = 0;
	ASSERT_TRUE(port.StartSession(Hello(), &reply, &next, &error)) << error;
	EXPECT_EQ(next, generation + 1);
}

TEST(StudioWebUiPort, RejectsBadHello)
{
	WebUiPort port;
	Bytes wrong_size = Hello();
	wrong_size.push_back(std::byte{ 0 });
	Bytes wrong_kind                    = Header(kHelloSize, kKindInput);
	Bytes wrong_version                 = Hello();
	wrong_version[kHeaderVersionOffset] = std::byte{ kCodecVersion + 1 };
	Bytes wrong_header_size             = Hello();
	Put<std::uint32_t>(wrong_header_size, 0, kHelloSize + 1);

	for (const Bytes &hello : { Bytes{}, wrong_size, wrong_kind, wrong_version, wrong_header_size }) {
		Bytes reply;
		std::uint64_t generation = 0;
		std::string error;
		EXPECT_FALSE(port.StartSession(hello, &reply, &generation, &error));
		EXPECT_FALSE(error.empty());
		EXPECT_TRUE(reply.empty());
		EXPECT_EQ(generation, 0u);
		EXPECT_FALSE(port.PushInput(Input()));
	}

	const std::uint64_t first = Start(port);
	Bytes reply;
	std::uint64_t generation = 0;
	std::string error;
	EXPECT_FALSE(port.StartSession(wrong_kind, &reply, &generation, &error));
	EXPECT_TRUE(port.PushInput(Input())) << "a rejected Hello must leave the active session untouched";
	EXPECT_EQ(Start(port), first + 1);
}

TEST(StudioWebUiPort, StartSessionRejectsNullOutputs)
{
	WebUiPort port;
	Bytes reply;
	std::uint64_t generation = 0;
	std::string error;
	EXPECT_THROW(port.StartSession(Hello(), nullptr, &generation, &error), std::invalid_argument);
	EXPECT_THROW(port.StartSession(Hello(), &reply, nullptr, &error), std::invalid_argument);
	EXPECT_THROW(port.StartSession(Hello(), &reply, &generation, nullptr), std::invalid_argument);
	EXPECT_FALSE(port.PushInput(Input()));
	EXPECT_EQ(Start(port), 1u);
}

TEST(StudioWebUiPort, NoFrameWithoutSession)
{
	WebUiPort port;
	int builds = 0;
	EXPECT_FALSE(port.PushInput(Input()));
	port.DriveFrame([&] { ++builds; });
	EXPECT_EQ(builds, 0);
	EXPECT_TRUE(port.TakeMessages().messages.empty());

	Start(port);
	port.DriveFrame([&] { ++builds; });
	EXPECT_EQ(builds, 0) << "no frame before the browser's first input";
	EXPECT_TRUE(port.TakeMessages().messages.empty());

	ASSERT_TRUE(port.PushInput(Input()));
	port.DriveFrame([&] { ++builds; });
	EXPECT_EQ(builds, 1);
}

TEST(StudioWebUiPort, FirstBatchHasTextureThenFullFrame)
{
	WebUiPort port;
	const std::uint64_t generation = Start(port);
	const UiFrameBatch batch       = DrawAndTake(port);
	ExpectStartsWithTexturesAndFullFrame(batch);
	EXPECT_EQ(batch.session_generation, generation);
	EXPECT_TRUE(port.TakeMessages().messages.empty()) << "a frame is taken once";
}

TEST(StudioWebUiPort, FrameIndexMonotonic)
{
	WebUiPort port;
	Start(port);
	std::uint64_t previous = 0;
	for (int i = 0; i < 5; ++i) {
		const UiFrameBatch batch = DrawAndTake(port);
		ASSERT_FALSE(batch.messages.empty()) << "frame " << i;
		EXPECT_EQ(Kind(batch.messages.back()), kKindDrawFrame);
		EXPECT_EQ(DrawFrameIndex(batch.messages.back()), batch.frame_index);
		EXPECT_GT(batch.frame_index, previous);
		previous = batch.frame_index;
	}
	EXPECT_EQ(port.TakeMessages().frame_index, previous);
}

TEST(StudioWebUiPort, EndSessionStopsFrames)
{
	WebUiPort port;
	Start(port);
	ASSERT_FALSE(DrawAndTake(port).messages.empty());

	ASSERT_TRUE(port.PushInput(Input()));
	port.EndSession();
	EXPECT_FALSE(port.PushInput(Input()));
	int builds = 0;
	port.DriveFrame([&] { ++builds; });
	EXPECT_EQ(builds, 0);
	EXPECT_TRUE(port.TakeMessages().messages.empty());
}

TEST(StudioWebUiPort, EndSessionMidFrameIsSafe)
{
	WebUiPort port;
	Start(port);
	ASSERT_TRUE(port.PushInput(Input()));

	std::latch building(1);
	std::latch ended(1);
	std::atomic<int> builds{ 0 };
	std::thread driver([&] {
		port.DriveFrame([&] {
			++builds;
			building.count_down();
			ended.wait();
		});
	});
	building.wait();
	port.EndSession();
	ended.count_down();
	driver.join();

	EXPECT_EQ(builds.load(), 1);
	EXPECT_FALSE(port.PushInput(Input()));
	EXPECT_TRUE(port.TakeMessages().messages.empty());
	port.DriveFrame([&] { ++builds; });
	EXPECT_EQ(builds.load(), 1);
	EXPECT_TRUE(port.TakeMessages().messages.empty());
}

TEST(StudioWebUiPort, BuildUiThrowPropagates)
{
	WebUiPort port;
	const std::uint64_t generation = Start(port);
	ASSERT_TRUE(port.PushInput(Input()));
	EXPECT_THROW(port.DriveFrame([] { throw std::runtime_error("build_ui failed"); }), std::runtime_error);
	EXPECT_TRUE(port.TakeMessages().messages.empty()) << "the failed frame must not be queued";

	const UiFrameBatch batch = DrawAndTake(port);
	ExpectStartsWithTexturesAndFullFrame(batch);
	EXPECT_EQ(batch.session_generation, generation);
	EXPECT_FALSE(DrawAndTake(port).messages.empty());
}

TEST(StudioWebUiPort, MalformedInputRejected)
{
	WebUiPort port;
	Start(port);

	Bytes truncated = Input();
	truncated.pop_back();
	Bytes wrong_kind                    = Input();
	wrong_kind[kHeaderKindOffset]       = std::byte{ kKindHello };
	Bytes wrong_version                 = Input();
	wrong_version[kHeaderVersionOffset] = std::byte{ kCodecVersion + 1 };
	Bytes unknown_flag                  = Input(1u << 15);
	Bytes too_many_chars                = Input();
	Put<std::uint32_t>(too_many_chars, kInputCharCountOffset, 65);
	Bytes nan_scale = Input();
	Put<float>(nan_scale, kInputFramebufferScaleOffset, std::nanf(""));
	Bytes infinite_mouse = Input();
	Put<float>(infinite_mouse, kInputMousePosOffset, INFINITY);

	for (const Bytes &input :
	     { Bytes{}, truncated, wrong_kind, wrong_version, unknown_flag, too_many_chars, nan_scale, infinite_mouse }) {
		EXPECT_FALSE(port.PushInput(input));
	}
	int builds = 0;
	port.DriveFrame([&] { ++builds; });
	EXPECT_EQ(builds, 0) << "rejected input must not count as the browser's first input";
	EXPECT_TRUE(port.TakeMessages().messages.empty());

	ASSERT_TRUE(port.PushInput(Input()));
	port.DriveFrame([&] { ++builds; });
	EXPECT_EQ(builds, 1);
}

TEST(StudioWebUiPort, TakenBatchCarriesItsSessionGeneration)
{
	WebUiPort port;

	// A restart between drawing and taking drops the old session's frame.
	const std::uint64_t first = Start(port);
	ASSERT_TRUE(port.PushInput(Input()));
	port.DriveFrame(kNoUi);
	port.EndSession();
	const std::uint64_t second = Start(port);
	ASSERT_EQ(second, first + 1);
	const UiFrameBatch dropped = port.TakeMessages();
	EXPECT_TRUE(dropped.messages.empty());
	EXPECT_EQ(dropped.session_generation, second);

	// A batch taken before a restart keeps the generation it was taken under.
	const UiFrameBatch taken = DrawAndTake(port);
	ASSERT_FALSE(taken.messages.empty());
	EXPECT_EQ(taken.session_generation, second);
	port.EndSession();
	const std::uint64_t third = Start(port);
	ASSERT_EQ(third, second + 1);
	const UiFrameBatch after_restart = port.TakeMessages();
	EXPECT_TRUE(after_restart.messages.empty());
	EXPECT_EQ(after_restart.session_generation, third);

	// The restarted session begins with textures and a full frame.
	const UiFrameBatch restarted = DrawAndTake(port);
	ExpectStartsWithTexturesAndFullFrame(restarted);
	EXPECT_EQ(restarted.session_generation, third);
	EXPECT_GT(restarted.frame_index, taken.frame_index);
}

} // namespace
