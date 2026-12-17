// Checks the /model query forms and the crc32 cache of the web viewer's model store.

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <zlib.h>

#include <mujoco_nexus/studio/web/model_store.hpp>

namespace {

using mujoco_nexus::studio::web::HttpReply;
using mujoco_nexus::studio::web::ModelStore;

std::vector<std::byte> Bundle(std::size_t size, unsigned seed)
{
	std::vector<std::byte> bytes(size);
	for (std::size_t i = 0; i < size; ++i) {
		bytes[i] = static_cast<std::byte>((i * 31 + seed) & 0xff);
	}
	return bytes;
}

std::vector<std::byte> Body(const HttpReply &reply)
{
	if (!reply.bytes || reply.offset + reply.size > reply.bytes->size()) {
		ADD_FAILURE() << "the reply body is outside its buffer";
		return {};
	}
	const auto begin = reply.bytes->begin() + static_cast<std::ptrdiff_t>(reply.offset);
	return { begin, begin + static_cast<std::ptrdiff_t>(reply.size) };
}

std::string Text(const HttpReply &reply)
{
	std::string text;
	for (std::byte b : Body(reply)) {
		text.push_back(static_cast<char>(b));
	}
	return text;
}

std::uint32_t Crc(const std::vector<std::byte> &bytes)
{
	return static_cast<std::uint32_t>(::crc32_z(0L, reinterpret_cast<const Bytef *>(bytes.data()), bytes.size()));
}

TEST(WebModelStore, NoModel)
{
	ModelStore store;
	for (const char *query : { "", "total_bytes", "offset_bytes=0&size_bytes=1" }) {
		const HttpReply reply = store.Handle(query);
		EXPECT_EQ(reply.status, 404) << query;
		EXPECT_EQ(Text(reply), "no model\n") << query;
	}
	EXPECT_EQ(store.CurrentCrc32(), 0u);
}

TEST(WebModelStore, FullBundle)
{
	ModelStore store;
	const auto bundle       = Bundle(1000, 1);
	const std::uint32_t crc = store.SetCurrent(bundle);
	EXPECT_EQ(crc, Crc(bundle));
	EXPECT_EQ(store.CurrentCrc32(), crc);

	const HttpReply reply = store.Handle("");
	EXPECT_EQ(reply.status, 200);
	EXPECT_EQ(reply.content_type, "application/octet-stream");
	EXPECT_EQ(Body(reply), bundle);
	EXPECT_FALSE(reply.immutable);
	EXPECT_EQ(store.Handle("offset_bytes=1&size_bytes=2").bytes, reply.bytes)
	    << "every request serves the stored bundle instead of a copy";
	EXPECT_EQ(store.Handle("crc32=" + std::to_string(crc)).bytes, reply.bytes);
}

TEST(WebModelStore, EmptyBundleThrows)
{
	ModelStore store;
	EXPECT_THROW(store.SetCurrent({}), std::invalid_argument);
}

TEST(WebModelStore, TotalBytes)
{
	ModelStore store;
	store.SetCurrent(Bundle(1234, 2));
	const HttpReply reply = store.Handle("total_bytes");
	EXPECT_EQ(reply.status, 200);
	EXPECT_EQ(reply.content_type, "application/json");
	EXPECT_EQ(Text(reply), "{\"total_bytes\": 1234}");
	EXPECT_FALSE(reply.immutable);
}

TEST(WebModelStore, Range)
{
	ModelStore store;
	const auto bundle = Bundle(100, 3);
	store.SetCurrent(bundle);

	HttpReply reply = store.Handle("offset_bytes=10&size_bytes=20");
	EXPECT_EQ(reply.status, 200);
	EXPECT_EQ(reply.content_type, "application/octet-stream");
	EXPECT_EQ(Body(reply), std::vector<std::byte>(bundle.begin() + 10, bundle.begin() + 30));

	// Clamped at the end of the bundle.
	reply = store.Handle("offset_bytes=90&size_bytes=50");
	EXPECT_EQ(reply.status, 200);
	EXPECT_EQ(Body(reply), std::vector<std::byte>(bundle.begin() + 90, bundle.end()));

	// Without an offset the range starts at zero.
	reply = store.Handle("size_bytes=5");
	EXPECT_EQ(reply.status, 200);
	EXPECT_EQ(Body(reply), std::vector<std::byte>(bundle.begin(), bundle.begin() + 5));

	// A huge size is still just clamped.
	reply = store.Handle("offset_bytes=99&size_bytes=4611686018427387904");
	EXPECT_EQ(reply.status, 200);
	EXPECT_EQ(Body(reply).size(), 1u);
}

TEST(WebModelStore, BadRange)
{
	ModelStore store;
	store.SetCurrent(Bundle(100, 4));
	for (const char *query :
	     { "offset_bytes=0&size_bytes=0", "offset_bytes=0&size_bytes=-1", "offset_bytes=-1&size_bytes=5",
	       "offset_bytes=100&size_bytes=5", "offset_bytes=500&size_bytes=5", "offset_bytes=5" }) {
		const HttpReply reply = store.Handle(query);
		EXPECT_EQ(reply.status, 400) << query;
		EXPECT_EQ(Text(reply), "bad range\n") << query;
	}
	for (const char *query : { "offset_bytes=abc&size_bytes=5", "offset_bytes=1&size_bytes=",
	                           "offset_bytes=&size_bytes=5", "offset_bytes=1&size_bytes=99999999999999999999999" }) {
		const HttpReply reply = store.Handle(query);
		EXPECT_EQ(reply.status, 400) << query;
		EXPECT_EQ(Text(reply), "bad params\n") << query;
	}
}

TEST(WebModelStore, BadCrc32)
{
	ModelStore store;
	store.SetCurrent(Bundle(100, 5));
	for (const char *query : { "crc32=abc", "crc32=", "crc32", "crc32=12x", "crc32=99999999999999999999999" }) {
		const HttpReply reply = store.Handle(query);
		EXPECT_EQ(reply.status, 400) << query;
		EXPECT_EQ(Text(reply), "bad crc32\n") << query;
	}
}

TEST(WebModelStore, CachedCrc32)
{
	ModelStore store;
	const auto first               = Bundle(300, 6);
	const auto second              = Bundle(200, 7);
	const std::uint32_t crc_first  = store.SetCurrent(first);
	const std::uint32_t crc_second = store.SetCurrent(second);
	ASSERT_NE(crc_first, crc_second);

	// The plain form follows the current bundle; the crc32 form is addressed and immutable.
	EXPECT_EQ(Body(store.Handle("")), second);
	HttpReply reply = store.Handle("crc32=" + std::to_string(crc_first));
	EXPECT_EQ(reply.status, 200);
	EXPECT_EQ(Body(reply), first);
	EXPECT_TRUE(reply.immutable);

	reply = store.Handle("crc32=" + std::to_string(crc_first) + "&total_bytes");
	EXPECT_EQ(Text(reply), "{\"total_bytes\": 300}");
	EXPECT_EQ(reply.content_type, "application/json");
	EXPECT_TRUE(reply.immutable);

	reply = store.Handle("crc32=" + std::to_string(crc_first) + "&offset_bytes=290&size_bytes=50");
	EXPECT_EQ(reply.status, 200);
	EXPECT_EQ(Body(reply), std::vector<std::byte>(first.begin() + 290, first.end()));
	EXPECT_TRUE(reply.immutable);

	reply = store.Handle("crc32=" + std::to_string(crc_first) + "&offset_bytes=300&size_bytes=5");
	EXPECT_EQ(reply.status, 400);

	// Unknown crc32 (including values no 32-bit checksum can have) is not cached.
	reply = store.Handle("crc32=" + std::to_string(crc_first + 1));
	EXPECT_EQ(reply.status, 404);
	EXPECT_FALSE(reply.immutable);
	EXPECT_EQ(store.Handle("crc32=-5").status, 404);
	EXPECT_EQ(store.Handle("crc32=4294967296").status, 404);
}

TEST(WebModelStore, SameBundleAgainKeepsOneCopy)
{
	// A double-counted re-set (400 bytes against a 250 cap) would evict the first bundle once B arrives.
	ModelStore store(250);
	const auto a              = Bundle(200, 8);
	const auto b              = Bundle(40, 9);
	const std::uint32_t crc_a = store.SetCurrent(a);
	EXPECT_EQ(store.SetCurrent(a), crc_a);
	const std::uint32_t crc_b = store.SetCurrent(b);
	EXPECT_EQ(Body(store.Handle("crc32=" + std::to_string(crc_a))), a);
	EXPECT_EQ(Body(store.Handle("crc32=" + std::to_string(crc_b))), b);
}

TEST(WebModelStore, ResetOfPastBundleRefreshesItsUse)
{
	ModelStore store(250);
	const auto a              = Bundle(100, 20);
	const auto b              = Bundle(100, 21);
	const auto c              = Bundle(100, 22);
	const std::uint32_t crc_a = store.SetCurrent(a);
	const std::uint32_t crc_b = store.SetCurrent(b);
	EXPECT_NO_THROW(store.SetCurrent(a)); // a is current again and the most recently used
	const std::uint32_t crc_c = store.SetCurrent(c); // 300 > 250: exactly one eviction, the oldest (b)
	const auto get            = [&](std::uint32_t crc) { return store.Handle("crc32=" + std::to_string(crc)).status; };
	EXPECT_EQ(get(crc_b), 404);
	EXPECT_EQ(get(crc_a), 200);
	EXPECT_EQ(get(crc_c), 200);
	EXPECT_EQ(Body(store.Handle("")), c);
}

TEST(WebModelStore, LruEvictsOldNeverCurrent)
{
	ModelStore store(250);
	const auto a              = Bundle(100, 10);
	const auto b              = Bundle(100, 11);
	const auto c              = Bundle(100, 12);
	const std::uint32_t crc_a = store.SetCurrent(a);
	const std::uint32_t crc_b = store.SetCurrent(b);
	const auto get            = [&](std::uint32_t crc) { return store.Handle("crc32=" + std::to_string(crc)).status; };
	EXPECT_EQ(get(crc_a), 200); // a is now more recently used than b
	const std::uint32_t crc_c = store.SetCurrent(c); // 300 bytes > 250: evicts b, the least recently used
	EXPECT_EQ(get(crc_b), 404);
	EXPECT_EQ(get(crc_a), 200);
	EXPECT_EQ(get(crc_c), 200);
	EXPECT_EQ(Body(store.Handle("")), c);

	// A current bundle larger than the cap stays; everything else goes.
	ModelStore tiny(10);
	const auto big              = Bundle(100, 13);
	const std::uint32_t crc_old = tiny.SetCurrent(Bundle(5, 14));
	const std::uint32_t crc_big = tiny.SetCurrent(big);
	EXPECT_EQ(tiny.Handle("crc32=" + std::to_string(crc_old)).status, 404);
	EXPECT_EQ(Body(tiny.Handle("crc32=" + std::to_string(crc_big))), big);
	EXPECT_EQ(Body(tiny.Handle("")), big);
}

TEST(WebModelStore, ConcurrentSetAndHandle)
{
	ModelStore store(1 << 20);
	store.SetCurrent(Bundle(64, 0));
	std::thread writer([&] {
		for (unsigned i = 1; i <= 200; ++i) {
			store.SetCurrent(Bundle(64 + i, i));
		}
	});
	// Bundle i has size 64 + i and seed i, so every reply must be exactly one complete known bundle.
	// EXPECT_* only: the writer must be joined even when a check fails.
	for (int i = 0; i < 2000; ++i) {
		const HttpReply reply = store.Handle("");
		EXPECT_EQ(reply.status, 200);
		if (Body(reply).size() >= 64) {
			const auto index = static_cast<unsigned>(Body(reply).size() - 64);
			EXPECT_EQ(Body(reply), Bundle(Body(reply).size(), index));
		} else {
			ADD_FAILURE() << "short body: " << Body(reply).size();
		}
	}
	writer.join();
	EXPECT_EQ(Body(store.Handle("")), Bundle(64 + 200, 200));
}

} // namespace
