#pragma once

#include <cstddef>
#include <cstdint>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

namespace mujoco_nexus::studio::web {

/// One HTTP response of the web viewer's `/model` endpoint.
struct HttpReply
{
	int status = 0;
	std::string content_type;
	/// The body is `size` bytes of `bytes` from `offset`. A model reply shares the stored bundle, so serving it copies
	/// nothing.
	std::shared_ptr<const std::vector<std::byte>> bytes;
	std::size_t offset = 0;
	std::size_t size   = 0;
	/// True for bundles addressed by crc32: their bytes never change, so the browser may cache them forever.
	bool immutable = false;
};

/**
 * @brief Compiled model bundles served to the browser client, with the query forms of the stock web viewer.
 *
 * The current bundle is served by `GET /model`; past bundles stay available by crc32 until a byte cap evicts the
 * least recently used ones. The current bundle is never evicted. Thread-safe: `SetCurrent` and `Handle` may run on
 * different threads.
 */
class ModelStore
{
public:
	explicit ModelStore(std::size_t cap_bytes = 512ull << 20);

	/// Makes `bundle` the current model and returns its zlib crc32. Throws std::invalid_argument on an empty bundle.
	std::uint32_t SetCurrent(std::vector<std::byte> bundle);

	/// Answers the query string (without the leading '?') of a `GET /model` request. Malformed queries get a 400
	/// reply; this never throws for client input.
	HttpReply Handle(std::string_view query) const;

	/// crc32 of the current bundle; 0 before the first SetCurrent.
	std::uint32_t CurrentCrc32() const;

private:
	using Bundle = std::shared_ptr<const std::vector<std::byte>>;

	std::size_t cap_bytes_;
	mutable std::mutex mutex_;
	std::map<std::uint32_t, Bundle> bundles_;
	/// crc32 values, least recently used first. Serving a cached bundle counts as a use.
	mutable std::list<std::uint32_t> lru_;
	std::size_t total_bytes_ = 0;
	Bundle current_;
	std::uint32_t current_crc32_ = 0;
};

} // namespace mujoco_nexus::studio::web
