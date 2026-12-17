#include <mujoco_nexus/studio/web/model_store.hpp>

#include <algorithm>
#include <charconv>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

#include <zlib.h>

namespace mujoco_nexus::studio::web {

namespace {

constexpr char kBinaryType[] = "application/octet-stream";
constexpr char kJsonType[]   = "application/json";

struct Param
{
	bool present = false;
	std::string_view value;
};

/// First occurrence of `key` in an `a=b&c` query. A bare key is present with an empty value; keys are not
/// percent-decoded because the browser client only sends plain ASCII names and decimal values.
Param FindParam(std::string_view query, std::string_view key)
{
	while (!query.empty()) {
		const std::size_t end       = query.find('&');
		const std::string_view pair = query.substr(0, end);
		const std::size_t eq        = pair.find('=');
		if (pair.substr(0, eq) == key) {
			return { true, eq == std::string_view::npos ? std::string_view{} : pair.substr(eq + 1) };
		}
		if (end == std::string_view::npos) {
			break;
		}
		query.remove_prefix(end + 1);
	}
	return {};
}

/// Strict decimal parse: the whole value must be an optionally signed integer that fits in 64 bits.
std::optional<std::int64_t> ParseInt(std::string_view text)
{
	if (text.size() > 1 && text.front() == '+' && text[1] != '-') {
		text.remove_prefix(1);
	}
	std::int64_t value   = 0;
	const auto [ptr, ec] = std::from_chars(text.data(), text.data() + text.size(), value);
	if (text.empty() || ec != std::errc{} || ptr != text.data() + text.size()) {
		return std::nullopt;
	}
	return value;
}

void SetBody(HttpReply &reply, std::string_view text)
{
	std::vector<std::byte> bytes;
	for (char c : text) {
		bytes.push_back(static_cast<std::byte>(c));
	}
	reply.size  = bytes.size();
	reply.bytes = std::make_shared<const std::vector<std::byte>>(std::move(bytes));
}

HttpReply Text(int status, std::string_view message)
{
	HttpReply reply;
	reply.status       = status;
	reply.content_type = "text/plain";
	SetBody(reply, message);
	return reply;
}

} // namespace

ModelStore::ModelStore(std::size_t cap_bytes) : cap_bytes_(cap_bytes) {}

std::uint32_t ModelStore::SetCurrent(std::vector<std::byte> bundle)
{
	if (bundle.empty()) {
		throw std::invalid_argument("ModelStore::SetCurrent: empty model bundle");
	}
	const auto crc =
	    static_cast<std::uint32_t>(::crc32_z(0L, reinterpret_cast<const Bytef *>(bundle.data()), bundle.size()));
	auto stored = std::make_shared<const std::vector<std::byte>>(std::move(bundle));

	std::lock_guard<std::mutex> lock(mutex_);
	if (const auto it = bundles_.find(crc); it != bundles_.end()) {
		total_bytes_ -= it->second->size();
		lru_.remove(crc);
	}
	total_bytes_ += stored->size();
	bundles_[crc] = stored;
	lru_.push_back(crc);
	current_       = std::move(stored);
	current_crc32_ = crc;

	// The current bundle is skipped, so a bundle larger than the cap stays rather than being served nowhere.
	for (auto it = lru_.begin(); total_bytes_ > cap_bytes_ && it != lru_.end();) {
		if (*it == crc) {
			++it;
			continue;
		}
		total_bytes_ -= bundles_.at(*it)->size();
		bundles_.erase(*it);
		it = lru_.erase(it);
	}
	return crc;
}

std::uint32_t ModelStore::CurrentCrc32() const
{
	std::lock_guard<std::mutex> lock(mutex_);
	return current_crc32_;
}

HttpReply ModelStore::Handle(std::string_view query) const
{
	const Param crc_param = FindParam(query, "crc32");
	const bool addressed  = crc_param.present;

	Bundle bundle;
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (addressed) {
			const auto crc = ParseInt(crc_param.value);
			if (!crc) {
				return Text(400, "bad crc32\n");
			}
			if (*crc >= 0 && *crc <= std::numeric_limits<std::uint32_t>::max()) {
				const auto key = static_cast<std::uint32_t>(*crc);
				if (const auto it = bundles_.find(key); it != bundles_.end()) {
					bundle = it->second;
					lru_.remove(key);
					lru_.push_back(key);
				}
			}
		} else {
			bundle = current_;
		}
	}
	if (!bundle) {
		return Text(404, "no model\n");
	}

	HttpReply reply;
	reply.status    = 200;
	reply.immutable = addressed;

	if (FindParam(query, "total_bytes").present) {
		reply.content_type = kJsonType;
		SetBody(reply, "{\"total_bytes\": " + std::to_string(bundle->size()) + "}");
		return reply;
	}

	reply.content_type       = kBinaryType;
	const Param offset_param = FindParam(query, "offset_bytes");
	const Param size_param   = FindParam(query, "size_bytes");
	if (!offset_param.present && !size_param.present) {
		reply.size  = bundle->size();
		reply.bytes = std::move(bundle);
		return reply;
	}

	std::int64_t offset = 0;
	std::int64_t size   = 0;
	if (offset_param.present) {
		const auto parsed = ParseInt(offset_param.value);
		if (!parsed) {
			return Text(400, "bad params\n");
		}
		offset = *parsed;
	}
	if (size_param.present) {
		const auto parsed = ParseInt(size_param.value);
		if (!parsed) {
			return Text(400, "bad params\n");
		}
		size = *parsed;
	}
	const auto total = static_cast<std::int64_t>(bundle->size());
	if (size <= 0 || offset < 0 || offset >= total) {
		return Text(400, "bad range\n");
	}
	reply.offset = static_cast<std::size_t>(offset);
	reply.size   = static_cast<std::size_t>(std::min(size, total - offset));
	reply.bytes  = std::move(bundle);
	return reply;
}

} // namespace mujoco_nexus::studio::web
