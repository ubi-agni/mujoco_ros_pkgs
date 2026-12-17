// Loopback Beast HTTP and WebSocket clients and Studio UI wire fixtures for web viewer tests. Every client operation
// has a timeout, so a broken listener fails a test instead of hanging it.

#pragma once

#include <cfloat>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <boost/asio.hpp>
#include <boost/beast.hpp>

namespace mujoco_nexus::test::web {

namespace fs        = std::filesystem;
namespace net       = boost::asio;
namespace beast     = boost::beast;
namespace http      = beast::http;
namespace websocket = beast::websocket;
using tcp           = net::ip::tcp;
using error_code    = boost::system::error_code;
using Bytes         = std::vector<std::byte>;

inline constexpr std::chrono::seconds kTimeout{ 5 };

// ---- Studio UI wire fixtures (mujoco-studio 4.1.0 ui_codec.h layout; see studio_web_ui_port_test.cpp) ----

inline constexpr std::uint8_t kCodecVersion = 1;
inline constexpr std::uint8_t kKindHello    = 1;
inline constexpr std::uint8_t kKindInput    = 2;
inline constexpr std::uint8_t kKindTexture  = 3;
inline constexpr std::uint8_t kKindDraw     = 4;
// DrawFrame: header, u64 frame_index, ...
inline constexpr std::size_t kDrawFrameIndexOffset = 8;

inline Bytes Header(std::size_t size, std::uint8_t kind, std::uint16_t flags = 0)
{
	Bytes bytes(size);
	const auto size32 = static_cast<std::uint32_t>(size);
	std::memcpy(bytes.data(), &size32, 4);
	std::memcpy(bytes.data() + 4, &flags, 2);
	bytes[6] = std::byte{ kind };
	bytes[7] = std::byte{ kCodecVersion };
	return bytes;
}

inline Bytes Hello()
{
	return Header(8, kKindHello);
}

/// `named_key`, when set, is a held key's offset from ImGuiKey_NamedKey_BEGIN, its bit in `keys_down[4]` @8.
inline Bytes Input(std::optional<int> named_key = std::nullopt)
{
	Bytes bytes       = Header(328, kKindInput, 1);
	const float scale = 1.0f, mouse = -FLT_MAX;
	const std::uint16_t screen[2] = { 1280, 720 };
	if (named_key) {
		const std::uint64_t word = std::uint64_t{ 1 } << (*named_key % 64);
		std::memcpy(bytes.data() + 8 + 8 * (*named_key / 64), &word, 8);
	}
	std::memcpy(bytes.data() + 296, &scale, 4);
	std::memcpy(bytes.data() + 300, &mouse, 4);
	std::memcpy(bytes.data() + 304, &mouse, 4);
	std::memcpy(bytes.data() + 324, screen, 4);
	return bytes;
}

inline std::string AsString(const Bytes &bytes)
{
	return { reinterpret_cast<const char *>(bytes.data()), bytes.size() };
}

inline Bytes AsBytes(const std::string &text)
{
	Bytes bytes(text.size());
	std::memcpy(bytes.data(), text.data(), text.size());
	return bytes;
}

/// The kind byte of a Studio UI wire message.
inline std::uint8_t UiKind(const std::string &message)
{
	return message.size() > 6 ? static_cast<std::uint8_t>(message[6]) : 0;
}

inline std::uint64_t DrawFrameIndex(const std::string &message)
{
	std::uint64_t index = 0;
	std::memcpy(&index, message.data() + kDrawFrameIndexOffset, sizeof(index));
	return index;
}

template <typename Pred>
bool WaitFor(Pred pred, std::chrono::milliseconds limit = kTimeout)
{
	const auto deadline = std::chrono::steady_clock::now() + limit;
	while (!pred()) {
		if (std::chrono::steady_clock::now() > deadline) {
			return false;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	return true;
}

/// One `/drop` frame of the stock client: u32 name length (little-endian), the relative name, the file bytes.
inline Bytes DropFrame(const std::string &name, const std::string &content)
{
	Bytes frame(4 + name.size() + content.size());
	const auto name_size = static_cast<std::uint32_t>(name.size());
	std::memcpy(frame.data(), &name_size, 4);
	std::memcpy(frame.data() + 4, name.data(), name.size());
	std::memcpy(frame.data() + 4 + name.size(), content.data(), content.size());
	return frame;
}

inline void WriteFile(const fs::path &path, const std::string &content)
{
	fs::create_directories(path.parent_path());
	std::ofstream(path, std::ios::binary) << content;
}

// ---- Clients ----

// Every operation below carries a timeout, so this always returns.
template <typename Start>
error_code Await(net::io_context &ioc, Start start)
{
	bool done = false;
	error_code result;
	start([&](error_code ec, auto &&...) {
		result = ec;
		done   = true;
	});
	ioc.restart();
	while (!done && ioc.run_one() > 0) {
	}
	return done ? result : error_code(net::error::timed_out);
}

inline tcp::endpoint Loopback(int port)
{
	return { net::ip::make_address("127.0.0.1"), static_cast<unsigned short>(port) };
}

using Headers = std::vector<std::pair<std::string, std::string>>;

inline http::response<http::string_body> Get(int port, const std::string &target, const Headers &headers = {})
{
	net::io_context ioc;
	beast::tcp_stream stream(ioc);
	stream.expires_after(kTimeout);
	if (const auto ec = Await(ioc, [&](auto h) { stream.async_connect(Loopback(port), h); })) {
		throw std::runtime_error("connect: " + ec.message());
	}
	http::request<http::empty_body> req{ http::verb::get, target, 11 };
	req.set(http::field::host, "127.0.0.1");
	for (const auto &[name, value] : headers) {
		req.set(name, value);
	}
	if (const auto ec = Await(ioc, [&](auto h) { http::async_write(stream, req, h); })) {
		throw std::runtime_error("write: " + ec.message());
	}
	beast::flat_buffer buffer;
	http::response_parser<http::string_body> parser;
	parser.body_limit(64u << 20);
	if (const auto ec = Await(ioc, [&](auto h) { http::async_read(stream, buffer, parser, h); })) {
		throw std::runtime_error("read " + target + ": " + ec.message());
	}
	return parser.release();
}

struct WsMessage
{
	bool text;
	std::string data;
};

class WsClient
{
public:
	/// `headers` replace those of the upgrade request, e.g. Origin and Host as a browser sends them.
	WsClient(int port, const std::string &target, const Headers &headers = {}) : ws_(ioc_)
	{
		if (!headers.empty()) {
			ws_.set_option(websocket::stream_base::decorator([headers](websocket::request_type &req) {
				for (const auto &[name, value] : headers) {
					req.set(name, value);
				}
			}));
		}
		auto &tcp_layer = beast::get_lowest_layer(ws_);
		tcp_layer.expires_after(kTimeout);
		if (const auto ec = Await(ioc_, [&](auto h) { tcp_layer.async_connect(Loopback(port), h); })) {
			throw std::runtime_error("connect: " + ec.message());
		}
		if (const auto ec = Await(ioc_, [&](auto h) { ws_.async_handshake(upgrade, "127.0.0.1", target, h); })) {
			throw std::runtime_error("handshake " + target + ": " + ec.message());
		}
		tcp_layer.expires_never();
		ws_.set_option(websocket::stream_base::timeout{ kTimeout, kTimeout, false });
		ws_.read_message_max(64u << 20);
	}

	/// The next message, or nullopt once the connection ended (CloseCode() then tells the server's close code).
	std::optional<WsMessage> Read()
	{
		beast::flat_buffer buffer;
		if (Await(ioc_, [&](auto h) { ws_.async_read(buffer, h); })) {
			return std::nullopt;
		}
		return WsMessage{ ws_.got_text(), beast::buffers_to_string(buffer.data()) };
	}

	std::optional<std::string> ReadText()
	{
		while (auto m = Read()) {
			if (m->text) {
				return m->data;
			}
		}
		return std::nullopt;
	}

	std::optional<std::string> ReadBinary()
	{
		while (auto m = Read()) {
			if (!m->text) {
				return m->data;
			}
		}
		return std::nullopt;
	}

	std::vector<WsMessage> ReadUntilClose()
	{
		std::vector<WsMessage> messages;
		while (auto m = Read()) {
			messages.push_back(*m);
		}
		return messages;
	}

	bool SendText(const std::string &text)
	{
		ws_.text(true);
		return !Await(ioc_, [&](auto h) { ws_.async_write(net::buffer(text), h); });
	}

	bool SendBinary(const Bytes &bytes)
	{
		ws_.binary(true);
		return !Await(ioc_, [&](auto h) { ws_.async_write(net::buffer(bytes.data(), bytes.size()), h); });
	}

	/// Sends a normal close and waits for the server's close.
	void Close()
	{
		Await(ioc_, [&](auto h) { ws_.async_close(websocket::close_code::normal, h); });
	}

	/// For waits longer than kTimeout on the listener's own timers.
	void SetReadTimeout(std::chrono::seconds timeout)
	{
		ws_.set_option(websocket::stream_base::timeout{ timeout, timeout, false });
	}

	int CloseCode() const { return ws_.reason().code; }
	std::string CloseReason() const { return std::string(ws_.reason().reason.c_str()); }

	websocket::response_type upgrade;

private:
	net::io_context ioc_;
	websocket::stream<beast::tcp_stream> ws_;
};

} // namespace mujoco_nexus::test::web
