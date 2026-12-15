// Drives the web viewer listener over loopback with Beast HTTP and WebSocket clients, against fixture client files,
// the real ViewerRegistry and a real WebUiPort. Every client operation has a timeout, so a broken listener fails a
// test instead of hanging it.

#include <atomic>
#include <cfloat>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <gtest/gtest.h>
#include <zlib.h>

#include <mujoco_nexus/studio/viewer_registry.hpp>
#include <mujoco_nexus/studio/web/session_table.hpp>
#include <mujoco_nexus/studio/web/web_viewer_listener.hpp>
#include <studio/web/web_ui_port.h>

#include "web_test_client.hpp"

namespace {

using namespace mujoco_nexus::test::web;
using namespace std::chrono_literals;

using mujoco::studio::UiFrameBatch;
using mujoco::studio::WebUiPort;
using mujoco_nexus::studio::ActiveSlotState;
using mujoco_nexus::studio::ViewerKind;
using mujoco_nexus::studio::ViewerRegistry;
using mujoco_nexus::studio::ViewerRole;
using mujoco_nexus::studio::web::Clock;
using mujoco_nexus::studio::web::SessionTable;
using mujoco_nexus::studio::web::UiFrameWindow;
using mujoco_nexus::studio::web::WebViewerListener;
using mujoco_nexus::studio::web::WebViewerOptions;

/// A WebSocket upgrade request as a browser sends it; returns the listener's answer (101 or a refusal).
http::response<http::string_body> Upgrade(int port, const std::string &target, const std::string &host,
                                          const std::optional<std::string> &origin)
{
	Headers headers = { { "Host", host },
		                 { "Connection", "Upgrade" },
		                 { "Upgrade", "websocket" },
		                 { "Sec-WebSocket-Version", "13" },
		                 { "Sec-WebSocket-Key", "dGhlIHNhbXBsZSBub25jZQ==" } };
	if (origin) {
		headers.emplace_back("Origin", *origin);
	}
	return Get(port, target, headers);
}

// Sends raw bytes and returns everything received until the server closes the connection.
std::string RawExchange(int port, const std::string &bytes)
{
	net::io_context ioc;
	beast::tcp_stream stream(ioc);
	stream.expires_after(kTimeout);
	EXPECT_FALSE(Await(ioc, [&](auto h) { stream.async_connect(Loopback(port), h); }));
	EXPECT_FALSE(Await(ioc, [&](auto h) { net::async_write(stream, net::buffer(bytes), h); }));
	std::string received;
	auto buffer        = net::dynamic_buffer(received);
	const error_code e = Await(ioc, [&](auto h) { net::async_read(stream, buffer, h); });
	// A server closing with request bytes still unread makes the kernel send a reset instead of a FIN.
	EXPECT_TRUE(e == net::error::eof || e == net::error::connection_reset) << e.message();
	return received;
}

// A text frame over the size limit makes the listener close the socket after everything queued before it, so the
// messages this returns are all the listener sent in answer to earlier messages on the same socket.
std::vector<WsMessage> Barrier(WsClient &client)
{
	client.SendText(std::string(300, 'x'));
	auto messages = client.ReadUntilClose();
	EXPECT_EQ(client.CloseCode(), 1008);
	return messages;
}

void ExpectNoGrant(const std::vector<WsMessage> &messages)
{
	for (const auto &m : messages) {
		EXPECT_NE(m.data, "grant");
	}
}

void ExpectBatch(WsClient &holder, const UiFrameBatch &batch)
{
	for (std::size_t i = 0; i < batch.messages.size(); ++i) {
		const auto m = holder.Read();
		ASSERT_TRUE(m) << "message " << i << " of " << batch.messages.size();
		EXPECT_FALSE(m->text);
		EXPECT_EQ(m->data, AsString(batch.messages[i])) << "message " << i;
	}
}

constexpr char kIndexHtml[] = R"(const assetsToPrefetch = [ "Font[wght].ttf", "pbr.filamat" ];)";

// ---- Fixture ----

class WebViewerListenerTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		char pattern[] = "/tmp/mjr_web_listener_XXXXXX";
		ASSERT_NE(mkdtemp(pattern), nullptr);
		root_ = pattern;
		WriteFile(root_ / "dist" / "index.html", kIndexHtml);
		WriteFile(root_ / "dist" / "web_client.wasm", "wasm");
		WriteFile(root_ / "dist" / "pbr.filamat", "dist pbr");
		WriteFile(root_ / "assets" / "Font[wght].ttf", "font");
		WriteFile(root_ / "assets" / "pbr.filamat", "assets pbr");
		WriteFile(root_ / "secret.txt", "secret");
		options_.enable     = true;
		options_.port       = 0;
		options_.dist_dir   = (root_ / "dist").string();
		options_.assets_dir = (root_ / "assets").string();
	}

	void TearDown() override
	{
		listener_.reset();
		ui_port_.reset();
		fs::remove_all(root_);
	}

	WebViewerListener &Start()
	{
		listener_ = std::make_unique<WebViewerListener>(options_, registry_);
		listener_->Start();
		return *listener_;
	}

	WebViewerListener &StartWithUi()
	{
		WebViewerListener &listener = Start();
		listener.AttachUiPort(&UiPort());
		return listener;
	}

	WebUiPort &UiPort()
	{
		if (!ui_port_) {
			ui_port_ = std::make_unique<WebUiPort>();
		}
		return *ui_port_;
	}

	int P() const { return listener_->Port(); }

	std::unique_ptr<WsClient> Ws(const std::string &target) { return std::make_unique<WsClient>(P(), target); }

	std::unique_ptr<WsClient> ClaimUi(const std::string &sid)
	{
		auto ui = Ws("/ui?sid=" + sid);
		ui->SendBinary(Hello());
		const auto reply = ui->Read();
		EXPECT_TRUE(reply && !reply->text && reply->data == AsString(Hello())) << "no Hello reply for " << sid;
		return ui;
	}

	/// Plays the LaunchStudio thread: draws and takes frames until the holder's input produced one.
	UiFrameBatch TakeFrameAfterInput()
	{
		UiFrameBatch batch;
		EXPECT_TRUE(WaitFor([&] {
			UiPort().DriveFrame([] {});
			batch = UiPort().TakeMessages();
			return !batch.messages.empty();
		})) << "no UI frame: the holder's input never reached the port";
		return batch;
	}

	void Publish(const UiFrameBatch &batch)
	{
		listener_->PublishUiFrame(batch.messages, batch.frame_index, batch.session_generation);
	}

	fs::path root_;
	WebViewerOptions options_;
	// Web may hold Active, as in production; tests of the Passive-only mode build their own registry.
	ViewerRegistry registry_{ true };
	std::unique_ptr<WebUiPort> ui_port_;
	std::unique_ptr<WebViewerListener> listener_;
};

// ---- UiFrameWindow (clock as a parameter) ----

const Clock::time_point kT0{ 1000s };

TEST(UiFrameWindow, AckReopensOnlyTheBatchInFlight)
{
	UiFrameWindow window;
	EXPECT_TRUE(window.IsOpen(kT0));
	EXPECT_FALSE(window.OnAck("ui_ack=0")) << "nothing in flight";

	window.OnSent(7, kT0);
	EXPECT_FALSE(window.IsOpen(kT0));
	for (const char *text : { "ui_ack=6", "ui_ack=8", "ui_ack=07", "ui_ack=7 ", "UI_ACK=7", "7", "", "state_ack" }) {
		EXPECT_FALSE(window.OnAck(text)) << '"' << text << '"';
		EXPECT_FALSE(window.IsOpen(kT0)) << '"' << text << '"';
	}
	EXPECT_TRUE(window.OnAck("ui_ack=7"));
	EXPECT_TRUE(window.IsOpen(kT0));
	EXPECT_FALSE(window.OnAck("ui_ack=7")) << "a repeated ack";

	window.OnSent(8, kT0 + 1s);
	EXPECT_FALSE(window.OnAck("ui_ack=7")) << "a late ack of an older batch must not release the next";
	EXPECT_FALSE(window.IsOpen(kT0 + 1s));
}

TEST(UiFrameWindow, TimeoutReopensOnlyAfterHolderInput)
{
	UiFrameWindow window(2s);
	window.OnHolderInput(kT0);
	window.OnSent(1, kT0);
	EXPECT_FALSE(window.IsOpen(kT0 + 10s)) << "input from before the send does not count";

	window.OnHolderInput(kT0 + 10s);
	EXPECT_TRUE(window.IsOpen(kT0 + 10s));

	window.OnSent(2, kT0 + 20s);
	window.OnHolderInput(kT0 + 21s);
	EXPECT_FALSE(window.IsOpen(kT0 + 21s + 999ms)) << "input after the send, but the ack timeout has not passed";
	EXPECT_TRUE(window.IsOpen(kT0 + 22s));

	window.OnSent(3, kT0 + 22s);
	EXPECT_FALSE(window.OnAck("ui_ack=2"));
	EXPECT_FALSE(window.IsOpen(kT0 + 22s));
}

TEST(UiFrameWindow, SendWhileClosedThrowsAndResetClears)
{
	EXPECT_THROW(UiFrameWindow(0ms), std::invalid_argument);
	UiFrameWindow window;
	window.OnSent(1, kT0);
	EXPECT_THROW(window.OnSent(2, kT0), std::logic_error);
	window.OnHolderInput(kT0 + 1s);
	window.Reset();
	EXPECT_TRUE(window.IsOpen(kT0));
	window.OnSent(3, kT0 + 2s);
	EXPECT_FALSE(window.IsOpen(kT0 + 10s)) << "Reset forgets the old session's input";
}

// ---- HTTP ----

TEST_F(WebViewerListenerTest, ServesStaticWithIsolationHeaders)
{
	Start();
	auto expect_isolated = [](const http::response<http::string_body> &res, const std::string &what) {
		EXPECT_EQ(res.count("Cross-Origin-Opener-Policy"), 1u) << what;
		EXPECT_EQ(res.count("Cross-Origin-Embedder-Policy"), 1u) << what;
		EXPECT_EQ(res["Cross-Origin-Opener-Policy"], "same-origin") << what;
		EXPECT_EQ(res["Cross-Origin-Embedder-Policy"], "require-corp") << what;
	};

	const auto index = Get(P(), "/");
	EXPECT_EQ(index.result_int(), 200);
	EXPECT_EQ(index.body(), kIndexHtml);
	EXPECT_EQ(index[http::field::content_type], "text/html; charset=utf-8");
	EXPECT_EQ(index[http::field::cache_control], "no-store") << "index.html must not be cached";

	const auto wasm = Get(P(), "/web_client.wasm");
	EXPECT_EQ(wasm.result_int(), 200);
	EXPECT_EQ(wasm.body(), "wasm");
	EXPECT_EQ(wasm[http::field::content_type], "application/wasm");
	EXPECT_EQ(wasm.count(http::field::cache_control), 0u);

	const auto upgrade_required = Get(P(), "/state");
	EXPECT_EQ(upgrade_required.result_int(), 426);
	EXPECT_EQ(upgrade_required[http::field::upgrade], "websocket");

	for (const std::string target : { "/", "/index.html?sid=x", "/web_client.wasm", "/assets/pbr.filamat", "/model",
	                                  "/missing", "/../secret.txt", "/state", "/ui", "/drop" }) {
		const auto res = Get(P(), target);
		expect_isolated(res, target);
		EXPECT_EQ(res.count("Access-Control-Allow-Origin"), 0u) << target << ": no other site may read HTTP responses";
	}

	WsClient state(P(), "/state?sid=a");
	expect_isolated(state.upgrade, "101");
	EXPECT_EQ(state.upgrade.count("Access-Control-Allow-Origin"), 1u);
	EXPECT_EQ(state.upgrade.count("Cross-Origin-Resource-Policy"), 1u);
	EXPECT_EQ(state.upgrade["Access-Control-Allow-Origin"], "*");
	EXPECT_EQ(state.upgrade["Cross-Origin-Resource-Policy"], "cross-origin");
}

TEST_F(WebViewerListenerTest, LargeCookieHeaderServed)
{
	Start();
	EXPECT_EQ(Get(P(), "/", { { "Cookie", std::string(16000, 'c') } }).result_int(), 200)
	    << "cookies for localhost are shared by every local app";
}

TEST_F(WebViewerListenerTest, CrossOriginUpgradeRefused)
{
	StartWithUi();
	const std::string port = std::to_string(P());
	const std::string host = "127.0.0.1:" + port;
	for (const std::string target : { "/state?sid=x", "/ui?sid=x" }) {
		for (const std::string &origin :
		     std::vector<std::string>{ "http://evil.example", "null", "http://127.0.0.1", "http://127.0.0.1:1",
		                               "http://localhost:" + port, "http://127.0.0.1:" + port + "/" }) {
			const auto res = Upgrade(P(), target, host, origin);
			EXPECT_EQ(res.result_int(), 403) << target << " from " << origin;
			EXPECT_EQ(res.count("Cross-Origin-Opener-Policy"), 1u);
			EXPECT_EQ(res.count("Cross-Origin-Embedder-Policy"), 1u);
		}
	}
	EXPECT_EQ(Upgrade(P(), "/state?sid=a", host, "http://127.0.0.1:" + port).result_int(), 101);
	EXPECT_EQ(Upgrade(P(), "/state?sid=b", "LocalHost:" + port, "http://localhost:" + port).result_int(), 101);
	EXPECT_EQ(Upgrade(P(), "/state?sid=c", "localhost", "http://localhost").result_int(), 101)
	    << "the default port is implied on both sides";
	EXPECT_EQ(Upgrade(P(), "/ui?sid=d", host, std::nullopt).result_int(), 101) << "non-browser clients send no Origin";
	EXPECT_EQ(Get(P(), "/", { { "Origin", "http://evil.example" } }).result_int(), 200) << "plain HTTP is unaffected";
}

TEST_F(WebViewerListenerTest, ServesAssetsFromAssetsDir)
{
	Start();
	const auto pbr = Get(P(), "/assets/pbr.filamat");
	EXPECT_EQ(pbr.result_int(), 200);
	EXPECT_EQ(pbr.body(), "assets pbr") << "a dist file of the same name must not shadow the asset";
	EXPECT_EQ(Get(P(), "/assets/Font[wght].ttf").body(), "font");
	EXPECT_EQ(Get(P(), "/assets/index.html").result_int(), 404) << "/assets/ never serves the dist dir";
	EXPECT_EQ(Get(P(), "/assets/").result_int(), 404);
	EXPECT_EQ(Get(P(), "/pbr.filamat").body(), "dist pbr");
}

TEST_F(WebViewerListenerTest, RejectsPathTraversal)
{
	Start();
	for (const std::string target : { "/../secret.txt", "/assets/../../secret.txt", "/assets/../index.html", "/..",
	                                  "/assets/..", "/assets/../assets/../../secret.txt" }) {
		const auto res = Get(P(), target);
		EXPECT_EQ(res.result_int(), 403) << target;
		EXPECT_NE(res.body(), "secret") << target;
	}
	const std::string absolute = "/" + (root_ / "secret.txt").string();
	EXPECT_NE(Get(P(), absolute).result_int(), 200) << absolute;
	EXPECT_NE(Get(P(), "/assets" + absolute).result_int(), 200);
}

TEST_F(WebViewerListenerTest, ModelEndpointMatchesStore)
{
	WebViewerListener &listener = Start();
	EXPECT_EQ(Get(P(), "/model").result_int(), 404);

	const std::string bundle = "model-bundle-bytes";
	const std::uint32_t crc  = listener.SetModel(AsBytes(bundle));
	EXPECT_EQ(crc, static_cast<std::uint32_t>(
	                   ::crc32(0L, reinterpret_cast<const Bytef *>(bundle.data()), static_cast<uInt>(bundle.size()))));

	const auto current = Get(P(), "/model");
	EXPECT_EQ(current.result_int(), 200);
	EXPECT_EQ(current.body(), bundle);
	EXPECT_EQ(current[http::field::cache_control], "no-store");
	EXPECT_EQ(current.count("Access-Control-Allow-Origin"), 0u) << "no other site may read the model";
	EXPECT_EQ(Get(P(), "/model?total_bytes").body(), "{\"total_bytes\": 18}");
	EXPECT_EQ(Get(P(), "/model?offset_bytes=6&size_bytes=6").body(), "bundle");

	const auto addressed = Get(P(), "/model?crc32=" + std::to_string(crc));
	EXPECT_EQ(addressed.body(), bundle);
	EXPECT_EQ(addressed[http::field::cache_control], "public, max-age=31536000, immutable");
	EXPECT_EQ(addressed.count("Access-Control-Allow-Origin"), 0u);
	EXPECT_EQ(Get(P(), "/model?crc32=abc").result_int(), 400);
}

// ---- /state ----

TEST_F(WebViewerListenerTest, StateStreamsLatestPayload)
{
	WebViewerListener &listener = Start();
	listener.PublishState(AsBytes("before any browser"));
	WsClient client(P(), "/state?sid=a");
	ASSERT_TRUE(WaitFor([&] { return listener.ClientCount() == 1; }));
	listener.PublishState(AsBytes("#1"));
	EXPECT_EQ(client.ReadBinary(), "#1") << "a payload published with no browser must not be kept";
	client.SendText("state_ack");

	constexpr int kLast = 30;
	for (int i = 2; i <= kLast; ++i) {
		listener.PublishState(AsBytes("#" + std::to_string(i)));
	}
	int previous = 1;
	while (previous < kLast) {
		const auto payload = client.ReadBinary();
		ASSERT_TRUE(payload) << "the newest payload never arrived";
		const int index = std::stoi(payload->substr(1));
		EXPECT_GT(index, previous) << "payloads go out in order and never twice";
		previous = index;
		client.SendText("state_ack");
	}
}

TEST_F(WebViewerListenerTest, ModelChangeDropsTheOldModelsState)
{
	WebViewerListener &listener = Start();
	listener.SetModel(AsBytes("old model"));
	{
		WsClient first(P(), "/state?sid=a");
		ASSERT_TRUE(WaitFor([&] { return listener.ClientCount() == 1; }));
		listener.PublishState(AsBytes("old state"));
		ASSERT_EQ(first.ReadBinary(), "old state");
		first.Close();
	}
	ASSERT_TRUE(WaitFor([&] { return listener.ClientCount() == 0; }));

	// A reload while no browser is connected: the next browser must not start from the previous model's state.
	listener.SetModel(AsBytes("new model"));
	WsClient next(P(), "/state?sid=b");
	// Admission queues the roster and then the latest state, so once the roster arrived any kept state is queued.
	const auto roster = next.Read();
	ASSERT_TRUE(roster && roster->text && roster->data.rfind("viewers=", 0) == 0) << "no roster first on admission";
	listener.PublishState(AsBytes("new state"));
	EXPECT_EQ(next.ReadBinary(), "new state") << "a browser joining after a reload got the previous model's state";
}

TEST_F(WebViewerListenerTest, StateAckFlowControl)
{
	WebViewerListener &listener = Start();
	WsClient silent(P(), "/state?sid=silent");
	WsClient acking(P(), "/state?sid=acking");
	ASSERT_TRUE(WaitFor([&] { return listener.ClientCount() == 2; }));

	// The acking browser receiving payload i proves the listener handled the wake for i on every socket.
	constexpr int kLast = 24;
	for (int i = 1; i <= kLast; ++i) {
		const std::string payload = "#" + std::to_string(i);
		listener.PublishState(AsBytes(payload));
		ASSERT_EQ(acking.ReadBinary(), payload);
		acking.SendText("state_ack");
	}

	// The silent browser got a window of payloads and then nothing; one ack releases only the newest.
	silent.SendText("state_ack");
	std::vector<int> received;
	while (received.empty() || received.back() != kLast) {
		const auto payload = silent.ReadBinary();
		ASSERT_TRUE(payload) << "the ack did not release the newest payload";
		received.push_back(std::stoi(payload->substr(1)));
	}
	// Latest wins: a payload superseded while the previous write is still in flight is skipped, so the window is
	// increasing from the first payload but not necessarily consecutive.
	ASSERT_GE(received.size(), 2u);
	EXPECT_EQ(received.front(), 1) << "the window starts with the oldest payload";
	for (std::size_t i = 0; i + 1 < received.size(); ++i) {
		EXPECT_LT(received[i], received[i + 1]) << "payloads go out in order and never twice";
	}
	EXPECT_LE(received.size() - 1, 8u) << "more payloads than the send window went out without an ack";
}

TEST_F(WebViewerListenerTest, RequestControlGetsNoGrantWhileTaken)
{
	StartWithUi();
	const auto holder = ClaimUi("a");
	WsClient spectator(P(), "/state?sid=b");
	spectator.SendText("request_control");
	ExpectNoGrant(Barrier(spectator));
}

TEST_F(WebViewerListenerTest, RequestControlGrantsWhenVacant)
{
	StartWithUi();
	WsClient spectator(P(), "/state?sid=b");
	spectator.SendText("request_control");
	std::optional<std::string> text;
	while ((text = spectator.ReadText()) && text->rfind("viewers=", 0) == 0) {
	}
	EXPECT_EQ(text, "grant");

	const auto other = Ws("/ui?sid=c");
	EXPECT_FALSE(other->Read());
	EXPECT_EQ(other->CloseCode(), 4001) << "the slot is reserved for the granted page";
	ClaimUi("b");
}

TEST_F(WebViewerListenerTest, ForceControlIgnoredWhenNativeActive)
{
	ASSERT_EQ(registry_.Register(1, ViewerKind::Native), ViewerRole::Active);
	WebViewerListener &listener = StartWithUi();
	WsClient holder_state(P(), "/state?sid=a");
	const auto holder = ClaimUi("a");
	ASSERT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive);
	WsClient spectator(P(), "/state?sid=b");

	// Web never steals Native Active: not from the /ui holder, and a spectator gets no /ui from it either.
	holder_state.SendText("force_control");
	spectator.SendText("force_control");
	spectator.SendText("leave_queue");
	ExpectNoGrant(Barrier(spectator));
	Barrier(holder_state);
	EXPECT_EQ(registry_.Role(1), ViewerRole::Active);
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive);

	holder->SendBinary(Input());
	const UiFrameBatch batch = TakeFrameAfterInput();
	ASSERT_TRUE(listener.UiWindowOpen());
	Publish(batch);
	ExpectBatch(*holder, batch);
}

TEST_F(WebViewerListenerTest, ForceControlStealsWebActiveWhenAllowed)
{
	// Another Web viewer holds Active; the page that holds /ui is Passive until it forces control.
	ASSERT_EQ(registry_.Register(7, ViewerKind::Web), ViewerRole::Active);
	StartWithUi();
	WsClient state(P(), "/state?sid=a");
	const auto ui = ClaimUi("a");
	ASSERT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive);

	state.SendText("request_control");
	Barrier(state);
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive)
	    << "request_control takes a vacant slot only, never a steal";
	EXPECT_EQ(registry_.Role(7), ViewerRole::Active);

	WsClient forcing(P(), "/state?sid=a");
	forcing.SendText("force_control");
	Barrier(forcing);
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active);
	EXPECT_EQ(registry_.Role(7), ViewerRole::Passive) << "the prior holder stays registered, Passive";
	EXPECT_EQ(registry_.ActiveSlot(), ActiveSlotState::Occupied);
}

TEST_F(WebViewerListenerTest, ForceControlHandoffsUiFromWebActiveToOtherBrowser)
{
	StartWithUi();
	WsClient first_state(P(), "/state?sid=a");
	const auto first_ui = ClaimUi("a");
	ASSERT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active);

	WsClient second_state(P(), "/state?sid=b");
	second_state.SendText("request_control");
	ExpectNoGrant(Barrier(second_state));
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active) << "request_control never steals";

	WsClient stealer(P(), "/state?sid=b");
	stealer.SendText("force_control");
	std::optional<std::string> text;
	while ((text = stealer.ReadText()) && text->rfind("viewers=", 0) == 0) {
	}
	EXPECT_EQ(text, "grant");

	EXPECT_FALSE(first_ui->Read());
	EXPECT_EQ(first_ui->CloseCode(), 4001) << "the prior holder's /ui is closed as taken";

	const auto second_ui = ClaimUi("b");
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active);
	EXPECT_EQ(registry_.ActiveSlot(), ActiveSlotState::Occupied);

	// The prior holder is a spectator now: its force_control steals back.
	WsClient former(P(), "/state?sid=a");
	former.SendText("force_control");
	while ((text = former.ReadText()) && text->rfind("viewers=", 0) == 0) {
	}
	EXPECT_EQ(text, "grant");
	EXPECT_FALSE(second_ui->Read());
	EXPECT_EQ(second_ui->CloseCode(), 4001);
}

TEST_F(WebViewerListenerTest, ForceControlOnVacantSlotTakesIt)
{
	// A native viewer is registered but Passive, and the slot is vacant: the Web /ui holder falls through to Take.
	ASSERT_EQ(registry_.Register(1, ViewerKind::Native), ViewerRole::Active);
	ASSERT_EQ(registry_.Register(2, ViewerKind::Native), ViewerRole::Passive);
	ASSERT_TRUE(registry_.Unregister(1));
	StartWithUi();
	WsClient state(P(), "/state?sid=a");
	const auto ui = ClaimUi("a");
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive)
	    << "joining never fills a vacated slot";

	state.SendText("force_control");
	Barrier(state);
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active);
	EXPECT_EQ(registry_.Role(2), ViewerRole::Passive);
}

TEST_F(WebViewerListenerTest, RequestControlTakesVacantSlotWhileNativePassive)
{
	ASSERT_EQ(registry_.Register(1, ViewerKind::Native), ViewerRole::Active);
	ASSERT_EQ(registry_.Register(2, ViewerKind::Native), ViewerRole::Passive);
	ASSERT_TRUE(registry_.Unregister(1));
	StartWithUi();
	WsClient state(P(), "/state?sid=a");
	state.SendText("request_control");
	std::optional<std::string> text;
	while ((text = state.ReadText()) && text->rfind("viewers=", 0) == 0) {
	}
	ASSERT_EQ(text, "grant");

	const auto ui = ClaimUi("a");
	EXPECT_TRUE(WaitFor([&] { return registry_.Role(WebViewerListener::kUiHolderId) == ViewerRole::Active; }))
	    << "the granted page takes the vacant slot even with a Passive native viewer connected";
	EXPECT_EQ(registry_.Role(2), ViewerRole::Passive);
}

TEST_F(WebViewerListenerTest, FirstUiClaimBecomesActiveWhenAlone)
{
	WebViewerListener &listener = StartWithUi();
	WsClient spectator(P(), "/state?sid=b");
	WsClient state(P(), "/state?sid=a");
	ASSERT_TRUE(WaitFor([&] { return listener.ClientCount() == 2; }));
	const auto first = SessionTable::kFirstConnectionId;
	EXPECT_EQ(registry_.Role(first), ViewerRole::Passive) << "a /state session alone never takes the slot";
	EXPECT_EQ(registry_.Role(first + 1), ViewerRole::Passive);
	EXPECT_EQ(registry_.ActiveSlot(), ActiveSlotState::Vacant);

	const auto ui = ClaimUi("a");
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active);
	EXPECT_EQ(registry_.Role(first), ViewerRole::Passive);
	EXPECT_EQ(registry_.Role(first + 1), ViewerRole::Passive);
}

TEST_F(WebViewerListenerTest, FirstUiClaimStaysPassiveWhenWebActiveNotAllowed)
{
	ViewerRegistry passive_only(false);
	listener_ = std::make_unique<WebViewerListener>(options_, passive_only);
	listener_->Start();
	listener_->AttachUiPort(&UiPort());
	WsClient state(P(), "/state?sid=a");
	const auto ui = ClaimUi("a");
	state.SendText("request_control");
	state.SendText("force_control");
	Barrier(state);
	EXPECT_EQ(passive_only.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive);
	EXPECT_EQ(passive_only.ActiveSlot(), ActiveSlotState::Vacant);

	const auto drop = Ws("/drop?sid=a");
	drop->SendBinary(AsBytes("file"));
	EXPECT_FALSE(drop->Read());
	EXPECT_EQ(drop->CloseCode(), 4004);
	listener_.reset(); // before `passive_only` goes away
}

TEST_F(WebViewerListenerTest, DemotionKeepsUiSlotPassive)
{
	StartWithUi();
	WsClient state(P(), "/state?sid=a");
	const auto holder = ClaimUi("a");
	ASSERT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active);

	// A native viewer joins, then takes Active from the Web holder.
	ASSERT_EQ(registry_.Register(1, ViewerKind::Native), ViewerRole::Passive);
	ASSERT_TRUE(registry_.TryStealControl(1));
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive);

	// The browser is still the /ui holder: its session lives and no other page gets the slot.
	const auto other = Ws("/ui?sid=b");
	EXPECT_FALSE(other->Read());
	EXPECT_EQ(other->CloseCode(), 4001);
	holder->SendBinary(Input());
	TakeFrameAfterInput();
	std::optional<std::string> roster;
	state.SendText("heartbeat");
	while ((roster = state.ReadText()) && roster->find("role=controller") == std::string::npos) {
	}
	EXPECT_TRUE(roster) << "the demoted holder is still the controller of the /ui slot";

	// Its /drop is refused while it is Passive, and force_control cannot take Active back from Native.
	const auto drop = Ws("/drop?sid=a");
	drop->SendBinary(AsBytes("file"));
	EXPECT_FALSE(drop->Read());
	EXPECT_EQ(drop->CloseCode(), 4004);
	state.SendText("force_control");
	Barrier(state);
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive);
	EXPECT_EQ(registry_.Role(1), ViewerRole::Active);
}

TEST_F(WebViewerListenerTest, ClientBeyondSpectatorCapClosesWith4002)
{
	WebViewerListener &listener = Start();
	std::vector<std::unique_ptr<WsClient>> clients;
	clients.push_back(Ws("/state?sid=s0"));
	const auto roster = clients[0]->ReadText();
	ASSERT_TRUE(roster);
	const auto key = roster->find("max_spectators=");
	ASSERT_NE(key, std::string::npos) << *roster;
	const int max_spectators = std::stoi(roster->substr(key + 15));

	// The holder plus max_spectators spectators fit.
	for (int i = 1; i <= max_spectators; ++i) {
		clients.push_back(Ws("/state?sid=s" + std::to_string(i)));
	}
	ASSERT_TRUE(WaitFor([&] { return listener.ClientCount() == max_spectators + 1; }));

	const auto extra = Ws("/state?sid=extra");
	EXPECT_FALSE(extra->ReadText());
	EXPECT_EQ(extra->CloseCode(), 4002);
	EXPECT_EQ(extra->CloseReason(), "session full");

	const auto reconnect = Ws("/state?sid=s0");
	EXPECT_TRUE(reconnect->ReadText()) << "a known page reconnecting uses no new slot";
	EXPECT_EQ(listener.ClientCount(), max_spectators + 1);
}

// ---- /ui and /drop ----

TEST_F(WebViewerListenerTest, UiClaimsWhenVacant)
{
	WebViewerListener &listener = StartWithUi();
	WsClient state(P(), "/state?sid=a");
	const auto first = state.ReadText();
	ASSERT_TRUE(first);
	EXPECT_NE(first->find("role=spectator"), std::string::npos) << *first;

	const auto ui = ClaimUi("a");
	EXPECT_TRUE(UiPort().PushInput(Input()));
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active) << "alone, the first /ui is Active";
	EXPECT_TRUE(listener.UiWindowOpen());
	std::optional<std::string> roster;
	while ((roster = state.ReadText()) && roster->find("role=controller") == std::string::npos) {
	}
	EXPECT_TRUE(roster) << "the holder's roster never said controller";
}

TEST_F(WebViewerListenerTest, SecondUiGets4001)
{
	StartWithUi();
	const auto holder = ClaimUi("a");
	for (const std::string sid : { "b", "a", "c" }) {
		const auto other = Ws("/ui?sid=" + sid);
		EXPECT_FALSE(other->Read()) << sid;
		EXPECT_EQ(other->CloseCode(), 4001) << sid;
		EXPECT_EQ(other->CloseReason(), "controller slot taken") << sid;
	}
	EXPECT_TRUE(UiPort().PushInput(Input())) << "a rejected tab of the holder's page must not end its session";
}

TEST_F(WebViewerListenerTest, UiClosesWith4001WhenNoPortAttached)
{
	WebViewerListener &listener = Start();
	auto ui                     = Ws("/ui?sid=a");
	EXPECT_FALSE(ui->Read());
	EXPECT_EQ(ui->CloseCode(), 4001);
	EXPECT_EQ(ui->CloseReason(), "controller unavailable");

	listener.AttachUiPort(&UiPort());
	listener.DetachUiPort();
	ui = Ws("/ui?sid=a");
	EXPECT_FALSE(ui->Read());
	EXPECT_EQ(ui->CloseCode(), 4001);
}

TEST_F(WebViewerListenerTest, UiFrameReachesHolderOnly)
{
	WebViewerListener &listener = StartWithUi();
	WsClient spectator(P(), "/state?sid=b");
	WsClient holder_state(P(), "/state?sid=a");
	const auto holder = ClaimUi("a");
	holder->SendBinary(Input());
	const UiFrameBatch batch = TakeFrameAfterInput();
	ASSERT_TRUE(listener.UiWindowOpen());
	Publish(batch);
	ExpectBatch(*holder, batch);
	EXPECT_FALSE(listener.UiWindowOpen()) << "the batch is in flight until acked";

	for (WsClient *client : { &spectator, &holder_state }) {
		for (const auto &m : Barrier(*client)) {
			EXPECT_TRUE(m.text) << "a UI message reached a /state socket";
		}
	}
}

TEST_F(WebViewerListenerTest, UiInputReachesWebContextOnly)
{
	StartWithUi();
	const auto holder = ClaimUi("a");
	WsClient spectator(P(), "/state?sid=b");
	spectator.SendBinary(Input());
	Barrier(spectator);

	int builds = 0;
	UiPort().DriveFrame([&] { ++builds; });
	EXPECT_EQ(builds, 0) << "input sent on /state reached the UI";

	holder->SendBinary(Input());
	EXPECT_TRUE(WaitFor([&] {
		UiPort().DriveFrame([&] { ++builds; });
		return builds > 0;
	})) << "the holder's input never reached the UI";
}

// The binary /state message is the browser's camera: only the Active /ui holder's reaches the host, newest first.
TEST_F(WebViewerListenerTest, OnlyTheActiveHoldersCameraMessageIsQueued)
{
	WebViewerListener &listener = StartWithUi();
	WsClient spectator(P(), "/state?sid=b");
	WsClient holder_state(P(), "/state?sid=a");
	const auto holder = ClaimUi("a");
	ASSERT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active);
	const auto first  = AsBytes(std::string(72, 'f'));
	const auto second = AsBytes(std::string(72, 's'));

	spectator.SendBinary(first);
	Barrier(spectator);
	EXPECT_FALSE(listener.TakeClientCamera()) << "a spectator's camera was queued";

	holder_state.SendBinary(first);
	holder_state.SendBinary(second);
	Barrier(holder_state);
	const auto taken = listener.TakeClientCamera();
	ASSERT_TRUE(taken) << "the Active holder's camera was dropped";
	EXPECT_EQ(AsString(*taken), AsString(second)) << "the newest camera wins";
	EXPECT_FALSE(listener.TakeClientCamera()) << "a camera is taken once";
}

TEST_F(WebViewerListenerTest, PassiveHoldersCameraMessageIsDropped)
{
	WebViewerListener &listener = StartWithUi();
	WsClient holder_state(P(), "/state?sid=a");
	const auto holder = ClaimUi("a");
	ASSERT_EQ(registry_.Register(1, ViewerKind::Native), ViewerRole::Passive);
	ASSERT_TRUE(registry_.TryStealControl(1));
	ASSERT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive);

	holder_state.SendBinary(AsBytes(std::string(72, 'p')));
	Barrier(holder_state);
	EXPECT_FALSE(listener.TakeClientCamera()) << "a Passive holder's camera was queued";
}

TEST_F(WebViewerListenerTest, DropAcceptedOnlyForActiveUiHolder)
{
	StartWithUi();
	const auto holder = ClaimUi("a");
	ASSERT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Active);

	// The Active /ui holder's drop stays open until its end marker. The oversized text frame ends it with 1008, so a
	// close of 4004 would mean it was refused.
	const auto accepted = Ws("/drop?sid=a");
	accepted->SendBinary(DropFrame("a.xml", "<mujoco/>"));
	EXPECT_EQ(Barrier(*accepted).size(), 0u);
	EXPECT_EQ(accepted->CloseCode(), 1008);

	// Anyone else, and an unclaimed sid, is refused.
	for (const std::string sid : { "b", "ghost" }) {
		const auto drop = Ws("/drop?sid=" + sid);
		drop->SendBinary(AsBytes("file"));
		EXPECT_FALSE(drop->Read());
		EXPECT_EQ(drop->CloseCode(), 4004) << sid;
	}

	// Passive holder: refused.
	ASSERT_EQ(registry_.Register(1, ViewerKind::Native), ViewerRole::Passive);
	ASSERT_TRUE(registry_.TryStealControl(1));
	const auto passive = Ws("/drop?sid=a");
	passive->SendBinary(AsBytes("file"));
	EXPECT_FALSE(passive->Read());
	EXPECT_EQ(passive->CloseCode(), 4004);
}

TEST_F(WebViewerListenerTest, DropClosedWhenHolderLosesActive)
{
	StartWithUi();
	const auto holder = ClaimUi("a");
	const auto drop   = Ws("/drop?sid=a");
	drop->SendBinary(DropFrame("a.xml", "<mujoco/>"));
	ASSERT_EQ(registry_.Register(1, ViewerKind::Native), ViewerRole::Passive);
	ASSERT_TRUE(registry_.TryStealControl(1));
	drop->SendBinary(DropFrame("b.xml", "<mujoco/>"));
	EXPECT_FALSE(drop->Read());
	EXPECT_EQ(drop->CloseCode(), 4004) << "a demoted holder's open drop socket is closed on its next message";
}

/// Sends `files` as the stock client does (one frame each, then the empty end marker) and waits for the server's
/// close; returns the close code.
int DropFiles(WsClient &drop, const std::vector<std::pair<std::string, std::string>> &files, bool end_marker = true)
{
	for (const auto &[name, content] : files) {
		drop.SendBinary(DropFrame(name, content));
	}
	if (end_marker) {
		drop.SendBinary(Bytes{});
	}
	drop.ReadUntilClose();
	return drop.CloseCode();
}

TEST_F(WebViewerListenerTest, DropOfCompleteFileSetIsTakenOnce)
{
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	EXPECT_FALSE(listener.TakeDroppedModel()) << "nothing dropped yet";

	// Larger than any /ui message: the drop socket carries whole files.
	const std::string big_mesh(200 * 1024, 'm');
	const auto drop = Ws("/drop?sid=a");
	EXPECT_EQ(
	    DropFiles(*drop, { { "robot/scene.xml", "<mujoco model=\"dropped\"/>" }, { "robot/mesh/a.stl", big_mesh } }),
	    1000);

	std::optional<std::string> root;
	ASSERT_TRUE(WaitFor([&] { return (root = listener.TakeDroppedModel()).has_value(); })) << "the drop never arrived";
	EXPECT_EQ(fs::path(*root).filename(), "scene.xml");
	std::ifstream model(*root);
	ASSERT_TRUE(model) << *root;
	EXPECT_EQ(std::string(std::istreambuf_iterator<char>(model), {}), "<mujoco model=\"dropped\"/>");
	const fs::path mesh = fs::path(*root).parent_path() / "mesh" / "a.stl";
	ASSERT_TRUE(fs::exists(mesh)) << "assets next to the model must arrive too";
	EXPECT_EQ(fs::file_size(mesh), big_mesh.size());
	EXPECT_FALSE(listener.TakeDroppedModel()) << "a drop is delivered once";

	// The next drop replaces the previous one's files.
	const auto second = Ws("/drop?sid=a");
	EXPECT_EQ(DropFiles(*second, { { "other.urdf", "<robot name=\"r\"/>" } }), 1000);
	std::optional<std::string> next;
	ASSERT_TRUE(WaitFor([&] { return (next = listener.TakeDroppedModel()).has_value(); }));
	EXPECT_EQ(fs::path(*next).filename(), "other.urdf");
	EXPECT_TRUE(fs::exists(*root)) << "the model that is loaded keeps its files until a later drop has replaced it";

	const auto third = Ws("/drop?sid=a");
	EXPECT_EQ(DropFiles(*third, { { "third.xml", "<mujoco/>" } }), 1000);
	std::optional<std::string> last;
	ASSERT_TRUE(WaitFor([&] { return (last = listener.TakeDroppedModel()).has_value(); }));
	EXPECT_FALSE(fs::exists(*root)) << "older drops' temp files must be removed";
	EXPECT_TRUE(fs::exists(*next));

	listener_.reset();
	EXPECT_FALSE(fs::exists(*last)) << "the listener removes the drop's temp files when it stops";
	EXPECT_FALSE(fs::exists(*next));
}

TEST_F(WebViewerListenerTest, DropPicksTheRootModelLikeTheStockViewer)
{
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	const auto root_of          = [&](const std::vector<std::pair<std::string, std::string>> &files) {
      const auto drop = Ws("/drop?sid=a");
      EXPECT_EQ(DropFiles(*drop, files), 1000);
      std::optional<std::string> root;
      EXPECT_TRUE(WaitFor([&] { return (root = listener.TakeDroppedModel()).has_value(); }));
      return root.value_or("");
	};
	const auto ends_with = [](const std::string &path, const std::string &tail) {
		return path.size() > tail.size() && path.compare(path.size() - tail.size(), tail.size(), tail) == 0 &&
		       path[path.size() - tail.size() - 1] == '/';
	};
	// The only loadable file wins; other file types are assets.
	EXPECT_TRUE(ends_with(root_of({ { "m.xml", "<mujoco/>" }, { "tex.png", "png" } }), "m.xml"));
	// Shallowest depth first; at one depth: named after its folder, then scene.xml, then alphabetical.
	EXPECT_TRUE(ends_with(root_of({ { "deep/x.xml", "<mujoco/>" }, { "b.xml", "<mujoco/>" }, { "a.xml", "<mujoco/>" } }),
	                      "a.xml"));
	EXPECT_TRUE(ends_with(root_of({ { "cards/other.xml", "<mujoco/>" }, { "cards/cards.xml", "<mujoco/>" } }),
	                      "cards/cards.xml"));
	EXPECT_TRUE(ends_with(root_of({ { "a.xml", "<mujoco/>" }, { "scene.xml", "<mujoco/>" } }), "scene.xml"));
	EXPECT_TRUE(ends_with(root_of({ { "robot.URDF", "<robot/>" }, { "robot.srdf", "<robot/>" } }), "robot.URDF"))
	    << "an SRDF is a companion of the URDF, never the root";
}

TEST_F(WebViewerListenerTest, BadDropsAreRefusedAndDeliverNothing)
{
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	using Files                 = std::vector<std::pair<std::string, std::string>>;
	const Files escaping        = { { "../evil.xml", "<mujoco/>" } };
	const Files absolute        = { { "/etc/evil.xml", "<mujoco/>" } };
	const Files backslash       = { { "a\\b.xml", "<mujoco/>" } };
	const Files srdf_only       = { { "robot.srdf", "<robot/>" } };
	const Files no_files        = {};
	for (const Files &files : { escaping, absolute, backslash, srdf_only }) {
		const auto drop = Ws("/drop?sid=a");
		EXPECT_EQ(DropFiles(*drop, files), 1008) << files.front().first;
	}
	{
		const auto drop = Ws("/drop?sid=a");
		EXPECT_EQ(DropFiles(*drop, no_files), 1000) << "an empty drop is a no-op";
	}
	{
		// A drop that never reaches its end marker (the connection dies) is discarded whole.
		auto drop = Ws("/drop?sid=a");
		drop->SendBinary(DropFrame("half.xml", "<mujoco/>"));
		drop->Close();
	}
	// A malformed frame (name longer than the frame) is a protocol error, not silently skipped.
	{
		const auto drop = Ws("/drop?sid=a");
		drop->SendBinary(AsBytes("file"));
		drop->ReadUntilClose();
		EXPECT_EQ(drop->CloseCode(), 1008);
	}
	// Sync point: a good drop afterwards is the first and only thing delivered.
	const auto good = Ws("/drop?sid=a");
	EXPECT_EQ(DropFiles(*good, { { "good.xml", "<mujoco/>" } }), 1000);
	std::optional<std::string> root;
	ASSERT_TRUE(WaitFor([&] { return (root = listener.TakeDroppedModel()).has_value(); }));
	EXPECT_EQ(fs::path(*root).filename(), "good.xml");
	EXPECT_FALSE(fs::exists(fs::path(*root).parent_path().parent_path() / "evil.xml"));
}

TEST_F(WebViewerListenerTest, DropFromPassiveHolderDeliversNothing)
{
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	ASSERT_EQ(registry_.Register(1, ViewerKind::Native), ViewerRole::Passive);
	ASSERT_TRUE(registry_.TryStealControl(1));
	const auto drop = Ws("/drop?sid=a");
	EXPECT_EQ(DropFiles(*drop, { { "m.xml", "<mujoco/>" } }), 4004);
	EXPECT_FALSE(WaitFor([&] { return listener.TakeDroppedModel().has_value(); }, 200ms));
}

/// Small limits so the tests do not have to send hundreds of MiB.
void UseSmallDropLimits(WebViewerOptions &options)
{
	options.drop_limits.max_file_bytes  = 2048;
	options.drop_limits.max_total_bytes = 8192;
	options.drop_limits.max_files       = 8;
	options.drop_limits.max_name_bytes  = 64;
}

TEST_F(WebViewerListenerTest, DropRefusesABadNameWhenItArrivesNotAtTheEndMarker)
{
	UseSmallDropLimits(options_);
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	const auto drop             = Ws("/drop?sid=a");
	EXPECT_EQ(DropFiles(*drop, { { "../evil.xml", "<mujoco/>" } }, false), 1008)
	    << "the upload must stop at the bad name, not run on to its end marker";
	EXPECT_FALSE(WaitFor([&] { return listener.TakeDroppedModel().has_value(); }, 200ms));
}

TEST_F(WebViewerListenerTest, DropRefusesLongNamesAndTooManyFiles)
{
	UseSmallDropLimits(options_);
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	{
		const auto drop = Ws("/drop?sid=a");
		EXPECT_EQ(DropFiles(*drop, { { std::string(65, 'n') + ".xml", "<mujoco/>" } }, false), 1008)
		    << "a name above the limit";
	}
	{
		std::vector<std::pair<std::string, std::string>> files;
		for (int i = 0; i < 9; ++i) {
			files.emplace_back("f" + std::to_string(i) + ".xml", "<mujoco/>");
		}
		const auto drop = Ws("/drop?sid=a");
		EXPECT_EQ(DropFiles(*drop, files, false), 1008) << "more files than the limit, with no end marker sent";
	}
	EXPECT_FALSE(WaitFor([&] { return listener.TakeDroppedModel().has_value(); }, 200ms));
	{
		std::vector<std::pair<std::string, std::string>> files;
		for (int i = 0; i < 8; ++i) {
			files.emplace_back("g" + std::to_string(i) + ".xml", "<mujoco/>");
		}
		const auto drop = Ws("/drop?sid=a");
		EXPECT_EQ(DropFiles(*drop, files), 1000) << "exactly the limit is fine";
	}
}

TEST_F(WebViewerListenerTest, DropTotalCountsNamesAndFrameOverheadNotJustContent)
{
	UseSmallDropLimits(options_);
	options_.drop_limits.max_total_bytes = 400;
	WebViewerListener &listener          = StartWithUi();
	const auto holder                    = ClaimUi("a");
	// Eight empty files with 60-byte names: no content at all, but 64 bytes a frame, 512 in all.
	const auto drop = Ws("/drop?sid=a");
	for (int i = 0; i < 8; ++i) {
		drop->SendBinary(DropFrame(std::to_string(i) + std::string(59, 'x'), ""));
	}
	drop->ReadUntilClose();
	EXPECT_EQ(drop->CloseCode(), 1009) << "frames of empty files still count toward the total";
	EXPECT_FALSE(WaitFor([&] { return listener.TakeDroppedModel().has_value(); }, 200ms));
}

TEST_F(WebViewerListenerTest, DropRefusesAFileAboveTheLimitWith1009)
{
	UseSmallDropLimits(options_);
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	const auto drop             = Ws("/drop?sid=a");
	// Content must fit the socket's read_message_max (max_file + 4 + max_name) so the
	// frame reaches OnDropMessage, which then refuses with 1009 for max_file_bytes.
	EXPECT_EQ(DropFiles(*drop, { { "big.xml", std::string(2050, 'x') } }, false), 1009);
	EXPECT_FALSE(WaitFor([&] { return listener.TakeDroppedModel().has_value(); }, 200ms));

	const auto fits = Ws("/drop?sid=a");
	EXPECT_EQ(DropFiles(*fits, { { "ok.xml", std::string(2000, ' ') + "<mujoco/>" } }), 1000);
}

TEST_F(WebViewerListenerTest, OnlyTheActiveHoldersDropSocketGetsTheLargeMessageLimit)
{
	UseSmallDropLimits(options_);
	std::mutex log_mutex;
	std::string log;
	options_.log_debug = [&](const std::string &line) {
		const std::lock_guard<std::mutex> lock(log_mutex);
		log += line + "\n";
	};
	StartWithUi();
	const auto holder = ClaimUi("a");
	const auto has    = [&](const std::string &text) {
      const std::lock_guard<std::mutex> lock(log_mutex);
      return log.find(text) != std::string::npos;
	};
	// Not the holder: refused, and the socket never takes a message above the common 4 KiB limit, so a stranger
	// cannot make the host buffer a whole-file message.
	const auto stranger = Ws("/drop?sid=ghost");
	stranger->ReadUntilClose();
	EXPECT_EQ(stranger->CloseCode(), 4004);
	EXPECT_TRUE(WaitFor([&] { return has("[web] /drop refused; message limit 4096 bytes"); }));
	EXPECT_FALSE(has("from the Active holder"));

	// The holder gets room for one file at the limit plus its prefix and name: 2048 + 4 + 64.
	const auto drop = Ws("/drop?sid=a");
	EXPECT_EQ(DropFiles(*drop, { { "m.xml", "<mujoco/>" } }), 1000);
	EXPECT_TRUE(has("[web] /drop from the Active holder; message limit 2116 bytes"));

	// A stranger's oversized frame still ends in the refusal.
	const auto big = Ws("/drop?sid=ghost");
	big->SendBinary(Bytes(6000, std::byte{ 'x' }));
	big->ReadUntilClose();
	EXPECT_EQ(big->CloseCode(), 4004);
}

TEST_F(WebViewerListenerTest, OfferedDownloadIsServedAsAttachment)
{
	WebViewerListener &listener = StartWithUi();
	EXPECT_EQ(Get(P(), "/download").result_int(), 404) << "nothing offered yet";
	EXPECT_THROW(listener.OfferDownload("saved.xml", AsBytes("x")), std::runtime_error)
	    << "no /ui holder to open the download in";

	// A browser sends its page origin; the stock client opens only absolute URLs.
	const std::string origin = "http://127.0.0.1:" + std::to_string(P());
	const std::string host   = "127.0.0.1:" + std::to_string(P());
	WsClient holder(P(), "/ui?sid=a", { { "Origin", origin }, { "Host", host } });
	holder.SendBinary(Hello());
	ASSERT_TRUE(holder.Read());

	const std::string xml = "<mujoco model=\"saved\"/>";
	const std::string url = listener.OfferDownload("saved.xml", AsBytes(xml));
	EXPECT_EQ(url, origin + "/download");
	auto res = Get(P(), "/download");
	ASSERT_EQ(res.result_int(), 200);
	EXPECT_EQ(res.body(), xml);
	EXPECT_EQ(std::string(res[http::field::content_disposition]), "attachment; filename=\"saved.xml\"");
	EXPECT_EQ(std::string(res[http::field::cache_control]), "no-store");

	// A newer offer replaces the older one; the filename cannot inject header syntax or paths.
	listener.OfferDownload("a/b\"\r\nX-Evil: 1.mjb", AsBytes("MJB"));
	res = Get(P(), "/download");
	ASSERT_EQ(res.result_int(), 200);
	EXPECT_EQ(res.body(), "MJB");
	EXPECT_EQ(res.find("X-Evil"), res.end());
	EXPECT_EQ(std::string(res[http::field::content_disposition]).find_first_of("/\r\n"), std::string::npos);
	EXPECT_THROW(listener.OfferDownload("", AsBytes("x")), std::invalid_argument);
	EXPECT_THROW(listener.OfferDownload("x.xml", {}), std::invalid_argument);
}

TEST_F(WebViewerListenerTest, PublishUiFrameWhileInFlightThrows)
{
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	holder->SendBinary(Input());
	const UiFrameBatch first = TakeFrameAfterInput();
	Publish(first);
	const UiFrameBatch second = TakeFrameAfterInput();
	EXPECT_FALSE(listener.UiWindowOpen());
	EXPECT_THROW(Publish(second), std::logic_error);
	EXPECT_THROW(listener.PublishUiFrame({}, second.frame_index, second.session_generation), std::invalid_argument);
}

TEST_F(WebViewerListenerTest, UiAckReopensWindow)
{
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	holder->SendBinary(Input());
	const UiFrameBatch first = TakeFrameAfterInput();
	Publish(first);
	ExpectBatch(*holder, first);

	// Acks of other frames leave the batch in flight. Nothing observable follows an ignored ack, so this waits.
	holder->SendText("ui_ack=" + std::to_string(first.frame_index + 1));
	holder->SendText("ui_ack=0");
	EXPECT_FALSE(WaitFor([&] { return listener.UiWindowOpen(); }, 300ms));

	holder->SendText("ui_ack=" + std::to_string(first.frame_index));
	EXPECT_TRUE(WaitFor([&] { return listener.UiWindowOpen(); }));
	const UiFrameBatch second = TakeFrameAfterInput();
	Publish(second);
	ExpectBatch(*holder, second);
}

TEST_F(WebViewerListenerTest, UiTimeoutReopensOnlyAfterHolderInput)
{
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	holder->SendBinary(Input());
	Publish(TakeFrameAfterInput());

	// The ack timeout itself is under test, so this test waits it out.
	std::this_thread::sleep_for(2200ms);
	EXPECT_FALSE(listener.UiWindowOpen()) << "no input since the send: a hidden tab gets no more frames";

	holder->SendBinary(Input());
	EXPECT_TRUE(WaitFor([&] { return listener.UiWindowOpen(); })) << "input after the send must reopen the window";
}

TEST_F(WebViewerListenerTest, StaleSessionBatchDiscarded)
{
	WebViewerListener &listener = StartWithUi();
	auto first                  = ClaimUi("a");
	first->SendBinary(Input());
	const UiFrameBatch stale = TakeFrameAfterInput();
	first.reset();
	ASSERT_TRUE(WaitFor([&] { return !registry_.Role(WebViewerListener::kUiHolderId); }));

	// No holder: the batch is discarded and nothing stays in flight.
	EXPECT_NO_THROW(Publish(stale));
	EXPECT_FALSE(listener.UiWindowOpen());

	const auto second = ClaimUi("b");
	ASSERT_TRUE(listener.UiWindowOpen());
	EXPECT_NO_THROW(Publish(stale));
	EXPECT_TRUE(listener.UiWindowOpen()) << "a discarded batch must not close the window";

	second->SendBinary(Input());
	const UiFrameBatch fresh = TakeFrameAfterInput();
	EXPECT_EQ(fresh.session_generation, stale.session_generation + 1);
	ASSERT_FALSE(fresh.messages.empty());
	EXPECT_EQ(static_cast<std::uint8_t>(fresh.messages.front()[6]), kKindTexture) << "a new session starts in full";
	Publish(fresh);
	ExpectBatch(*second, fresh);
}

TEST_F(WebViewerListenerTest, UiWithoutHelloClosesAfterTimeout)
{
	StartWithUi();
	const auto ui = Ws("/ui?sid=a");
	// The listener's 5 s Hello timeout is under test, so this waits it out.
	ui->SetReadTimeout(10s);
	ui->ReadUntilClose();
	EXPECT_EQ(ui->CloseCode(), 1008);
	EXPECT_EQ(ui->CloseReason(), "handshake timeout");
	ClaimUi("b");
}

TEST_F(WebViewerListenerTest, SlowBrowserClosedWith1008)
{
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	holder->SendBinary(Input());
	const UiFrameBatch frame = TakeFrameAfterInput();

	// One message more than the cap holds. The batch is queued in one go, before any write completes, so this does
	// not depend on how much the kernel buffers.
	constexpr std::size_t kMessage = std::size_t{ 1 } << 20;
	const std::vector<Bytes> batch(WebViewerListener::kMaxQueuedBytesPerSocket / kMessage + 1, Bytes(kMessage));
	listener.PublishUiFrame(batch, frame.frame_index, frame.session_generation);
	const auto received = holder->ReadUntilClose();
	EXPECT_EQ(holder->CloseCode(), 1008);
	EXPECT_EQ(holder->CloseReason(), "too slow");
	EXPECT_LE(received.size(), 1u) << "only the write in progress may finish; the unsent messages are dropped";

	EXPECT_TRUE(WaitFor([&] { return !registry_.Role(WebViewerListener::kUiHolderId); }));
	EXPECT_EQ(Get(P(), "/").result_int(), 200);
	ClaimUi("b");
}

TEST_F(WebViewerListenerTest, ListenerThreadErrorReachesHost)
{
	// A throwing log sink is a real way for a listener-thread handler to fail; no switch is needed.
	options_.log_debug = [](const std::string &message) {
		if (message.rfind("[web] browser connected", 0) == 0) {
			throw std::domain_error("log sink failed");
		}
	};
	WebViewerListener &listener = StartWithUi();
	WsClient state(P(), "/state?sid=a");
	state.ReadUntilClose();
	EXPECT_TRUE(WaitFor([&] {
		try {
			listener.UiWindowOpen();
			return false;
		} catch (const std::runtime_error &) {
			return true;
		}
	})) << "the host must learn that the listener stopped";
	EXPECT_THROW(listener.PublishState(AsBytes("x")), std::runtime_error);
	EXPECT_THROW(listener.PublishUiFrame({ AsBytes("x") }, 1, 1), std::runtime_error);
	EXPECT_THROW(listener.SetModel(AsBytes("m")), std::runtime_error);
	EXPECT_THROW(listener.ClientCount(), std::runtime_error);
	EXPECT_THROW(Get(P(), "/"), std::runtime_error) << "the listener stopped serving";

	EXPECT_THROW(listener.Stop(), std::domain_error) << "Stop rethrows the original exception";
	EXPECT_FALSE(registry_.Role(SessionTable::kFirstConnectionId)) << "Stop still ends the sessions";
	EXPECT_EQ(listener.Port(), 0);
	EXPECT_NO_THROW(listener.Stop());
}

TEST_F(WebViewerListenerTest, CleanupErrorKeepsTheListenerFailure)
{
	options_.log_debug = [](const std::string &message) {
		if (message.rfind("[web] browser connected", 0) == 0) {
			throw std::domain_error("log sink failed");
		}
	};
	WebViewerListener &listener = StartWithUi();
	WsClient state(P(), "/state?sid=a");
	state.ReadUntilClose();
	ASSERT_TRUE(WaitFor([&] {
		try {
			listener.UiWindowOpen();
			return false;
		} catch (const std::runtime_error &) {
			return true;
		}
	}));
	// Ending the session now fails on the registry mismatch.
	ASSERT_TRUE(registry_.Unregister(SessionTable::kFirstConnectionId));
	EXPECT_THROW(listener.Stop(), std::domain_error) << "a cleanup error must not replace the listener's failure";
}

TEST_F(WebViewerListenerTest, DestructorAfterNonStdFailureLogs)
{
	options_.log_debug = [](const std::string &message) {
		if (message.rfind("[web] browser connected", 0) == 0) {
			throw 42;
		}
	};
	WebViewerListener &listener = StartWithUi();
	WsClient state(P(), "/state?sid=a");
	state.ReadUntilClose();
	ASSERT_TRUE(WaitFor([&] {
		try {
			listener.UiWindowOpen();
			return false;
		} catch (const std::runtime_error &) {
			return true;
		}
	}));
	testing::internal::CaptureStderr();
	listener_.reset();
	EXPECT_NE(testing::internal::GetCapturedStderr().find("destroyed after an unknown error"), std::string::npos);
}

TEST_F(WebViewerListenerTest, DetachWaitsForInFlightPortCall)
{
	WebViewerListener &listener = StartWithUi();
	const auto holder           = ClaimUi("a");
	holder->SendBinary(Input());
	TakeFrameAfterInput();

	// Input keeps arriving, so port calls run on the listener thread while the port is detached and destroyed.
	std::atomic<bool> stop{ false };
	std::atomic<int> sent{ 0 };
	std::thread flood([&] {
		while (!stop && sent < 5000 && holder->SendBinary(Input())) {
			++sent;
		}
	});
	EXPECT_TRUE(WaitFor([&] { return sent > 100; }));
	listener.DetachUiPort();
	ui_port_.reset();
	stop = true;
	flood.join();

	EXPECT_FALSE(listener.UiWindowOpen());
	holder->ReadUntilClose();
	EXPECT_EQ(holder->CloseCode(), 4001);
	EXPECT_EQ(holder->CloseReason(), "controller unavailable");
	EXPECT_TRUE(WaitFor([&] { return !registry_.Role(WebViewerListener::kUiHolderId); }));
	const auto ui = Ws("/ui?sid=b");
	EXPECT_FALSE(ui->Read());
	EXPECT_EQ(ui->CloseCode(), 4001);
	EXPECT_EQ(Get(P(), "/").result_int(), 200);
}

// ---- Registry, robustness, lifecycle ----

TEST_F(WebViewerListenerTest, RegistryShowsClientsPassiveWeb)
{
	ASSERT_EQ(registry_.Register(1, ViewerKind::Native), ViewerRole::Active);
	WebViewerListener &listener = StartWithUi();
	auto a                      = Ws("/state?sid=a");
	auto b                      = Ws("/state?sid=b");
	ASSERT_TRUE(WaitFor([&] { return listener.ClientCount() == 2; }));
	const auto first = SessionTable::kFirstConnectionId;
	EXPECT_EQ(registry_.Role(first), ViewerRole::Passive);
	EXPECT_EQ(registry_.Role(first + 1), ViewerRole::Passive);

	auto ui = ClaimUi("a");
	EXPECT_EQ(registry_.Role(WebViewerListener::kUiHolderId), ViewerRole::Passive);
	a->SendText("request_control");
	a->SendText("force_control");
	Barrier(*a);
	EXPECT_EQ(registry_.Role(1), ViewerRole::Active) << "browser messages must not move the Active role";
	EXPECT_EQ(registry_.ActiveSlot(), ActiveSlotState::Occupied);

	ui.reset();
	b.reset();
	EXPECT_TRUE(WaitFor([&] { return !registry_.Role(WebViewerListener::kUiHolderId); }));
	EXPECT_TRUE(WaitFor([&] { return listener.ClientCount() == 0; }));
	EXPECT_FALSE(registry_.Role(first));
	EXPECT_FALSE(registry_.Role(first + 1));
	EXPECT_EQ(registry_.Role(1), ViewerRole::Active);
}

TEST_F(WebViewerListenerTest, MalformedFramesDoNotKillServer)
{
	WebViewerListener &listener = StartWithUi();
	EXPECT_EQ(RawExchange(P(), "GARBAGE\r\n\r\n").find("200 OK"), std::string::npos);
	EXPECT_NE(RawExchange(P(), "GET / HTTP/1.1\r\nX: " + std::string(40000, 'a') + "\r\n\r\n").find(" 431 "),
	          std::string::npos);
	EXPECT_EQ(RawExchange(P(), "POST / HTTP/1.1\r\nContent-Length: 4\r\n\r\nbody").find("200 OK"), std::string::npos);
	{
		WsClient state(P(), "/state?sid=m");
		state.SendBinary(AsBytes(std::string(100, '\x7f')));
		for (const char *text : { "max_spectators=0", "theme=dark", "\x01garbage", "" }) {
			state.SendText(text);
		}
		Barrier(state);
	}
	{
		WsClient state(P(), "/state?sid=m2");
		state.SendBinary(AsBytes(std::string(5000, 'x')));
		state.ReadUntilClose();
		EXPECT_EQ(state.CloseCode(), 1009);
	}
	for (const bool text : { true, false }) {
		const auto ui = Ws("/ui?sid=u");
		text ? ui->SendText("hello?") : ui->SendBinary(AsBytes("junkjunk"));
		ui->ReadUntilClose();
		EXPECT_EQ(ui->CloseCode(), 1008) << (text ? "text" : "binary") << " Hello";
	}
	{
		const auto unknown = Ws("/nope");
		unknown->ReadUntilClose();
		EXPECT_EQ(unknown->CloseCode(), 1008);
	}
	{
		const auto holder = ClaimUi("u");
		holder->SendBinary(AsBytes(std::string(50, '\x01')));
		holder->SendBinary(Input());
		TakeFrameAfterInput();
	}

	EXPECT_EQ(Get(P(), "/").result_int(), 200);
	WsClient after(P(), "/state?sid=z");
	EXPECT_TRUE(after.ReadText());
	EXPECT_TRUE(WaitFor([&] { return listener.ClientCount() == 1; }));
}

TEST_F(WebViewerListenerTest, StopWithClientsConnectedReturns)
{
	WebViewerListener &listener = StartWithUi();
	WsClient state(P(), "/state?sid=a");
	WsClient never_reads(P(), "/state?sid=b");
	const auto ui = ClaimUi("a");
	net::io_context ioc;
	tcp::socket stuck(ioc);
	stuck.connect(Loopback(P()));
	net::write(stuck, net::buffer(std::string("GET / HTTP/1.1\r\n")));
	ASSERT_TRUE(WaitFor([&] { return listener.ClientCount() == 2; }));

	const auto start = std::chrono::steady_clock::now();
	listener.Stop();
	EXPECT_LT(std::chrono::steady_clock::now() - start, 4s);

	state.ReadUntilClose();
	EXPECT_EQ(state.CloseCode(), 1001);
	ui->ReadUntilClose();
	EXPECT_EQ(ui->CloseCode(), 1001);
	EXPECT_FALSE(registry_.Role(WebViewerListener::kUiHolderId));
	EXPECT_FALSE(registry_.Role(SessionTable::kFirstConnectionId));
	EXPECT_FALSE(UiPort().PushInput(Input()));
	EXPECT_EQ(listener.ClientCount(), 0);
	EXPECT_EQ(listener.Port(), 0);
	EXPECT_NO_THROW(listener.Stop());
}

TEST_F(WebViewerListenerTest, StartFailsOnBusyPort)
{
	WebViewerListener &first = Start();
	WebViewerOptions options = options_;
	options.port             = first.Port();
	WebViewerListener second(options, registry_);
	EXPECT_THROW(second.Start(), std::runtime_error);
	EXPECT_EQ(second.Port(), 0);
}

TEST_F(WebViewerListenerTest, StartFailsWithoutAssets)
{
	options_.dist_dir = (root_ / "nowhere").string();
	WebViewerListener missing_dist(options_, registry_);
	EXPECT_THROW(missing_dist.Start(), std::runtime_error);
	EXPECT_EQ(missing_dist.Port(), 0);

	options_.dist_dir = (root_ / "dist").string();
	fs::remove(root_ / "assets" / "pbr.filamat");
	WebViewerListener missing_asset(options_, registry_);
	EXPECT_THROW(missing_asset.Start(), std::runtime_error);
}

TEST_F(WebViewerListenerTest, DisabledStartBindsNothing)
{
	options_.enable             = false;
	options_.dist_dir           = (root_ / "nowhere").string();
	WebViewerListener &listener = Start();
	EXPECT_EQ(listener.Port(), 0);
}

TEST_F(WebViewerListenerTest, NonLoopbackBindWarns)
{
	options_.bind_address = "0.0.0.0";
	testing::internal::CaptureStderr();
	Start();
	EXPECT_NE(testing::internal::GetCapturedStderr().find("non-loopback"), std::string::npos);
	listener_.reset();

	options_.bind_address = "127.0.0.1";
	testing::internal::CaptureStderr();
	Start();
	EXPECT_EQ(testing::internal::GetCapturedStderr().find("non-loopback"), std::string::npos);
}

} // namespace
