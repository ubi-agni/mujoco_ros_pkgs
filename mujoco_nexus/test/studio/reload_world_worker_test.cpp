#include <gtest/gtest.h>

#include "studio/reload_world_worker.hpp"

#include <atomic>
#include <chrono>
#include <future>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

using mujoco_nexus::studio::ReloadWorldWorker;
using namespace std::chrono_literals;

template <typename Pred>
bool WaitUntil(Pred pred, std::chrono::milliseconds timeout)
{
	const auto deadline = std::chrono::steady_clock::now() + timeout;
	while (!pred()) {
		if (std::chrono::steady_clock::now() > deadline) {
			return false;
		}
		std::this_thread::sleep_for(2ms);
	}
	return true;
}

TEST(ReloadWorldWorker, RunsTheWorkOffTheCallingThread)
{
	ReloadWorldWorker worker;
	std::promise<std::thread::id> ran_on;
	auto ran = ran_on.get_future();
	ASSERT_TRUE(worker.Submit([&] { ran_on.set_value(std::this_thread::get_id()); }, [](const std::string &) {}));
	ASSERT_EQ(ran.wait_for(5s), std::future_status::ready);
	EXPECT_NE(ran.get(), std::this_thread::get_id());
}

TEST(ReloadWorldWorker, RefusesASecondRequestWhileOneRunsAndDropsItsWork)
{
	ReloadWorldWorker worker;
	std::promise<void> release;
	auto released = release.get_future().share();
	std::atomic<bool> first_started{ false };
	ASSERT_TRUE(worker.Submit(
	    [&] {
		    first_started = true;
		    released.wait();
	    },
	    [](const std::string &) {}));
	ASSERT_TRUE(WaitUntil([&] { return first_started.load(); }, 5s));
	EXPECT_TRUE(worker.running());

	bool second_ran = false;
	EXPECT_FALSE(worker.Submit([&] { second_ran = true; }, [](const std::string &) {}));
	release.set_value();
	worker.Join();
	EXPECT_FALSE(second_ran);
	EXPECT_FALSE(worker.running());
}

TEST(ReloadWorldWorker, AcceptsANewRequestOnceTheLastOneEnded)
{
	ReloadWorldWorker worker;
	std::atomic<int> runs{ 0 };
	for (int i = 0; i < 3; ++i) {
		ASSERT_TRUE(WaitUntil([&] { return worker.Submit([&] { ++runs; }, [](const std::string &) {}); }, 5s));
	}
	worker.Join();
	EXPECT_EQ(runs.load(), 3);
}

TEST(ReloadWorldWorker, ReportsAThrowFromTheWorkAndStaysUsable)
{
	ReloadWorldWorker worker;
	std::promise<std::string> reported;
	auto message = reported.get_future();
	ASSERT_TRUE(worker.Submit([] { throw std::runtime_error("model refused"); },
	                          [&](const std::string &what) { reported.set_value(what); }));
	ASSERT_EQ(message.wait_for(5s), std::future_status::ready);
	EXPECT_EQ(message.get(), "model refused");

	std::atomic<bool> again{ false };
	EXPECT_TRUE(WaitUntil([&] { return worker.Submit([&] { again = true; }, [](const std::string &) {}); }, 5s));
	worker.Join();
	EXPECT_TRUE(again.load());
}

TEST(ReloadWorldWorker, TheDestructorWaitsForTheRunningWork)
{
	std::atomic<bool> finished{ false };
	{
		ReloadWorldWorker worker;
		ASSERT_TRUE(worker.Submit(
		    [&] {
			    std::this_thread::sleep_for(100ms);
			    finished = true;
		    },
		    [](const std::string &) {}));
	}
	EXPECT_TRUE(finished.load());
}

} // namespace
