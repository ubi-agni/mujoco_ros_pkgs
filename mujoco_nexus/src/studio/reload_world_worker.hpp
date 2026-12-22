#pragma once

#include <atomic>
#include <exception>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace mujoco_nexus::studio {

/**
 * Runs one blocking world reload at a time off the caller's thread. The UI thread installs the reloaded model, so the
 * request that waits for it cannot run there.
 *
 * Declare it after everything the submitted work touches: the destructor joins the running work. Whatever releases a
 * waiting request (the adapter's Shutdown) must still happen before the worker is destroyed.
 */
class ReloadWorldWorker
{
public:
	ReloadWorldWorker()                                     = default;
	ReloadWorldWorker(const ReloadWorldWorker &)            = delete;
	ReloadWorldWorker &operator=(const ReloadWorldWorker &) = delete;
	~ReloadWorldWorker() { Join(); }

	/// Starts `work` on its own thread. False when a reload is already running, in which case `work` is dropped.
	/// A throw from `work`, or from starting its thread, is passed to `on_error` as its message.
	bool Submit(std::function<void()> work, std::function<void(const std::string &)> on_error)
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (running_.exchange(true)) {
			return false;
		}
		try {
			if (thread_.joinable()) {
				thread_.join();
			}
			thread_ = std::thread([this, work = std::move(work), on_error] {
				try {
					work();
				} catch (const std::exception &e) {
					on_error(e.what());
				}
				running_ = false;
			});
		} catch (const std::exception &e) {
			// The thread never started, so nothing else would clear the flag.
			running_ = false;
			on_error(e.what());
		}
		return true;
	}

	bool running() const { return running_.load(); }

	void Join()
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (thread_.joinable()) {
			thread_.join();
		}
	}

private:
	std::mutex mutex_;
	std::thread thread_;
	std::atomic<bool> running_{ false };
};

} // namespace mujoco_nexus::studio
