// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_CORE_LINUX_DEVICE_RUNNER_HPP
#define IPTSD_CORE_LINUX_DEVICE_RUNNER_HPP

#include "config-loader.hpp"
#include "device/errors.hpp"
#include "errors.hpp"

#include <common/casts.hpp>
#include <common/chrono.hpp>
#include <common/error.hpp>
#include <core/generic/application.hpp>
#include <ipts/device.hpp>

#include <spdlog/spdlog.h>

#include <gsl/gsl>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>
#include <type_traits>
#include <vector>

namespace iptsd::core::linux {

/*!
 * The application runner is responsible for connecting a generic application with the
 * hardware and platform specific implementation details.
 *
 * @tparam App The application type that is being run.
 * @tparam Device The type that implements the HID data source.
 */
template <class App, class Device>
class Runner {
private:
	static_assert(std::is_base_of_v<Application, App>);
	static_assert(std::is_base_of_v<hid::Device, Device>);

private:
	// The hidraw device serving as the source of data.
	std::shared_ptr<hid::Device> m_device;

	// The IPTS touchscreen interface
	ipts::Device m_ipts;

	// Whether the loop for reading from the device should stop.
	std::atomic_bool m_should_stop = false;

	// The target buffer for reading HID reports.
	std::vector<u8> m_buffer {};

	/*
	 * deferred initialization
	 */

	// The application that is being executed.
	std::optional<App> m_application = std::nullopt;

	// The configuration of the device, for the settings that are sent to it.
	Config m_config {};

	// What the configuration was loaded for, to load it again when its files change.
	DeviceInfo m_info {};
	i64 m_config_stamp = 0;
	usize m_frames = 0;
	bool m_echo_logged = false;
	std::chrono::steady_clock::time_point m_last_frame {};

	// Whether the frame that is being processed is the first one after a pause.
	bool m_paused = false;

	// Feature reports are a round trip to the device. The click thresholds change while the
	// fingers move, so a thread of its own sends them: the frames do not have to wait.
	std::mutex m_device_mutex {};
	std::mutex m_sender_mutex {};
	std::condition_variable m_sender_cv {};
	std::optional<ClickThresholds> m_sender_pending = std::nullopt;
	bool m_sender_stop = false;
	bool m_sender_warned = false;
	std::thread m_sender {};

public:
	template <class... Args>
	explicit Runner(const std::filesystem::path &path, Args... args)
		: m_device {std::make_shared<Device>(path)},
		  m_ipts {m_device}
	{
		DeviceInfo info {};
		info.vendor = m_device->vendor();
		info.product = m_device->product();
		info.type = m_ipts.type();
		info.meta = m_ipts.metadata();

		// Before the files are read: a change that comes in between is then applied twice
		// instead of never.
		m_config_stamp = ConfigLoader::last_change();

		const ConfigLoader loader {info};
		m_config = loader.config();
		m_info = info;
		m_application.emplace(m_config, info, std::move(args)...);

		m_buffer.resize(m_ipts.buffer_size());

		const u16 vendor = info.vendor;
		const u16 product = info.product;

		spdlog::info("Connected to device {:04X}:{:04X}", vendor, product);

		switch (info.type) {
		case ipts::Device::Type::Touchscreen:
			spdlog::info("Running in Touchscreen mode");
			break;
		case ipts::Device::Type::Touchpad:
			spdlog::info("Running in Touchpad mode");
			break;
		}
	}

	/*!
	 * The application instance that is being run.
	 *
	 * Can be used to access collected data or to reset a state.
	 *
	 * @return A reference to the application instance that is being run.
	 */
	App &application()
	{
		if (!m_application.has_value())
			throw common::Error<Error::RunnerInitError> {};

		return m_application.value();
	}

	/*!
	 * Tells the firmware of a haptic touchpad how hard a click with one finger has to be
	 * pressed, as configured by ClickForce: 110, 150 and 190 g with releases of 55, 95 and
	 * 135 g are the levels of the Windows setting. This is what holds while nothing touches
	 * the pad; with ClickAdaptive the application follows the situation from the first frame
	 * on. Never fatal.
	 *
	 * @param[in] force The press threshold in grams. Zero or less: nothing is sent.
	 * @param[in] restore Whether this puts back plain thresholds instead of applying the setting.
	 */
	void apply_click_force(const f64 force, const bool restore = false)
	{
		if (force <= 0 || !m_info.is_touchpad())
			return;

		const f64 lo = 110 + 40 * ClickLogic::MIN_LEVEL;
		const f64 hi = 110 + 40 * ClickLogic::MAX_LEVEL;

		const f64 press = std::clamp(std::round(force), lo, hi);
		const f64 release = press - 55;

		/*
		 * While the sender thread runs, everything goes through it. Sent from here, these
		 * thresholds could be overtaken by older ones that are still waiting there, and when
		 * ClickForce was just switched off nothing would correct that: the pad would be left
		 * with whatever came last, which may be "no click".
		 */
		if (m_sender.joinable()) {
			this->post_thresholds(ClickThresholds {
				casts::to<u16>(press),
				casts::to<u16>(release),
				0,
				0,
			});

			if (!restore)
				spdlog::info("ClickForce: {} g{}", press,
					     m_config.touchpad_click_adaptive ? ", adaptive" : ", fixed");

			return;
		}

		try {
			const std::lock_guard device {m_device_mutex};

			const bool sent =
				m_ipts.set_click_thresholds(casts::to<u16>(press), casts::to<u16>(release));

			if (restore)
				spdlog::debug("Click thresholds put back to {} g and {} g", press, release);
			else if (sent)
				spdlog::info("ClickForce: {} g{}", press,
					     m_config.touchpad_click_adaptive ? ", adaptive" : ", fixed");
			else
				spdlog::warn("ClickForce is set, but the device has no feedback report");
		} catch (const std::exception &e) {
			spdlog::warn("ClickForce: {}", e.what());
		}
	}

	void apply_click_force()
	{
		this->apply_click_force(m_config.touchpad_click_force);
	}

	/*!
	 * Hands thresholds to the sender thread. Only the newest ones wait there.
	 */
	void post_thresholds(const ClickThresholds &thresholds)
	{
		{
			const std::lock_guard lock {m_sender_mutex};
			m_sender_pending = thresholds;
		}

		m_sender_cv.notify_one();
	}

	void start_sender()
	{
		m_sender_stop = false;
		m_sender_pending.reset();

		// The thread is not to take the signals that stop the program: the read that the main
		// thread sits in only ends when the signal interrupts that thread.
		sigset_t stop_signals {};
		sigset_t old_signals {};
		sigemptyset(&stop_signals);
		sigaddset(&stop_signals, SIGTERM);
		sigaddset(&stop_signals, SIGINT);
		pthread_sigmask(SIG_BLOCK, &stop_signals, &old_signals);

		const auto unblock =
			gsl::finally([&] { pthread_sigmask(SIG_SETMASK, &old_signals, nullptr); });

		m_sender = std::thread {[this] {
			std::unique_lock lock {m_sender_mutex};

			while (true) {
				m_sender_cv.wait(lock, [this] {
					return m_sender_stop || m_sender_pending.has_value();
				});

				if (m_sender_stop)
					break;

				// Only the newest thresholds matter.
				const ClickThresholds t = m_sender_pending.value();
				m_sender_pending.reset();

				lock.unlock();

				try {
					const std::lock_guard device {m_device_mutex};
					m_ipts.set_click_thresholds(t.press, t.release, t.gesture, t.palm);
				} catch (const std::exception &e) {
					if (!std::exchange(m_sender_warned, true))
						spdlog::warn("Click thresholds: {}", e.what());
				}

				lock.lock();
			}
		}};
	}

	void stop_sender()
	{
		if (!m_sender.joinable())
			return;

		{
			const std::lock_guard lock {m_sender_mutex};
			m_sender_stop = true;
		}

		m_sender_cv.notify_one();
		m_sender.join();
	}

	/*!
	 * Before every frame: after a pause, look whether the configuration files have changed.
	 * A setting that was changed while nothing touched the pad then holds for the whole of
	 * the next touch, its first frame included, and the parts of it that cannot change
	 * under a contact do not have to wait for the end of that touch.
	 */
	void before_frame()
	{
		const auto now = std::chrono::steady_clock::now();
		m_paused = now - std::exchange(m_last_frame, now) > 250ms;

		if (m_paused)
			this->check_settings();
	}

	/*!
	 * After every frame: hand new click thresholds to the sender, and about once a second
	 * while frames come in look whether the configuration files have changed.
	 */
	void after_frame()
	{
		const std::optional<ClickThresholds> thresholds = m_application->take_click_thresholds();

		if (thresholds.has_value())
			this->post_thresholds(thresholds.value());

		m_frames++;

		// A moment in: what the firmware itself says it is using.
		if (!m_echo_logged && m_frames >= 32 && m_config.touchpad_click_force > 0) {
			const std::optional<ipts::samples::Click> &click = m_application->click_state();

			if (click.has_value() && click->press_threshold < 32766) {
				spdlog::info("The firmware reports click thresholds of {} g (press) and {} g (release)",
					     click->press_threshold, click->release_threshold);
				m_echo_logged = true;
			}
		}

		// About once a second while frames come in. After a pause it was done before the frame.
		if (m_paused || m_frames % 128 != 0)
			return;

		this->check_settings();
	}

	void check_settings()
	{
		const i64 stamp = ConfigLoader::last_change();
		if (stamp == m_config_stamp)
			return;

		m_config_stamp = stamp;
		this->reload_settings();
	}

	/*!
	 * The configuration files have changed: they are read again and applied while the daemon
	 * runs. That covers the tuning of the touchpad and of the contact detection, and what is
	 * sent to the device (ClickForce, ClickAdaptive, HapticIntensity). What decides which
	 * devices exist (Disable, the stylus and DFT sections) still needs a restart.
	 */
	void reload_settings()
	{
		try {
			const ConfigLoader loader {m_info};
			const Config fresh = loader.config();

			const bool was_set = m_config.touchpad_click_force > 0;
			const bool had_intensity = m_config.touchpad_haptic_intensity >= 0;

			const bool click = fresh.touchpad_click_force != m_config.touchpad_click_force ||
					   fresh.touchpad_click_adaptive != m_config.touchpad_click_adaptive;
			const bool intensity =
				fresh.touchpad_haptic_intensity != m_config.touchpad_haptic_intensity;

			m_config = fresh;
			m_application->reconfigure(m_config);

			// "Settings changed: applied" is what sl7-settings looks for in this program.
			spdlog::info("Settings changed: applied{}{}", click ? " (click)" : "",
				     intensity ? " (feedback)" : "");

			/*
			 * The device is only told when what it is told has changed. Any other setting
			 * can change during a click that is held (somebody drags a slider), and the plain
			 * thresholds from here would let go of that click before the application has
			 * sent the ones for what is on the pad.
			 */
			if (click) {
				// Switched off: back to what the firmware uses when it is left alone.
				if (was_set && m_config.touchpad_click_force <= 0) {
					this->apply_click_force(150, true);
					spdlog::info("ClickForce is not set anymore: 150 g, the default of the firmware");
				} else if (m_paused || !m_config.touchpad_click_adaptive) {
					this->apply_click_force();
				} else {
					// Frames are coming in: the application sends the adaptive
					// thresholds for what is on the pad with the next one.
					spdlog::info("ClickForce: {} g, adaptive", m_config.touchpad_click_force);
				}

				m_echo_logged = false;
				m_frames = 0;
			}

			if (intensity) {
				if (had_intensity && m_config.touchpad_haptic_intensity < 0) {
					m_config.touchpad_haptic_intensity = 50;
					this->apply_haptic_intensity();
					m_config.touchpad_haptic_intensity = -1;
				} else {
					this->apply_haptic_intensity();
				}
			}
		} catch (const std::exception &e) {
			spdlog::warn("The changed configuration was not applied: {}", e.what());
		}
	}

	/*!
	 * Tells the firmware of a haptic touchpad how strong its click feedback should be, as
	 * configured by HapticIntensity. The firmware forgets it when it resets, so this runs
	 * every time the data flow is started. Never fatal: a touchpad with the firmware's own
	 * feedback is better than none.
	 */
	void apply_haptic_intensity()
	{
		if (m_config.touchpad_haptic_intensity < 0 || !m_info.is_touchpad())
			return;

		try {
			const std::lock_guard device {m_device_mutex};

			const u32 wanted = casts::to<u32>(std::round(m_config.touchpad_haptic_intensity));
			const std::optional<u32> sent = m_ipts.set_haptic_intensity(wanted);

			if (sent.has_value())
				spdlog::info("HapticIntensity: {}", sent.value());
			else
				spdlog::warn("HapticIntensity is set, but the device has no such setting");
		} catch (const std::exception &e) {
			spdlog::warn("HapticIntensity: {}", e.what());
		}
	}

	/*!
	 * Stops the loop that reads from the device.
	 *
	 * This function is designed to be called from a signal handler (e.g. for Ctrl-C).
	 */
	void stop()
	{
		m_should_stop = true;
	}

	/*!
	 * Starts reading from the device, until the device signals that no more data is available.
	 *
	 * Touch data that is read will be passed to the application that is being executed.
	 * Depending on the HID data source, this method can be called multiple times in a row.
	 */
	bool run()
	{
		if (!m_application.has_value())
			throw common::Error<Error::RunnerInitError> {};

		// Enable multitouch mode
		m_ipts.set_mode(ipts::Device::Mode::Multitouch);

		// Haptic touchpads: click force and feedback strength from the configuration
		this->apply_click_force();
		this->apply_haptic_intensity();
		this->start_sender();

		// Whatever ends this function, the sender thread does not outlive it.
		const auto sender = gsl::finally([this] { this->stop_sender(); });

		// Signal the application that the data flow has started.
		m_application->on_start();

		usize errors = 0;

		while (!m_should_stop) {
			if (errors >= 50) {
				spdlog::error("Encountered 50 continuous errors, aborting...");
				break;
			}

			try {
				const usize size = m_device->read(m_buffer);
				const gsl::span<u8> data {m_buffer.data(), size};

				// Does this report contain touch data?
				if (!m_ipts.is_touch_data(m_buffer))
					continue;

				this->before_frame();
				m_application->process(data);
				this->after_frame();
			} catch (const common::Error<device::Error::EndOfData> & /* unused */) {
				break;
			} catch (const std::exception &e) {
				spdlog::warn(e.what());

				// Sleep for a moment to let the device get back into normal state.
				std::this_thread::sleep_for(100ms);

				errors++;
				continue;
			}

			// Reset error count.
			errors = 0;
		}

		this->stop_sender();

		// The last thresholds may have been those of a moving finger, which block clicks.
		this->apply_click_force(m_config.touchpad_click_force, true);

		// Signal the application that the data flow has stopped.
		m_application->on_stop();

		try {
			// Disable multitouch mode
			m_ipts.set_mode(ipts::Device::Mode::Singletouch);
		} catch (const std::exception &e) {
			spdlog::error(e.what());
		}

		return m_should_stop;
	}
};

} // namespace iptsd::core::linux

#endif // IPTSD_CORE_LINUX_DEVICE_RUNNER_HPP
