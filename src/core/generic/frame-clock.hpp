// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_CORE_GENERIC_FRAME_CLOCK_HPP
#define IPTSD_CORE_GENERIC_FRAME_CLOCK_HPP

#include <common/types.hpp>

#include <algorithm>
#include <cmath>
#include <optional>

namespace iptsd::core {

/*!
 * The time of a frame in milliseconds, on the clock of the sensor where that can be trusted.
 *
 * The time at which a frame is processed is not the time at which it was measured. When the
 * daemon is held up for a few frames it then gets them in a burst, a fraction of a millisecond
 * apart, and everything that divides a distance by the time between two frames is off by
 * orders of magnitude: a finger that was stopping looks like a flick.
 *
 * Every report starts with a 16 bit counter of the device. On the Surface Laptop 7 touchpad it
 * counts 100 microseconds, frames are 80 +- 2 counts apart, and it agrees with the host's
 * clock across pauses. Whether the counter of a device means that is not known in advance, so
 * it is compared with the host's clock first: over CALIBRATION intervals of ordinary length it
 * has to show the same time to within a fifth. Until then, and for a device that fails, the
 * host's clock is used, as it was before.
 *
 * The counter wraps after 6.5 seconds. An interval is taken from it only when the host's clock
 * says that less than three seconds passed, and that the two differ by less than a second.
 */
class FrameClock {
private:
	// 100 microseconds.
	static constexpr f64 TICK_MS = 0.1;

	// The intervals that are compared, and what counts as an ordinary one in milliseconds.
	static constexpr usize CALIBRATION = 32;
	static constexpr f64 ORDINARY_MIN = 2;
	static constexpr f64 ORDINARY_MAX = 50;

	enum class State { Calibrating, Device, Host };

	State m_state = State::Calibrating;
	usize m_intervals = 0;
	f64 m_host_sum = 0;
	f64 m_device_sum = 0;

	bool m_running = false;
	f64 m_now = 0;
	f64 m_host = 0;
	u16 m_stamp = 0;

public:
	/*!
	 * The time of the current frame in milliseconds. It only grows.
	 */
	[[nodiscard]] f64 now() const
	{
		return m_now;
	}

	/*!
	 * Whether the time comes from the device's counter.
	 */
	[[nodiscard]] bool device_time() const
	{
		return m_state == State::Device;
	}

	/*!
	 * Moves on to the next frame.
	 *
	 * @param[in] host The host's monotonic clock in milliseconds, now.
	 * @param[in] stamp The counter in the header of the report, if it has one.
	 */
	void advance(const f64 host, const std::optional<u16> stamp)
	{
		if (!m_running || !stamp.has_value()) {
			// The first frame, or a report without a header: the host's clock.
			m_now = m_running ? m_now + std::max(host - m_host, 0.0) : host;
		} else {
			const f64 host_dt = std::max(host - m_host, 0.0);
			const f64 device_dt =
				static_cast<f64>(static_cast<u16>(stamp.value() - m_stamp)) * TICK_MS;

			if (m_state == State::Calibrating)
				this->calibrate(host_dt, device_dt);

			const bool usable = m_state == State::Device && device_dt > 0 && host_dt < 3000 &&
					    std::abs(host_dt - device_dt) < 1000;

			m_now += usable ? device_dt : host_dt;
		}

		m_running = true;
		m_host = host;

		if (stamp.has_value())
			m_stamp = stamp.value();
	}

private:
	void calibrate(const f64 host_dt, const f64 device_dt)
	{
		// Bursts and pauses say nothing about the counter.
		if (host_dt < ORDINARY_MIN || host_dt > ORDINARY_MAX)
			return;

		m_host_sum += host_dt;
		m_device_sum += device_dt;

		if (++m_intervals < CALIBRATION)
			return;

		const f64 ratio = m_device_sum / m_host_sum;
		m_state = (ratio > 0.8 && ratio < 1.25) ? State::Device : State::Host;
	}
};

} // namespace iptsd::core

#endif // IPTSD_CORE_GENERIC_FRAME_CLOCK_HPP
