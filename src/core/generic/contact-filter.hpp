// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_CORE_GENERIC_CONTACT_FILTER_HPP
#define IPTSD_CORE_GENERIC_CONTACT_FILTER_HPP

#include <common/types.hpp>

#include <algorithm>
#include <cmath>
#include <deque>

namespace iptsd::core {

/*!
 * Parameters of the motion conditioning of touchpad contacts.
 *
 * Lengths are millimetres, speeds mm/s. A stage whose first parameter is <= 0 is off.
 */
struct ContactFilterConfig {
	// Speed-adaptive low-pass (the "1 euro filter"): cutoff = min_cutoff + beta * speed.
	f64 min_cutoff = 0; // Hz, the cutoff of a resting finger
	f64 beta = 0;       // Hz per mm/s
	f64 d_cutoff = 5;   // Hz, cutoff of the speed estimate

	// Settling: early in a contact, motion slower than a deliberate move is discarded.
	f64 settle_ms = 0;
	f64 settle_speed = 0;

	// Breaking: a slow contact whose signal has dropped by this fraction does not move.
	f64 break_drop = 0;
	f64 break_speed = 0;

	// A contact that disappears keeps moving only if it was at least this fast.
	f64 coast_min_speed = 0;

	[[nodiscard]] bool enabled() const
	{
		return min_cutoff > 0 || (settle_ms > 0 && settle_speed > 0) || break_drop > 0 ||
		       coast_min_speed > 0;
	}
};

/*!
 * Conditions the position of one touchpad contact before it is reported.
 *
 * The fitted centre of a fingertip moves without the finger sliding: while the pad of the
 * finger flattens after landing, and in the last frames before it leaves, when the blob has
 * half collapsed. Both reach the pointer unless they are held back here. What is held back is
 * collected in an offset, so the reported position stays continuous and nothing jumps when a
 * stage lets go. The low-pass removes the sensor noise of a resting finger without lagging
 * behind a moving one.
 */
class ContactFilter {
private:
	// Frames over which the raw speed is measured.
	constexpr static usize SPEED_SPAN = 4;

	// Frames whose strongest signal is the reference for a drop.
	constexpr static usize SIGNAL_SPAN = 10;

	// The coasting velocity is taken between this many frames before the last one ...
	constexpr static usize COAST_FROM = 8;

	// ... and this many, which leaves out the frames in which the contact was breaking.
	constexpr static usize COAST_TO = 3;

	struct Sample {
		f64 t = 0;
		Vector2<f64> pos = Vector2<f64>::Zero();
	};

private:
	ContactFilterConfig m_config;

	// Number of samples seen and the time of the first one.
	usize m_count = 0;
	f64 m_t0 = 0;

	// The previous raw samples, signals and outputs (oldest first).
	std::deque<Sample> m_raw {};
	std::deque<f64> m_signal {};
	std::deque<Sample> m_out {};

	// The motion that has been held back so far.
	Vector2<f64> m_offset = Vector2<f64>::Zero();

	// State of the low-pass: last input, estimate, estimate of the velocity.
	bool m_started = false;
	f64 m_t = 0;
	Vector2<f64> m_in = Vector2<f64>::Zero();
	Vector2<f64> m_est = Vector2<f64>::Zero();
	Vector2<f64> m_vel = Vector2<f64>::Zero();

public:
	ContactFilter(const ContactFilterConfig &config) : m_config {config} {};

	/*!
	 * Changes the parameters while the contact is on the pad. What the filter knows about
	 * the contact stays, so the position it reports does not jump.
	 */
	void configure(const ContactFilterConfig &config)
	{
		m_config = config;
	}

	/*!
	 * Processes one sample of the contact.
	 *
	 * @param[in] raw The detected position in millimetres.
	 * @param[in] strength The signal of the contact (any unit, only ratios are used).
	 * @param[in] t The time of the sample in seconds.
	 * @return The position to report, in millimetres.
	 */
	Vector2<f64> update(const Vector2<f64> &raw, const f64 strength, const f64 t)
	{
		const usize k = m_count++;

		if (k == 0)
			m_t0 = t;

		// Speed of the raw position over the last few frames.
		f64 speed = 0;
		if (!m_raw.empty() && t > m_raw.front().t)
			speed = (raw - m_raw.front().pos).norm() / (t - m_raw.front().t);

		if (k > 0) {
			const Vector2<f64> step = raw - m_raw.back().pos;

			const bool settling = m_config.settle_ms > 0 && m_config.settle_speed > 0 &&
			                      (t - m_t0) * 1000 < m_config.settle_ms;

			if (settling) {
				// The speed of the second sample is one noisy difference.
				if (k < 2 || speed < m_config.settle_speed)
					m_offset += step;
			} else if (m_config.break_drop > 0 && speed < m_config.break_speed) {
				const f64 reference =
					*std::max_element(m_signal.cbegin(), m_signal.cend());

				if (strength < (1 - m_config.break_drop) * reference)
					m_offset += step;
			}
		}

		m_raw.push_back(Sample {t, raw});
		if (m_raw.size() > SPEED_SPAN)
			m_raw.pop_front();

		m_signal.push_back(strength);
		if (m_signal.size() > SIGNAL_SPAN)
			m_signal.pop_front();

		const Vector2<f64> out = this->low_pass(raw - m_offset, t);

		m_out.push_back(Sample {t, out});
		if (m_out.size() > COAST_FROM)
			m_out.pop_front();

		return out;
	}

	/*!
	 * The velocity with which the contact should continue after it has disappeared.
	 *
	 * It is measured before the last frames, in which a leaving finger drags the fitted
	 * centre along, and it is zero unless the contact was moving like a flick: a finger
	 * that stopped on its target must not be carried on.
	 *
	 * @return The velocity in mm/s.
	 */
	[[nodiscard]] Vector2<f64> coast_velocity() const
	{
		if (m_count <= COAST_FROM || m_out.size() < COAST_FROM)
			return Vector2<f64>::Zero();

		const Sample &from = m_out.front();
		const Sample &to = m_out[m_out.size() - COAST_TO];

		if (to.t <= from.t)
			return Vector2<f64>::Zero();

		const Vector2<f64> velocity = (to.pos - from.pos) / (to.t - from.t);

		if (velocity.norm() < m_config.coast_min_speed)
			return Vector2<f64>::Zero();

		return velocity;
	}

private:
	[[nodiscard]] static f64 alpha(const f64 cutoff, const f64 dt)
	{
		return 1.0 / (1.0 + 1.0 / (2 * M_PI * cutoff * dt));
	}

	/*!
	 * 1 euro filter (Casiez, Roussel, Vogel 2012) on both axes, with one cutoff that
	 * follows the speed of the contact rather than the speed along each axis.
	 */
	Vector2<f64> low_pass(const Vector2<f64> &in, const f64 t)
	{
		if (m_config.min_cutoff <= 0)
			return in;

		if (!m_started) {
			m_started = true;
			m_t = t;
			m_in = in;
			m_est = in;
			m_vel.setZero();
			return in;
		}

		const f64 dt = std::max(t - m_t, 1e-4);
		m_t = t;

		m_vel += alpha(m_config.d_cutoff, dt) * ((in - m_in) / dt - m_vel);
		m_in = in;

		m_est += alpha(m_config.min_cutoff + m_config.beta * m_vel.norm(), dt) * (in - m_est);
		return m_est;
	}
};

} // namespace iptsd::core

#endif // IPTSD_CORE_GENERIC_CONTACT_FILTER_HPP
