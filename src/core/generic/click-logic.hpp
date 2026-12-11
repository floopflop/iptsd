// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_CORE_GENERIC_CLICK_LOGIC_HPP
#define IPTSD_CORE_GENERIC_CLICK_LOGIC_HPP

#include <common/types.hpp>

#include <gsl/gsl>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

namespace iptsd::core {

/*!
 * The click thresholds of a haptic touchpad, as the host tells them to the firmware.
 *
 * The firmware of such a pad (Surface Laptop 7) measures the force on it, decides when a press is a
 * click and plays the haptic tick. The two forces it compares with, in grams, come from the host:
 * the button goes down above `press` and comes up again below `release`.
 */
struct ClickThresholds {
	u16 press = 0;
	u16 release = 0;

	//! Whether a two finger scroll is being recognised (never set here, see ClickLogic).
	u8 gesture = 0;

	//! What the host knows about palms: 0 none, 1 only a palm, 3 and 4 palm and fingers.
	u8 palm = 0;

	bool operator==(const ClickThresholds &other) const
	{
		return press == other.press && release == other.release &&
		       gesture == other.gesture && palm == other.palm;
	}

	bool operator!=(const ClickThresholds &other) const
	{
		return !(*this == other);
	}
};

//! A finger on the touchpad, in millimeters.
struct ClickFinger {
	usize id = 0;
	f64 x = 0;
	f64 y = 0;
};

/*!
 * Chooses the click thresholds for the situation on the pad, the way the touch processor that
 * Microsoft ships for the pad on Windows does (TouchPenProcessor0C9F.dll, read from its code):
 *
 *  - the press gets heavier with every additional finger;
 *  - while several fingers move without a click (scrolling), or one finger moves fast, a press does
 *    not click at all, and what force was on the pad then must be let go before it does again;
 *  - while the button is held and the finger moves (a drag), the button is only released when the
 *    finger has almost left the pad;
 *  - a palm alone cannot click.
 *
 * The numbers are those of the processor: its table of thresholds for the three levels of the
 * Windows setting (one finger: 110/55, 150/95, 190/135 g), 5 mm of travel to recognise a gesture,
 * 5, 8 and 20 mm/s to tell slow from fast. Levels in between blend the neighbouring columns.
 *
 * Differences from the original: lift prediction is not ported (it only delays a change of the drag
 * type by a frame), its accessibility mode and its detector for parallel two finger motion (off by
 * default there) are left out, and fingers and palms are what iptsd's contact finder says they are.
 */
class ClickLogic {
public:
	static constexpr int BLOCKED = 0x7FFF;

private:
	struct Row {
		u8 key;
		std::array<std::pair<int, int>, 3> levels;
	};

	// clang-format off
	static constexpr std::array<Row, 12> TABLE {{
		{0x00, {{{110, 55}, {150, 95}, {190, 135}}}},       // one finger, or none
		{0x01, {{{160, 87}, {200, 127}, {240, 167}}}},      // two fingers
		{0x02, {{{310, 201}, {350, 227}, {390, 253}}}},     // three fingers
		{0x03, {{{310, 201}, {350, 227}, {390, 253}}}},     // four or more
		{0x04, {{{32766, 200}, {32766, 200}, {32766, 200}}}}, // only a palm
		{0x06, {{{110, 20}, {150, 20}, {190, 20}}}},        // drag, finger slow
		{0x08, {{{32767, 200}, {32767, 200}, {32767, 200}}}}, // several fingers moving, no click
		{0x0A, {{{32767, 32767}, {32767, 32767}, {32767, 32767}}}}, // one finger moving fast, no click
		{0x11, {{{160, 55}, {200, 95}, {240, 135}}}},       // drag with two fingers
		{0x12, {{{110, 0}, {150, 0}, {190, 0}}}},           // drag, finger fast
		{0x13, {{{32766, 0}, {32766, 0}, {32766, 0}}}},     // a palm arrived after the fingers
		{0xFF, {{{110, 55}, {150, 95}, {190, 135}}}},
	}};
	// clang-format on

	static constexpr f64 TRAVEL = 5.0 * 5.0;   // (5 mm)^2: makes an armed detector active
	static constexpr f64 SLOW = 5.0 * 5.0;     // (5 mm/s)^2: below it a drag is static
	static constexpr f64 MOVING = 8.0 * 8.0;   // (8 mm/s)^2: above it a drag is dynamic
	static constexpr f64 FAST = 20.0 * 20.0;   // (20 mm/s)^2: one finger moving fast

	//! A value divided by the mean of the 15 values before it; 1 until 15 have been seen.
	class Ratio {
	private:
		std::array<f64, 15> m_values {};
		f64 m_total = 0;
		usize m_count = 0;
		usize m_pos = 0;

	public:
		void reset()
		{
			m_values.fill(0);
			m_total = 0;
			m_count = 0;
			m_pos = 0;
		}

		f64 push(const f64 value)
		{
			f64 mean = 0;

			if (m_count >= m_values.size())
				mean = m_total / 15.0;
			else
				m_count++;

			m_values[m_pos] = value;
			m_pos = (m_pos + 1) % m_values.size();

			m_total = 0;
			for (usize i = 0; i < m_count; i++)
				m_total += m_values[i];

			return mean == 0 ? 1.0 : value / mean;
		}
	};

	//! A gesture detector: idle (0), armed with the fingers' positions remembered (1), active (2).
	struct Detector {
		int state = 0;
		std::vector<ClickFinger> remembered {};

		void remember(const std::vector<ClickFinger> &fingers)
		{
			remembered = fingers;
		}

		/*!
		 * How many fingers have travelled further than the threshold since they were remembered.
		 * Null if they are not the same fingers any more (they are then remembered anew).
		 */
		std::optional<usize> travelled(const std::vector<ClickFinger> &fingers)
		{
			usize found = 0;
			usize far = 0;

			if (fingers.size() == remembered.size()) {
				for (const ClickFinger &then : remembered) {
					for (const ClickFinger &now : fingers) {
						if (now.id != then.id)
							continue;

						const f64 dx = now.x - then.x;
						const f64 dy = now.y - then.y;

						found++;
						if (dx * dx + dy * dy > TRAVEL)
							far++;

						break;
					}
				}
			}

			if (fingers.size() != remembered.size() || found != remembered.size()) {
				this->remember(fingers);
				return std::nullopt;
			}

			return far;
		}

		template <class Start, class Stop, class Moved>
		bool step(const Start &start, const Stop &stop, const Moved &moved)
		{
			if (state == 0) {
				if (start())
					state = 1;
			} else if (state == 1) {
				if (stop())
					state = 0;
				else
					state = moved() ? 2 : 1;
			} else if (stop()) {
				state = 0;
			}

			return state == 2;
		}
	};

private:
	f64 m_level = 1;
	bool m_adaptive = true;
	bool m_resend = true;

	// the speed of a single finger
	std::optional<ClickFinger> m_prev = std::nullopt;
	f64 m_prev_speed = 0;
	Ratio m_ratio {};
	bool m_ratio_reset = false;

	Detector m_drag {};      // the button is down and a finger moves
	Detector m_several {};   // several fingers move, the button is up
	Detector m_fast {};      // one finger moves fast, the button is up
	int m_fast_slowing = 0;
	int m_drag_type = 3;     // 0 static, 1 dynamic, 2 two fingers, 3 none

	bool m_palm_first = false;
	u8 m_palm_prev = 0;
	int m_palm_frames = 0;

	bool m_first_static = true;
	std::pair<int, int> m_static {0, 0};
	usize m_last_count = 0;
	bool m_added = false;
	u8 m_added_key = 0;
	f64 m_added_level = 0;
	std::pair<int, int> m_added_thresholds {0, 0};
	std::pair<int, int> m_sent {0, 0};

	// the offset that follows the force after a spell without clicks
	bool m_held_back = false;
	int m_peak = 0;
	int m_offset = 0;
	bool m_fresh = true;

	u8 m_key = 0;

public:
	//! 80 g and 210 g for one finger: a bit lighter and firmer than Windows offers.
	static constexpr f64 MIN_LEVEL = -0.75;
	static constexpr f64 MAX_LEVEL = 2.5;

	/*!
	 * @param[in] level The level of the Windows setting: 0 light, 1 medium, 2 firm, or in between.
	 *                  A little outside of that range the table is continued in a straight line.
	 * @param[in] adaptive Whether the thresholds follow the situation, or stay at those for one finger.
	 */
	void configure(const f64 level, const bool adaptive)
	{
		m_level = std::clamp(level, MIN_LEVEL, MAX_LEVEL);
		m_adaptive = adaptive;
		m_resend = true;
	}

	//! The row of the table that the last update chose.
	[[nodiscard]] u8 key() const
	{
		return m_key;
	}

	//! Makes the next update return the thresholds even if they did not change.
	void resend()
	{
		m_resend = true;
	}

	/*!
	 * Looks at one frame.
	 *
	 * @param[in] fingers The fingers on the pad.
	 * @param[in] palms How many palms are on the pad.
	 * @param[in] force The force on the pad in grams, as the firmware measured it.
	 * @param[in] clicked Whether the firmware has the button down.
	 * @param[in] dt The time since the last frame in seconds.
	 * @return The thresholds to send to the firmware, if they have to be sent.
	 */
	std::optional<ClickThresholds> update(const std::vector<ClickFinger> &fingers,
					      const usize palms,
					      const int force,
					      const bool clicked,
					      const f64 dt)
	{
		const usize n = fingers.size();

		if (!m_adaptive) {
			const std::pair<int, int> fixed = this->lookup(0x00);
			const bool send = m_resend || fixed != m_sent;

			m_key = 0;
			m_sent = fixed;
			m_resend = false;

			if (!send)
				return std::nullopt;

			return ClickThresholds {casts_u16(fixed.first), casts_u16(fixed.second), 0, 0};
		}

		// The speed of a single finger, and how it compares with the last 15 frames.
		f64 speed = 0;
		f64 ratio = 0;

		if (n == 1) {
			speed = this->speed(fingers.front(), dt);
			ratio = m_ratio.push(speed);
			m_ratio_reset = false;
		} else if (!m_ratio_reset) {
			m_ratio.reset();
			m_ratio_reset = true;
		}

		// The button is down with one or two fingers, and one of them travels: a drag.
		const bool drag = m_drag.step(
			[&] {
				const bool ok = clicked && (n == 1 || n == 2);
				if (ok)
					m_drag.remember(fingers);
				return ok;
			},
			[&] { return !clicked || n < 1 || (m_drag_type == 2 && n < 2); },
			[&] { return m_drag.travelled(fingers).value_or(0) > 0; });

		// Several fingers, the button up, and all of them travel: scrolling, pinching, swiping.
		const bool several = m_several.step(
			[&] {
				const bool ok = !clicked && n > 1;
				if (ok)
					m_several.remember(fingers);
				return ok;
			},
			[&] { return clicked || n < 2; },
			[&] { return m_several.travelled(fingers) == std::optional<usize> {n}; });

		if (!drag) {
			m_drag_type = 3;
		} else if (n > 1) {
			m_drag_type = 2;
		} else if (SLOW > speed) {
			m_drag_type = 0;
		} else if (speed > MOVING) {
			m_drag_type = 1;
		}

		// One finger, the button up, moving fast: pointing.
		const bool fast = m_fast.step(
			[&] {
				const bool ok = !clicked && n == 1;
				if (ok)
					m_fast.remember(fingers);
				return ok;
			},
			[&] {
				if (n != 1 || clicked)
					return true;

				if (m_fast.state == 1)
					return false;

				m_fast_slowing = 0.6 > ratio ? m_fast_slowing + 1 : 0;

				if (MOVING > speed || (0.6 > ratio && m_fast_slowing >= 3)) {
					m_fast_slowing = 0;
					return true;
				}

				return false;
			},
			[&] {
				if (!(speed > FAST))
					return false;

				return m_fast.travelled(fingers) == std::optional<usize> {n};
			});

		// Palms.
		u8 palm = 0;

		if (palms > 0) {
			if (n > 0) {
				palm = m_palm_first ? 3 : 4;
			} else {
				m_palm_first = true;
				palm = 1;
			}
		} else {
			m_palm_first = false;
		}

		const bool palm_changed = palm != m_palm_prev;
		m_palm_prev = palm;

		// The row of the table.
		u8 key = 0;

		if (palm == 1) {
			key = 0x04;
		} else if (palm == 4 && m_palm_frames < 0x28) {
			m_palm_frames++;
			key = 0x13;
		} else if (fast) {
			key = 0x0A;
		} else if (several) {
			key = 0x08;
		} else if (m_drag_type == 2) {
			key = 0x11;
		} else if (m_drag_type == 0) {
			key = 0x06;
		} else if (m_drag_type == 1) {
			key = 0x12;
		} else if (n == 0) {
			key = 0x00;
		} else {
			key = gsl::narrow_cast<u8>(std::min<usize>(n, 4) - 1);
		}

		m_key = key;

		int press = 0;
		int release = 0;
		std::tie(press, release) = this->lookup(key);

		// A slow drag: do not let go only because the finger relaxed a little.
		if (key != 0x06) {
			m_first_static = true;
		} else if (m_first_static) {
			if (release >= std::max(force - 5, 5))
				release = force > 10 ? force - 5 : 5;

			m_static = {press, release};
			m_first_static = false;
		} else {
			std::tie(press, release) = m_static;
		}

		// A finger was added while the button is down: keep the click.
		const int cap = std::max(5, force - std::min(40, static_cast<int>(0.3 * force)));

		if (clicked && n > 1 && n > m_last_count) {
			m_added_level = m_level;

			if (release >= cap)
				release = cap;

			m_added_key = key;
			m_added_thresholds = {press, release};
			m_added = true;
		} else if (m_added) {
			if (m_added_key == key && m_added_level == m_level)
				std::tie(press, release) = m_added_thresholds;
			else
				m_added = false;
		}

		// After a spell in which a press could not click, a press that is still on the pad must
		// not click at once: both thresholds are raised by what force there was, until it is let go.
		const bool in_drag = m_drag_type != 3;
		bool held_back = m_held_back;

		if (held_back && press == BLOCKED) {
			m_offset = 0;
			m_peak = 0;
			m_held_back = held_back = false;
			m_fresh = true;
		}

		const bool fresh = m_fresh;
		int offset = m_offset;
		int peak = m_peak;

		const bool leaving = m_sent.first == BLOCKED && press < BLOCKED;
		const int most = std::max(force, peak);
		const bool now = (leaving && (press - most) < static_cast<int>(press * (1.0 / 3.0))) ||
				 held_back;

		m_held_back = now;

		if (press == BLOCKED) {
			peak = peak == 0 ? force : static_cast<int>(force * 0.05 + peak * 0.95);
			m_peak = peak;
		}

		if (now) {
			if (peak != 0) {
				offset = peak;
				m_offset = offset;
				m_peak = 0;
			}

			if (force <= offset - 30)
				offset = force;

			m_offset = offset;

			if (n != 0 && force >= 50 && !in_drag) {
				m_held_back = true;

				if (fresh) {
					if (!(offset > force - press + 50)) {
						offset = force - press + 50;
						m_offset = offset;
					}

					m_fresh = false;
				}
			} else {
				offset = 0;
				m_peak = 0;
				m_held_back = false;
				m_offset = 0;
				m_fresh = true;
			}
		}

		press = press + offset < BLOCKED ? press + offset : BLOCKED;

		if (release + offset < BLOCKED)
			release = release + offset;

		const std::pair<int, int> thresholds {press, release};
		const bool send = m_resend || thresholds != m_sent || palm_changed;

		m_sent = thresholds;
		m_resend = false;

		if (palm != 4)
			m_palm_frames = 0;

		m_last_count = n;

		if (!send)
			return std::nullopt;

		return ClickThresholds {casts_u16(press), casts_u16(release), 0, palm};
	}

private:
	static u16 casts_u16(const int value)
	{
		return gsl::narrow_cast<u16>(std::clamp(value, 0, 0xFFFF));
	}

	[[nodiscard]] std::pair<int, int> lookup(const u8 key) const
	{
		const Row *row = &TABLE.back();

		for (const Row &r : TABLE) {
			if (r.key == key) {
				row = &r;
				break;
			}
		}

		// Below the first and above the last level the neighbouring pair is continued.
		const usize lo = (m_level >= 1) ? 1 : 0;
		const f64 f = m_level - static_cast<f64>(lo);

		const std::pair<int, int> a = row->levels[lo];
		const std::pair<int, int> b = row->levels[lo + 1];

		return {
			static_cast<int>(std::lround(a.first + f * (b.first - a.first))),
			static_cast<int>(std::lround(a.second + f * (b.second - a.second))),
		};
	}

	//! The squared speed of the single finger in (mm/s)^2. The first sample after a rest is dropped.
	f64 speed(const ClickFinger &finger, const f64 dt)
	{
		if (!m_prev.has_value()) {
			m_prev = finger;
			return 0;
		}

		const f64 dx = m_prev->x - finger.x;
		const f64 dy = m_prev->y - finger.y;
		const f64 v2 = (dx * dx + dy * dy) / (dt * dt);

		m_prev = finger;

		if (m_prev_speed == 0 && v2 != 0) {
			m_prev_speed = v2;
			return 0;
		}

		m_prev_speed = v2;
		return v2;
	}
};

} // namespace iptsd::core

#endif // IPTSD_CORE_GENERIC_CLICK_LOGIC_HPP
