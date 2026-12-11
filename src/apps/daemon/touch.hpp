// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_APPS_DAEMON_TOUCH_HPP
#define IPTSD_APPS_DAEMON_TOUCH_HPP

#include "uinput-device.hpp"

#include <common/casts.hpp>
#include <common/types.hpp>
#include <contacts/contact.hpp>
#include <core/generic/config.hpp>
#include <core/generic/contact-filter.hpp>
#include <core/generic/device.hpp>
#include <ipts/samples/button.hpp>

#include <gsl/gsl>

#include <linux/input-event-codes.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <vector>

namespace iptsd::apps::daemon {

class TouchDevice {
private:
	constexpr static usize MAX_CONTACTS = 16;

	constexpr static usize MAX_X = 9600;
	constexpr static usize MAX_Y = 7200;

	/*
	 * sqrt(MAX_X² + MAX_Y²)
	 */
	constexpr static usize DIAGONAL = 12000;

private:
	std::shared_ptr<UinputDevice> m_uinput = std::make_shared<UinputDevice>();

	// The daemon configuration. It can change while the device exists (configure()).
	core::Config m_config;

	// The configuration that the input device was made for: its resolution and its fuzz are
	// read by libinput when the device appears and cannot be changed afterwards.
	core::Config m_device_config;

	// Information about the device that the daemon is reading from.
	core::DeviceInfo m_info;

	// How far a contact can be outside of the touch area and still get registered.
	f64 m_overshoot = 0;

	// Whether all inputs will be lifted once a palm is registered.
	bool m_disable_on_palm = false;

	// The indices of the contacts in the current frame.
	std::set<usize> m_current {};

	// The indices of the contacts in the last frame.
	std::set<usize> m_last {};

	// The difference between m_last and m_current.
	std::set<usize> m_lift {};

	// The indices of the contacts that are reported as touches: accepted, on the pad and not
	// lifted. m_current also holds the rejected ones (palms), which userspace never sees.
	// Everything that is told about the touches as a whole follows this set: BTN_TOUCH, the
	// finger count in BTN_TOOL_*, the singletouch position and the motion scale.
	std::set<usize> m_active {};

	// The touches that count as fingers of a gesture for the motion scale: those of m_active
	// that are not longer than m_motion_scale_max_size. libinput keeps a touch above its palm
	// size out of every gesture, so one finger next to a resting thumb moves the pointer, and
	// has to move it at full speed.
	std::set<usize> m_gesture {};
	f64 m_motion_scale_max_size = 0;

	/*
	 * How many fingers the current gesture has, for the scales and for the coasting. It
	 * follows m_gesture up at once, and down only after m_gesture has been lower for
	 * GESTURE_TAIL_MS. libinput keeps a scroll or a swipe for 100 ms after a finger has left
	 * it before it decides what the rest is. Fingers do not leave a flick in the same frame,
	 * and the ones that are left must not change their speed, or stop, while it is still
	 * the same gesture.
	 */
	constexpr static f64 GESTURE_TAIL_MS = 100;
	usize m_gesture_fingers = 0;
	std::optional<std::chrono::steady_clock::time_point> m_gesture_drop = std::nullopt;

	// Counts the gestures: it moves on whenever m_gesture_fingers changes.
	usize m_gesture_generation = 0;

	/*
	 * A finger of a gesture that has gone is kept, and moved along with the others, for as
	 * long as the gesture is in flight: another of its fingers is on the pad and at least
	 * this fast (mm/s), for at most FLIGHT_MAX_MS after the finger went.
	 *
	 * libinput sends nothing while the number of fingers of a running scroll or swipe has
	 * changed: it waits 100 ms to see what the gesture becomes ("Don't send events when
	 * we're unsure in which mode we are", tp_gesture_post_events). The fingers of a flick
	 * leave the pad one after the other, up to 80 ms apart in a recording of ordinary
	 * three-finger swipes, the last ones still at 100 to 400 mm/s. With the first one
	 * lifted after the grace period the swipe fell silent there and ended that much after
	 * its last motion, which the desktop takes for a swipe that had stopped.
	 */
	constexpr static f64 FLIGHT_SPEED = 60;
	constexpr static f64 FLIGHT_MAX_MS = 150;

	// The motion that was reported in this frame for the fingers of the gesture that are on
	// the pad, summed up, and how many they were.
	Vector2<f64> m_group_step = Vector2<f64>::Zero();
	usize m_group_count = 0;

	// The start of a gesture, for two fingers and for three and more: how far a finger is
	// reported to move (mm) before the motion scale applies to it, and at what scale until then.
	f64 m_two_finger_start_travel = 2.0;
	f64 m_two_finger_start_scale = 1.0;
	f64 m_multi_finger_start_travel = 2.5;
	f64 m_multi_finger_start_scale = 1.0;

	// The index of the contact that is emitted through the singletouch API.
	usize m_single_index = 0;

	// Whether the device is enabled.
	bool m_enabled = true;

	// Grace period before a disappeared contact is reported as lifted. Bridges
	// single-frame detection dropouts ("blinking") that otherwise produce ghost
	// taps (a blink during a two-finger scroll reads as a two-finger tap).
	f64 m_lift_grace_ms = 0;

	// Motion scale applied while two or more fingers are down (scroll, pinch,
	// swipe). libinput derives scroll distance from finger travel with no speed
	// setting of its own, so this is where scroll speed can be adjusted. Each
	// contact keeps a persistent offset so its reported position stays
	// continuous when the finger count changes; no pointer jumps.
	f64 m_multi_finger_motion_scale = 1.0;
	f64 m_two_finger_motion_scale = -1.0;
	struct MotionScale {
		Vector2<f64> last;
		Vector2<f64> offset = Vector2<f64>::Zero();

		// The gesture the contact is part of (see m_gesture_generation), where the contact
		// was reported when it began, and whether it has been reported far enough from there
		// for the gesture to be under way.
		usize generation = 0;
		Vector2<f64> origin = Vector2<f64>::Zero();
		bool recognised = false;

		// When the contact was last seen, and how fast the finger was then, in mm/s.
		std::chrono::steady_clock::time_point time {};
		f64 speed = 0;
	};

	// The start scale is for gestures that begin slowly: it applies in full up to this speed
	// of the finger (mm/s).
	constexpr static f64 START_SLOW = 20;
	std::map<usize, MotionScale> m_mscale {};

	// Exponential position smoothing factor in (0, 1]; 0 or 1 disables it.
	f64 m_position_smoothing = 0;
	std::map<usize, Vector2<f64>> m_smoothed {};

	// Motion conditioning per contact (adaptive low-pass, settling after touch-down,
	// no motion from a breaking contact, coasting for flicks only). When it is
	// configured it replaces the exponential smoothing above, and the velocity a held
	// contact continues with comes from it. It works in millimetres.
	core::ContactFilterConfig m_filter_config {};
	std::map<usize, core::ContactFilter> m_filters {};
	f64 m_width_mm = 1;
	f64 m_height_mm = 1;

	// Last emitted sample per contact index, used to keep a contact that is being
	// held by the lift grace period moving at its last velocity instead of freezing.
	// A frozen tail reads as "fingers stopped" to libinput and kills flick momentum.
	struct Motion {
		contacts::Contact<f64> contact;
		Vector2<f64> velocity = Vector2<f64>::Zero();  // normalized units per second
		std::chrono::steady_clock::time_point time;

		// Set while the contact is held by the lift grace: whether it coasts, which is
		// decided when it disappears.
		bool held = false;
		bool coasting = false;
	};
	std::map<usize, Motion> m_motion {};
	std::chrono::steady_clock::time_point m_now {};

	// When each active contact index was last actually detected.
	std::map<usize, std::chrono::steady_clock::time_point> m_last_seen {};

public:
	TouchDevice(const core::Config &config, const core::DeviceInfo &info)
		: m_config {config},
		  m_device_config {config},
		  m_info {info}
	{
		if (info.is_touchscreen())
			m_uinput->set_name("Touchscreen");
		else
			m_uinput->set_name("Touchpad");

		m_uinput->set_vendor(info.vendor);
		m_uinput->set_product(info.product);

		m_uinput->set_evbit(EV_ABS);
		m_uinput->set_evbit(EV_KEY);

		m_uinput->set_keybit(BTN_TOUCH);

		if (info.is_touchpad()) {
			m_uinput->set_keybit(BTN_LEFT);
			m_uinput->set_keybit(BTN_TOOL_FINGER);
			m_uinput->set_keybit(BTN_TOOL_DOUBLETAP);
			m_uinput->set_keybit(BTN_TOOL_TRIPLETAP);
			m_uinput->set_keybit(BTN_TOOL_QUADTAP);
			m_uinput->set_keybit(BTN_TOOL_QUINTTAP);

			m_uinput->set_propbit(INPUT_PROP_POINTER);
			m_uinput->set_propbit(INPUT_PROP_BUTTONPAD);
		} else {
			m_uinput->set_propbit(INPUT_PROP_DIRECT);
		}

		this->configure(config);

		const f64 diag = std::hypot(config.width, config.height);

		// Resolution for X / Y is expected to be units/mm.
		const i32 res_x = casts::to<i32>(std::round(MAX_X / (config.width * 10)));
		const i32 res_y = casts::to<i32>(std::round(MAX_Y / (config.height * 10)));
		const i32 res_d = casts::to<i32>(std::round(DIAGONAL / (diag * 10)));

		/*
		 * libinput keeps its jitter hysteresis (a small positional deadband) switched off
		 * on a fresh touchpad device until it happens to observe a one-finger wobble, and
		 * forgets that every time the device is recreated (i.e. every iptsd restart, so
		 * every resume from suspend). A nonzero fuzz on the position axes makes libinput
		 * enable the hysteresis from the first event, using the fuzz as its margin.
		 * libinput's udev callout zeroes the kernel fuzz again, so the kernel does not
		 * filter the data a second time. 0.25 mm matches libinput's own default margin.
		 */
		i32 fuzz_x = 0;
		i32 fuzz_y = 0;
		if (info.is_touchpad() && config.touchpad_hysteresis_mm > 0) {
			fuzz_x = casts::to<i32>(std::round(res_x * config.touchpad_hysteresis_mm));
			fuzz_y = casts::to<i32>(std::round(res_y * config.touchpad_hysteresis_mm));
		}

		m_uinput->set_absinfo(ABS_MT_SLOT, 0, MAX_CONTACTS, 0);
		m_uinput->set_absinfo(ABS_MT_TRACKING_ID, 0, MAX_CONTACTS, 0);
		m_uinput->set_absinfo(ABS_MT_POSITION_X, 0, MAX_X, res_x, fuzz_x);
		m_uinput->set_absinfo(ABS_MT_POSITION_Y, 0, MAX_Y, res_y, fuzz_y);
		m_uinput->set_absinfo(ABS_MT_ORIENTATION, 0, 180, 0);
		m_uinput->set_absinfo(ABS_MT_TOUCH_MAJOR, 0, DIAGONAL, res_d);
		m_uinput->set_absinfo(ABS_MT_TOUCH_MINOR, 0, DIAGONAL, res_d);
		m_uinput->set_absinfo(ABS_X, 0, MAX_X, res_x, fuzz_x);
		m_uinput->set_absinfo(ABS_Y, 0, MAX_Y, res_y, fuzz_y);

		m_uinput->create();
	}

	/*!
	 * Takes from a configuration everything that can change while the device exists, which
	 * is everything but the device itself (see @ref same_device). Contacts that are on the
	 * pad stay where they are reported: the motion scales work on the motion of a frame, and
	 * the filters keep what they know.
	 *
	 * @param[in] config The configuration to apply.
	 */
	void configure(const core::Config &config)
	{
		const core::DeviceInfo &info = m_info;

		m_config = config;

		if (info.is_touchpad()) {
			m_overshoot = config.touchpad_overshoot;
			m_disable_on_palm = config.touchpad_disable_on_palm;
		} else {
			m_overshoot = config.touchscreen_overshoot;
			m_disable_on_palm = config.touchscreen_disable_on_palm;
		}

		if (info.is_touchpad()) {
			m_lift_grace_ms = config.touchpad_lift_grace_ms;
			m_position_smoothing = config.touchpad_position_smoothing;
			m_multi_finger_motion_scale = config.touchpad_multi_finger_motion_scale;
			m_two_finger_motion_scale = config.touchpad_two_finger_motion_scale;

			const f64 diagonal = std::hypot(config.width, config.height);
			if (diagonal > 0)
				m_motion_scale_max_size = config.touchpad_motion_scale_max_size / diagonal;

			m_two_finger_start_travel = std::max(config.touchpad_two_finger_start_travel, 0.0);
			m_multi_finger_start_travel = std::max(config.touchpad_multi_finger_start_travel, 0.0);
			m_two_finger_start_scale = std::clamp(config.touchpad_two_finger_start_scale, 0.25, 4.0);
			m_multi_finger_start_scale =
				std::clamp(config.touchpad_multi_finger_start_scale, 0.25, 4.0);

			// motion_scale() only knows how to slow motion down.
			for (const f64 scale : {m_multi_finger_motion_scale, m_two_finger_motion_scale}) {
				if (scale == 0 || scale > 1)
					spdlog::warn("A motion scale of {} is not used: only values above 0 "
						     "and up to 1 scale the motion",
						     scale);
			}

			// The conditioning thinks in millimetres: without the size of the
			// touchpad (width and height are centimetres) it stays off.
			if (config.width > 0 && config.height > 0) {
				m_filter_config = config.contact_filter();
				m_width_mm = config.width * 10;
				m_height_mm = config.height * 10;
			}
		}

		// The contacts that are on the pad keep their filters.
		for (auto &[index, filter] : m_filters)
			filter.configure(m_filter_config);
	}

	/*!
	 * Whether the input device that exists is the one that a configuration asks for. If
	 * not, the device has to be made again: the size of the pad and the fuzz (HysteresisMm)
	 * are properties of the device.
	 *
	 * @param[in] config The configuration to compare with the one the device was made for.
	 */
	[[nodiscard]] bool same_device(const core::Config &config) const
	{
		const auto fuzz = [&](const core::Config &c) {
			return m_info.is_touchpad() ? std::max(c.touchpad_hysteresis_mm, 0.0) : 0.0;
		};

		return config.width == m_device_config.width && config.height == m_device_config.height &&
		       fuzz(config) == fuzz(m_device_config);
	}

	/*!
	 * Passes a frame of detected contacts to the linux kernel.
	 *
	 * @param[in] contacts All currently active contacts.
	 */
	void update(const std::vector<contacts::Contact<f64>> &contacts, const f64 frame_ms)
	{
		// If the touch device is disabled ignore all inputs.
		if (!m_enabled)
			return;

		// The time of the frame, not the time at which it happens to be processed: after a
		// stall the frames arrive in a burst, and speeds measured across it would be absurd.
		m_now = std::chrono::steady_clock::time_point {
			std::chrono::duration_cast<std::chrono::steady_clock::duration>(
				std::chrono::duration<f64, std::milli> {frame_ms}),
		};

		// Find the inputs that need to be lifted
		this->search_lifted(contacts);

		// Hold recently-disappeared contacts for a short grace period.
		this->apply_lift_grace();

		if (this->is_blocked(contacts)) {
			this->lift_all();
			m_active.clear();
			m_gesture.clear();
			m_gesture_fingers = 0;
			m_gesture_drop.reset();
			m_smoothed.clear();
			m_filters.clear();
			m_motion.clear();
			m_mscale.clear();
		} else {
			this->process(contacts);
		}

		this->sync();
	}

	/*!
	 * Passes a sample of the touchpad button to the linux kernel.
	 *
	 * @param[in] button The state of the touchpad button (pressed / released).
	 */
	void update(const ipts::samples::Button &button)
	{
		// If the touch device is disabled ignore all inputs.
		if (!m_enabled)
			return;

		m_uinput->emit(EV_KEY, BTN_LEFT, button.active ? 1 : 0);
		this->sync();
	}

	/*!
	 * Disables the touch device and lifts all contacts.
	 */
	void disable()
	{
		m_enabled = false;

		// Lift all currently active contacts.
		this->lift_all();
		this->sync();

		m_current.clear();
		m_last.clear();
		m_lift.clear();
		m_active.clear();
		m_gesture.clear();
		m_gesture_fingers = 0;
		m_gesture_drop.reset();
		m_smoothed.clear();
		m_filters.clear();
		m_motion.clear();
		m_mscale.clear();
	}

	/*!
	 * Enables the touch device.
	 */
	void enable()
	{
		m_enabled = true;
	}

	/*!
	 * Whether the touch device is disabled or enabled.
	 *
	 * @return true if the touch device is enabled.
	 */
	[[nodiscard]] bool enabled() const
	{
		return m_enabled;
	}

	/*!
	 * Whether the touch device is currently active.
	 *
	 * @return true if there are any active inputs.
	 */
	[[nodiscard]] bool active() const
	{
		return !m_current.empty();
	}

private:
	/*!
	 * Builds the difference between the current and the last frame.
	 * Contacts that were present in the last frame but not in this one have to be lifted.
	 *
	 * @param[in] contacts All currently active contacts.
	 */
	void search_lifted(const std::vector<contacts::Contact<f64>> &contacts)
	{
		std::swap(m_current, m_last);

		m_current.clear();

		// Build a set of current indices
		for (const contacts::Contact<f64> &contact : contacts) {
			if (!contact.index.has_value())
				continue;

			m_current.insert(contact.index.value());
		}

		m_lift.clear();

		// Determine all indices that were in the last frame but not in this one
		std::set_difference(m_last.cbegin(),
		                    m_last.cend(),
		                    m_current.cbegin(),
		                    m_current.cend(),
		                    std::inserter(m_lift, m_lift.begin()));
	}

	/*!
	 * Keeps contacts that disappeared less than LiftGraceMs ago out of m_lift,
	 * so that single-frame detection dropouts do not reach userspace as
	 * touch-up/touch-down pairs. Held indices stay in m_current so the
	 * BTN_TOOL_* finger count remains stable during the dropout.
	 */
	void apply_lift_grace()
	{
		const auto now = m_now;

		for (const usize &index : m_current)
			m_last_seen[index] = now;

		if (m_lift_grace_ms <= 0)
			return;

		const auto gone_for = [&](const usize index) {
			const auto seen = m_last_seen.find(index);
			if (seen == m_last_seen.cend())
				return 2 * m_lift_grace_ms;

			return std::chrono::duration<f64, std::milli>(now - seen->second).count();
		};

		/*
		 * The fingers of a gesture are lifted together. They do not leave the pad in the
		 * same frame, and lifted one by one the gesture fell silent with the first (see
		 * FLIGHT_SPEED). So a finger of a gesture whose grace period has run out waits
		 * while the gesture is in flight, and for the others that have gone since, for at
		 * most FLIGHT_MAX_MS; it moves along with them meanwhile.
		 */
		bool others_held = false;
		bool in_flight = false;

		if (m_gesture_fingers >= 2) {
			for (const usize &index : m_lift) {
				if (m_gesture.find(index) != m_gesture.cend() && gone_for(index) < m_lift_grace_ms)
					others_held = true;
			}

			// m_current holds the contacts of this frame here, the held ones are added below.
			for (const usize &index : m_current) {
				const auto scale = m_mscale.find(index);

				if (m_gesture.find(index) != m_gesture.cend() && scale != m_mscale.cend() &&
				    scale->second.speed >= FLIGHT_SPEED)
					in_flight = true;
			}
		}

		for (auto it = m_lift.begin(); it != m_lift.end();) {
			const f64 elapsed = gone_for(*it);

			const bool waits = (others_held || in_flight) && m_gesture.find(*it) != m_gesture.cend() &&
					   elapsed < FLIGHT_MAX_MS;

			if (elapsed < m_lift_grace_ms || waits) {
				m_current.insert(*it);
				it = m_lift.erase(it);
			} else {
				m_last_seen.erase(*it);
				++it;
			}
		}
	}

	/*!
	 * Checks if the touch device should be disabled because of a palm.
	 *
	 * @param[in] contacts All currently active contacts.
	 * @return true if all contacts should be lifted.
	 */
	[[nodiscard]] bool is_blocked(const std::vector<contacts::Contact<f64>> &contacts) const
	{
		if (!m_disable_on_palm)
			return false;

		return std::any_of(contacts.cbegin(), contacts.cend(), [&](const auto &c) {
			return !c.valid.value_or(true);
		});
	}

	/*!
	 * Emits linux multitouch events for every contact.
	 *
	 * @param[in] contacts All currently active contacts.
	 */
	void process(const std::vector<contacts::Contact<f64>> &contacts)
	{
		// Which contacts are touches in this frame; this also picks the singletouch contact.
		this->update_active(contacts);

		m_group_step = Vector2<f64>::Zero();
		m_group_count = 0;

		for (const contacts::Contact<f64> &contact : contacts) {
			// Ignore contacts without an index
			if (!contact.index.has_value())
				continue;

			const usize index = contact.index.value();

			// Ignore unstable changes
			if (!contact.stable.value_or(true))
				continue;

			const bool lift = this->is_lifted(contact);

			contacts::Contact<f64> smoothed = contact;
			if (!lift) {
				if (m_filter_config.enabled())
					smoothed.mean = this->condition(index, contact);
				else
					smoothed.mean = this->smooth(index, contact.mean);

				smoothed.mean = this->scale_motion(index, smoothed.mean);

				// What this finger of the gesture was reported to move, for the ones that
				// are held (not the frame in which it comes back from being held itself).
				const auto before = m_motion.find(index);
				if (before != m_motion.cend() && !before->second.held &&
				    m_gesture.find(index) != m_gesture.cend()) {
					m_group_step += smoothed.mean - before->second.contact.mean;
					m_group_count++;
				}

				this->record_motion(index, smoothed);
			} else {
				m_smoothed.erase(index);
				m_filters.erase(index);
				m_motion.erase(index);
				m_mscale.erase(index);
			}

			if (!lift)
				this->emit_multitouch(smoothed);
			else
				this->lift_multitouch(index);

			// If this is the selected singletouch contact, emit its position.
			if (m_single_index == index && !lift)
				this->emit_singletouch(smoothed);
		}

		for (const usize &index : m_lift) {
			this->lift_multitouch(index);
			m_smoothed.erase(index);
			m_filters.erase(index);
			m_motion.erase(index);
			m_mscale.erase(index);
		}

		// Contacts held by the lift grace period: continue them along their last
		// velocity so a lift mid-motion does not look like a stop followed by a lift.
		for (const usize &index : m_current) {
			if (contacts::Contact<f64>::find_in_frame(index, contacts).has_value())
				continue;

			const auto it = m_motion.find(index);
			if (it == m_motion.end())
				continue;

			/*
			 * Only a finger that left a gesture coasts. What takes up its momentum is the
			 * kinetic scrolling of the desktop; for the pointer there is no such thing,
			 * and a finger that was lifted while it moved would carry the pointer on for
			 * the grace period: 5 mm of finger travel after a flick at 90 mm/s.
			 * Whether it coasts is decided when it disappears, and holds until it is
			 * lifted: the other fingers of the gesture may be lifted before it.
			 */
			Motion &motion = it->second;

			if (!motion.held) {
				motion.held = true;
				motion.coasting = m_gesture_fingers >= 2 && m_gesture.find(index) != m_gesture.cend();
			}

			contacts::Contact<f64> held = motion.contact;
			if (motion.coasting) {
				const f64 dt = std::chrono::duration<f64>(m_now - motion.time).count();

				if (m_group_count > 0) {
					// With the fingers of the gesture that are still there, and from now on
					// at their speed.
					const Vector2<f64> step = m_group_step / casts::to<f64>(m_group_count);

					held.mean += step;
					if (dt > 0)
						motion.velocity = step / dt;
				} else {
					held.mean += motion.velocity * std::clamp(dt, 0.0, 0.2);
				}
			}

			// Step by step, so that the contact is where the coasting has put it.
			motion.contact.mean = held.mean;
			motion.time = m_now;

			this->emit_multitouch(held);

			if (index == m_single_index)
				this->emit_singletouch(held);
		}

		this->emit_touch_state();
	}

	/*!
	 * Whether a contact is not reported as a touch: it was rejected (a palm), or it is too far
	 * outside of the screen.
	 */
	[[nodiscard]] bool is_lifted(const contacts::Contact<f64> &contact) const
	{
		const f64 ox = m_overshoot / m_config.width;
		const f64 oy = m_overshoot / m_config.height;

		bool lift = !contact.valid.value_or(true);
		lift |= contact.mean.x() < -ox || contact.mean.x() > (ox + 1);
		lift |= contact.mean.y() < -oy || contact.mean.y() > (oy + 1);

		return lift;
	}

	/*!
	 * Brings m_active up to the frame, before anything is emitted, so that every contact of
	 * the frame sees the same number of touches.
	 *
	 * A rejected contact used to count as a finger and could keep the singletouch state to
	 * itself. With a palm on the pad, libinput then got a finger count that was too high (one
	 * finger moved the pointer at the two-finger scale, or was taken for a swipe), or no
	 * BTN_TOUCH at all, which leaves every touch hovering: no pointer, no tap, no scroll.
	 *
	 * @param[in] contacts All currently active contacts.
	 */
	void update_active(const std::vector<contacts::Contact<f64>> &contacts)
	{
		for (const usize &index : m_lift)
			m_active.erase(index);

		for (const contacts::Contact<f64> &contact : contacts) {
			if (!contact.index.has_value())
				continue;

			// An unstable contact is not emitted in this frame: it stays what it was.
			if (!contact.stable.value_or(true))
				continue;

			const usize index = contact.index.value();

			if (this->is_lifted(contact)) {
				m_active.erase(index);
				m_gesture.erase(index);
				continue;
			}

			m_active.insert(index);

			if (m_motion_scale_max_size > 0 && contact.size.maxCoeff() > m_motion_scale_max_size)
				m_gesture.erase(index);
			else
				m_gesture.insert(index);
		}

		// Contacts that are held by the lift grace period are in m_current and stay as they are.
		for (auto it = m_active.begin(); it != m_active.end();) {
			if (m_current.find(*it) == m_current.cend())
				it = m_active.erase(it);
			else
				++it;
		}

		for (auto it = m_gesture.begin(); it != m_gesture.end();) {
			if (m_active.find(*it) == m_active.cend())
				it = m_gesture.erase(it);
			else
				++it;
		}

		usize fingers = m_gesture_fingers;

		if (m_gesture.size() >= m_gesture_fingers || m_gesture.empty()) {
			fingers = m_gesture.size();
			m_gesture_drop.reset();
		} else {
			if (!m_gesture_drop.has_value())
				m_gesture_drop = m_now;

			const f64 lower =
				std::chrono::duration<f64, std::milli>(m_now - m_gesture_drop.value()).count();

			if (lower >= GESTURE_TAIL_MS) {
				fingers = m_gesture.size();
				m_gesture_drop.reset();
			}
		}

		if (fingers != m_gesture_fingers) {
			m_gesture_fingers = fingers;
			m_gesture_generation++;
		}

		// The singletouch events follow one touch. When it is gone the next one takes over in
		// the same frame, without a BTN_TOUCH release in between.
		if (m_active.find(m_single_index) == m_active.cend() && !m_active.empty())
			m_single_index = *m_active.begin();
	}

	/*!
	 * Tells whether anything touches the device, and on a touchpad how many fingers.
	 */
	void emit_touch_state() const
	{
		const usize count = m_active.size();

		m_uinput->emit(EV_KEY, BTN_TOUCH, count > 0 ? 1 : 0);

		if (!m_info.is_touchpad())
			return;

		m_uinput->emit(EV_KEY, BTN_TOOL_FINGER, count == 1 ? 1 : 0);
		m_uinput->emit(EV_KEY, BTN_TOOL_DOUBLETAP, count == 2 ? 1 : 0);
		m_uinput->emit(EV_KEY, BTN_TOOL_TRIPLETAP, count == 3 ? 1 : 0);
		m_uinput->emit(EV_KEY, BTN_TOOL_QUADTAP, count == 4 ? 1 : 0);
		m_uinput->emit(EV_KEY, BTN_TOOL_QUINTTAP, count >= 5 ? 1 : 0);
	}

	/*!
	 * Applies exponential smoothing to a contact position. The first sample of a
	 * contact is passed through unchanged so touch-down position is exact.
	 */
	Vector2<f64> smooth(const usize index, const Vector2<f64> &mean)
	{
		if (m_position_smoothing <= 0 || m_position_smoothing >= 1)
			return mean;

		const auto it = m_smoothed.find(index);
		if (it == m_smoothed.end()) {
			m_smoothed[index] = mean;
			return mean;
		}

		it->second += m_position_smoothing * (mean - it->second);
		return it->second;
	}

	/*!
	 * Runs a contact through its motion conditioning (see core::ContactFilter),
	 * which works in millimetres on the unscaled position.
	 */
	Vector2<f64> condition(const usize index, const contacts::Contact<f64> &contact)
	{
		auto it = m_filters.find(index);
		if (it == m_filters.end())
			it = m_filters.emplace(index, core::ContactFilter {m_filter_config}).first;

		const f64 t = std::chrono::duration<f64>(m_now.time_since_epoch()).count();
		const Vector2<f64> mm {contact.mean.x() * m_width_mm, contact.mean.y() * m_height_mm};
		const Vector2<f64> out = it->second.update(mm, contact.strength, t);

		return Vector2<f64> {out.x() / m_width_mm, out.y() / m_height_mm};
	}

	/*!
	 * The factor that scale_motion applies to motion with the current number of fingers.
	 */
	[[nodiscard]] f64 motion_scale() const
	{
		/*
		 * Two fingers (scroll, pinch) and three or more (swipes) can be
		 * scaled separately; the two-finger scale falls back to the
		 * multi-finger one when unset.
		 */
		f64 scale = 1.0;
		if (m_gesture_fingers == 2)
			scale = m_two_finger_motion_scale >= 0 ? m_two_finger_motion_scale : m_multi_finger_motion_scale;
		else if (m_gesture_fingers >= 3)
			scale = m_multi_finger_motion_scale;

		return (scale > 0 && scale < 1) ? scale : 1.0;
	}

	/*!
	 * How far a finger of the current gesture has to be reported to move, in millimetres,
	 * before the motion scale applies to it.
	 *
	 * The defaults follow libinput (min_move in tp_gesture_detect_motion_gestures,
	 * evdev-mt-touchpad-gestures.c, 1.32): 1.5 mm for two fingers, 2.0 mm for three and 0.5 mm
	 * more for every further finger, each plus half a millimetre for the hysteresis and for
	 * rounding. MultiFingerStartTravel has to be larger where the desktop wants a swipe to
	 * move before it follows it.
	 */
	[[nodiscard]] f64 start_travel() const
	{
		const usize fingers = m_gesture_fingers;

		if (fingers <= 2)
			return m_two_finger_start_travel;

		return m_multi_finger_start_travel + 0.5 * casts::to<f64>(std::min<usize>(fingers, 5) - 3);
	}

	/*!
	 * The scale of the fingers of the current gesture until they are past start_travel().
	 */
	[[nodiscard]] f64 start_scale() const
	{
		const usize fingers = m_gesture_fingers;

		if (fingers < 2)
			return 1.0;

		return fingers == 2 ? m_two_finger_start_scale : m_multi_finger_start_scale;
	}

	/*!
	 * Scales a contact's motion while two or more fingers are down. The scaled
	 * motion is accumulated into a per-contact offset, so the reported position
	 * is continuous across changes of the finger count and the offset simply
	 * persists until the contact lifts.
	 */
	Vector2<f64> scale_motion(const usize index, const Vector2<f64> &mean)
	{
		auto it = m_mscale.find(index);
		if (it == m_mscale.end()) {
			m_mscale[index] = MotionScale {
				mean, Vector2<f64>::Zero(), m_gesture_generation, mean, false, m_now,
			};
			return mean;
		}

		MotionScale &m = it->second;
		const Vector2<f64> delta = mean - m.last;

		if (m.generation != m_gesture_generation) {
			m.generation = m_gesture_generation;
			m.origin = m.last + m.offset;
			m.recognised = false;
		}

		// The speed of the finger over this frame, in mm/s.
		const f64 dt = std::chrono::duration<f64>(m_now - m.time).count();
		const f64 speed =
			dt > 0 ? Vector2<f64> {delta.x() * m_width_mm, delta.y() * m_height_mm}.norm() / dt : 0;

		m.last = mean;
		m.time = m_now;
		m.speed = speed;

		/*
		 * The scale is for the gesture, not for its recognition. libinput decides what
		 * two or more fingers are doing once each has moved a minimum distance from where
		 * it was when the gesture began, and what they move until then is lost: it is not
		 * scrolled later. Scaled from the start, that distance took the fingers 1 / scale
		 * as far (3.3 mm for 1.5 mm at 0.45), and a slow scroll started noticeably late.
		 * A swipe of three fingers has a second such distance behind libinput's: the
		 * desktop only starts to follow it once the swipe has moved a little (GNOME Shell:
		 * 16 units of unaccelerated motion, 1.5 mm on this scale).
		 * So every contact moves at the start scale, 1 by default, until it has been
		 * reported past the start travel. One finger alone is never scaled.
		 *
		 * That is for gestures that begin slowly. Fingers that are already fast are past
		 * those distances within a frame or two at any scale, and those frames at another
		 * scale than the ones that follow put a step into the speed at the start of every
		 * flick: fast, then slower, then fast again. So the start scale holds up to
		 * START_SLOW, and above it the reported speed stays what it was there until the
		 * motion scale has caught up with it: a finger that gets faster is never reported
		 * getting slower.
		 */
		const f64 motion_scale = this->motion_scale();
		f64 scale = motion_scale;

		if (!m.recognised) {
			const f64 start_scale = this->start_scale();

			scale = start_scale;
			if (speed > START_SLOW)
				scale = std::clamp(start_scale * START_SLOW / speed,
						   std::min(start_scale, motion_scale),
						   std::max(start_scale, motion_scale));
		}

		m.offset += delta * (scale - 1);

		Vector2<f64> out = mean + m.offset;
		out.x() = std::clamp(out.x(), 0.0, 1.0);
		out.y() = std::clamp(out.y(), 0.0, 1.0);

		/*
		 * At the edge the offset is cut back to what was reported. Kept as it was, the
		 * finger would first have to make up the excess before the position moved again:
		 * after a scroll, a finger that stayed down found a strip of the pad dead in both
		 * directions (as wide as the offset, 0.55 of the scrolled distance at a scale of
		 * 0.45).
		 */
		m.offset = out - mean;

		if (!m.recognised) {
			const Vector2<f64> travel {
				(out.x() - m.origin.x()) * m_width_mm,
				(out.y() - m.origin.y()) * m_height_mm,
			};

			m.recognised = travel.norm() >= this->start_travel();
		}

		return out;
	}

	/*!
	 * Remembers the emitted sample of a contact and updates its velocity estimate.
	 */
	void record_motion(const usize index, const contacts::Contact<f64> &contact)
	{
		/*
		 * With the motion conditioning, the velocity for a held contact is the one
		 * the filter measured before the contact started to break, and it is zero
		 * unless the contact was a flick. It refers to the unscaled position, the
		 * reported one moves by the motion scale of the current gesture.
		 */
		const auto filter = m_filters.find(index);
		if (filter != m_filters.cend()) {
			const Vector2<f64> v = filter->second.coast_velocity() * this->motion_scale();

			m_motion[index] = Motion {
				contact,
				Vector2<f64> {v.x() / m_width_mm, v.y() / m_height_mm},
				m_now,
			};
			return;
		}

		auto it = m_motion.find(index);
		if (it == m_motion.end()) {
			m_motion[index] = Motion {contact, Vector2<f64>::Zero(), m_now};
			return;
		}

		Motion &m = it->second;
		const f64 dt = std::chrono::duration<f64>(m_now - m.time).count();
		if (dt > 0) {
			const Vector2<f64> v = (contact.mean - m.contact.mean) / dt;
			// Light low-pass so one noisy frame does not define the flick velocity.
			m.velocity = 0.5 * m.velocity + 0.5 * v;
		}
		m.contact = contact;
		m.time = m_now;
		m.held = false;
		m.coasting = false;
	}

	/*!
	 * Emits a lift event using the linux multitouch protocol.
	 */
	void lift_multitouch(const usize index) const
	{
		m_uinput->emit(EV_ABS, ABS_MT_SLOT, casts::to<i32>(index));
		m_uinput->emit(EV_ABS, ABS_MT_TRACKING_ID, -1);
	}

	/*!
	 * Emits a contact event using the linux multitouch protocol.
	 *
	 * @param[in] contact The contact to emit.
	 */
	void emit_multitouch(const contacts::Contact<f64> &contact) const
	{
		const Vector2<f64> size = contact.size;

		Vector2<f64> mean = contact.mean;

		mean.x() = std::clamp(mean.x(), 0.0, 1.0);
		mean.y() = std::clamp(mean.y(), 0.0, 1.0);

		const i32 index = casts::to<i32>(contact.index.value_or(0));

		const i32 x = casts::to<i32>(std::round(mean.x() * MAX_X));
		const i32 y = casts::to<i32>(std::round(mean.y() * MAX_Y));

		const i32 angle = casts::to<i32>(std::round(contact.orientation * 180));
		const i32 major = casts::to<i32>(std::round(size.maxCoeff() * DIAGONAL));
		const i32 minor = casts::to<i32>(std::round(size.minCoeff() * DIAGONAL));

		m_uinput->emit(EV_ABS, ABS_MT_SLOT, index);
		m_uinput->emit(EV_ABS, ABS_MT_TRACKING_ID, index);
		m_uinput->emit(EV_ABS, ABS_MT_POSITION_X, x);
		m_uinput->emit(EV_ABS, ABS_MT_POSITION_Y, y);

		m_uinput->emit(EV_ABS, ABS_MT_ORIENTATION, angle);
		m_uinput->emit(EV_ABS, ABS_MT_TOUCH_MAJOR, major);
		m_uinput->emit(EV_ABS, ABS_MT_TOUCH_MINOR, minor);
	}

	/*!
	 * Emits a lift event using the linux singletouch protocol.
	 */
	void lift_singletouch() const
	{
		m_uinput->emit(EV_KEY, BTN_TOUCH, 0);

		if (m_info.is_touchpad()) {
			m_uinput->emit(EV_KEY, BTN_LEFT, 0);
			m_uinput->emit(EV_KEY, BTN_TOOL_FINGER, 0);
			m_uinput->emit(EV_KEY, BTN_TOOL_DOUBLETAP, 0);
			m_uinput->emit(EV_KEY, BTN_TOOL_TRIPLETAP, 0);
			m_uinput->emit(EV_KEY, BTN_TOOL_QUADTAP, 0);
			m_uinput->emit(EV_KEY, BTN_TOOL_QUINTTAP, 0);
		}
	}

	/*!
	 * Emits the position of a contact using the linux singletouch protocol. Whether there is a
	 * touch, and how many, is told once per frame by emit_touch_state().
	 *
	 * @param[in] contact The contact to emit.
	 */
	void emit_singletouch(const contacts::Contact<f64> &contact) const
	{
		Vector2<f64> mean = contact.mean;

		mean.x() = std::clamp(mean.x(), 0.0, 1.0);
		mean.y() = std::clamp(mean.y(), 0.0, 1.0);

		const i32 x = casts::to<i32>(std::round(mean.x() * MAX_X));
		const i32 y = casts::to<i32>(std::round(mean.y() * MAX_Y));

		m_uinput->emit(EV_ABS, ABS_X, x);
		m_uinput->emit(EV_ABS, ABS_Y, y);
	}

	/*!
	 * Lifts all currently active inputs.
	 */
	void lift_all() const
	{
		for (const usize &index : m_current) {
			m_uinput->emit(EV_ABS, ABS_MT_SLOT, casts::to<i32>(index));
			this->lift_multitouch(index);
		}

		for (const usize &index : m_last) {
			m_uinput->emit(EV_ABS, ABS_MT_SLOT, casts::to<i32>(index));
			this->lift_multitouch(index);
		}

		this->lift_singletouch();
	}

	/*!
	 * Commits the emitted events to the linux kernel.
	 */
	void sync() const
	{
		m_uinput->emit(EV_SYN, SYN_REPORT, 0);
	}
};

} // namespace iptsd::apps::daemon

#endif // IPTSD_APPS_DAEMON_TOUCH_HPP
