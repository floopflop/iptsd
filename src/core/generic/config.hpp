// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_CORE_GENERIC_CONFIG_HPP
#define IPTSD_CORE_GENERIC_CONFIG_HPP

#include "contact-filter.hpp"
#include "errors.hpp"

#include <common/error.hpp>
#include <common/types.hpp>
#include <contacts/config.hpp>
#include <ipts/parser.hpp>

#include <limits>
#include <optional>
#include <string>

namespace iptsd::core {

class Config {
public:
	// [Config]
	bool invert_x = false;
	bool invert_y = false;

	f64 width = 0;
	f64 height = 0;

	// [Touchscreen]
	bool touchscreen_disable = false;
	bool touchscreen_disable_on_palm = false;
	bool touchscreen_disable_on_stylus = false;
	f64 touchscreen_overshoot = 0.5;

	// [Touchpad]
	bool touchpad_disable = false;
	bool touchpad_disable_on_palm = false;
	f64 touchpad_overshoot = 0.5;
	f64 touchpad_lift_grace_ms = 0;
	f64 touchpad_position_smoothing = 0;
	f64 touchpad_multi_finger_motion_scale = 1.0;
	f64 touchpad_two_finger_motion_scale = -1.0;	/* < 0: same as MultiFingerMotionScale */
	f64 touchpad_motion_scale_max_size = 0;	/* cm: a longer touch is no finger of a gesture; 0: off */
	/* The start of a gesture, before the motion scales above apply: how far (mm, as reported) and at what scale. */
	f64 touchpad_two_finger_start_travel = 2.0;
	f64 touchpad_two_finger_start_scale = 1.0;
	f64 touchpad_multi_finger_start_travel = 2.5;
	f64 touchpad_multi_finger_start_scale = 1.0;
	f64 touchpad_hysteresis_mm = 0.25;
	f64 touchpad_filter_min_cutoff = 0;	/* Hz; <= 0: no adaptive low-pass */
	f64 touchpad_filter_beta = 0;		/* Hz per mm/s */
	f64 touchpad_filter_derivative_cutoff = 5;	/* Hz */
	f64 touchpad_settle_ms = 0;
	f64 touchpad_settle_speed = 0;		/* mm/s */
	f64 touchpad_break_drop = 0;		/* fraction of the signal */
	f64 touchpad_break_speed = 0;		/* mm/s */
	f64 touchpad_coast_min_speed = 0;	/* mm/s */
	f64 touchpad_haptic_intensity = -1;	/* < 0: the firmware's own */
	f64 touchpad_click_force = 0;		/* grams for one finger; <= 0: the firmware's own */
	bool touchpad_click_adaptive = true;	/* follow the situation on the pad, as Windows does */
	f64 touchpad_click_palm_size = 2.5;	/* cm: a longer contact is a palm for the click */
	f64 touchpad_click_palm_edge = 1.0;	/* cm from the left or right edge: there, a contact ... */
	f64 touchpad_click_palm_edge_size = 1.7; /* ... longer than this (cm) is a palm for the click */

	// [Contacts]
	std::string contacts_neutral = "mode";
	f64 contacts_neutral_value = 0;
	f64 contacts_activation_threshold = 40;
	f64 contacts_deactivation_threshold = 36;
	f64 contacts_size_thresh_min = 0.1;
	f64 contacts_size_thresh_max = 0.5;
	f64 contacts_position_thresh_min = 0.04;
	f64 contacts_position_thresh_max = 2;
	f64 contacts_reposition_ceiling = 0.15;	/* in widths / heights of the surface; <= 0: none */
	f64 contacts_orientation_thresh_min = 1;
	f64 contacts_orientation_thresh_max = 15;
	f64 contacts_size_min = 0.2;
	f64 contacts_size_max = 2;
	f64 contacts_aspect_min = 1;
	f64 contacts_aspect_max = 2.5;
	usize contacts_peak_suppression_radius = 0;
	f64 contacts_peak_suppression_factor = 0;

	// [Stylus]
	bool stylus_disable = false;
	f64 stylus_tip_distance = 0;

	// [DFT]
	usize dft_position_min_amp = 50;
	usize dft_position_min_mag = 2000;
	f64 dft_position_exp = -0.7;
	usize dft_button_min_mag = 1000;
	usize dft_freq_min_mag = 10000;
	usize dft_tilt_min_mag = 10000;
	usize dft_mpp2_button_min_mag = 50000;
	usize dft_mpp2_contact_min_mag = 50000;
	f64 dft_tilt_distance = 0.6;
	bool dft_allow_split_events = false;

public:
	/*!
	 * Generates a configuration object for the contact detection library.
	 *
	 * @return A config object for contact detection using doubles.
	 */
	[[nodiscard]] contacts::Config<f64> contacts() const
	{
		contacts::Config<f64> config {};

		const f64 athresh = this->contacts_activation_threshold;
		const f64 dthresh = this->contacts_deactivation_threshold;

		config.detection.normalize = true;
		config.detection.activation_threshold = athresh / 255.0;
		config.detection.deactivation_threshold = dthresh / 255.0;

		using contacts::detection::neutral::Algorithm;

		if (this->contacts_neutral == "mode")
			config.detection.neutral_value_algorithm = Algorithm::MODE;
		else if (this->contacts_neutral == "average")
			config.detection.neutral_value_algorithm = Algorithm::AVERAGE;
		else if (this->contacts_neutral == "constant")
			config.detection.neutral_value_algorithm = Algorithm::CONSTANT;
		else
			throw common::Error<Error::InvalidNeutralValueAlgorithm> {};

		const f64 nval_offset = this->contacts_neutral_value;

		config.detection.neutral_value_offset = nval_offset / 255.0;
		config.detection.neutral_value_backoff = 16; // TODO: config option

		config.detection.peak_suppression_factor = this->contacts_peak_suppression_factor;
		config.detection.peak_suppression_radius = this->contacts_peak_suppression_radius;

		const f64 diagonal = std::hypot(this->width, this->height);

		config.validation.track_validity = true;
		config.validation.size_limits = Vector2<f64> {
			this->contacts_size_min / diagonal,
			this->contacts_size_max / diagonal,
		};
		config.validation.aspect_limits = Vector2<f64> {
			this->contacts_aspect_min,
			this->contacts_aspect_max,
		};

		config.stability.size_threshold = Vector2<f64> {
			this->contacts_size_thresh_min / diagonal,
			this->contacts_size_thresh_max / diagonal,
		};
		config.stability.position_threshold = Vector2<f64> {
			this->contacts_position_thresh_min / diagonal,
			this->contacts_position_thresh_max / diagonal,
		};
		// Remember lost contacts as long as the daemon holds their slots.
		config.tracking.grace_ms = this->touchpad_lift_grace_ms;

		// Without a ceiling every distance has to pass, but not the infinity that marks
		// the pairs which are taken or out of reach.
		config.tracking.reposition_ceiling = this->contacts_reposition_ceiling > 0
			? this->contacts_reposition_ceiling
			: std::numeric_limits<f64>::max();

		config.stability.orientation_threshold = Vector2<f64> {
			this->contacts_orientation_thresh_min / 180,
			this->contacts_orientation_thresh_max / 180,
		};

		return config;
	}

	/*!
	 * Generates the configuration of the motion conditioning of touchpad contacts.
	 *
	 * @return A config object for @ref ContactFilter.
	 */
	[[nodiscard]] ContactFilterConfig contact_filter() const
	{
		ContactFilterConfig config {};

		config.min_cutoff = this->touchpad_filter_min_cutoff;
		config.beta = this->touchpad_filter_beta;
		config.d_cutoff = this->touchpad_filter_derivative_cutoff;
		config.settle_ms = this->touchpad_settle_ms;
		config.settle_speed = this->touchpad_settle_speed;
		config.break_drop = this->touchpad_break_drop;
		config.break_speed = this->touchpad_break_speed;
		config.coast_min_speed = this->touchpad_coast_min_speed;

		return config;
	}

	/*!
	 * Whether another configuration makes the same contact finder as this one (see @ref contacts).
	 */
	[[nodiscard]] bool same_contacts(const Config &other) const
	{
		return this->width == other.width && this->height == other.height &&
		       this->touchpad_lift_grace_ms == other.touchpad_lift_grace_ms &&
		       this->contacts_neutral == other.contacts_neutral &&
		       this->contacts_neutral_value == other.contacts_neutral_value &&
		       this->contacts_activation_threshold == other.contacts_activation_threshold &&
		       this->contacts_deactivation_threshold == other.contacts_deactivation_threshold &&
		       this->contacts_size_thresh_min == other.contacts_size_thresh_min &&
		       this->contacts_size_thresh_max == other.contacts_size_thresh_max &&
		       this->contacts_position_thresh_min == other.contacts_position_thresh_min &&
		       this->contacts_position_thresh_max == other.contacts_position_thresh_max &&
		       this->contacts_reposition_ceiling == other.contacts_reposition_ceiling &&
		       this->contacts_orientation_thresh_min == other.contacts_orientation_thresh_min &&
		       this->contacts_orientation_thresh_max == other.contacts_orientation_thresh_max &&
		       this->contacts_size_min == other.contacts_size_min &&
		       this->contacts_size_max == other.contacts_size_max &&
		       this->contacts_aspect_min == other.contacts_aspect_min &&
		       this->contacts_aspect_max == other.contacts_aspect_max &&
		       this->contacts_peak_suppression_radius == other.contacts_peak_suppression_radius &&
		       this->contacts_peak_suppression_factor == other.contacts_peak_suppression_factor;
	}
};

} // namespace iptsd::core

#endif // IPTSD_CORE_GENERIC_CONFIG_HPP
