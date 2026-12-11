// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_IPTS_SAMPLES_CLICK_HPP
#define IPTSD_IPTS_SAMPLES_CLICK_HPP

#include <common/types.hpp>

namespace iptsd::ipts::samples {

/*!
 * What the firmware of a haptic touchpad says about its button in every frame.
 */
struct Click {
	//! The force on the pad in grams.
	i16 force = 0;

	//! Whether the firmware has the button down.
	bool pressed = false;

	//! The force in grams above which the firmware presses the button.
	u16 press_threshold = 0;

	//! The force in grams below which the firmware releases the button.
	u16 release_threshold = 0;
};

} // namespace iptsd::ipts::samples

#endif // IPTSD_IPTS_SAMPLES_CLICK_HPP
