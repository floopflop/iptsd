// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_CORE_GENERIC_APPLICATION_HPP
#define IPTSD_CORE_GENERIC_APPLICATION_HPP

#include "click-logic.hpp"
#include "config.hpp"
#include "frame-clock.hpp"
#include "device.hpp"
#include "dft.hpp"
#include "errors.hpp"

#include <common/casts.hpp>
#include <common/error.hpp>
#include <common/types.hpp>
#include <contacts/finder.hpp>
#include <ipts/parser.hpp>
#include <ipts/samples/button.hpp>
#include <ipts/samples/click.hpp>
#include <ipts/samples/dft.hpp>
#include <ipts/samples/stylus.hpp>
#include <ipts/samples/touch.hpp>

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <chrono>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace iptsd::core {

/*
 * The application class is the heart of iptsd.
 *
 * It handles all of the "common" tasks, like DFT stylus processing
 * and contact detection from capacitive heatmaps.
 *
 * The final data can then be processed further by extending this
 * class and overriding the appropriate methods.
 *
 * An application does not make any assumptions about the source
 * of the data it is receiving. For that reason, applications
 * need to be run by an application runner.
 */
class Application {
protected:
	/*
	 * The configuration for this application.
	 * This needs to be loaded by a platform specific loader
	 * and passed to the application during construction.
	 */
	Config m_config;

	/*
	 * Information about the device that produced the incoming data.
	 * This needs to be queried by the application runner
	 * and passed to the application during construction.
	 */
	DeviceInfo m_info;

	/*
	 * Parses incoming data and returns heatmap, stylus and DFT data.
	 */
	ipts::Parser m_parser {};

	/*
	 * Temporary storage for normalized heatmap data.
	 */
	Image<f64> m_heatmap {};

	/*
	 * The contact finder. This is where the magic happens.
	 *
	 * It accepts a normalized heatmap as the input, runs a gaussian-fitting based
	 * blob detection, contact tracking, and decides whether a contact is stable and valid.
	 */
	contacts::Finder<f64> m_finder;

	/*
	 * The list of contacts that the contact finder has found in the current frame.
	 */
	std::vector<contacts::Contact<f64>> m_contacts {};

	/*
	 * Newer devices use a DFT based stylus interface. Instead of sending already processed
	 * coordinates, these devices send antenna measurements that requires interpolating
	 * the position of the stylus manually.
	 */
	DftStylus m_dft;

	/*
	 * When the frame that is being processed was measured.
	 */
	FrameClock m_frame_clock {};

	/*
	 * Haptic touchpads: the click thresholds for the situation on the pad, and what the
	 * device last said about its button.
	 */
	ClickLogic m_click {};

	struct ClickContact {
		ClickFinger finger {};
		bool palm = false;
		f64 seen = 0;
	};

	// What the click logic is given: every contact on the pad, sorted into fingers and palms.
	std::map<usize, ClickContact> m_click_contacts {};
	std::vector<ClickFinger> m_click_fingers {};
	usize m_click_palms = 0;
	std::optional<ClickThresholds> m_click_pending = std::nullopt;
	std::optional<ipts::samples::Click> m_click_state = std::nullopt;
	f64 m_click_last_ms = 0;

	/*
	 * Set when the configuration changed in a way that needs another contact finder. A new
	 * finder does not know the contacts of the old one, so it only takes over once nothing
	 * touches the pad.
	 */
	bool m_finder_stale = false;

public:
	Application(const Config &config, const DeviceInfo &info)
		: m_config {config},
		  m_info {info},
		  m_finder {config.contacts()},
		  m_dft {config, info}
	{
		if (m_config.width == 0 || m_config.height == 0)
			throw common::Error<Error::InvalidScreenSize> {};

		m_parser.on_touch = [&](const auto &data) { this->process_touch(data); };
		m_parser.on_stylus = [&](const auto &data) { this->process_stylus(data); };
		m_parser.on_dft = [&](const auto &data) { this->process_dft(data); };
		m_parser.on_button = [&](const auto &data) { this->process_button(data); };
		m_parser.on_click = [&](const auto &data) { this->process_click(data); };

		this->configure_click(config);
	}

	virtual ~Application() = default;

	/*!
	 * Parse and process an IPTS data buffer.
	 *
	 * @param[in] data The buffer to process.
	 */
	void process(const gsl::span<u8> data)
	{
		using clock = std::chrono::steady_clock;

		// The header of a report: its ID and the time on the device's own clock.
		std::optional<u16> stamp = std::nullopt;
		if (data.size() >= 3)
			stamp = gsl::narrow_cast<u16>(data[1] | (data[2] << 8));

		m_frame_clock.advance(
			std::chrono::duration<f64, std::milli>(clock::now().time_since_epoch()).count(),
			stamp);

		this->on_data(data);
	}

	/*!
	 * Applies the click settings of a configuration. They can change while the application runs.
	 *
	 * @param[in] config The configuration to take ClickForce and ClickAdaptive from.
	 */
	void configure_click(const Config &config)
	{
		m_config.touchpad_click_force = config.touchpad_click_force;
		m_config.touchpad_click_adaptive = config.touchpad_click_adaptive;

		// 110, 150 and 190 g for one finger are the three levels of the click logic.
		m_click.configure((config.touchpad_click_force - 110.0) / 40.0,
				  config.touchpad_click_adaptive);
	}

	/*!
	 * Applies a configuration that was loaded again while the application runs.
	 *
	 * Most of it holds from the next frame on, for the contacts that are on the pad as well.
	 * What cannot change under a contact waits until nothing touches the pad, which is at
	 * once if nothing does now: how contacts are found, and whatever the application that
	 * extends this class holds back in @ref on_reconfigure until @ref on_pad_empty.
	 * The stylus and the DFT settings are only read at the start.
	 *
	 * @param[in] config The new configuration.
	 */
	void reconfigure(const Config &config)
	{
		const bool click = config.touchpad_click_force != m_config.touchpad_click_force ||
				   config.touchpad_click_adaptive != m_config.touchpad_click_adaptive;

		if (!m_config.same_contacts(config))
			m_finder_stale = true;

		m_config = config;

		// Only when it changed: this sends the thresholds again.
		if (click)
			this->configure_click(config);

		this->on_reconfigure(config);

		if (m_contacts.empty())
			this->pad_empty();
	}

	/*!
	 * The click thresholds that have to be sent to the device, if there are any.
	 * They are handed out once.
	 */
	[[nodiscard]] std::optional<ClickThresholds> take_click_thresholds()
	{
		return std::exchange(m_click_pending, std::nullopt);
	}

	/*!
	 * What the device last said about its button, if it says anything.
	 */
	[[nodiscard]] const std::optional<ipts::samples::Click> &click_state() const
	{
		return m_click_state;
	}

	/*!
	 * For running application specific code after the runner has started.
	 */
	virtual void on_start() {};

	/*!
	 * For running application specific code after the runner has stopped.
	 */
	virtual void on_stop() {};

	/*!
	 * For applying a configuration that has changed while the application runs. m_config
	 * already is the new one.
	 */
	virtual void on_reconfigure(const Config & /* config */) {};

	/*!
	 * Called after every frame without a contact, and when the configuration changes while
	 * the last frame had none: the moment for the parts of a new configuration that cannot
	 * change under a contact.
	 */
	virtual void on_pad_empty() {};

protected:
	/*!
	 * For replacing the parsing step of the data with application
	 * specific code that operates on the entire incoming data.
	 */
	virtual void on_data(const gsl::span<u8> data)
	{
		m_parser.parse(data);
	}

	/*!
	 * For running application specific code that further processes touch inputs.
	 */
	virtual void on_touch(const std::vector<contacts::Contact<f64>> & /* unused */) {};

	/*!
	 * Monotonic timestamp of the frame being processed, in milliseconds.
	 * Overridable so that offline replays can supply frame-based time.
	 */
	virtual f64 frame_time_ms()
	{
		return m_frame_clock.now();
	}

	/*!
	 * For running application specific code that futher processes stylus inputs.
	 */
	virtual void on_stylus(const ipts::samples::Stylus & /* unused */) {};

	/*!
	 * For running application specific code that further processes button clicks.
	 */
	virtual void on_button(const ipts::samples::Button & /* unused */) {};

	/*!
	 * For running application specific code after the click state of a frame was looked at.
	 *
	 * @param[in] click What the device said about its button.
	 * @param[in] thresholds The thresholds that this frame makes necessary to send, if any.
	 */
	virtual void on_click(const ipts::samples::Click & /* unused */,
			      const std::optional<ClickThresholds> & /* unused */) {};

private:
	/*!
	 * Runs contact detection on an IPTS heatmap.
	 *
	 * IPTS usually sends data that goes from 255 (no contact) to 0 (contact).
	 * For contact detection we need data that goes from 0 (no contact) to 1 (contact).
	 *
	 * @param[in] data The data to process.
	 */
	void process_touch(const ipts::samples::Touch &data)
	{
		const Eigen::Index rows = casts::to_eigen(data.rows);
		const Eigen::Index cols = casts::to_eigen(data.columns);

		if (rows == 0 || cols == 0)
			return;

		// Make sure the heatmap buffer has the right size
		if (m_heatmap.rows() != rows || m_heatmap.cols() != cols)
			m_heatmap.conservativeResize(rows, cols);

		// Map the buffer to an Eigen container
		const Eigen::Map<const Image<u8>> mapped {data.heatmap.data(), rows, cols};

		const auto min = casts::to<f64>(data.min);
		const auto max = casts::to<f64>(data.max);

		// Normalize the heatmap to range [0, 1]
		const auto norm = (mapped.cast<f64>() - min) / (max - min);

		// IPTS sends inverted heatmaps
		m_heatmap = 1.0 - norm;

		// Search for contacts
		m_finder.find(m_heatmap, m_contacts, this->frame_time_ms());

		// Invert contact coordinates if neccessary
		for (contacts::Contact<f64> &contact : m_contacts) {
			if (m_config.invert_x)
				contact.mean.x() = 1.0 - contact.mean.x();

			if (m_config.invert_y)
				contact.mean.y() = 1.0 - contact.mean.y();

			if (m_config.invert_x != m_config.invert_y)
				contact.orientation = 1.0 - contact.orientation;
		}

		// Hand off the found contacts to the handler code.
		this->on_touch(m_contacts);

		if (m_contacts.empty())
			this->pad_empty();
	}

	/*!
	 * Nothing touches the pad: what a changed configuration left waiting is done now.
	 */
	void pad_empty()
	{
		if (std::exchange(m_finder_stale, false))
			m_finder = contacts::Finder<f64> {m_config.contacts()};

		this->on_pad_empty();
	}

	/*!
	 * Handles incoming IPTS stylus data.
	 *
	 * @param[in] data The data to process.
	 */
	void process_stylus(const ipts::samples::Stylus &data)
	{
		if (!m_info.is_touchscreen())
			return;

		ipts::samples::Stylus corrected = data;

		// Correct position based on tip-transmitter distance
		const Vector2<f64> off = this->calculate_offset(data.altitude, data.azimuth);
		corrected.x += off.x();
		corrected.y += off.y();

		// Hand off the stylus data to the handler code.
		this->on_stylus(corrected);
	}

	/*!
	 * Handles incoming DFT windows.
	 *
	 * DFT windows update the state of the DFT based stylus. The updated data is then
	 * processed exactly like older data, through @ref process_stylus.
	 *
	 * @param[in] data The DFT window to process.
	 */
	void process_dft(const ipts::samples::DftWindow &data)
	{
		if (!m_info.is_touchscreen())
			return;

		/* Since all DFT packets update only some of the stylus data, sending an
		 * event each time a DFT packet arrives causes resending of some stale
		 * info as though it is current. As a result, the same coordinates,
		 * pressure, etc. are reported to the system several times. This confuses
		 * the smoothing algorithms in some software (e.g. Krita), which is why
		 * we hold off reporting new data to the system until ALL of it is updated.
		 */
		if (m_dft.input(data) || m_config.dft_allow_split_events)
			this->process_stylus(m_dft.get_stylus());
	}

	/*!
	 * Handles incoming button clicks.
	 *
	 * A button sample describes the state of the left / right click button on
	 * IPTS touchpads.
	 *
	 * @param[in] data The data to process.
	 */
	void process_button(const ipts::samples::Button &data)
	{
		if (!m_info.is_touchpad())
			return;

		this->on_button(data);
	}

	/*!
	 * Sorts the contacts of the frame into fingers and palms for the click logic.
	 *
	 * This is not the verdict of the contact validator. That one rejects everything longer than
	 * a fingertip, which is right for the pointer and wrong for the click: a thumb laid flat is
	 * 1.8 to 2.3 cm long on the Surface Laptop 7 and has to click, and to hold a click while
	 * another finger drags. Here a contact is a palm when it is longer than ClickPalmSize, or
	 * longer than ClickPalmEdgeSize with its centre within ClickPalmEdge of the left or right
	 * edge, where the heel of a typing hand comes in. Once a palm, it stays one until it
	 * leaves. Everything else is a finger.
	 *
	 * A contact that the detection loses for a few frames is kept for LiftGraceMs with its
	 * last position, as the daemon does for the touches it reports: a held click must not be
	 * let go because a contact blinked.
	 *
	 * @param[in] now The time of the frame in milliseconds.
	 */
	void classify_click_contacts(const f64 now)
	{
		const f64 diagonal = std::hypot(m_config.width, m_config.height);

		for (const contacts::Contact<f64> &contact : m_contacts) {
			if (!contact.index.has_value())
				continue;

			const usize index = contact.index.value();

			const f64 length = contact.size.maxCoeff() * diagonal;
			const f64 x = contact.mean.x() * m_config.width;
			const f64 side = std::min(x, m_config.width - x);

			ClickContact &known = m_click_contacts[index];

			if (length > m_config.touchpad_click_palm_size)
				known.palm = true;

			if (length > m_config.touchpad_click_palm_edge_size &&
			    side < m_config.touchpad_click_palm_edge)
				known.palm = true;

			// centimeters to millimeters
			known.finger = ClickFinger {index, x * 10, contact.mean.y() * m_config.height * 10};
			known.seen = now;
		}

		m_click_fingers.clear();
		m_click_palms = 0;

		for (auto it = m_click_contacts.begin(); it != m_click_contacts.end();) {
			if (it->second.seen != now && now - it->second.seen >= m_config.touchpad_lift_grace_ms) {
				it = m_click_contacts.erase(it);
				continue;
			}

			if (it->second.palm)
				m_click_palms++;
			else
				m_click_fingers.push_back(it->second.finger);

			++it;
		}
	}

	/*!
	 * The click state of a haptic touchpad: the force on the pad and whether the firmware
	 * holds the button down. With ClickForce set, the thresholds for the firmware follow from
	 * it and from the contacts.
	 *
	 * @param[in] data The data to process.
	 */
	void process_click(const ipts::samples::Click &data)
	{
		if (!m_info.is_touchpad())
			return;

		m_click_state = data;

		std::optional<ClickThresholds> thresholds = std::nullopt;

		if (m_config.touchpad_click_force > 0) {
			const f64 now = this->frame_time_ms();

			// The contacts are those of this frame: its heatmap comes before the click state.
			this->classify_click_contacts(now);

			f64 dt = 0.008;

			if (m_click_last_ms > 0)
				dt = std::clamp((now - m_click_last_ms) / 1000.0, 0.004, 0.05);

			m_click_last_ms = now;

			thresholds =
				m_click.update(m_click_fingers, m_click_palms, data.force, data.pressed, dt);
			if (thresholds.has_value())
				m_click_pending = thresholds;
		}

		this->on_click(data, thresholds);
	}

	/*!
	 * Calculates the tilt-based offset of the stylus position.
	 *
	 * Some styli have the transmitter a few millimeters above the tip of the pen.
	 * This means that the more you tilt the pen, the more the reported position will
	 * diverge from the position of the pen tip.
	 *
	 * If the distance between transmitter and pen tip is known, this offset can be
	 * calculated and added to the reported position.
	 *
	 * @param[in] altitude The altitude of the stylus.
	 * @param[in] azimuth The azimuth of the stylus.
	 * @return A Vector containing the offset on the X and Y axis.
	 */
	[[nodiscard]] Vector2<f64> calculate_offset(const f64 altitude, const f64 azimuth) const
	{
		if (altitude <= 0)
			return Vector2<f64>::Zero();

		if (m_config.stylus_tip_distance == 0)
			return Vector2<f64>::Zero();

		const f64 offset = std::sin(altitude) * m_config.stylus_tip_distance;

		const f64 ox = offset * -std::cos(azimuth);
		const f64 oy = offset * std::sin(azimuth);

		return Vector2<f64> {ox / m_config.width, oy / m_config.height};
	}
};

} // namespace iptsd::core

#endif // IPTSD_CORE_GENERIC_APPLICATION_HPP
