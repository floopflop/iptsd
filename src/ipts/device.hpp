// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_IPTS_DEVICE_HPP
#define IPTSD_IPTS_DEVICE_HPP

#include "descriptor.hpp"
#include "metadata.hpp"
#include "parser.hpp"

#include <common/error.hpp>
#include <common/types.hpp>
#include <hid/device.hpp>
#include <hid/report.hpp>

#include <gsl/gsl>

#include <algorithm>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>
#include <vector>

namespace iptsd::ipts {
namespace impl {

enum class DeviceError : u8 {
	InvalidDevice,
	InvalidSetModeReport,
};

inline std::string_view format_as(DeviceError err)
{
	switch (err) {
	case DeviceError::InvalidDevice:
		return "ipts: {} is not an IPTS device!";
	case DeviceError::InvalidSetModeReport:
		return "ipts: The report for switching modes on {} is invalid!";
	default:
		return "ipts: Invalid error code!";
	}
}

} // namespace impl

class Device {
public:
	using Error = impl::DeviceError;

public:
	enum class Mode : u8 {
		Singletouch = 0,
		Multitouch = 1,
	};

	enum class Type : u8 {
		Touchscreen,
		Touchpad,
	};

private:
	// The (platform specific) HID device interface
	std::shared_ptr<hid::Device> m_hid;

	// Support code for interfacing with the device through the HID descriptor
	Descriptor m_descriptor;

	// All reports of the HID descriptor that contain touch data
	std::vector<hid::Report> m_touch_data_reports;

public:
	explicit Device(std::shared_ptr<hid::Device> hid)
		: m_hid {std::move(hid)},
		  m_descriptor {m_hid->descriptor()},
		  m_touch_data_reports {m_descriptor.find_touch_data_reports()}
	{
		// Check if the device can switch modes
		if (!m_descriptor.find_modesetting_report().has_value())
			throw common::Error<Error::InvalidDevice> {m_hid->name()};

		// Check if the device can send touch data.
		if (m_descriptor.find_touch_data_reports().empty())
			throw common::Error<Error::InvalidDevice> {m_hid->name()};
	};

	/*!
	 * The HID descriptor of the IPTS device.
	 */
	[[nodiscard]] const Descriptor &descriptor() const
	{
		return m_descriptor;
	}

	/*!
	 * What kind of device this is.
	 *
	 * IPTS supports touchscreens as well as touchpads. Touchpads need to be handled a bit
	 * differently, since there is no stylus, and instead two buttons for left and right click.
	 *
	 * The devices contain fallback reports in their HID descriptor that get used if no
	 * userspace processing is running. By searching for them we can determine the device type.
	 *
	 * @return The type of the IPTS device we are connected to.
	 */
	[[nodiscard]] Type type() const
	{
		const bool is_touchscreen = m_descriptor.is_touchscreen();
		const bool is_touchpad = m_descriptor.is_touchpad();

		// If both are true, or both are false, something is wrong.
		if (is_touchpad == is_touchscreen)
			throw common::Error<Error::InvalidDevice> {m_hid->name()};

		if (is_touchpad)
			return Type::Touchpad;

		return Type::Touchscreen;
	}

	/*!
	 * Determines the required size for a buffer holding IPTS touch data.
	 *
	 * @return The size of the largest touch data report that IPTS can send.
	 */
	[[nodiscard]] usize buffer_size() const
	{
		usize size = 0;

		for (const hid::Report &report : m_touch_data_reports)
			size = std::max(size, report.bytes());

		return size;
	}

	/*!
	 * Reads the IPTS device metadata from the metadata feature report.
	 *
	 * @return The metadata of the device, or null if the report is not supported.
	 */
	[[nodiscard]] std::optional<const Metadata> metadata() const
	{
		std::optional<Metadata> metadata = std::nullopt;

		const std::optional<hid::Report> report = m_descriptor.find_metadata_report();
		if (!report.has_value())
			return std::nullopt;

		const std::optional<u8> id = report->report_id;
		if (!id.has_value())
			return std::nullopt;

		std::vector<u8> buffer(report->bytes() + 1);
		buffer.at(0) = id.value();

		m_hid->get_feature(buffer);

		Parser parser {};
		parser.on_metadata = [&](const Metadata &m) { metadata = m; };
		parser.parse<u8>(buffer);

		return metadata;
	}

	/*!
	 * Changes the mode of the IPTS device.
	 *
	 * If the device is already in the requested mode, nothing will happen.
	 *
	 * @param[in] mode The new mode of operation.
	 */
	void set_mode(const Mode mode) const
	{
		const std::optional<hid::Report> report = m_descriptor.find_modesetting_report();
		if (!report.has_value())
			throw common::Error<Error::InvalidDevice> {m_hid->name()};

		const std::optional<u8> id = report->report_id;
		if (!id.has_value())
			throw common::Error<Error::InvalidSetModeReport> {m_hid->name()};

		std::array<u8, 2> buffer {id.value(), gsl::narrow<u8>(mode)};
		m_hid->set_feature(buffer);
	}

	/*!
	 * Tells the firmware of a haptic touchpad how hard a press must be to count as a click.
	 *
	 * The firmware compares the force on the pad with two thresholds: the button goes down
	 * above the press threshold and up again below the release threshold. It takes them
	 * from the host through the feedback report, as the message
	 *
	 *   8E A8  press (u16, grams)  release (u16, grams)  gesture flag  palm state
	 *
	 * which is what the touch processor on Windows sends whenever its thresholds change
	 * (one finger: 110/55, 150/95 or 190/135 g for the three levels of the Windows setting).
	 *
	 * @param[in] press The force in grams above which the button is pressed.
	 * @param[in] release The force in grams below which the button is released.
	 * @param[in] gesture Whether a two finger scroll is in progress.
	 * @param[in] palm What the host knows about palms (0: none).
	 * @return Whether the message was sent (false: the device has no feedback report).
	 */
	bool set_click_thresholds(const u16 press,
				  const u16 release,
				  const u8 gesture = 0,
				  const u8 palm = 0) const
	{
		const std::optional<hid::Report> report = m_descriptor.find_feedback_report();
		if (!report.has_value() || !report->report_id.has_value() || report->bytes() < 8)
			return false;

		std::vector<u8> buffer(report->bytes() + 1);
		buffer[0] = report->report_id.value();
		buffer[1] = 0x8E;
		buffer[2] = 0xA8;
		buffer[3] = gsl::narrow_cast<u8>(press & 0xFF);
		buffer[4] = gsl::narrow_cast<u8>(press >> 8);
		buffer[5] = gsl::narrow_cast<u8>(release & 0xFF);
		buffer[6] = gsl::narrow_cast<u8>(release >> 8);
		buffer[7] = gesture;
		buffer[8] = palm;

		m_hid->set_feature(buffer);

		return true;
	}

	/*!
	 * Sets the strength of the feedback that a haptic touchpad plays for a click.
	 *
	 * The firmware plays the feedback by itself. The value is limited to the range of the
	 * report (zero turns the feedback off). There is no getter: the Surface Laptop 7 pad
	 * answers a read of this report with its default, whatever was set.
	 *
	 * @param[in] intensity The new strength.
	 * @return The value that was sent, or null if the device has no such setting.
	 */
	std::optional<u32> set_haptic_intensity(const u32 intensity) const
	{
		namespace desc = protocol::descriptor;

		const std::optional<hid::Report> report = m_descriptor.find_haptic_intensity_report();
		if (!report.has_value() || !report->report_id.has_value() || report->fields.empty())
			return std::nullopt;

		// The value must be the first thing in the report and fit into one byte.
		const hid::Field &field = report->fields.front();
		if (!field.has_usage(desc::USAGE_PAGE_HAPTICS, desc::USAGE_HAPTIC_INTENSITY) ||
		    field.count != 1 || field.size == 0 || field.size > 8 ||
		    field.logical_max < field.logical_min)
			return std::nullopt;

		const u32 value = std::clamp(intensity, field.logical_min, field.logical_max);

		std::vector<u8> buffer(report->bytes() + 1);
		buffer[0] = report->report_id.value();
		buffer[1] = gsl::narrow<u8>(value);

		m_hid->set_feature(buffer);

		return value;
	}

	/*!
	 * Checks whether a buffer contains IPTS touch data.
	 *
	 * @param[in] buffer The buffer that was read from the device.
	 * @return Whether the buffer contains touchscreen data.
	 */
	[[nodiscard]] bool is_touch_data(const gsl::span<u8> buffer) const
	{
		if (buffer.empty())
			return false;

		return std::any_of(
			m_touch_data_reports.cbegin(),
			m_touch_data_reports.cend(),
			[&](const hid::Report &report) { return report.report_id == buffer[0]; });
	}
};

} // namespace iptsd::ipts

#endif // IPTSD_IPTS_DEVICE_HPP
