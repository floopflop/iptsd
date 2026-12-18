// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_CORE_LINUX_CONFIG_LOADER_HPP
#define IPTSD_CORE_LINUX_CONFIG_LOADER_HPP

#include "errors.hpp"

#include <common/buildopts.hpp>
#include <common/casts.hpp>
#include <common/error.hpp>
#include <common/types.hpp>
#include <core/generic/config.hpp>
#include <core/generic/device.hpp>

#include <INIReader.h>
#include <fmt/format.h>
#include <spdlog/spdlog.h>

#include <filesystem>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <type_traits>

namespace iptsd::core::linux {

class ConfigLoader {
private:
	Config m_config {};
	DeviceInfo m_info;

	bool m_loaded_config = false;

public:
	explicit ConfigLoader(const DeviceInfo &info) : m_info {info}
	{
		if (m_info.meta.has_value()) {
			m_config.width = m_info.meta->width;
			m_config.height = m_info.meta->height;
			m_config.invert_x = m_info.meta->invert_x;
			m_config.invert_y = m_info.meta->invert_y;
		}

		this->load_dir(common::buildopts::PresetDir);
		this->load_dir("./etc/presets");

		/*
		 * Load configuration file from custom location.
		 *
		 * Mainly for developers to debug their work without touching their
		 * known working main system configuration.
		 */
		if (const char *config_file_path = std::getenv("IPTSD_CONFIG_FILE")) {
			this->load_file(config_file_path);
			return;
		}

		this->load_file(common::buildopts::ConfigFile);
		this->load_dir(common::buildopts::ConfigDir);

		if (!m_loaded_config)
			spdlog::info("No config file loaded, using default values.");
	}

	/*!
	 * The loaded config object.
	 *
	 * @return The configuration data that was loaded for the given device.
	 */
	[[nodiscard]] Config config() const
	{
		return m_config;
	}

	/*!
	 * A number that changes when one of the configuration files changes.
	 * Used to pick up settings that can be changed while the daemon runs.
	 */
	[[nodiscard]] static i64 last_change()
	{
		namespace fs = std::filesystem;

		/*
		 * Name, time and size of every file go into one number (FNV-1a). The newest time
		 * alone would not do: a file that is written while another one carries a later time,
		 * for example one that was installed before the clock was set, would change nothing.
		 */
		u64 signature = 14695981039346656037ULL;

		const auto mix = [&](u64 value) {
			for (int i = 0; i < 8; i++) {
				signature ^= value & 0xFF;
				signature *= 1099511628211ULL;
				value >>= 8;
			}
		};

		const auto look = [&](const fs::path &path) {
			std::error_code ec;

			const fs::file_time_type time = fs::last_write_time(path, ec);
			if (ec)
				return;

			mix(std::hash<std::string> {}(path.string()));
			mix(static_cast<u64>(time.time_since_epoch().count()));

			const std::uintmax_t size = fs::file_size(path, ec);
			if (!ec)
				mix(static_cast<u64>(size));
		};

		if (const char *config_file_path = std::getenv("IPTSD_CONFIG_FILE")) {
			look(config_file_path);
			return static_cast<i64>(signature);
		}

		look(common::buildopts::ConfigFile);
		look(common::buildopts::ConfigDir);

		// In the order of the names, as they are loaded.
		std::set<fs::path> files {};
		std::error_code ec;

		for (fs::directory_iterator it {common::buildopts::ConfigDir, ec}, end; !ec && it != end;
		     it.increment(ec))
			files.insert(it->path());

		for (const fs::path &path : files)
			look(path);

		return static_cast<i64>(signature);
	}

private:
	/*!
	 * Load all configuration files from a directory.
	 *
	 * @param[in] path The path to the directory.
	 * @param[in] check_device If true, check if the config is meant for the current device.
	 */
	void load_dir(const std::filesystem::path &path)
	{
		if (!std::filesystem::exists(path))
			return;

		std::set<std::filesystem::directory_entry> files {};

		// Sort files by their filename
		for (const auto &p : std::filesystem::directory_iterator(path))
			files.insert(p);

		for (const auto &p : files) {
			if (!p.is_regular_file())
				continue;

			u16 vendor = m_info.vendor;
			u16 product = m_info.product;

			this->load_device(p.path(), vendor, product);

			// Ignore this file if it is meant for a different device.
			if (m_info.vendor != vendor || m_info.product != product)
				continue;

			this->load_file(p.path());
		}
	}

	/*!
	 * Determines for which device a config file is meant.
	 *
	 * @param[in] path The path to the config file.
	 * @param[out] vendor The vendor ID the config is targeting.
	 * @param[out] product The product ID the config is targeting.
	 */
	void load_device(const std::filesystem::path &path, u16 &vendor, u16 &product) const
	{
		if (!std::filesystem::exists(path))
			return;

		const INIReader ini {path};

		if (ini.ParseError() != 0)
			throw common::Error<Error::ParsingFailed> {path.c_str()};

		this->get(ini, "Device", "Vendor", vendor);
		this->get(ini, "Device", "Product", product);
	}

	/*!
	 * Loads configuration data from a single file.
	 *
	 * @param[in] path The file to load and parse.
	 */
	void load_file(const std::filesystem::path &path)
	{
		if (!std::filesystem::exists(path))
			return;

		spdlog::info("Loading config {}.", path.c_str());

		const INIReader ini {path};

		if (ini.ParseError() != 0)
			throw common::Error<Error::ParsingFailed> {path.c_str()};

		// clang-format off

		this->get(ini, "Config", "InvertX", m_config.invert_x);
		this->get(ini, "Config", "InvertY", m_config.invert_y);
		this->get(ini, "Config", "Width", m_config.width);
		this->get(ini, "Config", "Height", m_config.height);

		this->get(ini, "Touchscreen", "Disable", m_config.touchscreen_disable);
		this->get(ini, "Touchscreen", "DisableOnPalm", m_config.touchscreen_disable_on_palm);
		this->get(ini, "Touchscreen", "DisableOnStylus", m_config.touchscreen_disable_on_stylus);
		this->get(ini, "Touchscreen", "Overshoot", m_config.touchscreen_overshoot);

		this->get(ini, "Touchpad", "Disable", m_config.touchpad_disable);
		this->get(ini, "Touchpad", "DisableOnPalm", m_config.touchpad_disable_on_palm);
		this->get(ini, "Touchpad", "Overshoot", m_config.touchpad_overshoot);
		this->get(ini, "Touchpad", "LiftGraceMs", m_config.touchpad_lift_grace_ms);
		this->get(ini, "Touchpad", "PositionSmoothing", m_config.touchpad_position_smoothing);
		this->get(ini, "Touchpad", "MultiFingerMotionScale", m_config.touchpad_multi_finger_motion_scale);
		this->get(ini, "Touchpad", "TwoFingerMotionScale", m_config.touchpad_two_finger_motion_scale);
		this->get(ini, "Touchpad", "MotionScaleMaxSize", m_config.touchpad_motion_scale_max_size);
		this->get(ini, "Touchpad", "TwoFingerStartTravel", m_config.touchpad_two_finger_start_travel);
		this->get(ini, "Touchpad", "TwoFingerStartScale", m_config.touchpad_two_finger_start_scale);
		this->get(ini, "Touchpad", "MultiFingerStartTravel", m_config.touchpad_multi_finger_start_travel);
		this->get(ini, "Touchpad", "MultiFingerStartScale", m_config.touchpad_multi_finger_start_scale);
		this->get(ini, "Touchpad", "HysteresisMm", m_config.touchpad_hysteresis_mm);
		this->get(ini, "Touchpad", "FilterMinCutoff", m_config.touchpad_filter_min_cutoff);
		this->get(ini, "Touchpad", "FilterBeta", m_config.touchpad_filter_beta);
		this->get(ini, "Touchpad", "FilterDerivativeCutoff", m_config.touchpad_filter_derivative_cutoff);
		this->get(ini, "Touchpad", "SettleMs", m_config.touchpad_settle_ms);
		this->get(ini, "Touchpad", "SettleSpeed", m_config.touchpad_settle_speed);
		this->get(ini, "Touchpad", "BreakDrop", m_config.touchpad_break_drop);
		this->get(ini, "Touchpad", "BreakSpeed", m_config.touchpad_break_speed);
		this->get(ini, "Touchpad", "CoastMinSpeed", m_config.touchpad_coast_min_speed);
		this->get(ini, "Touchpad", "HapticIntensity", m_config.touchpad_haptic_intensity);
		this->get(ini, "Touchpad", "ClickForce", m_config.touchpad_click_force);
		this->get(ini, "Touchpad", "ClickAdaptive", m_config.touchpad_click_adaptive);
		this->get(ini, "Touchpad", "ClickPalmSize", m_config.touchpad_click_palm_size);
		this->get(ini, "Touchpad", "ClickPalmEdge", m_config.touchpad_click_palm_edge);
		this->get(ini, "Touchpad", "ClickPalmEdgeSize", m_config.touchpad_click_palm_edge_size);

		this->get(ini, "Contacts", "Neutral", m_config.contacts_neutral);
		this->get(ini, "Contacts", "NeutralValue", m_config.contacts_neutral_value);
		this->get(ini, "Contacts", "ActivationThreshold", m_config.contacts_activation_threshold);
		this->get(ini, "Contacts", "DeactivationThreshold", m_config.contacts_deactivation_threshold);
		this->get(ini, "Contacts", "SizeThresholdMin", m_config.contacts_size_thresh_min);
		this->get(ini, "Contacts", "SizeThresholdMax", m_config.contacts_size_thresh_max);
		this->get(ini, "Contacts", "PositionThresholdMin", m_config.contacts_position_thresh_min);
		this->get(ini, "Contacts", "PositionThresholdMax", m_config.contacts_position_thresh_max);
		this->get(ini, "Contacts", "RepositionCeiling", m_config.contacts_reposition_ceiling);
		this->get(ini, "Contacts", "OrientationThresholdMin", m_config.contacts_orientation_thresh_min);
		this->get(ini, "Contacts", "OrientationThresholdMax", m_config.contacts_orientation_thresh_max);
		this->get(ini, "Contacts", "SizeMin", m_config.contacts_size_min);
		this->get(ini, "Contacts", "SizeMax", m_config.contacts_size_max);
		this->get(ini, "Contacts", "AspectMin", m_config.contacts_aspect_min);
		this->get(ini, "Contacts", "AspectMax", m_config.contacts_aspect_max);
		this->get(ini, "Contacts", "PeakSuppressionRadius", m_config.contacts_peak_suppression_radius);
		this->get(ini, "Contacts", "PeakSuppressionFactor", m_config.contacts_peak_suppression_factor);

		this->get(ini, "Stylus", "Disable", m_config.stylus_disable);
		this->get(ini, "Stylus", "TipDistance", m_config.stylus_tip_distance);

		this->get(ini, "DFT", "PositionMinAmp", m_config.dft_position_min_amp);
		this->get(ini, "DFT", "PositionMinMag", m_config.dft_position_min_mag);
		this->get(ini, "DFT", "PositionExp", m_config.dft_position_exp);
		this->get(ini, "DFT", "ButtonMinMag", m_config.dft_button_min_mag);
		this->get(ini, "DFT", "FreqMinMag", m_config.dft_freq_min_mag);
		this->get(ini, "DFT", "TiltMinMag", m_config.dft_tilt_min_mag);
		this->get(ini, "DFT", "TiltDistance", m_config.dft_tilt_distance);
		this->get(ini, "DFT", "Mpp2ContactMinMag", m_config.dft_mpp2_contact_min_mag);
		this->get(ini, "DFT", "Mpp2ButtonMinMag", m_config.dft_mpp2_button_min_mag);
		this->get(ini, "DFT", "AllowSplitEvents", m_config.dft_allow_split_events);

		// Legacy options that are kept for compatibility
		this->get(ini, "DFT", "TipDistance", m_config.stylus_tip_distance);
		this->get(ini, "Contacts", "SizeThreshold", m_config.contacts_size_thresh_max);
		this->get(ini, "Touch", "Disable", m_config.touchscreen_disable);
		this->get(ini, "Touch", "DisableOnPalm", m_config.touchscreen_disable_on_palm);
		this->get(ini, "Touch", "DisableOnStylus", m_config.touchscreen_disable_on_stylus);
		this->get(ini, "Touch", "Overshoot", m_config.touchscreen_overshoot);

		// clang-format on
		m_loaded_config = true;
	}

	/*!
	 * Loads a value from a config file.
	 *
	 * @param[in] ini The loaded file.
	 * @param[in] section The section where the option is found.
	 * @param[in] name The name of the config option.
	 * @param[in,out] value The default value as well as the destination of the new value.
	 */
	template <class T>
	void get(const INIReader &ini,
	         const std::string &section,
	         const std::string &name,
	         T &value) const
	{
		if constexpr (std::is_same_v<T, bool>)
			value = ini.GetBoolean(section, name, value);
		else if constexpr (std::is_integral_v<T>)
			value = casts::to<T>(ini.GetInteger(section, name, casts::to<long>(value)));
		else if constexpr (std::is_floating_point_v<T>)
			value = gsl::narrow_cast<T>(ini.GetReal(section, name, value));
		else if constexpr (std::is_same_v<T, std::string>)
			value = ini.GetString(section, name, value);
		else
			throw common::Error<Error::ParsingTypeNotImplemented> {typeid(T).name()};
	}
};

} // namespace iptsd::core::linux

#endif // IPTSD_CORE_LINUX_CONFIG_LOADER_HPP
