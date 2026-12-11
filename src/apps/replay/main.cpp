// SPDX-License-Identifier: GPL-2.0-or-later
// iptsd-replay: run a raw dump through the contact pipeline and print one JSON line per frame.
// Config can be overridden with IPTSD_CONFIG_FILE=<file>.
// Per contact: i index, x/y detected position, maj/min size, o orientation, v valid, s stable,
// z signal strength, fx/fy the position after the touchpad's motion conditioning (the detected
// one when that is not configured, -1 for an unstable sample, which the daemon skips).
// "end" lists the contacts that the daemon would lift in this frame, with the velocity (mm/s,
// unscaled) it would have carried them on with while holding them for LiftGraceMs.

#include <common/types.hpp>
#include <contacts/contact.hpp>
#include <core/generic/application.hpp>
#include <core/generic/config.hpp>
#include <core/generic/contact-filter.hpp>
#include <core/linux/device/file.hpp>
#include <core/linux/runner.hpp>

#include <CLI/CLI.hpp>
#include <gsl/gsl>
#include <spdlog/spdlog.h>

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <string>
#include <ipts/samples/touch.hpp>
#include <exception>
#include <filesystem>
#include <optional>
#include <vector>

namespace iptsd::apps::replay {

class Replay : public core::Application {
private:
	usize m_frame = 0;
	usize m_raw_frame = 0;
	std::function<void(const ipts::samples::Touch &)> m_orig_touch {};
	bool m_dump_heatmap = std::getenv("IPTSD_REPLAY_HEATMAP") != nullptr;

	// per-frame raw info captured before processing
	u8 m_min = 0, m_max = 0, m_rows = 0, m_cols = 0;
	std::string m_hex {};
	u32 m_raw_mode = 0, m_raw_lo = 0, m_raw_hi = 0;

	// The daemon's motion conditioning, per contact index, and when each was last seen.
	core::ContactFilterConfig m_filter_config {};
	std::map<usize, core::ContactFilter> m_filters {};
	std::map<usize, f64> m_seen {};
	f64 m_width_mm = 1, m_height_mm = 1, m_grace_ms = 0;

public:
	Replay(const core::Config &config, const core::DeviceInfo &info)
		: core::Application(config, info)
	{
		m_filter_config = config.contact_filter();
		m_grace_ms = config.touchpad_lift_grace_ms;
		if (config.width > 0 && config.height > 0) {
			m_width_mm = config.width * 10;
			m_height_mm = config.height * 10;
		}

		m_orig_touch = m_parser.on_touch;
		m_parser.on_touch = [&](const ipts::samples::Touch &t) {
			m_raw_frame++;
			m_min = t.min; m_max = t.max; m_rows = t.rows; m_cols = t.columns;
			u32 hist[256] = {};
			m_raw_lo = 255; m_raw_hi = 0;
			m_hex.clear();
			static const char *hx = "0123456789abcdef";
			for (const u8 v : t.heatmap) {
				hist[v]++;
				m_raw_lo = std::min<u32>(m_raw_lo, v); m_raw_hi = std::max<u32>(m_raw_hi, v);
				if (m_dump_heatmap) { m_hex.push_back(hx[v >> 4]); m_hex.push_back(hx[v & 15]); }
			}
			u32 best = 0; m_raw_mode = 0;
			for (u32 i = 0; i < 256; i++) if (hist[i] > best) { best = hist[i]; m_raw_mode = i; }
			if (m_orig_touch) m_orig_touch(t);
		};
		std::printf("{\"meta\":{\"width\":%.2f,\"height\":%.2f,\"rows\":%u,\"cols\":%u,"
			    "\"athresh\":%.1f,\"dthresh\":%.1f,\"neutral\":\"%s\",\"nvalue\":%.1f}}\n",
			    config.width, config.height,
			    info.meta ? info.meta->rows : 0u, info.meta ? info.meta->columns : 0u,
			    config.contacts_activation_threshold, config.contacts_deactivation_threshold,
			    config.contacts_neutral.c_str(), config.contacts_neutral_value);
	}

	// The SL7's sensor sends a frame every 8.0 ms (125 Hz, measured from the reports' own
	// timestamps); replay time advances by that much per frame.
	f64 frame_time_ms() override
	{
		return static_cast<f64>(m_raw_frame) * 8.0;
	}

	// Haptic touchpads: what the pad said about its button in this frame, the situation the
	// click logic saw, and the thresholds it wants sent ("s": press, release, flag, palm).
	void on_click(const ipts::samples::Click &click,
		      const std::optional<core::ClickThresholds> &thresholds) override
	{
		// The frame the click state belongs to; -1 before the first heatmap.
		std::printf("{\"k\":%ld,\"force\":%d,\"btn\":%d,\"fw\":[%u,%u],\"key\":%u",
			    static_cast<long>(m_frame) - 1, click.force, click.pressed ? 1 : 0,
			    click.press_threshold, click.release_threshold, m_click.key());

		// What the click logic was given: the fingers (index, mm) and the number of palms.
		std::printf(",\"p\":%zu,\"n\":[", m_click_palms);
		for (usize i = 0; i < m_click_fingers.size(); i++)
			std::printf("%s[%zu,%.4f,%.4f]", i == 0 ? "" : ",", m_click_fingers[i].id,
				    m_click_fingers[i].x, m_click_fingers[i].y);
		std::printf("]");

		if (thresholds.has_value())
			std::printf(",\"s\":[%u,%u,%u,%u]", thresholds->press, thresholds->release,
				    thresholds->gesture, thresholds->palm);

		std::printf("}\n");
	}

	void on_touch(const std::vector<contacts::Contact<f64>> &contacts) override
	{
		const f64 now_ms = this->frame_time_ms();

		std::printf("{\"f\":%zu,\"hdr\":[%u,%u,%u,%u],\"raw\":[%u,%u,%u]", m_frame++,
			    m_rows, m_cols, m_min, m_max, m_raw_lo, m_raw_mode, m_raw_hi);
		if (m_dump_heatmap)
			std::printf(",\"h\":\"%s\"", m_hex.c_str());
		std::printf(",\"c\":[");
		bool first = true;
		for (const auto &c : contacts) {
			f64 fx = c.mean.x(), fy = c.mean.y();
			if (c.index && !c.stable.value_or(true)) {
				fx = fy = -1;
			} else if (c.index && !c.valid.value_or(true)) {
				// The daemon does not report a rejected contact and forgets its filter.
				m_filters.erase(*c.index);
				fx = fy = -1;
			} else if (c.index && m_info.is_touchpad() && m_filter_config.enabled()) {
				auto it = m_filters.find(*c.index);
				if (it == m_filters.end())
					it = m_filters.emplace(*c.index, core::ContactFilter {m_filter_config}).first;

				const Vector2<f64> out = it->second.update(
					Vector2<f64> {c.mean.x() * m_width_mm, c.mean.y() * m_height_mm},
					c.strength, now_ms / 1000);
				fx = out.x() / m_width_mm;
				fy = out.y() / m_height_mm;
			}
			if (c.index)
				m_seen[*c.index] = now_ms;

			std::printf("%s{\"i\":%ld,\"x\":%.6f,\"y\":%.6f,\"maj\":%.4f,\"min\":%.4f,\"o\":%.3f,\"v\":%d,\"s\":%d,\"z\":%.5f,\"fx\":%.6f,\"fy\":%.6f}",
				    first ? "" : ",",
				    c.index ? static_cast<long>(*c.index) : -1L,
				    c.mean.x(), c.mean.y(), c.size.maxCoeff(), c.size.minCoeff(),
				    c.orientation, c.valid.value_or(true) ? 1 : 0, c.stable.value_or(true) ? 1 : 0,
				    c.strength, fx, fy);
			first = false;
		}
		std::printf("],\"end\":[");

		// Contacts that have been gone for LiftGraceMs: the daemon lifts them now.
		first = true;
		for (auto it = m_seen.begin(); it != m_seen.end();) {
			if (it->second == now_ms || now_ms - it->second < m_grace_ms) {
				++it;
				continue;
			}

			Vector2<f64> v = Vector2<f64>::Zero();
			const auto filter = m_filters.find(it->first);
			if (filter != m_filters.end()) {
				v = filter->second.coast_velocity();
				m_filters.erase(filter);
			}

			std::printf("%s{\"i\":%zu,\"vx\":%.3f,\"vy\":%.3f}", first ? "" : ",", it->first, v.x(), v.y());
			first = false;
			it = m_seen.erase(it);
		}
		std::printf("]}\n");
	}
};

namespace {
int run(const int argc, const char **argv)
{
	CLI::App app {"Replay a raw iptsd dump and print detected contacts as JSON lines"};
	std::filesystem::path path {};
	app.add_option("DATA", path)->description("Binary dump from iptsd-dump")->type_name("FILE")->required();
	CLI11_PARSE(app, argc, argv);

	core::linux::Runner<Replay, core::linux::device::File> replay {path};
	replay.run();
	return 0;
}
} // namespace
} // namespace iptsd::apps::replay

int main(const int argc, const char **argv)
{
	spdlog::set_pattern("[%X.%e] [%^%l%$] %v");
	spdlog::set_level(spdlog::level::warn);
	try {
		return iptsd::apps::replay::run(argc, argv);
	} catch (const std::exception &e) {
		spdlog::error(e.what());
		return EXIT_FAILURE;
	}
}
