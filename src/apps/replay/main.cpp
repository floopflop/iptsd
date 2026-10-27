// SPDX-License-Identifier: GPL-2.0-or-later
// iptsd-replay: run a raw dump through the contact pipeline and print one JSON line per frame.
// Config can be overridden with IPTSD_CONFIG_FILE=<file>.

#include <common/types.hpp>
#include <contacts/contact.hpp>
#include <core/generic/application.hpp>
#include <core/generic/config.hpp>
#include <core/linux/device/file.hpp>
#include <core/linux/runner.hpp>

#include <CLI/CLI.hpp>
#include <gsl/gsl>
#include <spdlog/spdlog.h>

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <ipts/samples/touch.hpp>
#include <exception>
#include <filesystem>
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

public:
	Replay(const core::Config &config, const core::DeviceInfo &info)
		: core::Application(config, info)
	{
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

	// Sensor runs at ~120 Hz on the SL7; replay time advances 8.33 ms per frame.
	f64 frame_time_ms() override
	{
		return static_cast<f64>(m_raw_frame) * (1000.0 / 120.0);
	}

	void on_touch(const std::vector<contacts::Contact<f64>> &contacts) override
	{
		std::printf("{\"f\":%zu,\"hdr\":[%u,%u,%u,%u],\"raw\":[%u,%u,%u]", m_frame++,
			    m_rows, m_cols, m_min, m_max, m_raw_lo, m_raw_mode, m_raw_hi);
		if (m_dump_heatmap)
			std::printf(",\"h\":\"%s\"", m_hex.c_str());
		std::printf(",\"c\":[");
		bool first = true;
		for (const auto &c : contacts) {
			std::printf("%s{\"i\":%ld,\"x\":%.4f,\"y\":%.4f,\"maj\":%.4f,\"min\":%.4f,\"o\":%.3f,\"v\":%d,\"s\":%d}",
				    first ? "" : ",",
				    c.index ? static_cast<long>(*c.index) : -1L,
				    c.mean.x(), c.mean.y(), c.size.maxCoeff(), c.size.minCoeff(),
				    c.orientation, c.valid.value_or(true) ? 1 : 0, c.stable.value_or(true) ? 1 : 0);
			first = false;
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
