// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_CONTACTS_TRACKING_TRACKER_HPP
#define IPTSD_CONTACTS_TRACKING_TRACKER_HPP

#include "../contact.hpp"
#include "config.hpp"
#include "distances.hpp"

#include <common/casts.hpp>
#include <common/types.hpp>

#include <gsl/gsl>

#include <algorithm>
#include <deque>
#include <iterator>
#include <map>
#include <utility>
#include <vector>

namespace iptsd::contacts::tracking {

template <class T>
class Tracker {
public:
	static_assert(std::is_floating_point_v<T>);

private:
	struct Lost {
		Contact<T> contact;
		f64 lost_at;

		// When it was last seen, and where it was heading: normalized units per millisecond.
		f64 seen_at = 0;
		Vector2<T> velocity = Vector2<T>::Zero();
	};

	// The velocity of a contact is taken over this many frames. Over one frame the jump of
	// the centre in the last frame before a finger leaves would pass for speed.
	constexpr static usize HISTORY = 5;

	Config<T> m_config;

	// The last frame.
	std::vector<Contact<T>> m_last {};

	// Contacts that disappeared recently (within grace_ms), kept for re-matching.
	std::vector<Lost> m_lost {};

	// The last positions of every contact, with their times in milliseconds.
	std::map<usize, std::deque<std::pair<f64, Vector2<T>>>> m_history {};

	// The time of the last frame in milliseconds.
	f64 m_last_ms = 0;

	// Candidates for matching: last frame followed by the lost contacts.
	std::vector<Contact<T>> m_candidates {};
	std::vector<bool> m_matched {};

	// The distances between all contacts from the current frame and the candidates.
	Image<T> m_distances {};

public:
	Tracker(Config<T> config = {}) : m_config {config} {};

	/*!
	 * Resets the tracker by clearing the stored copy of the last frame.
	 */
	void reset()
	{
		m_last.clear();
		m_lost.clear();
		m_history.clear();
	}

	/*!
	 * Assigns a unique index to every contact that is stable over consecutive frames.
	 *
	 * @param[in,out] frame The contacts of the current frame.
	 * @param[in] now_ms A monotonic timestamp of the frame in milliseconds.
	 */
	void track(std::vector<Contact<T>> &frame, const f64 now_ms)
	{
		// Forget lost contacts whose grace period has expired.
		m_lost.erase(std::remove_if(m_lost.begin(), m_lost.end(),
					    [&](const Lost &l) {
						    return now_ms - l.lost_at > m_config.grace_ms;
					    }),
			     m_lost.end());

		m_candidates.clear();
		std::copy(m_last.begin(), m_last.end(), std::back_inserter(m_candidates));
		for (const Lost &l : m_lost)
			m_candidates.push_back(l.contact);

		// Provisional indices: never collide with any index that is still in use
		// by the last frame or reserved by a recently lost contact.
		usize counter = 0;
		for (Contact<T> &contact : frame) {
			contact.index = this->find_new_index(counter);
			counter = contact.index.value() + 1;
		}

		if (!m_candidates.empty()) {
			const usize ncand = m_candidates.size();
			const usize nlast = m_last.size();
			const usize min = std::min(frame.size(), ncand);

			m_matched.assign(ncand, false);
			distances::calculate(frame, m_candidates, m_distances);

			/*
			 * A lost contact is looked for where it disappeared, and where it would be
			 * by now had it kept moving. Without the second place a fast finger that
			 * blinks comes back farther away than the radius below (a flick at
			 * 350 mm/s covers 8 mm in three frames) and gets a new index, which shows
			 * up as one more finger for the rest of the grace period.
			 */
			for (usize y = nlast; y < ncand; y++) {
				const Lost &lost = m_lost[y - nlast];

				const f64 gone = std::clamp(now_ms - lost.seen_at, 0.0, m_config.grace_ms);
				const Vector2<T> ahead =
					lost.contact.mean + lost.velocity * gsl::narrow_cast<T>(gone);

				for (usize x = 0; x < frame.size(); x++) {
					const T there = gsl::narrow_cast<T>((frame[x].mean - ahead).hypotNorm());

					T &dist = m_distances(casts::to_eigen(y), casts::to_eigen(x));
					dist = std::min(dist, there);
				}
			}

			// Lost contacts may only re-attach within a tighter radius.
			for (usize y = nlast; y < ncand; y++) {
				for (Eigen::Index x = 0; x < m_distances.cols(); x++) {
					if (m_distances(casts::to_eigen(y), x) > m_config.lost_ceiling)
						m_distances(casts::to_eigen(y), x) =
							Eigen::NumTraits<T>::infinity();
				}
			}

			for (usize i = 0; i < min; i++) {
				Eigen::Index y = 0;
				Eigen::Index x = 0;

				const T dist = m_distances.minCoeff(&y, &x);

				// Nearest remaining pair too far apart to be real motion: stop
				// inheriting indices. Every other unmatched pair is farther still.
				if (dist > m_config.reposition_ceiling)
					break;

				frame[casts::to_unsigned(x)].index = m_candidates[casts::to_unsigned(y)].index;
				m_matched[casts::to_unsigned(y)] = true;

				m_distances.row(y) = Eigen::NumTraits<T>::infinity();
				m_distances.col(x) = Eigen::NumTraits<T>::infinity();
			}

			// Lost contacts that re-attached are no longer lost. m_lost still
			// corresponds 1:1 to candidates [nlast, ncand) at this point.
			usize k = nlast;
			m_lost.erase(std::remove_if(m_lost.begin(), m_lost.end(),
						    [&](const Lost &) { return m_matched[k++]; }),
				     m_lost.end());

			// Contacts of the last frame that found no successor become lost.
			if (m_config.grace_ms > 0) {
				for (usize y = 0; y < nlast; y++) {
					if (!m_matched[y])
						m_lost.push_back(this->lose(m_last[y], now_ms));
				}
			}
		}

		m_last.clear();
		std::copy(frame.begin(), frame.end(), std::back_inserter(m_last));

		this->remember(frame, now_ms);
		m_last_ms = now_ms;
	}

private:
	/*!
	 * A contact of the last frame that has no successor, with what is known about its motion.
	 */
	[[nodiscard]] Lost lose(const Contact<T> &contact, const f64 now_ms) const
	{
		Lost lost {contact, now_ms, m_last_ms, Vector2<T>::Zero()};

		if (!contact.index.has_value())
			return lost;

		const auto it = m_history.find(contact.index.value());
		if (it == m_history.cend() || it->second.size() < 2)
			return lost;

		const auto &[t0, p0] = it->second.front();
		const auto &[t1, p1] = it->second.back();

		if (t1 > t0)
			lost.velocity = (p1 - p0) / gsl::narrow_cast<T>(t1 - t0);

		return lost;
	}

	/*!
	 * Keeps the positions of the contacts of this frame, and forgets the contacts that are gone.
	 */
	void remember(const std::vector<Contact<T>> &frame, const f64 now_ms)
	{
		for (auto it = m_history.begin(); it != m_history.end();) {
			if (Contact<T>::find_in_frame(it->first, frame).has_value())
				++it;
			else
				it = m_history.erase(it);
		}

		for (const Contact<T> &contact : frame) {
			if (!contact.index.has_value())
				continue;

			auto &samples = m_history[contact.index.value()];
			samples.emplace_back(now_ms, contact.mean);

			if (samples.size() > HISTORY)
				samples.pop_front();
		}
	}

	/*!
	 * Finds the lowest index that is not used by the last frame or a lost contact.
	 */
	[[nodiscard]] usize find_new_index(usize min) const
	{
		while (true) {
			if (!Contact<T>::find_in_frame(min, m_candidates).has_value())
				return min;

			min++;
		}
	}
};

} // namespace iptsd::contacts::tracking

#endif // IPTSD_CONTACTS_TRACKING_TRACKER_HPP
