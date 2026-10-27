// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef IPTSD_CONTACTS_TRACKING_TRACKER_HPP
#define IPTSD_CONTACTS_TRACKING_TRACKER_HPP

#include "../contact.hpp"
#include "config.hpp"
#include "distances.hpp"

#include <common/casts.hpp>
#include <common/types.hpp>

#include <algorithm>
#include <iterator>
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
	};

	Config<T> m_config;

	// The last frame.
	std::vector<Contact<T>> m_last {};

	// Contacts that disappeared recently (within grace_ms), kept for re-matching.
	std::vector<Lost> m_lost {};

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
						m_lost.push_back(Lost {m_last[y], now_ms});
				}
			}
		}

		m_last.clear();
		std::copy(frame.begin(), frame.end(), std::back_inserter(m_last));
	}

private:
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
