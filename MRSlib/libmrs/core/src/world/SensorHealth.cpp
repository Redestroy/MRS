#include "mrs/world/SensorHealth.h"

#include <algorithm>
#include <cstring>
#include <functional>

namespace MRS {
	namespace Environment {
		namespace {
			constexpr std::size_t kTimes = 21;     // view times kept
			constexpr std::size_t kLeastGaps = 8;  // for a rate
			constexpr double kUneven = 3.0;        // a gap this many usual gaps long is a pause, not a rate

			// The usual time between two views: the median gap, when three of four gaps are near it.
			std::optional<double> UsualGap(const std::deque<double>& times) {
				std::vector<double> gaps;
				for (std::size_t i = 1; i < times.size(); ++i) gaps.push_back(times[i] - times[i - 1]);
				if (gaps.size() < kLeastGaps) return std::nullopt;
				std::sort(gaps.begin(), gaps.end());
				const double usual = gaps[gaps.size() / 2];
				if (usual <= 0.0 || gaps[gaps.size() * 3 / 4] > kUneven * usual) return std::nullopt;
				return usual;
			}

			std::size_t Print(const View& v) {
				std::size_t h = std::hash<std::string>{}(v.text);
				for (double x : v.values) {
					std::uint64_t bits;
					std::memcpy(&bits, &x, sizeof bits);
					h ^= std::hash<std::uint64_t>{}(bits) + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
				}
				// A picture or a stretch of sound is its payload (spec 05 §6.1, §6.2): its numbers (size,
				// format, sample count) stay the same while the content changes.
				if (v.payload) h ^= std::hash<std::string>{}(*v.payload) + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
				h ^= std::hash<std::string>{}(v.label) + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
				return h;
			}
		}

		void SensorHealth::Add(const std::string& sensor, const View& view, double t) {
			Record& r = records_[{sensor, view.code}];
			std::optional<std::size_t> print;
			if (c_.stuck_codes.count(view.code)) print = Print(view);
			// After a pause a sensor may well begin with what it ended with.
			const bool pause = !r.times.empty() && t - r.times.back() > c_.late_min;
			if (r.times.empty() || !print || print != r.print || pause) r.same_since = t;
			r.print = print;
			r.times.push_back(t);
			if (r.times.size() > kTimes) r.times.pop_front();
			++r.views;
		}

		ViewHealth SensorHealth::Judge(const std::string& sensor, const std::string& code, const Record& r, double t) const {
			ViewHealth h;
			h.sensor = sensor;
			h.code = code;
			h.views = r.views;
			h.last = r.times.empty() ? 0.0 : r.times.back();
			if (const auto gap = UsualGap(r.times)) {
				// Views come with the ticks, so the median gap alone would be too coarse.
				double sum = 0.0;
				int n = 0;
				for (std::size_t i = 1; i < r.times.size(); ++i)
					if (const double g = r.times[i] - r.times[i - 1]; g <= kUneven * *gap) sum += g, ++n;
				if (sum > 0.0) h.rate = n / sum;
				h.late = t - h.last > std::max(c_.late_min, c_.late_gaps * *gap);
			}
			if (r.print && h.last - r.same_since >= c_.stuck && !h.late) h.stuck_since = r.same_since;
			return h;
		}

		std::vector<ViewHealth> SensorHealth::Report(double t) const {
			std::vector<ViewHealth> out;
			for (const auto& [key, r] : records_) out.push_back(Judge(key.first, key.second, r, t));
			return out;
		}

		std::optional<ViewHealth> SensorHealth::Of(const std::string& sensor, const std::string& code, double t) const {
			auto it = records_.find({sensor, code});
			if (it == records_.end()) return std::nullopt;
			return Judge(sensor, code, it->second, t);
		}
	}
}
