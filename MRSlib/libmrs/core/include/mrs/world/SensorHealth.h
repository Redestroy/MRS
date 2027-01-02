#pragma once
// How each sensor gives its views (spec 05 §7): how often, whether it has stopped (late) and whether
// it gives the same view again and again (stuck). Only views are judged; a sensor may add its own
// word with Device::Sensor::Unused and Problem.
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "mrs/world/View.h"

namespace MRS {
	namespace Environment {
		struct SensorHealthConfig {
			double late_min = 3.0;   // s without a view that are late at least
			double late_gaps = 5.0;  // or this many usual gaps, when that is longer
			double stuck = 5.0;      // s of identical views that are stuck
			// View codes that can be stuck. Empty: none, because many sensors rightly repeat a value
			// (a battery at rest, a GNSS on the ground). A program adds the codes of sensors whose views
			// always change, such as pictures or sound.
			std::set<std::string> stuck_codes;
			// s after a sensor is found stuck until the robot controller marks it as a fault and dumps the
			// tasks that need its fields (spec 08 §4 FAULT), if it has not recovered. 0 or less: never.
			// A late sensor never becomes a fault.
			double stuck_fault = 30.0;
		};

		struct ViewHealth {
			std::string sensor;  // the node name
			std::string code;
			std::uint64_t views = 0;
			double last = 0.0;            // when the newest came, s
			std::optional<double> rate;   // views a second; none while too few, or at no regular times
			bool late = false;            // they came regularly, and have stopped
			std::optional<double> stuck_since;  // since when every view was the same, if for at least `stuck`
		};

		class SensorHealth {
		public:
			explicit SensorHealth(SensorHealthConfig config = {}) : c_(std::move(config)) {}

			void Add(const std::string& sensor, const View& view, double t);
			// Every sensor and view code seen so far, at time t, by sensor then code.
			std::vector<ViewHealth> Report(double t) const;
			std::optional<ViewHealth> Of(const std::string& sensor, const std::string& code, double t) const;
			void Clear() { records_.clear(); }
			const SensorHealthConfig& Config() const { return c_; }

		private:
			struct Record {
				std::deque<double> times;
				std::uint64_t views = 0;
				std::optional<std::size_t> print;  // of the last view, for codes that can be stuck
				double same_since = 0.0;
			};
			ViewHealth Judge(const std::string& sensor, const std::string& code, const Record& r, double t) const;

			SensorHealthConfig c_;
			std::map<std::pair<std::string, std::string>, Record> records_;
		};
	}
}
