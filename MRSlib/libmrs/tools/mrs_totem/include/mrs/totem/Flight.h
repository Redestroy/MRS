#pragma once
// Flying a totem task in QuadSim (spec 19 §8): one robot with the simulated totem sensor, the
// landmarks as they really are (which may differ from the robot's overlay), degraded GNSS, and
// the metrics of the research note's verification table.
#include <array>
#include <map>
#include <string>
#include <vector>

#include "mrs/sim/QuadSim.h"
#include "mrs/totem/Totem.h"
#include "mrs/world/Totems.h"

namespace MRS {
	namespace Totems {
		struct FlightSpec {
			std::string timeline;             // .mrsl with the task
			std::string header;               // mission header text (H_M)
			std::string definition, port_map, behaviours_path;  // the robot files (spec examples)
			std::vector<Sim::SimTotem> world; // the landmarks as they are
			Environment::TotemConfig totem;   // the robot's processor settings and overlay
			std::map<std::string, double> sensor{{"range_m", 80}, {"report_id", 0}};  // QuadSim totem sensor
			double sensor_rate_hz = 2.0;
			Sim::QuadParams quad;             // GNSS noise, bias, drift, outages
			std::array<double, 2> blind{-1, -1};  // the sensor reports nothing in [t0, t1) (lost totem)
			double time_limit = 600.0;
			std::vector<Vec3> path;           // the mission path (ENU) to measure against
			std::vector<Segment> segments;    // the curve, for per-segment offsets
			std::string track_csv;            // optional: t,x,y,z,gnss_x,gnss_y,leaf per 0.1 s
			bool barometer = false;           // add a barometer, so height does not depend on GNSS
		};

		struct SegmentStats {
			std::string totem;
			double mean_lateral = 0.0;   // m, signed, left of travel positive
			double max_abs_lateral = 0.0;
			int samples = 0;
		};

		struct FlightResult {
			bool done = false;
			std::string failed;               // the task's failure reason, if any
			double time = 0.0;                // s, when the task ended (or the limit)
			double max_dev = 0.0, mean_dev = 0.0;  // m, horizontal distance from the mission path while on it
			std::vector<SegmentStats> segments;
			std::map<std::string, double> residual;  // totem -> baseline residual at its first acquisition
			double matched = 0, rejected = 0;
			double gnss_error_end = 0.0;      // m, |GNSS - truth| horizontally at the end
			std::string last_leaf;
			std::vector<std::string> failures;  // "t s: task REASON" for every failed task (not behaviours)
			int attempts = 0;                   // times the task was started (a failed task goes back to the pool)
		};

		// Parses the mission header for the team (one robot, its home from the header).
		FlightResult Fly(const FlightSpec& spec);
		std::string FlightJson(const FlightResult& r);
		// The robot-side overlay of a normalized overlay (spec 19 §6.3) as CSV and as entries.
		std::vector<Environment::TotemMapEntry> MapOf(const Overlay& ov);
	}
}
