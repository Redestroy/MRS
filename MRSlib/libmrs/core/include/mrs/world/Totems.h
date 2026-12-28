#pragma once
// Totem-relative navigation (spec 19 §6): mapped landmarks ("totems") seen by a black-box sensor
// that reports V_LMK observations. The TotemProcessor matches each observation to a totem of
// the robot-side overlay, checks it against the current frame (the baseline check), and writes
// the drone's position relative to the totem, which totem-referenced tasks steer on.
#include <memory>
#include <string>
#include <vector>

#include "mrs/world/Processor.h"

namespace MRS {
	namespace Environment {
		struct TotemMapEntry {
			std::string id;    // field-path safe, as the task names it
			std::string type;  // class the sensor reports
			double x = 0, y = 0, z = 0;  // ENU of the mission's geo reference, m
			double sigma_h = 1.0;        // m, the map position's horizontal uncertainty
		};

		struct TotemConfig {
			std::vector<TotemMapEntry> map;  // empty: the processor writes nothing
			double gate_k = 3.0;       // association and baseline gate: k * sqrt(sum of variances)
			double sigma_gnss = 5.0;   // m, the GNSS position when no totem frame is active (Acquire)
			double sigma_frame = 0.3;  // m, dead reckoning inside a totem frame
			double sigma_track = 0.5;  // m, extra innovation allowed for a totem already tracked
			double sigma_track_rate = 0.5;  // m/s, its growth with the time since the last observation
			double coast_s = 5.0;      // s without an observation before totem.<id>.* goes stale
			bool offer_pose = true;    // offer pose.enu as source "totem" (ranked after gnss and local)
			double nav_alpha = 0.4;    // position gain of the totem navigation filter (spec 19 §6.4)
			double nav_beta = 0.1;     // velocity gain of the totem navigation filter
			bool nav_tilt = true;      // predict with the acceleration the attitude gives (multicopter), less drag
			double drag_tau_s = 3.0;   // s, time constant of the drag estimate learned on GNSS
		};

		// The robot-side overlay (spec 19 §6.3): CSV lines "id,type,x,y,z,sigma_h" (ENU); a header
		// line starting with "id" and lines starting with # are skipped. Throws std::runtime_error.
		std::vector<TotemMapEntry> ParseTotemCsv(const std::string& text);

		// V_LMK -> totem.<id>.rel.enu (drone relative to the totem), .range, .residual (the baseline
		// residual at acquisition), totem.matched, totem.rejected; offers pose.enu/totem.
		std::unique_ptr<IViewProcessor> MakeTotemProcessor(const TotemConfig& config);
	}
}
