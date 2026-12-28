// mrs_totem_sim: flies a task written by mrs_totem in QuadSim (spec 19 §8) and prints the
// flight metrics as JSON.
//
//   mrs_totem_sim <task.mrsl> <curve.json> <totems.json> --header H.mrs
//                 [--world world_totems.json]  the landmarks as they really are (default: the overlay)
//                 [--map robot.totems.csv]     the robot's overlay (default: the overlay)
//                 [--range M] [--noise-range M] [--noise-dir RAD] [--rate HZ] [--latency S] [--ids]
//                 [--gps-bias X,Y] [--gps-drift VX,VY] [--gps-outage T0,T1] [--barometer]
//                 [--blind T0,T1] [--time-limit S] [--track FILE.csv] [--examples DIR]
//
// The robot is the spec examples' Mavic (mavic_webots.mrsd/.mrsp, uav_behaviours.mrsb) with
// the totem sensor added. Exit codes: 0 the task was done, 1 input error, 2 bad arguments,
// 4 the task was not done.
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "mrs/totem/Flight.h"

using namespace MRS;
using namespace MRS::Totems;

namespace {
	const char* kUsage =
	    "usage: mrs_totem_sim <task.mrsl> <curve.json> <totems.json> --header H.mrs [--world W.json] [--map M.csv]\n"
	    "         [--range M] [--noise-range M] [--noise-dir RAD] [--rate HZ] [--latency S] [--ids]\n"
	    "         [--gps-bias X,Y] [--gps-drift VX,VY] [--gps-outage T0,T1] [--barometer] [--blind T0,T1]\n"
	    "         [--time-limit S] [--track FILE.csv] [--examples DIR]\n"
	    "exit codes: 0 done, 1 input error, 2 bad arguments, 4 not done\n";

	struct Usage : std::runtime_error {
		using std::runtime_error::runtime_error;
	};

	std::string ReadFile(const std::string& path) {
		std::ifstream in(path, std::ios::binary);
		if (!in) throw JsonError("cannot open " + path);
		std::stringstream s;
		s << in.rdbuf();
		return s.str();
	}

	std::vector<double> Pair(const std::string& s, const std::string& what) {
		std::vector<double> v;
		std::stringstream in(s);
		std::string c;
		while (std::getline(in, c, ',')) v.push_back(std::stod(c));
		if (v.size() != 2) throw Usage(what + " takes two numbers, A,B");
		return v;
	}
}

int main(int argc, char** argv) {
	try {
		std::vector<std::string> pos;
		std::map<std::string, std::string> opt;
		bool ids = false, baro = false;
		for (int k = 1; k < argc; ++k) {
			const std::string s = argv[k];
			if (s == "--help" || s == "-h") {
				std::cout << kUsage;
				return 0;
			}
			if (s == "--ids") ids = true;
			else if (s == "--barometer") baro = true;
			else if (s.rfind("--", 0) == 0) {
				if (k + 1 >= argc) throw Usage("missing value after " + s);
				opt[s] = argv[++k];
			} else pos.push_back(s);
		}
		if (pos.size() != 3 || !opt.count("--header")) throw Usage("needs <task.mrsl> <curve.json> <totems.json> --header H.mrs");
		auto num = [&](const std::string& k, double d) { return opt.count(k) ? std::stod(opt.at(k)) : d; };

		FlightSpec s;
		s.timeline = ReadFile(pos[0]);
		const Curve curve = ParseCurveJson(ReadFile(pos[1]));
		s.header = ReadFile(opt.at("--header"));
		const Reference ref = ReadHeader(s.header);
		const Overlay ov = ReadOverlay(ReadFile(pos[2]), ref);
		const Overlay world = opt.count("--world") ? ReadOverlay(ReadFile(opt.at("--world")), ref) : ov;
		for (const auto& t : world.totems) s.world.push_back({t.id, t.type, t.enu});
		s.totem.map = opt.count("--map") ? Environment::ParseTotemCsv(ReadFile(opt.at("--map"))) : MapOf(ov);

		std::string ex = opt.count("--examples") ? opt.at("--examples") : std::string();
#ifdef MRS_SPEC_EXAMPLES
		if (ex.empty()) ex = MRS_SPEC_EXAMPLES;
#endif
		if (ex.empty()) throw Usage("--examples DIR is needed (the spec examples folder)");
		s.definition = ReadFile(ex + "/mavic_webots.mrsd");
		s.port_map = ReadFile(ex + "/mavic_webots.mrsp");
		s.behaviours_path = ex + "/uav_behaviours.mrsb";

		s.sensor = {{"range_m", num("--range", 80)}, {"report_id", ids ? 1.0 : 0.0}, {"noise_range_m", num("--noise-range", 0.3)},
		            {"noise_dir", num("--noise-dir", 0.0175)}, {"latency_s", num("--latency", 0)}};
		s.sensor_rate_hz = num("--rate", 2);
		if (opt.count("--gps-bias")) {
			const auto v = Pair(opt.at("--gps-bias"), "--gps-bias");
			s.quad.gps_bias = {v[0], v[1], 0};
		}
		if (opt.count("--gps-drift")) {
			const auto v = Pair(opt.at("--gps-drift"), "--gps-drift");
			s.quad.gps_drift = {v[0], v[1], 0};
		}
		if (opt.count("--gps-outage")) {
			const auto v = Pair(opt.at("--gps-outage"), "--gps-outage");
			s.quad.gps_outages = {{v[0], v[1]}};
		}
		if (opt.count("--blind")) {
			const auto v = Pair(opt.at("--blind"), "--blind");
			s.blind = {v[0], v[1]};
		}
		s.barometer = baro;
		s.time_limit = num("--time-limit", 600);
		if (opt.count("--track")) s.track_csv = opt.at("--track");
		for (const auto& w : curve.path) s.path.push_back(w.enu);
		s.segments = curve.segments;

		const FlightResult r = Fly(s);
		std::cout << FlightJson(r);
		return r.done ? 0 : 4;
	} catch (const Usage& e) {
		std::cerr << "mrs_totem_sim: " << e.what() << "\n" << kUsage;
		return 2;
	} catch (const std::exception& e) {
		std::cerr << "mrs_totem_sim: " << e.what() << "\n";
		return 1;
	}
}
