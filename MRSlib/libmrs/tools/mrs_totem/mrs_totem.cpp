// mrs_totem: re-references a GNSS mission to mapped landmarks ("totems") and writes it as an
// MRS task (spec 19). Each step writes a file of its own (spec 19 §1):
//
//   mrs_totem overlay <world.geojson> --header H.mrs [-o totems.json] [--geoid-offset M]
//                     [--today YYYY-MM-DD] [--max-age-days N]
//   mrs_totem mission <plan|geojson|shp> --header H.mrs [-o mission.json] [--speed V]
//                     [--altitude A] [--datum ref|amsl|ellipsoid] [--geoid-offset M]
//   mrs_totem curve   <mission.json> <totems.json> --sensor S.json [-o curve.json]
//                     [--gate-k K] [--sigma-nav M] [--min-speed V] [--drop-stale]
//   mrs_totem task    <curve.json> <totems.json> --sensor S.json [-o task.mrsl] [--id op.1]
//                     [--at SECONDS] [--frame totem|gnss] [--force] [--refusal FILE]
//                     [--totems-out FILE] [--csv-out FILE]
//   mrs_totem all     <mission> <world.geojson> --header H.mrs --sensor S.json --out-dir DIR
//                     [--drone-sensor S2.json] [--name NAME] [options of the steps]
//   mrs_totem back    <curve.json> <totems.json> [-o path.geojson]
//
// Exit codes: 0 done, 1 input error, 2 bad arguments, 3 the task was refused (the refusal
// names the failing segment and rule).
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "mrs/generators/Generators.h"
#include "mrs/totem/Totem.h"

namespace fs = std::filesystem;
using namespace MRS;
using namespace MRS::Totems;

namespace {
	const char* kUsage =
	    "usage:\n"
	    "  mrs_totem overlay <world.geojson> --header H.mrs [-o totems.json] [--geoid-offset M] [--today YYYY-MM-DD] [--max-age-days N]\n"
	    "  mrs_totem mission <file.plan|.geojson|.shp> --header H.mrs [-o mission.json] [--speed V] [--altitude A]\n"
	    "                    [--datum ref|amsl|ellipsoid] [--geoid-offset M]\n"
	    "  mrs_totem curve <mission.json> <totems.json> --sensor S.json [-o curve.json] [--gate-k K] [--sigma-nav M]\n"
	    "                  [--min-speed V] [--drop-stale]\n"
	    "  mrs_totem task <curve.json> <totems.json> --sensor S.json [-o task.mrsl] [--id op.1] [--at S]\n"
	    "                 [--frame totem|gnss] [--force] [--refusal FILE] [--totems-out FILE] [--csv-out FILE]\n"
	    "  mrs_totem all <mission> <world.geojson> --header H.mrs --sensor S.json --out-dir DIR [--drone-sensor S2.json] [--name N]\n"
	    "  mrs_totem back <curve.json> <totems.json> [-o path.geojson]\n"
	    "exit codes: 0 done, 1 input error, 2 bad arguments, 3 task refused\n";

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

	void Emit(const std::string& path, const std::string& text) {
		if (path.empty() || path == "-") {
			std::cout << text;
			return;
		}
		std::ofstream out(path, std::ios::binary);
		if (!out) throw JsonError("cannot write " + path);
		out << text;
	}

	struct Args {
		std::vector<std::string> pos;
		std::map<std::string, std::string> opt;
		std::map<std::string, bool> flag;
		std::string Get(const std::string& k, const std::string& d = {}) const {
			auto it = opt.find(k);
			return it == opt.end() ? d : it->second;
		}
		bool Has(const std::string& k) const { return opt.count(k) > 0; }
		double Num(const std::string& k, double d) const { return Has(k) ? std::stod(opt.at(k)) : d; }
	};

	Args Parse(int argc, char** argv, const std::vector<std::string>& flags) {
		Args a;
		for (int k = 2; k < argc; ++k) {
			std::string s = argv[k];
			if (s.size() > 1 && s[0] == '-' && !(s[1] >= '0' && s[1] <= '9')) {
				if (s == "-o") s = "--out";
				bool is_flag = false;
				for (const auto& f : flags)
					if (s == f) is_flag = true;
				if (is_flag) {
					a.flag[s] = true;
					continue;
				}
				if (k + 1 >= argc) throw Usage("missing value after " + s);
				a.opt[s] = argv[++k];
			} else {
				a.pos.push_back(s);
			}
		}
		return a;
	}

	Reference HeaderRef(const Args& a) {
		if (!a.Has("--header")) throw Usage("--header H.mrs is needed (the mission's geo reference, spec 06 §6)");
		return ReadHeader(ReadFile(a.Get("--header")));
	}

	OverlayOptions OverlayOpts(const Args& a) {
		OverlayOptions o;
		if (a.Has("--geoid-offset")) {
			o.geoid_offset = a.Num("--geoid-offset", 0);
			o.has_geoid_offset = true;
		}
		o.today = a.Get("--today");
		o.max_age_days = static_cast<int>(a.Num("--max-age-days", o.max_age_days));
		return o;
	}

	MissionOptions MissionOpts(const Args& a) {
		MissionOptions o;
		o.speed = a.Num("--speed", o.speed);
		o.altitude = a.Num("--altitude", o.altitude);
		if (a.Has("--datum") && !ParseDatum(a.Get("--datum"), o.datum)) throw Usage("--datum is ref, amsl or ellipsoid");
		if (a.Has("--geoid-offset")) {
			o.geoid_offset = a.Num("--geoid-offset", 0);
			o.has_geoid_offset = true;
		}
		return o;
	}

	CurveOptions CurveOpts(const Args& a) {
		CurveOptions o;
		o.gate_k = a.Num("--gate-k", o.gate_k);
		o.sigma_nav = a.Num("--sigma-nav", o.sigma_nav);
		o.min_speed = a.Num("--min-speed", o.min_speed);
		o.drop_stale = a.flag.count("--drop-stale") > 0;
		return o;
	}

	// A normalized overlay carries its reference; a raw world model needs --header.
	Overlay LoadOverlay(const std::string& path, const Args& a) {
		const std::string text = ReadFile(path);
		const Json j = Generators::ParseJson(text);
		Reference ref;
		if (j.Has("mrs_reference")) {
			const Json& r = j.At("mrs_reference");
			ref = {r.Number("lat0", 0), r.Number("lon0", 0), r.Number("alt0", 0)};
			if (a.Has("--header")) {
				const Reference h = HeaderRef(a);
				if (std::fabs(h.lat0 - ref.lat0) > 1e-9 || std::fabs(h.lon0 - ref.lon0) > 1e-9 || std::fabs(h.alt0 - ref.alt0) > 1e-6)
					throw JsonError(path + " was normalized for another geo reference than --header");
			}
		} else {
			ref = HeaderRef(a);
		}
		return ReadOverlay(text, ref, OverlayOpts(a));
	}

	Mission LoadMission(const std::string& path, const Args& a) {
		if (path.size() > 13 && path.substr(path.size() - 13) == ".mission.json") return ReadMission(path, {}, MissionOpts(a));
		return ReadMission(path, HeaderRef(a), MissionOpts(a));
	}

	void Warn(const std::vector<std::string>& w, const std::string& what) {
		for (const auto& s : w) std::cerr << what << ": " << s << "\n";
	}

	struct TaskOut {
		int code = 0;
		std::string timeline, refusal, totems, csv;
		TaskResult result;
	};

	TaskOut MakeTask(const Curve& c, const Overlay& ov, const SensorProfile& p, const Args& a) {
		TaskOptions o;
		o.id = a.Get("--id", o.id);
		o.force = a.flag.count("--force") > 0;
		o.curve = CurveOpts(a);
		const std::string frame = a.Get("--frame", "totem");
		if (frame == "gnss") o.frame = Frame::GNSS;
		else if (frame != "totem") throw Usage("--frame is totem or gnss");
		TaskOut out;
		out.result = BuildTask(c, ov, p, o);
		const auto& r = out.result;
		if (!r.failures.empty()) out.refusal = FailuresJson(r.failures, p.name);
		if (!r.ok && !o.force) {
			out.code = 3;
			return out;
		}
		std::string comment = "Generated by mrs_totem (spec 19) from " + c.mission_source + ", sensor " + p.name + ", frame " + frame + ".";
		for (const auto& n : r.notes) comment += "\n# " + n;
		if (!r.failures.empty()) comment += "\n# FORCED with " + std::to_string(r.failures.size()) + " rule failure(s), see the refusal file";
		out.timeline = Generators::Timeline({{a.Num("--at", 1.0), r.task}}, comment);
		out.totems = OverlayJson(Subset(ov, r.totems));
		out.csv = OverlayCsv(Subset(ov, r.totems));
		return out;
	}

	int CmdOverlay(const Args& a) {
		if (a.pos.size() != 1) throw Usage("overlay takes one world model file");
		const Overlay ov = ReadOverlay(ReadFile(a.pos[0]), HeaderRef(a), OverlayOpts(a));
		Warn(ov.warnings, "overlay");
		Emit(a.Get("--out"), OverlayJson(ov));
		std::cerr << "overlay: " << ov.totems.size() << " totems\n";
		return 0;
	}

	int CmdMission(const Args& a) {
		if (a.pos.size() != 1) throw Usage("mission takes one mission file");
		const Mission m = LoadMission(a.pos[0], a);
		Warn(m.warnings, "mission");
		Emit(a.Get("--out"), MissionJson(m));
		std::cerr << "mission: " << m.waypoints.size() << " waypoints\n";
		return 0;
	}

	int CmdCurve(const Args& a) {
		if (a.pos.size() != 2 || !a.Has("--sensor")) throw Usage("curve takes <mission> <totems> --sensor S.json");
		const Mission m = LoadMission(a.pos[0], a);
		const Overlay ov = LoadOverlay(a.pos[1], a);
		const Curve c = BuildCurve(m, ov, ReadSensorProfile(ReadFile(a.Get("--sensor"))), CurveOpts(a));
		Warn(c.warnings, "curve");
		Emit(a.Get("--out"), CurveJson(c));
		std::cerr << "curve: " << c.segments.size() << " segments, " << c.breakpoints.size() << " breakpoints, gaps " << c.GapLength() << " m of " << c.length << " m\n";
		return 0;
	}

	int CmdTask(const Args& a) {
		if (a.pos.size() != 2 || !a.Has("--sensor")) throw Usage("task takes <curve.json> <totems> --sensor S.json");
		const Curve c = ParseCurveJson(ReadFile(a.pos[0]));
		const Overlay ov = LoadOverlay(a.pos[1], a);
		const SensorProfile p = ReadSensorProfile(ReadFile(a.Get("--sensor")));
		const TaskOut t = MakeTask(c, ov, p, a);
		if (!t.refusal.empty()) {
			if (a.Has("--refusal")) Emit(a.Get("--refusal"), t.refusal);
			else std::cerr << t.refusal;
		}
		if (t.code == 3) {
			std::cerr << "task: refused for sensor " << p.name << " (" << t.result.failures.size() << " rule failure(s))\n";
			return 3;
		}
		Emit(a.Get("--out"), t.timeline);
		if (a.Has("--totems-out")) Emit(a.Get("--totems-out"), t.totems);
		if (a.Has("--csv-out")) Emit(a.Get("--csv-out"), t.csv);
		return 0;
	}

	int CmdAll(const Args& a) {
		if (a.pos.size() != 2 || !a.Has("--sensor") || !a.Has("--out-dir")) throw Usage("all takes <mission> <world.geojson> --header H --sensor S --out-dir DIR");
		const fs::path dir = a.Get("--out-dir");
		fs::create_directories(dir);
		const std::string name = a.Get("--name", fs::path(a.pos[0]).stem().string());
		const Overlay ov = ReadOverlay(ReadFile(a.pos[1]), HeaderRef(a), OverlayOpts(a));
		Warn(ov.warnings, "overlay");
		Emit((dir / (name + ".totems.json")).string(), OverlayJson(ov));
		const Mission m = LoadMission(a.pos[0], a);
		Warn(m.warnings, "mission");
		Emit((dir / (name + ".mission.json")).string(), MissionJson(m));
		const SensorProfile assumed = ReadSensorProfile(ReadFile(a.Get("--sensor")));
		const Curve c = BuildCurve(m, ov, assumed, CurveOpts(a));
		Warn(c.warnings, "curve");
		Emit((dir / (name + ".curve.json")).string(), CurveJson(c));
		const SensorProfile drone = a.Has("--drone-sensor") ? ReadSensorProfile(ReadFile(a.Get("--drone-sensor"))) : assumed;
		const TaskOut t = MakeTask(c, ov, drone, a);
		if (!t.refusal.empty()) Emit((dir / (name + ".refusal.json")).string(), t.refusal);
		std::cerr << "all: " << ov.totems.size() << " totems, " << m.waypoints.size() << " waypoints, " << c.segments.size() << " segments, gaps " << c.GapLength()
		          << " m\n";
		if (t.code == 3) {
			std::cerr << "all: task refused for sensor " << drone.name << ", see " << (dir / (name + ".refusal.json")).string() << "\n";
			return 3;
		}
		Emit((dir / (name + ".mrsl")).string(), t.timeline);
		Emit((dir / (name + ".used_totems.json")).string(), t.totems);
		Emit((dir / (name + ".totems.csv")).string(), t.csv);
		return 0;
	}

	int CmdBack(const Args& a) {
		if (a.pos.size() != 2) throw Usage("back takes <curve.json> <totems.json>");
		const Curve c = ParseCurveJson(ReadFile(a.pos[0]));
		const Overlay ov = LoadOverlay(a.pos[1], a);
		const auto pts = CurveToPath(c, ov);
		// The largest distance of a rebuilt point from the mission path.
		double worst = 0;
		for (const auto& q : pts) {
			double best = 1e300;
			for (std::size_t k = 0; k + 1 < c.path.size(); ++k) {
				const Vec3 &p0 = c.path[k].enu, &p1 = c.path[k + 1].enu;
				double d2 = 0, uu = 0, num = 0;
				for (int i = 0; i < 3; ++i) {
					uu += (p1[i] - p0[i]) * (p1[i] - p0[i]);
					num += (q[i] - p0[i]) * (p1[i] - p0[i]);
				}
				const double u = uu > 0 ? std::clamp(num / uu, 0.0, 1.0) : 0.0;
				for (int i = 0; i < 3; ++i) d2 += std::pow(q[i] - (p0[i] + u * (p1[i] - p0[i])), 2);
				best = std::min(best, std::sqrt(d2));
			}
			worst = std::max(worst, best);
		}
		const auto geo = c.ref.Geo();
		JsonOut o;
		o.Begin('{').Key("type").Str("Feature").Key("properties").Begin('{').Key("max_deviation_m").Num(worst).End('}');
		o.Key("geometry").Begin('{').Key("type").Str("LineString").Key("coordinates").Begin('[');
		for (const auto& q : pts) {
			double lat, lon, alt;
			geo.ToGeodetic({q[0], q[1], q[2]}, lat, lon, alt);
			o.Vec({lon, lat, q[2]});
		}
		o.End(']').End('}').End('}');
		Emit(a.Get("--out"), o.Text());
		std::cerr << "back: " << pts.size() << " points, largest distance from the mission path " << worst << " m\n";
		return 0;
	}
}

int main(int argc, char** argv) {
	if (argc < 2) {
		std::cerr << kUsage;
		return 2;
	}
	const std::string cmd = argv[1];
	try {
		const Args a = Parse(argc, argv, {"--force", "--drop-stale"});
		if (cmd == "overlay") return CmdOverlay(a);
		if (cmd == "mission") return CmdMission(a);
		if (cmd == "curve") return CmdCurve(a);
		if (cmd == "task") return CmdTask(a);
		if (cmd == "all") return CmdAll(a);
		if (cmd == "back") return CmdBack(a);
		std::cerr << kUsage;
		return 2;
	} catch (const Usage& e) {
		std::cerr << e.what() << "\n" << kUsage;
		return 2;
	} catch (const std::exception& e) {
		std::cerr << e.what() << "\n";
		return 1;
	}
}
