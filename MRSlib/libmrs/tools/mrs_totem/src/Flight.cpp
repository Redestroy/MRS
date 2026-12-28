// QuadSim flights of totem tasks (spec 19 §8).
#include "mrs/totem/Flight.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <regex>
#include <sstream>

#include "mrs/protocol/Parser.h"
#include "mrs/protocol/Writer.h"
#include "mrs/sim/Team.h"

namespace MRS {
	namespace Totems {
		namespace {
			double NumOf(const Protocol::Field& f) { return f.type == Protocol::FieldType::Int ? static_cast<double>(f.i) : f.n; }

			Sim::MissionSpec MissionFrom(const std::string& text) {
				auto parsed = Protocol::Parse(text);
				if (!parsed.Ok()) throw JsonError("mission header: " + parsed.error->message);
				for (const auto& r : parsed.document.records) {
					if (r.code != "H_M") continue;
					Sim::MissionSpec m;
					m.id = r.fields.at(0).s;
					m.lat0 = NumOf(r.fields.at(1));
					m.lon0 = NumOf(r.fields.at(2));
					m.alt0 = NumOf(r.fields.at(3));
					m.xmin = NumOf(r.fields.at(4));
					m.xmax = NumOf(r.fields.at(5));
					m.ymin = NumOf(r.fields.at(6));
					m.ymax = NumOf(r.fields.at(7));
					m.zmax = NumOf(r.fields.at(8));
					m.layer_base = NumOf(r.fields.at(9));
					m.layer_step = NumOf(r.fields.at(10));
					m.claim_grace = NumOf(r.fields.at(11));
					const auto n = static_cast<std::size_t>(r.fields.at(12).i);
					for (std::size_t k = 0; k < n; ++k)
						m.homes.push_back({NumOf(r.fields.at(14 + 4 * k)), NumOf(r.fields.at(15 + 4 * k)), NumOf(r.fields.at(16 + 4 * k))});
					if (m.homes.empty()) throw JsonError("mission header: no robot");
					m.homes.resize(1);  // one robot flies the task
					return m;
				}
				throw JsonError("mission header: no H_M record");
			}

			// Closest point of the path (horizontal): distance, signed lateral offset, s along it.
			struct Near {
				double dist = 1e300, lateral = 0, s = 0;
			};
			Near Closest(const std::vector<Vec3>& path, double x, double y) {
				Near out;
				double s0 = 0;
				for (std::size_t k = 0; k + 1 < path.size(); ++k) {
					const double ax = path[k][0], ay = path[k][1], ex = path[k + 1][0] - ax, ey = path[k + 1][1] - ay;
					const double len2 = ex * ex + ey * ey, len = std::sqrt(len2);
					const double u = len2 > 0 ? std::clamp(((x - ax) * ex + (y - ay) * ey) / len2, 0.0, 1.0) : 0.0;
					const double px = ax + u * ex, py = ay + u * ey;
					const double d = std::hypot(x - px, y - py);
					if (d < out.dist) {
						out.dist = d;
						out.lateral = len > 0 ? (ex * (y - ay) - ey * (x - ax)) / len : 0.0;
						out.s = s0 + u * len;
					}
					s0 += len;
				}
				return out;
			}
		}

		std::vector<Environment::TotemMapEntry> MapOf(const Overlay& ov) {
			std::vector<Environment::TotemMapEntry> out;
			for (const auto& t : ov.totems) out.push_back({t.id, t.type, t.enu[0], t.enu[1], t.enu[2], t.sigma_h});
			return out;
		}

		namespace {
			// The definition and port map with a barometer under the frame joint.
			void AddBarometer(std::string& d, std::string& p) {
				std::smatch m;
				if (!std::regex_search(d, m, std::regex("D_J frame mech_bus 0 D_1\\.\\.([0-9]+)/"))) return;
				const int n = std::stoi(m[1]) + 1;
				d = std::regex_replace(d, std::regex("(D_J frame mech_bus 0 D_1\\.\\.)[0-9]+/"), "$01" + std::to_string(n) + "/");
				if (!d.empty() && d.back() != '\n') d += "\n";
				d += "D_" + std::to_string(n) + ": D_S baro baro.webots 1 device \"altimeter\"/\n";
				if (!p.empty() && p.back() != '\n') p += "\n";
				p += "P: P_A baro baro SIM \"altimeter\" 1 rate_hz 25/\n";
			}
		}

		FlightResult Fly(const FlightSpec& spec) {
			Sim::TeamConfig c;
			c.mission = MissionFrom(spec.header);
			c.quad = spec.quad;
			c.totems = &spec.world;
			c.totem_sensor = spec.sensor;
			c.totem_rate_hz = spec.sensor_rate_hz;
			c.totem = spec.totem;
			std::string definition = spec.definition, port_map = spec.port_map;
			if (spec.barometer) AddBarometer(definition, port_map);
			const Sim::RobotFiles files{definition, port_map, spec.behaviours_path};
			Sim::Team team(files, c);
			team.issuer.LoadTimeline(spec.timeline);
			auto& robot = *team.robots.front();
			auto& w = robot.ctl->World();

			std::ofstream track;
			if (!spec.track_csv.empty()) {
				track.open(spec.track_csv, std::ios::binary);
				track << "t,x,y,z,gnss_dx,gnss_dy,pose_source,leaf,est_x,est_y,est_z,vel_z,agl,amsl,vel_x,amsl_source,true_vx\n";
			}
			FlightResult r;
			r.segments.resize(spec.segments.size());
			for (std::size_t i = 0; i < spec.segments.size(); ++i) r.segments[i].totem = spec.segments[i].totem.empty() ? "gap" : spec.segments[i].totem;
			bool on_path = false;
			double dev_sum = 0;
			long dev_n = 0;
			std::map<std::string, bool> seen;
			const double slice = 0.1;
			while (team.Time() < spec.time_limit) {
				const double t = team.Time();
				robot.sim.totems_blind = t >= spec.blind[0] && t < spec.blind[1];
				team.Run(slice, false);
				// Finished: every task done or failed.
				bool all = !team.issuer.Tasks().empty();
				for (const auto& [id, it] : team.issuer.Tasks()) {
					if (it.failed) r.failed = *it.failed;
					if (!it.done && !it.failed) all = false;
				}
				const auto& p = robot.sim.pos;
				const double now = team.Time();
				const auto leaf = w.Id("task.active", now);
				if (leaf) r.last_leaf = *leaf;
				if (!spec.path.empty()) {
					const Near n = Closest(spec.path, p[0], p[1]);
					// On the path from the first time the robot is near its start at flight height.
					if (!on_path && std::hypot(p[0] - spec.path[0][0], p[1] - spec.path[0][1]) < 2.0 && std::fabs(p[2] - spec.path[0][2]) < 1.5) on_path = true;
					if (on_path && !all && leaf && n.s > 1.0) {
						r.max_dev = std::max(r.max_dev, n.dist);
						dev_sum += n.dist;
						++dev_n;
						for (std::size_t i = 0; i < spec.segments.size(); ++i) {
							const auto& g = spec.segments[i];
							// The middle of each segment, away from the switches at its ends.
							const double margin = std::min(10.0, (g.s1 - g.s0) / 4);
							if (n.s < g.s0 + margin || n.s > g.s1 - margin) continue;
							auto& st = r.segments[i];
							st.mean_lateral += n.lateral;
							st.max_abs_lateral = std::max(st.max_abs_lateral, std::fabs(n.lateral));
							++st.samples;
						}
					}
				}
				for (const auto& e : spec.totem.map) {
					if (seen[e.id] || !w.Has("totem." + e.id + ".rel.enu.x")) continue;
					seen[e.id] = true;
					if (auto res = w.Raw("totem." + e.id + ".residual"); res && std::holds_alternative<double>(res->value))
						r.residual[e.id] = std::get<double>(res->value);
				}
				if (track.is_open()) {
					const double gx = spec.quad.gps_bias[0] + spec.quad.gps_drift[0] * now, gy = spec.quad.gps_bias[1] + spec.quad.gps_drift[1] * now;
					track << Protocol::FormatNumber(std::round(now * 1000) / 1000) << "," << Protocol::FormatNumber(std::round(p[0] * 1000) / 1000) << ","
					      << Protocol::FormatNumber(std::round(p[1] * 1000) / 1000) << "," << Protocol::FormatNumber(std::round(p[2] * 1000) / 1000) << ","
					      << Protocol::FormatNumber(gx) << "," << Protocol::FormatNumber(gy) << "," << w.SelectedSource("pose.enu") << ","
					      << (leaf ? *leaf : std::string());
					for (const char* f : {"pose.enu.x", "pose.enu.y", "pose.enu.z", "vel.enu.z", "alt.agl", "alt.amsl", "vel.enu.x"}) {
						const auto v = w.Scalar(f, now);
						track << "," << (v ? Protocol::FormatNumber(std::round(*v * 1000) / 1000) : std::string("-"));
					}
					track << "," << w.SelectedSource("alt.amsl") << "," << Protocol::FormatNumber(std::round(robot.sim.vel[0] * 1000) / 1000) << "\n";
				}
				if (all) {
					r.done = r.failed.empty();
					break;
				}
			}
			r.time = team.Time();
			for (const auto& e : robot.ctl->TaskLog()) {
				if (e.event.behaviour) continue;
				if (e.event.state == Task::TaskState::FAILED) {
					std::ostringstream f;
					f << std::round(e.t * 10) / 10 << " s: " << e.event.task_id << " " << Task::FailReasonName(e.event.reason);
					r.failures.push_back(f.str());
				}
				if (e.event.state == Task::TaskState::STARTED || e.event.state == Task::TaskState::IN_PROGRESS)
					if (e.event.task_id.find('.') != std::string::npos && std::count(e.event.task_id.begin(), e.event.task_id.end(), '.') == 1) ++r.attempts;
			}
			r.mean_dev = dev_n ? dev_sum / static_cast<double>(dev_n) : 0.0;
			for (auto& s : r.segments)
				if (s.samples) s.mean_lateral /= s.samples;
			if (auto m = w.Raw("totem.matched"); m && std::holds_alternative<double>(m->value)) r.matched = std::get<double>(m->value);
			if (auto m = w.Raw("totem.rejected"); m && std::holds_alternative<double>(m->value)) r.rejected = std::get<double>(m->value);
			r.gnss_error_end = std::hypot(spec.quad.gps_bias[0] + spec.quad.gps_drift[0] * r.time, spec.quad.gps_bias[1] + spec.quad.gps_drift[1] * r.time);
			return r;
		}

		std::string FlightJson(const FlightResult& r) {
			JsonOut o;
			o.Begin('{').Key("done").Bool(r.done).Key("failed").Str(r.failed).Key("time_s").Num(std::round(r.time * 100) / 100);
			o.Key("max_dev_m").Num(std::round(r.max_dev * 1000) / 1000).Key("mean_dev_m").Num(std::round(r.mean_dev * 1000) / 1000);
			o.Key("matched").Num(r.matched).Key("rejected").Num(r.rejected).Key("gnss_error_end_m").Num(std::round(r.gnss_error_end * 1000) / 1000);
			o.Key("last_leaf").Str(r.last_leaf).Key("attempts").Num(r.attempts).Key("failures").Begin('[');
			for (const auto& f : r.failures) o.Str(f);
			o.End(']').Key("residual_m").Begin('{');
			for (const auto& [id, v] : r.residual) o.Key(id).Num(std::round(v * 1000) / 1000);
			o.End('}').Key("segments").Begin('[');
			for (const auto& s : r.segments)
				o.Begin('{').Key("totem").Str(s.totem).Key("mean_lateral_m").Num(std::round(s.mean_lateral * 1000) / 1000).Key("max_abs_lateral_m")
				    .Num(std::round(s.max_abs_lateral * 1000) / 1000).Key("samples").Num(s.samples).End('}');
			o.End(']').End('}');
			return o.Text();
		}
	}
}
