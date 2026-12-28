// Step 4: the MRS task (spec 19 §5). One T_S per mission, flown whole by one robot: an Acquire
// leaf (GNSS fly-to to the start), then one leg per curve piece. A totem leg steers the drone's
// position relative to its totem (`totem.<id>.rel.enu`, spec 19 §6) to the piece's end:
//   x_set = pose.enu.x + (r_end.x - totem.<id>.rel.enu.x)
// so the path follows the totem whatever frame pose.enu is in. Gaps are ordinary ENU legs.
#include <cmath>
#include <set>
#include <sstream>

#include "mrs/protocol/Parser.h"
#include "mrs/protocol/Writer.h"
#include "mrs/totem/Totem.h"

namespace MRS {
	namespace Totems {
		namespace {
			using Protocol::Field;
			using Protocol::FieldType;
			using Protocol::Record;

			Record Parse(const std::string& text) {
				auto parsed = Protocol::Parse(text);
				if (!parsed.Ok()) throw JsonError("internal: generated text does not parse: " + parsed.error->message + "\n" + text);
				return parsed.document.records.at(0);
			}

			std::string N(double v) {
				const double r = std::round(v * 1000.0) / 1000.0;  // mm
				return Protocol::FormatNumber(std::fabs(r) < 5e-4 ? 0.0 : r);
			}

			std::string F(double v, int digits = 3) {
				std::ostringstream o;
				o.setf(std::ios::fixed);
				o.precision(digits);
				o << v;
				return o.str();
			}

			struct Builder {
				const TaskOptions& o;
				std::vector<Record> leaves;
				std::string Prev() const { return o.id + "." + std::to_string(leaves.size()); }

				std::string Airborne() const { return "C_1: C_? ?_1/\n?_1: airborne T/\nC_2: C_N/\n"; }

				void Acquire(const Vec3& p) {
					leaves.push_back(Parse("T: T_A 0 1 0 C_1 C_2 A_1/\nC_1: C_P3 " + N(p[0]) + " " + N(p[1]) + " " + N(p[2]) + " " + N(o.tol_xy) + " " +
					                       N(o.tol_z) + " 0 -1/\nC_2: C_N/\nA_1: A_N/\n"));
				}

				// The base task and until condition of a leg towards `end`, relative to `totem`
				// (empty: ENU), at height z.
				std::string Until(const std::string& totem, const Vec3& end) const {
					if (totem.empty())
						return "C_3: C_P3 " + N(end[0]) + " " + N(end[1]) + " " + N(end[2]) + " " + N(o.tol_xy) + " " + N(o.tol_z) + " 0 -1/\n";
					const std::string f = "totem." + totem + ".rel.enu.";
					return "C_3: C_L 1 C_1..3/\nC_1: C_m " + f + "x eq " + N(end[0]) + " " + N(o.tol_xy) + "/\nC_2: C_m " + f + "y eq " + N(end[1]) + " " +
					       N(o.tol_xy) + "/\nC_3: C_m pose.enu.z eq " + N(end[2]) + " " + N(o.tol_z) + "/\n";
				}
				std::string Base(const std::string& totem, const Vec3& end, double z, double yaw) const {
					std::string xy;
					if (totem.empty()) {
						xy = "A_1: A_PXY " + N(end[0]) + " " + N(end[1]) + "/\n";
					} else {
						const std::string f = "totem." + totem + ".rel.enu.";
						xy = "A_1: A_FN A_PXY F_1 F_2/\nF_1: F_L 2 1 -1 " + N(end[0]) + " pose.enu.x " + f + "x/\nF_2: F_L 2 1 -1 " + N(end[1]) + " pose.enu.y " + f +
						     "y/\n";
					}
					return "T_1: T_P 0 1 0 C_1 C_2 A_1..2/\nC_1: C_N/\nC_2: C_N/\nA_1: A_MAP any A_1 any A_2/\n" + xy + "A_2: A_PZY " + N(z) + " " + N(yaw) +
					       "/\nA_2: A_N/\n";
				}

				// A leg: hold the setpoint until the end is reached (spec 11 §3.2 shape).
				void Leg(const std::string& totem, const Vec3& end, double z, double yaw) {
					const std::string prev = Prev();
					leaves.push_back(Parse("T: T_B 0 1 0 C_1 C_2 C_3 R_1 T_1/\n" + Airborne() + Until(totem, end) + "R_1: R_K " + prev + "/\n" + Base(totem, end, z, yaw)));
				}

				// A hold at the end of a leg: the same setpoint for `d` seconds.
				void Hold(const std::string& totem, const Vec3& end, double z, double yaw, double d) {
					const std::string prev = Prev();
					leaves.push_back(Parse("T: T_B 0 1 0 C_1 C_2 C_3 R_1 T_1/\n" + Airborne() + "C_3: C_W " + N(d) + "/\nR_1: R_K " + prev + "/\n" + Base(totem, end, z, yaw)));
				}

				void Atomic(const std::string& actions) {
					const std::string prev = Prev();
					leaves.push_back(Parse("T: T_A 0 1 0 C_1 C_2 R_1 A_1..2/\n" + Airborne() + "R_1: R_K " + prev + "/\n" + actions + "A_2: A_N/\n"));
				}
			};
		}

		TaskResult BuildTask(const Curve& c, const Overlay& ov, const SensorProfile& p, const TaskOptions& o) {
			TaskResult res;
			if (o.frame == Frame::TOTEM) res.failures = CheckCurve(c, ov, p, o.curve);
			if (!res.failures.empty() && !o.force) return res;
			if (c.segments.empty() || c.path.size() < 2) {
				res.failures.push_back({-1, "coverage", "", "the curve is empty"});
				return res;
			}
			// Actions at the mission's waypoints, by their distance along the path.
			std::vector<std::pair<double, const Waypoint*>> stops;
			{
				double s = 0;
				for (std::size_t k = 0; k < c.path.size(); ++k) {
					if (k > 0) s += std::hypot(c.path[k].enu[0] - c.path[k - 1].enu[0], c.path[k].enu[1] - c.path[k - 1].enu[1]);
					if (!c.path[k].actions.empty()) stops.push_back({s, &c.path[k]});
				}
			}
			Builder b{o, {}};
			const Vec3 start = c.path.front().enu;
			b.Acquire(start);
			std::set<std::string> used;
			bool landed = false;
			auto do_actions = [&](double s, const std::string& totem, const Vec3& r, double z, double yaw) {
				for (const auto& [at, w] : stops) {
					if (std::fabs(at - s) > 1e-6) continue;
					for (const auto& a : w->actions) {
						if (a.type == "hold") b.Hold(totem, r, z, yaw, a.value);
						else if (a.type == "photo") b.Atomic("A_1: A_CAM " + N(std::max(1.0, a.value)) + " 0/\n");
						else if (a.type == "land") {
							b.Atomic("A_1: A_LD 1 0/\n");
							landed = true;
						}
					}
				}
			};
			do_actions(0.0, "", start, start[2], 0.0);
			Vec3 last_abs = start;
			for (std::size_t i = 0; i < c.segments.size(); ++i) {
				const Segment& g = c.segments[i];
				const bool totem = o.frame == Frame::TOTEM && !g.Gap();
				const Vec3 t = g.Gap() ? Vec3{0, 0, 0} : ov.Find(g.totem) ? ov.Find(g.totem)->enu : throw JsonError("totem " + g.totem + " is not in the overlay");
				const std::size_t first_leaf = b.leaves.size() + 1;
				for (std::size_t k = 1; k < g.points.size(); ++k) {
					const Vec3 abs{t[0] + g.points[k].r[0], t[1] + g.points[k].r[1], t[2] + g.points[k].r[2]};
					if (std::hypot(abs[0] - last_abs[0], abs[1] - last_abs[1]) < 1e-6) continue;
					const double yaw = std::atan2(abs[1] - last_abs[1], abs[0] - last_abs[0]);
					const Vec3 target = totem ? g.points[k].r : abs;
					b.Leg(totem ? g.totem : std::string(), target, abs[2], yaw);
					do_actions(g.points[k].s, totem ? g.totem : std::string(), target, abs[2], yaw);
					last_abs = abs;
				}
				if (totem) used.insert(g.totem);
				std::ostringstream note;
				note << "segment " << i + 1 << ": ";
				if (g.Gap()) note << "gap (ENU legs)";
				else {
					const Totem* tt = ov.Find(g.totem);
					note << "totem " << g.totem << " (" << (tt ? tt->source_id + ", " + tt->type : std::string("?")) << ")";
				}
				note << ", s " << F(g.s0) << " to " << F(g.s1) << " m, leaves " << first_leaf << ".." << b.leaves.size();
				if (!g.Gap()) note << ", far end " << F(g.far_distance, 2) << " m";
				res.notes.push_back(note.str());
			}
			(void)landed;
			Record root;
			root.kind = 'T';
			root.code = "T_S";
			root.fields = {Field::MakeText(FieldType::TaskId, o.id), Field::MakeNum(o.priority), Field::MakeInt(0)};
			const Record null = Parse("C: C_N/\n");
			for (int k = 0; k < 2; ++k) {
				root.fields.push_back(Field::MakeRef(root.children.size()));
				root.children.push_back(null);
			}
			for (auto& l : b.leaves) {
				root.fields.push_back(Field::MakeRef(root.children.size()));
				root.children.push_back(std::move(l));
			}
			// Round-trip through the parser: the task must be valid MRS.
			res.task = Parse(Protocol::Write(root));
			res.totems.assign(used.begin(), used.end());
			res.ok = res.failures.empty();
			return res;
		}
	}
}
