// Step 3: the totem curve (spec 19 §4). The path is cut where the nearest totem changes
// (the Voronoi diagram of the totems), each piece is stored relative to its totem, and the
// research note's rules (range, view, overlap, ambiguity, minimum length) decide whether a
// totem may be used; a totem that fails is excluded for that stretch and the cut is redone.
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>

#include "mrs/totem/Totem.h"

namespace MRS {
	namespace Totems {
		namespace {
			constexpr double kPi = 3.14159265358979323846;
			constexpr double kEps = 1e-9;
			constexpr std::size_t kGap = std::numeric_limits<std::size_t>::max();

			std::string F(double v, int digits = 3) {
				std::ostringstream o;
				o.setf(std::ios::fixed);
				o.precision(digits);
				o << v;
				return o.str();
			}

			double Wrap(double a) {
				while (a > kPi) a -= 2 * kPi;
				while (a <= -kPi) a += 2 * kPi;
				return a;
			}

			// The mission path as a function of the horizontal distance s.
			struct Path {
				std::vector<Waypoint> w;
				std::vector<double> s;  // at each waypoint

				explicit Path(const std::vector<Waypoint>& wps) : w(wps) {
					s.push_back(0.0);
					for (std::size_t k = 1; k < w.size(); ++k)
						s.push_back(s.back() + std::hypot(w[k].enu[0] - w[k - 1].enu[0], w[k].enu[1] - w[k - 1].enu[1]));
				}
				double Length() const { return s.back(); }
				// Index of the leg (k -> k+1) that holds s; at a vertex, the leg after it.
				std::size_t Leg(double at) const {
					for (std::size_t k = 0; k + 1 < w.size(); ++k)
						if (at < s[k + 1] - kEps) return k;
					return w.size() - 2;
				}
				Vec3 At(double at) const {
					const std::size_t k = Leg(at);
					const double len = s[k + 1] - s[k];
					const double u = len > kEps ? std::clamp((at - s[k]) / len, 0.0, 1.0) : 0.0;
					Vec3 p;
					for (int i = 0; i < 3; ++i) p[i] = w[k].enu[i] + u * (w[k + 1].enu[i] - w[k].enu[i]);
					return p;
				}
				double Heading(double at) const {  // ENU yaw of travel
					const std::size_t k = Leg(at);
					return std::atan2(w[k + 1].enu[1] - w[k].enu[1], w[k + 1].enu[0] - w[k].enu[0]);
				}
				double Speed(double at) const { return w[Leg(at) + 1].speed; }
			};

			struct Excl {
				std::size_t totem;
				double s0, s1;
			};

			struct Rules {
				const Path& path;
				const Overlay& ov;
				const SensorProfile& p;
				const CurveOptions& o;

				double Gate(const Totem& t) const {
					return o.gate_k * std::sqrt(t.sigma_h * t.sigma_h + p.sigma_m * p.sigma_m + o.sigma_nav * o.sigma_nav);
				}
				double Window(double speed) const { return speed * (p.confirm_s + p.latency_s); }

				bool InRange(const Totem& t, double at) const {
					const Vec3 q = path.At(at);
					return std::hypot(t.enu[0] - q[0], t.enu[1] - q[1], t.enu[2] - q[2]) <= p.RangeFor(t) + 1e-9;
				}
				bool InView(const Totem& t, double at) const {
					const Vec3 q = path.At(at);
					const double dx = t.enu[0] - q[0], dy = t.enu[1] - q[1], dz = t.enu[2] - q[2];
					const double dh = std::hypot(dx, dy);
					const double el = std::atan2(dz, dh);
					double lo = p.el_min, hi = p.el_max;
					auto it = t.detectable_by.find(p.sensor_type);
					if (it != t.detectable_by.end()) {
						lo = std::max(lo, it->second.el_min);
						hi = std::min(hi, it->second.el_max);
					}
					if (el < lo - 1e-9 || el > hi + 1e-9) return false;
					if (dh > 1e-6 && p.azimuth_fov < 2 * kPi - 1e-9)
						if (std::fabs(Wrap(std::atan2(dy, dx) - path.Heading(at))) > p.azimuth_fov / 2 + 1e-9) return false;
					return true;
				}
				bool Visible(const Totem& t, double at) const { return InRange(t, at) && InView(t, at); }

				// Samples of [a, b], ends included, no more than view_step apart.
				std::vector<double> Samples(double a, double b) const {
					std::vector<double> out{a};
					const int n = std::max(1, static_cast<int>(std::ceil((b - a) / std::max(0.05, o.view_step))));
					for (int k = 1; k <= n; ++k) out.push_back(a + (b - a) * k / n);
					return out;
				}
				// The first stretch of [a, b] where `ok` is false, refined by bisection; false when none.
				template <typename Ok>
				bool FailingRun(double a, double b, Ok ok, double& f0, double& f1) const {
					const auto at = Samples(a, b);
					std::size_t i = 0;
					while (i < at.size() && ok(at[i])) ++i;
					if (i == at.size()) return false;
					std::size_t j = i;
					while (j + 1 < at.size() && !ok(at[j + 1])) ++j;
					auto edge = [&](double good, double bad) {
						for (int k = 0; k < 40; ++k) {
							const double m = (good + bad) / 2;
							(ok(m) ? good : bad) = m;
						}
						return bad;
					};
					f0 = i == 0 ? a : edge(at[i - 1], at[i]);
					f1 = j + 1 == at.size() ? b : edge(at[j + 1], at[j]);
					return true;
				}
			};

			const Totem& TotemAt(const Overlay& ov, const std::string& id) {
				const Totem* t = ov.Find(id);
				if (!t) throw JsonError("totem " + id + " is not in the overlay");
				return *t;
			}

			// All rule failures of the segments, in path order. With `adjust`, an overlap that a
			// slower speed would fix sets that speed in `limits` and is not a failure.
			std::vector<Failure> Check(const Rules& R, const std::vector<Segment>& segs, bool adjust,
			                           std::map<std::pair<std::string, std::string>, double>* limits, bool* adjusted, bool first_only) {
				std::vector<Failure> out;
				auto add = [&](Failure f) {
					out.push_back(std::move(f));
					return first_only;
				};
				for (std::size_t i = 0; i < segs.size(); ++i) {
					const Segment& g = segs[i];
					if (g.Gap()) continue;
					const Totem& t = TotemAt(R.ov, g.totem);
					const int si = static_cast<int>(i);
					if (!R.p.Recognizes(t))
						if (add({si, "type", t.id, "sensor " + R.p.name + " does not recognize type " + t.type})) return out;
					// Range: the largest distance is at a point of the segment (straight legs).
					for (const auto& cp : g.points) {
						if (!R.InRange(t, cp.s)) {
							const Vec3 q = R.path.At(cp.s);
							const double d = std::hypot(t.enu[0] - q[0], t.enu[1] - q[1], t.enu[2] - q[2]);
							Failure f{si, "range", t.id, "at s " + F(cp.s) + " m the totem is " + F(d, 2) + " m away, range " + F(R.p.RangeFor(t), 1) + " m"};
							R.FailingRun(g.s0, g.s1, [&](double x) { return R.InRange(t, x); }, f.s0, f.s1);
							if (add(f)) return out;
							break;
						}
					}
					{
						double f0 = 0, f1 = 0;
						if (R.FailingRun(g.s0, g.s1, [&](double x) { return R.InView(t, x); }, f0, f1)) {
							Failure f{si, "view", t.id, "out of the field of view from s " + F(f0) + " to " + F(f1) + " m"};
							f.s0 = f0;
							f.s1 = f1;
							if (add(f)) return out;
						}
					}
					if (!R.p.id_capable && t.nearest_same_type >= 0 && t.nearest_same_type <= 2 * R.Gate(t))
						if (add({si, "ambiguity", t.id,
						         "nearest " + t.type + " is " + F(t.nearest_same_type, 1) + " m away, needs more than " + F(2 * R.Gate(t), 1) +
						             " m (2 x gate) or a sensor that reports ids"}))
							return out;
					// Minimum length: longer than the overlap windows reaching into it.
					const double lin = i > 0 && !segs[i - 1].Gap() ? R.Window(std::min(g.speed, segs[i - 1].speed)) / 2 : 0.0;
					const double lout = i + 1 < segs.size() && !segs[i + 1].Gap() ? R.Window(std::min(g.speed, segs[i + 1].speed)) / 2 : 0.0;
					if (g.s1 - g.s0 < lin + lout - 1e-9)
						if (add({si, "min_length", t.id, "segment is " + F(g.s1 - g.s0, 2) + " m, overlaps need " + F(lin + lout, 2) + " m"})) return out;
				}
				// Overlap at each switch between two totems.
				for (std::size_t i = 0; i + 1 < segs.size(); ++i) {
					const Segment& a = segs[i];
					const Segment& b = segs[i + 1];
					if (a.Gap() || b.Gap()) continue;
					const Totem& ta = TotemAt(R.ov, a.totem);
					const Totem& tb = TotemAt(R.ov, b.totem);
					const double sb = a.s1, v = std::min(a.speed, b.speed), half = R.Window(v) / 2;
					bool ok = true;
					for (double at : R.Samples(std::max(0.0, sb - half), std::min(R.path.Length(), sb + half)))
						if (!R.Visible(ta, at) || !R.Visible(tb, at)) ok = false;
					if (ok) continue;
					// The window both are seen in, around the breakpoint.
					const double step = std::max(0.05, R.o.view_step / 4);
					double lo = sb, hi = sb;
					const bool both = R.Visible(ta, sb) && R.Visible(tb, sb);
					if (both) {
						while (lo - step >= 0 && R.Visible(ta, lo - step) && R.Visible(tb, lo - step)) lo -= step;
						while (hi + step <= R.path.Length() && R.Visible(ta, hi + step) && R.Visible(tb, hi + step)) hi += step;
					}
					const double around = 2 * std::min(sb - lo, hi - sb);
					const double vmax = both ? around / (R.p.confirm_s + R.p.latency_s) : 0.0;
					const double vnew = std::floor(vmax * 100) / 100;
					const bool lower = limits && (!limits->count({ta.id, tb.id}) || limits->at({ta.id, tb.id}) > vnew + 1e-9);
					if (adjust && vnew >= R.o.min_speed && lower) {
						(*limits)[{ta.id, tb.id}] = vnew;
						if (adjusted) *adjusted = true;
						if (first_only) return out;
						continue;
					}
					if (add({static_cast<int>(i + 1), "overlap", tb.id,
					         "switch " + ta.id + " -> " + tb.id + " at s " + F(sb) + " m: both seen over " + F(around, 2) + " m, needs " + F(2 * half, 2) +
					             " m at " + F(v, 2) + " m/s"}))
						return out;
				}
				return out;
			}

			std::vector<Segment> Assign(const Path& path, const Overlay& ov, const std::vector<std::size_t>& cands, const std::vector<Excl>& excl,
			                            const Rules& R, const std::map<std::pair<std::string, std::string>, double>& limits) {
				std::vector<double> cuts(path.s.begin(), path.s.end());
				for (const auto& e : excl)
					for (double c : {e.s0, e.s1})
						if (c > 0 && c < path.Length()) cuts.push_back(c);
				std::sort(cuts.begin(), cuts.end());
				cuts.erase(std::unique(cuts.begin(), cuts.end(), [](double a, double b) { return std::fabs(a - b) < 1e-9; }), cuts.end());
				struct Piece {
					std::size_t totem;
					double s0, s1;
				};
				std::vector<Piece> pieces;
				for (std::size_t k = 0; k + 1 < cuts.size(); ++k) {
					const double a = cuts[k], b = cuts[k + 1];
					if (b - a < 1e-9) continue;
					const double mid = (a + b) / 2;
					std::vector<std::size_t> allowed;
					for (std::size_t c : cands) {
						bool out = false;
						for (const auto& e : excl)
							if (e.totem == c && mid > e.s0 && mid < e.s1) out = true;
						if (!out) allowed.push_back(c);
					}
					if (allowed.empty()) {
						pieces.push_back({kGap, a, b});
						continue;
					}
					std::vector<Vec3> pos;
					for (std::size_t c : allowed) pos.push_back(ov.totems[c].enu);
					const auto lp = LegPieces(path.At(a), path.At(b), pos);
					for (std::size_t q = 0; q < lp.size(); ++q) {
						const double u0 = lp[q].first, u1 = q + 1 < lp.size() ? lp[q + 1].first : 1.0;
						pieces.push_back({allowed[lp[q].second], a + u0 * (b - a), a + u1 * (b - a)});
					}
				}
				// Merge neighbours with the same totem.
				std::vector<Piece> merged;
				for (const auto& p : pieces) {
					if (!merged.empty() && merged.back().totem == p.totem) merged.back().s1 = p.s1;
					else merged.push_back(p);
				}
				std::vector<Segment> segs;
				for (const auto& p : merged) {
					Segment g;
					g.totem = p.totem == kGap ? std::string() : ov.totems[p.totem].id;
					g.s0 = p.s0;
					g.s1 = p.s1;
					std::vector<double> at{p.s0};
					for (double s : path.s)
						if (s > p.s0 + 1e-9 && s < p.s1 - 1e-9) at.push_back(s);
					at.push_back(p.s1);
					g.speed = std::numeric_limits<double>::infinity();
					for (std::size_t k = 0; k + 1 < at.size(); ++k) g.speed = std::min(g.speed, path.Speed((at[k] + at[k + 1]) / 2));
					for (double s : at) {
						const Vec3 q = path.At(s);
						CurvePoint cp;
						cp.s = s;
						if (g.Gap()) cp.r = q;
						else {
							const Vec3& t = ov.totems[p.totem].enu;
							cp.r = {q[0] - t[0], q[1] - t[1], q[2] - t[2]};
							g.far_distance = std::max(g.far_distance, std::hypot(cp.r[0], cp.r[1], cp.r[2]));
						}
						g.points.push_back(cp);
					}
					segs.push_back(g);
				}
				// Speed limits found by the overlap rule, then the look-ahead points.
				for (std::size_t i = 0; i + 1 < segs.size(); ++i) {
					auto it = limits.find({segs[i].totem, segs[i + 1].totem});
					if (it != limits.end()) {
						segs[i].speed = std::min(segs[i].speed, it->second);
						segs[i + 1].speed = std::min(segs[i + 1].speed, it->second);
					}
				}
				for (std::size_t i = 0; i < segs.size(); ++i) {
					const bool next = i + 1 < segs.size() && !segs[i + 1].Gap();
					segs[i].look_ahead_s = next ? std::max(segs[i].s0, segs[i].s1 - R.Window(std::min(segs[i].speed, segs[i + 1].speed)) / 2) : segs[i].s1;
				}
				return segs;
			}

			void WriteFailure(JsonOut& o, const Failure& f) {
				o.Begin('{').Key("segment").Num(f.segment).Key("rule").Str(f.rule).Key("totem").Str(f.totem).Key("detail").Str(f.detail);
				if (f.s0 >= 0) o.Key("s0").Num(f.s0).Key("s1").Num(f.s1);
				o.End('}');
			}
		}

		std::vector<std::pair<double, std::size_t>> LegPieces(const Vec3& a, const Vec3& b, const std::vector<Vec3>& T) {
			std::vector<std::pair<double, std::size_t>> out;
			if (T.empty()) return out;
			const double ex = b[0] - a[0], ey = b[1] - a[1];
			auto d2 = [&](std::size_t j, double u) {
				const double x = a[0] + u * ex - T[j][0], y = a[1] + u * ey - T[j][1];
				return x * x + y * y;
			};
			std::size_t cur = 0;
			for (std::size_t j = 1; j < T.size(); ++j) {
				const double dj = d2(j, 0), dc = d2(cur, 0);
				if (dj < dc - 1e-9 || (std::fabs(dj - dc) <= 1e-9 && d2(j, 1e-6) < d2(cur, 1e-6))) cur = j;
			}
			double u = 0.0;
			out.push_back({0.0, cur});
			while (true) {
				double best = 1.0, bestd = 0.0;
				std::size_t next = kGap;
				for (std::size_t j = 0; j < T.size(); ++j) {
					if (j == cur) continue;
					const double dx = T[j][0] - T[cur][0], dy = T[j][1] - T[cur][1];
					const double d = ex * dx + ey * dy;
					if (d <= 1e-12) continue;  // parallel, or moving away from j
					const double num = 0.5 * ((T[j][0] * T[j][0] + T[j][1] * T[j][1]) - (T[cur][0] * T[cur][0] + T[cur][1] * T[cur][1])) - (a[0] * dx + a[1] * dy);
					const double ub = num / d;
					if (ub <= u + 1e-12) continue;
					if (ub < best - 1e-12 || (std::fabs(ub - best) <= 1e-12 && d > bestd)) {
						best = ub;
						bestd = d;
						next = j;
					}
				}
				if (next == kGap || best >= 1.0 - 1e-12) break;
				u = best;
				cur = next;
				out.push_back({u, cur});
			}
			return out;
		}

		double Curve::GapLength() const {
			double g = 0;
			for (const auto& s : segments)
				if (s.Gap()) g += s.s1 - s.s0;
			return g;
		}

		Curve BuildCurve(const Mission& m, const Overlay& ov, const SensorProfile& p, const CurveOptions& o) {
			const Path path(m.waypoints);
			if (path.w.size() < 2 || path.Length() < kEps) throw JsonError("the mission path has no horizontal length");
			Curve c;
			c.mission_source = m.source;
			c.sensor = p.name;
			c.ref = m.ref;
			c.length = path.Length();
			c.path = m.waypoints;
			std::vector<std::size_t> cands;
			for (std::size_t k = 0; k < ov.totems.size(); ++k) {
				const Totem& t = ov.totems[k];
				if (!p.Recognizes(t)) continue;
				if (o.drop_stale && t.stale) {
					c.warnings.push_back(t.id + " is stale and not used");
					continue;
				}
				cands.push_back(k);
			}
			if (cands.empty()) c.warnings.push_back("no totem in the overlay is detectable by " + p.name);
			const Rules R{path, ov, p, o};
			std::vector<Excl> excl;
			std::map<std::pair<std::string, std::string>, double> limits;
			std::vector<Segment> segs;
			int iter = 0;
			for (; iter < o.max_iterations; ++iter) {
				segs = Assign(path, ov, cands, excl, R, limits);
				bool adjusted = false;
				const auto fails = Check(R, segs, true, &limits, &adjusted, true);
				if (adjusted) continue;
				if (fails.empty()) break;
				const Failure& f = fails.front();
				c.resolved.push_back(f);
				const Segment& g = segs[static_cast<std::size_t>(f.segment)];
				// Exclude the totem where the rule fails: the failing stretch, else the segment.
				const bool part = f.s0 >= 0 && f.s1 > f.s0 + 1e-6 && (f.s0 > g.s0 + 1e-6 || f.s1 < g.s1 - 1e-6);
				const double e0 = part ? f.s0 : g.s0, e1 = part ? f.s1 : g.s1;
				for (std::size_t k = 0; k < ov.totems.size(); ++k)
					if (ov.totems[k].id == f.totem) excl.push_back({k, e0 - 1e-9, e1 + 1e-9});
			}
			if (iter >= o.max_iterations) c.warnings.push_back("stopped after " + std::to_string(o.max_iterations) + " iterations; the curve may break a rule");
			for (const auto& [pair, v] : limits)
				c.warnings.push_back("switch " + pair.first + " -> " + pair.second + " slowed to " + F(v, 2) + " m/s for the overlap rule");
			c.segments = segs;
			for (std::size_t i = 0; i + 1 < segs.size(); ++i) c.breakpoints.push_back(segs[i].s1);
			for (const auto& g : segs)
				if (g.Gap()) c.warnings.push_back("gap of " + F(g.s1 - g.s0, 2) + " m without a usable totem at s " + F(g.s0) + " m");
			return c;
		}

		std::vector<Failure> CheckCurve(const Curve& c, const Overlay& ov, const SensorProfile& p, const CurveOptions& o) {
			const Path path(c.path);
			const Rules R{path, ov, p, o};
			auto out = Check(R, c.segments, false, nullptr, nullptr, false);
			// Coast: a gap must be flown within the sensor's longest time without an observation.
			for (std::size_t i = 0; i < c.segments.size(); ++i) {
				const Segment& g = c.segments[i];
				if (!g.Gap() || i == 0) continue;  // a gap at the start is flown by Acquire on GNSS
				const double t = (g.s1 - g.s0) / std::max(0.1, g.speed);
				if (t > p.max_coast_s)
					out.push_back({static_cast<int>(i), "coast", "", "gap of " + F(g.s1 - g.s0, 2) + " m takes " + F(t, 1) + " s, limit " + F(p.max_coast_s, 1) + " s"});
			}
			if (c.segments.empty() || std::all_of(c.segments.begin(), c.segments.end(), [](const Segment& g) { return g.Gap(); }))
				out.push_back({-1, "coverage", "", "no segment has a usable totem"});
			return out;
		}

		std::vector<Vec3> CurveToPath(const Curve& c, const Overlay& ov) {
			std::vector<Vec3> out;
			for (const auto& g : c.segments) {
				const Vec3 t = g.Gap() ? Vec3{0, 0, 0} : TotemAt(ov, g.totem).enu;
				for (const auto& cp : g.points) out.push_back({t[0] + cp.r[0], t[1] + cp.r[1], t[2] + cp.r[2]});
			}
			return out;
		}

		std::string CurveJson(const Curve& c) {
			JsonOut o;
			o.Begin('{').Key("format").Str("mrs_totem.curve").Key("mission_source").Str(c.mission_source).Key("sensor").Str(c.sensor);
			o.Key("reference").Begin('{').Key("lat0").Num(c.ref.lat0).Key("lon0").Num(c.ref.lon0).Key("alt0").Num(c.ref.alt0).End('}');
			o.Key("frame").Str("ENU offsets from the totem in metres (east, north, up); gaps: absolute ENU");
			o.Key("length").Num(c.length).Key("gap_length").Num(c.GapLength());
			o.Key("breakpoints").Begin('[');
			for (double b : c.breakpoints) o.Num(b);
			o.End(']').Key("warnings").Begin('[');
			for (const auto& w : c.warnings) o.Str(w);
			o.End(']').Key("resolved").Begin('[');
			for (const auto& f : c.resolved) WriteFailure(o, f);
			o.End(']').Key("segments").Begin('[');
			for (std::size_t i = 0; i < c.segments.size(); ++i) {
				const Segment& g = c.segments[i];
				o.Begin('{').Key("index").Num(static_cast<double>(i + 1)).Key("totem");
				if (g.Gap()) o.Null();
				else o.Str(g.totem);
				o.Key("s0").Num(g.s0).Key("s1").Num(g.s1).Key("speed").Num(g.speed).Key("look_ahead_s").Num(g.look_ahead_s);
				o.Key("far_distance").Num(g.far_distance).Key("points").Begin('[');
				for (const auto& cp : g.points) o.Begin('{').Key("s").Num(cp.s).Key(g.Gap() ? "p" : "r").Vec(cp.r).End('}');
				o.End(']').End('}');
			}
			o.End(']').Key("path").Begin('[');
			for (const auto& w : c.path) {
				o.Begin('{').Key("lat").Num(w.lat).Key("lon").Num(w.lon).Key("h").Num(w.h).Key("enu").Vec(w.enu).Key("speed").Num(w.speed);
				o.Key("actions").Begin('[');
				for (const auto& a : w.actions) o.Begin('{').Key("type").Str(a.type).Key("value").Num(a.value).End('}');
				o.End(']').End('}');
			}
			o.End(']').End('}');
			return o.Text();
		}

		Curve ParseCurveJson(const std::string& text) {
			const Json j = Generators::ParseJson(text);
			if (j.String("format", "") != "mrs_totem.curve") throw JsonError("not a mrs_totem curve file");
			Curve c;
			c.mission_source = j.String("mission_source", "");
			c.sensor = j.String("sensor", "");
			const Json& r = j.At("reference");
			c.ref = {r.Number("lat0", 0), r.Number("lon0", 0), r.Number("alt0", 0)};
			c.length = j.Number("length", 0);
			for (const auto& b : j.At("breakpoints").items) c.breakpoints.push_back(b.n);
			for (const auto& w : j.At("warnings").items) c.warnings.push_back(w.s);
			auto vec = [](const Json& v) { return Vec3{v.items.at(0).n, v.items.at(1).n, v.items.at(2).n}; };
			for (const auto& s : j.At("segments").items) {
				Segment g;
				if (s.At("totem").type == Json::Type::String) g.totem = s.At("totem").s;
				g.s0 = s.Number("s0", 0);
				g.s1 = s.Number("s1", 0);
				g.speed = s.Number("speed", 5);
				g.look_ahead_s = s.Number("look_ahead_s", g.s1);
				g.far_distance = s.Number("far_distance", 0);
				for (const auto& p : s.At("points").items) g.points.push_back({p.Number("s", 0), vec(p.Has("r") ? p.At("r") : p.At("p"))});
				c.segments.push_back(g);
			}
			for (const auto& w : j.At("path").items) {
				Waypoint p;
				p.lat = w.Number("lat", 0);
				p.lon = w.Number("lon", 0);
				p.h = w.Number("h", 0);
				p.enu = vec(w.At("enu"));
				p.speed = w.Number("speed", 5);
				for (const auto& a : w.At("actions").items) p.actions.push_back({a.String("type", ""), a.Number("value", 0)});
				c.path.push_back(p);
			}
			return c;
		}

		std::string FailuresJson(const std::vector<Failure>& f, const std::string& sensor) {
			JsonOut o;
			o.Begin('{').Key("format").Str("mrs_totem.refusal").Key("sensor").Str(sensor).Key("failures").Begin('[');
			for (const auto& x : f) WriteFailure(o, x);
			o.End(']').End('}');
			return o.Text();
		}
	}
}
