// The TotemProcessor (spec 19 §6.2).
#include "mrs/world/Totems.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>
#include <variant>

#include "mrs/world/Worldview.h"

namespace MRS {
	namespace Environment {
		std::vector<TotemMapEntry> ParseTotemCsv(const std::string& text) {
			std::vector<TotemMapEntry> out;
			std::stringstream in(text);
			std::string line;
			int n = 0;
			while (std::getline(in, line)) {
				++n;
				if (!line.empty() && line.back() == '\r') line.pop_back();
				if (line.empty() || line[0] == '#' || line.rfind("id,", 0) == 0) continue;
				std::stringstream ls(line);
				std::vector<std::string> cell;
				std::string c;
				while (std::getline(ls, c, ',')) cell.push_back(c);
				if (cell.size() < 5) throw std::runtime_error("totem map line " + std::to_string(n) + ": expected id,type,x,y,z[,sigma_h]");
				TotemMapEntry e;
				e.id = cell[0];
				e.type = cell[1];
				e.x = std::stod(cell[2]);
				e.y = std::stod(cell[3]);
				e.z = std::stod(cell[4]);
				if (cell.size() > 5) e.sigma_h = std::stod(cell[5]);
				out.push_back(e);
			}
			return out;
		}

		namespace {
			struct V3 {
				double x = 0, y = 0, z = 0;
			};

			class TotemProcessor : public IViewProcessor {
			public:
				explicit TotemProcessor(const TotemConfig& c) : c_(c) {}
				std::string Name() const override { return "TotemProcessor"; }
				std::vector<std::string> Subscriptions() const override { return {"V_LMK"}; }
				std::vector<std::string> Provides() const override { return {"totem"}; }
				// pose.enu and vel.enu are read as they stand, without ordering the chain on them: this
				// processor also offers pose.enu, and the previous tick's values are good enough.
				std::vector<Offer> Offers() const override {
					if (c_.offer_pose) return {{"pose.enu", "totem"}, {"vel.enu", "totem"}};
					return {};
				}

				void Process(const View& v, Worldview& w, double t) override {
					Setup(w);
					if (v.values.size() < 7 || c_.map.empty()) return;
					const double az = v.values[0], el = v.values[1], range = v.values[2];
					const double s_az = v.values[3], s_el = v.values[4], s_r = v.values[5];
					const bool fused = v.values[6] > 0.5;
					// Version 1 needs both direction and range (spec 19 §6.1).
					if (range < 0 || s_r < 0 || s_az < 0 || s_el < 0) {
						Count(w, "totem.unsupported", t);
						return;
					}
					// m: drone to totem, ENU; q = -m, brought to now with the drone's own velocity.
					V3 q{-range * std::cos(el) * std::sin(az), -range * std::cos(el) * std::cos(az), -range * std::sin(el)};
					V3 vel;
					const bool has_vel = Velocity(w, t, vel);
					if (!fused && has_vel && t > v.stamp) {
						const double dt = std::max(0.0, t - v.stamp);
						q.x += vel.x * dt;
						q.y += vel.y * dt;
						q.z += vel.z * dt;
					}
					const double sigma_m = std::sqrt(s_r * s_r + std::pow(range * s_az, 2) + std::pow(range * s_el, 2));
					const bool labelled = !v.label.empty() && v.label != "_";

					// The freshest tracked totem, the frame other totems are predicted from.
					const Track* frame = nullptr;
					const TotemMapEntry* frame_entry = nullptr;
					for (const auto& [id, tr] : tracks_)
						if (Fresh(tr, t) && (!frame || tr.stamp > frame->stamp)) {
							frame = &tr;
							frame_entry = Entry(id);
						}
					V3 pose;
					const bool has_pose = Pose(w, t, pose);

					const TotemMapEntry* best = nullptr;
					double best_ratio = 1e300, best_residual = -1;
					bool best_via_frame = false;
					int within = 0;
					for (const auto& e : c_.map) {
						if (e.type != v.text && v.text != "_") continue;
						if (labelled && e.id != v.label) continue;
						double d = 0, gate = 1;
						bool via_frame = false;
						auto it = tracks_.find(e.id);
						if (it != tracks_.end() && Fresh(it->second, t)) {
							// Already tracked: the innovation against its own prediction.
							const V3& p = it->second.q;
							d = std::hypot(q.x - p.x, q.y - p.y);
							// The prediction is dead reckoning since the last observation: it grows.
							const double st = c_.sigma_track + c_.sigma_track_rate * std::max(0.0, t - it->second.stamp);
							gate = c_.gate_k * std::sqrt(2 * sigma_m * sigma_m + st * st);
						} else if (frame && frame_entry) {
							// The baseline check: (m_j - m_i) - (T_j - T_i), with m = -q.
							const double lx = frame_entry->x + frame->q.x - q.x, ly = frame_entry->y + frame->q.y - q.y;
							d = std::hypot(lx - e.x, ly - e.y);
							gate = c_.gate_k * std::sqrt(frame_entry->sigma_h * frame_entry->sigma_h + e.sigma_h * e.sigma_h + sigma_m * sigma_m +
							                             c_.sigma_frame * c_.sigma_frame);
							via_frame = true;
						} else if (has_pose) {
							// Acquire: the totem must agree with the GNSS position.
							d = std::hypot(pose.x - q.x - e.x, pose.y - q.y - e.y);
							gate = c_.gate_k * std::sqrt(e.sigma_h * e.sigma_h + sigma_m * sigma_m + c_.sigma_gnss * c_.sigma_gnss);
						} else if (labelled) {
							d = 0;
						} else {
							continue;
						}
						const double ratio = d / gate;
						if (ratio <= 1.0) ++within;
						if (ratio < best_ratio) {
							best_ratio = ratio;
							best = &e;
							best_residual = d;
							best_via_frame = via_frame;
						}
					}
					// Rejected: no totem within its gate, or two (a lookalike) without an id.
					if (!best || best_ratio > 1.0 || (within > 1 && !labelled)) {
						Count(w, "totem.rejected", t);
						return;
					}
					Track& tr = tracks_[best->id];
					tr.q = q;
					tr.stamp = v.stamp;
					tr.propagated = t;
					tr.fused = fused;
					Count(w, "totem.matched", t);
					// The baseline residual of an acquisition from another totem's frame (spec 19 §6.2).
					if (best_via_frame) w.SetScalar("totem." + best->id + ".residual", best_residual, v.stamp, "totem");
					Write(w, best->id, tr);
					// Fixes of one sensor frame are averaged into one filter update (NavFlush).
					if (batch_n_ > 0 && std::fabs(t - batch_t_) > 1e-6) NavFlush(w);
					batch_t_ = t;
					batch_.x += best->x + q.x;
					batch_.y += best->y + q.y;
					batch_.z += best->z + q.z;
					++batch_n_;
					batch_has_vel_ = has_vel;
					batch_vel_ = vel;
				}

				void Tick(Worldview& w, double t) override {
					Setup(w);
					V3 vel;
					if (batch_n_ > 0) NavFlush(w);
					const bool has_vel = Velocity(w, t, vel);
					NavPredict(w, t);
					for (auto& [id, tr] : tracks_) {
						if (!Fresh(tr, t)) continue;
						if (has_vel && !tr.fused) {
							const double dt = t - tr.propagated;
							tr.q.x += vel.x * dt;
							tr.q.y += vel.y * dt;
							tr.q.z += vel.z * dt;
						}
						tr.propagated = t;
						Write(w, id, tr);
					}
					OfferPose(w, t);
				}

			private:
				struct Track {
					V3 q;                  // drone relative to the totem, now
					double stamp = -1e9;   // of the last observation
					double propagated = 0;
					bool fused = false;
				};

				bool Fresh(const Track& tr, double t) const { return t - tr.stamp <= c_.coast_s; }

				const TotemMapEntry* Entry(const std::string& id) const {
					for (const auto& e : c_.map)
						if (e.id == id) return &e;
					return nullptr;
				}

				void Setup(Worldview& w) {
					if (setup_) return;
					setup_ = true;
					w.SetMaxAge("totem", c_.coast_s);
				}

				static bool Pose(const Worldview& w, double t, V3& p) {
					auto x = w.Scalar("pose.enu.x", t), y = w.Scalar("pose.enu.y", t), z = w.Scalar("pose.enu.z", t);
					if (!x || !y || !z) return false;
					p = {*x, *y, *z};
					return true;
				}
				// The velocity that brings the tracks forward. An outside estimate (an autopilot, or GNSS
				// differentiated) while there is one; never one derived from this processor's own pose,
				// which would close a loop that runs away on the first noisy fix: then the filter's own.
				bool Velocity(const Worldview& w, double t, V3& v) const {
					const std::string vs = w.SelectedSource("vel.enu"), ps = w.SelectedSource("pose.enu");
					if (vs != "totem" && !(vs == "kinematics" && ps == "totem")) {
						auto x = w.Scalar("vel.enu.x", t), y = w.Scalar("vel.enu.y", t), z = w.Scalar("vel.enu.z", t);
						if (x && y && z) {
							v = {*x, *y, *z};
							return true;
						}
					}
					if (!nav_.ready) return false;
					v = nav_.v;
					return true;
				}

				// The navigation filter (spec 19 §6.4): an alpha-beta filter over the fixes
				// p = T + q, one per accepted observation. Height and climb rate come from a barometer
				// when the worldview has one (BaroUpdate): it is faster than the totem sensor, and the
				// elevation angle is the noisiest axis of a fix.
				void NavFlush(const Worldview& w) {
					const double n = batch_n_;
					NavUpdate(w, batch_t_, {batch_.x / n, batch_.y / n, batch_.z / n}, batch_has_vel_ ? &batch_vel_ : nullptr);
					batch_ = {};
					batch_n_ = 0;
				}

				void NavUpdate(const Worldview& w, double t, const V3& z, const V3* outside) {
					if (!nav_.ready) {
						nav_.ready = true;
						nav_.x = z;
						nav_.v = outside ? *outside : V3{};
						nav_.t = nav_.fix_t = t;
						return;
					}
					NavPredict(w, t);
					const double a = c_.nav_alpha, b = c_.nav_beta;
					// The velocity gain works per fix interval.
					const double dt = std::max(t - nav_.fix_t, 0.02);
					const double r[3] = {z.x - nav_.x.x, z.y - nav_.x.y, z.z - nav_.x.z};
					double* x[3] = {&nav_.x.x, &nav_.x.y, &nav_.x.z};
					double* v[3] = {&nav_.v.x, &nav_.v.y, &nav_.v.z};
					for (int k = 0; k < 3; ++k) {
						*x[k] += a * r[k];
						*v[k] += b * r[k] / dt;
					}
					// While an outside velocity exists it is the better one.
					if (outside && w.SelectedSource("pose.enu") != "totem") nav_.v = *outside;
					nav_.fix_t = t;
				}

				// The barometer's own alpha-beta filter, once per new altitude sample.
				void BaroUpdate(const Worldview& w) {
					if (w.SelectedSource("alt.amsl") != "baro") {
						baro_.ready = false;
						return;
					}
					const auto e = w.Raw("alt.amsl");
					if (!e || !e->valid || !std::holds_alternative<double>(e->value) || e->stamp <= baro_.t) return;
					const double z = std::get<double>(e->value) - w.GeoAltitude();
					if (!baro_.ready) {
						baro_ = {true, z, 0.0, e->stamp};
						return;
					}
					const double dt = e->stamp - baro_.t;
					const double predicted = baro_.z + baro_.vz * dt;
					const double r = z - predicted;
					baro_.z = predicted + 0.5 * r;
					baro_.vz += 0.1 * r / dt;
					baro_.t = e->stamp;
				}

				// The horizontal acceleration the tilt commands: a multicopter accelerates along its tilt,
				// a = g tan(tilt), the same law the FCU uses to command it.
				static bool TiltAcc(const Worldview& w, double t, double& ax, double& ay) {
					const auto roll = w.Scalar("att.roll", t), pitch = w.Scalar("att.pitch", t), yaw = w.Scalar("att.yaw", t);
					if (!roll || !pitch || !yaw) return false;
					const double g = 9.81, a_fwd = g * std::tan(*pitch), a_left = -g * std::tan(*roll);
					const double c = std::cos(*yaw), sn = std::sin(*yaw);
					ax = c * a_fwd - sn * a_left;
					ay = sn * a_fwd + c * a_left;
					return true;
				}

				// Between fixes, while this filter is the robot's position, it predicts with the tilt's
				// acceleration less the drag, a = g tan(tilt) − k v. Without the tilt a 2 Hz fix rate lags
				// every speed change; without the drag the tilt that only holds the cruise speed reads
				// as acceleration (3.7 m/s² at 5 m/s in Webots), and the velocity runs ahead of the
				// robot until the flight loop oscillates (Webots run 4, 5 Hz). k is learned while
				// another position source is in use, from the tilt, acc.enu and vel.enu.
				void NavPredict(const Worldview& w, double t) {
					const double dt = nav_.ready ? t - nav_.t : 0.0;
					double ax = 0, ay = 0;
					const bool own = w.SelectedSource("pose.enu") == "totem";
					if (c_.nav_tilt && !own && dt > 0) LearnDrag(w, t, dt);
					if (!nav_.ready || dt <= 0) return;
					if (c_.nav_tilt && own && TiltAcc(w, t, ax, ay)) {
						ax -= drag_ * nav_.v.x;
						ay -= drag_ * nav_.v.y;
					}
					nav_.x.x += nav_.v.x * dt + 0.5 * ax * dt * dt;
					nav_.x.y += nav_.v.y * dt + 0.5 * ay * dt * dt;
					nav_.x.z += nav_.v.z * dt;
					nav_.v.x += ax * dt;
					nav_.v.y += ay * dt;
					nav_.t = t;
				}

				// k from (a_tilt − a) · v / |v|², low-pass filtered over drag_tau_s, while moving.
				void LearnDrag(const Worldview& w, double t, double dt) {
					double tx = 0, ty = 0;
					if (!TiltAcc(w, t, tx, ty)) return;
					const auto vx = w.Scalar("vel.enu.x", t), vy = w.Scalar("vel.enu.y", t), ax = w.Scalar("acc.enu.x", t), ay = w.Scalar("acc.enu.y", t);
					if (!vx || !vy || !ax || !ay) return;
					const double v2 = *vx * *vx + *vy * *vy;
					if (v2 < 4.0) return;  // below 2 m/s the drag is lost in the noise
					const double k = std::clamp(((tx - *ax) * *vx + (ty - *ay) * *vy) / v2, 0.0, 2.0);
					drag_ += std::min(1.0, dt / c_.drag_tau_s) * (k - drag_);
				}

				void Count(Worldview& w, const std::string& path, double t) { w.SetScalar(path, ++counts_[path], t, "totem"); }

				void Write(Worldview& w, const std::string& id, const Track& tr) {
					const std::string base = "totem." + id;
					w.SetVec3(base + ".rel.enu", tr.q.x, tr.q.y, tr.q.z, tr.stamp, "totem");
					w.SetScalar(base + ".range", std::sqrt(tr.q.x * tr.q.x + tr.q.y * tr.q.y + tr.q.z * tr.q.z), tr.stamp, "totem");
				}

				// pose.enu (and vel.enu) from the navigation filter, stamped now while a totem is fresh:
				// a dead-reckoned estimate between fixes and during a coast.
				void OfferPose(Worldview& w, double t) {
					if (!c_.offer_pose || !nav_.ready) return;
					bool fresh = false;
					for (const auto& [id, tr] : tracks_) fresh = fresh || Fresh(tr, t);
					if (!fresh) {
						nav_.ready = false;  // reacquired from scratch
						return;
					}
					BaroUpdate(w);
					if (baro_.ready) {
						nav_.x.z = baro_.z + baro_.vz * (t - baro_.t);
						nav_.v.z = baro_.vz;
					}
					w.OfferVec3("pose.enu", "totem", nav_.x.x, nav_.x.y, nav_.x.z, t);
					// Velocity only when this processor is the robot's position: otherwise the
					// outside estimate it was given is already there.
					if (w.SelectedSource("pose.enu") == "totem") w.OfferVec3("vel.enu", "totem", nav_.v.x, nav_.v.y, nav_.v.z, t);
				}

				struct Nav {
					bool ready = false;
					V3 x, v;
					double t = 0, fix_t = 0;
				};
				Nav nav_;
				double drag_ = 0.0;  // 1/s, learned (LearnDrag)
				V3 batch_, batch_vel_;
				int batch_n_ = 0;
				double batch_t_ = 0;
				bool batch_has_vel_ = false;
				struct Baro {
					bool ready = false;
					double z = 0, vz = 0, t = -1;
				};
				Baro baro_;

				TotemConfig c_;
				std::map<std::string, Track> tracks_;
				std::map<std::string, double> counts_;
				bool setup_ = false;
			};
		}

		std::unique_ptr<IViewProcessor> MakeTotemProcessor(const TotemConfig& config) { return std::make_unique<TotemProcessor>(config); }
	}
}
