#pragma once
// Rigid-body quadrotor test platform (spec 08 §9): the WP4 and WP5 tests and the WP6 batch
// runner (spec 10) fly on it. Not a model of any real airframe.
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "mrs/port/Port.h"
#include "mrs/sim/Packages.h"
#include "mrs/world/GeoReference.h"

namespace MRS {
	namespace Sim {
		struct QuadParams {
			double mass = 0.55;
			double ixx = 0.010, iyy = 0.012, izz = 0.020;
			double kt = 0.00026, kq = 0.0000052;
			double drag = 0.15, ang_drag = 0.002;
			double com_x = -0.065;  // centre of mass, body x
			double p0 = 5.0, kp = 3.0e-5;  // battery power model: P = p0 + kp * sum |w|^3 (W)
			double capacity_wh = 50.0;
			double gps_noise = 0.0;  // m, uniform
			unsigned long long seed = 42;  // of the GPS noise
			// Degraded GNSS (spec 19 §8.2): a constant bias, a drift that grows with time, and
			// outages (t0, t1) during which the receiver has no fix.
			std::array<double, 3> gps_bias{0, 0, 0};   // m
			std::array<double, 3> gps_drift{0, 0, 0};  // m/s
			std::vector<std::pair<double, double>> gps_outages;
		};

		// A landmark of the simulated world, where it really is (spec 19 §8.1). The robot's own
		// overlay may differ: a moved, missing or extra totem.
		struct SimTotem {
			std::string id;    // reported when the sensor reports ids
			std::string type;  // reported as the landmark class
			std::array<double, 3> pos{0, 0, 0};  // ENU, the reference point
		};

		class QuadSim : public Port::IPlatform {
		public:
			explicit QuadSim(QuadParams p = {}, Environment::GeoReference geo = Environment::GeoReference(56.9496, 24.1052, 10))
			    : p_(p), geo_(geo) {
				energy_wh_ = p_.capacity_wh;
				seed_ = p_.seed;
				range_seed_ = p_.seed * 31ULL + 7ULL;
				R_ = {1, 0, 0, 0, 1, 0, 0, 0, 1};
			}

			// --- state -------------------------------------------------------------------------
			std::array<double, 3> pos{0, 0, 0}, vel{0, 0, 0}, omega{0, 0, 0};
			std::array<double, 4> motor{0, 0, 0, 0};  // commanded speeds, signed
			std::map<std::string, double> leds;
			double gimbal_pitch = 0.0, gimbal_yaw = 0.0;  // rad, last commanded
			struct Shot {
				double t;
				std::array<double, 3> pos;
				double pitch;
			};
			std::vector<Shot> shots;                      // every picture taken
			bool package_held = true;                      // the connector holds a package
			struct Drop {
				double t;
				std::array<double, 3> pos;
			};
			std::vector<Drop> drops;                       // every release, where it happened
			// The sling (spec 18 §2.4): fixed length, a passive hook that catches package loops of
			// `world`, and opens on command for hook_open_s.
			PackageWorld* world = nullptr;
			int robot_id = 0;
			double sling_length = 2.0, sling_length_open = 2.1;  // m, body to hook, closed and open
			double hook_open_s = 1.0;
			std::int64_t carried = 0;      // package id on the hook, 0 for none
			bool carried_resting = false;  // the carried package stands on something (the line is slack)
			// Charging pads (spec 18 §3.5): a robot on the ground within pad_radius of one charges at charge_w.
			std::vector<std::array<double, 3>> pads;
			double pad_radius = 0.6, charge_w = 200.0;
			double energy_charged_wh = 0.0;
			std::vector<std::string> sent;
			std::deque<std::string> inbox;
			bool crashed = false;
			double max_tilt_seen = 0.0;
			double energy_used_wh = 0.0;
			double distance_flown = 0.0;  // m, path length while airborne
			std::array<double, 3> wind{0, 0, 0};  // N, a constant disturbance force
			// The other robots, for the ranging sensor (spec 15 §3.1): robot id and its simulator.
			std::vector<std::pair<int, const QuadSim*>> peers;
			// The landmarks the totem sensor sees (spec 19 §8.1); null: none.
			const std::vector<SimTotem>* totems = nullptr;
			bool totems_blind = false;  // the sensor reports nothing (the lost-totem test)
			bool GpsFix() const {
				for (const auto& [a, b] : p_.gps_outages)
					if (t_ >= a && t_ < b) return false;
				return true;
			}

			double Energy() const { return energy_wh_; }
			void SetEnergy(double wh) { energy_wh_ = wh; }
			void SetYaw(double yaw) {
				const double c = std::cos(yaw), s = std::sin(yaw);
				R_ = {c, -s, 0, s, c, 0, 0, 0, 1};
			}
			double Yaw() const { return std::atan2(R_[3], R_[0]); }
			double Roll() const { return std::atan2(R_[7], R_[8]); }
			double Pitch() const { return std::asin(std::clamp(-R_[6], -1.0, 1.0)); }
			bool OnGround() const { return pos[2] <= 1e-6; }

			// The carried package's weight hangs on the robot unless it stands on something.
			double HangingMass() const {
				if (!world || carried == 0 || carried_resting) return 0.0;
				for (const auto& q : world->packages)
					if (q.id == carried) return q.mass;
				return 0.0;
			}
			bool HookOpen() const { return t_ < hook_open_until_; }
			std::array<double, 3> HookPoint() const {
				return {pos[0], pos[1], pos[2] - (HookOpen() ? sling_length_open : sling_length)};
			}
			void UpdateSling() {
				if (!world) return;
				const auto hook = HookPoint();
				if (carried != 0) {
					Package* p = world->Find(carried);
					if (!p) return;
					const double bottom = hook[2] - world->loop_height - p->height;
					const double support = world->SupportAt(hook[0], hook[1], p);
					carried_resting = bottom <= support;
					p->pos = {hook[0], hook[1], std::max(bottom, support)};
				} else if (!HookOpen()) {
					if (Package* p = world->Catch(hook)) {
						p->state = Package::State::CARRIED;
						p->carrier = robot_id;
						p->t_picked = t_;
						carried = p->id;
					}
				}
			}
			// Opens the hook: a carried package stays where it is (on the ground, or it falls).
			void OpenHook() {
				hook_open_until_ = t_ + hook_open_s;
				if (!world || carried == 0) return;
				if (Package* p = world->Find(carried)) {
					const double support = world->SupportAt(p->pos[0], p->pos[1], p);
					p->drop_height = p->pos[2] - support;
					p->pos[2] = support;
					// Left away from its destination (an intermediate drop, spec 18 §7), it is a pile
					// of its own for the next robot.
					if (std::hypot(p->pos[0] - p->dest[0], p->pos[1] - p->dest[1]) > world->place_radius) {
						p->state = Package::State::PILE;
						++p->legs;
					} else {
						p->state = Package::State::PLACED;
						p->t_placed = t_;
					}
					drops.push_back({t_, pos});
				}
				carried = 0;
				carried_resting = false;
			}


			// --- platform ----------------------------------------------------------------------
			std::vector<Port::PortInfo> Scan() override {
				std::vector<Port::PortInfo> out;
				for (const char* n : kDevices) out.push_back({Port::PortType::SIM, n, n});
				return out;
			}

			std::unique_ptr<Port::Port> Open(const Port::PortAssignment& a) override;

			double Time() const override { return t_; }
			bool Step() override {
				for (int k = 0; k < 8; ++k) Integrate(0.001);
				t_ += 0.008;
				UpdateSling();
				++step_;
				return true;
			}
			long Steps() const { return step_; }
			const Environment::GeoReference& Geo() const { return geo_; }

		private:
			static constexpr const char* kDevices[] = {"front left propeller", "front right propeller", "rear left propeller",
			                                            "rear right propeller", "inertial unit", "gyro", "gps", "compass",
			                                            "front left led", "front right led", "battery", "emitter", "receiver",
			                                            "camera pitch", "camera yaw", "camera", "connector", "ranging",
			                                            "hook", "load cell", "tag reader", "totem sensor", "totem camera", "altimeter"};
			// Motor positions from Mavic2Pro.proto: fl, fr, rl, rr; thrust constant signs.
			static constexpr double kMotorX[4] = {0.0548537, 0.0548537, -0.177179, -0.177179};
			static constexpr double kMotorY[4] = {0.151294, -0.151294, 0.127453, -0.127453};
			static constexpr double kSign[4] = {1, -1, -1, 1};

			void Integrate(double dt) {
				const double mass = p_.mass + HangingMass();
				double thrust = 0, tx = 0, ty = 0, tz = 0, power = p_.p0;
				for (int i = 0; i < 4; ++i) {
					const double w = motor[i];
					const double T = kSign[i] * p_.kt * std::fabs(w) * w;
					thrust += T;
					tx += kMotorY[i] * T;
					ty -= (kMotorX[i] - p_.com_x) * T;
					tz -= p_.kq * std::fabs(w) * w;  // reaction torque, opposite to the spin
					power += p_.kp * std::fabs(w * w * w);
				}
				const double de = power * dt / 3600.0;
				energy_wh_ = std::max(0.0, energy_wh_ - de);
				energy_used_wh += de;

				// Forces in world frame: thrust along body z.
				double f[3] = {R_[2] * thrust - p_.drag * vel[0] + wind[0], R_[5] * thrust - p_.drag * vel[1] + wind[1],
				               R_[8] * thrust - p_.drag * vel[2] - mass * 9.81 + wind[2]};
				const bool grounded = pos[2] <= 1e-6 && f[2] <= 0.0;
				if (grounded) {
					for (const auto& pad : pads)
						if (std::hypot(pos[0] - pad[0], pos[1] - pad[1]) <= pad_radius) {
							const double add = std::min(charge_w * dt / 3600.0, p_.capacity_wh - energy_wh_);
							energy_wh_ += add;
							energy_charged_wh += add;
							break;
						}
					vel = {0, 0, 0};
					omega = {0, 0, 0};
					const double yaw = Yaw();
					SetYaw(yaw);
					pos[2] = 0;
					return;
				}
				for (int k = 0; k < 3; ++k) {
					vel[k] += f[k] / mass * dt;
					pos[k] += vel[k] * dt;
				}
				distance_flown += std::sqrt(vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2]) * dt;
				if (pos[2] < 0) {
					if (vel[2] < -3.0) crashed = true;
					pos[2] = 0;
					vel[2] = 0;
				}
				// Rotation: Euler's equations in the body frame.
				const double I[3] = {p_.ixx, p_.iyy, p_.izz};
				const double tau[3] = {tx - p_.ang_drag * omega[0], ty - p_.ang_drag * omega[1], tz - p_.ang_drag * omega[2]};
				const double w0 = omega[0], w1 = omega[1], w2 = omega[2];
				omega[0] += (tau[0] - (I[2] - I[1]) * w1 * w2) / I[0] * dt;
				omega[1] += (tau[1] - (I[0] - I[2]) * w2 * w0) / I[1] * dt;
				omega[2] += (tau[2] - (I[1] - I[0]) * w0 * w1) / I[2] * dt;
				// R += R * skew(omega) * dt, then re-orthonormalise.
				const double S[9] = {0, -omega[2], omega[1], omega[2], 0, -omega[0], -omega[1], omega[0], 0};
				std::array<double, 9> n{};
				for (int r = 0; r < 3; ++r)
					for (int c = 0; c < 3; ++c) {
						double acc = 0;
						for (int k = 0; k < 3; ++k) acc += R_[r * 3 + k] * S[k * 3 + c];
						n[r * 3 + c] = R_[r * 3 + c] + acc * dt;
					}
				Orthonormalise(n);
				R_ = n;
				const double tilt = std::acos(std::clamp(R_[8], -1.0, 1.0));
				max_tilt_seen = std::max(max_tilt_seen, tilt);
			}

			static void Orthonormalise(std::array<double, 9>& m) {
				// Gram-Schmidt on the columns.
				double c0[3] = {m[0], m[3], m[6]}, c1[3] = {m[1], m[4], m[7]};
				auto norm = [](double* v) {
					const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
					for (int k = 0; k < 3; ++k) v[k] /= l;
				};
				norm(c0);
				const double d = c0[0] * c1[0] + c0[1] * c1[1] + c0[2] * c1[2];
				for (int k = 0; k < 3; ++k) c1[k] -= d * c0[k];
				norm(c1);
				const double c2[3] = {c0[1] * c1[2] - c0[2] * c1[1], c0[2] * c1[0] - c0[0] * c1[2], c0[0] * c1[1] - c0[1] * c1[0]};
				m = {c0[0], c1[0], c2[0], c0[1], c1[1], c2[1], c0[2], c1[2], c2[2]};
			}

			double Noise() {
				seed_ = seed_ * 6364136223846793005ULL + 1442695040888963407ULL;
				return (static_cast<double>(seed_ >> 11) / 9007199254740992.0 * 2.0 - 1.0) * p_.gps_noise;
			}
			// Uniform in [-1, 1], from its own stream, so ranging leaves the GPS noise unchanged.
			double RangeNoise() {
				range_seed_ = range_seed_ * 6364136223846793005ULL + 1442695040888963407ULL;
				return static_cast<double>(range_seed_ >> 11) / 9007199254740992.0 * 2.0 - 1.0;
			}

			friend class QuadPort;
			QuadParams p_;
			Environment::GeoReference geo_;
			std::array<double, 9> R_;
			double energy_wh_ = 0;
			double t_ = 0;
			long step_ = 0;
			unsigned long long seed_ = 42;
			unsigned long long range_seed_ = 7;
			double hook_open_until_ = -1.0;
		};

		class QuadPort : public ::MRS::Port::Port {
		public:
			QuadPort(::MRS::Port::PortAssignment a, QuadSim& sim) : ::MRS::Port::Port(std::move(a)), sim_(sim) {
				const double rate = Assignment().params.Num("rate_hz", 0.0);
				period_ = rate > 0 ? 1.0 / rate : 0.008;
			}
			bool Read(std::vector<double>& v) override {
				if (sim_.t_ + 1e-9 < next_) return false;
				next_ = sim_.t_ + period_ - 1e-9;
				const std::string& a = Assignment().address;
				const auto& R = sim_.R_;
				if (a == "gps") {
					if (!sim_.GpsFix()) return false;
					double e[3];
					for (int k = 0; k < 3; ++k) e[k] = sim_.p_.gps_bias[k] + sim_.p_.gps_drift[k] * sim_.t_;
					double lat, lon, alt;
					sim_.geo_.ToGeodetic({sim_.pos[0] + e[0] + sim_.Noise(), sim_.pos[1] + e[1] + sim_.Noise(), sim_.pos[2] + e[2] + sim_.Noise()}, lat, lon,
					                     alt);
					v = {lat, lon, alt};
				} else if (a == "altimeter") {
					// A barometer: true altitude AMSL, unaffected by GNSS faults (spec 19 §8.2).
					double lat, lon, alt;
					sim_.geo_.ToGeodetic({sim_.pos[0], sim_.pos[1], sim_.pos[2]}, lat, lon, alt);
					v = {alt};
				} else if (a == "inertial unit") {
					v = {sim_.Roll(), sim_.Pitch(), sim_.Yaw()};
				} else if (a == "gyro") {
					v = {sim_.omega[0], sim_.omega[1], sim_.omega[2]};
				} else if (a == "compass") {
					v = {R[1], R[4], R[7]};  // world north (0, 1, 0) in the body frame: column 1 of R
				} else if (a == "battery") {
					v = {sim_.energy_wh_};
				} else if (a == "connector") {
					v = {sim_.package_held ? 1.0 : 0.0};
				} else if (a == "hook") {
					v = {sim_.carried != 0 ? 1.0 : 0.0, sim_.HookOpen() ? 1.0 : 0.0};
				} else if (a == "load cell") {
					v = {sim_.HangingMass(), sim_.HookOpen() ? sim_.sling_length_open : sim_.sling_length, sim_.HookOpen() ? 1.0 : 0.0};
				} else if (a == "tag reader") {
					const Package* p = sim_.world && sim_.carried ? sim_.world->Find(sim_.carried) : nullptr;
					if (p) v = {static_cast<double>(p->id), p->dest[0], p->dest[1], p->dest[2], static_cast<double>(p->area), p->mass};
					else v = {0.0};
				} else if (a == "ranging") {
					// Peers within range_m (default 30 m), ENU, with uniform noise of noise_m per axis.
					const double range = Assignment().params.Num("range_m", 30.0), noise = Assignment().params.Num("noise_m", 0.0);
					v.clear();
					for (const auto& [id, peer] : sim_.peers) {
						double d[3];
						for (int k = 0; k < 3; ++k) d[k] = peer->pos[k] - sim_.pos[k];
						if (std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) > range) continue;
						v.push_back(static_cast<double>(id));
						for (int k = 0; k < 3; ++k) v.push_back(d[k] + noise * sim_.RangeNoise());
					}
				} else {
					return false;
				}
				return true;
			}
			bool Write(const std::vector<double>& v) override {
				const std::string& a = Assignment().address;
				static const char* motors[4] = {"front left propeller", "front right propeller", "rear left propeller",
				                                "rear right propeller"};
				for (int k = 0; k < 4; ++k)
					if (a == motors[k]) {
						sim_.motor[k] = v.at(0);
						return true;
					}
				if (a == "camera pitch") sim_.gimbal_pitch = v.at(0);
				else if (a == "camera yaw") sim_.gimbal_yaw = v.at(0);
				else if (a == "camera") sim_.shots.push_back({sim_.t_, sim_.pos, sim_.gimbal_pitch});
				else if (a == "hook") {
					if (v.at(0) < 0.5) sim_.OpenHook();
				} else if (a == "connector") {
					if (v.at(0) < 0.5 && sim_.package_held) sim_.drops.push_back({sim_.t_, sim_.pos});
					sim_.package_held = v.at(0) >= 0.5;
				} else sim_.leds[a] = v.at(0);
				return true;
			}
			bool Send(const std::string& data) override {
				sim_.sent.push_back(data);
				return true;
			}
			std::optional<std::string> Receive() override {
				if (Assignment().address == "totem sensor" || Assignment().address == "totem camera") return Observation();
				if (sim_.inbox.empty()) return std::nullopt;
				auto m = sim_.inbox.front();
				sim_.inbox.pop_front();
				return m;
			}

		private:
			// The simulated totem sensor (spec 19 §8.1): at rate_hz, every landmark within range_m and
			// the elevation limits, as V_LMK record lines stamped with the time of measurement and
			// delivered latency_s later. Uniform noise of noise_range_m and noise_dir (rad); with
			// report_id 0 only the type is reported; each landmark is missed with probability miss.
			std::optional<std::string> Observation() {
				const auto& p = Assignment().params;
				if (sim_.t_ + 1e-9 >= next_) {
					next_ = sim_.t_ + period_ - 1e-9;
					if (sim_.totems && !sim_.totems_blind) {
						const double range = p.Num("range_m", 80.0), nr = p.Num("noise_range_m", 0.0), nd = p.Num("noise_dir", 0.0);
						const double el_min = p.Num("elevation_min", -1.5707963267948966), el_max = p.Num("elevation_max", 1.5707963267948966);
						const bool ids = p.Num("report_id", 1.0) > 0.5;
						const double miss = p.Num("miss", 0.0), latency = p.Num("latency_s", 0.0);
						for (const auto& tt : *sim_.totems) {
							double d[3];
							for (int k = 0; k < 3; ++k) d[k] = tt.pos[k] - sim_.pos[k];
							const double r = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
							if (r > range || r < 1e-6) continue;
							const double el = std::asin(std::clamp(d[2] / r, -1.0, 1.0));
							if (el < el_min || el > el_max) continue;
							if (miss > 0 && (sim_.RangeNoise() + 1.0) / 2.0 < miss) continue;
							double az = std::atan2(d[0], d[1]);  // clockwise from north
							if (az < 0) az += 2 * 3.14159265358979323846;
							const double rr = r + nr * sim_.RangeNoise(), aa = az + nd * sim_.RangeNoise(), ee = el + nd * sim_.RangeNoise();
							const double s_r = std::max(0.05, nr / std::sqrt(3.0)), s_d = std::max(0.001, nd / std::sqrt(3.0));
							std::ostringstream line;
							line.precision(10);
							line << "V: V_LMK " << sim_.t_ << " " << tt.type << " " << (ids ? tt.id : std::string("_")) << " " << aa << " " << ee << " " << rr << " "
							     << s_d << " " << s_d << " " << s_r << " 0/\n";
							pending_.push_back({sim_.t_ + latency, line.str()});
						}
					}
				}
				if (pending_.empty() || pending_.front().first > sim_.t_ + 1e-9) return std::nullopt;
				auto out = pending_.front().second;
				pending_.pop_front();
				return out;
			}

			QuadSim& sim_;
			double period_;
			double next_ = 0;
			std::deque<std::pair<double, std::string>> pending_;
		};

		inline std::unique_ptr<Port::Port> QuadSim::Open(const Port::PortAssignment& a) {
			for (const char* n : kDevices)
				if (a.address == n) return std::make_unique<QuadPort>(a, *this);
			return nullptr;
		}
	}
}
