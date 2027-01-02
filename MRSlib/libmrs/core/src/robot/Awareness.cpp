#include "mrs/robot/Awareness.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <set>
#include <sstream>

#include "mrs/device/DeviceNode.h"

namespace MRS {
	namespace Robot {
		namespace {
			std::string Number(double v) {
				std::ostringstream s;
				if (std::abs(v) >= 1e6 || (v != 0.0 && std::abs(v) < 1e-3)) s << std::setprecision(4) << v;
				else s << std::fixed << std::setprecision(std::abs(v) >= 100 ? 1 : 3) << v;
				std::string out = s.str();
				if (out.find('.') != std::string::npos && out.find('e') == std::string::npos) {
					while (out.back() == '0') out.pop_back();
					if (out.back() == '.') out.pop_back();
				}
				return out;
			}

			std::string Json(const std::string& text) {
				std::string out = "\"";
				for (const char c : text) {
					switch (c) {
					case '"': out += "\\\""; break;
					case '\\': out += "\\\\"; break;
					case '\n': out += "\\n"; break;
					case '\t': out += "\\t"; break;
					default:
						if (static_cast<unsigned char>(c) < 0x20) {
							char buf[8];
							std::snprintf(buf, sizeof buf, "\\u%04x", c);
							out += buf;
						} else {
							out += c;
						}
					}
				}
				return out + "\"";
			}
			std::string Json(const std::optional<double>& v) { return v && std::isfinite(*v) ? Number(*v) : "null"; }
			std::string Json(const std::vector<std::string>& list) {
				std::string out = "[";
				for (std::size_t k = 0; k < list.size(); ++k) out += (k ? "," : "") + Json(list[k]);
				return out + "]";
			}
			std::string Join(const std::vector<std::string>& list) {
				std::string out;
				for (const auto& s : list) out += (out.empty() ? "" : " ") + s;
				return out.empty() ? "-" : out;
			}
			std::string Opt(const std::optional<double>& v, const char* unit) {
				return v ? Number(*v) + unit : std::string("-");
			}
		}

		const char* SensorStateName(SensorLine::State s) {
			switch (s) {
			case SensorLine::State::WORKS: return "works";
			case SensorLine::State::WAITS: return "waits";
			case SensorLine::State::FAILS: return "fails";
			case SensorLine::State::UNUSED: return "unused";
			}
			return "?";
		}

		Awareness Inspect(RobotController& controller, double t, const InspectOptions& o) {
			Awareness a;
			a.t = t;
			a.robot = controller.DeviceSide().tree.Empty() ? std::string() : controller.DeviceSide().tree.Head().Name();
			a.task = controller.CurrentTask();

			for (const SensorStatus& s : controller.SensorReport(t)) {
				SensorLine line;
				line.name = s.sensor;
				line.fault = s.fault;
				std::optional<double> last;
				for (const auto& v : s.views) {
					line.views.push_back(v.code);
					if (v.rate && (!line.rate || *v.rate > *line.rate)) line.rate = v.rate;
					if (!last || v.last > *last) last = v.last;
				}
				if (last) line.age = std::max(0.0, t - *last);
				const bool late = std::any_of(s.views.begin(), s.views.end(), [](const auto& v) { return v.late; });
				const bool stuck = std::any_of(s.views.begin(), s.views.end(), [](const auto& v) { return v.stuck_since.has_value(); });
				if (!s.unused.empty()) {
					line.state = SensorLine::State::UNUSED;
					line.note = s.unused;
				} else if (s.fault || !s.problem.empty() || late || stuck) {
					line.state = SensorLine::State::FAILS;
					line.note = s.fault ? "fault: stuck" : !s.problem.empty() ? s.problem : late ? "late" : "stuck";
				} else if (s.views.empty()) {
					line.state = SensorLine::State::WAITS;
					line.note = "no view yet";
				} else {
					line.state = SensorLine::State::WORKS;
				}
				a.sensors.push_back(std::move(line));
			}

			auto& chain = controller.Model().chain;
			for (const Environment::IViewProcessor* p : chain.Processors()) {
				ProcessorLine line;
				line.name = p->Name();
				line.reads = p->Subscriptions();
				line.writes = p->Provides();
				for (const auto& offer : p->Offers()) line.writes.push_back(offer.field);
				if (const auto* st = chain.Stats(line.name)) {
					line.views = st->views;
					if (st->last_view) line.age = std::max(0.0, t - *st->last_view);
					if (st->process_seconds) line.process_ms = *st->process_seconds * 1000.0;
					if (st->tick_seconds) line.tick_ms = *st->tick_seconds * 1000.0;
				}
				a.processors.push_back(std::move(line));
			}

			const auto& w = controller.World();
			const double from = t - o.past_seconds;
			const int parts = std::max(1, o.parts);
			const double part = o.past_seconds / parts;
			auto index = [&](double stamp) { return std::clamp(static_cast<int>((stamp - from) / part), 0, parts - 1); };
			for (const std::string& path : w.PathsWithPrefix(o.prefix)) {
				const auto raw = w.Raw(path);
				if (!raw) continue;
				FieldLine line;
				line.path = path;
				line.age = std::max(0.0, t - raw->stamp);
				line.valid = raw->valid;
				line.stale = !w.IsFresh(path, t);
				line.writer = raw->source;
				if (const double* d = std::get_if<double>(&raw->value)) {
					line.kind = FieldLine::Kind::NUMBER;
					line.value = Number(*d);
					if (o.past_seconds > 0) {
						line.past.assign(static_cast<std::size_t>(parts), std::nullopt);
						if (const auto* series = w.History(path))
							for (const auto& s : series->Window(from, t)) line.past[static_cast<std::size_t>(index(s.stamp))] = s.value;
					}
				} else if (const bool* b = std::get_if<bool>(&raw->value)) {
					line.kind = FieldLine::Kind::FLAG;
					line.value = *b ? "true" : "false";
					if (o.past_seconds > 0) {
						line.past.assign(static_cast<std::size_t>(parts), std::nullopt);
						std::optional<double> held;
						std::size_t next = 0;
						const auto* changes = w.Changes(path);
						for (int k = 0; k < parts; ++k) {
							const double end = from + (k + 1) * part;
							bool any = false;
							while (changes && next < changes->size() && (*changes)[next].stamp <= end) {
								const auto& c = (*changes)[next++];
								const bool* v = c.value ? std::get_if<bool>(&*c.value) : nullptr;
								held = v ? std::optional<double>(*v ? 1.0 : 0.0) : std::nullopt;
								any = true;
							}
							if ((any || held) && end >= (changes && !changes->empty() ? changes->front().stamp : raw->stamp))
								line.past[static_cast<std::size_t>(k)] = held;
						}
					}
				} else {
					line.kind = FieldLine::Kind::TEXT;
					line.value = std::get<std::string>(raw->value);
				}
				a.fields.push_back(std::move(line));
			}

			const auto& history = controller.DeviceHistory();
			a.devices.assign(history.begin(), history.end());
			return a;
		}

		std::string AwarenessText(const Awareness& a) {
			std::ostringstream s;
			s << "robot " << (a.robot.empty() ? "-" : a.robot) << " at " << Number(a.t) << " s, task " << (a.task.empty() ? "-" : a.task)
			  << "\n\nsensors\n";
			for (const auto& l : a.sensors)
				s << "  " << std::left << std::setw(20) << l.name << std::setw(7) << SensorStateName(l.state) << std::setw(16) << Join(l.views)
				  << std::setw(10) << Opt(l.rate, "/s") << std::setw(9) << Opt(l.age, " s") << l.note << "\n";
			s << "\nprocessors\n";
			for (const auto& l : a.processors)
				s << "  " << std::left << std::setw(28) << l.name << std::setw(16) << Join(l.reads) << std::setw(8) << l.views
				  << std::setw(14) << Opt(l.process_ms, " ms") << Join(l.writes) << "\n";
			s << "\nfields\n";
			for (const auto& l : a.fields)
				s << "  " << std::left << std::setw(28) << l.path << std::setw(16) << l.value << std::setw(9) << (Number(l.age) + " s")
				  << std::setw(7) << (!l.valid ? "invalid" : l.stale ? "stale" : "") << l.writer << "\n";
			s << "\ndevices\n";
			for (const auto& c : a.devices)
				s << "  " << std::left << std::setw(9) << (Number(c.t) + " s") << std::setw(12) << DeviceChangeName(c.kind) << std::setw(20)
				  << (c.node.empty() ? "-" : c.node) << c.detail << "\n";
			return s.str();
		}

		std::string AwarenessJson(const Awareness& a) {
			std::ostringstream s;
			s << "{\"t\":" << Number(a.t) << ",\"robot\":" << Json(a.robot) << ",\"task\":" << Json(a.task) << ",\"sensors\":[";
			for (std::size_t k = 0; k < a.sensors.size(); ++k) {
				const auto& l = a.sensors[k];
				s << (k ? "," : "") << "{\"name\":" << Json(l.name) << ",\"state\":" << Json(SensorStateName(l.state))
				  << ",\"views\":" << Json(l.views) << ",\"rate\":" << Json(l.rate) << ",\"age\":" << Json(l.age)
				  << ",\"note\":" << Json(l.note) << ",\"fault\":" << (l.fault ? "true" : "false") << "}";
			}
			s << "],\"processors\":[";
			for (std::size_t k = 0; k < a.processors.size(); ++k) {
				const auto& l = a.processors[k];
				s << (k ? "," : "") << "{\"name\":" << Json(l.name) << ",\"reads\":" << Json(l.reads) << ",\"writes\":" << Json(l.writes)
				  << ",\"views\":" << l.views << ",\"age\":" << Json(l.age) << ",\"process_ms\":" << Json(l.process_ms)
				  << ",\"tick_ms\":" << Json(l.tick_ms) << "}";
			}
			s << "],\"fields\":[";
			for (std::size_t k = 0; k < a.fields.size(); ++k) {
				const auto& l = a.fields[k];
				const char* kind = l.kind == FieldLine::Kind::NUMBER ? "number" : l.kind == FieldLine::Kind::FLAG ? "flag" : "text";
				s << (k ? "," : "") << "{\"path\":" << Json(l.path) << ",\"kind\":\"" << kind << "\",\"value\":" << Json(l.value)
				  << ",\"age\":" << Number(l.age) << ",\"valid\":" << (l.valid ? "true" : "false") << ",\"stale\":" << (l.stale ? "true" : "false")
				  << ",\"writer\":" << Json(l.writer) << ",\"past\":[";
				for (std::size_t j = 0; j < l.past.size(); ++j) s << (j ? "," : "") << Json(l.past[j]);
				s << "]}";
			}
			s << "],\"devices\":[";
			for (std::size_t k = 0; k < a.devices.size(); ++k) {
				const auto& c = a.devices[k];
				s << (k ? "," : "") << "{\"t\":" << Number(c.t) << ",\"kind\":" << Json(DeviceChangeName(c.kind)) << ",\"node\":" << Json(c.node)
				  << ",\"detail\":" << Json(c.detail) << "}";
			}
			s << "]}";
			return s.str();
		}
	}
}
