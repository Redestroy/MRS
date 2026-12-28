// Shared pieces of the totem tool: JSON output, the mission header, datums, sensor profiles.
#include <cmath>
#include <cstdio>

#include "mrs/protocol/Parser.h"
#include "mrs/protocol/Writer.h"
#include "mrs/totem/Totem.h"

namespace MRS {
	namespace Totems {
		namespace {
			constexpr double kDeg = 3.14159265358979323846 / 180.0;
			double NumOf(const Protocol::Field& f) { return f.type == Protocol::FieldType::Int ? static_cast<double>(f.i) : f.n; }
		}

		Reference ReadHeader(const std::string& text) {
			auto parsed = Protocol::Parse(text);
			if (!parsed.Ok()) throw JsonError("mission header: " + parsed.error->message);
			for (const auto& r : parsed.document.records)
				if (r.code == "H_M") return {NumOf(r.fields.at(1)), NumOf(r.fields.at(2)), NumOf(r.fields.at(3))};
			throw JsonError("mission header: no H_M record");
		}

		bool ParseDatum(const std::string& s, Datum& d) {
			if (s == "ref" || s == "relative" || s == "alt0") d = Datum::REF;
			else if (s == "amsl" || s == "msl") d = Datum::AMSL;
			else if (s == "ellipsoid" || s == "wgs84") d = Datum::ELLIPSOID;
			else return false;
			return true;
		}

		const char* DatumName(Datum d) {
			switch (d) {
				case Datum::REF: return "ref";
				case Datum::AMSL: return "amsl";
				case Datum::ELLIPSOID: return "ellipsoid";
			}
			return "ref";
		}

		std::string SafeId(const std::string& id) {
			std::string out;
			for (char c : id) {
				if (c >= 'A' && c <= 'Z') out += static_cast<char>(c - 'A' + 'a');
				else if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) out += c;
				else out += '_';
			}
			if (out.empty() || !(out[0] >= 'a' && out[0] <= 'z')) out = "t" + out;
			return out;
		}

		// --- sensor profile --------------------------------------------------------------------

		bool SensorProfile::Recognizes(const Totem& t) const {
			if (!t.detectable_by.empty() && !t.detectable_by.count(sensor_type)) return false;
			if (types.empty()) return true;
			for (const auto& ty : types)
				if (ty == t.type) return true;
			return false;
		}

		double SensorProfile::RangeFor(const Totem& t) const {
			auto it = t.detectable_by.find(sensor_type);
			if (it != t.detectable_by.end() && it->second.range_m >= 0) return std::min(range_m, it->second.range_m);
			return range_m;
		}

		SensorProfile ReadSensorProfile(const std::string& text) {
			const Json j = Generators::ParseJson(text);
			if (j.type != Json::Type::Object) throw JsonError("sensor profile: expected an object");
			SensorProfile p;
			p.name = j.String("name", p.name);
			p.sensor_type = j.String("sensor_type", p.sensor_type);
			if (j.Has("types")) {
				const Json& t = j.At("types");
				if (t.type != Json::Type::Array) throw JsonError("sensor profile: \"types\" is not an array");
				for (const auto& v : t.items) p.types.push_back(v.s);
			}
			p.range_m = j.Number("range_m", p.range_m);
			p.azimuth_fov = j.Number("azimuth_fov_deg", p.azimuth_fov / kDeg) * kDeg;
			p.el_min = j.Number("elevation_min_deg", p.el_min / kDeg) * kDeg;
			p.el_max = j.Number("elevation_max_deg", p.el_max / kDeg) * kDeg;
			if (j.Has("id_capable")) p.id_capable = j.At("id_capable").b;
			p.rate_hz = j.Number("rate_hz", p.rate_hz);
			p.latency_s = j.Number("latency_s", p.latency_s);
			p.confirm_s = j.Number("confirm_s", p.confirm_s);
			p.sigma_m = j.Number("sigma_m", p.sigma_m);
			p.max_coast_s = j.Number("max_coast_s", p.max_coast_s);
			if (p.range_m <= 0 || p.rate_hz <= 0 || p.el_min > p.el_max) throw JsonError("sensor profile: bad range, rate or elevation limits");
			return p;
		}

		std::string SensorProfileJson(const SensorProfile& p) {
			JsonOut o;
			o.Begin('{').Key("name").Str(p.name).Key("sensor_type").Str(p.sensor_type).Key("types").Begin('[');
			for (const auto& t : p.types) o.Str(t);
			o.End(']').Key("range_m").Num(p.range_m).Key("azimuth_fov_deg").Num(p.azimuth_fov / kDeg);
			o.Key("elevation_min_deg").Num(p.el_min / kDeg).Key("elevation_max_deg").Num(p.el_max / kDeg);
			o.Key("id_capable").Bool(p.id_capable).Key("rate_hz").Num(p.rate_hz).Key("latency_s").Num(p.latency_s);
			o.Key("confirm_s").Num(p.confirm_s).Key("sigma_m").Num(p.sigma_m).Key("max_coast_s").Num(p.max_coast_s).End('}');
			return o.Text();
		}

		// --- JSON writer -----------------------------------------------------------------------

		namespace {
			std::string Escape(const std::string& s) {
				std::string out = "\"";
				for (char c : s) {
					switch (c) {
						case '"': out += "\\\""; break;
						case '\\': out += "\\\\"; break;
						case '\n': out += "\\n"; break;
						case '\r': out += "\\r"; break;
						case '\t': out += "\\t"; break;
						default:
							if (static_cast<unsigned char>(c) < 0x20) {
								char buf[8];
								std::snprintf(buf, sizeof buf, "\\u%04x", static_cast<unsigned>(c));
								out += buf;
							} else {
								out += c;
							}
					}
				}
				return out + "\"";
			}
		}

		void JsonOut::Sep() {
			if (after_key_) {
				after_key_ = false;
				return;
			}
			if (!first_.empty()) {
				if (!first_.back()) out_ += ",";
				first_.back() = false;
				out_ += "\n" + std::string(static_cast<std::size_t>(depth_) * 2, ' ');
			}
		}

		JsonOut& JsonOut::Begin(char open) {
			Sep();
			out_ += open;
			first_.push_back(true);
			++depth_;
			return *this;
		}

		JsonOut& JsonOut::End(char close) {
			const bool empty = first_.back();
			first_.pop_back();
			--depth_;
			if (!empty) out_ += "\n" + std::string(static_cast<std::size_t>(depth_) * 2, ' ');
			out_ += close;
			return *this;
		}

		JsonOut& JsonOut::Key(const std::string& k) {
			Sep();
			out_ += Escape(k) + ": ";
			after_key_ = true;
			return *this;
		}

		JsonOut& JsonOut::Str(const std::string& s) {
			Sep();
			out_ += Escape(s);
			return *this;
		}

		JsonOut& JsonOut::Num(double v) {
			Sep();
			out_ += std::isfinite(v) ? Protocol::FormatNumber(v) : "null";
			return *this;
		}

		JsonOut& JsonOut::Bool(bool b) {
			Sep();
			out_ += b ? "true" : "false";
			return *this;
		}

		JsonOut& JsonOut::Null() {
			Sep();
			out_ += "null";
			return *this;
		}

		JsonOut& JsonOut::Raw(const std::string& json) {
			Sep();
			out_ += json;
			return *this;
		}

		JsonOut& JsonOut::Vec(const Vec3& v) {
			Begin('[');
			const int d = depth_;
			depth_ = 0;  // keep the three numbers on one line
			for (double x : v) {
				if (!first_.back()) out_ += ", ";
				first_.back() = false;
				out_ += std::isfinite(x) ? Protocol::FormatNumber(x) : "null";
			}
			depth_ = d;
			first_.back() = true;
			return End(']');
		}

		std::string JsonText(const Json& j) {
			std::string out;
			switch (j.type) {
				case Json::Type::Null: return "null";
				case Json::Type::Bool: return j.b ? "true" : "false";
				case Json::Type::Number: return Protocol::FormatNumber(j.n);
				case Json::Type::String: return Escape(j.s);
				case Json::Type::Array: {
					out = "[";
					for (std::size_t i = 0; i < j.items.size(); ++i) out += (i ? ", " : "") + JsonText(j.items[i]);
					return out + "]";
				}
				case Json::Type::Object: {
					out = "{";
					bool first = true;
					for (const auto& [k, v] : j.fields) {
						out += (first ? "" : ", ") + Escape(k) + ": " + JsonText(v);
						first = false;
					}
					return out + "}";
				}
			}
			return "null";
		}
	}
}
