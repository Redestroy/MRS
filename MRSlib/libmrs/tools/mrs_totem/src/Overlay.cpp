// Step 1: the totem overlay (spec 19 §2).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <set>

#include "mrs/protocol/Writer.h"
#include "mrs/totem/Totem.h"

namespace MRS {
	namespace Totems {
		namespace {
			constexpr double kDeg = 3.14159265358979323846 / 180.0;

			// Days since 1970-01-01 of "YYYY-MM-DD"; false when it is not a date.
			bool Days(const std::string& s, long& out) {
				if (s.size() < 10 || s[4] != '-' || s[7] != '-') return false;
				auto digits = [&](std::size_t at, std::size_t n, int& v) {
					v = 0;
					for (std::size_t k = at; k < at + n; ++k) {
						if (s[k] < '0' || s[k] > '9') return false;
						v = v * 10 + (s[k] - '0');
					}
					return true;
				};
				int y = 0, m = 0, d = 0;
				if (!digits(0, 4, y) || !digits(5, 2, m) || !digits(8, 2, d) || m < 1 || m > 12 || d < 1 || d > 31) return false;
				y -= m <= 2;
				const long era = (y >= 0 ? y : y - 399) / 400;
				const long yoe = y - era * 400;
				const long doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
				const long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
				out = era * 146097 + doe - 719468;
				return true;
			}

			void Points(const Json& j, std::vector<const Json*>& features) {
				const std::string type = j.String("type", "");
				if (type == "FeatureCollection") {
					for (const auto& f : j.At("features").items) Points(f, features);
				} else if (type == "Feature") {
					features.push_back(&j);
				} else {
					throw JsonError("overlay: expected a FeatureCollection of Point features, got \"" + type + "\"");
				}
			}
		}

		const Totem* Overlay::Find(const std::string& id) const {
			for (const auto& t : totems)
				if (t.id == id) return &t;
			return nullptr;
		}

		Overlay ReadOverlay(const std::string& text, const Reference& ref, const OverlayOptions& o) {
			const Json root = Generators::ParseJson(text);
			std::vector<const Json*> features;
			Points(root, features);
			Overlay ov;
			ov.ref = ref;
			const auto geo = ref.Geo();
			std::set<std::string> used;
			long today = 0;
			const bool check_age = !o.today.empty() && Days(o.today, today);
			int n = 0;
			for (const Json* f : features) {
				++n;
				const Json& g = f->At("geometry");
				if (g.String("type", "") != "Point") throw JsonError("overlay feature " + std::to_string(n) + ": only Point totems in version 1");
				const Json& c = g.At("coordinates");
				if (c.type != Json::Type::Array || c.items.size() < 2 || c.items.size() > 3) throw JsonError("overlay feature " + std::to_string(n) + ": bad coordinates");
				const Json props = f->Has("properties") && f->At("properties").type == Json::Type::Object ? f->At("properties") : Json{};
				Totem t;
				t.lon = c.items[0].n;
				t.lat = c.items[1].n;
				double h = c.items.size() == 3 ? c.items[2].n : 0.0;
				Datum d = Datum::REF;
				if (props.Has("height_datum") && !ParseDatum(props.At("height_datum").s, d))
					throw JsonError("overlay feature " + std::to_string(n) + ": unknown height_datum \"" + props.At("height_datum").s + "\"");
				if (d == Datum::AMSL) h -= ref.alt0;
				if (d == Datum::ELLIPSOID) {
					if (!o.has_geoid_offset)
						throw JsonError("overlay feature " + std::to_string(n) + ": ellipsoid height needs --geoid-offset (MRS heights are AMSL, spec 00 §2)");
					h -= o.geoid_offset + ref.alt0;
				}
				t.h = h;
				const auto e = geo.ToEnu(t.lat, t.lon, ref.alt0 + h);
				t.enu = {e.x, e.y, h};
				// Identity: a feature id, else properties.id, else a running number.
				std::string id;
				if (f->Has("id")) id = f->At("id").type == Json::Type::Number ? Protocol::FormatNumber(f->At("id").n) : f->At("id").s;
				if (props.Has("id")) id = props.At("id").type == Json::Type::Number ? Protocol::FormatNumber(props.At("id").n) : props.At("id").s;
				if (id.empty()) id = "t" + std::to_string(n);
				t.source_id = props.String("source_id", id);
				std::string safe = SafeId(props.String("mrs_id", id));
				for (int k = 2; used.count(safe); ++k) safe = SafeId(id) + "_" + std::to_string(k);
				used.insert(safe);
				t.id = safe;
				t.type = props.String("type", "unknown");
				if (props.Has("position_sigma")) {
					const Json& s = props.At("position_sigma");
					if (s.type == Json::Type::Number) t.sigma_h = t.sigma_v = s.n;
					else {
						t.sigma_h = s.Number("h", t.sigma_h);
						t.sigma_v = s.Number("v", t.sigma_v);
					}
				}
				t.reference_point = props.String("reference_point", t.reference_point);
				if (props.Has("shape_model")) t.shape_model = props.At("shape_model");
				if (props.Has("detectable_by")) {
					for (const auto& [sensor, v] : props.At("detectable_by").fields) {
						Detectability det;
						det.range_m = v.Number("range_m", -1.0);
						if (v.Has("elevation_min_deg")) det.el_min = v.At("elevation_min_deg").n * kDeg;
						if (v.Has("elevation_max_deg")) det.el_max = v.At("elevation_max_deg").n * kDeg;
						t.detectable_by[sensor] = det;
					}
				}
				t.last_verified = props.String("last_verified", "");
				if (props.Has("stale") && props.At("stale").type == Json::Type::Bool) t.stale = props.At("stale").b;
				long when = 0;
				if (check_age) {
					if (t.last_verified.empty() || !Days(t.last_verified, when)) {
						t.stale = true;
						ov.warnings.push_back(t.id + ": no last_verified date");
					} else if (today - when > o.max_age_days) {
						t.stale = true;
						ov.warnings.push_back(t.id + ": last verified " + t.last_verified + ", more than " + std::to_string(o.max_age_days) + " days ago");
					}
				}
				if (t.id != SafeId(id)) ov.warnings.push_back("totem \"" + id + "\" is " + t.id + " in MRS field paths");
				ov.totems.push_back(std::move(t));
			}
			// Nearest neighbour of the same type, for the ambiguity rule.
			for (auto& a : ov.totems) {
				for (const auto& b : ov.totems) {
					if (&a == &b || a.type != b.type) continue;
					const double d = std::hypot(a.enu[0] - b.enu[0], a.enu[1] - b.enu[1]);
					if (a.nearest_same_type < 0 || d < a.nearest_same_type) a.nearest_same_type = d;
				}
			}
			return ov;
		}

		Overlay Subset(const Overlay& ov, const std::vector<std::string>& ids) {
			Overlay out;
			out.ref = ov.ref;
			for (const auto& t : ov.totems)
				if (std::find(ids.begin(), ids.end(), t.id) != ids.end()) out.totems.push_back(t);
			return out;
		}

		std::string OverlayJson(const Overlay& ov) {
			JsonOut o;
			o.Begin('{').Key("type").Str("FeatureCollection");
			o.Key("mrs_reference").Begin('{').Key("lat0").Num(ov.ref.lat0).Key("lon0").Num(ov.ref.lon0).Key("alt0").Num(ov.ref.alt0).End('}');
			o.Key("warnings").Begin('[');
			for (const auto& w : ov.warnings) o.Str(w);
			o.End(']');
			o.Key("features").Begin('[');
			for (const auto& t : ov.totems) {
				o.Begin('{').Key("type").Str("Feature").Key("id").Str(t.id);
				o.Key("geometry").Begin('{').Key("type").Str("Point").Key("coordinates").Vec({t.lon, t.lat, t.h}).End('}');
				o.Key("properties").Begin('{');
				o.Key("id").Str(t.id).Key("mrs_id").Str(t.id).Key("source_id").Str(t.source_id).Key("type").Str(t.type);
				o.Key("height_datum").Str("ref").Key("enu").Vec(t.enu);
				o.Key("position_sigma").Begin('{').Key("h").Num(t.sigma_h).Key("v").Num(t.sigma_v).End('}');
				o.Key("reference_point").Str(t.reference_point);
				if (t.shape_model.type != Json::Type::Null) o.Key("shape_model").Raw(JsonText(t.shape_model));
				if (!t.detectable_by.empty()) {
					o.Key("detectable_by").Begin('{');
					for (const auto& [sensor, d] : t.detectable_by) {
						o.Key(sensor).Begin('{');
						if (d.range_m >= 0) o.Key("range_m").Num(d.range_m);
						if (d.el_min > -1e8) o.Key("elevation_min_deg").Num(d.el_min / kDeg);
						if (d.el_max < 1e8) o.Key("elevation_max_deg").Num(d.el_max / kDeg);
						o.End('}');
					}
					o.End('}');
				}
				if (!t.last_verified.empty()) o.Key("last_verified").Str(t.last_verified);
				if (t.nearest_same_type >= 0) o.Key("nearest_same_type").Num(t.nearest_same_type);
				o.Key("stale").Bool(t.stale);
				o.End('}').End('}');
			}
			o.End(']').End('}');
			return o.Text();
		}

		std::string OverlayCsv(const Overlay& ov) {
			std::ostringstream o;
			o << "# robot-side totem overlay (spec 19 §6.3), ENU of lat0 " << Protocol::FormatNumber(ov.ref.lat0) << " lon0 " << Protocol::FormatNumber(ov.ref.lon0)
			  << " alt0 " << Protocol::FormatNumber(ov.ref.alt0) << "\nid,type,x,y,z,sigma_h\n";
			for (const auto& t : ov.totems)
				o << t.id << "," << t.type << "," << Protocol::FormatNumber(t.enu[0]) << "," << Protocol::FormatNumber(t.enu[1]) << ","
				  << Protocol::FormatNumber(t.enu[2]) << "," << Protocol::FormatNumber(t.sigma_h) << "\n";
			return o.str();
		}
	}
}
