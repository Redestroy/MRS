// Step 2: the GNSS mission shape (spec 19 §3). Every format becomes one ordered list of
// waypoints in ENU, heights above alt0, with the speed of the leg into each waypoint and the
// actions done on arrival.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>

#include "mrs/totem/Totem.h"

namespace MRS {
	namespace Totems {
		namespace {
			std::string ReadFile(const std::string& path, bool required) {
				std::ifstream in(path, std::ios::binary);
				if (!in) {
					if (required) throw JsonError("cannot open " + path);
					return {};
				}
				std::stringstream s;
				s << in.rdbuf();
				return s.str();
			}

			bool EndsWith(const std::string& s, const std::string& end) {
				if (s.size() < end.size()) return false;
				std::string tail = s.substr(s.size() - end.size());
				std::transform(tail.begin(), tail.end(), tail.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
				return tail == end;
			}

			double HeightFrom(double h, Datum d, const Reference& ref, const MissionOptions& o) {
				if (d == Datum::AMSL) return h - ref.alt0;
				if (d == Datum::ELLIPSOID) {
					if (!o.has_geoid_offset) throw JsonError("ellipsoid heights need --geoid-offset (MRS heights are AMSL, spec 00 §2)");
					return h - o.geoid_offset - ref.alt0;
				}
				return h;
			}

			Waypoint Make(const Reference& ref, double lat, double lon, double h, double speed, int item) {
				Waypoint w;
				w.lat = lat;
				w.lon = lon;
				w.h = h;
				const auto e = ref.Geo().ToEnu(lat, lon, ref.alt0 + h);
				w.enu = {e.x, e.y, h};
				w.speed = speed;
				w.source_item = item;
				return w;
			}

			double Param(const Json& params, std::size_t i) {
				if (params.type != Json::Type::Array || i >= params.items.size() || params.items[i].type != Json::Type::Number) return 0.0;
				return params.items[i].n;
			}

			bool ParamIsNumber(const Json& params, std::size_t i) {
				return params.type == Json::Type::Array && i < params.items.size() && params.items[i].type == Json::Type::Number;
			}

			// --- QGroundControl ----------------------------------------------------------------

			struct Qgc {
				const Reference& ref;
				const MissionOptions& o;
				Mission& m;
				double home_amsl = 0.0;
				bool has_home = false;
				double speed = 5.0;
				bool warned_terrain = false;
				int item = 0;

				double Height(double alt, int frame) {
					switch (frame) {
						case 0:  // MAV_FRAME_GLOBAL: AMSL
						case 5:  // GLOBAL_INT
							return alt - ref.alt0;
						case 10:  // GLOBAL_TERRAIN_ALT
						case 11:
							if (!warned_terrain) {
								m.warnings.push_back("terrain-relative heights are treated as above home: MRS v0.1 ground is flat at home (spec 05 §5.1)");
								warned_terrain = true;
							}
							[[fallthrough]];
						default:  // 3 / 6: relative to home
							return (has_home ? home_amsl : ref.alt0) + alt - ref.alt0;
					}
				}

				void Add(double lat, double lon, double h) { m.waypoints.push_back(Make(ref, lat, lon, h, speed, item)); }

				void Action(const std::string& type, double value) {
					if (m.waypoints.empty()) {
						m.warnings.push_back("item " + std::to_string(item) + ": " + type + " before the first waypoint is ignored");
						return;
					}
					m.waypoints.back().actions.push_back({type, value});
				}

				void Simple(const Json& it) {
					const int cmd = static_cast<int>(it.Number("command", 0));
					const int frame = static_cast<int>(it.Number("frame", 3));
					const Json params = it.Has("params") ? it.At("params") : Json{};
					const double lat = Param(params, 4), lon = Param(params, 5);
					const bool has_pos = ParamIsNumber(params, 4) && ParamIsNumber(params, 5) && (lat != 0.0 || lon != 0.0);
					const double alt = ParamIsNumber(params, 6) ? Param(params, 6) : o.altitude;
					switch (cmd) {
						case 16:  // NAV_WAYPOINT
							if (!has_pos) break;
							Add(lat, lon, Height(alt, frame));
							if (Param(params, 0) > 0) Action("hold", Param(params, 0));
							break;
						case 19:  // NAV_LOITER_TIME
							if (has_pos) Add(lat, lon, Height(alt, frame));
							Action("hold", Param(params, 0));
							break;
						case 17:  // NAV_LOITER_UNLIM
							if (has_pos) Add(lat, lon, Height(alt, frame));
							m.warnings.push_back("item " + std::to_string(item) + ": unlimited loiter becomes a 0 s hold");
							Action("hold", 0.0);
							break;
						case 22:  // NAV_TAKEOFF: the Acquire leaf takes off; keep a position if it has one
							if (has_pos) Add(lat, lon, Height(alt, frame));
							break;
						case 21:  // NAV_LAND
							if (has_pos) Add(lat, lon, m.waypoints.empty() ? Height(alt, frame) : m.waypoints.back().h);
							Action("land", 0.0);
							break;
						case 20:  // NAV_RETURN_TO_LAUNCH
							if (has_home && !m.waypoints.empty())
								m.waypoints.push_back(Make(ref, home_lat, home_lon, m.waypoints.back().h, speed, item));
							Action("land", 0.0);
							m.warnings.push_back("item " + std::to_string(item) + ": return to launch becomes a leg home and a landing");
							break;
						case 178:  // DO_CHANGE_SPEED
							if (Param(params, 1) > 0) speed = Param(params, 1);
							break;
						case 203:   // DO_DIGICAM_CONTROL
						case 2000:  // IMAGE_START_CAPTURE
							Action("photo", 1.0);
							break;
						default:
							m.warnings.push_back("item " + std::to_string(item) + ": command " + std::to_string(cmd) + " is not used");
					}
				}

				double home_lat = 0.0, home_lon = 0.0;

				void Item(const Json& it) {
					++item;
					const std::string type = it.String("type", "");
					if (type == "SimpleItem") {
						Simple(it);
					} else if (type == "ComplexItem") {
						const std::string kind = it.String("complexItemType", "complex");
						const Json* ts = it.Has("TransectStyleComplexItem") ? &it.At("TransectStyleComplexItem") : nullptr;
						if (ts && ts->Has("Items") && !ts->At("Items").items.empty()) {
							for (const auto& sub : ts->At("Items").items) Simple(sub);
						} else if (it.Has("VisualTransectPoints") || (ts && ts->Has("VisualTransectPoints"))) {
							const Json& pts = it.Has("VisualTransectPoints") ? it.At("VisualTransectPoints") : ts->At("VisualTransectPoints");
							double alt = o.altitude;
							if (ts && ts->Has("CameraCalc")) alt = ts->At("CameraCalc").Number("DistanceToSurface", alt);
							for (const auto& p : pts.items)
								if (p.items.size() >= 2) Add(p.items[0].n, p.items[1].n, Height(alt, 3));
							m.warnings.push_back("item " + std::to_string(item) + ": " + kind + " flown along its visual transect points");
						} else {
							m.warnings.push_back("item " + std::to_string(item) + ": " + kind + " has no transect items and is skipped");
						}
					} else {
						m.warnings.push_back("item " + std::to_string(item) + ": unknown item type \"" + type + "\"");
					}
				}
			};

			// --- shapefile ---------------------------------------------------------------------

			std::int32_t LeI32(const std::string& b, std::size_t at) {
				if (at + 4 > b.size()) throw JsonError("shapefile: truncated");
				std::uint32_t v = 0;
				for (int k = 3; k >= 0; --k) v = (v << 8) | static_cast<unsigned char>(b[at + static_cast<std::size_t>(k)]);
				return static_cast<std::int32_t>(v);
			}
			std::int32_t BeI32(const std::string& b, std::size_t at) {
				if (at + 4 > b.size()) throw JsonError("shapefile: truncated");
				std::uint32_t v = 0;
				for (int k = 0; k < 4; ++k) v = (v << 8) | static_cast<unsigned char>(b[at + static_cast<std::size_t>(k)]);
				return static_cast<std::int32_t>(v);
			}
			double LeF64(const std::string& b, std::size_t at) {
				if (at + 8 > b.size()) throw JsonError("shapefile: truncated");
				std::uint64_t v = 0;
				for (int k = 7; k >= 0; --k) v = (v << 8) | static_cast<unsigned char>(b[at + static_cast<std::size_t>(k)]);
				double d;
				std::memcpy(&d, &v, sizeof d);
				return d;
			}

			// dBASE III attributes: one map per record, keys lower-case.
			std::vector<std::map<std::string, std::string>> ReadDbf(const std::string& b) {
				std::vector<std::map<std::string, std::string>> rows;
				if (b.size() < 32) return rows;
				const std::uint32_t n = static_cast<std::uint32_t>(LeI32(b, 4));
				const std::size_t header = static_cast<unsigned char>(b[8]) | (static_cast<std::size_t>(static_cast<unsigned char>(b[9])) << 8);
				const std::size_t rec = static_cast<unsigned char>(b[10]) | (static_cast<std::size_t>(static_cast<unsigned char>(b[11])) << 8);
				struct F {
					std::string name;
					std::size_t len;
				};
				std::vector<F> fields;
				for (std::size_t at = 32; at + 32 <= header && b[at] != 0x0D; at += 32) {
					std::string name(b.data() + at, strnlen(b.data() + at, 11));
					std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
					fields.push_back({name, static_cast<unsigned char>(b[at + 16])});
				}
				for (std::uint32_t r = 0; r < n; ++r) {
					std::size_t at = header + r * rec;
					if (at + rec > b.size()) break;
					std::map<std::string, std::string> row;
					++at;  // deletion flag
					for (const auto& f : fields) {
						std::string v = b.substr(at, f.len);
						v.erase(0, v.find_first_not_of(' '));
						v.erase(v.find_last_not_of(' ') + 1);
						row[f.name] = v;
						at += f.len;
					}
					rows.push_back(row);
				}
				return rows;
			}

			double Attr(const std::map<std::string, std::string>& row, std::initializer_list<const char*> keys, double fallback, bool& found) {
				for (const char* k : keys) {
					auto it = row.find(k);
					if (it != row.end() && !it->second.empty()) {
						try {
							found = true;
							return std::stod(it->second);
						} catch (...) {
						}
					}
				}
				found = false;
				return fallback;
			}
		}

		Mission ReadQgcPlan(const std::string& text, const Reference& ref, const MissionOptions& o) {
			const Json root = Generators::ParseJson(text);
			if (root.String("fileType", "") != "Plan") throw JsonError("QGroundControl plan: fileType is not \"Plan\"");
			const Json& mission = root.At("mission");
			Mission m;
			m.format = "qgc";
			m.ref = ref;
			Qgc q{ref, o, m};
			q.speed = mission.Number("hoverSpeed", mission.Number("cruiseSpeed", o.speed));
			if (mission.Has("plannedHomePosition")) {
				const Json& h = mission.At("plannedHomePosition");
				if (h.items.size() >= 3) {
					q.has_home = true;
					q.home_lat = h.items[0].n;
					q.home_lon = h.items[1].n;
					q.home_amsl = h.items[2].n;
				}
			}
			if (!q.has_home) m.warnings.push_back("no plannedHomePosition: relative heights are taken above alt0");
			for (const auto& it : mission.At("items").items) q.Item(it);
			return m;
		}

		Mission ReadGeoJsonMission(const std::string& text, const Reference& ref, const MissionOptions& o) {
			const Json root = Generators::ParseJson(text);
			const Json* line = nullptr;
			Json props;
			std::vector<const Json*> stack{&root};
			while (!stack.empty() && !line) {
				const Json* j = stack.back();
				stack.pop_back();
				const std::string type = j->String("type", "");
				if (type == "FeatureCollection") {
					const auto& fs = j->At("features").items;
					for (auto it = fs.rbegin(); it != fs.rend(); ++it) stack.push_back(&*it);
				} else if (type == "Feature") {
					const Json& g = j->At("geometry");
					if (g.String("type", "") == "LineString") {
						line = &g;
						if (j->Has("properties")) props = j->At("properties");
					}
				} else if (type == "LineString") {
					line = j;
				}
			}
			if (!line) throw JsonError("GeoJSON mission: no LineString");
			Mission m;
			m.format = "geojson";
			m.ref = ref;
			Datum d = o.datum;
			if (props.Has("height_datum") && !ParseDatum(props.At("height_datum").s, d)) throw JsonError("GeoJSON mission: unknown height_datum");
			const double speed = props.Number("speed", o.speed), alt = props.Number("altitude", o.altitude);
			int k = 0;
			for (const auto& p : line->At("coordinates").items) {
				if (p.items.size() < 2) throw JsonError("GeoJSON mission: a position needs lon and lat");
				const double h = p.items.size() >= 3 ? HeightFrom(p.items[2].n, d, ref, o) : alt;
				m.waypoints.push_back(Make(ref, p.items[1].n, p.items[0].n, h, speed, k++));
			}
			if (props.Has("land") && props.At("land").b && !m.waypoints.empty()) m.waypoints.back().actions.push_back({"land", 0});
			return m;
		}

		Mission ReadShapefile(const std::string& shp, const std::string& dbf, const std::string& prj, const Reference& ref, const MissionOptions& o) {
			if (prj.find("PROJCS") != std::string::npos)
				throw JsonError("shapefile: projected coordinates (.prj has PROJCS); reproject to WGS 84 (EPSG:4326) first");
			if (shp.size() < 100 || BeI32(shp, 0) != 9994) throw JsonError("shapefile: not a .shp file");
			const auto rows = ReadDbf(dbf);
			Mission m;
			m.format = "shp";
			m.ref = ref;
			if (prj.empty()) m.warnings.push_back("shapefile: no .prj, coordinates taken as WGS 84 longitude, latitude");
			struct Pt {
				double x, y, z;
				bool has_z;
				double order;
				std::size_t rec;
			};
			std::vector<Pt> pts;
			std::size_t at = 100, rec = 0;
			int parts_seen = 0;
			while (at + 8 <= shp.size()) {
				const std::size_t len = static_cast<std::size_t>(BeI32(shp, at + 4)) * 2;
				const std::size_t c = at + 8;
				at = c + len;
				const int type = LeI32(shp, c);
				const auto row = rec < rows.size() ? rows[rec] : std::map<std::string, std::string>{};
				bool found = false;
				const double order = Attr(row, {"seq", "order", "index"}, static_cast<double>(rec), found);
				if (type == 1 || type == 11 || type == 21) {  // Point, PointZ, PointM
					pts.push_back({LeF64(shp, c + 4), LeF64(shp, c + 12), type == 11 ? LeF64(shp, c + 20) : 0.0, type == 11, order, rec});
				} else if (type == 3 || type == 13 || type == 23 || type == 8 || type == 18) {  // PolyLine(Z/M), MultiPoint(Z)
					const bool multipoint = type == 8 || type == 18;
					const int nparts = multipoint ? 0 : LeI32(shp, c + 36);
					const int npts = LeI32(shp, c + (multipoint ? 36 : 40));
					const std::size_t p0 = c + (multipoint ? 40 : 44) + static_cast<std::size_t>(nparts) * 4;
					const bool z = type == 13 || type == 18;
					const std::size_t z0 = p0 + static_cast<std::size_t>(npts) * 16 + 16;
					parts_seen += std::max(1, nparts);
					for (int k = 0; k < npts; ++k)
						pts.push_back({LeF64(shp, p0 + static_cast<std::size_t>(k) * 16), LeF64(shp, p0 + static_cast<std::size_t>(k) * 16 + 8),
						               z ? LeF64(shp, z0 + static_cast<std::size_t>(k) * 8) : 0.0, z, order + k * 1e-6, rec});
				} else if (type != 0) {
					throw JsonError("shapefile: shape type " + std::to_string(type) + " is not a point or a line");
				}
				++rec;
			}
			if (parts_seen > 1) m.warnings.push_back("shapefile: " + std::to_string(parts_seen) + " line parts joined in file order");
			std::stable_sort(pts.begin(), pts.end(), [](const Pt& a, const Pt& b) { return a.order < b.order; });
			int k = 0;
			for (const auto& p : pts) {
				const auto row = p.rec < rows.size() ? rows[p.rec] : std::map<std::string, std::string>{};
				bool has_alt = false, has_speed = false, has_hold = false;
				const double alt = Attr(row, {"alt", "altitude", "height", "h"}, o.altitude, has_alt);
				const double speed = Attr(row, {"speed", "spd", "v"}, o.speed, has_speed);
				const double hold = Attr(row, {"hold", "wait"}, 0.0, has_hold);
				const double h = p.has_z ? HeightFrom(p.z, o.datum, ref, o) : (has_alt ? HeightFrom(alt, o.datum, ref, o) : o.altitude);
				m.waypoints.push_back(Make(ref, p.y, p.x, h, speed, k++));
				if (has_hold && hold > 0) m.waypoints.back().actions.push_back({"hold", hold});
			}
			return m;
		}

		Mission ReadMission(const std::string& path, const Reference& ref, const MissionOptions& o) {
			Mission m;
			if (EndsWith(path, ".plan")) m = ReadQgcPlan(ReadFile(path, true), ref, o);
			else if (EndsWith(path, ".mission.json")) m = ParseMissionJson(ReadFile(path, true));
			else if (EndsWith(path, ".geojson") || EndsWith(path, ".json")) m = ReadGeoJsonMission(ReadFile(path, true), ref, o);
			else if (EndsWith(path, ".shp")) {
				const std::string base = path.substr(0, path.size() - 4);
				std::string dbf = ReadFile(base + ".dbf", false);
				if (dbf.empty()) dbf = ReadFile(base + ".DBF", false);
				std::string prj = ReadFile(base + ".prj", false);
				if (prj.empty()) prj = ReadFile(base + ".PRJ", false);
				m = ReadShapefile(ReadFile(path, true), dbf, prj, ref, o);
			} else {
				throw JsonError("unknown mission format: " + path + " (expected .plan, .geojson, .json, .shp or .mission.json)");
			}
			if (m.source.empty()) m.source = path;
			// Drop waypoints that repeat the previous one horizontally (a climb in place).
			std::vector<Waypoint> kept;
			for (auto& w : m.waypoints) {
				if (!kept.empty() && std::hypot(w.enu[0] - kept.back().enu[0], w.enu[1] - kept.back().enu[1]) < 0.01) {
					for (auto& a : w.actions) kept.back().actions.push_back(a);
					kept.back().enu[2] = w.enu[2];
					kept.back().h = w.h;
					continue;
				}
				kept.push_back(w);
			}
			m.waypoints = kept;
			if (m.waypoints.size() < 2) throw JsonError("mission " + path + ": needs at least two waypoints");
			return m;
		}

		std::string MissionJson(const Mission& m) {
			JsonOut o;
			o.Begin('{').Key("format").Str("mrs_totem.mission").Key("source").Str(m.source).Key("source_format").Str(m.format);
			o.Key("reference").Begin('{').Key("lat0").Num(m.ref.lat0).Key("lon0").Num(m.ref.lon0).Key("alt0").Num(m.ref.alt0).End('}');
			o.Key("height").Str("metres above alt0");
			o.Key("warnings").Begin('[');
			for (const auto& w : m.warnings) o.Str(w);
			o.End(']').Key("waypoints").Begin('[');
			for (const auto& w : m.waypoints) {
				o.Begin('{').Key("lat").Num(w.lat).Key("lon").Num(w.lon).Key("h").Num(w.h).Key("enu").Vec(w.enu).Key("speed").Num(w.speed);
				o.Key("source_item").Num(w.source_item).Key("actions").Begin('[');
				for (const auto& a : w.actions) o.Begin('{').Key("type").Str(a.type).Key("value").Num(a.value).End('}');
				o.End(']').End('}');
			}
			o.End(']').End('}');
			return o.Text();
		}

		Mission ParseMissionJson(const std::string& text) {
			const Json j = Generators::ParseJson(text);
			if (j.String("format", "") != "mrs_totem.mission") throw JsonError("not a mrs_totem mission file");
			Mission m;
			m.source = j.String("source", "");
			m.format = j.String("source_format", "mission");
			const Json& r = j.At("reference");
			m.ref = {r.Number("lat0", 0), r.Number("lon0", 0), r.Number("alt0", 0)};
			for (const auto& w : j.At("warnings").items) m.warnings.push_back(w.s);
			for (const auto& w : j.At("waypoints").items) {
				Waypoint p;
				p.lat = w.Number("lat", 0);
				p.lon = w.Number("lon", 0);
				p.h = w.Number("h", 0);
				const Json& e = w.At("enu");
				p.enu = {e.items.at(0).n, e.items.at(1).n, e.items.at(2).n};
				p.speed = w.Number("speed", 5);
				p.source_item = static_cast<int>(w.Number("source_item", -1));
				for (const auto& a : w.At("actions").items) p.actions.push_back({a.String("type", ""), a.Number("value", 0)});
				m.waypoints.push_back(p);
			}
			return m;
		}
	}
}
