#pragma once
// Totem-referenced missions (spec 19): a GNSS mission re-expressed relative to mapped landmarks
// ("totems") that an onboard sensor can identify. Four steps, each with its own file:
//   1. overlay  - the totems, normalized (ids, ENU, uncertainty, nearest same-type neighbour)
//   2. mission  - one normalized path from a QGroundControl plan, a GeoJSON line or a shapefile
//   3. curve    - the path cut at the Voronoi breakpoints of the totems, each segment stored
//                 relative to one totem, checked against a sensor profile
//   4. task     - one MRS task (spec 03) for a drone with a given sensor, or a refusal
#include <array>
#include <map>
#include <string>
#include <vector>

#include "mrs/generators/GeoJson.h"
#include "mrs/protocol/Record.h"
#include "mrs/world/GeoReference.h"

namespace MRS {
	namespace Totems {
		using Vec3 = std::array<double, 3>;  // ENU metres
		using Generators::Json;
		using Generators::JsonError;

		// The mission's geo reference (spec 06 §6). Heights in this tool are metres above alt0.
		struct Reference {
			double lat0 = 0.0, lon0 = 0.0, alt0 = 0.0;  // deg, deg, m AMSL
			Environment::GeoReference Geo() const { return {lat0, lon0, alt0}; }
		};
		// Reads lat0 lon0 alt0 from the H_M record of a mission header text.
		Reference ReadHeader(const std::string& text);

		// Height datums an input may use. MRS works in metres above alt0 (C1 in the plan).
		enum class Datum { REF, AMSL, ELLIPSOID };
		bool ParseDatum(const std::string& s, Datum& d);
		const char* DatumName(Datum d);

		// --- step 1: overlay -------------------------------------------------------------------

		struct Detectability {
			double range_m = -1.0;           // < 0: no limit of its own
			double el_min = -1e9, el_max = 1e9;  // rad, from drone to totem
		};

		struct Totem {
			std::string id;                  // field-path safe: [a-z][a-z0-9_]* (spec 05 §2)
			std::string source_id;           // as in the world model
			std::string type;                // class, e.g. power_pole
			Vec3 enu{0, 0, 0};               // the reference point, z above alt0
			double lat = 0, lon = 0, h = 0;  // deg, deg, m above alt0
			double sigma_h = 1.0, sigma_v = 1.0;  // m
			std::string reference_point = "base_centre";
			Json shape_model;                // kept as given
			std::map<std::string, Detectability> detectable_by;  // per sensor type; empty: any
			std::string last_verified;       // YYYY-MM-DD, or empty
			double nearest_same_type = -1.0; // m, horizontal; < 0: none
			bool stale = false;
		};

		struct Overlay {
			Reference ref;
			std::vector<Totem> totems;
			std::vector<std::string> warnings;
			const Totem* Find(const std::string& id) const;
		};

		struct OverlayOptions {
			double geoid_offset = 0.0;  // m, geoid above ellipsoid; needed for Datum::ELLIPSOID
			bool has_geoid_offset = false;
			std::string today;          // YYYY-MM-DD for staleness; empty: no check
			int max_age_days = 365;
		};

		// Reads a world model or a normalized overlay: GeoJSON Points with properties id, type,
		// position_sigma {h, v}, height_datum (ref|amsl|ellipsoid), reference_point, shape_model,
		// detectable_by {sensor_type: {range_m, elevation_min_deg, elevation_max_deg}},
		// last_verified. Throws JsonError.
		Overlay ReadOverlay(const std::string& geojson, const Reference& ref, const OverlayOptions& o = {});
		// The normalized overlay as GeoJSON (heights above alt0, datum "ref", nearest_same_type added).
		std::string OverlayJson(const Overlay& ov);
		// The robot-side overlay (spec 19 §6.3): CSV "id,type,x,y,z,sigma_h" in ENU, read by ParseTotemCsv.
		std::string OverlayCsv(const Overlay& ov);
		// Only the listed totems (the subset a task uses, C6/D2).
		Overlay Subset(const Overlay& ov, const std::vector<std::string>& ids);
		// "T-17" -> "t_17"; unique within the overlay.
		std::string SafeId(const std::string& id);

		// --- sensor profile --------------------------------------------------------------------

		struct SensorProfile {
			std::string name = "sensor";
			std::string sensor_type = "camera";
			std::vector<std::string> types;   // totem types it recognizes; empty: all
			double range_m = 100.0;
			double azimuth_fov = 6.283185307179586;  // rad, centred on the direction of travel
			double el_min = -1.5707963267948966, el_max = 1.5707963267948966;  // rad
			bool id_capable = false;          // reports the totem id itself
			double rate_hz = 2.0;
			double latency_s = 0.2;
			double confirm_s = 1.0;           // time both totems must be seen at a switch
			double sigma_m = 0.5;             // position uncertainty of one observation
			double max_coast_s = 10.0;        // longest allowed time without an observation
			bool Recognizes(const Totem& t) const;
			double RangeFor(const Totem& t) const;
		};
		// JSON keys: name, sensor_type, types, range_m, azimuth_fov_deg, elevation_min_deg,
		// elevation_max_deg, id_capable, rate_hz, latency_s, confirm_s, sigma_m, max_coast_s.
		SensorProfile ReadSensorProfile(const std::string& json);
		std::string SensorProfileJson(const SensorProfile& p);

		// --- step 2: mission -------------------------------------------------------------------

		struct MissionAction {
			std::string type;  // hold (value s), photo (value shots), land
			double value = 0.0;
		};

		struct Waypoint {
			Vec3 enu{0, 0, 0};
			double lat = 0, lon = 0, h = 0;      // h above alt0
			double speed = 5.0;                  // m/s on the leg that ends here
			std::vector<MissionAction> actions;  // done on arrival
			int source_item = -1;                // item index in the source file
		};

		struct Mission {
			std::string source, format;          // file and format (qgc, geojson, shp, mission)
			Reference ref;
			std::vector<Waypoint> waypoints;     // the legs are consecutive pairs
			std::vector<std::string> warnings;
		};

		struct MissionOptions {
			double speed = 5.0;           // m/s when the source has none
			double altitude = 20.0;       // m above alt0 when the source has none
			Datum datum = Datum::REF;     // for GeoJSON / shapefile heights
			double geoid_offset = 0.0;
			bool has_geoid_offset = false;
		};

		// The format is chosen from the extension: .plan (QGroundControl), .geojson/.json, .shp
		// (a .dbf and .prj next to it are read when present), or .mission.json (this tool's own).
		Mission ReadMission(const std::string& path, const Reference& ref, const MissionOptions& o = {});
		Mission ReadQgcPlan(const std::string& text, const Reference& ref, const MissionOptions& o = {});
		Mission ReadGeoJsonMission(const std::string& text, const Reference& ref, const MissionOptions& o = {});
		Mission ReadShapefile(const std::string& shp, const std::string& dbf, const std::string& prj, const Reference& ref,
		                      const MissionOptions& o = {});
		std::string MissionJson(const Mission& m);
		Mission ParseMissionJson(const std::string& text);

		// --- step 3: totem curve ---------------------------------------------------------------

		struct CurvePoint {
			double s = 0.0;  // horizontal distance along the path, m
			Vec3 r{0, 0, 0}; // relative to the segment's totem (gap: absolute ENU)
		};

		struct Segment {
			std::string totem;               // empty: a gap
			double s0 = 0.0, s1 = 0.0;
			std::vector<CurvePoint> points;  // start, inner vertices, end
			double speed = 5.0;              // m/s, possibly lowered by the overlap rule
			double look_ahead_s = 0.0;       // start looking for the next totem here
			double far_distance = 0.0;       // m, 3D, the largest distance to the totem
			bool Gap() const { return totem.empty(); }
		};

		struct Failure {
			int segment = -1;  // index into Curve::segments, -1 for the whole task
			std::string rule;  // range, view, overlap, ambiguity, min_length, coverage, coast, type
			std::string totem;
			std::string detail;
			double s0 = -1.0, s1 = -1.0;  // the stretch where the rule fails, when it is narrower than the segment
		};

		struct Curve {
			std::string mission_source, sensor;
			Reference ref;
			double length = 0.0;
			std::vector<Waypoint> path;      // the mission's waypoints, for actions and speeds
			std::vector<Segment> segments;
			std::vector<double> breakpoints; // s of every totem change
			std::vector<Failure> resolved;   // rule failures fixed by another totem or a gap
			std::vector<std::string> warnings;
			double GapLength() const;
		};

		struct CurveOptions {
			double gate_k = 3.0;        // matching gate = k * sqrt(sigma_totem^2 + sigma_m^2 + sigma_nav^2)
			double sigma_nav = 1.0;     // m, the drone's own position error when predicting a totem
			double view_step = 1.0;     // m between view samples
			double min_speed = 1.0;     // m/s: the overlap rule may slow down to this
			bool drop_stale = false;
			int max_iterations = 2000;
		};

		Curve BuildCurve(const Mission& m, const Overlay& ov, const SensorProfile& p, const CurveOptions& o = {});
		// Every rule of step 3 for one sensor on an existing curve (step 4), without reassigning.
		std::vector<Failure> CheckCurve(const Curve& c, const Overlay& ov, const SensorProfile& p, const CurveOptions& o = {});
		std::string CurveJson(const Curve& c);
		Curve ParseCurveJson(const std::string& text);
		// The path rebuilt from the curve (ENU, one point per curve point): the round-trip test.
		std::vector<Vec3> CurveToPath(const Curve& c, const Overlay& ov);
		// The breakpoints of one straight horizontal leg A->B for totems T (the research note's
		// formula, exact): pairs of (fraction u where the totem starts, totem index).
		std::vector<std::pair<double, std::size_t>> LegPieces(const Vec3& a, const Vec3& b, const std::vector<Vec3>& totems);

		// --- step 4: MRS task ------------------------------------------------------------------

		enum class Frame { TOTEM, GNSS };

		struct TaskOptions {
			std::string id = "op.1";
			double priority = 1.0;
			double tol_xy = 1.5, tol_z = 1.0;  // m, at each leg end (spec 11 §3.2)
			Frame frame = Frame::TOTEM;
			bool force = false;                // write the task even with failures
			CurveOptions curve;
		};

		struct TaskResult {
			bool ok = false;
			Protocol::Record task;
			std::vector<Failure> failures;
			std::vector<std::string> totems;   // ids the task reads
			std::vector<std::string> notes;    // one line per segment, for the file's comment
		};

		TaskResult BuildTask(const Curve& c, const Overlay& ov, const SensorProfile& p, const TaskOptions& o = {});
		std::string FailuresJson(const std::vector<Failure>& f, const std::string& sensor);

		// --- JSON output -----------------------------------------------------------------------

		// A small writer: numbers in shortest round-trip form, strings escaped.
		class JsonOut {
		public:
			JsonOut& Begin(char open);            // '{' or '['
			JsonOut& End(char close);
			JsonOut& Key(const std::string& k);
			JsonOut& Str(const std::string& s);
			JsonOut& Num(double v);
			JsonOut& Bool(bool b);
			JsonOut& Null();
			JsonOut& Raw(const std::string& json);
			JsonOut& Vec(const Vec3& v);
			std::string Text() const { return out_ + "\n"; }

		private:
			void Sep();
			std::string out_;
			std::vector<bool> first_;
			bool after_key_ = false;
			int depth_ = 0;
		};
		std::string JsonText(const Json& j);  // a parsed value written back
	}
}
