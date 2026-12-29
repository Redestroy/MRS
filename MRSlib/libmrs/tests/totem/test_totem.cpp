// mrs_totem tests (spec 19 §9): the research note's worked example (breakpoints 53.125 m and
// 133.472 m), round trip, coverage after removing a totem, the rules, refusal for a drone whose
// sensor cannot fly the curve, the mission importers and the generated MRS task.
#include <cmath>
#include <cstring>
#include <string>
#include <vector>
#include "doctest.h"
#include "mrs/algorithms/TaskTree.h"
#include "mrs/protocol/Parser.h"
#include "mrs/protocol/Writer.h"
#include "mrs/totem/Totem.h"

using namespace MRS;
using namespace MRS::Totems;

namespace {
	const Reference kRef{56.9496, 24.1052, 10.0};

	Mission Line(const std::vector<Vec3>& pts, double speed = 5.0) {
		Mission m;
		m.ref = kRef;
		m.source = "test";
		for (const auto& p : pts) {
			Waypoint w;
			w.enu = p;
			w.h = p[2];
			w.speed = speed;
			m.waypoints.push_back(w);
		}
		return m;
	}

	Totem MakeTotem(const std::string& id, const std::string& type, Vec3 p, double sigma = 0.5) {
		Totem t;
		t.id = id;
		t.source_id = id;
		t.type = type;
		t.enu = p;
		t.sigma_h = t.sigma_v = sigma;
		return t;
	}

	void Neighbours(Overlay& ov) {
		for (auto& a : ov.totems) {
			a.nearest_same_type = -1;
			for (const auto& b : ov.totems)
				if (&a != &b && a.type == b.type) {
					const double d = std::hypot(a.enu[0] - b.enu[0], a.enu[1] - b.enu[1]);
					if (a.nearest_same_type < 0 || d < a.nearest_same_type) a.nearest_same_type = d;
				}
		}
	}

	// The worked example: path (0,0) to (200,0), totems T1 (10,20), T2 (90,-30), T3 (180,25).
	Overlay Worked() {
		Overlay ov;
		ov.ref = kRef;
		ov.totems = {MakeTotem("t1", "power_pole", {10, 20, 0}), MakeTotem("t2", "power_pole", {90, -30, 0}), MakeTotem("t3", "mast", {180, 25, 0})};
		Neighbours(ov);
		return ov;
	}

	SensorProfile Camera(double range = 80.0) {
		SensorProfile p;
		p.name = "camera";
		p.range_m = range;
		return p;
	}
}

TEST_CASE("totem: worked example breakpoints (research note step 3)") {
	const auto pieces = LegPieces({0, 0, 0}, {200, 0, 0}, {{10, 20, 0}, {90, -30, 0}, {180, 25, 0}});
	REQUIRE(pieces.size() == 3);
	CHECK(pieces[0].second == 0);
	CHECK(pieces[1].first == doctest::Approx(0.265625).epsilon(1e-12));
	CHECK(pieces[1].second == 1);
	CHECK(pieces[2].first == doctest::Approx(0.667361).epsilon(1e-6));
	CHECK(pieces[2].second == 2);

	const Curve c = BuildCurve(Line({{0, 0, 0}, {200, 0, 0}}), Worked(), Camera());
	REQUIRE(c.segments.size() == 3);
	REQUIRE(c.breakpoints.size() == 2);
	CHECK(c.breakpoints[0] == doctest::Approx(53.125));
	CHECK(c.breakpoints[1] == doctest::Approx(133.472).epsilon(1e-5));
	CHECK(c.segments[0].totem == "t1");
	CHECK(c.segments[1].totem == "t2");
	CHECK(c.segments[2].totem == "t3");
	// Distance to the totem at each segment's far end (the note's table), and the largest one.
	auto end_distance = [](const Segment& g) { return std::hypot(g.points.back().r[0], g.points.back().r[1]); };
	CHECK(end_distance(c.segments[0]) == doctest::Approx(47.54).epsilon(1e-3));
	CHECK(end_distance(c.segments[1]) == doctest::Approx(52.82).epsilon(1e-3));
	CHECK(end_distance(c.segments[2]) == doctest::Approx(32.02).epsilon(1e-3));
	CHECK(c.segments[2].far_distance == doctest::Approx(52.82).epsilon(1e-3));
	// The stored form is the offset from the totem: P(s) - T.
	CHECK(c.segments[0].points.front().r[0] == doctest::Approx(-10));
	CHECK(c.segments[0].points.front().r[1] == doctest::Approx(-20));
	CHECK(c.GapLength() == 0);
}

TEST_CASE("totem: round trip curve to path, also through the curve file") {
	const Overlay ov = Worked();
	const Mission m = Line({{0, 0, 20}, {80, 10, 22}, {150, -15, 25}, {200, 0, 20}});
	const Curve c = BuildCurve(m, ov, Camera());
	const Curve back = ParseCurveJson(CurveJson(c));
	REQUIRE(back.segments.size() == c.segments.size());
	const auto pts = CurveToPath(back, ov);
	// Every waypoint is on the rebuilt path, and every rebuilt point is on the mission path.
	for (const auto& w : m.waypoints) {
		double best = 1e9;
		for (const auto& q : pts) best = std::min(best, std::hypot(q[0] - w.enu[0], q[1] - w.enu[1], q[2] - w.enu[2]));
		CHECK(best < 1e-9);
	}
	for (std::size_t i = 0; i < back.segments.size(); ++i) {
		CHECK(back.segments[i].s0 == c.segments[i].s0);
		CHECK(back.segments[i].s1 == c.segments[i].s1);
		CHECK(back.segments[i].totem == c.segments[i].totem);
	}
}

TEST_CASE("totem: coverage after removing a totem (research note verification)") {
	Overlay ov = Worked();
	ov.totems.erase(ov.totems.begin() + 1);  // T2 gone
	Neighbours(ov);
	const Curve c = BuildCurve(Line({{0, 0, 0}, {200, 0, 0}}), ov, Camera(120.0));
	// T1 and T3 share the path: their breakpoint is where they are equally far.
	REQUIRE(c.segments.size() == 2);
	CHECK(c.segments[0].totem == "t1");
	CHECK(c.segments[1].totem == "t3");
	CHECK(c.GapLength() == 0);
	// With the 80 m camera the middle has no usable totem: a gap is reported, and the
	// totems keep the stretches they can still be seen on.
	const Curve g = BuildCurve(Line({{0, 0, 0}, {200, 0, 0}}), ov, Camera(80.0));
	REQUIRE(g.segments.size() == 3);
	CHECK(g.segments[0].totem == "t1");
	CHECK(g.segments[1].Gap());
	CHECK(g.segments[2].totem == "t3");
	CHECK(g.segments[0].s1 == doctest::Approx(10 + std::sqrt(80.0 * 80 - 400)).epsilon(1e-6));
	CHECK(g.GapLength() > 0);
	bool gap = false;
	for (const auto& s : g.segments) gap = gap || s.Gap();
	CHECK(gap);
	CHECK(!g.resolved.empty());
}

TEST_CASE("totem: ambiguity, view and type rules") {
	SUBCASE("two identical poles closer than twice the gate are not used without ids") {
		Overlay ov = Worked();
		ov.totems.push_back(MakeTotem("t4", "power_pole", {94, -30, 0}));
		Neighbours(ov);
		const Curve c = BuildCurve(Line({{0, 0, 0}, {200, 0, 0}}), ov, Camera());
		for (const auto& s : c.segments) {
			CHECK(s.totem != "t2");
			CHECK(s.totem != "t4");
		}
		SensorProfile id = Camera();
		id.id_capable = true;
		const Curve d = BuildCurve(Line({{0, 0, 0}, {200, 0, 0}}), ov, id);
		bool used = false;
		for (const auto& s : d.segments) used = used || s.totem == "t2" || s.totem == "t4";
		CHECK(used);
	}
	SUBCASE("a forward camera cannot use a totem behind it") {
		SensorProfile fwd = Camera();
		fwd.azimuth_fov = 120.0 * 3.14159265358979 / 180.0;
		const Curve c = BuildCurve(Line({{0, 0, 0}, {200, 0, 0}}), Worked(), fwd);
		const auto f = CheckCurve(c, Worked(), fwd);
		CHECK(f.empty());  // what BuildCurve keeps passes the rules it was built with
		for (const auto& r : c.resolved) CHECK(!r.rule.empty());
		CHECK(!c.resolved.empty());
	}
	SUBCASE("a sensor that does not know the type") {
		SensorProfile poles = Camera();
		poles.types = {"power_pole"};
		const Curve c = BuildCurve(Line({{0, 0, 0}, {200, 0, 0}}), Worked(), poles);
		for (const auto& s : c.segments) CHECK(s.totem != "t3");
	}
}

TEST_CASE("totem: overlap rule slows down at a switch it can only just see") {
	SensorProfile p = Camera(60.0);
	p.confirm_s = 4.0;  // a 4.2 s window at 5 m/s is 21 m
	const Curve c = BuildCurve(Line({{0, 0, 0}, {200, 0, 0}}), Worked(), p);
	bool slowed = false;
	for (const auto& s : c.segments) slowed = slowed || s.speed < 5.0;
	CHECK(slowed);
	CHECK(CheckCurve(c, Worked(), p).empty());
}

TEST_CASE("totem: refusal for a drone whose sensor cannot fly the curve (step 4)") {
	const Overlay ov = Worked();
	const Curve c = BuildCurve(Line({{0, 0, 20}, {200, 0, 20}}), ov, Camera());
	TaskOptions o;
	const TaskResult ok = BuildTask(c, ov, Camera(), o);
	CHECK(ok.ok);
	const TaskResult no = BuildTask(c, ov, Camera(40.0), o);
	CHECK(!no.ok);
	REQUIRE(!no.failures.empty());
	CHECK(no.failures.front().rule == "range");
	CHECK(no.failures.front().segment >= 0);
	o.force = true;
	const TaskResult forced = BuildTask(c, ov, Camera(40.0), o);
	CHECK(!forced.ok);
	CHECK(forced.task.code == "T_S");
}

TEST_CASE("totem: the MRS task is one unbroken chain reading totem fields") {
	const Overlay ov = Worked();
	Mission m = Line({{0, 0, 20}, {100, 0, 20}, {200, 0, 20}});
	m.waypoints[1].actions.push_back({"hold", 3.0});
	m.waypoints[2].actions.push_back({"land", 0.0});
	const Curve c = BuildCurve(m, ov, Camera());
	TaskOptions o;
	o.id = "op.7";
	const TaskResult r = BuildTask(c, ov, Camera(), o);
	REQUIRE(r.ok);
	CHECK(r.totems == std::vector<std::string>{"t1", "t2", "t3"});
	const std::string text = Protocol::Write(r.task);
	CHECK(Protocol::Parse(text).Ok());
	CHECK(text.find("totem.t1.rel.enu.x") != std::string::npos);
	CHECK(text.find("C_W 3") != std::string::npos);
	CHECK(text.find("A_LD 1 0") != std::string::npos);
	// Acquire by GNSS first, then the legs, all bound to one robot: one unit (spec 12 §2.1).
	CHECK(r.task.children.at(2).code == "T_A");
	const auto tree = Algorithms::Decompose(r.task);
	CHECK(tree.units.size() == 1);
	CHECK(tree.units[0] == "op.7");
	// The GNSS form has no totem fields.
	o.frame = Frame::GNSS;
	const TaskResult g = BuildTask(c, ov, Camera(), o);
	CHECK(Protocol::Write(g.task).find("totem.") == std::string::npos);
}

TEST_CASE("totem: QGroundControl plan heights and actions") {
	const std::string plan = R"({"fileType": "Plan", "mission": {"hoverSpeed": 4, "plannedHomePosition": [56.9496, 24.1052, 15], "items": [
	  {"type": "SimpleItem", "command": 22, "frame": 3, "params": [0, 0, 0, null, 0, 0, 20]},
	  {"type": "SimpleItem", "command": 16, "frame": 3, "params": [2, 0, 0, null, 56.9496, 24.1062, 20]},
	  {"type": "SimpleItem", "command": 178, "frame": 2, "params": [1, 7, -1, 0, 0, 0, 0]},
	  {"type": "SimpleItem", "command": 16, "frame": 0, "params": [0, 0, 0, null, 56.9506, 24.1062, 40]},
	  {"type": "SimpleItem", "command": 2000, "frame": 2, "params": [0, 0, 1, 0, 0, 0, 0]},
	  {"type": "ComplexItem", "complexItemType": "survey", "TransectStyleComplexItem": {"Items": [
	     {"type": "SimpleItem", "command": 16, "frame": 3, "params": [0, 0, 0, null, 56.9510, 24.1070, 25]}]}},
	  {"type": "SimpleItem", "command": 21, "frame": 3, "params": [0, 0, 0, null, 0, 0, 0]}]}})";
	const Mission m = ReadQgcPlan(plan, kRef);
	REQUIRE(m.waypoints.size() == 3);
	// Relative to home (15 m AMSL), alt0 is 10 m: 20 m above home is 25 m above alt0.
	CHECK(m.waypoints[0].h == doctest::Approx(25));
	CHECK(m.waypoints[0].speed == doctest::Approx(4));
	CHECK(m.waypoints[0].actions.size() == 1);
	CHECK(m.waypoints[0].actions[0].type == "hold");
	// AMSL 40 m is 30 m above alt0; the speed change applies from here.
	CHECK(m.waypoints[1].h == doctest::Approx(30));
	CHECK(m.waypoints[1].speed == doctest::Approx(7));
	CHECK(m.waypoints[1].actions.at(0).type == "photo");
	CHECK(m.waypoints[2].h == doctest::Approx(30));
	CHECK(m.waypoints[2].actions.at(0).type == "land");
	CHECK(m.waypoints[0].enu[0] == doctest::Approx(60.9).epsilon(0.01));
}

TEST_CASE("totem: GeoJSON mission datums") {
	const std::string line = R"({"type": "Feature", "properties": {"speed": 6, "height_datum": "ellipsoid"},
	  "geometry": {"type": "LineString", "coordinates": [[24.1052, 56.9496, 50], [24.1062, 56.9496, 50]]}})";
	CHECK_THROWS(ReadGeoJsonMission(line, kRef));
	MissionOptions o;
	o.has_geoid_offset = true;
	o.geoid_offset = 21.0;
	const Mission m = ReadGeoJsonMission(line, kRef, o);
	REQUIRE(m.waypoints.size() == 2);
	CHECK(m.waypoints[0].h == doctest::Approx(19));  // 50 - 21 - 10
	CHECK(m.waypoints[1].speed == doctest::Approx(6));
}

TEST_CASE("totem: shapefile PolyLineZ with attributes") {
	auto be = [](std::string& b, std::int32_t v) {
		for (int k = 3; k >= 0; --k) b += static_cast<char>((v >> (8 * k)) & 0xFF);
	};
	auto le = [](std::string& b, std::int32_t v) {
		for (int k = 0; k < 4; ++k) b += static_cast<char>((v >> (8 * k)) & 0xFF);
	};
	auto f64 = [](std::string& b, double d) {
		char c[8];
		std::memcpy(c, &d, 8);
		b.append(c, 8);
	};
	const std::vector<std::array<double, 3>> pts{{24.1052, 56.9496, 20}, {24.1062, 56.9496, 22}, {24.1062, 56.9506, 24}};
	std::string rec;
	le(rec, 13);
	for (int k = 0; k < 4; ++k) f64(rec, 0);
	le(rec, 1);
	le(rec, 3);
	le(rec, 0);
	for (const auto& p : pts) {
		f64(rec, p[0]);
		f64(rec, p[1]);
	}
	f64(rec, 20);
	f64(rec, 24);
	for (const auto& p : pts) f64(rec, p[2]);
	std::string shp;
	be(shp, 9994);
	shp.append(20, '\0');
	be(shp, static_cast<std::int32_t>((100 + 8 + rec.size()) / 2));
	le(shp, 1000);
	le(shp, 13);
	shp.append(64, '\0');
	be(shp, 1);
	be(shp, static_cast<std::int32_t>(rec.size() / 2));
	shp += rec;
	// dBASE: one numeric field "speed" = 8.
	std::string dbf(32, '\0');
	dbf[0] = 3;
	dbf[4] = 1;
	dbf[8] = 65;  // header: 32 + 32 + 1
	dbf[10] = 1 + 4;
	std::string field(32, '\0');
	std::memcpy(&field[0], "SPEED", 5);
	field[11] = 'N';
	field[16] = 4;
	dbf += field;
	dbf += '\x0D';
	dbf += " ";
	dbf += "   8";
	const Mission m = ReadShapefile(shp, dbf, "GEOGCS[\"GCS_WGS_1984\"]", kRef);
	REQUIRE(m.waypoints.size() == 3);
	CHECK(m.waypoints[1].h == doctest::Approx(22));
	CHECK(m.waypoints[2].speed == doctest::Approx(8));
	CHECK(m.waypoints[2].enu[1] == doctest::Approx(111.3).epsilon(0.01));
	CHECK_THROWS(ReadShapefile(shp, dbf, "PROJCS[\"LKS92\"]", kRef));
}

TEST_CASE("totem: overlay ids, datums and staleness") {
	const std::string world = R"({"type": "FeatureCollection", "features": [
	  {"type": "Feature", "id": "T-1", "geometry": {"type": "Point", "coordinates": [24.1053, 56.9497, 12]},
	   "properties": {"type": "mast", "height_datum": "amsl", "last_verified": "2024-01-01"}},
	  {"type": "Feature", "id": "t_1", "geometry": {"type": "Point", "coordinates": [24.1054, 56.9497]},
	   "properties": {"type": "mast", "last_verified": "2026-12-01"}}]})";
	OverlayOptions o;
	o.today = "2026-12-28";
	const Overlay ov = ReadOverlay(world, kRef, o);
	REQUIRE(ov.totems.size() == 2);
	CHECK(ov.totems[0].id == "t_1");
	CHECK(ov.totems[1].id == "t_1_2");
	CHECK(ov.totems[0].h == doctest::Approx(2));  // 12 AMSL - alt0 10
	CHECK(ov.totems[0].stale);
	CHECK(!ov.totems[1].stale);
	CHECK(ov.totems[0].nearest_same_type == doctest::Approx(6.08).epsilon(0.01));
	// The normalized form reads back to the same totems.
	const Overlay again = ReadOverlay(OverlayJson(ov), kRef);
	REQUIRE(again.totems.size() == 2);
	CHECK(again.totems[1].id == "t_1_2");
	CHECK(again.totems[0].enu[0] == doctest::Approx(ov.totems[0].enu[0]));
	CHECK(again.totems[0].stale);
}
