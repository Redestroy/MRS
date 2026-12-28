// Totem flights in QuadSim (spec 19 §8, the research note's verification table): straight
// flight, map error, lost totem, wrong match and sensor swap.
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include "doctest.h"
#include "mrs/generators/Generators.h"
#include "mrs/totem/Flight.h"

using namespace MRS;
using namespace MRS::Totems;

namespace {
	std::string Read(const std::string& p) {
		std::ifstream in(p, std::ios::binary);
		std::stringstream s;
		s << in.rdbuf();
		return s.str();
	}

	const char* kHeader = "H: H_M totem1 56.9496 24.1052 10 -300 800 -300 300 120 20 3 120 1 1 0 0 0/\n";

	Overlay WorkedOverlay() {
		Overlay ov;
		ov.ref = {56.9496, 24.1052, 10};
		auto add = [&](const char* id, const char* type, double x, double y) {
			Totem t;
			t.id = id;
			t.source_id = id;
			t.type = type;
			t.enu = {x, y, 0};
			t.sigma_h = t.sigma_v = 0.5;
			ov.totems.push_back(t);
		};
		add("t1", "power_pole", 10, 20);
		add("t2", "power_pole", 90, -30);
		add("t3", "mast", 180, 25);
		for (auto& a : ov.totems)
			for (const auto& b : ov.totems)
				if (&a != &b && a.type == b.type) a.nearest_same_type = std::hypot(a.enu[0] - b.enu[0], a.enu[1] - b.enu[1]);
		return ov;
	}

	// The worked example at 20 m, as a task, and a flight spec around it.
	FlightSpec Worked(Curve& curve, Frame frame = Frame::TOTEM) {
		const Overlay ov = WorkedOverlay();
		Mission m;
		m.ref = ov.ref;
		for (const auto& p : std::vector<Vec3>{{0, 0, 20}, {200, 0, 20}}) {
			Waypoint w;
			w.enu = p;
			w.h = 20;
			w.speed = 5;
			m.waypoints.push_back(w);
		}
		SensorProfile p;
		p.range_m = 80;
		p.el_max = -0.05;
		curve = BuildCurve(m, ov, p);
		TaskOptions o;
		o.frame = frame;
		const TaskResult t = BuildTask(curve, ov, p, o);
		REQUIRE(t.ok);
		FlightSpec s;
		s.timeline = Generators::Timeline({{1.0, t.task}});
		s.header = kHeader;
		const std::string ex = MRS_SPEC_EXAMPLES;
		s.definition = Read(ex + "/mavic_webots.mrsd");
		s.port_map = Read(ex + "/mavic_webots.mrsp");
		s.behaviours_path = ex + "/uav_behaviours.mrsb";
		for (const auto& tt : ov.totems) s.world.push_back({tt.id, tt.type, tt.enu});
		s.totem.map = MapOf(ov);
		s.sensor = {{"range_m", 80}, {"report_id", 0}, {"noise_range_m", 0.3}, {"noise_dir", 0.0175}};
		s.path = {{0, 0, 20}, {200, 0, 20}};
		s.segments = curve.segments;
		s.time_limit = 300;
		return s;
	}
}

TEST_CASE("totem flight: straight flight with a correct map stays on the path through both switches") {
	Curve c;
	FlightSpec s = Worked(c);
	const FlightResult r = Fly(s);
	MESSAGE(FlightJson(r));
	CHECK(r.done);
	CHECK(r.max_dev < 1.5);
	CHECK(r.residual.count("t2"));
	CHECK(r.residual.count("t3"));
}

// The spec 19 §9 scenarios on the worked example. Each prints its FlightJson.
TEST_CASE("totem flight: GNSS drift moves a GNSS-frame flight off the path, not a totem-frame one") {
	Curve c;
	FlightSpec totem = Worked(c), gnss = Worked(c, Frame::GNSS);
	totem.quad.gps_drift = gnss.quad.gps_drift = {0.08, 0.08, 0};
	const FlightResult a = Fly(totem), b = Fly(gnss);
	MESSAGE("totem frame " << FlightJson(a));
	MESSAGE("gnss frame " << FlightJson(b));
	REQUIRE(a.done);
	REQUIRE(b.done);
	CHECK(a.gnss_error_end > 4.0);  // the drift is real in both
	CHECK(a.max_dev < 1.5);
	CHECK(b.max_dev > 2.5);
	CHECK(b.segments.back().mean_lateral < -2.0);  // drift (+x, +y) along +x: the robot ends up to the right
}

TEST_CASE("totem flight: a map error shows as the baseline residual and shifts the legs it anchors") {
	Curve c;
	FlightSpec s = Worked(c);
	s.sensor["noise_dir"] = 0.005;
	s.world[1].pos = {91, -28, 0};  // t2 stands 2.24 m from its map position
	const FlightResult r = Fly(s);
	MESSAGE(FlightJson(r));
	REQUIRE(r.done);
	REQUIRE(r.residual.count("t2"));
	CHECK(r.residual.at("t2") == doctest::Approx(std::sqrt(5.0)).epsilon(0.3));
	// The t2 segment flies the totem, not the map: its legs aim at t2 + offset, so the shift grows
	// along the leg (spec 19 §7.3, C10).
	CHECK(r.segments[1].mean_lateral > 0.5);
	CHECK(std::fabs(r.segments[0].mean_lateral) < 0.5);
}

TEST_CASE("totem flight: a lookalike next to a totem is rejected, not matched") {
	Curve c;
	FlightSpec s = Worked(c);
	s.world.push_back({"fake", "power_pole", {94, -30, 0}});
	const FlightResult r = Fly(s);
	MESSAGE(FlightJson(r));
	REQUIRE(r.done);
	CHECK(r.rejected > 10);
	CHECK(r.max_dev < 1.5);
}

TEST_CASE("totem flight: losing the totem past the coast limit fails the leg, and the task is retried") {
	Curve c;
	SUBCASE("3 s, inside the coast limit") {
		FlightSpec s = Worked(c);
		s.blind = {25, 28};
		const FlightResult r = Fly(s);
		MESSAGE(FlightJson(r));
		CHECK(r.done);
		CHECK(r.attempts == 1);
		CHECK(r.failures.empty());
	}
	SUBCASE("35 s, past it") {
		FlightSpec s = Worked(c);
		s.blind = {25, 60};
		const FlightResult r = Fly(s);
		MESSAGE(FlightJson(r));
		REQUIRE(!r.failures.empty());
		CHECK(r.failures[0].find("MISSING_FIELD") != std::string::npos);
		CHECK(r.attempts == 2);
		CHECK(r.done);  // flown again once the totems are back
	}
}

TEST_CASE("totem flight: the same task flies with another sensor (ids, 5 Hz, latency)") {
	Curve c;
	FlightSpec s = Worked(c);
	s.sensor = {{"range_m", 100}, {"report_id", 1}, {"noise_range_m", 1.0}, {"noise_dir", 0.005}, {"latency_s", 0.3}};
	s.sensor_rate_hz = 5;
	const FlightResult r = Fly(s);
	MESSAGE(FlightJson(r));
	CHECK(r.done);
	CHECK(r.max_dev < 1.0);
}

TEST_CASE("totem flight: a GNSS outage is flown on totems and a barometer") {
	Curve c;
	FlightSpec s = Worked(c);
	s.quad.gps_outages = {{22, 1000}};
	s.barometer = true;
	const FlightResult r = Fly(s);
	MESSAGE(FlightJson(r));
	CHECK(r.done);
	CHECK(r.max_dev < 1.5);
}

TEST_CASE("totem flight: without a barometer a GNSS outage loses the height, and the robot lands") {
	Curve c;
	FlightSpec s = Worked(c);
	s.quad.gps_outages = {{22, 1000}};
	const FlightResult r = Fly(s);
	MESSAGE(FlightJson(r));
	CHECK(!r.done);
	CHECK(r.last_leaf == "safety.emergency_land");
}

TEST_CASE("totem flight: the Webots robot files (camera totem sensor, barometer) fly a GNSS outage in QuadSim") {
	Curve c;
	FlightSpec s = Worked(c);
	const std::string ex = MRS_SPEC_EXAMPLES;
	s.definition = Read(ex + "/mavic_totem_webots.mrsd");
	s.port_map = Read(ex + "/mavic_totem_webots.mrsp");
	s.sensor.clear();  // the definition has its own totem sensor (totem.webots, "totem camera")
	s.sensor_rate_hz = 5;
	s.quad.gps_outages = {{22, 1000}};
	const FlightResult r = Fly(s);
	MESSAGE(FlightJson(r));
	CHECK(r.done);
	CHECK(r.max_dev < 1.5);
}

TEST_CASE("totem flight: a GNSS outage with Webots-like drag (the filter learns the drag on GNSS)") {
	Curve c;
	FlightSpec s = Worked(c);
	const std::string ex = MRS_SPEC_EXAMPLES;
	s.definition = Read(ex + "/mavic_totem_webots.mrsd");
	s.port_map = Read(ex + "/mavic_totem_webots.mrsp");
	s.sensor.clear();
	s.sensor_rate_hz = 5;
	s.quad.drag = 0.38;  // linear damping ~0.69 /s, as Webots' defaultDamping 0.5
	s.quad.gps_outages = {{22, 1000}};
	if (const char* f = std::getenv("MRS_TOTEM_TRACK")) s.track_csv = f;
	const FlightResult r = Fly(s);
	MESSAGE(FlightJson(r));
	CHECK(r.done);
	CHECK(r.max_dev < 1.5);
}
