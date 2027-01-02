// mrs_inspect: what a robot is aware of (spec 08 §3.6, BB plan T4): sensors, processors and world fields
// with health and a short past, and its device history. Runs the robot in the test simulator (QuadSim).
//
//   mrs_inspect [--robot R.mrsd] [--ports R.mrsp] [--behaviours L.mrsb] [--tasks T.mrst]
//               [--seconds 20] [--every 0] [--prefix PATH] [--json]
//
// Defaults: the Mavic of spec/examples with its port map and the UAV behaviours, flying
// uav_single_flight.mrst. With --every S it writes the awareness every S s of mission time (one JSON object
// a line with --json, for tools/awareness/viewer.html), otherwise once at the end.
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "mrs/device/Robot.h"
#include "mrs/device/uav/UavDevices.h"
#include "mrs/port/PortManager.h"
#include "mrs/protocol/Parser.h"
#include "mrs/robot/Awareness.h"
#include "mrs/robot/RobotController.h"
#include "mrs/sim/QuadSim.h"
#include "mrs/task/TaskFactory.h"

using namespace MRS;

namespace {
	std::string ReadFile(const std::string& path) {
		std::ifstream in(path, std::ios::binary);
		if (!in) throw std::runtime_error("cannot read " + path);
		std::stringstream s;
		s << in.rdbuf();
		return s.str();
	}

	// Fence ±100 m, up to 60 m; layers from 20 m; robot 1 at the origin (as the flight tests).
	const char* kMission = "H: H_M m1 56.9496 24.1052 10 -100 100 -100 100 60 20 5 120 1 1 0 0 0/";
}

int main(int argc, char** argv) {
	const std::string examples = MRS_SPEC_EXAMPLES;
	std::string robot_file = examples + "/mavic_webots.mrsd", ports_file = examples + "/mavic_webots.mrsp";
	std::string behaviours_file = examples + "/uav_behaviours.mrsb", tasks_file = examples + "/uav_single_flight.mrst";
	double seconds = 20.0, every = 0.0;
	bool json = false;
	Robot::InspectOptions options;
	for (int i = 1; i < argc; ++i) {
		const std::string a = argv[i];
		auto next = [&]() -> std::string {
			if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
			return argv[++i];
		};
		try {
			if (a == "--robot") robot_file = next();
			else if (a == "--ports") ports_file = next();
			else if (a == "--behaviours") behaviours_file = next();
			else if (a == "--tasks") tasks_file = next();
			else if (a == "--seconds") seconds = std::stod(next());
			else if (a == "--every") every = std::stod(next());
			else if (a == "--prefix") options.prefix = next();
			else if (a == "--json") json = true;
			else {
				std::cerr << "usage: mrs_inspect [--robot R.mrsd] [--ports R.mrsp] [--behaviours L.mrsb] [--tasks T.mrst]\n"
				             "                   [--seconds 20] [--every 0] [--prefix PATH] [--json]\n";
				return 2;
			}
		} catch (const std::exception& e) {
			std::cerr << "mrs_inspect: " << e.what() << "\n";
			return 2;
		}
	}
	try {
		Sim::QuadSim sim;
		Device::DeviceRegistry devices;
		Device::Uav::RegisterUavDevices(devices);
		Task::FunctionRegistry functions;
		Task::RegisterUavFunctions(functions);
		Task::TaskFactory factory(functions);
		Task::BehaviourLibrary library;
		if (!behaviours_file.empty()) library.PopulateFromFile(behaviours_file, factory);
		const auto map = ports_file.empty() ? Port::PortMap{} : Port::PortMap::Parse(ReadFile(ports_file));
		Device::Robot robot = Device::BuildRobot(ReadFile(robot_file), devices, sim, &map);
		Robot::RobotController controller(robot, library, functions);
		// Enough samples for a minute of the fastest fields (the IMU's 125 a second).
		controller.World().SetHistoryCapacity(8000);
		controller.SetMission(Protocol::Parse(kMission).document.records.at(0));
		if (!tasks_file.empty()) controller.AddTasks(ReadFile(tasks_file));

		auto write = [&](double t) {
			const auto a = Robot::Inspect(controller, t, options);
			if (json) std::cout << Robot::AwarenessJson(a) << "\n";
			else std::cout << Robot::AwarenessText(a) << "\n";
		};
		double next_write = every > 0 ? 0.0 : seconds;
		const double end = sim.Time() + seconds;
		while (sim.Time() < end) {
			controller.Tick(sim.Time());
			if (every > 0 && sim.Time() >= next_write) {
				write(sim.Time());
				next_write += every;
			}
			sim.Step();
		}
		if (every <= 0) write(sim.Time());
	} catch (const std::exception& e) {
		std::cerr << "mrs_inspect: " << e.what() << "\n";
		return 1;
	}
	return 0;
}
