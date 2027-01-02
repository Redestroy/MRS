#pragma once
// What a robot is aware of (spec 08 §3.6, BB plan T4): its sensors, the processors that read their views
// and the world fields those write, each with health and a short past, and the history of its devices.
// Data only; AwarenessText and AwarenessJson write it for people and for visualisers (tools/awareness).
// From the BB head node's `sensors`, `processors` and `world` commands.
#include <optional>
#include <string>
#include <vector>

#include "mrs/robot/RobotController.h"

namespace MRS {
	namespace Robot {
		struct SensorLine {
			enum class State { WORKS, WAITS, FAILS, UNUSED } state = State::WAITS;
			std::string name;            // node name
			std::vector<std::string> views;  // the codes it has given
			std::optional<double> rate;  // views a second, of its most frequent code
			std::optional<double> age;   // s since its newest view
			std::string note;            // why it does not work or gives nothing
			bool fault = false;          // stuck past stuck_fault (spec 05 §7)
		};

		struct ProcessorLine {
			std::string name;
			std::vector<std::string> reads;   // view codes
			std::vector<std::string> writes;  // fields it provides or offers
			std::uint64_t views = 0;
			std::optional<double> age;        // s since its last view
			std::optional<double> process_ms; // per view
			std::optional<double> tick_ms;
		};

		struct FieldLine {
			enum class Kind { NUMBER, FLAG, TEXT } kind = Kind::NUMBER;
			std::string path;
			std::string value;           // for people to read
			double age = 0.0;            // s
			bool valid = true;
			bool stale = false;          // older than its max_age: conditions read it as UNKNOWN
			std::string writer;          // the source of the value
			// The last `past_seconds` in equal parts, oldest first: the newest number of each part, or
			// 0/1 for a flag; empty where there was none. Text fields have no past.
			std::vector<std::optional<double>> past;
		};

		struct Awareness {
			double t = 0.0;
			std::string robot;
			std::string task;  // the list task running, or empty
			std::vector<SensorLine> sensors;
			std::vector<ProcessorLine> processors;
			std::vector<FieldLine> fields;
			std::vector<DeviceChange> devices;  // DeviceHistory, oldest first
		};

		struct InspectOptions {
			std::string prefix;        // only fields whose path starts with this
			double past_seconds = 60.0;
			int parts = 30;
		};

		Awareness Inspect(RobotController& controller, double t, const InspectOptions& options = {});

		const char* SensorStateName(SensorLine::State s);
		// A table for a terminal.
		std::string AwarenessText(const Awareness& a);
		// One JSON object (tools/awareness/README.md has the layout).
		std::string AwarenessJson(const Awareness& a);
	}
}
