// What a program that embeds libmrs adds to it (spec 02 §4.6, spec 05 §5.4, §5.5-§7): extension actions,
// processors of its own, processor measurements and view taps, the past of true/false and id fields, the
// view table and sensor health. Written for the BB head node, which needs all of them.
#include <algorithm>
#include <memory>
#include <stdexcept>

#include "doctest.h"

#include "../device/MockPlatform.h"
#include "mrs/BuildError.h"
#include "mrs/device/Action.h"
#include "mrs/device/DeviceRegistry.h"
#include "mrs/device/Robot.h"
#include "mrs/protocol/Parser.h"
#include "mrs/protocol/Writer.h"
#include "mrs/robot/Awareness.h"
#include "mrs/robot/RobotController.h"
#include "mrs/task/TaskFactory.h"
#include "mrs/world/ProcessorRegistry.h"
#include "mrs/world/SensorHealth.h"

using namespace MRS;

namespace {
	// A_XRUN "text": the test's own action with a text, as BB's A_RUN. Texts are numbered in order.
	std::vector<std::string>& Texts() {
		static std::vector<std::string> texts;
		return texts;
	}

	void RegisterTestActions() {
		static const bool done = [] {
			Device::ExtensionAction run;
			run.code = "A_XRUN";
			run.name = "TEST_RUN";
			run.text = true;
			run.resolve = [](const std::string& text) -> std::optional<std::int64_t> {
				if (text == "refused") return std::nullopt;
				Texts().push_back(text);
				return static_cast<std::int64_t>(Texts().size());
			};
			const bool a = Device::RegisterAction(run);
			Device::ExtensionAction beep;
			beep.code = "A_XBEEP";
			beep.layout = Device::ArgLayout::U32X2;
			const bool b = Device::RegisterAction(beep);
			return a && b;
		}();
		REQUIRE(done);
	}

	// A camera whose picture is a number: `frame` goes up by one with each view unless `frozen`.
	class TestCamera : public Device::Sensor {
	public:
		void Sample(double t, std::vector<Device::View>& out) override {
			if (silent) return;
			if (!frozen) ++frame;
			out.push_back({"V_XCAM", t, {frame}, {}, {}});
		}
		std::string Problem() const override { return silent ? "no stream" : ""; }
		double frame = 0;
		bool frozen = false, silent = false;

	protected:
		void OnConfigure() override { Declare(Device::Capability::ViewOf("V_XCAM")); }
	};

	// Takes A_XRUN and A_XBEEP; an A_XRUN runs until a tick without it, or until its task is taken back.
	class TestRunner : public Device::Actuator {
	public:
		Device::ActionStatus Apply(const Device::Action& action, double) override {
			if (action.code == "A_XBEEP") return Device::ActionStatus::DONE;
			if (action.code != "A_XRUN") return Device::ActionStatus::REJECTED;
			running = action.arg;
			dispatched = true;
			return Device::ActionStatus::RUNNING;
		}
		void Update(double) override {
			if (!dispatched) running = 0;
			dispatched = false;
		}
		void OnTaskWithdrawn(double) override {
			++withdrawn;
			running = 0;
		}
		void OnPause(double) override { ++paused; }
		void OnResume(double) override { ++resumed; }
		std::uint64_t running = 0;
		bool dispatched = false;
		int withdrawn = 0, paused = 0, resumed = 0;

	protected:
		void OnConfigure() override {
			Declare(Device::Capability::Act("A_XRUN"));
			Declare(Device::Capability::Act("A_XBEEP"));
		}
	};

	// cam.frame from V_XCAM.
	class FrameProcessor : public Environment::IViewProcessor {
	public:
		explicit FrameProcessor(std::string name = "TestFrames") : name_(std::move(name)) {}
		std::string Name() const override { return name_; }
		std::vector<std::string> Subscriptions() const override { return {"V_XCAM"}; }
		std::vector<std::string> Provides() const override { return {"cam.frame"}; }
		void Process(const Environment::View& v, Environment::Worldview& w, double t) override {
			w.SetScalar("cam.frame", v.values.at(0), t, name_);
			w.SetBool("cam.odd", static_cast<long long>(v.values.at(0)) % 2 == 1, t, name_);
		}

	private:
		std::string name_;
	};

	const char* kDefinition = "D: D_H bot head.default 2 robot_type test id 1 D_1/\n"
	                          "D_1: D_X body group.default 0 D_1..2/\n"
	                          "D_1: D_S cam cam.test 0/\n"
	                          "D_2: D_A runner runner.test 0/\n";

	// A task that needs cam.frame and runs one command until it is taken back.
	const char* kTask = "T: T_A op.1 1 0 C_1 C_2 A_1/\nC_1: C_N/\nC_2: C_m cam.frame ge 0 0/\nA_1: A_XRUN \"look\"/\n";

	struct Bot {
		Device::DeviceRegistry devices;
		Test::MockPlatform platform;
		Environment::ProcessorRegistry processors;
		Task::FunctionRegistry functions;
		std::unique_ptr<Device::Robot> robot;
		std::unique_ptr<Robot::RobotController> controller;
		double t = 0.0;

		explicit Bot(Environment::SensorHealthConfig health = {}, std::shared_ptr<Robot::ITaskSelector> selector = {}) {
			RegisterTestActions();
			Device::RegisterBaseDevices(devices);
			devices.Register<TestCamera>("cam.test");
			devices.Register<TestRunner>("runner.test");
			processors.Add([] { return std::make_unique<FrameProcessor>(); });
			const auto catalog = processors.Catalog();
			Device::BuildOptions options;
			options.catalog = &catalog;
			robot = std::make_unique<Device::Robot>(Device::BuildRobot(kDefinition, devices, platform, options));
			Robot::ControllerConfig config;
			config.processors = &processors;
			config.health = std::move(health);
			config.selector = std::move(selector);
			controller = std::make_unique<Robot::RobotController>(*robot, Task::BehaviourLibrary{}, functions, config);
		}
		TestCamera& Camera() { return *dynamic_cast<TestCamera*>(robot->tree.Find("cam")); }
		TestRunner& Runner() { return *dynamic_cast<TestRunner*>(robot->tree.Find("runner")); }
		void Run(double seconds, double dt = 0.1) {
			for (double end = t + seconds; t < end - 1e-9; t += dt) controller->Tick(t);
		}
	};
}

TEST_CASE("a program registers action codes of its own (spec 02 §4.6)") {
	RegisterTestActions();
	using Device::ExtensionAction;
	auto action = [](std::string code, Device::ArgLayout layout = Device::ArgLayout::I64, bool text = false) {
		ExtensionAction a;
		a.code = std::move(code);
		a.layout = layout;
		a.text = text;
		return a;
	};
	CHECK_FALSE(Device::RegisterAction(action("A_W")));      // built in
	CHECK_FALSE(Device::RegisterAction(action("A_XRUN")));   // registered already
	CHECK_FALSE(Device::RegisterAction(action("A_M")));      // a reserved 2021 code
	CHECK_FALSE(Device::RegisterAction(action("A_xrun")));   // not capitals
	CHECK_FALSE(Device::RegisterAction(action("C_XRUN")));   // not an action
	CHECK_FALSE(Device::RegisterAction(action("A_MAP")));
	CHECK_FALSE(Device::RegisterAction(action("A_XTXT", Device::ArgLayout::F64, true)));  // a text needs I64
	REQUIRE(Device::FindAction("A_XRUN"));
	CHECK(Device::FindAction("A_XRUN")->text);
	CHECK(std::string(Device::FindAction("A_XBEEP")->name) == "XBEEP");
	CHECK(Device::ExtensionActions().size() >= 2);

	Task::FunctionRegistry functions;
	Task::TaskFactory factory(functions);
	SUBCASE("values by layout, as a built-in code") {
		const auto parsed = Protocol::Parse("A: A_XBEEP 3 4/");
		REQUIRE(parsed.Ok());
		CHECK(Protocol::Write(parsed.document.records.at(0)) == "A: A_XBEEP 3 4/\n");
		CHECK_FALSE(Protocol::Parse("A: A_XBEEP 3/").Ok());
		CHECK_FALSE(Protocol::Parse("A: A_XBEEP -1 4/").Ok());  // U32X2
	}
	SUBCASE("a text, which the program turns into the argument") {
		const std::size_t before = Texts().size();
		auto tasks = factory.BuildTasks("T: T_A op.1 1 0 C_1 C_2 A_1/\nC_1: C_N/\nC_2: C_N/\nA_1: A_XRUN \"show hi\"/\n");
		REQUIRE(tasks.size() == 1);
		REQUIRE(Texts().size() == before + 1);
		CHECK(Texts().back() == "show hi");
		CHECK_FALSE(Protocol::Parse("A: A_XRUN 5/").Ok());  // the text form wants a string
		CHECK_THROWS_AS(factory.BuildTasks("T: T_A op.1 1 0 C_1 C_2 A_1/\nC_1: C_N/\nC_2: C_N/\nA_1: A_XRUN \"refused\"/\n"),
		                Task::TaskLoadError);
	}
	SUBCASE("or a number that the program put in its place") {
		auto parsed = Protocol::Parse("T: T_A op.1 1 0 C_1 C_2 A_1/\nC_1: C_N/\nC_2: C_N/\nA_1: A_XRUN \"x\"/\n");
		REQUIRE(parsed.Ok());
		auto& task = parsed.document.records.at(0);
		for (auto& child : task.children)
			if (child.code == "A_XRUN") child.fields.at(0) = Protocol::Field::MakeInt(42);
		CHECK_NOTHROW(factory.BuildTask(task));
	}
	SUBCASE("A_FN cannot make a text") {
		CHECK_FALSE(Protocol::Parse("A: A_FN A_XRUN F_1/\nF_1: F_K 1/\n").Ok());
		CHECK(Protocol::Parse("A: A_FN A_XBEEP F_1 F_2/\nF_1: F_K 1/\nF_2: F_K 2/\n").Ok());
	}
}

TEST_CASE("a program adds processors to every robot it builds (spec 05 §5.5)") {
	Bot bot;
	CHECK(bot.robot->self.Provides("cam.frame"));  // the catalog knew it
	REQUIRE(bot.controller->Model().chain.Find("TestFrames"));
	CHECK_THROWS_AS(bot.processors.Add([] { return std::make_unique<FrameProcessor>(); }), BuildError);
	CHECK_THROWS_AS(bot.processors.Add([] { return std::make_unique<FrameProcessor>("KinematicsEstimator"); }), BuildError);
	CHECK_THROWS_AS(bot.processors.Add([] { return std::unique_ptr<Environment::IViewProcessor>(); }), BuildError);
	bot.Run(1.0);
	CHECK(bot.controller->World().Scalar("cam.frame", bot.t).value_or(0) == doctest::Approx(10));
}

TEST_CASE("a chain measures its processors and lets views be tapped (spec 05 §5.6)") {
	Bot bot;
	auto& chain = bot.controller->Model().chain;
	int all = 0, cams = 0, none = 0;
	chain.AddTap({}, [&](const Environment::View&, double) { ++all; });
	const auto cam_tap = chain.AddTap({"V_XCAM"}, [&](const Environment::View& v, double) { cams += v.code == "V_XCAM"; });
	chain.AddTap({"V_GEO"}, [&](const Environment::View&, double) { ++none; });
	bot.Run(0.5);
	CHECK(cams == 5);
	CHECK(all == 5);
	CHECK(none == 0);
	CHECK(chain.RemoveTap(cam_tap));
	CHECK_FALSE(chain.RemoveTap(cam_tap));
	bot.Run(0.5);
	CHECK(cams == 5);
	const auto* stats = chain.Stats("TestFrames");
	REQUIRE(stats);
	CHECK(stats->views == 10);
	CHECK(stats->last_view.value_or(-1) == doctest::Approx(0.9));
	CHECK(stats->process_seconds.has_value());
	CHECK(stats->tick_seconds.has_value());
	CHECK(chain.Stats("nothing") == nullptr);
}

TEST_CASE("the worldview keeps the changes of true/false and id fields (spec 05 §5.4)") {
	Environment::Worldview w;
	CHECK(w.Changes("door.open") == nullptr);
	w.SetBool("door.open", false, 1.0);
	w.SetBool("door.open", false, 2.0);  // the same value: no change
	w.SetBool("door.open", true, 3.0);
	w.Invalidate("door.open", 4.0);
	w.SetBool("door.open", true, 5.0);
	const auto* changes = w.Changes("door.open");
	REQUIRE(changes);
	REQUIRE(changes->size() == 4);
	CHECK((*changes)[0].stamp == 1.0);
	CHECK((*changes)[1].value == Environment::FieldValue(true));
	CHECK_FALSE((*changes)[2].value.has_value());
	CHECK((*changes)[3].stamp == 5.0);
	w.SetId("mode", "idle", 1.0);
	w.SetId("mode", "busy", 2.0);
	w.Erase("mode");
	REQUIRE(w.Changes("mode"));
	CHECK(w.Changes("mode")->size() == 3);
	w.SetScalar("speed", 1.0, 1.0);
	w.Invalidate("speed", 2.0);
	CHECK(w.Changes("speed") == nullptr);  // numbers have their time series
	w.SetHistoryCapacity(2);
	for (int k = 0; k < 5; ++k) w.SetBool("blink", k % 2 == 0, k);
	CHECK(w.Changes("blink")->size() == 2);
}

TEST_CASE("the view table names the values of every view code (spec 05 §6)") {
	for (const auto& info : Environment::ViewTable()) {
		CAPTURE(info.code);
		Environment::View v;
		v.code = info.code;
		v.stamp = 1.5;
		for (std::size_t k = 0; k < info.values.size(); ++k) v.values.push_back(static_cast<double>(k + 1));
		if (!info.text.empty()) v.text = std::string(info.code) == "V_PEER" ? "op.1" : "thing";
		if (!info.label.empty()) v.label = "t1";
		const std::string text = Protocol::Write(Environment::ToRecord(v));
		CAPTURE(text);
		const auto parsed = Protocol::Parse(text);
		REQUIRE(parsed.Ok());
		const auto back = Environment::ViewFromRecord(parsed.document.records.at(0));
		REQUIRE(back);
		CHECK(back->values.size() == info.values.size());
	}
	REQUIRE(Environment::FindView("V_BAT"));
	CHECK(Environment::FindView("V_BAT")->values.at(1) == "remaining");
	CHECK(Environment::FindView("V_XCAM") == nullptr);
}

TEST_CASE("sensor health: rate, late and stuck (spec 05 §7)") {
	Environment::SensorHealthConfig config;
	config.stuck_codes = {"V_XCAM"};
	Environment::SensorHealth health(config);
	Environment::View frame{"V_XCAM", 0, {1}, {}, {}};
	Environment::View battery{"V_BAT", 0, {12, 0.5, 10}, {}, {}};
	double t = 0;
	for (; t < 2.0; t += 0.1) {
		frame.values[0] += 1;
		health.Add("cam", frame, t);
		health.Add("battery", battery, t);  // the same every time, but V_BAT is not judged
	}
	auto cam = health.Of("cam", "V_XCAM", t);
	REQUIRE(cam);
	CHECK(cam->rate.value_or(0) == doctest::Approx(10).epsilon(0.01));
	CHECK_FALSE(cam->late);
	CHECK_FALSE(cam->stuck_since);
	for (; t < 8.0; t += 0.1) {
		health.Add("cam", frame, t);  // frozen from here
		health.Add("battery", battery, t);
	}
	CHECK(health.Of("cam", "V_XCAM", t)->stuck_since.value_or(-1) == doctest::Approx(2.0).epsilon(0.05));
	CHECK_FALSE(health.Of("battery", "V_BAT", t)->stuck_since);
	CHECK(health.Of("cam", "V_XCAM", t + 2.0)->late == false);  // 3 s at least
	CHECK(health.Of("cam", "V_XCAM", t + 3.5)->late);
	CHECK_FALSE(health.Of("cam", "V_XCAM", t + 3.5)->stuck_since);  // a sensor that stopped is late, not stuck
	CHECK(health.Report(t).size() == 2);
	CHECK_FALSE(health.Of("cam", "V_GEO", t));
}

TEST_CASE("a stuck sensor becomes a fault after its timeout and its tasks are dumped; a late one never does") {
	Environment::SensorHealthConfig config;
	config.stuck_codes = {"V_XCAM"};
	config.stuck_fault = 10.0;
	Bot bot(config);
	std::vector<Task::TaskEvent> events;
	bot.controller->SetTaskListener([&](const Task::TaskEvent& e, double) { events.push_back(e); });
	bot.controller->AddTasks(kTask);
	bot.Run(1.0);
	REQUIRE(bot.controller->CurrentTask() == "op.1");
	CHECK(bot.Runner().running != 0u);

	SUBCASE("late: reported, not a fault") {
		bot.Camera().silent = true;
		bot.Run(20.0);
		const auto report = bot.controller->SensorReport(bot.t);
		REQUIRE(report.size() == 1);
		CHECK(report[0].problem == "no stream");
		REQUIRE(report[0].views.size() == 1);
		CHECK(report[0].views[0].late);
		CHECK_FALSE(report[0].fault);
		CHECK(bot.controller->SensorFaults().empty());
		CHECK(bot.controller->CurrentTask() == "op.1");
	}
	SUBCASE("stuck: a fault only after stuck_fault") {
		bot.Camera().frozen = true;
		bot.Run(12.0);  // stuck 5 s after it froze, a fault 10 s after that
		CHECK(bot.controller->SensorFaults().empty());
		CHECK(bot.controller->CurrentTask() == "op.1");
		bot.Run(4.0);
		REQUIRE(bot.controller->SensorFaults().size() == 1);
		CHECK(bot.controller->SensorFaults()[0].node == "body.cam");
		CHECK(bot.controller->SensorReport(bot.t).at(0).fault);
		CHECK(bot.controller->CurrentTask().empty());
		REQUIRE_FALSE(events.empty());
		CHECK(events.back().task_id == "op.1");
		CHECK(events.back().state == Task::TaskState::FAILED);
		CHECK(events.back().reason == Task::FailReason::IMPOSSIBLE);
		CHECK(bot.Runner().withdrawn == 1);  // the actuator heard it at once
		CHECK(bot.Runner().running == 0u);
		CHECK_FALSE(bot.controller->Profile().fields.count("cam.frame"));
		bool fault = false;
		for (const auto& e : bot.controller->Events()) fault |= e.event == Robot::ControllerEvent::FAULT;
		CHECK(fault);
		// A new task that needs the camera is not taken; a rescan that finds it again lifts the fault.
		bot.controller->AddTasks("T: T_A op.2 1 0 C_1 C_2 A_1/\nC_1: C_N/\nC_2: C_m cam.frame ge 0 0/\nA_1: A_XRUN \"again\"/\n");
		bot.Run(0.5);
		CHECK(bot.controller->StateOf("op.2") == Task::TaskState::FAILED);
		bot.controller->ClearSensorFaults();
		CHECK(bot.controller->Profile().fields.count("cam.frame"));
		CHECK(bot.controller->SensorFaults().empty());
	}
}

TEST_CASE("cancelling the running task stops its actuator at once") {
	Bot bot;
	bot.controller->AddTasks(kTask);
	bot.Run(0.5);
	REQUIRE(bot.controller->CurrentTask() == "op.1");
	REQUIRE(bot.Runner().running != 0u);
	CHECK(bot.controller->CancelTask("op.1", bot.t));
	CHECK(bot.Runner().withdrawn == 1);
	CHECK(bot.Runner().running == 0u);
}

TEST_CASE("the controller pauses and resumes a task with its actuators (spec 08 §3.1b)") {
	Bot bot;
	bot.controller->AddTasks(kTask);
	bot.Run(1.0);
	REQUIRE(bot.Runner().running != 0);
	CHECK(bot.controller->PauseTask(bot.t));
	CHECK_FALSE(bot.controller->PauseTask(bot.t));  // already paused
	CHECK(bot.controller->Paused());
	CHECK(bot.Runner().paused == 1);
	bot.Run(1.0);
	CHECK(bot.Runner().running == 0);  // nothing dispatched while paused
	CHECK(bot.controller->CurrentTask() == "op.1");  // the task is still there
	CHECK(bot.controller->ResumeTask(bot.t));
	CHECK_FALSE(bot.controller->ResumeTask(bot.t));
	CHECK(bot.Runner().resumed == 1);
	bot.Run(0.3);
	CHECK(bot.Runner().running != 0);
}

namespace {
	class HighRiskArm : public Device::Actuator {
	public:
		Device::ActionStatus Apply(const Device::Action&, double) override { return Device::ActionStatus::DONE; }
		void Update(double) override {}

	protected:
		void OnConfigure() override { Declare(Device::Capability::Act("A_XBEEP")); }
		Device::ActuatorRisk ClassRisk() const override { return Device::ActuatorRisk::HIGH; }
	};
	class SafeArm : public HighRiskArm {
	public:
		void OnPause(double) override {}
		void OnResume(double) override {}
		bool HandlesPause() const override { return true; }
	};

	void BuildWith(const char* line) {
		RegisterTestActions();
		Device::DeviceRegistry devices;
		Device::RegisterBaseDevices(devices);
		devices.Register<TestRunner>("runner.test");
		devices.Register<HighRiskArm>("arm.high");
		devices.Register<SafeArm>("arm.safe");
		Test::MockPlatform platform;
		const std::string def = std::string("D: D_H bot head.default 2 robot_type test id 1 D_1/\n") + line;
		(void)Device::BuildRobot(def, devices, platform);
	}
}

TEST_CASE("a high-risk actuator must define its own pause and resume (spec 04, spec 08 §3.1b)") {
	CHECK_NOTHROW(BuildWith("D_1: D_A runner runner.test 0/\n"));
	CHECK_THROWS_AS(BuildWith("D_1: D_A runner runner.test 1 risk high/\n"), BuildError);  // risk from the definition
	CHECK_THROWS_AS(BuildWith("D_1: D_A arm arm.high 0/\n"), BuildError);                  // risk from the class
	CHECK_NOTHROW(BuildWith("D_1: D_A arm arm.safe 0/\n"));
}

TEST_CASE("a task selector picks the next list task (spec 08 §3.2a)") {
	// Three tasks that end when cam.frame reaches a value, so each runs for a short while.
	auto list = [](int a, int b, int c) {
		std::string s;
		const int p[] = {a, b, c};
		for (int i = 0; i < 3; ++i) {
			const std::string id = "op." + std::to_string(i + 1);
			s += "T: T_A " + id + " " + std::to_string(p[i]) + " 0 C_1 C_2 A_1..2/\nC_1: C_N/\nC_2: C_N/\nA_1: A_XBEEP 1 1/\nA_2: A_N/\n";
		}
		return s;
	};
	auto run = [&](std::shared_ptr<Robot::ITaskSelector> selector) {
		Bot bot({}, std::move(selector));
		std::vector<std::string> order;
		bot.controller->SetTaskListener([&](const Task::TaskEvent& e, double) {
			if (e.state == Task::TaskState::IN_PROGRESS) order.push_back(e.task_id);
		});
		bot.controller->AddTasks(list(1, 3, 2));
		bot.Run(3.0);
		return order;
	};
	CHECK(run(nullptr) == std::vector<std::string>{"op.1", "op.2", "op.3"});
	CHECK(run(std::make_shared<Robot::OrderSelector>()) == std::vector<std::string>{"op.1", "op.2", "op.3"});
	CHECK(run(std::make_shared<Robot::PrioritySelector>()) == std::vector<std::string>{"op.2", "op.3", "op.1"});
	// A size function weighs in: op.1 is 10× "closer".
	auto size = [](const Task::Task& t, const Environment::Worldview&, double, double) { return t.Id() == "op.1" ? 10.0 : 1.0; };
	CHECK(run(std::make_shared<Robot::PrioritySelector>(size)) == std::vector<std::string>{"op.1", "op.2", "op.3"});
}

TEST_CASE("a controller moves to a rebuilt device tree while idle (spec 08 §3.5)") {
	Environment::SensorHealthConfig config;
	config.stuck_codes = {"V_XCAM"};
	config.stuck_fault = 2.0;
	Bot bot(config);
	bot.controller->AddTasks(kTask);
	bot.Run(1.0);
	REQUIRE(bot.controller->CurrentTask() == "op.1");

	// A new tree: the camera came back on a rescan and an arm was plugged in.
	const char* definition = "D: D_H bot head.default 2 robot_type test id 1 D_1/\n"
	                         "D_1: D_X body group.default 0 D_1..3/\n"
	                         "D_1: D_S cam cam.test 0/\n"
	                         "D_2: D_A runner runner.test 0/\n"
	                         "D_3: D_A spare arm.safe 0/\n";
	bot.devices.Register<SafeArm>("arm.safe");
	const auto catalog = bot.processors.Catalog();
	Device::BuildOptions options;
	options.catalog = &catalog;
	auto next = std::make_unique<Device::Robot>(Device::BuildRobot(definition, bot.devices, bot.platform, options));

	std::string why;
	CHECK_FALSE(bot.controller->Rebuild(*next, bot.t, &why));  // op.1 runs
	CHECK(why == "a task is running");

	// The camera freezes: stuck, then a fault that dumps op.1.
	bot.Camera().frozen = true;
	bot.Run(12.0);
	REQUIRE(bot.controller->SensorFaults().size() == 1);
	CHECK(bot.controller->StateOf("op.1") == Task::TaskState::FAILED);
	const double frame = *bot.controller->World().Scalar("cam.frame", bot.t);

	REQUIRE(bot.controller->Rebuild(*next, bot.t, &why));
	auto old = std::move(bot.robot);
	bot.robot = std::move(next);
	CHECK(bot.controller->SensorFaults().empty());      // judged anew
	CHECK(&bot.controller->DeviceSide() == bot.robot.get());
	CHECK(bot.controller->World().Scalar("cam.frame", bot.t) == frame);  // the worldview stays

	const auto& history = bot.controller->DeviceHistory();
	auto has = [&](Robot::DeviceChange::Kind k, const std::string& node) {
		return std::any_of(history.begin(), history.end(), [&](const auto& c) { return c.kind == k && c.node == node; });
	};
	CHECK(history.front().kind == Robot::DeviceChange::Kind::BUILT);
	CHECK(has(Robot::DeviceChange::Kind::FAULT, "body.cam"));
	CHECK(has(Robot::DeviceChange::Kind::ADDED, "body.spare"));
	CHECK_FALSE(has(Robot::DeviceChange::Kind::REMOVED, "body.cam"));

	// The new tree runs tasks: the new camera gives frames again.
	bot.controller->AddTasks("T: T_A op.2 1 0 C_1 C_2 A_1/\nC_1: C_N/\nC_2: C_m cam.frame ge 0 0/\nA_1: A_XRUN \"again\"/\n");
	bot.Run(1.0);
	CHECK(bot.controller->CurrentTask() == "op.2");
	CHECK(bot.Runner().running != 0u);
	old.reset();
}

TEST_CASE("the awareness of a robot: sensors, processors, fields, devices (spec 08 §3.6)") {
	Bot bot;
	bot.controller->World().SetHistoryCapacity(1000);
	bot.controller->AddTasks(kTask);
	bot.Run(3.0);
	Robot::InspectOptions options;
	options.past_seconds = 6.0;  // four parts of 1.5 s: the first two before the robot ran
	options.parts = 4;
	auto a = Robot::Inspect(*bot.controller, bot.t, options);
	CHECK(a.task == "op.1");
	REQUIRE(a.sensors.size() == 1);
	CHECK(a.sensors[0].name == "body.cam");
	CHECK(a.sensors[0].state == Robot::SensorLine::State::WORKS);
	CHECK(a.sensors[0].views == std::vector<std::string>{"V_XCAM"});
	const auto frames = std::find_if(a.processors.begin(), a.processors.end(), [](const auto& p) { return p.name == "TestFrames"; });
	REQUIRE(frames != a.processors.end());
	CHECK(frames->views >= 25u);
	const auto field = std::find_if(a.fields.begin(), a.fields.end(), [](const auto& f) { return f.path == "cam.frame"; });
	REQUIRE(field != a.fields.end());
	CHECK(field->kind == Robot::FieldLine::Kind::NUMBER);
	CHECK(field->writer == "TestFrames");
	REQUIRE(field->past.size() == 4);
	CHECK_FALSE(field->past[0]);  // before the robot ran
	CHECK(field->past[3]);
	const auto odd = std::find_if(a.fields.begin(), a.fields.end(), [](const auto& f) { return f.path == "cam.odd"; });
	REQUIRE(odd != a.fields.end());
	CHECK(odd->kind == Robot::FieldLine::Kind::FLAG);
	CHECK(odd->past[3]);
	REQUIRE_FALSE(a.devices.empty());
	CHECK(a.devices.front().kind == Robot::DeviceChange::Kind::BUILT);

	bot.Camera().silent = true;
	bot.Run(5.0);
	a = Robot::Inspect(*bot.controller, bot.t, options);
	CHECK(a.sensors[0].state == Robot::SensorLine::State::FAILS);
	CHECK(a.sensors[0].note == "no stream");

	const std::string json = Robot::AwarenessJson(a);
	CHECK(json.front() == '{');
	CHECK(json.find("\"name\":\"body.cam\",\"state\":\"fails\"") != std::string::npos);
	CHECK(json.find("\"path\":\"cam.frame\",\"kind\":\"number\"") != std::string::npos);
	CHECK(Robot::AwarenessText(a).find("body.cam") != std::string::npos);
}

TEST_CASE("sensor health judges pictures and sound by their content (spec 05 §7, §6.1-6.2)") {
	Environment::SensorHealthConfig config;
	config.stuck_codes = {"V_IMG", "V_AUD"};
	Environment::SensorHealth health(config);
	double t = 0;
	for (int i = 0; t < 8.0; t += 0.2, ++i) {
		// Same size and format every time, different pictures; sound portions of equal length.
		health.Add("cam", Environment::ImageView(t, 640, 480, Environment::kFormatJpeg, "frame " + std::to_string(i)), t);
		health.Add("mic", Environment::SoundView(t, 16000, 1, std::vector<std::int16_t>(320, static_cast<std::int16_t>(i))), t);
	}
	CHECK_FALSE(health.Of("cam", "V_IMG", t)->stuck_since);
	CHECK_FALSE(health.Of("mic", "V_AUD", t)->stuck_since);
	const double frozen = t;
	for (; t < 16.0; t += 0.2) {
		health.Add("cam", Environment::ImageView(t, 640, 480, Environment::kFormatJpeg, "the same frame"), t);
		health.Add("mic", Environment::SoundView(t, 16000, 1, std::vector<std::int16_t>(320, 7)), t);
	}
	CHECK(health.Of("cam", "V_IMG", t)->stuck_since.value_or(-1) == doctest::Approx(frozen).epsilon(0.05));
	CHECK(health.Of("mic", "V_AUD", t)->stuck_since);
}
