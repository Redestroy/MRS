#pragma once
// The robot controller (spec 08 §3): the agent loop of one robot, its events (§4), safety
// supervisor (§5), resources (§6), journal (§7) and, in WP4, a local task list.
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <ostream>
#include <set>
#include <string>
#include <vector>

#include "mrs/device/Robot.h"
#include "mrs/device/uav/FlightControlUnit.h"
#include "mrs/robot/Resources.h"
#include "mrs/robot/SafetySupervisor.h"
#include "mrs/robot/TaskJournal.h"
#include "mrs/robot/TaskSelector.h"
#include "mrs/task/BehaviourLibrary.h"
#include "mrs/task/TaskExecutor.h"
#include "mrs/task/TaskFactory.h"
#include "mrs/world/SensorHealth.h"
#include "mrs/world/UavProcessors.h"

namespace MRS {
	namespace Robot {
		enum class ControllerEvent { FAULT, BATTERY_CRITICAL, BATTERY_LOW, GEOFENCE };
		const char* ControllerEventName(ControllerEvent e);

		struct RaisedEvent {
			ControllerEvent event;
			double t;
			std::string detail;
		};

		// One sensor of the robot, for a health report (spec 05 §7).
		struct SensorStatus {
			std::string sensor;   // the node name
			std::string unused;   // Device::Sensor::Unused
			std::string problem;  // Device::Sensor::Problem
			bool fault = false;   // stuck for longer than SensorHealthConfig::stuck_fault
			std::vector<Environment::ViewHealth> views;  // of the codes it has given so far
		};

		// One change of the robot's devices (spec 08 §3.5): what the history of its tree shows.
		struct DeviceChange {
			enum class Kind { BUILT, ADDED, REMOVED, REPLACED, UNAVAILABLE, AVAILABLE, FAULT, CLEARED };
			double t = 0.0;
			Kind kind = Kind::BUILT;
			std::string node;    // empty for BUILT and CLEARED
			std::string detail;  // the class key, a fault reason, the node count
		};
		const char* DeviceChangeName(DeviceChange::Kind k);

		struct LoggedTaskEvent {
			double t;
			Task::TaskEvent event;
		};

		struct ControllerConfig {
			std::string robot = "r1";       // name in the journal
			std::int64_t robot_id = 1;      // id in the mission header
			Environment::UavWorldviewConfig world;
			SafetyConfig safety;            // speed and climb limits come from the fcu when there is one
			ResourceConfig resources;       // cruise speed and climb rate likewise
			Task::ExecutorConfig executor;
			// Processors of the program beside the UAV ones (spec 05 §5.5); must outlive the controller's
			// construction. Build the robot with its Catalog(), so that the self model knows them too.
			const Environment::ProcessorRegistry* processors = nullptr;
			// How the sensors are judged (spec 05 §7), and when a stuck one becomes a fault.
			Environment::SensorHealthConfig health;
			// Which list task runs next (spec 08 §3.2a). Null: the list in order (OrderSelector).
			std::shared_ptr<ITaskSelector> selector;
			// Recharge at a charging pad instead of landing at home for a swap (spec 18 §3.5). The
			// pad comes from the MRS layer (zone.pad.*); without one the robot swaps as before.
			bool recharge = false;
			double recharge_full = 0.95;   // battery.remaining that ends charging
			double pad_approach = 4.0;     // m above the pad before landing
			double recharge_idle_below = 0.6;  // an idle robot below this battery.remaining recharges first
		};

		class RobotController {
		public:
			// The library is copied, so priorities can change per robot (spec 08 §8).
			RobotController(Device::Robot& robot, Task::BehaviourLibrary library, const Task::FunctionRegistry& registry,
			                ControllerConfig config = {});
			virtual ~RobotController();
			RobotController(const RobotController&) = delete;
			RobotController& operator=(const RobotController&) = delete;

			// The mission header (H_M, spec 06 §6): geo reference, home, layer and geofence.
			void SetMission(const Protocol::Record& header, double t = 0.0);
			void SetJournal(std::ostream* out) { journal_.SetStream(out); }
			bool HasMission() const { return header_.has_value(); }
			const std::string& MissionId() const { return mission_; }

			// Adds every top-level task of a .mrst text to the end of the list. Throws TaskLoadError.
			std::size_t AddTasks(const std::string& text);
			void AddTask(std::unique_ptr<Task::Task> task);

			// Restores the unfinished tasks of a journal of the current mission (spec 08 §7) and
			// lifts off at the next tick. False, with the reason in `why`, for another mission or
			// an unreadable journal; nothing is restored then.
			bool Resume(const std::string& journal_text, std::string* why = nullptr);

			// Takes a list task back (spec 09 §5): from the list, or off the executor's stack.
			// Its state goes back to IDLE; no task event is reported. False when it is not there,
			// or while a safety behaviour (return, landing) runs above it. Taking back the running task
			// tells the actuators at once (Actuator::OnTaskWithdrawn), so that they stop what it dispatched.
			bool CancelTask(const std::string& id, double t);
			// The list task on the executor's stack, or empty.
			const std::string& CurrentTask() const { return current_id_; }
			// No task waiting or running, and new tasks are not blocked.
			bool Idle() const { return pending_.empty() && executor_.Empty() && !blocked_ && !stopped_; }
			// Called for every task event of a list task (not behaviours), after the journal.
			void SetTaskListener(std::function<void(const Task::TaskEvent&, double)> f) { listener_ = std::move(f); }
			// Called for every controller event (FAULT, BATTERY_*, GEOFENCE) when it is raised.
			void SetEventListener(std::function<void(const RaisedEvent&)> f) { event_listener_ = std::move(f); }
			// Views from outside the robot's sensors (peer states, spec 09 §2.3), used at the next tick.
			void InjectViews(std::vector<Environment::View> views);
			// Whether to journal J_E end when the list runs empty (off when an allocator feeds it).
			void SetJournalEnd(bool on) { journal_end_ = on; }
			// The capability profile tasks are checked against.
			const Task::CapabilityProfile& Profile() const { return profile_; }

			// Pauses the running task (spec 08 §3.1b): the executor holds, every actuator gets OnPause, and
			// no new task starts. The worldview, events and the safety supervisor go on; a safety behaviour
			// (a return, a landing) resumes the robot first. False when stopped or already paused.
			bool PauseTask(double t);
			// Goes on where the task stopped: waits (A_W, C_W) continue, C_T keeps its moment, and the
			// actuators get OnResume. False when not paused.
			bool ResumeTask(double t);
			bool Paused() const { return paused_; }

			// One tick of spec 08 §3.1 at time t; the platform owns the outer loop.
			void Tick(double t);
			// Stops task execution; the actuators keep their control loop.
			void Stop(double t);

			// The robot is down for a battery swap (J_E swap_land written).
			bool SwapLanded() const { return swap_landed_; }
			bool Stopped() const { return stopped_; }
			// Every task of the list has ended.
			bool ListDone() const { return list_done_; }
			bool TasksBlocked() const { return blocked_; }
			bool Returning() const { return returning_; }
			// A recharge (spec 18 §3.5) is on the stack.
			bool Recharging() const { return recharging_; }

			// Every sensor node of the tree, with what its views show at time t.
			std::vector<SensorStatus> SensorReport(double t) const;
			const Environment::SensorHealth& Health() const { return health_; }
			// The sensors that became faults while the robot ran: stuck for longer than stuck_fault. The
			// tasks that need the fields only they give are dumped, and the robot takes no such task.
			const std::vector<Device::Fault>& SensorFaults() const { return sensor_faults_; }
			// When a rescan finds these sensors again without a new tree: the robot's capabilities are as
			// at the start, and the sensors are judged anew. A new tree starts without them anyway.
			void ClearSensorFaults();

			// Puts the controller on a new device tree (spec 08 §3.5), e.g. after a hot-plugged device. Only
			// while the executor is empty and the controller is not paused: returns false, with `why`,
			// otherwise. The worldview and its past, the journal, the library, the task list and the
			// device history stay; the processor chain, the capability profile and sensor health are
			// made anew from the new tree, so a sensor that is found again is no longer a fault. Fields
			// that no processor writes any more are not erased: they go stale. Processors and taps added
			// to Model().chain by hand must be added again. The old robot must outlive this call; the
			// controller keeps a reference to the new one.
			bool Rebuild(Device::Robot& robot, double t, std::string* why = nullptr);
			// Every change of the robot's devices, oldest first (at most `kDeviceHistory`).
			const std::deque<DeviceChange>& DeviceHistory() const { return device_history_; }
			static constexpr std::size_t kDeviceHistory = 512;

			// The last state of a task of the list, by id.
			std::optional<Task::TaskState> StateOf(const std::string& id) const;
			std::optional<Task::FailReason> FailReasonOf(const std::string& id) const;
			const std::vector<RaisedEvent>& Events() const { return events_; }
			const std::vector<LoggedTaskEvent>& TaskLog() const { return task_log_; }

			Environment::Worldview& World() { return model_.world; }
			Environment::WorldModel& Model() { return model_; }
			Task::TaskExecutor& Executor() { return executor_; }
			Task::BehaviourLibrary& Library() { return library_; }
			SafetySupervisor& Safety() { return safety_; }
			ResourceManager& Resources() { return resources_; }
			Device::Uav::FlightControlUnit* Fcu() { return fcu_; }
			Device::Robot& DeviceSide() { return *robot_; }

		protected:
			// Life cycle hooks (spec 08 §3), in the order they run. OnInit and OnStart run once,
			// before the first tick's work.
			virtual void OnInit() {}
			virtual void OnStart() {}
			virtual void OnPreUpdate(double t) { (void)t; }
			virtual void OnAct(double t) { (void)t; }
			virtual void OnPostUpdate(double t) { (void)t; }
			virtual void OnStop() {}

		private:
			std::unique_ptr<Task::Task> NextTask();
			bool Admissible(const Task::Task& task) const;
			bool FlightCritical() const;
			bool Airborne() const;
			void IdleAtLayer(double t);
			bool Landing() const;
			bool SafetyAbove(const std::string& id) const;
			void HandleEvents(double t);
			void HandleTaskEvents(const std::vector<Task::TaskEvent>& events, double t);
			void Raise(ControllerEvent e, double t, std::string detail = {});
			void PushSafety(const std::string& name);
			void PushReturn();
			void Journal(const std::string& id, const std::string& pool, Task::TaskState state, double t);
			void JournalStack(double t);
			void Start(double t);
			void CheckSensorFaults(double t);
			void NarrowProfile(double t);

			void BindFcu();
			void NoteDevice(DeviceChange c);

			Device::Robot* robot_;
			Task::BehaviourLibrary library_;
			Task::TaskFactory factory_;
			ControllerConfig c_;
			Environment::WorldModel model_;
			Device::Uav::FlightControlUnit* fcu_ = nullptr;
			SafetySupervisor safety_;
			ResourceManager resources_;
			Task::CapabilityProfile profile_;
			Task::TaskExecutor executor_;
			JournalWriter journal_;

			std::optional<Protocol::Record> header_;
			std::string mission_;
			double now_ = 0.0;
			bool started_ = false, stopped_ = false;

			// The task list.
			std::deque<std::unique_ptr<Task::Task>> pending_;
			std::map<std::string, double> arrival_;  // list task id → when it was added
			std::set<std::string> restored_;         // from a journal: they go first, in order
			std::map<std::string, Protocol::Record> records_;  // every task of the list, by id
			std::map<std::string, std::pair<Task::TaskState, Task::FailReason>> states_;
			std::vector<std::string> order_;                   // ids in the order they were added
			const Task::Task* current_ = nullptr;              // the list task on the stack
			std::string current_id_;
			std::vector<std::string> last_stack_;
			bool any_task_ = false, list_done_ = false, resume_pending_ = false;

			// Events.
			bool blocked_ = false, swap_pending_ = false, returning_ = false, swap_landed_ = false;
			bool recharging_ = false;
			bool paused_ = false;
			void PushRecharge(double t);
			bool crit_prev_ = false, low_prev_ = false, fence_prev_ = true, failsafe_prev_ = false;
			std::vector<RaisedEvent> events_;
			std::vector<LoggedTaskEvent> task_log_;
			std::function<void(const Task::TaskEvent&, double)> listener_;
			std::function<void(const RaisedEvent&)> event_listener_;
			std::vector<Environment::View> injected_;
			bool journal_end_ = true;
			std::optional<double> idle_yaw_;    // yaw held while idle at the layer
			std::optional<double> idle_since_;  // when the robot last ran out of tasks in the air

			// Sensor health (spec 05 §7).
			Environment::SensorHealth health_;
			std::vector<const Device::DeviceNode*> view_from_;
			std::vector<Device::Fault> sensor_faults_;
			std::deque<DeviceChange> device_history_;
		};
	}
}
