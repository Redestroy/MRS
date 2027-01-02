#include "mrs/robot/RobotController.h"

#include <algorithm>
#include <cmath>

#include "mrs/BuildError.h"
#include "mrs/protocol/Writer.h"

namespace MRS {
	namespace Robot {
		const char* ControllerEventName(ControllerEvent e) {
			switch (e) {
			case ControllerEvent::FAULT: return "FAULT";
			case ControllerEvent::BATTERY_CRITICAL: return "BATTERY_CRITICAL";
			case ControllerEvent::BATTERY_LOW: return "BATTERY_LOW";
			case ControllerEvent::GEOFENCE: return "GEOFENCE";
			}
			return "?";
		}

		namespace {
			const char* kSafetyPrefix = "safety.";
			const char* kFlightCritical[] = {"m_fl", "m_fr", "m_rl", "m_rr", "fcu"};

			// A bench robot is commanded directly, without safety supervisor or executor (spec 16 §8.1).
			Device::Robot& NotBench(Device::Robot& robot) {
				if (robot.bench) throw BuildError("a bench robot cannot be given to a RobotController (spec 16 §8.1)");
				return robot;
			}

			Device::Uav::FlightControlUnit* FindFcu(Device::Robot& robot) {
				auto* node = dynamic_cast<Device::Uav::FlightControlUnit*>(robot.tree.Find("fcu"));
				return node && node->Available() ? node : nullptr;
			}

			SafetyConfig SafetyFor(const Device::Uav::FlightControlUnit* fcu, SafetyConfig c) {
				if (fcu) {
					c.max_speed_xy = fcu->Gains().max_speed_xy;
					c.max_climb = fcu->Gains().max_climb;
				}
				return c;
			}

			ResourceConfig ResourcesFor(const Device::Uav::FlightControlUnit* fcu, ResourceConfig c) {
				if (fcu) {
					c.cruise_speed = 0.75 * fcu->Gains().max_speed_xy;
					c.climb_rate = fcu->Gains().max_climb;
					c.sink_rate = fcu->Gains().max_descent > 0 ? fcu->Gains().max_descent : fcu->Gains().max_climb;
				}
				return c;
			}

			bool IsSafety(const std::string& label) { return label.rfind(kSafetyPrefix, 0) == 0; }
		}

		RobotController::RobotController(Device::Robot& robot, Task::BehaviourLibrary library, const Task::FunctionRegistry& registry,
		                                 ControllerConfig config)
		    : robot_(&NotBench(robot)),
		      library_(std::move(library)),
		      factory_(registry),
		      c_(std::move(config)),
		      model_(Environment::WorldModel::ForViews(robot.self.views, c_.world, c_.processors)),
		      fcu_(FindFcu(robot)),
		      safety_(robot.blocks.actuators, model_.world, SafetyFor(fcu_, c_.safety)),
		      resources_(ResourcesFor(fcu_, c_.resources)),
		      profile_(robot.self.ToProfile()),
		      executor_(library_, safety_, c_.executor),
		      health_(c_.health) {
			resources_.SetCapacity(robot.self.Capacity("energy_wh"));
			executor_.SetProfile(&profile_);
			executor_.SetTaskSource([this]() { return NextTask(); });
			BindFcu();
			NoteDevice({0.0, DeviceChange::Kind::BUILT, {}, std::to_string(robot.tree.Nodes().size()) + " nodes"});
			for (const Device::DeviceNode* n : robot.tree.Nodes())
				if (!n->Available()) NoteDevice({0.0, DeviceChange::Kind::UNAVAILABLE, n->Name(), n->FaultReason()});
		}

		void RobotController::BindFcu() {
			if (fcu_) {
				fcu_->SetStateSource([this](double t) -> std::optional<Device::Uav::FlightState> {
					const auto& w = model_.world;
					Device::Uav::FlightState s;
					const std::pair<const char*, double*> fields[] = {
					    {"pose.enu.x", &s.x},  {"pose.enu.y", &s.y},  {"pose.enu.z", &s.z},  {"vel.enu.x", &s.vx},
					    {"vel.enu.y", &s.vy},  {"vel.enu.z", &s.vz},  {"att.roll", &s.roll}, {"att.pitch", &s.pitch},
					    {"att.yaw", &s.yaw},   {"rate.body.x", &s.p}, {"rate.body.y", &s.q}, {"rate.body.z", &s.r},
					    {"alt.agl", &s.agl}};
					for (const auto& [path, out] : fields) {
						const auto v = w.Scalar(path, t);
						if (!v) return std::nullopt;
						*out = *v;
					}
					return s;
				});
			}
		}

		RobotController::~RobotController() {
			if (fcu_) fcu_->SetStateSource(nullptr);
		}

		void RobotController::SetMission(const Protocol::Record& header, double t) {
			header_ = header;
			mission_ = header.fields.empty() ? std::string() : header.fields[0].s;
			Environment::ApplyMissionHeader(header, c_.robot_id, model_.world, t);
			executor_.SetGeoReference(model_.world.Geo());
			if (started_) journal_.Header(t, c_.robot, header);
		}

		bool RobotController::SafetyAbove(const std::string& id) const {
			// A safety behaviour pushed over the task stays: a return or landing is not cut short.
			const auto labels = executor_.StackLabels(true);
			auto it = std::find(labels.begin(), labels.end(), id);
			return it != labels.end() && std::any_of(it + 1, labels.end(), [](const std::string& l) { return IsSafety(l); });
		}

		void RobotController::InjectViews(std::vector<Environment::View> views) {
			for (auto& v : views) injected_.push_back(std::move(v));
		}

		bool RobotController::CancelTask(const std::string& id, double t) {
			auto it = std::find_if(pending_.begin(), pending_.end(), [&](const auto& p) { return p->Id() == id; });
			bool found = false;
			if (it != pending_.end()) {
				pending_.erase(it);
				found = true;
			} else if (current_id_ == id && !SafetyAbove(id) && executor_.Withdraw(id, model_.world)) {
				current_ = nullptr;
				current_id_.clear();
				found = true;
				// The actuators hear it at once, not at the next tick, when a new task with the same id may
				// already have begun.
				robot_->blocks.actuators.TaskWithdrawn(t);
			}
			if (!found) return false;
			states_[id] = {Task::TaskState::IDLE, Task::FailReason::NONE};
			Journal(id, "AVAILABLE", Task::TaskState::IDLE, t);
			JournalStack(t);
			return true;
		}

		std::size_t RobotController::AddTasks(const std::string& text) {
			auto tasks = factory_.BuildTasks(text);
			const std::size_t n = tasks.size();
			for (auto& task : tasks) AddTask(std::move(task));
			return n;
		}

		void RobotController::AddTask(std::unique_ptr<Task::Task> task) {
			const std::string id = task->Id();
			records_[id] = task->ToRecord();
			states_[id] = {Task::TaskState::IDLE, Task::FailReason::NONE};
			if (std::find(order_.begin(), order_.end(), id) == order_.end()) order_.push_back(id);
			any_task_ = true;
			list_done_ = false;
			if (started_) Journal(id, "AVAILABLE", Task::TaskState::IDLE, now_);
			arrival_[id] = now_;
			pending_.push_back(std::move(task));
		}

		bool RobotController::Resume(const std::string& journal_text, std::string* why) {
			const JournalState j = ReadJournal(journal_text);
			auto fail = [&](std::string reason) {
				if (why) *why = std::move(reason);
				return false;
			};
			if (!j.ok) return fail("unreadable journal: " + j.error);
			if (j.mission != mission_) return fail("journal of mission " + j.mission + ", current mission " + mission_);

			auto unfinished = j.Unfinished();
			// The task at the top of the stack goes first.
			for (auto it = j.stack.rbegin(); it != j.stack.rend(); ++it) {
				auto top = std::find_if(unfinished.begin(), unfinished.end(), [&](const JournalTask* t) { return t->id == *it; });
				if (top != unfinished.end()) {
					std::rotate(unfinished.begin(), top, top + 1);
					break;
				}
			}
			std::vector<std::unique_ptr<Task::Task>> restored;
			for (const JournalTask* jt : unfinished) {
				Protocol::Record r = jt->task;
				SetRecordState(r, Task::TaskState::IDLE);
				auto task = factory_.BuildTask(r);
				task->SetState(Task::TaskState::IDLE);
				restored.push_back(std::move(task));
			}
			// Restored tasks replace tasks of the same id already in the list, and go first.
			for (auto it = restored.rbegin(); it != restored.rend(); ++it) {
				const std::string id = (*it)->Id();
				pending_.erase(std::remove_if(pending_.begin(), pending_.end(), [&](const auto& p) { return p->Id() == id; }), pending_.end());
				records_[id] = (*it)->ToRecord();
				states_[id] = {Task::TaskState::IDLE, Task::FailReason::NONE};
				if (std::find(order_.begin(), order_.end(), id) == order_.end()) order_.push_back(id);
				arrival_[id] = now_;
				restored_.insert(id);
				pending_.push_front(std::move(*it));
			}
			any_task_ = any_task_ || !restored.empty();
			list_done_ = false;
			resume_pending_ = true;
			return true;
		}

		std::optional<Task::TaskState> RobotController::StateOf(const std::string& id) const {
			auto it = states_.find(id);
			if (it == states_.end()) return std::nullopt;
			return it->second.first;
		}

		std::optional<Task::FailReason> RobotController::FailReasonOf(const std::string& id) const {
			auto it = states_.find(id);
			if (it == states_.end()) return std::nullopt;
			return it->second.second;
		}

		// --- tick ------------------------------------------------------------------------------

		void RobotController::Start(double t) {
			started_ = true;
			OnInit();
			OnStart();
			if (header_) journal_.Header(t, c_.robot, *header_);
			journal_.Event(t, resume_pending_ ? "restart" : "start");
			for (const auto& task : pending_) Journal(task->Id(), "AVAILABLE", Task::TaskState::IDLE, t);
			if (!robot_->faults.empty()) {
				std::string nodes;
				for (const auto& f : robot_->faults) nodes += (nodes.empty() ? "" : " ") + f.node;
				Raise(ControllerEvent::FAULT, t, nodes);
			}
			// A robot that cannot fly takes no tasks.
			if (FlightCritical()) blocked_ = true;
			if (resume_pending_ && !blocked_) PushSafety("liftoff");
			resume_pending_ = false;
		}

		void RobotController::Tick(double t) {
			now_ = t;
			if (!started_) Start(t);
			OnPreUpdate(t);

			// 1. The fcu's armed state, then the views (spec 08 §3.1 steps 1-2).
			if (fcu_) model_.world.SetBool("armed", fcu_->Armed(), t, "fcu");
			Device::UpdateProviders(*robot_, t);
			auto views = robot_->blocks.sensors.Sample(t, view_from_);
			for (std::size_t k = 0; k < views.size(); ++k) health_.Add(view_from_[k]->Name(), views[k], t);
			for (auto& v : injected_) views.push_back(std::move(v));
			injected_.clear();
			model_.Update(views, t);

			if (!stopped_) {
				// 3. Events.
				CheckSensorFaults(t);
				HandleEvents(t);
				// 4. The executor; its dispatch goes through the safety supervisor. Nothing while paused.
				if (!stopped_ && !paused_) {
					// An idle robot with a pad tops up before it takes more work (spec 18 §3.5).
					if (c_.recharge && !recharging_ && !swap_pending_ && executor_.Empty() &&
					    model_.world.Scalar("battery.remaining", t).value_or(1.0) < c_.recharge_idle_below)
						PushRecharge(t);
					auto result = executor_.Tick(model_.world, t);
					HandleTaskEvents(result.events, t);
					JournalStack(t);
					// A swap waits for the current task to end (spec 08 §4 BATTERY_LOW).
					if (swap_pending_ && !returning_ && !swap_landed_ && !recharging_ && executor_.Empty() && c_.recharge) PushRecharge(t);
					if (swap_pending_ && !returning_ && !swap_landed_ && !recharging_ && executor_.Empty()) {
						if (Airborne()) {
							PushReturn();
						} else {
							swap_landed_ = true;
							journal_.Event(t, "swap_land");
							Stop(t);
						}
					}
					// An idle robot in the air waits at its own layer (spec 08 §3.3).
					// The second it waits first lets the next task of a chain start where the last one ended.
					if (fcu_ && !blocked_ && !returning_ && pending_.empty() && executor_.Empty() && Airborne()) {
						if (!idle_since_) idle_since_ = t;
						if (t - *idle_since_ >= 1.0) IdleAtLayer(t);
					} else {
						idle_since_.reset();
						idle_yaw_.reset();
					}
					if (!list_done_ && any_task_ && !blocked_ && pending_.empty() && executor_.Empty()) {
						list_done_ = true;
						if (journal_end_) journal_.Event(t, "end");
					}
				}
			}
			OnAct(t);
			// 5. Control step of the actuators (the fcu cascade).
			robot_->blocks.actuators.Update(t);
			// 6. Resources.
			resources_.Update(model_.world, t);
			OnPostUpdate(t);
		}

		void RobotController::Stop(double t) {
			(void)t;
			if (stopped_) return;
			stopped_ = true;
			OnStop();
		}

		// --- task list -------------------------------------------------------------------------

		std::unique_ptr<Task::Task> RobotController::NextTask() {
			while (!blocked_ && !pending_.empty()) {
				std::size_t pick = 0;
				if (c_.selector && pending_.size() > 1 && !restored_.count(pending_.front()->Id())) {
					std::vector<SelectorEntry> entries;
					entries.reserve(pending_.size());
					for (const auto& p : pending_) entries.push_back({p.get(), arrival_.count(p->Id()) ? arrival_.at(p->Id()) : now_});
					pick = std::min(c_.selector->Select(entries, model_.world, now_), pending_.size() - 1);
				}
				auto task = std::move(pending_[pick]);
				pending_.erase(pending_.begin() + static_cast<std::ptrdiff_t>(pick));
				restored_.erase(task->Id());
				if (!Admissible(*task)) {
					const std::string id = task->Id();
					states_[id] = {Task::TaskState::FAILED, Task::FailReason::IMPOSSIBLE};
					task_log_.push_back({now_, {id, Task::TaskState::FAILED, Task::FailReason::IMPOSSIBLE, false}});
					Journal(id, "FAILED", Task::TaskState::FAILED, now_);
					if (listener_) listener_(task_log_.back().event, now_);
					continue;
				}
				current_ = task.get();
				current_id_ = task->Id();
				return task;
			}
			return nullptr;
		}

		// --- sensor health (spec 05 §7) ----------------------------------------------------------

		std::vector<SensorStatus> RobotController::SensorReport(double t) const {
			std::vector<SensorStatus> out;
			const auto report = health_.Report(t);
			for (const Device::DeviceNode* node : robot_->tree.Nodes()) {
				const auto* sensor = dynamic_cast<const Device::Sensor*>(node);
				if (!sensor || !node->Available()) continue;
				SensorStatus s;
				s.sensor = node->Name();
				s.unused = sensor->Unused();
				s.problem = sensor->Problem();
				for (const auto& f : sensor_faults_)
					if (f.node == s.sensor) s.fault = true;
				for (const auto& h : report)
					if (h.sensor == s.sensor) s.views.push_back(h);
				out.push_back(std::move(s));
			}
			return out;
		}

		void RobotController::CheckSensorFaults(double t) {
			if (c_.health.stuck_fault <= 0.0 || c_.health.stuck_codes.empty()) return;
			bool changed = false;
			for (const auto& h : health_.Report(t)) {
				// The timeout runs from when the sensor was found stuck, so that it has the time to recover.
				if (!h.stuck_since || t - (*h.stuck_since + c_.health.stuck) < c_.health.stuck_fault) continue;
				const bool known = std::any_of(sensor_faults_.begin(), sensor_faults_.end(), [&](const auto& f) { return f.node == h.sensor; });
				if (known) continue;
				sensor_faults_.push_back({h.sensor, "stuck " + h.code});
				NoteDevice({t, DeviceChange::Kind::FAULT, h.sensor, "stuck " + h.code});
				Raise(ControllerEvent::FAULT, t, h.sensor + " stuck");
				changed = true;
			}
			if (changed) NarrowProfile(t);
		}

		void RobotController::NarrowProfile(double t) {
			// The view codes that only faulty sensors give are lost, and with them the fields that need them.
			std::set<std::string> lost;
			for (const auto& c : robot_->self.capabilities) {
				if (c.kind != Device::CapabilityKind::View) continue;
				const bool faulty = std::any_of(sensor_faults_.begin(), sensor_faults_.end(), [&](const auto& f) { return f.node == c.node; });
				if (faulty) lost.insert(c.code);
			}
			for (const auto& c : robot_->self.capabilities) {
				if (c.kind != Device::CapabilityKind::View) continue;
				const bool faulty = std::any_of(sensor_faults_.begin(), sensor_faults_.end(), [&](const auto& f) { return f.node == c.node; });
				if (!faulty) lost.erase(c.code);
			}
			const Environment::ProcessorCatalog catalog = c_.processors ? c_.processors->Catalog() : Environment::ProcessorCatalog::Default();
			std::set<std::string> views;
			for (const auto& v : robot_->self.views)
				if (!lost.count(v)) views.insert(v);
			const auto kept = catalog.Resolve(views).fields;
			profile_ = robot_->self.ToProfile();
			auto narrow = [&](std::set<std::string>& fields) {
				for (auto it = fields.begin(); it != fields.end();)
					it = robot_->self.fields.count(*it) && !kept.count(*it) && *it != "zone" ? fields.erase(it) : std::next(it);
			};
			narrow(profile_.fields);
			if (profile_.measured) narrow(*profile_.measured);
			// The running task goes when the robot can no longer do it, as one it could never take (spec 03 §5).
			if (current_ && !current_->MeetsStaticRequirements(profile_) && !SafetyAbove(current_id_) &&
			    executor_.Withdraw(current_id_, model_.world)) {
				const std::string id = current_id_;
				current_ = nullptr;
				current_id_.clear();
				robot_->blocks.actuators.TaskWithdrawn(t);
				states_[id] = {Task::TaskState::FAILED, Task::FailReason::IMPOSSIBLE};
				task_log_.push_back({t, {id, Task::TaskState::FAILED, Task::FailReason::IMPOSSIBLE, false}});
				Journal(id, "FAILED", Task::TaskState::FAILED, t);
				JournalStack(t);
				if (listener_) listener_(task_log_.back().event, t);
			}
		}

		void RobotController::ClearSensorFaults() {
			if (!sensor_faults_.empty()) NoteDevice({now_, DeviceChange::Kind::CLEARED, {}, std::to_string(sensor_faults_.size()) + " faults"});
			sensor_faults_.clear();
			health_.Clear();
			profile_ = robot_->self.ToProfile();
		}

		const char* DeviceChangeName(DeviceChange::Kind k) {
			switch (k) {
			case DeviceChange::Kind::BUILT: return "built";
			case DeviceChange::Kind::ADDED: return "added";
			case DeviceChange::Kind::REMOVED: return "removed";
			case DeviceChange::Kind::REPLACED: return "replaced";
			case DeviceChange::Kind::UNAVAILABLE: return "unavailable";
			case DeviceChange::Kind::AVAILABLE: return "available";
			case DeviceChange::Kind::FAULT: return "fault";
			case DeviceChange::Kind::CLEARED: return "cleared";
			}
			return "?";
		}

		void RobotController::NoteDevice(DeviceChange c) {
			device_history_.push_back(std::move(c));
			while (device_history_.size() > kDeviceHistory) device_history_.pop_front();
		}

		bool RobotController::Rebuild(Device::Robot& robot, double t, std::string* why) {
			auto fail = [&](std::string reason) {
				if (why) *why = std::move(reason);
				return false;
			};
			if (robot.bench) return fail("a bench robot cannot be given to a RobotController (spec 16 §8.1)");
			if (&robot == robot_) return fail("the same robot");
			if (!executor_.Empty()) return fail("a task is running");
			if (paused_) return fail("paused");

			// What changed, by node name.
			std::map<std::string, const Device::DeviceNode*> before, after;
			for (const Device::DeviceNode* n : robot_->tree.Nodes()) before[n->Name()] = n;
			for (const Device::DeviceNode* n : robot.tree.Nodes()) after[n->Name()] = n;
			NoteDevice({t, DeviceChange::Kind::BUILT, {}, std::to_string(after.size()) + " nodes"});
			for (const auto& [name, n] : before)
				if (!after.count(name)) NoteDevice({t, DeviceChange::Kind::REMOVED, name, n->TypeKey()});
			for (const auto& [name, n] : after) {
				const auto old = before.find(name);
				if (old == before.end()) NoteDevice({t, DeviceChange::Kind::ADDED, name, n->TypeKey()});
				else if (old->second->TypeKey() != n->TypeKey()) NoteDevice({t, DeviceChange::Kind::REPLACED, name, n->TypeKey()});
				const bool was = old != before.end() && old->second->Available();
				if (!n->Available() && (old == before.end() || was)) NoteDevice({t, DeviceChange::Kind::UNAVAILABLE, name, n->FaultReason()});
				if (n->Available() && old != before.end() && !was) NoteDevice({t, DeviceChange::Kind::AVAILABLE, name, n->TypeKey()});
			}

			if (fcu_) fcu_->SetStateSource(nullptr);
			robot_ = &robot;
			fcu_ = FindFcu(robot);
			model_.Rechain(robot.self.views, c_.world, c_.processors);
			safety_.SetInner(robot.blocks.actuators);
			safety_.SetConfig(SafetyFor(fcu_, c_.safety));
			resources_.SetCapacity(robot.self.Capacity("energy_wh"));
			sensor_faults_.clear();
			health_.Clear();
			view_from_.clear();
			profile_ = robot.self.ToProfile();
			BindFcu();
			return true;
		}

		bool RobotController::Admissible(const Task::Task& task) const {
			if (!task.MeetsStaticRequirements(profile_)) return false;
			for (const auto& target : ResourceManager::Targets(task))
				if (!safety_.TargetAllowed(target)) return false;
			return true;
		}

		bool RobotController::FlightCritical() const {
			for (const auto& f : robot_->faults)
				for (const char* n : kFlightCritical)
					if (Device::NameMatches(f.node, n)) return true;
			return fcu_ && !robot_->self.Provides("pose.enu");
		}

		void RobotController::IdleAtLayer(double t) {
			const auto& w = model_.world;
			const auto layer = w.Raw("layer.alt");
			const auto z = w.Scalar("pose.enu.z", t);
			if (!layer || !std::holds_alternative<double>(layer->value) || !z) return;
			if (!idle_yaw_) idle_yaw_ = w.Scalar("att.yaw", t).value_or(0.0);
			// The horizontal setpoint stays where the last task left it (spec 02 §4.2), unless the
			// MRS layer asks the robot to clear a place (idle.away, spec 18 §4.4).
			Device::ActionMap a;
			const auto ax = w.Scalar("idle.away.x", t), ay = w.Scalar("idle.away.y", t);
			if (ax && ay) {
				Device::Action pxy;
				pxy.code = "A_PXY";
				pxy.arg = *Device::PackArgument(Device::ArgLayout::F32X2, std::vector<double>{*ax, *ay});
				a.entries.push_back({"any", pxy});
			}
			Device::Action pzy;
			pzy.code = "A_PZY";
			pzy.arg = *Device::PackArgument(Device::ArgLayout::F32X2, std::vector<double>{std::get<double>(layer->value), *idle_yaw_});
			a.entries.push_back({"any", pzy});
			safety_.Dispatch(a, t);
		}

		bool RobotController::Airborne() const { return model_.world.Bool("airborne", now_).value_or(false); }

		bool RobotController::Landing() const {
			if (fcu_ && fcu_->Mode() == Device::Uav::FcuMode::LANDING) return true;
			for (const auto& label : executor_.StackLabels(true))
				if (label == "safety.emergency_land" || label == "safety.land" || label == "land" || label == "emergency_land") return true;
			return false;
		}

		// --- events ----------------------------------------------------------------------------

		void RobotController::Raise(ControllerEvent e, double t, std::string detail) {
			events_.push_back({e, t, std::move(detail)});
			if (event_listener_) event_listener_(events_.back());
		}

		bool RobotController::PauseTask(double t) {
			if (stopped_ || paused_) return false;
			paused_ = true;
			executor_.Pause(t);
			robot_->blocks.actuators.Pause(t);
			journal_.Event(t, "pause");
			return true;
		}

		bool RobotController::ResumeTask(double t) {
			if (!paused_) return false;
			paused_ = false;
			executor_.Resume(t);
			robot_->blocks.actuators.Resume(t);
			journal_.Event(t, "resume");
			return true;
		}

		void RobotController::PushSafety(const std::string& name) {
			const Task::BehaviourEntry* entry = library_.ByName(name);
			if (!entry) return;
			if (paused_) ResumeTask(now_);  // safety does not wait for a paused task
			auto task = entry->behaviour->Clone();
			task->SetId(kSafetyPrefix + name);
			executor_.Push(std::move(task));
		}

		void RobotController::PushRecharge(double t) {
			// The pad the MRS layer chose: wait for it, fly above it, land, charge (spec 18 §3.5).
			const auto& w = model_.world;
			const auto px = w.Scalar("zone.pad.x", t), py = w.Scalar("zone.pad.y", t), pid = w.Scalar("zone.pad.id", t);
			if (!px || !py || !pid) return;
			auto num = [](double v) { return Protocol::FormatNumber(std::round(v * 1000.0) / 1000.0); };
			const std::string id = "0";  // the parts carry no ids of their own; the root becomes safety.recharge
			const std::string text = "T: T_S " + id + " 1 0 C_1 C_2 T_1..4/\nC_1: C_N/\nC_2: C_N/\n"
			                         "T_1: T_A " + id + " 1 0 C_1 C_2 A_1/\nC_1: C_? ?_1/\n?_1: zone.pad.mine T/\nC_2: C_N/\nA_1: A_N/\n"
			                         "T_2: T_A " + id + " 1 0 C_1 C_2 A_1/\nC_1: C_P3 " + num(*px) + " " + num(*py) + " " + num(c_.pad_approach) +
			                         " 0.3 0.5 0 -1/\nC_2: C_N/\nA_1: A_N/\n"
			                         "T_3: T_A " + id + " 1 0 C_1 C_2 A_1/\nC_1: C_? ?_1/\n?_1: landed T/\nC_2: C_N/\nA_1: A_N/\n"
			                         "T_4: T_B " + id + " 1 0 C_1 C_2 C_3 T_1/\nC_1: C_N/\nC_2: C_N/\nC_3: C_m battery.remaining ge " + num(c_.recharge_full) +
			                         " 0/\nT_1: T_A 0 1 0 C_1 C_2 A_1..2/\nC_1: C_N/\nC_2: C_N/\nA_1: A_W 1/\nA_2: A_N/\n";
			auto tasks = factory_.BuildTasks(text);
			if (tasks.size() != 1) return;
			tasks.front()->SetId(std::string(kSafetyPrefix) + "recharge");
			executor_.Push(std::move(tasks.front()));
			recharging_ = true;
			blocked_ = true;
			journal_.Event(t, "recharge");
		}

		void RobotController::PushReturn() {
			// Pushed in reverse: the robot flies home, then lands.
			PushSafety("land");
			PushSafety("return_home");
			returning_ = true;
		}

		void RobotController::HandleEvents(double t) {
			auto& w = model_.world;
			const bool airborne = Airborne();
			const bool armed = fcu_ && fcu_->Armed();

			// FAULT: the fcu lost its flight state.
			const bool failsafe = fcu_ && fcu_->InFailsafe();
			if (failsafe && !failsafe_prev_) {
				Raise(ControllerEvent::FAULT, t, "fcu failsafe");
				blocked_ = true;
				if (armed && !Landing()) PushSafety("emergency_land");
			}
			failsafe_prev_ = failsafe;

			const bool critical = w.Bool("battery.critical", t).value_or(false);
			if (critical && !crit_prev_) {
				Raise(ControllerEvent::BATTERY_CRITICAL, t);
				blocked_ = true;
				swap_pending_ = true;
				if (!armed) {
					swap_landed_ = true;
					journal_.Event(t, "swap_land");
					Stop(t);
				} else if (!Landing()) {
					PushSafety("emergency_land");  // land where it is, not at home
					returning_ = true;
				}
			}
			crit_prev_ = critical;

			const bool low = w.Bool("battery.low", t).value_or(false);
			if (low && !low_prev_) {
				Raise(ControllerEvent::BATTERY_LOW, t);
				blocked_ = true;
				swap_pending_ = true;
				// Finish the current task only if the energy for it, the way home and the reserve is there.
				if (airborne && !returning_ && current_ && !resources_.Feasible(*current_, w, t)) {
					if (c_.recharge) PushRecharge(t);
					if (!recharging_) PushReturn();
				}
			}
			low_prev_ = low;

			const auto inside = w.Bool("geofence.inside", t);
			if (inside) {
				if (!*inside && fence_prev_ && airborne) {
					Raise(ControllerEvent::GEOFENCE, t);
					if (!returning_) PushReturn();
				}
				fence_prev_ = *inside;
			}
		}

		void RobotController::HandleTaskEvents(const std::vector<Task::TaskEvent>& events, double t) {
			for (const auto& e : events) {
				task_log_.push_back({t, e});
				const bool ended = e.state == Task::TaskState::SUCCEEDED || e.state == Task::TaskState::FAILED;
				if (!e.behaviour && IsSafety(e.task_id)) {
					if (!ended) continue;
					const std::string name = e.task_id.substr(std::string(kSafetyPrefix).size());
					if (name == "recharge") {
						recharging_ = false;
						if (e.state == Task::TaskState::SUCCEEDED) {
							// Charged: take tasks again. A preempted task resumes from the stack.
							blocked_ = false;
							swap_pending_ = false;
							journal_.Event(t, "recharged");
						} else if (!swap_pending_) {
							blocked_ = false;  // a top-up that failed: work on with what is left
						}
						continue;
					}
					if (name == "land" || name == "emergency_land") {
						returning_ = false;
						if (swap_pending_) {
							swap_landed_ = true;
							journal_.Event(t, "swap_land");
							Stop(t);
						} else if (name == "emergency_land") {
							Stop(t);  // a fault: stay down
						}
					}
					continue;
				}
				if (e.behaviour) continue;
				if (recharging_ && e.task_id == "0") continue;  // a part of the recharge
				if (!records_.count(e.task_id)) {
					// A child of a complex task: the listener hears it, the journal does not (spec 12 §2.2).
					if (listener_) listener_(e, t);
					continue;
				}
				states_[e.task_id] = {e.state, e.reason};
				const char* pool = e.state == Task::TaskState::SUCCEEDED ? "DONE" : e.state == Task::TaskState::FAILED ? "FAILED" : "ACTIVE";
				Journal(e.task_id, pool, e.state, t);
				if (ended && e.task_id == current_id_) {
					current_ = nullptr;
					current_id_.clear();
				}
				if (listener_) listener_(e, t);
			}
		}

		// --- journal ---------------------------------------------------------------------------

		void RobotController::Journal(const std::string& id, const std::string& pool, Task::TaskState state, double t) {
			auto it = records_.find(id);
			if (it == records_.end()) return;
			journal_.TaskRecord(t, pool, executor_.IteratorOf(id), it->second, state);
		}

		void RobotController::JournalStack(double t) {
			std::vector<std::string> ids;
			for (const auto& label : executor_.StackLabels())
				if (records_.count(label)) ids.push_back(label);
			if (ids == last_stack_) return;
			last_stack_ = ids;
			journal_.Stack(t, ids);
		}
	}
}
