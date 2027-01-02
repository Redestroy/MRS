#pragma once
// Which task of the robot's own list runs next (spec 08 §3.2a, BB plan P6, JB 2027-01-02). A single
// robot's choice only: it is asked when the executor is free, never switches a running task, does not
// retry and sends no messages. Choosing among robots stays with the MRS layer's allocators (spec 09).
#include <functional>
#include <memory>
#include <vector>

#include "mrs/task/Task.h"
#include "mrs/world/Worldview.h"

namespace MRS {
	namespace Robot {
		struct SelectorEntry {
			const Task::Task* task = nullptr;
			double arrival = 0.0;  // when the controller got the task
		};

		class ITaskSelector {
		public:
			virtual ~ITaskSelector() = default;
			// The index of the task to run next in `pending` (never empty; list order).
			virtual std::size_t Select(const std::vector<SelectorEntry>& pending, const Environment::Worldview& w, double t) = 0;
		};

		// Today's behaviour: the list in order.
		class OrderSelector : public ITaskSelector {
		public:
			std::size_t Select(const std::vector<SelectorEntry>&, const Environment::Worldview&, double) override { return 0; }
		};

		// size_est(task, w, t, arrival) of priority = base × size_est (JB decision 2).
		using SizeFunction = std::function<double(const Task::Task&, const Environment::Worldview&, double t, double arrival)>;

		// The highest base × size_est; base is the task's effective priority. Ties go to the earlier
		// task in the list. Without a size function size_est is 1, so only the base counts.
		class PrioritySelector : public ITaskSelector {
		public:
			explicit PrioritySelector(SizeFunction size = {}) : size_(std::move(size)) {}
			std::size_t Select(const std::vector<SelectorEntry>& pending, const Environment::Worldview& w, double t) override;

		private:
			SizeFunction size_;
		};
	}
}
