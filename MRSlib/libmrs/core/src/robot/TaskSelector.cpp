#include "mrs/robot/TaskSelector.h"

namespace MRS {
	namespace Robot {
		std::size_t PrioritySelector::Select(const std::vector<SelectorEntry>& pending, const Environment::Worldview& w, double t) {
			std::size_t best = 0;
			double best_score = 0.0;
			for (std::size_t i = 0; i < pending.size(); ++i) {
				const auto& e = pending[i];
				const double size = size_ ? size_(*e.task, w, t, e.arrival) : 1.0;
				const double score = e.task->EffectivePriority() * size;
				if (i == 0 || score > best_score) {
					best = i;
					best_score = score;
				}
			}
			return best;
		}
	}
}
