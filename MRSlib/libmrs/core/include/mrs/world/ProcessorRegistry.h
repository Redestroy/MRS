#pragma once
// Processors that a program adds to every robot it builds (spec 05 §5.5), beside the UAV processors:
// registered once, described for the self model, and made anew for each robot.
#include <functional>
#include <memory>
#include <vector>

#include "mrs/world/Processor.h"
#include "mrs/world/ProcessorCatalog.h"

namespace MRS {
	namespace Environment {
		class ProcessorRegistry {
		public:
			using Factory = std::function<std::unique_ptr<IViewProcessor>()>;

			// Adds a kind of processor. `make` is called once now, to describe it, and again for every
			// robot. Throws BuildError when it gives no processor, or one whose name the default catalog
			// or an earlier entry already has.
			void Add(Factory make);
			std::size_t Size() const { return factories_.size(); }

			// The default catalog (spec 05 §5.2) and these processors. Give it to BuildOptions::catalog, so
			// that the self model knows the fields they write.
			ProcessorCatalog Catalog() const;
			// One new processor of each kind, in the order they were added.
			std::vector<std::unique_ptr<IViewProcessor>> Make() const;

		private:
			std::vector<Factory> factories_;
			std::vector<ProcessorDescriptor> described_;
		};
	}
}
