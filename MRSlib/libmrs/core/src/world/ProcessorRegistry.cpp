#include "mrs/world/ProcessorRegistry.h"

#include "mrs/BuildError.h"

namespace MRS {
	namespace Environment {
		void ProcessorRegistry::Add(Factory make) {
			if (!make) throw BuildError("a processor registry entry needs a factory");
			const auto sample = make();
			if (!sample) throw BuildError("a processor factory gave no processor");
			auto described = ProcessorCatalog::FromProcessors({sample.get()}).Entries().front();
			auto taken = [&](const std::vector<ProcessorDescriptor>& entries) {
				for (const auto& d : entries)
					if (d.name == described.name) return true;
				return false;
			};
			if (taken(ProcessorCatalog::Default().Entries()) || taken(described_))
				throw BuildError("a processor named " + described.name + " is already registered");
			factories_.push_back(std::move(make));
			described_.push_back(std::move(described));
		}

		ProcessorCatalog ProcessorRegistry::Catalog() const {
			ProcessorCatalog catalog = ProcessorCatalog::Default();
			for (const auto& d : described_) catalog.Add(d);
			return catalog;
		}

		std::vector<std::unique_ptr<IViewProcessor>> ProcessorRegistry::Make() const {
			std::vector<std::unique_ptr<IViewProcessor>> out;
			for (const auto& make : factories_) {
				auto p = make();
				if (!p) throw BuildError("a processor factory gave no processor");
				out.push_back(std::move(p));
			}
			return out;
		}
	}
}
