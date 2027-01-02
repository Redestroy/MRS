#include "mrs/world/Processor.h"

#include <algorithm>
#include <chrono>
#include <map>

#include "mrs/BuildError.h"
#include "mrs/world/ProcessorCatalog.h"

namespace MRS {
	namespace Environment {
		void ViewRouter::Subscribe(IViewProcessor* p) {
			for (const auto& code : p->Subscriptions()) routes_.emplace_back(code, p);
		}

		std::size_t ViewRouter::Route(const View& v, Worldview& w, double t) const {
			std::size_t n = 0;
			for (const auto& r : routes_)
				if (r.first == v.code) {
					r.second->Process(v, w, t);
					++n;
				}
			return n;
		}

		namespace {
			constexpr double kStatsWeight = 0.1;

			void Average(std::optional<double>& mean, double seconds) {
				mean = mean ? *mean + kStatsWeight * (seconds - *mean) : seconds;
			}

			double Since(std::chrono::steady_clock::time_point start) {
				return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
			}
		}

		void ProcessorChain::Add(std::unique_ptr<IViewProcessor> processor) {
			stats_[processor->Name()];
			processors_.push_back(std::move(processor));
			built_ = false;
		}

		bool ProcessorChain::Remove(const std::string& name) {
			auto it = std::find_if(processors_.begin(), processors_.end(), [&](const auto& p) { return p->Name() == name; });
			if (it == processors_.end()) return false;
			processors_.erase(it);
			stats_.erase(name);
			built_ = false;
			return true;
		}

		IViewProcessor* ProcessorChain::Find(const std::string& name) const {
			for (const auto& p : processors_)
				if (p->Name() == name) return p.get();
			return nullptr;
		}

		std::vector<const IViewProcessor*> ProcessorChain::Processors() const {
			std::vector<const IViewProcessor*> out;
			for (const auto& p : processors_) out.push_back(p.get());
			return out;
		}

		void ProcessorChain::Build() {
			std::map<std::string, std::string> provided;  // field -> processor
			std::map<std::string, std::vector<std::size_t>> writers;  // field -> processors providing or offering it
			for (std::size_t k = 0; k < processors_.size(); ++k) {
				const auto& p = processors_[k];
				for (const auto& f : p->Provides()) {
					auto [it, fresh] = provided.emplace(f, p->Name());
					if (!fresh) throw BuildError("field " + f + " is provided by both " + it->second + " and " + p->Name());
					writers[f].push_back(k);
				}
				for (const auto& o : p->Offers()) writers[o.field].push_back(k);
			}
			for (const auto& p : processors_)
				for (const auto& o : p->Offers())
					if (provided.count(o.field))
						throw BuildError("field " + o.field + " is provided by " + provided[o.field] + " and offered by " + p->Name());

			// Kahn's algorithm, picking the earliest-added ready processor each time.
			const std::size_t n = processors_.size();
			std::vector<std::vector<std::size_t>> after(n);
			std::vector<std::size_t> pending(n, 0);
			for (std::size_t k = 0; k < n; ++k)
				for (const auto& need : processors_[k]->Needs()) {
					auto it = writers.find(need);
					if (it == writers.end()) continue;
					for (std::size_t w : it->second) {
						if (w == k) continue;
						after[w].push_back(k);
						++pending[k];
					}
				}
			order_.clear();
			std::vector<bool> placed(n, false);
			for (std::size_t round = 0; round < n; ++round) {
				std::size_t next = n;
				for (std::size_t k = 0; k < n; ++k)
					if (!placed[k] && pending[k] == 0) {
						next = k;
						break;
					}
				if (next == n) {
					std::string names;
					for (std::size_t k = 0; k < n; ++k)
						if (!placed[k]) names += (names.empty() ? "" : ", ") + processors_[k]->Name();
					throw BuildError("processor needs form a cycle: " + names);
				}
				placed[next] = true;
				order_.push_back(processors_[next].get());
				for (std::size_t k : after[next]) --pending[k];
			}
			routes_.clear();
			order_stats_.clear();
			for (std::size_t k = 0; k < order_.size(); ++k) {
				for (const auto& code : order_[k]->Subscriptions()) routes_.emplace_back(code, k);
				order_stats_.push_back(&stats_[order_[k]->Name()]);
			}
			built_ = true;
		}

		const std::vector<IViewProcessor*>& ProcessorChain::Order() {
			if (!built_) Build();
			return order_;
		}

		std::vector<std::string> ProcessorChain::Prune(const std::set<std::string>& views) {
			const auto resolution = ProcessorCatalog::FromProcessors(Processors()).Resolve(views);
			std::vector<std::string> removed;
			for (const auto& p : Processors())
				if (std::find(resolution.active.begin(), resolution.active.end(), p->Name()) == resolution.active.end())
					removed.push_back(p->Name());
			for (const auto& name : removed) Remove(name);
			return removed;
		}

		void ProcessorChain::Update(const std::vector<View>& views, Worldview& w, double t) {
			if (!built_) Build();
			using Clock = std::chrono::steady_clock;
			for (const auto& v : views) {
				for (const auto& tap : taps_)
					if (tap.codes.empty() || std::find(tap.codes.begin(), tap.codes.end(), v.code) != tap.codes.end()) tap.call(v, t);
				for (const auto& [code, k] : routes_) {
					if (code != v.code) continue;
					ProcessorStats& stats = *order_stats_[k];
					const auto start = timing_ ? Clock::now() : Clock::time_point{};
					order_[k]->Process(v, w, t);
					if (timing_) Average(stats.process_seconds, Since(start));
					++stats.views;
					stats.last_view = t;
				}
			}
			for (std::size_t k = 0; k < order_.size(); ++k) {
				const auto start = timing_ ? Clock::now() : Clock::time_point{};
				order_[k]->Tick(w, t);
				if (timing_) Average(order_stats_[k]->tick_seconds, Since(start));
			}
			w.RefreshSources(t);
		}

		const ProcessorStats* ProcessorChain::Stats(const std::string& name) const {
			auto it = stats_.find(name);
			return it == stats_.end() ? nullptr : &it->second;
		}

		std::size_t ProcessorChain::AddTap(std::vector<std::string> codes, ViewTap tap) {
			taps_.push_back({next_tap_, std::move(codes), std::move(tap)});
			return next_tap_++;
		}

		bool ProcessorChain::RemoveTap(std::size_t id) {
			auto it = std::find_if(taps_.begin(), taps_.end(), [&](const Tap& tap) { return tap.id == id; });
			if (it == taps_.end()) return false;
			taps_.erase(it);
			return true;
		}
	}
}
