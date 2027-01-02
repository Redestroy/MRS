#pragma once
// The behaviour library (spec 03 §7): maps condition codes to the behaviour tasks that
// make the condition true.
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "mrs/task/Task.h"
#include "mrs/task/TaskFactory.h"

namespace MRS {
	namespace Task {
		struct BehaviourEntry {
			std::string name;       // "flyto.layered"
			std::string fulfils;    // a condition code, "C_P3"
			std::string qualifier;  // the predicate name for C_?, "sync" for a sync behaviour, otherwise "any"
			double priority = 0.0;
			std::shared_ptr<const Task> behaviour;  // normally a T_B
		};

		bool QualifierMatches(const std::string& pattern, const std::string& name);

		// One file of BehaviourLibrary::LoadFolder.
		struct LibraryFile {
			std::string path;
			std::size_t entries = 0;  // the behaviours it added
			std::string error;        // empty when it was loaded
		};

		class BehaviourLibrary {
		public:
			void Add(BehaviourEntry entry);
			// Adds every B_E record of a .mrsb text. Throws TaskLoadError.
			void Populate(const std::string& text, const TaskFactory& factory);
			void PopulateFromFile(const std::string& path, const TaskFactory& factory);
			// Adds every .mrsb file in `folder`, and in its subfolders when `recursive`, in the order of
			// their paths (spec 03 §7.3). A file with a mistake, or with a behaviour name that the library
			// or an earlier file already has, is left out as a whole, and its error is in the result. A
			// missing folder is a TaskLoadError.
			std::vector<LibraryFile> LoadFolder(const std::string& folder, const TaskFactory& factory, bool recursive = true);

			// The entry for an unmet condition: same code (and, for C_?, the predicate with the
			// wanted value T), static requirements met when a profile is given, highest
			// priority, and the first in file order on a tie. nullptr when there is none.
			// Entries named in `exclude` (already tried for this condition) are skipped. A sync
			// entry (qualifier "sync") is a candidate only when the condition reads world fields
			// peers may know (spec 15 §2.5); `sync_only` keeps only those, for an UNKNOWN condition.
			const BehaviourEntry* Find(const Condition& unmet, const CapabilityProfile* profile = nullptr,
			                           const std::set<std::string>& exclude = {}, bool sync_only = false) const;

			// The entry with this name, or nullptr.
			const BehaviourEntry* ByName(const std::string& name) const;
			// Changes one entry's priority, for this robot's copy of the library (spec 08 §8).
			// Returns false when there is no entry with that name.
			bool SetPriority(const std::string& name, double priority);

			const std::vector<BehaviourEntry>& Entries() const { return entries_; }

		private:
			std::vector<BehaviourEntry> entries_;
		};
	}
}
