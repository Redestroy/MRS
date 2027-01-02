#pragma once
// Actions and their 64-bit argument layouts (spec 02 §1, §2 and §4).
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace MRS {
	namespace Device {
		// TEXT: up to 8 bytes of text in the argument itself. TEXT_REF: a checked handle to a text of any length
		// in the robot's text table (spec 02 §2.1).
		enum class ArgLayout { NONE, I64, F64, F32X2, I32X2, U32X2, TEXT, TEXT_REF };

		struct ActionInfo {
			const char* code;   // "A_PXY"
			const char* name;   // "POS_XY"
			ArgLayout layout;
			bool text = false;  // an extension that takes one quoted text (spec 02 §4.6)
		};

		// The leaf action codes of the version 0.1 registry (spec 02 §4.1-4.3).
		// A_MAP and A_FN are structural and have no layout.
		const std::vector<ActionInfo>& ActionRegistry();
		// A built-in code, or an extension that RegisterAction added.
		std::optional<ActionInfo> FindAction(std::string_view code);

		// An action code that a program adds to its own registry (spec 02 §4.6). Extensions are not
		// part of the protocol: only programs that register the same code can read a task that uses it.
		struct ExtensionAction {
			std::string code;  // "A_" and then capital letters and digits, such as A_RUN
			std::string name;  // "RUN"
			ArgLayout layout = ArgLayout::I64;
			// With `text`, the action takes one quoted text where other actions take their values, and
			// the parser keeps it as a string field. The task factory then turns it into the argument
			// with `resolve`, which returns nullopt to refuse it. The layout must be I64. A program
			// without `resolve` replaces the string with an integer field before it builds the task.
			bool text = false;
			std::function<std::optional<std::int64_t>(const std::string& text)> resolve;
		};

		// Adds an extension. Call it before the first task is parsed; it is not thread safe. False, and
		// nothing added, for a code that is taken (built-in, registered or reserved by spec 02 §4.5),
		// is not of the form A_[A-Z][A-Z0-9]*, or for `text` with another layout than I64.
		bool RegisterAction(ExtensionAction action);
		// The extensions registered so far, in order.
		std::vector<ActionInfo> ExtensionActions();
		// The argument for the text of a text extension; nullopt without `resolve`, or when it refuses.
		std::optional<std::int64_t> ResolveActionText(std::string_view code, const std::string& text);

		// Number of text values of a layout: 0, 1 or 2. TEXT and TEXT_REF have one, a string.
		int ValueCount(ArgLayout layout);
		bool IsIntegerLayout(ArgLayout layout);
		bool IsTextLayout(ArgLayout layout);

		// The longest text of a TEXT argument, in bytes.
		inline constexpr std::size_t kTextBytes = 8;
		// TEXT: the bytes, the first in the high byte, zero padded; nullopt when it is longer than 8 bytes or
		// holds a zero byte. TEXT_REF: the handle of the text in the text table; nullopt when the table is full.
		std::optional<std::uint64_t> PackText(ArgLayout layout, std::string_view text);
		// The inverse: the text of a TEXT argument, or the text a TEXT_REF handle stands for. nullopt for a
		// handle that the table never gave out: a handle is checked, never trusted.
		std::optional<std::string> UnpackText(ArgLayout layout, std::uint64_t arg);

		// The texts behind TEXT_REF handles (spec 02 §2.1), shared by every robot of the program. A text is
		// kept once and stays as long as the program runs; handles hold the text's index and a check of its
		// content, so a handle made up or taken from another program is refused. Thread safe.
		struct TextTableLimits {
			std::size_t texts = 65536;        // at most this many texts
			std::size_t bytes = 16u << 20;    // and this many bytes in all
		};
		std::optional<std::uint64_t> InternText(std::string_view text);
		std::optional<std::string> LookupText(std::uint64_t handle);
		void SetTextTableLimits(TextTableLimits limits);
		std::size_t TextTableSize();

		struct Action {
			std::string code;
			std::uint64_t arg = 0;

			// Value 1 is always the high half (spec 02 §2).
			double FirstHalfAsDouble() const;
			double SecondHalfAsDouble() const;
		};

		// A combined action: target -> action, all dispatched in the same tick (spec 02 §5).
		// A single action is a map with one entry whose target is "any".
		struct ActionMapEntry {
			std::string target;  // a device node name, or "any" (route by action code)
			Action action;
		};

		struct ActionMap {
			std::vector<ActionMapEntry> entries;
			bool combined = false;  // written as A_MAP
		};

		// What an actuator reports for a dispatched action (spec 03 §8.2).
		enum class ActionStatus { DONE, RUNNING, REJECTED, FAILED };

		// Packs text values by the layout rules. Returns nullopt if the layout takes the
		// other value type, the count is wrong, or a value is outside the layout's range
		// (binary32 range for F32X2, int32 for I32X2, uint32 for U32X2).
		std::optional<std::uint64_t> PackArgument(ArgLayout layout, const std::vector<double>& values);       // NONE, F64, F32X2
		std::optional<std::uint64_t> PackArgument(ArgLayout layout, const std::vector<std::int64_t>& values); // NONE, I64, I32X2, U32X2

		// The inverses of PackArgument.
		std::vector<double> UnpackReals(ArgLayout layout, std::uint64_t arg);
		std::vector<std::int64_t> UnpackIntegers(ArgLayout layout, std::uint64_t arg);
	}
}
