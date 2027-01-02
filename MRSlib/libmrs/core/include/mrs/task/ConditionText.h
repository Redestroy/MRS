#pragma once
// Conditions in plain infix text (spec 03 §4.3), for people and tools: `camera.light > 80 and audio.speech`.
// The text is not part of the protocol: it turns into the condition records of spec 03 §4 and back.
//
//   expr    := or
//   or      := and ( ("or" | "||") and )*
//   and     := unary ( ("and" | "&&") unary )*
//   unary   := ("not" | "!") unary | "(" expr ")" | "true" | "false" | compare
//   compare := FIELD [ OP NUMBER [ "~" NUMBER ] ]      OP: < <= = == != >= >
//
// A bare FIELD is the predicate `FIELD T` (C_?); a comparison is C_m, where "~" gives the tolerance of
// = and !=; and, or and not are C_L 1, 2 and 3; true and false are C_N and C_F.
#include <stdexcept>
#include <string>
#include <string_view>

#include "mrs/protocol/Record.h"

namespace MRS {
	namespace Task {
		class ConditionTextError : public std::runtime_error {
		public:
			ConditionTextError(const std::string& what, std::size_t offset) : std::runtime_error(what), offset_(offset) {}
			std::size_t Offset() const { return offset_; }  // byte in the text

		private:
			std::size_t offset_;
		};

		// The condition record, with its children. Throws ConditionTextError.
		Protocol::Record ConditionFromText(std::string_view text);
		// The text of a condition record. Throws ConditionTextError for a condition that has no text form
		// (C_L other than AND, OR and NOT, and every code but C_N, C_F, C_?, C_m and C_L).
		std::string ConditionToText(const Protocol::Record& condition);
	}
}
