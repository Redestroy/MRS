// mrs_cond: conditions between plain text and MRS condition records (spec 03 §4.3, plan BB T1).
// Usage:
//   mrs_cond "camera.light > 80 and audio.speech"   prints the condition records
//   mrs_cond --text "C: C_m battery.remaining ge 0.3 0/"   prints the text of a condition record
// Exit code 0 on success, 1 for a text or record that cannot be read, 2 for a wrong call.
#include <iostream>
#include <string>

#include "mrs/protocol/Parser.h"
#include "mrs/protocol/Writer.h"
#include "mrs/task/ConditionText.h"

int main(int argc, char** argv) {
	const std::string usage = "usage: mrs_cond TEXT\n       mrs_cond --text RECORDS\n";
	if (argc == 2 && std::string(argv[1]) != "--text") {
		try {
			std::cout << MRS::Protocol::Write(MRS::Task::ConditionFromText(argv[1]));
			return 0;
		} catch (const MRS::Task::ConditionTextError& e) {
			std::cerr << "at character " << e.Offset() + 1 << ": " << e.what() << "\n";
			return 1;
		}
	}
	if (argc == 3 && std::string(argv[1]) == "--text") {
		const auto parsed = MRS::Protocol::Parse(argv[2]);
		if (!parsed.Ok()) {
			std::cerr << MRS::Protocol::ErrorClassName(parsed.error->error_class) << ": " << parsed.error->message << "\n";
			return 1;
		}
		if (parsed.document.records.empty() || parsed.document.records[0].kind != 'C') {
			std::cerr << "expected a condition record (C: ...)\n";
			return 1;
		}
		try {
			std::cout << MRS::Task::ConditionToText(parsed.document.records[0]) << "\n";
			return 0;
		} catch (const MRS::Task::ConditionTextError& e) {
			std::cerr << e.what() << "\n";
			return 1;
		}
	}
	std::cerr << usage;
	return 2;
}
