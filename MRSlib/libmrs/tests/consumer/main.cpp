// Parses a task, registers an extension action, and builds a processor catalog: enough to show that the
// headers and libraries of an installed or embedded libmrs link.
#include <cstdio>

#include <mrs/algorithms/Allocator.h>
#include <mrs/device/Action.h>
#include <mrs/protocol/Parser.h>
#include <mrs/world/ProcessorCatalog.h>

int main() {
	MRS::Device::ExtensionAction run;
	run.code = "A_XRUN";
	run.name = "CONSUMER_RUN";
	run.layout = MRS::Device::ArgLayout::I64;
	if (!MRS::Device::RegisterAction(run)) return 1;
	const auto parsed = MRS::Protocol::Parse("T: T_A c.1 1 0 C_1 C_2 A_1/\nC_1: C_N/\nC_2: C_N/\nA_1: A_XRUN 7/\n");
	if (!parsed.Ok()) {
		std::printf("parse failed: %s\n", parsed.error->message.c_str());
		return 1;
	}
	if (MRS::Environment::ProcessorCatalog::Default().Entries().empty()) return 1;
	std::printf("libmrs consumer ok\n");
	return 0;
}
