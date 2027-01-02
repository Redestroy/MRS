// mrs_ports: what Linux says is connected (spec 16 §4.7), as the Linux port provider reports it.
//   mrs_ports [--root DIR] [--board ports.txt]
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "mrs/platform/LinuxScan.h"

int main(int argc, char** argv) {
	std::string root, board_file;
	for (int i = 1; i < argc; ++i) {
		const std::string a = argv[i];
		if (a == "--root" && i + 1 < argc) root = argv[++i];
		else if (a == "--board" && i + 1 < argc) board_file = argv[++i];
		else {
			std::cerr << "usage: mrs_ports [--root DIR] [--board ports.txt]\n";
			return 2;
		}
	}
	std::vector<MRS::Platform::BoardPort> board;
	if (!board_file.empty()) {
		std::ifstream in(board_file);
		if (!in) {
			std::cerr << "mrs_ports: cannot read " << board_file << "\n";
			return 1;
		}
		std::stringstream text;
		text << in.rdbuf();
		std::string error;
		board = MRS::Platform::ParseBoardPorts(text.str(), &error);
		if (!error.empty()) {
			std::cerr << "mrs_ports: " << board_file << ": " << error << "\n";
			return 1;
		}
	}
	const auto parts = MRS::Platform::ScanLinuxPorts(root);
	const auto infos = MRS::Platform::ToPortInfo(parts);
	for (std::size_t k = 0; k < parts.size(); ++k) {
		const auto& p = parts[k];
		std::cout << infos[k].type.Name() << "\t" << infos[k].address << "\t" << p.function << "\t" << infos[k].identity << "\t"
		          << (p.device.empty() ? "-" : p.device) << "\t" << (p.model.empty() ? "-" : p.model);
		if (!p.size.empty()) std::cout << " " << p.size;
		if (p.is_default) std::cout << " (default)";
		if (!board.empty()) {
			const auto* b = MRS::Platform::BoardPortOf(p, board);
			std::cout << "\t" << (b ? b->name + " " + b->status : std::string("-"));
		}
		std::cout << "\n";
	}
	return 0;
}
