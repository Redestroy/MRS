// Ported from the BB head node (github.com/Redestroy/BB, software/devices/Scan.cpp, MIT, same author).
#include "mrs/platform/LinuxScan.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <regex>
#include <utility>

namespace MRS {
namespace Platform {
	namespace {
		namespace fs = std::filesystem;

		bool StartsWith(const std::string &text, const std::string &start) {
			return text.compare(0, start.size(), start) == 0;
		}

		// The start of a file, or empty. A device can disappear at any moment, so nothing here is an error.
		std::string Read(const fs::path &file) {
			std::ifstream in(file, std::ios::binary);
			char data[4096];
			in.read(data, sizeof data);
			return std::string(data, static_cast<std::size_t>(in.gcount()));
		}

		// Text from a device: printable ASCII only, without spaces around it, and not too long for a line.
		std::string Clean(const std::string &text) {
			std::string out;
			for (const char c : text)
				if (c > ' ' && c < 127)
					out += c;
				else if (!out.empty() && out.back() != ' ')
					out += ' ';
			out.resize(std::min<std::size_t>(out.size(), 60));
			while (!out.empty() && out.back() == ' ')
				out.pop_back();
			return out;
		}
		std::string ReadLine(const fs::path &file) {
			const std::string text = Read(file);
			return Clean(text.substr(0, text.find('\n')));
		}

		std::vector<std::string> List(const fs::path &folder) {
			std::vector<std::string> names;
			std::error_code error;
			for (fs::directory_iterator it(folder, error), end; !error && it != end; it.increment(error))
				names.push_back(it->path().filename().string());
			std::sort(names.begin(), names.end());
			return names;
		}
		std::string FirstWith(const fs::path &folder, const std::string &start) {
			for (const std::string &name : List(folder))
				if (StartsWith(name, start))
					return name;
			return {};
		}

		// The numbers in "1-2.10", which put 1-2.10 after 1-2.9 and a hub before its devices.
		std::vector<int> Numbers(const std::string &address) {
			std::vector<int> numbers;
			bool in_number = false;
			for (const char c : address) {
				const bool digit = std::isdigit(static_cast<unsigned char>(c));
				if (digit && !in_number)
					numbers.push_back(0);
				if (digit)
					numbers.back() = numbers.back() * 10 + (c - '0');
				in_number = digit;
			}
			return numbers;
		}

		// ---- Sound

		// $HOME, for the user's ALSA configuration; none on Windows, which has no ALSA.
		std::string HomeDir() {
#ifdef _WIN32
			return {};
#else
			const char *home = std::getenv("HOME");
			return home ? home : "";
#endif
		}

		// "hw:1,0" for the first output ('p') or input ('c') of "card1", or empty when it has none.
		std::string FirstPcm(const fs::path &root, const std::string &card, char direction) {
			for (const std::string &name : List(root / "proc/asound" / card)) // "pcm0p"
				if (StartsWith(name, "pcm") && name.back() == direction)
					return "hw:" + card.substr(4) + "," + name.substr(3, name.size() - 4);
			return {};
		}

		// The card that ALSA programs use unless told otherwise, for example "card0". Knows the usual ways to set it, in the
		// user's or the system's ALSA configuration. A default that is only set in PulseAudio is not seen.
		std::string DefaultCard(const fs::path &root) {
			static const std::regex comment("#[^\n]*");
			static const std::regex setting("defaults\\.pcm\\.card[\\s=]+\"?(\\w+)|"
			                                "pcm\\.!?default\\s*=?\\s*\\{[^}]*?(?:\\bcard[\\s=]+\"?|hw:(?:CARD=)?)(\\w+)");
			const std::string home = HomeDir();
			const fs::path files[] = {root / fs::path(home.empty() ? "/" : home).relative_path() / ".asoundrc", root / "etc/asound.conf"};
			std::string card = "0";
			for (const fs::path &file : files) {
				const std::string text = std::regex_replace(Read(file), comment, "");
				std::smatch found;
				if (std::regex_search(text, found, setting)) {
					card = found[1].matched ? found[1] : found[2];
					break;
				}
			}
			if (!std::isdigit(static_cast<unsigned char>(card[0])))
				for (const std::string &name : List(root / "proc/asound")) // a card's own name instead of its number
					if (StartsWith(name, "card") && ReadLine(root / "proc/asound" / name / "id") == card)
						return name;
			return "card" + card;
		}

		// ---- USB

		// What the interfaces of a USB device say it can do, with the name of the driver's device where there is one.
		std::map<std::string, std::string> UsbFunctions(const fs::path &root, const fs::path &device,
		                                                const std::string &address) {
			std::map<std::string, std::string> functions;
			bool other_input = false;
			for (const std::string &name : List(device)) {
				if (!StartsWith(name, address + ":"))
					continue;
				const fs::path interface = device / name;
				const std::string kind = ReadLine(interface / "bInterfaceClass");
				const std::string protocol = ReadLine(interface / "bInterfaceProtocol");
				if (kind == "03") {
					if (protocol == "01")
						functions["keyboard"];
					else if (protocol == "02")
						functions["mouse"];
					else
						other_input = true;
				} else if (kind == "08") {
					functions["storage"];
				} else if (kind == "0e") {
					// One interface of a camera controls it, and has the device. The others bring the pictures.
					std::string &video = functions["camera"];
					if (video.empty())
						video = FirstWith(interface / "video4linux", "video");
				} else if (kind == "e0" && protocol == "01" && ReadLine(interface / "bInterfaceSubClass") == "01") {
					functions["bluetooth"];
				}
				if (const std::string card = FirstWith(interface / "sound", "card"); !card.empty()) {
					if (const std::string out = FirstPcm(root, card, 'p'); !out.empty())
						functions["speaker"] = out;
					if (const std::string in = FirstPcm(root, card, 'c'); !in.empty())
						functions["microphone"] = in;
				}
				std::string tty = FirstWith(interface, "ttyUSB");
				if (tty.empty())
					tty = FirstWith(interface / "tty", "tty");
				if (!tty.empty())
					functions["serial"] = tty;
				for (const std::string &net : List(interface / "net"))
					functions[ReadLine(interface / "net" / net / "type") == "280" ? "can" : "network"] = net; // 280: ARPHRD_CAN
			}
			if (functions.empty())
				functions[other_input ? "input" : "unknown"];
			return functions;
		}

		void ScanUsb(const fs::path &root, std::vector<LinuxPart> &parts) {
			const fs::path bus = root / "sys/bus/usb/devices";
			std::vector<std::string> addresses;
			for (const std::string &name : List(bus))
				// "usb1" is the computer's own controller, and "1-2:1.0" an interface of 1-2.
				if (std::isdigit(static_cast<unsigned char>(name[0])) && name.find(':') == std::string::npos)
					addresses.push_back(name);
			std::sort(addresses.begin(), addresses.end(),
			          [](const std::string &a, const std::string &b) { return Numbers(a) < Numbers(b); });
			for (const std::string &address : addresses) {
				const fs::path device = bus / address;
				LinuxPart part;
				part.port = "USB";
				part.address = address;
				const std::string vendor = ReadLine(device / "idVendor"), product = ReadLine(device / "idProduct");
				if (vendor.empty() || product.empty())
					continue; // just unplugged
				part.id = vendor + ":" + product;
				const std::string maker = ReadLine(device / "manufacturer");
				part.model = ReadLine(device / "product");
				if (!maker.empty() && !StartsWith(part.model, maker))
					part.model = Clean(maker + " " + part.model);

				if (part.model.empty())
					part.model = part.id;

				if (ReadLine(device / "bDeviceClass") == "09") {
					// A USB 3 hub is there twice, once for each speed. Its fast half only matters when something uses it.
					const bool fast = std::atoi(ReadLine(device / "speed").c_str()) >= 5000;
					const bool used = std::any_of(addresses.begin(), addresses.end(),
					                              [&](const std::string &other) { return StartsWith(other, address + "."); });
					if (fast && !used)
						continue;
					part.function = "hub";
					parts.push_back(part);
					continue;
				}
				for (const auto &[type, name] : UsbFunctions(root, device, address)) {
					part.function = type;
					part.device = name;
					if (type == "unknown" && part.model != part.id)
						part.model += " [" + part.id + "]";
					parts.push_back(part);
				}
			}
		}

		// ---- HDMI

		// The monitor's name in its EDID, or empty.
		std::string EdidName(const std::string &edid) {
			for (std::size_t at = 54; at + 18 <= 126 && at + 18 <= edid.size(); at += 18)
				if (edid.compare(at, 5, std::string("\0\0\0\xFC\0", 5)) == 0) {
					const std::string name = edid.substr(at + 5, 13);
					return Clean(name.substr(0, name.find('\n')));
				}
			return {};
		}

		// What NVIDIA's display driver for the Nano says about its display. The size is in the framebuffer's list of modes, as
		// "D:1920x1080p-60" with the display's own first, and the name is only in the sound card's file for the display.
		void DescribeNvidiaDisplay(const fs::path &root, LinuxPart &display) {
			static const std::regex mode("\\w:(\\d+x\\d+)[pi]-.*"), name("(?:^|\n)monitor_name[ \t]+([^\n]+)");
			std::smatch found;
			const std::string first = ReadLine(root / "sys/class/graphics/fb0/modes");
			if (std::regex_match(first, found, mode))
				display.size = found[1];
			for (const std::string &card : List(root / "proc/asound"))
				if (StartsWith(card, "card"))
					for (const std::string &file : List(root / "proc/asound" / card))
						if (StartsWith(file, "eld#")) {
							const std::string eld = Read(root / "proc/asound" / card / file);
							if (std::regex_search(eld, found, name))
								display.model = Clean(found[1]);
						}
		}

		void ScanHdmi(const fs::path &root, std::vector<LinuxPart> &parts) {
			std::vector<LinuxPart> displays;
			LinuxPart display;
			display.function = "display";
			display.port = "HDMI";
			for (const std::string &name : List(root / "sys/class/drm")) {
				const std::size_t at = name.find("-HDMI-");
				const fs::path connector = root / "sys/class/drm" / name;
				if (at == std::string::npos || ReadLine(connector / "status") != "connected")
					continue;
				display.address = name.substr(at + 1);
				display.model = EdidName(Read(connector / "edid"));
				display.size = ReadLine(connector / "modes"); // the first one is the display's own
				displays.push_back(display);
			}
			if (displays.empty()) {
				// NVIDIA's own display driver for the Nano has no status file above, only a switch.
				bool connected = ReadLine(root / "sys/class/switch/hdmi/state") == "1";
				for (const std::string &name : List(root / "sys/class/extcon"))
					connected |= ("\n" + Read(root / "sys/class/extcon" / name / "state")).find("\nHDMI=1") != std::string::npos;
				if (connected) {
					display.address = "HDMI-A-1";
					DescribeNvidiaDisplay(root, display);
					displays.push_back(display);
				}
			}

			// A sound card for HDMI says whether the display that is connected has sound. With several displays it does
			// not say which one it is, so the speaker is only listed with a single display.
			std::string sound;
			for (const std::string &card : List(root / "proc/asound"))
				if (StartsWith(card, "card"))
					for (const std::string &file : List(root / "proc/asound" / card))
						if (StartsWith(file, "eld#")) {
							const std::string eld = Read(root / "proc/asound" / card / file);
							const std::size_t at = eld.find("sad_count"); // the number of sound formats it takes
							if (at != std::string::npos && std::atoi(eld.c_str() + at + 9) > 0)
								sound = FirstPcm(root, card, 'p');
						}
			parts.insert(parts.end(), displays.begin(), displays.end());
			if (displays.size() == 1 && !sound.empty()) {
				LinuxPart speaker = displays[0];
				speaker.function = "speaker";
				speaker.model.clear();
				speaker.size.clear();
				speaker.device = sound;
				parts.push_back(speaker);
			}
		}

		// ---- Camera connector

		void ScanCsi(const fs::path &root, std::vector<LinuxPart> &parts) {
			int count = 0;
			for (const std::string &name : List(root / "sys/class/video4linux")) {
				// The Jetson's video input names itself and the sensor: "vi-output, imx219 7-0010".
				const std::string start = "vi-output, ";
				const std::string model = ReadLine(root / "sys/class/video4linux" / name / "name");
				if (StartsWith(model, start))
					parts.push_back(
					    {"camera", "CSI", "csi-" + std::to_string(count++), model.substr(start.size()), "", name, "", false});
			}
		}
	} // namespace

	std::vector<LinuxPart> ScanLinuxPorts(const std::string &root) {
		const fs::path base = root.empty() ? "/" : root;
		std::vector<LinuxPart> parts;
		ScanHdmi(base, parts);
		ScanCsi(base, parts);
		ScanUsb(base, parts);

		const std::string card = "hw:" + DefaultCard(base).substr(4) + ",";
		bool display = false;
		for (LinuxPart &part : parts) {
			if (part.function == "speaker" || part.function == "microphone")
				part.is_default = StartsWith(part.device, card);
			else if (part.function == "display")
				part.is_default = !std::exchange(display, true);
		}
		return parts;
	}

	// ---- Board connectors

	std::vector<BoardPort> ParseBoardPorts(const std::string &text, std::string *error) {
		std::vector<BoardPort> out;
		std::size_t line_no = 0, start = 0;
		while (start <= text.size()) {
			const std::size_t end = std::min(text.find('\n', start), text.size());
			const std::string line = text.substr(start, end - start);
			start = end + 1;
			++line_no;
			std::vector<std::string> words;
			std::string word;
			for (const char c : line + " ") {
				if (c == ' ' || c == '\t' || c == '\r') {
					if (!word.empty()) words.push_back(std::move(word));
					word.clear();
				} else {
					word += c;
				}
			}
			if (words.empty() || words[0][0] == '#') continue;
			if (words.size() < 4) {
				if (error) *error = "line " + std::to_string(line_no) + ": NAME TYPE STATUS ADDRESS... expected";
				return {};
			}
			BoardPort p;
			p.name = words[0];
			p.type = words[1];
			p.status = words[2];
			p.addresses.assign(words.begin() + 3, words.end());
			out.push_back(std::move(p));
		}
		if (error) error->clear();
		return out;
	}

	const BoardPort *BoardPortOf(const LinuxPart &part, const std::vector<BoardPort> &board) {
		const BoardPort *best = nullptr;
		std::size_t best_len = 0;
		for (const BoardPort &p : board) {
			if (p.type != part.port) continue;
			for (const std::string &a : p.addresses) {
				const bool match = part.address == a || StartsWith(part.address, a + ".");
				if (match && a.size() > best_len) {
					best = &p;
					best_len = a.size();
				}
			}
		}
		return best;
	}

	// ---- The spec 16 view

	namespace {
		std::string Dashed(std::string text) {
			for (char &c : text)
				if (c == ' ' || c == ':' || c == '@') c = '-';
			return text;
		}
	}

	std::vector<Port::PortInfo> ToPortInfo(const std::vector<LinuxPart> &parts) {
		std::map<std::pair<std::string, std::string>, int> functions;
		for (const LinuxPart &p : parts) ++functions[{p.port, p.address}];
		std::vector<Port::PortInfo> out;
		for (const LinuxPart &p : parts) {
			const auto type = Port::PortType::FromName(p.port);
			if (!type) continue;
			std::string identity;
			if (p.port == "USB") identity = p.id;
			else if (p.port == "HDMI") identity = "hdmi:" + (p.model.empty() ? std::string("display") : Dashed(p.model));
			else identity = Dashed(p.port == "CSI" ? "csi" : p.port) + ":" + (p.model.empty() ? std::string("camera") : Dashed(p.model.substr(0, p.model.find(' '))));
			std::string address = p.address;
			if (functions[{p.port, p.address}] > 1) address += "/" + p.function;
			out.emplace_back(*type, address, identity);
		}
		return out;
	}

	std::vector<Port::PortInfo> LinuxPortProvider::Scan() {
		parts_ = ScanLinuxPorts(root_);
		return ToPortInfo(parts_);
	}

	std::unique_ptr<Port::Port> LinuxPortProvider::Open(const Port::PortAssignment &assignment) {
		parts_ = ScanLinuxPorts(root_);
		const auto infos = ToPortInfo(parts_);
		for (std::size_t k = 0; k < infos.size(); ++k)
			if (infos[k].type == assignment.type && infos[k].address == assignment.address)
				return std::make_unique<LinuxPort>(assignment, parts_[k]);
		return nullptr;
	}

	std::vector<Port::PortType> LinuxPortProvider::PortTypes() const {
		return {*Port::PortType::FromName("USB"), *Port::PortType::FromName("HDMI"), *Port::PortType::FromName("CSI")};
	}
} // namespace Platform
} // namespace MRS
