// The Linux port scan (spec 16 §4.7, BB plan T2) on a made-up /sys and /proc.
#include <filesystem>
#include <fstream>
#include <random>

#include "doctest.h"

#include "mrs/platform/LinuxScan.h"

using namespace MRS;
namespace fs = std::filesystem;

// Linux names a USB interface folder "1-3.2:1.0", which a Windows file system cannot hold, so the made-up
// computer can only be built on other systems.
#ifndef _WIN32
namespace {
	struct Computer {
		fs::path root;

		Computer() {
			std::random_device rd;
			root = fs::temp_directory_path() / ("mrs-linux-scan-" + std::to_string(rd()));
			fs::remove_all(root);
			fs::create_directories(root);
			Usb("usb1", "1d6b", "0002", "Root hub", "09");
		}
		~Computer() {
			std::error_code e;
			fs::remove_all(root, e);
		}
		void File(const std::string& path, const std::string& text) {
			fs::create_directories((root / path).parent_path());
			std::ofstream(root / path, std::ios::binary) << text;
		}
		void Usb(const std::string& address, const std::string& vendor, const std::string& product, const std::string& name,
		         const std::string& device_class = "00") {
			const std::string folder = "sys/bus/usb/devices/" + address + "/";
			File(folder + "idVendor", vendor + "\n");
			File(folder + "idProduct", product + "\n");
			File(folder + "bDeviceClass", device_class + "\n");
			File(folder + "serial", "SECRET\n");
			if (!name.empty()) File(folder + "product", name + "\n");
		}
		std::string Interface(const std::string& address, int number, const std::string& kind, const std::string& sub,
		                      const std::string& protocol) {
			const std::string folder = "sys/bus/usb/devices/" + address + "/" + address + ":1." + std::to_string(number) + "/";
			File(folder + "bInterfaceClass", kind + "\n");
			File(folder + "bInterfaceSubClass", sub + "\n");
			File(folder + "bInterfaceProtocol", protocol + "\n");
			return folder;
		}
		void Webcam(const std::string& address, int card) {
			Usb(address, "046d", "0825", "Webcam C270");
			File(Interface(address, 0, "0e", "01", "00") + "video4linux/video0/name", "\n");
			Interface(address, 1, "0e", "02", "00");
			const std::string name = "card" + std::to_string(card);
			File(Interface(address, 2, "01", "01", "00") + "sound/" + name + "/number", "\n");
			File("proc/asound/" + name + "/id", "U0x46d0x825\n");
			File("proc/asound/" + name + "/pcm0c/info", "");
		}
		void Serial(const std::string& address) {
			Usb(address, "0403", "6001", "FT232R USB UART");
			File(Interface(address, 0, "ff", "ff", "ff") + "ttyUSB0/port_number", "0\n");
		}
		void Hdmi() {
			std::string edid(128, '\0');
			edid.replace(72, 18, std::string("\0\0\0\xFC\0Test Screen\n ", 18));
			File("sys/class/drm/card0-HDMI-A-1/status", "connected\n");
			File("sys/class/drm/card0-HDMI-A-1/modes", "1920x1080\n1280x720\n");
			File("sys/class/drm/card0-HDMI-A-1/edid", edid);
		}
		void Csi() { File("sys/class/video4linux/video1/name", "vi-output, imx219 7-0010\n"); }
	};

	const Platform::LinuxPart* Find(const std::vector<Platform::LinuxPart>& parts, const std::string& function) {
		for (const auto& p : parts)
			if (p.function == function) return &p;
		return nullptr;
	}
}

TEST_CASE("the Linux scan finds USB, HDMI and CSI devices and their functions") {
	Computer pc;
	CHECK(Platform::ScanLinuxPorts(pc.root.string()).empty());  // the root hub is not a device

	pc.Hdmi();
	pc.Csi();
	pc.Usb("1-3", "0bda", "5411", "4-Port USB Hub", "09");
	pc.Webcam("1-3.2", 1);
	pc.Serial("1-2");
	const auto parts = Platform::ScanLinuxPorts(pc.root.string());

	const auto* display = Find(parts, "display");
	REQUIRE(display);
	CHECK(display->port == "HDMI");
	CHECK(display->address == "HDMI-A-1");
	CHECK(display->model == "Test Screen");
	CHECK(display->size == "1920x1080");
	CHECK(display->is_default);

	const auto* csi = Find(parts, "camera");
	REQUIRE(csi);
	CHECK(csi->port == "CSI");  // CSI comes before USB
	CHECK(csi->model == "imx219 7-0010");

	const auto* serial = Find(parts, "serial");
	REQUIRE(serial);
	CHECK(serial->address == "1-2");
	CHECK(serial->id == "0403:6001");
	CHECK(serial->device == "ttyUSB0");

	const auto* mic = Find(parts, "microphone");
	REQUIRE(mic);
	CHECK(mic->address == "1-3.2");
	CHECK(mic->device == "hw:1,0");
	for (const auto& p : parts) CHECK(p.model.find("SECRET") == std::string::npos);  // serial numbers are never read

	// In address order, a hub before what is on it.
	std::vector<std::string> usb;
	for (const auto& p : parts)
		if (p.port == "USB") usb.push_back(p.address + " " + p.function);
	CHECK(usb == std::vector<std::string>{"1-2 serial", "1-3 hub", "1-3.2 camera", "1-3.2 microphone"});

	// The spec 16 view: identities, and one address per function of a device with several.
	const auto infos = Platform::ToPortInfo(parts);
	REQUIRE(infos.size() == parts.size());
	auto info = [&](const std::string& address) -> const Port::PortInfo* {
		for (const auto& i : infos)
			if (i.address == address) return &i;
		return nullptr;
	};
	REQUIRE(info("HDMI-A-1"));
	CHECK(info("HDMI-A-1")->identity == "hdmi:Test-Screen");
	CHECK(info("HDMI-A-1")->type.Name() == "HDMI");
	REQUIRE(info("csi-0"));
	CHECK(info("csi-0")->identity == "csi:imx219");
	REQUIRE(info("1-2"));
	CHECK(info("1-2")->identity == "0403:6001");
	CHECK(info("1-3.2/camera"));
	CHECK(info("1-3.2/microphone"));

	// The provider opens what is there, and tells the driver where it is.
	Platform::LinuxPortProvider provider(pc.root.string());
	CHECK(provider.Scan().size() == infos.size());
	Port::PortAssignment a;
	a.node = "head.cam";
	a.requirement = "video";
	a.type = *Port::PortType::FromName("USB");
	a.address = "1-3.2/camera";
	auto port = provider.Open(a);
	REQUIRE(port);
	CHECK(dynamic_cast<Platform::LinuxPort&>(*port).Part().device == "video0");
	a.address = "1-4";
	CHECK_FALSE(provider.Open(a));
	CHECK(provider.PortTypes().size() == 3);
}
#endif

TEST_CASE("board connectors name where a device is plugged in") {
	std::string error;
	const auto board = Platform::ParseBoardPorts("# BB's Jetson\n"
	                                             "J4        HDMI internal HDMI-A-1\n"
	                                             "J9        USB  external 1-2 2-1\n"
	                                             "HUB       USB  internal 1-3\n"
	                                             "J10-upper USB  external 1-3.2\n",
	                                             &error);
	CHECK(error.empty());
	REQUIRE(board.size() == 4);
	CHECK(board[1].addresses == std::vector<std::string>{"1-2", "2-1"});
	Platform::LinuxPart p;
	p.port = "USB";
	p.address = "1-3.2.1";  // behind a hub on J10-upper
	REQUIRE(Platform::BoardPortOf(p, board));
	CHECK(Platform::BoardPortOf(p, board)->name == "J10-upper");
	p.address = "1-3.1";
	CHECK(Platform::BoardPortOf(p, board)->name == "HUB");
	p.address = "2-1";
	CHECK(Platform::BoardPortOf(p, board)->name == "J9");
	p.address = "1-30";  // not behind 1-3
	CHECK_FALSE(Platform::BoardPortOf(p, board));
	p.port = "HDMI";
	p.address = "HDMI-A-1";
	CHECK(Platform::BoardPortOf(p, board)->name == "J4");

	CHECK(Platform::ParseBoardPorts("J4 HDMI internal\n", &error).empty());
	CHECK(error == "line 1: NAME TYPE STATUS ADDRESS... expected");
}
