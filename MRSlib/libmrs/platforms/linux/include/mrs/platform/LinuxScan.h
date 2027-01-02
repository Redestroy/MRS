#pragma once
// What Linux says is connected (spec 16 §4.7, BB plan T2): USB devices, HDMI displays, CSI cameras and
// their sound and serial functions. Only reads files under /sys, /proc and the ALSA configuration; never
// opens a device. From the BB head node (github.com/Redestroy/BB, devices/Scan.cpp, MIT).
//
// Plain C++17 (std::filesystem), so it builds everywhere; on other systems it finds nothing unless given
// a `root` folder that holds a made-up /sys and /proc, as the tests do.
#include <memory>
#include <string>
#include <vector>

#include "mrs/port/Port.h"

namespace MRS {
	namespace Platform {
		// One function of a connected device. A device with several (a camera with a microphone) gives
		// one part for each, with the same port and address.
		struct LinuxPart {
			std::string function;    // camera, microphone, speaker, display, keyboard, mouse, input, storage,
			                         // serial, can, network, bluetooth, hub, or unknown
			std::string port;        // USB, HDMI or CSI
			std::string address;     // Linux's name for the port: "1-2.1" is port 1 of the hub on port 2 of USB bus 1
			std::string model;       // for people to read; may be empty
			std::string id;          // USB vendor:product, or empty. Serial numbers are never read
			std::string device;      // the driver's device, for example "video0", "ttyUSB0" or "hw:1,0", or empty
			std::string size;        // of a display: "1920x1080", or empty
			bool is_default = false; // the ALSA default speaker or microphone; the first display

			bool operator==(const LinuxPart& o) const {
				return function == o.function && port == o.port && address == o.address && model == o.model && id == o.id &&
				       device == o.device && size == o.size && is_default == o.is_default;
			}
		};

		// Everything connected, by port: HDMI, CSI, then USB in address order, a hub before what is on it.
		// `root` is put before /sys and /proc.
		std::vector<LinuxPart> ScanLinuxPorts(const std::string& root = "");

		// A connector of the board (BB's config/ports.txt): `NAME TYPE STATUS ADDRESS...`, where STATUS is
		// internal, external or unused and a USB 3 connector has two addresses (USB 2 and USB 3).
		struct BoardPort {
			std::string name;
			std::string type;
			std::string status;
			std::vector<std::string> addresses;
		};
		// Lines starting with '#' and empty lines are skipped; a line with fewer than 4 words is an error.
		std::vector<BoardPort> ParseBoardPorts(const std::string& text, std::string* error = nullptr);
		// The board connector a part is on: the one with the longest address that is the part's address
		// or a hub above it ("1-3" for "1-3.2.1"). Null when none.
		const BoardPort* BoardPortOf(const LinuxPart& part, const std::vector<BoardPort>& board);

		// The spec 16 view of a part. Port type USB, HDMI or CSI. The identity is vendor:product for USB,
		// "hdmi:<monitor name or display>" and "csi:<sensor>" otherwise (spaces become '-'). The address is
		// the Linux address, followed by "/<function>" when the device has more than one function.
		std::vector<Port::PortInfo> ToPortInfo(const std::vector<LinuxPart>& parts);

		// An opened Linux port: it does not talk to the device, it tells a driver where it is.
		class LinuxPort : public Port::Port {
		public:
			LinuxPort(MRS::Port::PortAssignment a, LinuxPart part) : MRS::Port::Port(std::move(a)), part_(std::move(part)) {}
			const LinuxPart& Part() const { return part_; }

		private:
			LinuxPart part_;
		};

		// The scan as a port provider (spec 16 §4): a platform or joint that runs on Linux puts it in its
		// port manager. Open gives a LinuxPort for a part that is there at the time, else null. Drivers that
		// read and write the devices (cameras, sound) are separate and optional (BB plan T3).
		class LinuxPortProvider : public Port::IPortProvider {
		public:
			explicit LinuxPortProvider(std::string root = "") : root_(std::move(root)) {}
			std::vector<Port::PortInfo> Scan() override;
			std::unique_ptr<Port::Port> Open(const Port::PortAssignment& assignment) override;
			std::vector<Port::PortType> PortTypes() const override;
			// The parts of the last Scan (or Open).
			const std::vector<LinuxPart>& Parts() const { return parts_; }

		private:
			std::string root_;
			std::vector<LinuxPart> parts_;
		};
	}
}
