#pragma once
// A program whose output is data, such as pictures or sound (BB plan T3; from the BB head node,
// agent/src/Process.cpp, MIT). Linux only. Running the device through a separate program means a
// camera or microphone that hangs cannot stop the robot's loop.
#include <string>
#include <sys/types.h>
#include <vector>

namespace MRS {
	namespace Media {
		// Runs `args` (the program, then its arguments; no shell) for as long as this lives. Its error
		// output is kept apart. The program leads its own process group and ends with this process; the
		// end of this object stops it and its children: SIGTERM, then SIGKILL two seconds later (see
		// ReapProcesses). Throws std::runtime_error when the program cannot be started.
		class ProcessStream {
		public:
			explicit ProcessStream(const std::vector<std::string>& args);
			~ProcessStream();
			ProcessStream(const ProcessStream&) = delete;
			ProcessStream& operator=(const ProcessStream&) = delete;

			// Adds what has come since the last call, without blocking. False when the program has ended.
			bool Read(std::string& data);
			// The end of what it wrote to its error output, and the last line of that.
			std::string Errors() const;
			std::string Error() const;

		private:
			pid_t pid_ = 0;
			int output_ = -1, errors_ = -1;
		};

		// Follows up on stopped programs (SIGKILL after 2 s, then wait); with `wait`, until all are gone.
		// Call it now and then, e.g. once a tick; the media sensors call it in Sample.
		void ReapProcesses(bool wait = false);
	}
}
