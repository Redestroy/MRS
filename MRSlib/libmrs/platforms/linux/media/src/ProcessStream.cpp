// From the BB head node (github.com/Redestroy/BB, software/agent/src/Process.cpp, MIT, same author): the
// streaming half, without BB's jobs.
#include "mrs/media/ProcessStream.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

namespace MRS {
	namespace Media {
		namespace {
		using Clock = std::chrono::steady_clock;

		struct Stopped {
			pid_t pid;
			Clock::time_point kill_at;
			bool killed = false;
		};
		std::vector<Stopped> &StoppedList() {
			static std::vector<Stopped> list;
			return list;
		}

		// Each program leads its own process group, so its children stop with it.
		void Stop(pid_t pid) {
			kill(-pid, SIGTERM);
			StoppedList().push_back({pid, Clock::now() + std::chrono::seconds(2)});
		}

		struct Launched {
			pid_t pid;
			int output; // its output, and also its errors when no file for those is given; does not block
		};

		Launched Launch(const std::vector<std::string> &args, int errors) {
			if (args.empty() || args[0].empty())
				throw std::runtime_error("no program given");
			std::vector<char *> argv;
			for (const std::string &arg : args)
				argv.push_back(const_cast<char *>(arg.c_str()));
			argv.push_back(nullptr);

			int output[2], failure[2]; // `failure` closes on exec, or carries errno when the start fails
			if (pipe2(output, O_CLOEXEC) != 0)
				throw std::runtime_error(std::string("cannot make a pipe: ") + std::strerror(errno));
			if (pipe2(failure, O_CLOEXEC) != 0) {
				const int error = errno;
				close(output[0]), close(output[1]);
				throw std::runtime_error(std::string("cannot make a pipe: ") + std::strerror(error));
			}
			const pid_t agent = getpid();
			const pid_t pid = fork();
			if (pid == 0) {
				// Only async-signal-safe calls from here.
				setpgid(0, 0);
				prctl(PR_SET_PDEATHSIG, SIGTERM); // end with the agent, even if it crashes
				if (getppid() != agent)
					_exit(127);
				for (const int s : {SIGPIPE, SIGINT, SIGTERM, SIGHUP})
					signal(s, SIG_DFL);
				sigset_t none;
				sigemptyset(&none);
				sigprocmask(SIG_SETMASK, &none, nullptr);
				const int input = open("/dev/null", O_RDONLY);
				if (input >= 0 && dup2(input, 0) == 0 && dup2(output[1], 1) == 1 &&
				    dup2(errors >= 0 ? errors : output[1], 2) == 2)
					execvp(argv[0], argv.data());
				const int error = errno;
				[[maybe_unused]] const ssize_t n = write(failure[1], &error, sizeof error);
				_exit(127);
			}
			const int fork_error = errno;
			close(output[1]), close(failure[1]);
			int error = 0;
			if (pid < 0) {
				error = fork_error;
			} else {
				setpgid(pid, pid); // also here, so that the group exists before a cancel
				ssize_t n;
				while ((n = read(failure[0], &error, sizeof error)) < 0 && errno == EINTR) {
				}
				if (n != static_cast<ssize_t>(sizeof error))
					error = 0;
				if (error)
					waitpid(pid, nullptr, 0);
			}
			close(failure[0]);
			if (error) {
				close(output[0]);
				throw std::runtime_error("cannot start " + args[0] + ": " + std::strerror(error));
			}
			fcntl(output[0], F_SETFL, O_NONBLOCK);
			return {pid, output[0]};
		}

		} // namespace

	ProcessStream::ProcessStream(const std::vector<std::string> &args) {
		errors_ = memfd_create("mrs-errors", MFD_CLOEXEC);
		try {
			const Launched program = Launch(args, errors_);
			pid_ = program.pid;
			output_ = program.output;
		} catch (...) {
			if (errors_ >= 0)
				close(errors_);
			throw;
		}
	}

	ProcessStream::~ProcessStream() {
		if (pid_ > 0)
			Stop(pid_);
		if (output_ >= 0)
			close(output_);
		if (errors_ >= 0)
			close(errors_);
	}

	bool ProcessStream::Read(std::string &data) {
		if (pid_ <= 0)
			return false;
		int status = 0;
		// Asked before reading, so that everything the program wrote before it ended is read.
		const bool ended = waitpid(pid_, &status, WNOHANG) != 0;
		char part[16384];
		// Not without end, if the program writes faster than this reads.
		for (int reads = 0; reads < 64; ++reads) {
			const ssize_t n = read(output_, part, sizeof part);
			if (n < 0 && errno == EINTR)
				continue;
			if (n <= 0)
				break;
			data.append(part, static_cast<std::size_t>(n));
		}
		if (ended)
			pid_ = 0;
		return !ended;
	}

	std::string ProcessStream::Errors() const {
		char text[4096];
		const off_t size = lseek(errors_, 0, SEEK_END), at = std::max<off_t>(0, size - static_cast<off_t>(sizeof text));
		const ssize_t n = size > 0 ? pread(errors_, text, sizeof text, at) : 0;
		std::string end(text, n > 0 ? static_cast<std::size_t>(n) : 0);
		end.erase(end.find_last_not_of("\r\n") + 1);
		return end;
	}

	std::string ProcessStream::Error() const {
		const std::string end = Errors();
		return end.substr(end.rfind('\n') + 1);
	}

	void ReapProcesses(bool wait) {
		auto &list = StoppedList();
		do {
			for (auto it = list.begin(); it != list.end();) {
				if (!it->killed && Clock::now() >= it->kill_at) {
					kill(-it->pid, SIGKILL);
					it->killed = true;
				}
				if (waitpid(it->pid, nullptr, WNOHANG) != 0)
					it = list.erase(it);
				else
					++it;
			}
			if (wait && !list.empty())
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
		} while (wait && !list.empty());
	}
} // namespace Media
} // namespace MRS
