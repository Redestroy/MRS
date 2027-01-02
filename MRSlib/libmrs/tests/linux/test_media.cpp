// The optional media drivers (spec 16 §4.8, BB plan T3): JPEG streams, a camera and a microphone behind a
// program (here cat and head instead of gst-launch-1.0 and arecord), and the speech processor.
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <thread>

#include "doctest.h"

#include "mrs/media/Media.h"
#include "mrs/world/View.h"
#include "mrs/world/Worldview.h"

using namespace MRS;

namespace {
	// A tiny JPEG: SOI, a frame header of w×h, a scan with a few bytes (one stuffed FF 00), EOI.
	std::string Jpeg(int w, int h) {
		std::string j = "\xFF\xD8";
		j += std::string("\xFF\xE0\x00\x04\x00\x00", 6);                          // APP0 with two bytes
		j += std::string("\xFF\xC0\x00\x0B\x08", 5);                              // SOF0, length 11, 8 bits
		j += static_cast<char>(h >> 8), j += static_cast<char>(h & 0xFF);
		j += static_cast<char>(w >> 8), j += static_cast<char>(w & 0xFF);
		j += std::string("\x01\x01\x11\x00", 4);
		j += std::string("\xFF\xDA\x00\x02", 4);                                  // SOS
		j += std::string("\x12\x34\xFF\x00\x56", 5);
		j += "\xFF\xD9";
		return j;
	}

	struct TempFile {
		std::filesystem::path path;
		explicit TempFile(const std::string& data) {
			std::random_device rd;
			path = std::filesystem::temp_directory_path() / ("mrs-media-" + std::to_string(rd()));
			std::ofstream(path, std::ios::binary) << data;
		}
		~TempFile() {
			std::error_code e;
			std::filesystem::remove(path, e);
		}
	};

	class FileCamera : public Media::PipelineCamera {
	public:
		std::string file;
		FileCamera() { settle_ = 0.0; }

	protected:
		std::vector<std::string> Command() const override { return {"cat", file}; }
	};

	class ZeroMicrophone : public Media::PipelineMicrophone {
	protected:
		std::vector<std::string> Command() const override { return {"head", "-c", "3200", "/dev/zero"}; }  // 0.1 s at 16 kHz
	};

	template <class Node>
	std::vector<Environment::View> Run(Node& node, double seconds) {
		std::vector<Environment::View> out;
		const auto start = std::chrono::steady_clock::now();
		for (double t = 0.0; t < seconds;) {
			node.Sample(t, out);
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
			t = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
		}
		return out;
	}
}

TEST_CASE("JPEG pictures are found in a stream, with their size") {
	const std::string a = Jpeg(640, 480), b = Jpeg(320, 240);
	CHECK(Media::JpegSize(a) == std::make_pair(640, 480));
	CHECK_FALSE(Media::JpegSize("not a picture"));

	Media::JpegStream s;
	s.Add("junk" + a.substr(0, 7));
	CHECK_FALSE(s.Next());
	s.Add(a.substr(7) + b);
	CHECK(s.Next() == a);
	CHECK(s.Next() == b);
	CHECK_FALSE(s.Next());
}

TEST_CASE("a camera behind a program gives V_IMG views, and says why it stops") {
	TempFile pictures(Jpeg(64, 48) + Jpeg(64, 48));
	Device::Params params;
	FileCamera cam;
	cam.Configure("cam", "camera.file", params);
	cam.file = pictures.path.string();
	CHECK(cam.Unused() == "not used");
	CHECK(Run(cam, 0.2).empty());  // closed
	cam.Open();
	const auto views = Run(cam, 0.5);
	REQUIRE(views.size() == 1);  // only the newest of the two counts
	CHECK(views[0].code == "V_IMG");
	CHECK(views[0].values == std::vector<double>{64, 48});
	CHECK(views[0].text == Environment::kFormatJpeg);
	REQUIRE(views[0].payload);
	CHECK(*views[0].payload == Jpeg(64, 48));
	CHECK(views[0].source == "cam");  // the camera's node name
	// The store finds the driver's picture by camera name.
	Media::MediaStore store("V_IMG", 10.0);
	Environment::Worldview w;
	store.Process(views[0], w, views[0].stamp);
	REQUIRE(store.Latest("cam"));
	CHECK(store.Latest("cam")->payload == views[0].payload);
	CHECK_FALSE(store.Latest("other"));
	CHECK(cam.Problem() == "cat ended");  // cat ends after the file

	FileCamera broken;
	broken.Configure("broken", "camera.file", params);
	broken.file = "/nonexistent/pictures";
	broken.Open();
	CHECK(Run(broken, 0.3).empty());
	CHECK(broken.Problem().find("nonexistent") != std::string::npos);
	Media::ReapProcesses(true);
}

TEST_CASE("a microphone behind a program gives V_AUD views that count the time") {
	Device::Params params;
	params.Add("rate", Device::NumValue(16000));
	ZeroMicrophone mic;
	mic.Configure("mic", "microphone.zero", params);
	mic.Open();
	const auto views = Run(mic, 0.5);
	REQUIRE_FALSE(views.empty());
	std::size_t samples = 0;
	for (const auto& v : views) {
		CHECK(v.code == "V_AUD");
		CHECK(v.values[0] == 16000);
		CHECK(v.values[1] == 1);
		CHECK(v.source == "mic");
		samples += Environment::SoundSamples(v).size();
	}
	CHECK(samples == 1600);
	Media::ReapProcesses(true);
}

TEST_CASE("the speech processor tells speech from a quiet room") {
	Media::SpeechProcessor speech;
	Environment::Worldview w;
	auto sound = [](double amplitude, double seconds) {
		std::vector<std::int16_t> s(static_cast<std::size_t>(16000 * seconds));
		for (std::size_t i = 0; i < s.size(); ++i)
			s[i] = static_cast<std::int16_t>(amplitude * 32767 * std::sin(2 * 3.14159265 * 300 * static_cast<double>(i) / 16000));
		return s;
	};
	double t = 0.0;
	auto feed = [&](double amplitude, double seconds) {
		for (double end = t + seconds; t < end - 1e-9; t += 0.1) {
			speech.Process(Environment::SoundView(t, 16000, 1, sound(amplitude, 0.1)), w, t + 0.1);
			speech.Tick(w, t + 0.1);
		}
	};
	feed(0.001, 2.0);  // a quiet room
	CHECK(w.Bool("audio.speech", t) == false);
	CHECK(*w.Scalar("audio.level", t) < -50.0);
	feed(0.3, 1.0);  // someone speaks
	CHECK(w.Bool("audio.speech", t) == true);
	REQUIRE(w.Scalar("audio.speech_start", t));
	CHECK(*w.Scalar("audio.speech_start", t) == doctest::Approx(2.0).epsilon(0.02));
	feed(0.001, 1.5);  // and stops
	CHECK(w.Bool("audio.speech", t) == false);
	CHECK(w.Scalar("audio.speech_end", t));
}

TEST_CASE("the media store keeps the last seconds of views, payloads shared") {
	Media::MediaStore store("V_IMG", 2.0);
	Environment::Worldview w;
	for (int i = 0; i < 5; ++i) {
		auto v = Environment::ImageView(i, 64, 48, Environment::kFormatJpeg, Jpeg(64, 48));
		v.source = i % 2 ? "cam2" : "cam1";
		store.Process(v, w, i);
	}
	CHECK(store.Views().size() == 3);  // stamps 2, 3, 4
	REQUIRE(store.Latest("cam2"));
	CHECK(store.Latest("cam2")->stamp == 3);
	CHECK(store.Latest()->stamp == 4);
}
