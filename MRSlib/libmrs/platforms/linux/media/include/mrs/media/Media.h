#pragma once
// Optional media drivers (BB plan T3, spec 16 §4.8): cameras and microphones behind separate programs
// (gst-launch-1.0, arecord), and processors for their V_IMG and V_AUD views. From the BB head node
// (github.com/Redestroy/BB, camera/ and audio/, MIT). Linux only, off by default (MRS_BUILD_MEDIA). Nothing
// is linked: the programs are found at run time, so a robot without them builds and runs, and the sensor
// says why it has no views (Sensor::Problem).
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mrs/device/DeviceNode.h"
#include "mrs/device/DeviceRegistry.h"
#include "mrs/media/ProcessStream.h"
#include "mrs/world/Processor.h"
#include "mrs/world/ProcessorRegistry.h"

namespace MRS {
	namespace Media {
		// ---- Pictures

		// Finds the JPEG pictures in a stream of them, one behind the other.
		class JpegStream {
		public:
			void Add(const std::string& data) { data_ += data; }
			// The next complete picture; what is not part of one is left out.
			std::optional<std::string> Next();

		private:
			void Restart(std::size_t from);
			std::string data_;
			std::size_t at_ = 0;
			bool in_pixels_ = false;
		};
		// Width and height from a JPEG's frame header, without decoding it.
		std::optional<std::pair<int, int>> JpegSize(const std::string& jpeg);

		// A camera whose JPEG pictures come from a program's output. Emits V_IMG (format jpeg). Closed
		// until Open(): a camera takes memory, processor time and bandwidth. Starts the program again
		// 2 s after it fails; the first 2 s of pictures are dropped while the camera settles.
		class PipelineCamera : public Device::Sensor {
		public:
			void Open() { open_ = true; }
			void Close();
			bool IsOpen() const { return open_; }
			std::string Problem() const override { return problem_; }
			std::string Unused() const override { return open_ ? "" : "not used"; }
			void Sample(double t, std::vector<Environment::View>& out) override;

		protected:
			void OnConfigure() override;
			// The program and its arguments, which write JPEG pictures to standard output.
			virtual std::vector<std::string> Command() const = 0;
			// Why it ended, from its error output.
			virtual std::string Explain(const std::string& errors) const;
			// Seconds without a picture that are a failure.
			virtual double Patience() const { return 8.0; }
			double settle_ = 2.0;

		private:
			bool open_ = false;
			std::unique_ptr<ProcessStream> program_;
			JpegStream stream_;
			std::string problem_;
			double retry_ = 0.0, seen_ = 0.0;
			std::optional<double> first_;
		};

		// "camera.gst": a V4L2 webcam that makes JPEG (MJPG) pictures itself, through gst-launch-1.0.
		// Parameters: width, height (640×480), rate (pictures a second, 5), open (true: open at once),
		// device ("video0"; taken from the Linux port when the node has one, spec 16 §4.7), and
		// port/address for a port requirement "port" (e.g. port USB, address 1-3.2/camera).
		class GstWebcam : public PipelineCamera {
		protected:
			void OnConfigure() override;
			std::vector<std::string> Command() const override;
			std::string Explain(const std::string& errors) const override;
		};

		// ---- Sound

		// A microphone whose sound (16-bit little-endian PCM, one channel) comes from a program's output.
		// Emits V_AUD. The samples count the time, since they come in uneven portions. Closed until
		// Open(); retries 2 s after a failure; 3 s without any sound is a failure.
		class PipelineMicrophone : public Device::Sensor {
		public:
			void Open() { open_ = true; }
			void Close();
			bool IsOpen() const { return open_; }
			std::string Problem() const override { return problem_; }
			std::string Unused() const override { return open_ ? "" : "not used"; }
			void Sample(double t, std::vector<Environment::View>& out) override;
			int Rate() const { return rate_; }

		protected:
			void OnConfigure() override;
			virtual std::vector<std::string> Command() const = 0;
			int rate_ = 16000;

		private:
			bool open_ = false;
			std::unique_ptr<ProcessStream> recorder_;
			std::string problem_, rest_;
			double retry_ = 0.0, heard_ = 0.0;
			std::optional<double> next_;
		};

		// "microphone.arecord": an ALSA microphone through arecord. Parameters: rate (16000), open,
		// device ("hw:1,0"; taken from the Linux port when the node has one), port/address as above.
		class ArecordMicrophone : public PipelineMicrophone {
		protected:
			void OnConfigure() override;
			std::vector<std::string> Command() const override;
		};

		// ---- Processors

		// Keeps the last `seconds` of views of one code (V_IMG or V_AUD) with their payloads, for
		// whoever asks later: world fields hold single values, so frames and sound are kept beside them.
		// The payloads are shared, not copied (spec 05 §6.1).
		class MediaStore : public Environment::IViewProcessor {
		public:
			MediaStore(std::string code, double seconds) : code_(std::move(code)), seconds_(seconds) {}
			std::string Name() const override { return code_ == "V_AUD" ? "SoundStore" : "PictureStore"; }
			std::vector<std::string> Subscriptions() const override { return {code_}; }
			void Process(const Environment::View& v, Environment::Worldview&, double t) override;
			const std::deque<Environment::View>& Views() const { return views_; }
			// The newest view of a source (the sensor's node name), or null.
			const Environment::View* Latest(const std::string& source = {}) const;

		private:
			std::string code_;
			double seconds_;
			std::deque<Environment::View> views_;
		};

		struct SpeechSettings {
			double above = 12.0;     // dB louder than the room
			double quietest = -50.0; // dB; anything below is never speech
			double silence = 0.8;    // s without speech that end it
		};
		// Tells speech from the noise of the room by its loudness (0 dB is the loudest there can be):
		//   audio.level         dB, of the loudest 20 ms in the last view
		//   audio.speech        whether someone speaks; false when there is no sound at all
		//   audio.speech_start  when that began, s
		//   audio.speech_end    when the last one ended, s
		class SpeechProcessor : public Environment::IViewProcessor {
		public:
			explicit SpeechProcessor(SpeechSettings settings = {}) : settings_(settings) {}
			std::string Name() const override { return "Speech"; }
			std::vector<std::string> Subscriptions() const override { return {"V_AUD"}; }
			std::vector<std::string> Provides() const override {
				return {"audio.level", "audio.speech", "audio.speech_start", "audio.speech_end"};
			}
			void Process(const Environment::View& v, Environment::Worldview& w, double t) override;
			void Tick(Environment::Worldview& w, double t) override;

		private:
			void Frame(double level, double start, double end, Environment::Worldview& w);
			void EndSpeech(Environment::Worldview& w, double t);
			SpeechSettings settings_;
			std::vector<std::int16_t> rest_;
			int rest_rate_ = 0;
			double rest_start_ = 0.0;
			double heard_until_ = -1e9;
			std::deque<double> levels_;
			int loud_ = 0;
			double loud_since_ = 0.0, loud_until_ = 0.0;
			bool speech_ = false;
		};

		// camera.gst and microphone.arecord.
		void RegisterMediaDevices(Device::DeviceRegistry& registry);
		// SpeechProcessor, for a robot that gives V_AUD.
		void RegisterMediaProcessors(Environment::ProcessorRegistry& registry);
	}
}
