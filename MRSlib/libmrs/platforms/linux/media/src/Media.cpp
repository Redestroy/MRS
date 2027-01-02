// From the BB head node (github.com/Redestroy/BB, camera/PipelineCamera.cpp, audio/AlsaMicrophone.cpp,
// audio/Processors.cpp, MIT, same author), on MRS's V_IMG and V_AUD (spec 05 §6.1, §6.2).
#include "mrs/media/Media.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <stdexcept>

#include "mrs/BuildError.h"
#include "mrs/platform/LinuxScan.h"
#include "mrs/world/View.h"

namespace MRS {
	namespace Media {
		namespace {
			constexpr double kRetry = 2.0;                  // s until a device that failed is tried again
			constexpr std::size_t kMostBytes = 20'000'000;  // in one picture
			constexpr double kSilent = 3.0;                 // s without any sound that are a failure
			constexpr double kJump = 0.3;                   // s that the two clocks may be apart

			std::string Whole(double v) { return std::to_string(std::lround(v)); }

			// The node's Linux port's device, else the `device` parameter.
			std::string DeviceOf(const Device::DeviceNode& node, const std::string& fallback) {
				if (const auto* port = dynamic_cast<const Platform::LinuxPort*>(node.GetPort("port")))
					if (!port->Part().device.empty()) return port->Part().device;
				return node.GetParams().Text("device", fallback);
			}

			void DeclareLinuxPort(Device::DeviceNode& node, const std::function<void(std::string, Port::PortType, std::string)>& declare) {
				const std::string type = node.GetParams().Text("port");
				if (type.empty()) return;
				const auto t = Port::PortType::FromName(type);
				if (!t) throw BuildError("port " + type + " is not a port type");
				declare("port", *t, node.GetParams().Text("address", "any"));
			}
		}

		// ---- JPEG

		void JpegStream::Restart(std::size_t from) {
			data_.erase(0, data_.find("\xFF\xD8\xFF", from));
			at_ = 2;
			in_pixels_ = false;
		}

		std::optional<std::string> JpegStream::Next() {
			const auto byte = [this](std::size_t i) { return static_cast<unsigned char>(data_[i]); };
			if (at_ == 0 || data_.compare(0, 3, "\xFF\xD8\xFF") != 0) {
				// The last bytes may be the start of a mark.
				const std::string end = data_.substr(data_.size() - std::min<std::size_t>(data_.size(), 2));
				Restart(0);
				if (data_.empty()) {
					data_ = end;
					at_ = 0;
					return std::nullopt;
				}
			}
			// In BB the loop asked for 4 bytes before it looked for the next mark in the pixels, so the last
			// picture of a stream waited for the next one to arrive; here the mark is looked for first.
			for (;;) {
				if (in_pixels_) at_ = std::min(data_.find('\xFF', at_), data_.size());
				if (at_ + 2 > data_.size()) break;
				if (byte(at_) != 0xFF) {  // not a picture after all
					Restart(at_);
					return Next();
				}
				const unsigned char mark = byte(at_ + 1);
				if (mark == 0xD9) {
					std::string picture = data_.substr(0, at_ + 2);
					data_.erase(0, at_ + 2);
					at_ = 0;
					return picture;
				}
				if (mark == 0xFF) ++at_;                                          // filling
				else if (mark == 0 || (mark >= 0xD0 && mark <= 0xD7)) at_ += 2;   // still in the pixels
				else {
					if (at_ + 4 > data_.size()) break;
					at_ += 2 + (static_cast<std::size_t>(byte(at_ + 2)) << 8 | byte(at_ + 3));
					in_pixels_ = mark == 0xDA;
				}
			}
			if (data_.size() > kMostBytes) Restart(data_.size());
			return std::nullopt;
		}

		std::optional<std::pair<int, int>> JpegSize(const std::string& jpeg) {
			const auto byte = [&](std::size_t i) { return static_cast<unsigned char>(jpeg[i]); };
			if (jpeg.size() < 4 || byte(0) != 0xFF || byte(1) != 0xD8) return std::nullopt;
			std::size_t at = 2;
			while (at + 4 <= jpeg.size()) {
				if (byte(at) != 0xFF) return std::nullopt;
				const unsigned char mark = byte(at + 1);
				if (mark == 0xFF) {
					++at;
					continue;
				}
				const std::size_t length = static_cast<std::size_t>(byte(at + 2)) << 8 | byte(at + 3);
				// SOF0..SOF15, without DHT (C4), JPG (C8) and DAC (CC).
				if (mark >= 0xC0 && mark <= 0xCF && mark != 0xC4 && mark != 0xC8 && mark != 0xCC) {
					if (at + 9 > jpeg.size()) return std::nullopt;
					const int height = byte(at + 5) << 8 | byte(at + 6), width = byte(at + 7) << 8 | byte(at + 8);
					if (width <= 0 || height <= 0) return std::nullopt;
					return std::make_pair(width, height);
				}
				if (mark == 0xDA || length < 2) return std::nullopt;  // pixels before a frame header
				at += 2 + length;
			}
			return std::nullopt;
		}

		// ---- Cameras

		void PipelineCamera::OnConfigure() {
			Declare(Device::Capability::ViewOf("V_IMG"));
			DeclareLinuxPort(*this, [this](std::string n, Port::PortType t, std::string a) { DeclarePort(std::move(n), t, std::move(a), false); });
			if (GetParams().Bool("open", false)) open_ = true;
		}

		void PipelineCamera::Close() {
			open_ = false;
			program_.reset();
		}

		void PipelineCamera::Sample(double t, std::vector<Environment::View>& out) {
			ReapProcesses();
			if (!open_) return;
			if (!program_) {
				if (t < retry_) return;
				retry_ = t + kRetry;
				seen_ = t;
				first_.reset();
				stream_ = {};
				try {
					program_ = std::make_unique<ProcessStream>(Command());
				} catch (const std::exception& e) {
					problem_ = e.what();
				}
				return;
			}
			std::string data;
			const bool runs = program_->Read(data);
			stream_.Add(data);
			// When the loop was late, only the newest picture counts.
			std::optional<std::string> newest;
			while (auto next = stream_.Next()) newest = std::move(next);
			if (newest) {
				seen_ = t;
				if (!first_) first_ = t;
				if (t - *first_ >= settle_) {
					problem_.clear();
					if (const auto size = JpegSize(*newest)) {  // a damaged one is left out; the next will do
						out.push_back(Environment::ImageView(t, size->first, size->second, Environment::kFormatJpeg, std::move(*newest)));
						out.back().source = Name();  // MediaStore::Latest looks pictures up by camera
					}
				}
			}
			if (!runs || t - seen_ > Patience()) {
				problem_ = runs ? "it gives no pictures" : Explain(program_->Errors());
				program_.reset();
				retry_ = t + kRetry;
			}
		}

		std::string PipelineCamera::Explain(const std::string& errors) const {
			const std::string first = errors.substr(0, errors.find('\n'));
			return first.empty() ? Command().front() + " ended" : first;
		}

		void GstWebcam::OnConfigure() { PipelineCamera::OnConfigure(); }

		std::vector<std::string> GstWebcam::Command() const {
			const auto& p = GetParams();
			const double rate = p.Num("rate", 5.0);
			// Most cameras make 30 pictures a second whatever is asked, so the rest is dropped here.
			return {"env", "LC_ALL=C", "gst-launch-1.0", "-q", "v4l2src", "device=/dev/" + DeviceOf(*this, "video0"), "!",
			        "image/jpeg,width=" + Whole(p.Num("width", 640)) + ",height=" + Whole(p.Num("height", 480)), "!", "videorate",
			        "drop-only=true", "!", "image/jpeg,framerate=" + Whole(rate * 10) + "/10", "!", "fdsink"};
		}

		std::string GstWebcam::Explain(const std::string& errors) const {
			if (errors.find("not-negotiated") != std::string::npos)
				return "it has no JPEG pictures of " + Whole(GetParams().Num("width", 640)) + "x" + Whole(GetParams().Num("height", 480));
			// "ERROR: from element /GstPipeline:pipeline0/GstV4l2Src:v4l2src0: Cannot identify device '/dev/video9'."
			const std::string start = "ERROR: from element ";
			std::size_t at = errors.find(start);
			if (at != std::string::npos) at = errors.find(": ", at + start.size());
			if (at == std::string::npos) return PipelineCamera::Explain(errors);
			return errors.substr(at + 2, errors.find('\n', at) - at - 2);
		}

		// ---- Microphones

		void PipelineMicrophone::OnConfigure() {
			Declare(Device::Capability::ViewOf("V_AUD"));
			DeclareLinuxPort(*this, [this](std::string n, Port::PortType t, std::string a) { DeclarePort(std::move(n), t, std::move(a), false); });
			rate_ = static_cast<int>(GetParams().Int("rate", 16000));
			if (rate_ < 1000 || rate_ > 192000) throw BuildError("rate " + std::to_string(rate_) + " is not 1000..192000");
			if (GetParams().Bool("open", false)) open_ = true;
		}

		void PipelineMicrophone::Close() {
			open_ = false;
			recorder_.reset();
		}

		void PipelineMicrophone::Sample(double t, std::vector<Environment::View>& out) {
			ReapProcesses();
			if (!open_) return;
			if (!recorder_) {
				if (t < retry_) return;
				retry_ = t + kRetry;
				heard_ = t;
				next_.reset();
				rest_.clear();
				try {
					recorder_ = std::make_unique<ProcessStream>(Command());
				} catch (const std::exception& e) {
					problem_ = e.what();
				}
				return;
			}
			std::string data = std::move(rest_);
			rest_.clear();
			const bool runs = recorder_->Read(data);
			std::vector<std::int16_t> samples(data.size() / 2);
			for (std::size_t i = 0; i < samples.size(); ++i)  // little endian, whatever this machine is
				samples[i] = static_cast<std::int16_t>(static_cast<std::uint16_t>(static_cast<unsigned char>(data[2 * i])) |
				                                       static_cast<std::uint16_t>(static_cast<unsigned char>(data[2 * i + 1])) << 8);
			rest_ = data.substr(samples.size() * 2);
			if (!samples.empty()) {
				problem_.clear();
				heard_ = t;
				// The samples count the time, because they come in uneven portions; the clocks drift apart slowly.
				const double seconds = static_cast<double>(samples.size()) / rate_, start = t - seconds;
				const double stamp = next_ && std::abs(*next_ - start) < kJump ? *next_ + 0.01 * (start - *next_) : start;
				next_ = stamp + seconds;
				out.push_back(Environment::SoundView(stamp, rate_, 1, samples));
				out.back().source = Name();
			}
			if (!runs || t - heard_ > kSilent) {
				problem_ = recorder_->Error();
				if (problem_.empty()) problem_ = "it gives no sound";
				recorder_.reset();
				retry_ = t + kRetry;
			}
		}

		void ArecordMicrophone::OnConfigure() { PipelineMicrophone::OnConfigure(); }

		std::vector<std::string> ArecordMicrophone::Command() const {
			// `plug` converts, for a microphone that has only other rates or two channels.
			return {"env", "LC_ALL=C", "arecord", "-q", "-D", "plug" + DeviceOf(*this, "hw:0,0"), "-t", "raw", "-f", "S16_LE",
			        "-c", "1", "-r", std::to_string(rate_), "--buffer-time=500000", "--period-time=50000"};
		}

		// ---- Stores

		void MediaStore::Process(const Environment::View& v, Environment::Worldview&, double t) {
			views_.push_back(v);
			while (!views_.empty() && views_.front().stamp < t - seconds_) views_.pop_front();
		}

		const Environment::View* MediaStore::Latest(const std::string& source) const {
			for (auto it = views_.rbegin(); it != views_.rend(); ++it)
				if (source.empty() || it->source == source) return &*it;
			return nullptr;
		}

		// ---- Speech

		namespace {
			constexpr double kFrame = 0.02;           // s
			constexpr int kStartFrames = 4;           // a click or a knock is shorter
			constexpr std::size_t kRoomFrames = 250;  // 5 s: long enough to hold a pause between words
			constexpr std::size_t kFirstFrames = 50;  // before that, the room is taken to be quiet
			constexpr double kQuietRoom = -60.0;      // dB
			constexpr double kLoudestRoom = -30.0;    // dB; above it, speech could not be told apart
			constexpr double kFresh = 1.0;            // s

			double Level(const std::int16_t* samples, std::size_t count) {
				double sum = 0;
				for (std::size_t i = 0; i < count; ++i) sum += static_cast<double>(samples[i]) * samples[i];
				return std::max(-90.0, 10 * std::log10(sum / static_cast<double>(count) / (32768.0 * 32768.0) + 1e-12));
			}
		}

		void SpeechProcessor::Process(const Environment::View& v, Environment::Worldview& w, double) {
			if (v.values.size() < 3 || v.values[1] != 1.0) return;  // one channel only
			std::vector<std::int16_t> samples = SoundSamples(v);
			const int rate = static_cast<int>(v.values[0]);
			if (samples.empty() || rate <= 0) return;
			double start = v.stamp;
			if (heard_until_ < 0) {
				w.SetMaxAge("audio.level", kFresh);
				w.SetMaxAge("audio.speech", kFresh + settings_.silence);
			}
			const double rest_end = rest_start_ + static_cast<double>(rest_.size()) / std::max(1, rest_rate_);
			if (!rest_.empty() && rest_rate_ == rate && std::abs(start - rest_end) < kFrame) {
				rest_.insert(rest_.end(), samples.begin(), samples.end());
				samples = std::move(rest_);
				start = rest_start_;
			}
			const auto size = std::max<std::size_t>(1, static_cast<std::size_t>(rate * kFrame));
			double loudest = -90.0;
			std::size_t at = 0;
			for (; at + size <= samples.size(); at += size) {
				const double level = Level(&samples[at], size), from = start + static_cast<double>(at) / rate;
				loudest = std::max(loudest, level);
				Frame(level, from, from + kFrame, w);
			}
			heard_until_ = start + static_cast<double>(samples.size()) / rate;
			if (at > 0) {
				w.SetScalar("audio.level", loudest, heard_until_, Name());
				w.SetBool("audio.speech", speech_, heard_until_, Name());
			}
			rest_.assign(samples.begin() + static_cast<std::ptrdiff_t>(at), samples.end());
			rest_rate_ = rate;
			rest_start_ = start + static_cast<double>(at) / rate;
		}

		void SpeechProcessor::Frame(double level, double start, double end, Environment::Worldview& w) {
			// The room is what the quietest tenth of the last seconds was like. Speech has pauses, a fan has none.
			double room = kQuietRoom;
			if (levels_.size() >= kFirstFrames) {
				std::vector<double> sorted(levels_.begin(), levels_.end());
				const auto tenth = sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 10);
				std::nth_element(sorted.begin(), tenth, sorted.end());
				room = std::min(*tenth, kLoudestRoom);
			}
			levels_.push_back(level);
			if (levels_.size() > kRoomFrames) levels_.pop_front();

			const double needed = std::max(room + settings_.above, settings_.quietest);
			if (level >= needed) {
				if (loud_++ == 0 && !speech_) loud_since_ = start;
			} else {
				loud_ = 0;
			}
			if (!speech_ && loud_ >= kStartFrames) {
				speech_ = true;
				w.SetScalar("audio.speech_start", loud_since_, end, Name());
			}
			if (!speech_) return;
			if (level >= needed - 3) loud_until_ = end;  // words fade out
			else if (end - loud_until_ >= settings_.silence) EndSpeech(w, end);
		}

		void SpeechProcessor::EndSpeech(Environment::Worldview& w, double t) {
			speech_ = false;
			loud_ = 0;
			w.SetScalar("audio.speech_end", loud_until_, t, Name());
		}

		// Without sound no view comes. Nobody speaks then, which is not the same as not knowing.
		void SpeechProcessor::Tick(Environment::Worldview& w, double t) {
			if (t - heard_until_ < settings_.silence) return;
			if (speech_) EndSpeech(w, t);
			w.SetBool("audio.speech", false, t, Name());
		}

		void RegisterMediaDevices(Device::DeviceRegistry& registry) {
			registry.Register<GstWebcam>("camera.gst");
			registry.Register<ArecordMicrophone>("microphone.arecord");
		}

		void RegisterMediaProcessors(Environment::ProcessorRegistry& registry) {
			registry.Add([] { return std::make_unique<SpeechProcessor>(); });
		}
	}
}
