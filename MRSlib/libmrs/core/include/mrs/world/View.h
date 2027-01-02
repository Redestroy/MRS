#pragma once
// A view: one piece of raw information from a sensor, or a decoded peer message (spec 05 §6).
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mrs/protocol/Record.h"

namespace MRS {
	namespace Environment {
		struct View {
			std::string code;            // "V_GEO"
			double stamp = 0.0;          // mission time of the information
			std::vector<double> values;  // the numeric slots after the stamp, in slot order (V_PEER: robot first)
			std::string text;            // V_DET class, V_PEER task id, V_FLD path, V_LMK type
			std::string source;          // not in the record: "peer:rN" for a view a peer shared (spec 15 §2.4);
			                             // a media sensor's node name for V_IMG and V_AUD (spec 16 §4.8);
			                             // otherwise usually empty
			std::string label = {};      // V_LMK: the totem id, "_" when the sensor cannot tell (spec 19 §6.1);
			                             // V_IMG, V_AUD: where the content is kept, empty when only in memory
			// The content of a large view (V_IMG frame, V_AUD samples), shared rather than copied: every
			// processor that gets the view sees the same bytes. Not in the record (spec 05 §6.1).
			std::shared_ptr<const std::string> payload = {};
		};

		// V_IMG: values {width, height}, text the format, label the reference, payload the frame (spec 05 §6.1).
		inline constexpr const char* kFormatJpeg = "jpeg";    // a JPEG file
		inline constexpr const char* kFormatGray8 = "gray8";  // width × height bytes, row by row
		inline constexpr const char* kFormatRgb8 = "rgb8";    // width × height × 3 bytes, row by row
		View ImageView(double stamp, int width, int height, std::string format, std::string bytes, std::string ref = {});

		// V_AUD: values {rate, channels, samples per channel}, label the reference, payload the samples as
		// 16-bit signed integers, little endian, channels interleaved (spec 05 §6.2).
		View SoundView(double stamp, int rate, int channels, const std::vector<std::int16_t>& samples, std::string ref = {});
		// The samples of a V_AUD view; empty for any other view or a payload of the wrong size.
		std::vector<std::int16_t> SoundSamples(const View& view);

		// What the parts of a view of one code mean: the names of View::values in order, and what
		// View::text and View::label hold (empty: nothing). The table of spec 05 §6, as data.
		struct ViewInfo {
			const char* code;
			std::vector<std::string> values;
			std::string text;
			std::string label;
		};
		// Every view code of version 0.1, in the order of spec 05 §6.
		const std::vector<ViewInfo>& ViewTable();
		// Null for a code that is not in the table.
		const ViewInfo* FindView(const std::string& code);

		// The V record of a view, and back (spec 05 §6). FromRecord returns nullopt for a record that is not a view.
		Protocol::Record ToRecord(const View& view);
		std::optional<View> ViewFromRecord(const Protocol::Record& rec);
	}
}
