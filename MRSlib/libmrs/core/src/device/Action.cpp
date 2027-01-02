#include "mrs/device/Action.h"

#include "mrs/protocol/Parser.h"

#include <cmath>
#include <cstring>
#include <deque>
#include <functional>
#include <mutex>
#include <unordered_map>
#include <limits>

namespace MRS {
	namespace Device {
		namespace {
			std::uint32_t FloatBits(float f) {
				std::uint32_t u;
				std::memcpy(&u, &f, sizeof u);
				return u;
			}
			float BitsFloat(std::uint32_t u) {
				float f;
				std::memcpy(&f, &u, sizeof f);
				return f;
			}
			std::uint64_t DoubleBits(double d) {
				std::uint64_t u;
				std::memcpy(&u, &d, sizeof u);
				return u;
			}
			double BitsDouble(std::uint64_t u) {
				double d;
				std::memcpy(&d, &u, sizeof d);
				return d;
			}
			std::uint64_t Join(std::uint32_t high, std::uint32_t low) {
				return (static_cast<std::uint64_t>(high) << 32) | low;
			}
			std::uint32_t High(std::uint64_t arg) { return static_cast<std::uint32_t>(arg >> 32); }
			std::uint32_t Low(std::uint64_t arg) { return static_cast<std::uint32_t>(arg & 0xFFFFFFFFu); }

			// Rounds to nearest binary32; a finite value that overflows is an error.
			std::optional<float> ToFloat(double v) {
				if (!std::isfinite(v)) return std::nullopt;
				float f = static_cast<float>(v);
				if (!std::isfinite(f)) return std::nullopt;
				return f;
			}
		}

		const std::vector<ActionInfo>& ActionRegistry() {
			static const std::vector<ActionInfo> registry = {
				{"A_N", "NULL", ArgLayout::NONE},
				{"A_W", "WAIT", ArgLayout::F64},
				{"A_I", "IMPOSSIBLE", ArgLayout::NONE},
				{"A_SY", "SYNC", ArgLayout::F64},
				{"A_L", "LED", ArgLayout::U32X2},
				{"A_TO", "TAKEOFF", ArgLayout::F32X2},
				{"A_LD", "LAND", ArgLayout::F32X2},
				{"A_HD", "HOLD", ArgLayout::F32X2},
				{"A_PXY", "POS_XY", ArgLayout::F32X2},
				{"A_PZY", "POS_Z_YAW", ArgLayout::F32X2},
				{"A_VXY", "VEL_XY", ArgLayout::F32X2},
				{"A_VZY", "VEL_Z_YAWRATE", ArgLayout::F32X2},
				{"A_MOT", "MOTOR_SPEED", ArgLayout::F64},
				{"A_CAM", "CAPTURE", ArgLayout::U32X2},
				{"A_GMB", "GIMBAL", ArgLayout::F32X2},
				{"A_REL", "RELEASE", ArgLayout::I64},
				{"A_ZQ", "ZONE_QUEUE", ArgLayout::I64},
				{"A_TXT", "TEXT", ArgLayout::TEXT},
				{"A_SAY", "SAY", ArgLayout::TEXT_REF},
				{"A_PLAY", "PLAY", ArgLayout::TEXT_REF},
			};
			return registry;
		}

		namespace {
			// Elements of a deque stay where they are, so the ActionInfo pointers into them stay valid.
			std::deque<ExtensionAction>& Extensions() {
				static std::deque<ExtensionAction> extensions;
				return extensions;
			}

			const ExtensionAction* FindExtension(std::string_view code) {
				for (const auto& e : Extensions())
					if (code == e.code) return &e;
				return nullptr;
			}

			ActionInfo InfoOf(const ExtensionAction& e) { return {e.code.c_str(), e.name.c_str(), e.layout, e.text}; }

			bool ExtensionCodeForm(const std::string& code) {
				if (code.size() < 3 || code[0] != 'A' || code[1] != '_' || code[2] < 'A' || code[2] > 'Z') return false;
				for (std::size_t i = 3; i < code.size(); ++i)
					if (!((code[i] >= 'A' && code[i] <= 'Z') || (code[i] >= '0' && code[i] <= '9'))) return false;
				return true;
			}
		}

		std::optional<ActionInfo> FindAction(std::string_view code) {
			for (const auto& info : ActionRegistry())
				if (code == info.code) return info;
			if (const ExtensionAction* e = FindExtension(code)) return InfoOf(*e);
			return std::nullopt;
		}

		bool RegisterAction(ExtensionAction action) {
			if (!ExtensionCodeForm(action.code) || action.code == "A_MAP" || action.code == "A_FN") return false;
			if (FindAction(action.code) || Protocol::IsReservedCode(action.code)) return false;
			if (action.text && action.layout != ArgLayout::I64) return false;
			if (action.name.empty()) action.name = action.code.substr(2);
			Extensions().push_back(std::move(action));
			return true;
		}

		std::vector<ActionInfo> ExtensionActions() {
			std::vector<ActionInfo> out;
			for (const auto& e : Extensions()) out.push_back(InfoOf(e));
			return out;
		}

		std::optional<std::int64_t> ResolveActionText(std::string_view code, const std::string& text) {
			const ExtensionAction* e = FindExtension(code);
			if (!e || !e->text || !e->resolve) return std::nullopt;
			return e->resolve(text);
		}

		int ValueCount(ArgLayout layout) {
			switch (layout) {
			case ArgLayout::NONE: return 0;
			case ArgLayout::I64:
			case ArgLayout::F64:
			case ArgLayout::TEXT:
			case ArgLayout::TEXT_REF: return 1;
			default: return 2;
			}
		}

		bool IsIntegerLayout(ArgLayout layout) {
			return layout == ArgLayout::I64 || layout == ArgLayout::I32X2 || layout == ArgLayout::U32X2;
		}

		bool IsTextLayout(ArgLayout layout) { return layout == ArgLayout::TEXT || layout == ArgLayout::TEXT_REF; }

		namespace {
			struct TextTable {
				std::mutex mutex;
				std::deque<std::string> texts;
				std::unordered_map<std::string, std::uint32_t> index;
				std::size_t bytes = 0;
				TextTableLimits limits;
			};
			TextTable& Table() {
				static TextTable table;
				return table;
			}
			// The check in the high half of a handle: a hash of the text that is never 0, so that 0 is never
			// a valid handle.
			std::uint32_t Check(std::string_view text) {
				std::uint32_t h = 2166136261u;  // FNV-1a
				for (unsigned char c : text) h = (h ^ c) * 16777619u;
				return h == 0 ? 1u : h;
			}
		}

		std::optional<std::uint64_t> InternText(std::string_view text) {
			TextTable& t = Table();
			std::lock_guard<std::mutex> lock(t.mutex);
			std::string key(text);
			auto it = t.index.find(key);
			std::uint32_t k;
			if (it != t.index.end()) {
				k = it->second;
			} else {
				if (t.texts.size() >= t.limits.texts || t.bytes + key.size() > t.limits.bytes) return std::nullopt;
				k = static_cast<std::uint32_t>(t.texts.size());
				t.bytes += key.size();
				t.texts.push_back(key);
				t.index.emplace(std::move(key), k);
			}
			return Join(Check(text), k);
		}

		std::optional<std::string> LookupText(std::uint64_t handle) {
			TextTable& t = Table();
			std::lock_guard<std::mutex> lock(t.mutex);
			const std::uint32_t k = Low(handle);
			if (k >= t.texts.size()) return std::nullopt;
			const std::string& text = t.texts[k];
			if (Check(text) != High(handle)) return std::nullopt;
			return text;
		}

		void SetTextTableLimits(TextTableLimits limits) {
			TextTable& t = Table();
			std::lock_guard<std::mutex> lock(t.mutex);
			t.limits = limits;
		}

		std::size_t TextTableSize() {
			TextTable& t = Table();
			std::lock_guard<std::mutex> lock(t.mutex);
			return t.texts.size();
		}

		std::optional<std::uint64_t> PackText(ArgLayout layout, std::string_view text) {
			if (layout == ArgLayout::TEXT_REF) return InternText(text);
			if (layout != ArgLayout::TEXT || text.size() > kTextBytes) return std::nullopt;
			std::uint64_t arg = 0;
			for (std::size_t k = 0; k < kTextBytes; ++k) {
				const auto c = k < text.size() ? static_cast<unsigned char>(text[k]) : 0u;
				if (k < text.size() && c == 0) return std::nullopt;
				arg = (arg << 8) | c;
			}
			return arg;
		}

		std::optional<std::string> UnpackText(ArgLayout layout, std::uint64_t arg) {
			if (layout == ArgLayout::TEXT_REF) return LookupText(arg);
			if (layout != ArgLayout::TEXT) return std::nullopt;
			std::string out;
			for (int k = 7; k >= 0; --k) {
				const auto c = static_cast<char>((arg >> (8 * k)) & 0xFF);
				if (c == 0) break;
				out += c;
			}
			return out;
		}

		double Action::FirstHalfAsDouble() const { return BitsFloat(High(arg)); }
		double Action::SecondHalfAsDouble() const { return BitsFloat(Low(arg)); }

		std::optional<std::uint64_t> PackArgument(ArgLayout layout, const std::vector<double>& values) {
			if (IsIntegerLayout(layout) || static_cast<int>(values.size()) != ValueCount(layout)) return std::nullopt;
			switch (layout) {
			case ArgLayout::NONE: return 0;
			case ArgLayout::F64:
				if (!std::isfinite(values[0])) return std::nullopt;
				return DoubleBits(values[0]);
			case ArgLayout::F32X2: {
				auto a = ToFloat(values[0]);
				auto b = ToFloat(values[1]);
				if (!a || !b) return std::nullopt;
				return Join(FloatBits(*a), FloatBits(*b));
			}
			default: return std::nullopt;
			}
		}

		std::optional<std::uint64_t> PackArgument(ArgLayout layout, const std::vector<std::int64_t>& values) {
			if ((layout != ArgLayout::NONE && !IsIntegerLayout(layout)) || static_cast<int>(values.size()) != ValueCount(layout))
				return std::nullopt;
			switch (layout) {
			case ArgLayout::NONE: return 0;
			case ArgLayout::I64: return static_cast<std::uint64_t>(values[0]);
			case ArgLayout::I32X2:
				for (auto v : values)
					if (v < std::numeric_limits<std::int32_t>::min() || v > std::numeric_limits<std::int32_t>::max()) return std::nullopt;
				return Join(static_cast<std::uint32_t>(static_cast<std::int32_t>(values[0])),
				            static_cast<std::uint32_t>(static_cast<std::int32_t>(values[1])));
			case ArgLayout::U32X2:
				for (auto v : values)
					if (v < 0 || v > static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max())) return std::nullopt;
				return Join(static_cast<std::uint32_t>(values[0]), static_cast<std::uint32_t>(values[1]));
			default: return std::nullopt;
			}
		}

		std::vector<double> UnpackReals(ArgLayout layout, std::uint64_t arg) {
			switch (layout) {
			case ArgLayout::F64: return {BitsDouble(arg)};
			case ArgLayout::F32X2: return {BitsFloat(High(arg)), BitsFloat(Low(arg))};
			default: return {};
			}
		}

		std::vector<std::int64_t> UnpackIntegers(ArgLayout layout, std::uint64_t arg) {
			switch (layout) {
			case ArgLayout::I64: return {static_cast<std::int64_t>(arg)};
			case ArgLayout::I32X2:
				return {static_cast<std::int32_t>(High(arg)), static_cast<std::int32_t>(Low(arg))};
			case ArgLayout::U32X2: return {High(arg), Low(arg)};
			default: return {};
			}
		}
	}
}
