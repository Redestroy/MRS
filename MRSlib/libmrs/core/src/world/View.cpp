#include "mrs/world/View.h"

namespace MRS {
	namespace Environment {
		using Protocol::Field;
		using Protocol::FieldType;

		const std::vector<ViewInfo>& ViewTable() {
			static const std::vector<ViewInfo> table = {
				{"V_GEO", {"lat", "lon", "alt_amsl"}, {}, {}},
				{"V_POS3", {"x", "y", "z"}, {}, {}},
				{"V_VEL3", {"vx", "vy", "vz"}, {}, {}},
				{"V_ATT", {"roll", "pitch", "yaw"}, {}, {}},
				{"V_RATE", {"p", "q", "r"}, {}, {}},
				{"V_ACC", {"ax", "ay", "az"}, {}, {}},
				{"V_BARO", {"alt_amsl"}, {}, {}},
				{"V_MAG", {"heading"}, {}, {}},
				{"V_RNG", {"range"}, {}, {}},
				{"V_BAT", {"voltage", "remaining", "energy_wh"}, {}, {}},
				{"V_PEER", {"robot", "x", "y", "z", "vx", "vy", "vz", "battery"}, "task", {}},
				{"V_REL3", {"robot", "dx", "dy", "dz"}, {}, {}},
				{"V_DET", {"x", "y", "z", "confidence"}, "class", {}},
				{"V_PAY", {"package"}, {}, {}},
				{"V_TAG", {"package", "x", "y", "z", "area", "mass"}, {}, {}},
				{"V_SLG", {"load", "length", "open"}, {}, {}},
				{"V_FLD", {"value"}, "path", {}},
				{"V_LMK", {"az", "el", "range", "sigma_az", "sigma_el", "sigma_r", "fused"}, "type", "totem"},
				{"V_P2", {"x", "y", "yaw"}, {}, {}},
			};
			return table;
		}

		const ViewInfo* FindView(const std::string& code) {
			for (const auto& info : ViewTable())
				if (code == info.code) return &info;
			return nullptr;
		}

		Protocol::Record ToRecord(const View& view) {
			Protocol::Record rec;
			rec.kind = 'V';
			rec.code = view.code;
			rec.fields.push_back(Field::MakeNum(view.stamp));
			if (view.code == "V_PEER") {
				rec.fields.push_back(Field::MakeInt(static_cast<std::int64_t>(view.values.at(0))));
				for (std::size_t k = 1; k < view.values.size(); ++k) rec.fields.push_back(Field::MakeNum(view.values[k]));
				rec.fields.push_back(Field::MakeText(FieldType::TaskId, view.text.empty() ? "0" : view.text));
			} else if (view.code == "V_REL3") {
				rec.fields.push_back(Field::MakeInt(static_cast<std::int64_t>(view.values.at(0))));
				for (std::size_t k = 1; k < view.values.size(); ++k) rec.fields.push_back(Field::MakeNum(view.values[k]));
			} else if (view.code == "V_LMK") {
				rec.fields.push_back(Field::MakeText(FieldType::Id, view.text));
				rec.fields.push_back(Field::MakeText(FieldType::Id, view.label.empty() ? "_" : view.label));
				for (double v : view.values) rec.fields.push_back(Field::MakeNum(v));
			} else if (view.code == "V_DET" || view.code == "V_FLD") {
				rec.fields.push_back(Field::MakeText(FieldType::Id, view.text));
				for (double v : view.values) rec.fields.push_back(Field::MakeNum(v));
			} else {
				for (double v : view.values) rec.fields.push_back(Field::MakeNum(v));
			}
			return rec;
		}

		std::optional<View> ViewFromRecord(const Protocol::Record& rec) {
			if (rec.kind != 'V' || rec.fields.empty()) return std::nullopt;
			View v;
			v.code = rec.code;
			v.stamp = rec.fields[0].n;
			for (std::size_t k = 1; k < rec.fields.size(); ++k) {
				const Field& f = rec.fields[k];
				switch (f.type) {
				case FieldType::Num: v.values.push_back(f.n); break;
				case FieldType::Int: v.values.push_back(static_cast<double>(f.i)); break;
				case FieldType::Id:
					if (v.code == "V_LMK" && !v.text.empty()) v.label = f.s;
					else v.text = f.s;
					break;
				case FieldType::TaskId:
				case FieldType::Str: v.text = f.s; break;
				default: break;
				}
			}
			return v;
		}
	}
}
