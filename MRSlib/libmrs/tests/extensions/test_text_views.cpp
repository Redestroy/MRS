// Text in actions (spec 02 §2.1, §4.4), pictures and sound as views (spec 05 §6.1, §6.2), behaviour
// folders (spec 03 §7.3) and conditions as plain text (spec 03 §4.3): plan BB P1-P3, T1 and T5.
#include <filesystem>
#include <fstream>

#include "doctest.h"

#include "../protocol/TestFiles.h"
#include "mrs/device/Action.h"
#include "mrs/protocol/Parser.h"
#include "mrs/protocol/Writer.h"
#include "mrs/task/BehaviourLibrary.h"
#include "mrs/task/ConditionText.h"
#include "mrs/task/TaskFactory.h"
#include "mrs/world/View.h"

using namespace MRS;
using Device::ArgLayout;

TEST_CASE("TEXT holds up to 8 bytes in the argument itself (spec 02 §2.1)") {
	const auto arg = Device::PackText(ArgLayout::TEXT, "hi");
	REQUIRE(arg);
	CHECK(*arg == 0x6869000000000000ull);  // the first byte is the high byte
	CHECK(Device::UnpackText(ArgLayout::TEXT, *arg) == std::string("hi"));
	CHECK(Device::UnpackText(ArgLayout::TEXT, *Device::PackText(ArgLayout::TEXT, "12345678")) == std::string("12345678"));
	CHECK_FALSE(Device::PackText(ArgLayout::TEXT, "123456789"));
	CHECK_FALSE(Device::PackText(ArgLayout::TEXT, std::string("a\0b", 3)));
	CHECK(Device::UnpackText(ArgLayout::TEXT, 0) == std::string());

	CHECK(Protocol::Parse("A: A_TXT \"Hello\"/").Ok());
	CHECK_FALSE(Protocol::Parse("A: A_TXT \"Hello, world\"/").Ok());  // 12 bytes
	CHECK_FALSE(Protocol::Parse("A: A_TXT 5/").Ok());
	CHECK_FALSE(Protocol::Parse("A: A_FN A_TXT F_1/\nF_1: F_K 1/\n").Ok());  // functions give numbers
}

TEST_CASE("TEXT_REF handles are checked, never trusted (spec 02 §2.1)") {
	const auto a = Device::InternText("a long text for the display, longer than eight bytes");
	const auto b = Device::InternText("another text");
	REQUIRE(a);
	REQUIRE(b);
	CHECK(*a != *b);
	CHECK(Device::InternText("another text") == b);  // kept once
	CHECK(Device::LookupText(*a) == std::string("a long text for the display, longer than eight bytes"));
	CHECK(Device::UnpackText(ArgLayout::TEXT_REF, *b) == std::string("another text"));
	CHECK_FALSE(Device::LookupText(0));
	CHECK_FALSE(Device::LookupText(*a ^ (1ull << 40)));       // a wrong check
	CHECK_FALSE(Device::LookupText((*a & ~0xFFFFFFFFull) | 0xFFFFFFF0ull));  // an index past the end
	CHECK_FALSE(Device::LookupText((*a & ~0xFFFFFFFFull) | (*b & 0xFFFFFFFFull)));  // a's check on b's text

	SUBCASE("a full table refuses new texts, not known ones") {
		Device::SetTextTableLimits({Device::TextTableSize(), 16u << 20});
		CHECK_FALSE(Device::InternText("one text too many"));
		CHECK(Device::InternText("another text") == b);
		Device::SetTextTableLimits({});
	}
}

TEST_CASE("A_SAY, A_PLAY and A_RUN carry texts of any length to an actuator") {
	Task::FunctionRegistry functions;
	Task::TaskFactory factory(functions);
	auto tasks = factory.BuildTasks("T: T_A op.1 1 0 C_1 C_2 A_1..4/\nC_1: C_N/\nC_2: C_N/\n"
	                                "A_1: A_SAY \"Good morning, everyone\"/\nA_2: A_PLAY \"sounds/hello.wav\"/\n"
	                                "A_3: A_TXT \"OK\"/\nA_4: A_RUN \"show 'I see you'\"/\n");
	REQUIRE(tasks.size() == 1);
	const auto& actions = dynamic_cast<const Task::ATask&>(*tasks[0]).Actions();
	REQUIRE(actions.size() == 4);
	CHECK(Device::UnpackText(ArgLayout::TEXT_REF, actions[0].Action().arg) == std::string("Good morning, everyone"));
	CHECK(Device::UnpackText(ArgLayout::TEXT_REF, actions[1].Action().arg) == std::string("sounds/hello.wav"));
	CHECK(Device::UnpackText(ArgLayout::TEXT, actions[2].Action().arg) == std::string("OK"));
	CHECK(actions[3].IsCommand());
	CHECK(actions[3].Action().code == "A_RUN");
	CHECK(Device::UnpackText(ArgLayout::TEXT_REF, actions[3].Action().arg) == std::string("show 'I see you'"));
	std::vector<std::string> codes;
	actions[3].ActionCodes(codes);
	CHECK(codes == std::vector<std::string>{"A_RUN"});
	// A command is a step of its own: not in a map, not made by a function.
	CHECK_FALSE(Protocol::Parse("A: A_MAP screen A_1/\nA_1: A_RUN \"show x\"/\n").Ok());
	CHECK_FALSE(Protocol::Parse("A: A_FN A_RUN F_1/\nF_1: F_K 1/\n").Ok());
	CHECK_FALSE(Protocol::Parse("A: A_RUN 3/").Ok());
	CHECK(Protocol::Parse("A: A_MAP screen A_1 speaker A_2/\nA_1: A_SAY \"hi\"/\nA_2: A_PLAY \"beep.wav\"/\n").Ok());
	// The text form round-trips.
	const auto parsed = Protocol::Parse("A: A_RUN \"show 'I see you'\"/");
	REQUIRE(parsed.Ok());
	CHECK(Protocol::Write(parsed.document.records.at(0)) == "A: A_RUN \"show 'I see you'\"/\n");
}

TEST_CASE("pictures and sound are views whose content is shared, not copied (spec 05 §6.1, §6.2)") {
	auto image = Environment::ImageView(1.5, 640, 480, Environment::kFormatJpeg, std::string(1000, 'x'), "cam/17");
	const auto copy = image;
	CHECK(copy.payload.get() == image.payload.get());
	const std::string text = Protocol::Write(Environment::ToRecord(image));
	CHECK(text == "V: V_IMG 1.5 640 480 jpeg \"cam/17\"/\n");
	const auto parsed = Protocol::Parse(text);
	REQUIRE(parsed.Ok());
	const auto back = Environment::ViewFromRecord(parsed.document.records.at(0));
	REQUIRE(back);
	CHECK(back->values == std::vector<double>{640, 480});
	CHECK(back->text == "jpeg");
	CHECK(back->label == "cam/17");
	CHECK_FALSE(back->payload);  // the frame stays where the reference says

	const std::vector<std::int16_t> samples = {0, 1, -1, 32767, -32768, 1234};
	auto sound = Environment::SoundView(2.0, 16000, 2, samples);
	CHECK(sound.values == std::vector<double>{16000, 2, 3});
	CHECK(Environment::SoundSamples(sound) == samples);
	CHECK(Protocol::Write(Environment::ToRecord(sound)) == "V: V_AUD 2 16000 2 3 \"\"/\n");
	CHECK(Environment::SoundSamples(image).empty());
	CHECK_FALSE(Protocol::Parse("V: V_IMG 1 640 480 jpeg/").Ok());
}

TEST_CASE("a folder of behaviour libraries loads file by file (spec 03 §7.3)") {
	namespace fs = std::filesystem;
	const fs::path dir = fs::temp_directory_path() / "mrs_behaviour_folder_test";
	fs::remove_all(dir);
	fs::create_directories(dir / "more");
	fs::copy_file(Test::ExamplesDir() / "behaviours" / "wait.mrsb", dir / "a_wait.mrsb");
	fs::copy_file(Test::ExamplesDir() / "behaviours" / "wait.mrsb", dir / "more" / "b_again.mrsb");  // the same names
	std::ofstream(dir / "more" / "c_broken.mrsb") << "B: B_E broken C_W any/\n";
	std::ofstream(dir / "notes.txt") << "not a library\n";

	Task::FunctionRegistry functions;
	Task::TaskFactory factory(functions);
	Task::BehaviourLibrary library;
	const auto files = library.LoadFolder(dir.string(), factory);
	REQUIRE(files.size() == 3);
	CHECK(files[0].error.empty());
	CHECK(files[0].entries == 2);
	CHECK(files[1].error.find("already in the library") != std::string::npos);
	CHECK_FALSE(files[2].error.empty());
	CHECK(library.Entries().size() == 2);  // nothing from the files with mistakes
	CHECK(library.ByName("wait"));
	CHECK(library.ByName("wait_until"));

	Task::BehaviourLibrary top;
	CHECK(top.LoadFolder(dir.string(), factory, false).size() == 1);
	CHECK_THROWS_AS(top.LoadFolder((dir / "missing").string(), factory), Task::TaskLoadError);
	fs::remove_all(dir);
}

TEST_CASE("conditions as plain text and back (spec 03 §4.3)") {
	auto round = [](const std::string& text) {
		const auto record = Task::ConditionFromText(text);
		// What it gives is valid MRS.
		const std::string written = Protocol::Write(record);
		const auto parsed = Protocol::Parse(written);
		REQUIRE_MESSAGE(parsed.Ok(), written);
		return Task::ConditionToText(parsed.document.records.at(0));
	};
	CHECK(round("camera.light > 80") == "camera.light > 80");
	CHECK(round("audio.speech") == "audio.speech");
	CHECK(round("not airborne") == "not airborne");
	CHECK(round("a and b or c") == "a and b or c");
	CHECK(round("a and (b or c)") == "a and (b or c)");
	CHECK(round("not (a or b)") == "not (a or b)");
	CHECK(round("x == 3 ~ 0.5 && y <= -2.25") == "x = 3 ~ 0.5 and y <= -2.25");
	CHECK(round("true or false") == "true or false");
	CHECK(Protocol::Write(Task::ConditionFromText("battery.remaining >= 0.3")) == "C: C_m battery.remaining ge 0.3 0/\n");
	CHECK(Protocol::Write(Task::ConditionFromText("airborne")) == "C: C_? ?_1/\n?_1: airborne T/\n");

	auto error_at = [](const std::string& text) -> std::size_t {
		try {
			Task::ConditionFromText(text);
		} catch (const Task::ConditionTextError& e) {
			return e.Offset();
		}
		return 999;
	};
	CHECK(error_at("a >") == 3);
	CHECK(error_at("(a and b") == 8);
	CHECK(error_at("a > 3 b") == 6);
	CHECK(error_at("and") == 0);
	CHECK(error_at("x = 1 ~ -1") == 8);
	CHECK(error_at("a # b") == 2);
	const auto xor_record = Protocol::Parse("C: C_L 4 C_1 C_2/\nC_1: C_N/\nC_2: C_F/\n");
	REQUIRE(xor_record.Ok());
	CHECK_THROWS_AS(Task::ConditionToText(xor_record.document.records.at(0)), Task::ConditionTextError);
}
