#include "mrs/task/ConditionText.h"

#include <cctype>
#include <charconv>
#include <cmath>
#include <sstream>
#include <vector>

#include "mrs/protocol/Writer.h"

namespace MRS {
	namespace Task {
		using Protocol::Field;
		using Protocol::FieldType;
		using Protocol::Record;

		namespace {
			enum class Tok { Word, Number, Op, Open, Close, Tilde, End };

			struct Token {
				Tok type;
				std::string text;
				std::size_t offset;
			};

			bool FieldChar(char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '.'; }

			std::vector<Token> Lex(std::string_view s) {
				std::vector<Token> out;
				std::size_t i = 0;
				while (i < s.size()) {
					const char c = s[i];
					if (std::isspace(static_cast<unsigned char>(c))) {
						++i;
						continue;
					}
					const std::size_t at = i;
					if (c == '(' || c == ')') {
						out.push_back({c == '(' ? Tok::Open : Tok::Close, std::string(1, c), at});
						++i;
					} else if (c == '~') {
						out.push_back({Tok::Tilde, "~", at});
						++i;
					} else if (s.compare(i, 2, "&&") == 0 || s.compare(i, 2, "||") == 0) {
						out.push_back({Tok::Word, s[i] == '&' ? "and" : "or", at});
						i += 2;
					} else if (c == '<' || c == '>' || c == '=' || c == '!') {
						std::string op(1, c);
						if (i + 1 < s.size() && s[i + 1] == '=') op += '=';
						i += op.size();
						if (op == "!") out.push_back({Tok::Word, "not", at});
						else out.push_back({Tok::Op, op, at});
					} else if (std::isdigit(static_cast<unsigned char>(c)) || ((c == '-' || c == '+' || c == '.') && i + 1 < s.size() &&
					                                                           (std::isdigit(static_cast<unsigned char>(s[i + 1])) || s[i + 1] == '.'))) {
						std::size_t j = i + 1;
						while (j < s.size() && (std::isdigit(static_cast<unsigned char>(s[j])) || s[j] == '.' || s[j] == 'e' || s[j] == 'E' ||
						                        ((s[j] == '-' || s[j] == '+') && (s[j - 1] == 'e' || s[j - 1] == 'E'))))
							++j;
						out.push_back({Tok::Number, std::string(s.substr(i, j - i)), at});
						i = j;
					} else if (FieldChar(c)) {
						std::size_t j = i;
						while (j < s.size() && FieldChar(s[j])) ++j;
						out.push_back({Tok::Word, std::string(s.substr(i, j - i)), at});
						i = j;
					} else {
						throw ConditionTextError(std::string("unexpected '") + c + "'", at);
					}
				}
				out.push_back({Tok::End, "", s.size()});
				return out;
			}

			Record Leaf(const char* code) {
				Record r;
				r.kind = 'C';
				r.code = code;
				return r;
			}

			Record Logic(int op, std::vector<Record> children) {
				Record r = Leaf("C_L");
				r.fields.push_back(Field::MakeInt(op));
				for (auto& c : children) {
					r.fields.push_back(Field::MakeRef(r.children.size()));
					r.children.push_back(std::move(c));
				}
				return r;
			}

			bool Keyword(const std::string& w) { return w == "and" || w == "or" || w == "not" || w == "true" || w == "false"; }

			class Reader {
			public:
				explicit Reader(std::string_view text) : t_(Lex(text)) {}

				Record Read() {
					Record r = Or();
					if (Peek().type != Tok::End) throw ConditionTextError("unexpected '" + Peek().text + "'", Peek().offset);
					return r;
				}

			private:
				const Token& Peek() const { return t_[i_]; }
				const Token& Next() { return t_[i_++]; }
				bool IsWord(const char* w) const { return Peek().type == Tok::Word && Peek().text == w; }

				Record Join(int op, const char* word, Record (Reader::*part)()) {
					std::vector<Record> parts;
					parts.push_back((this->*part)());
					while (IsWord(word)) {
						Next();
						parts.push_back((this->*part)());
					}
					if (parts.size() == 1) return std::move(parts[0]);
					return Logic(op, std::move(parts));
				}
				Record Or() { return Join(2, "or", &Reader::And); }
				Record And() { return Join(1, "and", &Reader::Unary); }

				Record Unary() {
					const Token& t = Peek();
					if (IsWord("not")) {
						Next();
						std::vector<Record> one;
						one.push_back(Unary());
						return Logic(3, std::move(one));
					}
					if (t.type == Tok::Open) {
						Next();
						Record r = Or();
						if (Peek().type != Tok::Close) throw ConditionTextError("expected ')'", Peek().offset);
						Next();
						return r;
					}
					if (IsWord("true")) return Next(), Leaf("C_N");
					if (IsWord("false")) return Next(), Leaf("C_F");
					if (t.type != Tok::Word || Keyword(t.text)) throw ConditionTextError("expected a world field", t.offset);
					const std::string field = Next().text;
					if (!std::isalpha(static_cast<unsigned char>(field[0]))) throw ConditionTextError("a field begins with a letter", t.offset);
					if (Peek().type != Tok::Op) {
						Record pred;
						pred.kind = '?';
						pred.fields.push_back(Field::MakeText(FieldType::Id, field));
						pred.fields.push_back(Field::MakeBool(true));
						Record c = Leaf("C_?");
						c.fields.push_back(Field::MakeRef(0));
						c.children.push_back(std::move(pred));
						return c;
					}
					const Token op = Next();
					static const std::vector<std::pair<const char*, const char*>> ops = {
						{"<", "lt"}, {"<=", "le"}, {"=", "eq"}, {"==", "eq"}, {"!=", "ne"}, {">=", "ge"}, {">", "gt"}};
					const char* code = nullptr;
					for (const auto& [sym, name] : ops)
						if (op.text == sym) code = name;
					if (!code) throw ConditionTextError("unknown comparison " + op.text, op.offset);
					const double value = Number("a number after " + op.text);
					double tol = 0.0;
					if (Peek().type == Tok::Tilde) {
						Next();
						tol = Number("a tolerance after ~");
						if (tol < 0) throw ConditionTextError("a tolerance is not negative", t_[i_ - 1].offset);
					}
					Record c = Leaf("C_m");
					c.fields.push_back(Field::MakeText(FieldType::Id, field));
					c.fields.push_back(Field::MakeText(FieldType::Id, code));
					c.fields.push_back(Field::MakeNum(value));
					c.fields.push_back(Field::MakeNum(tol));
					return c;
				}

				double Number(const std::string& wanted) {
					const Token& t = Peek();
					if (t.type != Tok::Number) throw ConditionTextError("expected " + wanted, t.offset);
					std::istringstream in(t.text);
					in.imbue(std::locale::classic());
					double v = 0;
					if (!(in >> v) || !in.eof() || !std::isfinite(v)) throw ConditionTextError("not a number: " + t.text, t.offset);
					Next();
					return v;
				}

				std::vector<Token> t_;
				std::size_t i_ = 0;
			};

			std::string Num(double v) {
				std::ostringstream out;
				out.imbue(std::locale::classic());
				out.precision(15);
				out << v;
				return out.str();
			}

			std::string Text(const Record& c, int parent) {
				auto child = [&](std::size_t k) -> const Record& { return c.children.at(c.fields.at(k).ref); };
				if (c.code == "C_N") return "true";
				if (c.code == "C_F") return "false";
				if (c.code == "C_?") {
					const Record& p = child(0);
					const std::string name = p.fields.at(0).s;
					return p.fields.at(1).b ? name : "not " + name;
				}
				if (c.code == "C_m") {
					static const std::vector<std::pair<const char*, const char*>> ops = {
						{"lt", "<"}, {"le", "<="}, {"eq", "="}, {"ne", "!="}, {"ge", ">="}, {"gt", ">"}};
					std::string sym;
					for (const auto& [name, s] : ops)
						if (c.fields.at(1).s == name) sym = s;
					std::string out = c.fields.at(0).s + " " + sym + " " + Num(c.fields.at(2).n);
					if ((c.fields.at(1).s == "eq" || c.fields.at(1).s == "ne") && c.fields.at(3).n != 0.0) out += " ~ " + Num(c.fields.at(3).n);
					return out;
				}
				if (c.code == "C_L") {
					const auto op = c.fields.at(0).i;
					if (op == 3) return "not " + Text(child(1), 3);
					if (op != 1 && op != 2) throw ConditionTextError("C_L " + std::to_string(op) + " has no text form", 0);
					std::string out;
					for (std::size_t k = 1; k < c.fields.size(); ++k) out += (k > 1 ? (op == 1 ? " and " : " or ") : "") + Text(child(k), static_cast<int>(op));
					// and binds tighter than or; not binds tightest.
					const bool wrap = parent == 3 || (parent == 1 && op == 2);
					return wrap ? "(" + out + ")" : out;
				}
				throw ConditionTextError(c.code + " has no text form", 0);
			}
		}

		Record ConditionFromText(std::string_view text) { return Reader(text).Read(); }

		std::string ConditionToText(const Record& condition) { return Text(condition, 0); }
	}
}
