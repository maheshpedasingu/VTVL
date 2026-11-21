#include "sim/toml_subset.hpp"

#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

namespace vtvl::sim {
namespace {

[[noreturn]] void fail(const std::string& source, int line, const std::string& what) {
    throw ConfigError(source + ":" + std::to_string(line) + ": " + what);
}

std::string trim(const std::string& s) {
    std::size_t b = 0;
    std::size_t e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b])) != 0) {
        ++b;
    }
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])) != 0) {
        --e;
    }
    return s.substr(b, e - b);
}

bool is_bare_key(const std::string& k) {
    if (k.empty()) {
        return false;
    }
    for (const char c : k) {
        if (std::isalnum(static_cast<unsigned char>(c)) == 0 && c != '_' && c != '-') {
            return false;
        }
    }
    return true;
}

// Removes a trailing comment, respecting double-quoted strings.
std::string strip_comment(const std::string& line) {
    bool in_string = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        const char c = line[i];
        if (in_string && c == '\\') {
            ++i;  // skip escaped character
        } else if (c == '"') {
            in_string = !in_string;
        } else if (c == '#' && !in_string) {
            return line.substr(0, i);
        }
    }
    return line;
}

bool parse_number(const std::string& s, TomlValue& v) {
    if (s.empty()) {
        return false;
    }
    // TOML decimal subset: optional sign, digits, optional fraction, optional exponent.
    const bool looks_float = s.find_first_of(".eE") != std::string::npos;
    const char* first = s.data() + ((s[0] == '+') ? 1 : 0);
    const char* last = s.data() + s.size();
    if (!looks_float) {
        std::int64_t i = 0;
        const auto r = std::from_chars(first, last, i);
        if (r.ec != std::errc{} || r.ptr != last) {
            return false;
        }
        v.is_integer = true;
        v.integer = i;
        v.number = static_cast<double>(i);
        return true;
    }
    // TOML requires digits on both sides of '.', e.g. "1." and ".5" are invalid.
    const std::size_t dot = s.find('.');
    if (dot != std::string::npos) {
        if (dot == 0 || std::isdigit(static_cast<unsigned char>(s[dot - 1])) == 0 || dot + 1 >= s.size() ||
            std::isdigit(static_cast<unsigned char>(s[dot + 1])) == 0) {
            return false;
        }
    }
    double d = 0.0;
    const auto r = std::from_chars(first, last, d);
    if (r.ec != std::errc{} || r.ptr != last || !std::isfinite(d)) {
        return false;
    }
    v.is_integer = false;
    v.number = d;
    return true;
}

TomlValue parse_value(const std::string& raw, const std::string& source, int line) {
    TomlValue v;
    v.line = line;
    const std::string s = trim(raw);
    if (s.empty()) {
        fail(source, line, "missing value after '='");
    }
    if (s == "true" || s == "false") {
        v.kind = TomlValue::Kind::Bool;
        v.boolean = (s == "true");
        return v;
    }
    if (s.front() == '"') {
        if (s.size() < 2 || s.back() != '"') {
            fail(source, line, "unterminated string");
        }
        v.kind = TomlValue::Kind::String;
        for (std::size_t i = 1; i + 1 < s.size(); ++i) {
            char c = s[i];
            if (c == '"') {
                fail(source, line, "unexpected '\"' inside string");
            }
            if (c == '\\') {
                ++i;
                if (i + 1 >= s.size()) {
                    fail(source, line, "dangling escape in string");
                }
                switch (s[i]) {
                    case '"': c = '"'; break;
                    case '\\': c = '\\'; break;
                    case 'n': c = '\n'; break;
                    case 't': c = '\t'; break;
                    default: fail(source, line, std::string("unsupported escape \\") + s[i]);
                }
            }
            v.text.push_back(c);
        }
        return v;
    }
    if (s.front() == '[') {
        if (s.back() != ']') {
            fail(source, line, "arrays must be on one line and end with ']'");
        }
        v.kind = TomlValue::Kind::NumberArray;
        const std::string inner = trim(s.substr(1, s.size() - 2));
        if (inner.empty()) {
            return v;
        }
        std::stringstream ss(inner);
        std::string item;
        while (std::getline(ss, item, ',')) {
            TomlValue n;
            if (!parse_number(trim(item), n)) {
                fail(source, line, "array element '" + trim(item) + "' is not a number");
            }
            v.array.push_back(n.number);
        }
        return v;
    }
    v.kind = TomlValue::Kind::Number;
    if (!parse_number(s, v)) {
        fail(source, line, "value '" + s + "' is not a supported number, string, boolean or number array");
    }
    return v;
}

}  // namespace

TomlDocument TomlDocument::parse(const std::string& text, const std::string& source_name) {
    TomlDocument doc;
    doc.source_ = source_name;
    std::set<std::string> tables;
    std::string table;
    std::istringstream in(text);
    std::string raw;
    int line = 0;
    while (std::getline(in, raw)) {
        ++line;
        if (!raw.empty() && raw.back() == '\r') {
            raw.pop_back();  // tolerate CRLF files
        }
        const std::string s = trim(strip_comment(raw));
        if (s.empty()) {
            continue;
        }
        if (s.front() == '[') {
            if (s.back() != ']' || s.size() < 3 || s[1] == '[') {
                fail(source_name, line, "malformed table header (arrays of tables are not supported)");
            }
            const std::string name = trim(s.substr(1, s.size() - 2));
            std::stringstream parts(name);
            std::string part;
            while (std::getline(parts, part, '.')) {
                if (!is_bare_key(trim(part))) {
                    fail(source_name, line, "invalid table name '" + name + "'");
                }
            }
            if (!tables.insert(name).second) {
                fail(source_name, line, "table [" + name + "] defined twice");
            }
            table = name;
            continue;
        }
        const std::size_t eq = s.find('=');
        if (eq == std::string::npos) {
            fail(source_name, line, "expected 'key = value'");
        }
        const std::string key = trim(s.substr(0, eq));
        if (!is_bare_key(key)) {
            fail(source_name, line, "invalid key '" + key + "' (dotted and quoted keys are not supported)");
        }
        const std::string full = table.empty() ? key : table + "." + key;
        if (doc.entries_.count(full) != 0) {
            fail(source_name, line, "key '" + full + "' defined twice");
        }
        doc.entries_.emplace(full, parse_value(s.substr(eq + 1), source_name, line));
    }
    return doc;
}

TomlDocument TomlDocument::parse_file(const std::filesystem::path& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        throw ConfigError("cannot open configuration file '" + path.string() + "'");
    }
    std::ostringstream ss;
    ss << f.rdbuf();
    return parse(ss.str(), path.string());
}

const TomlValue& TomlDocument::require(const std::string& key, TomlValue::Kind kind, const char* kind_name) const {
    const auto it = entries_.find(key);
    if (it == entries_.end()) {
        throw ConfigError(source_ + ": required key '" + key + "' is missing");
    }
    if (it->second.kind != kind) {
        throw ConfigError(source_ + ":" + std::to_string(it->second.line) + ": key '" + key + "' must be " +
                          kind_name);
    }
    used_.insert(key);
    return it->second;
}

double TomlDocument::number(const std::string& key) const {
    return require(key, TomlValue::Kind::Number, "a number").number;
}

std::int64_t TomlDocument::integer(const std::string& key) const {
    const TomlValue& v = require(key, TomlValue::Kind::Number, "an integer");
    if (!v.is_integer) {
        throw ConfigError(source_ + ":" + std::to_string(v.line) + ": key '" + key +
                          "' must be an integer (no decimal point)");
    }
    return v.integer;
}

std::string TomlDocument::string(const std::string& key) const {
    return require(key, TomlValue::Kind::String, "a string").text;
}

bool TomlDocument::boolean(const std::string& key) const {
    return require(key, TomlValue::Kind::Bool, "true or false").boolean;
}

std::vector<double> TomlDocument::number_array(const std::string& key, std::size_t expected_size) const {
    const TomlValue& v = require(key, TomlValue::Kind::NumberArray, "an array of numbers");
    if (v.array.size() != expected_size) {
        throw ConfigError(source_ + ":" + std::to_string(v.line) + ": key '" + key + "' must have " +
                          std::to_string(expected_size) + " elements");
    }
    return v.array;
}

std::vector<double> TomlDocument::number_array(const std::string& key) const {
    const TomlValue& v = require(key, TomlValue::Kind::NumberArray, "an array of numbers");
    if (v.array.empty()) {
        throw ConfigError(source_ + ":" + std::to_string(v.line) + ": key '" + key + "' must not be empty");
    }
    return v.array;
}

std::vector<std::string> TomlDocument::unused_keys() const {
    std::vector<std::string> out;
    for (const auto& [k, v] : entries_) {
        if (used_.count(k) == 0) {
            out.push_back(k);
        }
    }
    return out;
}

}  // namespace vtvl::sim
