// toml_subset.hpp - strict reader for the small subset of TOML that VTVL
// configuration files use (decision P2-01).
//
// Supported, and nothing else:
//   # comments                          (anywhere outside a string)
//   [table]   [table.sub]               (each header at most once)
//   key = 12        key = -3.5e-2       (decimal integers and floats)
//   key = "text"                        (basic strings: \" \\ \n \t escapes)
//   key = true | false
//   key = [1.0, 2.0, 3.0]               (single-line arrays of numbers)
// Keys are bare: letters, digits, '_' and '-'.
//
// Every file this accepts is also valid TOML, and python/tests checks that the
// values read here equal those read by Python's standard `tomllib`. Anything
// outside the subset is a ConfigError naming the file and line. Nothing is
// silently ignored, and a key that the loader never reads is reported as an
// error by the scenario loader (requirement SIM-02).
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace vtvl::sim {

class ConfigError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct TomlValue {
    enum class Kind { Number, String, Bool, NumberArray };
    Kind kind{Kind::Number};
    double number{0.0};
    bool is_integer{false};
    std::int64_t integer{0};
    std::string text;
    bool boolean{false};
    std::vector<double> array;
    int line{0};
};

class TomlDocument {
public:
    // Parse text. `source_name` appears in error messages.
    static TomlDocument parse(const std::string& text, const std::string& source_name);
    static TomlDocument parse_file(const std::filesystem::path& path);

    [[nodiscard]] bool has(const std::string& key) const { return entries_.count(key) != 0; }

    // Typed access by full dotted key ("simulation.tick_us"). Each call marks the
    // key as used. A missing key or wrong type throws ConfigError.
    [[nodiscard]] double number(const std::string& key) const;
    [[nodiscard]] std::int64_t integer(const std::string& key) const;
    [[nodiscard]] std::string string(const std::string& key) const;
    [[nodiscard]] bool boolean(const std::string& key) const;
    [[nodiscard]] std::vector<double> number_array(const std::string& key, std::size_t expected_size) const;
    [[nodiscard]] std::vector<double> number_array(const std::string& key) const;  // any length >= 1

    // Keys present in the file but never read: a likely typo in the file.
    [[nodiscard]] std::vector<std::string> unused_keys() const;

    [[nodiscard]] const std::map<std::string, TomlValue>& entries() const { return entries_; }
    [[nodiscard]] const std::string& source() const { return source_; }

private:
    const TomlValue& require(const std::string& key, TomlValue::Kind kind, const char* kind_name) const;

    std::map<std::string, TomlValue> entries_;
    mutable std::set<std::string> used_;
    std::string source_;
};

}  // namespace vtvl::sim
