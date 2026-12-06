// src/features/weighing/weighing_transmitter.hpp against the scenarios of
// web/src/workspaces/scale/wt-scenarios.txt - the same file the TypeScript twin (wt-core.ts, the offline
// simulator) runs in wt-core.test.ts, so firmware and simulator behave alike. Format: see the file's header.
#include "weighing/weighing_transmitter.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace fcu::weighing;

struct Scenario {
    std::string name;
    std::vector<std::pair<int, std::string>> lines;
};

std::vector<Scenario> load() {
    std::ifstream f(WT_SCENARIOS);
    std::vector<Scenario> out;
    std::string line;
    int no = 0;
    while (std::getline(f, line)) {
        ++no;
        if (auto h = line.find('#'); h != std::string::npos) line.erase(h);
        while (!line.empty() && (line.back() == ' ' || line.back() == '\r' || line.back() == '\t')) line.pop_back();
        if (line.find_first_not_of(" \t") == std::string::npos) continue;
        if (line.rfind("scenario ", 0) == 0) {
            out.push_back({line.substr(9), {}});
        } else if (!out.empty()) {
            out.back().lines.emplace_back(no, line);
        }
    }
    return out;
}

/// xorshift32, seed 1 (as the TypeScript runner)
struct Xorshift {
    std::uint32_t s = 1;
    double next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s / 4294967296.0;
    }
};

std::map<std::string, double> key_values(std::istringstream& in) {
    std::map<std::string, double> kv;
    std::string tok;
    while (in >> tok) {
        const auto eq = tok.find('=');
        kv[tok.substr(0, eq)] = std::strtod(tok.c_str() + eq + 1, nullptr);
    }
    return kv;
}

bool apply(Config& c, const std::string& k, double v) {
    const auto i = static_cast<std::int64_t>(v);
    if (k.size() == 3 && (k.rfind("sp", 0) == 0 || k.rfind("hy", 0) == 0)) {
        (k[0] == 's' ? c.setpoint : c.hysteresis)[k[2] - '1'] = static_cast<std::int32_t>(i);
        return true;
    }
    if (k.size() == 4 && k.rfind("out", 0) == 0) {
        c.out_cfg[k[3] - '1'] = static_cast<std::uint16_t>(i);
        return true;
    }
    const std::map<std::string, std::function<void()>> set{
        {"fullScale", [&] { c.full_scale = static_cast<std::uint32_t>(i); }},
        {"sensitivity", [&] { c.sensitivity = static_cast<std::uint32_t>(i); }},
        {"division", [&] { c.division = static_cast<std::uint16_t>(i); }},
        {"unit", [&] { c.unit = static_cast<std::uint16_t>(i); }},
        {"maxCapacity", [&] { c.max_capacity = static_cast<std::uint32_t>(i); }},
        {"filter", [&] { c.filter = static_cast<std::uint16_t>(i); }},
        {"stabRange", [&] { c.stab_range = static_cast<std::uint16_t>(i); }},
        {"stabTime", [&] { c.stab_time = static_cast<std::uint16_t>(i); }},
        {"zeroRange", [&] { c.zero_range = static_cast<std::uint32_t>(i); }},
        {"zeroTracking", [&] { c.zero_tracking = static_cast<std::uint16_t>(i); }},
        {"powerOnZero", [&] { c.power_on_zero = static_cast<std::uint32_t>(i); }},
        {"underload", [&] { c.underload = static_cast<std::uint32_t>(i); }},
        {"inCfg", [&] { c.in_cfg = static_cast<std::uint16_t>(i); }},
        {"analogCfg", [&] { c.analog_cfg = static_cast<std::uint16_t>(i); }},
        {"analogZero", [&] { c.analog_zero = static_cast<std::int32_t>(i); }},
        {"analogFull", [&] { c.analog_full = static_cast<std::int32_t>(i); }},
    };
    const auto it = set.find(k);
    if (it == set.end()) return false;
    it->second();
    return true;
}

const std::map<std::string, std::pair<int, bool>> bits{
    {"CellError", {0, true}}, {"AdError", {1, true}}, {"MaxExceeded", {2, true}}, {"Over110", {3, true}}, {"GrossNeg", {7, true}},
    {"NetNeg", {8, true}}, {"NetMode", {10, true}}, {"Stable", {11, true}}, {"CenterZero", {12, true}}, {"RefMissing", {15, true}},
    {"Underload", {0, false}}, {"Hold", {1, false}}, {"Busy", {2, false}}, {"RealCal", {3, false}}, {"NotStored", {5, false}},
};

void run(const Scenario& s) {
    WeighingTransmitter wt;
    double zero = 0, sens = 1, cap = 1000, noise = 0, load_g = 0;
    std::uint16_t faults = 0, terminals = 0, remote = 0;
    Xorshift rnd;
    const auto raw = [&] {
        return static_cast<std::int32_t>(round_half_up((zero + sens * load_g / cap) * counts_per_mv_v + (rnd.next() - 0.5) * 2 * noise));
    };
    for (const auto& [no, line] : s.lines) {
        SCOPED_TRACE("wt-scenarios.txt line " + std::to_string(no) + ": " + line);
        std::istringstream in(line);
        std::string cmd;
        in >> cmd;
        if (cmd == "cell") {
            auto kv = key_values(in);
            zero = kv["zero"], sens = kv["sens"], cap = kv["cap"], noise = kv["noise"];
        } else if (cmd == "load") {
            in >> load_g;
        } else if (cmd == "fault") {
            in >> faults;
        } else if (cmd == "terminals") {
            in >> terminals;
        } else if (cmd == "remote") {
            in >> remote;
        } else if (cmd == "set") {
            Config c = wt.config();
            for (const auto& [k, v] : key_values(in)) EXPECT_TRUE(apply(c, k, v)) << "unknown setting " << k;
            EXPECT_TRUE(wt.set_config(c)) << "setting rejected";
        } else if (cmd == "cmd") {
            int code = 0;
            in >> code;
            auto kv = key_values(in);
            const CommandRegisters r{.exchange = kv.contains("exchange") ? static_cast<std::int32_t>(kv["exchange"]) : wt.exchange(),
                                     .cal_weight = static_cast<std::int32_t>(kv["calWeight"]),
                                     .preset_tare = static_cast<std::int32_t>(kv["presetTare"])};
            wt.command(static_cast<std::uint16_t>(code), r);
        } else if (cmd == "run") {
            int ms = 0;
            in >> ms;
            for (int t = 0; t < ms; t += 50) wt.cycle({.raw = raw(), .raw_valid = true, .faults = faults, .terminals = terminals, .remote_outputs = remote, .dt_ms = 50});
        } else if (cmd == "expect") {
            const auto& o = wt.out();
            const std::map<std::string, long long> actual{
                {"gross", o.gross}, {"net", o.net}, {"result", static_cast<long long>(wt.result())}, {"outputs", o.outputs},
                {"analog", o.analog}, {"raw", o.raw}, {"signal", o.signal}, {"exchange", wt.exchange()}, {"tare", o.tare},
                {"zeroOffset", o.zero_offset}, {"calSpan", wt.calibration().span}, {"calZero", wt.calibration().zero}};
            for (const auto& [k, v] : key_values(in)) {
                const auto it = actual.find(k);
                ASSERT_NE(it, actual.end()) << "unknown key " << k;
                EXPECT_EQ(it->second, static_cast<long long>(v)) << k;
            }
        } else if (cmd == "status") {
            std::string tok;
            while (in >> tok) {
                const auto it = bits.find(tok.substr(1));
                ASSERT_NE(it, bits.end()) << "unknown bit " << tok;
                const std::uint16_t word = it->second.second ? wt.out().status : wt.out().ext;
                EXPECT_EQ((word >> it->second.first) & 1, tok[0] == '+' ? 1 : 0) << tok;
            }
        } else {
            ADD_FAILURE() << "unknown line";
        }
    }
}

class WeighingScenario : public ::testing::TestWithParam<Scenario> {};

TEST_P(WeighingScenario, Runs) { run(GetParam()); }

INSTANTIATE_TEST_SUITE_P(Scenarios, WeighingScenario, ::testing::ValuesIn(load()), [](const auto& info) { return info.param.name; });

TEST(Weighing, ScenarioFileFound) { EXPECT_GT(load().size(), 10u); }

}  // namespace
