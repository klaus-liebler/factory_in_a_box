// PLC project sources on the (simulated) SD card: src/plc_project_store.cpp against sim/sd_card_sim.cpp.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <optional>
#include <string>
#include <vector>

#include "plc_project_store.hpp"
#include "roarm/missions.hpp"
#include "sd_card_sim.hpp"
#include "ws_protocol.hh"

namespace {

namespace project = fcu::plc::project;
namespace missions = fcu::roarm::missions;

std::span<const std::uint8_t> bytes(const std::string& s) { return {reinterpret_cast<const std::uint8_t*>(s.data()), s.size()}; }

/// Stores `content` as project `name` in chunks of `chunk` bytes; the first error.
const char* store(const char* name, const std::string& content, std::size_t chunk = 1024) {
    for (std::size_t off = 0; off < content.size(); off += chunk) {
        const std::size_t n = std::min(chunk, content.size() - off);
        if (const char* e = project::put(name, static_cast<std::uint32_t>(content.size()), static_cast<std::uint32_t>(off),
                                         bytes(content).subspan(off, n))) {
            return e;
        }
    }
    return nullptr;
}

/// The whole stored project, or nullopt with the error.
std::optional<std::string> fetch(const char* name, std::string* error = nullptr) {
    std::array<std::uint8_t, 1024> buf{};
    std::string out;
    std::uint32_t total = 0;
    do {
        std::size_t got = 0;
        if (const char* e = project::get(name, static_cast<std::uint32_t>(out.size()), buf, total, got)) {
            if (error) *error = e;
            return std::nullopt;
        }
        if (got == 0) break;
        out.append(reinterpret_cast<const char*>(buf.data()), got);
    } while (out.size() < total);
    return out;
}

std::vector<std::string> names(std::uint16_t page_size = 16) {
    std::vector<std::string> all;
    std::vector<project::Entry> page(page_size);
    std::uint16_t start = 0;
    for (;;) {
        std::size_t n = 0;
        std::uint16_t total = 0;
        EXPECT_EQ(project::list(start, page, n, total), nullptr);
        for (std::size_t i = 0; i < n; ++i) all.emplace_back(page[i].name.data());
        start = static_cast<std::uint16_t>(start + n);
        if (n == 0 || start >= total) break;
    }
    std::sort(all.begin(), all.end());
    return all;
}

class PlcProjects : public ::testing::Test {
protected:
    void SetUp() override { fcu::sd::sim::insert_blank_card(); }
};

TEST_F(PlcProjects, NamedProjectsAndTheProgramSourceAreSeparateFiles) {
    const std::string big(3000, 'x');  // three chunks
    ASSERT_EQ(store("Blinki", "{\"name\":\"Blinki\"}"), nullptr);
    ASSERT_EQ(store("Sortieranlage", big), nullptr);
    ASSERT_EQ(store("", "{\"name\":\"running\"}"), nullptr);

    EXPECT_EQ(fetch("Blinki"), "{\"name\":\"Blinki\"}");
    EXPECT_EQ(fetch("Sortieranlage"), big);
    EXPECT_EQ(fetch(""), "{\"name\":\"running\"}");
    // the program's source is not part of the list
    EXPECT_EQ(names(), (std::vector<std::string>{"Blinki", "Sortieranlage"}));
}

TEST_F(PlcProjects, ListReportsSizesAndPages) {
    for (int i = 0; i < 20; ++i) {
        const std::string name = "P" + std::to_string(i);
        ASSERT_EQ(store(name.c_str(), std::string(static_cast<std::size_t>(10 + i), 'a')), nullptr);
    }
    EXPECT_EQ(names(16).size(), 20u);
    EXPECT_EQ(names(7).size(), 20u);

    std::array<project::Entry, 16> page{};
    std::size_t n = 0;
    std::uint16_t total = 0;
    ASSERT_EQ(project::list(0, page, n, total), nullptr);
    EXPECT_EQ(total, 20);
    EXPECT_EQ(n, 16u);
    for (std::size_t i = 0; i < n; ++i) {
        const int index = std::stoi(std::string(page[i].name.data() + 1));
        EXPECT_EQ(page[i].bytes, static_cast<std::uint32_t>(10 + index));
    }
}

TEST_F(PlcProjects, SaveReplacesAndDeleteRemoves) {
    ASSERT_EQ(store("Demo", "old"), nullptr);
    ASSERT_EQ(store("Demo", "new and longer"), nullptr);
    EXPECT_EQ(fetch("Demo"), "new and longer");
    EXPECT_EQ(names(), std::vector<std::string>{"Demo"});

    EXPECT_EQ(project::remove("Demo"), nullptr);
    EXPECT_TRUE(names().empty());
    std::string error;
    EXPECT_FALSE(fetch("Demo", &error));
    EXPECT_EQ(error, "no such project on the device");
    EXPECT_NE(project::remove("Demo"), nullptr);
    EXPECT_NE(project::remove(""), nullptr);  // the program's source stays
}

TEST_F(PlcProjects, AnInterruptedSaveKeepsTheOldProject) {
    ASSERT_EQ(store("Demo", "old"), nullptr);
    const std::string next(2000, 'n');
    ASSERT_EQ(project::put("Demo", 2000, 0, bytes(next).first(1024)), nullptr);
    // a chunk of another project in between abandons the first
    EXPECT_NE(project::put("Other", 2000, 1024, bytes(next).subspan(1024)), nullptr);
    EXPECT_NE(project::put("Demo", 2000, 1024, bytes(next).subspan(1024)), nullptr);
    EXPECT_EQ(fetch("Demo"), "old");
    EXPECT_EQ(names(), std::vector<std::string>{"Demo"});  // no .tmp in the list
}

TEST_F(PlcProjects, NamesAreChecked) {
    EXPECT_EQ(project::name_problem(""), nullptr);
    EXPECT_EQ(project::name_problem("Gebaeude (Demo) v1.2_a-b"), nullptr);
    EXPECT_NE(project::name_problem("a/b"), nullptr);
    EXPECT_NE(project::name_problem("..\\x"), nullptr);
    EXPECT_NE(project::name_problem(" lead"), nullptr);
    EXPECT_NE(project::name_problem("trail."), nullptr);
    EXPECT_NE(project::name_problem("Gebäude"), nullptr);
    EXPECT_NE(project::name_problem(std::string(41, 'a').c_str()), nullptr);
    EXPECT_NE(store("a/b", "x"), nullptr);
}

TEST_F(PlcProjects, NoCardIsReported) {
    fcu::sd::sim::remove_card();
    std::array<project::Entry, 4> page{};
    std::size_t n = 0;
    std::uint16_t total = 0;
    EXPECT_STREQ(project::list(0, page, n, total), "no SD card in the device");
    EXPECT_NE(store("Demo", "x"), nullptr);
}

// Combination of causes: the directory search of FileX runs in the media's default directory, the
// RoArm missions keep /MISSIONS as their default directory (relative file names) and the project list
// needs /PLC/PROJECTS as default for its search. Without setting the default back, missions saved after a
// project list would land in /PLC/PROJECTS and the missions list would be empty.
TEST_F(PlcProjects, ListingProjectsLeavesTheMissionsDirectoryAlone) {
    std::array<std::uint8_t, 64> steps_bytes{};
    std::size_t size = WsProtocol::roarm::AppendMissionStepsDelayStepElement(WsProtocol::roarm::DelayStep::Payload{.durationMs = 100},
                                                                            steps_bytes.data(), 0, steps_bytes.size());
    ASSERT_TRUE(missions::save(1, "Erste", {steps_bytes.data(), size}, 1));
    ASSERT_EQ(store("Demo", "x"), nullptr);
    ASSERT_EQ(names(), std::vector<std::string>{"Demo"});

    ASSERT_TRUE(missions::save(2, "Zweite", {steps_bytes.data(), size}, 1));
    std::array<fcu::roarm::MissionSummary, 8> found{};
    EXPECT_EQ(missions::list(found), 2u);
    EXPECT_EQ(names(), std::vector<std::string>{"Demo"});
}

}  // namespace
