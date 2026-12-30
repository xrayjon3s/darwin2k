#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <jsonInclude.h>
#include <jsonParser.h>
#include <jsonReader.h>
#include <jsonWriter.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

// Checks the examples in docs/hjson-input.md.

namespace {

namespace fs = std::filesystem;

using json::Error;
using json::Reader;
using json::Value;
using ::testing::ElementsAre;

const char *const kNames[] = {"rover.hjson", "rocker2.hjson",
                              "componentDB.hjson"};

/// The ```hjson block that starts with the comment "# <name>".
std::string exampleText(const std::string &name) {
  std::ifstream file(D2K_SOURCE_DIR "/docs/hjson-input.md");
  std::stringstream buffer;
  buffer << file.rdbuf();
  const std::string doc = buffer.str();

  const std::string fence = "```hjson\n";
  const size_t start = doc.find(fence + "# " + name + "\n");
  if (start == std::string::npos) {
    ADD_FAILURE() << "no example " << name;
    return "{}";
  }
  const size_t text = start + fence.size();
  return doc.substr(text, doc.find("```", text) - text);
}

/// Writes the examples to files, since one includes another.
class JsonExamplesTest : public testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::path(testing::TempDir()) /
           (std::string("d2k_json_examples_") +
            testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::create_directories(dir_);
    for (const char *name : kNames) {
      std::ofstream(dir_ / name) << exampleText(name);
    }
  }
  void TearDown() override { fs::remove_all(dir_); }

  Value load(const std::string &name) const {
    Error error;
    std::vector<Error> warnings;
    const std::optional<Value> v =
        json::loadFile((dir_ / name).string(), {}, &error, &warnings);
    EXPECT_TRUE(v.has_value()) << error.toString();
    for (const Error &w : warnings) ADD_FAILURE() << w.toString();
    return v.value_or(Value());
  }

  fs::path dir_;
};

void expectNoErrors(const Reader &reader) {
  for (const Error &e : reader.errors()) ADD_FAILURE() << e.toString();
}

void expectNothingUnused(const Reader &reader) {
  for (const Error &e : reader.unused()) ADD_FAILURE() << e.toString();
}

TEST_F(JsonExamplesTest, AllExamplesRoundTrip) {
  for (const char *name : kNames) {
    const Value v = load(name);
    for (const auto &options :
         {json::WriteOptions::hjson(), json::WriteOptions::pretty()}) {
      const auto text = json::write(v, options, nullptr);
      ASSERT_TRUE(text.has_value());
      const auto parsed = json::parse(*text, {}, nullptr);
      ASSERT_TRUE(parsed.has_value());
      EXPECT_EQ(*parsed, v);
    }
  }
}

TEST_F(JsonExamplesTest, Rover) {
  const Value v = load("rover.hjson");
  const Reader file(v);

  const Reader sim = file.section("d2kSimulator");
  std::array<double, 3> gravity{};
  sim.getQuantity("gravity", "m_per_s2", &gravity);
  EXPECT_THAT(gravity, ElementsAre(0, 0, -3.68));
  bool startPaused = false;
  sim.get("startPaused", &startPaused);
  EXPECT_TRUE(startPaused);
  double endTime = 0;
  sim.getQuantity("endTime", "s", &endTime);  // a global
  EXPECT_EQ(endTime, 20);

  // References to sections have to resolve.
  std::string section;
  file.section("dynamicSystem").get("solverContext", &section);
  file.section(section);

  std::vector<std::string> classes;
  for (const Reader &c : file.child("components").elements()) {
    std::string name;
    c.get("class", &name);
    classes.push_back(name);
    if (c.getOptional("defaultSoil", &section)) file.section(section);
    double thresh = 0;
    if (c.getOptionalQuantity("steeringThresh", "rad", &thresh)) {
      EXPECT_DOUBLE_EQ(thresh, 8 * M_PI / 180);
    }
  }
  EXPECT_THAT(classes, ElementsAre("roverController2", "terrainModel",
                                   "glDisplayHook", "roverSequencer"));

  enum { ROCK, SOIL, SNOW };
  int type = -1;
  file.section("sandyMaterial")
      .getEnum("materialType", {{"ROCK", ROCK}, {"SOIL", SOIL}, {"SNOW", SNOW}},
               &type);
  EXPECT_EQ(type, SOIL);

  // From the included file
  file.child("componentDB").child("contexts").child("servoJoint");
  expectNoErrors(file);
}

/// Reads a parameter range, and its value as "ival" or "component".
void readParam(const Reader &r, const std::vector<std::string> *components) {
  double min = 0;
  double max = 0;
  unsigned long bits = 0;
  r.get("min", &min);
  r.get("max", &max);
  r.get("bits", &bits);
  EXPECT_LT(min, max) << r.path();
  EXPECT_GT(bits, 0u) << r.path();
  if (components) {
    size_t index = 0;
    r.child("component").readNameOrIndex(*components, &index);
    EXPECT_EQ(index, components->size() - 1) << r.path();
  } else {
    unsigned long ival = 0;
    r.get("ival", &ival);
    EXPECT_LT(ival, 1ul << bits) << r.path();
  }
}

TEST_F(JsonExamplesTest, Rocker2) {
  const Value v = load("rocker2.hjson");
  const Reader file(v);
  const json::EnumNames<int> flags{
      {"var", 0}, {"const", 1}, {"commp", 2}, {"subp", 3}};
  const json::EnumNames<int> sides{{"left", 0}, {"right", 1}, {"inherit", 2}};
  // The starts of the lists in src/d2k/test/demo/componentDB, up to the
  // component that rocker2.l selects.
  const std::map<std::string, std::vector<std::string>> components{
      {"sel-motor",
       {"maxonRE16.118705", "maxonRE16.118722", "maxonRE16.118733",
        "maxonRE25.118748", "maxonRE25.118755"}},
      {"sel-gearbox",
       {"maxon62.110502", "maxon62.110504", "maxon62.110506", "maxon62.110508",
        "maxon81.110410", "maxon81.110411", "maxon81.110412", "maxon81.110413",
        "hds.csf-20-50", "hds.csf-20-80", "hds.csf-20-120"}},
      {"sel-aux-gearbox", {"maxon16.118184"}},
      {"sel-material", {"7075 aluminum"}},
  };

  const std::vector<Reader> modules = file.child("modules").elements();
  std::vector<std::string> names;
  for (const Reader &m : modules) {
    names.push_back(m.getOr("name", std::string()));
  }
  std::vector<size_t> paramCounts;
  std::vector<size_t> targets;
  for (const Reader &m : modules) {
    std::string text;
    m.get("class", &text);
    m.getOptional("context", &text);
    const auto params = m.child("params").members();
    paramCounts.push_back(params.size());
    for (const auto &param : params) {
      const auto list = components.find(param.first);
      readParam(param.second,
                list == components.end() ? nullptr : &list->second);
    }
    for (const Reader &a : m.child("attachments").elements()) {
      int value = 0;
      size_t target = 0;
      double scale = 0;
      a.getOptionalEnum("flag", flags, &value);
      a.get("connector", &value);
      a.child("to").child("module").readNameOrIndex(names, &target);
      a.child("to").get("connector", &value);
      a.getEnum("side", sides, &value);
      readParam(a.quantity("twist", "rad", &scale), nullptr);
      targets.push_back(target);
    }
  }
  // numParams() of the module classes
  EXPECT_THAT(paramCounts, ElementsAre(9, 0, 5, 8, 8, 4));
  EXPECT_THAT(targets, ElementsAre(1, 1, 2, 3, 3, 4, 5));
  expectNoErrors(file);
  expectNothingUnused(file);
}

TEST_F(JsonExamplesTest, ComponentDB) {
  const Value v = load("componentDB.hjson");
  const Reader file(v);
  const Reader db = file.child("componentDB");

  using NamesByClass = std::map<std::string, std::set<std::string>>;
  NamesByClass components;
  for (const auto &group : db.child("components").members()) {
    for (const auto &component : group.second.members()) {
      components[group.first].insert(component.first);
    }
  }
  const auto checkReferences = [&](const Reader &byClass) {
    for (const auto &group : byClass.members()) {
      std::vector<std::string> names;
      group.second.read(&names);
      for (const std::string &name : names) {
        EXPECT_EQ(components[group.first].count(name), 1u)
            << group.second.path() << ": " << name;
      }
    }
  };

  for (const auto &group : db.child("components").members()) {
    for (const auto &component : group.second.members()) {
      for (const auto &property : component.second.members()) {
        double value;
        if (property.first == "dependencies") {
          checkReferences(property.second);
        } else {
          property.second.read(&value);
        }
      }
    }
  }
  std::set<std::string> lists;
  for (const auto &list : db.child("lists").members()) {
    lists.insert(list.first);
    checkReferences(list.second);
  }
  for (const auto &context : db.child("contexts").members()) {
    std::vector<std::string> names;
    context.second.read(&names);
    for (const std::string &name : names) EXPECT_EQ(lists.count(name), 1u);
  }

  double value = 0;
  const Reader motor =
      db.child("components").child("rotaryActuator").child("maxonRE25.118748");
  motor.getQuantity("maxVel", "rad_per_s", &value);
  EXPECT_DOUBLE_EQ(value, 5080 * M_PI / 30);
  motor.getQuantity("speedConstant", "rad_per_s_per_V", &value);
  EXPECT_DOUBLE_EQ(value, 106 * M_PI / 30);
  expectNoErrors(file);
  expectNothingUnused(file);
}

}  // namespace
