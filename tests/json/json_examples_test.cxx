#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <jsonParser.h>
#include <jsonReader.h>
#include <jsonWriter.h>

#include <array>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

// Checks the examples in docs/json-input.md.

namespace {

using json::Reader;
using json::Value;
using ::testing::ElementsAre;

/// The ```json block that starts with the comment "// <name>".
Value example(const std::string &name) {
  std::ifstream file(D2K_SOURCE_DIR "/docs/json-input.md");
  std::stringstream buffer;
  buffer << file.rdbuf();
  const std::string doc = buffer.str();

  const std::string fence = "```json\n";
  const size_t start = doc.find(fence + "// " + name + "\n");
  if (start == std::string::npos) {
    ADD_FAILURE() << "no example " << name;
    return Value();
  }
  const size_t text = start + fence.size();
  const size_t end = doc.find("```", text);
  json::Error error;
  const auto v = json::parse(doc.substr(text, end - text),
                             json::ParseOptions::relaxed(), &error);
  EXPECT_TRUE(v.has_value()) << name << ": " << error.toString();
  return v.value_or(Value());
}

void expectNoErrors(const Reader &reader) {
  for (const json::Error &e : reader.errors()) ADD_FAILURE() << e.toString();
}

TEST(JsonExamplesTest, AllExamplesRoundTrip) {
  for (const char *name : {"rover.json", "rocker2.json", "componentDB.json"}) {
    const Value v = example(name);
    const auto text = json::write(v, json::WriteOptions::pretty(), nullptr);
    ASSERT_TRUE(text.has_value());
    const auto strict = json::parse(*text, {}, nullptr);
    ASSERT_TRUE(strict.has_value());
    EXPECT_EQ(*strict, v);
  }
}

TEST(JsonExamplesTest, Rover) {
  const Value v = example("rover.json");
  const Reader file(v, "rover.json");

  std::array<double, 3> gravity{};
  file.child("d2kSimulator").get("gravity", &gravity);
  EXPECT_THAT(gravity, ElementsAre(0, 0, -3.68));

  // References to sections have to resolve.
  std::string section;
  file.child("dynamicSystem").get("solverContext", &section);
  file.child(section);

  std::vector<std::string> classes;
  for (const Reader &c : file.child("components").elements()) {
    std::string name;
    c.get("class", &name);
    classes.push_back(name);
    if (c.getOptional("defaultSoil", &section)) file.child(section);
  }
  EXPECT_THAT(classes, ElementsAre("roverController2", "terrainModel",
                                   "glDisplayHook", "roverSequencer"));

  enum { ROCK, SOIL, SNOW };
  int type = -1;
  file.child("sandyMaterial")
      .getEnum("materialType", {{"ROCK", ROCK}, {"SOIL", SOIL}, {"SNOW", SNOW}},
               &type);
  EXPECT_EQ(type, SOIL);
  expectNoErrors(file);
}

struct Param {
  double min = 0;
  double max = 0;
  unsigned long bits = 0;
  unsigned long ival = 0;
};

Param readParam(const Reader &r) {
  Param p;
  r.get("min", &p.min);
  r.get("max", &p.max);
  r.get("bits", &p.bits);
  r.get("ival", &p.ival);
  return p;
}

TEST(JsonExamplesTest, Rocker2) {
  const Value v = example("rocker2.json");
  const Reader file(v, "rocker2.json");
  const json::EnumNames<int> flags{
      {"var", 0}, {"const", 1}, {"commp", 2}, {"subp", 3}};
  const json::EnumNames<int> sides{{"left", 0}, {"right", 1}, {"inherit", 2}};

  const std::vector<Reader> modules = file.child("modules").elements();
  std::vector<size_t> paramCounts;
  for (const Reader &m : modules) {
    std::string text;
    m.get("class", &text);
    m.getOptional("context", &text);
    const auto params = m.child("params").members();
    paramCounts.push_back(params.size());
    for (const auto &param : params) {
      const Param p = readParam(param.second);
      EXPECT_LT(p.min, p.max) << param.second.path();
      EXPECT_GT(p.bits, 0u) << param.second.path();
    }
    for (const Reader &a : m.child("attachments").elements()) {
      int value = 0;
      size_t module = 0;
      a.getOptionalEnum("flag", flags, &value);
      a.get("connector", &value);
      a.child("to").get("module", &module);
      a.child("to").get("connector", &value);
      a.getEnum("side", sides, &value);
      readParam(a.child("twist"));
      EXPECT_LT(module, modules.size()) << a.path();
    }
  }
  // numParams() of the module classes
  EXPECT_THAT(paramCounts, ElementsAre(9, 0, 5, 8, 8, 4));
  expectNoErrors(file);
  // The schema above covers the whole file.
  for (const json::Error &e : file.unused()) ADD_FAILURE() << e.toString();
}

TEST(JsonExamplesTest, ComponentDB) {
  const Value v = example("componentDB.json");
  const Reader file(v, "componentDB.json");

  using NamesByClass = std::map<std::string, std::set<std::string>>;
  NamesByClass components;
  for (const auto &group : file.child("components").members()) {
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

  for (const auto &group : file.child("components").members()) {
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
  for (const auto &list : file.child("componentLists").members()) {
    lists.insert(list.first);
    checkReferences(list.second);
  }
  for (const auto &context : file.child("contexts").members()) {
    std::vector<std::string> names;
    context.second.read(&names);
    for (const std::string &name : names) EXPECT_EQ(lists.count(name), 1u);
  }
  expectNoErrors(file);
  for (const json::Error &e : file.unused()) ADD_FAILURE() << e.toString();
}

}  // namespace
