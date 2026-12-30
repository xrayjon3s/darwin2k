// Reading and writing of component databases and configurations

#include "d2k_fixture.h"

#include <jsonParser.h>
#include <jsonReader.h>
#include <jsonUnits.h>
#include <jsonValue.h>

#include <fstream>
#include <set>

namespace {

class InputTest : public D2kTest {
 protected:
  void SetUp() override {
    path_ = testing::TempDir() + "input_test_" +
            testing::UnitTest::GetInstance()->current_test_info()->name() +
            ".hjson";
  }
  void TearDown() override { remove(path_.c_str()); }

  const char *Write(const std::string &text) {
    std::ofstream(path_) << text;
    return path_.c_str();
  }

  /// Text that is printed by the function
  template <class F>
  static std::string Output(F f) {
    testing::internal::CaptureStdout();
    testing::internal::CaptureStderr();
    f();
    fflush(stdout);
    return testing::internal::GetCapturedStdout() +
           testing::internal::GetCapturedStderr();
  }

  /// A base with a tube at its connector; the arguments go into the tube.
  static std::string TwoModules(const std::string &material,
                                const std::string &length,
                                const std::string &to) {
    return R"(modules: [
      {
        name: base
        class: fixedBase
        params: {
          x-loc_m: {min: 0, max: 0, bits: 1, ival: 0}
          y-loc_m: {min: 0, max: 0, bits: 1, ival: 0}
          z-loc_m: {min: 0, max: 0, bits: 1, ival: 0}
          notused-1: {min: 0, max: 0, bits: 1, ival: 0}
          notused-2: {min: 0, max: 0, bits: 1, ival: 0}
          notused-3: {min: 0, max: 0, bits: 1, ival: 0}
          x-size_m: {min: 1, max: 1, bits: 1, ival: 0}
          y-size_m: {min: 1, max: 1, bits: 1, ival: 0}
          z-size_m: {min: 1, max: 1, bits: 1, ival: 0}
        }
        attachments: [{connector: 0, to: {module: )" +
           to + R"(, connector: 1}, side: "right"
                       twist_deg: {min: 0, max: 270, bits: 2, ival: 1}}]
      }
      {
        name: tube
        class: hollowTube
        context: hollowTube
        params: {
          sel-material: {min: 0, max: 1, bits: 2, component: )" +
           material + R"(}
          )" +
           length + R"(
          diameter_m: {flag: "const", min: 0.1, max: 0.1, bits: 1, ival: 0}
          thickness_m: {min: 0.01, max: 0.01, bits: 1, ival: 0}
        }
      }
    ])";
  }

  static constexpr const char *kLength =
      "length_m: {min: 0, max: 3, bits: 2, ival: 2}";

  std::string path_;
};

TEST_F(InputTest, ReadsConfigurationWithNames) {
  auto cfg = ReadConfiguration(
      Write(TwoModules("\"7075 aluminum\"", kLength, "\"tube\"")));
  ASSERT_NE(cfg, nullptr);
  ASSERT_EQ(cfg->numPrototypes(), 2);
  const module *base = cfg->getPrototype(0);
  ASSERT_EQ(isize(base->attachments), 1);
  const attachment &att = *base->getAttachment(0);
  EXPECT_EQ(att.otherModuleRef, 1);
  EXPECT_EQ(att.otherConnectorID, 1);
  EXPECT_EQ(att.whichSide, module::RIGHT);
  EXPECT_DOUBLE_EQ(att.twist.val, 90);

  module *tube = cfg->getPrototype(1);
  EXPECT_EQ(tube->getComponent(0)->name, "7075 aluminum");
  EXPECT_DOUBLE_EQ(tube->getParam(1)->val, 2);
  EXPECT_EQ(tube->getParam(1)->constFlag, VAR);
  EXPECT_EQ(tube->getParam(2)->constFlag, CONST);
}

TEST_F(InputTest, AcceptsIndicesAndOtherUnits) {
  std::string text = TwoModules("0", kLength, "1");
  const std::string degrees = "twist_deg: {min: 0, max: 270, bits";
  const size_t at = text.find(degrees);
  ASSERT_NE(at, std::string::npos);
  text.replace(at, degrees.size(), "twist_rad: {min: 0, max: 3, bits");
  auto cfg = ReadConfiguration(Write(text));
  ASSERT_NE(cfg, nullptr);
  const attachment &att = *cfg->getPrototype(0)->getAttachment(0);
  EXPECT_EQ(att.otherModuleRef, 1);
  EXPECT_NEAR(att.twist.val, 180 / M_PI, 1e-12);
  EXPECT_DOUBLE_EQ(cfg->getPrototype(1)->getParam(1)->val, 2);
}

TEST_F(InputTest, ReportsMistakesInConfigurations) {
  struct Case {
    std::string material, length, to, message;
  };
  const Case cases[] = {
      {"\"unobtainium\"", kLength, "1", "unobtainium"},
      {"0", "", "1", "length"},
      {"0", "length_kg: {min: 0, max: 3, bits: 2, ival: 2}", "1", "length"},
      {"0", "length_m: {min: 0, max: 3, bits: 0, ival: 2}", "1", "bits"},
      {"0", kLength, "7", "module"},
      {"0", kLength, "\"tubes\"", "tubes"},
  };
  for (const Case &c : cases) {
    std::unique_ptr<configuration> cfg;
    const std::string text = Output([&] {
      cfg = ReadConfiguration(Write(TwoModules(c.material, c.length, c.to)));
    });
    EXPECT_EQ(cfg, nullptr) << c.message;
    EXPECT_NE(text.find(c.message), std::string::npos) << text;
  }
  const std::string text = Output([&] {
    EXPECT_EQ(ReadConfiguration(Write("modules: [{class: \"noModule\"}]")),
              nullptr);
    EXPECT_EQ(ReadConfiguration("no such file"), nullptr);
  });
  EXPECT_NE(text.find("noModule"), std::string::npos);
}

TEST_F(InputTest, WritesSeveralConfigurations) {
  std::vector<json::Value> values;
  for (int i = 0; i < 3; i++) {
    auto cfg = ReadConfiguration(DataFile("manip.cfg.hjson"));
    ASSERT_NE(cfg, nullptr);
    cfg->id = 10 + i;
    values.push_back(cfgToJson(*cfg));
    values.back().asObject().set("score", i * 0.5);
  }
  ASSERT_TRUE(writeConfigurations(std::move(values), path_.c_str()));

  std::vector<double> scores;
  const auto cfgs = readConfigurations(path_.c_str(), components.get(),
                                       [&](const json::Reader &reader, int i) {
                                         EXPECT_EQ(i, isize(scores));
                                         scores.push_back(-1);
                                         reader.get("score", &scores.back());
                                       });
  ASSERT_EQ(cfgs.size(), 3u);
  EXPECT_EQ(scores, (std::vector<double>{0, 0.5, 1}));
  for (int i = 0; i < 3; i++) EXPECT_EQ(cfgs[i]->id, 10 + i);
  EXPECT_TRUE(*cfgs[0] == *cfgs[2]);
}

TEST_F(InputTest, ConvertsConfigurationToText) {
  auto cfg = ReadConfiguration(DataFile("hex4.cfg.hjson"));
  ASSERT_NE(cfg, nullptr);
  const std::string text = cfgToText(*cfg);
  EXPECT_EQ(text.find('\n'), std::string::npos);
  auto copy = cfgFromText(text, components.get());
  ASSERT_NE(copy, nullptr);
  EXPECT_TRUE(*copy == *cfg);
  Output([&] {
    EXPECT_EQ(cfgFromText(text.substr(0, text.size() / 2), components.get()),
              nullptr);
  });
}

// An index past the end of the list has always meant the last component.
TEST_F(InputTest, KeepsComponentIndicesPastTheEnd) {
  auto cfg = ReadConfiguration(Write(TwoModules("3", kLength, "1")));
  ASSERT_NE(cfg, nullptr);
  module *tube = cfg->getPrototype(1);
  EXPECT_EQ(tube->getParam(0)->ival, 3u);
  EXPECT_NE(tube->getComponent(0), nullptr);
  auto copy = cfgFromText(cfgToText(*cfg), components.get());
  ASSERT_NE(copy, nullptr);
  EXPECT_EQ(copy->getPrototype(1)->getParam(0)->ival, 3u);
}

TEST_F(InputTest, ReportsMistakesInComponentDatabase) {
  const std::string material =
      "density_kg_per_m3: 1, elasticModulus_Pa: 2, shearModulus_Pa: 3";
  const std::string head = "componentDB: {components: {material: {a: {";
  auto db = parseComponentFile(
      Write(head + material + "}}}, lists: {}, contexts: {}}"));
  ASSERT_NE(db, nullptr);
  ASSERT_EQ(db->numComponents(), 1);
  EXPECT_EQ(db->getComponent(0)->name, "a");

  const std::string text = Output([&] {
    EXPECT_EQ(parseComponentFile(Write(head + "density_kg_per_m3: 1}}}}")),
              nullptr);
    EXPECT_EQ(parseComponentFile(
                  Write("componentDB: {components: {noSuchClass: {a: {}}}}")),
              nullptr);
    EXPECT_EQ(parseComponentFile(Write("a: 1")), nullptr);
  });
  EXPECT_NE(text.find("elasticModulus"), std::string::npos);
  EXPECT_NE(text.find("noSuchClass"), std::string::npos);
}

// A configuration only works with a database that has its components.  Demos
// with modules from plugins have tests of their own.
TEST_F(InputTest, DemoConfigurationsMatchTheirDatabases) {
  const std::pair<const char *, const char *> demos[] = {
      {"p/ss/componentDB", "p/ss/manip"},
      {"p/newDB", "p/dyn4"},
      {"p/newDB", "moonPatrol"},
      {"p/newDB", "moonPatrol8"},
  };
  for (const auto &[database, name] : demos) {
    auto db = parseComponentFile((std::string(database) + ".hjson").c_str());
    ASSERT_NE(db, nullptr) << database;
    EXPECT_NE(readConfigurationFile((std::string(name) + ".cfg.hjson").c_str(),
                                    db.get()),
              nullptr)
        << name;
  }
}

// The input files name all parameters, and the converter for old files has its
// own copy of the names and units.
TEST_F(InputTest, ModulesDescribeTheirParameters) {
  json::Error error;
  const auto table =
      json::parseFile(D2K_MODULES_JSON, json::ParseOptions(), &error);
  ASSERT_TRUE(table) << error.toString();
  int numModules = 0;
  for (const auto &[name, entry] : table->asObject()) {
    std::unique_ptr<module> m;
    Output([&, &name = name] { m.reset(createModuleByName(name.c_str())); });
    if (!m) continue;  // in a plugin
    SCOPED_TRACE(name);
    numModules++;
    const json::Array &params = entry.asObject().find("params")->asArray();
    EXPECT_EQ(m->requiresContext() != 0,
              entry.asObject().find("context")->asBool());
    ASSERT_EQ(isize(params), m->numParams());
    if (m->numParams() == 0) continue;
    const paramSpec *specs = m->getParamSpec();
    ASSERT_NE(specs, nullptr);
    std::set<std::string> names;
    for (int i = 0; i < m->numParams(); i++) {
      ASSERT_NE(specs[i].name, nullptr);
      EXPECT_TRUE(names.insert(specs[i].name).second) << specs[i].name;
      const std::string unit = specs[i].unit;
      EXPECT_TRUE(unit.empty() || json::internal::findUnit(unit)) << unit;
      EXPECT_EQ(params[i].asArray()[0].asString(), specs[i].name);
      EXPECT_EQ(params[i].asArray()[1].asString(),
                specs[i].componentClassName ? "component" : unit)
          << specs[i].name;
    }
    EXPECT_EQ(specs[m->numParams()].name, nullptr);
  }
  EXPECT_EQ(numModules, moduleDBList->numEntries());
}

}  // namespace
