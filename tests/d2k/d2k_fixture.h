#ifndef TESTS_D2K_D2K_FIXTURE_H_
#define TESTS_D2K_D2K_FIXTURE_H_

// Must come first: it keeps the link() function declared by unistd.h from
// hiding the link class.
#include <systemIncs.h>

#include <gtest/gtest.h>

#include <componentDB.h>
#include <configuration.h>
#include <dyno.h>
#include <dynoUser.h>
#include <matrix_matchers.h>
#include <parseCfg.h>
#include <synDB.h>

#include <string>

int initializeEvalDB(void);

// Registers the built-in classes and reads the components used by the demos.
class D2kTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    // some components name files relative to it
    ASSERT_EQ(chdir(D2K_TEST_DATA_DIR), 0);
    static const int initialized = initializeDB(initializeEvalDB);
    ASSERT_TRUE(initialized);
    if (!components) {
      components = parseComponentFile("componentDB");
    }
    ASSERT_NE(components, nullptr);
  }

  static std::string DataFile(const std::string &name) {
    return std::string(D2K_TEST_DATA_DIR "/") + name;
  }

  static std::unique_ptr<configuration> ReadConfiguration(
      const std::string &path) {
    FILE *fp = fopen(path.c_str(), "r");
    if (!fp) {
      ADD_FAILURE() << "can't open " << path;
      return NULL;
    }
    auto cfg = readConfigurationFile(fp, components.get());
    fclose(fp);
    return cfg;
  }

  static std::unique_ptr<componentDB> components;
};

#endif  // TESTS_D2K_D2K_FIXTURE_H_
