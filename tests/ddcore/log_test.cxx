#include <gtest/gtest.h>
#include <images.h>
#include <systemIncs.h>

#include <fstream>
#include <sstream>
#include <string>
#include <thread>

namespace {

using ::testing::internal::CaptureStdout;
using ::testing::internal::GetCapturedStdout;

std::string ReadFile(const std::string &name) {
  std::ifstream file(name, std::ios::binary);
  std::ostringstream text;
  text << file.rdbuf();
  return text.str();
}

TEST(LogTest, PrintsToStdout) {
  CaptureStdout();
  logPrintf("%s %d\n", "answer", 42);
  EXPECT_EQ(GetCapturedStdout(), "answer 42\n");
}

TEST(LogTest, ErrorsAndWarningsSetStatus) {
  CaptureStdout();
  ddStatusFlag = DD_OK;
  logWarning("function");
  EXPECT_EQ(ddStatusFlag, DD_WARNING);
  logError("function");
  EXPECT_EQ(ddStatusFlag, DD_ERROR);
  // a warning does not hide an earlier error
  logWarning("function");
  EXPECT_EQ(ddStatusFlag, DD_ERROR);
  ddStatusFlag = DD_OK;

  const std::string output = GetCapturedStdout();
  EXPECT_NE(output.find("ERROR: function"), std::string::npos);
  EXPECT_NE(output.find("WARNING: function"), std::string::npos);
}

TEST(LogTest, CanAbortOnErrors) {
  EXPECT_DEATH(
      {
        setBombOnError(1);
        logError("function");
      },
      "");
}

TEST(LogTest, CopiesOutputToFile) {
  const std::string name = ::testing::TempDir() + "d2k_log_test.txt";
  CaptureStdout();
  ASSERT_TRUE(openLogFile(name.c_str()));
  logPrintf("%d %s\n", 1, "two");
  closeLogFile();
  logPrintf("after\n");
  EXPECT_EQ(GetCapturedStdout(), "1 two\nafter\n");
  EXPECT_EQ(ReadFile(name), "1 two\n");
  remove(name.c_str());
}

TEST(ImagesTest, WritesHeaderAndPixels) {
  const std::string name = ::testing::TempDir() + "d2k_images_test";
  char pixels[] = "abcdef";
  EXPECT_TRUE(writePGM(3, 2, pixels, name.c_str()));
  EXPECT_EQ(ReadFile(name), "P5\n3 2 255\nabcdef");
  EXPECT_TRUE(writePPM(1, 2, pixels, name.c_str()));
  EXPECT_EQ(ReadFile(name), "P6\n1 2 255\nabcdef");
  remove(name.c_str());
}

TEST(CopyStringTest, CopiesOrReturnsNull) {
  char *copy = copyString("text");
  EXPECT_STREQ(copy, "text");
  delete[] copy;
  EXPECT_EQ(copyString(NULL), nullptr);
}

TEST(LogTest, ThreadsHaveTheirOwnFiles) {
  const std::string name = ::testing::TempDir() + "d2k_thread_log_test.txt";
  ::testing::internal::CaptureStdout();
  std::thread([&] {
    ASSERT_TRUE(openThreadLogFile(name.c_str()));
    logPrintf("thread\n");
    closeLogFile();
  }).join();
  logPrintf("main\n");
  EXPECT_EQ(::testing::internal::GetCapturedStdout(), "main\n");
  std::ifstream file(name);
  std::string line;
  EXPECT_TRUE(std::getline(file, line));
  EXPECT_EQ(line, "thread");
  EXPECT_FALSE(std::getline(file, line));
  remove(name.c_str());
}

}  // namespace
