#include <logBuffer.h>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <log.h>

using testing::ElementsAre;

namespace viewer {
namespace {

TEST(LogBufferTest, SplitsTextIntoLines) {
  LogBuffer log;
  log.append("one\ntwo\n");
  EXPECT_THAT(log.lines(), ElementsAre("one", "two"));
}

TEST(LogBufferTest, JoinsPartsOfALine) {
  LogBuffer log;
  log.append("read ");
  log.append("metric");
  log.append(" 1\nnext");
  EXPECT_THAT(log.lines(), ElementsAre("read metric 1", "next"));
}

TEST(LogBufferTest, KeepsEmptyLines) {
  LogBuffer log;
  log.append("a\n\nb\n");
  log.append("\n");
  EXPECT_THAT(log.lines(), ElementsAre("a", "", "b", ""));
}

TEST(LogBufferTest, DropsOldestLines) {
  LogBuffer log(2);
  log.append("1\n2\n3\n");
  EXPECT_THAT(log.lines(), ElementsAre("2", "3"));
}

TEST(LogBufferTest, ClearInTheMiddleOfALine) {
  LogBuffer log;
  log.append("abc");
  log.clear();
  log.append("def\n");
  EXPECT_THAT(log.lines(), ElementsAre("def"));
}

TEST(SharedLogTest, ReceivesLogPrintf) {
  sharedLog().clear();
  logPrintf("mass: %.1f\n", 2.5);
  EXPECT_THAT(sharedLog().lines(), ElementsAre("mass: 2.5"));
}

}  // namespace
}  // namespace viewer
