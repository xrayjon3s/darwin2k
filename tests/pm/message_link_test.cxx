#include <messageLink.h>
#include <messages.h>

#include <gtest/gtest.h>

#include <thread>

namespace {

// One side has to run while the other one connects.
class MessageLinkTest : public testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(pm.listen("127.0.0.1", 0)); }

  int Connect(messageLink *link) {
    int ok = 0;
    std::thread thread(
        [&] { ok = link->connect("127.0.0.1", pm.port(), 5); });
    const size_t n = pm.peers().size();
    for (int i = 0; i < 50 && pm.peers().size() == n; i++) pm.idle(0.01);
    pm.idle(0.05);
    thread.join();
    return ok;
  }

  messageLink pm{PM_NAME};
};

TEST_F(MessageLinkTest, SendsBothWays) {
  messageLink a("a"), b("b");
  ASSERT_TRUE(Connect(&a));
  ASSERT_TRUE(Connect(&b));
  EXPECT_EQ(pm.peers(), (std::vector<std::string>{"a", "b"}));

  std::string data, from;
  EXPECT_TRUE(b.send(PM_NAME, 3, "from b"));
  ASSERT_TRUE(pm.receive(3, &data, 1, &from));
  EXPECT_EQ(data, "from b");
  EXPECT_EQ(from, "b");

  EXPECT_TRUE(pm.send("a", 4, "for a"));
  ASSERT_TRUE(a.receive(4, &data, 1));
  EXPECT_EQ(data, "for a");
  EXPECT_FALSE(b.receive(4, &data, 0.05));
  EXPECT_FALSE(pm.send("nobody", 4));

  pm.sendToAll(5);
  EXPECT_TRUE(a.receive(5, nullptr, 1));
  EXPECT_TRUE(b.receive(5, nullptr, 1));
}

TEST_F(MessageLinkTest, KeepsMessagesInOrderForEachNumber) {
  messageLink a("a");
  ASSERT_TRUE(Connect(&a));
  for (const char *text : {"1", "2", "3"}) a.send(PM_NAME, 1, text);
  a.send(PM_NAME, 2, "other");
  std::string data;
  ASSERT_TRUE(pm.receive(2, &data, 1));
  EXPECT_EQ(data, "other");
  for (const char *text : {"1", "2", "3"}) {
    ASSERT_TRUE(pm.receive(1, &data, 1));
    EXPECT_EQ(data, text);
  }
}

TEST_F(MessageLinkTest, SendsLongMessages) {
  messageLink a("a");
  ASSERT_TRUE(Connect(&a));
  const std::string text(messageLink::MAX_SIZE, 'x');
  std::thread thread([&] { EXPECT_TRUE(a.send(PM_NAME, 1, text)); });
  std::string data;
  EXPECT_TRUE(pm.receive(1, &data, 5));
  thread.join();
  EXPECT_EQ(data, text);
  EXPECT_FALSE(a.send(PM_NAME, 1, text + "x"));
}

TEST_F(MessageLinkTest, SendsStructures) {
  messageLink a("a");
  ASSERT_TRUE(Connect(&a));
  pmCmdMsg msg = {pmCmdMsg::SET_VAR, 7, 0.5, "minLimit"}, received;
  a.sendStruct(PM_NAME, 1, msg);
  a.send(PM_NAME, 1, "wrong size");
  ASSERT_TRUE(pm.receiveStruct(1, &received, 1));
  EXPECT_EQ(received.ival, 7);
  EXPECT_STREQ(received.str, "minLimit");
  EXPECT_FALSE(pm.receiveStruct(1, &received, 1));
}

TEST_F(MessageLinkTest, NoticesWhenTheOtherSideIsGone) {
  auto a = std::make_unique<messageLink>("a");
  ASSERT_TRUE(Connect(a.get()));
  a->send(PM_NAME, 1, "last words");
  a.reset();
  pm.idle(0.05);
  EXPECT_FALSE(pm.isConnected("a"));
  std::string data;
  EXPECT_TRUE(pm.receive(1, &data));
  EXPECT_EQ(data, "last words");

  messageLink b("b");
  ASSERT_TRUE(Connect(&b));
  pm.close();
  EXPECT_FALSE(b.receive(1, &data, 60));  // does not wait that long
  EXPECT_FALSE(b.isConnected(PM_NAME));
  EXPECT_FALSE(b.send(PM_NAME, 1));
}

TEST_F(MessageLinkTest, RejectsTheSameNameTwice) {
  messageLink a("a"), again("a");
  ASSERT_TRUE(Connect(&a));
  int ok = 1;
  std::thread thread(
      [&] { ok = again.connect("127.0.0.1", pm.port(), 0.5); });
  pm.idle(1);
  thread.join();
  EXPECT_FALSE(ok);
  EXPECT_TRUE(pm.isConnected("a"));
}

TEST_F(MessageLinkTest, GivesUpIfNobodyListens) {
  const int port = pm.port();
  pm.close();
  messageLink a("a");
  EXPECT_FALSE(a.connect("127.0.0.1", port, 0.3));
}

TEST(CfgMessageTest, PacksAndUnpacks) {
  cfgMsgData msg = {}, copy;
  msg.id = 12;
  msg.useMetric[3] = 1;
  msg.text = "{name: x}";
  const std::string data = packCfgMessage(msg);
  ASSERT_TRUE(unpackCfgMessage(data, &copy));
  EXPECT_EQ(copy.id, 12);
  EXPECT_EQ(copy.useMetric[2], 0);
  EXPECT_EQ(copy.useMetric[3], 1);
  EXPECT_EQ(copy.text, msg.text);
  EXPECT_FALSE(unpackCfgMessage("short", &copy));
}

}  // namespace
