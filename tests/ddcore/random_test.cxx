#include <ddRandom.h>

#include <gtest/gtest.h>
#include <stdlib.h>

#include <thread>

namespace {

TEST(RandomTest, SameSequenceAsLrand48) {
  for (long seed : {0L, 7L, 123456789L, -3L}) {
    srand48(seed);
    seedRandom(seed);
    for (int i = 0; i < 20; i++) {
      EXPECT_EQ(randomInteger(), lrand48());
      EXPECT_EQ(randomDouble(), drand48());
    }
  }
}

TEST(RandomTest, ThreadsHaveTheirOwnSequences) {
  seedRandom(1);
  const long first = randomInteger(), second = randomInteger();
  seedRandom(1);
  EXPECT_EQ(randomInteger(), first);
  std::thread([] {
    seedRandom(2);
    randomInteger();
  }).join();
  EXPECT_EQ(randomInteger(), second);
}

}  // namespace
