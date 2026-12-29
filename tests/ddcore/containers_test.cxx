#include <containers.h>
#include <gtest/gtest.h>
#include <synObject.h>

#include <memory>
#include <vector>

namespace {

TEST(ContainersTest, RemovalMovesLastElementIntoHole) {
  std::vector<int> v = {1, 2, 3, 2, 4};
  EXPECT_EQ(removeValue(v, 2), 1);
  EXPECT_EQ(v, (std::vector<int>{1, 4, 3, 2}));
  EXPECT_EQ(removeValue(v, 5), -1);
  EXPECT_EQ(removeAt(v, 3), 3);
  EXPECT_EQ(removeAt(v, 3), -1);
  EXPECT_EQ(removeAt(v, -1), -1);
  EXPECT_EQ(v, (std::vector<int>{1, 4, 3}));
}

TEST(ContainersTest, RemovesMoveOnlyElements) {
  std::vector<std::unique_ptr<int>> v;
  for (int i = 0; i < 3; i++) v.push_back(std::make_unique<int>(i));
  EXPECT_EQ(removeAt(v, 0), 0);
  EXPECT_EQ(*v[0], 2);
  EXPECT_EQ(removeAt(v, 1), 1);
  EXPECT_EQ(isize(v), 1);
}

TEST(ContainersTest, FindsElements) {
  const std::vector<int> v = {5, 6, 6};
  EXPECT_EQ(indexOf(v, 6), 1);
  EXPECT_EQ(indexOf(v, 7), -1);
  EXPECT_TRUE(contains(v, 5));
  EXPECT_FALSE(contains(v, 7));
}

TEST(ContainersTest, MergeComparesWithPreviousElements) {
  std::vector<int> v = {1, 2};
  mergeUnique(v, std::vector<int>{2, 3, 3, 1});
  EXPECT_EQ(v, (std::vector<int>{1, 2, 3, 3}));
}

TEST(ContainersTest, RemovesNullPointersInOrder) {
  int a = 0, b = 0;
  std::vector<int *> v = {NULL, &a, NULL, NULL, &b};
  removeNull(v);
  EXPECT_EQ(v, (std::vector<int *>{&a, &b}));
}

class Key : public synObject {
 public:
  MAKE_COVER_FUNCTIONS(Key);
  DECLARE_PARENT_CLASS(synObject);
};
DEFINE_CLASS_ID(Key);

class DerivedKey : public Key {
 public:
  MAKE_COVER_FUNCTIONS(DerivedKey);
  DECLARE_PARENT_CLASS(Key);
};
DEFINE_CLASS_ID(DerivedKey);

TEST(SynObjectTest, KnowsItsClass) {
  Key key;
  DerivedKey derived;
  synObject *object = &derived;
  EXPECT_STREQ(object->className(), "DerivedKey");
  EXPECT_TRUE(IS_OF_TYPE(object, DerivedKey, 0));
  EXPECT_TRUE(IS_OF_TYPE(object, Key, 1));
  EXPECT_FALSE(IS_OF_TYPE(object, Key, 0));
  object = &key;
  EXPECT_FALSE(IS_OF_TYPE(object, DerivedKey, 1));
}

TEST(SynObjectTest, CopiesThroughBaseClass) {
  DerivedKey derived;
  derived.objectID = 12;
  synObject *copy = derived.copy();
  EXPECT_STREQ(copy->className(), "DerivedKey");
  EXPECT_EQ(copy->objectID, 12);
  delete copy;
}

}  // namespace
