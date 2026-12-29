#include <gtest/gtest.h>

#include <memory>
#include <containers.h>
#include <ptrList.h>

#include <vector>

namespace {

int values[8];

std::vector<int> Contents(const ptrList &list) {
  std::vector<int> result;
  for (int i = 0; i < list.n; i++) result.push_back((int *)list(i) - values);
  return result;
}

ptrList MakeList(const std::vector<int> &indices) {
  ptrList list;
  for (int i : indices) list.addPtr(values + i);
  return list;
}

using Ints = std::vector<int>;

TEST(PtrListTest, AddsToEndAndGrows) {
  ptrList list;
  for (int i = 0; i < 8; i++) EXPECT_EQ(list.addPtr(values + i), i);
  EXPECT_EQ(Contents(list), Ints({0, 1, 2, 3, 4, 5, 6, 7}));
  EXPECT_EQ(list.last(), values + 7);
  list.clear();
  EXPECT_EQ(list.n, 0);
}

TEST(PtrListTest, RemovalMovesLastEntryIntoHole) {
  ptrList list = MakeList({0, 1, 2, 3});
  EXPECT_EQ(list.removePtr(values + 1), 1);
  EXPECT_EQ(Contents(list), Ints({0, 3, 2}));
  EXPECT_EQ(list.removePtr(0), 0);
  EXPECT_EQ(Contents(list), Ints({2, 3}));
  EXPECT_EQ(list.removePtr(values + 7), -1);
  EXPECT_EQ(list.removePtr(5), -1);
  EXPECT_EQ(Contents(list), Ints({2, 3}));
}

TEST(PtrListTest, FindsEntries) {
  const ptrList list = MakeList({4, 5, 4});
  EXPECT_EQ(list.getIndex(values + 4), 0);
  EXPECT_EQ(list.getIndex(values + 6), -1);
  EXPECT_TRUE(list.isPresent(values + 5));
  EXPECT_FALSE(list.isPresent(values + 6));
}

TEST(PtrListTest, StoresIntegers) {
  ptrList list;
  list.addInt(7);
  list.addInt(-3);
  EXPECT_EQ(list.getInt(0), 7);
  EXPECT_EQ(list.getInt(1), -3);
  EXPECT_EQ(list.getIndex(-3), 1);
  EXPECT_FALSE(list.isPresent(3));
}

TEST(PtrListTest, CopiesAreIndependent) {
  ptrList list = MakeList({1, 2}), copy(list), assigned = MakeList({3, 4, 5});
  assigned = list;
  list.addPtr(values);
  EXPECT_EQ(Contents(copy), Ints({1, 2}));
  EXPECT_EQ(Contents(assigned), Ints({1, 2}));
}

TEST(PtrListTest, MergeSkipsEntriesAlreadyPresent) {
  ptrList list = MakeList({1, 2});
  const ptrList other = MakeList({2, 3, 3});
  list.merge(&other);
  // duplicates within the other list are kept
  EXPECT_EQ(Contents(list), Ints({1, 2, 3, 3}));
}

int CompareAddresses(const void *a, const void *b) {
  return *(int *const *)a < *(int *const *)b ? -1 : 1;
}

TEST(PtrListTest, SortsAllOrPart) {
  ptrList list = MakeList({5, 3, 4, 1});
  list.sort(1, 2, CompareAddresses);
  EXPECT_EQ(Contents(list), Ints({5, 3, 4, 1}));
  list.sort(CompareAddresses);
  EXPECT_EQ(Contents(list), Ints({1, 3, 4, 5}));
}

TEST(PtrListTest, RemovesNullPointersInOrder) {
  ptrList list = MakeList({1, 2, 3, 4});
  EXPECT_FALSE(list.removeNullPointers());
  list(0) = NULL;
  list(2) = NULL;
  EXPECT_TRUE(list.removeNullPointers());
  EXPECT_EQ(Contents(list), Ints({2, 4}));
}

TEST(CptrListTest, SharesBehaviorOfPtrList) {
  cptrList list;
  for (int i = 0; i < 4; i++) list.addPtr(values + i);
  EXPECT_EQ(list.removePtr(values), 0);
  EXPECT_EQ(list(0), values + 3);
  EXPECT_EQ(list.n, 3);
  EXPECT_TRUE(list.isPresent(values + 2));
  cptrList copy(list);
  copy.merge(&list);
  EXPECT_EQ(copy.n, 3);
}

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
