#ifndef INCcontainers_h
#define INCcontainers_h

// Small helpers for std::vector. The order of the elements matters to many
// callers (it affects the results of simulations and of seeded evolution), so
// that these must not change it in other ways than described.

#include <algorithm>
#include <utility>
#include <memory>
#include <vector>

/// the size of a container as an int, for comparisons and arithmetic
template <typename Container>
int isize(const Container &c) {
  return static_cast<int>(c.size());
}

/// returns the index of the first element equal to 'value', or -1
template <typename T, typename U>
int indexOf(const std::vector<T> &v, const U &value) {
  const auto it = std::find(v.begin(), v.end(), value);
  return it == v.end() ? -1 : static_cast<int>(it - v.begin());
}

/// returns the index of the unique_ptr that owns 'value', or -1
template <typename T, typename U>
int indexOf(const std::vector<std::unique_ptr<T>> &v, U *value) {
  const auto it = std::find_if(v.begin(), v.end(),
                               [&](const auto &p) { return p.get() == value; });
  return it == v.end() ? -1 : static_cast<int>(it - v.begin());
}

template <typename T, typename U>
bool contains(const std::vector<T> &v, const U &value) {
  return std::find(v.begin(), v.end(), value) != v.end();
}

/** removes the element at 'index' by moving the last one into its place.
 * Returns the index, or -1 if it was out of range. */
template <typename T>
int removeAt(std::vector<T> &v, int index) {
  if (index < 0 || index >= isize(v)) return -1;
  if (index < isize(v) - 1) v[index] = std::move(v.back());
  v.pop_back();
  return index;
}

/** removes the first element equal to 'value' by moving the last one into its
 * place. Returns its index, or -1 if there was none. */
template <typename T, typename U>
int removeValue(std::vector<T> &v, const U &value) {
  return removeAt(v, indexOf(v, value));
}

/// appends the elements of 'other' that were not in 'v' before
template <typename T, typename U>
void mergeUnique(std::vector<T> &v, const std::vector<U> &other) {
  const auto size = v.size();
  for (const U &value : other) {
    const auto end = v.begin() + size;
    if (std::find(v.begin(), end, value) == end) v.push_back(value);
  }
}

/// removes null pointers and keeps the order of the others
template <typename T>
void removeNull(std::vector<T> &v) {
  v.erase(std::remove(v.begin(), v.end(), nullptr), v.end());
}

/// returns a pointer to the elements, or null if there are none
template <typename T>
const T *dataOrNull(const std::vector<T> &v) {
  return v.empty() ? nullptr : v.data();
}

/// returns pointers to the objects that 'v' owns
template <typename T>
std::vector<T *> rawPointers(const std::vector<std::unique_ptr<T>> &v) {
  std::vector<T *> pointers;
  pointers.reserve(v.size());
  for (const auto &p : v) pointers.push_back(p.get());
  return pointers;
}

#endif /* INCcontainers_h */
