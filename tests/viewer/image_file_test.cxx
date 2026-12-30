#include <imageFile.h>

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace viewer {
namespace {

TEST(ImageFilename, FramesAreNumberedWithFiveDigits) {
  EXPECT_EQ(frameFilename("evalAnim", 12), "evalAnim00012.ppm");
  EXPECT_EQ(frameFilename("dir/a", 123456), "dir/a123456.ppm");
}

TEST(ImageFilename, AddsExtensionOnce) {
  EXPECT_EQ(imageFilename("cfg"), "cfg.ppm");
  EXPECT_EQ(imageFilename("cfg.ppm"), "cfg.ppm");
  EXPECT_EQ(imageFilename("best8.l0"), "best8.l0.ppm");
}

TEST(ImageFilename, DepthImageIsPgm) {
  EXPECT_EQ(depthFilename("cfg.ppm"), "cfg.pgm");
}

std::string flipped(const std::string &text, int rowSize) {
  std::vector<char> pixels(text.begin(), text.end());
  flipRows(&pixels, rowSize);
  return std::string(pixels.begin(), pixels.end());
}

TEST(FlipRows, ReversesOrderOfRows) {
  EXPECT_EQ(flipped("aabbcc", 2), "ccbbaa");
  EXPECT_EQ(flipped("aabb", 2), "bbaa");
  EXPECT_EQ(flipped("abc", 3), "abc");
}

}  // namespace
}  // namespace viewer
