#include "d2k_fixture.h"

#include <terrain.h>
#include <paramParser.h>

#include <fstream>

namespace {

class TerrainTest : public ::testing::Test {
 protected:
  TerrainTest() {
    generator.nx = 11;
    generator.ny = 6;
    generator.xs = 0.5;
    generator.ys = 1;
    generator.origin = triple(1, 2, 3);
    generator.q = quaternion();
    generator.flatLength = 0;
    generator.flatHeight = 0;
    generator.blendDist = 0;
  }
  terrainGenerator generator;
};

TEST_F(TerrainTest, FlatTerrainCoversArea) {
  const auto p = generator.generateFlatTerrain(0.5);
  ASSERT_NE(p, nullptr);
  ExpectNear(p->pts[0], triple(1, 2, 3.5));
  ExpectNear(p->pts[2], triple(6, 7, 3.5));
}

TEST_F(TerrainTest, SinusoidalTerrain) {
  const auto p = generator.generateSinusoidalTerrain(1, 0.2, 0, 2, 0.1, 0.5, 0);
  ASSERT_NE(p, nullptr);
  EXPECT_EQ(isize(p->pts), 66);
  EXPECT_EQ(isize(p->faces), 100);
  // y = 0 is blended with the flat part
  for (int i = 11; i < isize(p->pts); i++) {
    const triple x = p->pts[i] - generator.origin;
    EXPECT_NEAR(x(2), 0.2 * sin(x(0)) + 0.1 * sin(x(1) / 2 + 0.5), 1e-9);
  }
}

TEST_F(TerrainTest, RockHasGivenSize) {
  const triple size(1, 2, 3), center(4, 5, 6);
  const auto p = generator.generateRock(0, size, center);
  ASSERT_NE(p, nullptr);
  triple low = p->pts[0], high = p->pts[0];
  for (int i = 0; i < isize(p->pts); i++) {
    for (int k = 0; k < 3; k++) {
      low(k) = std::min(low(k), p->pts[i](k));
      high(k) = std::max(high(k), p->pts[i](k));
    }
  }
  ExpectNear(high - low, size, 1e-9);
  ExpectNear(0.5 * (high + low), center + generator.origin, 1e-9);
}

TEST_F(TerrainTest, SeededRocksAreReproducible) {
  const auto a = generator.createRocksFromDistribution(
      terrainGenerator::COVERAGE_10, 0.3, 1.5, 7);
  const auto b = generator.createRocksFromDistribution(
      terrainGenerator::COVERAGE_10, 0.3, 1.5, 7);
  ASSERT_GT(isize(a), 0);
  ASSERT_EQ(isize(a), isize(b));
  for (int i = 0; i < isize(a); i++) {
    ASSERT_EQ(isize(a[i]->pts), isize(b[i]->pts));
    ExpectNear(a[i]->pts[0], b[i]->pts[0], 0);
  }
}

TEST(TerrainMaterialTest, ReadsType) {
  const std::string name = testing::TempDir() + "d2k_material.hjson";
  std::ofstream(name) << "rock: {materialType: \"ROCK\"}\nother: {}\n";
  paramParser parser;
  ASSERT_TRUE(parser.parseFile(name.c_str()));
  terrainMaterial rock, other;
  ASSERT_TRUE(parser.pushContext("rock"));
  EXPECT_TRUE(rock.readParams(&parser));
  parser.popContext();
  ASSERT_TRUE(parser.pushContext("other"));
  EXPECT_TRUE(other.readParams(&parser));
  parser.popContext();
  EXPECT_EQ(rock.materialType, terrainMaterial::ROCK);
  EXPECT_EQ(other.materialType, terrainMaterial::SOIL);
  remove(name.c_str());
}

}  // namespace
