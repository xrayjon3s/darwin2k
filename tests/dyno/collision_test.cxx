#include "dyno_fixture.h"

#include <intersect.h>
#include <patch.h>

namespace {

// The parameter selects Featherstone's algorithm.
class ContactTest : public DynoTest,
                    public ::testing::WithParamInterface<bool> {
 protected:
  ContactTest()
      : contactor(ds->addObject(std::make_unique<dynoContactor>())),
        ground(
            createBlock(triple(20, 20, 1), triple(-10, -10, -1), 1, G_BLUE1)),
        algorithm_(GetParam(), GetParam()) {
    EXPECT_TRUE(ground->process());
  }

  // Adds a cube of edge length 0.2 whose lowest point is at 'height'.
  mechanism *AddCube(double x, double height) {
    mechanism *m = AddBlock(triple(0.2, 0.2, 0.2), triple(x, 0, 0),
                            mechanism::FREE_BASE, quaternion(), 100);
    triple position = m->root->x;
    position(2) = height + 0.1;
    m->root->x = position;
    m->setPoseFromJoints();
    return m;
  }

  void AddTiltedGravity(double angle) {
    ds->addObject(std::make_unique<uniformField>(
        kGravity * triple(sin(angle), 0, -cos(angle))));
  }

  dynoContactor *contactor;
  std::unique_ptr<mpoly> ground;

 private:
  ScopedAlgorithm algorithm_;
};

TEST_P(ContactTest, CubeRestsOnGround) {
  mechanism *m = AddCube(0, 0);
  contactor->addFixedObject(std::move(ground), 1, 1);
  contactor->addLink(m->root, dynoContactor::POINT, 0.5, 0.5);
  AddGravity();
  const triple x = m->root->x;
  Simulate(0.3);
  ExpectNear(m->root->x, x, 6e-3);
  EXPECT_LT(abs(m->root->v), 2e-2);
  EXPECT_GT(contactor->numContacts(), 0);
}

TEST_P(ContactTest, CubeFallsUntilItHitsGround) {
  mechanism *m = AddCube(0, 0.5);
  contactor->addFixedObject(std::move(ground), 1, 1);
  contactor->addLink(m->root, dynoContactor::POINT, 0.5, 0.5);
  AddGravity();
  Simulate(0.3);
  EXPECT_NEAR(m->root->v(2), -kGravity * 0.3, 1e-6);
  EXPECT_EQ(contactor->numContacts(), 0);
  Simulate(0.3);
  EXPECT_NEAR(m->root->x(2), 0.1, 6e-3);
}

TEST_P(ContactTest, FrictionLimitsSliding) {
  const double angle = 0.4;
  mechanism *slow = AddCube(-1, 0), *fast = AddCube(1, 0);
  contactor->addFixedObject(std::move(ground), 1, 1);
  contactor->addLink(slow->root, dynoContactor::POINT, 0.2, 0.2);
  contactor->addLink(fast->root, dynoContactor::FRICTIONLESS, 0, 0);
  AddTiltedGravity(angle);
  Simulate(0.2);
  EXPECT_NEAR(fast->root->v(0), 0.2 * kGravity * sin(angle), 1e-2);
  // The cube leaves the ground for short times as penetration is corrected, so
  // that friction is a bit smaller than expected.
  EXPECT_NEAR(slow->root->v(0),
              0.2 * kGravity * (sin(angle) - 0.2 * cos(angle)), 8e-2);
}

int CountCalls(void *data, cdObjectIntersection *) {
  ++*(int *)data;
  return 1;
}

TEST_P(ContactTest, ReportsAllDetectedCollisions) {
  int calls[3] = {0, 0, 0};
  contactor->addFixedObject(std::move(ground), 1, 1);
  for (int i = 0; i < 3; i++) {
    mechanism *m = AddCube(i, i == 1 ? 1 : -0.05);
    contactor->addLink(
        m->root, i == 0 ? dynoContactor::DETECT_ONLY : dynoContactor::USER, 0,
        0, DYNO_COMPUTE_OBSTACLE_CONTACTS, NULL, CountCalls, &calls[i]);
  }
  int violated = 0;
  EXPECT_TRUE(contactor->update(violated, 0));
  EXPECT_EQ(calls[0], 1);
  EXPECT_EQ(calls[1], 0);
  EXPECT_EQ(calls[2], 1);
}

// A contact that is too deep makes the solver retry with a smaller step.
TEST_P(ContactTest, UpdateAfterViolation) {
  mechanism *shallow = AddCube(-1, -1e-3), *deep = AddCube(1, 0);
  contactor->addFixedObject(std::move(ground), 1, 1);
  contactor->addLink(shallow->root, dynoContactor::POINT, 1, 1);
  contactor->addLink(deep->root, dynoContactor::POINT, 1, 1);
  contactor->checkViolations = 1;
  deep->root->x(2) = 0.05;
  int violated = 0;
  EXPECT_TRUE(contactor->update(violated, 1));
  EXPECT_EQ(violated, -1);
  deep->root->x(2) = 0.5;
  EXPECT_TRUE(contactor->update(violated, 1));
  EXPECT_EQ(violated, 0);
  EXPECT_GT(contactor->numContacts(), 0);
}

TEST_P(ContactTest, RemovedLinkHasNoContacts) {
  mechanism *m = AddCube(0, -1e-3);
  contactor->addFixedObject(std::move(ground), 1, 1);
  contactor->addLink(m->root, dynoContactor::COMPLIANT, 1, 1);
  int violated = 0;
  EXPECT_TRUE(contactor->update(violated, 0));
  EXPECT_GT(contactor->numContacts(), 0);
  EXPECT_GT(isize(ds->objects), 1);
  EXPECT_TRUE(contactor->removeLink(m->root));
  EXPECT_EQ(contactor->numContacts(), 0);
  EXPECT_EQ(isize(ds->objects), 1);
}

TEST_P(ContactTest, DetectorChecksPairsOfLinks) {
  mechanism *a = AddCube(0, 0), *b = AddCube(0.1, 0.1), *c = AddCube(3, 0);
  dynoCollisionDetector detector;
  detector.checkMultiLink = 1;
  for (mechanism *m : {a, b, c}) {
    ASSERT_TRUE(detector.addLinkModel(m->root, DYNO_CHECK_LINK_COLLISIONS));
  }
  EXPECT_GT(detector.checkCollisions(), 0);
  b->root->x(0) = 1;
  EXPECT_EQ(detector.checkCollisions(), 0);
  for (mechanism *m : {a, b, c}) {
    detector.removeObject(m->root->cdb);
    delete m->root->cdb;
    m->root->cdb = NULL;
  }
}

// The triangle may be in any plane and have either orientation.
TEST(TriangleTest, PointIsInside) {
  const triple a(0.1, 0.2, 0.3), b(1.3, 0.4, 0.1), c(0.5, 1.6, 0.9);
  for (bool flip : {false, true}) {
    for (int axis = 0; axis < 3; axis++) {
      auto turn = [&](const triple &p) {
        return triple(p(axis), p((axis + 1) % 3), p((axis + 2) % 3));
      };
      iTri t(turn(a), turn(flip ? c : b), turn(flip ? b : c));
      t.projectPoints();
      // p = a + u * (b - a) + v * (c - a)
      for (double u = -0.45; u < 1.5; u += 0.1) {
        for (double v = -0.42; v < 1.5; v += 0.1) {
          const bool inside = u > 0 && v > 0 && u + v < 1;
          EXPECT_EQ(t.isInside(turn(a + u * (b - a) + v * (c - a))), inside)
              << "u = " << u << " v = " << v << " axis = " << axis;
        }
      }
      EXPECT_TRUE(t.isInside(turn(a)));
    }
  }
}

TEST_P(ContactTest, ObjectContainsPoint) {
  mechanism *m = AddCube(3, 0);
  m->setPoseFromJoints(quaternion(cos(0.4), sin(0.4), 0, 0), triple(1, 2, 3));
  dynoCollisionDetector detector;
  ASSERT_TRUE(detector.addLinkModel(m->root, DYNO_CHECK_LINK_COLLISIONS));
  cdBody *body = m->root->cdb;
  for (double x : {-0.11, -0.09, 0.0, 0.09, 0.11}) {
    for (double z : {-0.11, -0.09, 0.0, 0.09, 0.11}) {
      const bool inside = fabs(x) < 0.1 && fabs(z) < 0.1;
      const triple p = m->root->T(m->root->com + triple(x, 0.05, z));
      EXPECT_EQ(body->contains(p), inside) << x << " " << z;
    }
  }
  EXPECT_FALSE(body->contains(triple(30, 0, 0)));
  detector.removeObject(body);
  delete body;
  m->root->cdb = NULL;
}

// The far corners of large triangles do not count for the depth, although they
// are behind the plane of a side of the cube.
TEST_P(ContactTest, DepthInDip) {
  // two planes that rise from the line x = 0 with a slope of 0.25
  FILE *fp = tmpfile();
  fprintf(fp, "1 0 1 1 0 1");
  rewind(fp);
  std::unique_ptr<mpoly> dip(daReadElevationMap(fp, 3, 2, 4, 4, -4, -2));
  fclose(fp);
  mechanism *m = AddCube(0, 0);
  contactor->addFixedObject(std::move(dip), 1, 1);
  contactor->addLink(m->root, dynoContactor::COMPLIANT, 1, 1);
  int numContacts = 0;
  for (int turn = 0; turn < 90; turn += 10) {
    for (int tilt = -40; tilt <= 40; tilt += 5) {
      const double a = turn * M_PI / 360, b = tilt * M_PI / 360;
      m->setPoseFromJoints(
          quaternion(cos(a), 0, 0, sin(a)) * quaternion(cos(b), 0, sin(b), 0),
          triple(0));
      double lowest = 1e9;
      for (double x : {-0.1, 0.1}) {
        for (double y : {-0.1, 0.1}) {
          for (double z : {-0.1, 0.1}) {
            const triple corner = m->root->com + triple(x, y, z);
            lowest = std::min(lowest, m->root->T(corner)(2));
          }
        }
      }
      // the lowest corner is a bit below the line
      m->root->x += triple(0, 0, -5e-3 - lowest);
      int violated = 0;
      EXPECT_TRUE(contactor->update(violated, 0));
      for (int i = 0; i < contactor->numContacts(); i++) {
        EXPECT_LT(contactor->getContact(i)->depth, 0.1)
            << "turn " << turn << " tilt " << tilt;
        numContacts++;
      }
    }
  }
  EXPECT_GT(numContacts, 100);
}

// Patches made of the corners of a 1 x 2 rectangle, on triangles of the terrain
// that face in different directions.
class PatchTest : public ::testing::Test {
 protected:
  contactPatch MakePatch(const triple &origin, const triple &normal) {
    const triple a = normalize(normal ^ triple(0.3, 1, 0.2)), b = normal ^ a;
    terrain_.push_back(std::make_unique<iTri>(triple(0), a, b));
    std::vector<intersection *> points;
    for (const triple &p :
         {triple(0, 0, 0), triple(1, 0, 0), triple(1, 2, 0), triple(0, 2, 0)}) {
      points_.push_back(std::make_unique<intersection>(
          origin + p, nullptr, nullptr, 0, &link_, terrain_.back().get()));
      points.push_back(points_.back().get());
    }
    contactPatch patch(0, &points, 0);
    patch.computeCentroid();
    return patch;
  }

  iTri link_{triple(0, 0, 0), triple(1, 0, 0), triple(0, 1, 0)};
  std::vector<std::unique_ptr<iTri>> terrain_;
  std::vector<std::unique_ptr<intersection>> points_;
};

TEST_F(PatchTest, CentroidIsAverageOfOutline) {
  const contactPatch patch = MakePatch(triple(5, 6, 7), triple(0, 0, 1));
  ExpectNear(patch.pt, triple(5.5, 7, 7), 1e-12);
  ExpectNear(patch.n, triple(0, 0, 1), 1e-12);
  EXPECT_NEAR(patch.area, 6, 1e-12);
}

TEST_F(PatchTest, MergedPatchesHaveEqualWeights) {
  const triple normals[] = {normalize(triple(1, 0, 3)),
                            normalize(triple(0, 1, 3)),
                            normalize(triple(-1, -1, 3))};
  contactPatch merged = MakePatch(triple(0, 0, 0), normals[0]);
  contactPatch second = MakePatch(triple(3, 0, 0), normals[1]);
  contactPatch third = MakePatch(triple(0, 6, 0), normals[2]);
  merged.centroidMerge(&second);
  merged.centroidMerge(&third);
  ExpectNear(merged.pt, triple(1.5, 3, 0), 1e-12);
  ExpectNear(normalize(merged.n),
             normalize(normals[0] + normals[1] + normals[2]), 1e-12);
}

INSTANTIATE_TEST_SUITE_P(Algorithms, ContactTest, ::testing::Bool(),
                         [](const ::testing::TestParamInfo<bool> &info) {
                           return info.param ? "Featherstone" : "MassMatrix";
                         });

}  // namespace
