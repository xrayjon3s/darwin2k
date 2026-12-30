#ifndef TESTS_DYNO_DYNO_FIXTURE_H_
#define TESTS_DYNO_DYNO_FIXTURE_H_

// Must come first: it keeps the link() function declared by unistd.h from
// hiding the link class.
#include <systemIncs.h>

#include <gtest/gtest.h>

#include <dynoAux.h>
#include <dynoUser.h>
#include <matrix_matchers.h>

#include <algorithm>
#include <vector>

const double kGravity = 9.8;

inline quaternion AxisAngle(const triple &axis, double angle) {
  return quaternion(cos(angle / 2), sin(angle / 2) * normalize(axis));
}

// Selects the articulated body algorithm (Featherstone's) or the one based on
// the mass matrix for as long as the object exists.
class ScopedAlgorithm {
 public:
  ScopedAlgorithm(bool featherstone, bool constraints)
      : old_dynamics_(useFeatherstone),
        old_constraints_(useFeatherstoneConstraints) {
    useFeatherstone = featherstone;
    useFeatherstoneConstraints = constraints;
  }
  ~ScopedAlgorithm() {
    useFeatherstone = old_dynamics_;
    useFeatherstoneConstraints = old_constraints_;
  }

 private:
  const int old_dynamics_, old_constraints_;
};

// A dynamicSystem, with helpers to build mechanisms. The system deletes
// everything that was added to it.
class DynoTest : public ::testing::Test {
 protected:
  DynoTest() : ds(new dynamicSystem) {}

  // Adds a block with its center of mass at 'position'.
  mechanism *AddBlock(const triple &size, const triple &position,
                      mechanism::baseMotionType base = mechanism::FREE_BASE,
                      const quaternion &q = quaternion(), double density = 1) {
    auto as = std::make_unique<assembly>();
    part *p = as->addPart(createBlockPart(size, density, G_BLUE1));
    as->root = p;
    return AddAssembly(std::move(as), base, q, position);
  }

  mechanism *AddAssembly(std::unique_ptr<assembly> as,
                         mechanism::baseMotionType base,
                         const quaternion &q = quaternion(),
                         const triple &position = triple(0, 0, 0)) {
    std::unique_ptr<mechanism> owned =
        assembly::connectParts(std::move(as), base, SO_ERRORS);
    EXPECT_NE(owned, nullptr);
    mechanism *m = owned.get();
    m->setPoseFromJoints(q, position);
    EXPECT_TRUE(ds->addMechanism(std::move(owned)));
    return m;
  }

  // An arm of elbow joints, which bends in several planes.
  static std::unique_ptr<assembly> MakeArm(int joints, double length = 0.3) {
    std::unique_ptr<assembly> arm;
    for (int i = 0; i < joints; i++) {
      auto elbow =
          makeElbowJoint(NULL, 0.1, 0.1, length, 1000, G_BLUE1, G_BLUE2);
      if (!arm) {
        arm = std::move(elbow);
      } else {
        EXPECT_TRUE(connectAssemblies(arm.get(), 1, std::move(elbow), 0,
                                      90 * (i % 2), 0));
      }
    }
    return arm;
  }

  void AddGravity() {
    EXPECT_TRUE(
        ds->addObject(std::make_unique<uniformField>(triple(0, 0, -kGravity))));
  }

  // Sets the error allowed per step.
  void SetTolerance(double tolerance) {
    if (!ds->getSolver()) ds->stepForward(1e-9);
    ds->getSolver()->tol = tolerance;
  }

  void Simulate(double duration, double dt = 0.01) {
    const double end = ds->currentTime() + duration;
    int steps = 0;
    while (ds->currentTime() < end - 1e-9) {
      int error = 0;
      ds->stepForward(std::min(dt, end - ds->currentTime()), &error);
      ASSERT_FALSE(error);
      ASSERT_LT(++steps, 100000);
    }
  }

  static triple AngularMomentumAboutCenter(const link *l) {
    const matrix r(l->Q);
    return r * (l->Ibody * (transpose(r) * l->omega));
  }

  static double KineticEnergy(const mechanism *m) {
    double sum = 0;
    for (int i = 0; i < m->numLinks(); i++) {
      const link *l = m->getLink(i);
      sum += 0.5 * l->mass * (l->v * l->v) +
             0.5 * (l->omega * AngularMomentumAboutCenter(l));
    }
    return sum;
  }

  static double PotentialEnergy(const mechanism *m) {
    double sum = 0;
    for (int i = 0; i < m->numLinks(); i++) {
      sum += m->getLink(i)->mass * kGravity * m->getLink(i)->x(2);
    }
    return sum;
  }

  // about the origin
  static triple AngularMomentum(const mechanism *m) {
    triple sum(0, 0, 0);
    for (int i = 0; i < m->numLinks(); i++) {
      const link *l = m->getLink(i);
      sum += AngularMomentumAboutCenter(l) + l->mass * (l->x ^ l->v);
    }
    return sum;
  }

  static triple LinearMomentum(const mechanism *m) {
    triple sum(0, 0, 0);
    for (int i = 0; i < m->numLinks(); i++) {
      sum += m->getLink(i)->mass * m->getLink(i)->v;
    }
    return sum;
  }

  std::unique_ptr<dynamicSystem> ds;
};

#endif  // TESTS_DYNO_DYNO_FIXTURE_H_
