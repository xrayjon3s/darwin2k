#define D2K_INTERNAL
#include <systemIncs.h>
#include <ddRandom.h>
#include <dynoGlobals.h>
#include <dynoUser.h>
#include <dynoAux.h>
#if USE_DISPLAY
#include <dynoDisp.h>
#endif
#include <paramParser.h>

paramParser parser;
dynamicSystem *ds;
quaternion initQ;
triple initPos;
int testSize = 2;
mechanism::baseMotionType baseType = mechanism::FIXED_BASE;
double dryFriction = -1;
double viscousFriction = -1;
double inertia = -1;
int lockJoint = -1;
dynoTimer *timer = NULL;
dynoContactor *dc = NULL;
int dcAddLinks = 0;
int readObstacles = 0;
int useRolling = 0;
int contactVerboseLevel = 0;
int computeConnectionForces = 0;
;
int armLength = 5;
triple linkSize(0.05, 0.05, 0.15);

joint *g_jt1;
joint *g_jt2;

void setInertia(mechanism *m) {
  int j, k, sum;

  sum = 0;
  for (j = 0; j < m->numJoints(); j++) {
    joint *jt = m->getJoint(j);

    for (k = 0; k < jt->dim(); k++, sum++) {
      jt->viscousFriction(k) = viscousFriction;
      jt->dryFriction(k) = dryFriction;
      jt->inertia(k) = inertia;
#if 0
      if (sum == lockJoint) {
	jt->setLock(k, 1);
      }
#endif
    }
  }
}

void setLock(mechanism *m) {
  int j, k, sum;

  sum = 0;
  for (j = 0; j < m->numJoints(); j++) {
    joint *jt = m->getJoint(j);

    for (k = 0; k < jt->dim(); k++, sum++) {
      if (sum == lockJoint) {
        jt->setLock(k, 1);
      }
    }
  }
}

void setJointAngles(mechanism *m) {
  int j, k, sum;

  sum = 0;
  for (j = 0; j < m->numJoints(); j++) {
    joint *jt = m->getJoint(j);

    for (k = 0; k < jt->dim(); k++, sum++) {
      if (jt->limits[k]) {
        jt->pos(k) = (jt->min(k) + jt->max(k)) / 2;
      }
    }
  }
}

int test0(void) {
  mechanism *m = NULL;
  std::unique_ptr<assembly> as;

  as = std::make_unique<assembly>();
  double foo;
  part *p =
      as->addPart(createSpherePart(0.5, 2700, 16, 16, foo, G_BLUE2, G_BLUE1));
  as->root = p;
  if (auto owned = assembly::connectParts(std::move(as), baseType, SO_DEBUG)) {
    m = owned.get();
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    m->verboseLevel = mechVerboseLevel;
    setInertia(m);
    if (computeConnectionForces) m->recordLinkForces = 1;
    return ds->addMechanism(std::move(owned));
  }

  return 0;
}

int test1(void) {
  std::unique_ptr<assembly> as;
  mechanism *m;
  double foo;

  as = makeElbowJoint(NULL, linkSize(0), linkSize(1), linkSize(2), 2700,
                      G_BLUE1, G_BLUE2);
  auto as2 = std::make_unique<assembly>();
  part *p =
      as2->addPart(createSpherePart(0.5, 2700, 16, 16, foo, G_BLUE2, G_BLUE1));
  as2->root = p;
  as2->connectors.push_back(p->getConnector(0));

  connectAssemblies(as.get(), 1, std::move(as2), 0);

  if (auto owned = assembly::connectParts(std::move(as), baseType, SO_DEBUG)) {
    m = owned.get();
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    setInertia(m);
    if (computeConnectionForces) m->recordLinkForces = 1;
    return ds->addMechanism(std::move(owned));
  }

  return 0;
}

int test2(void) {
  std::unique_ptr<assembly> as;
  mechanism *m;
  int i;

  as = makeTelescopingTube(NULL, 1, 1, 1, 0.1, 0.005, 8, 8, 2700, G_BLUE2,
                           G_YELLOW2, G_BLUE1);
  /*
  as = makeTelescopingBeam(NULL, 1, 1, 0.1, 0.005, 0.1, 0.005, 2700,
                           G_YELLOW1, G_YELLOW2);
  */
  if (auto owned = assembly::connectParts(std::move(as), baseType, SO_DEBUG)) {
    m = owned.get();
    setJointAngles(m);
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    setInertia(m);
    if (computeConnectionForces) m->recordLinkForces = 1;
    return ds->addMechanism(std::move(owned));
  }
  return 0;
}

int test3(void) {
  std::unique_ptr<assembly> as1;
  std::unique_ptr<assembly> as2;
  mechanism *m;
  int error;

  as1 = makeElbowJoint(NULL, 0.2, 0.2, 0.6, 2700, G_BLUE1, G_BLUE2);
  as2 = makeElbowJoint(NULL, 0.2, 0.2, 0.6, 2700, G_BLUE1, G_BLUE2);
  /*
  as2 = makeTelescopingBeam(NULL, 1, 1, 0.1, 0.005, 0.1, 0.005, 2700,
                            G_YELLOW1, G_YELLOW2);
  */
  connectAssemblies(as1.get(), 1, std::move(as2), 0);

  if (auto owned = assembly::connectParts(std::move(as1), baseType, SO_DEBUG)) {
    m = owned.get();
    /*
    m->getJoint(1)->pos(0) =
      (m->getJoint(1)->min(0) + m->getJoint(1)->max(0))/2;
    */
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    m->setPoseFromJoints();
    setInertia(m);

    if (computeConnectionForces) m->recordLinkForces = 1;
    return ds->addMechanism(std::move(owned));
  }
  return 1;
}

int test5(void) {
  std::unique_ptr<assembly> as1;
  mechanism *m;
  int i;

  std::unique_ptr<assembly> rootAs;

  for (i = 0; i < armLength; i++) {
    as1 = makeElbowJoint(NULL, linkSize(0), linkSize(1), linkSize(2), 2700,
                         G_BLUE1, G_BLUE2);
    if (rootAs) {
      int useJoint = (i % 3) == 0 ? 1 : 0;
      double angle = useJoint ? randomDouble() * 180 : (i & 1) * 90.0;
      // angle = 0;
      if (!connectAssemblies(rootAs.get(), 1, std::move(as1), 0, angle,
                             useJoint)) {
        logError("test5");
        logPrintf("  connectAssemblies failed\n");
        return 0;
      }
    } else {
      rootAs = std::move(as1);
    }
  }

  if (auto owned =
          assembly::connectParts(std::move(rootAs), baseType, SO_DEBUG)) {
    m = owned.get();
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    setInertia(m);
    if (computeConnectionForces) m->recordLinkForces = 1;
    return ds->addMechanism(std::move(owned));
  }
  return 1;
}

int test4(void) {
  for (int x = 0; x < testSize; x++) {
    for (int y = 0; y < testSize; y++) {
      initPos = triple(x / 2.0, y / 2.0, 0);
      test5();
    }
  }
  return 1;
}

// the contact detector uses these until the end of the program
static std::vector<std::unique_ptr<dynoWheelInfo>> wheelInfos;

int test6(void) {
  int error;
  auto as = std::make_unique<assembly>();
  part *center =
      as->addPart(createBlockPart(triple(0.1, 0.1, 0.5), 100, G_BLUE1));
  part *leftWheel =
      as->addPart(createDiscPart(0.2, 0.1, 100, 16, G_YELLOW1, G_GREY1, 1));
  part *rightWheel =
      as->addPart(createDiscPart(0.2, 0.1, 100, 16, G_YELLOW1, G_GREY1, 1));

  as->root = center;

  leftWheel->getConnector(0)->rotate(tmatrix::x, M_PI);
  joint *jt1 =
      joint::create(center->getConnector(0), leftWheel->getConnector(0), 0,
                    joint::REVOLUTE, error, NULL);

  rightWheel->getConnector(0)->rotate(tmatrix::x, M_PI);
  joint *jt2 =
      joint::create(center->getConnector(1), rightWheel->getConnector(0), 1,
                    joint::REVOLUTE, error, NULL);

  auto owned =
      assembly::connectParts(std::move(as), mechanism::FREE_BASE, SO_INFO);
  if (!owned) return 0;
  mechanism *m = owned.get();
  m->setPoseFromJoints(initQ, initPos);
  m->dynamicVerboseLevel = dynamicVerboseLevel;
  setInertia(m);
  if (ds) {
    if (computeConnectionForces) m->recordLinkForces = 1;
    if (!ds->addMechanism(std::move(owned))) {
      return 0;
    }
    if (dc) {
      wheelInfos.push_back(std::make_unique<dynoWheelInfo>(
          leftWheel->l, leftWheel->toLink * leftWheel->getConnector(0)->frame,
          0.1, 0.2));
      dynoWheelInfo *winfo = wheelInfos.back().get();

      if (!useRolling &&
          !dc->addLink(leftWheel->l, dynoContactor::POINT, 0.7, 0.5))
        return 0;
      if (useRolling &&
          !dc->addRollingLink(leftWheel->l, dynoContactor::CYLINDER, 0.7, 0.5,
                              winfo))
        return 0;

      wheelInfos.push_back(std::make_unique<dynoWheelInfo>(
          rightWheel->l,
          rightWheel->toLink * rightWheel->getConnector(0)->frame, 0.1, 0.2));
      winfo = wheelInfos.back().get();
      if (!useRolling &&
          !dc->addLink(rightWheel->l, dynoContactor::POINT, 0.7, 0.5))
        return 0;
      if (useRolling &&
          !dc->addRollingLink(rightWheel->l, dynoContactor::CYLINDER, 0.7, 0.5,
                              winfo))
        return 0;
    }
  }

  return 1;
}

int test7(void) {
  std::unique_ptr<assembly> as;
  mechanism *m;

  as = makeElbowJoint(NULL, 0.1, 0.1, 0.5, 2700, G_GREEN1, G_BLUE2);
  /*
  as = std::make_unique<assembly>();
  part *p = as->addPart(createBlockPart(triple(0.1, 0.1, 0.5), 2700, G_BLUE2));
  as->root = p;
  */
  if (auto owned = assembly::connectParts(std::move(as), mechanism::FIXED_BASE,
                                          SO_DEBUG)) {
    m = owned.get();
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    m->root->x -= m->getJoint(0)->origin;
    m->setPoseFromJoints();

    link *l = m->getLink(1);
    l->Ibody.makeIdentity();
    l->IbodyInv.makeIdentity();
    l->mass = 1;
    l->getPart(0)->mass = 1;
    l->getPart(0)->Ibody.makeIdentity();

    triple pt(0.05, 0.05, 0.2);
    auto cc = std::make_unique<planarPinConstraint>(
        l, pt, l->T(pt), triple(0, 1, 0), l->getPart(0));
    // ballJointConstraint *cc = new ballJointConstraint(l, pt, l->T(pt));
    if (computeConnectionForces) m->recordLinkForces = 1;
    return (ds->addMechanism(std::move(owned)) && ds->addObject(std::move(cc)));
  }

  return 0;
}

int test8(void) {
  std::unique_ptr<assembly> as1, as2;
  mechanism *m1, *m2;
#define USE_JOINT 1
#if USE_JOINT
  as1 = makeElbowJoint(NULL, 0.1, 0.1, 0.5, 2700, G_GREEN1, G_BLUE2);
#else
  // as1 = makeTelescopingBeam(NULL, 1, 1, 0.1, 0.005, 0.1, 0.005, 2700,
  // G_BLUE2, G_YELLOW2);
  as1 = std::make_unique<assembly>();
  part *p = as1->addPart(createBlockPart(triple(0.5, 0.5, 0.5), 2700, G_BLUE2));
  as1->root = p;
#endif

  as2 = std::make_unique<assembly>();
  part *p2 =
      as2->addPart(createBlockPart(triple(0.5, 0.5, 0.5), 2700, G_BLUE2));
#if USE_JOINT
  transformPartCoords(p2, triple(1.1, -0.25, -0.25), 0);
#endif
  as2->root = p2;

  auto owned1 = assembly::connectParts(std::move(as1), baseType, SO_DEBUG);
  if (!owned1) return 0;
  m1 = owned1.get();

  auto owned2 =
      assembly::connectParts(std::move(as2), mechanism::FREE_BASE, SO_DEBUG);
  if (!owned2) return 0;
  m2 = owned2.get();
#if USE_JOINT
  m1->setPoseFromJoints(quaternion(cos(M_PI / 4), triple(sin(M_PI / 4), 0, 0)),
                        triple(0, -0.05, -0.05));
#else
  m2->setPoseFromJoints(0, triple(0.5, 0, 0));
#endif
  link *l1 = m1->getLink(m1->numLinks() - 1);
  link *l2 = m2->getLink(0);

  setInertia(m1);
  setInertia(m2);
  triple pt(1.1, 0, 0);
  auto rc = std::make_unique<rigidClosure>(l1, l2);
  if (computeConnectionForces) {
    m1->recordLinkForces = 1;
    m2->recordLinkForces = 1;
  }
  return (ds->addMechanism(std::move(owned1)) &&
          ds->addMechanism(std::move(owned2)) && ds->addObject(std::move(rc)));
}

int test9(void) {
  std::unique_ptr<assembly> as;
  mechanism *m[2];
  int i;

  for (i = 0; i < 2; i++) {
    auto as = makeElbowJoint(NULL, 0.2, 0.2, 0.8, 2700, G_BLUE1, G_BLUE2);
    if (auto owned =
            assembly::connectParts(std::move(as), baseType, SO_DEBUG)) {
      m[i] = owned.get();
      quaternion q(cos((i + 1) * M_PI / 8),
                   sin((i + 1) * M_PI / 8) * triple(0, 1, 0));
      m[i]->setPoseFromJoints(q * initQ, initPos + triple(0, i, 0));
      m[i]->dynamicVerboseLevel = dynamicVerboseLevel;
      setInertia(m[i]);
      if (computeConnectionForces) m[i]->recordLinkForces = 1;
      if (!ds->addMechanism(std::move(owned))) {
        return 0;
      }
    }
  }

  g_jt1 = m[0]->getJoint(0);
  g_jt2 = m[1]->getJoint(0);

  auto sjc = std::make_unique<simpleJointConstraint>(
      m[0]->getJoint(0), m[1]->getJoint(0), 0, 0, 1);
  if (!ds->addObject(std::move(sjc))) {
    logError("test9");
    logPrintf("  failed to add simpleJointContraint\n");
    return 0;
  }

  return 1;
}

int test10(void) {
  mechanism *m;

  test5();

  m = ds->getMech(0);

  g_jt1 = m->getJoint(0);
  g_jt2 = m->getJoint(m->numJoints() - 1);

  auto sjc = std::make_unique<simpleJointConstraint>(g_jt1, g_jt2, 0, 0, -1);
  if (!ds->addObject(std::move(sjc))) {
    logError("test10");
    logPrintf("  failed to add simpleJointContraint\n");
    return 0;
  }

  return 1;
}

int test11(void) {
  std::unique_ptr<assembly> as1;
  std::unique_ptr<assembly> as2;
  mechanism *m;
  int error;

#if 1
  as1 = makeTelescopingTube(NULL, 1, 1, 1, 0.1, 0.005, 8, 8, 2700, G_BLUE2,
                            G_YELLOW2, G_BLUE1);
  // as2 = makeElbowJoint(NULL, 0.2, 0.2, 0.8, 2700, G_BLUE1, G_BLUE2);
  // as2 = makeTelescopingTube(NULL, 1, 1, 1, 0.1, 0.005, 8, 8, 2700,
  // G_BLUE2, G_YELLOW2, G_BLUE1);
  // as1 = makeTelescopingBeam(NULL, 1, 1, 0.1, 0.005, 0.1, 0.005, 2700,
  // G_YELLOW1, G_YELLOW2);
  as2 = makeTelescopingBeam(NULL, 1, 1, 0.1, 0.005, 0.1, 0.005, 2700, G_YELLOW1,
                            G_YELLOW2);
  // as1->getConnector(1)->rotate(tmatrix::x, M_PI/2);
  connectAssemblies(as1.get(), 1, std::move(as2), 0);
#else
  as1 = makeTelescopingTube(NULL, 1, 1, 1, 0.1, 0.005, 8, 8, 2700, G_BLUE2,
                            G_YELLOW2, G_BLUE1);
#endif

  if (auto owned = assembly::connectParts(std::move(as1), baseType, SO_DEBUG)) {
    m = owned.get();
    setJointAngles(m);
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    m->setPoseFromJoints();
    setInertia(m);

    if (computeConnectionForces) m->recordLinkForces = 1;
    ds->addMechanism(std::move(owned));

    // g_jt1 = m->getJoint(m->numJoints()-2);
    g_jt1 = m->getJoint(0);
    g_jt2 = m->getJoint(m->numJoints() - 1);

    auto sjc = std::make_unique<simpleJointConstraint>(g_jt1, g_jt2, 0, 0, 1);
    if (!ds->addObject(std::move(sjc))) {
      logError("test11");
      logPrintf("  failed to add simpleJointContraint\n");
      return 0;
    }
  }
  return 1;
}

int test12(void) {
  std::unique_ptr<assembly> as1;
  mechanism *m1;

  as1 = makeElbowJoint(NULL, linkSize(0), linkSize(1), linkSize(2), 2700,
                       G_BLUE1, G_BLUE2);

  auto owned1 = assembly::connectParts(std::move(as1), baseType, SO_DEBUG);
  if (!owned1) return 0;
  m1 = owned1.get();

  setJointAngles(m1);
  m1->setPoseFromJoints(initQ, initPos);

  link *l1 = m1->getLink(0);
  link *l2 = m1->getLink(1);

  setInertia(m1);
  auto rc = std::make_unique<rigidClosure>(l1, l2);
  return (ds->addMechanism(std::move(owned1)) && ds->addObject(std::move(rc)));
}

int test13(void) {
  std::unique_ptr<assembly> as1;
  mechanism *m1;

  as1 = std::make_unique<assembly>();
  part *p = as1->addPart(createBlockPart(triple(0.5, 0.5, 0.5), 2700, G_BLUE2));
  transformPartCoords(p, triple(-0.25, -0.25, -0.25), 0);
  as1->root = p;

  auto owned1 =
      assembly::connectParts(std::move(as1), mechanism::FREE_BASE, SO_DEBUG);
  if (!owned1) return 0;
  m1 = owned1.get();

  link *l1 = m1->getLink(0);

  setInertia(m1);
  auto rc = std::make_unique<rigidClosure>(l1);
  return (ds->addMechanism(std::move(owned1)) && ds->addObject(std::move(rc)));
}

typedef int (*testfunc)(void);

testfunc testfuncs[] = {test0, test1, test2, test3,  test4,  test5, test6,
                        test7, test8, test9, test10, test11, test12};

int numfuncs = 13;

int timerCB(void *data, dynoTimer *tm, double currentTime,
            dynoTimer::timerAction &action) {
  logPrintf("TIMER: currentTime = %.3f\n", currentTime);
  return 1;
}

/// Steps without a display, writing the state to 'fp' (if not NULL) at the
/// start and at each quarter of the way to 'endTime'.
/// Returns 0 if the simulation failed.
static int runHeadless(double dt, double endTime, FILE *fp) {
  int nextQuarter = 1;
  if (fp) daWriteState(ds, fp);
  while (ds->currentTime() < endTime) {
    int error = 0;
    ds->stepForward(dt, &error);
    if (error == dynamicSystem::STEP_STUCK) return 0;
    if (computeConnectionForces) {
      for (int i = 0; i < ds->numMechs(); i++) {
        ds->getMech(i)->computeConnectionForces(1, 1);
      }
    }
    if (fp && ds->currentTime() >= nextQuarter * endTime / 4) {
      daWriteState(ds, fp);
      nextQuarter++;
    }
  }
  return 1;
}

// usage: mtest [<parameter file> [<state output file>]]
int main(int argc, char *argv[]) {
#ifdef USE_DISPLAY
  dynoDisplay *disp;
#endif
  matrix M;
  vector V;
  int whichTest = numfuncs - 1;
  double dt = 0.03;
  triple gravity;
  std::unique_ptr<uniformField> gravityInfluence;
  dampedSpring *spring = NULL;
  int useDisplay = 1;
  int freeBase = 0;
  double kp = 200.0;
  double kv = 30.0;
  int useSpring = 0;
  int addJointLimits = 0;
  int i, j, k;
  int addTimer = 0;
  int printState = 0;
  const char *obstacleFilename;
  const char *pfile = "test.hjson";
  double endTime = 1.0;

  ds = new dynamicSystem;

  if (argc >= 2) pfile = argv[1];
  FILE *stateFile = NULL;
  if (argc >= 3 && !(stateFile = fopen(argv[2], "w"))) {
    logError("main");
    logPrintf("  couldn't open %s\n", argv[2]);
    exit(-1);
  }
  if (!parser.parseFile(pfile)) {
    logError("main");
    logPrintf("  couldn't parse %s.\n", pfile);
    exit(-1);
  }

  parseGlobals(&parser);

  if (parser.pushContext("dynamicSystem")) {
    ds->readParams(&parser);
  }

  parser.GET_INT(whichTest);
  if (parser.GET_INT(freeBase)) {
    if (freeBase == 0)
      baseType = mechanism::FIXED_BASE;
    else if (freeBase == 1)
      baseType = mechanism::PLANAR_BASE;
    else
      baseType = mechanism::FREE_BASE;
  }
  parser.QGET_QUANTITY(linkSize, "m");
  parser.QGET_INT(armLength);
  parser.QGET_INT(computeConnectionForces);
  parser.QGET_QUANTITY(dt, "s");
  parser.QGET_INT(contactVerboseLevel);
  parser.QGET_INT(dsVerboseLevel);
  parser.QGET_INT(useDisplay);
  parser.QGET_INT(testSize);
  parser.QGET_INT(addJointLimits);
  parser.QGET_DOUBLE(dryFriction);
  parser.QGET_DOUBLE(viscousFriction);
  parser.QGET_DOUBLE(inertia);
  parser.QGET_INT(lockJoint);
  parser.QGET_INT(addTimer);
  parser.QGET_INT(printState);
  parser.QGET_INT(readObstacles);
  parser.QGET_INT(dcAddLinks);
  parser.QGET_INT(useRolling);
  parser.QGET_QUANTITY(endTime, "s");

  if (parser.QGET_QUATERNION(initQ)) {
    PRINT_QUATERNION(initQ);
  }
  if (parser.QGET_QUANTITY(initPos, "m")) {
    PRINT_TRIPLE(initPos);
  }
  if (parser.QGET_QUANTITY(gravity, "m_per_s2")) {
    gravityInfluence = std::make_unique<uniformField>(gravity);
  }

  if (whichTest < 0 || whichTest >= numfuncs) {
    logError("main");
    logPrintf("  whichTest must be between 0 and %d, inclusive\n", 0,
              numfuncs - 1);
    exit(-1);
  }

  if (readObstacles) {
    if (parser.QGET_STRING(obstacleFilename)) {
      logPrintf("reading obstacles from %s\n", obstacleFilename);
      dc = daInitializeObstacles(ds, obstacleFilename);
      if (!dc) {
        logError("main");
        logPrintf("daInitializeObstacles failed\n");
        exit(-1);
      }
      dc->verboseLevel = contactVerboseLevel;
      dc->tol = 0.001;
    } else {
      logError("main");
      logPrintf("  readObstacles = 1, but no obstacleFilename\n");
      exit(-1);
    }
  }

  if (!(testfuncs[whichTest])()) {
    logError("main");
    logPrintf("  failed to initialize\n");
    exit(-1);
  }

  int numDOFs = 0;

  for (i = 0; i < ds->numMechs(); i++) {
    mechanism *m = ds->getMech(i);
    numDOFs += m->numDOFs;
    setLock(m);
    if (dcAddLinks) {
      logPrintf("adding mech %d to contactor\n");
      if (!dc->addMechanism(ds->getMech(i), dynoContactor::POINT, 0.5, 0.5)) {
        logError("main");
        logPrintf("dynoContactor::addMechanism failed for mech %d\n", i);
        exit(-1);
      }
    }
  }

  logPrintf("numDOFs: %d\n", numDOFs);

  parser.QGET_INT(useSpring);
  if (useSpring) {
    triple springAnchor(0, 0, 1);
    double restLength = -1;
    parser.QGET_DOUBLE(kp);
    parser.QGET_DOUBLE(kv);
    parser.QGET_QUANTITY(springAnchor, "m");
    parser.QGET_QUANTITY(restLength, "m");
    mechanism *m = ds->getMech(0);
    spring = ds->addObject(std::make_unique<dampedSpring>(
        m->getLink(m->numLinks() - 1), triple(0, 0.2, 0), springAnchor,
        restLength));
    spring->verboseLevel = 3;
    spring->kp = kp;
    spring->kv = kv;
  }

  ds->verboseLevel = dsVerboseLevel;
  if (gravityInfluence) ds->addObject(std::move(gravityInfluence));

  if (addJointLimits) {
    for (i = 0; i < ds->numMechs(); i++) {
      if (!addJointConstraints(ds->getMech(i))) {
        logError("main");
        logPrintf("  addJointConstraints() failed\n");
        exit(-1);
      }
    }
  }

  int fudgeInertials = 0;
  parser.QGET_INT(fudgeInertials);
  if (fudgeInertials) {
    logPrintf("Setting all masses and inertia matrices to 1\n");
    for (i = 0; i < ds->numMechs(); i++) {
      mechanism *m = ds->getMech(i);
      for (j = 0; j < m->numLinks(); j++) {
        m->getLink(j)->mass = 1.0;
        m->getLink(j)->Ibody.makeIdentity();
        m->getLink(j)->IbodyInv.makeIdentity();
        m->getLink(j)->I.makeIdentity();
      }
      m->setPoseFromJoints();
    }
  }

  int setVelocity = 0;
  parser.QGET_INT(setVelocity);
  if (setVelocity) {
    logPrintf("Setting joint velocities\n");
    for (i = 0; i < ds->numMechs(); i++) {
      mechanism *m = ds->getMech(i);
      for (j = 0; j < m->numJoints(); j++) {
        m->getJoint(j)->vel(0) = 10.0;
        m->vel(j) = 10.0;
        m->getJoint(j)->pos(0) = M_PI / 4;
      }
      m->setPoseFromJoints();
      m->setDynamicValues();
    }
  }

  if (addTimer) {
    timer = ds->addObject(std::make_unique<dynoTimer>(timerCB, 0.1, nullptr));
  }

  int startPaused = 1;
  parser.QGET_INT(startPaused);

  int succeeded = 1;
  double start = getSecs();

#if USE_DISPLAY
  if (useDisplay) {
    disp = initDisplay(ds, &parser);
    disp->_paused = startPaused;

    while (ds->currentTime() < endTime) {
      if (disp->updateDisplay()) break;
      int error = 0;
      ds->stepForward(dt, &error);
      if (error == dynamicSystem::STEP_STUCK) {
        succeeded = 0;
        break;
      }
      if (computeConnectionForces) {
        for (i = 0; i < ds->numMechs(); i++) {
          ds->getMech(0)->computeConnectionForces(1, 1);
        }
      }
      if (printState) {
        mechanism *m = ds->getMech(0);
        for (i = 0; i < m->numJoints(); i++) {
          logPrintf("pos%d %.6f %.6f\n", i, ds->currentTime(),
                    m->getJoint(i)->pos(0));
          logPrintf("vel%d %.6f %.6f\n", i, ds->currentTime(),
                    m->getJoint(i)->vel(0));
          logPrintf("acc%d %.6f %.6f\n", i, ds->currentTime(),
                    m->systemAcc->elem(0));
        }
      }
    }
  } else {
    succeeded = runHeadless(dt, endTime, stateFile);
  }
#else
  succeeded = runHeadless(dt, endTime, stateFile);
#endif

  double end = getSecs();
  logPrintf("elapsed: %.3f\n", end - start);
  if (stateFile) fclose(stateFile);

  delete ds;
  return succeeded ? 0 : 1;
}
