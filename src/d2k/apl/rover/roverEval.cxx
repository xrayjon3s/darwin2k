//////////////////////////////////////////////////////////////////////
//
// IRT - An evaluation module for Darwin2K
// Copyright (C) 2001 Chris Leger
//
//////////////////////////////////////////////////////////////////////

#include "roverLocal.h"
#include <paramParser.h>
#include <matrixAux.h>
#include <terrain.h>
#include <componentJoints.h>
#include <locomotion.h>
#include <roverController.h>
#include "roverEval.h"

DEFINE_CLASS_ID(roverEvaluator);

static float rockColor[3] = {0.6, 0.4, 0.1};
static float soilColor[3] = {0.8, 0.7, 0.3};

mpoly *createStepObstacle(double x0, double width, double y0, double y1,
                          double z0, double z1, double chamferHeight) {
  triple pts[6];
  const float color[3] = {0.5, 0.4, 0.1};

  pts[0] = triple(x0, y0, z0);
  pts[1] = triple(x0, y1, z0);
  pts[2] = triple(x0, y1, z1 - chamferHeight);
  pts[3] = triple(x0, y1 - chamferHeight, z1);
  pts[4] = triple(x0, y0 + chamferHeight, z1);
  pts[5] = triple(x0, y0, z1 - chamferHeight);

  mpoly *p = extrudePolygon(6, pts, triple(width, 0, 0), 1, rockColor, 1);
  return p;
}

mpoly *createCurbObstacle(double x0, double width, double y0, double radius) {
  triple pts[9];
  const float color[3] = {0.5, 0.4, 0.1};
  int i;

  for (i = 0; i <= 8; i++) {
    double theta = (M_PI * i) / 8;
    pts[i] = triple(x0, y0 + radius + radius * cos(theta), radius * sin(theta));
  }

  mpoly *p = extrudePolygon(9, pts, triple(width, 0, 0), 1, rockColor, 1);

  return p;
}

//////////////////////////////////////////////////////////////////////
//
// roverEvaluator::roverEvaluator(void)
//
//////////////////////////////////////////////////////////////////////
roverEvaluator::roverEvaluator(void) {
  tmod = NULL;
  tgen = NULL;
  ctrl = NULL;
  deflectionHook = NULL;

  initPos = 0;
  initQ = 0;
  goalY = 12.0;
  initialPitch = 0;

  terrainSizeX = 10;
  terrainSizeY = 10;
  terrainOrigin = 0;
  terrainRotation = 0;
  groundMuS = 0.6;
  groundMuD = 0.5;
  rockMuS = 0.8;
  rockMuD = 0.6;
  dc = NULL;
  failOnCollision = 0;
  collisionCheckInterval = 0.2;
  stressCheckInterval = 0.05;
  lastCollisionCheckTime = -1;
  totalTraverseKm = 20;
  maxRoll = 50;
  maxPitch = 50;
  minSafety = 100;
  levelBody = 1;

  pitchQ = 0;
  baseYOffset = 0;
  baseRearOffset = 0;
  baseZOffset = 0;
  useRearForCompletion = 0;
  shortCircuit = 0;

  soilMaterial = rockMaterial = NULL;
}

//////////////////////////////////////////////////////////////////////
//
// roverEvaluator::~roverEvaluator(void)
//
//////////////////////////////////////////////////////////////////////
roverEvaluator::~roverEvaluator(void) {}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::readParams(const char *filename)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::readParams(const char *filename) {
  int retval = 1;
  const char *temp = NULL;

  retval &= evaluator::readParams(filename);

  if (!theSimParser.pushContext("roverEvaluator")) {
    return 0;
  }

  theSimParser.QGET_DOUBLE(totalTraverseKm);
  theSimParser.QGET_INT(shortCircuit);
  retval &= theSimParser.GET_QUANTITY(maxTotalTime, "s");

  if (theSimParser.getString("testCaseFile", temp)) {
    strcpy(testCaseFile, temp);
    if (verboseLevel >= SO_INFO) {
      logPrintf("reading test cases from %s\n", temp);
    }
    if (!caseParser.parseFile(temp)) {
      logError("roverEvaluator::readParams");
      logPrintf("  failed to parse test case file %s\n", testCaseFile);
      return 0;
    }
    numTestCases = caseParser.numElements("testCases", "numTestCases");

  } else {
    logError("roverEvaluator::readParams");
    logPrintf("  testCaseFile must be specified\n");
    retval = 0;
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::postComponentCreationHook(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::postComponentCreationHook(void) {
  int retval = 1;

  retval = evaluator::postComponentCreationHook();

  tgen = getComponentByType(terrainGenerator, 1);
  tmod = getComponentByType(terrainModel, 1);
  ctrl = getComponentByType(roverController, 1);

  if (!tmod) {
    logError("roverEvaluator::postComponentCreationHook");
    logPrintf("  A terrainModel must be specified in the p-file\n");
    retval = 0;
  }

  if (!ctrl) {
    logWarning("roverEvaluator::ctrl");
    logPrintf("  No roverController specified in the p-file\n");
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::init(std::vector<configuration *> *Cfgs)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::init(std::vector<configuration *> *Cfgs) {
  int retval = evaluator::init(Cfgs);
  int i;

  if (!retval) {
    return 0;
  }

  lastCollisionCheckTime = -1;
  lastStressCheckTime = -1;
  minSafety = 100;

  cfg->mech->recordLinkForces = 1;

  deflectionHook = ds->addObject(
      std::make_unique<postAccelHook>((synObject *)this, deflectionCB));

  baseZOffset = 0;
  baseYOffset = -10.0;
  baseRearOffset = 10.0;

  if (!retval) {
    logError("roverEvaluator::init");
    logPrintf("  evaluator::init() failed\n");
    return 0;
  }

  dc = daAddContactor(ds);

  if (!dc) {
    logError("roverEvaluator::init");
    logPrintf("  daAddContactor returned NULL\n");
    return 0;
  }

  dc->cd->checkSelfCollisions = DYNO_CD_ALL;
  dc->cd->checkMultiLink = 1;

  toolLinks.clear();

  for (i = 0; i < cfg->numEndPoints(); i++) {
    toolModule *m = cfg->getEndPoint(i)->tool;
    link *wheelLink = m->tcpPart->l;
    toolLinks.push_back(wheelLink);
  }

  //////////////////////////////
  // add links to dynoContactor
  // for collision detection;
  // skip the wheels
  //////////////////////////////

  for (i = 0; i < cfg->mech->numLinks(); i++) {
    link *l = cfg->mech->getLink(i);
    if (!contains(toolLinks, l)) {
      if (!dc->addLink(
              l, dynoContactor::DETECT_ONLY, 0, 0,
              DYNO_CHECK_OBSTACLE_COLLISIONS | DYNO_CHECK_LINK_COLLISIONS)) {
        logError("roverEvaluator::init");
        logPrintf("dynoContactor::addLink() failed for link %d\n", i);
        return 0;
      }
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::computeInitialPose(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::computeInitialPose(void) {
  int i;

  //////////////////////////////
  // compute initial Z offset
  // for base
  //////////////////////////////

  if (levelBody) {
    triple *pts = new triple[cfg->numEndPoints()];
    int numWheelsFound = 0;

    for (i = 0; i < cfg->numEndPoints(); i++) {
      toolModule *m = cfg->getEndPoint(i)->tool;
      toolLinks.push_back(m->tcpPart->l);
      if (IS_OF_TYPE(m, wheelModule, 1)) {
        wheelModule *wm = (wheelModule *)m;
        if (wm->getJoint()) {
          pts[numWheelsFound] = wm->getJoint()->origin;
          numWheelsFound++;
        }
      }
    }

    double minY = 1000, minZ = 1000;
    double maxY = -1000, maxZ = -1000;
    for (i = 0; i < numWheelsFound; i++) {
      if (pts[i](1) < minY) {
        minY = pts[i](1);
        minZ = pts[i](2);
      }
      if (pts[i](1) > maxY) {
        maxY = pts[i](1);
        maxZ = pts[i](2);
      }
    }

    double pitch = atan2(maxZ - minZ, maxY - minY);
    initialPitch = -pitch;
    logPrintf("initial pitch: %.3f\n", initialPitch * 180.0 / M_PI);
    pitchQ.w() = cos(-pitch / 2);
    pitchQ.x() = sin(-pitch / 2);
    pitchQ.y() = 0;
    pitchQ.z() = 0;

    delete[] pts;

    cfg->mech->setPoseFromJoints(pitchQ, 0);
  }

  for (i = 0; i < cfg->numEndPoints(); i++) {
    toolModule *m = cfg->getEndPoint(i)->tool;
    toolLinks.push_back(m->tcpPart->l);
    if (IS_OF_TYPE(m, wheelModule, 1)) {
      wheelModule *wm = (wheelModule *)m;
      triple pt = wm->getWorldPt();

      double z = pt(2);
      double y = pt(1);
      z -= wm->radius;
      if (z < baseZOffset) baseZOffset = z;
      if (y + wm->radius > baseYOffset) baseYOffset = y + wm->radius;
      if (y - wm->radius < baseRearOffset) baseRearOffset = y - wm->radius;
    }
  }

  baseZOffset = -baseZOffset;
  baseYOffset = -baseYOffset;
  baseRearOffset = -baseRearOffset;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::cleanup(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::cleanup(void) {
  ds->deleteObject(deflectionHook);
  deflectionHook = NULL;
  return evaluator::cleanup();
}

//////////////////////////////////////////////////////////////////////
// common initialization functions
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::readStandardParams(int currentTest)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::readStandardParams(int currentTest) {
  int retval = 1;
  const char *temp = NULL;
  char temp2[400];

  retval &= caseParser.GET_QUANTITY(initPos, "m");
  retval &= caseParser.GET_QUATERNION(initQ);
  retval &= caseParser.GET_QUANTITY(maxCaseTime, "s");
  caseParser.QGET_INT(levelBody);
  caseParser.QGET_QUANTITY(terrainSizeX, "m");
  caseParser.QGET_QUANTITY(terrainSizeY, "m");
  caseParser.QGET_QUANTITY(terrainOrigin, "m");
  caseParser.QGET_DOUBLE(groundMuS);
  caseParser.QGET_DOUBLE(groundMuD);
  caseParser.QGET_DOUBLE(rockMuS);
  caseParser.QGET_DOUBLE(rockMuD);
  caseParser.QGET_INT(failOnCollision);
  caseParser.QGET_QUANTITY(collisionCheckInterval, "s");
  caseParser.QGET_QUANTITY(stressCheckInterval, "s");
  caseParser.GET_QUANTITY(goalY, "m");
  caseParser.QGET_QUANTITY(maxXerror, "m");
  caseParser.QGET_QUANTITY(maxRoll, "deg");
  caseParser.QGET_QUANTITY(maxPitch, "deg");
  caseParser.QGET_QUANTITY(driveSpeed, "m_per_s");
  caseParser.QGET_QUANTITY(driveAcc, "m_per_s2");
  caseParser.QGET_INT(levelBody);
  caseParser.QGET_INT(useRearForCompletion);

  activeMetrics.clear();
  caseParser.getInts("activeMetrics", activeMetrics, 1);

  if (rockMaterial) delete rockMaterial;
  if (soilMaterial) delete soilMaterial;
  rockMaterial = NULL;
  soilMaterial = NULL;

  if (caseParser.getString("soilMaterial", temp, 1)) {
    strncpy(temp2, temp, 400);
    if (!caseParser.pushContext(temp2)) {
      logError("roverEvaluator::readStandardParams");
      logPrintf("  couldn't find context for terrainMaterail %s\n", temp2);
      return 0;
    }
    soilMaterial = new terrainMaterial;
    if (!soilMaterial->readParams(&caseParser)) {
      logError("terrainModel::readParams");
      logPrintf("  error reading parameters for terrain material %s\n", temp2);
      return 0;
    }
    caseParser.popContext();
  }

  temp = NULL;

  if (caseParser.getString("rockMaterial", temp, 1)) {
    strncpy(temp2, temp, 400);
    if (!caseParser.pushContext(temp2)) {
      logError("roverEvaluator::readStandardParams");
      logPrintf("  couldn't find context for terrainMaterail %s\n", temp2);
      return 0;
    }
    rockMaterial = new terrainMaterial;
    if (!rockMaterial->readParams(&caseParser)) {
      logError("terrainModel::readParams");
      logPrintf("  error reading parameters for terrain material %s\n", temp2);
      return 0;
    }
    caseParser.popContext();
  }

  if (!retval) {
    logError("roverEvaluator::readStandardParams");
    logPrintf("  Failed to read one or more required parameters\n");
  }
  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::initStandardParams(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::initStandardParams(void) {
  int retval = 1;
  int i;

  if (gravityInfluence) {
    // slopeTest() screws with gravity, so reset it here
    gravityInfluence->acc = gravity;
  }

  if (ctrl) {
    ctrl->speed = driveSpeed;
    ctrl->accMax = driveAcc;
  }

  if (isize(activeMetrics)) {
    for (i = 0; i < isize(metrics); i++) {
      metric *sm = getMetric(i);

      if (contains(activeMetrics, i)) {
        if (sm->paused) {
          sm->resume(ds->currentTime());
        } else {
        }
      } else {
        if (!sm->paused) {
          sm->pause();
        } else {
        }
      }
    }
  } else {
    for (i = 0; i < isize(metrics); i++) {
      metric *sm = getMetric(i);
      if (sm->paused) {
        sm->resume(ds->currentTime());
      } else {
      }
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::doNextTest(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::doNextTest(void) {
  const char *testFunc;
  int enabled;
  int retval = 1;

  if (verboseLevel >= SO_INFO) {
    logPrintf("\nroverEvaluator: starting test %d\n", currentTest);
  }

  if (!caseParser.pushElement("testCases", currentTest)) {
    logError("roverEvaluator::initNextCase");
    logPrintf("  no test case %d in %s\n", currentTest, testCaseFile);
    return 0;
  }

  if (caseParser.QGET_INT(enabled)) {
    if (!enabled) return -2;
  }

  if (!readStandardParams(currentTest)) {
    logError("roverEvaluator::initNextCase");
    logPrintf("  readStandardParams() failed\n");
    retval = 0;
  }

  if (!caseParser.GET_STRING(testFunc)) {
    logError("roverEvaluator::initNextCase");
    logPrintf("  couldn't read test function\n");
    retval = 0;
  }

  if (!retval) return 0;

  cfg->mech->setState(origState);
  computeInitialPose();
  cfg->mech->setPoseFromJoints(initQ * pitchQ,
                               initPos + triple(0, baseYOffset, baseZOffset));
  retval &= cfg->mech->updateSystemVelFromMech();
  retval &= cfg->mech->setDynamicValues();
  cfg->updateStateFromMech();

  if (!strcmp(testFunc, "stepTest")) {
    retval = stepTest();
  } else if (!strcmp(testFunc, "steeringTest")) {
    retval = steeringTest();
  } else if (!strcmp(testFunc, "slopeTest")) {
    retval = slopeTest();
  } else if (!strcmp(testFunc, "distributionTest")) {
    retval = distributionTest();
  } else if (!strcmp(testFunc, "fromFile")) {
    retval = terrainTest();
  } else {
    logError("roverEvaluator::initNextCase");
    logPrintf("  bad testFunc '%s'\n", testFunc);
    return 0;
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
// test initialization functions
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::stepTest(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::stepTest(void) {
  double stepStart;
  double stepHeight;
  double stepLength = -1;
  double slope = 0;
  double slopeHeading = 0;
  int useFullWidth = 1;
  int obsType = 0;
  int status;
  int addSlope = 0;

  status = initStandardParams();

  status &= caseParser.GET_QUANTITY(stepStart, "m");
  status &= caseParser.GET_QUANTITY(stepHeight, "m");
  caseParser.QGET_QUANTITY(stepLength, "m");
  caseParser.QGET_INT(useFullWidth);
  caseParser.QGET_INT(obsType);

  caseParser.QGET_INT(addSlope);
  if (addSlope) {
    caseParser.QGET_QUANTITY(slope, "deg");
    caseParser.QGET_QUANTITY(slopeHeading, "deg");
    slope *= M_PI / 180;
    slopeHeading *= M_PI / 180;
  }

  if (!status) {
    logError("roverEvaluator::stepTest");
    logPrintf("  one or more required parameters was missing.\n");
    return 0;
  }

  tmod->clearTerrain();

  if (!tgen) {
    logError("roverEvaluator::stepTest");
    logPrintf("  a terrainGenerator is required for this test\n");
    return 0;
  }

  tgen->nx = tgen->ny = 2;
  tgen->xs = terrainSizeX;
  tgen->ys = terrainSizeY;
  tgen->origin = terrainOrigin;
  tgen->rz = terrainRotation * M_PI / 180;
  double xc = useFullWidth ? terrainSizeX : terrainSizeX / 2;

  if (stepHeight > 0) {
    // step-up

    mpoly *step;
    if (obsType == 0) {
      if (stepLength > 0) {
        step = createStepObstacle(-terrainSizeX / 2, xc, stepStart,
                                  stepStart + stepLength, 0, stepHeight, 0.025);
      } else {
        if (soilMaterial != rockMaterial) {
          // step, not impulse; set step length to go to end of terrain
          stepLength = terrainSizeY - stepStart - stepHeight;
          step =
              createStepObstacle(-terrainSizeX / 2, xc, stepStart,
                                 stepStart + stepHeight, 0, stepHeight, 0.025);

          mpoly *step2 = createStepObstacle(
              -terrainSizeX / 2, xc, stepStart + stepHeight,
              stepStart + stepHeight + stepLength, 0, stepHeight, 0.025);
          step2->setColor(soilColor);
          tmod->addTerrainShape(std::unique_ptr<mpoly>(step2), groundMuS,
                                groundMuS, soilMaterial);
        } else {
          stepLength = terrainSizeY - stepStart;
          step =
              createStepObstacle(-terrainSizeX / 2, xc, stepStart,
                                 stepStart + stepLength, 0, stepHeight, 0.025);
        }
      }

    } else {
      step = createCurbObstacle(-terrainSizeX / 2, xc, stepStart, stepHeight);
      if (stepLength < 0) {
        stepLength = terrainSizeY - stepStart - stepHeight;
        mpoly *step2 = createStepObstacle(
            -terrainSizeX / 2, xc, stepStart + stepHeight,
            stepStart + stepHeight + stepLength, 0, stepHeight, 0.025);
        step2->setColor(soilColor);
        tmod->addTerrainShape(std::unique_ptr<mpoly>(step2), groundMuS,
                              groundMuS, soilMaterial);
      }
    }
    mpoly *flat = tgen->generateFlatTerrain(0);
    flat->setColor(soilColor);

    tmod->addTerrainShape(std::unique_ptr<mpoly>(flat), groundMuS, groundMuD,
                          soilMaterial);
    tmod->addTerrainShape(std::unique_ptr<mpoly>(step), rockMuS, rockMuD,
                          rockMaterial);

  } else {
    // step-down
    stepHeight = fabs(stepHeight);

    if (stepLength < 0) {
      // impulse, not step
      stepLength = stepStart;

      mpoly *step = tgen->generateRock(
          obsType,
          triple(xc, stepLength, obsType ? stepHeight * 2 : stepHeight),
          triple(xc / 2, stepLength / 2,
                 obsType ? -stepHeight : -stepHeight / 2));
      mpoly *flat = tgen->generateFlatTerrain(-stepHeight);

      tmod->addTerrainShape(std::unique_ptr<mpoly>(flat), groundMuS, groundMuD,
                            soilMaterial);
      tmod->addTerrainShape(std::unique_ptr<mpoly>(step), rockMuS, rockMuD,
                            rockMaterial);
    } else {
      // impulse, not step

      mpoly *step1 = tgen->generateRock(
          obsType, triple(xc, stepStart, obsType ? stepHeight * 2 : stepHeight),
          triple(xc / 2, stepStart / 2,
                 obsType ? -stepHeight : -stepHeight / 2));
      double ysize = terrainSizeY - stepLength - stepStart;
      mpoly *step2 = tgen->generateRock(
          obsType, triple(xc, ysize, obsType ? stepHeight * 2 : stepHeight),
          triple(xc / 2, terrainSizeY - ysize / 2,
                 obsType ? -stepHeight : -stepHeight / 2));
      mpoly *flat = tgen->generateFlatTerrain(-stepHeight);

      tmod->addTerrainShape(std::unique_ptr<mpoly>(flat), groundMuS, groundMuD,
                            soilMaterial);
      tmod->addTerrainShape(std::unique_ptr<mpoly>(step1), rockMuS, rockMuD,
                            rockMaterial);
      tmod->addTerrainShape(std::unique_ptr<mpoly>(step2), rockMuS, rockMuD,
                            rockMaterial);
    }
    if (!useFullWidth) {
      mpoly *flat2 =
          tgen->generateRock(obsType, triple(xc, terrainSizeY, stepHeight),
                             triple(xc * 1.5, terrainSizeY / 2,
                                    obsType ? -stepHeight : -stepHeight / 2));
      tmod->addTerrainShape(std::unique_ptr<mpoly>(flat2), groundMuS, groundMuD,
                            soilMaterial);
    }
  }

  if (addSlope) {
    quaternion Qslope(cos(-slope / 2), sin(-slope / 2), 0, 0);
    quaternion Qheading(cos(slopeHeading / 2), 0, 0, sin(slopeHeading / 2));
    quaternion Qboth = Qheading * Qslope;

    if (gravityInfluence) {
      triple newG = Qboth * gravity * ~Qboth;
      gravityInfluence->acc = newG;
    }
  }

  return doSimulation();
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::slopeTest(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::slopeTest(void) {
  int status = 0;

  double slope = 0;
  double slopeHeading = 0;

  status = initStandardParams();

  status &= caseParser.GET_QUANTITY(slope, "deg");
  caseParser.QGET_QUANTITY(slopeHeading, "deg");
  slope *= M_PI / 180;
  slopeHeading *= M_PI / 180;

  if (!status) {
    logError("roverEvaluator::stepTest");
    logPrintf("  one or more required parameters was missing.\n");
    return 0;
  }

  tmod->clearTerrain();

  if (!tgen) {
    logError("roverEvaluator::stepTest");
    logPrintf("  a terrainGenerator is required for this test\n");
    return 0;
  }

  tgen->nx = tgen->ny = 2;
  tgen->xs = terrainSizeX;
  tgen->ys = terrainSizeY;
  tgen->origin = terrainOrigin;
  tgen->rz = terrainRotation * M_PI / 180;
  mpoly *flat = tgen->generateFlatTerrain(0);

  quaternion Qslope(cos(-slope / 2), sin(-slope / 2), 0, 0);
  quaternion Qheading(cos(slopeHeading / 2), 0, 0, sin(slopeHeading / 2));
  quaternion Qboth = Qheading * Qslope;

  if (gravityInfluence) {
    triple newG = Qboth * gravity * ~Qboth;
    gravityInfluence->acc = newG;
  }

  tmod->addTerrainShape(std::unique_ptr<mpoly>(flat), groundMuS, groundMuD,
                        soilMaterial);

  return doSimulation();
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::terrainTest(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::terrainTest(void) {
  int retval = 0;
  int addSlope = 0;
  double slope = 0;
  double slopeHeading = 0;
  char str[200];
  const char *terrainFile;

  retval = initStandardParams();

  retval &= caseParser.GET_STRING(terrainFile);
  strcpy(str, terrainFile);

  caseParser.QGET_INT(addSlope);

  if (addSlope) {
    retval &= caseParser.QGET_QUANTITY(slope, "deg");
    caseParser.QGET_QUANTITY(slopeHeading, "deg");
    slope *= M_PI / 180;
    slopeHeading *= M_PI / 180;
  }

  if (!retval) {
    logError("roverEvaluator::terrainTest");
    logPrintf("  one or more required parameters was missing.\n");
    return 0;
  }

  tmod->clearTerrain();

  if (!tgen) {
    logError("roverEvaluator::stepTest");
    logPrintf("  a terrainGenerator is required for this test\n");
    return 0;
  }

  if (addSlope) {
    quaternion Qslope(cos(-slope / 2), sin(-slope / 2), 0, 0);
    quaternion Qheading(cos(slopeHeading / 2), 0, 0, sin(slopeHeading / 2));
    quaternion Qboth = Qheading * Qslope;

    if (gravityInfluence) {
      triple newG = Qboth * gravity * ~Qboth;
      gravityInfluence->acc = newG;
    }
  }

  tmod->addTerrainFromFile(str);

  return doSimulation();
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::steeringTest(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::steeringTest(void) {
  int status = 0;

  return status;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::distributionTest(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::distributionTest(void) {
  int status = 0;
  double minRockDiameter = 0.15;
  double maxRockDiameter = 2.0;
  int i, randomSeed = -1;
  terrainGenerator::rockDistribution distribution;
  int addSlope = 0;
  double slope = 0, slopeHeading = 0;
  int seed = -1;
  int distType = terrainGenerator::COVERAGE_10;

  status = initStandardParams();

  caseParser.getEnum(
      "distType", {"COVERAGE_10", "COVERAGE_20", "COVERAGE_30", "COVERAGE_40"},
      distType);
  caseParser.QGET_QUANTITY(minRockDiameter, "m");
  caseParser.QGET_QUANTITY(maxRockDiameter, "m");
  caseParser.QGET_INT(randomSeed);

  distribution = (terrainGenerator::rockDistribution)distType;

  caseParser.QGET_INT(addSlope);
  if (addSlope) {
    caseParser.QGET_QUANTITY(slope, "deg");
    caseParser.QGET_QUANTITY(slopeHeading, "deg");
    slope *= M_PI / 180;
    slopeHeading *= M_PI / 180;
  }

  tmod->clearTerrain();

  if (!tgen) {
    logError("roverEvaluator::stepTest");
    logPrintf("  a terrainGenerator is required for this test\n");
    return 0;
  }

  tgen->nx = tgen->ny = 2;
  tgen->xs = terrainSizeX;
  tgen->ys = terrainSizeY;
  tgen->origin = terrainOrigin;
  tgen->rz = terrainRotation * M_PI / 180;
  mpoly *flat = tgen->generateFlatTerrain(0);

  if (addSlope) {
    quaternion Qslope(cos(-slope / 2), sin(-slope / 2), 0, 0);
    quaternion Qheading(cos(slopeHeading / 2), 0, 0, sin(slopeHeading / 2));
    quaternion Qboth = Qheading * Qslope;
  }

  tmod->addTerrainShape(std::unique_ptr<mpoly>(flat), groundMuS, groundMuD,
                        soilMaterial);

  std::vector<mpoly *> *rocks = tgen->createRocksFromDistribution(
      distribution, minRockDiameter, maxRockDiameter, seed);

  if (rocks) {
    for (i = 0; i < isize(*rocks); i++) {
      mpoly *rock = (*rocks)[i];
      if (!rock) {
        logError("roverEvaluator::distributionTest");
        logPrintf("  NULL mpoly returned in list of rocks\n");
        return 0;
      }
      tmod->addTerrainShape(std::unique_ptr<mpoly>(rock), rockMuS, rockMuD,
                            rockMaterial);
    }
    delete rocks;
  } else {
    logError("roverEvaluator::distributionTest");
    logPrintf("  NULL pointer list returned from terrainGenerator\n");
    return 0;
  }

  return doSimulation();
}

//////////////////////////////////////////////////////////////////////
// common simulation functions
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
//  int roverEvaluator::deflectionCB(synObject *obj) {
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::deflectionCB(synObject *obj) {
  int which[6];

  roverEvaluator *ev = (roverEvaluator *)obj;
  ev->checkStresses();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// double roverEvaluator::checkStresses(void)
//
//////////////////////////////////////////////////////////////////////
double roverEvaluator::checkStresses(void) {
  structuralSafetyMetric *sm = getMetricByName(structuralSafetyMetric);
  if (ds->currentTime() < lastStressCheckTime + stressCheckInterval || !sm ||
      sm->paused) {
    return 1;
  }
  lastStressCheckTime = ds->currentTime();
  if (!cfg->mech->computeConnectionForces(1, 1)) {
    logError("amllEvaluator::checkStresses");
    logPrintf("  mechanism::computeConnectionForces failed\n");
    return -1;
  }

  double safety = cfg->checkInternalForces();

  if (safety < minSafety) minSafety = safety;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::checkTermination(void)
// returns 1 on sub-task success, 0 on error, -1 on sub-task failure
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::checkTermination(void) {
  collisionMetric *cdm = getMetricByName(collisionMetric);

  //////////////////////////////
  // check for timeout
  //////////////////////////////

  if (ds->currentTime() > caseStartTime + maxCaseTime ||
      ds->currentTime() > caseStartTime + timeRemaining || timeRemaining < 0) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("*** reached case timeout (%d secs)\n",
                (int)(ds->currentTime() - caseStartTime));
    }
    return -1;
  }

  //////////////////////////////
  // check for base collisions
  //////////////////////////////

  if (dc &&
      ds->currentTime() > lastCollisionCheckTime + collisionCheckInterval &&
      cdm && !cdm->paused) {
    lastCollisionCheckTime = ds->currentTime();
    if (dc->checkCollisions()) {
      if (verboseLevel >= SO_INFO) {
        logPrintf("*** chassis collision\n");
      }
      if (failOnCollision) {
        cdm->evaluate(this);
        return -1;
      }
    }
  }

  //////////////////////////////
  // check for excessive
  // pitch & roll
  //////////////////////////////

  triple baseY = cfg->mech->root->Tdir(triple(0, 1, 0));
  triple baseX = cfg->mech->root->Tdir(triple(1, 0, 0));
  triple gdir = gravityInfluence->acc;
  gdir.normalize();

  double sinAngle = fabs(baseY * gdir);
  double angle = asin(sinAngle) * 180 / M_PI - initialPitch;

  if (angle > maxPitch) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("*** excessive pitch: %.1f deg\n", angle);
    }
    return -1;
  }

  sinAngle = fabs(baseX * gdir);
  angle = asin(sinAngle) * 180 / M_PI;

  if (angle > maxRoll) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("*** excessive roll: %.1f deg\n", angle);
    }
    return -1;
  }

  triple baseLocation = cfg->mech->root->T(0);

  if (fabs(baseLocation(0)) > maxXerror) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("*** excessive X error: %.1fm\n", fabs(baseLocation(0)));
    }
    return -1;
  }
  //////////////////////////////
  // no failure conditions;
  // check for success
  //////////////////////////////

  if (useRearForCompletion) {
    if (baseLocation(1) - baseRearOffset >= goalY) {
      if (verboseLevel >= SO_INFO) {
        logPrintf("*** reached goalY: %.3f (base = %.1f rear offset = %.1f)\n",
                  goalY, baseLocation(1), baseRearOffset);
      }
      return 1;
    }
  } else {
    if (baseLocation(1) - baseYOffset >= goalY) {
      if (verboseLevel >= SO_INFO) {
        logPrintf("*** reached goalY: %.3f  (base = %.1f offset = %.1f)\n",
                  goalY, baseLocation(1), baseRearOffset);
      }
      return 1;
    }
  }
  return 0;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::doSimulation(void)
// return values same as checkTermination()
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::doSimulation(void) {
  int status;
  int foundError;

  if (display) {
    display->init(&cfgs);
    display->readParams(&caseParser);
  }
  deflectionHook->active = 1;

  lastCollisionCheckTime = -1;
  lastStressCheckTime = -1;
  if (ctrl) ctrl->reset();
  ds->reset();
  caseStartTime = ds->currentTime();

  while (!(status = checkTermination())) {
    if (updateDisplay()) {
      status = -1;
      break;
    }
    ds->stepForward(dt, &foundError);
    if (foundError) return 0;
    applyMetrics(&metrics, this, 0, 1);
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("baseY: %.3f %.3f\n", ds->currentTime(), cfg->mech->root->x(1));
    }
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("baseY&\n");
  }

  if (display) display->cleanup();
  timeRemaining -= (ds->currentTime() - caseStartTime);

  return status;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::evaluateInherentMetrics(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::evaluateInherentMetrics(void) {
  int retval = 1;
  int i;
  motorRevolutionMetric *mrm;

  mrm = getMetricByName(motorRevolutionMetric);

  for (i = 0; i < cfg->numEndPoints(); i++) {
    toolModule *m = cfg->getEndPoint(i)->tool;
    if (IS_OF_TYPE(m, wheelModule, 1)) {
      wheelModule *wm = (wheelModule *)m;
      joint *driveJoint = m->tcpPart->l->parentJoint;
      if (!driveJoint) continue;
      if (!IS_OF_TYPE(driveJoint->owner, componentJoint, 1)) continue;
      componentJoint *jtMod = (componentJoint *)driveJoint->owner;

      double distToRevs = jtMod->lim.ratio / (M_PI * 2 * wm->radius);

      double maxRevs = totalTraverseKm * 1000 * distToRevs;

      if (verboseLevel >= SO_INFO) {
        logPrintf("  wheel %d: %.0f revs required for %.1fkm traverse\n", i,
                  maxRevs, totalTraverseKm);
      }

      if (mrm) {
        if (maxRevs > mrm->motorRevsRequired) {
          mrm->motorRevsRequired = maxRevs;
        }
      }
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int roverEvaluator::evaluateConfiguration(void)
//
//////////////////////////////////////////////////////////////////////
int roverEvaluator::evaluateConfiguration(void) {
  int i;
  int status;
  int retval = 1;
  taskCompletionMetric *tcm;
  structuralSafetyMetric *safetyMetric;
  timeMetric *tm;
  int numPassed = 0;
  int numActiveTests = 0;
  double elapsed = 0;

  resetTimer();
  resetMetrics(&metrics);

  tcm = getMetricByName(taskCompletionMetric);
  safetyMetric = getMetricByName(structuralSafetyMetric);
  tm = getMetricByName(timeMetric);

  evaluateInherentMetrics();

  cfg->mech->getState(origState);

  numActiveTests = numTestCases;
  timeRemaining = maxTotalTime;

  for (currentTest = 0; currentTest < numTestCases; currentTest++) {
    status = doNextTest();

    elapsed += ds->currentTime();

    if (!status) {
      // test failed
      logError("roverEvaluator::evaluateConfiguration");
      logPrintf("  error in test %d\n", currentTest);
      retval = 0;
      break;
    }

    if (status == -2) {
      // test was disabled
      numActiveTests--;
      continue;
    }

    if (status > 0)
      numPassed++;
    else if (shortCircuit && status == -1)
      break;
  }

  for (i = 0; i < isize(metrics); i++) {
    getMetric(i)->paused = 0;
  }
  applyMetrics(&metrics, this, 1, 0);

  if (tcm) {
    if (numPassed == 0 || numActiveTests == 0)
      tcm->completed = 0;
    else
      tcm->completed = numPassed / (double)numActiveTests;
  }

  if (numPassed == 0 || numActiveTests == 0) {
    for (i = 0; i < isize(metrics); i++) {
      getMetric(i)->setToWorst();
    }
  } else if (numPassed < numActiveTests) {
    for (i = 0; i < isize(metrics); i++) {
      if (getMetric(i) != tcm) getMetric(i)->setToWorst();
    }
  }

  if (safetyMetric) {
    safetyMetric->minSafety = minSafety;
  }

  if (tm) {
    tm->elapsed = elapsed;
  }

  logPrintf("minSafety: %.3f\n", minSafety);

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int initializeUserEvalDB(void)
//
//////////////////////////////////////////////////////////////////////
int initializeUserroverEvalDB(void) {
  printf("Adding rover eval types.\n");
  fflush(stdout);
  ADD_DB_TYPE(d2kSimulator, roverEvaluator, NULL);
  return 1;
}

MAKE_C_DB_COVER(roverEval);
