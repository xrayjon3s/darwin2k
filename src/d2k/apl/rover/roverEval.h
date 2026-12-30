//######################################################################
//
// Copyright (C) 2001 Chris Leger
//
//######################################################################

/*MAKEDOC++ */
#ifndef INCroverEval_h
#define INCroverEval_h

#ifdef D2K_INTERNAL
#include <dynoCollision.h>
#include <evaluator.h>
#include <simUpdateHook.h>
#include <paramParser.h>
#else
#include <darwin2k/dynoCollision.h>
#include <darwin2k/evaluator.h>
#include <darwin2k/simUpdateHook.h>
#include <darwin2k/paramParser.h>
#endif

class roverController;
class terrainGenerator;
class terrainModel;
class terrainMaterial;

/** Class for evaluating rover performance on a variety of terrain test cases.
 * A <a href="terrainGenerator.html">terrainGenerator</a> is used to create
 * terrain for several types of tests, and terrain objects can also be read
 * from a file.  The different test types supported by the roverEvaluator are:
 *
 * <ul>
 * <li> fromFile - terrain objects are read from a file
 * <li> stepTest - positive and negative step and impulse obstacles,
 * both half- and full-vehicle width
 * <li> slopeTest - sloped, smooth terrain
 * <li> distributionTest - terrain is generated from one of several
 * stochastic rock distributions
 * </ul>
 * The step and distribution tests can also have slopes imposed on them by
 * altering the gravity vector.  The parameters describing each test are
 * described below under "Test case file".
 *
 * <p>
 *
 * <u>P-file parameters</u>
 * <ul>
 * <li>char testCaseFile[] - Filename of the p-file containing test-case
 *    descriptions.  (<em>required</em>)
 * <li>double totalTraverseKm - Total desired traverse length; used for
 *    computing number of motor revolutions
 * </ul>
 *
 * <p>
 *
 * <u>Test case file</u>
 * Parameters describing each test case are read
 * from the file specified by 'testCaseFile' in the evaluator p-file.
 * Parameters can be specified in the global context of the p-file, or
 * in the case-specific context (e.g. #testCase2 for test 2).  Values
 * specified in the case-specific context override those in the global
 * context. <p>
 * The parameters are:
 * <ul>
 * <li>int numTestCases - The number of test cases. This must be specified
 *                        in the global context (<em>required</em>)
 * <li>triple initPos - initial position of the rover's base
 *                      (<em>required</em>)
 * <li>quaternion initQ - initial orientation of the rover's base
 *                        (<em>required</em>)
 * <li>double maxCaseTime - maximum time allotted for the test
 *                          (<em>required</em>)
 * <li>double terrainSizeX - X size of the terrain model, in meters
 * <li>double terrainSizeY - Y size of the terrain model, in meters
 * <li>double terrainOrigin - origin of the terrain model, in world coordinates
 * <li>double groundMuS - static coefficient of friction for ground objects
 * <li>double groundMuD - dynamic coefficient of friction for ground objects
 * <li>double rockMuS - static coefficient of friction for rock objects
 * <li>double rockMuD - dynamic coefficient of friction for rock objects
 * <li>int failOnCollision - (0 or 1) indicates whether simulation should be
 * terminated when a chassis-terrain collision is detected
 * <li>double collisionCheckInterval - Maximum time (in seconds) between
 * checks for chassis-terrain collisions
 * <li>double stressCheckInterval - Maximum time (in seconds) between checks
 * for structural safety factor
 * <li>int useRearForCompletion - (0 or 1) indicates whether rear of vehicle
 * should be checked against goalY to determine successful completion
 * <li>double goalY - the "finish line": when the front or rear of the vehicle
 * reaches this Y coordinate, the simulation will be terminated
 * <li>double maxXerror - the maximum allowable deviation of the base's X
 * coordinate.  If the absolute value of the base's X coordinate is ever larger
 * than this, the simulation will be terminated
 * <li>double maxRoll - The maximum allowable vehicle roll
 * <li>double maxPitch - The maximum allowable vehicle pitch
 * <li>double driveSpeed - Desired driving speed
 * <li>double driveAcc - Desired acceleration/deceleration
 * <li>double levelBody - (0 or 1) Indicates whether the evaluator should
 * attempt to level the rover's body at the beginning of simulation
 * <li>char activeMetrics[] - a string containing the indices of the metrics
 * that should be used in the test, separated by single spaces.
 * </ul>
 * <p>
 * In addition, each specific test type has its own parameters:
 * <p>
 * <u>fromFile</u>
 * <ul>
 * <li>char terrainFile[] - The name of the file containing the terrain
 * geometry, in the format used by <a href="daReadObstacles.2.html">
 * daReadObstacles</a>
 * <li>int addSlope - (0 or 1) Determines whether the gravity vector
 * should be altered to impose a slope.
 * <li>double slope - The steepness (in degrees, with 0 being horizontal) of
 * the slope; used only when addSlope is 1.
 * <li>double slopeHeading - The direction of the slope.  90 or 270 indicates
 * a pure cross-slope
 * </ul>
 * <p>
 * <u>stepTest</u>
 * <ul>
 * <li>double stepStart - starting Y coordinate of the step (<em>required</em>)
 * <li>double stepHeight - height (positive) or depth (negative) of the
 * step obstacle (<em>required</em>)
 * <li>double stepLength - length of the obstacle.  If stepLength <= 0,
 * then the obstacle will be a step rather than an impulse.
 * <li>int useFullWidth - (0 or 1) Determines whether the obstacle will be
 * the full width of the vehicle, or will only extend in the negative X
 * direction from the vehicle center.
 * <li>int obsType - Determines whether the obstacles are created as
 * boxes (0) or ellipsoids (1).
 * <li>int addSlope - (0 or 1) Determines whether the gravity vector
 * should be altered to impose a slope.
 * <li>double slope - The steepness (in degrees, with 0 being horizontal) of
 * the slope; used only when addSlope is 1.
 * <li>double slopeHeading - The direction of the slope.  90 or 270 indicates
 * a pure cross-slope
 * </ul>
 *
 * <p>
 *
 * <u>slopeTest</u>
 * <ul>
 * <li>double slope - The steepness (in degrees, with 0 being horizontal) of
 * the slope; used only when addSlope is 1.
 * <li>double slopeHeading - The direction of the slope.  90 or 270 indicates
 * a pure cross-slope
 * </ul>
 *
 * <p>
 *
 * <u>distributionTest</u>
 * <ul>
 * <li>enum distType { COVERAGE_10, COVERAGE_20, COVERAGE_30, COVERAGE_40 } -
 * the type of rock distribution.  COVERAGE_10 means that 10% of the surface
 * is covered by rock; the meaning of the other selections is left as
 * an exercise to the reader.  Rock sizes for a particular distribution are
 * governed by models from Golombek, Rapp, Benard, and others at JPL.
 * <li>double minRockDiameter - the minimum diameter rock to add
 * <li>double maxRockDiameter - the maximum diameter rock to add
 * <li>int randomSeed - an optional seed for the random number generator
 * <li>int addSlope - (0 or 1) Determines whether the gravity vector
 * should be altered to impose a slope.
 * <li>double slope - The steepness (in degrees, with 0 being horizontal) of
 * the slope; used only when addSlope is 1.
 * <li>double slopeHeading - The direction of the slope.  90 or 270 indicates
 * a pure cross-slope
 * </ul>
 */

class roverEvaluator : public evaluator {
 public:
  /// constructor
  roverEvaluator(void);

  /// destructor
  ~roverEvaluator(void);

  /// @name Initialization data
  //@{

  /// initial position of the rover's base
  triple initPos;

  /// initial orientation of the rover's base
  quaternion initQ;

  /// Parser for the test cases
  paramParser caseParser;

  /// X size of the terrain model, in meters
  double terrainSizeX;

  /// Y size of the terrain model, in meters
  double terrainSizeY;

  /// origin of the terrain model, in world coordinates
  triple terrainOrigin;

  /// Heading (Z rotation) of the terrain model
  double terrainRotation;

  /// static coefficient of friction for ground objects
  double groundMuS;

  /// dynamic coefficient of friction for ground objects
  double groundMuD;

  /// static coefficient of friction for rock objects
  double rockMuS;

  /// dynamic coefficient of friction for rock objects
  double rockMuD;

  /// The number of test cases
  int numTestCases;

  /// maximum time allotted for the test
  double maxCaseTime;

  /// maximum time allotted for all tests
  double maxTotalTime;

  /// Filename of the p-file containing test-case  descriptions.
  char testCaseFile[200];

  /** indicates whether simulation should be terminated when a
   * chassis-terrain collision is detected
   */
  int failOnCollision;

  /** indicates whether the evaluation should be stopped when any single
   * test fails
   */
  int shortCircuit;

  /// Maximum time (in seconds) between  checks for chassis-terrain collisions
  double collisionCheckInterval;

  /// Maximum time (in seconds) between checks for structural safety factor
  double stressCheckInterval;

  /** Total desired traverse length; used for computing number of
   * motor revolutions
   */
  double totalTraverseKm;

  /** The "finish line": when the front axle of the vehicle
   * reaches this Y coordinate, the simulation will be terminated
   */
  double goalY;

  /// The maximum allowable vehicle roll
  double maxRoll;

  /// The maximum allowable vehicle pitch
  double maxPitch;

  /// the maximum allowable deviation of the base's X
  double maxXerror;

  /// Desired driving speed
  double driveSpeed;

  /// Desired acceleration/deceleration
  double driveAcc;

  /** Indicates whether the rover should be leveled by computing a pitch
   * angle between the frontmost and rearmost wheels and compensating
   * for the pitch
   */
  int levelBody;

  //@}

  /// @name State variables and derived values
  //@{

  /// the index of the current test
  int currentTest;

  /// time of the last collision check
  double lastCollisionCheckTime;

  /// simulation time at the start of the case
  double caseStartTime;

  /// total time left for the simulation
  double timeRemaining;

  /// initial rover state
  vector origState;

  /** initial Y offset of the base so that the front axle of the
   * wheel is at initPos(1)
   */
  double baseYOffset;

  /** distance from center of base to rear axle
   */
  double baseRearOffset;

  /** initial offset of the base so that at least one wheel is touching
   * the terrain
   */
  double baseZOffset;

  /** indicates whether front or rear of rover should be used for determining
   * when goalY is reached
   */
  int useRearForCompletion;

  /// Rotation to level the body
  quaternion pitchQ;

  /// initial pitch angle after leveling body
  double initialPitch;

  /// the dynoContactor used for computing collisions
  dynoContactor *dc;

  /// time of last structural check
  double lastStressCheckTime;

  /// minimum structural safety factor measured so far
  double minSafety;

  /// list of links with tools attached, used for collision detection
  std::vector<link *> toolLinks;

  /// the material to use for rocks
  std::unique_ptr<terrainMaterial> rockMaterial;

  /// the material to use for soil
  std::unique_ptr<terrainMaterial> soilMaterial;

  /// list of metrics being used for the current test case
  std::vector<int> activeMetrics;

  //@}

  /// @name d2kComponents and dynoComponents

  //@{

  /** a hook for checking structural safety after the robot's dynamics have
   * been computed; calls checkStresses()
   */
  postAccelHook *deflectionHook;

  /** The terrain model found in the list of d2kComponents.  A terrain
   * model must be specified in the p-file.
   */
  terrainModel *tmod;

  /** The terrain generator found in the list of d2kComponents (optional).
   * If no terrainGenerator is specified, then the only type of testing
   * allowed is "terrainTest".
   */
  terrainGenerator *tgen;

  /// A controller for the rover (optional)
  roverController *ctrl;
  //@}

  MAKE_COVER_FUNCTIONS(roverEvaluator);
  DECLARE_PARENT_CLASS(evaluator);

  //########################################
  // methods inheritied from evaluator()
  //########################################

  virtual int readParams(const char *fname);
  virtual int postComponentCreationHook(void);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int cleanup(void);
  virtual int evaluateConfiguration(void);

  //########################################
  // new methods for roverEvaluator
  //########################################

  /// Reads parameters common to all test cases
  virtual int readStandardParams(int whichCase);

  /// Performs initialization common to all test cases
  virtual int initStandardParams(void);

  /// Performs the next test
  virtual int doNextTest(void);

  /// Checks termination conditions
  virtual int checkTermination(void);

  /// Main simulation loop for each test
  virtual int doSimulation(void);

  /// Simulates vehicle on step obstacles
  virtual int stepTest(void);

  virtual int steeringTest(void);

  /// Simulates vehicle on sloped, smooth terrain
  virtual int slopeTest(void);

  /// Simuates the vehicle on terrain read from a file
  virtual int terrainTest(void);

  /// Simulates the vehicle on a stocastically-generated terrain model
  virtual int distributionTest(void);

  /// Evaluates metrics that are inherent properties of the vehicle
  virtual int evaluateInherentMetrics(void);

  /// Checks structural safety factors, saving the minimum in minSafety
  virtual double checkStresses(void);

  /// Callback for the postAccelHook; calls checkStresses()
  static int deflectionCB(synObject *ev);

  virtual int computeInitialPose(void);
};

#endif /* INCroverEval_h */
