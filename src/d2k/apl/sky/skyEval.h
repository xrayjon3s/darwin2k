#ifndef INCskyEval_h
#define INCskyEval_h

#include "trussWalker.h"

class trussSection;
class trussPayload;

/** Assembly of a space structure: a robot with three hands grabs a tube, and
 * carries it along the three tubes of a trussSection. It walks with the first
 * two hands, and holds the payload with the third one.
 * <p>
 * Requires a trussSection, a trussPayload, and two relativePaths with the
 * labels "gaitPath" and "payloadPath", in addition to what a trussWalker needs.
 * <p>
 * <u>File variables</u>, in addition to trussWalker's:
 * <ul>
 * <li>double graspWeight; for the taskCompletionMetric: the relative weight of
 * grabbing the payload
 * <li>double pullWeight; that of moving the payload along each tube
 * <li>double dragDist; the distance between the payload and the tube that the
 * robot walks on
 * <li>double dragAngle0, dragAngle1, dragAngle2; the direction of the payload
 * from each tube, as an angle around it
 * <li>double grabApproach; the distance from which the hand approaches the
 * payload
 * <li>double grabAngle; the direction for that, as an angle around the payload
 * <li>double transitionReach = 1; how far from the start of the next tube the
 * robot takes hold of it
 * <li>double twistAngle1 = 0, twistAngle2 = 0; how the hands hold the second
 * and third tubes: 0 or 180 degrees around the axis of the hand
 * <li>double pullMargin = approachDist; the distance of the payload from the
 * start and the end of each tube
 * <li>int numSegments = 3; how many of the tubes to walk along
 * </ul>
 * Each of them can also be a task parameter, except for the weights and
 * numSegments.
 */
class skyEvaluator : public trussWalker {
 public:
  double graspWeight = 0, pullWeight = 0;
  double dragDist = 0;
  double dragAngle[3] = {0, 0, 0};
  double grabApproach = 0;
  double grabAngle = 0;
  double transitionReach = 1;
  /// always 0 for the first tube
  double twistAngle[3] = {0, 0, 0};
  /// negative: use approachDist
  double pullMargin = -1;
  int numSegments = 3;

  trussSection *structure = NULL;
  trussPayload *beam = NULL;
  relativePath *payloadPath = NULL;
  /// the hand for the payload
  endPointRec *payloadPt = NULL;

  MAKE_COVER_FUNCTIONS(skyEvaluator);
  DECLARE_PARENT_CLASS(trussWalker);

  virtual int readParams(const char *fname);
  virtual int init(std::vector<configuration *> *cfgs);
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);
  virtual int evaluateConfiguration(void);
  virtual int postComponentCreationHook(void);

  virtual payload *findTruss(void);
  virtual int numWalkingHands(void) const { return 2; }

  //////////////////////////////
  // new methods
  //////////////////////////////

  /** moves from the pose that all joints are 0 in to one that the robot can
   * start in, without simulating it */
  int takeInitialPose(void);
  /// reaches for the payload and takes it
  int grabPayload(void);
  /** starts moving the payload along a tube, from one end to the other. This
   * takes place while the robot walks. */
  void startPull(int segment);
  /** walks along a tube from the given distance, and then waits until the
   * payload is at its end */
  int carryPayload(int segment, double start);
  /// moves the free hand to the next tube
  int moveToSegment(int segment);

 private:
  /// a point of the payload's path, which is relative to the truss
  void setPayloadPoint(int i, int segment, double dist);
  void setTolerances(relativePath *path);
};

#endif /* INCskyEval_h */
