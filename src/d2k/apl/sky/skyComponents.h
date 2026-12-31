#ifndef INCskyComponents_h
#define INCskyComponents_h

#include "trussPath.h"

#ifdef D2K_INTERNAL
#include <memory>
#include <vector>
#include <mathClasses.h>
#include <payload.h>
#else
#include <darwin2k/mathClasses.h>
#include <darwin2k/payload.h>
#endif

/** A tube for the robot to carry, with its center at the payload's origin.
 * It is along the y axis, and hands take it from the +z side.
 * <p>
 * <u>File variables</u>, in addition to payload's:
 * <ul>
 * <li>double len; length
 * <li>double tubeDiameter;
 * <li>double mass;
 * <li>int tubeFaces = 16;
 * </ul>
 */
class trussPayload : public payload {
 public:
  double len = 0;
  int tubeFaces = 16;
  double tubeDiameter = 0;
  double mass = 0;

  MAKE_COVER_FUNCTIONS(trussPayload);
  DECLARE_PARENT_CLASS(payload);

  virtual int readParams(paramParser *parser);
  virtual int readFromFile(void) { return 0; }

  int createGeometry(void);
  /** computes the pose of a hand that holds the tube at its center.
   * @param roll the angle of the hand around the tube */
  int computeFramePosition(tmatrix &frame, double twist, double roll = 0);

  const trussSegment *getSegment(void) const { return segment.get(); }

 private:
  std::unique_ptr<trussSegment> segment;
};

/** A structure to walk on: three tubes of the same length, each of which is
 * perpendicular to the others. The first one is along the x axis, the second
 * one parallel to y, and the third one parallel to z.
 * <p>
 * <u>File variables</u>, in addition to payload's:
 * <ul>
 * <li>double len; length of each of the tubes
 * <li>double tubeDiameter;
 * <li>double mass;
 * <li>int tubeFaces = 16;
 * </ul>
 */
class trussSection : public payload {
 public:
  enum { NUM_SEGMENTS = 3 };

  double len = 0;
  int tubeFaces = 16;
  double tubeDiameter = 0;
  double mass = 0;

  MAKE_COVER_FUNCTIONS(trussSection);
  DECLARE_PARENT_CLASS(payload);

  virtual int readParams(paramParser *parser);
  virtual int readFromFile(void) { return 0; }

  int createGeometry(void);
  int setConnectorPosition(int idx, double d, double twist = 0,
                           double roll = 0);
  /** computes the pose of a hand that holds on to a tube.
   * @param d the distance from the start of the tube, or if it is negative,
   * from its end
   * @param roll the angle of the hand around the tube */
  int computeFramePosition(tmatrix &frame, int idx, double d, double twist,
                           double roll = 0);

  /// returns one of the tubes, or NULL
  const trussSegment *getSegment(int idx) const {
    return idx < 0 || idx >= NUM_SEGMENTS ? NULL : segs[idx].get();
  }

 private:
  std::unique_ptr<trussSegment> segs[NUM_SEGMENTS];
};

#endif /* INCskyComponents_h */
