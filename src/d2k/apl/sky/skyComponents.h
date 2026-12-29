#ifndef INCskyComponents_h
#define INCskyComponents_h

#ifdef D2K_INTERNAL
#include <mathClasses.h>
#include <d2kComponent.h>
#include <payload.h>
#else
#include <darwin2k/mathClasses.h>
#include <darwin2k/d2kComponent.h>
#include <darwin2k/payload.h>
#endif

class mpoly;
class relativePath;

class trussSegment {
 public:
  mpoly *tube;
  triple p1, p2;
  triple x, y, z;
  quaternion q;

  trussSegment(const triple &P1, const triple &P2, const triple &Z, double d,
               int nfaces);
  ~trussSegment(void);
};

class trussPayload : public payload {
 public:
  double len;
  int tubeFaces;
  double trussThickness;
  double tubeDiameter;
  mpoly *trussPoly;
  trussSegment **segment;

  MAKE_COVER_FUNCTIONS(trussPayload);
  DECLARE_PARENT_CLASS(payload);

  trussPayload(void) { segment = NULL; }
  ~trussPayload(void);

  virtual int readParams(paramParser *parser);
  virtual int simInit(d2kSimulator *ev);
  virtual int readFromFile(void) { return 0; }

  int computeFramePosition(tmatrix &frame, double twist, double roll = 0);
  int setConnectorPosition(double twist = 0, double roll = 0);

  trussSegment *getSegment(void) { return segment[0]; }
};

class trussSection : public payload {
 public:
  double len;
  double h;
  int tubeFaces;
  int numSegments;
  double trussThickness;
  double tubeDiameter;
  mpoly *trussPoly;

  trussSegment **segs;

  MAKE_COVER_FUNCTIONS(trussSection);
  DECLARE_PARENT_CLASS(payload);

  trussSection(void) { segs = NULL; }
  ~trussSection(void);

  virtual int readParams(paramParser *parser);
  virtual int simInit(d2kSimulator *ev);
  virtual int readFromFile(void) { return 0; }

  //////////////////////////////////////////
  // new functions for trussSection
  //////////////////////////////////////////
  int setConnectorPosition(int idx, double d, double twist = 0,
                           double roll = 0);
  int computeFramePosition(tmatrix &frame, int idx, double d, double twist,
                           double roll = 0);

  //
  // convenience functions
  //
  trussSegment *getSegment(int idx) {
    if ((idx > numSegments) || (idx < 0)) return NULL;
    return segs[idx];
  }

  int totalSegments(void) const { return numSegments; }
};

class trussPath {
 public:
  triple viaOffset[2];
  triple approachOffset[2];
  double approachDist;

  quaternion goalQ[2];
  enum { MOVING_BASE = 0, MOVING_END = 1 };
  int verboseLevel;

  triple start;
  triple goal;
  triple dir;
  double len;

  quaternion q;

  trussPath(const triple &Start, const triple &Goal, const quaternion &Q,
            double hOffset, double vOffset, double approachDist,
            double approachAngle, double transitionDist);

  int computeNextTarget(const endPointRec *fixedPt, const endPointRec *movingPt,
                        trussSection *truss, relativePath *p, double stride,
                        int phase, double tol, double angleTol, double vTol,
                        double viaTol);
};

#endif /* INCskyComponents_h */
