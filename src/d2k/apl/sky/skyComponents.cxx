#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <skyComponents.h>
#include <dynoGeometry.h>
#include <paramParser.h>
#include <path.h>

DEFINE_CLASS_ID(trussSection);
DEFINE_CLASS_ID(trussPayload);

//////////////////////////////////////////////////////////////////////
//
// trussSegment stuff
//
//////////////////////////////////////////////////////////////////////
trussSegment::trussSegment(const triple &P1, const triple &P2, const triple &Z,
                           double d, int n) {
  p1 = P1;
  p2 = P2;
  z = Z;

  y = p2 - p1;  // y is along tube axis

  x = y ^ z;  // x is perp. to y and z

  z = x ^ y;  // ensure that z is perpendicular to axis of tube

  x /= abs(x);
  y /= abs(y);
  z /= abs(z);

  tmatrix temp;
  composeTmatrix(temp, x, y, z, 0);
  q = temp;

  tube = new mpoly;

  triple *vert = new triple[2 * n];
  polyhedronFace *f = new polyhedronFace[n + 2];

  tube->npts = 2 * n;
  tube->nfaces = n + 2;
  tube->pts = vert;
  tube->faces = f;
  tube->density = 20000.0;
  tube->setColor(G_GREY2);

  int i;
  for (i = 0; i < n; i++) {
    double theta = i * 2 * M_PI / n;
    vert[i] = p2 + cos(theta) * x * 0.5 * d + sin(theta) * z * 0.5 * d;
    vert[i + n] = p1 + cos(theta) * x * 0.5 * d + sin(theta) * z * 0.5 * d;

    f[i].indices = new int[4];
    f[i].npts = 4;

    f[i].indices[0] = i;
    f[i].indices[1] = (i + 1) % n;
    f[i].indices[2] = n + ((i + 1) % n);
    f[i].indices[3] = n + i;
  }

  // add first end polygon
  f[n].indices = new int[n];
  f[n].npts = n;
  for (i = 0; i < n; i++) {
    f[n].indices[i] = n - i - 1;
  }

  // add second end polygon
  f[n + 1].indices = new int[n];
  f[n + 1].npts = n;
  for (i = 0; i < n; i++) {
    f[n + 1].indices[i] = n + i;
  }
}

trussSegment::~trussSegment(void) {
  // delete tube;  ~payload (called from ~trussSection) will do this
}

//////////////////////////////////////////////////////////////////////
// Functions for generating a trussPayload - a simplified payload
//////////////////////////////////////////////////////////////////////
trussPayload::~trussPayload(void) {
  if (segment) {
    if (segment[0]) delete (segment[0]);
    delete segment;
  }
}

int trussPayload::simInit(d2kSimulator *ev) {
  int i, j;
  triple pts[3];

  len = 0;
  tubeFaces = 16;
  trussThickness = .18;
  tubeDiameter = .048;

  // One segment
  segment = new trussSegment *[1];

  // create geometry

  double segl = .97;     // length of the payload segment
  double initoff = 1.5;  // initial offset of the payload segment
  // double mass = 1e2;     // mass of the payload

  segment[0] = new trussSegment(triple(-1 * initoff, segl, 0),
                                triple(-1 * initoff, -1 * segl, 0),
                                triple(0, 0, 1), tubeDiameter, tubeFaces);
  l->addMPoly(segment[0]->tube, tmatrix::identity);
  l->processPolyGeometry();

  if (verboseLevel >= SO_INFO) {
    printf("payload %s mass = %g\n", label, l->mass);
  }

  connector *c = new connector;
  c->id = 0;
  c->p = NULL;
  connectors->addPtr(c);
  setConnectorPosition(0, 0);

  return payload::simInit(ev);
}

int trussPayload::readParams(paramParser *p) {
  int retval = payload::readParams(p);

  retval &= p->GET_DOUBLE(len);
  retval &= p->GET_DOUBLE(trussThickness);
  retval &= p->GET_DOUBLE(tubeDiameter);
  retval &= p->GET_INT(tubeFaces);

  return retval;
}

int trussPayload::computeFramePosition(tmatrix &t, double twist, double roll) {
  trussSegment *seg = segment[0];
  double l = abs(seg->p2 - seg->p1);
  double d = l / 2;

  printf("l = %f, d = %f\n", l, d);

  composeTmatrix(t, seg->x, seg->y, seg->z, seg->p1 + d * seg->y);
  tmatrix twistRot(0, 0, twist, 0, 0, 0);
  tmatrix rollRot(0, roll, 0, 0, 0, 0);
  t *= rollRot * twistRot;
  return 1;
}

int trussPayload::setConnectorPosition(double twist, double roll) {
  return computeFramePosition(getConnector(0)->frame, twist, roll);
}

//////////////////////////////////////////////////////////////////////
// Functions for generating a trussSection - a walking structure
//////////////////////////////////////////////////////////////////////

trussSection::~trussSection(void) {
  if (segs)
    for (int i = 0; i < 3; i++) {
      delete segs[i];
    }
  delete segs;
}

int trussSection::readParams(paramParser *p) {
  int retval = payload::readParams(p);

  retval &= p->GET_DOUBLE(trussThickness);
  retval &= p->GET_DOUBLE(tubeDiameter);
  retval &= p->GET_INT(tubeFaces);
  retval &= p->GET_INT(numSegments);

  return retval;
}

int trussSection::simInit(d2kSimulator *ev) {
  int i, j;
  triple pts[3];

  len = 0;
  tubeFaces = 16;
  trussThickness = .18;
  tubeDiameter = .048;

  // There are three segments
  segs = new trussSegment *[3];

  ///////////////////////////
  // create geometry
  ///////////////////////////

  int idx = 0;

  double segl = .97;

  int linknum = 5;

  segs[idx++] = new trussSegment(triple(0, 0, 0), triple(linknum * segl, 0, 0),
                                 triple(0, 1, 0), tubeDiameter, tubeFaces);

  segs[idx++] = new trussSegment(triple(linknum * segl, 0, 0),
                                 triple(linknum * segl, linknum * segl, 0),
                                 triple(0, 0, 1), tubeDiameter, tubeFaces);

  segs[idx++] =
      new trussSegment(triple(linknum * segl, linknum * segl, 0),
                       triple(linknum * segl, linknum * segl, linknum * segl),
                       triple(1, 0, 0), tubeDiameter, tubeFaces);

  //////////////////////////////
  // add polyhedra to l
  //////////////////////////////
  if (verboseLevel >= SO_INFO) {
    printf("number of segments: %d\n", idx);
  }

  for (i = 0; i < idx; i++) {
    // add segment polyhedra to l; note that l won't delete it,
    // but ~payload() will
    l->addMPoly(segs[i]->tube, tmatrix::identity);
  }

  ////////////////////////
  // finalize geometry
  ////////////////////////
  l->processPolyGeometry();
  l->mass = 1e6;
  l->Ibody.makeIdentity();
  l->Ibody *= 1e6;
  inverse(l->IbodyInv, l->Ibody);

  if (verboseLevel >= SO_INFO) {
    printf("payload %s mass = %g\n", label, l->mass);
  }

  connector *c = new connector;
  c->id = 0;
  c->p = NULL;
  connectors->addPtr(c);
  setConnectorPosition(0, 0, 0, /*2*tubeDiameter*/ 0);

  return payload::simInit(ev);
}

int trussSection::setConnectorPosition(int idx, double d, double twist,
                                       double roll) {
  return computeFramePosition(getConnector(0)->frame, idx, d, twist, roll);
}

// NOTE: negative distance (d) indicated distance from *end* of segment
int trussSection::computeFramePosition(tmatrix &t, int idx, double d,
                                       double twist, double roll) {
  if (idx < 0 /* || idx >= totalSegments()*/) {
    if (verboseLevel > SO_NONE) {
      printf("error in trussSection::setConnectorPosition():\n");
      printf("  segment index out of range (%d, should be btw 0 and %d)\n", idx,
             totalSegments() - 1);
    }
    return 0;
  }

  trussSegment *seg = segs[idx];
  double l = abs(seg->p2 - seg->p1);
  if (d < 0) d += l;  // neg dist = dist from end of segment

  composeTmatrix(t, seg->x, seg->y, seg->z, seg->p1 + d * seg->y);
  tmatrix twistRot(0, 0, twist, 0, 0, 0);
  tmatrix rollRot(0, roll, 0, 0, 0, 0);
  t *= rollRot * twistRot;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// trussPath stuff
//
//////////////////////////////////////////////////////////////////////
trussPath::trussPath(const triple &Start, const triple &Goal,
                     const quaternion &Q, double hOffset, double vOffset,
                     double ApproachDist, double approachAngle,
                     double transitionDist) {
  start = Start;
  goal = Goal;
  q = Q;
  dir = goal - start;
  len = abs(dir);
  dir /= len;

  goal -= transitionDist * dir;
  len -= transitionDist;
  approachDist = ApproachDist;

  viaOffset[0] = q * triple(-hOffset, 0, vOffset) * (~q);
  viaOffset[1] = q * triple(hOffset, 0, vOffset) * (~q);
  goalQ[0] = q * quaternion(cos(-approachAngle / 2.0),
                            sin(-approachAngle / 2.0) * triple(0, 1, 0));
  goalQ[1] = q * quaternion(cos(approachAngle / 2.0),
                            sin(approachAngle / 2.0) * triple(0, 1, 0));

  approachOffset[0] = (goalQ[0]) * triple(0, 0, approachDist) * (~(goalQ[0]));
  approachOffset[1] = (goalQ[1]) * triple(0, 0, approachDist) * (~(goalQ[1]));
}

int trussPath::computeNextTarget(const endPointRec *fixedPt,
                                 const endPointRec *movingPt,
                                 trussSection *truss, relativePath *p,
                                 double stride, int phase, double tol,
                                 double angleTol, double vTol, double viaTol) {
  triple wstart = truss->l->T(start);
  triple wgoal = truss->l->T(goal);
  triple wdir = truss->l->Q * dir * (~truss->l->Q);

  int retval = 1;  // by default we won't reach goal this step
  double currentDist = (fixedPt->xworld - wstart) * wdir;
  double liftDist = (movingPt->xworld - wstart) * wdir;
  if (verboseLevel >= SO_INFO) {
    printf("currentDist: %.3f\n", currentDist);
    printf("liftDist: %.3f\n", currentDist);
  }

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(wstart);
    PRINT_TRIPLE(wgoal);
    PRINT_TRIPLE(wdir);
    PRINT_QUATERNION(truss->l->Q);
  }
  p->reset();
  p->np = 4;

  ///////////////////
  // deproach point
  ///////////////////
  p->waypt[0] =
      wstart + wdir * liftDist +
      movingPt->qworld * triple(0, 0, approachDist) * (~movingPt->qworld);
  // truss->l->Q*approachOffset[phase]*(~truss->l->Q);
  p->orientation[0] = (~truss->l->Q) * movingPt->qworld;
  p->stopAtPoint[0] = 0;

  ///////////////////
  // target point
  ///////////////////
  // note: swap these two if-clauses for a demonstration of zeno's paradox
  if (currentDist + stride > len) {
    if (verboseLevel >= SO_INFO) {
      printf("final step.\n");
    }
    stride = len - currentDist;
    retval = 0;
  } else if (currentDist + 2 * stride > len) {
    if (verboseLevel >= SO_INFO) {
      printf("penultimate step.\n");
    }
    stride = (len - currentDist) / 2;
  }

  p->waypt[3] = wstart + (currentDist + stride) * wdir;
  p->orientation[3] = goalQ[phase];
  p->stopAtPoint[3] = 1;

  ///////////////
  // via point
  ///////////////
  p->waypt[1] = wstart + wdir * currentDist +
                (truss->l->Q * viaOffset[phase] * (~truss->l->Q));
  p->orientation[1] = goalQ[phase];
  p->stopAtPoint[1] = 0;

  ///////////////////
  // approach point
  ///////////////////
  p->waypt[2] =
      p->waypt[3] + truss->l->Q * approachOffset[phase] * (~truss->l->Q);
  p->orientation[2] = goalQ[phase];
  p->stopAtPoint[2] = 1;

  // waypoint calculations were in world coords; need to convert back
  // to truss's coords (note that orientations are already in truss coords
  for (int i = 0; i < 4; i++) {
    triple pt;
    quaternion Q;
    p->waypt[i] = truss->l->Tinv(p->waypt[i]);
    if (!p->useSameTol) {
      p->tol[i] = tol;
      p->vTol[i] = vTol;
      p->angleTol[i] = angleTol;
    }

    if (verboseLevel >= SO_DEBUG) {
      printf("\n---waypoint %d---\n", i);
      PRINT_TRIPLE(p->waypt[i]);
      PRINT_QUATERNION(p->orientation[i]);
      p->getPoint(i, pt, Q);
      PRINT_TRIPLE(pt);
      PRINT_MATRIX(matrix(Q));
    }
  }
  if (p->useSameTol) {
    p->tol[0] = tol;
    p->vTol[0] = vTol;
    p->angleTol[0] = angleTol;
  } else {
    p->tol[0] = tol * 2;
    p->tol[1] = viaTol;
    p->angleTol[1] = 10.0 * M_PI / 180.0;
  }

  return retval;
}
