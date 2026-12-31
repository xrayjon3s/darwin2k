#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include "skyComponents.h"
#include <dynoGeometry.h>
#include <paramParser.h>

DEFINE_CLASS_ID(trussSection);
DEFINE_CLASS_ID(trussPayload);

namespace {

/// the density that n solid tubes with a total mass have
double tubeDensity(double mass, int n, double len, double diameter, int faces) {
  // the cross-section is a regular polygon
  const double area = faces * sin(2 * M_PI / faces) * diameter * diameter / 8;
  return mass / (n * len * area);
}

int checkTubes(const payload *pl, double len, double diameter, double mass,
               int faces) {
  if (len > 0 && diameter > 0 && mass > 0 && faces >= 3) return 1;
  logError("checkTubes");
  logPrintf("  %s: bad dimensions.\n", pl->label.c_str());
  return 0;
}

/// the pose of a hand on a tube
void computeHandPose(tmatrix &t, const trussSegment &seg, double d,
                     double twist, double roll) {
  composeTmatrix(t, seg.x, seg.y, seg.z, seg.p1 + d * seg.y);
  t *= tmatrix(0, roll, 0, 0, 0, 0) * tmatrix(0, 0, twist, 0, 0, 0);
}

}  // namespace

//////////////////////////////////////////////////////////////////////
// trussPayload
//////////////////////////////////////////////////////////////////////
int trussPayload::readParams(paramParser *p) {
  int retval = payload::readParams(p);

  retval &= p->GET_QUANTITY(len, "m");
  retval &= p->GET_QUANTITY(tubeDiameter, "m");
  retval &= p->GET_QUANTITY(mass, "kg");
  p->QGET_INT(tubeFaces);

  return retval && createGeometry();
}

int trussPayload::createGeometry(void) {
  if (!checkTubes(this, len, tubeDiameter, mass, tubeFaces)) return 0;

  segment = std::make_unique<trussSegment>(
      triple(0, -len / 2, 0), triple(0, len / 2, 0), triple(0, 0, 1),
      tubeDiameter, tubeFaces,
      tubeDensity(mass, 1, len, tubeDiameter, tubeFaces));

  auto as = std::make_unique<assembly>();
  part *tube = as->addPart(std::make_unique<part>());
  as->root = tube;
  tube->addMPoly(std::move(segment->tube));

  connector *c = tube->addConnector(0);
  connectors.push_back(c);
  as->addConnector(c);
  computeFramePosition(c->frame, 0, 0);

  ownedMech = assembly::connectParts(std::move(as), mechanism::FREE_BASE);
  if (!ownedMech) return 0;
  m = ownedMech.get();
  l = m->root;
  return 1;
}

int trussPayload::computeFramePosition(tmatrix &t, double twist, double roll) {
  computeHandPose(t, *segment, len / 2, twist, roll);
  return 1;
}

//////////////////////////////////////////////////////////////////////
// trussSection
//////////////////////////////////////////////////////////////////////
int trussSection::readParams(paramParser *p) {
  int retval = payload::readParams(p);

  retval &= p->GET_QUANTITY(len, "m");
  retval &= p->GET_QUANTITY(tubeDiameter, "m");
  retval &= p->GET_QUANTITY(mass, "kg");
  p->QGET_INT(tubeFaces);

  return retval && createGeometry();
}

int trussSection::createGeometry(void) {
  if (!checkTubes(this, len, tubeDiameter, mass, tubeFaces)) return 0;

  const double density =
      tubeDensity(mass, NUM_SEGMENTS, len, tubeDiameter, tubeFaces);
  const triple corners[] = {triple(0, 0, 0), triple(len, 0, 0),
                            triple(len, len, 0), triple(len, len, len)};
  // the side of each of the tubes that the robot walks on
  const triple sides[] = {triple(0, 1, 0), triple(0, 0, 1), triple(1, 0, 0)};

  auto as = std::make_unique<assembly>();
  part *structure = as->addPart(std::make_unique<part>());
  as->root = structure;

  for (int i = 0; i < NUM_SEGMENTS; i++) {
    segs[i] = std::make_unique<trussSegment>(
        corners[i], corners[i + 1], sides[i], tubeDiameter, tubeFaces, density);
    structure->addMPoly(std::move(segs[i]->tube));
  }

  connector *c = structure->addConnector(0);
  connectors.push_back(c);
  as->addConnector(c);
  setConnectorPosition(0, 0);

  ownedMech = assembly::connectParts(std::move(as), mechanism::FREE_BASE);
  if (!ownedMech) return 0;
  m = ownedMech.get();
  l = m->root;
  return 1;
}

int trussSection::setConnectorPosition(int idx, double d, double twist,
                                       double roll) {
  return computeFramePosition(getConnector(0)->frame, idx, d, twist, roll);
}

int trussSection::computeFramePosition(tmatrix &t, int idx, double d,
                                       double twist, double roll) {
  const trussSegment *seg = getSegment(idx);
  if (!seg) {
    logError("trussSection::computeFramePosition");
    logPrintf("  segment index out of range (%d, should be btw 0 and %d)\n",
              idx, NUM_SEGMENTS - 1);
    return 0;
  }

  computeHandPose(t, *seg, d < 0 ? len + d : d, twist, roll);
  return 1;
}
