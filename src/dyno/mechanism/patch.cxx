//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330,
// Boston, MA  02111-1307, USA.
//
// CVS ID:
//   $Id: patch.cxx,v 1.8 2003/01/08 05:05:18 xrayjones Exp $
//
// Change history:
//   $Log: patch.cxx,v $
//   Revision 1.8  2003/01/08 05:05:18  xrayjones
//   Syncing
//
//   Revision 1.7  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop
#include <intersect.h>
#include <patch.h>
#include <dynoCollision.h>

#define USE_CHECKS 0
#define DEBUG_OUTPUT 1
#define STUPID_PATCHES 1

const double pointDistThresh = 0.002;  // 2 mm
const double pointAngThresh = 10.0 * M_PI / 180.0;
const double pointDistThreshSq = pointDistThresh * pointDistThresh;

static int outputFileIdx = 0;

void writePatches(int fileIdx, ptrList *patches, tmatrix *wtw);

// handy place to tell your debugger to stop
void _pbreak(void) { logPrintf("At breakpoint.\n"); }

static inline void checkBreakpoint(void) {
#if DEBUG_OUTPUT
  if (patchVerboseLevel >= SO_DEBUG)
    logPrintf("patchDebugCount: %d\n", patchDebugCount);
  patchDebugCount++;
  if (patchBreakpoint >= 0 && patchDebugCount >= patchBreakpoint) {
    patchVerboseLevel = SO_DEBUG;
    _pbreak();
    if (patchWriteFiles < 0) patchWriteFiles = -patchWriteFiles;
  }
#endif
}

//////////////////////////////////////////////////////////////////////
//
// methods for contactPatch
//
//////////////////////////////////////////////////////////////////////

contactPatch::contactPatch(int id, ptrList *IList, int computeWheelProps) {
  int i = 0;

  idx = id;
  ilist = *IList;

  n = pt = 0;
  depth = area = 0;
  contactsOutside = contactsInside = 0;
  mergeCW = mergeCCW = 0;
  i1 = i2 = e1 = e2 = 0;
  a1 = a2 = 0;

  intersection *is = (intersection *)(ilist.list[0]);

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("new patch: %d\n", idx);
  }

  if (computeWheelProps) {
    if (is->t) {
      // non-coplanar triangles; should be 2 intersections

      // initialize angle bounds
      a1 = 1000;
      a2 = -1000;

      for (i = 0; i < ilist.n; i++) {
        is = (intersection *)(ilist.list[i]);
        // nt is normal vector for terrain triangle (t2)
        triple nt = is->n2;
        // nw is normal vector for wheel triangle (t1)
        triple nw = is->n1;
        double cz = crossz(nt, nw);

#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) {
          logPrintf("%d: ang = %.3f\n", i, is->a);
          PRINT_TRIPLE(nt);
          logPrintf("  ");
          PRINT_TRIPLE(is->pt);
          logPrintf("  cz: %.3f\n", cz);
        }
#endif

        if (is->a < a1) {
          a1 = is->a;
          i1 = is;
          if (cz < 0)
            mergeCCW = 1;
          else
            mergeCCW = 0;
        }
        if (is->a > a2) {
          a2 = is->a;
          i2 = is;
          if (cz > 0)
            mergeCW = 1;
          else
            mergeCW = 0;
        }
      }

      // check to see if angle is > 180 degrees; these are intersections
      // btw same pair of triangles, so an angle > 180 means we've wrapped
      // around. in this case, swap the bounds.
      if (a2 - a1 > M_PI) {
        double temp = a1;
        a1 = a2;
        a2 = temp;
        intersection *itemp = i1;
        i1 = i2;
        i2 = itemp;
      }
      e1 = i1;
      e2 = i2;
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("non-coplanar\n");
      }
    } else {
      // coplanar triangles
      a1 = a2 = is->a;
      i1 = i2 = is;
      e1 = e2 = 0;  // this patch is not open-ended
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("--coplanar--\n");
        logPrintf("1st ang = %.3f\n", i, is->a);
      }

      for (i = 1; i < ilist.n; i++) {
        is = (intersection *)(ilist.list[i]);

        if (patchVerboseLevel >= SO_DEBUG) {
          logPrintf("%d ang = %.3f\n", i, is->a);
        }
        if (is->a < a1) {
          if (is->a > a1 - M_PI) {
            // simple case; is->a is closest to a1
            a1 = is->a;
            i1 = is;
#if DEBUG_OUTPUT
            if (patchVerboseLevel >= SO_DEBUG) logPrintf("[1] a1: %.3f\n", a1);
#endif
          } else {
            // we should consider is->a as possible replacement for a2
            if (a2 > a1) {
              // no wrap-around in current interval; is->a is new a2
              a2 = is->a;
              i2 = is;
#if DEBUG_OUTPUT
              if (patchVerboseLevel >= SO_DEBUG)
                logPrintf("[2] a2: %.3f\n", a2);
#endif
            } else {
              // there is wrap-around; we have to compare is->a to a2
              if (is->a > a2) {
                a2 = is->a;
                i2 = is;
#if DEBUG_OUTPUT
                if (patchVerboseLevel >= SO_DEBUG) {
                  logPrintf("[3] a2: %.3f\n", a2);
                }
#endif
              }
            }
          }
        } else if (is->a > a2) {
          if (is->a < a2 + M_PI) {
            // simple case; is->a is closest to a2
            a2 = is->a;
            i2 = is;
#if DEBUG_OUTPUT
            if (patchVerboseLevel >= SO_DEBUG) logPrintf("[4] a2: %.3f\n", a2);
#endif
          } else {
            // have to check is->a against a1
            if (a2 > a1) {
              // no wrap-around in current interval; is->a is new a1.
              // note that we've already checked is->a against a1 for
              // the simple case (i.e. is->a < a1) above, so we don't
              // need to do it again here
              a1 = is->a;
              i1 = is;
#if DEBUG_OUTPUT
              if (patchVerboseLevel >= SO_DEBUG) {
                logPrintf("[5] a1: %.3f\n", a1);
              }
#endif
            }
          }
        }
      }
    }

    if (patchVerboseLevel >= SO_DEBUG) {
      logPrintf("final props:\n");
      logPrintf("  [%.3f, %.3f]\n", a1, a2);
      logPrintf("  i1: %p  i2: %p\n", i1, i2);
      logPrintf("  e1: %p  e2: %p\n", e1, e2);
      logPrintf("  mergeCW: %d\n", mergeCW);
      logPrintf("  mergeCCW: %d\n", mergeCCW);
    }
  }
}

contactPatch::~contactPatch(void) {}

void contactPatch::print(void) {
  logPrintf("### patch %d ###\n", idx);
  logPrintf("  [%.3f, %.3f]\n", a1, a2);
  logPrintf("  i1: %p  i2: %p\n", i1, i2);
  logPrintf("  e1: %p  e2: %p\n", e1, e2);
  logPrintf("  mergeCW: %d\n", mergeCW);
  logPrintf("  mergeCCW: %d\n", mergeCCW);
}

// assumes that *other starts CW from *this
int contactPatch::mergeCWPatch(contactPatch *other) {
  int i;

  if (other == this) {
    logError("contactPatch::mergeCWPatch");
    logPrintf("merging patch with itself: %d\n", idx);
    print();
    return -1;
  }

  // first, add intersections to our list and change their region IDs
  for (i = 0; i < other->ilist.n; i++) {
    intersection *is = other->getIntersection(i);
    is->region = idx;
    ilist.addPtr(is);
  }
  other->ilist.clear();

  // update interval - union of both
  if (other->a2 > a2) {
    a2 = other->a2;
    i2 = other->i2;
  } else {
    if (other->a2 < a1) {
      // we've wrapped around
      a2 = other->a2;
      i2 = other->i2;
    } else if (other->a2 < other->a1) {
      // complete circle - just use a1/i1 for both
      a2 = a1;
      i2 = i1;
      return 0;
    }
  }
  return 1;
}

int contactPatch::computeCentroid(void) {
  int i, j;

  area = 0;
  pt = 0;

  intersection *is1 = getIntersection(0);
  intersection *is2 = (intersection *)(ilist.last());

  n = is1->t2->n;

  min[0] = max[0] = is2->pt(0);
  min[1] = max[1] = is2->pt(1);
  min[2] = max[2] = is2->pt(2);

  for (i = 0; i < ilist.n; i++) {
    j = i + 1;
    if (j >= ilist.n) {
      // last point; loop around
      j = 0;
    } else {
      // update bounds.  we've already processed the last point for bounds
      if (is1->pt(0) < min[0])
        min[0] = is1->pt(0);
      else if (is1->pt(0) > max[0])
        max[0] = is1->pt(0);

      if (is1->pt(1) < min[1])
        min[1] = is1->pt(1);
      else if (is1->pt(1) > max[1])
        max[1] = is1->pt(1);

      if (is1->pt(2) < min[2])
        min[2] = is1->pt(2);
      else if (is1->pt(2) > max[2])
        max[2] = is1->pt(2);
    }

    is2 = getIntersection(j);

    double dist = abs(is2->pt - is1->pt);

    area += dist;
    pt = (is2->pt + is1->pt) * 0.5;

    is1 = is2;
  }

  if (patchVerboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(n);
    logPrintf("area: %g\n", area);
  }

  return 1;
}

int contactPatch::centroidMerge(contactPatch *other) {
  int i;
  double newArea = area + other->area;

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("merging %d %d\n", idx, other->idx);
    PRINT_TRIPLE(n);
    PRINT_TRIPLE(other->n);
    logPrintf("area: %f  other->area: %f  newArea: %f\n", area, other->area,
              newArea);
  }

  if (fabs(newArea) > 1e-6) {
    pt = (pt * area + other->pt * other->area) / newArea;
    n = n * area + other->n * other->area;  // normalize later
  } else {
    pt = (pt + other->pt) / 2;
    n = (n + other->n) / 2;
    newArea = 0;
  }

  area = newArea;

  ilist.merge(&other->ilist);
  other->ilist.clear();

  return 1;
}

int contactPatch::finalizeMerges(void) {
  int i, j;
  double minN, maxN, proj;
  std::unordered_set<iTri *> linkTris;
  std::unordered_set<iTri *> terrainTris;

  n.normalize();

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("finalizeMerges: patch %d\n", idx);
    PRINT_TRIPLE(n);
    PRINT_TRIPLE(pt);
  }

  minN = maxN = 0;

  for (i = 0; i < ilist.n; i++) {
    intersection *is = getIntersection(i);
    if (linkTris.insert(is->t1).second) {
      // haven't processed this link triangle yet
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("processing link triangle %d\n", is->t1->id);
      }
      for (j = 0; j < 3; j++) {
        triple ppt = is->t1->pt[j];
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) {
          PRINT_TRIPLE(ppt);
          PRINT_TRIPLE(ppt - is->pt);
          PRINT_TRIPLE(is->n2);
        }
#endif
        if ((ppt - is->pt) * is->n2 < 0) {
          // this point is inside the terrain poly; form the vector
          // from the patch COM to the point and project onto the normal
          proj = (ppt - pt) * n;
          if (proj < minN) minN = proj;
#if DEBUG_OUTPUT
          if (patchVerboseLevel >= SO_DEBUG) {
            logPrintf("  proj: %.5f\n", proj);
          }
#endif
        }
      }
    }
    if (terrainTris.insert(is->t2).second) {
      // haven't processed this terrain triangle yet
#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("processing terrain triangle %d\n", is->t1->id);
      }
#endif
      for (j = 0; j < 3; j++) {
        triple ppt = is->t2->pt[j];
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) {
          PRINT_TRIPLE(ppt);
          PRINT_TRIPLE(ppt - is->pt);
          PRINT_TRIPLE(is->n1);
        }
#endif
        if ((ppt - is->pt) * is->n1 < 0) {
          // this point is inside the link poly; form the vector
          // from the patch COM to the point and project onto the normal
          proj = (ppt - pt) * n;
          if (proj > maxN) maxN = proj;
#if DEBUG_OUTPUT
          if (patchVerboseLevel >= SO_DEBUG) {
            logPrintf("  proj: %.5f\n", proj);
          }
#endif
        }
      }
    }
  }

  // adjust the contact point in the normal direction
  pt += minN * n;

  depth = maxN - minN;
  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("--- max = %.5f  min = %.5f  depth = %.3f\n", maxN, minN, depth);
    PRINT_TRIPLE(pt);
  }

  return 1;
}

int intersectionsTouch(intersection *i1, intersection *i2) {
  return abs(i1->pt - i2->pt) < pointDistThresh;
}

int patchesOverlap(contactPatch *p1, contactPatch *p2) {
  if (p1->a1 <= p1->a2) {
    // p1 is simple interval
    if ((p2->a1 >= p1->a1 - pointAngThresh &&
         p2->a1 <= p1->a2 + pointAngThresh) ||
        (p2->a2 >= p1->a1 - pointAngThresh &&
         p2->a2 <= p1->a2 + pointAngThresh)) {
      // one or both endpoints of p2 are within p1's interval
      return 1;
    }
  } else {
    // p1 wraps
    if (p2->a1 >= p1->a1 || p2->a2 >= p1->a1 || p2->a1 <= p1->a2 ||
        p2->a2 <= p1->a2) {
      // one or both endpoints of p2 are within p1's interval
      return 1;
    }
  }
  return 0;
}

int patchCompare(const void *ptr1, const void *ptr2) {
  const contactPatch *p1 = *(contactPatch **)(ptr1);
  const contactPatch *p2 = *(contactPatch **)(ptr2);
  if (p1->a1 < p2->a1)
    return -1;
  else if (p1->a1 > p2->a1)
    return 1;
  return 0;
}

//////////////////////////////////////////////////////////////////////
//
// computeWheelContacts - computes list of contact patches from
//   list of object intersections.
//
//////////////////////////////////////////////////////////////////////
ptrList *computeWheelContacts(dynoWheelInfo *winfo,
                              cdObjectIntersection *cdoi) {
  int j, k;
  ptrList *patches = new ptrList;
  int fullContact = 0;
  matrix rot(3, 3);
  triple trans;

  winfo->worldToWheel.decompose(rot, trans);

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("\n\n---------computeWheelContacts----------\n");
    logPrintf("triangle intersections: %d\n", cdoi->triIntersections.n);
  }
  if (patchWriteFiles > 0)
    writeIntersections(NULL, NULL, NULL, 1, &cdoi->triIntersections);

  // loop over all pairs of intersecting triangles for this pair
  // of objects, and create contactPatch objects
  for (j = 0; j < cdoi->triIntersections.n; j++) {
    ptrList *ilist = (ptrList *)(cdoi->triIntersections.list[j]);
#if DEBUG_OUTPUT
    if (patchVerboseLevel >= SO_DEBUG) {
      logPrintf("# intersections: %d\n", ilist->n);
    }
#endif

    // transform points to wheel coords
    for (k = 0; k < ilist->n; k++) {
      intersection *is = (intersection *)(ilist->list[k]);
      is->transformWorldCoords(rot, trans);
      is->a = atan2(is->pt(1), is->pt(0));
#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("  %d: ang = %.3f ", k, is->a);
        PRINT_TRIPLE(is->pt);
      }
#endif
    }

    // create a new patch and add to list
    contactPatch *patch = new contactPatch(patches->n, ilist, 1);
    patches->addPtr(patch);
  }

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("%d initial patches\n", patches->n);
  }

  ////////////////////////////////////////////////////////////
  // we now have a list of patches, one patch for each pair
  // of intersecting triangles.  now we must merge neighboring
  // or overlapping patches.
  ////////////////////////////////////////////////////////////

  // first, sort based on starting angle (clockwise).
  patches->sort(patchCompare);

  // fix up indices
  for (j = 0; j < patches->n; j++) {
    contactPatch *p = (contactPatch *)(patches->list[j]);
    p->idx = j;
    if (patchVerboseLevel >= SO_DEBUG) p->print();
  }

  ////////////////////////////////////////////////////////
  // merge patches with coincident intersections to
  // determine which patches are open or closed
  ////////////////////////////////////////////////////////
  contactPatch *current, *candidate;
  int pass = 0;
  int foundMerge = 1;
  ptrList *plist = patches;
  ptrList openPatches;

  for (pass = 0; foundMerge && plist->n > 1; pass++) {
    // for the first pass, we will only do 'forward merges' -
    // merges from the endpoint of one patch to i1 of another patch.
    // later passes consider merges between all four combinations
    // of endpoints between to patches
    foundMerge = 0;

    if (patchVerboseLevel >= SO_DEBUG) {
      logPrintf("--coincident merges: pass %d--\n", pass);
    }

    for (j = 0; j < plist->n; j++) {
      current = (contactPatch *)(plist->list[j]);
      checkBreakpoint();

      // skip this one if it's NULL (already been merged) or if it's
      // already closed (e1 == NULL)
      if (!current || !current->e1) continue;

      int wraps = current->a2 < current->a1 ? 1 : 0;

#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("current: %d  wraps: %d\n", current->idx, wraps);
        logPrintf("  [%.3f %.3f]\n", current->a1, current->a2);
      }
#endif

      // loop over patches overlapping with this one, merging with
      // any open patches
      for (k = j + 1; k != j; k++) {
        checkBreakpoint();

        if (k >= plist->n) {
          if (j == 0) break;
          k = 0;  // loop around if necessary
        }
        contactPatch *candidate = (contactPatch *)(plist->list[k]);

#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) {
          if (candidate) {
            logPrintf("candidate: %d [%.3f %.3f] %s\n", candidate->idx,
                      candidate->a1, candidate->a2,
                      candidate->e1 ? "" : "<closed>");
          }
        }
#endif
        if (!candidate || !candidate->e1) continue;  // closed patch
        if ((candidate->a1 > current->a2 + pointAngThresh &&
             (!wraps || candidate->a1 < current->a1))) {
#if DEBUG_OUTPUT
          if (patchVerboseLevel >= SO_DEBUG) {
            logPrintf("# out of interval: %.3f > %.3f\n", candidate->a1,
                      current->a2);
          }
#endif
          break;
        }
        if (candidate->a2 < current->a1 && !wraps) {
#if DEBUG_OUTPUT
          if (patchVerboseLevel >= SO_DEBUG) {
            logPrintf("# [2] out of interval: %.3f > %.3f\n", candidate->a1,
                      current->a2);
          }
#endif
          break;
        }

        // see if this patch's endpoints touch the current one's
        int merged = 0;
        if (pass == 0) {
          // check candidate->i1 against current endpoints
          if (intersectionsTouch(current->e1, candidate->i1)) {
            current->e1 = candidate->i2;
            if (!current->mergeCWPatch(candidate)) fullContact = 1;
            merged = 1;
#if DEBUG_OUTPUT
            if (patchVerboseLevel >= SO_DEBUG) {
              logPrintf("[e1] merging %d <- %d\n", current->idx,
                        candidate->idx);
            }
#endif
          } else if (intersectionsTouch(current->e2, candidate->i1)) {
            current->e2 = candidate->i2;
            if (!current->mergeCWPatch(candidate)) fullContact = 1;
            merged = 1;
#if DEBUG_OUTPUT
            if (patchVerboseLevel >= SO_DEBUG) {
              logPrintf("[e2] merging %d <- %d\n", current->idx,
                        candidate->idx);
            }
#endif
          }
        } else {
          // check candidate->e1, e2 against current endpoints
          if (intersectionsTouch(current->e1, candidate->e1)) {
            current->e1 = candidate->e2;
            if (!current->mergeCWPatch(candidate)) fullContact = 1;
            merged = 1;
#if DEBUG_OUTPUT
            if (patchVerboseLevel >= SO_DEBUG) {
              logPrintf("[e1,e1] merging %d <- %d\n", current->idx,
                        candidate->idx);
            }
#endif
          } else if (intersectionsTouch(current->e2, candidate->e1)) {
            current->e2 = candidate->e2;
            if (!current->mergeCWPatch(candidate)) fullContact = 1;
            merged = 1;
#if DEBUG_OUTPUT
            if (patchVerboseLevel >= SO_DEBUG) {
              logPrintf("[e2,e1] merging %d <- %d\n", current->idx,
                        candidate->idx);
            }
#endif
          } else if (intersectionsTouch(current->e1, candidate->e2)) {
            current->e1 = candidate->e1;
            if (!current->mergeCWPatch(candidate)) fullContact = 1;
            merged = 1;
#if DEBUG_OUTPUT
            if (patchVerboseLevel >= SO_DEBUG) {
              logPrintf("[e1,e2] merging %d <- %d\n", current->idx,
                        candidate->idx);
            }
#endif
          } else if (intersectionsTouch(current->e2, candidate->e2)) {
            current->e2 = candidate->e1;
            if (!current->mergeCWPatch(candidate)) fullContact = 1;
            merged = 1;
#if DEBUG_OUTPUT
            if (patchVerboseLevel >= SO_DEBUG) {
              logPrintf("[e2,e2] merging %d <- %d\n", current->idx,
                        candidate->idx);
            }
#endif
          }
        }

        if (merged) {
          foundMerge = 1;
          // update the mergeCW flag.
          current->mergeCW = candidate->mergeCW;
#if DEBUG_OUTPUT
          if (patchVerboseLevel >= SO_DEBUG) {
            logPrintf("  [%.3f %.3f]\n", current->a1, current->a2);
            logPrintf(" mergeCW: %d  mergeCCW: %d\n", current->mergeCW,
                      current->mergeCCW);
            logPrintf("  setting patches[%d] = 0\n", candidate->idx);
            if (pass > 0) {
              logPrintf("  setting openPatches[%d] = 0\n", k);
            }
            logPrintf("  deleting %d\n", candidate->idx);
          }
#endif

          // remove candidate from list of patches
          patches->list[candidate->idx] = NULL;
          // if pass > 0, also need to remove candidate from openPatches
          if (pass > 0) openPatches.list[k] = NULL;
          delete candidate;

          if (intersectionsTouch(current->e1, current->e2)) {
            // we've closed the chain; set e1, e2 to 0
            current->e1 = current->e2 = 0;
            // we also don't need to merge now
            current->mergeCW = current->mergeCCW = 0;
            // we can break out of this loop now, too; don't need
            // to look any farther

#if DEBUG_OUTPUT
            if (patchVerboseLevel >= SO_DEBUG) {
              logPrintf("# patch endpoints closed: %d\n", current->idx);
              logPrintf("  [%.3f %.3f]\n", current->a1, current->a2);
            }
#endif

            break;
          }
          if (patchWriteFiles > 1)
            writePatches(outputFileIdx++, patches, &winfo->wheelToWorld);
        }
      }  // next k

      // at the end of current patch
#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("# end of patch %d\n", current->idx);
      }
#endif

      if (pass > 0) {
        if (!current->e1 || (!current->mergeCW && !current->mergeCCW)) {
          // patch is closed;  need to remove it from openPatches
          openPatches.list[j] = NULL;
#if DEBUG_OUTPUT
          if (patchVerboseLevel >= SO_DEBUG) {
            logPrintf("# removing from openPatches[%d]: %d\n", j, current->idx);
          }
#endif
        }
      }
    }  // next j

    // we've looped over all patches now.
    if (pass == 0) {
      // see which patches need to be added to openPatches
      for (j = 0; j < patches->n; j++) {
        current = (contactPatch *)(patches->list[j]);
        if (current && current->e1 && (current->mergeCW || current->mergeCCW)) {
          // this patch is still open; add it to the list of open
          // patches for the next pass
          openPatches.addPtr(current);
#if DEBUG_OUTPUT
          if (patchVerboseLevel >= SO_DEBUG) {
            logPrintf("# adding to openPatches: %d\n", current->idx);
          }
#endif
        }
      }
      // switch to list of open patches
      plist = &openPatches;
    } else {
      // get rid of empty slots in openPatches
      openPatches.removeNullPointers();
    }
  }

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("\n---merging open patches---\n");
  }

  // now merge open patches
  int start = -1;
  current = NULL;
  ptrList cwstack;

  for (j = 0; j != start; j++) {
    checkBreakpoint();
    if (j >= openPatches.n) {
      if (start == -1 || start == 0) {
        // didn't find any to merge CW, or back at start
        break;
      }
      j = 0;
    }

    current = (contactPatch *)(openPatches.list[j]);
    if (!current) continue;
#if DEBUG_OUTPUT
    if (patchVerboseLevel >= SO_DEBUG) {
      logPrintf("%d current: %d \n", j, current->idx);
      logPrintf("  [%.3f %.3f]\n", current->a1, current->a2);
      logPrintf("  mergeCW: %d\n", current->mergeCW);
      logPrintf("  mergeCCW: %d\n", current->mergeCCW);
    }
#endif

    if (current->mergeCCW) {
      if (cwstack.n > 0) {
        // pop the last patch needing a CW merge
        int idx = cwstack.getInt(cwstack.n - 1);
        candidate = (contactPatch *)(openPatches.list[idx]);
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) {
          logPrintf("# popped %d (idx = %d)\n", idx, candidate->idx);
          logPrintf("  [%.3f %.3f]\n", candidate->a1, candidate->a2);
        }
#endif
        // do the merge
        if (candidate != current) {
          if (!candidate->mergeCWPatch(current)) fullContact = 1;
          candidate->mergeCW = current->mergeCW;
          patches->list[current->idx] = 0;
          openPatches.list[j] = 0;
#if DEBUG_OUTPUT
          if (patchVerboseLevel >= SO_DEBUG) {
            logPrintf("# merged: %d <- %d\n", candidate->idx, current->idx);
            logPrintf("  [%.3f %.3f]\n", candidate->a1, candidate->a2);
          }
#endif
          delete current;
          current = NULL;
        } else {
          // full circle - this is probably bad
          current->a2 = current->a1;
          current->i2 = current->i1;
          current->mergeCW = current->mergeCCW = 0;
          fullContact = 1;
        }
        // pop off entry
        cwstack.n--;
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) logPrintf("stack: %d\n", cwstack.n);
        if (patchWriteFiles > 1)
          writePatches(outputFileIdx++, patches, &winfo->wheelToWorld);
#endif
      } else {
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) {
          logPrintf("# --stack empty--\n");
        }
#endif
        // stack empty; ignore this one for now
      }
    }
    if (current && current->mergeCW) {
      // push it onto the stack
      if (cwstack.n == 0) {
        start = j;
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) {
          logPrintf("# setting start: %d (idx = %d)\n", start, current->idx);
        }
#endif
      }
#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("# pushing %d (idx = %d)\n", j, current->idx);
      }
#endif
      cwstack.addInt(j);
    }
  }

  patches->removeNullPointers();

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("----merging overlapping patches----\n");
  }
  if (patchWriteFiles > 1)
    writePatches(outputFileIdx++, patches, &winfo->wheelToWorld);

  ////////////////////////////////////////
  // finally, merge overlapping patches
  ////////////////////////////////////////
  current = (contactPatch *)(patches->list[0]);
  int lastKept = 0;

  for (j = 1; j < patches->n; j++) {
    checkBreakpoint();
    candidate = (contactPatch *)(patches->list[j]);
#if DEBUG_OUTPUT
    if (patchVerboseLevel >= SO_DEBUG) {
      logPrintf("current: %d  [%.3f %.3f]\n", current->idx, current->a1,
                current->a2);
      logPrintf("candidate: %d  [%.3f %.3f]\n", candidate->idx, candidate->a1,
                candidate->a2);
    }
#endif
    if (patchesOverlap(current, candidate)) {
      if (!current->mergeCWPatch(candidate)) fullContact = 1;
#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("  merged %d <- %d  [%.3f %.3f]\n", current->idx,
                  candidate->idx, current->a1, current->a2);
      }
#endif
      delete candidate;
      patches->list[j] = 0;
#if DEBUG_OUTPUT
      if (patchWriteFiles > 1)
        writePatches(outputFileIdx++, patches, &winfo->wheelToWorld);
#endif
    } else {
      current = candidate;
      lastKept = j;
    }
  }

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("--last kept: %d--\n", lastKept);
  }
  if (current && current->a2 < current->a1) {
    // the last patch wraps; need to check it against the first
    contactPatch *candidate = (contactPatch *)(patches->list[0]);
    if (candidate != current) {
      if (patchesOverlap(current, candidate)) {
        if (!candidate->mergeCWPatch(current)) fullContact = 1;
        if (patchVerboseLevel >= SO_DEBUG) {
          logPrintf("  merged %d <- %d  [%.3f %.3f]\n", candidate->idx,
                    current->idx, candidate->a1, candidate->a2);
        }
        delete current;
        patches->list[lastKept] = 0;
        if (patchWriteFiles > 1)
          writePatches(outputFileIdx++, patches, &winfo->wheelToWorld);
      }
    }
  }

  // get rid of empty spots in list
  patches->removeNullPointers();

  // we have a list of non-overlapping patches sorted by increasing
  // starting angle. now, compute patch properties.

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("--# patches after merging: %d\n", patches->n);
  }

  winfo->wheelToWorld.decompose(rot, trans);

  // project points onto wheel surface
  for (j = 0; j < patches->n; j++) {
    checkBreakpoint();
    contactPatch *p = (contactPatch *)(patches->list[j]);

    // compute the min and max z coordinates
    double minz, maxz;
    intersection *is = (intersection *)(p->ilist.list[0]);
    minz = maxz = is->pt(2);
    for (k = 1; k < p->ilist.n; k++) {
      intersection *is = (intersection *)(p->ilist.list[k]);
      if (is->pt(2) < minz)
        minz = is->pt(2);
      else if (is->pt(2) > maxz)
        maxz = is->pt(2);
    }

    // decide if the contact is across the entire wheel surface or
    // only one edge
    if (minz < pointDistThresh) p->contactsInside = 1;
    if (maxz > winfo->width - pointDistThresh) p->contactsOutside = 1;
    double angle = fabs(p->a2 - p->a1);
    /*if (angle < 0) angle += 2*M_PI;
      if (angle > M_PI) angle = M_PI;*/
    p->area = (2.0 * sin(angle / 2) * winfo->radius) * (maxz - minz);
#if USE_CHECKS
    if (p->area < 0) {
      logError("computePolyhedralContact");
      logPrintf("  negative contact area. using absolute value.\n");
    }
#endif

    // compute normal and depth
    double px = cos(p->a1) * winfo->radius;
    double py = sin(p->a1) * winfo->radius;
    // construct the vector (vx, vy) from a1 to a2
    double vx = cos(p->a2) * winfo->radius - px;
    double vy = sin(p->a2) * winfo->radius - py;
    p->n(0) = -vy;
    p->n(1) = vx;
    p->n(2) = 0;
    if (fabs(p->a1 - p->a2) < 1e-3) {
      // a1 and a2 are pretty close; the normal is just (-px, -py)
      p->n(0) = -px;
      p->n(1) = -py;
    }
    p->n.normalize();
    p->depth = winfo->radius + p->n(0) * px + p->n(1) * py;

#if DEBUG_OUTPUT
    if (patchVerboseLevel >= SO_DEBUG) {
      logPrintf("# patch %d\n", p->idx);
      logPrintf("  px, py: (%.3f, %.3f)\n", px, py);
      logPrintf("  vx, vy: (%.3f, %.3f)\n  ", vx, vy);
      PRINT_TRIPLE(p->n);
      logPrintf("  depth: %.3f\n", p->depth);
    }
#endif

    if (p->depth < 0) {
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("--not touching wheel--\n");
        logPrintf("  deleting %d\n", p->idx);
      }

      // this patch doesn't actually contact the wheel surface; delete
      // it
      delete p;

      // don't care about preserving angular ordering now, so
      // just use removePtr here.
      patches->removePtr(j);
      j--;
      continue;
    }
    p->pt = -p->n * winfo->radius;
    p->pt(2) = (minz + maxz) / 2;

    // if only contacting one edge, use closest point to intersection
    // when computing

    if (patchAverageNormals == 1) {
      double theta = 0;
      int nn = 0;
      std::unordered_set<iTri *> triHash;

      // we will average the side-to-side angle of all terrain triangle
      // normals
      for (int i = 0; i < p->ilist.n; i++) {
        intersection *is = (intersection *)(p->ilist.list[i]);
        // nt is triangle for terrain (t2), in wheel coords
        iTri *tri = is->t2;
        if (triHash.insert(tri).second) {
          // haven't visted this triangle before
          triple nt = is->n2;
          theta += asin(nt(2));
          nn++;
        }
      }
      theta /= nn;
      // now, we will rotate the contact normal by an angle theta about
      // an axis normal to both the wheel axis (z) and the current normal
      triple rotAxis = triple(0, 0, 1) ^ p->n;
      quaternion q(cos(theta / 2), sin(theta / 2) * rotAxis);
      // rotate the normal
      p->n = q * p->n * (~q);
      // convert to world coords
      p->n = rot * p->n;
    } else if (patchAverageNormals == 2) {
      std::unordered_set<iTri *> triHash;
      p->n = 0;

      // we will average the side-to-side angle of all terrain triangle
      // normals
      for (int i = 0; i < p->ilist.n; i++) {
        intersection *is = (intersection *)(p->ilist.list[i]);
        // nt is triangle for terrain (t2), in wheel coords
        iTri *tri = is->t2;
        if (triHash.insert(tri).second) {
          // haven't visted this triangle before
          p->n += is->n2;
        }
      }
      p->n.normalize();
      // convert to world coords
      p->n = rot * p->n;

    } else {
      if (p->contactsInside && p->contactsOutside) {
        // convert normal to world coords now
        p->n = rot * p->n;
      } else if (p->contactsInside) {
        // use normal of intersection pt w/ greatest sideways component
        double maxZ = -1;
        triple maxN;
        for (int i = 0; i < p->ilist.n; i++) {
          intersection *is = (intersection *)(p->ilist.list[i]);
          // nt is triangle for terrain, in wheel coords
          triple nt = is->n2;
          if (nt(2) > maxZ) {
            maxZ = nt(2);
            maxN = nt;
          }
        }
        triple vp = triple(0, 0, 1) ^ p->n;
        vp.normalize();
        maxN = maxN - (vp * maxN) * vp;
        if (abs(maxN) > 1e-3) {
          maxN.normalize();
          p->n = maxN;
        }
        p->n = rot * p->n;
      } else {
        // contacts outside
        // use normal of intersection pt w/ most +ve z component
        double minZ = 1;
        triple minN;
        for (int i = 0; i < p->ilist.n; i++) {
          intersection *is = (intersection *)(p->ilist.list[i]);
          // nt is triangle for terrain, in wheel coords
          triple nt = is->n2;
          if (nt(2) < minZ) {
            minZ = nt(2);
            minN = nt;
          }
        }
        triple vp = triple(0, 0, 1) ^ p->n;
        vp.normalize();
        minN = minN - (vp * minN) * vp;
        if (abs(minN) > 1e-3) {
          minN.normalize();
          p->n = minN;
        }
      }
    }

    for (int i = 0; i < p->ilist.n; i++) {
      intersection *is = (intersection *)(p->ilist.list[i]);
      // nt is triangle for terrain, in wheel coords
      triple nt = is->n2;
      nt = rot * nt;
      if (nt * p->n < cos(M_PI / 6)) {
        logWarning("computeWheelContacts");
        logPrintf("  large normal difference btw patch & tri: %.1f\n",
                  acos(nt * p->n) * 180 / M_PI);
        logPrintf("  patchDebugCount = %d\n", patchDebugCount);
        PRINT_TRIPLE(nt);
        PRINT_TRIPLE(p->n);
      }
    }

    // convert patch info to world coordinates
    p->pt = winfo->wheelToWorld * p->pt;

    if (patchVerboseLevel >= SO_DEBUG) {
      logPrintf("  minz, maxz: %.3f %.3f\n", minz, maxz);
      if (p->contactsOutside) logPrintf("  --contactsOutside\n");
      if (p->contactsInside) logPrintf("  --contactsInside\n");
      logPrintf("  contact angle: %.3f\n", angle * 180 / M_PI);
      logPrintf("  area: %.4f\n  ", p->area);
      PRINT_TRIPLE(p->n);
      PRINT_TRIPLE(p->pt);
    }
  }

  if (patchWriteFiles > 0)
    writePatches(outputFileIdx++, patches, &winfo->wheelToWorld);
  return patches;
}

int patchExtentCompareX(const void *ptr1, const void *ptr2) {
  const contactPatch *p1 = *(contactPatch **)(ptr1);
  const contactPatch *p2 = *(contactPatch **)(ptr2);
  if (p1->min[0] < p2->min[0])
    return -1;
  else if (p1->min[0] > p2->min[0])
    return 1;
  return 0;
}

int patchExtentCompareY(const void *ptr1, const void *ptr2) {
  const contactPatch *p1 = *(contactPatch **)(ptr1);
  const contactPatch *p2 = *(contactPatch **)(ptr2);
  if (p1->min[1] < p2->min[1])
    return -1;
  else if (p1->min[1] > p2->min[1])
    return 1;
  return 0;
}

int patchExtentCompareZ(const void *ptr1, const void *ptr2) {
  const contactPatch *p1 = *(contactPatch **)(ptr1);
  const contactPatch *p2 = *(contactPatch **)(ptr2);
  if (p1->min[2] < p2->min[2])
    return -1;
  else if (p1->min[2] > p2->min[2])
    return 1;
  return 0;
}

int patchesTouch(contactPatch *p1, contactPatch *p2) {
  int i1, i2;               // index of current point on each patch
  int inext1, inext2;       // index of next point on each patch
  int inc1 = 0, inc2 = 0;   // directions to move in for each patch
  intersection *is1, *is2;  // current points on each patch
  triple d1, d2, dtemp;     // direction vectors from current to next pts
  triple v;                 // vector btw current points on each patch
  double dp1, dp2, dpTemp;  // dot products btw dp1/dp2 and v
  int checkPoint;           // which point to check for moving ahead?

  i1 = i2 = 0;
  inext1 = inext2 = 0;

  is1 = p1->getIntersection(0);
  is2 = p2->getIntersection(0);

  v = is2->pt - is1->pt;
  v.normalize();

  if (patchVerboseLevel >= SO_ULTRASPEW) {
    printf("patchesTouch: %d %d\n", p1->idx, p2->idx);
    PRINT_TRIPLE(is1->pt);
    PRINT_TRIPLE(is2->pt);
    PRINT_TRIPLE(v);
  }

  do {
    if (sqr(v) < pointDistThreshSq) return 1;

    ////////////////////////////////////////
    // see if we need to decide which way
    // to move for p1
    ////////////////////////////////////////
    if (inc1 == 0 && p1->ilist.n > 1) {
      // haven't decided which way to go for p1 yet
      d1 = p1->getIntersection(1)->pt - is1->pt;
      d1.normalize();
      dtemp = p1->getIntersection(p1->ilist.n - 1)->pt - is1->pt;
      dtemp.normalize();
      dp1 = d1 * v;
      dpTemp = dtemp * v;

#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_ULTRASPEW) {
        logPrintf("determining inc1\n");
        PRINT_TRIPLE(d1);
        PRINT_TRIPLE(dtemp);
        logPrintf("  dp1: %.3f  dpTemp: %.3f\n", dp1, dpTemp);
      }
#endif

      if (dp1 > 0) {
        if (dp1 > dpTemp) {
          inc1 = 1;
          inext1 = 1;
        } else {
          inc1 = -1;
          inext1 = p1->ilist.n - 1;
          dp1 = dpTemp;
          d1 = dtemp;
        }
      } else {
        // the vector to the +ve point points away
        if (dpTemp > 0) {
          dp1 = dpTemp;
          d1 = dtemp;
          inc1 = -1;
          inext1 = p1->ilist.n - 1;
        }
      }

#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_ULTRASPEW) {
        logPrintf("inc1: %d  inext1: %d  dp1: %.3f\n", inc1, inext1, dp1);
      }
#endif
    }

    ////////////////////////////////////////
    // see if we need to decide which way
    // to move for p2
    ////////////////////////////////////////
    if (inc2 == 0 && p2->ilist.n > 1) {
      d2 = p2->getIntersection(1)->pt - is2->pt;
      d2.normalize();
      dtemp = p2->getIntersection(p2->ilist.n - 1)->pt - is2->pt;
      dtemp.normalize();
      dp2 = -d2 * v;
      dpTemp = -dtemp * v;

#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_ULTRASPEW) {
        logPrintf("determining inc2\n");
        PRINT_TRIPLE(d2);
        PRINT_TRIPLE(dtemp);
        logPrintf("  dp2: %.3f  dpTemp: %.3f\n", dp2, dpTemp);
      }
#endif

      if (dp2 > 0) {
        if (dp2 > dpTemp) {
          inc2 = 1;
          inext2 = 1;
        } else {
          inc2 = -1;
          dp2 = dpTemp;
          d2 = dtemp;
          inext2 = p2->ilist.n - 1;
        }
      } else {
        // the vector to the +ve point points away
        if (dpTemp > 0) {
          dp2 = dpTemp;
          d2 = dtemp;
          inc2 = -1;
          inext2 = p2->ilist.n - 1;
        }
      }

#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_ULTRASPEW) {
        logPrintf("inc2: %d  inext2: %d  dp2: %.3f\n", inc2, inext2, dp2);
      }
#endif
    }

    ////////////////////////////////////////
    // see which point we should move ahead
    ////////////////////////////////////////
    checkPoint = 0;
    if (inc1 && inext1 != 0) {
      // we can move point 1
      if (inc2 && inext2 != 0) {
        if (dp1 > dp2) {
          // moving point 1 is better than moving point2
          checkPoint = 1;
        } else {
          // moving point2 is better
          checkPoint = 2;
        }
      } else {
        // can't move point2; move point1
        checkPoint = 1;
      }
    } else if (inc2 && inext2 != 0)
      checkPoint = 2;

    ////////////////////////////////////////
    // check point 1 or 2 as appropriate
    ////////////////////////////////////////
    if (checkPoint == 1) {
      // dp1 was greatest; try to move point on patch1

#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_ULTRASPEW) {
        logPrintf("*** checking point 1; dp1 = %.3f\n", dp1);
      }
#endif

      if (dp1 <= 0) {
        // can't move any closer for either patch; break and check
        // points for coincidence
        break;
      } else {
        // move to next point

        i1 = inext1;
        is1 = p1->getIntersection(i1);

        // update inext1
        inext1 += inc1;
        if (inext1 < 0)
          inext1 = p1->ilist.n - 1;
        else if (inext1 >= p1->ilist.n)
          inext1 = 0;

        // update d1
        d1 = p1->getIntersection(inext1)->pt - is1->pt;
        d1.normalize();

        // update v and dot products
        v = is2->pt - is1->pt;
        dp1 = d1 * v;
        dp2 = -d2 * v;

#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_ULTRASPEW) {
          logPrintf("  moving 1 to %d\n", inext1);
          logPrintf("  inext1: %d\n  ", inext1);
          PRINT_TRIPLE(v);
          logPrintf("  ");
          PRINT_TRIPLE(d1);
          logPrintf("  dp1: %.3f  dp2: %.3f\n", dp1, dp2);
        }
#endif
      }
    } else if (checkPoint == 2) {
      // try to move point on patch2

#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_ULTRASPEW) {
        logPrintf("*** checking point 2; dp2 = %.3f\n", dp2);
      }
#endif

      if (dp2 < 0) {
        // can't move any closer for either patch; break and check
        // points
        break;
      } else {
        // move to next point

        i2 = inext2;
        is2 = p2->getIntersection(i2);

        // update inext2
        inext2 += inc2;
        if (inext2 < 0)
          inext2 = p2->ilist.n - 1;
        else if (inext2 >= p2->ilist.n)
          inext2 = 0;

        // update d2
        d2 = p2->getIntersection(inext2)->pt - is2->pt;
        d2.normalize();

        // update v and dot products
        v = is2->pt - is1->pt;
        dp1 = d1 * v;
        dp2 = -d2 * v;

#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_ULTRASPEW) {
          logPrintf("  moving 2 to %d\n", inext2);
          logPrintf("  inext2: %d\n  ", inext2);
          PRINT_TRIPLE(v);
          logPrintf("  ");
          PRINT_TRIPLE(d2);
          logPrintf("  dp1: %.3f  dp2: %.3f\n", dp1, dp2);
        }
#endif
      }
    }
  } while (checkPoint);

#if DEBUG_OUTPUT
  if (patchVerboseLevel >= SO_ULTRASPEW) {
    logPrintf("exited loop.  checkPoint = %d\n", checkPoint);
    logPrintf("  dp1 = %.3f  dp2 = %.3f\n");
    logPrintf("  inc1 = %.3f  inc2 = %.3f\n");

    PRINT_TRIPLE(is1->pt);
    PRINT_TRIPLE(is2->pt);

    logPrintf("  dist: %.3f\n", abs(is1->pt - is2->pt));
  }
#endif

  return sqr(is1->pt - is2->pt) < pointDistThreshSq;
}

//////////////////////////////////////////////////////////////////////
//
// int mergeConnectedPatches(ptrList *patches, int start, int endPlus1)
//    merges all patches that have at least one nearly-coincident vertex
//
//////////////////////////////////////////////////////////////////////
int mergeConnectedPatches(ptrList *patches, int start, int endPlus1) {
  int i, j;
  contactPatch *p1, *p2;
  ptrList equiv(endPlus1);

  equiv.n = endPlus1;
  bzero(equiv.list, endPlus1 * sizeof(void *));

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("mergeConnectedPatches: [%d,%d)\n", start, endPlus1);
  }

  for (i = start; i < endPlus1; i++) {
    p1 = (contactPatch *)(patches->list[i]);
#if DEBUG_OUTPUT
    if (patchVerboseLevel >= SO_DEBUG) {
      logPrintf("re-indexing patch %d -> %d\n", p1->idx, i);
    }
#endif
    p1->idx = i;
  }

  for (i = endPlus1 - 2; i >= start; i--) {
    p1 = (contactPatch *)patches->el(i);
    ptrList *p1equiv = (ptrList *)equiv(i);

#if DEBUG_OUTPUT
    if (patchVerboseLevel >= SO_DEBUG) {
      logPrintf("** i = %d\n", i);
    }
#endif

    for (j = i + 1; j < endPlus1; j++) {
      p2 = (contactPatch *)patches->el(j);

      if (p2->min[2] > p1->max[2] + pointDistThresh) {
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) {
          logPrintf("  **out of bounds: %.3f > %.3f\n", p2->min[2], p1->max[2]);
        }
#endif
        break;
      }

      if (p1equiv && p1equiv->isPresent(j)) continue;

      if (patchesTouch(p1, p2)) {
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_DEBUG) {
          logPrintf("  adding %d to hash %d\n", j, i);
          fflush(logFP);
        }
#endif
        if (!p1equiv) {
          p1equiv = new ptrList;
          equiv.list[i] = p1equiv;
        }

        contactPatch *parent = p2;
        int k = j;

        // search up through the list of parents for
        // the head of the list
        while (parent->idx != k) {
          k = parent->idx;
          parent = (contactPatch *)patches->el(k);
        }

        // set the parent's parent index to the current patch (i)
        parent->idx = i;

        // add the parent to the current list of equivalent patches
        p1equiv->addInt(k);

        // merge the parent's equivalences
        ptrList *p2equiv = (ptrList *)equiv(k);
        if (p2equiv) p1equiv->merge(p2equiv);
      }
    }
  }

  for (i = endPlus1 - 1; i >= start; i--) {
    p1 = (contactPatch *)patches->el(i);
    if (p1->idx != i) {
      // merge this patch with the one indicated by its index, and delete it
      p2 = (contactPatch *)(patches->list[p1->idx]);
      p2->centroidMerge(p1);
#if DEBUG_OUTPUT
      if (patchVerboseLevel >= SO_DEBUG) {
        logPrintf("merging %d -> %d [%d]\n", i, p1->idx, p2->idx);
        fflush(logFP);
      }
#endif
      delete p1;
      patches->list[i] = NULL;

      ptrList *p2equiv = (ptrList *)equiv(i);
      if (p2equiv) delete p2equiv;
      equiv(i) = NULL;
    }
  }
  for (i = start; i < endPlus1; i++) {
    ptrList *p2equiv = (ptrList *)equiv(i);
    if (p2equiv) delete p2equiv;
    equiv(i) = NULL;
  }
  return 1;
}

int (*patchExtentCompareFuncs[3])(const void *, const void *) = {
    patchExtentCompareX, patchExtentCompareY, patchExtentCompareZ};

//////////////////////////////////////////////////////////////////////
//
// int sortAndSplitPatches(ptrList *patches, int start, int endPlus1,
//     int coord)
//   sorts the elements of patches from start to endPlus1-1 by increasing
//   minimum extent in the coord direction, then splits into non-overlapping
//   segments and recurses.
//
//////////////////////////////////////////////////////////////////////
int sortAndSplitPatches(ptrList *patches, int start, int endPlus1, int coord) {
  int i, j;
  int n = endPlus1 - start;
  patches->sort(start, n, patchExtentCompareFuncs[coord]);

  if (patchVerboseLevel >= SO_DEBUG) {
    logPrintf("sortAndSplitPatches [%d,%d)  coord = %d\n", start, endPlus1,
              coord);
  }

  contactPatch *p1 = (contactPatch *)(patches->list[start]);
  double max = p1->max[coord];
  for (i = start; i < endPlus1; i++) {
    contactPatch *p2;

    p1 = (contactPatch *)(patches->list[i]);
    // find all patches that overlap in coord extent
    for (j = i + 1; j < n; j++) {
      p2 = (contactPatch *)(patches->list[j]);
      if (p2->min[coord] > max + pointDistThresh) {
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_ULTRASPEW) {
          logPrintf("---found gap: %.3f %.3f\n", p2->min[coord], max);
        }
#endif
        j++;
        break;
      }

      if (p2->max[coord] > max) {
#if DEBUG_OUTPUT
        if (patchVerboseLevel >= SO_ULTRASPEW) {
          logPrintf("---new max: %.3f\n", max);
        }
#endif
        max = p2->max[coord];
      }
    }

    // at this point, patches [i,j-1] are overlapping in X
    if (j > i + 1) {
      if (coord < 2) {
        sortAndSplitPatches(patches, i, j, coord + 1);
      } else {
        mergeConnectedPatches(patches, i, j);
      }
    }
    // else this patch doesn't overlap w/ any others in x, so it can't
    // be touching any others

    // we've processed all patches up to j-1 now; move to patch j
    i = j;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// computeContactPatches
//
//////////////////////////////////////////////////////////////////////
ptrList *computeContactPatches(cdObjectIntersection *cdoi) {
  int i, j, k;
  ptrList *patches = new ptrList;

  if (patchWriteFiles > 0)
    writeIntersections(NULL, NULL, NULL, 1, &cdoi->triIntersections);

  for (j = 0; j < cdoi->triIntersections.n; j++) {
    ptrList *ilist = (ptrList *)(cdoi->triIntersections.list[j]);

    // create a new patch and add to list
    contactPatch *patch = new contactPatch(patches->n, ilist, 0);
    patch->computeCentroid();
    patches->addPtr(patch);
  }

#if STUPID_PATCHES
  contactPatch *p = ((contactPatch *)(patches->el(0)));

  checkBreakpoint();
  for (i = 1; i < patches->n; i++) {
    checkBreakpoint();
    contactPatch *p2 = ((contactPatch *)(patches->el(i)));
    p->centroidMerge(p2);
    delete p2;
    patches->el(i) = NULL;
  }
#else
  sortAndSplitPatches(patches, 0, patches->n, 0);
#endif

  patches->removeNullPointers();

  for (i = 0; i < patches->n; i++) {
    ((contactPatch *)(patches->list[i]))->finalizeMerges();
  }

  if (patchWriteFiles > 0 && patches->n > 0) {
    writePatches(outputFileIdx++, patches, NULL);
  }

  return patches;
}

//////////////////////////////////////////////////////////////////////
// misc stuff
//////////////////////////////////////////////////////////////////////
static void writeInventorHeader(FILE *outfile) {
  fprintf(outfile, "#Inventor V2.1 ascii\n");
  fprintf(outfile, "  DrawStyle {\n");
  fprintf(outfile, "    pointSize 4\n");
  fprintf(outfile, "  }\n");
  fprintf(outfile, "  MaterialBinding {\n");
  fprintf(outfile, "    value OVERALL\n");
  fprintf(outfile, "  }\n");
}

static float G_WHITE[3] = {1, 1, 1};
static float G_BLACK[3] = {0, 0, 0};
static float G_GREY1[3] = {0.4, 0.4, 0.4};
static float G_GREY2[3] = {0.7, 0.7, 0.7};
static float G_BLUE1[3] = {0.2, 0.2, 0.6};
static float G_BLUE2[3] = {0.5, 0.5, 0.9};
static float G_GREEN1[3] = {0.1, 0.6, 0};
static float G_GREEN2[3] = {0.2, 1, 0};
static float G_YELLOW1[3] = {0.6, 0.6, 0.1};
static float G_YELLOW2[3] = {1, 1, 0.2};
static float G_PURPLE1[3] = {0.5, 0.1, 0.7};
static float G_PURPLE2[3] = {0.7, 0.2, 0.9};
static float G_ORANGE1[3] = {1.0, 0.35, 0.0};
static float G_ORANGE2[3] = {1, 0.63, 0.2};

static int numGColors = 14;

static float *gcolorTab[] = {
    G_WHITE,  G_BLACK,   G_GREY1,   G_GREY2,   G_BLUE1,   G_BLUE2,   G_GREEN1,
    G_GREEN2, G_YELLOW1, G_YELLOW2, G_PURPLE1, G_PURPLE2, G_ORANGE1, G_ORANGE2};

static void writeInventorPatch(FILE *outfile, contactPatch *p,
                               tmatrix *wheelToWorld) {
  int color = p->idx % numGColors;
  fprintf(outfile, "# -------patch %d-------\n", p->idx);
  fprintf(outfile, "# [%.3f %.3f]\n", p->a1, p->a2);
  fprintf(outfile, "# mergeCW: %d mergeCCW: %d\n", p->mergeCW, p->mergeCCW);
  fprintf(outfile, "# i1: %p i2: %p\n", p->i1, p->i2);
  fprintf(outfile, "# e1: %p e2: %p\n", p->e1, p->e2);
  fprintf(outfile, "Separator {\n");
  fprintf(outfile, "  Material {\n");
  fprintf(outfile, "    diffuseColor %f %f %f\n", gcolorTab[color][0],
          gcolorTab[color][1], gcolorTab[color][2]);
  fprintf(outfile, "    ambientColor %f %f %f\n", gcolorTab[color][0],
          gcolorTab[color][1], gcolorTab[color][2]);
  fprintf(outfile, "  }\n");
  fprintf(outfile, "  Coordinate3 {\n");
  fprintf(outfile, "    point [\n");
  fprintf(outfile, "      %f %f %f,\n", p->pt(0), p->pt(1), p->pt(2));

  for (int i = 0; i < p->ilist.n; i++) {
    intersection *is = (intersection *)(p->ilist.list[i]);
    triple pt = is->pt;
    if (wheelToWorld) pt = (*wheelToWorld) * pt;
    fprintf(outfile, "      %f %f %f%c\n", pt(0), pt(1), pt(2),
            i == p->ilist.n - 1 ? ']' : ',');
  }
  fprintf(outfile, "  }\n");
  fprintf(outfile, "  PointSet { }\n");
  fprintf(outfile, "}\n");
}

static void writeInventorTrailer(FILE *outfile) {}

void writePatches(int fileIdx, ptrList *patches, tmatrix *wheelToWorld) {
  char str[200];

  logPrintf("FILEIDX: %d\n", fileIdx);

  sprintf(str, "patch%d.iv", fileIdx);
  FILE *fp = fopen(str, "w");
  if (!fp) {
    logError("writePatches");
    logPrintf("couldn't open %s for output\n", str);
    return;
  }
  writeInventorHeader(fp);
  for (int i = 0; i < patches->n; i++) {
    contactPatch *p = (contactPatch *)(patches->list[i]);
    if (p) writeInventorPatch(fp, p, wheelToWorld);
  }
  writeInventorTrailer(fp);
  fclose(fp);
}
