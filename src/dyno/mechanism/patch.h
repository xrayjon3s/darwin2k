//######################################################################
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
//   $Id: patch.h,v 1.6 2003/02/12 01:44:07 xrayjones Exp $
//
// Change history:
//   $Log: patch.h,v $
//   Revision 1.6  2003/02/12 01:44:07  xrayjones
//   Added dependent include files
//
//   Revision 1.5  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

#ifndef INCpatch_h
#define INCpatch_h

#ifdef D2K_INTERNAL
#include <intersect.h>
#else
#include <darwin2k/intersect.h>
#endif

/// Container class for contact patch geometry
class contactPatch {
 public:
  /// index in list of patches
  int idx;
  int mergeCW, mergeCCW;
  double a1, a2;          // starting, ending angle
  intersection *i1, *i2;  // corresponding intersection points
  intersection *e1, *e2;  // endpoints during merging process

  /// list of intersections
  std::vector<intersection *> ilist;

  /// contact normal
  triple n;

  /// depth of contact (interpenetration)
  double depth;

  /// nominal contact point
  triple pt;

  /// contact area
  double area;

  int contactsOutside;
  int contactsInside;
  double min[3], max[3];

  inline contactPatch(int id) {
    idx = id;
    mergeCW = mergeCCW = 0;
    a1 = a2 = 0;
    contactsOutside = contactsInside = 0;
  }
  contactPatch(int id, std::vector<intersection *> *IList,
               int computeWheelProps);
  ~contactPatch(void);

  // returns 0 if full-circle contact has been made
  int mergeCWPatch(contactPatch *other);
  int computeCentroid(void);
  int centroidMerge(contactPatch *other);
  inline intersection *getIntersection(int i) { return ilist[i]; }

  /// prints the contact's informatino
  void print(void);
  int finalizeMerges(void);
};

//////////////////////////////////////////////////////////////////////
// public functions
//////////////////////////////////////////////////////////////////////

class dynoWheelInfo;
std::vector<contactPatch *> *computeWheelContacts(dynoWheelInfo *winfo,
                                                  cdObjectIntersection *cdoi);
std::vector<contactPatch *> *computeContactPatches(cdObjectIntersection *cdoi);

#endif /* INCpatch_h */
