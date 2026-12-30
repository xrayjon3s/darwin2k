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
//   $Id: req.h,v 1.4 2003/02/12 19:21:44 xrayjones Exp $
//
// Change history:
//   $Log: req.h,v $
//   Revision 1.4  2003/02/12 19:21:44  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCreq_h
#define INCreq_h

#ifdef D2K_INTERNAL
#include <containers.h>
#else
#include <darwin2k/containers.h>
#endif

class cfgRecord;
class metricSpecifierList;
class mdfFPC;

class requirement {
 public:
  double thresh;
  int priority;
  int whichMetric;
  int relOp;
  std::unique_ptr<mdfFPC> fpc;
  int satisfied;

  requirement(int WhichMetric, int priority, int relOp, double thresh);
  ~requirement(void);
  double weight(void);
  int acceptable(cfgRecord *cfg);
  void reset(void) { satisfied = 0; }
  void print(void);
};

class requirementGroup {
 public:
  int priority;
  std::vector<requirement *> requirements;
  int satisfied;
  int maxMetric;

  requirementGroup(int priority);
  ~requirementGroup(void);

  int acceptable(cfgRecord *cfg);
  int chooseMetric(void);
  void reset(void);
  void print(void);

  requirement *getReq(int i) { return requirements[i]; }
};

class metricSelector {
 public:
  int currentIndex;
  std::vector<std::unique_ptr<requirementGroup>> groups;
  std::vector<std::unique_ptr<requirement>> requirements;
  requirementGroup *currentGroup;

  metricSelector(metricSpecifierList *spec);
  ~metricSelector();

  int acceptable(cfgRecord *cfg);
  int chooseMetric(void) { return currentGroup->chooseMetric(); }
  void reset(void);
  void print(void);
  int moveToNext(void);
  int satisfied(void) { return currentGroup->satisfied; }

  requirement *getReq(int i) { return requirements[i].get(); }
  requirementGroup *getGroup(int i) { return groups[i].get(); }
  int onFinalGroup(void) { return (currentIndex == isize(groups) - 1); }

  void readActiveMetrics(char active[]);  // active is MAX_METRICS long
};

#endif /* INCreq_h */
