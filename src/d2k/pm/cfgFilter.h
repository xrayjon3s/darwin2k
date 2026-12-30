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
//   $Id: cfgFilter.h,v 1.4 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: cfgFilter.h,v $
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCcfgFilter_h
#define INCcfgFilter_h

class configuration;
class paramParser;

#include <map>
#include <utility>
#include <vector>

#ifdef D2K_INTERNAL
#include <pmComponent.h>
#else
#include <darwin2k/pmComponent.h>
#endif

//////////////////////////////////////////////////////////////////////
//  cfgFilter - base class for filters
//////////////////////////////////////////////////////////////////////
class cfgFilter : public pmComponent {
 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(cfgFilter);
  DECLARE_PARENT_CLASS(pmComponent);

  virtual int acceptable(configuration *cfg) const = 0;
  virtual int readParams(paramParser *p);
};

//////////////////////////////////////////////////////////////////////
//  dofFilter - filters based on allowable # DOFs
//////////////////////////////////////////////////////////////////////
class dofFilter : public cfgFilter {
 public:
  int min, max;

  MAKE_COVER_FUNCTIONS(dofFilter);
  DECLARE_PARENT_CLASS(cfgFilter);

  dofFilter(void) {
    min = 0;
    max = 8;
  }

  virtual int readParams(paramParser *p);
  virtual int acceptable(configuration *cfg) const;
};

//////////////////////////////////////////////////////////////////////
//  endPointFilter - filters based on allowable # endpoints
//////////////////////////////////////////////////////////////////////
class endPointFilter : public cfgFilter {
 public:
  int min, max;

  MAKE_COVER_FUNCTIONS(endPointFilter);
  DECLARE_PARENT_CLASS(cfgFilter);

  endPointFilter(void) { min = max = 1; }

  virtual int readParams(paramParser *p);
  virtual int acceptable(configuration *cfg) const;
};

//////////////////////////////////////////////////////////////////////
//  moduleRedundancyFilter - filters based on whether any
//    pairs of connected modules are allowable or not
//////////////////////////////////////////////////////////////////////
class moduleRedundancyFilter : public cfgFilter {
 public:
  /// the pairs of connectors that must not be connected, by the class IDs of
  /// the modules (the smaller one first)
  std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> illegalPairs;

  MAKE_COVER_FUNCTIONS(moduleRedundancyFilter);
  DECLARE_PARENT_CLASS(cfgFilter);

  int pairAcceptable(int moduleID1, int connID1, int moduleID2,
                     int connID2) const;
  virtual int readParams(paramParser *p);
  virtual int acceptable(configuration *cfg) const;
};

int applyFilters(configuration *cfg,
                 std::vector<std::unique_ptr<pmComponent>> *filters);

#endif /* INCcfgFilter_h */
