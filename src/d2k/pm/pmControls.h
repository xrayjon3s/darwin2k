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
//////////////////////////////////////////////////////////////////////

#ifndef INCpmControls_h
#define INCpmControls_h

#include <string>
#include <vector>

class pmObject;
class pmParameters;

/// A rate that can be changed while the population manager is running
struct pmRate {
  const char *label;
  double pmParameters::*value;

  /// the crossover rates may add up to at most 1
  bool isCrossover;
};

/// all rates, in the order in which to show them
const std::vector<pmRate> &pmRates(void);

/** Sets a rate if the new value is allowed. Otherwise leaves it alone and
 * returns false. In both cases message describes what happened. The caller
 * has to call pmObject::updateOperatorProbabilities() for the change to have
 * an effect.
 */
bool setPmRate(pmParameters *params, const pmRate &rate, double value,
               std::string *message);

/// Progress of the population manager
struct pmStatus {
  int individuals;
  int population, populationSize;
  int feasible, optimal;
  int evaluationQueue, pendingQueue;

  /// requirement group; numGroups is 0 without requirement prioritization
  int group, numGroups;
};

pmStatus getPmStatus(const pmObject &obj);

/// ids of the configurations in the population
std::vector<int> pmConfigurationIds(const pmObject &obj);

/** Returns the id that is step places after current, wrapping around at both
 * ends. Returns the first one if current is not in ids, and current if ids is
 * empty.
 */
int neighborId(const std::vector<int> &ids, int current, int step);

#endif /* INCpmControls_h */
