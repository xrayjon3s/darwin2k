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

#define D2K_INTERNAL
#include <pmControls.h>

#include <stdio.h>

#include <algorithm>

#include <pdb.h>
#include <pm.h>
#include <req.h>

const std::vector<pmRate> &pmRates(void) {
  static const std::vector<pmRate> rates = {
      {"CP crossover", &pmParameters::cpXoverRate, true},
      {"Module crossover", &pmParameters::xoverRate, true},
      {"Parameter crossover", &pmParameters::paramXoverRate, true},
      {"Deletion", &pmParameters::deletionRate, false},
      {"Insertion", &pmParameters::insertionRate, false},
      {"Replacement", &pmParameters::replacementRate, false},
      {"Parameter mutation", &pmParameters::paramMutationRate, false},
      {"Attachment mutation", &pmParameters::attMutationRate, false},
      {"Permutation", &pmParameters::permutationRate, false},
  };
  return rates;
}

bool setPmRate(pmParameters *params, const pmRate &rate, double value,
               std::string *message) {
  // Written so that NaN fails too.
  if (!(value >= 0 && value <= 1)) {
    *message = "Rate should be between 0 and 1.";
    return false;
  }

  if (rate.isCrossover) {
    double sum = value;
    for (const pmRate &other : pmRates()) {
      if (other.isCrossover && other.value != rate.value) {
        sum += params->*other.value;
      }
    }
    // Allow for rounding: 0.6 + 0.3 + 0.1 is not exactly 1.
    if (sum > 1 + 1e-9) {
      *message = "Crossover rates should add up to at most 1.";
      return false;
    }
  }

  params->*rate.value = value;
  char number[40];
  snprintf(number, sizeof(number), "%.2f", value);
  *message = std::string(rate.label) + " rate set to " + number + ".";
  return true;
}

pmStatus getPmStatus(const pmObject &obj) {
  pmStatus s = {};
  s.individuals = obj.currentIndividual;
  s.populationSize = obj.params.popSize;
  s.evaluationQueue = isize(obj.evalQ);
  s.pendingQueue = isize(obj.pendingQ);
  if (obj.pdb) {
    s.population = isize(*obj.pdb->cfgs);
    s.feasible = obj.pdb->numFeasible;
    s.optimal = isize(*obj.pdb->optimalCfgs);
    if (obj.pdb->selectionMode == populationDB::req && obj.pdb->selector) {
      s.group = obj.pdb->selector->currentIndex;
      s.numGroups = isize(*obj.pdb->selector->groups);
    }
  }
  return s;
}

std::vector<int> pmConfigurationIds(const pmObject &obj) {
  std::vector<int> ids;
  if (!obj.pdb) return ids;
  for (int i = 0; i < obj.pdb->numCfgs(); i++) {
    ids.push_back(obj.pdb->getCfg(i)->id);
  }
  return ids;
}

int neighborId(const std::vector<int> &ids, int current, int step) {
  if (ids.empty()) return current;
  auto it = std::find(ids.begin(), ids.end(), current);
  if (it == ids.end()) return ids.front();
  int n = static_cast<int>(ids.size());
  int index = (static_cast<int>(it - ids.begin()) + step) % n;
  return ids[index < 0 ? index + n : index];
}
