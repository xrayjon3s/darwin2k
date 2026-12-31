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
//   $Id: pdb.h,v 1.6 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: pdb.h,v $
//   Revision 1.6  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCpdb_h
#define INCpdb_h

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#ifdef D2K_INTERNAL
#include <containers.h>
#include <configuration.h>
#else
#include <darwin2k/containers.h>
#include <darwin2k/configuration.h>
#endif

namespace json {
class Value;
}
class metricSelector;
class metricSpecifierList;

class fitnessObj {
 public:
  double raw, std, adj;
};

class cfgRecord {
 public:
  int index, nm;
  int inOptimalSet;
  int feasible;
  int instances;
  int parentID1, parentID2;
  unsigned long moduleKey, paramKey;
  std::vector<fitnessObj> fitness;
  std::unique_ptr<configuration> cfg;
  /// the evaluator that has the configuration; empty if none
  std::string evalName;
  /// how often an evaluator died while it had the configuration
  int numCrashes = 0;

  cfgRecord(std::unique_ptr<configuration> c, int numMetrics)
      : fitness(numMetrics), cfg(std::move(c)) {
    nm = numMetrics;
    feasible = 0;
    instances = 1;
    index = -1;
    moduleKey = paramKey = 0;
    inOptimalSet = 0;
    parentID1 = parentID2 = -1;
  }
};

class dfExpr;

class populationDB {
  int maxSize;
  int nmetrics;

 public:
  /// the records for each pair of module key and parameter key
  std::map<std::pair<unsigned long, unsigned long>, std::vector<cfgRecord *>>
      cfgHash;
  std::vector<std::unique_ptr<cfgRecord>> cfgs;
  /// the members of cfgs that are not inferior to any other
  std::vector<cfgRecord *> optimalCfgs;
  std::vector<double> sumAdj;     // weighted by # instances
  std::vector<double> sumInv;     // not weighted by # instances
  std::vector<double> optSumInv;  // sumInv for optimal set
  std::vector<double> metricWt;
  std::vector<int>
      metricSense;  // 1 = bigger raw value is better, 0 = smaller->better
  dfExpr *df;
  std::unique_ptr<metricSelector> selector;
  enum { weightedSum, cdf, mdf, req };
  int selectionMode;
  int totalCfgs;  // accounts for multiple instances
  int numFeasible;
  int weightByInstance;
  int lastAddedCfgWasBetter;
  int advancementID;
  int strictlyOptimal;
  int preventDuplicates;

  populationDB(int size, int nmetrics);
  ~populationDB(void);

  void clearOptimalSet(void);
  int updateOptimalSet(cfgRecord *cr);
  int nextRequirementGroup(int clearSubgraphFlags);
  /// Adds the configuration, and returns the record in the population. Returns
  /// null, and deletes the record, if there is an equal configuration already.
  cfgRecord *addCfg(std::unique_ptr<cfgRecord> rec);
  /// Returns null if the configuration is not in the population.
  std::unique_ptr<cfgRecord> removeCfg(cfgRecord *cr);
  cfgRecord *chooseGoodCfg(void);
  cfgRecord *chooseBadCfg(void);
  cfgRecord *chooseRandomCfg(void);

  void deleteCfgs(void);
  /// The configuration with its fitness values, for files.
  json::Value recordToJson(const cfgRecord &rec) const;
  void writeOptimalSet(const char *filename);
  void writeFeasibleSet(const char *filename);
  void writePopulation(const char *filename);

  void decimate(int newSize);
  void increaseSize(int newSize);

  int size(void) { return maxSize; }
  int numMetrics(void) { return nmetrics; }
  cfgRecord *getCfgRecByID(int id);
  cfgRecord *getCfgRec(int i) { return cfgs[i].get(); }
  cfgRecord *getOptimalRec(int i) { return optimalCfgs[i]; }
  configuration *getOptimalCfg(int i) { return optimalCfgs[i]->cfg.get(); }
  configuration *getCfg(int i) { return cfgs[i]->cfg.get(); }
  int numCfgs(void) { return isize(cfgs); }

  cfgRecord *inHash(cfgRecord *rec);
  /// Returns the record of an equal configuration, or null if rec was added.
  cfgRecord *addToHash(cfgRecord *rec);
  void removeFromHash(cfgRecord *rec);
};

/// computes the keys that identify equal configurations in cfgHash
void computeKeys(configuration *cfg, unsigned long &moduleHash,
                 unsigned long &paramHash);

#endif /* INCpdb_h */
