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
//   $Id: pm.h,v 1.15 2002/07/26 14:01:16 xrayjones Exp $
//
// Change history:
//   $Log: pm.h,v $
//   Revision 1.15  2002/07/26 14:01:16  xrayjones
//   UPdated
//
//   Revision 1.14  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCpm_h
#define INCpm_h

#include <deque>
#include <memory>
#include <string>
#include <vector>

#ifdef D2K_INTERNAL
#include <globals.h>
#include <containers.h>
#include <pdb.h>
#include <messages.h>
#include <dynamicLibs.h>
#else
#include <darwin2k/globals.h>
#include <darwin2k/containers.h>
#include <darwin2k/pdb.h>
#include <darwin2k/messages.h>
#include <darwin2k/dynamicLibs.h>
#endif

#define USE_NEW_REQ_ADV 0

class configuration;
class populationDB;
class crossoverOp;
class paramCrossoverOp;
class CPCrossoverOp;
class componentDB;
class geneticOp;
class pmCmdMsg;
class pmComponent;

class pmParameters {
 public:
  int popSize;
  int initPopSize;
  int maxIndividuals;
  int stageLimit;
  int numMetrics;
  int numTaskParams;
  int readPopulation;
  int readFitness;
  int reevaluatePopulation;
  int evaluateIndividual;
  int logAllOptimalSets;
  int logPopulation;
  int logInterval;
  int optimalLogInterval;
  int saveAndQuitAfterCreation;
  int saveAfterDecimation;
  int useAdaptiveMutation;
  int reuseEmbryos;
  double creationTimeout;
  int debugLimit;
  int minLimit;
  int advLimit;
  int doSubgraphFixing;
  int fillAtStartOfGroup;
  int stopAtMax;
  double commTimeout;

  int useDisplay;

  double runTime;
  double adaptiveMutationTimeConstant;

  double xoverRate;
  double paramXoverRate;
  double cpXoverRate;
  double paramMutationRate;
  double attMutationRate;
  double replacementRate;
  double insertionRate;
  double deletionRate;
  double permutationRate;
  double maxMutationP;
};

#define PM_PTAB_SIZE 50

class pmObject {
 public:
  int pass;
  int currentIndividual;
  int numEndPoints;
  int lastImprovement;
  pmParameters params;
  evaluatorInitData evData;
  std::vector<std::unique_ptr<configuration>> embryos;
  std::unique_ptr<populationDB> pdb;
  std::unique_ptr<std::vector<std::unique_ptr<pmComponent>>> filters;
  std::vector<std::unique_ptr<configuration>> initialPopulation;
  /// configurations waiting for an evaluator
  std::deque<std::unique_ptr<cfgRecord>> evalQ;
  /// configurations that are being evaluated
  std::deque<std::unique_ptr<cfgRecord>> pendingQ;
  /// the names of evaluators that wait for a configuration
  std::deque<std::string> freeQ;
  std::unique_ptr<crossoverOp> xover;
  std::unique_ptr<paramCrossoverOp> paramXover;
  std::unique_ptr<CPCrossoverOp> cpXover;
  std::unique_ptr<std::vector<std::unique_ptr<geneticOp>>> mutOps;
  metricSpecifierList metrics;
  std::unique_ptr<componentDB> compDB;
  double ptab[PM_PTAB_SIZE];
  char outputDir[400];
  double minMutationP;

  pmObject(void);
  ~pmObject(void);

  void cull(void);
  void generateOffspring(void);
  void fillFromCurrentPopulation(void);
  void addToPopulation(std::unique_ptr<cfgRecord> rec);
  void checkQueues(void);

  /** Takes the configuration of the result from pendingQ, and adds it to the
   * population. Returns 0 if it isn't there. */
  int addResult(const evaluationResult &result);
  void updateOperatorProbabilities(void);

  // methods for adaptive mutation probabilities
  void updateMutationWeights(void);
  void initializeProbabilityTable(void);
  void fillProbabilityTable(double amin, double amax);
  double computeMutationProbability(double alpha);
  double computeAlpha(double desiredPMutation);

  void addToEvalQueue(std::unique_ptr<cfgRecord> rec);
  void addToEvalQueueHead(std::unique_ptr<cfgRecord> rec);
  std::unique_ptr<cfgRecord> removeEvalHead(void);
  int evalQueueEmpty(void) { return evalQ.empty(); }

  void addToPendingQueue(std::unique_ptr<cfgRecord> rec);
  std::unique_ptr<cfgRecord> removePendingHead(void);
  std::unique_ptr<cfgRecord> removeFromPendingQueue(int id);
  int pendingQueueEmpty(void) { return pendingQ.empty(); }

  void addToFreeQueue(const std::string &name);
  int freeQueueEmpty(void) { return freeQ.empty(); }

  /// Sends the next configurations to the evaluators that wait for one.
  void sendToFreeEvaluators(void);
  /// Sends the configuration, and keeps it until the result arrives.
  void sendToEvaluator(std::unique_ptr<cfgRecord> rec, const std::string &name);

  geneticOp *getOp(int i) { return (*mutOps)[i].get(); }

  int composeFilename(char fullName[], const char *relativeName,
                      int maxLen = -1);
};

/// Returns a mutated copy, or null if there was no mutation.
std::unique_ptr<configuration> applyMutations(
    configuration *cfg, std::vector<std::unique_ptr<geneticOp>> *ops,
    int uniformProbability = 0);
int generatePopulation(std::vector<std::unique_ptr<configuration>> *embryos,
                       int size,
                       std::vector<std::unique_ptr<configuration>> *newCfgs,
                       std::vector<std::unique_ptr<pmComponent>> *filters,
                       int timeout);
std::unique_ptr<pmObject> readFiles(
    char *pfilename, char *overrideOutputDir,
    d2kDynamicLibType initTypes = INITIALIZE_PM_TYPES);
int getNextCfgId(void);
void setCfgId(int next);
void writeScatterPlots(pmObject *obj);
void advanceToNextGroup(pmObject *obj);
void pmMainLoop(pmObject *obj, int argc, char *argv[]);
int processCmd(pmObject *obj, pmCmdMsg *msg);
//
// communications stuff
//
void initComm(void);
void pmMessageIdle(double secs);
int handleMessages(pmObject *obj);
void setActiveMetrics(char *active, int nmetrics);
void sendCfg(configuration *cfg, const char *moduleName);
void sendKillMessage(void);
void handleNewConnections(pmObject *obj);
void handleReadyMessages(pmObject *obj);
int handleResultMessages(pmObject *obj);
void resetTimer(void);

//
// display stuff
//
void initDisplay(int argc, char *argv[], pmObject *obj,
                 const char *paramFilename);
void checkDisplay(void);
void clearStatusBar(void);
void printStatusMessage(const char *fmt, ...);

//
// other
//
int initializePMDB(void);

#endif /* INCpm_h */
