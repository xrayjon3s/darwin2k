#ifndef INCpm_h
#define INCpm_h

#include <systemIncs.h>
#include <ptrList.h>
#include <pdb.h>
#include <messages.h>

#define USE_NEW_REQ_ADV 0

class configuration;
class populationDB;
class crossoverOp;
class paramCrossoverOp;
class CPCrossoverOp;
class componentDB;
class geneticOp;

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
  int creationTimeout;
  int debugLimit;
  int minLimit;
  int doSubgraphFixing;
  int fillAtStartOfGroup;
  int stopAtMax;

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
};


class freeEvaluator {
public:
  char moduleName[100];
  freeEvaluator *next;
};

#define PM_PTAB_SIZE 50

class pmObject {
public:
  int pass;
  int currentIndividual;
  int numEndPoints;
  int freeQlen;
  int pendingQlen;
  int evalQlen;
  int lastImprovement;
  pmParameters params;
  evaluatorInitData evData;
  ptrList *embryos;
  populationDB *pdb;
  ptrList *pmComponents;
  ptrList *filters;
  ptrList *initialPopulation;
  ptrList *obstacles;
  cfgRecord *evalQ, *evalQTail;
  cfgRecord *pendingQ, *pendingQTail;
  freeEvaluator *freeQ, *freeQTail;
  crossoverOp *xover;
  paramCrossoverOp *paramXover;
  CPCrossoverOp *cpXover;
  ptrList *mutOps;
  metricSpecifierList metrics;
  componentDB *compDB;
  const char *outputDir;
  double ptab[PM_PTAB_SIZE];
  double minMutationP, maxMutationP;

  pmObject(void) {
    pass = 0;
    currentIndividual = 0;
    lastImprovement = 0;
    pdb = NULL;
    filters = new ptrList;
    embryos = new ptrList;
    mutOps = new ptrList;
    obstacles = new ptrList;
    evalQ = evalQTail = NULL;
    pendingQ = pendingQTail = NULL;
    freeQ = freeQTail = NULL;
    freeQlen = pendingQlen = evalQlen = 0;
    compDB = NULL;
    initialPopulation = NULL;
    maxMutationP = 0.4;
  }
  ~pmObject(void);
  
  void cull(void);
  void generateOffspring(void);
  void fillFromCurrentPopulation(void);
  void addToPopulation(cfgRecord *rec);
  void freeQueues(void);
  void checkQueues(void);
  void updateOperatorProbabilities(void);

  // methods for adaptive mutation probabilities
  void updateMutationWeights(void);
  void initializeProbabilityTable(void);
  void fillProbabilityTable(double amin, double amax);
  double computeMutationProbability(double alpha);
  double computeAlpha(double desiredPMutation);

  void addToEvalQueue(cfgRecord *rec);
  cfgRecord *removeEvalHead(void);
  int evalQueueEmpty(void) { return evalQ == NULL; }

  void addToPendingQueue(cfgRecord *rec);
  cfgRecord *removePendingHead(void);
  cfgRecord *removeFromPendingQueue(int id);
  int pendingQueueEmpty(void) { return pendingQ == NULL; }

  void addToFreeQueue(freeEvaluator *rec);
  freeEvaluator *removeFreeHead(void);
  int freeQueueEmpty(void) { return freeQ == NULL; }

  geneticOp *getOp(int i) { return (geneticOp *)(mutOps->list[i]); }
};

configuration *applyMutations(configuration *cfg, ptrList *ops,
			      int uniformProbability = 0);
int generatePopulation(ptrList *embryos, int size, 
		       ptrList *newCfgs, ptrList *filters,
		       int timeout);
pmObject *readFiles(char *pfilename);
int getNextCfgId(void);
void setCfgId(int next);
void writeScatterPlots(pmObject *obj);

//
// communications stuff
//
void initComm(void);
int handleMessages(pmObject *obj);
void setActiveMetrics(char *active, int nmetrics);
void sendCfg(configuration *cfg, char *moduleName);
void sendKillMessage(void);
void handleNewConnections(pmObject *obj);
void handleReadyMessages(pmObject *obj);
void handleResultMessages(pmObject *obj);
void resetTimer(void);

//
// display stuff
//
void initDisplay(int argc, char *argv[], pmObject *obj, 
		 const char *paramFilename); 
void checkDisplay(void);
void clearStatusBar(void);
void printStatusMessage(const char *fmt, ...);

int initializePMDB(void);

#endif /* INCpm_h */
