#populationManager  

double TO_RAD = 0.017453293;
double M_PI = 3.1415;

char embryoFilename[80] = "p/ff/ffEmbryos.l";
char moduleDBFilename[80] = "p/ff/ffMdb.l";
char popFilename[80] = "/user/blah/software/data/ff/3/init/final.l";

enum selectionMode { weightedSum, cdf, mdf, req } = req;
char componentDBFilename[80] = "p/ff/ffDB";

int randomSeed = -1;
int numTaskParams = 6;

/*
 *  pmParameters
 */
int logAllOptimalSets = 0;
int optimalLogInterval = 2000;
int logPopulation = 0;
int readPopulation = 1;
int reevaluatePopulation = 0; 
int evaluateIndividual = -1;
int saveAfterDecimation = 0;  
int reuseEmbryos = 0;

int useAdaptiveMutation = 1;
double adaptiveMutationTimeConstant = 5.0;

/*int debugLimit = 20;*/
int initPopSize = 200;
int creationTimeout = 20000;
int popSize = 200;
int maxIndividuals = 50000;
int stageLimit = 40000;
int numMetrics = 9;
int scaleMetrics = 0;
int stopAtMax = 1;
double cullRate = 0.0;
double cullFraction = 0.000;
double runTime = 30.0;

double cpXoverRate = 0.3;
double xoverRate = 0.4;
double paramXoverRate = 0.2; 
double paramMutationRate = 0.02; 
double attMutationRate = 0.01;
double replacementRate = 0.01;
double insertionRate = 0.01;
double deletionRate = 0.01;
double permutationRate = 0.01;

char evalType[80] = "ffEvaluator"; 
char evalParamFile[200] = "p/ff/ff2.p"; 
int newMetricSpec = 1;

/************************************************************
 * filter info
 ************************************************************/

/************************************************************/
#pmComponent0
char componentType[80] = "dofFilter";
int min = 20;
int max = 22;

/************************************************************/
#pmComponent1
char componentType[80] = "endPointFilter";
int min = 2;
int max = 2;

/************************************************************/
#pmComponent2
char componentType[80] = "moduleRedundancyFilter";

int numIllegalPairs = 5;
int verboseLevel = 1;

char moduleName1_0[80] = "inlineRevolute2";
char moduleName2_0[80] = "inlineRevolute2";
int connectorID1_0 = -1;
int connectorID2_0 = -1;

char moduleName1_1[80] = "rightAngleJoint";
char moduleName2_1[80] = "inlineRevolute2";
int connectorID1_1 = 1;
int connectorID2_1 = -1;

char moduleName1_2[80] = "rightAngleJoint";
char moduleName2_2[80] = "rightAngleJoint";
int connectorID1_2 = 1;
int connectorID2_2 = 1;

char moduleName1_3[80] = "MEETool";
char moduleName2_3[80] = "offsetElbow";
int connectorID1_3 = 0;
int connectorID2_3 = -1;

char moduleName1_4[80] = "MEETool";
char moduleName2_4[80] = "rightAngleJoint";
int connectorID1_4 = 0;
int connectorID2_4 = 0;

/*********************************************************************** 
 * metric info
 ***********************************************************************/

/************************************************************/
#metric0
char name[80] = "pathCompletionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MIN;
double wt = 1000.0;
double min = 0.0;
double max = 1.0;
double scale = 6.93;   /* 0.1 more = 2x selection prob */
int priority = 0;
char op[20] = "==";
double thresh = 1.0;

/************************************************************/
#metric1
char name[80] = "collisionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = INTEGRAL;
double wt = 100.0;
double min = 0.0;
double max = 400.0;
double scale = 0.693;   /* 1 less = 2x prob */
int priority = 0;
char op[20] = "==";
double thresh = 0.0;

/************************************************************/
#metric2
char name[80] = "positionErrorMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 100.0;
double min = 0.0029;
double max = 0.1;
double scale = 138.6;  /* 5mm less = 2x prob */
int priority = 0;
char op[20] = "<=";
double thresh = 0.003;

/************************************************************/
#metric3
char name[80] = "dynamicPathCompletionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1000.0;
double min = 0.0;
double max = 1.0;
double scale = 6.93; 
int priority = 1;
char op[20] = "==";
double thresh = 1.0;

/************************************************************/
#metric4
char name[80] = "linkDeflectionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.0009;
double max = 0.01;
double scale = 693.0;  /* 1mm less = 2x prob */
int priority = 1;
char op[20] = "<=";
double thresh = 0.001;

/************************************************************/
#metric5
char name[80] = "continuousSaturationMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.3;
double max = 100.0;
double scale = 6.9;  /* 0.1 less = 2x selection prob */
int priority = 1;
char op[20] = "<=";
double thresh = 0.8;

/************************************************************/
#metric6
char name[80] = "massMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 267.0;
double max = 10000.0;
double scale = 0.035;  /* 20kg less = 2x selection prob */
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;

/************************************************************/
#metric7
char name[80] = "powerMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = INTEGRAL;
double wt = 1.0;
double min = 0.0;
double max = 20000.0;
double scale = 0.002;   /* 300J less = 2x selection prob */
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;

/************************************************************/
#metric8
char name[80] = "timeMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.0;
double max = 100.0;
double scale = 0.34;    /* 2sec less = 2x selection prob */
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;










 
