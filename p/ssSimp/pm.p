#populationManager   

double TO_RAD = 0.017453293;
double M_PI = 3.1415;

char kernelFilename[80] = "p/ssSimp/embryos.l";
char moduleDBFilename[80] = "p/ssSimp/mdbPrismatic.l";
enum selectionMode { weightedSum, cdf, mdf, req } = req;
char componentDBFilename[80] = "p/ssSimp/ssDB";

int randomSeed = -1;
int numTaskParams = 6;

/*
 *  pmParameters
 */
int logAllOptimalSets = 1;
int optimalLogInterval = 5000;
int logPopulation = 0;
int logInterval = 5000; 
int readPopulation = 0;
char popFilename[80] = "final.l";
int reevaluatePopulation = 0; 
int evaluateIndividual = -1;
int saveAfterDecimation = 0;   
int reuseEmbryos = 0;
int minLimit = 500;

int useAdaptiveMutation = 1;
double adaptiveMutationTimeConstant = 5.0; 

int initPopSize = 1000;
int popSize = 100;
int maxIndividuals = 80000;
int stageLimit = 30000;
int stopAtMax = 1;

int newMetricSpec = 1;
int numMetrics = 7;
int scaleMetrics = 0; 
double cullRate = 0.0;
double cullFraction = 0.000;
double runTime = 24.0;

double cpXoverRate = 0.05;
double xoverRate = 0.65;
double paramXoverRate = 0.25; 
double paramMutationRate = 0.02; 
double attMutationRate = 0.01;
double replacementRate = 0.01;
double insertionRate = 0.01;
double deletionRate = 0.01;
double permutationRate = 0.01;
int doSubgraphFixing = 1;

char evalType[80] = "pathEvaluator";
char evalParamFile[200] = "p/ssSimp/ssEval.p"; 


/************************************************************ 
 * filter info
 ************************************************************/

/************************************************************/
#pmComponent0
char componentType[80] = "dofFilter";
int min = 5;
int max = 7;

/************************************************************/
#pmComponent1
char componentType[80] = "endPointFilter";
int min = 1;
int max = 1;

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

char moduleName1_3[80] = "hollowTube";
char moduleName2_3[80] = "hollowTube";
int connectorID1_3 = -1;
int connectorID2_3 = -1;

char moduleName1_4[80] = "prismaticTube";
char moduleName2_4[80] = "prismaticTube";
int connectorID1_4 = -1;
int connectorID2_4 = -1;

/* 
 * metric info
 */
/**********************************************************************/
#metric0 
char name[80] = "pathCompletionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MIN;
double wt = 1000.0;
double min = 0.0;
double max = 1.0;
double scale = 0.1;   /* 0.1 more = 2x selection prob */
int priority = 0;
char op[20] = "==";
double thresh = 1.0;

/**********************************************************************/
#metric1
char name[80] = "collisionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = INTEGRAL;
double wt = 100.0;
double min = 0.0;
double max = 200.0;
double afdi = 1.0;   /* 1.0 less = 2x prob of selection */
int priority = 0;
char op[20] = "==";
double thresh = 0.0;

/**********************************************************************/
#metric2
char name[80] = "positionErrorMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.005;
double max = 0.5;
double afdi = 0.01;   /* 1cm less = 2x selection prob */
int priority = 0;
char op[20] = "<=";
double thresh = 0.03;

/**********************************************************************/
#metric3
char name[80] = "actuatorSaturationMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 10.0; 
double min = 0.7;
double max = 200.0;
double scale = 1.0;  /* 1 less = 2x selection prob */
int priority = 1;
char op[20] = "<=";
double thresh = 1.0;  

/**********************************************************************/
#metric4
char name[80] = "linkDeflectionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.001999;
double max = 0.01;
double afdi = 0.001;  /* 1mm less = 2x prob */
int priority = 1;
char op[20] = "<=";
double thresh = 0.002;

/**********************************************************************/
#metric5
char name[80] = "massMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.0;
double max = 100.0;
double afdi = 5.0;   /* 5kg less = 2x selection prob */
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;

/**********************************************************************/
#metric6
char name[80] = "timeMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.0;
double max = 60.0;
double afdi = 2.0;    /* 2sec less = 2x selection prob */
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;









 
