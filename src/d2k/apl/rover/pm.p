#libraries
int numLibs = 1;
char libraryName0[80] = "libsynPMIRT.so";

#populationManager

double TO_RAD = 0.017453293;
double M_PI = 3.1415;

char outputDir[80] = "software/src/amll/data/1";
char kernelFilename[80] = "software/src/amll/p/kernel.l";
char moduleDBFilename[80] = "software/src/amll/p/mdb.l";
char componentDBFilename[80] = "software/src/amll/componentDB";
enum selectionMode { weightedSum, cdf, mdf, req } = req;

int randomSeed = -1;
int numTaskParams = 0;

/*
 *  pmParameters
 */
int logPopulation = 0;
int logInterval = 1000; 
int readPopulation = 0;
char popFilename[80] = "software/src/amll/data/1/start.l";
int reevaluatePopulation = 0; 
int evaluateIndividual = -1;
int saveAfterDecimation = 1;   
int minLimit = 300;
int advLimit = 500;

int useAdaptiveMutation = 1;
double adaptiveMutationTimeConstant = 5.0; 

int initPopSize = 300;
int popSize = 50;
int maxIndividuals = 30000;
int stageLimit = 5000;
int stopAtMax = 1;
double runTime = 8.0;

enum selectionMode { weightedSum, cdf, mdf, req } = req;


double cpXoverRate = 0;
double paramXoverRate = 0.95;
double xoverRate = 0;

double paramMutationRate = 0.05;
double attMutationRate = 0;
double replacementRate = 0;
double insertionRate = 0;
double deletionRate = 0;
double permutationRate = 0;

int numMetrics = 8;
char evalType[80] = "amllEvaluator";
char evalParamFile[200] = "software/src/amll/eval.p"; 

/*********************************************************************** 
 * metric info
 ***********************************************************************/

/************************************************************/
#metric0
char name[80] = "taskCompletionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MIN;
double wt = 1000.0;
double min = 0.0;
double max = 1.0;
double afdi = 0.1;
int priority = 0;
char op[20] = "==";
double thresh = 1.0;

/************************************************************/
#metric1
char name[80] = "collisionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 100.0;
double min = 0.5;
double max = 2.0;
double afdi = 0.2;
int priority = 0;
char op[20] = "<=";
double thresh = 1.5;

/************************************************************/
#metric2
char name[80] = "motorRevolutionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 100.0;
double min = 1e6;
double max = 50e6;
double afdi = 1e6;
int priority = 1;
char op[20] = "<=";
double thresh = 5e6;

/************************************************************/
#metric3
char name[80] = "continuousSaturationMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.5;
double max = 10.0;
double afdi = 0.2; 
int priority = 1;
char op[20] = "<=";
double thresh = 0.8;

/************************************************************/
#metric4
char name[80] = "structuralSafetyMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MIN;
double wt = 1.0;
double min = 0.6;
double max = 3.0;
double afdi = 0.5; 
int priority = 1;
char op[20] = "<=";
double thresh = 1.0;

/************************************************************/
#metric5
char name[80] = "massMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 10.0;
double max = 50.0;
double afdi = 5;  /* 5kg */
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;

/************************************************************/
#metric6
char name[80] = "payloadFractionMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = INTEGRAL;
double wt = 1.0;
double min = 0.0;
double max = 1.0;
double afdi = 0.1;  /* 10% */
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;

/************************************************************/
#metric7
/* acceleration*velocity */
char name[80] = "specificPowerMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = AVG;
double wt = 1.0;
double min = 0.0;
double max = 3.0;  /* m/s^2  * m/s */
double afdi = 0.5;  
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;










 
