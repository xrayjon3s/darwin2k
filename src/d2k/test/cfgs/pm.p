#populationManager  

double TO_RAD = 0.017453293;
double M_PI = 3.1415;

char embryoFilename[80] = "/user/blah/software/data/manip3/9/embryos.l";
char moduleDBFilename[80] = "/user/blah/software/data/manip3/9/test-mdb.l";
char popFilename[80] = "/user/blah/software/data/manip3/9/init.l";

enum selectionMode { weightedSum, cdf, mdf, req } = req;
char componentDBFilename[80] = "componentDB";

int randomSeed = 2489761;  /* was 1234 in prev runs */

/*
 *  pmParameters
 */
int logAllOptimalSets = 0;
int optimalLogInterval = 2000;
int logPopulation = 1;
int readPopulation = 1;
int reevaluatePopulation = 0; 
int evaluateIndividual = -1;
int saveAfterDecimation = 0;

int initPopSize = 5000;
int popSize = 100;  
int maxIndividuals = 80000;
int numMetrics = 7;
int scaleMetrics = 0;
double cullRate = 0.0;
double cullFraction = 0.000;
double runTime = 6.0;

double cpXoverRate = 0.3;
double xoverRate = 0.4;
double paramXoverRate = 0.2; 
double paramMutationRate = 0.05; 
double attMutationRate = 0.02;
double replacementRate = 0.02;
double insertionRate = 0.02;
double deletionRate = 0.02;
double permutationRate = 0.02;

char evalType[80] = "pathEvaluator";
char evalParamFile[200] = "dyn-eval.p"; 
/*
 * filter info
 */
int dofFilterMin = 5;
int dofFilterMax = 7;
double massFilterMin = 0.0;
double massFilterMax = 100000.0;
int endPointFilterNum = 1;

/* 
 * metric info
 */
char metricName0[80] = "pathCompletionMetric";
enum metricMode0 {MIN, MAX, AVG, RMS, INTEGRAL} = MIN;
double metricWt0 = 1000.0;
double metricMin0 = 0.0;
double metricMax0 = 1.0;
double metricScale0 = 4.0; 
int metricPriority0 = 0;
char metricOp0[20] = "==";
double metricThresh0 = 1.0;

char metricName1[80] = "collisionMetric";
enum metricMode1 {MIN, MAX, AVG, RMS, INTEGRAL} = INTEGRAL;
double metricWt1 = 100.0;
double metricMin1 = 0.0;
double metricMax1 = 10.0;
double metricScale1 = 1.0;
int metricPriority1 = 0;
char metricOp1[20] = "==";
double metricThresh1 = 0.0;

char metricName2[80] = "positionErrorMetric";
enum metricMode2 {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double metricWt2 = 1.0;
double metricMin2 = 0.0;
double metricMax2 = 0.3;
double metricScale2 = 200.0;
int metricPriority2 = 0;
char metricOp2[20] = "<=";
double metricThresh2 = 0.002;

char metricName3[80] = "actuatorSaturationMetric";
enum metricMode3 {MIN, MAX, AVG, RMS, INTEGRAL} = AVG;
double metricWt3 = 10.0; 
double metricMin3 = 0.0;
double metricMax3 = 200.0;
double metricScale3 = 0.05;
int metricPriority3 = 1;
char metricOp3[20] = "==";
double metricThresh3 = 0.0;

char metricName4[80] = "linkDeflectionMetric";
enum metricMode4 {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double metricWt4 = 1.0;
double metricMin4 = 0.0009;
double metricMax4 = 0.5;
double metricScale4 = 1000.0;
int metricPriority4 = 1;
char metricOp4[20] = "<=";
double metricThresh4 = 0.001;

char metricName5[80] = "massMetric";  
enum metricMode5 {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double metricWt5 = 1.0;
double metricMin5 = 0.0;
double metricMax5 = 100.0;
double metricScale5 = 0.05;
int metricPriority5 = 2;
char metricOp5[20] = "NOP";
double metricThresh5 = 0.0;

char metricName6[80] = "timeMetric";  
enum metricMode6 {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double metricWt6 = 1.0;
double metricMin6 = 18.0;
double metricMax6 = 60.0;
double metricScale6 = 1.0;
int metricPriority6 = 2;
char metricOp6[20] = "NOP";
double metricThresh6 = 0.0;









