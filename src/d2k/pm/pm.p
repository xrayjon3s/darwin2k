#populationManager

double TO_RAD = 0.017453293;
double M_PI = 3.1415;

char embryoFilename[80] = "/user/blah/software/data/manip2/10/embryos.l";
char moduleDBFilename[80] = "/user/blah/software/data/manip2/10/test-mdb.l";
char popFilename[80] = "/user/blah/software/data/manip2/10/start.l";

enum selectionMode { weightedSum, cdf, mdf, req } = req;
char mdfFileName[80] = "/user/blah/software/data/manip2/10/mdf.c";
char fdfFileName[80] = "/user/blah/software/data/manip2/10/fdf.c";

/*
 *  pmParameters
 */
int logAllOptimalSets = 0;
int optimalLogInterval = 2000;
int logPopulation = 1;
int readPopulation = 0;
int reevaluatePopulation = 0; 
int evaluateIndividual = -1;

int initPopSize = 5000;
int popSize = 500;  
int maxIndividuals = 40000;
int numMetrics = 6;
int scaleMetrics = 0;
double cullRate = 0.0;
double cullFraction = 0.000;
double runTime = 6.0;

double cpXoverRate = 0.1;
double xoverRate = 0.7;
double paramXoverRate = 0.2; 
double paramMutationRate = 0.02; 
double attMutationRate = 0.02;
double replacementRate = 0.02;
double insertionRate = 0.02;
double deletionRate = 0.02;
double permutationRate = 0.02;

char evalType[80] = "pathEvaluator";
char evalParamFile[200] = "p/manip-eval.p"; 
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
int metricPriority2 = 1;
char metricOp2[20] = "<=";
double metricThresh2 = 0.002;

char metricName3[80] = "timeMetric"; 
enum metricMode3 {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double metricWt3 = 1.0;
double metricMin3 = 18.0;
double metricMax3 = 60.0;
double metricScale3 = 1.0;
int metricPriority3 = 2;
char metricOp3[20] = "<=";
double metricThresh3 = 22.0;

char metricName4[80] = "linkDeflectionMetric";
enum metricMode4 {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double metricWt4 = 1.0;
double metricMin4 = 0.0;
double metricMax4 = 0.5;
double metricScale4 = 10.0;
int metricPriority4 = 1;
char metricOp4[20] = "<=";
double metricThresh4 = 0.001;

char metricName5[80] = "peakTorqueMetric";
enum metricMode5 {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double metricWt5 = 10.0; 
double metricMin5 = 190.0;
double metricMax5 = 15000.0;
double metricScale5 = 0.01;
int metricPriority5 = 2;
char metricOp5[20] = "NOP";
double metricThresh5 = 0.0;








