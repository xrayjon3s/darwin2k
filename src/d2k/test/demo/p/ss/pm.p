#populationManager  

enum selectionMode { weightedSum, cdf, mdf, req } = req;

char evalType[80] = "pathEvaluator"; 
char evalParamFile[200] = "p/ss/ssEval.p"; 
int newMetricSpec = 1;
int numMetrics = 7;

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
double scale = 0.1;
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
double scale = 1;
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
double afdi = 0.001;
int priority = 0;
char op[20] = "<=";
double thresh = 0.003;

/************************************************************/
#metric3
char name[80] = "linkDeflectionMetric";
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.0009;
double max = 0.01;
double afdi = 0.001; 
int priority = 1;
char op[20] = "<=";
double thresh = 0.001;

/************************************************************/
#metric4
char name[80] = "actuatorSaturationMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.3;
double max = 100.0;
double afdi = 0.1;
int priority = 1;
char op[20] = "<=";
double thresh = 0.8;

/************************************************************/
#metric5
char name[80] = "massMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 3.0;
double max = 300.0;
double afdi = 1;  /* 1kg */
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;

/************************************************************/
#metric6
char name[80] = "timeMetric";  
enum mode {MIN, MAX, AVG, RMS, INTEGRAL} = MAX;
double wt = 1.0;
double min = 0.0;
double max = 100.0;
double afdi = 1;
int priority = 2;
char op[20] = "NOP";
double thresh = 0.0;










 
