char evalType[80] = "evaluator";

int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;
int constraintBreakpoint = 326;
int nullspaceVerboseLevel = 1;

int useDisplay = 1;
double gX = 0.9;
double gY = 0.0;
double gZ = -2.0;
double initX = 0.0;
double initY = 0.0;
double initZ = 0.0; 

double displayDt = 0.03;
int addJointConstraints = 0;
double kp = 10000.0;
double kv = 1000.0;  
#evaluator  
int numComponents = 4;
int PElowDetailDisplay = 1;
int PEdisplayPoints = 0;
int PEdisplayPaths = 0;
int PEshowWorldAxes = 0;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.03;
int verboseLevel = 1;
int newEvComponentSpec = 1;
int cfgDynamicVerboseLevel = 3;
int lowDetailTubeNumSides = 12;
int constraintVerboseLevel = 1;
int numTaskParams = 0;

#evComponent0
int enabled = 1;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.03;
double tol = 1e-5;
int maxSteps = 20;
int useDynamics = 1;

#evComponent1
int enabled = 1;
char class[80] = "pidController";
double kp = 10;
double kd = 0;

#evComponent2
char class[80] = "ffController";
int enabled = 0;
char label[80] = "controller";
int verboseLevel = 1;

double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;
double ignoreLimitThresh = 0.2;
double gradientStepSize = 0.02;

#evComponent3
char class[80] = "rigidTerrain";
char label[80] = "terrain";
int verboseLevel = 1;
int enabled = 1;
double kr = 0;
double kp = -2000;
double muS = 0.5;
double muD = 0.3;

