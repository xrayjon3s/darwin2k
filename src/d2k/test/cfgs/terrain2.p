char evalType[80] = "evaluator";

#evaluator  
int numComponents = 5;
int PElowDetailDisplay = 1;
int PEdisplayPoints = 0;
int PEdisplayPaths = 0;
int PEshowWorldAxes = 0;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.06;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/redneck/temp/ffAnim";
int verboseLevel = 1;
int newEvComponentSpec = 1;
int cfgDynamicVerboseLevel = 1;
int lowDetailTubeNumSides = 12;
int numTaskParams = 0;

#evComponent0
int enabled = 1;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.01;
double tol = 1e-6;
int maxSteps = 1;
int useDynamics = 0;

#evComponent1
int enabled = 0;
char class[80] = "pidController";
double kp = 5;
double kd = 0;

#evComponent2
char class[80] = "compliantTerrain";
char label[80] = "terrain";
int verboseLevel = 1;
int enabled = 1;
double kp = 200000;
double kv = 1000;

#evComponent3
char class[80] = "ffController";
char label[80] = "controller";
int verboseLevel = 1;
int enabled = 1;

double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;
double ignoreLimitThresh = 0.2;
double gradientStepSize = 0.02;

#evComponent4
char class[80] = "hexController";
int verboseLevel = 1;
int enabled = 1;
double stride = 0.4;
double bodyHeight = 0.7;
double stepHeight = 0.2;
double stepWidth = 0.5;
double vel = 0.2;
double acc = 1.0;
double tol = 0.01;
double vtol = 0.1;

