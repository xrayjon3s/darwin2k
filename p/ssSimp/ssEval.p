char evalType[80] = "pathEvaluator";
char componentDBFilename[80] = "p/ssSimp/ssDB";

#evaluator 

int numComponents = 6;

double maxRealtime = 120.0; 
int startPaused = 1;
double dt = 0.1;
double simTimeout = 60.0;
int recordFrames = 0;
char animBaseName[80] = "/usr/tmp/dynAnim";
int newEvComponentSpec = 1;
int verboseLevel = 1;
int PElowDetailDisplay = 0;

/*************************************************/
int numTaskParams = 6;
char taskParamComponentLabel0[80] = "path_0_0";
char taskParamVariableName0[80] = "vel";

char taskParamComponentLabel1[80] = "path_0_0";
char taskParamVariableName1[80] = "maxAcc";

char taskParamComponentLabel2[80] = "path_0_0";
char taskParamVariableName2[80] = "omega";

char taskParamComponentLabel3[80] = "path_0_0";
char taskParamVariableName3[80] = "maxOmegaDot";

char taskParamComponentLabel4[80] = "controller";
char taskParamVariableName4[80] = "ignoreLimitThresh";

char taskParamComponentLabel5[80] = "controller";
char taskParamVariableName5[80] = "gradientStepSize";


/*************************************************/
#pathEvaluator
double TO_RAD = 0.017453293;
double M_PI = 3.1415;
int useDynamicSimulation = 0;
int numEndPoints = 1;
int numBasePoses = 1;
int doBaseMoves = 0;
int baseFixed = 1;
double baseCost = 1.0;
double chainCost = 1.0; 
double simChainCost = 1.0;
double posThresh0 = 0.1; 
double posThresh1 = 0.001; 
double posThresh2 = 0.001;
double orientationThresh0 = (1.0*TO_RAD);
double orientationThresh1 = (0.1*TO_RAD);
double orientationThresh2 = (0.01*TO_RAD);
double originPosX = 0.0;
double originPosY = 0.0;
double originPosZ = 0.0;
double originOrientationR = 1.0;
double originOrientationI = 0.0;
double originOrientationJ = 0.0;
double originOrientationK = 0.0;

/***********************************************************************/ 
#evComponent0
char class[80] = "sriController";
char label[80] = "controller";
double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;
double ignoreLimitThresh = 0.2;
double gradientStepSize = 0.02;


/***********************************************************************/ 
#evComponent1
char class[80] = "collisionDetector";

enum checkSelfCollisions {CD_ALL,CD_IGNORE_JOINTS,CD_NONE} = CD_ALL;
int checkExternalCollisions = 1;
int readObstacles = 1;
char obstacleFilename[80] = "p/ssSimp/ssObs";
int verboseLevel = 1;

/***********************************************************************/ 
#evComponent2
char class[80] = "motionPlanner"; 

int enabled = 0;
int numBasePoses = 1;

/***********************************************************************/ 
#evComponent3
char class[80] = "rungeKutta4";

int enabled = 0;
char label[80] = "kinematicSolver";
double maxDt = 0.06;
double tol = 1e-5;
int maxSteps = 20;

/***********************************************************************/ 
#evComponent4
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.06;
double tol = 1e-5;
int maxSteps = 20;

/***********************************************************************/ 
#evComponent5
char class[80] = "path";
char label[80] = "path_0_0";

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 4;
int endPtNum = 0;
int pathNum = 0;
int usePayload = 0;
double tol = 0.002; 
double vTol = 0.01;
double angleTol = (3.0*TO_RAD);
double vel = 1.0;
double maxAcc = 4.0;
double omega = (1.0*M_PI);
double maxOmegaDot = (4.0*M_PI);
char pathFilename[80] = "p/ssSimp/ssPath0-0";

/*char payloadLabel[80] = "blockPayload";
int payloadConnectorID = 0;
int alignPayload = 1;*/

/**********************************************************************/
#evComponent6
char class[80] = "payload";
char label[80] = "blockPayload";

char geometryFilename[80] = "p/ssSimp/ssPayload";



