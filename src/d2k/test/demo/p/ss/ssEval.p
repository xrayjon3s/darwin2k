char evalType[80] = "pathEvaluator"; 
char componentDBFilename[80] = "p/ss/componentDB";

#libraries
char libraryName0[80] = "libsynEvalPATH.so";
char auxFunc0[80] = "glDisplayInit";

#synGLDisplay
int verboseLevel = 1;
int useLowDetail = 0;
int smoothShading = 1; 
double eyePosX = -3;
double eyePosY = -3;
double eyePosZ = 1.5;
double lookAtX = 1.0;
double lookAtY = 2.0;
double lookAtZ = 2.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;


#evaluator 

int useDynamicSimulation = 0;
double maxRealtime = 120.0; 
int startPaused = 1;
double dt = 0.1;
double simTimeout = 60.0;
int recordFrames = 0;
char animBaseName[80] = "/usr/tmp/dynAnim";
int newEvComponentSpec = 1;

double gravityX = 0;
double gravityY = 0;
double gravityZ = -9.8;

int VPreadParams = 1;
int VPviewportMapping = 3;
float VPpositionX = -1.449;
float VPpositionY = 4.777;
float VPpositionZ = 1.856;
float VPaxisX = 0.094;
float VPaxisY = -0.719;
float VPaxisZ = -0.689;
double VPangle = 2.962;
double VPaspectRatio = 1.000;
double VPnearDistance = 3.070;
double VPfarDistance = 6.916;
double VPfocalDistance = 4.835;
int widgetSizeX = 434;
int widgetSizeY = 576;

/*************************************************/
int numTaskParams = 0;
char taskParamComponentLabel0[80] = "path_0_0";
char taskParamVariableName0[80] = "vel";

char taskParamComponentLabel1[80] = "path_0_0";
char taskParamVariableName1[80] = "maxAcc";

char taskParamComponentLabel2[80] = "path_0_0";
char taskParamVariableName2[80] = "omega";

char taskParamComponentLabel3[80] = "path_0_0";
char taskParamVariableName3[80] = "maxOmegaDot";

/*************************************************/
#pathEvaluator
double TO_RAD = 0.017453293;
double M_PI = 3.1415;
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
#component0
char class[80] = "sriController";
char label[80] = "controller";
double maxDt = 0.01;  /* was 0.03 */
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;
int verboseLevel = 1;


/***********************************************************************/ 
#component1
char class[80] = "collisionDetector";
int enabled = 1;

enum checkSelfCollisions {CD_ALL,CD_IGNORE_JOINTS,CD_NONE} = CD_IGNORE_JOINTS;
int checkExternalCollisions = 1;
int readObstacles = 1;
char obstacleFilename[80] = "p/ss/ssObs";


/***********************************************************************/ 
#component2
char class[80] = "motionPlanner";

int enabled = 0;
int numBasePoses = 1;

/***********************************************************************/ 
#component3
char class[80] = "rungeKutta4";

int enabled = 0;
char label[80] = "kinematicSolver";
double maxDt = 0.06;
double tol = 1e-5;
int maxSteps = 20;

/***********************************************************************/ 
#component4
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
int enabled = 0;
double maxDt = 0.06;
double tol = 1e-5;
int maxSteps = 20;

/***********************************************************************/ 
#component5
char class[80] = "path";
char label[80] = "path_0_0";

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 16;
int endPtNum = 0;
int pathNum = 0;
int usePayload = 1;
double tol = 0.002; 
double vTol = 0.01;
double angleTol = (3.0*TO_RAD);
double vel = 1.0;
double maxAcc = 4.0;
double omega = (1.0*M_PI);
double maxOmegaDot = (4.0*M_PI);
char payloadLabel[80] = "blockPayload";
int payloadConnectorID = 0;
char pathFilename[80] = "p/ss/ssPath0-0";
int alignPayload = 1;

/**********************************************************************/
#component6
char class[80] = "payload";
char label[80] = "blockPayload";

char geometryFilename[80] = "p/ss/ssPayload";
int addToDS = 0;


/**********************************************************************/
#component7
char class[80] = "glDisplayHook";
char label[80] = "masterDisplay";
int startPaused = 1;

