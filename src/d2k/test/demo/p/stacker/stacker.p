#evaluator  

int numComponents = 7;
char evComponent_0[80] = "sriController";
char evComponent_1[80] = "collisionDetector";
char evComponent_2[80] = "motionPlanner";
char evComponent_3[80] = "rungeKutta4";
char evComponent_4[80] = "rungeKutta4";
char evComponent_5[80] = "stackerPath";
char evComponent_6[80] = "payload";

double maxRealtime = 120.0; 
int startPaused = 1;
double dt = 0.1;
double simTimeout = 60.0;
int recordFrames = 0;
char animBaseName[80] = "/usr/tmp/dynAnim";

/*************************************************/
int numTaskParams = 5;
char taskParamComponentLabel0[80] = "path_0_0";
char taskParamVariableName0[80] = "vel";

char taskParamComponentLabel1[80] = "path_0_0";
char taskParamVariableName1[80] = "maxAcc";

char taskParamComponentLabel2[80] = "path_0_0";
char taskParamVariableName2[80] = "omega";

char taskParamComponentLabel3[80] = "path_0_0";
char taskParamVariableName3[80] = "maxOmegaDot";

char taskParamComponentLabel4[80] = "path_0_0";
char taskParamVariableName4[80] = "armCost";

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
#sriController_0
char label[80] = "controller";
double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.001;
double minRate = 0.0001;


/***********************************************************************/ 
#collisionDetector_1
enum checkSelfCollisions {CD_ALL,CD_IGNORE_JOINTS,CD_NONE} = CD_IGNORE_JOINTS; 
int checkExternalCollisions = 1;
int readObstacles = 1;
char obstacleFilename[80] = "p/stacker/stackerObs";


/***********************************************************************/ 
#motionPlanner_2
int enabled = 0;
int numBasePoses = 1;

/***********************************************************************/ 
#rungeKutta4_3
int enabled = 0;
char label[80] = "kinematicSolver";
double maxDt = 0.06;
double tol = 1e-5;
int maxSteps = 20;
 
/***********************************************************************/ 
#rungeKutta4_4
char label[80] = "dynamicSolver";
double maxDt = 0.06;
double tol = 1e-5;
int maxSteps = 20;

/***********************************************************************/ 
#stackerPath_5
char label[80] = "path_0_0";

double M_PI = 3.1415;
double TO_RAD = 0.017453293;
int endPtNum = 0;
int pathNum = 0;
 
double tol = 0.002; 
double vTol = 0.01;
double angleTol = (3.0*TO_RAD);
double vel = 1.0;
double maxAcc = 4.0;
double omega = (1.0*M_PI);
double maxOmegaDot = (4.0*M_PI);
char payloadLabel[80] = "stackerPayload";
int payloadConnectorID = 0;
char pathFilename[80] = "p/stacker/ssPath0-0";

/**********************************************************************/
#payload_6
char label[80] = "stackerPayload";

char geometryFilename[80] = "p/stacker/stackerPayload";



