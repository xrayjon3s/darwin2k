#evaluator  

int numComponents = 6;

double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.06;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/redneck/temp/ffAnim";
int verboseLevel = 1;
int newEvComponentSpec = 1;
int cfgDynamicVerboseLevel = 1;

/**************************************************/
/*
int VPreadParams = 1;
int VPviewportMapping = 3;
float VPpositionX = 5.351;
float VPpositionY = -0.955;
float VPpositionZ = 1.450;
float VPaxisX = 0.389;
float VPaxisY = -0.186;
float VPaxisZ = 0.902;
double VPangle = 3.013;
double VPaspectRatio = 1.000;
double VPnearDistance = 0.016;
double VPfarDistance = 15.673;
double VPfocalDistance = 3.428;
int widgetSizeX = 788;
int widgetSizeY = 633;
*/
int PElowDetailDisplay = 1;
int PEdisplayPoints = 0;
int PEdisplayPaths = 0;
int PEshowWorldAxes = 0;
/*
int VPreadParams = 1;
int VPviewportMapping = 3;
float VPpositionX = 2.717;
float VPpositionY = -3.060;
float VPpositionZ = 0.343;
float VPaxisX = 0.998;
float VPaxisY = -0.036;
float VPaxisZ = -0.043;
double VPangle = 1.398;
double VPaspectRatio = 1.000;
double VPnearDistance = 1.070;
double VPfarDistance = 31.198;
double VPfocalDistance = 3.738;
int widgetSizeX = 788;
int widgetSizeY = 360;
*/

int VPreadParams = 1;
int VPviewportMapping = 3;
float VPpositionX = 4.865;
float VPpositionY = -0.999;
float VPpositionZ = -2.047;
float VPaxisX = -0.923;
float VPaxisY = 0.100;
float VPaxisZ = -0.372;
double VPangle = 3.202;
double VPaspectRatio = 1.000;
double VPnearDistance = 0.013;
double VPfarDistance = 12.986;
double VPfocalDistance = 2.588;
int widgetSizeX = 390;
int widgetSizeY = 437;


/*************************************************/
/*int numTaskParams = 0;*/
int numTaskParams = 13;
/* first 7 task params are for walkerEvaluator */
char taskParamVariableName0[80] = "firstGraspPoint";
char taskParamVariableName1[80] = "hOffset";
char taskParamVariableName2[80] = "vOffset";
char taskParamVariableName3[80] = "approachAngle";
char taskParamVariableName4[80] = "approachDist";
char taskParamVariableName5[80] = "inspectionStandoff";
char taskParamVariableName6[80] = "stride";

/* next params are for various evComponents */
char taskParamComponentLabel7[80] = "gaitPath";
char taskParamVariableName7[80] = "vel";

char taskParamComponentLabel8[80] = "gaitPath";
char taskParamVariableName8[80] = "maxAcc";

char taskParamComponentLabel9[80] = "gaitPath";
char taskParamVariableName9[80] = "omega";

char taskParamComponentLabel10[80] = "gaitPath";
char taskParamVariableName10[80] = "maxOmegaDot";

char taskParamComponentLabel11[80] = "ffController";
char taskParamVariableName11[80] = "ignoreLimitThresh";

char taskParamComponentLabel12[80] = "ffController";
char taskParamVariableName12[80] = "gradientStepSize";

/*************************************************/
#pathEvaluator
double TO_RAD = 0.017453293;
double M_PI = 3.1415;
int useDynamicSimulation = 1; 
int numEndPoints = 2;
int numBasePoses = 13;
int doBaseMoves = 0;
int baseFixed = 0; 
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
double originPosY = 2.5;
double originPosZ = 1.5;
double originOrientationR = 0.7071;
double originOrientationI = 0.7071;
double originOrientationJ = 0.0;
double originOrientationK = 0.0;

/***********************************************************************/ 
#walkerEvaluator
double M_PI = 3.1415;
double TO_RAD = 0.017453293;

double transitionDist = 0.3;
double approachDist = 0.2;
double inspectionStandoff = 0.8;
double stride = 1.6;
double hOffset = 0.2;
double vOffset = 0.3;
double approachAngle = (M_PI/6.0);
double tol = 0.005;
double viaTol = 0.5;
double angleTol = (3.0*TO_RAD);
double vTol = 0.02;
double walkingWeight = 1.0;
double transitionWeight = 0.2;
int firstGraspPoint = 0;
double pathTimeout = 20.0;
int computeLinkPath = 0;

/***********************************************************************/ 
#evComponent0
char class[80] = "sriController";

char label[80] = "controller";
double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;
int verboseLevel = 1;

/***********************************************************************/ 
#evComponent1
char class[80] = "collisionDetector";

enum checkSelfCollisions {CD_ALL,CD_IGNORE_JOINTS,CD_NONE} = CD_ALL;
int checkExternalCollisions = 1;
int readObstacles = 0;

/***********************************************************************/ 
#evComponent2
char class[80] = "ffController";

int enabled = 1;
char label[80] = "ffController";
double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;
double ignoreLimitThresh = 0.2;
double gradientStepSize = 0.02;
int verboseLevel = 1;

/***********************************************************************/ 
#evComponent3
char class[80] = "rungeKutta4";

char label[80] = "dynamicSolver";
double maxDt = 0.03;
double tol = 1e-5;
int maxSteps = 20;
int verboseLevel = 1;

/***********************************************************************/ 
#evComponent4
char class[80] = "panelSection";

char label[80] = "truss";

double len = 30.5;
double h = 6.1;
double panelThickness = 0.18;
double tubeDiameter = 0.08;
int tubeFaces = 6;
int numSegments = 5;
int verboseLevel = 3;

/*
double len = 6.0;
double h = 6.0;
double panelThickness = 0.18;
double tubeDiameter = 0.08;
int tubeFaces = 4;
int numSegments = 1;
int verboseLevel = 3;
*/
/***********************************************************************/ 
#evComponent5
char class[80] = "relativePath";

char label[80] = "gaitPath";

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 4;
int endPtNum = 0;
int pathNum = 0;
int usePayload = 0;
int readPath = 0;
double tol = 0.01; 
double vTol = 0.01;
double angleTol = (3.0*TO_RAD);
double vel = 0.5;
double maxAcc = 1.0;
double omega = (M_PI/4.0);
double maxOmegaDot = (M_PI/2.0);
int useAppliedForce = 0;
int verboseLevel = 1;
int useSameTol = 0;

/***********************************************************************/ 
#evComponent6
char class[80] = "rungeKutta4";
 
char label[80] = "kinematicSolver";
double maxDt = 0.03;
double tol = 1e-5;
int maxSteps = 20;
int verboseLevel = 1;

