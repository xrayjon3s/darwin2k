char evalType[80] = "ffEvaluator"; 
char componentDBFilename[80] = "p/ff/ffDB";

int lowDetailTubeNumSides = 12;
int preventInitialPose = 1;

#libraries
int numLibs = 2;
char libraryName0[80] = "libsynEvalFF.so";
char libraryName1[80] = "libsynEvalWalker.so";

#synIvDisplay
int VPreadParams = 1;
int VPviewportMapping = 3;
int VPwidgetSizeX = 911;
int VPwidgetSizeY = 666;
float VPpositionX = -6.82224;
float VPpositionY = 5.92301;
float VPpositionZ = 2.96988;
float VPorientationR = 0.293762;
float VPorientationI = -0.561254;
float VPorientationJ = -0.680806;
float VPorientationK = 0.367698;
float VPaspectRatio = 1;
float VPnearDistance = 1.73418;
float VPfarDistance = 15.2079;
float VPfocalDistance = 8.23617;
float VPheightAngle = 0.524123;
float backgroundR = 0;
float backgroundG = 0;
float backgroundB = 0;
int lowDetailDisplay = 1;

#synGLDisplay
int useLowDetail = 0;
int smoothShading = 1;
double eyePosX = -6.82224;
double eyePosY = 5.92301;
double eyePosZ = 2.96988;
double lookAtX = 0;
double lookAtY = 2;
double lookAtZ = 1;
double vupX = 0;
double vupY = 0;
double vupZ = 1;
double fov = 30;


#evaluator  
int numComponents = 24;

double maxRealtime = 1000.0;
double simTimeout = 600.0;  
int startPaused = 1;
double dt = 0.1;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/redneck/temp/ff10-8Anim";
int verboseLevel = 1;
int newEvComponentSpec = 1;
/**************************************************/
int PElowDetailDisplay = 1;
int PEdisplayPoints = 0;
int PEdisplayPaths = 1;

/* for view of entire task */
/*
int VPreadParams = 1;
int VPviewportMapping = 3;
int VPwidgetSizeX = 675;
int VPwidgetSizeY = 618;
float VPpositionX = -7.00413;
float VPpositionY = 4.53582;
float VPpositionZ = 2.93141;
float VPorientationR = 0.364675;
float VPorientationI = -0.502477;
float VPorientationJ = -0.645952;
float VPorientationK = 0.444157;
float VPaspectRatio = 1;
float VPnearDistance = 0.901228;
float VPfarDistance = 14.8688;
float VPfocalDistance = 8.09469;
float VPheightAngle = 0.524123;
*/

/* for initial views of diff cfgs */
int VPreadParams = 1;
int VPviewportMapping = 3;
int VPwidgetSizeX = 647;
int VPwidgetSizeY = 666;
float VPpositionX = -5.3437;
float VPpositionY = 5.19268;
float VPpositionZ = 2.67558;
float VPorientationR = 0.31206;
float VPorientationI = -0.523748;
float VPorientationJ = -0.680833;
float VPorientationK = 0.405923;
float VPaspectRatio = 1;
float VPnearDistance = 0.0136065;
float VPfarDistance = 13.6337;
float VPfocalDistance = 6.57492;
float VPheightAngle = 0.524123;


/*************************************************/
int numTaskParams = 6;
char taskParamVariableName0[80] = "originPosY";
char taskParamVariableName1[80] = "originPosZ";

char taskParamComponentLabel2[80] = "basePath";
char taskParamVariableName2[80] = "vel";

char taskParamComponentLabel3[80] = "basePath";
char taskParamVariableName3[80] = "maxAcc";

char taskParamComponentLabel4[80] = "basePath2";
char taskParamVariableName4[80] = "vel";

char taskParamComponentLabel5[80] = "basePath2";
char taskParamVariableName5[80] = "maxAcc";

/*
char taskParamVariableName3[80] = "originOrientationR";
char taskParamVariableName4[80] = "originOrientationI";
char taskParamVariableName5[80] = "originOrientationJ";
char taskParamVariableName6[80] = "originOrientationK";
*/

/*************************************************/
#pathEvaluator
double TO_RAD = 0.017453293;
double M_PI = 3.1415;
int useDynamicSimulation = 0; 
int numEndPoints = 2;
int numBasePoses = 13;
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
double originPosY = 2.5;
double originPosZ = 1.5;
double originOrientationR = 0.7071;
double originOrientationI = 0.7071;
double originOrientationJ = 0.0;
double originOrientationK = 0.0;

/***********************************************************************/ 
#ffEvaluator
int useLock = 1;
double initTime = 25.0;
int numKinematicPaths = 2;

/***********************************************************************/ 
#evComponent0
char class[80] = "sriController";

char label[80] = "controller";
double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;
int doGradientDescent = 0;
double gradientStepSize = 0.0;
double ignoreLimitThresh = 1.0;

/***********************************************************************/ 
#evComponent1
char class[80] = "collisionDetector";

enum checkSelfCollisions {CD_ALL,CD_IGNORE_JOINTS,CD_NONE} = CD_ALL;
int checkExternalCollisions = 1;
int readObstacles = 0;
int verboseLevel = 1;

/***********************************************************************/ 
#evComponent2
char class[80] = "ffController";

int enabled = 1;
char label[80] = "ffController";
double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;
int verboseLevel = 1;
int doGradientDescent = 0;
double gradientStepSize = 0.0;
double ignoreLimitThresh = 1.0;

/***********************************************************************/ 
#evComponent3
char class[80] = "rungeKutta4";
int enabled = 0;
char label[80] = "dynamicSolver";
double maxDt = 0.03;
double tol = 1e-5;
int maxSteps = 20;

/**********************************************************************/
#evComponent4
char class[80] = "payload";

char label[80] = "ffSatellite";
int verboseLevel = 1;

char geometryFilename[80] = "p/ff/ffSatellite";
double originPosX = 0.0;
double originPosY = 0.0;
double originPosZ = 0.0;
double initialQR = 1.0;
double initialQI = 0.0;
double initialQJ = 0.0;
double initialQK = 0.0;
int perPolyColors = 1;

/***********************************************************************/ 
#evComponent5
char class[80] = "relativePath";

char label[80] = "initPath1";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 0;
int pathNum = 0;
int usePayload = 0;
double tol = 0.03; 
double vTol = 0.05;
double angleTol = (5.0*TO_RAD);
double vel = 1.0;
double maxAcc = 4.0;
double omega = 3.14;
double maxOmegaDot = (2.0*M_PI);
char pathFilename[80] = "p/ff/ffInitPath1";
int useAppliedForce = 0;

/***********************************************************************/ 
#evComponent6
char class[80] = "relativePath";

char label[80] = "initPath2";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 1;
int pathNum = 0;
int usePayload = 0;
double tol = 0.03; 
double vTol = 0.05;
double angleTol = (5.0*TO_RAD);
double vel = 1.0;
double maxAcc = 4.0;
double omega = 3.14;
double maxOmegaDot = (2.0*M_PI);
char pathFilename[80] = "p/ff/ffInitPath2";
int useAppliedForce = 0;


/***********************************************************************/ 
#evComponent7
char class[80] = "relativePath";

char label[80] = "kinPath";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 5;
int endPtNum = 1;
int pathNum = 1;
int usePayload = 0;
double tol = 0.03; 
double vTol = 0.1;
double angleTol = (5.0*TO_RAD);
double vel = 1.0;
double maxAcc = 4.0;
double omega = 3.14;
double maxOmegaDot = (2.0*M_PI);
char pathFilename[80] = "p/ff/ffKinPath";
char relativePayloadLabel[80] = "ffSatellite";
int useAppliedForce = 0;


/***********************************************************************/ 
#evComponent8
char class[80] = "relativePath";

char label[80] = "satApproachPath";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 0;
int pathNum = 2;
int usePayload = 0;
double tol = 0.01; 
double vTol = 0.02;
double angleTol = (0.5*TO_RAD);
double vel = 1.0;
double maxAcc = 6.0;
double omega = (0.5*M_PI);
double maxOmegaDot = (2.0*M_PI);
char relativePayloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
char pathFilename[80] = "p/ff/ffPathToSat";
int alignPayload = 0;
int useAppliedForce = 0;
/*double KImultiplier = 0.5;*/
/***********************************************************************/ 
#evComponent9
char class[80] = "relativePath";

char label[80] = "satGraspPath";
int enabled = 1;
double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 0;
int pathNum = 3;
int usePayload = 0;
double tol = 0.005; 
double vTol = 0.01;
double angleTol = (0.5*TO_RAD);
double vel = 0.1;
double maxAcc = 1.0;
double omega = (0.5*M_PI);
double maxOmegaDot = (2.0*M_PI);
char relativePayloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
char pathFilename[80] = "p/ff/ffGraspPath";
int alignPayload = 0;
int useAppliedForce = 0;   

/***********************************************************************/ 
#evComponent10
char class[80] = "relativePath";

char label[80] = "basePath";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 0;
int pathNum = 4;
int usePayload = 1;
double tol = 0.01; 
double vTol = 0.05;
double angleTol = (3.0*TO_RAD);
double vel = 0.5;
double maxAcc = 2.0;
double omega = (0.1*M_PI);
double maxOmegaDot = (0.2*M_PI); 
char pathFilename[80] = "p/ff/ffBasePath";
char payloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
int alignPayload = 0;
int useAppliedForce = 1;   /* for reaction forces later */
int verboseLevel = 1;

/***********************************************************************/ 
#evComponent11
char class[80] = "relativePath";

char label[80] = "satToolApproach";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 1;
int pathNum = 5;
int usePayload = 0;
double tol = 0.001; 
double vTol = 0.01;
double angleTol = (0.5*TO_RAD);
double vel = 0.5;
double maxAcc = 2.0;
double omega = (0.5*M_PI);
double maxOmegaDot = (2.0*M_PI);
char relativePayloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
char pathFilename[80] = "p/ff/ffSatToolApproach";
int alignPayload = 0;
int useAppliedForce = 0;

/***********************************************************************/ 
#evComponent12
char class[80] = "relativePath";

char label[80] = "satToolPath";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 2;
int endPtNum = 1;
int pathNum = 6;
int usePayload = 0;
double tol = 0.001; 
double vTol = 0.01;
double angleTol = (0.5*TO_RAD);
double vel = 0.1;
double maxAcc = 1.0;
double omega = (0.2*M_PI);
double maxOmegaDot = (0.5*M_PI);
char relativePayloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
char pathFilename[80] = "p/ff/ffSatToolPath";
int alignPayload = 0;
int useAppliedForce = 1;  
double toolTorqueY = -13.6;  /* 13.6Nm = 10 ft-lbs */

/***********************************************************************/ 
#evComponent13
char class[80] = "relativePath";

char label[80] = "ORUPath";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int verboseLevel = 1;
int np = 2;
int endPtNum = 1;
int pathNum = 7;
int usePayload = 1;
double tol = 0.001; 
double vTol = 0.01;
double angleTol = (0.5*TO_RAD);
double vel = 0.1;
double maxAcc = 0.5;
double omega = (0.1*M_PI);
double maxOmegaDot = (0.5*M_PI);
char relativePayloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
char pathFilename[80] = "p/ff/ffORUPath1";
int alignPayload = 1;
char payloadLabel[80] = "ORU";
int useAppliedForce = 1; 
double toolForceY = 44.5; /* 44.5N = 10 lbs removal force */

/**********************************************************************/
#evComponent14
char class[80] = "payload";

char label[80] = "ORU";

char geometryFilename[80] = "p/ff/ffORU";
double originPosX = 0.0;
double originPosY = 0.0;
double originPosZ = 0.0;
double initialQR = 1.0;
double initialQI = 0.0;
double initialQJ = 0.0;
double initialQK = 0.0;
double colorR = 0.1;
double colorG = 0.8;
double colorB = 0.1;

/**********************************************************************/
#evComponent15
char class[80] = "reactionForceCalculator";

char label[80] = "reactionTorque";
int enabled = 1;  

char pathLabel[80] = "satToolPath";
int endPtNum1 = 1;
int endPtNum2 = 0;

/**********************************************************************/
#evComponent16
char class[80] = "reactionForceCalculator";

char label[80] = "reactionForce";
int enabled = 1; 

char pathLabel[80] = "ORUPath";
int endPtNum1 = 1;
int endPtNum2 = 0;

/***********************************************************************/ 
#evComponent17
char class[80] = "relativePath";

char label[80] = "ORUPath2";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 1;
int pathNum = 8;
int usePayload = 1;
double tol = 0.01; 
double vTol = 0.03;
double angleTol = (2.0*TO_RAD);
double vel = 1.0;
double maxAcc = 2.0;
double omega = (0.2*M_PI);
double maxOmegaDot = (1.0*M_PI);
int payloadConnectorID = 0;
char relativePayloadLabel[80] = "ffSatellite";
char pathFilename[80] = "p/ff/ffORUPath2";
int alignPayload = 1;
char payloadLabel[80] = "ORU";
int useAppliedForce = 0;
int verboseLevel = 1;

/***********************************************************************/ 
#evComponent18
char class[80] = "relativePath";

char label[80] = "basePath2";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 0;
int pathNum = 9;
int usePayload = 1;
double tol = 0.01; 
double vTol = 0.05;
double angleTol = (3.0*TO_RAD);
double vel = 0.05;
double maxAcc = 0.5;
double omega = (0.05*M_PI);
double maxOmegaDot = (0.2*M_PI); 
char pathFilename[80] = "p/ff/ffBasePath2";
char payloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
int alignPayload = 0;
int useAppliedForce = 1;   /* for reaction forces later */

/***********************************************************************/ 
#evComponent19
char class[80] = "relativePath";

char label[80] = "ORUApproach2";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 1;
int pathNum = 10;
int usePayload = 1;
double tol = 0.001; 
double vTol = 0.01;
double angleTol = (0.5*TO_RAD);
double vel = 0.5;
double maxAcc = 2.0;
double omega = (1.0*M_PI);
double maxOmegaDot = (2.0*M_PI);
char relativePayloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
char pathFilename[80] = "p/ff/ffORUApproach2";
int alignPayload = 1;
char payloadLabel[80] = "ORU";
int useAppliedForce = 0;

/***********************************************************************/ 
#evComponent20
char class[80] = "relativePath";

char label[80] = "ORUPath3";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 2;
int endPtNum = 1;
int pathNum = 11;
int usePayload = 1;
double tol = 0.001; 
double vTol = 0.01;
double angleTol = (0.5*TO_RAD);
double vel = 0.1;
double maxAcc = 0.5;
double omega = (0.1*M_PI);
double maxOmegaDot = (0.5*M_PI);
char relativePayloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
char pathFilename[80] = "p/ff/ffORUPath3";
int alignPayload = 1;
char payloadLabel[80] = "ORU";
int useAppliedForce = 1;
double toolForceX = 31.46;  /* 44.5N = 10 lbs removal force */
double toolForceY = -31.46;  

/**********************************************************************/
#evComponent21
char class[80] = "reactionForceCalculator";

char label[80] = "reactionForce2";
int enabled = 1;    

char pathLabel[80] = "ORUPath3";
int endPtNum1 = 1;
int endPtNum2 = 0;

/***********************************************************************/ 
#evComponent22
char class[80] = "relativePath";

char label[80] = "ORUPath4";
int enabled = 1;

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 2;
int endPtNum = 1;
int pathNum = 12;
int usePayload = 0;
double tol = 0.001; 
double vTol = 0.01;
double angleTol = (0.5*TO_RAD);
double vel = 0.1;
double maxAcc = 1.0;
double omega = (0.2*M_PI);
double maxOmegaDot = (0.5*M_PI);
char relativePayloadLabel[80] = "ffSatellite";
int payloadConnectorID = 0;
char pathFilename[80] = "p/ff/ffORUPath4";
int alignPayload = 0;
int useAppliedForce = 1;  
double toolTorqueX = 9.62;  /* 13.6Nm = 10 ft-lbs */
double toolTorqueY = 9.62;

/**********************************************************************/
#evComponent23
char class[80] = "reactionForceCalculator";

char label[80] = "reactionForce2";
int enabled = 1;    

char pathLabel[80] = "ORUPath4";
int endPtNum1 = 1;
int endPtNum2 = 0;

