char evalType[80] = "evaluator";

int lowDetailTubeNumSides = 16;
int addJointLimitConstraints = 1;
int addStaticJointFriction = 0;
int addDynamicJointFriction = 1;
int addRigidConstraint = 1;

int solverVerboseLevel = 1;
int componentVerboseLevel = 1;
int constraintVerboseLevel = 1;
int dynamicVerboseLevel = 0;
int svdVerboseLevel = 0;

double displayDt = 0.03; /* was 0.03 */
double endTimer = 10.0;

double initQR = 0.7071;
double initQI = 0.7071;
double initQJ = 0.0;
double initQK = 0.0;

#synGLDisplay
int verboseLevel = 2;
int useLowDetail = 1;
int smoothShading = 1; 
int drawWorldAxes = 1;
double eyePosX = 1.0;
double eyePosY = 1.0;
double eyePosZ = 1.0;
double lookAtX = 0.0;
double lookAtY = 0.0;
double lookAtZ = 0.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;



#evaluator  
int verboseLevel = 2;
int numComponents = 1;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.03;
int newEvComponentSpec = 1;
int numTaskParams = 0;
double gravityX = 0;
double gravityY = 0;
double gravityZ = -9.8;
int useDynamicSimulation = 1;

#evComponent0
int verboseLevel = 1;
int enabled = 0;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.03;
double minDt = 0.001;
double tol = 1e-5;
int maxSteps = 20;
int useDynamics = 1;
/*char controllerLabel[80] = "controller";*/

