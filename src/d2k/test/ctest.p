char evalType[80] = "evaluator";

int lowDetailTubeNumSides = 16;
int addJointLimitConstraints = 0;
int addStaticJointFriction = 0;
int addDynamicJointFriction = 1;
int addRigidConstraint = 1;

int componentVerboseLevel = 4;
int constraintVerboseLevel = 1;
int dynamicVerboseLevel = 3;
int svdVerboseLevel = 1;

double displayDt = 0.03; /* was 0.03 */

double initR = 0.7071;
double initI = 0.7071;
double initJ = 0.0;
double initK = 0.0;

#synGLDisplay
int useLowDetail = 1;
int smoothShading = 1; 
int verboseLevel = 2;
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
int verboseLevel = 3;
int numComponents = 1;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.03;
int newEvComponentSpec = 1;
int numTaskParams = 0;

#evComponent0
int verboseLevel = 1;
int enabled = 1;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.03;
double minDt = 0.001;
double tol = 1e-6;
int maxSteps = 500;
int useDynamics = 1;
/*char controllerLabel[80] = "controller";*/

