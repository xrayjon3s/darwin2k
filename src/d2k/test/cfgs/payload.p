char evalType[80] = "evaluator"; 
char componentDBFilename[80] = "~/p/ff/ffDB";

#evaluator  
int numComponents = 1;

double maxRealtime = 1000.0;
double simTimeout = 600.0;  
int startPaused = 1;
double dt = 0.1;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/redneck/temp/ff10-8Anim";
int verboseLevel = 1;
int newEvComponentSpec = 1;
int preventInitialPose = 1;
int cfgVerboseLevel = 1;
int cfgDynamicVerboseLevel = 1;
int lowDetailTubeNumSides = 8;

/**************************************************/
int PElowDetailDisplay = 1;
int PEdisplayPoints = 0;
int PEdisplayPaths = 0;

int numTaskParams = 0;

/**********************************************************************/
#evComponent0
char class[80] = "payload";

char label[80] = "ffSatellite";
int verboseLevel = 1;

char geometryFilename[80] = "/user/blah/p/ff/ffORU";
double originPosX = 0.0;
double originPosY = 0.0;
double originPosZ = 0.0;
double initialQR = 1.0;
double initialQI = 0.0;
double initialQJ = 0.0;
double initialQK = 0.0;
int perPolyColors = 0;

