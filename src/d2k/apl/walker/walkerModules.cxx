#include <systemIncs.h>
#include <walkerModules.h>
#include <synDB.h>
#include <geometry.h>
#include <matrixAux.h>

DEFINE_CLASS_ID(walkerGripper);

int walkerGripper::createGeometry(handedness which) {
  gripDiameter = 0.1;
  wristLength = 0.05;
  wristDiameter = 0.08;
  gripperWidth = 0.005;
  gripperThickness = 0.02;
  triple pts[5];
  mpoly *poly;


  part *wrist = createDiscPart(wristDiameter/2, wristLength, 1700, 8, 
			       G_PURPLE1);
  connector *c = wrist->getConnector(0);

  c->frame = tmatrix(0, M_PI, 0, 
		     0, 0, 0);
  c = new connector(wrist, 1);
  c->frame = tmatrix(M_PI, 0, -M_PI/2, 
		     0, 0, wristLength+gripDiameter);

  // add first portion of left finger
  pts[0] = triple(-gripperThickness/2, 0, wristLength);
  pts[1] = triple(-gripperThickness/2, 0, wristLength+gripDiameter/4);
  pts[2] = triple(-gripperThickness/2, -gripDiameter/2, 
		  wristLength+gripDiameter/2);
  pts[3] = triple(-gripperThickness/2, -gripDiameter/2-gripperWidth*2, 
		  wristLength+gripDiameter/2);
  pts[4] = triple(-gripperThickness/2, -wristDiameter/2, wristLength);
  poly = extrudePolygon(5, pts, triple(gripperThickness, 0, 0),
			1700, G_YELLOW2, 0);
  wrist->addMPoly(poly);

  // add first portion of right finger
  pts[0] = triple(gripperThickness/2, 0, wristLength);
  pts[1] = triple(gripperThickness/2, 0, wristLength+gripDiameter/4);
  pts[2] = triple(gripperThickness/2, gripDiameter/2, 
		  wristLength+gripDiameter/2);
  pts[3] = triple(gripperThickness/2, gripDiameter/2+gripperWidth*2, 
		  wristLength+gripDiameter/2);
  pts[4] = triple(gripperThickness/2, wristDiameter/2, wristLength);
  poly = extrudePolygon(5, pts, triple(-gripperThickness, 0, 0),
			1700, G_YELLOW2, 0);
  wrist->addMPoly(poly);

  // add second portion of left finger
  pts[0] = triple(-gripperThickness/2, -gripDiameter/2-gripperWidth*2, 
		  wristLength+gripDiameter/2);
  pts[1] = triple(-gripperThickness/2, -gripDiameter/2, 
		  wristLength+gripDiameter/2);
  pts[2] = triple(-gripperThickness/2, -gripDiameter/2, 
		  wristLength+gripDiameter*1.5);
  pts[3] = triple(-gripperThickness/2, -gripDiameter/2-gripperWidth, 
		  wristLength+gripDiameter*1.5);
  poly = extrudePolygon(4, pts, triple(gripperThickness, 0, 0), 
			1700, G_YELLOW2, 0);
  wrist->addMPoly(poly);

  // add second portion of right finger
  pts[0] = triple(gripperThickness/2, gripDiameter/2+gripperWidth*2, 
		  wristLength+gripDiameter/2);
  pts[1] = triple(gripperThickness/2, gripDiameter/2, 
		  wristLength+gripDiameter/2);
  pts[2] = triple(gripperThickness/2, gripDiameter/2, 
		  wristLength+gripDiameter*1.5);
  pts[3] = triple(gripperThickness/2, gripDiameter/2+gripperWidth, 
		  wristLength+gripDiameter*1.5);
  poly = extrudePolygon(4, pts, triple(-gripperThickness, 0, 0), 
			1700, G_YELLOW2, 0);
  wrist->addMPoly(poly);

  as = new assembly;

  as->addPart(wrist);

  as->connectors->addPtr(wrist->getConnector(0));
  assignConnectorIDs();

  tcpPart = wrist;
  tmatrix &frame = wrist->getConnector(1)->frame;
  decomposeTmatrix(q, x, frame);
  /*
  q = tmatrixToQuaternion(frame);
  x = triple(frame[0][3], frame[1][3], frame[2][3]);
  */
  as->root = wrist;

  return 1;
}
 
int initializeUserPMDB(void) {
  printf("Adding walker types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, walkerGripper, NULL);
  return 1;
}
