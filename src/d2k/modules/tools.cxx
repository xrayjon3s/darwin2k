#include <modLocal.h>
#pragma hdrstop
#include <tools.h>

DEFINE_CLASS_ID(simpleTool);
DEFINE_CLASS_ID(palletFork);

int simpleTool::createGeometry(handedness which) {
  double dim = getParam(0)->val;

  part *block = createBlockPart(triple(dim/2, dim/2, dim), 400, G_BLUE2);
  block->name = "simpleTool";
  as = new assembly;

  as->addPart(block);

  as->connectors->addPtr(block->getConnector(1));
  assignConnectorIDs();

  tcpPart = block;
  q = quaternion(1, 0, 0, 0);
  x = triple(dim/4, dim/4, dim);
  as->root = block;

  return 1;
}

int palletFork::createGeometry(handedness which) {
  part *plate = createBlockPart(triple(1.6, 1.2, 0.02), 500, G_ORANGE2);
  part *leftFork = createBlockPart(triple(0.25, 0.05, 1.5), 1400, G_ORANGE2);
  part *rightFork = createBlockPart(triple(0.25, 0.05, 1.5), 1400, G_ORANGE2);
  as = new assembly;

  plate->name = "palletForkPlate";
  leftFork->name = "palletForkLeft";
  rightFork->name = "palletForkRight";

  as->addPart(leftFork);
  as->addPart(rightFork);
  as->addPart(plate);
  as->root = plate;
  
  connector *leftForkConnector = new connector(plate);
  connector *rightForkConnector = new connector(plate);

  leftForkConnector->frame = tmatrix(0, M_PI, 0, 
				     0.3, 0.025, 0.02);
  rightForkConnector->frame = tmatrix(0, M_PI, 0, 
				      1.3, 0.025, 0.02);

  connection::makeConnection(connection::RIGID,
			     leftForkConnector, leftFork->getConnector(0));
  connection::makeConnection(connection::RIGID,
			     rightForkConnector, rightFork->getConnector(0));
  

  plate->getConnector(0)->frame = tmatrix(0, M_PI, 0,
					  0.8, 0.15, 0);
  as->connectors->addPtr(plate->getConnector(0));
  assignConnectorIDs();

  tcpPart = plate;
  matrix rot(3, 3);

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      rot(i, j) = 0.0;
    }
  }
  rot(2, 0) = 1.0;
  rot(0, 1) = 1.0;
  rot(1, 2) = 1.0;
  
  q = rot;
  x = triple(0.8, 0.05, 1.5);

  return 1;
}



