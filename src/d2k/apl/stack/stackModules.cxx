//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
// 
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
// 
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
// 
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330, 
// Boston, MA  02111-1307, USA.
//
// CVS ID:
//   $Id: stackModules.cxx,v 1.5 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: stackModules.cxx,v $
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <stackLocal.h>
#pragma hdrstop

#include <synDB.h>
#include <dynoGeometry.h>
#include <components.h>
#include <matrixAux.h>

ptrList stackerGantry::depTab;
ptrList stackerTranslator::depTab;
ptrList stackerVTranslator::depTab;

int stackerBase::createGeometry(handedness which) {
  int i;

  totalBins = getParam(0)->ival;
  nz = getParam(1)->val + 0.5;
  if (nz < 1) nz = 1;
  else if (nz > totalBins) nz = totalBins;
  ny = totalBins/nz;
  if (nz*ny < totalBins) ny++;
  if (nz*ny > totalBins) {
    ny--;
    nz++;
  }
  if (nz*ny < totalBins) nz++;
  totalBins = nz*ny;

  printf("base: %p\n", this);
  printf("ny: %d  nz: %d\n", ny, nz);

  xc = getParam(2)->val;
  yc = (getParam(3)->val * (ny+4) - 2)*stackerBinWidth;
  
  xgoal = getParam(4)->val;
  ygoal = (getParam(5)->val * (ny+3) - 1.5)*stackerBinWidth;
  
  part *p = new part;
  Material m;
  m.density = 0;

  // create shelves
  triple dim(stackerBinDepth, ny*stackerBinWidth, 0.005);
  for (i = 0; i <= nz; i++) {
    triple offset(-stackerBinDepth, 0, -0.005 + stackerBinHeight*(i+1));
    Polyhedron *poly = createBlock(dim, offset);
    p->addMPoly(poly, m);
  }

  // create dividers
  dim = triple(stackerBinDepth, 0.005, nz*stackerBinHeight);
  for (i = 0; i <= ny; i++) {
    triple offset(-stackerBinDepth, -0.005 + stackerBinWidth*i, 
		  stackerBinHeight); 
    Polyhedron *poly = createBlock(dim, offset);
    p->addMPoly(poly, m);
  }

  // create goal platform
  Polyhedron *goalPoly = 
    createBlock(triple(stackerBinDepth, stackerBinWidth, 0.005),
		triple(xgoal-stackerBinDepth/2, ygoal-stackerBinWidth/2, 
		       stackerBinHeight-0.006));
  p->addMPoly(goalPoly, m);

  p->numConnectors = 2;
  p->name = "stackerBins";

  connector *c1 = new connector(p, 0);
  c1->frame = tmatrix(0, 0, 0, xc, yc, 0);

  connector *c2 = new connector(p, 1);
  c2->frame = tmatrix(M_PI, 0, 0, xc, stackerBinWidth*ny-yc, 
		      stackerBaseHeight*2 + nz*stackerBinHeight);

  as = new assembly;
  as->addPart(p);
  as->root = p;
  as->addConnector(c1);
  as->addConnector(c2);

  return 1;
}

void stackerBase::getBinGoalPosition(int y, int z, 
				       triple &pos, quaternion &q) {
  pos(0) = -stackerBinDepth/2;
  pos(1) = (y+0.5)*stackerBinWidth;
  pos(2) = (z+2)*stackerBinHeight-0.05;
  q = 0;
}

void stackerBase::getBinApproachPosition(int y, int z, triple &pos, 
					   quaternion &q) {
  pos(0) = stackerBinDepth/2;
  pos(1) = (y+0.5)*stackerBinWidth;
  pos(2) = (z+2)*stackerBinHeight-0.05;
  q = 0;
}

void stackerBase::getGoalPosition(triple &pos, quaternion &q) {
  pos(0) = xgoal;
  pos(1) = ygoal;
  pos(2) = stackerBinHeight*2-0.05;
  q = quaternion(cos(M_PI/2), sin(M_PI/2)*triple(0, 0, 1));
}

const char *actPartName[2] = {
  "gantryActuator1",
  "gantryActuator2"
};

int stackerGantry::createGeometry(handedness which) {
  Material m;
  m.density = 2700;
  module *mod = cfg->getModule(0);
  double beamHt = 0.3;
  const component *temp;
  int errors = 0;

  if (!IS_OF_TYPE(mod, stackerBase, 1)) {
    printf("error in stackerGantry::createGeometry():\n");
    printf("  base must be type stackerBase.\n");
    return 0;
  }
  base = (stackerBase *)mod;

  if (!context) {
    printf("error in stackerGantry::createGeometry():\n");
    printf("  no componentContext specified\n");
    return 0;
  }
  
  GET_COMPONENT(act[0], rotaryActuator, 0);
  GET_COMPONENT(gbx[0], gearBox, 1);
  GET_COMPONENT(act[1], rotaryActuator, 1);
  GET_COMPONENT(gbx[1], gearBox, 2);

  hoffset = getParam(6)->val;

  // get some dimensions from the stackerBase
  len = (base->ny+3)*stackerBinWidth + getParam(4)->val;
  height = (base->nz+2)*stackerBinHeight + getParam(5)->val;
  double offset = -base->yc;
  
  
  printf("base: %p\n", base);
  printf("ny: %d\n", base->ny);
  printf("len: %g\n", len);
  printf("height: %g\n", height);
  as = new assembly;
  
  //////////////////////////////	
  // create left support
  //////////////////////////////	
  part *support1 = createBlockPart(triple(0.22, 0.05, 
					  height+0.705), m);
  support1->name = "stackerGantrySupport1";
  support1->getConnector(0)->frame = tmatrix(M_PI, 0, 0, 0.11, 
					     offset-stackerBinWidth*1.5, 
					     stackerBaseHeight);
  support1->getConnector(1)->frame = tmatrix(M_PI/2, 0, 0,
					     0.11, 0, 0.25);
  
  connector *c = new connector(support1, 2);
  support1->getConnector(2)->frame = 
    tmatrix(M_PI/2, 0, 0,
	    0.11, 0, height+0.705-0.15);

  c = new connector(support1, 3);
  c->frame = tmatrix(-M_PI/2, 0, 0, 0.11, 0.05, 0.25);

  as->addPart(support1);
  as->root = support1;


  //////////////////////////////	
  // create right support
  //////////////////////////////	
  part *support2 = createBlockPart(triple(0.22, 0.05, 
					  height+0.705), m);
  support2->name = "stackerGantrySupport2";
  support2->getConnector(0)->frame = tmatrix(M_PI/2, 0, 0,
					     0.11, 0.05, 0.25);
  delete support2->getConnector(1);
  support2->connectors->removePtr(1);
  as->addPart(support2);


  //////////////////////////////	
  // make beam, and add another connector at the end
  //////////////////////////////	
  part *beam = makeBoxBeam(len, 0.18, 0.19,
			   beamHt-0.01, beamHt, m, 1);
  c = new connector(beam, 2);
  c->frame = beam->getConnector(0)->frame;
  beam->name = "stackerGantryBeam";
  as->addPart(beam);


  //////////////////////////////	
  // make beam, and add another connector at the end
  //////////////////////////////	
  part *beam2 = makeBoxBeam(len, 0.18, 0.19,
			   beamHt-0.01, beamHt, m, 1);
  beam->name = "stackerGantryBeam";
  delete beam2->getConnector(1);
  beam2->connectors->removePtr(1);
  as->addPart(beam2);


  //////////////////////////////	
  // make the shuttle-thingie that slides along the beam.  Add connectors
  // for attaching other modules.
  //////////////////////////////	
  part *shuttle = makeBoxBeam(0.2, 0.2, 0.21, 0.3, 0.31, m, 1);
  shuttle->name = "stackerGantryShuttle";
  c = shuttle->getConnector(1);
  c->frame = tmatrix(-M_PI/2, 0, 0, 
		     0, 0.155, 0.1);
  c = new connector(shuttle, 2);
  c->frame = tmatrix(0, M_PI/2, 0, 
		     0.105, 0, 0.1);
  as->addPart(shuttle);


  //////////////////////////////
  // make the vertical beam
  //////////////////////////////
  part *vbeam = makeBoxBeam(height, 0.184, 0.19, 0.184, 0.19, m, 1);
  c = new connector(vbeam, 2);
  c->frame = vbeam->getConnector(0)->frame;
  as->addPart(vbeam);


  //////////////////////////////	
  // make another shuttle-thingie 
  // for the top beam
  //////////////////////////////	
  part *shuttle2 = makeBoxBeam(0.2, 0.2, 0.21, 0.3, 0.31, m, 1);
  shuttle2->name = "stackerGantryShuttle2";
  c = shuttle2->getConnector(0);
  c->frame = tmatrix(-M_PI/2, 0, 0, 
		     0, -0.155, 0.1);
  c = shuttle2->getConnector(1);
  c->frame = tmatrix(0, 0, 0, 
		     0, 0.105, 0);
  as->addPart(shuttle2);

  
  //////////////////////////////
  // add shuttle for the vertical 
  // beam
  //////////////////////////////
  part *shuttle3 = makeBoxBeam(0.2, 0.2, 0.21, 0.2, 0.21, m, 1);
  shuttle3->name = "stackerGantryShuttle3";
  c = shuttle3->getConnector(1);
  c->frame = tmatrix(M_PI/2, 0, 0, 
		     0, -0.105, 0.1);
  as->addPart(shuttle3);
  shuttlePart = shuttle3;
  
  //////////////////////////////	
  // make the motors & gearboxes
  //////////////////////////////	
  part *actPart[2];
  for (int i = 0; i < 2; i++) {
    Polyhedron *motorPoly = makeRegularPrism(8, act[i].length, 
					     act[i].diameter/2);
    Polyhedron *gearboxPoly = makeRegularPrism(8, gbx[i].length, gbx[i].
					       diameter/2);
    transformPolyCoords(motorPoly, triple(0, 0, gbx[i].length), quaternion(0));
    actPart[i] = new part;
    actPart[i]->addMPoly(motorPoly, act[i].density);
    actPart[i]->addMPoly(gearboxPoly, gbx[i].density);
    c = new connector(actPart[i], 0);
    as->addPart(actPart[i]);
    actPart[i]->name = actPartName[i];
  }

  //////////////////////////////
  // connect parts
  //////////////////////////////
  connection *cn = connection::makeConnection(connection::TRANSLATING,
					      beam->getConnector(2),
					      shuttle->getConnector(0),
					      0,
					      this);
  cn->useLimits = 1;
  cn->min = 0.006;
  cn->max = len-0.206;

  cn = connection::makeConnection(connection::TRANSLATING,
				  vbeam->getConnector(2),
				  shuttle3->getConnector(0),
				  0,
				  this);
  cn->useLimits = 1;
  cn->min = 0.006;
  cn->max = height-0.206;


  connection::makeConnection(connection::RIGID,
			     support1->getConnector(1),
			     beam->getConnector(0),
			     0, this);

  connection::makeConnection(connection::RIGID,
			     support1->getConnector(2),
			     beam2->getConnector(0),
			     0, this);

  connection::makeConnection(connection::RIGID,
			     beam->getConnector(1),
			     support2->getConnector(0),
			     1, this);

  connection::makeConnection(connection::RIGID,
			     shuttle->getConnector(1),
			     vbeam->getConnector(0),
			     1, this);

  connection::makeConnection(connection::RIGID,
			     vbeam->getConnector(1),
			     shuttle2->getConnector(0),
			     0, this);

  // connect actuator parts
  connection::makeConnection(connection::RIGID,
			     support1->getConnector(3),
			     actPart[0]->getConnector(0),
			     1, this);

  connection::makeConnection(connection::RIGID,
			     shuttle->getConnector(2),
			     actPart[1]->getConnector(0),
			     1, this);

  as->addConnector(support1->getConnector(0));
  as->addConnector(shuttle3->getConnector(1));
  
  for (i = 0; i < 2; i++) {
    lim[i].computeLimits(&act[i], &gbx[i]);
    lim[i].adjustPowerForEfficiency(0.9);
    lim[i].adjustTorqueForRatio(1.0/gantryCogRadius, 1e6, 1e6);
  }
  
  return 1;
}

int stackerTranslator::createGeometry(handedness which) {
  Material m;
  m.density = 2700;
  module *mod = cfg->getModule(0);
  const component *temp;
  int errors = 0;

  if (!IS_OF_TYPE(mod, stackerBase, 1)) {
    printf("error in stackerTranslator::createGeometry():\n");
    printf("  base must be type stackerBase.\n");
    return 0;
  }
  base = (stackerBase *)mod;

  if (!context) {
    printf("error in stackerTranslator::createGeometry():\n");
    printf("  no componentContext specified\n");
    return 0;
  }

  GET_COMPONENT(act, rotaryActuator, 0);
  GET_COMPONENT(gbx, gearBox, 1);

  // get some dimensions from the stackerBase
  len = (base->ny+3)*stackerBinWidth + getParam(2)->val;
  double offset = -base->yc;

  printf("base: %p\n", base);
  printf("ny: %d\n", base->ny);
  printf("len: %g\n", len);
  as = new assembly;

  //////////////////////////////	
  // create left support
  //////////////////////////////	
  part *support1 = createBlockPart(triple(0.22, 0.05, 0.4), m);
  support1->name = "stackerTranslatorSupport1";
  support1->getConnector(0)->frame = tmatrix(M_PI, 0, 0, 0.11, 
					     offset-stackerBinWidth*1.5, 
					     stackerBaseHeight);
  support1->getConnector(1)->frame = tmatrix(M_PI/2, 0, 0,
					     0.11, 0.0, 0.25);
  connector *c = new connector(support1, 2);
  c->frame = tmatrix(-M_PI/2, 0, 0, 0.11, 0.05, 0.25);

  as->addPart(support1);
  as->root = support1;

  //////////////////////////////	
  // create right support
  //////////////////////////////	
  part *support2 = createBlockPart(triple(0.22, 0.05, 0.4), m);
  support2->name = "stackerTranslatorSupport2";
  support2->getConnector(0)->frame = tmatrix(M_PI/2, 0, 0,
					     0.11, 0.05, 0.25);
  delete support2->getConnector(1);
  support2->connectors->removePtr(1);
  as->addPart(support2);

  //////////////////////////////	
  // make beam, and add another connector at the end
  //////////////////////////////	
  part *beam = makeBoxBeam(len, 0.18, 0.19,
			   0.28, 0.29, m, 1);
  c = new connector(beam, 2);
  c->frame = beam->getConnector(0)->frame;
  beam->name = "stackerTranslatorBeam";
  as->addPart(beam);

  //////////////////////////////	
  // make the shuttle-thingie that slides along the beam.  Add connectors
  // for attaching other modules.
  //////////////////////////////	
  part *shuttle = makeBoxBeam(0.2, 0.2, 0.21, 0.3, 0.31, m, 1);
  shuttle->name = "stackerTranslatorShuttle";
  c = shuttle->getConnector(1);
  c->frame = tmatrix(M_PI/2, 0, 0, 
		     0, -0.155, 0.1);
  c = new connector(shuttle, 2);
  c->frame = tmatrix(0, M_PI/2, 0, 
		     0.105, 0, 0.1);
  c = new connector(shuttle, 3);
  c->frame = tmatrix(-M_PI/2, 0, 0, 
		     0, 0.155, 0.1);
  as->addPart(shuttle);

  //////////////////////////////	
  // make the motor & gearbox
  //////////////////////////////	
  Polyhedron *motorPoly = makeRegularPrism(8, act.length, act.diameter/2);
  Polyhedron *gearboxPoly = makeRegularPrism(8, gbx.length, gbx.diameter/2);
  transformPolyCoords(motorPoly, triple(0, 0, gbx.length), quaternion(0));
  part *actPart = new part;
  actPart->addMPoly(motorPoly, act.density);
  actPart->addMPoly(gearboxPoly, gbx.density);
  c = new connector(actPart, 0);

  as->addConnector(support1->getConnector(0));
  as->addConnector(shuttle->getConnector(1));
  as->addConnector(shuttle->getConnector(2));
  as->addConnector(shuttle->getConnector(3));
  
  connection *cn = connection::makeConnection(connection::TRANSLATING,
					      beam->getConnector(2),
					      shuttle->getConnector(0),
					      0,
					      this);
  cn->useLimits = 1;
  cn->min = 0.006;
  cn->max = len-0.206;
  connection::makeConnection(connection::RIGID,
			     support1->getConnector(1),
			     beam->getConnector(0),
			     0, this);

  connection::makeConnection(connection::RIGID,
			     beam->getConnector(1),
			     support2->getConnector(0),
			     1, this);
  connection::makeConnection(connection::RIGID,
			     support1->getConnector(2),
			     actPart->getConnector(0),
			     1, this);


  lim.computeLimits(&act, &gbx);
  lim.adjustPowerForEfficiency(0.9);
  lim.adjustTorqueForRatio(1.0/gantryCogRadius, 1e6, 1e6);

  return 1;
}

int stackerVTranslator::createGeometry(handedness which) {
  Material m;
  m.density = 2700;
  module *mod = cfg->getModule(0);
  const component *temp;
  int errors = 0;
 
  if (!IS_OF_TYPE(mod, stackerBase, 1)) {
    printf("error in stackerVTranslator::createGeometry():\n");
    printf("  base must be type stackerBase.\n");
    return 0;
  }
  base = (stackerBase *)mod;

  if (!context) {
    printf("error in stackerVTranslator::createGeometry():\n");
    printf("  no componentContext specified\n");
    return 0;
  }

  GET_COMPONENT(act, rotaryActuator, 0);
  GET_COMPONENT(gbx, gearBox, 1);

  // get some dimensions from the stackerBase
  height = (base->nz+2)*stackerBinHeight + getParam(2)->val;

  as = new assembly;

  //////////////////////////////	
  // make beam, and add another connector at the end
  //////////////////////////////	
  part *beam = makeBoxBeam(height, 0.18, 0.19,
			   0.28, 0.29, m, 1);
  beam->getConnector(1)->frame = tmatrix(M_PI, 0, 0, 0, 0, height);
  connector *c = new connector(beam, 2);
  c->frame = beam->getConnector(0)->frame;
  beam->getConnector(0)->frame = tmatrix(M_PI, 0, 0, 0, 0, 0);
  beam->name = "stackerVTranslatorBeam";
  as->addPart(beam);
  as->root = beam;

  //////////////////////////////	
  // make the shuttle-thingie that slides along the beam.  Add connectors
  // for attaching other modules.
  //////////////////////////////	
  part *shuttle = makeBoxBeam(0.2, 0.2, 0.21, 0.3, 0.31, m, 1);
  shuttle->name = "stackerVTranslatorShuttle";
  c = shuttle->getConnector(1);
  c->frame = tmatrix(-M_PI/2, 0, 0, 
		     0, 0.155, 0.1);
  as->addPart(shuttle);

  //////////////////////////////	
  // make the motor & gearbox
  //////////////////////////////	
  Polyhedron *motorPoly = makeRegularPrism(8, act.length, act.diameter/2);
  Polyhedron *gearboxPoly = makeRegularPrism(8, gbx.length, gbx.diameter/2);
  transformPolyCoords(motorPoly, triple(0, 0, gbx.length), quaternion(0));
  part *actPart = new part;
  actPart->addMPoly(motorPoly, act.density);
  actPart->addMPoly(gearboxPoly, gbx.density);
  c = new connector(actPart, 0);

  as->addConnector(beam->getConnector(0));
  as->addConnector(shuttle->getConnector(1));
  
  connection *cn = connection::makeConnection(connection::TRANSLATING,
					      beam->getConnector(2),
					      shuttle->getConnector(0),
					      0,
					      this);
  cn->useLimits = 1;
  cn->min = 0.006;
  cn->max = height-0.206;

  lim.computeLimits(&act, &gbx);
  lim.adjustPowerForEfficiency(0.9);
  lim.adjustTorqueForRatio(1.0/gantryCogRadius, 1e6, 1e6);

  return 1;
}

int stackerGripper::createGeometry(handedness which) {
  as = new assembly;
  part *p = new part;

  double len = 0.26 + getParam(0)->val;

  Polyhedron *p1 = createBlock(triple(0.04, 0.006, len-0.02),
			       triple(0, 0, 0));
				   
  Polyhedron *p2 = createBlock(triple(0.005, 0.006, len-0.02),
			       triple(0.0175, -0.006, 0));
  p2->vertices[4] -= triple(0, 0, 0.05);
  p2->vertices[5] -= triple(0, 0, 0.05);
				   
  Polyhedron *p3 = createBlock(triple(0.01, 0.006, 0.07),
			       triple(-0.01, 0, len - 0.04));
  p3->vertices[1] -= triple(0, 0, 0.01);
  p3->vertices[2] -= triple(0, 0, 0.01);
				   
  Polyhedron *p4 = createBlock(triple(0.01, 0.006, 0.07),
			       triple(0.04, 0, len-0.04));
  p4->vertices[0] -= triple(0, 0, 0.01);
  p4->vertices[3] -= triple(0, 0, 0.01);

  p->addMPoly(p1, 2700);
  p->addMPoly(p2, 2700);
  p->addMPoly(p3, 2700);
  p->addMPoly(p4, 2700);

  connector *c = new connector(p, 0);
  c->frame = tmatrix(0, M_PI, 0,
		     0.02, 0, 0);
  as->addPart(p);
  as->root = p;
  as->addConnector(c);

  c = new connector(p, 1);
  c->frame = tmatrix(-M_PI/2, 0, 0,
		     0.02, 0, 0);
  as->addConnector(c);

  tcpPart = p;
  q = quaternion(cos(M_PI/4), sin(M_PI/4)*triple(0, 1, 0))*
    quaternion(cos(M_PI/4), sin(M_PI/4)*triple(-1, 0, 0));
  x = triple(0.02, 0.006, len);

  // add a connector just so we can visualize where the TCP is
  c = new connector(p, 2);
  matrixToTmatrix(c->frame, matrix(q));
  c->frame[0][3] = x(0);
  c->frame[1][3] = x(1); 
  c->frame[2][3] = x(2);

  return 1;
}


int stackerGantry::initializeDependencyTable(void) {
  if (depTab.n > 0) return 0;

  ptrList *l = new ptrList(1);
  l->addPtr(0);          // gearbox depends on motor (param 0)

  depTab.addPtr(NULL);   // motor
  depTab.addPtr(l);      // gearbox

  l = new ptrList(1);
  l->addPtr((void *)2);          // gearbox 1 depends on motor 1 (param 2)

  depTab.addPtr(NULL);   // motor
  depTab.addPtr(l);      // gearbox

  printf("stackerGantry::depTab.n = %d\n", depTab.n);

  return 1;
}

int stackerTranslator::initializeDependencyTable(void) {
  if (depTab.n > 0) return 0;

  ptrList *l = new ptrList(1);
  l->addPtr(0);          // gearbox depends on motor (param 0)

  depTab.addPtr(NULL);   // motor
  depTab.addPtr(l);      // gearbox

  printf("stackerTranslator::depTab.n = %d\n", depTab.n);

  return 1;
}

int stackerVTranslator::initializeDependencyTable(void) {
  if (depTab.n > 0) return 0;

  ptrList *l = new ptrList(1);
  l->addPtr(0);          // gearbox depends on motor (param 0)

  depTab.addPtr(NULL);   // motor
  depTab.addPtr(l);      // gearbox

  printf("stackerVTranslator::depTab.n = %d\n", depTab.n);

  return 1;
}

