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
//////////////////////////////////////////////////////////////////////

#include <synIvDisp.h>
#include <testShapes.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/SoXt.h>
#include <Inventor/SoInput.h>

static int cnId = 0;
static int blockInd[][4] = { {3, 2, 1, 0}, {4, 5, 6, 7},
			     {3, 7, 6, 2}, {0, 1, 5, 4},
			     {2, 6, 5, 1}, {7, 3, 0, 4} };

const int numElbowFaces = 15;
const int numElbowPoints = 24;
static int elbowInd[][10] = { {4,   0, 1, 2, 3},
			      {4,   0, 3, 4, 5},
			      {4,   1, 7, 6, 2},
			      {4,   8, 10, 11, 9},
			      {4,   10, 12, 13, 11},
			      {4,   12, 14, 15, 13},
			      {4,   14, 16, 17, 15},
			      {4,   16, 18, 19, 17},
			      {4,   18, 20, 21, 19},
			      {4,   6, 8, 9, 22},
			      {4,   7, 23, 21, 20},
			      {4,   2, 22, 4, 3},
			      {4,   0, 5, 23, 1},
			      {9,   6, 7, 20, 18, 16, 14, 12, 10, 8},
			      {9,   4, 9, 11, 13, 15, 17, 19, 21, 5} };

SoSeparator *readShape(const char *fname) {
  SoSeparator *sep;
  SoInput input;

  input.openFile(fname);
  sep = SoDB::readAll(&input);
  input.closeFile();

  for (int i = 0; i < sep->getNumChildren(); i++) {
    if (sep->getChild(i)->isOfType(SoSeparator::getClassTypeId())) {
      return (SoSeparator *)(sep->getChild(i));
    }
  }

  return sep;
}  

/*
IvRigidBody *addShape(SoSeparator *sep) {
  IvRigidBody *b = new IvRigidBody;
  b->addIndexedFaceSet(sep);
  return b;
}
*/



Polyhedron *createBlock(triple dim, triple offset) {
  Polyhedron *poly = new Polyhedron;
  PolyhedronFace *f = new PolyhedronFace[6];
  triple *vert = new triple[8];
  int i, j;

  vert[0] = triple(0, 0, 0);
  vert[1] = triple(dim(0), 0, 0);
  vert[2] = triple(dim(0), dim(1), 0);
  vert[3] = triple(0, dim(1), 0);

  vert[4] = triple(0, 0, dim(2));
  vert[5] = triple(dim(0), 0, dim(2));
  vert[6] = triple(dim(0), dim(1), dim(2));
  vert[7] = triple(0, dim(1), dim(2));

  for (i = 0; i < 8; i++) {
    vert[i] += offset;
  }

  for (i = 0; i < 6; i++) {
    f[i].indices = new int[4];
    f[i].npts = 4;
    for (j = 0; j < 4; j++) {
      f[i].indices[j] = blockInd[i][j];
    }
  }
  
  poly->nvertices = 8;
  poly->nfaces = 6;
  poly->vertices = vert;
  poly->faces = f;
  return poly;
}

part *createBlockPart(triple dim) {
  part *p = new part;
  connector *c;

  p->poly->addPtr(createBlock(dim, triple(0, 0, 0)));
  p->numConnectors = 2;
  
  // connector 0 is at top of block, pointing out (z = dim(2))
  c = new connector(p, 0);
  c->frame = tmatrix(0, 0, 0, dim(0)/2.0, dim(1)/2.0, dim(2));

  // connector 1 is at bottom of block, pointing out
  c = new connector(p, 1);
  c->frame = tmatrix(0, M_PI, 0, dim(0)/2.0, dim(1)/2.0, 0);

  return p;
}

assembly *createAngledBeam(triple dim1, triple dim2, 
			   double rx) {
  assembly *as = new assembly;
  part *block1 = createBlockPart(dim1);
  part *block2 = createBlockPart(dim2);

  connector *c1 = block1->getConnector(0);
  connector *c2 = block2->getConnector(2);
  
  c1->rotate(tmatrix::x, rx+M_PI);
  if (!connection::makeConnection(connection::RIGID, c1, c2)) {
    printf("Couldn't make connection in createAngledBeam.\n");
    fflush(stdout);
  }
  as->parts->addPtr(block1);
  as->parts->addPtr(block2);
  as->root = block1;

  return as;
}

assembly *createTestChain(void) {
  assembly *as = new assembly;
  part *block1 = createBlockPart(triple(0.2, 0.2, 0.2));
  part *block3 = createBlockPart(triple(0.1, 0.1, 0.1));

  connector *c1 = block1->getConnector(0);
  connector *c2 = block3->getConnector(1);

  c2->rotate(tmatrix::x, M_PI);

  if (!connection::makeConnection(connection::ROTATING, c1, c2)) {
    printf("Couldn't make connection in createTestChain.\n");
    fflush(stdout);
  }

  as->parts->addPtr(block1);
  as->parts->addPtr(block3);
  as->root = block1;

  return as;
}

// connector 0 is at end of elbow, pointing out
// connector 1 is at center of round part
part *makeElbowHalf(double w, double h, double l) {
  part *p = new part;
  Polyhedron *poly = new Polyhedron;
  PolyhedronFace *f = new PolyhedronFace[numElbowFaces];
  triple *vert = new triple[numElbowPoints];
  connector *c;
  int i, j, numFacePoints;
  int *faceInd;
  double theta, x, y;

  vert[0] = triple(0, 0, 0);
  vert[1] = triple(l, 0, 0);
  vert[2] = triple(l, w, 0);
  vert[3] = triple(0, w, 0);

  vert[4] = triple(0, w, -h);
  vert[5] = triple(0, 0, -h);
  vert[6] = triple(l, w, -h/2.0);
  vert[7] = triple(l, 0, -h/2.0);

  for (i = 0; i < 7; i++) {
    theta = i*M_PI/6.0;
    x = l + w/2.0 + sin(theta)*w/2.0;
    y = w/2.0 + cos(theta)*w/2.0;
    vert[2*i + 8] = triple(x, y, -h/2.0);
    vert[2*i + 9] = triple(x, y, -h);
  }
  
  vert[22] = triple(l, w, -h);
  vert[23] = triple(l, 0, -h);

  for (i = 0; i < numElbowFaces; i++) {
    faceInd = elbowInd[i];
    numFacePoints = faceInd[0];
    f[i].indices = new int[numFacePoints];
    f[i].npts = numFacePoints;
    for (j = 0; j < numFacePoints; j++) {
      f[i].indices[j] = faceInd[j+1];
    }
  }
  
  poly->nvertices = numElbowPoints;
  poly->nfaces = numElbowFaces;
  poly->vertices = vert;
  poly->faces = f;
  p->poly->addPtr(poly);
  p->numConnectors = 2;
  
  // connector 0 is at end of elbow, pointing out
  c = new connector(p, 0);
  c->frame = tmatrix(0, -M_PI/2.0, 0,  
		     0, w/2.0, -h/2.0);

  // connector is 1 at center of rounded part
  c = new connector(p, 1);
  c->frame = tmatrix(0, 0, 0, l+w/2.0, w/2.0, -h/2.0);

  return p;
}

// part 0 is one half of the elbow (ELBOW_BASE)
// part 1 is the other half        (ELBOW_TIP)
//
// connector 0 is at the base of ELBOW_BASE
// connector 1 is at the tip of ELBOW_TIP
assembly *makeElbowJoint(double w, double h, double l) {
  assembly *as = new assembly;
  part *p1 = makeElbowHalf(w, h, l);
  part *p2 = makeElbowHalf(w, h, l);
  connector *c1 = p1->getConnector(1);
  connector *c2 = p2->getConnector(1);
  connection *cn;
  
  c2->rotate(tmatrix::y, M_PI);
  cn = connection::makeConnection(connection::ROTATING, c1, c2);
  cn->useLimits = FALSE;//TRUE;
  cn->max = M_PI/2.0;
  cn->min = -M_PI/2.0;
  
  as->addPart(p1);
  as->addPart(p2);

  p1->name = ELBOW_BASE;
  p2->name = ELBOW_TIP;

  as->connectors->addPtr(p1->getConnector(0));
  as->connectors->addPtr(p2->getConnector(0));
  as->root = p1;

  return as;
}


// part 0: base                       (SHOULDER_BASE)
// part 1: 2nd part of first joint
// part 2: 1st part of 2nd joint
// part 3: end                        (SHOULDER_TIP)
// free connectors: 
//   0 - SHOULDER_BASE 0
//   1 - SHOULDER_TIP 0
assembly *makeShoulderJoint(double w, double h, double l) {
  assembly *elbow1 = makeElbowJoint(w, h, l);
  assembly *elbow2 = makeElbowJoint(w, h, l);

  elbow1->getPart(0)->name = SHOULDER_BASE;
  elbow2->getPart(1)->name = SHOULDER_TIP;

  connector *c1 = elbow1->getConnector(1);
  connector *c2 = elbow2->getConnector(0);

  c1->rotate(tmatrix::y, M_PI);
  c1->rotate(tmatrix::z, M_PI/2.0);
  connection *cn = connection::makeConnection(connection::RIGID, c1, c2);
  elbow1->merge(elbow2);

  elbow1->connectors->clear();
  elbow1->connectors->addPtr(elbow1->getConnector(0));
  elbow1->connectors->addPtr(elbow2->getConnector(1));

  elbow1->root = elbow1->getPart(0);

  delete elbow2;
  return elbow1;
}


// connectors: 0 is at origin of part
//             1 is at end of part
part *makeBoxBeam(double len, double iw, double ow, double ih, double oh) {
  Polyhedron *top, *bottom, *left, *right;
  part *p;
  connector *c;

  top =    createBlock(triple(ow, (oh-ih)/2, len), triple(-ow/2,  ih/2, 0)); 
  bottom = createBlock(triple(ow, (oh-ih)/2, len), triple(-ow/2, -oh/2, 0)); 
  left =   createBlock(triple((ow-iw)/2, ih, len), triple(-ow/2, -ih/2, 0));
  right =  createBlock(triple((ow-iw)/2, ih, len), triple( iw/2, -ih/2, 0));
  
  p = new part;
  p->poly->addPtr(top);
  p->poly->addPtr(bottom);
  p->poly->addPtr(left);
  p->poly->addPtr(right);

  p->numConnectors = 2;

  // connector at origin of part, aligned with part
  c = new connector(p, 0);
  c->frame = tmatrix::identity;

  c = new connector(p, 1);
  c->frame = tmatrix(tmatrix::translate, 0, 0, len);

  return p;
}

// part1 is the outer part  (BEAM_BASE)
// part2 is the inner part  (BEAM_TIP)
// free connectors:     0 - BEAM_BASE 0
//                      1 - BEAM_TIP 1                        
assembly *makeTelescopingBeam(double l1, double l2,
			      double iw, double ow, 
			      double ih, double oh) {
  assembly *a;
  part *p1, *p2;
  connector *c1, *c2;
  connection *cn;

  // make outer beam
  p1 = makeBoxBeam(l1, (iw+ow)/2, ow, (ih+oh)/2, oh);

  // make inner beam
  p2 = makeBoxBeam(l2, iw, (iw+ow)/2, ih, (ih+oh)/2);

  // move connector to origin
  c1 = p1->getConnector(1);
  c1->frame = c1->frame*tmatrix(tmatrix::translate, 0, 0, -l1);

  c2 = p2->getConnector(0);
  cn = connection::makeConnection(connection::TRANSLATING, c1, c2);
  cn->useLimits = TRUE;

  cn->min = (l2 < l1) ? l1-l2 : 0;
  cn->max = l1;
  printf("prismatic limit: %f, %f\n", cn->min, cn->max);

  a = new assembly;
  a->addPart(p1);
  a->addPart(p2);

  p1->name = BEAM_BASE;
  p2->name = BEAM_TIP;

  a->connectors->addPtr(p1->getConnector(0));
  a->connectors->addPtr(p2->getConnector(1));

  a->root = p1;

  return a;
}

// part 0: part of joint nearest base  (SHOULDER_BASE)
// part 1: part of joint nearest tip
// part 2: base
// part 3: tip                         (SHOULDER_TIP)
// free connectors:  0 - SHOULDER_BASE 0
//                   1 - SHOULDER_TIP  0
assembly *make3DOFShoulder(double w, double h, double l) {
  assembly *shoulder;
  part *base1, *base2;
  connector *c1, *c2;
  
  shoulder = makeElbowJoint(w, h, l/2);
  base1 = createBlockPart(triple(w, h, l/2));
  base2 = createBlockPart(triple(w, h, l/2));
  base1->name = SHOULDER_BASE;
  base2->name = SHOULDER_TIP;

  c1 = base1->getConnector(1);
  c2 = shoulder->getPart(ELBOW_BASE)->getConnector(0);
  c2->rotate(tmatrix::y, M_PI);
  connection::makeConnection(connection::ROTATING, c1, c2);

  c1 = base2->getConnector(1);
  c2 = shoulder->getPart(ELBOW_TIP)->getConnector(0);
  c2->rotate(tmatrix::y, M_PI);
  connection::makeConnection(connection::ROTATING, c1, c2);

  shoulder->addPart(base1);
  shoulder->addPart(base2);

  shoulder->connectors->clear();
  shoulder->connectors->addPtr(base1->getConnector(0));
  shoulder->connectors->addPtr(base2->getConnector(0));
  
  shoulder->root = base1;

  return shoulder;
}


// free connectors: 0 on base and tip
assembly *makeChain(int numLinks, double w, double h, double l) {
  assembly *as1, *as2;
  ptrList assemblies;
  part *p1, *p2, *first, *last;
  connector *c1, *c2;
  int i;

  if (numLinks < 1) numLinks = 1;
  for (i = 0; i < numLinks; i++) {
    assemblies.addPtr(makeElbowJoint(w, h, l));
  }

  // now, connect part 1 of each assembly to part 0 of the next
  for (i = 0; i < numLinks-1; i++) {
    as1 = getAssembly(&assemblies, i);
    as2 = getAssembly(&assemblies, i+1);
    
    if (i == 0) first = as1->getPart(0);
    else if (i == numLinks-1) last = as2->getPart(1);
    p1 = as1->getPart(1);
    p2 = as2->getPart(0);

    c1 = p1->getConnector(1);
    c2 = p2->getConnector(0);

    c1->rotate(tmatrix::x, M_PI);
    connection::makeConnection(connection::RIGID, c1, c2);
  }
  
  // merge all assemblies into one
  assembly *final = new assembly;
  for (i = 0; i < numLinks; i++) {
    as1 = getAssembly(&assemblies, i);
    final->merge(as1);
    delete as1;
  }

  final->connectors->clear();
  final->connectors->addPtr(first->getConnector(0));
  final->connectors->addPtr(last->getConnector(1));

  final->root = first;

  printf("Number of parts: %d\n", final->parts->n);
  fflush(stdout);
  return final;
}

assembly *makeArm(void) {
  part *root;

  assembly *beam = makeTelescopingBeam(.40, .40,
				       .15, .20,
				       .15, .20);

  assembly *shoulder1 = make3DOFShoulder(.20, .20, .20);

  assembly *shoulder2 = make3DOFShoulder(.175, .175, .175);

  root = shoulder1->getPart(SHOULDER_BASE);
  connector *c1 = shoulder1->getConnector(1);
  connector *c2 = beam->getConnector(0);
  
  connection::makeConnection(connection::RIGID, c1, c2);

  c1 = shoulder2->getConnector(0);
  c1->rotate(tmatrix::y, M_PI);
  c2 = beam->getConnector(1);

  connection::makeConnection(connection::RIGID, c1, c2);

  beam->connectors->clear();
  beam->connectors->addPtr(shoulder1->getConnector(0));
  beam->connectors->addPtr(shoulder2->getConnector(1));
  
  beam->merge(shoulder1);
  delete shoulder1;

  beam->merge(shoulder2);
  delete shoulder2;

  beam->root = root;

  return beam;
}

assembly *makeArm2(int addGripper, part **gripperBaseRet, 
		   triple *gripperCenter) {
  triple temp;
  part *gripperBase;
  part *root;
  assembly *gripper;
  assembly *elbow = makeElbowJoint(.20, .20, .80);
  assembly *shoulder = makeShoulderJoint(.20, .20, .05);

  assembly *wrist = makeShoulderJoint(.20, .20, .05);

  root = shoulder->getPart(SHOULDER_BASE);
  connector *c1 = shoulder->getConnector(1);
  connector *c2 = elbow->getConnector(0);
  
  c2->rotate(tmatrix::y, M_PI);
  c2->rotate(tmatrix::z, M_PI/2.0);
  connection::makeConnection(connection::ROTATING, c1, c2);

  c1 = wrist->getConnector(0);
  c1->rotate(tmatrix::y, M_PI);
  c2 = elbow->getConnector(1);
  c2->rotate(tmatrix::z, M_PI/2.0);

  connection::makeConnection(connection::ROTATING, c1, c2);
  
  if (addGripper) {
    /*
    gripper = makeGripper(&gripperBase, temp);
    if (gripperBaseRet) *gripperBaseRet = gripperBase;
    if (gripperCenter) *gripperCenter = temp;

    c1 = wrist->getConnector(1);
    c2 = gripperBase->getConnector(0);
    c2->rotate(tmatrix::y, M_PI);
    printf("c1: %p\nc2: %p\n", c1, c2);
    c2->frame.debug(stdout);
    connection::makeConnection(connection::RIGID, c1, c2);
    */
  }

  shoulder->connectors->clear();
  shoulder->connectors->addPtr(root->getConnector(0));
  if (!addGripper) {
    shoulder->connectors->addPtr(wrist->getConnector(1));
  }
  
  shoulder->merge(elbow);
  delete elbow;

  shoulder->merge(wrist);
  delete wrist;

  if (addGripper) {
    /*
    shoulder->merge(gripper);
    delete gripper;
    */
  }

  shoulder->root = root;

  return shoulder;
}
/*
assembly *makeGripper(triple &gripperCenter) {
  part *gripperBase = new part;
  part *gripperJaw = new part;

  *base = gripperBase;
  gripperBase->numConnectors = 2;
  gripperJaw->numConnectors = 1;

  gripperBase->name = GRIPPER_BASE;
  gripperJaw->name = GRIPPER_JAW;

  gripperBase->seps->addPtr(readShape("../parts/gripperTop.iv"));
  gripperJaw->seps->addPtr(readShape("../parts/gripperBottom.iv"));

  connector *c1 = new connector(gripperBase, 0);
  c1->translate(0.1, 0.05, 0.05);

  connector *c2 = new connector(gripperJaw, 0);
  c2->translate(0.1, 0.05, 0.05);
  c2->rotate(tmatrix::x, M_PI);

  connection *conn = connection::makeConnection(connection::ROTATING,
  						, c1, c2);

  c1 = new connector(gripperBase, 1);
  c1->translate(0.0, 0.05, 0.05);
  c1->rotate(tmatrix::y, -M_PI/2.0);

  assembly *gripper = new assembly;
  gripper->addPart(gripperBase);
  gripper->addPart(gripperJaw);

  gripperCenter = triple(0.28, 0.05, 0.05);

  gripper->root = gripperBase;

  return gripper;
}


assembly *gripperTest(void) {
  assembly *gripper;
  part *gripperBase;
  triple temp;

  assembly *wrist = makeShoulderJoint(.10, .10, .1);
  gripper = makeGripper(&gripperBase, temp);
  root = wrist->getPart(SHOULDER_BASE);

  connector *c1 = wrist->getPart(SHOULDER_TIP)->getConnector(0);
  connector *c2 = gripperBase->getConnector(0);
  c2->rotate(tmatrix::y, M_PI);

  connection::makeConnection(connection::RIGID,, c2, c1);

#if 1
  wrist->merge(gripper);
  delete gripper;

  wrist->root = root;
  return wrist;
#else
  gripper->merge(wrist);
  delete wrist;

  gripper->root = root;
  return gripper;
#endif
}
*/

