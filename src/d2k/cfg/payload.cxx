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

#include <cfgLocal.h>
#pragma hdrstop
#include <payload.h>
#include <paramParser.h>
#include <collision.h>
#include <evaluator.h>

DEFINE_CLASS_ID(payload); 

payload::payload(void) {
  connectors = new ptrList(2);
  l = new link;
  b = NULL;
  cd = NULL;
  initialQ = 0;
  originPos = 0;
}

payload::~payload(void) {
  int i;
  for (i = 0; i < connectors->n; i++) {
    delete getConnector(i);
  }

  delete connectors;
  
  // normally, a link's parts contain the link's mpolys, and deallocate 
  // their memory.  however, here l has no parts and we have added the
  // mpolys directly to l, so we must delete them here before deleting l.
  if (l) {
    for (i = 0; i < l->mpolyList->n; i++) {
      delete l->getMPoly(i);
    }
    delete l;
  }
  if (b) delete b;
}

int payload::readParams(paramParser *p) {
  const char *geometryFilename;
  float colors[3] = {1, 1, 0};
  int perPolyColors = 0;

  p->QGET_INT(verboseLevel);
  if (readFromFile() && !p->GET_STRING(geometryFilename)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("Couldn't read geometryFilename from parser.\n");
    }

    return 0;
  }
  p->getDouble("originPosX", originPos(0), 1);
  p->getDouble("originPosY", originPos(1), 1);
  p->getDouble("originPosZ", originPos(2), 1);

  p->getDouble("initialQR", initialQ.r, 1);
  p->getDouble("initialQI", initialQ.i, 1);
  p->getDouble("initialQJ", initialQ.j, 1);
  p->getDouble("initialQK", initialQ.k, 1);
  p->QGET_INT(perPolyColors);
  p->getFloat("colorR", colors[0], 1);
  p->getFloat("colorG", colors[1], 1);
  p->getFloat("colorB", colors[2], 1);

  normalize(initialQ);

  return (!readFromFile() || 
	  initFromFile(geometryFilename, perPolyColors ? NULL : colors));
}

//////////////////////////////////////////////////////////////////////
//
// int payload::setVariables(const ptrList *taskParams)
//
//////////////////////////////////////////////////////////////////////
int payload::setVariables(const ptrList *taskParams) { 
  for (int i = 0; i < taskParams->n; i++) {
    const taskParamRecord *taskParam = 
      (const taskParamRecord *)(taskParams->list[i]);
    const param *p = taskParam->p;
    const char *varname = taskParam->varName;

    if (!strcmp(varname, "originX")) {
      originPos(0) = p->val;
    } else if (!strcmp(varname, "originY")) {
      originPos(1) = p->val;
    } else if (!strcmp(varname, "originZ")) {
      originPos(2) = p->val;
    } else if (!strcmp(varname, "initialR")) {
      initialQ.r = p->val;
    } else if (!strcmp(varname, "initialI")) {
      initialQ.i = p->val;
    } else if (!strcmp(varname, "initialJ")) {
      initialQ.j = p->val;
    } else if (!strcmp(varname, "initialK")) {
      initialQ.k = p->val;
    }
  }

  normalize(initialQ);
  l->Q = initialQ;
  l->r = matrix(l->Q);
  l->x = l->r*l->com + originPos;
  computeWorldspaceInertia(l->r, l->I, l->Ibody);
  computeWorldspaceInertia(l->r, l->Iinv, l->IbodyInv);

  return 1;
}

//////////////////////////////////////////////////////////////////////
// 
//  void payload::updatePose(triple &xtool, quaternion &qtool)
//
//  update x and q given (xtool, qtool) and (xrel, qrel) using the 
//  the following formulae:
//
//   x = xtool + Rtool*Rrel*xrel
//   R = Rtool*Rrel    (q = qtool*qrel)
//
//  also computes I given q and Ibody 
//
//////////////////////////////////////////////////////////////////////
void payload::updatePose(triple &xtool, quaternion &qtool) {
  l->Q = qtool*qrel;
  l->r = matrix(l->Q);
  l->x = xtool + l->r*xrel;
  computeWorldspaceInertia(l->r, l->I, l->Ibody);
}

//////////////////////////////////////////////////////////////////////
// 
//  void payload::computeToolCoords(triple &xtool, quaternion &qtool) {
//
//   given current x and q, and xtool and qtool, compute xrel and qrel
//   (x and q relative to tool frame) w/ the following formulae:
//
//   x = xtool + Rtool*Rrel*xrel
//   R = Rtool*Rrel    (Q = qtool*qrel)
//
//   --> qrel = (qtool^-1) * Q  
//   --> xrel = (Rtool*Rrel)^-1 * (x-xtool)
//            = R^-1 * (x-xtool)
//            = (Q^-1)*(x-xtool)*Q
//
//////////////////////////////////////////////////////////////////////
void payload::computeToolCoords(triple &xtool, quaternion &qtool) {
  qrel = (~qtool)*l->Q;
  xrel = (~l->Q)*(l->x-xtool)*l->Q;
}

//////////////////////////////////////////////////////////////////////
//
// int payload::alignConnectorToPose(triple &xtool, quaternion &qtool,
//                                   int cnId)
//
//   compute x, q, qrel, and xrel such that connector cnId is aligned
//   to xtool, qtool.  this should be called once when the payload is
//   to be aligned to a new tool; update() can then be called to update
//   the payload's pose (i.e. x and q) as the tool moves
//
//////////////////////////////////////////////////////////////////////
int payload::alignConnectorToPose(triple &xtool, quaternion &qtool,
				  int cnId) {
  connector *c = getConnectorById(cnId); 

  if (!c) {
    if (verboseLevel >= SO_ERRORS) {
      logError("payload::alignConnectorToPose");
      logPrintf("  Couldn't find connector (id = %d) in\n", cnId);
    }
    return 0;
  }
  
  // Tc = c's frame relative to link's x
  tmatrix Tc = c->frame;
  // Tc is now relative to the origin; adjust it to be relative to x
  Tc[0][3] -= l->com(0);
  Tc[1][3] -= l->com(1);
  Tc[2][3] -= l->com(2);
  
  if (verboseLevel >= SO_INFO) {
    logPrintf("Tc: \n");
    Tc.print(stdout);
  }

  // compose Ttool from xtool and qtool
  tmatrix Ttool;
  Ttool = qtool;  // matrixToTmatrix(Ttool, matrix(qtool));
  Ttool[0][3] = xtool(0);
  Ttool[1][3] = xtool(1);
  Ttool[2][3] = xtool(2);
  if (verboseLevel >= SO_INFO) {
    logPrintf("Ttool: \n");
    Ttool.print(stdout);
  }

  // we want (x, R(q)) = Ttool*(Tc^-1);
  Tc.invert();
  //Ttool *= Tc;
  Ttool = Ttool*Tc;

  l->r = Ttool;
  decomposeTmatrix(l->Q, l->x, Ttool);
  /*
  copyRotationMatrix(l->r, Ttool);
  l->x(0) = Ttool[0][3];
  l->x(1) = Ttool[1][3];
  l->x(2) = Ttool[2][3];
  */
  decomposeTmatrix(qrel, xrel, Tc);
  /*
  qrel = Tc;
  xrel(0) = Tc[0][3];
  xrel(1) = Tc[1][3];
  xrel(2) = Tc[2][3];
  */
  computeWorldspaceInertia(l->r, l->I, l->Ibody);

  computeToolCoords(xtool, qtool);

  return 1;
}

connector *payload::getConnectorById(int id) {
  for (int i = 0; i < connectors->n; i++) {
    if (((connector *)(connectors->list[i]))->id == id) {
      return (connector *)(connectors->list[i]);
    }
  }
  return NULL;
}

int payload::initFromFile(const char *filename, const float *color) {
  int i, k, numConnectors, numPolys;
  double density;

  FILE *fp = fopen(filename, "r");
  if (!fp) {
    if (verboseLevel >= SO_ERRORS) {
      logError("payload::initFromFile");
      logPrintf("  couldn't open payload file %s\n", filename);
    }
    return 0;
  }



  // create & read connectors
  if (fscanf(fp, "%d", &numConnectors) != 1) {
    if (verboseLevel >= SO_ERRORS) {
      logError("payload::initFromFile");
      logPrintf("  couldn't read number of connectors from payload file %s.\n",
		filename);
    }
    return 0;
  }
  
  for (i = 0; i < numConnectors; i++) {
    connector *c = new connector;
    c->id = i;
    c->p = NULL;
    if (!c->frame.read(fp)) {
      if (verboseLevel >= SO_ERRORS) {
	logError("payload::initFromFile");
	logPrintf("  couldn't read connector %d's frame from payload file %s.\n",
		  i, filename);
      }
    }
    connectors->addPtr(c);
  }

  
  // create & read polyhedra
  if (fscanf(fp, "%d", &numPolys) != 1) {
    if (verboseLevel >= SO_ERRORS) {
      logError("payload::initFromFile");
      logPrintf("  couldn't read number of polyhedra from payload file %s.\n",
	       filename);
    }
    return 0;
  }

  for (k = 0; k < numPolys; k++) {
  
    // read density
    if (fscanf(fp, "%lf", &density) != 1) {
      if (verboseLevel >= SO_ERRORS) {
	logError("payload::initFromFile");
	logPrintf("  couldn't read density from payload file %s.\n",
		 filename);
      }
      return 0;
    }

    mpoly *p = new mpoly;
    p->density = density;
    if (color) p->setColor(color);
    else {
      float tempColor[3];
      if (fscanf(fp, "%f %f %f", tempColor, tempColor+1, tempColor+2) != 3) {
	logError("payload::initFromFile");
	logPrintf("couldn't read color for polyhedron %d in payload file %s\n",
		  k, filename);
	delete p;
	return 0;
      }
      p->setColor(tempColor);
    }

    // create & read vertices
    if (fscanf(fp, "%d", &p->npts) != 1) {
      if (verboseLevel >= SO_ERRORS) {
	logError("payload::initFromFile");
	logPrintf("couldn't read number of vertices from payload file %s.\n",
		 filename);
      }
      delete p;
      return 0;
    } else if (p->npts < 3) {
      if (verboseLevel >= SO_ERRORS) {
	logError("payload::initFromFile");
	logPrintf("too few vertices (%d) for polyhedron %d in payload file %s.\n",
		 p->npts, k, filename);
      }
      delete p;
      return 0;
    }
    p->pts = new triple[p->npts];

    for (i = 0; i < p->npts; i++) {
      triple &t = p->pts[i];
      if (fscanf(fp, "%lf %lf %lf", &t(0), &t(1), &t(2)) != 3) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("payload::initFromFile");
	  logPrintf("  couldn't read vertex %d for polyhedronObstacle.\n", i);
	}
	delete [] p->pts;
	delete p;
	return 0;
      }
    }

    // next, create & read faces
    if (fscanf(fp, "%d", &p->nfaces) != 1) {
      if (verboseLevel >= SO_ERRORS) {
	logError("payload::initFromFile");
	logPrintf("  couldn't read number of faces from payload file %s.\n",
		 filename);
      }
      delete [] p->pts;
      delete p;
      return 0;
    } else if (p->nfaces < 1) {
      if (verboseLevel >= SO_ERRORS) {
	logError("payload::initFromFile");
	logPrintf("  polyhedron must have >= 1 face in payload file %s.\n",
		 filename);
      }
      delete [] p->pts;
      delete p;
      return 0;
    }
    p->faces = new polyhedronFace[p->nfaces];

    for (i = 0; i < p->nfaces; i++) {
      polyhedronFace *f = &p->faces[i];
      if (fscanf(fp, "%d", &f->npts) != 1) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("payload::initFromFile");
	  logPrintf("  couldn't read number of vertices for face %d of ", i);
	  logPrintf("  payload file %s\n", filename);
	}
	delete [] p->pts;
	delete [] p->faces;
	delete p;
	return 0;
      } else if (f->npts < 3) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("payload::initFromFile");
	  logPrintf("  polyhedron face must have >= 3 points for face %d of ", 
		    i);
	  logPrintf("  payload file %s\n", filename);
	}
	delete [] p->pts;
	delete [] p->faces;
	delete p;
	return 0;
      }

      int failed = 0;

      // create & read indices
      f->indices = new int[f->npts];

      for (int j = 0; j < f->npts && !failed; j++) {

	failed = 0;

	if (fscanf(fp, "%d ", &f->indices[j]) != 1) {
	  if (verboseLevel >= SO_ERRORS) {
	    logError("payload::initFromFile");
	    logPrintf("  couldn't read index %d for face %d from payload file %s\n",
		     j, i, filename);
	  }
	  failed = 1;
	}

	if (f->indices[j] < 0 || f->indices[j] >= p->npts) {
	  if (verboseLevel >= SO_ERRORS) {
	    logError("payload::initFromFile");
	    logPrintf("  bad index %d for face %d of payload from file %s.\n",
		      j, i, filename);
	    logPrintf("     (%d, should be between 0 and %d, inclusive)\n", 
		      f->indices[j], p->npts-1);
	  }
	  failed = 1;
	}
	if (failed) break;
      }

      if (failed) {
	delete p;
	return 0;
      }
    }

    l->addMPoly(p); 
  }
  l->processPolyGeometry();
  if (verboseLevel >= SO_INFO) {
    logPrintf("payload %s mass = %g\n", label, l->mass);
  }
  return 1;
}

int payload::evInit(evaluator *ev) {
#if 0
  // FINISH - need to add to colision detector
  cd = (collisionDetector *)ev->getEvComponentByClassName(collisionDetector, 
							  1);
  if (cd) {
    b = new cdBody(label);  
    b->setLink(l, 0);
  }
#endif
  evComponent::evInit(ev);
  return 1;
}

int payload::init(configuration *cfg) {
  l->Q = initialQ;
  l->r = matrix(l->Q);
  l->x = l->r*l->com + originPos;
  computeWorldspaceInertia(l->r, l->I, l->Ibody);
  computeWorldspaceInertia(l->r, l->Iinv, l->IbodyInv);
#if 0 
  // FINISH - need to add to collision detector 
  if (cd) {
    cd->addObject(b);
  } 
#endif

  evComponent::init(cfg);
  return 1;
}

