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

#include <mechLocal.h>
#pragma hdrstop


/////////////////////////////////////////////////////////////////////////////
//
//  Concatenates the matrix given by part (a part-centered frame indicating
//  a connector) to the pose of rb.
//
/////////////////////////////////////////////////////////////////////////////
void concatenateBodyPose(tmatrix &part, link *rb) {
  int i, j;
  tmatrix center(tmatrix::translate, -rb->com(0), -rb->com(1), -rb->com(2));

  tmatrix translate(tmatrix::translate, rb->x(0), rb->x(1), rb->x(2));

  tmatrix rot(rb->Q);
  part = translate*rot*center*part;
}

///////////////////////////////////////////////////////////////////////////
// assembly class functions
///////////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
//  Constructor. 
//
/////////////////////////////////////////////////////////////////////////////
assembly::assembly(void) {
  root = NULL;
  parts = new ptrList(10);
  connectors = new ptrList(10);
}

/////////////////////////////////////////////////////////////////////////////
//
//  Destructor.  Deletes lists allocated by constructor, but not the objects
//  in the lists.
//
/////////////////////////////////////////////////////////////////////////////
assembly::~assembly(void) {
  int i;

  for (i = 0; i < parts->n; i++) {
    getPart(i)->as = NULL;
  }
  delete parts;
  delete connectors;
}

/////////////////////////////////////////////////////////////////////////////
//
// Returns a pointer to the part with the given name, or NULL on failure.
//
/////////////////////////////////////////////////////////////////////////////
part *assembly::getPart(const char *name) {
  int i;
  part *p;

  for (i = 0; i < parts->n; i++) {
    p = getPart(i);
    if (!strcmp(p->name, name)) return p;
  }
  return NULL;
}

/////////////////////////////////////////////////////////////////////////////
//
// Recursively traverses the graph formed by rigid connections, setting 
// parent & child relations between parts.  
//
/////////////////////////////////////////////////////////////////////////////
void connectChildren(part *p) {
  int j;
  connector *c;
  part *p2;

  for (j = 0; j < p->connectors->n; j++) {
    c = getConnector(p->connectors, j);
    if (!c->used() || c->wasProcessed() || 
	c->getConnection()->type != connection::RIGID) {
      continue;
    }
    c->getConnection()->processed = 1;
    p2 = c->getOtherPart();
    p->children->addPtr(p2);
    p2->root = p->root;
    p2->parent = p;
    p2->parentConnector = c->getOtherConnector();
    connectChildren(p2);
  }
}

/////////////////////////////////////////////////////////////////////////////
//
// 
//
/////////////////////////////////////////////////////////////////////////////
void setBodyPoses(part *p) {
  matrix rot(3, 3);
  connector *c, *c2;
  connection *cn;
  part *p2;
  tmatrix bframe1, bframe2, rbPose;
  int j;
  link *l1, *l2;

  l1 = p->l;
  //logPrintf("setBodyPoses: %4p, %d children\n", l1, l1->children->n);
  for (j = 0; j < p->connectors->n; j++) {
    //logPrintf("* %4p\n", l1);
    c = p->getConnector(j);
    if (!c->used()) continue;
    cn = c->getConnection();
    c2 = c->getOtherConnector();
    p2 = c->getOtherPart();
    l2 = p2->l;

    // see if connection is movable
    if (cn->type == connection::RIGID) {
      //logPrintf(" <%4p - rigid\n", l2);
      if (cn->processed != 3) {
	cn->processed = 3;
	setBodyPoses(p2);
      }
      continue;
    }

    // we only want to look at children of p's rigid body
    if (l2->parent != l1) continue;

    bframe1 = p->toOrigin * c->frame;
    bframe2 = p2->toOrigin * c2->frame;

    //logPrintf("  %4p %s %4p\n", l2, 
    //    cn->type == connection::ROTATING ? "R" : "T", l1);
    concatenateBodyPose(bframe1, l1);
    l2->parent = l1;
    rbPose = bframe1*tmatrix::inverse(bframe2);
    decomposeTmatrix(l2->Q, l2->x, rbPose);
    l2->r = l2->Q;
    //l2->Q = quaternion(rot);
    //l2->x = getVectorFromTmatrix(rbPose, 3);

    setBodyPoses(p2);
  }
}

// makes newParent's parent a child of newParent
/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void rotateTree(link *newParent) {
  link *oldParent;
  int i;

  oldParent = newParent->parent;
  for (i = 0; i < oldParent->children->n; i++) {
    if (oldParent->children->list[i] == newParent) {
      oldParent->children->removePtr(i);
      break;
    }
  }
  if (oldParent->parent) rotateTree(oldParent);
  oldParent->parent = newParent;
  if (newParent->parentJoint) {
    newParent->parentJoint->swapLinks();
  }
  newParent->children->addPtr(oldParent);
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
mechanism *assembly::connectAndAddParts(void) {
  part *p, *p2;
  connector *c, *c2;
  connection *cn;
  int i, j, order;
  tmatrix bframe1, bframe2, rbPose;
  link *l1, *l2;
  quaternion q;
  double dtemp;

  mechanism *mech = new mechanism;

  // first, connect all parts
#ifdef DEBUG
  logPrintf("Number of parts: %d\n", parts->n);
#endif
  for (i = 0; i < parts->n; i++) {
    p = getPart(i);
    if (p->as != this) {
      logPrintf("error in assembly::connectAndAddParts():\n");
      logPrintf("part %s (index = %d) has bad assembly ptr: \n", p->name, i);
      logPrintf("   %p should be %p\n", p->as, this);
      fflush(stdout);
      return NULL;
    }
    if (p->root == NULL) {
      p->root = p;
      p->parent = NULL;
      connectChildren(p);
    }
  }

  // next, create RigidBodies for all groups of rigidly-connected parts
  for (i = 0; i < parts->n; i++) {
    p = getPart(i);
    if (p->root == p) {
      p->l = new link;
      p->l->x = 0;
      p->l->Q = quaternion(0);
      p->l->r = p->l->Q;
      p->l->parts->addPtr(p);
      mech->links->addPtr(p->l);
    }
    // set pose of each part connected to the current part
    for (j = 0; j < p->connectors->n; j++) { 
      c = p->getConnector(j);
      if (!c->used() || c->wasProcessed() == 2 || 
	  c->getConnection()->type != connection::RIGID) {
	continue;
      }
      c2 = c->getOtherConnector();
      p2 = c->getOtherPart();
      if (p2->parent == p) {
	if (!p->l) {
	  logError("assembly::connectAndAddParts");
	  logPrintf("part %s (index = %d) has no link.\n", p->name, i);
	  logPrintf("p: %p  p->root: %p (%s) \n", p, p->root, 
		 p->root ? p->root->name : "nil");
	  if (p->root) logPrintf("  p->root->l: %p\n", p->root->l);
	  fflush(stdout);
	  return NULL;
	}

	p2->l = p->l;
	p->l->parts->addPtr(p2);
	if (p->mod == p2->mod && MECHpartConnectionDist > 0) {
	  // put a space between parts in same module
	  tmatrix offset = tmatrix::identity;
	  offset[2][3] = -MECHpartConnectionDist;
	  c->frame = c->frame*offset;
	} 
	if (p->mod != p2->mod && MECHmoduleConnectionDist > 0.0) {
	  // put a space between parts in same module
	  tmatrix offset = tmatrix::identity;
	  offset[2][3] = MECHmoduleConnectionDist;
	  c->frame = c->frame*offset;
	}
	p2->toOrigin = p->toOrigin * c->frame * tmatrix::inverse(c2->frame);
	c->getConnection()->processed = 2;
      }
    }
  }

  // create geometry for each link
  for (i = 0; i < mech->links->n; i++) {
    link *l = mech->getLink(i);

    l->createGeometryFromParts();
  }

  // next, create parent-children relationships (happy happy!)
  for (i = 0; i < parts->n; i++) {
    p = getPart(i);

    for (j = 0; j < p->connectors->n; j++) {
      c = p->getConnector(j);
      if (!c->used()) continue;
      cn = c->getConnection();
      c2 = c->getOtherConnector();
      p2 = c->getOtherPart();

      // see if connection is movable and valid
      if (c->wasProcessed() == 2 || cn->type == connection::RIGID) continue;
      
      cn->processed = 2;
      if (p2 == p) {
	logError("assembly::connectAndAddParts");
	logPrintf("  constraint between parts of same rigid body.\n");
	continue;
      }
      l1 = p->l;
      l2 = p2->l;

      if (!l1->parent) {
	order = 2;
	l1->parent = l2;
	l2->children->addPtr(l1);
      } else if (!l2->parent) {
	order = 1;
	l2->parent = l1;
	l1->children->addPtr(l2);
      } else {
	// both links have parents, so we'll have to rotate one of the trees
	order = 1;
	rotateTree(l2);
	l2->parent = l1;
	l1->children->addPtr(l2);
      }
      
      if (order == 2) {
	// must swap limits since sense of joint is reversed
	dtemp = cn->min; cn->min = -cn->max; cn->max = -dtemp;
      }

      if (MECHjointConnectionDist > 0) {
	// add an offset to c->frame to separate links at joint
	tmatrix offset;
	if (order == 2) {
	  offset[2][3] = -MECHjointConnectionDist;
	} else {
	  offset[2][3] = MECHjointConnectionDist;
	}
	c->frame = c->frame*offset;
      }

      bframe1 = p->toOrigin * c->frame;
      bframe2 = p2->toOrigin * c2->frame;

#ifdef DEBUG
      logPrintf("joint type: %c   order: %d\n", 
	     cn->type == connection::ROTATING ? 'R' : 'T', order);
#endif

      joint *jt;
      if (cn->type == connection::ROTATING) {
	if (order == 1) {
	  jt = new joint(joint::REVOLUTE, cn, *l1, *l2, bframe1, bframe2);
	} else {
	  jt = new joint(joint::REVOLUTE, cn, *l2, *l1, bframe2, bframe1);
	}
      } else {
	if (order == 1) {
	  jt = new joint(joint::PRISMATIC, cn, *l1, *l2, bframe1, bframe2);
	} else {
	  jt = new joint(joint::PRISMATIC, cn, *l2, *l1, bframe2, bframe1);
	}
      }
      l1->joints->addPtr(jt);
      l2->joints->addPtr(jt);
      mech->joints->addPtr(jt);
    }
  }

  // now set poses of rigid bodies to satisfy constraints
  for (i = 0; i < parts->n; i++) {
    p = getPart(i);

    if (p->l->parent == NULL) {
      setBodyPoses(p);
    }
  }

  // update rigid body poses to account for new center of mass
  for (i = 0; i < parts->n; i++) {
    p = getPart(i);
    if (p->root == p) {
      triple oldx = p->l->x;
      if (!p->l->processPolyGeometry()) {
	logError("assembly::connectAndAddParts");
	logPrintf("  processPolyGeometry() failed.\n");
	return NULL;
      }
      p->l->x = oldx + matrix(p->l->Q)*p->l->com;
    }
  }

  if (root) {
    mech->findRoot();
    mech->setRoot(root->l);
  } else {
    logWarning("assembly::connectAndAddParts");
    logPrintf("  assembly's root not set\n");
    for (i = 0; i < parts->n; i++) {
      p = getPart(i);
      if (p->root == p) root = p;
    }
    if (root) {
      mech->findRoot();
      mech->setRoot(root->l);
    } else {
      logError("assembly::connectAndAddParts");
      logPrintf("  unable to find assembly's root!\n");
      fflush(logFP);
      delete mech;
      return NULL;
    }
  }

  mech->setPoseFromJoints(quaternion(1, 0, 0, 0), triple(0, 0, 0));
  
  return mech;
}

/////////////////////////////////////////////////////////////////////////////
//
// void assembly::merge(assembly *other)
//
/////////////////////////////////////////////////////////////////////////////
void assembly::merge(assembly *other) {
  int i;

  for (i = 0; i < other->parts->n; i++) {
    other->getPart(i)->as = this;
  }
  parts->merge(other->parts);
  other->parts->clear();
}

#if 0
/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void assembly::showUsedAxes(void) {
  int i, j;
  //double red[] = {1, 0, 0};
  double green[] = {0, 1, 0};
  double blue[] = {0, 0, 1};
  double yellow[] = {1, 1, 0};
  tmatrix ident;
  

  for (i = 0; i < parts->n; i++) {
    part *p = getPart(i);

    //p->l->addAxes(red, ident, 0.3);

    for (j = 0; j < p->usedConnectors->n; j++) {
      connector *c = getConnector(p->usedConnectors, j);
      switch (c->getConnection()->type) {
      case connection::RIGID:
	p->l->addAxes(green, p->toOrigin*c->frame, 0.2);
	break;
      case connection::TRANSLATING:
	p->l->addAxes(blue, p->toOrigin*c->frame, 0.2);
	break;
      case connection::ROTATING:
	p->l->addAxes(yellow, p->toOrigin*c->frame, 0.2);
	break;
      }
    }
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////

void assembly::showFreeAxes(void) {
  int i, j;
//  double red[] = {1, 0, 0};
  double green[] = {0, 1, 0};
//  double blue[] = {0, 0, 1};
//  double yellow[] = {1, 1, 0};
  tmatrix ident;
  
  for (i = 0; i < parts->n; i++) {
    part *p = getPart(i);

    for (j = 0; j < p->freeConnectors->n; j++) {
      connector *c = p->getFreeConnector(j);
      p->l->addAxes(green, p->toOrigin*c->frame, 0.2);
    }
  }
}

#endif


