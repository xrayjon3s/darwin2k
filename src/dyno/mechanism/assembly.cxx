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
//   $Id: assembly.cxx,v 1.22 2001/12/13 18:26:38 xrayjones Exp $
//
// Change history:
//   $Log: assembly.cxx,v $
//   Revision 1.22  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop

/////////////////////////////////////////////////////////////////////////////
//
//  Concatenates the matrix given by part (a part-centered frame indicating
//  a connector) to the pose of rb.
//
/////////////////////////////////////////////////////////////////////////////
void concatenateBodyPose(tmatrix &part, link *rb) {
  tmatrix center(tmatrix::translate, -rb->com(0), -rb->com(1), -rb->com(2));

  tmatrix translate(tmatrix::translate, rb->x(0), rb->x(1), rb->x(2));

  tmatrix rot(rb->Q);
  part = translate * rot * center * part;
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
  parts = new std::vector<part *>;
  connectors = new std::vector<connector *>;
}

/////////////////////////////////////////////////////////////////////////////
//
//  Destructor.  Deletes lists allocated by constructor, but not the objects
//  in the lists.
//
/////////////////////////////////////////////////////////////////////////////
assembly::~assembly(void) {
  int i;

  for (i = 0; i < isize(*parts); i++) {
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

  for (i = 0; i < isize(*parts); i++) {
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
void assembly::connectChildren(part *p) {
  int j;
  connector *c;
  part *p2;

  for (j = 0; j < isize(*p->connectors); j++) {
    c = p->getConnector(j);
    if (!c->used() || c->wasProcessed() || c->getConnection()->isJoint()) {
      continue;
    }
    c->getConnection()->processed = 1;
    p2 = c->getOtherPart();
    p->children->push_back(p2);
    p2->root = p->root;
    p2->parent = p;
    if (c->c->c1->p == p && c->c->c0->p == p2) {
      c->c->swapConnectors();
    }
#if (DYNO_GRAPH_DEBUG >= 2)
    logPrintf("connectChildren(): setting parentConnector for part %p (%s)\n",
              p2, p2->name);
    logPrintf("  to %p\n", c->getOtherConnector());
#endif
    p2->parentConnector = c->getOtherConnector();
    connectChildren(p2);
  }
}

/////////////////////////////////////////////////////////////////////////////
//
// void assembly::setBodyPoses(part *p)
//
/////////////////////////////////////////////////////////////////////////////
void assembly::setBodyPoses(part *p) {
  matrix rot(3, 3);
  connector *c, *c2;
  connection *cn;
  part *p2;
  tmatrix bframe1, bframe2, rbPose;
  int j;
  link *l1, *l2;

  l1 = p->l;
  // logPrintf("setBodyPoses: %4p, %d children\n", l1, l1->children->n);
  for (j = 0; j < isize(*p->connectors); j++) {
    // logPrintf("* %4p\n", l1);
    c = p->getConnector(j);
    if (!c->used()) continue;
    cn = c->getConnection();
    c2 = c->getOtherConnector();
    p2 = c->getOtherPart();
    l2 = p2->l;

    // see if connection is movable
    if (cn->isJoint() == 0) {
      // logPrintf(" <%4p - rigid\n", l2);
      if (cn->processed != 3) {
        cn->processed = 3;
        setBodyPoses(p2);
      }
      continue;
    }

    // we only want to look at children of p's rigid body
    if (l2->parent != l1) continue;

    bframe1 = p->toLink * c->frame;
    bframe2 = p2->toLink * c2->frame;

    concatenateBodyPose(bframe1, l1);
    l2->parent = l1;
    rbPose = bframe1 * tmatrix::inverse(bframe2);
    decomposeTmatrix(l2->Q, l2->x, rbPose);
    l2->r = l2->Q;

    setBodyPoses(p2);
  }
}

// makes newParent's parent a child of newParent
/////////////////////////////////////////////////////////////////////////////
//
// int assembly::rotateTree(link *newParent)
//
/////////////////////////////////////////////////////////////////////////////
int assembly::rotateTree(link *newParent) {
  link *oldParent;
  int i;

  oldParent = newParent->parent;
  for (i = 0; i < isize(*oldParent->children); i++) {
    if ((*oldParent->children)[i] == newParent) {
      removeAt(*oldParent->children, i);
      break;
    }
  }
  if (oldParent->parent) {
    if (!rotateTree(oldParent)) return 0;
  }
  oldParent->parent = newParent;
  if (newParent->parentJoint) {
    newParent->parentJoint->swapLinks();
  }
  newParent->children->push_back(oldParent);

  return 1;
}

/////////////////////////////////////////////////////////////////////////////
//
// mechanism *assembly::connectParts(void)
//
/////////////////////////////////////////////////////////////////////////////
mechanism *assembly::connectParts(mechanism::baseMotionType baseType,
                                  int verboseLevel) {
  part *p, *p2;
  connector *c, *c2;
  connection *cn;
  int i, j, order;
  link *l1, *l2;

  mechanism *mech = new mechanism;
  mech->baseType = baseType;
  mech->as = this;

  // first, connect all parts
#if (DYNO_GRAPH_DEBUG >= 2)
  logPrintf("Number of parts: %d\n", parts->n);
#endif
  if (!root) {
    logError("assembly::connectParts");
    logPrintf("  The assembly's root was not set.  You must set\n");
    logPrintf("  the root part for the assembly before calling this\n");
    logPrintf("  function.\n");
    return NULL;
  }
  if (root->as == NULL) {
    logError("assembly::connectParts");
    logPrintf("  root->as is NULL; this probably means that the\n");
    logPrintf("  root part was not added to the assembly.\n");
    return NULL;
  }

  if (root->as != this) {
    logError("assembly::connectParts");
    logPrintf("  root->as (%p) does not equal this assembly (%p)\n", root->as,
              this);
    logPrintf("  make sure all parts are added to the correct assembly.\n");
    return NULL;
  }

  for (i = 0; i < isize(*parts); i++) {
    p = getPart(i);
    if (p->as != this) {
      logPrintf("error in assembly::connectParts():\n");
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

  // next, create links for all groups of rigidly-connected parts
  for (i = 0; i < isize(*parts); i++) {
    p = getPart(i);
    if (p->root == p) {
      p->l = new link;
      p->l->x = 0;
      p->l->Q = quaternion(0);
      p->l->r = p->l->Q;
      p->l->parts->push_back(p);
      mech->links->push_back(p->l);
      p->l->idx = isize(*mech->links) - 1;
      p->l->mech = mech;
    }
    // set pose of each part connected to the current part
    for (j = 0; j < isize(*p->connectors); j++) {
      c = p->getConnector(j);
      if (!c->used() || c->wasProcessed() == 2 ||
          c->getConnection()->isJoint()) {
        continue;
      }
      c2 = c->getOtherConnector();
      p2 = c->getOtherPart();
      if (p2->parent == p) {
        if (!p->l) {
          logError("assembly::connectParts");
          logPrintf("part %s (index = %d) has no link.\n", p->name, i);
          logPrintf("p: %p  p->root: %p (%s) \n", p, p->root,
                    p->root ? p->root->name : "nil");
          if (p->root) logPrintf("  p->root->l: %p\n", p->root->l);
          fflush(stdout);
          return NULL;
        }

        p2->l = p->l;
        p->l->parts->push_back(p2);
        if (p->owner == p2->owner && MECHpartConnectionDist > 0) {
          // put a space between parts in same module
          tmatrix offset = tmatrix::identity;
          offset[2][3] = -MECHpartConnectionDist;
          c->frame = c->frame * offset;
        }
        if (p->owner != p2->owner && MECHmoduleConnectionDist > 0.0) {
          // put a space between parts in same module
          tmatrix offset = tmatrix::identity;
          offset[2][3] = MECHmoduleConnectionDist;
          c->frame = c->frame * offset;
        }
        p2->toLink = p->toLink * c->frame * tmatrix::inverse(c2->frame);
        c->getConnection()->processed = 2;
      }
    }
  }

  // create geometry for each link
  for (i = 0; i < isize(*mech->links); i++) {
    link *l = mech->getLink(i);

    l->createGeometryFromParts();
  }

  // next, create parent-children relationships (happy happy!)
  for (i = 0; i < isize(*parts); i++) {
    p = getPart(i);

    for (j = 0; j < isize(*p->connectors); j++) {
      c = p->getConnector(j);
      if (!c->used()) continue;
      cn = c->getConnection();
      c2 = c->getOtherConnector();
      p2 = c->getOtherPart();

      // see if connection is movable and valid
      if (c->wasProcessed() == 2 || cn->isJoint() == 0) continue;

      joint *jt = (joint *)cn;

      cn->processed = 2;
      if (p2 == p) {
        logError("assembly::connectParts");
        logPrintf("  connection between parts of same rigid body.\n");
        continue;
      }
      l1 = p->l;
      l2 = p2->l;

      if (!l2->parent) {
        order = 1;
        l2->parent = l1;
        l1->children->push_back(l2);
      } else {
        // both links have parents, so we'll have to rotate one of the trees
        order = 1;
        if (!rotateTree(l2)) {
          logError("assembly::connectParts");
          logPrintf("  rotateTree failed (see above)\n");
          return NULL;
        }
        l2->parent = l1;
        l1->children->push_back(l2);
      }
      l2->parentJoint = (joint *)cn;

      if (MECHjointConnectionDist > 0) {
        // add an offset to c->frame to separate links at joint
        tmatrix offset;
        if (order == 2) {
          offset[2][3] = -MECHjointConnectionDist;
        } else {
          offset[2][3] = MECHjointConnectionDist;
        }
        c->frame = c->frame * offset;
      }

      l1->joints->push_back(jt);
      l2->joints->push_back(jt);
      mech->joints->push_back(jt);
    }
  }

  // set the mechanism root to the correct part
  if (root) {
    if (!mech->findRoot()) {
      logError("assembly::connectParts");
      logPrintf("  mechanism::findRoot() failed\n");
      return NULL;
    }
    if (!mech->setRoot(root->l)) {
      logError("assembly::connectParts");
      logPrintf("  mechanism::setRoot() failed\n");
      return NULL;
    }
  } else {
    logError("assembly::connectParts");
    logPrintf("  assembly's root not set.\n");
    return NULL;
  }

  // make sure that all link root parts are set to the part on the
  // receiving end of the link's parentJoint.  right now,
  // part::parentConnector should not be set for the current root

  for (i = 0; i < mech->numLinks(); i++) {
    link *l = mech->getLink(i);
    if (!l->parentJoint) continue;
    part *p = l->parentJoint->c1->p;

    if (p->l != l) {
      p = l->parentJoint->c0->p;
      if (p->l == l) {
        // joint is reversed
        l->parentJoint->swapLinks();
      } else {
        logError("assembly::connectParts");
        logPrintf("  joint %d's parts do not belong to the right links\n");
        return 0;
      }
    }

    // now, p should be the part on l's end of the parentJoint
    if (l->getPart(0)->root != p) {
      if (!l->setRootPart(p)) {
        logError("assembly::connectParts");
        logPrintf("  link::setRootPart failed for link %d, part %s (%p)\n", i,
                  p->name, p);
        return 0;
      }
    }
  }

  // compute part-to-link transformations
  for (i = 0; i < isize(*parts); i++) {
    p = getPart(i);
    for (j = 0; j < p->numConnectors(); j++) {
      connector *c = p->getConnector(j);
      if (!c->used() || c->getConnection()->isJoint() ||
          c->wasProcessed() == 3) {
        continue;
      }
      c2 = c->getOtherConnector();
      p2 = c->getOtherPart();
      if (p2->parent == p) {
        p2->toLink = p->toLink * c->frame * tmatrix::inverse(c2->frame);
        c->c->processed = 3;
      }
    }
  }

  // now finalize up joint stuff
  for (i = 0; i < mech->numJoints(); i++) {
    joint *jt = mech->getJoint(i);
    if (!jt->init(mech)) {
      logError("assembly::connectParts");
      logPrintf("  joint::init failed for joint %p (type %s)\n",
                jt->typeName());
      return NULL;
    }

    if (jt->c1->p->parentConnector && jt->c1->p->parentConnector != jt->c1) {
      logError("assembly::connectParts");
      logPrintf("  jt->l0: %d (%p)  jt->l1 %d (%p)  sense = %d\n", jt->l0->idx,
                jt->l0, jt->l1->idx, jt->l1, jt->sense);
      logPrintf("  connector on child link already has parentConnector\n");
      logPrintf("  jt: %d (%p)  c0 = %p (-> %p %s)  c1 = %p (-> %p %s)\n", i,
                jt, jt->c0, jt->c0->p, jt->c0->p->name, jt->c1, jt->c1->p,
                jt->c1->p->name);
    } else {
#if (DYNO_GRAPH_DEBUG >= 2)
      logPrintf("setting parentConnector for part %p (%s) to c1 (%p)\n",
                jt->c1->p, jt->c1->p->name, jt->c1);
      logPrintf("  jt->c0->p = %p (%s) jt->c1->p = %p (%s)\n", jt->c0->p,
                jt->c0->p->name, jt->c1->p, jt->c1->p->name);
#endif

      jt->c1->p->parentConnector = jt->c1;
    }
  }

  // now set poses of rigid bodies to satisfy constraints
  for (i = 0; i < isize(*parts); i++) {
    p = getPart(i);

    if (p->l->parent == NULL) {
      setBodyPoses(p);
    }
  }

  // update rigid body poses to account for new center of mass
  for (i = 0; i < isize(*parts); i++) {
    p = getPart(i);
    if (p->root == p) {
      triple oldx = p->l->x;
      if (!p->l->processPolyGeometry()) {
        logError("assembly::connectParts");
        logPrintf("  processPolyGeometry() failed.\n");
        return NULL;
      }
      p->l->x = oldx + matrix(p->l->Q) * p->l->com;
    }
  }

  mech->setOffset(0);
  mech->countDOFs();
  mech->setPoseFromJoints(quaternion(1, 0, 0, 0), triple(0, 0, 0));

  for (i = 0; i < mech->numLinks(); i++) {
    mech->getLink(i)->groupOwnerSegments();
  }

#if ((DYNO_GRAPH_DEBUG >= 1) || DYNO_USE_CHECKS)
  if (!mech->checkGraphConsistency()) {
    logError("assembly::connectParts");
    logPrintf("  mechanism failed consistency check\n");
  }
#endif

  return mech;
}

/////////////////////////////////////////////////////////////////////////////
//
// void assembly::merge(assembly *other)
//
/////////////////////////////////////////////////////////////////////////////
void assembly::merge(assembly *other) {
  int i;

  for (i = 0; i < isize(*other->parts); i++) {
    other->getPart(i)->as = this;
  }
  mergeUnique(*parts, *other->parts);
  other->parts->clear();

  mergeUnique(*connectors, *other->connectors);
  other->connectors->clear();
}
