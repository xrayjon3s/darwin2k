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

#ifndef INCmechanism_h
#define INCmechanism_h

#ifdef D2K_INTERNAL
# include <ptrList.h>
# include <mathClasses.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/mathClasses.h>
#endif

class mpoly;
class connector;
class connection;
class part;
class assembly;
class link;
class joint;
class module;
class dofModule;
class cdBody;
class ptrHash;
class moduleSegment;
class mechanism;
class polyhedronFace;
class serialChain;

//
// this variable is used for debugging output in many source files
//
extern double simTime;

// a connection between 2 connectors.  Connections can be fixed, translating,
// or rotating.  The frames on the two connectors are alighned in a connection
// when the val field is 0.  TRANSLATING connections change the distance
// along the Z axis, and ROTATING connections rotate about the Z axis.
// Note that a static function is used instead of a constructor to
// ensure that the connectors are non-null.


class connection {
friend connector;
public:
  typedef enum { RIGID, TRANSLATING, ROTATING } connectorType;

protected:
  connection(connectorType t, connector *c1, connector *c2,
	     int id = -1, module *mod = NULL);

public:
  int processed;
  module *mod;
  int id;
  bool useLimits;
  float min, max;  
  connector *c[2];
  connectorType type;

  static connection *makeConnection(connectorType t, connector *c1,
				    connector *c2, 
				    int id = -1, module *mod = NULL);

};

// parts are the basic building blocks from which links and joints are made.
// a point on a part which can be connected to points on other parts.
class connector {
friend connection;
  connection *c;
  int setConnection(connection *C);

public:
  int id; 
  part *p;
  tmatrix frame;

  connector(void) {
    id = 0; c = NULL; p = NULL; 
  }
  connector(part *P, int ID = 0);
  ~connector(void);

  void translate(double x, double y, double z) {
    frame[0][3] += x;
    frame[1][3] += y;
    frame[2][3] += z;
  }

  void rotate(tmatrix::axis a, double angle) {
    frame = frame*tmatrix(a, angle);
  }
  void setFrame(tmatrix &m) {
    frame = m;
  }

  int used(void) { return (c ? 1 : 0); }
  void clearConnection(void);
  int wasProcessed(void) { return c->processed; }
  connection *getConnection(void) { return c; }
  connector *getOtherConnector(void) {
    if (c) {
      if (c->c[0] != this) return c->c[0];
      else return c->c[1];
    } else return NULL;
  }

  part *getOtherPart(void) {
    if (c) {
      if (c->c[0] != this) return c->c[0]->p;
      else return c->c[1]->p;
    } else return NULL;
  }

  inline triple computePosition(void);
};

class mpoly {
public:
  int npts;
  int nfaces;
  triple *pts;
  polyhedronFace *faces;
  double density;
  float color[3];
  triple min, max;
  unsigned char processed;
  
  mpoly(void) {
    npts = nfaces = 0;
    pts = NULL;
    faces = NULL;
    processed = 0;
  }

  mpoly(const mpoly &other);

  ~mpoly(void);

  int process(void);
  void setColor(const float *Color) {
    bcopy(Color, color, 3*sizeof(float));
  }

  void transform(const tmatrix &m);
};

class polyhedronFace {
public:
  triple min, max;
  triple n;
  double d;
  mpoly *mp;
  int npts;
  int *indices;
  triple *narr;
  double zinv;
  unsigned char noDisplay;

  polyhedronFace(void) { 
    mp = NULL; indices = NULL; narr = NULL; noDisplay = 0;
  }
  ~polyhedronFace(void) { 
    if (indices) delete [] indices; 
    if (narr) delete [] narr;
  }
  int process(mpoly *MP);
  int computeIntersection(const double x, const double y,
			  double *z);
};

// parts are the basic building blocks from which links and joints are made.
// each part has a number of connectors through which it can be connected 
// to other parts.  parts also contain descriptions of their geometry:
// a list of polyhedra objects is used for computing inertial
// properties and display geometry, and a separate list of Polyhedra are
// used for low-detail collision detection models.
// if hasLowDetailModel is 1, then lowDetailPolys is assumed to contain
// the appropriate representation.  lowDetailPolys can be NULL if the
// part should not have any geometry in a low-detail model, such as when
// the part represents an internal component such as a motor.

class part {
public:
  int numConnectors;               // number of connectors the part has
  part *root;                      // root of part tree
  part *parent;                    // parent part 
  ptrList *children;               // child parts
  connector *parentConnector;      // connector to parent
  ptrList *connectors;
  ptrList *mpolys;                 // list of polyhedra + materials 
  ptrList *lowDetailMPolys;        // list of low-detail polyhedra
  ptrList *seps;                   // list of SoSeparators for the part
  assembly *as;                    // assembly to which the part belongs
  link *l;                         // rigid body for the part
  tmatrix toOrigin;                // inverse of frame for connector to root
  const char *name;          
  module *mod;
  int hasLowDetailModel;           // 1 if lowDetailPolys should be used
                                    
  part(void);
  ~part(void);
  
  connector *getConnector(int n) { 
    return (connector *)(connectors->list[n]); 
  }

  connector *getConnectorById(int id) {
    for (int i = 0; i < connectors->n; i++) {
      if (((connector *)(connectors->list[i]))->id == id) {
	return (connector *)(connectors->list[i]);
      }
    }
    return NULL;
  }

  void addLowDetailMPoly(mpoly *mp) {
    if (!lowDetailMPolys) lowDetailMPolys = new ptrList;
    hasLowDetailModel = 1;
    lowDetailMPolys->addPtr(mp);
  }

  void addMPolyList(ptrList *p) {
    for (int i = 0; i < p->n; i++) {
      addMPoly((mpoly *)(p->list[i]));
    }
  }

  void addMPoly(mpoly *mp) {
    mpolys->addPtr(mp);
  }

  mpoly *getMPoly(int i) { return (mpoly *)(mpolys->list[i]); }

  mpoly *getLowDetailMPoly(int i) { 
    return (mpoly *)(lowDetailMPolys->list[i]); 
  }
  
  triple convertToLinkCoords(const triple &partCoord) {
#if 0
    tvector v(partCoord(0), partCoord(1), partCoord(2));
    v = toOrigin*v;
    return triple(v.getX() + toOrigin[0][3], 
		  v.getY() + toOrigin[1][3], 
		  v.getZ() + toOrigin[2][3]);
#else
    return toOrigin*partCoord;
#endif
  }
  inline triple convertToWorldCoords(const triple &partCoord);
  quaternion convertToLinkCoords(quaternion &partQ);
};

// assemblies are groups of parts linked together by connections.  
// assemblies are used for representing both small pieces (such as joints
// and links) and complete mechanisms.  The assembly class is primarily 
// used as a temporary class for creating mechanisms.  When it is deleted,
// it does not delete any objects it references (such as parts, links, 
// or joints)
class assembly {
  friend part;

  ptrList *parts;  // force the use of addPart()
public:
  part *root;
  ptrList *connectors;

  assembly(void);
  ~assembly(void);

  void addPart(part *p) { parts->addPtr(p); p->as = this; }
  part *getPart(int i) { return (part *)(parts->list[i]); }
  part *getPart(const char *name);
  connector *getConnector(int i) { return (connector *)(connectors->list[i]); }
  mechanism *connectAndAddParts(void);
  void merge(assembly *other);
  int numParts(void) { return parts->n; }
  /*
  void showUsedAxes(void);
  void showFreeAxes(void);
  */
};

class joint {
public:
  typedef enum { PRISMATIC, REVOLUTE } jointType;

  tmatrix xform;
  dofModule *mod;
  jointType type;
  connection *c;
  link *l[2];
  tmatrix bframe[2];
  triple axis, pos;
  double min,             // min limit
    max,                  // max limit
    val,                  // current position
    dval,                 // current velocity
    torque,               // current applied torque
    prevDval,             // previous velocity
    vtol;                 // velocity < vtol considered to be 0
  serialChain *ch;             // serial chain containing joint
  int jointIndex;              // index of joint in chain
  int idx;                     // index in module's list of joints
  char useLimits;
  char matrixCurrent;
  char locked;
  char passive;
  char dependent;

  joint(jointType t, connection *cn, link &l1, link &l2, 
	tmatrix &m1, tmatrix &m2);
  ~joint(void);

  void init(void);
  void swapLinks(void);
  void updateMatrix(void);

  void setForceCmd(double f);
  void setPositionCmd(double p);

  inline double power(void) const;  // uses dval, torque
  inline double power(double vel, double torque) const; 
  inline double maxVel(void) const; 
  inline double maxTorque(void) const;  // uses dval
  inline double maxTorque(double vel) const;
  inline double contTorque(void) const;
  inline double stiction(void) const;
  inline double dynamicFriction(double vel) const;
  inline double actuatorInertia(void) const;
  inline int checkSignChanges(void) const;
  inline void saveSignState(void);
};

class moduleSegment {
public:
  module *m;
  ptrList connectors;

  moduleSegment(module *_m) { m = _m; }

  connector *getConnector(int i) { return (connector *)(connectors.list[i]); }
};

class link {
  friend mechanism;
  friend assembly;
  void recursePartGraph(part *p, moduleSegment *ms, ptrHash *v);
  void updateParentTransform(void);
  void setOriginPose(tmatrix &m);

public:
  triple x;
  quaternion Q;
  triple v;
  triple omega;
  triple vdot;
  triple omegaDot;
  matrix Ibody;
  matrix IbodyInv;
  triple com;
  matrix I;
  matrix r;
  matrix Iinv;
  double mass;
  const char *name;

  tmatrix toParent;
  int id;
  link *parent;
  joint *parentJoint;
  ptrList *children;
  ptrList *parts;
  ptrList *joints;
  ptrList *mpolyList;
  ptrList *lpolyList;
  ptrList *msegs;
  /*
  MultiShape *polys;
  MultiShape *lowDetail;
  */
  cdBody *cdb;

  link(void);
  ~link(void);

  void getOriginPose(tmatrix &m);
  int addMPoly(mpoly *mp, int isLowDetail = 0);
  // note: modifies mp
  int addMPoly(mpoly *mp, const tmatrix &m, int isLowDetail = 0); 

  void createGeometryFromParts();
  int processPolyGeometry(void);
  void groupModuleSegments(void);
  int computeInertials(void);

  vector *allocateStateVector(void);
  void saveState(vector &state);
  void setState(const vector &state);
  triple T(const triple &pt) {
    return (Q*(pt-com)*~Q) + x;
  }

  triple Tdir(const triple &pt) {
    return (Q*(pt-com)*~Q);
  }

  triple Tinv(const triple &pt) {
    return (~Q*(pt-x)*Q) + com;
  }

  triple TdirInv(const triple &pt) {
    return (~Q*(pt-com)*Q);
  }

  part *getPart(int i) { return (part *)(parts->list[i]); }
  joint *getJoint(int i) { return (joint *)(joints->list[i]); }
  link *getChild(int i) { return (link *)(children->list[i]); }
  mpoly *getMPoly(int i) { 
    return (mpoly *)(mpolyList->list[i]); 
  }
  mpoly *getLowDetailMPoly(int i) { 
    return (mpoly *)(lpolyList->list[i]); 
  }
  moduleSegment *getModuleSegment(int i) { 
    return (moduleSegment *)(msegs->list[i]); 
  }

  int numPolys(void) { return mpolyList->n; }
};


class mechanism {
public:
  link *root;
  ptrList *links;
  ptrList *joints;

  mechanism(void);
  ~mechanism(void);

  void init(void);
  void setPoseFromJoints(void);
  void setPoseFromJoints(const quaternion &q, const triple &t);
  void nameLinks(void);
  void print(link *n = NULL);
  void setRoot(link *m);
  void findRoot(void);
  void renumberLinksAndJoints(void);
  vector *allocateStateVector(void);
  void saveState(vector &v);
  void setState(const vector &v);
  matrix *allocateJacobian(int makeSquare = 0);
  void computeJacobian(matrix &J, link *l, triple *pt = NULL);

  void printPose(void);

  static void setPoseDFS(link *root, triple *rootOffset = NULL);

  link *getLink(int i) { return (link *)(links->list[i]); }
  joint *getJoint(int i) { return (joint *)(joints->list[i]); }
  
  int numLinks(void) { return links->n; }
  int numJoints(void) { return joints->n; }
};

void computeWorldspaceInertia(matrix &r, matrix &I, matrix &Ibody);

inline triple part::convertToWorldCoords(const triple &partCoord) {
  return l->T(convertToLinkCoords(partCoord));
}

inline triple connector::computePosition(void) {
  return p->convertToWorldCoords(triple(frame[0][3], 
					frame[1][3], 
					frame[2][3]));
}

void rotateTree(link *m);
void rotateTree2(link *m);

DECLARE_PTR_LIST(Connector, connector)
DECLARE_PTR_LIST(Connection, connection)
DECLARE_PTR_LIST(Part, part)
DECLARE_PTR_LIST(Mlink, link)
DECLARE_PTR_LIST(Mechanism, mechanism)
DECLARE_PTR_LIST(Joint, joint)
DECLARE_PTR_LIST(Assembly, assembly)
DECLARE_PTR_LIST(Mpoly, mpoly)

#ifdef D2K_INTERNAL
# include <configuration.h>
#else
# include <darwin2k/configuration.h>
#endif

// uses current speed & torque to compute power
inline double joint::power(void) const { 
  return mod->power(idx, dval, torque); 
}

// computes power for given speed, torque
inline double joint::power(double vel, double torque) const { 
  return mod->power(idx, vel, torque); 
}

// uses current speed to compute max torque
inline double joint::maxTorque(void) const { 
  return mod->maxTorque(idx, dval); 
}

// computes max torque for given vel
inline double joint::maxTorque(double vel) const { 
  return mod->maxTorque(idx, vel); 
}

inline double joint::maxVel(void) const { return mod->maxVel(idx); }

inline double joint::contTorque(void) const { return mod->contTorque(idx); }

inline double joint::actuatorInertia(void) const { 
  return mod->actuatorInertia(idx); 
}

inline double joint::stiction(void) const { 
  return mod->stiction(idx); 
}

inline double joint::dynamicFriction(double vel) const {
  return mod->dynamicFriction(idx, vel);
}

inline void joint::saveSignState(void) {
  prevDval = dval;
}

inline int joint::checkSignChanges(void) const {
  if (fabs(dval) < vtol || fabs(prevDval) < 0) return 0;
  return dval*prevDval < 0 && (fabs(dval) > 0.2*fabs(prevDval));
}


  

#endif /* INCmechanism_h */
