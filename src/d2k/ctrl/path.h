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

#ifndef INCpath_h
#define INCpath_h

class link;
class matrix;
class mechanism;
class vector;
class triple;
class quaternion;
class configuration;
class ptrList;
class endPointRec;
class payload;
class paramParser;

#ifdef D2K_INTERNAL
# include <evComponent.h>
#else
# include <darwin2k/evComponent.h>
#endif

class genericPath : public evComponent {
protected:
  genericPath(void);

public:
  int pathNum, endPtNum;
  int reachedStart, reachedEnd;

  int usePayload;
  payload *pl;
  int useAppliedForce;
  triple toolForce;
  triple toolTorque;
  endPointRec *endPt;        // pointer to endpoint for path
  triple lastOmega, lastVel;

  const char *payloadLabel;
  int payloadConnectorID;
  int alignPayload;   // 0 = attach to tool, 1 = align to tool

  MAKE_ABSTRACT_COVER_FUNCTIONS(genericPath);
  DECLARE_PARENT_CLASS(evComponent);
  ~genericPath(void);

  ////////////////////////////////////////
  // functions from evComponent
  ////////////////////////////////////////
  virtual int readParams(paramParser *p);
  virtual int evInit(evaluator *ev);
  virtual int cleanup(void) { endPt = NULL; return evComponent::cleanup(); }

  ////////////////////////////////////////
  // new virtual functions for genericPath
  ////////////////////////////////////////
  virtual void getStartPoint(triple &t, quaternion &q) = 0;
  virtual vector computeVel(double dt, quaternion *outputFrame = NULL) = 0;
  virtual void reset(void);
  virtual int atStart(void) {
    return reachedStart;
  }
  virtual int done(void) {
    return reachedEnd;
  }
  virtual double completion(void) { return 1.0; }
  virtual triple computeCrossTrackError(triple &pos) = 0;
  virtual triple computeOrientationError(quaternion &q) = 0;
};

class path : public genericPath {
public:

  MAKE_COVER_FUNCTIONS(path);
  DECLARE_PARENT_CLASS(genericPath);

  int np;
  int currentPt, targetPt;

  int numTranslationsIgnored;
  int numRotationsIgnored;
  double KImultiplier;

  double targetDist;         // distance to target point
  double kv, kp, ki;         // pid stiffness for position
  double pdThresh;           // distance at which to start PID control
  double qkv, qkp, qki;      // pid stiffness for orientation
  double qpdThresh;          // angle at which to start PID control
  triple ep;                 // position error vector
  
  int useSameTol;              // use same tolerances for each point?
  double *tol;                // constant lookahead distance
  double *vTol;               // velocity tolerance (when stopping at pts)
  double *angleTol;           // angular tolerance for endpoint orientations

  double vel;                // nominal linear velocity
  double omega;              // nominal angular velocity
  double maxAcc;             // max linear acceleration 
  double maxOmegaDot;        // max angular acceleration 

  triple ignoreTranslation[3];
  triple ignoreRotation[3];
  triple *waypt;
  quaternion *orientation;
  int *stopAtPoint;

  matrix *P;                 // projection matrix for removing unwanted
                             // motions (composed from Pt and Pr)
  matrix *Pt;                // projection matrix for removing unwanted
                             // translations
  matrix *Pr;                // projection matrix for removing unwanted
                             // rotations
  path(void);
  ~path(void);

  ////////////////////////////////////////
  // functions from evComponent
  ////////////////////////////////////////
  virtual int readParams(paramParser *p);
  virtual int setVariables(const ptrList *taskParams);
  virtual int init(configuration *cfg);

  ////////////////////////////////////////
  // functions from genericPath
  ////////////////////////////////////////
  virtual vector computeVel(double dt, quaternion *outputFrame = NULL);
  virtual double completion(void);
  virtual void reset(void);
  virtual int getTargetPoint(triple &pos, quaternion &q,
			     triple &targetPos, quaternion &targetQ);
  virtual triple computeCrossTrackError(triple &pos);
  virtual triple computeOrientationError(quaternion &q);
  virtual void getStartPoint(triple &t, quaternion &q) {
    getPoint(0, t, q);
  }
  
  ////////////////////////////////////////
  // new methods for path
  ////////////////////////////////////////
  virtual void getPoint(int i, triple &pos, quaternion &q) {
    pos = waypt[i]; q = orientation[i];
  }

  virtual void modifyEndpointPoseAndPath(triple &pos, quaternion &q,
					 triple &tpos, quaternion &tq) {}
  virtual void modifyVelocityCommand(triple &v, triple &omega) {}
  virtual void computeProjectionMatrix(void);
  virtual triple makeProjection(const triple &displacement);
  virtual triple makeRotationProjection(const triple &displacement);
  virtual void setNumPoints(int n, int useSameTol);
};

class relativePath : public path {
public:
  link *l;
  payload *relPayload;
  const char *relativePayloadLabel;
  triple btoolForce, btoolTorque;
  int computeLinkPath;
  triple momentArm;

  MAKE_COVER_FUNCTIONS(relativePath);
  DECLARE_PARENT_CLASS(path);

  relativePath(void);
  ~relativePath(void);
  
  ////////////////////////////////////////
  // functions from evComponent
  ////////////////////////////////////////
  virtual int readParams(paramParser *p);
  virtual int evInit(evaluator *ev);

  ////////////////////////////////////////
  // functions from path
  ////////////////////////////////////////
  virtual void getPoint(int i, triple &pos, quaternion &q);
  virtual void modifyEndpointPoseAndPath(triple &pos, quaternion &q,
					 triple &tpos, quaternion &tq);
  virtual void modifyVelocityCommand(triple &v, triple &omega);
  virtual int update(int &violated);
};

#endif /* INCpath_h */
