//######################################################################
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
//   $Id: path.h,v 1.15 2003/02/12 19:15:25 xrayjones Exp $
//
// Change history:
//   $Log: path.h,v $
//   Revision 1.15  2003/02/12 19:15:25  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.14  2002/01/29 08:10:15  xrayjones
//   Reorganization
//
//   Revision 1.13  2002/01/29 07:16:23  xrayjones
//   Reorganizing
//
//   Revision 1.12  2002/01/29 06:16:32  xrayjones
//   Reorganizing
//
//   Revision 1.11  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.10  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++*/

/** @name path.h
 * @memo Trajectory classes
 */

#ifdef D2K_INTERNAL
# include <d2kComponent.h>
# include <matrix.h>
#else
# include <darwin2k/d2kComponent.h>
# include <darwin2k/matrix.h>
#endif


//@{

#ifndef INCpath_h
#define INCpath_h

class link;
class mechanism;
class configuration;
class ptrList;
class endPointRec;
class payload;
class paramParser;
class dynoContactor;

#ifdef D2K_INTERNAL
# include <d2kComponent.h>
#else
# include <darwin2k/d2kComponent.h>
#endif

/**
 * A base class for cartesian-space trajectories.
 * <u>File variables</u>
 * <br>
 * <ul>
 * <li> int endPtNum <em>required</em>
 * <li> int pathNum <em>required</em>
 * <li> int verboseLevel = 1;
 * <li> int usePayload = 0;
 * <li> int payloadConnectorID (<em>required</em> if usePayload = 1)
 * <li> int alignPayload (<em>required</em> if usePayload = 1)
 * <li> int payloadLabel (<em>required</em> if usePayload = 1)
 * <li> int payloadConnectorID (<em>required</em> if usePayload = 1)
 * <li> int useAppliedForce = 0;
 * <li> triple toolForce = 0; (only used if useAppliedForce = 1)
 * <li> triple toolTorque = 0; (only used if useAppliedForce = 1)
 * </ul>
 */
class genericPath : public d2kComponent {
protected:
  genericPath(void);

public:
  
  /** the group of paths to which the path belongs.  This is used
   * by the pathEvaluator to group paths together if they should
   * be simultaneously followed by multiple end effectors 
   */
  int pathNum;

  /// the index of the end effector that should follow the path
  int endPtNum;

  /** indicates whether the robot has reached the first point on the
   * the path yet */
  int reachedStart;

  /** indicates whether the robot has reached the last point on the
   * the path yet */
  int reachedEnd;

  /// indicates whether a payload should be moved along the path
  int usePayload;

  /// the payload (if any) being moved along the path
  payload *pl;

  /** indicates whether the end effector should apply a force and
   * and torque as it moves along the path */
  int useAppliedForce;

  /// the force (if useAppliedForce is 1) to apply along the path
  triple toolForce;

  /// the torque (if useAppliedForce is 1) to apply along the path
  triple toolTorque;

  /// a pointer to the end effector (if any) currently following the path
  endPointRec *endPt;      
  triple lastOmega, lastVel;

  /// the label for the payload (if any) to be moved along the path
  const char *payloadLabel;

  /** the ID of the connector on the payload that should be connected
   * to the tool's TCP */
  int payloadConnectorID;

  /** indicates whether the payload's connector should be aligned to the 
   * tool's TCP before attaching it.  */
  int alignPayload;   

  MAKE_ABSTRACT_COVER_FUNCTIONS(genericPath);
  DECLARE_PARENT_CLASS(d2kComponent);

  /// destructor 
  ~genericPath(void);

  //######################################
  // functions from d2kComponent
  //######################################

  virtual int readParams(paramParser *p);
  virtual int simInit(d2kSimulator *ev);
  virtual int cleanup(void) { endPt = NULL; return d2kComponent::cleanup(); }

  //######################################
  // new virtual functions for genericPath
  //######################################
  /// returns the pose of the first point on the path
  virtual void getStartPoint(triple &t, quaternion &q) = 0;

  /** computes a velocity command for the end effector.  If outputFrame
   * is non-NULL, then the velocity will be transformed by it. */
  virtual vector computeVel(double dt, quaternion *outputFrame = NULL) = 0;

  /// resets the path state
  virtual void reset(void);

  /// returns 1 if the end effector has reached the first point on the path
  virtual int atStart(void) {
    return reachedStart;
  }

  /// returns 1 if the end effector has reached the last point on the path
  virtual int done(void) {
    return reachedEnd;
  }

  /** returns a number between 0 and 1 indicating the fraction of the
   * the path that has been completed */
  virtual double completion(void) { return 1.0; }

  /// returns the current cross-track error of the given position
  virtual triple computeCrossTrackError(triple &pos) = 0;

  /// returns the current orientation error of the given orientation
  virtual triple computeOrientationError(quaternion &q) = 0;
};

/** cartesian-space velocities that are fixed in space.  The path
 * is represented as a series of waypoints, each of which consists
 * of a world-space position and orientation.  The path will generate
 * cartesian-space velocity commands that sequentially move the end effector 
 * towards each waypoint.  Once the effector is with a certain distance
 * of a waypoint (determined by the tol member), the next waypoint is
 * pursued.  Waypoints can either be stopped at or moved through, depending
 * on whether stopAtPoint[i] is 0 or 1. 
 * <p>
 * Cartesian-space
 * PID control is used to compute angular and linear acceleration
 * commands that follow a trapezoidal velocity profile.  The PID gains
 * are computed internally from maxVel, maxAcc, maxOmega, and maxOmegaDot;
 * these can be read from a p-file, or can be specified by task parameters.
 * When performing synthesis, it is best to include these four values
 * as task parameters, since they have a significant impact on robot
 * performance.
 * <p>
 * <u>File variables</u>
 * <br>
 * <ul>
 * <li> int np <em>required</em>
 * <li> double vel = 1;
 * <li> double maxAcc = 20;
 * <li> double omega = pi/2;
 * <li> double maxOmegaDot = pi;
 * <li> int useSameTol = 1;
 * <li> double tol = 0.002;  (only read if useSameTol is 1)
 * <li> double vTol = 0.001; (only read if useSameTol is 1)
 * <li> double angleTol = pi/20; (only read if useSameTol is 1)
 * <li> int readPath = 1;
 * <li> char pathFilename[] (<em>required</em> read if readPath is 1)
 * </ul>
 * If readPath is 1, then pathFilename should specify a relative or
 * absolute path (in the filesystem sense) to a path file.  The
 * path file contains np waypoint records, each in the following
 * format:<ul>
 * <li>0 or 1 indicating whether the point should be stopped at
 * <li>3 floats for the waypoint location
 * <li>4 floats for the waypoint orientation
 * <li>if useSameTol is 0, then 3 floats for tol, vTol, and angleTol,
 * respectively.
 * <p>
 * Also see <a href="genericPath.html">genericPath</a> documentation for
 * other variables.
 */
class path : public genericPath {
public:

  MAKE_COVER_FUNCTIONS(path);
  DECLARE_PARENT_CLASS(genericPath);

  /// number of points in the path
  int np;

  /// the most recently-reached point on the path
  int currentPt;

  /// the point that the end effector is currently headed towards
  int targetPt;

  int numTranslationsIgnored;
  int numRotationsIgnored;
  double KImultiplier;

  /// distance to target point	
  double targetDist;         

  double kv, kp, ki;         
  double pdThresh;           // distance at which to start PID control
  double qkv, qkp, qki;      // pid stiffness for orientation
  double qpdThresh;          // angle at which to start PID control
  triple ep;                 // position error vector
  
  /// use same tolerances for each point?
  int useSameTol;             

  /** the position tolerance for each waypoint.  If useSameTol is 1,
   * then tol points to a single double, which is used as the tolerance
   * for all waypoints.  If useSameTol is 0, then tol points to an
   * array of np doubles specifying tolerances for each waypoint. */
  double *tol;                

  /** the velocity tolerance for each waypoint.  If a point should
   * be stopped at, then vtol determines how slowly the end effector
   * should be moving to be considered motionless.  If useSameTol is 1,
   * then vTol points to a single double, which is used as the tolerance
   * for all waypoints.  If useSameTol is 0, then vTol points to an
   * array of np doubles specifying tolerances for each waypoint. */
  double *vTol;               

  /** the angular tolerance for each waypoint.  If useSameTol is 1,
   * then tol points to a single double, which is used as the tolerance
   * for all waypoints.  If useSameTol is 0, then tol points to an
   * array of np doubles specifying tolerances for each waypoint. */
  double *angleTol;        

  /// desired linear velocity
  double vel;                

  /// desired angular velocity
  double omega;              

  
  /// maximum linear acceleration 
  double maxAcc;  

  /// maximum angular acceleration 
  double maxOmegaDot;  

  triple ignoreTranslation[3];
  triple ignoreRotation[3];

  /// an array of waypoint positions
  triple *waypt;

  /// an array of waypont orientations
  quaternion *orientation;

  /** an array indicating whether the end effector should stop at
   * each waypoint (i.e. decelerate to zero velocity) or move through
   * without decelerating.  vTol determines how slowly the effector must
   * be moving to be considered stopped. 
   */
  int *stopAtPoint;

  matrix *P;                 // projection matrix for removing unwanted
                             // motions (composed from Pt and Pr)
  matrix *Pt;                // projection matrix for removing unwanted
                             // translations
  matrix *Pr;                // projection matrix for removing unwanted
                             // rotations
  path(void);
  ~path(void);

  //######################################
  // functions from d2kComponent
  //######################################

  virtual int readParams(paramParser *p);
  /** sets path-specific variables from a list of task parameters.
   * The variables used by this function are:<ul>
   * <li>vel
   * <li>omega
   * <li>maxOmegaDot
   * <li>maxAcc
   * </ul>  See the member documentation for more information on these
   * variables.  It is highly recommended that you included these
   * variables as task parameters when doing synthesis, since they 
   * have a significant impact on the robot's ability to accurately
   * follow the path 
   */
  virtual int setVariables(const ptrList *taskParams);
  virtual int init(ptrList *cfgs);

  //######################################
  // functions from genericPath
  //######################################
  virtual vector computeVel(double dt, quaternion *outputFrame = NULL);
  virtual double completion(void);
  virtual void reset(void);

  /** returns the target position and orientation given an end effector
   * pose 
   */
  virtual int getTargetPoint(const triple &pos, const quaternion &q,
			     triple &targetPos, quaternion &targetQ);
  virtual triple computeCrossTrackError(triple &pos);
  virtual triple computeOrientationError(quaternion &q);
  virtual void getStartPoint(triple &t, quaternion &q) {
    getPoint(0, t, q);
  }
  
  //######################################
  // new methods for path
  //######################################

  /// returns the world-space pose of the i'th waypoint
  virtual void getPoint(int i, triple &pos, quaternion &q) {
    pos = waypt[i]; q = orientation[i];
  }

  /** a hook to allow derived classes to modify the pose 
   * of the point returned by getPoint */
  virtual void modifyEndpointPoseAndPath(triple &pos, quaternion &q,
					 triple &tpos, quaternion &tq) {}

  /** a hook to allow derived classes to modify the velocity command 
   * computed by computeVel() */
  virtual void modifyVelocityCommand(triple &v, triple &omega) {}
  virtual void computeProjectionMatrix(void);
  virtual triple makeProjection(const triple &displacement);
  virtual triple makeRotationProjection(const triple &displacement);

  /** resizes the arrays for storing path information.  NOTE: this
   * does not preserve existing path data. */
  virtual void setNumPoints(int n, int useSameTol);
};


/** a class for paths that are defined relative to a link rather than
 * in world coordinates.  The link can either be part of a robot
 * or a payload. 
 * <p>
 * <u>File variables</u>
 * <br>
 * <ul>
 * <li> char relativePayloadLabel[] - (optional) Specifies the label
 * of the payload which the path is relative to.  If this is not
 * supplied, then it is assumed that the d2kSimulator or another d2kComponent
 * will properly set l. 
 * <li> int computeLinkPath = 0(optional)
 * </ul>
 * Also see <a href="genericPath.html">genericPath</a> documentation for
 * other variables.
   * See the member documentation for more information on these variables.
   */
class relativePath : public path {
public:
  /// the link whose coordinates the path is defined in
  link *l;

  /** the payload (if any) whose coordiates the path is defined in.  l is 
   * set to relPayload->l when relPayload is non-NULL. */
  payload *relPayload;

  /// the label of the payload (if any) to use for relPayload
  const char *relativePayloadLabel;

  /// body-space force to apply along the path, if useApplidForce is 1
  triple btoolForce;

  /// body-space torque to apply along the path, if useApplidForce is 1
  triple btoolTorque;

  /** if 1, indicates that the velocity commands generated by computeVel
   * should be modified so that l's COM follows a straight-line 
   * trajectory.  Defaults to 0. */
  int computeLinkPath;
  triple momentArm;

  MAKE_COVER_FUNCTIONS(relativePath);
  DECLARE_PARENT_CLASS(path);

  /// constructor
  relativePath(void);
  
  /// destructor
  ~relativePath(void);
  
  //######################################
  // functions from d2kComponent
  //######################################

  virtual int readParams(paramParser *p);
  virtual int simInit(d2kSimulator *ev);

  //######################################
  // functions from path
  //######################################
  virtual void getPoint(int i, triple &pos, quaternion &q);
  virtual void modifyEndpointPoseAndPath(triple &pos, quaternion &q,
					 triple &tpos, quaternion &tq);
  virtual void modifyVelocityCommand(triple &v, triple &omega);
  virtual int update(int &violated);
};

/// associates p with the indicated end effector
int setToolPath(configuration *cfg, int toolIndex, genericPath *p);

/// associates p with the indicated end effector
int setToolPath(configuration *cfg, endPointRec *pt, genericPath *p);

//@}

#endif /* INCpath_h */

