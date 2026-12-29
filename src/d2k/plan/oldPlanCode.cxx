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
//   $Id: oldPlanCode.cxx,v 1.3 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: oldPlanCode.cxx,v $
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

static double lastTime;

vector computeAcceleration(triple &pos, triple &vel, quaternion &q,
                           triple &omega, double dt);
vector computeVelocity(triple &pos, triple &vel, quaternion &q, triple &omega,
                       int &currentPt, int &targetPt, double dt);

// assumes that vo and jointVo have been computed before calling
vector computeK(BodySystem *bs, mechanism *mech, double dt, int nsteps,
                vector &forces, RigidBody *rb, triple bp, vector &arest,
                vector &vo, vector &jointArest, vector &jointVo,
                vector &jointInvMass, int whichJoint) {
  int i;
  triple v;
  vector k(6);
  double t;
  joint *jt;

  // cout << "<" << whichJoint << ">\n" << flush;
  for (i = 0; i < mech->joints->n; i++) {
    jt = mech->getJoint(i);
    if (jt->actuation == joint::FORCE) {
      // if a joint isn't being force-controlled, then leave it alone
      jt->setForceCmd(forces(i));
    }
  }

  t = 0;
  for (i = 0; i < nsteps; i++) {
    t += bs->step_forward(dt);
  }

  v = rb->Tdot(bp);

  if (whichJoint == -1) {
    arest(0) = v(0);
    arest(1) = v(1);
    arest(2) = v(2);
    arest(3) = rb->omega(0);
    arest(4) = rb->omega(1);
    arest(5) = rb->omega(2);
    arest = (arest - vo) / t;

    for (i = 0; i < mech->joints->n; i++) {
      jointArest(i) = (mech->getJoint(i)->dval - jointVo(i)) / t;
    }
    // cout << "arest: " << arest << "\n";
    return arest;
  } else {
    for (i = 0; i < 3; i++) {
      k(i) = ((v(i) - vo(i)) / t - arest(i)) / forces(whichJoint);
      k(i + 3) =
          ((rb->omega(i) - vo(i + 3)) / t - arest(i + 3)) / forces(whichJoint);
    }
    // cout << "v(" << whichJoint << "): " << v << "\n";
    jointInvMass(whichJoint) =
        ((mech->getJoint(whichJoint)->dval - jointVo(whichJoint)) / t -
         jointArest(whichJoint)) /
        forces(whichJoint);
  }

  return k;
}

vector computeForces(BodySystem *bs, mechanism *mech, double dt, int nsteps,
                     double defaultForce, double minForce, double maxForce,
                     RigidBody *rb, triple bp, vector &v, matrix **K,
                     vector &jointArest, stateRestoreFunc *restoreFunc,
                     void *restoreData, vector *fixedForces,
                     int *useFixedForce) {
  vector arest(6), k(6), vd(6), forces(mech->joints->n), vo(6);
  vector jointVo(mech->joints->n), jointInvMass(mech->joints->n);

  triple temp;
  int i, j, l;
  int numFixedForces = 0;

  // cout << "acc: " << v << "\n" << flush;

  if (!*K) {
    if (mech->joints->n <= 6)
      *K = new matrix(6, mech->joints->n);
    else
      *K = new matrix(mech->joints->n, mech->joints->n);
  }

  for (i = 0; i < mech->joints->n; i++) {
    if (useFixedForce && useFixedForce[i]) {
      forces(i) = (*fixedForces)(i);
      numFixedForces++;
    } else
      forces(i) = 0;
    jointVo(i) = mech->getJoint(i)->dval;
  }

  temp = rb->Tdot(bp);
  for (i = 0; i < 3; i++) {
    vo(i) = temp(i);
    vo(i + 3) = rb->omega(i);
  }

  arest = computeK(bs, mech, dt, nsteps, forces, rb, bp, arest, vo, jointArest,
                   jointVo, jointInvMass, -1);
  (*restoreFunc)(restoreData);

  for (i = 0; i < mech->joints->n; i++) {
    if (useFixedForce && useFixedForce[i]) continue;

    forces(i) = mech->getJoint(i)->act->fa;
    if (forces(i) < minForce)
      forces(i) = defaultForce;
    else if (forces(i) > maxForce)
      forces(i) = maxForce;

    k = computeK(bs, mech, dt, nsteps, forces, rb, bp, arest, vo, jointArest,
                 jointVo, jointInvMass, i);

    forces(i) = 0;

    // cout << " " << i << " k: " << k << "\n";
    (*restoreFunc)(restoreData);
    for (j = 0; j < 6; j++) {
      (**K)(j, i) = k(j);
    }
    for (; j < mech->joints->n; j++) {
      (**K)(j, i) = 0.0;
    }
  }

  // cout << "K: " << **K << "\n";

  vd = v - arest;

#if 0
  for (i = 0; i < 3; i++) {
    vd(i+3) -= vo(i+3)/(dt*nsteps);
  }
#endif

  // NOTE: For this to work with some joints having computeNewForce[] = 0,
  // a new matrix & force vector need to be created which only contain
  // the unset force variables.

  int rank;
  matrix *m;

  if (numFixedForces > 0) {
    int freeJoints = mech->joints->n - numFixedForces;
    vector freeForces(freeJoints);
    matrix *freeK;  // I AM 3733T!!! give me warezzzz!!!!

    if (freeJoints <= 6) {
      freeK = new matrix(6, freeJoints);
    } else
      freeK = new matrix(freeJoints, freeJoints);

    for (i = j = 0; i < mech->joints->n; i++) {
      if (useFixedForce[i]) continue;
      for (l = 0; l < freeK->nrows(); l++) {
        (*freeK)(l, j) = (**K)(l, i);
      }
      // cout << j << ' ';
      j++;
    }
    // cout << '\n';

    // cout << "free joints: " << freeJoints;
    // cout << "\nfreeK:\n" << *freeK << flush;

    m = doSVD(*freeK, freeForces, vd, rank);

    for (i = j = 0; i < mech->joints->n; i++) {
      if (useFixedForce[i]) continue;
      forces(i) = freeForces(j++);
    }

    // cout << "freeForces: " << freeForces << "\nforces: " << forces << "\n";

    delete freeK;

  } else {
    m = doSVD(**K, forces, vd, rank);
  }

  if (m) delete m;
  return forces;
}

// joint variables needed by this function
//   vold = joint velocities before last time step
//   prevDt = duration of last time step
//   arest = joint accelerations from prev. feedfwd with zero joint forces
// joint variables computed by this function
//   c = inverse mass for each joint
void getJointState(mechanism *mech, vector &vold, vector &arest, vector &c,
                   double prevDt, double minForce) {
  int i;
  double force;
  vector v(mech->joints->n);
  vector acc(mech->joints->n);

  for (i = 0; i < mech->joints->n; i++) {
    v(i) = mech->getJoint(i)->dval;
    acc(i) = (v(i) - vold(i)) / prevDt;

    force = mech->getJoint(i)->act->fa;
    if (fabs(force) < minForce)
      c(i) = 0.0;
    else
      c(i) = (acc(i) - arest(i)) / force;
  }
  // cout << "getJointState:\n  v: " << v << "\nacc: " << acc << "\nc: "
  //<< c << "\n" << flush;
}

double computeC(BodySystem *bs, mechanism *mech, double dt, int nsteps,
                double force, vector &arest, vector &vo, int joint) {
  int i;
  double t, c;

  // save initial joint velocities & set force commands to zero
  for (i = 0; i < mech->joints->n; i++) {
    if (joint == -1) vo(i) = mech->getJoint(i)->dval;
    if (i == joint)
      mech->getJoint(i)->setForceCmd(force);
    else
      mech->getJoint(i)->setForceCmd(0);
  }

  // step forward
  t = 0;
  for (i = 0; i < nsteps; i++) {
    t += bs->step_forward(dt);
  }

  lastTime = t;

  if (joint == -1) {
    // calculate zero-force accelerations
    for (i = 0; i < mech->joints->n; i++) {
      arest(i) = (mech->getJoint(i)->dval - vo(i)) / t;
    }
  } else {
    c = ((mech->getJoint(i)->dval - vo(i)) / t - arest(i)) / force;
    // cout << "c(" << joint << ") = " << c << "\n" << flush;
  }

  return c;
}

// joint variables needed by this function
//   vd = desired tip velocity
//   vold = velocity before previous time step
// joint variables computed by this function
//   arest = joint accelerations for feedfwd with zero joint forces
//   vold = current joint velocities
vector computeForcesJacobian(BodySystem *bs, mechanism *mech, double dt,
                             int nsteps, double defaultForce, double minForce,
                             double maxForce, vector &vd, vector &vold,
                             vector &arest, vector &c, matrix *jacobian,
                             stateRestoreFunc *restoreFunc, void *restoreData) {
  int i;
  vector vo(mech->joints->n), v(mech->joints->n);
  vector invMass(mech->joints->n);
  vector force(mech->joints->n);

  computeC(bs, mech, dt, nsteps, 0, arest, vold, -1);
  (*restoreFunc)(restoreData);

  // compute joint velocities required for endpoint velocity
  int rank;
  matrix *m = doSVD(*jacobian, v, vd, rank);
  if (m) delete m;

  // compute joint forces
  for (i = 0; i < mech->joints->n; i++) {
    if (1 || c(i) == 0.0) {
      // cout << "***feedforwarding joint " << i << "***\n";
      double useForce = mech->getJoint(i)->act->fa;
      if (useForce < minForce)
        useForce = defaultForce;
      else if (useForce > maxForce)
        useForce = maxForce;
      c(i) = computeC(bs, mech, dt, nsteps, useForce, arest, vold, i);
      (*restoreFunc)(restoreData);
    }
    force(i) = ((v(i) - vold(i)) / (lastTime)-arest(i)) / c(i);
  }

  // cout << "vd: " << vd << "\narest: " << arest << "\nc: " << c
  //<< "\nforce: " << force << "\nv: " << v
  //<< "\nvold: " << vold << "\n";

  return force;
}

vector computePotentialAcc(triple &goalPt, triple &currentPt, triple &vel,
                           quaternion &goalQ, quaternion &currentQ,
                           triple &omega, double ks, double kd, double qks,
                           double qkd, double maxV, double maxOmega,
                           double dt) {
  vector acc(6);

  triple a, newVel, disp = goalPt - currentPt;
  triple omegaDot, newOmega, qdisp;

  cout << "<potential>\n";
  a = ks * disp - kd * vel;
  newVel = a * dt + vel;
  if (abs(newVel) > maxV) {
    newVel = maxV * normalize(newVel);
    a = (newVel - vel) / dt;
  }

  qdisp = computeOmega(currentQ, goalQ, 1);
  cout << "qdisp: " << qdisp << "\n";
  omegaDot = qks * qdisp - qkd * omega;
  newOmega = omegaDot * dt + omega;
  if (abs(newOmega) > maxOmega) {
    newOmega = maxOmega * normalize(newOmega);
    omegaDot = (newOmega - omega) / dt;
  }

  for (int i = 0; i < 3; i++) {
    acc(i) = a(i);
    acc(i + 3) = omegaDot(i);
  }

  return acc;
}

// find an acceleration vector with magnitude mag which
// when added to v will cause a resultant velocity vector moving towards the
// target point
triple findAccelerationVector(double mag, triple dir, triple v) {
  double l0, l1, dirDotV, discriminant;

  cout << "dir: " << dir << "\nv: " << v << "\nmag: " << mag << "\n";
  dirDotV = dir * v;
  discriminant = sq(dirDotV) - 4 * (v * v - mag);
  cout << "dirDotV: "
       << "\ndiscriminant: " << discriminant << "\n";
  if (discriminant < 0) {
    // can't find an acceleration vector which will cause a velocity
    // aligned with dir, so just accelerate perpendicularly towards dir
    v -= dirDotV * dir;         // subtract component of V along dir
    return normalize(v) * mag;  // make |remainder| = mag
  } else {
    discriminant = sqrt(discriminant);
    l0 = 2 * dirDotV + discriminant;
    l1 = 2 * dirDotV - discriminant;
    cout << "roots: " << l0 << " " << l1 << "\n";
    if (l0 > l1) return l0 * dir;
    return l1 * dir;
  }
}

vector path::computeAcceleration(triple &pos, triple &vel, quaternion &q,
                                 triple &omega, double dt) {
  vector acc(6);
  triple disp, qdisp, omegaDot, newOmega;

  if (np < 1) {
    acc *= 0;
    return acc;
  }

  getClosestPoint(pos);
  getTargetPoint(pos, q);

  printf("path: %d -> %d\n", currentPt, targetPt);
  fflush(stdout);

  disp = waypt[targetPt] - pos;
  // cout << "disp: " << disp << "\n";
  if (useMaxV && (targetPt != np - 1 || abs(disp) > maxVThresh)) {
    disp = (normalize(disp) * maxVelocity - vel) / dt;
    cout << "acc: " << disp << " " << abs(disp) << "\n";

    if (abs(disp) > maxAcc) {
      disp = findAccelerationVector(maxAcc * dt, normalize(disp), vel) / dt;
      cout << "findAcceleration: " << disp << " " << abs(disp) << "\n";
    }

    qdisp = computeOmega(q, orientation[targetPt], 1);
    cout << "qdisp: " << qdisp << "\n";
    cout << "omega: " << omega << "\n";

#if 0
    omegaDot = qks*qdisp - qkd*omega;
#else
    omegaDot = (qdisp - omega) / dt;
#endif
    omegaDot = -omega / dt;
    newOmega = omegaDot * dt + omega;
    if (abs(newOmega) > maxOmega) {
      newOmega = maxOmega * normalize(newOmega);
      omegaDot = (newOmega - omega) / dt;
    }

    cout << "omegaDot: " << omegaDot;
    for (int i = 0; i < 3; i++) {
      acc(i) = disp(i);
      acc(i + 3) = omegaDot(i);
    }
  } else {
    return computePotentialAcc(waypt[targetPt], pos, vel, orientation[targetPt],
                               q, omega, ks, kd, qks, qkd, maxVelocity,
                               maxOmega, dt);
  }
  cout << "acc: " << acc << "\n";
  return acc;
}

vector path::computeVelocity(triple &pos, triple &vel, quaternion &q,
                             triple &omega, int &currentPt, int &targetPt,
                             double dt) {
  vector v(6);
  int i;

  for (i = 0; i < 3; i++) {
    v(i) = vel(i);
    v(i + 3) = 0;
  }
  return v +
         dt * computeAcceleration(pos, vel, q, omega, currentPt, targetPt, dt);
}

vector path::computeInitialVel(double vel, double omega, double dt) {
  triple qdisp, disp;
  int i;
  double mag;
  quaternion q;
  triple pos;

  vector dx(6);

  pos = endPt->xworld;
  q = endPt->qworld;
  // endPt->tool->getWorldCoords(pos, q);

  /*
  disp = makeProjection(waypt[0] - pos);
  qdisp = makeRotationProjection(computeOmega(q, orientation[0], 1));
  */
  disp = waypt[0] - pos;
  qdisp = computeOmega(q, orientation[0], 1);

  mag = abs(disp);
  if (vel > 0 && mag > vel / 10.0 && mag < vel) disp *= vel / mag;

  if (abs(makeProjection(disp)) <= ld &&
      abs(makeRotationProjection(qdisp)) <= angleTol)
    reachedFirstPt = 1;

  qdisp /= dt;
  double omegaP = abs(makeRotationProjection(qdisp));

  if (omegaP > omega) {
    qdisp *= omega / omegaP;
  }

  for (i = 0; i < 3; i++) {
    dx(i) = disp(i);
    dx(i + 3) = qdisp(i);
  }

  return dx;
}

double thresh = 0.05;
double kv = (-2 * vel + 2 * sqrt(vel * vel + 2 * pathAcc * thresh)) / thresh;
double kp = kv * kv / 4;
#define VERBOSE
#ifdef VERBOSE
printf("time: %g\n", simTime);
printf("  dist: %g\n", dist);
#endif
if (dist > thresh + vel * dt) {
  disp = vel * normalize(disp);
#ifdef VERBOSE
  printf("  thresh1: %g\n", thresh + vel * dt);
#endif
} else if (dist > thresh) {
  double t = dt - (dist - thresh) / vel;
  disp = (vel - pathAcc * t) * normalize(disp);
#ifdef VERBOSE
  printf("  thresh2: %g\n", thresh);
  printf("  t = %g\n", t);
  printf("  vel = %g\n", vel - pathAcc * t);
#endif
} else {
  if (targetPt == np - 1) reachedEndPt = 1;
  disp = vel - kv * vel - kp * disp;
#ifdef VERBOSE
  printf("  thresh3: %g\n", 2 * pathAcc * dist);
#endif
}
