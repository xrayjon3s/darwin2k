vector path::computeVel(double vel, double omega, double dt) {
  triple qdisp(0, 0, 0), disp;
  quaternion q;
  triple pos;
  int i;

  vector dx(6);

  pos = endPt->xworld;
  q = endPt->qworld;
  //endPt->tool->getWorldCoords(pos, q);

  getClosestPoint(pos);
  getTargetPoint(pos, q);

  lastTarget = targetPt;

  disp = waypt[targetPt] - pos;

  if (vel > 0) {
    if (targetPt < np-1 && !stopAtPoint[targetPt]) {
      // still have more targets to go to, so use max velocity.
      disp = vel*normalize(disp);
    } else {
      // go at full speed until within a distance of ld from the waypoint.
      double dist = abs(makeProjection(disp));
      if (dist - vel*dt > ld || dist/dt > vel) {
        disp = vel*normalize(disp);
      }
      else {
        if (targetPt == np-1) reachedEndPt = 1;
        disp /= dt;
      }
    }
  }

  qdisp = computeOmega(q, orientation[targetPt], dt);

  double temp = abs(qdisp);
  if (temp > omega) {
    qdisp = omega*qdisp/temp;
  }

  for (i = 0; i < 3; i++) {
    dx(i) = disp(i);
    dx(i+3) = qdisp(i);
  }

  return dx;
}
