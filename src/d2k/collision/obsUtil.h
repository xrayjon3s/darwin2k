#ifndef INCobsUtil_h
#define INCobsUtil_h

class triple;
class polyhedronObstacle;

polyhedronObstacle *makeBoxObstacle(const triple &min, const triple &max);
polyhedronObstacle *makeGroundPlane(double x1, double y1, double x2,
				    double y2, double z);

#endif /* INCobsUtil_h */
