#ifndef INCantennaPath_h
#define INCantennaPath_h

#include <path.h>

class antennaPath : public path {
public:
  matrix Pj, J, JtJinv;

  antennaPath(int np) : path(np) {}

  virtual vector computeVel(double dt); 
  triple computeRotation(triple &z1, triple &z2);
  triple computeRotation(quaternion &q, quaternion &qd);
};




#endif /* INCantennaPath_h */
