#ifndef INCwalkerModules_h
#define INCwalkerModules_h

#include <configuration.h>

class walkerGripper : public toolModule {
public:
  double gripDiameter;
  double wristDiameter;
  double wristLength;
  double gripperWidth;
  double gripperThickness;

  MAKE_COVER_FUNCTIONS(walkerGripper);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};


#endif /* INCwalkerModules_h */

