#ifndef INCapTypes_h
#define INCapTypes_h

class module;
class baseModule;

class antennaChassis : public offroadChassis {
public:
  enum chassisType { conventional = 0, nomad = 1, rockerBogie = 2};
  chassisType whichType;
  MAKE_COVER_FUNCTIONS(antennaChassis);

  virtual int numParams(void) const { return 3; }
  virtual int createGeometry(handedness which);
};

#endif /* INCapTypes_h */
