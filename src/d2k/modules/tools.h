#ifndef INCtools_h
#define INCtools_h

class simpleTool : public toolModule {
public:
  MAKE_COVER_FUNCTIONS(simpleTool);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

class palletFork : public toolModule {
public:
  MAKE_COVER_FUNCTIONS(palletFork)
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

#endif /* INCtools_h */
