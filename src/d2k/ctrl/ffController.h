#ifndef INCffController_h
#define INCffController_h

#include <sriController.h>

class ffController : public sriController {
public:
  matrix Mcc, Mbc, Mcb, Mbb;
  matrix MbbInv;
  matrix Jc;
  vector tc, tb, ac, ab, kc, kb;
  vector vc;
  int baseSize, chainSize;
  int *unusedRows;

  baseModule *base;

  // constructor
  MAKE_COVER_FUNCTIONS(ffController);
  DECLARE_PARENT_CLASS(sriController);

  ffController(void);
  ~ffController(void);

  // inherited from evComponent
  virtual int init(configuration *cfg);
  virtual int cleanup(void);
  virtual int readParams(paramParser *parser);

  // inherited from sriController
  virtual int computeTorqueCommand(configuration *cfg, double dt);
  virtual int computeAccelerationCommand(configuration *cfg, double dt);
  virtual int madeProgress(double currentTime);

  // other stuff
  void computeChainJacobian(void);
  void extractMassMatrixBlocks(void);
};


#endif /* INCffController_h */
