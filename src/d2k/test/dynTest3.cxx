#include <time.h>
#include <configuration.h>
#include <parseCfg.h>
#include <path.h>
#include <visPath.h>
#include <simControl.h>
#include <matrixAux.h>




double __dcis;

char *cfgStr[] = {
  "(elbowJoint ((var 0.1 1 3 7)"
               "(var 0.1 1 3 7)"
               "(var 0.0 0.5 3 7))"
               "((var 1 (1 0 left (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 1 3 7)"
               "(var 0.1 1 3 7)"
               "(var 0.0 0.5 3 7))"
               "nil)",
  NULL
};



void main(int argc, char *argv[]) {
  serialChain *c;
  BodySystem bs;
  double thetadot[2], thetadotdot[2];
  triple baseAcc(0, 0, 0);


  configuration *cfg = parseConfigurationStrings(cfgStr);
  cfg->init(bs);

  cfg->mech->root->setOriginPose(quaternion(0), triple(0, 0, 0));

  cfg->allocateCommands();
  
  c = cfg->getChain(0);
  c->getJoint(1)->val = M_PI/2.0;
  cfg->mech->setPoseFromJoints();

  c->allocateCommands();
  (*c->cmds)(0) = 1;
  (*c->acc)(0) = 0;

  (*c->cmds)(1) = 0;
  (*c->acc)(1) = 0;


  cfg->computeTorques();
}
