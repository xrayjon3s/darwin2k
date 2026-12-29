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
//   $Id: ffController.h,v 1.13 2003/02/12 19:15:25 xrayjones Exp $
//
// Change history:
//   $Log: ffController.h,v $
//   Revision 1.13  2003/02/12 19:15:25  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.12  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.11  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/*MAKEDOC++*/

#ifndef INCffController_h
#define INCffController_h

#ifdef D2K_INTERNAL
#include <sriController.h>
#include <configuration.h>
#else
#include <darwin2k/sriController.h>
#include <darwin2k/configuration.h>
#endif

/** an SRI-based controller for robots with free-flying, unactuated
 * bases.  This controller is similar to the sriController, but
 * uses the robot's dynamic equations to compute joint torque commands that
 * will cause the desired end effector motions even when the robot's base
 * is passively.  The interface for the ffController is identical to that of
 * the sriController; no class-specific variables are read from p-files or
 * task parameters.
 * <u>File variables</u></br>
 * See <a href="sriController.html">sriController</a> class.
 */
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

  // inherited from d2kComponent
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int cleanup(void);
  virtual int readParams(paramParser *parser);

  // inherited from sriController
  virtual int computeTorqueCommand(double currentTime, int &computedAcc);
  virtual int computeAccelerationCommand(double currentTime);
  virtual int madeProgress(double currentTime);

  // other stuff
  void computeChainJacobian(void);
  void extractMassMatrixBlocks(void);
};

#endif /* INCffController_h */
