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
//////////////////////////////////////////////////////////////////////

#ifndef INCffController_h
#define INCffController_h

#ifdef D2K_INTERNAL
# include <sriController.h>
#else
# include <darwin2k/sriController.h>
#endif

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
  virtual int computeTorqueCommand(configuration *cfg, double currentTime,
				   double dt);
  virtual int computeAccelerationCommand(configuration *cfg, 
					 double currentTime, double dt);
  virtual int madeProgress(double currentTime);

  // other stuff
  void computeChainJacobian(void);
  void extractMassMatrixBlocks(void);
};


#endif /* INCffController_h */
