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
//   $Id: genTest2.cxx,v 1.3 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: genTest2.cxx,v $
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <genOps.h>
#include <moduleDB.h>
#include <parseCfg.h>
#include <synIvDisp.h>

extern int numModuleTypes;

char *cfgStr1[] = {
"(mechanumBase ((var 2.000000 4.500000 3 7)"
"(var 1.000000 2.500000 4 15)"
"(const 0.700000 2.000000 3 0)"
"(var 0.100000 0.900000 4 0)"
"(const 0.200000 0.900000 3 7))"
" ((var 0 (1 0 left (var 0.000000 270.000000 2 0)))))",
"(elbowJoint ((const 0.100000 0.800000 3 3)"
"(const 0.100000 0.800000 3 3)"
"(const 0.100000 0.750000 4 1))"
" ((var 1 (2 1 left (var 0.000000 270.000000 2 2)))))",
"(prismaticBeam3 ((var 1.000000 4.000000 4 2)"
"(const 0.100000 0.800000 3 3))"
" ((var 0 (3 1 left (var 0.000000 270.000000 2 0)))))",
"(elbowJoint ((const 0.100000 0.800000 3 3)"
"(const 0.100000 0.800000 3 3)"
"(const 0.100000 0.750000 4 1))"
" ((var 0 (4 0 left (var 0.000000 270.000000 2 0)))))",
"(palletFork () ())",	
  NULL,
};

void main(int argc, char *argv[]) {
  int whichCase;
  BodySystem *bs;

  configuration *cfg1 = parseConfigurationStrings(cfgStr1);
  permutationOp po;
  
  ptrList parents, offspring;

  parents.addPtr(cfg1);
  po.apply(&parents, &offspring);

  if (offspring.n) {
    configuration *cfg2 = (configuration *)(offspring.list[0]);
    writeCfg(cfg2, stdout);
  }
}
