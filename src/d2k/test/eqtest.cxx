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

#include <time.h>
#include <stdlib.h>
#include <configuration.h>
#include <parseCfg.h>
#include <path.h>
#include <visPath.h>
#include <simControl.h>
#include <matrixAux.h>
#include <metric.h>
#include <pathEvaluator.h>



double displayDt;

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

char *cfgStr3[] = {
  "(mechanumBase ((var 1.5 7 4 6)"
                   "(var 1   4 4 6)"
                   "(var 0.7 2 3 1)"
                   "(var 0.1 0.9 3 0)"
                   "(var 0.2 0.9 3 6))"
		   "((var 0 (1 0 left (var 0.0 270.0 2 0)))))",
  "(squarePrism ((var 0.1 0.8 3 3)"
                "(var 0.1 1 3 7))"
               "((var 1 (2 0 left (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 3)"
               "(var 0.1 0.8 3 3)"
	       "(var 0.0 0.75 4 5))"
              "((var 1 (3 0 right (var 0.0 270.0 2 0)))))",
  "(prismaticBeam3 ((var 1 4 4 11)"
                   "(var 0.1 0.8 3 3))"
                  "((var 1 (4 0 right (var 0.0 270.0 2 2)))))",
  "(elbowJoint ((var 0.1 0.8 3 3)"
               "(var 0.1 0.8 3 3)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (5 0 right (var 0.0 270.0 2 0)))))",
  "(palletFork () ())",
  NULL
  };

char *cfgStr2[] = {
  "(mechanumBase ((var 2.000000 4.500000 3 7)"
                 "(var 1.000000 2.500000 4 15)"
                 "(const 0.700000 2.000000 3 0)"
                 "(var 0.100000 0.900000 4 4)"
                 "(const 0.200000 0.900000 3 6))"
                "((var 0 (1 0 left (var 0.000000 270.000000 2 2)))))",
  "(elbowJoint ((const 0.100000 0.800000 3 2)"
               "(const 0.100000 0.800000 3 2)"
                "(const 0.100000 0.750000 4 1))"
               "((var 1 (2 0 left (var 0.000000 270.000000 2 0)))))",
  "(prismaticBeam3 ((var 1.000000 4.000000 4 5)"
                   "(const 0.100000 0.800000 3 2))"
                   "((var 1 (3 1 left (var 0.000000 270.000000 2 1)))))",
  "(squarePrism ((const 0.100000 0.800000 3 2)"
                "(var 0.100000 1.000000 3 0))"
               "((var 0 (4 0 left (var 0.000000 270.000000 2 1)))))",
  "(elbowJoint ((const 0.100000 0.800000 3 2)"
               "(const 0.100000 0.800000 3 2)"
               "(const 0.100000 0.750000 4 1))"
              "((var 1 (5 0 left (var 0.000000 270.000000 2 2)))))",
  "(palletFork () ())",
  NULL
};

#define NPTS 30

void main(int argc, char *argv[]) {
  configuration *cfg1 = parseConfigurationStrings(cfgStr1);
  configuration *otherCfg1 = new configuration(*cfg1);

  configuration *cfg2 = parseConfigurationStrings(cfgStr2);
  configuration *otherCfg2 = new configuration(*cfg2);

  configuration *cfg3 = parseConfigurationStrings(cfgStr3);
  configuration *otherCfg3 = new configuration(*cfg3);

  if (*cfg1 != *otherCfg1) printf("failed 1.\n");
  if (*cfg2 != *otherCfg2) printf("failed 2.\n");
  if (*cfg3 != *otherCfg3) printf("failed 3.\n");
  
  if (cfg1 == cfg2) printf("failed 4.\n");
  if (cfg1 == cfg3) printf("failed 5.\n");
  if (cfg2 == cfg3) printf("failed 6.\n");

  if (cfg2 == cfg1) printf("failed 7.\n");
  if (cfg3 == cfg1) printf("failed 8.\n");
  if (cfg3 == cfg2) printf("failed 9.\n");
}

