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
//   $Id: stackEvaluator.cxx,v 1.5 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: stackEvaluator.cxx,v $
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <stackLocal.h>
#pragma hdrstop

#include <stackerPath.h>
#include <synDB.h>
#include <dynoGeometry.h>
#include <components.h>



int initializeUserEvalDB(void) {
  printf("Adding stacker types.\n");
  fflush(stdout);

  // add modules
  ADD_DB_TYPE(module, stackerBase, NULL);
  ADD_DB_TYPE(module, stackerGantry,
	      stackerGantry::initializeDependencyTable);
  ADD_DB_TYPE(module, stackerTranslator, 
	      stackerTranslator::initializeDependencyTable);
  ADD_DB_TYPE(module, stackerVTranslator, 
	      stackerVTranslator::initializeDependencyTable);
  ADD_DB_TYPE(module, stackerGripper, NULL);

  // add stackerPath
  ADD_DB_TYPE(d2kComponent, stackerPath, NULL);
  return 1;
} 
