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
//   $Id: compTest.cxx,v 1.2 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: compTest.cxx,v $
//   Revision 1.2  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <stdio.h>
#include <stdlib.h>
#include <synDB.h>


int main(int argc, char *argv[]) {
  initializeDB();

  const componentDB *db = parseComponentFile(argv[1]);
  if (!db) exit(-1);

  const componentContext *ctx = db->getContext(0);
  const component *motor = ctx->getComponent("rotaryActuator", 
					     "maxon2260.815");

  ptrList l2;

  printf("fixed module: %s %s\n", motor->className(), motor->name);

  ctx->copyComponentList(1, &l2);
  
  printf("full list of components: \n");
  for (int i = 0; i < l2.n; i++) {
    component *c = (component *)(l2.list[i]);
    printf("  %s %s\n", c->className(), c->name);
  }

  ctx->filterIncompatibilities(&l2, motor);

  printf("filtered components:\n");
  for (i = 0; i < l2.n; i++) {
    component *c = (component *)(l2.list[i]);
    printf("  %s %s\n", c->className(), c->name);
  }

  delete db;

  return 1;
}
