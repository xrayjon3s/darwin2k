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

#include <systemIncs.h>
#include <synDB.h>
#include <genOps.h>

void main(int argc, char *argv[]) {
  FILE *fp = fopen(argv[1], "r");

  initializeDB();

  const componentDB *compDB = parseComponentFile(argv[2]);
  if (!compDB) exit(-1);

  if (!theModuleDB.readModuleFile(fp, compDB)) {
    printf("foo.\n");
    exit(-1);
  }
}
