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
#include <components.h>
#include <configuration.h>

void main(int argc, char *argv[]) {
  initializeDB(initializeUserPMDB);

  if (argc != 4) {
    printf("usage: %s <componentDB> <module classname> <context>\n",
	   argv[0]);
    exit(-1);
  }

  componentDB *compDB = parseComponentFile(argv[1]);
  if (!compDB) printf("error reading compdb\n");

  module *m = createModuleByName(argv[2]);

  if (!m) {
    printf("createModuleByName(%s) failed\n", argv[2]);
    exit(-1);
  }

  m->context = compDB->getContextByName(argv[3]);
  if (!m->context) {
    printf("no context.\n");
    exit(-1);
  }
  configuration::verboseLevel = SO_DEBUG;
  m->computeComponentParameterSizes();
}
