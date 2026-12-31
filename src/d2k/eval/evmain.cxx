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
//   $Id: evmain.cxx,v 1.9 2002/07/26 14:01:41 xrayjones Exp $
//
// Change history:
//   $Log: evmain.cxx,v $
//   Revision 1.9  2002/07/26 14:01:41  xrayjones
//   bug fix
//
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <darwin2k.h>
#include <evcomm.h>
#include <synDB.h>

#include <string.h>
#include <unistd.h>

int main() {
  initializeDB();
  initializeEvalDB();

  if (nice(19) == -1) logPrintf("Couldn't lower the priority.\n");

  char hostName[60] = "unknown";
  gethostname(hostName, sizeof(hostName) - 1);
  hostName[strcspn(hostName, ".")] = 0;
  const std::string name =
      std::string("eval-") + hostName + "-" + std::to_string(getpid());

  evaluatorClient client(name);
  return client.init(600) && client.run() ? 0 : 1;
}
