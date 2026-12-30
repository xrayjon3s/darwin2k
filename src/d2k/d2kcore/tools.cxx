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
// $Id: tools.cxx,v 1.2 2002/01/29 05:52:33 xrayjones Exp $
//
// Change History:
//   $Log: tools.cxx,v $
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.2  2001/12/12 22:42:56  xrayjones
//   Fixed bug re: tool::contactParts
//
//   Revision 1.1  2001/12/12 04:38:10  xrayjones
//   Changes in collision detection for more generalized use
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <d2kLocal.h>
#include <configuration.h>
#include <dynoCollision.h>

DEFINE_CLASS_ID(toolModule);

toolModule::toolModule(const toolModule &other) {
  int i;

  x = other.x;
  q = other.q;
  ref = other.ref;
  isPrototype = other.isPrototype;
  as = NULL;
  tcpPart = NULL;
  cfg = other.cfg;
  contactParts = NULL;

  for (i = 0; i < isize(other.params); i++) {
    params.emplace_back(new param);
    *(getParam(i)) = *(other.getParam(i));
  }

  for (i = 0; i < isize(other.attachments); i++) {
    attachments.emplace_back(new attachment);
    *(getAttachment(i)) = *(other.getAttachment(i));
  }
}

int toolModule::computeLinkCoords(void) {
  if (tcpPart) {
    xlink = tcpPart->convertToLinkCoords(x);
    qlink = tcpPart->convertToLinkCoords(q);
  } else {
    if (verboseLevel >= SO_ERRORS) {
      logError("toolModule::computeLinkCoords");
      logPrintf("  tcpPart not set for module %s\n", className());
    }
    xlink = triple(0, 0, 0);
    qlink = quaternion(1, 0, 0, 0);
    return 0;
  }

  return 1;
}

int toolModule::addContactInfo(dynoContactor *dc, int flags) {
  int retval = 0;

  if (isCompliant()) {
    cdRecord *rec = dc->addLink(tcpPart->l, dynoContactor::COMPLIANT, 1.0, 1.0,
                                flags, contactParts);
    if (rec) {
      rec->kp = kp;
      rec->kv = kv;
      retval = 1;
    }
  } else {
    if (dc->addLink(tcpPart->l, dynoContactor::POINT, 1.0, 1.0,
                    DYNO_COMPUTE_OBSTACLE_CONTACTS, contactParts))
      retval = 1;
  }
  return retval;
}
