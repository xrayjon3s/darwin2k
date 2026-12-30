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
//   $Id: connections.cxx,v 1.4 2001/12/13 18:26:38 xrayjones Exp $
//
// Change history:
//   $Log: connections.cxx,v $
//   Revision 1.4  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop

///////////////////////////////////////////////////////////////////////
//
//  connector class functions
//
///////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
// Constructor for a connector.  Adds the new connector to P's list
// of connectors.
//
/////////////////////////////////////////////////////////////////////////////
connector::connector(part *P, int ID) {
  id = ID;
  c = NULL;
  p = P;
  p->connectors->push_back(this);
}

/////////////////////////////////////////////////////////////////////////////
//
// Sets the connection for the connector, including pointer maintainance
// for parts.
//
/////////////////////////////////////////////////////////////////////////////
int connector::setConnection(connection *C) {
  if (c) {
    logError("connector::setConnection");
    logPrintf("  connector already has a connection.\n");
    logPrintf("  This is usually caused by an outgoing connection\n");
    logPrintf("  having the same connector ID as an incoming connection,\n");
    logPrintf("  or two outgoing connections having the same connectorID.\n");
    return 0;
  }
  if (!p) {
    logError("connector::setConnection");
    logPrintf("  no part.\n");
    logPrintf("  This is usually caused by a programmer error of some\n");
    logPrintf("  sort in a module's createGeometry() method.\n");
    return 0;
  }
  c = C;

  return 1;
}

/////////////////////////////////////////////////////////////////////////////
//
// destructor.  If the connector has a connection, it clear's the other
// connector's connection member and deletes the connection.  It also
// removes a part's pointer to itself.
//
/////////////////////////////////////////////////////////////////////////////
connector::~connector(void) {
  if (c) {
    if (p) removeValue(*p->connectors, this);
    getOtherConnector()->c = NULL;
    delete c;
  } else {
    if (p) removeValue(*p->connectors, this);
  }
}

/////////////////////////////////////////////////////////////////////////////
//
// Clears the connector's connection, including pointer maintainance.
//
/////////////////////////////////////////////////////////////////////////////
void connector::clearConnection(void) {
  if (!c) return;
  getOtherConnector()->c = NULL;
  delete c;
  c = NULL;
}
