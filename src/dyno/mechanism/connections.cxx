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

#include <mechLocal.h> 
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
  id = ID; c = NULL; p = P; p->connectors->addPtr(this);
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
    if (p) p->connectors->removePtr(this);
    getOtherConnector()->c = NULL;
    delete c;
  } else {
    if (p) p->connectors->removePtr(this);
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





/////////////////////////////////////////////////////////////////////////////
//
// connection class functions
//
/////////////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
// Constructor.  Creates a connection between the specified connectors,
// and updates the connectors' parts' lists of free & used connectors
// accordingly.
//
/////////////////////////////////////////////////////////////////////////////
connection::connection(connector *c1, connector *c2, int ID, 
		       joint *Jt, synObject *Owner) {
  processed = 0;
  c[0] = c1; c[1] = c2;
  c1->setConnection(this);
  c2->setConnection(this);
  id = ID;
  owner = Owner;
  jt = Jt;
  if (jt) jt->c = this;
}

/////////////////////////////////////////////////////////////////////////////
//
// This static member function is used instead of a constructor to ensure 
// that the arguments are valid.  Creates a connection between two 
// connectors, and returns a pointer to the new object.
//
/////////////////////////////////////////////////////////////////////////////
connection *connection::makeConnection(connector *c1, connector *c2,
				       int id, 
				       joint *jt,
				       synObject *owner) {
  if (!c1 || !c2) {
    logError("connection::makeConnection");
    logPrintf("  null connector in makeConnection.\n");
    return NULL;
  } else if (c1->c || c2->c) {
    logError("connection::makeConnection");
    logPrintf("  connector already has connection.\n");
    if (c1->c) {
      logPrintf("c1->id = %d  c1->p = %s   c1->otherPart = %s\n",
		c1->id, c1->p->name, c1->getOtherPart()->name);
    } else {
      logPrintf("c1->id = %d  c1->p = %s\n",
		c1->id, c1->p->name);
    }

    if (c2->c) {
      logPrintf("c2->id = %d  c2->p = %s   c2->otherPart = %s\n",
		c2->id, c2->p->name, c2->getOtherPart()->name);
    } else {
      logPrintf("c2->id = %d  c2->p = %s\n",
		c2->id, c2->p->name);
    }

    return NULL;
  }

  if (jt && jt->c) {
    logError("connection::makeConnection");
    logPrintf("  joint already has a connector assigned to it.\n");
    logPrintf("  jt->id = %d  owner = %p (%s)\n", 
	      owner, 
	      owner ? owner->className() : "n/a");
    return NULL;
  }

  return new connection(c1, c2, id, jt, owner);
}
