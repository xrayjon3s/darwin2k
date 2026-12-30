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

connector::connector(part *P, int ID) {
  id = ID;
  p = P;
}

/////////////////////////////////////////////////////////////////////////////
//
// destructor.  If the connector has a connection, the other connector becomes
// free.
//
/////////////////////////////////////////////////////////////////////////////
connector::~connector(void) { clearConnection(); }

/////////////////////////////////////////////////////////////////////////////
//
// Clears the connector's connection, including pointer maintainance.
//
/////////////////////////////////////////////////////////////////////////////
void connector::clearConnection(void) {
  if (!c) return;
  getOtherConnector()->c.reset();
  c.reset();
}
