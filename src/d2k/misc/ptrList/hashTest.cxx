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

#include <ptrHash.h>

void main(void) {
  ptrHash *h1 = new ptrHash(10);
  ptrHash *h2 = new ptrHash(0);
  ptrHash *h3 = new ptrHash(15);
  ptrHash *h4 = new ptrHash(16);
  ptrHash *h5 = new ptrHash(512);
  ptrHash *h6 = new ptrHash(16383);
  ptrHash *h7 = new ptrHash(16384);
  ptrHash *h8 = new ptrHash(1048576);
  ptrHash *h9 = new ptrHash(40000);
  ptrHash *h10 = new ptrHash(0xffffffff);
}
