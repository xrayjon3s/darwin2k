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
//   $Id: visPath.h,v 1.4 2003/02/12 19:26:01 xrayjones Exp $
//
// Change history:
//   $Log: visPath.h,v $
//   Revision 1.4  2003/02/12 19:26:01  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCvisPath_h
#define INCvisPath_h


class triple;
class path;
class SoSeparator;
class SoPointSet;
class SoLineSet;
class SoCoordinate3;
class SoMaterial;
class SoDrawStyle;

class pointDisplay {
public:
  SoSeparator *sep;
  SoCoordinate3 *coords;
  SoPointSet *pointSet;
  SoMaterial *material;

  pointDisplay(void);
  ~pointDisplay(void);

  void addPoint(triple &p);
};

class pathDisplay {
public:
  SoSeparator *sep;
  SoCoordinate3 *coords;
  SoLineSet *lineSet;
  SoPointSet *pointSet;
  SoDrawStyle *style;
  SoMaterial *material;
  path *p;

  pathDisplay(path *P = 0);
  ~pathDisplay(void);

  void setPath(path *P);
  int update(void);
};


#endif /* INCvisPath_h */
