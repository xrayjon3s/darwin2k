//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
//
// This file was written for use with Darwin2K.
//  Copyright (C) 2001 Christopher H. Lee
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
//   $Id: xmlmodule.h,v 1.4 2003/02/12 19:27:23 xrayjones Exp $
//
// Change history:
//   $Log: xmlmodule.h,v $
//   Revision 1.4  2003/02/12 19:27:23  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef __XMLMODULE_H__

#include <stdio.h>

class configuration;
class componentDB;

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

configuration* d2kReadXMLConfigFile(const char* filename,
                                    const componentDB* c_db);

void d2kWriteXMLModuleTemplate(FILE* outfile, const char* modulename);

int d2kWriteXMLConfigFile(const char* filename, configuration* cfg);

int d2kWriteXMLConstConfigFile(const char* filename, configuration* cfg);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* __XMLMODULE_H__ */
