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
//   $Id: parseCfg.h,v 1.2 2003/02/12 18:45:18 xrayjones Exp $
//
// Change history:
//   $Log: parseCfg.h,v $
//   Revision 1.2  2003/02/12 18:45:18  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCparseCfg_h
#define INCparseCfg_h

#ifdef D2K_INTERNAL
#include <configuration.h>
#else
#include <darwin2k/configuration.h>
#endif

class configuration;
class module;
class attachment;
class param;
class componentDB;

void writeParameter(param *p, FILE *fp);
void writeAttachment(attachment *att, FILE *fp);
void writeModule(module *m, FILE *fp);
void writeCfg(configuration *cfg, FILE *fp);
int writeCfg(configuration *cfg, const char *filename);

void storeParameter(param *p, char **str);
void storeAttachment(attachment *att, char **str);
void storeModule(module *m, char **str);
void storeCfg(configuration *cfg, char *str);

param *parseParameterString(char **string);
attachment *parseAttachmentString(char **string);
module *parseModuleString(char **string, const componentDB *compDB);
configuration *parseConfigurationStrings(char **strings,
                                         const componentDB *compDB);
configuration *parseConfigurationString(char *string, const componentDB *compDB,
                                        int numModules, int numTaskParams);
std::unique_ptr<configuration> readConfigurationFile(FILE *fp,
                                                     const componentDB *compDB);
std::unique_ptr<std::vector<std::unique_ptr<module>>> readModuleList(
    FILE *fp, const componentDB *compDB);
std::unique_ptr<std::vector<std::unique_ptr<param>>> readParameterList(
    char **strings, int np);
std::unique_ptr<std::vector<std::unique_ptr<param>>> readParameterList(FILE *fp,
                                                                       int np);

void resetCfgParser(void);

#endif /* INCparseCfg_h */
