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

#ifndef INCparseCfg_h
#define INCparseCfg_h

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
configuration *parseConfigurationString(char *string, 
					const componentDB *compDB,
					int numModules,
					int numTaskParams);
configuration *readConfigurationFile(FILE *fp, 
				     const componentDB *compDB);
ptrList *readModuleList(FILE *fp, const componentDB *compDB);
ptrList *readParameterList(char **strings, int np);
ptrList *readParameterList(FILE *fp, int np);

void resetCfgParser(void);


#endif /* INCparseCfg_h */
