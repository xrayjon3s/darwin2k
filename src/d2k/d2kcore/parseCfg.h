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

#include <stdio.h>

#include <functional>
#include <memory>
#include <string>
#include <vector>

class componentDB;
class configuration;
class module;

namespace json {
class Reader;
class Value;
}  // namespace json

/** @name Reading and writing configurations
 *
 * Configurations are in Hjson files; docs/hjson-input.md describes the format.
 * The functions that read from a file print a message if something is wrong.
 */
//@{

/** Converts a configuration to an object with modules, taskParams (if there are
 * any), and id (unless it is negative). */
json::Value cfgToJson(const configuration &cfg);

/** Reads a configuration from such an object.  Adds errors to the reader and
 * returns NULL if something is wrong. */
std::unique_ptr<configuration> readCfg(const json::Reader &reader,
                                       const componentDB *compDB);

/** Writes a configuration for people to read, or to be read with
 * readConfigurationFile(). */
void writeCfg(const configuration *cfg, FILE *fp);
int writeCfg(const configuration *cfg, const char *filename);

/** Writes objects made by cfgToJson(), possibly with more members, so that
 * readConfigurations() can read them. */
int writeConfigurations(std::vector<json::Value> cfgs, const char *filename);

/// Converts a configuration to a line of text for messages between programs.
std::string cfgToText(const configuration &cfg);
std::unique_ptr<configuration> cfgFromText(const std::string &text,
                                           const componentDB *compDB);

/** Reads all configurations in a file: either the only one, or the elements of
 * the array "configurations".  Returns none if there are any errors. */
std::vector<std::unique_ptr<configuration>> readConfigurations(
    const char *filename, const componentDB *compDB);

/** Like readConfigurations(), and calls read(reader, i) with the object of each
 * configuration, to get values that go with it.  Errors that it adds to the
 * reader count, too. */
std::vector<std::unique_ptr<configuration>> readConfigurations(
    const char *filename, const componentDB *compDB,
    const std::function<void(const json::Reader &, int)> &read);

/// Reads the first configuration in a file.  Returns NULL if it can't.
std::unique_ptr<configuration> readConfigurationFile(const char *filename,
                                                     const componentDB *compDB);

/// Reads the array "modules" in a file.  Returns NULL if there are errors.
std::unique_ptr<std::vector<std::unique_ptr<module>>> readModuleList(
    const char *filename, const componentDB *compDB);
//@}

#endif /* INCparseCfg_h */
