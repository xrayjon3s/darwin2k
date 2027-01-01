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
//   $Id: evcomm.h,v 1.4 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: evcomm.h,v $
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCevalComm_h
#define INCevalComm_h

#include <memory>
#include <string>

#include <messageLink.h>
#include <messages.h>

class componentDB;
class evaluator;

/// Evaluates configurations for a population manager on this or another
/// computer
class evaluatorClient {
 public:
  explicit evaluatorClient(const std::string &name);
  ~evaluatorClient(void);

  /** Connects to the population manager, and creates the evaluator that it
   * wants. Waits for up to the given number of seconds for the connection.
   * Returns 0 if there is an error. */
  int init(double timeout);

  /** Evaluates configurations until the population manager sends a kill message
   * or disappears. Returns 0 if there is an error. */
  int run(void);

 private:
  messageLink link;
  std::unique_ptr<evaluator> ev;
  std::unique_ptr<componentDB> compDB;
  int checkLoad;

  int shouldExit(void);
  void waitUntilIdle(void);
};

#endif /* INCevalComm_h */
