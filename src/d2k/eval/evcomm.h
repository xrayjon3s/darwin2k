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

#ifndef INCevalComm_h
#define INCevalComm_h

class evaluator;
#ifdef D2K_INTERNAL
# include <messages.h>
#else
# include <darwin2k/messages.h>
#endif

int sendReadyMessage(evaluator *ev);
void sendResultMessage(evaluator *ev);
int receiveKillMessage(void);
evaluator *initComm(char *moduleName);

#endif /* INCevalComm_h */
