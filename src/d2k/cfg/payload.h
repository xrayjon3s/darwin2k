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

#ifndef INCpayload_h
#define INCpayload_h

#ifdef D2K_INTERNAL
# include <evComponent.h>
#else
# include <darwin2k/evComponent.h>
#endif

class cdBody;
class collisionDetector;

class payload : public evComponent {
public:
  link *l;
  cdBody *b;
  collisionDetector *cd;
  ptrList *connectors;
  triple xrel;           // position relative to TCP
  quaternion qrel;       // orientation relative to TCP
  triple originPos;      // initial position of origin
  quaternion initialQ;   // initial orientation 
  
  MAKE_COVER_FUNCTIONS(payload);
  DECLARE_PARENT_CLASS(evComponent);

  payload(void);
  ~payload(void);
  
  virtual int readParams(paramParser *parser);
  virtual int evInit(evaluator *ev);
  virtual int init(configuration *cfg);
  virtual int setVariables(const ptrList *taskParams);
  virtual int readFromFile(void) { return 1; }

  int initFromFile(const char *filename, const float *color);

  // given current pose and tool pose (xtool, qtool), compute
  // pose relative to tool
  void computeToolCoords(triple &xtool, quaternion &qtool);

  // update x and q given (xrel, qrel) and (xtool, qtool).  also
  // compute I from Ibody.
  void updatePose(triple &xtool, quaternion &qtool);

  // set (x, q) to align connector c (id = cnId) with (xtool, qtool)
  int alignConnectorToPose(triple &xtool, quaternion &qtool, int cnId);

  int numConnectors(void) { return connectors->n; }
  connector *getConnector(int n) { 
    return (connector *)(connectors->list[n]); 
  }

  connector *getConnectorById(int id);
};


#endif /* INCpayload_h */
