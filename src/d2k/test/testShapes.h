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

#ifndef INCtestShapes_h
#define INCtestShapes_h

class part;
class triple;
class assembly;

/*IvRigidBody *addShape(SoSeparator *sep);*/
SoSeparator *readShape(const char *fname);


Polyhedron *createBlock(triple dim, triple offset);
part *createBlockPart(triple dim);
assembly *createAngledBeam(triple dim1, triple dim2, 
			   double rx);
assembly *createTestChain(void);
assembly *makeElbowJoint(double w, double h, double l);
assembly *makeChain(int numLinks, double w, double h, double l);

part *makeBoxBeam(double len, double iw, double ow, double ih, double oh);
assembly *makeTelescopingBeam(double l1, double l2,
			      double iw, double ow, 
			      double ih, double oh);
assembly *makeArm(void);
assembly *makeArm2(int addGripper = 0, part **gripperBase = NULL, 
		   triple *gripperCenter = NULL);
assembly *makeGripper(triple &gripperCenter);
assembly *gripperTest(void);


#define SHOULDER_BASE "shoulderBase"
#define SHOULDER_TIP "shoulderTip"
#define ELBOW_BASE "elbowBase"
#define ELBOW_TIP "elbowTip"
#define BEAM_BASE "beamBase"
#define BEAM_TIP "beamTip"
#define GRIPPER_BASE "gripperBase"
#define GRIPPER_JAW "gripperJaw"

#endif /* INCtestShapes_h */
