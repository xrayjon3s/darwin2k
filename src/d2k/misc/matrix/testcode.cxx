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

#include <tmatrix.h>
#include <iostream.h>

float f[3] = {8.0, -3.0, 5.0};
double d[3] = {42.0, 69.0, 53.0};

int main(void) {
  
  tmatrix m, ident,
  rotx(ROTX, 4.3),
  roty(ROTY, -234.0),
  rotz(ROTZ, M_PI/12.0),
  trans(TRANSLATE, 12.3, 45.6, 78.9);
  
  m *= trans * rotx * roty * rotz * trans * ident;
  cout << m * inverse(m);

  POSITION_CLASS p1(-4.0, -5.0, -6.0);
  
/*   Test vector functions*/
      VECTOR_CLASS v1, v2(1.0, 2.0, 3.0), v3(d), v4(f), v5(p1);
  
  cout << '\n';
/*   v.coordinate(int)*/
      cout << "Testing v5.coordinate():" << v5 << '\n';
  for (int i = 0; i < 3; i++) {
    cout << v5.coordinate(i) << ' ';
  }
  cout << '\n';
/*   getX, getY, getZ*/
      cout << "Testing v5.getX, v5.getY, v5.getZ: " << v5 << '\n';
  cout << v5.getX() << ' ' << v5.getY() << ' ' << v5.getZ() << '\n';
/*   setX, setY, setZ*/
      cout << "Setting v5 to <-4, -3, -2>: ";
  v5.setX(-4); v5.setY(-3); v5.setZ(-2);
  cout << v5 << '\n';
/*   length*/
      cout << "Checking length of v5: " << v5 << '=' << v5.length() << '\n';
/*   normalize*/
      cout << "v1 = normalize(v5): \nv5 = " << v5 << " -> ";
  cout << (v1 = normalize(v5)) << '\n';
  cout << "v1.length() = " << v1.length() << '\n';
/*   overloaded vector operators*/
      cout << "\nOverloaded VECTOR_CLASS member operators\n";
  
  v1 = v5;
  
  cout << v1 << " += " << v2;
  v1 += v2;
  cout << v1 << '\n';
  
  cout << v1 << " -= " << v2;
  v1 -= v2;
  cout << v1 << '\n';
  
  cout << v2 << " *= -3.0 ";
  v2 *= -3.0;
  cout << v2 << '\n';
  
  cout << v2 << " /= -3.0 ";
  v2 /= -3.0;
  cout << v2 << '\n';
  
  cout << "\nOverloaded VECTOR_CLASS friend operators\n";
  
  cout << v2 << '+' << v3 << '=' << v2+v3 << '\n';
  cout << v3 << '-' << v4 << '=' << v3-v4 << '\n';
  v2 = v4*v5;
  cout << v4 << '*' << v5 << '=' << v2 << '\n';
  cout << v4 << '%' << v2 << '=' << v4%v2 << '\n';
  cout << v5 << '%' << v2 << '=' << v5%v2 << '\n';
  cout << v5 << '%' << v4 << '=' << v5%v4 << '\n';
  cout << '-' << v5 << '=' << (-v5) << '\n';
  
  cout << v5 << " * 2.0 = " << (v5*2.0) << '\n';
  cout << "2.0 * " << v5 << " = " << (2.0*v5) << '\n';
  cout << v5 << " / 2.0 = " << (v5/2.0) << '\n';
  
  
/*   Position class*/
      POSITION_CLASS p2(1.0, 2.0, 3.0), p3(d), p4(f), p5(p1);
  
  cout << '\n';
/*   p.coordinate(int)*/
      cout << "Testing p5.coordinate():" << p5 << '\n';
  for (i = 0; i < 3; i++) {
    cout << p5.coordinate(i) << ' ';
  }
  cout << '\n';
/*   getX, getY, getZ*/
      cout << "Testing p5.getX, p5.getY, p5.getZ: " << p5 << '\n';
  cout << p5.getX() << ' ' << p5.getY() << ' ' << p5.getZ() << '\n';
/*   setX, setY, setZ*/
      cout << "Setting p5 to <-4, -3, -2>: ";
  p5.setX(-4); p5.setY(-3); p5.setZ(-2);
  cout << p5 << '\n';
/*   overloaded vector operators*/
      cout << "\nOverloaded POSITION_CLASS member operators\n";
  
  p1 = p5;
  
  cout << p1 << " += " << v2;
  p1 += v2;
  cout << p1 << '\n';
  
  cout << p1 << " -= " << v2;
  p1 -= v2;
  cout << p1 << '\n';
/*worked*/
  cout << "\nOverloaded POSITION_CLASS friend operators\n";
  
  cout << p2 << '+' << v3 << '=' << p2+v3 << '\n';
  cout << v3 << '+' << p2 << '=' << v3+p2 << '\n';
  cout << p3 << '-' << v4 << '=' << p3-v4 << '\n';
  cout << p3 << '-' << p4 << '=' << p3-p4 << '\n';
  
/*  Tmatrix functions*/
      
      tmatrix m1, m2(ROTY, M_PI/4.0), m4(TRANSLATE, 1.0, 2.0, 3.0);
  
  cout << "m1 = Identity:\n" << m1;
  cout << "m2 = Y rotation by pi/4:\n" << m2;
  cout << "m4 = Translate (1, 2, 3):\n" << m4;
  cout << "m1*m2 = \n" << m1*m2;
  cout << "m4*m2 = \n" << m4*m2;
  cout << "m2*42 = \n" << m2*m4;
  v1 = VECTOR_CLASS(1.0, 0.0, 0.0);
  cout << "m1 * " << v1 << " = " << m1*v1 << "\n";
  cout << "m2 * " << v1 << " = " << m2*v1 << "\n";
  cout << "trans(1, 2, 3) * rotY(-pi/4) * " << "\n";
  cout << v1 << " = " << m4*m2*v1 << "\n";
  p1 = v1;
  v1 *= m4*m2;
  cout << v1 << "\n";
  cout << "trans(1, 2, 3) * rotY(-pi/4) * " << "\n";
  cout << p1 << " = " << m4*m2*p1 << "\n";
  p1 *= m4*m2;
  cout << p1 << "\n";
  cout << "trans(1, 2, 3) *= rotY(-pi/4):\n";
  m4 *= m2;
  cout << m4 << '\n';
  
  float fm[16];
  double dm[16];

  m4.dump(dm);
  m1 = tmatrix(dm);
  cout << "Contructing matrix from dumped double array:\n";
  cout << m1 << m4;

  m4.dump(fm);
  m1 = tmatrix(fm);

  cout << "Contructing matrix from dumped float array:\n";
  cout << m1 << m4;

  m2 = tmatrix(TRANSLATE, 12.3, 45.6, 78.9) *
      tmatrix(ROTZ, M_PI/12.0) *
	  tmatrix(ROTY, M_PI/4.0) *
	      tmatrix(ROTX, 3*M_PI/8.0);

  m1 = tmatrix(M_PI/12.0, 3*M_PI/8.0, M_PI/4.0,
		     12.3, 45.6, 78.9);
  cout << "\nTest of discrete transforms vs. 6-argument contstructor:\n"
      << m1 << m2;
  
  double roll, pitch, yaw, xtrans, ytrans, ztrans;
  
  m1 = tmatrix(M_PI/12.0, 3*M_PI/8.0, M_PI/4.0,
		     12.3, 45.6, 78.9);
  m1.decompose(roll, pitch, yaw, xtrans, ytrans, ztrans);
  m2 = tmatrix(roll, pitch, yaw, xtrans, ytrans, ztrans);
  cout << "\n Test of matrix constructed from decomposed values:\n"
      << m1 << m2;

  m1 = tmatrix(ROTZ, M_PI/5.0) * tmatrix(ROTX, -M_PI/3.0);
  m1.decompose(roll, pitch, yaw, xtrans, ytrans, ztrans);
  m2 = tmatrix(roll, pitch, yaw, xtrans, ytrans, ztrans);
  cout << "\n Test of decomposition at singularity:\n"
      << m1 << m2;
/*   Debug & input functions*/
      cout << "\n Testing debug & input functions:\n";
  m1.debug(cout);
  cout << v1 << '\n';
  v1.debug(cout);
  cout << p1 << '\n';
  p1.debug(cout);
  cin >> p1;
  cout << p1 << '\n';
  cin >> v1;
  cout << v1 << '\n';
  
  cin >> m1;
  cout << m1 << '\n';
  cout << flush;  

  return 1;
}


























