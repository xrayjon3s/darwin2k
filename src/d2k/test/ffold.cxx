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

  double mass;
  triple cg;
  triple lastBvel;
  triple lastLpos;
    double mass;
    triple cg;
    cfg->computeCG(mass, cg);



    triple bacc;
    triple lacc;
    link *b = cfg->mech->getLink(0);
    link *l = cfg->mech->getLink(1);
    joint *jt = cfg->mech->getJoint(0);
    svBaseContext *svb = cfg->getBase()->sv;
    svContext *sv = cfg->getChain(0)->sv;
    lastBvel = b->v;
    lastLpos = l->x;

    //printf("COM: %g %g %g\n", cg(0), cg(1), cg(2));
    printf("zcom %g %g\n", t, cg(2));
    /*
    printf("TIME: %.3f\n", t);

    bacc = svb->xDotDot->collapse(*cfg->accCmd);
    lacc = sv->vcDot[1]->collapse(*cfg->accCmd);
    printf("x %g %g\n", t, b->x(2));
    printf("x2 %g %g\n", t, l->x(2));
    printf("v %g %g\n", t, b->v(2));
    printf("xdot %g %g\n", t, svb->xDot(2));
    printf("xdotdot %g %g\n", t, bacc(2));
    printf("lacc %g %g\n", t, lacc(2));
    triple sum = lacc*l->mass + bacc*b->mass;
    printf("sum %g %g\n", t, abs(sum));

    triple baccDiff = (b->v - lastBvel)/actualDt;
    triple lvelDiff = (l->x - lastLpos)/actualDt;

    printf("xdotdotDiff %g %g\n", t, baccDiff(2));
    printf("v2 %g %g\n", t, lvelDiff(2));

    printf("val %g %g\n", t, jt->val);
    printf("dval %g %g\n", t, jt->dval);
    printf("dval2 %g %g\n", t, sv->thetaDot[0]);

    double ddval = sv->thetaDotDot[0]->collapse(*cfg->accCmd);
    printf("ddval %g %g\n", t, ddval);

    triple vDot = sv->vDot[0]->collapse(*cfg->accCmd);
    triple omegaDot = sv->omegaDot[1]->collapse(*cfg->accCmd);
    triple vcDot = vDot + (omegaDot ^ sv->pc[1]) + 
      (sv->omega[1] ^ (sv->omega[1] ^ sv->pc[1]));
    triple vDot2 = svb->omega ^ (svb->omega ^ svb->chainPos[0]) + 
      svb->xDotDot->collapse(*cfg->accCmd) + 
      ((ddval * jt->axis) ^ (l->x - jt->pos));

    printf("vcDot: %g %g\n", t, vcDot(2));
    printf("vDot: %g %g\n", t, vDot(2));
    printf("vDot2: %g %g\n", t, vDot2(2));
    printf("vDotTerms: %g %g\n", t, sv->vDotTerms[0](2));

    triple l1 = b->I*b->omega;
    triple l2 = l->I*sv->omega[1];
    double L = abs(l1+l2);
    printf("L: %g %g\n", t, L);
    //printf("M: %g %g\n", t, abs(b->mass*b->vel + l->mass*l->vel);

    if (abs(vcDot - lacc) > 1e-9) {
      printf("BAD vcDot, lacc\n");
    }
    if (abs(vDot2 - vDot) > 1e-9) {
      printf("BAD vDot2, vDot\n");
    }

    printDynamics(cfg, 0);
    printDynamics(cfg, 1);
    */
