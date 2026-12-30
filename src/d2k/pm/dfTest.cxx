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
//   $Id: dfTest.cxx,v 1.5 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: dfTest.cxx,v $
//   Revision 1.5  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <globals.h>

#include <df.h>

int main(int argc, char *argv[]) {
  int which;
  int nm;
  std::unique_ptr<cfgRecord> cfg1, cfg2;

  if (strstr(argv[1], "cdf")) {
    which = CDF_MODE;
  } else if (strstr(argv[1], "mdf")) {
    which = MDF_MODE;
  } else if (strstr(argv[1], "fdf")) {
    which = FDF_MODE;
  } else {
    printf("Couldn't figure out source file type.\n");
    exit(-1);
  }

  if (which == CDF_MODE || which == FDF_MODE) {
    nm = 5;
    cfg1 = std::make_unique<cfgRecord>(nullptr, nm);
    cfg2 = std::make_unique<cfgRecord>(nullptr, nm);

    cfg1->fitness[0].raw = 1.0;
    cfg1->fitness[1].raw = 10.0;
    cfg1->fitness[2].raw = 1.0;
    cfg1->fitness[3].raw = 1.0;
    cfg1->fitness[4].raw = 1.0;

    cfg2->fitness[0].raw = 0.8;
    cfg2->fitness[1].raw = 4.0;
    cfg2->fitness[2].raw = 3.0;
    cfg2->fitness[3].raw = 3.0;
    cfg2->fitness[4].raw = 3.0;
  } else if (which == MDF_MODE) {
    nm = 4;
  }

  populationDB pdb(1, nm);

  dfStatement::setContext(&pdb, nm, cfg1.get(), cfg2.get());

  dfStatement *df = NULL;

  switch (which) {
    case CDF_MODE:
      df = parseCdfFile(argv[1]);
      break;
    case MDF_MODE:
      df = parseMdfFile(argv[1]);
      break;
    case FDF_MODE:
      df = parseFdfFile(argv[1]);
      break;
  }

  if (df) {
    df->print();
    printf("eval: %d\n", df->eval());
  } else {
    printf("errors found.  stop.\n");
  }

  return 1;
}
