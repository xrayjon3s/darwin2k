%{ 

#include <stdlib.h>
#include <systemIncs.h> 
#include <ptrList.h>
#include <ptrHash.h>
#include <synDB.h>
#include "comp.tab.h"

static int firstTime = 1;
%}

%s CODE COMMENT

%%
%{
  if (firstTime) {
    BEGIN CODE;
    firstTime = 0;
  }
%}

[ \t]+      /* ignore whitespace */
\/\/.*\n    /* ignore C++ comments */

<CODE>-?[0-9]+ { compDBlval.ival = atoi(compDBtext); return INT; }
<CODE>-?[0-9]*\.[0-9]+([eE][+-]?[0-9]+)? {
      compDBlval.dval = atof(compDBtext); return DOUBLE;
    }
<CODE>-?[0-9]+\.?[0-9]*[eE][+-]?[0-9]+ {
      compDBlval.dval = atof(compDBtext); return DOUBLE;
    }

<CODE>\{|\}        { compDBlval.ival = compDBtext[0]; return compDBtext[0]; }
<CODE>";"          { compDBlval.ival = compDBtext[0]; return compDBtext[0]; }
<CODE>","          { compDBlval.ival = compDBtext[0]; return compDBtext[0]; }
<CODE>=          { compDBlval.ival = compDBtext[0]; return compDBtext[0]; }
<CODE>componentList { return COMPONENT_LIST; }
<CODE>parameter { return PARAMETER; }
<CODE>context      { return CONTEXT; }
<CODE>\".*\"       { if (strlen(compDBtext) < 33) {
                       sprintf(compDBlval.str, "%-31s", &compDBtext[1]);
                       *(strchr(compDBlval.str, '"')) = 0;
                     } else {
                       printf("error: string %s > 32 characterss\n",
                              compDBtext);
                     }
                     return STRING;
                   }
<CODE>([_a-zA-Z])([-_a-zA-Z0-9])*   { strncpy(compDBlval.str, compDBtext, 31); return LABEL; }

"/*"          { BEGIN COMMENT; }  
<COMMENT>"*/" { BEGIN CODE; }    
<COMMENT>.    ;

.             ;
\n            ;
%%
