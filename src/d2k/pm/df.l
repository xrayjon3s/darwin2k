%{
class dfExpr;
class dfStatement;
class ptrList;

#include <stdlib.h>

#include "df.tab.h"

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

[ \t]+       /* ignore whitespace */
\/\/.*\n      /* ignore C++ comments */

<CODE>[0-9]+ { dflval.ival = atoi(dftext); return INT; }
<CODE>[0-9]*\.[0-9]+([eE][+-]?[0-9]+)? {
      dflval.dval = atof(dftext); return DOUBLE;
    }
<CODE>[0-9]+\.?[0-9]*[eE][+-]?[0-9]+ {
      dflval.dval = atof(dftext); return DOUBLE;
    }

<CODE>if         { return IF; }
<CODE>else       { return ELSE; }
<CODE>return     { return RETURN; }
<CODE>random     { return RANDOM; }
<CODE>cfg1       { dflval.ival = 1; return CFG_ID; }
<CODE>cfg2       { dflval.ival = 2; return CFG_ID; }

<CODE>\[[ \t]*[0-9]+[ \t]*\]   { dflval.ival = atoi(dftext+1); return INDEX; }

<CODE>"->"        { return STRUCT_PTR; }

<CODE>==          { dflval.ival = EQ; return RELOP; }
<CODE>!=          { dflval.ival = NE; return RELOP; }
<CODE>\<          { dflval.ival = LT; return RELOP; }
<CODE>>           { dflval.ival = GT; return RELOP; }
<CODE>\<=         { dflval.ival = LTE; return RELOP; }
<CODE>>=          { dflval.ival = GTE; return RELOP; }

<CODE>\(|\)           { dflval.ival = dftext[0]; return dftext[0]; }
<CODE>\{|\}           { dflval.ival = dftext[0]; return dftext[0]; }
<CODE>\+|\-|\*|\/|!|= { dflval.ival = dftext[0]; return dftext[0]; }
<CODE>";"             { dflval.ival = dftext[0]; return dftext[0]; }
<CODE>","             { dflval.ival = dftext[0]; return dftext[0]; }

<CODE>\|\|        { dflval.ival = OR; return OR; }
<CODE>\&\&        { dflval.ival = AND; return AND; }
<CODE>fabs        { dflval.ival = FABS; return UNARY_FUNC; }
<CODE>metric      { return METRIC; }
<CODE>weights     { return WEIGHTS; }

<CODE>fpc         { return FPC; }
<CODE>min         { dflval.ival = MIN_M; return STAT; }
<CODE>max         { dflval.ival = MAX_M; return STAT; }
<CODE>avg         { dflval.ival = AVG_M; return STAT; }


"/*"          { BEGIN COMMENT; }  
<COMMENT>"*/" { BEGIN CODE; }    
<COMMENT>.    ;

.             ;
\n            ;
%%

 
