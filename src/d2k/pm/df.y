%{
#include "df.h" 

static int dflineno = -1;

extern "C" void exit(int);
int dflex(void);
void dferror(const char *msg);

static int numErrors = 0;
static int numWarnings = 0;

static int funcMode = -1;

dfStatement *findLastStatement(dfStatement *st);
dfStatement *tempSt;

%}

%union {
  int ival;
  double dval;        
  dfExpr *expr;
  dfStatement *stmt;
  ptrList *plist;
}

%token NOP
%token IF RETURN METRIC WEIGHTS
%token NE EQ LT GT LTE GTE
%token MIN_M MAX_M AVG_M RANDOM
%token <ival> INDEX
%token <ival> CFG_ID
%token <ival> INT
%token <dval> DOUBLE
%token <ival> RELOP '!' AND OR FABS FPC STAT
%token <ival> '-' '+' '*' '/' '='
%token <ival> UNARY_FUNC

%left '='
%left OR
%left AND 
%left RELOP /* == < > != <= >= */
%left '+' '-'
%left '*' '/'
%nonassoc '!'
%nonassoc UMINUS
%nonassoc LOWER_THAN_ELSE
%nonassoc ELSE

%left STRUCT_PTR

%type <expr> rvalue
%type <expr> expression
%type <expr> cdf_metric_expr
%type <expr> fdf_metric_expr
%type <expr> mdf_stat
%type <expr> mdf_fpc
%type <plist> prob_list
%type <dval> number

%type <stmt> if_statement
%type <stmt> return_statement
%type <stmt> mdf_random
%type <stmt> statement
%type <stmt> statement_list
%type <stmt> df_description
%type <stmt> weight_assignment

%%

df_description : statement_list { 
                   $$ = $1; 
                   if (funcMode == CDF_MODE) dfStatement::theCDF = $1; 
                   else if (funcMode == MDF_MODE) dfStatement::theMDF = $1;
                   else if (funcMode == FDF_MODE) dfStatement::theFDF = $1;
                   else {
                     printf("funcMode not set when parsing file\n");
                     *(int *)0 = 0;
                   }
                 } 
                 ;

statement_list:   statement_list statement { 
                    $$ = $1; 
                    findLastStatement($$)->next = $2;
                  }
              |   statement { $$ = $1; }
              ;

statement :       if_statement               { $$ = $1; }
          |       return_statement           { $$ = $1; }
          |       mdf_random                 { $$ = $1; }
          |       weight_assignment          { $$ = $1; }
          |       '{' statement_list '}'     { $$ = $2; }
          ;

if_statement : IF '(' expression ')' statement %prec LOWER_THAN_ELSE {
                     $$ = new dfIf($3, $5, NULL); 
                     $5->parent = $$;
                   }
             | IF '(' expression ')' statement ELSE statement {
                     $$ = new dfIf($3, $5, $7); 
                     $5->parent = $$;
                     $7->parent = $$;
                   }
             ;

return_statement : RETURN CFG_ID ';' { 
                     if (funcMode == CDF_MODE) $$ = new cdfReturn($2); 
                     else {
                       printf("cfg<int> allowed only in CDF mode\n");
                       numErrors++;
                     }     
                   }
                 | RETURN METRIC INDEX ';' { 
                     if (funcMode != MDF_MODE) {
                       printf("metric[int] allowed only in MDF mode\n");
                       numErrors++;
                     }
                     if (dfStatement::nmetrics == -1) {
                       printf("error: dfStatement::nmetrics() not set\n");
                       exit(-1);
                     }
                     if ($3 >= 0 && $3 < dfStatement::nmetrics) {
                       $$ = new mdfReturn($3); 
                     } else {
                       printf("metric index out of range\n");
                       printf("    (%d, should be between 0 and %d)\n",
                                   $3, dfStatement::nmetrics-1);
                       numErrors++;
                       $$ = new mdfReturn(0); 
                     }
                   }
                 | RETURN INT ';' {
                     if (funcMode == FDF_MODE) $$ = new fdfReturn($2); 
                     else {
                       printf("return <int> allowed only in FDF mode\n");
                       $$ = new fdfReturn(0);
                       numErrors++;
                     }
                   }
                 ;

weight_assignment : WEIGHTS INDEX '=' expression ';' {
                    if (funcMode == MDF_MODE) {
                      if ($2 >= 0 && $2 < dfStatement::nmetrics) {
                        $$ = new mdfWeightAssignment($2, $4);
                      } else {
                        printf("index must be between 0 and %d\n",
                                dfStatement::nmetrics-1);
                      }
                    } else {
                      printf("weight assignments allowed only in MDF mode\n");
                      $$ = new mdfWeightAssignment(0, 0);
                      numErrors++;
                    } 
                  }
                  
expression : rvalue              { $$ = $1; }

           | expression '+' expression   
                  { $$ = new dfBinaryOp($2, $1, $3); }

           | expression '-' expression   
                  { $$ = new dfBinaryOp($2, $1, $3); }

           | expression '*' expression    
                  { $$ = new dfBinaryOp($2, $1, $3); }

           | expression '/' expression    
                  { $$ = new dfBinaryOp($2, $1, $3); }

           | expression OR expression   
                  { $$ = new dfBinaryOp($2, $1, $3); }

           | expression AND expression   
                  { $$ = new dfBinaryOp($2, $1, $3); }

           | expression RELOP expression 
                  { $$ = new dfBinaryOp($2, $1, $3); }

           ;

rvalue :   number               { $$ = new dfDouble($1); }

      |    cdf_metric_expr      { $$ = $1; }

      |    fdf_metric_expr      { $$ = $1; }

      |    '(' expression ')'   { $$ = $2; }

      |    '!' rvalue           { $$ = new dfUnaryOp($1, $2); }

      |    '-' rvalue           %prec UMINUS
           { $$ = new dfUnaryOp($1, $2); }

      |    UNARY_FUNC '(' expression ')'  
           { $$ = new dfUnaryOp($1, $3); }

      |    mdf_fpc                  { $$ = $1; }
  
      |    mdf_stat                 { $$ = $1; }

      ;

fdf_metric_expr : METRIC INDEX {
                    if (funcMode == FDF_MODE) {
                      if ($2 >= 0 && $2 < dfStatement::nmetrics) {
                        $$ = new fdfMetric($2);
                      } else {
                        printf("error: metric index out of range\n");
                        printf("    (%d, should be between 0 and %d)\n",
                               $2, dfStatement::nmetrics-1);
                        numErrors++;
                        $$ = new fdfMetric(0); 
                      }
                    } else {
                      printf("error: metric[index] only allowed as ");
                      printf("a terminal in FDF mode.\n");
                      $$ = new fdfMetric(0);
                    }
                  }
                ;

cdf_metric_expr :  CFG_ID STRUCT_PTR METRIC INDEX { 
                 if (funcMode != CDF_MODE) {
                   printf("      cfg%d->metric[%d] only allowed in CDF mode\n",
                           $1, $4);
                   numErrors++;
                 }
                 if (dfStatement::nmetrics == -1) {
                   printf("error: dfStatement::nmetrics() not set\n");
                   exit(-1);
                 }
                 if ($4 >= 0 && $4 < dfStatement::nmetrics) {
                     $$ = new cdfMetric($1, $4); 
                 } else {
                   printf("error: metric index out of range\n");
                   printf("    (%d, should be between 0 and %d)\n",
                               $4, dfStatement::nmetrics-1);
                   numErrors++;
                     $$ = new cdfMetric(0, 0); 
                 }
               }
            ;

mdf_random : RETURN RANDOM '(' prob_list ')' ';' {
               if (dfStatement::nmetrics == -1) {
                 printf("error: dfStatement::nmetrics() not set\n");
                 exit(-1);
               }
               if ($4->n != 0 && $4->n != dfStatement::nmetrics) {
                 printf("error: random() requires 0 or %d arguments\n",
                        dfStatement::nmetrics);
                 exit(-1);
               }
               $$ = new mdfRandom($4);
             }
           | RETURN RANDOM '(' ')' ';' {
               $$ = new mdfRandom(NULL);
             }
	   | RETURN RANDOM '(' WEIGHTS ')' ';' {
               $$ = new mdfVariableRandom;
             }
           ;

mdf_fpc : FPC '(' METRIC INDEX RELOP number ')' {
              if (funcMode != MDF_MODE) {
                printf("error: fpc() only allowed in MDF mode\n");
                numErrors++;
              }
              if (dfStatement::nmetrics == -1) {
                printf("error: dfStatement::nmetrics() not set\n");
                exit(-1);
              }

              if ($4 >= 0 && $4 < dfStatement::nmetrics) {
                $$ = new mdfFPC($4, $5, $6);
              } else {
                printf("error: metric index out of range\n");
                printf("    (%d, should be between 0 and %d)\n",
                            $4, dfStatement::nmetrics-1);
                numErrors++;
                $$ = new mdfFPC(0, EQ, 0); 
              }
            }
        ;

mdf_stat : STAT INDEX {
              if (funcMode != MDF_MODE) {
                printf("error at line %d: stats only allowed in MDF mode\n",
                       dflineno);
                numErrors++;
              }
              if (dfStatement::nmetrics == -1) {
                 printf("error: dfStatement::nmetrics() not set\n");
                 exit(-1);
              }

              if ($2 >= 0 && $2 < dfStatement::nmetrics) {
                $$ = new mdfStat($1, $2);
              } else {
                printf("error at line %d: metric index out of range\n",
                       dflineno);
                printf("    (%d, should be between 0 and %d)\n",
                            $2, dfStatement::nmetrics-1);
                numErrors++;
                $$ = new mdfStat($1, 0);
              }
            }
         ; 

prob_list : prob_list ',' number {
              $$ = $1;
              $$->addPtr(new double($3));
            }
          | number {
              $$ = new ptrList();
              $$->addPtr(new double($1));
            }
          ;

number : INT { $$ = $1; }
       | DOUBLE { $$ = $1; }
       ;

%%

dfStatement *findLastStatement(dfStatement *st) {
  while (st && st->next) st = st->next;
  return st;
}

dfStatement *parseCdfFile(const char *filename) {
  extern FILE *dfin;

  dfin = fopen(filename, "r");

  if (!dfin) {
    printf("unable to open cdf file %s\n", filename);
    return NULL;
  } 
  printf("parsing CDF file %s\n", filename);

  numErrors = numWarnings = 0;

  funcMode = CDF_MODE;

  if (dfparse()) {
    printf("line %d\n", dflineno);
    return NULL;
  }

  numErrors += dfStatement::theCDF->fixNextPtrs(NULL);
 
  printf("\n---------------------\n%d errors, %d warnings\n", 
        numErrors, numWarnings);
 
  if (numErrors > 0) return NULL;

  return dfStatement::theCDF;  
}

dfStatement *parseMdfFile(const char *filename) {
  extern FILE *dfin;

  dfin = fopen(filename, "r");

  if (!dfin) {
    printf("unable to open cdf file %s\n", filename);
    return NULL;
  } 
  printf("parsing MDF file %s\n", filename);

  numErrors = numWarnings = 0;

  funcMode = MDF_MODE;

  if (dfparse()) {
    printf("line %d\n", dflineno);
    return NULL;
  }
 
  numErrors += dfStatement::theMDF->fixNextPtrs(NULL);

  printf("\n---------------------\n%d errors, %d warnings\n", 
        numErrors, numWarnings);
 
  if (numErrors > 0) return NULL;

  return dfStatement::theMDF;  
}

dfStatement *parseFdfFile(const char *filename) {
  extern FILE *dfin;

  dfin = fopen(filename, "r");

  if (!dfin) {
    printf("unable to open cdf file %s\n", filename);
    return NULL;
  } 
  printf("parsing FDF file %s\n", filename);

  numErrors = numWarnings = 0;

  funcMode = FDF_MODE;

  if (dfparse()) {
    printf("line %d\n", dflineno);
    return NULL;
  }
 
  numErrors += dfStatement::theFDF->fixNextPtrs(NULL);

  printf("---------------------\n%d errors, %d warnings\n", 
        numErrors, numWarnings);
 
  if (numErrors > 0) return NULL;

  return dfStatement::theFDF;  
}

void dferror(const char *msg) {
  printf("%s\n", msg);
}

extern "C" {
int dfwrap(void) {
  return 1;
}
};



