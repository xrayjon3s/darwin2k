%{ 
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ptrList.h>
#include <ptrHash.h>
#include <synDB.h> 

extern void exit(int);
int compDBlex(void);
void compDBerror(const char *msg);

static int verbose = 0;
static int numErrors = 0;
static int numWarnings = 0;

static componentDB *theComponentDB;
static ptrList tempComponentLists;

%}

%union {
  int ival;
  double dval;
  char str[32];
  symbolTableEntry *val;
  component *comp;
  componentList *compList;
  componentListWrapper *compListWrap;
  componentContext *ctx;        
  componentDB *db;
}

%token CONTEXT PARAMETER COMPONENT_LIST
%token <str> STRING LABEL
%token <ival> INT 
%token <dval> DOUBLE
%token <ival> '{' '}' ';' 

%type <compListWrap> param_component_lists
%type <compListWrap> param_component_list
%type <compList> component_list_defn
%type <comp> component_desc
%type <ctx> component_context
%type <db> component_db
%type <db> component_desc_list
%type <db> component_context_list
%type <val> component_ref
%type <val> component_list
%type <val> component_list_wrapper
%type <val> value
%type <val> value_list
%type <val> value_list_wrapper
%type <val> name_value
%%

component_db : component_desc_list component_list_list component_context_list {
                 $$ = theComponentDB; 
               }
             | component_desc_list component_context_list {
                 $$ = theComponentDB;
               }	
             ;

component_desc_list : component_desc_list component_desc {
                      theComponentDB->addComponent($2);
                      $$ = theComponentDB;
                      }
                    | component_desc { 
                      theComponentDB->addComponent($1);
                      $$ = theComponentDB;
                      }
                    ;

component_desc : LABEL STRING value_list_wrapper component_list_wrapper {
                   $$ = createComponentByName($1, $2);
                   if ($$) {
                     if (verbose) printf("read component %s %s\n", $1, $2);
                     $$->readValues($3);
                     $$->dependencyRefs = $4;
                   } else {
                     printf("bad component name %s %s\n", $1, $2);
                     numErrors++;
                   }
                 }

value_list_wrapper : '{' value_list '}' { $$ = $2; }
                   | '{' '}' { $$ = NULL; }
                   ;

value_list : value_list name_value {
               $2->next = $1;
               $$ = $2;                          
             }
           | name_value {
               $$ = $1;             
               $$->next = NULL;
             }
           ;

name_value : LABEL '=' value ';' { $$ = $3; strncpy($$->name, $1, 32); };

value : DOUBLE {
          $$ = new symbolTableEntry;
          $$->dval = $1;
          $$->type = symbolTableEntry::SYM_DOUBLE;
          $$->next = NULL;
        }
      | INT {
          $$ = new symbolTableEntry;
          $$->ival = $1;
          $$->type = symbolTableEntry::SYM_INT;
          $$->next = NULL;
        }
      | STRING {
          $$ = new symbolTableEntry;
          strncpy($$->val, $1, 32);
          $$->type = symbolTableEntry::SYM_STRING;
          $$->next = NULL;
        }
      ;

component_context_list : component_context_list component_context {
                           theComponentDB->addContext($2);
                           $$ = theComponentDB;
                         }
                       | component_context {
                           theComponentDB->addContext($1);
                           $$ = theComponentDB;
                         }
                       ;

component_context : CONTEXT LABEL '{' param_component_lists '}'{
                      $$ = new componentContext;
                      strncpy($$->ctxName, $2, 32); 
                      if (!$$->setComponentLists(&tempComponentLists)) {
                        numErrors++;
                      }
                      tempComponentLists.clear();
                    }
                  ;

param_component_lists : param_component_lists param_component_list {
                          $$ = $2;
                        }
                      | param_component_list {
                          $$ = $1;
                        }
                      ;

param_component_list : PARAMETER INT '{' component_list_defn '}' {
                         $$ = new componentListWrapper($2, $4);
                         tempComponentLists.addPtr($$); 
                         sprintf($4->name, "<param %d>", $2);
                       }
                     | PARAMETER INT STRING ';' {
                         $$ = new componentListWrapper($2,
                                theComponentDB->getComponentListByName($3));
                         tempComponentLists.addPtr($$); 
                         if (!$$) {
                           printf("No componentList '%s'\n", $3);
                           numErrors++;
                         }	
                       }
                     ;

component_list_list : component_list_list component_list_defn {
                      }
                    | component_list_defn {
                      }
                    ;

component_list_defn : COMPONENT_LIST STRING component_list_wrapper {
                      $$ = new componentList($3);
	              strncpy($$->name, $2, 32);
                      theComponentDB->addComponentList($$);
                    }

component_list_wrapper : '{' component_list '}' { $$ = $2; }
                       | '{' '}' { $$ = NULL; }
                       ;





component_list : component_list component_ref {
                   $$ = $2;
	           $$->next = $1;
                 }
               | component_ref {
                   $$ = $1;
                 }
               ;

component_ref : LABEL STRING ';' { $$ = new symbolTableEntry;
                           strncpy($$->name, $1, 32);
                           strncpy($$->val, $2, 32);
                           $$->next = NULL;
	                   $$->type = symbolTableEntry::SYM_STRING;
                         };


%%

componentDB *parseComponentFile(const char *filename, int Verbose) {
  extern FILE *compDBin;
  verbose = Verbose;

  compDBin = fopen(filename, "r");

  if (!compDBin) {
    printf("unable to open component DB file %s\n", filename);
    return NULL;
  } 
  printf("parsing component DB file %s\n", filename);

  numErrors = numWarnings = 0;

  theComponentDB = new componentDB;
  tempComponentLists.clear();

  if (compDBparse()) {
    numErrors++;
  }	

  if (Verbose || numErrors || numWarnings) {
    printf("\n---------------------\n%d errors, %d warnings\n", 
           numErrors, numWarnings);
  }
  if (numErrors > 0) return NULL;

  theComponentDB->buildTables();	

  return theComponentDB;
}

void compDBerror(const char *msg) {
  printf("%s\n", msg);
}

extern "C" {
int compDBwrap(void) {
  return 1;
}
};

