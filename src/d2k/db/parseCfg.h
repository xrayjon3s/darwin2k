#ifndef INCparseCfg_h
#define INCparseCfg_h

class configuration;
class module;
class attachment;
class param;
class componentDB;

void writeParameter(param *p, FILE *fp);
void writeAttachment(attachment *att, FILE *fp);
void writeModule(module *m, FILE *fp);
void writeCfg(configuration *cfg, FILE *fp);
int writeCfg(configuration *cfg, const char *filename);

void storeParameter(param *p, char **str);
void storeAttachment(attachment *att, char **str);
void storeModule(module *m, char **str);
void storeCfg(configuration *cfg, char *str);

param *parseParameterString(char **string);
attachment *parseAttachmentString(char **string);
module *parseModuleString(char **string, const componentDB *compDB);
configuration *parseConfigurationStrings(char **strings, 
					 const componentDB *compDB);
configuration *parseConfigurationString(char *string, 
					const componentDB *compDB,
					int numModules,
					int numTaskParams);
configuration *readConfigurationFile(FILE *fp, 
				     const componentDB *compDB);
ptrList *readModuleList(FILE *fp, const componentDB *compDB);
ptrList *readParameterList(char **strings, int np);
ptrList *readParameterList(FILE *fp, int np);

void resetCfgParser(void);


#endif /* INCparseCfg_h */
