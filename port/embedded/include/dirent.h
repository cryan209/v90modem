#ifndef MODEM_EMBEDDED_DIRENT_H
#define MODEM_EMBEDDED_DIRENT_H
typedef struct {int unused;} DIR;
struct dirent {char d_name[256];};
DIR *opendir(const char *p);
struct dirent *readdir(DIR *d);
int closedir(DIR *d);
#endif
