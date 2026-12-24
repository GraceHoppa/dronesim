/* The few libc pieces the core needs in the browser. Math comes from JavaScript, file output does nothing. */
#ifndef SHIM_H
#define SHIM_H
#include <stddef.h>
#include <stdarg.h>
typedef struct FILE FILE;
#define stdout ((FILE *)0)
#define stderr ((FILE *)0)
int fprintf(FILE *, const char *, ...);
int fputs(const char *, FILE *);
int snprintf(char *, size_t, const char *, ...);
int vsnprintf(char *, size_t, const char *, va_list);
int sscanf(const char *, const char *, ...);
FILE *fopen(const char *, const char *);
int fclose(FILE *);
char *fgets(char *, int, FILE *);
void *calloc(size_t, size_t);
void free(void *);
void *memcpy(void *, const void *, size_t);
void *memset(void *, int, size_t);
size_t strlen(const char *);
size_t strcspn(const char *, const char *);
int strcmp(const char *, const char *);
char *strcpy(char *, const char *);
char *strchr(const char *, int);
int isspace(int);
double sin(double), cos(double), tan(double), asin(double), atan2(double, double), log(double), pow(double, double),
       sqrt(double), fabs(double), hypot(double, double), exp(double), round(double), fmin(double, double), fmax(double, double);
#endif
