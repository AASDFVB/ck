/*
 * stdio.h shim：TinyUSB 的 tusb_common.h 无条件包含 <stdio.h>，
 * 这里提供最小声明（CFG_TUSB_DEBUG=0 时实际不会调用）。
 */
#ifndef _STDIO_H_
#define _STDIO_H_

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

int printf(const char *fmt, ...);
int snprintf(char *s, size_t n, const char *fmt, ...);
int sprintf(char *s, const char *fmt, ...);
int puts(const char *s);

#ifdef __cplusplus
}
#endif

#endif /* _STDIO_H_ */
