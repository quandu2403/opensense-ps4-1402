#include "opensense.h"
#include <stdarg.h>
#include <stdio.h>
#ifdef DEBUG
#define DBG_CH 0
// So this was a mistake i actaully made
// So calling sceKernelDebugOutText directly linked it through the PLT [Procedure Linkage Table.],
// GoldHEN leaves .got.plt's link map and resolver NULL, so the first call
// JUMPED THROUGH NULL AND CRASHED!!!
typedef int (*os_debug_out_text_fn)(int, const char *);
static os_debug_out_text_fn s_debug_out_text;
static bool s_debug_resolved;

static void
resolve_debug_out_text(void)
{
    if (s_debug_resolved)
        return;
    s_debug_resolved = true;
    os_dlsym(0x2001, "sceKernelDebugOutText", (void **)&s_debug_out_text);
}

void
dbg(const char *fmt, ...)
{
    char msg[512];
    va_list ap;
    int n;

    resolve_debug_out_text();
    if (!s_debug_out_text)
        return;

    va_start(ap, fmt);
    n = vsnprintf(msg, sizeof(msg) - 2, fmt, ap);
    va_end(ap);
    if (n < 0)
        return;
    if ((size_t)n > sizeof(msg) - 2)
        n = (int)sizeof(msg) - 2;
    msg[n++] = '\n';
    msg[n] = '\0';
    s_debug_out_text(DBG_CH, msg);
}
#endif
