#include "opensense.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#define SYS_READ 3
#define SYS_WRITE 4
#define SYS_OPEN 5
#define SYS_CLOSE 6
#define SYS_KEXEC 11
#define SYS_IOCTL 54
#define SYS_MKDIR 136
#define SYS_CLOCKGETTIME 232
#define SYS_NANOSLEEP 240
#define SYS_DLSYM 591
#define SYS_LOAD_PRX 594
#define SYS_KQUEUE 362
#define SYS_KEVENT 363
#define CLOCK_MONOTONIC_ 4

// libc stub. freebsd defines errno as (*__error()),
// so __error() has to return a pointer to the int,
// that's how reading and assigning errno both work
static int s_dummy_errno;
int *
__error(void)
{
    return &s_dummy_errno;
}
// link stub for the dynamic tls helper,
// m is really a struct tls_index *: module id + tls offset.
// nothing here does dynamic tls access, NULL is never dereferenced,
// this just keeps the bare link happy
void *
__tls_get_addr(void *m)
{
    (void)m;
    return NULL;
}

// open(2) returns a fd, negative on failure
int
os_open(const char *path, int flags, int mode)
{
    int rc;

    rc = (int)os_syscall(SYS_OPEN, (long)path, flags, mode, 0, 0, 0);
    return rc;
}

// mkdir(2) returns 0 on success, negative errno (e.g. -17 EEXIST) on failure
int
os_mkdir(const char *path, int mode)
{
    return (int)os_syscall(SYS_MKDIR, (long)path, mode, 0, 0, 0, 0);
}
// read(2) returns bytes read, 0 at eof, negative on failure
int
os_read(int fd, void *buf, size_t count)
{
    int rc;

    rc = (int)os_syscall(SYS_READ, fd, (long)buf, (long)count, 0, 0, 0);
    return rc;
}
// write(2) returns bytes written, negative on failure
int
os_write(int fd, const void *buf, size_t count)
{
    int rc;

    rc = (int)os_syscall(SYS_WRITE, fd, (long)buf, (long)count, 0, 0, 0);
    return rc;
}
// close(2), don't close twice, the fd number can get reused
int
os_close(int fd)
{
    int rc;

    rc = (int)os_syscall(SYS_CLOSE, fd, 0, 0, 0, 0, 0);
    return rc;
}
// ioctl(2) is device specific, request is u_long wide like *bsd's cmd
int
os_ioctl(int fd, unsigned long request, void *arg)
{
    int rc;

    rc = (int)os_syscall(SYS_IOCTL, fd, (long)request, (long)arg, 0, 0, 0);
    return rc;
}

static uint64_t
clock_us(long clock_id)
{
    struct
    {
        int64_t sec;
        int64_t nsec;
    } ts;

    ts.sec = 0;
    ts.nsec = 0;
    os_syscall(SYS_CLOCKGETTIME, clock_id, (long)&ts, 0, 0, 0, 0);
    return (uint64_t)ts.sec * 1000000ull + (uint64_t)ts.nsec / 1000ull;
}

long
os_kexec(void *func, void *arg, long arg2)
{
    long rc;

    rc = os_syscall(SYS_KEXEC, (long)func, (long)arg, arg2, 0, 0, 0);
    return rc;
}

int
os_usleep(uint32_t usec)
{
    struct
    {
        int64_t sec;
        int64_t nsec;
    } req;
    int rc;

    req.sec = (int64_t)(usec / 1000000u);
    req.nsec = (int64_t)(usec % 1000000u) * 1000;
    rc = (int)os_syscall(SYS_NANOSLEEP, (long)&req, 0, 0, 0, 0, 0);
    return rc;
}

uint64_t
os_time_us(void)
{
    return clock_us(CLOCK_MONOTONIC_);
}

int
os_load_prx(const char *path, int *out_handle)
{
    int handle = 0;
    long ret;

    if (!path || !out_handle)
    {
        return -1;
    }

    ret = os_syscall(SYS_LOAD_PRX, (long)path, 0, (long)&handle, 0, 0, 0);

    if (ret >= 0 && handle != 0)
    {
        *out_handle = handle;
        return 0;
    }

    *out_handle = 0;
    return (int)(ret < 0 ? ret : -1);
}

int
os_dlsym(int handle, const char *symbol, void **out_addr)
{
    void *addr = NULL;
    long ret;

    if (!symbol || !out_addr)
    {
        return -1;
    }

    ret = os_syscall(SYS_DLSYM, handle, (long)symbol, (long)&addr, 0, 0, 0);
    if (ret >= 0 && addr != NULL)
    {
        *out_addr = addr;
        return 0;
    }

    *out_addr = NULL;
    return (int)(ret < 0 ? ret : -1);
}

int
os_kqueue(void)
{
    return (int)os_syscall(SYS_KQUEUE, 0, 0, 0, 0, 0, 0);
}

long
os_kevent(int kq, OsKevent *changelist, int nchanges,
    OsKevent *eventlist, int nevents, OsKeventTimeout *timeout)
{
    return os_syscall(SYS_KEVENT, kq, (long)changelist, nchanges,
        (long)eventlist, nevents, (long)timeout);
}

// kernel exports

static int s_kernel_ready;

typedef struct
{
    int32_t type;
    int32_t reqId;
    int32_t priority;
    int32_t msgId;
    int32_t targetId;
    int32_t userId;
    int32_t unk1;
    int32_t unk2;
    int32_t appId;
    int32_t errorNum;
    int32_t unk3;
    uint8_t useIconImageUri;
    char message[1024];
    char iconUri[1024];
    char unk[1024];
} OsNotifyRequest;

typedef int (*os_notify_fn)(int, OsNotifyRequest *, size_t, int);

static os_notify_fn s_send_notify;

int
os_kernel_init(void)
{
    int rc;

    if (s_kernel_ready)
        return 0;
    // goldhen exposes libkernel under dynlib handle 0x2001
    os_dlsym(0x2001, "sceKernelSendNotificationRequest", (void **)&s_send_notify);
    s_kernel_ready = 1;
    rc = s_send_notify ? 0 : -1;
    return rc;
}

int
os_notify(const char *fmt, ...)
{
    OsNotifyRequest req;
    char msg[512];
    va_list ap;

    int rc;

    if (!s_send_notify)
    {
        return -1;
    }

    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    memset(&req, 0, sizeof(req));
    req.targetId = -1;
    strncpy(req.message, msg, sizeof(req.message) - 1);

    rc = s_send_notify(0, &req, sizeof(req), 0);
    return rc;
}
