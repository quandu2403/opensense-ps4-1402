#ifndef OPENSENSE_H
#define OPENSENSE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <orbis/_types/pad.h>
// dualsense over sony's ids, plus the thrustmaster pair,
// so the kernel allowlist scan has both endpoints of the patch
#define SONY_VID 0x054C
#define DUALSENSE_PID 0x0CE6
#define TM_VID 0x044F
#define TM_PID 0x1000
long os_syscall(long number, long a, long b, long c,
    long d, long e, long f);
int os_open(const char *path, int flags, int mode);
int os_read(int fd, void *buf, size_t count);
int os_write(int fd, const void *buf, size_t count);
int os_close(int fd);
int os_ioctl(int fd, unsigned long request, void *arg);
long os_kexec(void *func, void *arg, long arg2);
int os_usleep(uint32_t usec);
uint64_t os_time_us(void);
int os_load_prx(const char *path, int *out_handle);
int os_dlsym(int handle, const char *symbol, void **out_addr);
typedef struct
{
    uint64_t ident;
    short filter;
    uint16_t flags;
    uint32_t fflags;
    long data;
    void *udata;
} OsKevent;
typedef struct
{
    long sec;
    long nsec;
} OsKeventTimeout;
int os_kqueue(void);
long os_kevent(int kq, OsKevent *changelist, int nchanges,
    OsKevent *eventlist, int nevents, OsKeventTimeout *timeout);
int os_kernel_init(void);
int os_notify(const char *fmt, ...);
#ifdef DEBUG
void dbg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#define DBG_ONCE(flag, ...)   \
    do                        \
    {                         \
        if (!(flag))          \
        {                     \
            (flag) = true;    \
            dbg(__VA_ARGS__); \
        }                     \
    } while (0)
// log at most `max` times, counter is a static int
#define DBG_N(counter, max, ...)  \
    do                            \
    {                             \
        if ((counter) < (max))    \
        {                         \
            (counter)++;          \
            dbg(__VA_ARGS__);     \
        }                         \
    } while (0)
// same, but also pops an on-screen notification
#define DIAG_N(counter, max, ...)  \
    do                             \
    {                              \
        if ((counter) < (max))     \
        {                          \
            (counter)++;           \
            dbg(__VA_ARGS__);      \
            os_notify(__VA_ARGS__); \
        }                          \
    } while (0)
#else
#define dbg(...) ((void)0)
#define DBG_ONCE(flag, ...) ((void)0)
#define DBG_N(counter, max, ...) ((void)0)
#define DIAG_N(counter, max, ...) ((void)0)
#endif
typedef struct
{
    uint32_t pair_count;
    uint32_t offsets[12];
} OsPatchRequest;
int os_patch_apply(void);
#define OS_BUTTON_SHARE 0x0001u
#define OS_BUTTON_PS 0x010000u
int os_vpad_init(void);
int os_vpad_open(void);
bool os_vpad_is_open(void);
void os_vpad_close(void);
void os_vpad_pump(void);
int os_vpad_send_at(const void *pad_data, uint64_t now);
int os_vpad_get_rumble(uint8_t *large, uint8_t *small, uint8_t color[3]);
int os_bt_init(void);
int os_bt_poll(void);
void os_bt_send_rumble(uint8_t large, uint8_t small, const uint8_t color[3]);
bool os_bt_connected(void);
static inline uint32_t
os_abs_diff_u8(uint8_t a, uint8_t b)
{
    return (a > b) ? (uint32_t)(a - b) : (uint32_t)(b - a);
}
uint32_t os_ds_crc32(uint8_t prefix, const uint8_t *data, size_t len);
void os_ds_decode(const uint8_t *data, size_t len, OrbisPadData *pad);
#endif
