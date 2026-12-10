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
#define DUALSENSE_EDGE_PID 0x0DF2
#define TM_VID 0x044F
#define TM_PID 0x1000

#define OS_MAX_PADS 4
#define OS_BUTTON_SHARE 0x0001u
#define OS_BUTTON_PS 0x010000u

long os_syscall(long number, long a, long b, long c,
    long d, long e, long f);
int os_open(const char *path, int flags, int mode);
int os_mkdir(const char *path, int mode);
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
#define DIAG_N(counter, max, ...)   \
    do                              \
    {                               \
        if ((counter) < (max))      \
        {                           \
            (counter)++;            \
            dbg(__VA_ARGS__);       \
            os_notify(__VA_ARGS__); \
        }                           \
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

#define OS_CAPSCAN_MAX_HITS 16

typedef struct
{
    uint32_t ctx_off;
    uint32_t link_off;
    uint64_t bt_addr;
    uint16_t vid;
    uint16_t pid;
    uint32_t capacity;
    uint8_t source;         // 1 = 0x2612550, 2 = bthid RIP-rel global, 3 = 0x2610000..0x2614000
    uint8_t addr_matched;   // 1 if link + 0x30 == target_address
    uint8_t vidpid_matched; // 1 if DualSense VID/PID
    uint8_t pad0;
} OsCapScanHit;

typedef struct
{
    uint64_t target_address;
    uint32_t allowlist_vid0;
    uint32_t primary_ctx_valid;
    uint32_t rip_globals_checked;
    uint32_t range_ptrs_checked;
    uint32_t hit_count;
    OsCapScanHit hits[OS_CAPSCAN_MAX_HITS];
} OsCapScanReport;

typedef struct
{
    uint64_t address;
    uint32_t restore;
    uint32_t original;
    uint32_t matched_ctx_off;
    uint32_t matched_link_off;
} OsCapPatchRequest;

int os_patch_apply(void);
int os_cap_scan(uint64_t bt_address, OsCapScanReport *out_report);
int os_cap_patch(uint64_t bt_address, uint32_t *out_orig_cap,
    uint32_t *out_ctx_off, uint32_t *out_link_off);
int os_cap_restore(uint64_t bt_address, uint32_t orig_cap);

// multi-slot virtual DualShock 4 interface (slots 0..OS_MAX_PADS-1)
int os_vpad_init(void);
int os_vpad_open_slot(int slot);
bool os_vpad_is_open_slot(int slot);
void os_vpad_close_slot(int slot);
void os_vpad_close_all(void);
void os_vpad_pump(void);
int os_vpad_send_slot_at(int slot, const void *pad_data, uint64_t now);
int os_vpad_get_rumble_slot(int slot, uint8_t *large, uint8_t *small, uint8_t color[3]);

// single-slot convenience wrappers (slot 0)
int os_vpad_open(void);
bool os_vpad_is_open(void);
void os_vpad_close(void);
int os_vpad_send_at(const void *pad_data, uint64_t now);
int os_vpad_get_rumble(uint8_t *large, uint8_t *small, uint8_t color[3]);

// bluetooth daemon interface
int os_bt_init(void);
int os_bt_poll(void);
void os_bt_send_rumble_slot(int slot, uint8_t large, uint8_t small, const uint8_t color[3]);
void os_bt_send_rumble(uint8_t large, uint8_t small, const uint8_t color[3]);
bool os_bt_connected(void);

static inline uint32_t
os_abs_diff_u8(uint8_t a, uint8_t b)
{
    return (a > b) ? (uint32_t)(a - b) : (uint32_t)(b - a);
}

// per-controller decoder state (IMU orientation, gyro bias, battery, shortcut de-ghosting)
typedef struct
{
    float quat[4];
    float gyro_bias[3];
    uint32_t stationary_count;
    uint32_t last_sensor_ts;
    uint64_t last_decode_us;
    uint8_t battery_pct;
    uint8_t battery_state; // 0 = discharging, 1 = charging, 2 = full
    bool battery_valid;
    bool has_sensor_ts;
    bool share_combo_active;
} OsDsState;

uint32_t os_ds_crc32(uint8_t prefix, const uint8_t *data, size_t len);
void os_ds_state_init(OsDsState *st);
void os_ds_decode_ex(OsDsState *st, const uint8_t *data, size_t len,
    uint64_t now_us, OrbisPadData *pad);
void os_ds_decode(const uint8_t *data, size_t len, OrbisPadData *pad);

#ifdef OS_HOST_TEST
void os_test_set_kernel_env(uint8_t *kbuf, size_t ksize);
#endif

#endif
