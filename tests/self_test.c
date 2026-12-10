#include "opensense.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// vpad.c & main.c test hooks
extern void os_test_vpad_set_remote(int slot, uint8_t large, uint8_t small,
    uint8_t r, uint8_t g, uint8_t b);
extern const OrbisPadData *os_test_vpad_last_data(int slot, uint32_t *out_count);
extern void os_test_bt_tick_rumble(uint64_t now);
extern void os_test_bt_shutdown(void);
extern int os_test_bt_active_count(void);
extern bool os_test_bt_slot_state(int slot, bool *connected, bool *away,
    bool *cap_patched, uint8_t *bat_pct, uint8_t *bat_state);
extern void os_test_handoff_claim(void);
extern bool os_test_handoff_superseded(void);

static int s_failures;
static int s_assertions;

#define ASSERT_TRUE(cond, msg)                                                \
    do                                                                        \
    {                                                                         \
        s_assertions++;                                                       \
        if (!(cond))                                                          \
        {                                                                     \
            fprintf(stderr, "  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); \
            s_failures++;                                                     \
        }                                                                     \
    } while (0)

#define ASSERT_EQ_INT(a, b, msg)                                                                   \
    do                                                                                             \
    {                                                                                              \
        long long _va = (long long)(a);                                                            \
        long long _vb = (long long)(b);                                                            \
        s_assertions++;                                                                            \
        if (_va != _vb)                                                                            \
        {                                                                                          \
            fprintf(stderr, "  [FAIL] %s:%d: %s (got %lld, expected %lld)\n", __FILE__, __LINE__,  \
                msg, _va, _vb);                                                                    \
            s_failures++;                                                                          \
        }                                                                                          \
    } while (0)

#define ASSERT_NEAR(a, b, eps, msg)                                                                \
    do                                                                                             \
    {                                                                                              \
        double _da = (double)(a);                                                                  \
        double _db = (double)(b);                                                                  \
        s_assertions++;                                                                            \
        if (fabs(_da - _db) > (double)(eps))                                                       \
        {                                                                                          \
            fprintf(stderr, "  [FAIL] %s:%d: %s (got %.6f, expected %.6f)\n", __FILE__, __LINE__,  \
                msg, _da, _db);                                                                    \
            s_failures++;                                                                          \
        }                                                                                          \
    } while (0)

/* =========================================================================
 * Mock Orbis OS Userland / /dev/bt / Virtual Filesystem Layer
 * ========================================================================= */
#define MOCK_FD_BT 10
#define MOCK_FD_KQ 11
#define MOCK_FD_FILE_BASE 20
#define MOCK_MAX_FILES 8

typedef struct
{
    char path[128];
    uint8_t data[2048];
    size_t len;
    bool in_use;
} MockFile;

typedef struct
{
    int file_idx;
    size_t pos;
    bool open;
} MockOpenFd;

typedef struct
{
    uint8_t ev_type;
    uint64_t address;
    uint8_t report[78];
    size_t report_len; // 0 = no report available for GET_REPORT
} MockBtEvent;

typedef struct
{
    uint64_t address;
    uint8_t data[78];
    uint64_t size;
    uint64_t report_id;
} MockSentOutput;

static uint64_t s_mock_now_us = 1000000ull;
static MockFile s_files[MOCK_MAX_FILES];
static MockOpenFd s_open_fds[MOCK_MAX_FILES];
static MockBtEvent s_bt_queue[32];
static int s_bt_q_head;
static int s_bt_q_tail;
static uint8_t s_latest_report_by_slot[8][80];
static long s_latest_report_len[8];
static uint64_t s_latest_report_addr[8];

static MockSentOutput s_sent_outputs[64];
static int s_sent_output_count;
static long s_force_send_ioctl_rc;
static int s_bt_register_calls;
static int s_bt_unregister_calls;
static char s_last_notify[512];
static int s_notify_count;

static void
mock_reset_io(void)
{
    memset(s_files, 0, sizeof(s_files));
    memset(s_open_fds, 0, sizeof(s_open_fds));
    memset(s_bt_queue, 0, sizeof(s_bt_queue));
    memset(s_latest_report_by_slot, 0, sizeof(s_latest_report_by_slot));
    memset(s_latest_report_len, 0, sizeof(s_latest_report_len));
    memset(s_latest_report_addr, 0, sizeof(s_latest_report_addr));
    memset(s_sent_outputs, 0, sizeof(s_sent_outputs));
    s_bt_q_head = 0;
    s_bt_q_tail = 0;
    s_sent_output_count = 0;
    s_force_send_ioctl_rc = 0;
    s_bt_register_calls = 0;
    s_bt_unregister_calls = 0;
    s_last_notify[0] = '\0';
    s_notify_count = 0;
}

static const char *
mock_read_virtual_file(const char *path)
{
    for (int i = 0; i < MOCK_MAX_FILES; i++)
    {
        if (s_files[i].in_use && strcmp(s_files[i].path, path) == 0)
            return (const char *)s_files[i].data;
    }
    return NULL;
}

static void
mock_push_bt_event(uint8_t ev_type, uint64_t address, const uint8_t *rep, size_t rep_len)
{
    MockBtEvent *e = &s_bt_queue[s_bt_q_tail % 32];
    e->ev_type = ev_type;
    e->address = address;
    e->report_len = rep_len;
    if (rep && rep_len > 0 && rep_len <= sizeof(e->report))
        memcpy(e->report, rep, rep_len);
    s_bt_q_tail++;
}

int
os_open(const char *path, int flags, int mode)
{
    int fidx = -1;
    (void)mode;

    if (strcmp(path, "/dev/bt") == 0)
        return MOCK_FD_BT;

    for (int i = 0; i < MOCK_MAX_FILES; i++)
    {
        if (s_files[i].in_use && strcmp(s_files[i].path, path) == 0)
        {
            fidx = i;
            break;
        }
    }
    if (fidx < 0)
    {
        if (!(flags & 0x0200)) // O_CREAT
            return -2;
        for (int i = 0; i < MOCK_MAX_FILES; i++)
        {
            if (!s_files[i].in_use)
            {
                s_files[i].in_use = true;
                strncpy(s_files[i].path, path, sizeof(s_files[i].path) - 1);
                fidx = i;
                break;
            }
        }
    }
    if (fidx < 0)
        return -12;
    if (flags & 0x0400) // O_TRUNC
    {
        memset(s_files[fidx].data, 0, sizeof(s_files[fidx].data));
        s_files[fidx].len = 0;
    }
    for (int i = 0; i < MOCK_MAX_FILES; i++)
    {
        if (!s_open_fds[i].open)
        {
            s_open_fds[i].open = true;
            s_open_fds[i].file_idx = fidx;
            s_open_fds[i].pos = 0;
            return MOCK_FD_FILE_BASE + i;
        }
    }
    return -24;
}

int
os_mkdir(const char *path, int mode)
{
    (void)path;
    (void)mode;
    return 0;
}

int
os_read(int fd, void *buf, size_t count)
{
    if (fd == MOCK_FD_BT)
    {
        uint8_t *out = (uint8_t *)buf;
        size_t written = 0;
        while (s_bt_q_head < s_bt_q_tail && written + 16 <= count)
        {
            MockBtEvent *e = &s_bt_queue[s_bt_q_head % 32];
            s_bt_q_head++;
            memset(out + written, 0, 16);
            out[written] = e->ev_type;
            for (unsigned i = 0; i < 8; i++)
                out[written + 8 + i] = (uint8_t)((e->address >> (8 * i)) & 0xFFu);
            written += 16;

            int slot = -1;
            for (int s = 0; s < 8; s++)
            {
                if (s_latest_report_addr[s] == e->address || s_latest_report_addr[s] == 0)
                {
                    slot = s;
                    s_latest_report_addr[s] = e->address;
                    break;
                }
            }
            if (slot >= 0)
            {
                if (e->report_len > 0)
                {
                    s_latest_report_by_slot[slot][0] = (uint8_t)e->report_len;
                    s_latest_report_by_slot[slot][1] = 0x1Fu;
                    memcpy(s_latest_report_by_slot[slot] + 2, e->report, e->report_len);
                    s_latest_report_len[slot] = (long)(e->report_len + 2);
                }
                else
                {
                    s_latest_report_len[slot] = -2;
                }
            }
        }
        return (int)written;
    }

    if (fd >= MOCK_FD_FILE_BASE && fd < MOCK_FD_FILE_BASE + MOCK_MAX_FILES)
    {
        MockOpenFd *ofd = &s_open_fds[fd - MOCK_FD_FILE_BASE];
        MockFile *f;
        size_t avail;
        if (!ofd->open)
            return -9;
        f = &s_files[ofd->file_idx];
        avail = f->len > ofd->pos ? (f->len - ofd->pos) : 0;
        if (count > avail)
            count = avail;
        if (count > 0)
            memcpy(buf, f->data + ofd->pos, count);
        ofd->pos += count;
        return (int)count;
    }
    return -9;
}

int
os_write(int fd, const void *buf, size_t count)
{
    if (fd == MOCK_FD_BT)
        return (int)count;
    if (fd >= MOCK_FD_FILE_BASE && fd < MOCK_FD_FILE_BASE + MOCK_MAX_FILES)
    {
        MockOpenFd *ofd = &s_open_fds[fd - MOCK_FD_FILE_BASE];
        MockFile *f;
        if (!ofd->open)
            return -9;
        f = &s_files[ofd->file_idx];
        if (ofd->pos + count >= sizeof(f->data))
            count = sizeof(f->data) - 1 - ofd->pos;
        memcpy(f->data + ofd->pos, buf, count);
        ofd->pos += count;
        if (ofd->pos > f->len)
            f->len = ofd->pos;
        f->data[f->len] = '\0';
        return (int)count;
    }
    return -9;
}

int
os_close(int fd)
{
    if (fd >= MOCK_FD_FILE_BASE && fd < MOCK_FD_FILE_BASE + MOCK_MAX_FILES)
        s_open_fds[fd - MOCK_FD_FILE_BASE].open = false;
    return 0;
}

int
os_ioctl(int fd, unsigned long request, void *arg)
{
    (void)fd;
    if (request == 0x8004622Bul)
    {
        s_bt_register_calls++;
        return 0;
    }
    if (request == 0x8004622Cul)
    {
        s_bt_unregister_calls++;
        return 0;
    }
    if (request == 0x80206233ul) // GET_REPORT
    {
        struct
        {
            uint64_t address;
            void *buffer;
            uint64_t capacity;
            uint64_t reserved;
        } *r = arg;
        for (int s = 0; s < 8; s++)
        {
            if (s_latest_report_addr[s] == r->address)
            {
                long len = s_latest_report_len[s];
                if (len > 0 && (uint64_t)len <= r->capacity)
                    memcpy(r->buffer, s_latest_report_by_slot[s], (size_t)len);
                return (int)len;
            }
        }
        return -2;
    }
    if (request == 0x80206232ul) // SEND_REPORT
    {
        struct
        {
            uint64_t address;
            void *buffer;
            uint64_t size;
            uint64_t report_id;
        } *r = arg;
        if (s_force_send_ioctl_rc != 0)
            return (int)s_force_send_ioctl_rc;
        if (s_sent_output_count < 64)
        {
            MockSentOutput *so = &s_sent_outputs[s_sent_output_count];
            so->address = r->address;
            so->size = r->size;
            so->report_id = r->report_id;
            if (r->size <= 78)
                memcpy(so->data, r->buffer, (size_t)r->size);
        }
        s_sent_output_count++;
        return 0;
    }
    return -22;
}

long
os_kexec(void *func, void *arg, long arg2)
{
    (void)func;
    (void)arg;
    (void)arg2;
    return -1;
}

int
os_usleep(uint32_t usec)
{
    s_mock_now_us += usec;
    return 0;
}

uint64_t
os_time_us(void)
{
    return s_mock_now_us;
}

int
os_load_prx(const char *path, int *out_handle)
{
    (void)path;
    *out_handle = 1;
    return 0;
}

int
os_dlsym(int handle, const char *symbol, void **out_addr)
{
    (void)handle;
    (void)symbol;
    *out_addr = NULL;
    return -1;
}

int
os_kqueue(void)
{
    return MOCK_FD_KQ;
}

long
os_kevent(int kq, OsKevent *changelist, int nchanges,
    OsKevent *eventlist, int nevents, OsKeventTimeout *timeout)
{
    (void)kq;
    (void)changelist;
    (void)eventlist;
    (void)timeout;
    if (nchanges > 0)
        return 0;
    if (nevents > 0)
        return (s_bt_q_head < s_bt_q_tail) ? 1 : 0;
    return 0;
}

int
os_kernel_init(void)
{
    return 0;
}

int
os_notify(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s_last_notify, sizeof(s_last_notify), fmt, ap);
    va_end(ap);
    s_notify_count++;
    return 0;
}

#ifdef DEBUG
void
dbg(const char *fmt, ...)
{
    (void)fmt;
}
#endif

/* =========================================================================
 * Synthetic Orbis OS Kernel Memory Image Builder
 * ========================================================================= */
#define FAKE_KERNEL_SIZE 0x03000000u // 48 MB
#define FAKE_HEAP_CTX_OFF 0x02900000u
#define FAKE_HEAP_DEV_BASE 0x02940000u

static void
write_cmp_eax_imm32(uint8_t *kbuf, uint32_t imm_off, uint32_t val)
{
    kbuf[imm_off - 1] = 0x3Du; // cmp eax, imm32
    memcpy(kbuf + imm_off, &val, 4);
}

static void
write_cmp_qword_rip_rel_zero(uint8_t *kbuf, uint32_t insn_off, uint32_t target_off)
{
    int32_t disp = (int32_t)target_off - (int32_t)(insn_off + 8u);
    kbuf[insn_off + 0] = 0x48u;
    kbuf[insn_off + 1] = 0x83u;
    kbuf[insn_off + 2] = 0x3Du; // cmp qword ptr [rip + disp32], 0
    memcpy(kbuf + insn_off + 3, &disp, 4);
    kbuf[insn_off + 7] = 0x00u;
}

static void
populate_fake_kernel_allowlist(uint8_t *kbuf)
{
    // FW 13.52/14.02 style isolated pre-cluster decoy + 5-pair bthid cluster
    static const uint32_t vids[5] = {0x5B1616u, 0x5B1E86u, 0x5B5C48u, 0x5B5FFDu, 0x5B607Bu};
    static const uint32_t pids[5] = {0x5B1646u, 0x5B1EB9u, 0x5B683Au, 0x5B64DEu, 0x5B656Eu};

    write_cmp_eax_imm32(kbuf, 0x59C869u, TM_VID); // isolated decoy 85 KB earlier
    for (int i = 0; i < 5; i++)
    {
        write_cmp_eax_imm32(kbuf, vids[i], TM_VID);
        write_cmp_eax_imm32(kbuf, pids[i], TM_PID);
    }

    // Plant a PAGE_SIZE (0x1000) comparison trap right after VID[2] (+0x200 < +0xBF2)
    write_cmp_eax_imm32(kbuf, 0x5B5E48u, 0x1000u);

    // Plant native DualShock 4 SONY_VID (0x054C) comparisons to test reload robustness
    write_cmp_eax_imm32(kbuf, 0x5B1500u, SONY_VID);
    write_cmp_eax_imm32(kbuf, 0x5B5B00u, SONY_VID);
}

static void
populate_fake_bthid_link(uint8_t *kbuf, uint32_t ctx_global_off, int link_index,
    uint64_t bt_addr, uint16_t vid, uint16_t pid, uint32_t capacity)
{
    uint64_t base = (uint64_t)(uintptr_t)kbuf;
    uint64_t ctx_ptr = base + FAKE_HEAP_CTX_OFF;
    uint64_t dev_ptr = base + FAKE_HEAP_DEV_BASE + (uint64_t)(link_index * 0x100);
    uint32_t link_off = 0x42A8u + (uint32_t)link_index * 0x1588u;
    uint8_t *link = kbuf + FAKE_HEAP_CTX_OFF + link_off;
    uint8_t *dev = kbuf + FAKE_HEAP_DEV_BASE + link_index * 0x100;

    memcpy(kbuf + ctx_global_off, &ctx_ptr, 8);
    memcpy(link + 0x30u, &bt_addr, 8);
    memcpy(link + 0x638u, &dev_ptr, 8);
    memcpy(link + 0x1574u, &capacity, 4);
    memcpy(dev + 0x28u, &vid, 2);
    memcpy(dev + 0x2Au, &pid, 2);
}

static uint32_t
read_fake_link_capacity(const uint8_t *kbuf, int link_index)
{
    uint32_t cap = 0;
    uint32_t link_off = 0x42A8u + (uint32_t)link_index * 0x1588u;
    memcpy(&cap, kbuf + FAKE_HEAP_CTX_OFF + link_off + 0x1574u, 4);
    return cap;
}

static void
build_ds_report_0x31(uint8_t out[78], uint8_t lx, uint8_t ly, uint8_t dpad_face,
    uint8_t btn1, uint8_t btn2, uint32_t sensor_ts,
    int16_t gx, int16_t gy, int16_t gz,
    int16_t ax, int16_t ay, int16_t az,
    bool touch0_active, uint16_t tx, uint16_t ty,
    uint8_t bat_level_0_10, uint8_t bat_state_0_2)
{
    uint32_t crc;
    uint8_t *body = out + 2;

    memset(out, 0, 78);
    out[0] = 0x31u;
    out[1] = 0x02u;
    body[0] = lx;
    body[1] = ly;
    body[2] = 128u;
    body[3] = 128u;
    body[7] = dpad_face;
    body[8] = btn1;
    body[9] = btn2;
    memcpy(body + 11, &sensor_ts, 4);
    memcpy(body + 15, &gx, 2);
    memcpy(body + 17, &gy, 2);
    memcpy(body + 19, &gz, 2);
    memcpy(body + 21, &ax, 2);
    memcpy(body + 23, &ay, 2);
    memcpy(body + 25, &az, 2);

    if (touch0_active)
    {
        body[32] = 0x01u; // active finger id 1
        body[33] = (uint8_t)(tx & 0xFFu);
        body[34] = (uint8_t)(((tx >> 8) & 0x0Fu) | ((ty & 0x0Fu) << 4));
        body[35] = (uint8_t)((ty >> 4) & 0xFFu);
    }
    else
    {
        body[32] = 0x80u;
    }
    body[36] = 0x80u;
    body[52] = (uint8_t)((bat_level_0_10 & 0x0Fu) | ((bat_state_0_2 & 0x0Fu) << 4));

    crc = os_ds_crc32(0xA1u, out, 74);
    for (unsigned i = 0; i < 4; i++)
        out[74 + i] = (uint8_t)(crc >> (8 * i));
}

/* =========================================================================
 * Individual Test Suites
 * ========================================================================= */
static void
test_crc32_and_decoder(void)
{
    uint8_t rep[78];
    OrbisPadData pad;
    OsDsState st;

    printf("[1/5] Testing CRC32, Touchpad clamping, Share de-ghosting, 6-axis IMU & Battery...\n");

    os_ds_state_init(&st);
    build_ds_report_0x31(rep, 128, 128, 8, 0, 0, 0,
        25, -18, 12, // small stationary MEMS bias
        0, 8192, 0,  // +1g resting flat on Y
        true, 3500, 2000, // out-of-bounds 12-bit touch -> must clamp to 1919x941
        7, 1);       // 75% Charging

    ASSERT_EQ_INT(os_ds_crc32(0xA1u, rep, 74),
        (uint32_t)rep[74] | ((uint32_t)rep[75] << 8) | ((uint32_t)rep[76] << 16) | ((uint32_t)rep[77] << 24),
        "CRC32 round-trip matches");

    // Feed 120 stationary frames to verify MEMS gyro bias auto-calibration settles to 0 rad/s
    for (uint32_t i = 0; i < 120; i++)
    {
        build_ds_report_0x31(rep, 128, 128, 8, 0, 0, i * 12000u,
            25, -18, 12, 0, 8192, 0, true, 3500, 2000, 7, 1);
        os_ds_decode_ex(&st, rep + 2, 76, 1000000ull + i * 4000ull, &pad);
    }

    ASSERT_EQ_INT(pad.touch.fingers, 1, "1 active touch contact");
    ASSERT_EQ_INT(pad.touch.touch[0].x, 1919, "Touch X clamped to 1919");
    ASSERT_EQ_INT(pad.touch.touch[0].y, 941, "Touch Y clamped to 941");
    ASSERT_EQ_INT(st.battery_pct, 75, "Battery 75%");
    ASSERT_EQ_INT(st.battery_state, 1, "Battery state Charging");

    // Verify vel = acceleration (g) and acell = angularVelocity (rad/s) == 0 at rest!
    ASSERT_NEAR(pad.vel.x, 0.0f, 0.01f, "Resting accel X = 0g");
    ASSERT_NEAR(pad.vel.y, 1.0f, 0.01f, "Resting accel Y = +1g");
    ASSERT_NEAR(pad.vel.z, 0.0f, 0.01f, "Resting accel Z = 0g");
    ASSERT_NEAR(pad.acell.x, 0.0f, 0.005f, "Auto-calibrated resting gyro X = 0 rad/s");
    ASSERT_NEAR(pad.acell.y, 0.0f, 0.005f, "Auto-calibrated resting gyro Y = 0 rad/s (no -1 rad/s bug)");
    ASSERT_NEAR(pad.acell.z, 0.0f, 0.005f, "Auto-calibrated resting gyro Z = 0 rad/s");
    ASSERT_NEAR(pad.quat.w, 1.0f, 0.02f, "Resting quaternion W = 1");

    // Rotate 90 deg/s around Y (yaw) for 0.5 seconds (125 frames @ 4 ms = 12000 ticks of 0.333 us)
    // 90 deg/s = 1474.56 LSB (+25 bias = 1500 LSB) -> ~45 deg yaw -> qy ≈ sin(22.5 deg) = 0.3827
    for (uint32_t i = 120; i < 245; i++)
    {
        build_ds_report_0x31(rep, 128, 128, 8, 0, 0, i * 12000u,
            25, 1500, 12, 0, 8192, 0, false, 0, 0, 10, 2);
        os_ds_decode_ex(&st, rep + 2, 76, 1000000ull + i * 4000ull, &pad);
    }
    ASSERT_NEAR(pad.acell.y, 1.5708f, 0.05f, "Yaw angular velocity ~ pi/2 rad/s in pad.acell.y");
    ASSERT_NEAR(pad.quat.y, 0.3827f, 0.03f, "Integrated 45-deg yaw quaternion qy ~ sin(22.5 deg)");
    ASSERT_NEAR(sqrtf(pad.quat.x * pad.quat.x + pad.quat.y * pad.quat.y +
        pad.quat.z * pad.quat.z + pad.quat.w * pad.quat.w), 1.0f, 0.001f, "Quaternion stays unit norm");
    ASSERT_EQ_INT(st.battery_pct, 100, "Full battery = 100%");

    // Test Share + Down -> PS shortcut AND release de-ghosting
    build_ds_report_0x31(rep, 128, 128, 4 /* Down */, 0x10 /* Share */, 0, 3000000u,
        0, 0, 0, 0, 8192, 0, false, 0, 0, 5, 0);
    os_ds_decode_ex(&st, rep + 2, 76, 2100000ull, &pad);
    ASSERT_EQ_INT(pad.buttons, OS_BUTTON_PS, "Share + Down translates to PS button");

    // Release Down while Share is still held -> Share MUST be suppressed (no accidental Share menu!)
    build_ds_report_0x31(rep, 128, 128, 8 /* neutral dpad */, 0x10 /* Share still held */, 0, 3012000u,
        0, 0, 0, 0, 8192, 0, false, 0, 0, 5, 0);
    os_ds_decode_ex(&st, rep + 2, 76, 2104000ull, &pad);
    ASSERT_EQ_INT(pad.buttons, 0, "De-ghosting suppresses trailing Share press on combo release");

    // Release Share completely -> next standalone Share press works normally
    build_ds_report_0x31(rep, 128, 128, 8, 0x00, 0, 3024000u,
        0, 0, 0, 0, 8192, 0, false, 0, 0, 5, 0);
    os_ds_decode_ex(&st, rep + 2, 76, 2108000ull, &pad);
    build_ds_report_0x31(rep, 128, 128, 8, 0x10, 0, 3036000u,
        0, 0, 0, 0, 8192, 0, false, 0, 0, 5, 0);
    os_ds_decode_ex(&st, rep + 2, 76, 2112000ull, &pad);
    ASSERT_EQ_INT(pad.buttons, OS_BUTTON_SHARE, "Standalone Share press works after full release");
}

static void
test_kernel_allowlist_and_capacity(uint8_t *kbuf)
{
    uint32_t trap_val = 0, patched_vid = 0, patched_pid = 0;
    OsCapScanReport rep;
    uint32_t orig_cap = 0, ctx_off = 0, link_off = 0;
    uint64_t test_mac = 0x0000AABBCCDDEEFFull;

    printf("[2/5] Testing Ring-0 Allowlist AOB patch, PAGE_SIZE trap safety & 9090 reload...\n");
    memset(kbuf, 0, FAKE_KERNEL_SIZE);
    os_test_set_kernel_env(kbuf, FAKE_KERNEL_SIZE);
    populate_fake_kernel_allowlist(kbuf);

    ASSERT_EQ_INT(os_patch_apply(), 0, "1st os_patch_apply succeeds");
    memcpy(&patched_vid, kbuf + 0x5B5C48u, 4);
    memcpy(&patched_pid, kbuf + 0x5B683Au, 4);
    memcpy(&trap_val, kbuf + 0x5B5E48u, 4);
    ASSERT_EQ_INT(patched_vid, SONY_VID, "Pair 2 VID patched to 0x054C");
    ASSERT_EQ_INT(patched_pid, DUALSENSE_PID, "Pair 2 PID (+0xBF2) patched to 0x0CE6");
    ASSERT_EQ_INT(trap_val, 0x1000u, "PAGE_SIZE (0x1000) trap instruction untouched!");

    // 2nd run without reboot (9090 reload recovery via scan_already_patched)
    ASSERT_EQ_INT(os_patch_apply(), 0, "2nd os_patch_apply (already patched reload) succeeds");

    printf("[3/5] Testing Ring-0 Read-Only Capacity Scanner (primary, RIP-rel .text, & range)...\n");

    // Case A: Primary offset 0x2612550
    populate_fake_bthid_link(kbuf, 0x02612550u, 2, test_mac, SONY_VID, DUALSENSE_PID, 22u);
    ASSERT_EQ_INT(os_cap_scan(test_mac, &rep), 0, "os_cap_scan primary succeeds");
    ASSERT_EQ_INT(rep.hit_count, 1, "Found 1 matching link at 0x2612550");
    ASSERT_EQ_INT(rep.hits[0].source, 1, "Matched via primary source=1");
    ASSERT_EQ_INT(rep.hits[0].ctx_off, 0x02612550u, "ctx_off == 0x2612550");
    ASSERT_EQ_INT(rep.hits[0].capacity, 22, "Read capacity == 22");
    ASSERT_EQ_INT(rep.range_ptrs_checked, 0, "Early stop: primary hit skips blind .bss range walk!");
    ASSERT_EQ_INT(read_fake_link_capacity(kbuf, 2), 22, "Read-only scan left capacity unmodified");

    // Case B: FW 14.02 simulated .bss shift OUTSIDE 0x2610000..0x2614000 (at 0x2628800),
    // discovered via bthid .text RIP-relative CMP qword ptr [rip+disp32], 0 instruction!
    memset(kbuf + 0x02610000u, 0, 0x20000u);
    memset(kbuf + FAKE_HEAP_CTX_OFF, 0, 0x20000u);
    populate_fake_bthid_link(kbuf, 0x02628800u, 3, test_mac, SONY_VID, DUALSENSE_PID, 22u);
    write_cmp_qword_rip_rel_zero(kbuf, 0x5B2000u, 0x02628800u);

    ASSERT_EQ_INT(os_cap_scan(test_mac, &rep), 0, "os_cap_scan RIP-relative CMP succeeds");
    ASSERT_EQ_INT(rep.hit_count, 1, "Found shifted bthid context via .text RIP-rel");
    ASSERT_EQ_INT(rep.hits[0].source, 2, "Matched via RIP-relative source=2");
    ASSERT_EQ_INT(rep.hits[0].ctx_off, 0x02628800u, "Discovered shifted ctx_off == 0x2628800");
    ASSERT_EQ_INT(rep.range_ptrs_checked, 0, "Early stop: RIP-rel hit skips blind .bss range walk!");
    ASSERT_EQ_INT(read_fake_link_capacity(kbuf, 3), 22, "Read-only scan left capacity at 22");

    printf("[4/5] Testing Ring-0 Guarded Capacity Patch (22 -> 78) and Restore (78 -> 22)...\n");
    ASSERT_EQ_INT(os_cap_patch(test_mac, &orig_cap, &ctx_off, &link_off), 0, "os_cap_patch succeeds on RIP-rel shifted ctx");
    ASSERT_EQ_INT(orig_cap, 22, "Recorded original capacity == 22");
    ASSERT_EQ_INT(ctx_off, 0x02628800u, "Patched shifted ctx_off == 0x2628800");
    ASSERT_EQ_INT(read_fake_link_capacity(kbuf, 3), 78, "Kernel link capacity raised to 78");

    ASSERT_EQ_INT(os_cap_restore(test_mac, orig_cap), 0, "os_cap_restore succeeds");
    ASSERT_EQ_INT(read_fake_link_capacity(kbuf, 3), 22, "Kernel link capacity restored to 22");
}

static void
test_daemon_integration(uint8_t *kbuf)
{
    static const uint64_t macs[4] = {
        0x0000112233445501ull,
        0x0000112233445502ull,
        0x0000112233445503ull,
        0x0000112233445504ull};
    uint8_t rep01_9b[9] = {0x01u, 128u, 128u, 128u, 128u, 0x28u /* Cross + neutral dpad */, 0x04u /* L2 digital */, 0x00u, 0x00u};
    uint8_t rep31[78];
    const OrbisPadData *vdata;
    uint32_t icount = 0;

    printf("[5/5] Testing End-to-End 4-Controller Daemon, PS Pulse, LEDs, Battery & Reconnect...\n");

    mock_reset_io();
    memset(kbuf, 0, FAKE_KERNEL_SIZE);
    os_test_set_kernel_env(kbuf, FAKE_KERNEL_SIZE);
    populate_fake_kernel_allowlist(kbuf);
    for (int i = 0; i < 4; i++)
        populate_fake_bthid_link(kbuf, 0x02612550u, i, macs[i], SONY_VID, DUALSENSE_PID, 22u);

    ASSERT_EQ_INT(os_vpad_init(), 0, "os_vpad_init ok");
    ASSERT_EQ_INT(os_bt_init(), 0, "os_bt_init ok");
    ASSERT_EQ_INT(s_bt_register_calls, 1, "/dev/bt VID/PID registered");

    // Connect P1 with 9-byte simple 0x01 report first, then P1..P4 with 78-byte 0x31 reports
    mock_push_bt_event(0x18u, macs[0], NULL, 0);
    mock_push_bt_event(0x1Fu, macs[0], rep01_9b, 9);
    os_bt_poll();

    vdata = os_test_vpad_last_data(0, &icount);
    ASSERT_TRUE(os_vpad_is_open_slot(0), "P1 virtual pad opened");
    ASSERT_EQ_INT(vdata->analogButtons.l2, 255, "9-byte 0x01 digital L2 mapped to analog 255");
    ASSERT_TRUE((vdata->buttons & OS_BUTTON_PS) != 0, "120 ms PS button pulse preserved on incoming report!");
    ASSERT_TRUE((vdata->buttons & ORBIS_PAD_BUTTON_CROSS) != 0, "Cross button preserved alongside PS pulse");

    // Advance 130 ms -> PS button pulse must release cleanly while preserving sticks
    s_mock_now_us += 130000ull;
    os_vpad_pump();
    vdata = os_test_vpad_last_data(0, &icount);
    ASSERT_TRUE((vdata->buttons & OS_BUTTON_PS) == 0, "PS button pulse released after 120 ms");

    // Connect all 4 DualSense controllers simultaneously with 0x31 reports
    for (int i = 0; i < 4; i++)
    {
        os_test_vpad_set_remote(i, (uint8_t)(10 * (i + 1)), (uint8_t)(5 * (i + 1)),
            (uint8_t)(i == 1 ? 60 : 0), (uint8_t)(i == 2 ? 60 : 0), (uint8_t)(i == 0 ? 60 : 40));
        build_ds_report_0x31(rep31, (uint8_t)(100 + i * 10), 128, 8, 0, 0, 24000u,
            0, 0, 0, 0, 8192, 0, false, 0, 0, (uint8_t)(8 - i * 2), 0);
        mock_push_bt_event(0x1Fu, macs[i], rep31, 78);
    }
    os_bt_poll();
    ASSERT_EQ_INT(os_test_bt_active_count(), 4, "All 4 DualSense controllers active simultaneously");

    s_mock_now_us += 25000ull;
    os_test_bt_tick_rumble(s_mock_now_us);
    s_mock_now_us += 25000ull;
    os_test_bt_tick_rumble(s_mock_now_us);

#if defined(OS_CAPSCAN)
    {
        const char *scan_txt = mock_read_virtual_file("/data/GoldHEN/plugins/opensense-capscan.txt");
        ASSERT_TRUE(scan_txt != NULL, "opensense-capscan.txt written in CAPSCAN mode");
        if (scan_txt)
        {
            ASSERT_TRUE(strstr(scan_txt, "hit_count=4") != NULL || strstr(scan_txt, "vid=0x054C pid=0x0CE6 cap=22") != NULL,
                "capscan report contains DualSense link hits");
            ASSERT_TRUE(strstr(scan_txt, "112233") == NULL, "Full BT MAC upper bytes redacted in capscan file");
        }
        ASSERT_EQ_INT(read_fake_link_capacity(kbuf, 0), 22, "CAPSCAN mode never modified kernel capacity");
        ASSERT_EQ_INT(s_sent_output_count, 0, "CAPSCAN mode sent 0 output reports");
    }
#elif defined(OS_DIAG_NO_OUTPUT)
    ASSERT_TRUE(mock_read_virtual_file("/data/GoldHEN/plugins/opensense-status.txt") != NULL,
        "Status file written in NO_OUTPUT mode");
    ASSERT_EQ_INT(read_fake_link_capacity(kbuf, 0), 22, "NO_OUTPUT mode never modified kernel capacity");
    ASSERT_EQ_INT(s_sent_output_count, 0, "NO_OUTPUT mode sent 0 output reports");
#else
    {
        static const uint8_t expected_leds[4] = {0x04u, 0x0Au, 0x15u, 0x1Bu};
        bool seen_led[4] = {false, false, false, false};

        for (int i = 0; i < 4; i++)
            ASSERT_EQ_INT(read_fake_link_capacity(kbuf, i), 78, "All 4 kernel link capacities raised to 78");

        ASSERT_TRUE(s_sent_output_count >= 8, "Handshake + rumble/LED 0x31 output packets sent for 4 pads");
        for (int k = 0; k < s_sent_output_count; k++)
        {
            const MockSentOutput *so = &s_sent_outputs[k];
            uint32_t crc_exp = (uint32_t)so->data[74] | ((uint32_t)so->data[75] << 8) |
                ((uint32_t)so->data[76] << 16) | ((uint32_t)so->data[77] << 24);
            ASSERT_EQ_INT(os_ds_crc32(0xA2u, so->data, 74), crc_exp, "Outgoing 0x31 packet has valid 0xA2 CRC32");
            if (so->data[4] == 0x14u)
            {
                for (int p = 0; p < 4; p++)
                {
                    if (so->address == macs[p] && so->data[46] == expected_leds[p])
                        seen_led[p] = true;
                }
            }
        }
        for (int p = 0; p < 4; p++)
            ASSERT_TRUE(seen_led[p], "Player indicator LED pattern matched P1..P4");

        // Test 0x802F3707 capacity-rejection fail-safe on SEND_REPORT -> must immediately
        // lock out further output sends while keeping input streaming alive!
        {
            int before_sends;
            s_force_send_ioctl_rc = (long)(int32_t)0x802F3707u;
            os_test_vpad_set_remote(0, 99, 99, 10, 20, 30);
            s_mock_now_us += 30000ull;
            os_test_bt_tick_rumble(s_mock_now_us); // triggers 0x802F3707 -> disables output on P1
            before_sends = s_sent_output_count;
            s_force_send_ioctl_rc = 0;
            os_test_vpad_set_remote(0, 120, 120, 30, 20, 10);
            s_mock_now_us += 30000ull;
            os_bt_send_rumble_slot(0, 120, 120, NULL);
            ASSERT_EQ_INT(s_sent_output_count, before_sends,
                "0x802F3707 fail-safe stops sending 78B output reports on affected pad");
        }

        // Test P2 walking out of range (> 1.5s quiet) -> enters away grace while keeping P2 vpad open,
        // then reconnects (0x18 resets kernel cap to 22 -> re-patched to 78!)
        s_mock_now_us += 2000000ull;
        for (int i = 0; i < 4; i++)
        {
            if (i == 1)
                continue; // P2 silent!
            build_ds_report_0x31(rep31, 128, 128, 8, 0, 0, 60000u,
                0, 0, 0, 0, 8192, 0, false, 0, 0, 1 /* 15% low bat */, 0);
            mock_push_bt_event(0x1Fu, macs[i], rep31, 78);
        }
        os_bt_poll();
        {
            bool conn = true, away = false, cap = false;
            ASSERT_TRUE(os_test_bt_slot_state(1, &conn, &away, &cap, NULL, NULL), "P2 slot retained");
            ASSERT_TRUE(!conn && away, "P2 marked away during wireless drop");
            ASSERT_TRUE(os_vpad_is_open_slot(1), "P2 virtual pad kept alive during 60 s grace");
        }

        // Simulate bthid resetting link 1 capacity back to 22 on reconnect event 0x18
        populate_fake_bthid_link(kbuf, 0x02612550u, 1, macs[1], SONY_VID, DUALSENSE_PID, 22u);
        s_mock_now_us += 500000ull; // 500 ms later (P1, P3, P4 still within 1.5 s active window)
        mock_push_bt_event(0x18u, macs[1], NULL, 0);
        for (int i = 0; i < 4; i++)
        {
            build_ds_report_0x31(rep31, 128, 128, 8, 0, 0, 90000u,
                0, 0, 0, 0, 8192, 0, false, 0, 0, 8, 0);
            mock_push_bt_event(0x1Fu, macs[i], rep31, 78);
        }
        os_bt_poll();
        ASSERT_EQ_INT(read_fake_link_capacity(kbuf, 1), 78, "P2 kernel link capacity re-patched to 78 on reconnect");
        ASSERT_EQ_INT(os_test_bt_active_count(), 4, "P2 resumed seamlessly on Player 2 slot alongside P1/P3/P4");

        // Test 60 s away grace expiration releasing slot & restoring kernel capacity
        s_mock_now_us += 2000000ull; // mark all away (> 1.5 s)
        os_bt_poll();
        s_mock_now_us += 61000000ull; // expire 60 s away grace
        os_bt_poll();
        ASSERT_TRUE(!os_vpad_is_open_slot(1), "Expired away pad closes virtual pad slot cleanly");
        ASSERT_EQ_INT(read_fake_link_capacity(kbuf, 1), 22, "Expired away pad restores kernel link capacity to 22");

        // Verify instance handoff protocol (opensense.run)
        os_test_handoff_claim();
        ASSERT_TRUE(!os_test_handoff_superseded(), "Own instance id is not superseded");
        {
            uint64_t newer_id = 0x123456789ABCDEF1ull;
            int hfd = os_open("/data/GoldHEN/plugins/opensense.run", 0x0001 | 0x0200 | 0x0400, 0666);
            os_write(hfd, &newer_id, sizeof(newer_id));
            os_close(hfd);
        }
        ASSERT_TRUE(os_test_handoff_superseded(), "Detects newer instance takeover via opensense.run");

        // Verify opensense-status.txt written with battery info and redacted MAC
        {
            const char *st_txt = mock_read_virtual_file("/data/GoldHEN/plugins/opensense-status.txt");
            ASSERT_TRUE(st_txt != NULL, "opensense-status.txt generated");
            if (st_txt)
                ASSERT_TRUE(strstr(st_txt, "112233") == NULL, "Status file masks upper MAC bytes");
        }
    }
#endif

    os_test_bt_shutdown();
    ASSERT_EQ_INT(s_bt_unregister_calls, 1, "/dev/bt VID/PID cleanly unregistered on shutdown");
#if !defined(OS_CAPSCAN) && !defined(OS_DIAG_NO_OUTPUT)
    for (int i = 0; i < 4; i++)
        ASSERT_EQ_INT(read_fake_link_capacity(kbuf, i), 22, "Original kernel capacities restored on shutdown");
#endif
}

int
main(void)
{
    uint8_t *kbuf = (uint8_t *)calloc(1, FAKE_KERNEL_SIZE);
    if (!kbuf)
    {
        fprintf(stderr, "Failed to allocate synthetic 48 MB kernel buffer\n");
        return 1;
    }

#if defined(OS_CAPSCAN)
    printf("=== OpenSense Host Self-Test Suite [MODE: OS_CAPSCAN (Read-Only)] ===\n");
#elif defined(OS_DIAG_NO_OUTPUT)
    printf("=== OpenSense Host Self-Test Suite [MODE: OS_DIAG_NO_OUTPUT (Basic 10B)] ===\n");
#else
    printf("=== OpenSense Host Self-Test Suite [MODE: FULL (CapPatch + Gyro + 4 Pads + Battery)] ===\n");
#endif

    test_crc32_and_decoder();
    test_kernel_allowlist_and_capacity(kbuf);
    test_daemon_integration(kbuf);

    free(kbuf);
    if (s_failures == 0)
    {
        printf("PASS: %d/%d assertions succeeded.\n\n", s_assertions, s_assertions);
        return 0;
    }
    fprintf(stderr, "FAIL: %d/%d assertions failed!\n", s_failures, s_assertions);
    return 1;
}
