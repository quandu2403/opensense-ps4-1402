#include "opensense.h"
#include <orbis/_types/pad.h>
#include <stdio.h>
#include <string.h>

#define BT_RETRY_US 5000000ull
#define BT_GAP_SOFT_US 1500000ull     // 1.5 s quiet -> neutral sticks/buttons, mark away
#define BT_AWAY_GRACE_US 60000000ull  // 60 s grace -> hold P1..P4 slot across range drop / power cycle
#define BT_POLL_TIMEOUT_MS 4
#define RUMBLE_POLL_US 20000ull       // 50 Hz rumble & lightbar poll
#define OUTPUT_MIN_GAP_US 120000ull   // pace BT output: /dev/bt refuses bursts with 0x802F3707
#define OUTPUT_BACKOFF_US 400000ull   // wait after a refused output before retrying
#define OUTPUT_MAX_REFUSALS 12u       // consecutive refusals before giving up on output
#define BAT_STABLE_US 5000000ull      // battery state must hold 5 s before notifying
#define BAT_NOTIFY_GAP_US 120000000ull // at most one battery notice per 2 min
#define RUMBLE_MIN_LEVEL 64u // below ~25% a DS4 motor barely spins; DualSense haptics would buzz
#define OUTPUT_KEEPALIVE_US 500000ull // 500 ms BT output keep-alive when capacity=78
#define RUMBLE_STUCK_CUTOFF_US 4000000ull
#define STATUS_WRITE_INTERVAL_US 30000000ull

#define RUN_DIR_PARENT "/data/GoldHEN"
#define RUN_DIR "/data/GoldHEN/plugins"
#define RUN_FILE "/data/GoldHEN/plugins/opensense.run"
#define CAPSCAN_FILE "/data/GoldHEN/plugins/opensense-capscan.txt"
#define STATUS_FILE "/data/GoldHEN/plugins/opensense-status.txt"
#define OS_O_RDONLY 0x0000
#define OS_O_WRONLY 0x0001
#define OS_O_CREAT 0x0200
#define OS_O_TRUNC 0x0400
#define HANDOFF_CHECK_US 250000ull

#ifdef DEBUG
bool s_dbg_vpad_add;
bool s_dbg_insert;
bool s_dbg_rumble;
static bool s_dbg_crc;
static bool s_dbg_get;
static bool s_dbg_envelope;
#if !defined(OS_DIAG_NO_OUTPUT) && !defined(OS_CAPSCAN)
static bool s_dbg_output;
#endif
#ifndef OS_HOST_TEST
static bool s_dbg_retry;
#endif
static bool s_dbg_bt_open;
static bool s_dbg_bt_kqueue;
static bool s_dbg_bt_kevent;
static bool s_dbg_bt_mask;
static bool s_dbg_bt_patch;
static bool s_dbg_bt_register;
static int s_diag_read;
static int s_diag_ev_other;
static int s_diag_report;
static int s_diag_fmt;
static int s_diag_vpad;
static int s_diag_first_input;
static int s_diag_ev_all;
static int s_diag_ev20;
static int s_diag_gap;
#if defined(OS_DIAG_NO_OUTPUT) || defined(OS_CAPSCAN)
static int s_diag_noout;
#endif
static int s_diag_resume;
#ifndef OS_HOST_TEST
static uint64_t s_st_t0;
#endif
static uint64_t s_st_events;
static uint64_t s_st_reports;
static uint32_t s_st_ev20;
static uint32_t s_st_cappatch;
static uint32_t s_st_out_ok;
static uint32_t s_st_out_err;
static int s_diag_btn;
static int s_diag_bat;
static int s_diag_refuse;
static int s_diag_rumble_send;
static uint32_t s_diag_last_btn = 0xFFFFFFFFu;
static uint64_t s_st_maxgap_us;
static uint32_t s_st_softgaps;
#endif

#define BT_IOCTL_REGISTER 0x8004622Bul
#define BT_IOCTL_UNREGISTER 0x8004622Cul
#define BT_IOCTL_GET_REPORT 0x80206233ul
#define BT_IOCTL_SEND_REPORT 0x80206232ul
#define BT_ERR_CAPACITY_REJECTED 0x802F3707u
#define BT_EVENT_FIRST 0x18
#define BT_EVENT_LAST 0x20

typedef struct
{
    uint64_t address;
    void *buffer;
    uint64_t capacity;
    uint64_t reserved;
} OsBtReportReq;

typedef struct
{
    uint64_t address;
    void *buffer;
    uint64_t size;
    uint64_t report_id;
} OsBtSendReq;

typedef struct
{
    uint16_t vendor;
    uint16_t product;
} OsBtDeviceId;

typedef struct
{
    uint64_t address;
    uint64_t last_input_us;
    uint64_t away_since_us;
    uint64_t last_output_us;
    uint64_t last_rumble_us;
    uint64_t last_rumble_change_us;
    uint32_t orig_capacity;
    uint32_t cap_ctx_off;
    uint32_t cap_link_off;
    uint8_t rumble_seq;
    uint8_t last_large;
    uint8_t last_small;
    uint8_t last_raw_large;
    uint8_t last_raw_small;
    uint8_t last_color[3];
    uint8_t stop_retries;
    uint8_t output_err_streak;
    uint8_t last_notified_bat_state;
    uint8_t bat_pending_state;
    uint64_t bat_pending_since_us;
    uint64_t last_bat_notify_us;
    uint64_t output_backoff_until_us;
    bool connected;
    bool away;
    bool extended_mode;
    bool cap_patched;
    bool cap_attempted;
    bool output_ready;
    bool output_force;
    bool output_disabled;
    bool output_rejected; // /dev/bt refused an output report; stay input-only until a fresh link
    bool notified_ext;
    bool notified_basic;
    bool notified_low15;
    bool notified_low5;
    OsDsState ds;
} OsBtPad;

#if !defined(OS_DIAG_NO_OUTPUT) && !defined(OS_CAPSCAN)
static const uint8_t s_player_leds[OS_MAX_PADS] = {0x04u, 0x0Au, 0x15u, 0x1Bu};
#endif
static const uint8_t s_default_colors[OS_MAX_PADS][3] = {
    {0u, 64u, 255u},   // P1: Blue
    {255u, 0u, 0u},    // P2: Red
    {0u, 255u, 0u},    // P3: Green
    {255u, 0u, 255u}}; // P4: Pink

static int s_bt_fd = -1;
static int s_bt_kq = -1;
static bool s_bt_registered;
static OsBtPad s_pads[OS_MAX_PADS];
static bool s_pads_initialized;
static uint64_t s_last_status_write_us;
#ifdef OS_CAPSCAN
static bool s_capscan_done;
#endif

static void
ensure_plugin_dirs(void)
{
    static bool s_dirs_created;

    if (s_dirs_created)
        return;
    os_mkdir(RUN_DIR_PARENT, 0777);
    os_mkdir(RUN_DIR, 0777);
    s_dirs_created = true;
}

static void
pad_reset_entry(OsBtPad *p, int slot)
{
    memset(p, 0, sizeof(*p));
    os_ds_state_init(&p->ds);
    if (slot >= 0 && slot < OS_MAX_PADS)
    {
        p->last_color[0] = s_default_colors[slot][0];
        p->last_color[1] = s_default_colors[slot][1];
        p->last_color[2] = s_default_colors[slot][2];
    }
    p->last_notified_bat_state = 0xFFu;
}

static void
ensure_pads_initialized(void)
{
    if (s_pads_initialized)
        return;
    for (int i = 0; i < OS_MAX_PADS; i++)
        pad_reset_entry(&s_pads[i], i);
    s_pads_initialized = true;
}

static void
pad_release_slot(int slot)
{
    OsBtPad *p;

    if (slot < 0 || slot >= OS_MAX_PADS)
        return;
    p = &s_pads[slot];
    if (p->cap_patched && p->address && p->orig_capacity)
        os_cap_restore(p->address, p->orig_capacity);
    if (os_vpad_is_open_slot(slot))
        os_vpad_close_slot(slot);
    pad_reset_entry(p, slot);
}

static int
pad_find_slot(uint64_t address)
{
    if (!address)
        return -1;
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_pads[i].address == address)
            return i;
    }
    return -1;
}

static int
pad_acquire_slot(uint64_t address, uint64_t now)
{
    int slot = pad_find_slot(address);
    int oldest_away = -1;

    if (slot >= 0)
        return slot;
    if (!address)
        return -1;

    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_pads[i].address == 0)
        {
            pad_reset_entry(&s_pads[i], i);
            s_pads[i].address = address;
            s_pads[i].last_input_us = now;
            return i;
        }
    }

    // all 4 slots occupied: reclaim whichever pad has been away longest
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_pads[i].away && s_pads[i].away_since_us != 0)
        {
            if (oldest_away < 0 || s_pads[i].away_since_us < s_pads[oldest_away].away_since_us)
                oldest_away = i;
        }
    }
    if (oldest_away >= 0)
    {
        pad_release_slot(oldest_away);
        s_pads[oldest_away].address = address;
        s_pads[oldest_away].last_input_us = now;
        return oldest_away;
    }
    return -1;
}

static const char *
battery_state_str(uint8_t st)
{
    if (st == 1u)
        return "Charging";
    if (st == 2u)
        return "Full";
    return "Discharging";
}

static void
write_status_file(uint64_t now)
{
    char buf[768];
    int n = 0;
    int active = 0;
    int fd;

    s_last_status_write_us = now;
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_pads[i].connected)
            active++;
    }

    n += snprintf(buf + n, sizeof(buf) - (size_t)n,
        "opensense_active_pads=%d\n", active);

    for (int i = 0; i < OS_MAX_PADS && n < (int)sizeof(buf) - 128; i++)
    {
        const OsBtPad *p = &s_pads[i];
        uint8_t b0, b1, b2;

        if (!p->address)
            continue;
        b0 = (uint8_t)(p->address & 0xFFu);
        b1 = (uint8_t)((p->address >> 8) & 0xFFu);
        b2 = (uint8_t)((p->address >> 16) & 0xFFu);
        n += snprintf(buf + n, sizeof(buf) - (size_t)n,
            "P%d: state=%s mode=%s mac=XX:XX:XX:%02X:%02X:%02X cap_patched=%d battery=%u%% (%s)\n",
            i + 1,
            p->connected ? "connected" : (p->away ? "away" : "idle"),
            p->extended_mode ? "0x31-extended" : "0x01-basic",
            b2, b1, b0,
            (int)p->cap_patched,
            (unsigned)p->ds.battery_pct,
            p->ds.battery_valid ? battery_state_str(p->ds.battery_state) : "n/a");
    }

    ensure_plugin_dirs();
    fd = os_open(STATUS_FILE, OS_O_WRONLY | OS_O_CREAT | OS_O_TRUNC, 0666);
    if (fd >= 0)
    {
        os_write(fd, buf, (size_t)n);
        os_close(fd);
    }
}

#ifdef OS_CAPSCAN
static void
run_readonly_capscan(uint64_t bt_address)
{
    OsCapScanReport rep;
    char buf[1536];
    int n = 0;
    int fd, rc;

    if (s_capscan_done || !bt_address)
        return;
    s_capscan_done = true;

    rc = os_cap_scan(bt_address, &rep);
    n += snprintf(buf + n, sizeof(buf) - (size_t)n,
        "opensense FW 14.02 read-only capacity scan\n"
        "kexec_rc=%d\n"
        "target_mac_low24=XX:XX:XX:%02X:%02X:%02X\n"
        "allowlist_vid0=0x%06X\n"
        "primary_0x2612550_valid=%u\n"
        "rip_globals_checked=%u\n"
        "range_0x2610000_0x2614000_checked=%u\n"
        "hit_count=%u\n",
        rc,
        (unsigned)((bt_address >> 16) & 0xFFu),
        (unsigned)((bt_address >> 8) & 0xFFu),
        (unsigned)(bt_address & 0xFFu),
        rep.allowlist_vid0,
        rep.primary_ctx_valid,
        rep.rip_globals_checked,
        rep.range_ptrs_checked,
        rep.hit_count);

    for (uint32_t i = 0; i < rep.hit_count && i < OS_CAPSCAN_MAX_HITS && n < (int)sizeof(buf) - 128; i++)
    {
        const OsCapScanHit *h = &rep.hits[i];
        n += snprintf(buf + n, sizeof(buf) - (size_t)n,
            "hit[%u]: src=%u ctx_off=0x%07X link_off=0x%05X addr_match=%u vidpid_match=%u vid=0x%04X pid=0x%04X cap=%u\n",
            i, (unsigned)h->source, h->ctx_off, h->link_off,
            (unsigned)h->addr_matched, (unsigned)h->vidpid_matched,
            (unsigned)h->vid, (unsigned)h->pid, h->capacity);
    }

    ensure_plugin_dirs();
    fd = os_open(CAPSCAN_FILE, OS_O_WRONLY | OS_O_CREAT | OS_O_TRUNC, 0666);
    if (fd >= 0)
    {
        os_write(fd, buf, (size_t)n);
        os_close(fd);
    }

    if (rc == 0 && rep.hit_count > 0)
    {
        const OsCapScanHit *h = &rep.hits[0];
        os_notify("OpenSense capscan: HIT ctx=+0x%X link=+0x%X %04X:%04X cap=%u",
            h->ctx_off, h->link_off, (unsigned)h->vid, (unsigned)h->pid, h->capacity);
    }
    else
    {
        os_notify("OpenSense capscan: rc=%d hits=0 (rip=%u range=%u)",
            rc, rep.rip_globals_checked, rep.range_ptrs_checked);
    }
}
#endif

static void
prepare_pad_output_mode(int slot, OsBtPad *p)
{
#if defined(OS_DIAG_NO_OUTPUT)
    (void)slot;
    p->output_disabled = true;
    p->cap_attempted = true;
    DIAG_N(s_diag_noout, 1, "OpenSense diag: output disabled (rumble/led skipped)");
#elif defined(OS_CAPSCAN)
    (void)slot;
    p->output_disabled = true;
    p->cap_attempted = true;
    run_readonly_capscan(p->address);
#else
    int rc;

    if (p->cap_patched)
        return;
    p->cap_attempted = true;
    if (p->output_rejected)
    {
        p->output_disabled = true;
        return;
    }
#ifdef DEBUG
    s_st_cappatch++;
#endif
    rc = os_cap_patch(p->address, &p->orig_capacity, &p->cap_ctx_off, &p->cap_link_off);
    if (rc == 0)
    {
        p->cap_patched = true;
        p->output_disabled = false;
        p->output_ready = false;
        p->output_force = true;
        dbg("P%d capacity patched->78 (orig=%u ctx=+0x%x link=+0x%x)",
            slot + 1, p->orig_capacity, p->cap_ctx_off, p->cap_link_off);
    }
    else
    {
        p->cap_patched = false;
        p->output_disabled = true;
        dbg("P%d capacity patch unavailable rc=%d, staying in safe 10B mode", slot + 1, rc);
        if (!p->notified_basic)
        {
            p->notified_basic = true;
            os_notify("OpenSense: DualSense P%d connected (basic mode, cap rc=%d)",
                slot + 1, rc);
        }
    }
#endif
}

static void
check_battery_notifications(int slot, OsBtPad *p, uint64_t now)
{
    if (!p->ds.battery_valid)
        return;

    if (!p->notified_ext)
    {
        p->notified_ext = true;
        p->last_notified_bat_state = p->ds.battery_state;
        p->bat_pending_state = p->ds.battery_state;
        p->bat_pending_since_us = now;
        p->last_bat_notify_us = now;
        os_notify("OpenSense: DualSense P%d ready (Battery %u%%, %s)",
            slot + 1, (unsigned)p->ds.battery_pct, battery_state_str(p->ds.battery_state));
        write_status_file(now);
        return;
    }

    if (p->ds.battery_state != p->bat_pending_state)
    {
        p->bat_pending_state = p->ds.battery_state;
        p->bat_pending_since_us = now;
        DBG_N(s_diag_bat, 20, "P%d battery state %u pct %u", slot + 1,
            (unsigned)p->ds.battery_state, (unsigned)p->ds.battery_pct);
    }

    if (p->ds.battery_state != p->last_notified_bat_state &&
        now - p->bat_pending_since_us >= BAT_STABLE_US &&
        (p->last_bat_notify_us == 0 || now - p->last_bat_notify_us >= BAT_NOTIFY_GAP_US))
    {
        p->last_notified_bat_state = p->ds.battery_state;
        p->last_bat_notify_us = now;
        if (p->ds.battery_state == 1u)
            os_notify("OpenSense: DualSense P%d charging (%u%%)",
                slot + 1, (unsigned)p->ds.battery_pct);
        else if (p->ds.battery_state == 2u)
            os_notify("OpenSense: DualSense P%d battery full (100%%)", slot + 1);
        write_status_file(now);
    }

    if (p->ds.battery_state == 0u && now - p->bat_pending_since_us >= BAT_STABLE_US)
    {
        if (p->ds.battery_pct <= 5u && !p->notified_low5)
        {
            p->notified_low5 = true;
            p->notified_low15 = true;
            os_notify("OpenSense: DualSense P%d battery critical (%u%%)",
                slot + 1, (unsigned)p->ds.battery_pct);
        }
        else if (p->ds.battery_pct <= 15u && !p->notified_low15)
        {
            p->notified_low15 = true;
            os_notify("OpenSense: DualSense P%d low battery (%u%%)",
                slot + 1, (unsigned)p->ds.battery_pct);
        }
    }
    else
    {
        if (p->ds.battery_pct > 20u)
        {
            p->notified_low15 = false;
            p->notified_low5 = false;
        }
    }
}

static void
handle_report_for_address(uint64_t address, const uint8_t *report, size_t length)
{
    uint8_t simple[10];
    const uint8_t *data;
    OrbisPadData pad;
    OsBtPad *p;
    size_t data_len;
    uint64_t now;
    int slot;

    if (length == 78 && report[0] == 0x31)
    {
        uint32_t expected = (uint32_t)report[74] |
            ((uint32_t)report[75] << 8) |
            ((uint32_t)report[76] << 16) |
            ((uint32_t)report[77] << 24);
        uint32_t computed = os_ds_crc32(0xA1, report, 74);

        if (expected != computed)
        {
            DBG_ONCE(s_dbg_crc,
                "bt crc fail expected=0x%08x computed=0x%08x",
                expected, computed);
            return;
        }
        data = report + 2;
        data_len = 76;
    }
    else if ((length == 10 || length == 9) && report[0] == 0x01)
    {
        memset(simple, 0, sizeof(simple));
        for (unsigned i = 0; i < 4; i++)
            simple[i] = report[i + 1];
        if (length == 10)
        {
            simple[4] = report[8];
            simple[5] = report[9];
        }
        else
        {
            simple[4] = (report[6] & 0x04) ? 255 : 0;
            simple[5] = (report[6] & 0x08) ? 255 : 0;
        }
        simple[7] = report[5];
        simple[8] = report[6];
        simple[9] = report[7] & 3;
        data = simple;
        data_len = sizeof(simple);
    }
    else
    {
        DIAG_N(s_diag_fmt, 3, "OpenSense diag: unknown report len=%u id=0x%02x",
            (unsigned)length, length ? report[0] : 0);
        return;
    }

    if ((data[7] & 0x0F) > 8)
        return;

    now = os_time_us();
    slot = pad_acquire_slot(address, now);
    if (slot < 0)
        return;
    p = &s_pads[slot];

    DIAG_N(s_diag_first_input, 4, "OpenSense diag: P%d first DualSense input (len=%u)",
        slot + 1, (unsigned)length);

#ifdef DEBUG
    if (p->connected && p->last_input_us)
    {
        uint64_t g = now - p->last_input_us;

        if (g > s_st_maxgap_us)
            s_st_maxgap_us = g;
        if (g > 300000ull)
            DIAG_N(s_diag_resume, 10, "OpenSense diag: P%d input resumed after %llu ms gap",
                slot + 1, (unsigned long long)(g / 1000));
    }
    s_st_reports++;
#endif

    if (!p->connected || p->away)
    {
        p->connected = true;
        p->away = false;
        p->away_since_us = 0;
        p->output_force = true;
        if (!p->cap_attempted)
            prepare_pad_output_mode(slot, p);
        write_status_file(now);
    }
    else if (!p->cap_attempted)
    {
        prepare_pad_output_mode(slot, p);
    }

    p->last_input_us = now;
    if (data_len == 76)
        p->extended_mode = true;

    os_ds_decode_ex(&p->ds, data, data_len, now, &pad);
#ifdef DEBUG
    if (pad.buttons != s_diag_last_btn)
    {
        s_diag_last_btn = pad.buttons;
        DBG_N(s_diag_btn, 60, "P%d btn=0x%08x lx=%u ly=%u rx=%u ry=%u l2=%u r2=%u len=%u raw7=0x%02x raw8=0x%02x raw9=0x%02x",
            slot + 1, pad.buttons, pad.leftStick.x, pad.leftStick.y,
            pad.rightStick.x, pad.rightStick.y, pad.analogButtons.l2,
            pad.analogButtons.r2, (unsigned)data_len, data[7], data[8], data[9]);
    }
#endif
    if (!os_vpad_is_open_slot(slot))
    {
        int vrc = os_vpad_open_slot(slot);

        DIAG_N(s_diag_vpad, 4, "OpenSense diag: P%d vpad open rc=%d", slot + 1, vrc);
        (void)vrc;
        // send immediate handshake if capacity was patched to 78
        if (p->cap_patched && !p->output_disabled)
            os_bt_send_rumble_slot(slot, 0, 0, p->last_color);
    }
    os_vpad_send_slot_at(slot, &pad, now);

    if (data_len == 76)
        check_battery_notifications(slot, p, now);
    if (now - s_last_status_write_us >= STATUS_WRITE_INTERVAL_US)
        write_status_file(now);
}

static void
close_transport(void)
{
    if (s_bt_registered && s_bt_fd >= 0)
    {
        OsBtDeviceId device;

        device.vendor = SONY_VID;
        device.product = DUALSENSE_PID;
        os_ioctl(s_bt_fd, BT_IOCTL_UNREGISTER, &device);
    }
    s_bt_registered = false;
    if (s_bt_kq >= 0)
    {
        os_close(s_bt_kq);
        s_bt_kq = -1;
    }
    if (s_bt_fd >= 0)
    {
        os_close(s_bt_fd);
        s_bt_fd = -1;
    }
}

int
os_bt_init(void)
{
    OsKevent change;
    OsBtDeviceId device;
    uint64_t mask = 0x1FF000000ull;
    long rc;

    ensure_pads_initialized();

    s_bt_fd = os_open("/dev/bt", 2, 0);
    if (s_bt_fd < 0)
    {
        DBG_ONCE(s_dbg_bt_open, "bt open rc=%d", s_bt_fd);
        return -1;
    }
    s_bt_kq = os_kqueue();
    if (s_bt_kq < 0)
    {
        DBG_ONCE(s_dbg_bt_kqueue, "bt kqueue rc=%d", s_bt_kq);
        close_transport();
        return -1;
    }
    memset(&change, 0, sizeof(change));
    change.ident = (uint64_t)s_bt_fd;
    change.filter = -1; // EVFILT_READ
    change.flags = 1;   // EV_ADD
    rc = os_kevent(s_bt_kq, &change, 1, NULL, 0, NULL);
    if (rc != 0)
    {
        DBG_ONCE(s_dbg_bt_kevent, "bt kevent add rc=%ld", rc);
        close_transport();
        return -1;
    }

    rc = os_write(s_bt_fd, &mask, sizeof(mask));
    if (rc != (long)sizeof(mask))
    {
        DBG_ONCE(s_dbg_bt_mask, "bt mask rc=%ld", rc);
        close_transport();
        return -1;
    }

    rc = os_patch_apply();
    if (rc != 0)
    {
        DBG_ONCE(s_dbg_bt_patch, "bt patch rc=%ld", rc);
        close_transport();
        return -1;
    }

    device.vendor = SONY_VID;
    device.product = DUALSENSE_PID;
    rc = os_ioctl(s_bt_fd, BT_IOCTL_REGISTER, &device);
    if (rc != 0)
    {
        DBG_ONCE(s_dbg_bt_register, "bt register rc=%ld", rc);
        close_transport();
        return -1;
    }
    s_bt_registered = true;
    return 0;
}

static void
check_pad_timeouts(uint64_t now)
{
    OrbisPadData blank;

    memset(&blank, 0, sizeof(blank));
    blank.leftStick.x = 128;
    blank.leftStick.y = 128;
    blank.rightStick.x = 128;
    blank.rightStick.y = 128;
    blank.quat.w = 1.0f;
    blank.vel.y = 1.0f;

    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        OsBtPad *p = &s_pads[i];
        uint64_t gap;

        if (!p->address)
            continue;

        if (p->away)
        {
            if (now - p->away_since_us > BT_AWAY_GRACE_US)
            {
                DIAG_N(s_diag_gap, 4,
                    "OpenSense diag: P%d away grace expired, closing vpad", i + 1);
                pad_release_slot(i);
                write_status_file(now);
                continue;
            }
            if (os_vpad_is_open_slot(i))
                os_vpad_send_slot_at(i, &blank, now);
            continue;
        }

        if (!p->connected || !p->last_input_us)
            continue;

        gap = now - p->last_input_us;
        if (gap > BT_GAP_SOFT_US)
        {
            p->connected = false;
            p->away = true;
            p->away_since_us = now;
#ifdef DEBUG
            s_st_softgaps++;
#endif
            if (os_vpad_is_open_slot(i))
                os_vpad_send_slot_at(i, &blank, now);
            write_status_file(now);
        }
    }
}

int
os_bt_poll(void)
{
    OsKevent event;
    OsKeventTimeout timeout;
    uint8_t buffer[256];
    int processed = 0;

    ensure_pads_initialized();
    while (s_bt_fd >= 0 && s_bt_kq >= 0 && processed < 32)
    {
        timeout.sec = 0;
        timeout.nsec = BT_POLL_TIMEOUT_MS * 1000000L;

        long ready = os_kevent(s_bt_kq, NULL, 0, &event, 1, &timeout);
        if (ready <= 0)
        {
            if (processed == 0)
                check_pad_timeouts(os_time_us());
            break;
        }

        long count = os_read(s_bt_fd, buffer, sizeof(buffer));
        DBG_N(s_diag_read, 40, "bt read count=%ld first_ev=0x%02x", count,
            count > 0 ? buffer[0] : 0);
        if (count <= 0)
            break;

        for (long pos = 0; pos + 16 <= count; pos += 16)
        {
            uint8_t ev_type = buffer[pos];
            uint64_t address = 0;
            OsBtReportReq req;
            uint8_t report[80];
            long result;

#ifdef DEBUG
            s_st_events++;
#endif
            if (ev_type < BT_EVENT_FIRST || ev_type > BT_EVENT_LAST)
            {
                DIAG_N(s_diag_ev_other, 5, "OpenSense diag: bt event 0x%02x (ignored)", ev_type);
                continue;
            }

            for (unsigned i = 0; i < 8; i++)
                address |= ((uint64_t)buffer[pos + 8 + i]) << (8 * i);

#ifdef DEBUG
            if (ev_type == 0x20)
                s_st_ev20++;
#endif
            // only a fresh link (0x18/0x19) resets output state. On FW 14.02
            // event 0x20 still carries a normal 78-byte input report and shows up
            // right after a refused output; treating it as a reconnect caused a
            // re-patch + re-send loop (~7/s) in v0.2.0-test2.
            if (ev_type == 0x18 || ev_type == 0x19)
            {
                int existing = pad_find_slot(address);
                if (existing >= 0)
                {
                    s_pads[existing].cap_patched = false;
                    s_pads[existing].cap_attempted = false;
                    s_pads[existing].output_ready = false;
                    s_pads[existing].output_force = true;
                    s_pads[existing].output_err_streak = 0;
                    s_pads[existing].extended_mode = false;
                    s_pads[existing].output_rejected = false;
                }
            }

            memset(&req, 0, sizeof(req));
            memset(report, 0, sizeof(report));
            req.address = address;
            req.buffer = report;
            req.capacity = sizeof(report);

            result = os_ioctl(s_bt_fd, BT_IOCTL_GET_REPORT, &req);
            DIAG_N(s_diag_report, 3,
                "OpenSense diag: ev=0x%02x get rc=%ld b0=0x%02x b1=0x%02x b2=0x%02x",
                ev_type, result, report[0], report[1], report[2]);
            DBG_N(s_diag_ev_all, 40,
                "bt ev=0x%02x addr=0x%llx get rc=%ld b0=0x%02x b1=0x%02x b2=0x%02x b3=0x%02x",
                ev_type, (unsigned long long)address, result, report[0], report[1],
                report[2], report[3]);
            if (ev_type == 0x20)
                DIAG_N(s_diag_ev20, 3, "OpenSense diag: bt event 0x20 get rc=%ld", result);
            if (result <= 0)
                DBG_ONCE(s_dbg_get,
                    "bt get rc=%ld ev=0x%02x addr=0x%llx", result, ev_type,
                    (unsigned long long)address);

            if (result >= 2 && result <= (long)sizeof(report) &&
                (long)report[0] + 2 == result && report[1] == 0x1F)
            {
                handle_report_for_address(address, report + 2, (size_t)(result - 2));
            }
            else if (result >= 1)
                DBG_ONCE(s_dbg_envelope,
                    "bt bad envelope rc=%ld id=0x%02x tag=0x%02x", result,
                    report[0], report[1]);
        }

        processed++;
    }

    check_pad_timeouts(os_time_us());
    return processed != 0;
}

#if !defined(OS_DIAG_NO_OUTPUT) && !defined(OS_CAPSCAN)
static int
bt_send_output_addr(uint64_t address, uint8_t *out, long *out_raw_rc)
{
    OsBtSendReq req;
    uint32_t crc;
    long out_rc;

    crc = os_ds_crc32(0xA2, out, 74);
    for (unsigned i = 0; i < 4; i++)
        out[74 + i] = (uint8_t)(crc >> (8 * i));

    memset(&req, 0, sizeof(req));
    req.address = address;
    req.buffer = out;
    req.size = 78;
    req.report_id = 0x31;
    out_rc = os_ioctl(s_bt_fd, BT_IOCTL_SEND_REPORT, &req);
    if (out_raw_rc)
        *out_raw_rc = out_rc;
#ifdef DEBUG
    if (out_rc < 0)
        s_st_out_err++;
    else
        s_st_out_ok++;
#endif
    if (out_rc < 0)
    {
        DBG_ONCE(s_dbg_output, "bt output rc=%ld (0x%lx)", out_rc, (unsigned long)out_rc);
        return -1;
    }
    return 0;
}
#endif

void
os_bt_send_rumble_slot(int slot, uint8_t large, uint8_t small, const uint8_t color[3])
{
    OsBtPad *p;

    ensure_pads_initialized();
    if (s_bt_fd < 0 || slot < 0 || slot >= OS_MAX_PADS)
        return;
    p = &s_pads[slot];
    if (!p->connected || !p->address)
        return;

#if defined(OS_DIAG_NO_OUTPUT) || defined(OS_CAPSCAN)
    DIAG_N(s_diag_noout, 1, "OpenSense diag: output disabled (rumble/led skipped)");
    p->output_force = false;
    (void)large;
    (void)small;
    (void)color;
    return;
#else
    {
        uint8_t out[78];
        long raw_rc = 0;
        uint8_t r, g, b;

        if (p->output_disabled || !p->cap_patched)
        {
            p->output_force = false;
            return;
        }

        p->last_output_us = os_time_us();
        if (!p->output_ready)
        {
            memset(out, 0, sizeof(out));
            out[0] = 0x31;
            out[1] = (uint8_t)((p->rumble_seq++ & 0x0Fu) << 4);
            out[2] = 0x10;
            out[41] = 0x02;
            out[44] = 0x02;
            if (bt_send_output_addr(p->address, out, &raw_rc) == 0)
            {
                p->output_ready = true;
                p->output_err_streak = 0;
            }
            else if (++p->output_err_streak < OUTPUT_MAX_REFUSALS)
            {
                // transient refusal (0x802F3707 = busy): back off and retry later
                p->output_backoff_until_us = os_time_us() + OUTPUT_BACKOFF_US;
                p->output_force = true;
                DBG_N(s_diag_refuse, 20, "P%d output refused rc=0x%lx streak=%u, backing off",
                    slot + 1, (unsigned long)raw_rc, (unsigned)p->output_err_streak);
            }
            else
            {
                if (p->cap_patched && p->orig_capacity)
                    os_cap_restore(p->address, p->orig_capacity);
                p->cap_patched = false;
                p->output_disabled = true;
                p->output_rejected = true;
                p->output_force = false;
                dbg("P%d first output refused rc=0x%lx, input-only until next fresh link",
                    slot + 1, (unsigned long)raw_rc);
            }
            return;
        }

        if (color && (color[0] || color[1] || color[2]))
        {
            r = color[0];
            g = color[1];
            b = color[2];
            p->last_color[0] = r;
            p->last_color[1] = g;
            p->last_color[2] = b;
        }
        else
        {
            r = p->last_color[0];
            g = p->last_color[1];
            b = p->last_color[2];
        }

        memset(out, 0, sizeof(out));
        out[0] = 0x31;
        out[1] = (uint8_t)((p->rumble_seq++ & 0x0Fu) << 4);
        out[2] = 0x10;
        out[3] = 0x03;
        out[4] = 0x14;
        out[5] = small;
        out[6] = large;
        out[46] = s_player_leds[slot];
        out[47] = r;
        out[48] = g;
        out[49] = b;

        if (bt_send_output_addr(p->address, out, &raw_rc) == 0)
        {
            p->output_force = false;
            p->output_err_streak = 0;
        }
        else if (++p->output_err_streak < OUTPUT_MAX_REFUSALS)
        {
            // transient refusal (0x802F3707 = busy): back off and retry later
            p->output_backoff_until_us = os_time_us() + OUTPUT_BACKOFF_US;
            p->output_force = true;
            DBG_N(s_diag_refuse, 20, "P%d output refused rc=0x%lx streak=%u, backing off",
                slot + 1, (unsigned long)raw_rc, (unsigned)p->output_err_streak);
        }
        else
        {
            if (p->cap_patched && p->orig_capacity)
                os_cap_restore(p->address, p->orig_capacity);
            p->cap_patched = false;
            p->output_disabled = true;
            p->output_rejected = true;
            p->output_force = false;
            dbg("P%d output refused rc=0x%lx, input-only until next fresh link",
                slot + 1, (unsigned long)raw_rc);
        }
    }
#endif
}

void
os_bt_send_rumble(uint8_t large, uint8_t small, const uint8_t color[3])
{
    os_bt_send_rumble_slot(0, large, small, color);
}

bool
os_bt_connected(void)
{
    ensure_pads_initialized();
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_pads[i].connected)
            return true;
    }
    return false;
}

static void
poll_rumble_and_keepalive_all(uint64_t now)
{
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        OsBtPad *p = &s_pads[i];
        uint8_t large = 0, small = 0;
        uint8_t color[3] = {0, 0, 0};
        bool rumble_changed, color_changed, should_send = false;

        if (!p->connected || !p->address)
            continue;

        // pace output: never two reports closer than OUTPUT_MIN_GAP_US, and
        // respect the back-off after a refusal. Skipped changes are retried
        // next tick because last_large/last_small only update on send.
        if (p->last_output_us && now - p->last_output_us < OUTPUT_MIN_GAP_US)
            continue;
        if (p->output_backoff_until_us && now < p->output_backoff_until_us)
            continue;

        if (os_vpad_get_rumble_slot(i, &large, &small, color) == 0)
        {
            if (large != p->last_raw_large || small != p->last_raw_small)
            {
                p->last_raw_large = large;
                p->last_raw_small = small;
                p->last_rumble_change_us = now;
            }
            // mimic DS4 motor dead zone so light UI ticks (e.g. FC 27 menu tab
            // switch sends 0x33/0x33) do not make the DualSense haptics buzz
            if (large < RUMBLE_MIN_LEVEL)
                large = 0;
            if (small < RUMBLE_MIN_LEVEL)
                small = 0;
            if ((large || small) && p->last_rumble_change_us != 0 &&
                now - p->last_rumble_change_us >= RUMBLE_STUCK_CUTOFF_US)
            {
                large = 0;
                small = 0;
            }

            rumble_changed = (large != p->last_large) || (small != p->last_small);
            color_changed = (color[0] || color[1] || color[2]) &&
                ((color[0]) != p->last_color[0] ||
                 (color[1]) != p->last_color[1] ||
                 (color[2]) != p->last_color[2]);

            if (large || small)
                p->stop_retries = 0;

            if (p->output_force)
            {
                should_send = true;
            }
            else if (rumble_changed)
            {
                should_send = true;
                if (large == 0 && small == 0)
                    p->stop_retries = 2;
            }
            else if (large == 0 && small == 0 && p->stop_retries > 0 &&
                now - p->last_rumble_us >= 50000ull)
            {
                should_send = true;
                p->stop_retries--;
            }
            else if (color_changed)
            {
                should_send = true;
            }
            else if ((large || small) && now - p->last_rumble_us >= 100000ull)
            {
                should_send = true;
            }
            else if (p->cap_patched && !p->output_disabled &&
                now - p->last_output_us >= OUTPUT_KEEPALIVE_US)
            {
                should_send = true;
            }

            if (should_send)
            {
                if (large || small || p->last_large || p->last_small)
                    DBG_N(s_diag_rumble_send, 120, "P%d send rumble large=%u small=%u raw=%u/%u force=%d btn=0x%08x",
                    i + 1, large, small, p->last_raw_large, p->last_raw_small,
                    (int)p->output_force, s_diag_last_btn);
                p->last_large = large;
                p->last_small = small;
                p->last_rumble_us = now;
                os_bt_send_rumble_slot(i, large, small, color);
            }
        }
        else if (p->cap_patched && !p->output_disabled &&
            (p->output_force || now - p->last_output_us >= OUTPUT_KEEPALIVE_US))
        {
            os_bt_send_rumble_slot(i, 0, 0, NULL);
        }
    }
}

static uint64_t s_instance_id;

static void
handoff_claim(void)
{
    int fd;

    s_instance_id = os_time_us() | 1;
    ensure_plugin_dirs();
    fd = os_open(RUN_FILE, OS_O_WRONLY | OS_O_CREAT | OS_O_TRUNC, 0666);
    if (fd < 0)
    {
        dbg("handoff claim open rc=%d", fd);
        return;
    }
    os_write(fd, &s_instance_id, sizeof(s_instance_id));
    os_close(fd);
}

static bool
handoff_superseded(void)
{
    uint64_t id = 0;
    int fd = os_open(RUN_FILE, OS_O_RDONLY, 0);

    if (fd < 0)
        return false;
    if (os_read(fd, &id, sizeof(id)) != (int)sizeof(id))
        id = 0;
    os_close(fd);
    return id != 0 && id != s_instance_id;
}

#ifdef OS_HOST_TEST
void
os_test_handoff_claim(void)
{
    handoff_claim();
}

bool
os_test_handoff_superseded(void)
{
    return handoff_superseded();
}

void
os_test_bt_tick_rumble(uint64_t now)
{
    poll_rumble_and_keepalive_all(now);
}

void
os_test_bt_shutdown(void)
{
    for (int i = 0; i < OS_MAX_PADS; i++)
        pad_release_slot(i);
    close_transport();
    s_pads_initialized = false;
#ifdef OS_CAPSCAN
    s_capscan_done = false;
#endif
}

int
os_test_bt_active_count(void)
{
    int n = 0;
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_pads[i].connected)
            n++;
    }
    return n;
}

bool
os_test_bt_slot_state(int slot, bool *connected, bool *away, bool *cap_patched,
    uint8_t *bat_pct, uint8_t *bat_state)
{
    if (slot < 0 || slot >= OS_MAX_PADS || !s_pads[slot].address)
        return false;
    if (connected)
        *connected = s_pads[slot].connected;
    if (away)
        *away = s_pads[slot].away;
    if (cap_patched)
        *cap_patched = s_pads[slot].cap_patched;
    if (bat_pct)
        *bat_pct = s_pads[slot].ds.battery_pct;
    if (bat_state)
        *bat_state = s_pads[slot].ds.battery_state;
    return true;
}
#else
static void
handoff_release_and_idle(void)
{
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_pads[i].cap_patched && s_pads[i].address && s_pads[i].orig_capacity)
        {
            os_cap_restore(s_pads[i].address, s_pads[i].orig_capacity);
            s_pads[i].cap_patched = false;
        }
    }
    close_transport();
    os_vpad_close_all();
    for (int i = 0; i < OS_MAX_PADS; i++)
        pad_reset_entry(&s_pads[i], i);
    os_notify("OpenSense: newer instance started, this one is stopping");
    for (;;)
        os_usleep(3600u * 1000000u);
}

int
main(void)
{
    static uint64_t last_rumble_check_us;
    uint64_t last_bt_attempt;
    bool bt_ok;

    os_kernel_init();
    ensure_pads_initialized();
    dbg("opensense DEBUG start");

    handoff_claim();
    os_usleep(1500000u);
    uint64_t last_handoff_check_us = os_time_us();

    if (os_vpad_init() != 0)
    {
        os_notify("OpenSense, Virtual pad init failed, reboot your console");
    }
#ifdef DEBUG
    else
        os_notify("OpenSense diag: vpad init ok (DEBUG build)");
#endif

    {
        int bt_rc = os_bt_init();

        if (bt_rc != 0)
            dbg("bt init rc=%d", bt_rc);
        bt_ok = bt_rc == 0;
    }
    if (bt_ok)
    {
#ifdef OS_CAPSCAN
        os_notify("OpenSense [CAPSCAN read-only] ready, connect DualSense.");
#elif defined(OS_DIAG_NO_OUTPUT)
        os_notify("OpenSense [basic 10B] ready, connect up to 4 DualSense.");
#else
        os_notify("OpenSense daemon is ready, connect up to 4 DualSense.");
#endif
    }
    else
    {
        os_notify("OpenSense daemon is not on? please turn on bluetooth");
    }
    last_bt_attempt = os_time_us();

    for (;;)
    {
        uint64_t now = os_time_us();

        if (now - last_handoff_check_us >= HANDOFF_CHECK_US)
        {
            last_handoff_check_us = now;
            if (handoff_superseded())
                handoff_release_and_idle();
        }
#ifdef DEBUG
        if (!s_st_t0)
            s_st_t0 = now;
        if (now - s_st_t0 >= 5000000ull)
        {
            int active_pads = 0, open_vpads = 0;
            for (int i = 0; i < OS_MAX_PADS; i++)
            {
                if (s_pads[i].connected)
                    active_pads++;
                if (os_vpad_is_open_slot(i))
                    open_vpads++;
            }
            dbg("stats 5s: events=%llu reports=%llu maxgap=%llums softgaps=%u pads=%d vpads=%d ev20=%u cappatch=%u out_ok=%u out_err=%u",
                (unsigned long long)s_st_events, (unsigned long long)s_st_reports,
                (unsigned long long)(s_st_maxgap_us / 1000), s_st_softgaps,
                active_pads, open_vpads, s_st_ev20, s_st_cappatch, s_st_out_ok, s_st_out_err);
            s_st_ev20 = 0;
            s_st_cappatch = 0;
            s_st_out_ok = 0;
            s_st_out_err = 0;
            s_st_t0 = now;
            s_st_events = 0;
            s_st_reports = 0;
            s_st_maxgap_us = 0;
            s_st_softgaps = 0;
        }
#endif

        if (bt_ok)
            os_bt_poll();
        else
        {
            if (now - last_bt_attempt >= BT_RETRY_US)
            {
                last_bt_attempt = now;
                {
                    int bt_rc = os_bt_init();

                    if (bt_rc != 0)
                        DBG_ONCE(s_dbg_retry, "bt retry rc=%d", bt_rc);
                    bt_ok = bt_rc == 0;
                }
                if (bt_ok)
                    os_notify("OpenSense daemon is ready, connect up to 4 DualSense.");
            }
            os_usleep(BT_POLL_TIMEOUT_MS * 1000u);
        }

        os_vpad_pump();

        if (now - last_rumble_check_us >= RUMBLE_POLL_US)
        {
            last_rumble_check_us = now;
            poll_rumble_and_keepalive_all(now);
        }
    }
}
#endif
