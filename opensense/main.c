#include "opensense.h"
#include <orbis/_types/pad.h>
#include <string.h>
#define BT_RETRY_US 5000000ull
#define BT_GAP_SOFT_US 5000000ull
#define BT_GAP_HARD_US 20000000ull
#define BT_POLL_TIMEOUT_MS 4
#define RUMBLE_POLL_US 20000ull // 50hz rumble poll
#define OUTPUT_REARM_US 500000ull
#ifdef DEBUG
bool s_dbg_vpad_add;
bool s_dbg_insert;
bool s_dbg_rumble;
static bool s_dbg_crc;
static bool s_dbg_get;
static bool s_dbg_envelope;
static bool s_dbg_output;
static bool s_dbg_retry;
static bool s_dbg_bt_open;
static bool s_dbg_bt_kqueue;
static bool s_dbg_bt_kevent;
static bool s_dbg_bt_mask;
static bool s_dbg_bt_patch;
static bool s_dbg_bt_register;
#endif
#define BT_IOCTL_REGISTER 0x8004622Bul // 0x2B: Put this on the bluetooth event listener
#define BT_IOCTL_GET_REPORT 0x80206233ul // 0x33: Fetch input report
#define BT_IOCTL_SEND_REPORT 0x80206232ul // 0x32: push a report TO the pad [rumble, leds]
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
static int s_bt_fd = -1;
static int s_bt_kq = -1;
static bool s_bt_connected;
static uint64_t s_bt_address;
static uint64_t s_last_input_us;
static bool s_gap_neutral;
static uint8_t s_rumble_seq;
static bool s_output_ready;
static bool s_output_force;

static void
handle_report(const uint8_t *report, size_t length)
{
    uint8_t simple[10];
    const uint8_t *data;
    OrbisPadData pad;
    size_t data_len;
    if (length == 78 && report[0] == 0x31)
    {
        // The crc travels little endian in the last four bytes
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

    else if (length == 10 && report[0] == 0x01)
    {
        memset(simple, 0, sizeof(simple));
        for (unsigned i = 0; i < 4; i++)
            simple[i] = report[i + 1];
        simple[4] = report[8];
        simple[5] = report[9];
        simple[7] = report[5];
        simple[8] = report[6];
        simple[9] = report[7] & 3;
        data = simple;
        data_len = sizeof(simple);
    }
    else
        return;
    if ((data[7] & 0x0F) > 8)
        return;

    uint64_t now = os_time_us();

    if (!s_bt_connected || now - s_last_input_us > OUTPUT_REARM_US)
    {
        s_output_ready = false;
        s_output_force = true;
    }
    s_bt_connected = true;
    s_last_input_us = now;
    s_gap_neutral = false;

    os_ds_decode(data, data_len, &pad);
    if (!os_vpad_is_open())
        os_vpad_open();
    os_vpad_send_at(&pad, now);
}

static void
close_transport(void)
{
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
    // report types 0x18 thru 0x20... 9 bits needs a 8 byte write
    uint64_t mask = 0x1FF000000ull;
    long rc;

    // Opens the bluetooth driver
    // Also 2 means O_RDWR
    s_bt_fd = os_open("/dev/bt", 2, 0);
    if (s_bt_fd < 0)
    {
        DBG_ONCE(s_dbg_bt_open, "bt open rc=%d", s_bt_fd);
        return -1; // no file means no pad [give up for now.....]
    }
    s_bt_kq = os_kqueue();
    if (s_bt_kq < 0)
    {
        DBG_ONCE(s_dbg_bt_kqueue, "bt kqueue rc=%d", s_bt_kq);
        close_transport(); // fd already opened so put it down
        return -1;
    }
    memset(&change, 0, sizeof(change));
    change.ident = (uint64_t)s_bt_fd;
    change.filter = -1; // EVFILT_READ
    change.flags = 1; // EV_ADD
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

    // let the DualSense vid/pid through the kernel bthid allowlist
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

    return 0;
}

int
os_bt_poll(void)
{
    OsKevent event;
    OsKeventTimeout timeout;
    uint8_t buffer[256];
    int processed = 0;
    while (s_bt_fd >= 0 && s_bt_kq >= 0 && processed < 32)
    {
        timeout.sec = 0;
        timeout.nsec = BT_POLL_TIMEOUT_MS * 1000000L; // the 4 ms wait itself

        long ready = os_kevent(s_bt_kq, NULL, 0, &event, 1, &timeout);
        if (ready <= 0)
        {
            if (processed == 0 && s_bt_connected)
            {
                uint64_t now = os_time_us();
                uint64_t gap = now - s_last_input_us;

                if (gap > BT_GAP_SOFT_US && !s_gap_neutral)
                {
                    OrbisPadData blank;

                    memset(&blank, 0, sizeof(blank));
                    blank.leftStick.x = 128;
                    blank.leftStick.y = 128;
                    blank.rightStick.x = 128;
                    blank.rightStick.y = 128;

                    s_gap_neutral = true;
                    os_vpad_send_at(&blank, now);
                }
                if (gap > BT_GAP_HARD_US)
                {
                    s_bt_connected = false;
                    s_bt_address = 0;
                    os_vpad_close();
                }
            }
            break;
        }

        long count = os_read(s_bt_fd, buffer, sizeof(buffer));
        if (count <= 0)
            break;
        // 16 bytes each record... first byte is the event type
        // next 7 are padding... the address sits at offset 8
        for (long pos = 0; pos + 16 <= count; pos += 16)
        {
            uint8_t ev_type = buffer[pos];
            uint64_t address = 0;
            OsBtReportReq req;
            uint8_t report[80];
            long result;

            if (ev_type < BT_EVENT_FIRST || ev_type > BT_EVENT_LAST)
            {
                continue;
            }

            for (unsigned i = 0; i < 8; i++)
                address |= ((uint64_t)buffer[pos + 8 + i]) << (8 * i);

            memset(&req, 0, sizeof(req));
            req.address = address;
            req.buffer = report;
            req.capacity = sizeof(report);

            result = os_ioctl(s_bt_fd, BT_IOCTL_GET_REPORT, &req);
            if (result <= 0)
                DBG_ONCE(s_dbg_get,
                    "bt get rc=%ld ev=0x%02x addr=0x%llx", result, ev_type,
                    (unsigned long long)address);

            // The kernel returns [len][0x1f] followed by the report body
            // Since len include these 2 bytes... must equal to body length + 2
            if (result >= 2 && result <= (long)sizeof(report) &&
                (long)report[0] + 2 == result && report[1] == 0x1F)
            {
                s_bt_address = address;
                handle_report(report + 2, (size_t)(result - 2));
            }
            else if (result >= 1)
                DBG_ONCE(s_dbg_envelope,
                    "bt bad envelope rc=%ld id=0x%02x tag=0x%02x", result,
                    report[0], report[1]);
        }

        processed++;
    }

    return processed != 0;
}

static void
bt_send_output(uint8_t *out)
{
    OsBtSendReq req;
    uint32_t crc;

    crc = os_ds_crc32(0xA2, out, 74);
    for (unsigned i = 0; i < 4; i++)
        out[74 + i] = crc >> (8 * i);

    memset(&req, 0, sizeof(req));
    req.address = s_bt_address;
    req.buffer = out;
    req.size = 78;
    req.report_id = 0x31;
    {
        long out_rc = os_ioctl(s_bt_fd, BT_IOCTL_SEND_REPORT, &req);

        if (out_rc < 0)
        {
            // unknown? 0x802f3707 exact name is unknown
            DBG_ONCE(s_dbg_output, "bt output rc=%ld", out_rc);
        }
    }
}

void
os_bt_send_rumble(uint8_t large, uint8_t small, const uint8_t color[3])
{
    uint8_t out[78];

    if (s_bt_fd < 0 || !s_bt_connected || !s_bt_address)
    {
        return;
    }
    if (!s_output_ready)
    {
        memset(out, 0, sizeof(out));
        out[0] = 0x31;
        out[1] = (s_rumble_seq++ & 0x0F) << 4;
        out[2] = 0x10;
        out[41] = 0x02;
        out[44] = 0x02;
        bt_send_output(out);
        s_output_ready = true;
    }
    memset(out, 0, sizeof(out));
    out[0] = 0x31;
    // count goes up each send so repeat frames don't read as copies
    out[1] = (s_rumble_seq++ & 0x0F) << 4;
    out[2] = 0x10; // dualshock output tag
    out[3] = 0x03; // rumble and compatible vibration flags
    out[4] = 0x14; // lightbar and player indicator
    out[5] = small; // right motor
    out[6] = large; // left motor
    out[46] = 0x04; // player leds
    out[47] = color[0] > 63 ? 255 : (uint8_t)(color[0] * 4);
    out[48] = color[1] > 63 ? 255 : (uint8_t)(color[1] * 4);
    out[49] = color[2] > 63 ? 255 : (uint8_t)(color[2] * 4);
    bt_send_output(out);
}

bool
os_bt_connected(void)
{
    return s_bt_connected;
}

int
main(void)
{
    static uint8_t last_large;
    static uint8_t last_small;
    static uint8_t last_color[3];
    static uint64_t last_rumble_us;
    static uint64_t last_rumble_check_us;
    uint64_t last_bt_attempt;
    bool bt_ok;

    os_kernel_init();

    if (os_vpad_init() != 0)
    {
        os_notify("OpenSense, Virtual pad init failed, reboot your console");
    }

    {
        int bt_rc = os_bt_init();

        if (bt_rc != 0)
            dbg("bt init rc=%d", bt_rc);
        bt_ok = bt_rc == 0;
    }
    if (bt_ok)
        os_notify("OpenSense daemon is ready, connect your Dualsense Controller.");
    else
        os_notify("OpenSense daemon is not on? please turn on bluetooth");
    last_bt_attempt = os_time_us();

    for (;;)
    {
        uint64_t now = os_time_us();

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
                    os_notify("OpenSense daemon is ready, connect your Dualsense Controller.");
            }
            os_usleep(BT_POLL_TIMEOUT_MS * 1000u);
        }

        os_vpad_pump();

        if (now - last_rumble_check_us >= RUMBLE_POLL_US)
        {
            uint8_t large = 0;
            uint8_t small = 0;
            uint8_t color[3] = {0, 0, 0};

            last_rumble_check_us = now;

            if (os_vpad_get_rumble(&large, &small, color) == 0)
            {
                bool changed = s_output_force ||
                    (large != last_large) ||
                    (small != last_small) ||
                    (color[0] != last_color[0]) ||
                    (color[1] != last_color[1]) ||
                    (color[2] != last_color[2]);

                if (changed || ((large || small) && now - last_rumble_us >= 100000ull))
                {
                    last_large = large;
                    last_small = small;
                    last_color[0] = color[0];
                    last_color[1] = color[1];
                    last_color[2] = color[2];
                    last_rumble_us = now;

                    if (os_bt_connected())
                    {
                        os_bt_send_rumble(large, small, color);
                        s_output_force = false;
                    }
                }
            }
        }
    }
}
