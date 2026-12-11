#include "opensense.h"
#include <stdio.h>
#include <string.h>

#define PS_PULSE_US 120000ull

#ifdef DEBUG
extern bool s_dbg_vpad_add;
extern bool s_dbg_insert;
extern bool s_dbg_rumble;
#endif

typedef struct
{
    uint32_t size;
    uint32_t type;
    uint32_t flags;
    uint32_t reserved;
} OsVpadParam;

typedef int (*os_pad_init_fn)(void);
typedef int (*os_pad_mbus_init_fn)(void);
typedef int (*os_pad_privilege_fn)(int);
typedef int (*os_pad_set_connection_fn)(int handle, int connection);
typedef int (*os_pad_add_device_fn)(const OsVpadParam *param, int *out_handle);
typedef int (*os_pad_insert_fn)(int handle, const void *data);
typedef int (*os_pad_delete_fn)(int handle);
typedef int (*os_pad_get_setting_fn)(int handle, void *setting);
typedef int (*os_mbus_init_fn)(void);

typedef struct
{
    int handle;
    uint64_t last_send_us;
    uint32_t last_buttons;
    uint8_t last_lx;
    uint8_t last_ly;
    uint8_t last_rx;
    uint8_t last_ry;
    uint8_t last_l2;
    uint8_t last_r2;
    uint8_t last_touch_fingers;
    uint8_t last_touch_id[ORBIS_PAD_MAX_TOUCH_NUM];
    uint16_t last_touch_x[ORBIS_PAD_MAX_TOUCH_NUM];
    uint16_t last_touch_y[ORBIS_PAD_MAX_TOUCH_NUM];
    bool ps_pulsed_once;
    bool ps_press_active;
    uint64_t ps_release_us;
    OrbisPadData last_frame;
} OsVpadSlot;

static int s_h_mbus;
static int s_h_pad;
static os_pad_init_fn s_pad_init;
static os_pad_mbus_init_fn s_pad_mbus_init;
static os_pad_privilege_fn s_pad_privilege;
static os_pad_set_connection_fn s_pad_set_connection;
static os_pad_add_device_fn s_pad_add_device;
static os_pad_insert_fn s_pad_insert;
static os_pad_delete_fn s_pad_delete;
static os_pad_get_setting_fn s_pad_get_setting;
static os_mbus_init_fn s_mbus_init;

static OsVpadSlot s_slots[OS_MAX_PADS];
static bool s_slots_ready;

static void
ensure_slots_initialized(void)
{
    if (s_slots_ready)
        return;
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        memset(&s_slots[i], 0, sizeof(s_slots[i]));
        s_slots[i].handle = -1;
        s_slots[i].last_lx = 128;
        s_slots[i].last_ly = 128;
        s_slots[i].last_rx = 128;
        s_slots[i].last_ry = 128;
        s_slots[i].last_frame.leftStick.x = 128;
        s_slots[i].last_frame.leftStick.y = 128;
        s_slots[i].last_frame.rightStick.x = 128;
        s_slots[i].last_frame.rightStick.y = 128;
        s_slots[i].last_frame.quat.w = 1.0f;
        s_slots[i].last_frame.vel.y = 1.0f;
        s_slots[i].last_frame.connected = 1;
        s_slots[i].last_frame.count = 1;
    }
    s_slots_ready = true;
}

#ifdef OS_HOST_TEST
static int s_mock_next_handle = 0x100;
static OrbisPadData s_mock_last_inserted[OS_MAX_PADS];
static uint32_t s_mock_insert_count[OS_MAX_PADS];
static uint8_t s_mock_remote_setting[OS_MAX_PADS][128];

static int
mock_pad_add_device(const OsVpadParam *param, int *out_handle)
{
    if (!param || param->size != sizeof(OsVpadParam) || !out_handle)
        return -1;
    *out_handle = s_mock_next_handle++;
    return 0;
}

static int
mock_pad_set_connection(int handle, int connection)
{
    (void)handle;
    (void)connection;
    return 0;
}

static int
mock_pad_insert(int handle, const void *data)
{
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_slots[i].handle == handle)
        {
            memcpy(&s_mock_last_inserted[i], data, sizeof(OrbisPadData));
            s_mock_insert_count[i]++;
            return 0;
        }
    }
    return -1;
}

static int
mock_pad_delete(int handle)
{
    (void)handle;
    return 0;
}

static int
mock_pad_get_setting(int handle, void *setting)
{
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_slots[i].handle == handle)
        {
            memcpy(setting, s_mock_remote_setting[i], 128);
            return 0;
        }
    }
    return -1;
}

void
os_test_vpad_set_remote(int slot, uint8_t large, uint8_t small,
    uint8_t r, uint8_t g, uint8_t b)
{
    if (slot < 0 || slot >= OS_MAX_PADS)
        return;
    s_mock_remote_setting[slot][3] = large;
    s_mock_remote_setting[slot][4] = small;
    s_mock_remote_setting[slot][5] = r;
    s_mock_remote_setting[slot][6] = g;
    s_mock_remote_setting[slot][7] = b;
}

const OrbisPadData *
os_test_vpad_last_data(int slot, uint32_t *out_count)
{
    if (slot < 0 || slot >= OS_MAX_PADS)
        return NULL;
    if (out_count)
        *out_count = s_mock_insert_count[slot];
    return &s_mock_last_inserted[slot];
}
#endif

static int
load_prx(const char *name, int *out_handle)
{
    char path[256];
    int handle = 0;

    snprintf(path, sizeof(path), "/system/common/lib/%s", name);
    if (os_load_prx(path, &handle) == 0 && handle != 0)
    {
        *out_handle = handle;
        return 0;
    }
    if (os_load_prx(name, &handle) == 0 && handle != 0)
    {
        *out_handle = handle;
        return 0;
    }
    dbg("prx load failed %s", name);
    return -1;
}

static void *
resolve(int handle, const char *symbol)
{
    void *addr = NULL;

    os_dlsym(handle, symbol, &addr);
    if (!addr)
        dbg("dlsym missing %s", symbol);
    return addr;
}

static int
load_mbus(void)
{
    if (s_h_mbus)
        return 0;
    if (load_prx("libSceMbus.sprx", &s_h_mbus) != 0)
        return -1;
    s_mbus_init = (os_mbus_init_fn)resolve(s_h_mbus, "sceMbusInit");
    if (s_mbus_init)
        s_mbus_init();
    return 0;
}

int
os_vpad_init(void)
{
    ensure_slots_initialized();
#ifdef OS_HOST_TEST
    (void)s_h_mbus;
    (void)s_pad_init;
    (void)s_pad_mbus_init;
    (void)s_pad_privilege;
    (void)s_mbus_init;
    (void)load_mbus;
    s_h_pad = 1;
    s_pad_set_connection = mock_pad_set_connection;
    s_pad_add_device = mock_pad_add_device;
    s_pad_insert = mock_pad_insert;
    s_pad_delete = mock_pad_delete;
    s_pad_get_setting = mock_pad_get_setting;
    return 0;
#else
    if (s_h_pad)
        return (s_pad_add_device && s_pad_insert) ? 0 : -1;
    if (load_mbus() != 0)
        return -1;
    if (load_prx("libScePad.sprx", &s_h_pad) != 0)
        return -1;

    s_pad_init = (os_pad_init_fn)resolve(s_h_pad, "scePadInit");
    s_pad_mbus_init = (os_pad_mbus_init_fn)resolve(s_h_pad, "scePadMbusInit");
    s_pad_privilege = (os_pad_privilege_fn)resolve(s_h_pad, "scePadSetProcessPrivilege");
    s_pad_set_connection = (os_pad_set_connection_fn)resolve(s_h_pad, "scePadSetConnection");
    s_pad_add_device = (os_pad_add_device_fn)resolve(s_h_pad, "scePadVirtualDeviceAddDevice");
    s_pad_insert = (os_pad_insert_fn)resolve(s_h_pad, "scePadVirtualDeviceInsertData");
    s_pad_delete = (os_pad_delete_fn)resolve(s_h_pad, "scePadVirtualDeviceDeleteDevice");
    s_pad_get_setting = (os_pad_get_setting_fn)resolve(s_h_pad, "scePadVirtualDeviceGetRemoteSetting");

    if (s_pad_init)
        s_pad_init();
    if (s_pad_mbus_init)
        s_pad_mbus_init();
    if (s_pad_privilege)
    {
        int priv_rc = s_pad_privilege(1);

        if (priv_rc != 0)
            dbg("vpad privilege rc=%d", priv_rc);
    }
    if (!s_pad_add_device || !s_pad_insert)
        return -1;
    return 0;
#endif
}

static int
insert_slot(OsVpadSlot *s, const OrbisPadData *data)
{
    int rc;

    if (!s || s->handle < 0 || !s_pad_insert)
        return -1;
    rc = s_pad_insert(s->handle, data);
    if (rc != 0)
        DBG_ONCE(s_dbg_insert, "vpad insert rc=%d", rc);
    return rc;
}

static void
init_pad_frame(OrbisPadData *pulse)
{
    memset(pulse, 0, sizeof(*pulse));
    pulse->leftStick.x = 128;
    pulse->leftStick.y = 128;
    pulse->rightStick.x = 128;
    pulse->rightStick.y = 128;
    pulse->quat.w = 1.0f;
    // OpenOrbis v0.5.4 pad.h swaps names: vel (0x1C) = acceleration (g),
    // acell (0x28) = angularVelocity (rad/s). Stationary pad has 0 rad/s.
    pulse->vel.y = 1.0f;
    pulse->connected = 1;
    pulse->count = 1;
}

static void
pulse_ps_button_slot(OsVpadSlot *s)
{
    OrbisPadData pulse;

    init_pad_frame(&pulse);
    pulse.buttons = OS_BUTTON_PS;
    pulse.timestamp = os_time_us();
    insert_slot(s, &pulse);
    s->ps_press_active = true;
    s->ps_release_us = pulse.timestamp + PS_PULSE_US;
    s->last_buttons = OS_BUTTON_PS;
    s->last_lx = 128;
    s->last_ly = 128;
    s->last_rx = 128;
    s->last_ry = 128;
    s->last_l2 = 0;
    s->last_r2 = 0;
    s->last_touch_fingers = 0;
    memset(s->last_touch_id, 0, sizeof(s->last_touch_id));
    memset(s->last_touch_x, 0, sizeof(s->last_touch_x));
    memset(s->last_touch_y, 0, sizeof(s->last_touch_y));
    s->last_frame = pulse;
    s->last_send_us = pulse.timestamp;
}

void
os_vpad_pump(void)
{
    uint64_t now = 0;

    ensure_slots_initialized();
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        OsVpadSlot *s = &s_slots[i];
        OrbisPadData pulse;

        if (s->handle < 0 || !s->ps_press_active)
            continue;
        if (!now)
            now = os_time_us();
        if (now < s->ps_release_us)
            continue;

        pulse = s->last_frame;
        pulse.buttons &= ~OS_BUTTON_PS;
        pulse.connected = 1;
        pulse.count = 1;
        pulse.timestamp = now;
        insert_slot(s, &pulse);
        s->ps_press_active = false;
        s->last_buttons = pulse.buttons;
        s->last_frame = pulse;
        s->last_send_us = now;
    }
}

int
os_vpad_open_slot(int slot)
{
    OsVpadSlot *s;
    OsVpadParam param;
    int handle = -1;
    int rc;

    ensure_slots_initialized();
    if (slot < 0 || slot >= OS_MAX_PADS)
        return -1;
    s = &s_slots[slot];
    if (s->handle >= 0)
        return 0;
    if (os_vpad_init() != 0)
        return -1;

    memset(&param, 0, sizeof(param));
    param.size = sizeof(param);
    param.type = 1; // DualShock 4
    rc = s_pad_add_device(&param, &handle);
    if (rc < 0 || handle < 0)
    {
        DBG_ONCE(s_dbg_vpad_add, "vpad add slot=%d rc=%d handle=%d", slot, rc, handle);
        return rc < 0 ? rc : -1;
    }
    s->handle = handle;
    if (s_pad_set_connection)
        s_pad_set_connection(handle, 1);
    if (!s->ps_pulsed_once)
    {
        s->ps_pulsed_once = true;
        pulse_ps_button_slot(s);
    }
    return 0;
}

void
os_vpad_close_slot(int slot)
{
    OsVpadSlot *s;

    ensure_slots_initialized();
    if (slot < 0 || slot >= OS_MAX_PADS)
        return;
    s = &s_slots[slot];
    if (s->handle < 0)
        return;
    if (s_pad_set_connection)
        s_pad_set_connection(s->handle, 0);
    os_usleep(30000);
    if (s_pad_delete)
        s_pad_delete(s->handle);
    memset(s, 0, sizeof(*s));
    s->handle = -1;
    s->last_lx = 128;
    s->last_ly = 128;
    s->last_rx = 128;
    s->last_ry = 128;
    init_pad_frame(&s->last_frame);
}

void
os_vpad_close_all(void)
{
    ensure_slots_initialized();
    for (int i = 0; i < OS_MAX_PADS; i++)
    {
        if (s_slots[i].handle >= 0)
            os_vpad_close_slot(i);
    }
}

bool
os_vpad_is_open_slot(int slot)
{
    ensure_slots_initialized();
    if (slot < 0 || slot >= OS_MAX_PADS)
        return false;
    return s_slots[slot].handle >= 0;
}

static bool
os_touch_unchanged_slot(const OsVpadSlot *s, const OrbisPadData *data)
{
    if (data->touch.fingers != s->last_touch_fingers)
        return false;
    for (unsigned i = 0; i < ORBIS_PAD_MAX_TOUCH_NUM; i++)
    {
        if (data->touch.touch[i].finger != s->last_touch_id[i] ||
            data->touch.touch[i].x != s->last_touch_x[i] ||
            data->touch.touch[i].y != s->last_touch_y[i])
            return false;
    }
    return true;
}

int
os_vpad_send_slot_at(int slot, const void *pad_data, uint64_t now)
{
    const OrbisPadData *data = pad_data;
    OsVpadSlot *s;
    OrbisPadData copy;
    uint32_t eff_buttons;
    bool has_motion;

    ensure_slots_initialized();
    if (!data || slot < 0 || slot >= OS_MAX_PADS)
        return -1;
    s = &s_slots[slot];
    if (s->handle < 0 || !s_pad_insert)
        return -1;

    eff_buttons = data->buttons;
    if (s->ps_press_active)
    {
        if (now < s->ps_release_us)
            eff_buttons |= OS_BUTTON_PS;
        else
            s->ps_press_active = false;
    }

    has_motion = (data->acell.x > 0.03f || data->acell.x < -0.03f ||
        data->acell.y > 0.03f || data->acell.y < -0.03f ||
        data->acell.z > 0.03f || data->acell.z < -0.03f);

    if (!has_motion &&
        eff_buttons == s->last_buttons &&
        os_abs_diff_u8(data->leftStick.x, s->last_lx) <= 1 &&
        os_abs_diff_u8(data->leftStick.y, s->last_ly) <= 1 &&
        os_abs_diff_u8(data->rightStick.x, s->last_rx) <= 1 &&
        os_abs_diff_u8(data->rightStick.y, s->last_ry) <= 1 &&
        os_abs_diff_u8(data->analogButtons.l2, s->last_l2) <= 2 &&
        os_abs_diff_u8(data->analogButtons.r2, s->last_r2) <= 2 &&
        os_touch_unchanged_slot(s, data))
    {
        if (now - s->last_send_us < 20000ull)
            return 0;
    }

    copy = *data;
    copy.buttons = eff_buttons;
    copy.connected = 1;
    copy.timestamp = now;
    copy.count = 1;
    if (copy.quat.x == 0.0f && copy.quat.y == 0.0f &&
        copy.quat.z == 0.0f && copy.quat.w == 0.0f)
    {
        copy.quat.w = 1.0f;
    }
    if (copy.vel.x == 0.0f && copy.vel.y == 0.0f && copy.vel.z == 0.0f &&
        copy.acell.x == 0.0f && copy.acell.y == 0.0f && copy.acell.z == 0.0f)
    {
        copy.vel.y = 1.0f;
    }
    if ((copy.buttons & ORBIS_PAD_BUTTON_TOUCH_PAD) && copy.touch.fingers == 0)
    {
        copy.touch.fingers = 1;
        copy.touch.touch[0].finger = 0;
        copy.touch.touch[0].x = 960;
        copy.touch.touch[0].y = 470;
    }

    s->last_buttons = copy.buttons;
    s->last_lx = copy.leftStick.x;
    s->last_ly = copy.leftStick.y;
    s->last_rx = copy.rightStick.x;
    s->last_ry = copy.rightStick.y;
    s->last_l2 = copy.analogButtons.l2;
    s->last_r2 = copy.analogButtons.r2;
    s->last_touch_fingers = data->touch.fingers;
    for (unsigned i = 0; i < ORBIS_PAD_MAX_TOUCH_NUM; i++)
    {
        s->last_touch_id[i] = data->touch.touch[i].finger;
        s->last_touch_x[i] = data->touch.touch[i].x;
        s->last_touch_y[i] = data->touch.touch[i].y;
    }
    s->last_frame = copy;
    s->last_send_us = now;
    return insert_slot(s, &copy);
}

int
os_vpad_get_rumble_slot(int slot, uint8_t *large, uint8_t *small, uint8_t color[3])
{
    uint8_t setting[128];
    OsVpadSlot *s;
    int rc;

    ensure_slots_initialized();
    if (!large || !small || !color || slot < 0 || slot >= OS_MAX_PADS)
        return -1;
    s = &s_slots[slot];
    if (s->handle < 0 || !s_pad_get_setting)
        return -1;

    memset(setting, 0, sizeof(setting));
    rc = s_pad_get_setting(s->handle, setting);
    if (rc != 0)
    {
        DBG_ONCE(s_dbg_rumble, "rumble get slot=%d rc=%d", slot, rc);
        return -1;
    }
#ifdef DEBUG
    {
        static uint8_t s_last_setting[OS_MAX_PADS][16];
        static int s_setting_logs;
        if (memcmp(s_last_setting[slot], setting, 16) != 0 && s_setting_logs < 120)
        {
            s_setting_logs++;
            memcpy(s_last_setting[slot], setting, 16);
            dbg("P%d vpad setting %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
                slot + 1, setting[0], setting[1], setting[2], setting[3], setting[4], setting[5],
                setting[6], setting[7], setting[8], setting[9], setting[10], setting[11],
                setting[12], setting[13], setting[14], setting[15]);
        }
    }
#endif
    *large = setting[3];
    *small = setting[4];
    color[0] = setting[5];
    color[1] = setting[6];
    color[2] = setting[7];
    return 0;
}

int
os_vpad_open(void)
{
    return os_vpad_open_slot(0);
}

bool
os_vpad_is_open(void)
{
    return os_vpad_is_open_slot(0);
}

void
os_vpad_close(void)
{
    os_vpad_close_slot(0);
}

int
os_vpad_send_at(const void *pad_data, uint64_t now)
{
    return os_vpad_send_slot_at(0, pad_data, now);
}

int
os_vpad_get_rumble(uint8_t *large, uint8_t *small, uint8_t color[3])
{
    return os_vpad_get_rumble_slot(0, large, small, color);
}
