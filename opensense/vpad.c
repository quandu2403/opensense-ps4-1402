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
static int s_vpad_handle = -1;
static uint64_t s_last_send_us;
static uint32_t s_last_buttons;
static uint8_t s_last_lx;
static uint8_t s_last_ly;
static uint8_t s_last_rx;
static uint8_t s_last_ry;
static uint8_t s_last_l2;
static uint8_t s_last_r2;
static uint8_t s_last_touch_fingers;
static uint8_t s_last_touch_id[ORBIS_PAD_MAX_TOUCH_NUM];
static uint16_t s_last_touch_x[ORBIS_PAD_MAX_TOUCH_NUM];
static uint16_t s_last_touch_y[ORBIS_PAD_MAX_TOUCH_NUM];
static bool s_ps_pulsed_once;
static bool s_ps_press_active;
static uint64_t s_ps_release_us;

/*
 * loads a ps4 system module into the process,
 * then gives back a handle you can pull functions from later
 */
static int
load_prx(const char *name, int *out_handle)
{
    char path[256];
    int handle = 0;

    // try the full system path first, then the bare module name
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
    // -1 if both paths fail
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
    // already loaded once? skip it
    if (s_h_mbus)
        return 0;
    if (load_prx("libSceMbus.sprx", &s_h_mbus) != 0)
    {
        return -1;
    }
    s_mbus_init = (os_mbus_init_fn)resolve(s_h_mbus, "sceMbusInit");
    if (s_mbus_init)
        s_mbus_init();
    return 0;
}

int
os_vpad_init(void)
{
    if (s_h_pad)
        return (s_pad_add_device && s_pad_insert) ? 0 : -1; // 0 = good, -1 = export missing
    if (load_mbus() != 0)
    {
        return -1; // mbus needs to be initialized first
    }
    if (load_prx("libScePad.sprx", &s_h_pad) != 0)
    {
        return -1;
    }
    // these sce names are long as hell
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
    // this tells libScePad the process is allowed to use virtual devices,
    // without it, nothing works
    if (s_pad_privilege)
    {
        int priv_rc = s_pad_privilege(1);

        if (priv_rc != 0)
            dbg("vpad privilege rc=%d", priv_rc);
    }
    if (!s_pad_add_device || !s_pad_insert)
    {
        return -1;
    }
    return 0;
}

static int
insert(const OrbisPadData *data)
{
    int rc;

    if (s_vpad_handle < 0 || !s_pad_insert)
        return -1;
    rc = s_pad_insert(s_vpad_handle, data);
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
    pulse->acell.y = -1.0f;
    pulse->connected = 1;
    pulse->count = 1;
}

static void
pulse_ps_button(void)
{
    OrbisPadData pulse;

    init_pad_frame(&pulse);
    pulse.buttons = OS_BUTTON_PS;
    pulse.timestamp = os_time_us();
    insert(&pulse);
    s_ps_press_active = true;
    s_ps_release_us = pulse.timestamp + PS_PULSE_US;
    s_last_buttons = 0;
    s_last_send_us = pulse.timestamp;
}

void
os_vpad_pump(void)
{
    OrbisPadData pulse;
    uint64_t now;

    if (!s_ps_press_active)
        return;
    now = os_time_us();
    if (now < s_ps_release_us)
        return;
    init_pad_frame(&pulse);
    pulse.timestamp = now;
    insert(&pulse);
    s_ps_press_active = false;
    s_last_buttons = 0;
    s_last_send_us = now;
}

int
os_vpad_open(void)
{
    OsVpadParam param;
    int handle = -1;
    int rc;

    if (s_vpad_handle >= 0)
        return 0;
    if (os_vpad_init() != 0)
    {
        return -1;
    }
    memset(&param, 0, sizeof(param)); // zero everything
    param.size = sizeof(param); // size handshake, libScePad wants it
    param.type = 1; // 1 means dualshock 4
    rc = s_pad_add_device(&param, &handle);
    if (rc < 0 || handle < 0)
    {
        DBG_ONCE(s_dbg_vpad_add, "vpad add rc=%d handle=%d", rc, handle);
        return rc < 0 ? rc : -1;
    }
    s_vpad_handle = handle;
    // 1 connects and activates the virtual pad
    if (s_pad_set_connection)
        s_pad_set_connection(handle, 1);
    if (!s_ps_pulsed_once)
    {
        s_ps_pulsed_once = true;
        pulse_ps_button();
    }
    return 0;
}

void
os_vpad_close(void)
{
    if (s_vpad_handle < 0) // nothing open, nothing to do
        return;
    if (s_pad_set_connection)
        s_pad_set_connection(s_vpad_handle, 0);
    // let the pad bus see it disconnect before delete
    os_usleep(30000); // 30 ms
    if (s_pad_delete)
        s_pad_delete(s_vpad_handle);
    s_vpad_handle = -1; // reset
    s_ps_pulsed_once = false;
    s_ps_press_active = false;
}

static bool
os_touch_unchanged(const OrbisPadData *data)
{
    if (data->touch.fingers != s_last_touch_fingers)
        return false;
    for (unsigned i = 0; i < ORBIS_PAD_MAX_TOUCH_NUM; i++)
    {
        if (data->touch.touch[i].finger != s_last_touch_id[i] ||
            data->touch.touch[i].x != s_last_touch_x[i] ||
            data->touch.touch[i].y != s_last_touch_y[i])
            return false;
    }
    return true;
}

int
os_vpad_send_at(const void *pad_data, uint64_t now)
{
    const OrbisPadData *data = pad_data;
    OrbisPadData copy;

    if (!data)
        return -1;
    if (s_vpad_handle < 0 || !s_pad_insert)
        return -1;
    // caller timestamp avoids a second clock syscall per report
    // buttons must match byte for byte, sticks can drift by 1 tick,
    // triggers by 2, and touch has to be exactly unchanged
    if (data->buttons == s_last_buttons &&
        os_abs_diff_u8(data->leftStick.x, s_last_lx) <= 1 &&
        os_abs_diff_u8(data->leftStick.y, s_last_ly) <= 1 &&
        os_abs_diff_u8(data->rightStick.x, s_last_rx) <= 1 &&
        os_abs_diff_u8(data->rightStick.y, s_last_ry) <= 1 &&
        os_abs_diff_u8(data->analogButtons.l2, s_last_l2) <= 2 &&
        os_abs_diff_u8(data->analogButtons.r2, s_last_r2) <= 2 &&
        os_touch_unchanged(data))
    {
        // keep a 20 ms heartbeat even when nothing moved
        if (now - s_last_send_us < 20000ull)
            return 0;
    }

    copy = *data;
    copy.connected = 1;
    copy.timestamp = now;
    // count is the sample count for this packet.
    // OneFamily sets it to 1 every frame [vpad.c:393], so keep it at 1,
    // otherwise it just grows until it wraps
    copy.count = 1;
    copy.quat.w = 1.0f;
    copy.acell.y = -1.0f;
    if ((copy.buttons & ORBIS_PAD_BUTTON_TOUCH_PAD) && copy.touch.fingers == 0)
    {
        copy.touch.fingers = 1;
        copy.touch.touch[0].finger = 0;
        copy.touch.touch[0].x = 960;
        copy.touch.touch[0].y = 470;
    }
    s_last_buttons = copy.buttons;
    s_last_lx = copy.leftStick.x;
    s_last_ly = copy.leftStick.y;
    s_last_rx = copy.rightStick.x;
    s_last_ry = copy.rightStick.y;
    s_last_l2 = copy.analogButtons.l2;
    s_last_r2 = copy.analogButtons.r2;
    s_last_touch_fingers = data->touch.fingers;
    for (unsigned i = 0; i < ORBIS_PAD_MAX_TOUCH_NUM; i++)
    {
        s_last_touch_id[i] = data->touch.touch[i].finger;
        s_last_touch_x[i] = data->touch.touch[i].x;
        s_last_touch_y[i] = data->touch.touch[i].y;
    }
    s_last_send_us = now;
    return insert(&copy);
}

bool
os_vpad_is_open(void)
{
    return s_vpad_handle >= 0;
}

int
os_vpad_get_rumble(uint8_t *large, uint8_t *small, uint8_t color[3])
{
    uint8_t setting[128];
    int rc;
    if (!large || !small || !color)
        return -1;
    if (s_vpad_handle < 0 || !s_pad_get_setting)
        return -1;
    memset(setting, 0, sizeof(setting));
    rc = s_pad_get_setting(s_vpad_handle, setting);
    if (rc != 0)
    {
        DBG_ONCE(s_dbg_rumble, "rumble get rc=%d", rc);
        return -1;
    }
    *large = setting[3];
    *small = setting[4];
    color[0] = setting[5];
    color[1] = setting[6];
    color[2] = setting[7];
    return 0;
}
