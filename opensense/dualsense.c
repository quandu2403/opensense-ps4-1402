#include "opensense.h"
#include <string.h>

// Nominal DualSense BMI/ICM IMU scales (when BT feature report 0x05 is skipped on FW 13.x/14.x):
// Gyro full-scale +-2000 deg/s over signed 16-bit (+-32768 LSB), converted to rad/s
// Accel full-scale +-4 g over signed 16-bit (8192 LSB/g)
#define DS_GYRO_SCALE_RAD_S ((2000.0f * 0.01745329252f) / 32768.0f)
#define DS_ACCEL_SCALE_G (1.0f / 8192.0f)

static const uint32_t s_crc_table[256] =
    {
        0x00000000u, 0x77073096u, 0xee0e612cu, 0x990951bau, 0x076dc419u, 0x706af48fu, 0xe963a535u, 0x9e6495a3u,
        0x0edb8832u, 0x79dcb8a4u, 0xe0d5e91eu, 0x97d2d988u, 0x09b64c2bu, 0x7eb17cbdu, 0xe7b82d07u, 0x90bf1d91u,
        0x1db71064u, 0x6ab020f2u, 0xf3b97148u, 0x84be41deu, 0x1adad47du, 0x6ddde4ebu, 0xf4d4b551u, 0x83d385c7u,
        0x136c9856u, 0x646ba8c0u, 0xfd62f97au, 0x8a65c9ecu, 0x14015c4fu, 0x63066cd9u, 0xfa0f3d63u, 0x8d080df5u,
        0x3b6e20c8u, 0x4c69105eu, 0xd56041e4u, 0xa2677172u, 0x3c03e4d1u, 0x4b04d447u, 0xd20d85fdu, 0xa50ab56bu,
        0x35b5a8fau, 0x42b2986cu, 0xdbbbc9d6u, 0xacbcf940u, 0x32d86ce3u, 0x45df5c75u, 0xdcd60dcfu, 0xabd13d59u,
        0x26d930acu, 0x51de003au, 0xc8d75180u, 0xbfd06116u, 0x21b4f4b5u, 0x56b3c423u, 0xcfba9599u, 0xb8bda50fu,
        0x2802b89eu, 0x5f058808u, 0xc60cd9b2u, 0xb10be924u, 0x2f6f7c87u, 0x58684c11u, 0xc1611dabu, 0xb6662d3du,
        0x76dc4190u, 0x01db7106u, 0x98d220bcu, 0xefd5102au, 0x71b18589u, 0x06b6b51fu, 0x9fbfe4a5u, 0xe8b8d433u,
        0x7807c9a2u, 0x0f00f934u, 0x9609a88eu, 0xe10e9818u, 0x7f6a0dbbu, 0x086d3d2du, 0x91646c97u, 0xe6635c01u,
        0x6b6b51f4u, 0x1c6c6162u, 0x856530d8u, 0xf262004eu, 0x6c0695edu, 0x1b01a57bu, 0x8208f4c1u, 0xf50fc457u,
        0x65b0d9c6u, 0x12b7e950u, 0x8bbeb8eau, 0xfcb9887cu, 0x62dd1ddfu, 0x15da2d49u, 0x8cd37cf3u, 0xfbd44c65u,
        0x4db26158u, 0x3ab551ceu, 0xa3bc0074u, 0xd4bb30e2u, 0x4adfa541u, 0x3dd895d7u, 0xa4d1c46du, 0xd3d6f4fbu,
        0x4369e96au, 0x346ed9fcu, 0xad678846u, 0xda60b8d0u, 0x44042d73u, 0x33031de5u, 0xaa0a4c5fu, 0xdd0d7cc9u,
        0x5005713cu, 0x270241aau, 0xbe0b1010u, 0xc90c2086u, 0x5768b525u, 0x206f85b3u, 0xb966d409u, 0xce61e49fu,
        0x5edef90eu, 0x29d9c998u, 0xb0d09822u, 0xc7d7a8b4u, 0x59b33d17u, 0x2eb40d81u, 0xb7bd5c3bu, 0xc0ba6cadu,
        0xedb88320u, 0x9abfb3b6u, 0x03b6e20cu, 0x74b1d29au, 0xead54739u, 0x9dd277afu, 0x04db2615u, 0x73dc1683u,
        0xe3630b12u, 0x94643b84u, 0x0d6d6a3eu, 0x7a6a5aa8u, 0xe40ecf0bu, 0x9309ff9du, 0x0a00ae27u, 0x7d079eb1u,
        0xf00f9344u, 0x8708a3d2u, 0x1e01f268u, 0x6906c2feu, 0xf762575du, 0x806567cbu, 0x196c3671u, 0x6e6b06e7u,
        0xfed41b76u, 0x89d32be0u, 0x10da7a5au, 0x67dd4accu, 0xf9b9df6fu, 0x8ebeeff9u, 0x17b7be43u, 0x60b08ed5u,
        0xd6d6a3e8u, 0xa1d1937eu, 0x38d8c2c4u, 0x4fdff252u, 0xd1bb67f1u, 0xa6bc5767u, 0x3fb506ddu, 0x48b2364bu,
        0xd80d2bdau, 0xaf0a1b4cu, 0x36034af6u, 0x41047a60u, 0xdf60efc3u, 0xa867df55u, 0x316e8eefu, 0x4669be79u,
        0xcb61b38cu, 0xbc66831au, 0x256fd2a0u, 0x5268e236u, 0xcc0c7795u, 0xbb0b4703u, 0x220216b9u, 0x5505262fu,
        0xc5ba3bbeu, 0xb2bd0b28u, 0x2bb45a92u, 0x5cb36a04u, 0xc2d7ffa7u, 0xb5d0cf31u, 0x2cd99e8bu, 0x5bdeae1du,
        0x9b64c2b0u, 0xec63f226u, 0x756aa39cu, 0x026d930au, 0x9c0906a9u, 0xeb0e363fu, 0x72076785u, 0x05005713u,
        0x95bf4a82u, 0xe2b87a14u, 0x7bb12baeu, 0x0cb61b38u, 0x92d28e9bu, 0xe5d5be0du, 0x7cdcefb7u, 0x0bdbdf21u,
        0x86d3d2d4u, 0xf1d4e242u, 0x68ddb3f8u, 0x1fda836eu, 0x81be16cdu, 0xf6b9265bu, 0x6fb077e1u, 0x18b74777u,
        0x88085ae6u, 0xff0f6a70u, 0x66063bcau, 0x11010b5cu, 0x8f659effu, 0xf862ae69u, 0x616bffd3u, 0x166ccf45u,
        0xa00ae278u, 0xd70dd2eeu, 0x4e048354u, 0x3903b3c2u, 0xa7672661u, 0xd06016f7u, 0x4969474du, 0x3e6e77dbu,
        0xaed16a4au, 0xd9d65adcu, 0x40df0b66u, 0x37d83bf0u, 0xa9bcae53u, 0xdebb9ec5u, 0x47b2cf7fu, 0x30b5ffe9u,
        0xbdbdf21cu, 0xcabac28au, 0x53b39330u, 0x24b4a3a6u, 0xbad03605u, 0xcdd70693u, 0x54de5729u, 0x23d967bfu,
        0xb3667a2eu, 0xc4614ab8u, 0x5d681b02u, 0x2a6f2b94u, 0xb40bbe37u, 0xc30c8ea1u, 0x5a05df1bu, 0x2d02ef8du};

uint32_t
os_ds_crc32(uint8_t prefix, const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;

    crc = (crc >> 8) ^ s_crc_table[(crc ^ prefix) & 0xFFu];
    for (size_t i = 0; i < len; i++)
        crc = (crc >> 8) ^ s_crc_table[(crc ^ data[i]) & 0xFFu];

    crc = ~crc;
    return crc;
}

void
os_ds_state_init(OsDsState *st)
{
    if (!st)
        return;
    memset(st, 0, sizeof(*st));
    st->quat[3] = 1.0f;
    st->battery_pct = 100u;
}

static inline int16_t
read_le16s(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t
read_le32u(const uint8_t *p)
{
    return (uint32_t)p[0] |
        ((uint32_t)p[1] << 8) |
        ((uint32_t)p[2] << 16) |
        ((uint32_t)p[3] << 24);
}

static inline float
abs_f(float v)
{
    return v < 0.0f ? -v : v;
}

static float
sqrt_positive(float v)
{
    float r;

    if (v <= 0.0f)
        return 0.0f;
    r = v > 1.0f ? v : 1.0f;
    for (unsigned i = 0; i < 10; i++)
        r = 0.5f * (r + v / r);
    return r;
}

static void
decode_touch(OrbisPadData *pad, const uint8_t *body)
{
    // body is 76 bytes long, the touch block starts at body[32].
    const uint8_t *t = body + 32;
    uint8_t fingers = 0;
    uint16_t raw_x, raw_y, scaled_y;

    if (!(t[0] & 0x80u))
    {
        pad->touch.touch[fingers].finger = t[0] & 0x7Fu;
        raw_x = (uint16_t)(((uint16_t)(t[2] & 0x0Fu) << 8) | t[1]);
        pad->touch.touch[fingers].x = raw_x < 1920u ? raw_x : 1919u;

        raw_y = (uint16_t)(((uint16_t)t[3] << 4) | (t[2] >> 4));
        scaled_y = (uint16_t)(((uint32_t)raw_y * 157u) / 180u);
        pad->touch.touch[fingers].y = scaled_y < 942u ? scaled_y : 941u;
        fingers++;
    }

    if (!(t[4] & 0x80u))
    {
        pad->touch.touch[fingers].finger = t[4] & 0x7Fu;
        raw_x = (uint16_t)(((uint16_t)(t[6] & 0x0Fu) << 8) | t[5]);
        pad->touch.touch[fingers].x = raw_x < 1920u ? raw_x : 1919u;

        raw_y = (uint16_t)(((uint16_t)t[7] << 4) | (t[6] >> 4));
        scaled_y = (uint16_t)(((uint32_t)raw_y * 157u) / 180u);
        pad->touch.touch[fingers].y = scaled_y < 942u ? scaled_y : 941u;
        fingers++;
    }

    pad->touch.fingers = fingers;
}

/*
 * Decode 6-axis IMU (hid-playstation.c offsets: sensor_timestamp @ body[11..14],
 * gyro[3] @ body[15..20], accel[3] @ body[21..26]) and battery status @ body[52].
 *
 * OpenOrbis v0.5.4 OrbisPadData field mapping (Sony ScePadData ABI):
 *   pad->quat  (offset 0x0C) = orientation quaternion {x, y, z, w}
 *   pad->vel   (offset 0x1C) = linear acceleration in g
 *   pad->acell (offset 0x28) = angular velocity in rad/s
 */
static void
decode_extended_imu_and_battery(OsDsState *st, const uint8_t *body,
    uint64_t now_us, OrbisPadData *pad)
{
    int16_t rg[3], ra[3];
    float ax, ay, az, amag;
    float gx, gy, gz, omega[3];
    float dt = 0.0f;
    uint32_t sensor_ts;
    uint8_t raw_bat, bat_state;

    // 1. Battery level and charging state (hid-playstation.c DS_STATUS_BATTERY_*)
    raw_bat = body[52] & 0x0Fu;
    bat_state = (body[52] >> 4) & 0x0Fu;
    if (st)
    {
        if (bat_state == 2u)
            st->battery_pct = 100u;
        else if (raw_bat < 10u)
            st->battery_pct = (uint8_t)(raw_bat * 10u + 5u);
        else
            st->battery_pct = 100u;
        st->battery_state = bat_state;
        st->battery_valid = true;
    }

    // 2. Raw 16-bit signed LE gyroscope and accelerometer readings
    for (unsigned i = 0; i < 3; i++)
    {
        rg[i] = read_le16s(body + 15 + i * 2);
        ra[i] = read_le16s(body + 21 + i * 2);
    }

    ax = (float)ra[0] * DS_ACCEL_SCALE_G;
    ay = (float)ra[1] * DS_ACCEL_SCALE_G;
    az = (float)ra[2] * DS_ACCEL_SCALE_G;
    amag = sqrt_positive(ax * ax + ay * ay + az * az);

    // 3. Stationary MEMS gyro zero-rate bias auto-tracking (replaces report 0x05)
    if (st)
    {
        bool still = (rg[0] > -80 && rg[0] < 80) &&
            (rg[1] > -80 && rg[1] < 80) &&
            (rg[2] > -80 && rg[2] < 80) &&
            (amag > 0.90f && amag < 1.10f);

        if (still)
        {
            st->stationary_count++;
            if (st->stationary_count >= 32u)
            {
                for (unsigned i = 0; i < 3; i++)
                    st->gyro_bias[i] = st->gyro_bias[i] * 0.98f + (float)rg[i] * 0.02f;
            }
        }
        else
        {
            st->stationary_count = 0;
        }

        gx = ((float)rg[0] - st->gyro_bias[0]) * DS_GYRO_SCALE_RAD_S;
        gy = ((float)rg[1] - st->gyro_bias[1]) * DS_GYRO_SCALE_RAD_S;
        gz = ((float)rg[2] - st->gyro_bias[2]) * DS_GYRO_SCALE_RAD_S;

        if (st->stationary_count >= 32u)
        {
            if (abs_f(gx) < 0.004f)
                gx = 0.0f;
            if (abs_f(gy) < 0.004f)
                gy = 0.0f;
            if (abs_f(gz) < 0.004f)
                gz = 0.0f;
        }
    }
    else
    {
        gx = (float)rg[0] * DS_GYRO_SCALE_RAD_S;
        gy = (float)rg[1] * DS_GYRO_SCALE_RAD_S;
        gz = (float)rg[2] * DS_GYRO_SCALE_RAD_S;
    }

    // Populate ScePadData linear acceleration ('vel') and angular velocity ('acell')
    pad->vel.x = ax;
    pad->vel.y = ay;
    pad->vel.z = az;
    pad->acell.x = gx;
    pad->acell.y = gy;
    pad->acell.z = gz;

    if (!st)
    {
        pad->quat.w = 1.0f;
        return;
    }

    // 4. Hardware 0.333 us sensor timestamp delta with monotonic host fallback
    sensor_ts = read_le32u(body + 11);
    if (st->has_sensor_ts)
    {
        uint32_t dts = sensor_ts - st->last_sensor_ts;
        dt = (float)dts * (1.0f / 3000000.0f);
    }
    st->last_sensor_ts = sensor_ts;
    st->has_sensor_ts = true;

    if ((dt <= 0.0f || dt > 0.1f) && st->last_decode_us != 0 && now_us > st->last_decode_us)
    {
        float hdt = (float)(now_us - st->last_decode_us) * 0.000001f;
        dt = (hdt > 0.0f && hdt <= 0.1f) ? hdt : 0.0f;
    }
    else if (dt < 0.0f || dt > 0.1f)
    {
        dt = 0.0f;
    }
    st->last_decode_us = now_us;

    // 5. Complementary filter quaternion integration
    omega[0] = gx;
    omega[1] = gy;
    omega[2] = gz;

    if (dt > 0.0f)
    {
        float qx = st->quat[0];
        float qy = st->quat[1];
        float qz = st->quat[2];
        float qw = st->quat[3];
        float half, norm;

        if (amag > 0.85f && amag < 1.15f)
        {
            float nax = ax / amag;
            float nay = ay / amag;
            float naz = az / amag;
            // world up (0, 1, 0) rotated into body frame: q^* * (0,1,0) * q
            float pbx = 2.0f * (qx * qy + qw * qz);
            float pby = 1.0f - 2.0f * (qx * qx + qz * qz);
            float pbz = 2.0f * (qy * qz - qw * qx);

            omega[0] += 2.0f * (nay * pbz - naz * pby);
            omega[1] += 2.0f * (naz * pbx - nax * pbz);
            omega[2] += 2.0f * (nax * pby - nay * pbx);
        }

        half = 0.5f * dt;
        st->quat[0] = qx + (qw * omega[0] + qy * omega[2] - qz * omega[1]) * half;
        st->quat[1] = qy + (qw * omega[1] + qz * omega[0] - qx * omega[2]) * half;
        st->quat[2] = qz + (qw * omega[2] + qx * omega[1] - qy * omega[0]) * half;
        st->quat[3] = qw + (-qx * omega[0] - qy * omega[1] - qz * omega[2]) * half;

        norm = sqrt_positive(st->quat[0] * st->quat[0] +
            st->quat[1] * st->quat[1] +
            st->quat[2] * st->quat[2] +
            st->quat[3] * st->quat[3]);
        if (norm > 0.0001f)
        {
            st->quat[0] /= norm;
            st->quat[1] /= norm;
            st->quat[2] /= norm;
            st->quat[3] /= norm;
        }
        else
        {
            st->quat[0] = 0.0f;
            st->quat[1] = 0.0f;
            st->quat[2] = 0.0f;
            st->quat[3] = 1.0f;
        }
    }

    pad->quat.x = st->quat[0];
    pad->quat.y = st->quat[1];
    pad->quat.z = st->quat[2];
    pad->quat.w = st->quat[3];
}

void
os_ds_decode_ex(OsDsState *st, const uint8_t *data, size_t len,
    uint64_t now_us, OrbisPadData *pad)
{
    // nibble 0 thru 7 clockwise.. 8 means nothing pressed
    static const uint32_t dpad_map[9] =
        {
            ORBIS_PAD_BUTTON_UP,
            ORBIS_PAD_BUTTON_UP | ORBIS_PAD_BUTTON_RIGHT,
            ORBIS_PAD_BUTTON_RIGHT,
            ORBIS_PAD_BUTTON_DOWN | ORBIS_PAD_BUTTON_RIGHT,
            ORBIS_PAD_BUTTON_DOWN,
            ORBIS_PAD_BUTTON_DOWN | ORBIS_PAD_BUTTON_LEFT,
            ORBIS_PAD_BUTTON_LEFT,
            ORBIS_PAD_BUTTON_UP | ORBIS_PAD_BUTTON_LEFT,
            0};
    unsigned direction;
    bool *combo_flag;
    static bool s_fallback_combo;

    if (!pad)
        return;
    memset(pad, 0, sizeof(*pad));
    if (!data || len < 10)
        return;
    direction = data[7] & 0x0F;
    if (direction > 8)
        return;

    pad->leftStick.x = data[0];
    pad->leftStick.y = data[1];
    pad->rightStick.x = data[2];
    pad->rightStick.y = data[3];
    pad->analogButtons.l2 = data[4];
    pad->analogButtons.r2 = data[5];
    pad->buttons = dpad_map[direction];
    if (data[7] & 0x10)
        pad->buttons |= ORBIS_PAD_BUTTON_SQUARE;
    if (data[7] & 0x20)
        pad->buttons |= ORBIS_PAD_BUTTON_CROSS;
    if (data[7] & 0x40)
        pad->buttons |= ORBIS_PAD_BUTTON_CIRCLE;
    if (data[7] & 0x80)
        pad->buttons |= ORBIS_PAD_BUTTON_TRIANGLE;
    if (data[8] & 0x01)
        pad->buttons |= ORBIS_PAD_BUTTON_L1;
    if (data[8] & 0x02)
        pad->buttons |= ORBIS_PAD_BUTTON_R1;
    if (data[8] & 0x04)
        pad->buttons |= ORBIS_PAD_BUTTON_L2;
    if (data[8] & 0x08)
        pad->buttons |= ORBIS_PAD_BUTTON_R2;
    if (data[8] & 0x10)
        pad->buttons |= OS_BUTTON_SHARE;
    if (data[8] & 0x20)
        pad->buttons |= ORBIS_PAD_BUTTON_OPTIONS;
    if (data[8] & 0x40)
        pad->buttons |= ORBIS_PAD_BUTTON_L3;
    if (data[8] & 0x80)
        pad->buttons |= ORBIS_PAD_BUTTON_R3;
    if (data[9] & 0x01)
        pad->buttons |= OS_BUTTON_PS;
    if (data[9] & 0x02)
        pad->buttons |= ORBIS_PAD_BUTTON_TOUCH_PAD;

    combo_flag = st ? &st->share_combo_active : &s_fallback_combo;
    if (pad->buttons & OS_BUTTON_SHARE)
    {
        bool combo = false;

        if (pad->buttons & ORBIS_PAD_BUTTON_OPTIONS)
        {
            pad->buttons &= ~(OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_OPTIONS);
            pad->buttons |= ORBIS_PAD_BUTTON_TOUCH_PAD;
            combo = true;
        }
        else if (pad->buttons & ORBIS_PAD_BUTTON_DOWN)
        {
            pad->buttons &= ~(OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_DOWN);
            pad->buttons |= OS_BUTTON_PS;
            combo = true;
        }

        if (combo)
            *combo_flag = true;
        else if (*combo_flag)
            pad->buttons &= ~OS_BUTTON_SHARE;
    }
    else
    {
        *combo_flag = false;
    }

    if (len == 76)
    {
        decode_touch(pad, data);
        decode_extended_imu_and_battery(st, data, now_us, pad);
    }
    else
    {
        pad->quat.w = 1.0f;
        pad->vel.y = 1.0f;
    }
}

void
os_ds_decode(const uint8_t *data, size_t len, OrbisPadData *pad)
{
    static OsDsState s_default_state = {.quat = {0.0f, 0.0f, 0.0f, 1.0f}, .battery_pct = 100u};
    os_ds_decode_ex(&s_default_state, data, len, 0, pad);
}
