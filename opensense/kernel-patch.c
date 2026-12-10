#include "opensense.h"
#include <string.h>
extern uint64_t o_rdmsr32(uint32_t msr);

typedef struct
{
    uint64_t cr0; // cr0 before the WP clear
    uint64_t flags; // rflags before cli
} o_priv_state_t;
extern o_priv_state_t o_priv_enter(void);
extern void o_priv_exit(uint64_t cr0, uint64_t flags);
extern void o_serialize(void);
#define LSTAR_MSR 0xC0000082ull
#define LSTAR_XFAST_OFFSET 0x1C0ull
#define AOB_SCAN_START 0x004E0000u
#define AOB_SCAN_END 0x00660000u
#define MAX_SCAN_VIDS 12
#define MAX_SCAN_PIDS 8
#define MAX_PAIRS 6

static inline bool
is_cmp_imm32(const uint8_t *p)
{
    uint8_t b1 = p[-1];
    uint8_t b2 = p[-2];
    uint8_t b3 = p[-3];

    // 3d opcode, cmp eax, imm32, old pad id sits right after it
    if (b1 == 0x3D)
        return true;

    // 81 /7 = cmp r/m32, imm32, same deal
    if (b2 == 0x81 && ((b1 >> 3) & 7) == 7)
        return true;
    if (b3 == 0x81 && ((b2 >> 3) & 7) == 7)
        return true;
    return false;
}

static uint64_t
kernel_base_from_lstar(void)
{
    uint64_t lstar = o_rdmsr32(LSTAR_MSR);
    if ((lstar >> 48) != 0xFFFF)
        return 0;
    return lstar - LSTAR_XFAST_OFFSET;
}

static int
select_vid_cluster(const uint32_t *raw, int n_raw, uint32_t *out)
{
    for (int s = 0; s + 4 < n_raw; s++)
    {
        uint32_t span = raw[s + 4] - raw[s];
        uint32_t d01 = raw[s + 1] - raw[s];

        if (span <= 0x8000u && d01 >= 0x400u && d01 <= 0x1000u)
        {
            for (int i = 0; i < 5; i++)
                out[i] = raw[s + i];
            return 5;
        }
    }
    return 0;
}

static int
scan_cmp_imm(uint64_t base, uint64_t start, uint64_t end, uint32_t value, uint32_t *out, int max)
{
    int count = 0;
    uint64_t addr;

    for (addr = base + start; addr + 4 <= base + end; addr++)
    {
        if (*(const volatile uint32_t *)addr == value)
        {
            if (is_cmp_imm32((const uint8_t *)addr))
            {
                if (count < max)
                    out[count] = (uint32_t)(addr - base);
                count++;
            }
        }
    }

    return count > max ? max : count;
}

static int
pair_offsets(const uint32_t *vid, int n_vid, const uint32_t *pid, int n_pid, uint32_t out[2 * MAX_PAIRS])
{
    bool used[MAX_SCAN_PIDS];
    int pairs = 0;

    for (int i = 0; i < n_pid; i++)
        used[i] = false;

    for (int i = 0; i < n_vid && pairs < MAX_PAIRS; i++)
    {
        uint32_t v = vid[i];
        int best = -1;
        uint32_t best_dist = 0xFFFFFFFFu;

        for (int j = 0; j < n_pid; j++)
        {
            uint32_t p, dist;

            if (used[j])
                continue;

            p = pid[j];
            if (p > v && (p - v) < 4096)
            {
                dist = p - v;
                if (dist < best_dist)
                {
                    best_dist = dist;
                    best = j;
                }
            }
        }

        if (best < 0)
        {
            for (int j = 0; j < n_pid; j++)
            {
                uint32_t p, dist;

                if (used[j])
                    continue;

                p = pid[j];
                dist = p > v ? (p - v) : (v - p);
                if (dist < best_dist)
                {
                    best_dist = dist;
                    best = j;
                }
            }
        }

        if (best >= 0)
        {
            used[best] = true;
            out[2 * pairs] = vid[i];
            out[2 * pairs + 1] = pid[best];
            pairs++;
        }
    }

    return pairs;
}

static int
find_sony_before(uint64_t base, uint32_t pid_off, uint32_t *out_vid)
{
    uint32_t vids[MAX_SCAN_VIDS];
    uint32_t start = pid_off > 0x1000 ? (pid_off - 0x1000) : AOB_SCAN_START;
    int n;

    n = scan_cmp_imm(base, start, pid_off, SONY_VID, vids, MAX_SCAN_VIDS);
    if (n <= 0)
        return -1;

    *out_vid = vids[n - 1];
    return 0;
}

static int
scan_already_patched(uint64_t base, OsPatchRequest *req)
{
    uint32_t pids[MAX_SCAN_PIDS];
    uint32_t pairs[2 * MAX_PAIRS];
    int n_pid, n_pairs = 0;

    n_pid = scan_cmp_imm(base, AOB_SCAN_START, AOB_SCAN_END, DUALSENSE_PID, pids, MAX_SCAN_PIDS);

    if (n_pid < 5 || n_pid > 6)
        return -1;

    for (int i = 0; i < n_pid && n_pairs < MAX_PAIRS; i++)
    {
        uint32_t vid;

        if (find_sony_before(base, pids[i], &vid) != 0)
            continue;

        pairs[2 * n_pairs] = vid;
        pairs[2 * n_pairs + 1] = pids[i];
        n_pairs++;
    }

    if (n_pairs < 5)
        return -1;

    req->pair_count = (uint32_t)n_pairs;
    for (int i = 0; i < n_pairs * 2; i++)
        req->offsets[i] = pairs[i];

    return 0;
}

static int
dynamic_scan(uint64_t base, OsPatchRequest *req)
{
    uint32_t raw[MAX_SCAN_VIDS];
    uint32_t vids[MAX_SCAN_VIDS];
    uint32_t pids[MAX_SCAN_PIDS];
    uint32_t pairs[2 * MAX_PAIRS];
    int n_raw, n_vid, n_pid, n_pairs;

    n_raw = scan_cmp_imm(base, AOB_SCAN_START, AOB_SCAN_END, TM_VID, raw, MAX_SCAN_VIDS);
    n_vid = select_vid_cluster(raw, n_raw, vids);

    if (n_vid < 5)
    {
        // a previous run may have left the table patched already,
        // so recover those pairs instead of failing
        if (scan_already_patched(base, req) == 0)
            return 0;

        return -1;
    }

    {
        uint64_t win_start = base + vids[0];
        uint64_t win_end = base + vids[n_vid - 1] + 0x8000;

        if (win_start > 0x800)
            win_start -= 0x800;
        if (win_end > base + AOB_SCAN_END)
            win_end = base + AOB_SCAN_END;

        n_pid = scan_cmp_imm(base, win_start - base, win_end - base, TM_PID, pids, MAX_SCAN_PIDS);
    }

    if (n_pid < 5)
        return -1;

    n_pairs = pair_offsets(vids, n_vid, pids, n_pid, pairs);
    if (n_pairs < 5)
        return -1;

    req->pair_count = (uint32_t)n_pairs;
    for (int i = 0; i < n_pairs * 2; i++)
        req->offsets[i] = pairs[i];

    return 0;
}

/*
 * syscall 11 is sys_kexec, so the callback gets kernel args:
 * parameter 1 is the kernel thread, parameter 2 is the kernel copy of args.
 * in that copy, function is patch_cb and request is from os_patch_apply
 */
typedef struct
{
    void *function;
    OsPatchRequest *request;
} OsPatchArgs;

static int
patch_cb(void *thread, OsPatchArgs *args)
{
    OsPatchRequest *req;
    uint64_t base;
    uint32_t total;
    int rc;

    (void)thread; // kernel td, don't touch it or scan writes go into thread state
    if (!args || args->function != (void *)patch_cb)
        return 22;

    req = args->request;
    if (!req)
        return 22;

    base = kernel_base_from_lstar();
    if (!base || (base & 0x3FFF) != 0)
        return 22;

    rc = dynamic_scan(base, req);
    if (rc != 0)
        return 45;

    total = req->pair_count * 2;
    if (total == 0 || total > 12)
        return 22;

    // validate everything before writing anything
    {
        uint32_t original = 0, patched = 0;
        for (uint32_t i = 0; i < total; i++)
        {
            uint32_t expect_old = (i & 1) ? TM_PID : TM_VID;
            uint32_t expect_new = (i & 1) ? DUALSENSE_PID : SONY_VID;
            uint32_t cur = *(const volatile uint32_t *)(base + req->offsets[i]);

            if (cur == expect_old)
                original++;
            else if (cur == expect_new)
                patched++;
            else
                return 45;
        }

        if (original && patched)
            return 45;

        if (patched == total)
            return 0;
    }

    o_priv_state_t st = o_priv_enter();
    for (uint32_t i = 0; i < total; i++)
    {
        uint32_t value = (i & 1) ? DUALSENSE_PID : SONY_VID;
        *(volatile uint32_t *)(base + req->offsets[i]) = value;
    }
    o_priv_exit(st.cr0, st.flags);
    o_serialize();
    return 0;
}

int
os_patch_apply(void)
{
    OsPatchRequest req;
    int rc;
    memset(&req, 0, sizeof(req));
    rc = (int)os_kexec((void *)patch_cb, &req, 0);
    return rc;
}
