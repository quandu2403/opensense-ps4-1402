#include "opensense.h"
#include <string.h>

typedef struct
{
    uint64_t cr0;   // cr0 before the WP clear
    uint64_t flags; // rflags before cli
} o_priv_state_t;

#ifdef OS_HOST_TEST
static uint8_t *s_test_kbuf;
static size_t s_test_ksize;

void
os_test_set_kernel_env(uint8_t *kbuf, size_t ksize)
{
    s_test_kbuf = kbuf;
    s_test_ksize = ksize;
}

static uint64_t
kernel_base_from_lstar(void)
{
    return (uint64_t)(uintptr_t)s_test_kbuf;
}

static o_priv_state_t
o_priv_enter(void)
{
    o_priv_state_t st = {0, 0};
    return st;
}

static void
o_priv_exit(uint64_t cr0, uint64_t flags)
{
    (void)cr0;
    (void)flags;
}

static void
o_serialize(void)
{
}

static uint64_t
o_cli_enter(void)
{
    return 0;
}

static void
o_cli_exit(uint64_t flags)
{
    (void)flags;
}

static bool
is_valid_heap_kptr(uint64_t ptr, uint64_t base)
{
    uint64_t end;

    if (!s_test_kbuf || (ptr & 7u) != 0)
        return false;
    end = base + (uint64_t)s_test_ksize;
    // in host test mode, valid heap objects live in the upper half of s_test_kbuf (>= +0x2800000)
    return ptr >= base + 0x2800000ull && ptr + 0x18600ull <= end;
}

static bool
is_valid_dev_kptr(uint64_t ptr, uint64_t base)
{
    uint64_t end;

    if (!s_test_kbuf || (ptr & 7u) != 0)
        return false;
    end = base + (uint64_t)s_test_ksize;
    return ptr >= base + 0x2800000ull && ptr + 0x40ull <= end;
}
#else
extern uint64_t o_rdmsr32(uint32_t msr);
extern o_priv_state_t o_priv_enter(void);
extern void o_priv_exit(uint64_t cr0, uint64_t flags);
extern void o_serialize(void);

#define LSTAR_MSR 0xC0000082ull
#define LSTAR_XFAST_OFFSET 0x1C0ull

static uint64_t
kernel_base_from_lstar(void)
{
    uint64_t lstar = o_rdmsr32(LSTAR_MSR);
    if ((lstar >> 48) != 0xFFFF)
        return 0;
    return lstar - LSTAR_XFAST_OFFSET;
}

static inline uint64_t
o_cli_enter(void)
{
    uint64_t flags;
    __asm__ volatile("pushfq; popq %0; cli" : "=r"(flags) : : "memory");
    return flags;
}

static inline void
o_cli_exit(uint64_t flags)
{
    __asm__ volatile("pushq %0; popfq" : : "r"(flags) : "memory", "cc");
}

static inline bool
is_canonical_aligned_kptr(uint64_t ptr)
{
    return ((ptr >> 48) == 0xFFFFu) && ((ptr & 7u) == 0) &&
        (ptr >= 0xFFFF800000000000ull);
}

static inline bool
is_kernel_image_ptr(uint64_t ptr, uint64_t base)
{
    return ptr >= base && ptr < (base + 0x08000000ull);
}

static inline bool
is_valid_heap_kptr(uint64_t ptr, uint64_t base)
{
    return is_canonical_aligned_kptr(ptr) && !is_kernel_image_ptr(ptr, base);
}

static inline bool
is_valid_dev_kptr(uint64_t ptr, uint64_t base)
{
    return is_canonical_aligned_kptr(ptr) && !is_kernel_image_ptr(ptr, base);
}
#endif

#define AOB_SCAN_START 0x004E0000u
#define AOB_SCAN_END 0x00660000u
#define MAX_SCAN_VIDS 12
#define MAX_SCAN_PIDS 8
#define MAX_PAIRS 6

// bthid link table constants (verified across FW 12.50..13.52, probed on 14.02)
#define BTHID_CTX_PRIMARY_OFF 0x02612550u
#define BTHID_CTX_SCAN_START 0x02610000u
#define BTHID_CTX_SCAN_END 0x02614000u
#define BTHID_RIP_DATA_MIN 0x02500000u
#define BTHID_RIP_DATA_MAX 0x02750000u
#define BTHID_LINK_START 0x000042A8u
#define BTHID_LINK_END 0x000185A0u
#define BTHID_LINK_STRIDE 0x00001588u
#define BTHID_LINK_ADDR_OFF 0x0030u
#define BTHID_LINK_DEV_OFF 0x0638u
#define BTHID_LINK_CAP_OFF 0x1574u
#define BTHID_DEV_VID_OFF 0x0028u
#define BTHID_DEV_PID_OFF 0x002Au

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

static const uint32_t s_arch_deltas[5] = {0x30u, 0x33u, 0xBF2u, 0x4E1u, 0x4F3u};

static int
scan_cmp_imm(uint64_t base, uint64_t start, uint64_t end, uint32_t value, uint32_t *out, int max)
{
    int count = 0;
    uint64_t off_start = start >= 3u ? start : 3u;
    uint64_t addr;

    for (addr = base + off_start; addr + 4 <= base + end; addr++)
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

        // pass 1: match invariant bthid compiler VID->PID deltas first so a
        // nearby PAGE_SIZE (0x1000) cmp cannot hijack a Thrustmaster PID slot
        if (i < 5)
        {
            uint32_t target = v + s_arch_deltas[i];
            for (int j = 0; j < n_pid; j++)
            {
                uint32_t p, diff;

                if (used[j])
                    continue;
                p = pid[j];
                diff = p > target ? (p - target) : (target - p);
                if (diff <= 24u)
                {
                    best = j;
                    break;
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

static bool
vid_already_claimed(uint32_t vid, const uint32_t *pairs, int n_pairs)
{
    for (int i = 0; i < n_pairs; i++)
    {
        if (pairs[2 * i] == vid)
            return true;
    }
    return false;
}

static int
find_sony_before(uint64_t base, uint32_t pid_off, const uint32_t *pairs, int n_pairs, uint32_t *out_vid)
{
    uint32_t vids[MAX_SCAN_VIDS];
    uint32_t start = (pid_off > AOB_SCAN_START + 0x1000u) ? (pid_off - 0x1000u) : AOB_SCAN_START;
    int n;

    n = scan_cmp_imm(base, start, pid_off, SONY_VID, vids, MAX_SCAN_VIDS);
    if (n <= 0)
        return -1;

    for (int k = n - 1; k >= 0; k--)
    {
        uint32_t delta;

        if (vid_already_claimed(vids[k], pairs, n_pairs))
            continue;
        delta = pid_off - vids[k];
        for (int d = 0; d < 5; d++)
        {
            uint32_t diff = delta > s_arch_deltas[d] ? (delta - s_arch_deltas[d]) : (s_arch_deltas[d] - delta);
            if (diff <= 24u)
            {
                *out_vid = vids[k];
                return 0;
            }
        }
    }

    for (int k = n - 1; k >= 0; k--)
    {
        if (!vid_already_claimed(vids[k], pairs, n_pairs))
        {
            *out_vid = vids[k];
            return 0;
        }
    }
    return -1;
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

        if (find_sony_before(base, pids[i], pairs, n_pairs, &vid) != 0)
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
        uint64_t min_addr = base + AOB_SCAN_START;
        uint64_t max_addr = base + AOB_SCAN_END;
        uint64_t win_start = base + vids[0];
        uint64_t win_end = base + vids[n_vid - 1] + 0x8000u;

        if (win_start > min_addr + 0x800u)
            win_start -= 0x800u;
        else
            win_start = min_addr;
        if (win_end > max_addr)
            win_end = max_addr;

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
 * Extract deduplicated RIP-relative global pointer offsets (MOV r64, [RIP + disp32])
 * referenced directly inside bthid .text around the discovered allowlist cluster.
 * Every byte scanned lies inside [AOB_SCAN_START .. AOB_SCAN_END], which is already
 * known-readable .text, and every discovered target_off is a genuine bthid global.
 */
#define MAX_RIP_CANDS 64

static void
add_rip_cand(uint32_t t_off, uint32_t out[MAX_RIP_CANDS], int *count)
{
    if ((t_off & 7u) != 0 || t_off == BTHID_CTX_PRIMARY_OFF)
        return;
    for (int i = 0; i < *count; i++)
    {
        if (out[i] == t_off)
            return;
    }
    if (*count < MAX_RIP_CANDS)
        out[(*count)++] = t_off;
}

static int
collect_bthid_rip_globals(uint64_t base, uint32_t anchor_off, uint32_t out[MAX_RIP_CANDS])
{
    uint32_t w_start, w_end;
    int count = 0;

    if (anchor_off < AOB_SCAN_START || anchor_off >= AOB_SCAN_END)
        return 0;

    // first scan tight +-128 KB around the allowlist anchor so closest bthid globals rank first
    w_start = (anchor_off > AOB_SCAN_START + 0x20000u) ? (anchor_off - 0x20000u) : AOB_SCAN_START;
    w_end = (anchor_off + 0x20000u < AOB_SCAN_END) ? (anchor_off + 0x20000u) : AOB_SCAN_END;

    for (uint32_t off = w_start; off + 8u <= w_end; off++)
    {
        const uint8_t *p = (const uint8_t *)(uintptr_t)(base + off);
        int32_t disp;
        int64_t target;

        // 1) REX.W MOV/LEA r64, [RIP + disp32]: (48|4C) (8B|8D) modrm([RIP+disp32])
        if ((p[0] & 0xFBu) == 0x48u && (p[1] == 0x8Bu || p[1] == 0x8Du) && (p[2] & 0xC7u) == 0x05u)
        {
            disp = (int32_t)((uint32_t)p[3] | ((uint32_t)p[4] << 8) |
                ((uint32_t)p[5] << 16) | ((uint32_t)p[6] << 24));
            target = (int64_t)(off + 7u) + (int64_t)disp;
            if (target >= (int64_t)BTHID_RIP_DATA_MIN && target <= (int64_t)BTHID_RIP_DATA_MAX)
                add_rip_cand((uint32_t)target, out, &count);
        }
        // 2) REX.W CMP qword ptr [RIP + disp32], imm8: 48 83 3D disp32 imm8
        else if (p[0] == 0x48u && p[1] == 0x83u && p[2] == 0x3Du)
        {
            disp = (int32_t)((uint32_t)p[3] | ((uint32_t)p[4] << 8) |
                ((uint32_t)p[5] << 16) | ((uint32_t)p[6] << 24));
            target = (int64_t)(off + 8u) + (int64_t)disp;
            if (target >= (int64_t)BTHID_RIP_DATA_MIN && target <= (int64_t)BTHID_RIP_DATA_MAX)
                add_rip_cand((uint32_t)target, out, &count);
        }
    }
    return count;
}

static bool
ctx_already_seen(uint64_t ctx, uint64_t *seen, int *n_seen, int max_seen)
{
    for (int i = 0; i < *n_seen; i++)
    {
        if (seen[i] == ctx)
            return true;
    }
    if (*n_seen < max_seen)
        seen[(*n_seen)++] = ctx;
    return false;
}

static void
inspect_ctx_readonly(uint64_t base, uint32_t ctx_off, uint64_t ctx, uint8_t source,
    OsCapScanReport *rep)
{
    for (uint32_t link_off = BTHID_LINK_START; link_off < BTHID_LINK_END; link_off += BTHID_LINK_STRIDE)
    {
        uint64_t link = ctx + link_off;
        uint64_t bt_addr = *(const volatile uint64_t *)(uintptr_t)(link + BTHID_LINK_ADDR_OFF);
        uint64_t dev_ptr;
        uint16_t vid = 0, pid = 0;
        uint32_t cap;
        bool addr_match, vidpid_match;

        if (bt_addr == 0 || (bt_addr >> 48) != 0)
            continue;

        addr_match = (rep->target_address != 0 && bt_addr == rep->target_address);
        dev_ptr = *(const volatile uint64_t *)(uintptr_t)(link + BTHID_LINK_DEV_OFF);
        if (is_valid_dev_kptr(dev_ptr, base))
        {
            vid = *(const volatile uint16_t *)(uintptr_t)(dev_ptr + BTHID_DEV_VID_OFF);
            pid = *(const volatile uint16_t *)(uintptr_t)(dev_ptr + BTHID_DEV_PID_OFF);
        }
        vidpid_match = (vid == SONY_VID && (pid == DUALSENSE_PID || pid == DUALSENSE_EDGE_PID));

        if (!addr_match && !vidpid_match)
            continue;

        cap = *(const volatile uint32_t *)(uintptr_t)(link + BTHID_LINK_CAP_OFF);
        if (rep->hit_count < OS_CAPSCAN_MAX_HITS)
        {
            OsCapScanHit *h = &rep->hits[rep->hit_count];
            h->ctx_off = ctx_off;
            h->link_off = link_off;
            h->bt_addr = bt_addr;
            h->vid = vid;
            h->pid = pid;
            h->capacity = cap;
            h->source = source;
            h->addr_matched = addr_match ? 1u : 0u;
            h->vidpid_matched = vidpid_match ? 1u : 0u;
            h->pad0 = 0;
        }
        rep->hit_count++;
    }
}

/*
 * syscall 11 is sys_kexec, so the callback gets kernel args:
 * parameter 1 is the kernel thread, parameter 2 is the kernel copy of args.
 */
typedef struct
{
    void *function;
    OsPatchRequest *request;
} OsPatchArgs;

typedef struct
{
    void *function;
    OsCapScanReport *report;
} OsCapScanArgs;

typedef struct
{
    void *function;
    OsCapPatchRequest *request;
} OsCapPatchArgs;

static int
patch_cb(void *thread, OsPatchArgs *args)
{
    OsPatchRequest *req;
    uint64_t base;
    uint32_t total;
    int rc;

    (void)thread;
    if (!args || args->function != (void *)patch_cb)
        return 22;

    req = args->request;
    if (!req)
        return 22;

    base = kernel_base_from_lstar();
#ifndef OS_HOST_TEST
    if (!base || (base & 0x3FFF) != 0)
        return 22;
#else
    if (!base)
        return 22;
#endif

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
            uint32_t cur = *(const volatile uint32_t *)(uintptr_t)(base + req->offsets[i]);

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
        *(volatile uint32_t *)(uintptr_t)(base + req->offsets[i]) = value;
    }
    o_priv_exit(st.cr0, st.flags);
    o_serialize();
    return 0;
}

static bool
has_verified_target_hit(const OsCapScanReport *rep)
{
    for (uint32_t i = 0; i < rep->hit_count && i < OS_CAPSCAN_MAX_HITS; i++)
    {
        if (rep->hits[i].addr_matched && rep->hits[i].vidpid_matched)
            return true;
    }
    return false;
}

// 100% READ-ONLY capacity scan callback: never writes a single byte to kernel memory
static int
capscan_cb(void *thread, OsCapScanArgs *args)
{
    OsCapScanReport *rep;
    OsPatchRequest al;
    uint32_t rip_cands[MAX_RIP_CANDS];
    uint64_t seen_ctx[96];
    int n_rip = 0, n_seen = 0;
    uint64_t base, primary_ctx;

    (void)thread;
    if (!args || args->function != (void *)capscan_cb || !args->report)
        return 22;

    rep = args->report;
    base = kernel_base_from_lstar();
#ifndef OS_HOST_TEST
    if (!base || (base & 0x3FFF) != 0)
        return 22;
#else
    if (!base)
        return 22;
#endif

    memset(&al, 0, sizeof(al));
    if (dynamic_scan(base, &al) == 0 && al.pair_count > 0)
    {
        rep->allowlist_vid0 = al.offsets[0];
        n_rip = collect_bthid_rip_globals(base, al.offsets[0], rip_cands);
    }

    // 1. Primary known offset (FW 12.50..13.52): base + 0x2612550
    primary_ctx = *(const volatile uint64_t *)(uintptr_t)(base + BTHID_CTX_PRIMARY_OFF);
    if (is_valid_heap_kptr(primary_ctx, base))
    {
        rep->primary_ctx_valid = 1u;
        ctx_already_seen(primary_ctx, seen_ctx, &n_seen, 96);
        inspect_ctx_readonly(base, BTHID_CTX_PRIMARY_OFF, primary_ctx, 1u, rep);
        if (has_verified_target_hit(rep))
            return 0;
    }

    // 2. RIP-relative globals referenced directly by bthid .text
    for (int i = 0; i < n_rip; i++)
    {
        uint64_t ctx = *(const volatile uint64_t *)(uintptr_t)(base + rip_cands[i]);
        if (!is_valid_heap_kptr(ctx, base))
            continue;
        rep->rip_globals_checked++;
        if (ctx_already_seen(ctx, seen_ctx, &n_seen, 96))
            continue;
        inspect_ctx_readonly(base, rip_cands[i], ctx, 2u, rep);
        if (has_verified_target_hit(rep))
            return 0;
    }

    // 3a. Fallback pass A: page-aligned (>= 4 KB UMA large malloc) pointers in 0x2610000..0x2614000
    for (uint32_t cand = BTHID_CTX_SCAN_START; cand <= BTHID_CTX_SCAN_END; cand += 8u)
    {
        uint64_t ctx;

        if (cand == BTHID_CTX_PRIMARY_OFF)
            continue;
        ctx = *(const volatile uint64_t *)(uintptr_t)(base + cand);
        if (!is_valid_heap_kptr(ctx, base) || (ctx & 0xFFFu) != 0)
            continue;
        rep->range_ptrs_checked++;
        if (ctx_already_seen(ctx, seen_ctx, &n_seen, 96))
            continue;
        inspect_ctx_readonly(base, cand, ctx, 3u, rep);
        if (has_verified_target_hit(rep))
            return 0;
    }

    // 3b. Fallback pass B: remaining 8-byte aligned pointers in 0x2610000..0x2614000
    for (uint32_t cand = BTHID_CTX_SCAN_START; cand <= BTHID_CTX_SCAN_END; cand += 8u)
    {
        uint64_t ctx;

        if (cand == BTHID_CTX_PRIMARY_OFF)
            continue;
        ctx = *(const volatile uint64_t *)(uintptr_t)(base + cand);
        if (!is_valid_heap_kptr(ctx, base) || (ctx & 0xFFFu) == 0)
            continue;
        rep->range_ptrs_checked++;
        if (ctx_already_seen(ctx, seen_ctx, &n_seen, 96))
            continue;
        inspect_ctx_readonly(base, cand, ctx, 3u, rep);
        if (has_verified_target_hit(rep))
            return 0;
    }

    return 0;
}

static bool
try_patch_ctx_link(uint64_t base, uint32_t ctx_off, uint64_t ctx, OsCapPatchRequest *r, int *out_rc)
{
    for (uint32_t link_off = BTHID_LINK_START; link_off < BTHID_LINK_END; link_off += BTHID_LINK_STRIDE)
    {
        uint64_t link = ctx + link_off;
        uint64_t dev_ptr;
        uint16_t vid, pid;
        volatile uint32_t *cap_ptr;
        uint32_t cur_cap;

        if (*(const volatile uint64_t *)(uintptr_t)(link + BTHID_LINK_ADDR_OFF) != r->address)
            continue;

        dev_ptr = *(const volatile uint64_t *)(uintptr_t)(link + BTHID_LINK_DEV_OFF);
        if (!is_valid_dev_kptr(dev_ptr, base))
            break;

        vid = *(const volatile uint16_t *)(uintptr_t)(dev_ptr + BTHID_DEV_VID_OFF);
        pid = *(const volatile uint16_t *)(uintptr_t)(dev_ptr + BTHID_DEV_PID_OFF);
        if (vid != SONY_VID || (pid != DUALSENSE_PID && pid != DUALSENSE_EDGE_PID))
            break;

        cap_ptr = (volatile uint32_t *)(uintptr_t)(link + BTHID_LINK_CAP_OFF);
        cur_cap = *cap_ptr;
        if (cur_cap != 22u && cur_cap != 49u && cur_cap != 78u)
        {
            *out_rc = 22;
            return true;
        }

        if (r->restore)
        {
            if (r->original != 22u && r->original != 49u && r->original != 78u)
            {
                *out_rc = 22;
                return true;
            }
            *cap_ptr = r->original;
        }
        else
        {
            r->original = cur_cap;
            *cap_ptr = 78u;
        }
        r->matched_ctx_off = ctx_off;
        r->matched_link_off = link_off;
        *out_rc = 0;
        return true;
    }
    return false;
}

static int
cappatch_cb(void *thread, OsCapPatchArgs *args)
{
    OsCapPatchRequest *r;
    OsPatchRequest al;
    uint32_t rip_cands[MAX_RIP_CANDS];
    uint64_t seen_ctx[64];
    int n_rip = 0, n_seen = 0;
    uint64_t base, flags, ctx;
    int rc = 2;

    (void)thread;
    if (!args || args->function != (void *)cappatch_cb || !args->request)
        return 22;

    r = args->request;
    if (!r->address || (r->address >> 48) != 0 || r->restore > 1u)
        return 22;

    base = kernel_base_from_lstar();
#ifndef OS_HOST_TEST
    if (!base || (base & 0x3FFF) != 0)
        return 22;
#else
    if (!base)
        return 22;
#endif

    memset(&al, 0, sizeof(al));
    if (dynamic_scan(base, &al) == 0 && al.pair_count > 0)
        n_rip = collect_bthid_rip_globals(base, al.offsets[0], rip_cands);

    flags = o_cli_enter();

    // 1. Verified 12.50..13.52 primary context offset
    ctx = *(const volatile uint64_t *)(uintptr_t)(base + BTHID_CTX_PRIMARY_OFF);
    if (is_valid_heap_kptr(ctx, base))
    {
        ctx_already_seen(ctx, seen_ctx, &n_seen, 64);
        if (try_patch_ctx_link(base, BTHID_CTX_PRIMARY_OFF, ctx, r, &rc))
        {
            o_cli_exit(flags);
            return rc;
        }
    }

    // 2. RIP-relative globals referenced directly inside bthid .text
    for (int i = 0; i < n_rip; i++)
    {
        ctx = *(const volatile uint64_t *)(uintptr_t)(base + rip_cands[i]);
        if (!is_valid_heap_kptr(ctx, base))
            continue;
        if (ctx_already_seen(ctx, seen_ctx, &n_seen, 64))
            continue;
        if (try_patch_ctx_link(base, rip_cands[i], ctx, r, &rc))
        {
            o_cli_exit(flags);
            return rc;
        }
    }

    // 3a. Fallback neighborhood scan: page-aligned large allocations first
    for (uint32_t cand = BTHID_CTX_SCAN_START; cand <= BTHID_CTX_SCAN_END; cand += 8u)
    {
        if (cand == BTHID_CTX_PRIMARY_OFF)
            continue;
        ctx = *(const volatile uint64_t *)(uintptr_t)(base + cand);
        if (!is_valid_heap_kptr(ctx, base) || (ctx & 0xFFFu) != 0)
            continue;
        if (ctx_already_seen(ctx, seen_ctx, &n_seen, 64))
            continue;
        if (try_patch_ctx_link(base, cand, ctx, r, &rc))
        {
            o_cli_exit(flags);
            return rc;
        }
    }

    // 3b. Remaining 8-byte aligned pointers in 0x2610000..0x2614000
    for (uint32_t cand = BTHID_CTX_SCAN_START; cand <= BTHID_CTX_SCAN_END; cand += 8u)
    {
        if (cand == BTHID_CTX_PRIMARY_OFF)
            continue;
        ctx = *(const volatile uint64_t *)(uintptr_t)(base + cand);
        if (!is_valid_heap_kptr(ctx, base) || (ctx & 0xFFFu) == 0)
            continue;
        if (ctx_already_seen(ctx, seen_ctx, &n_seen, 64))
            continue;
        if (try_patch_ctx_link(base, cand, ctx, r, &rc))
        {
            o_cli_exit(flags);
            return rc;
        }
    }

    o_cli_exit(flags);
    return rc;
}

static int
invoke_kexec(void *fn, void *arg)
{
#ifdef OS_HOST_TEST
    if (fn == (void *)patch_cb)
    {
        OsPatchArgs kargs = {fn, (OsPatchRequest *)arg};
        return patch_cb(NULL, &kargs);
    }
    if (fn == (void *)capscan_cb)
    {
        OsCapScanArgs kargs = {fn, (OsCapScanReport *)arg};
        return capscan_cb(NULL, &kargs);
    }
    if (fn == (void *)cappatch_cb)
    {
        OsCapPatchArgs kargs = {fn, (OsCapPatchRequest *)arg};
        return cappatch_cb(NULL, &kargs);
    }
    return 22;
#else
    return (int)os_kexec(fn, arg, 0);
#endif
}

int
os_patch_apply(void)
{
    OsPatchRequest req;

    memset(&req, 0, sizeof(req));
    return invoke_kexec((void *)patch_cb, &req);
}

int
os_cap_scan(uint64_t bt_address, OsCapScanReport *out_report)
{
    if (!out_report)
        return -1;
    memset(out_report, 0, sizeof(*out_report));
    out_report->target_address = bt_address;
    return invoke_kexec((void *)capscan_cb, out_report);
}

int
os_cap_patch(uint64_t bt_address, uint32_t *out_orig_cap,
    uint32_t *out_ctx_off, uint32_t *out_link_off)
{
    OsCapPatchRequest req;
    int rc;

    if (!bt_address || (bt_address >> 48) != 0)
        return -1;
    memset(&req, 0, sizeof(req));
    req.address = bt_address;
    req.restore = 0;
    rc = invoke_kexec((void *)cappatch_cb, &req);
    if (rc == 0)
    {
        if (out_orig_cap)
            *out_orig_cap = req.original;
        if (out_ctx_off)
            *out_ctx_off = req.matched_ctx_off;
        if (out_link_off)
            *out_link_off = req.matched_link_off;
    }
    return rc;
}

int
os_cap_restore(uint64_t bt_address, uint32_t orig_cap)
{
    OsCapPatchRequest req;

    if (!bt_address || (bt_address >> 48) != 0)
        return -1;
    if (orig_cap != 22u && orig_cap != 49u && orig_cap != 78u)
        return -1;
    memset(&req, 0, sizeof(req));
    req.address = bt_address;
    req.restore = 1u;
    req.original = orig_cap;
    return invoke_kexec((void *)cappatch_cb, &req);
}
