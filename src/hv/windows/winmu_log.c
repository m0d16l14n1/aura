/* SPDX-License-Identifier: MIT */

#include "../../../build/build_cfg.h"
#include "winmu_log.h"
#include "malloc.h"
#include "../../memory.h"
#include "../../nvme.h"
#include "string.h"
#include "../../utils.h"

#ifdef ESP_STAGE2

#define WINMU_HOST_RING  (256 * 1024)
#define WINMU_GUEST_RING (192 * 1024)

int rust_esp_overwrite_log(const char *uuid, const char *name, const u8 *data, size_t len);

/*
 * Writers only reserve bytes with an atomic add once the MMU is on: no lock, so a fault while
 * logging cannot hang. Before that, memory is Device-nGnRnE and an atomic (LDADD) on it faults or
 * never completes: the boot CPU, the only one printing then, adds plainly. (af5450a9 used the
 * atomic from Stage 2's first printf, before the MMU, and its Stage 2 never got further.)
 */
static u64 ring_reserve(u64 *wp, u64 n)
{
    if (!mmu_active()) {
        u64 at = *wp;
        *wp = at + n;
        return at;
    }
    return __atomic_fetch_add(wp, n, __ATOMIC_RELAXED);
}

static char host_ring[WINMU_HOST_RING];
static char guest_ring[WINMU_GUEST_RING];
static u64 host_wp, guest_wp;
static bool guest_line_start = true;
static char esp_uuid[40];
static bool armed, guest_entered, saving;

void winmu_log_host(const void *buf, size_t len)
{
    const char *p = buf;
    if (!p || !len || saving || (!mmu_active() && !is_boot_cpu()))
        return;
    u64 at = ring_reserve(&host_wp, len);
    for (size_t i = 0; i < len; i++)
        host_ring[(at + i) % WINMU_HOST_RING] = p[i];
}

void winmu_log_guest_putc(u8 c)
{
    if (c == '\r')
        return;
    if (guest_line_start) {
        u64 at = ring_reserve(&guest_wp, 4);
        for (int i = 0; i < 4; i++)
            guest_ring[(at + i) % WINMU_GUEST_RING] = "mu| "[i];
    }
    u64 at = ring_reserve(&guest_wp, 1);
    guest_ring[at % WINMU_GUEST_RING] = (c == '\n' || (c >= 0x20 && c < 0x7f)) ? (char)c : '.';
    guest_line_start = c == '\n';
}

void winmu_log_arm(const char *uuid)
{
    if (!uuid)
        return;
    size_t n = strnlen(uuid, sizeof(esp_uuid));
    if (n != 36)
        return;
    memcpy(esp_uuid, uuid, n);
    esp_uuid[n] = 0;
    armed = true;
}

void winmu_log_guest_entered(void)
{
    guest_entered = true;
}

u64 winmu_log_read(u64 *at, void *buf, size_t len)
{
    u64 end = __atomic_load_n(&host_wp, __ATOMIC_RELAXED);
    char *out = buf;

    if (end > WINMU_HOST_RING && *at < end - WINMU_HOST_RING)
        *at = end - WINMU_HOST_RING;
    for (size_t i = 0; i < len; i++)
        out[i] = *at + i < end ? host_ring[(*at + i) % WINMU_HOST_RING] : 0;
    return end;
}

static size_t ring_copy(char *dst, const char *ring, size_t ring_size, u64 wp)
{
    size_t n = wp < ring_size ? (size_t)wp : ring_size;
    for (size_t i = 0; i < n; i++)
        dst[i] = ring[(wp - n + i) % ring_size];
    return n;
}

static int winmu_log_write(const char *why)
{
    if (!armed || saving)
        return -1;
    if (guest_entered) {
        printf("winmu-log: the guest ran and owns ANS: not writing %s; USB0's console has the "
               "log\n",
               WINMU_LOG_FILE);
        return -1;
    }
    printf("winmu-log: saving to %s on the ESP (%s)\n", WINMU_LOG_FILE, why ? why : "reboot");

    static const char magic[] = "AURA-WINMU-LOG v1\n";
    static const char host_hdr[] = "=== aura console (newest last) ===\n";
    static const char guest_hdr[] = "\n=== guest UART (newest last) ===\n";
    size_t cap = sizeof(magic) + sizeof(host_hdr) + sizeof(guest_hdr) + 256 + WINMU_HOST_RING +
                 WINMU_GUEST_RING;
    char *out = malloc(cap);
    if (!out) {
        printf("winmu-log: no memory for the log\n");
        return -1;
    }
    /* Snapshot before the save's own prints (NVMe, FAT) land in the ring. */
    u64 hwp = host_wp;
    u64 gwp = guest_wp;
    size_t n = 0;
    memcpy(out + n, magic, sizeof(magic) - 1);
    n += sizeof(magic) - 1;
    n += snprintf(out + n, 256, "reason: %s\nhost bytes %lu, guest bytes %lu\n",
                  why ? why : "reboot", hwp, gwp);
    memcpy(out + n, host_hdr, sizeof(host_hdr) - 1);
    n += sizeof(host_hdr) - 1;
    n += ring_copy(out + n, host_ring, WINMU_HOST_RING, hwp);
    memcpy(out + n, guest_hdr, sizeof(guest_hdr) - 1);
    n += sizeof(guest_hdr) - 1;
    n += ring_copy(out + n, guest_ring, WINMU_GUEST_RING, gwp);

    /*
     * Only inside this stage's own ANS session: on T8142 ANS does not start a second time once
     * this stage quiesced it for Mu (trial 7: no warm or cold handshake, then held down until a
     * reboot). Without a live session nothing is written.
     */
    if (!nvme_session_live()) {
        printf("winmu-log: no live NVMe session (ANS is Mu's now); not writing %s\n",
               WINMU_LOG_FILE);
        free(out);
        return -1;
    }
    saving = true;
    int ret = rust_esp_overwrite_log(esp_uuid, WINMU_LOG_FILE, (const u8 *)out, n);
    saving = false;
    free(out);
    printf("winmu-log: %s\n", ret ? "not written" : "written");
    return ret;
}

int winmu_log_save(const char *why)
{
    return winmu_log_write(why);
}

int winmu_log_save_at_handoff(void)
{
    return winmu_log_write("ANS hand-over to Mu: this boot read Mu and is starting the hypervisor");
}

#else /* !ESP_STAGE2: no ESP log outside the ESP Stage 2 */

void winmu_log_host(const void *buf, size_t len)
{
    UNUSED(buf);
    UNUSED(len);
}

void winmu_log_guest_putc(u8 c)
{
    UNUSED(c);
}

void winmu_log_arm(const char *esp_uuid)
{
    UNUSED(esp_uuid);
}

void winmu_log_guest_entered(void)
{
}

u64 winmu_log_read(u64 *at, void *buf, size_t len)
{
    UNUSED(at);
    UNUSED(buf);
    UNUSED(len);
    return 0;
}

int winmu_log_save(const char *why)
{
    UNUSED(why);
    return -1;
}

int winmu_log_save_at_handoff(void)
{
    return -1;
}

#endif
