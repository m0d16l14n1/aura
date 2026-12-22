/* SPDX-License-Identifier: MIT */

#ifndef HV_HIB_LAYOUT_H
#define HV_HIB_LAYOUT_H

/*
 * Where a Windows session that may hibernate (winhib=1) sits in RAM. The kernel that comes back
 * from the image goes on using the addresses of the boot that wrote it, so none of them may
 * depend on aura's heap, which iBoot moves from boot to boot:
 *
 *   [fb_slot, +32 MiB)   the framebuffer the guest draws to
 *   [dt_slot, +2 MiB)    the device tree as the guest got it
 *   [guest_base, ...)    guest RAM
 *
 * aura's heap ends below all of it. A board whose MTP staging pages are at a fixed address in
 * the way (T8142: 512 MiB into RAM, where guest RAM would start) keeps the heap below those
 * pages, and gets the slots and guest RAM above them.
 */
#define HV_WINDOWS_HIB_GUEST_OFFSET (512UL << 20)
#define HV_WINDOWS_HIB_DT_SLOT      (2UL << 20)
#define HV_WINDOWS_HIB_FB_SLOT      (32UL << 20)
#define HV_WINDOWS_HIB_ALIGN        (32UL << 20)

struct hv_hib_layout {
    u64 heap_limit; /* aura's heap, with its reserve, must end here or below */
    u64 fb_slot;
    u64 dt_slot;
    u64 guest_base;
};

/* `stage`, `stage_size`: the MTP staging pages; size 0 when the board has none. */
static inline struct hv_hib_layout hv_hib_layout(u64 anchor, u64 stage, u64 stage_size)
{
    struct hv_hib_layout l;

    l.guest_base = ALIGN_UP(anchor + HV_WINDOWS_HIB_GUEST_OFFSET, HV_WINDOWS_HIB_ALIGN);
    l.heap_limit = l.guest_base - HV_WINDOWS_HIB_DT_SLOT - HV_WINDOWS_HIB_FB_SLOT;
    if (stage_size && stage + stage_size > l.heap_limit) {
        l.heap_limit = stage;
        l.guest_base =
            ALIGN_UP(stage + stage_size + HV_WINDOWS_HIB_FB_SLOT + HV_WINDOWS_HIB_DT_SLOT,
                     HV_WINDOWS_HIB_ALIGN);
    }
    l.dt_slot = l.guest_base - HV_WINDOWS_HIB_DT_SLOT;
    l.fb_slot = l.dt_slot - HV_WINDOWS_HIB_FB_SLOT;
    return l;
}

#endif
