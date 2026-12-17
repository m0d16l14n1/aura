/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_MTP_HANDOFF_H
#define HV_WINDOWS_MTP_HANDOFF_H

#include "types.h"

bool hv_windows_mtp_reservation(u64 *base, u64 *size);
bool hv_windows_mtp_prepare(void);
bool hv_windows_mtp_map_guest(void);
bool hv_windows_mtp_stop(void);
void hv_windows_mtp_poll(void);
void hv_windows_mtp_report(void);
/* Whether aura itself services the MTP IOP (the guest's keyboard and trackpad). */
bool hv_windows_mtp_active(void);
/* AURASTBY op 8: the guest's wish for the MTP's AP power (hv_s2r_mtp.h); 0 when refused. */
u64 hv_windows_mtp_ap_power(u64 want);

#endif
