/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_WINMU_LOG_H
#define HV_WINDOWS_WINMU_LOG_H

#include "../../types.h"

/*
 * ESP Stage 2 winmu boot log (ESP_STAGE2 Windows builds): Aura's console and the guest's UART
 * bytes are kept in two RAM rings from Stage 2's start. Before a reboot that ends a boot which
 * never entered the guest, and at every ANS hand-over to Mu, they are written into the existing file aura-winmu-last.log at the
 * root of the Aurora ESP, in place (rust_esp_overwrite_log()), and only inside this stage's own
 * live ANS session: once ANS is handed on to Mu it is never started again for a log. USB0's
 * console has what comes after.
 */
#define WINMU_LOG_FILE "aura-winmu-last.log"

void winmu_log_host(const void *buf, size_t len);
void winmu_log_guest_putc(u8 c);
/* The winmu= ESP partition: saving is possible from now on. */
void winmu_log_arm(const char *esp_uuid);
/* The guest is about to run: from here on nothing is written to the disk. */
void winmu_log_guest_entered(void);
/* @len bytes of the host ring from *at on, zeros past the end; *at moves up to the oldest byte that
 * is still there.  Returns how many were written so far. */
u64 winmu_log_read(u64 *at, void *buf, size_t len);
/* Write the log to the ESP if this boot may (armed, guest never entered). 0 when written. */
int winmu_log_save(const char *why);
/*
 * Every winmu boot, in its own ANS session just before the payload hands ANS on to Mu (the only
 * session a T8142 boot gets: a quiesced ANS does not start again). 0 when written.
 */
int winmu_log_save_at_handoff(void);

#endif
