/* SPDX-License-Identifier: MIT
 * Count the calling core's event signals, including those sent to itself. */
extern _Thread_local unsigned mailbox_events;
#define RF_MB_SEV() ((void)++mailbox_events)
