/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MCTP USB Internal Definitions
 * Shared between mctp-usb.c and mctp-usb-error-inject.c
 */

#ifndef __MCTP_USB_INTERNAL_H
#define __MCTP_USB_INTERNAL_H

#include <linux/usb.h>
#include <linux/usb/mctp-usb.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/debugfs.h>
#include <linux/workqueue.h>
#include <linux/timer.h>

#include "mctp-usb-error-inject.h"

struct mctp_usb {
	struct usb_device *usbdev;
	struct usb_interface *intf;
	bool span;

	struct net_device *netdev;

	u8 ep_in;
	u8 ep_out;

	struct mctp_usblib_rx rx;
	struct urb *rx_urb;
	int in_err_count;
	int in_err_orig;
	bool clear_halt;

	struct mctp_usblib_tx tx;
	struct usb_anchor tx_anchor;
	/* serialises tx_qmem updates to netdev queue states */
	spinlock_t tx_qmem_lock;
	int tx_qmem;

	/* enforces atomic access to rx_stopped and requeuing the retry work */
	spinlock_t rx_lock;
	bool rx_stopped;
	struct delayed_work rx_retry_work;

	bool tx_batching_enabled;
	/* sends a pending TX batch whose final packet has not arrived */
	struct timer_list tx_flush_timer;

	/* Error injection support */
	struct mctp_error_inject error_inject;
	struct dentry *debugfs_dir;

	/* Per-EID statistics tracking - SINGLE source of truth
	 *
	 * All statistics are tracked per-endpoint-ID (EID). Two special EIDs:
	 * - EID 0: "null endpoint" - valid packets with EID=0 (unallocated endpoint)
	 * - EID 256 (MCTP_EID_UNKNOWN): errors where EID could not be determined
	 *   (URB completion callbacks, allocation failures, pre-parse errors)
	 */
	struct {
		DECLARE_BITMAP(active, 257);  /* Which EIDs have activity */
		struct mctp_usb_eid_stats {
			/* RX stats */
			u64 rx_drop_no_memory;
			u64 rx_drop_urb_error;
			u64 rx_drop_invalid_len;
			u64 rx_drop_parse_error;
			u64 rx_drop_fragment_error;
			/* TX stats - Valid USB error codes only */
			u64 tx_drop_no_memory;        /* -ENOMEM */
			u64 tx_drop_urb_error;        /* Generic/unknown errors */
			u64 tx_drop_ebusy;            /* -EBUSY: URB already active */
			u64 tx_drop_enodev;           /* -ENODEV: Device/bus doesn't exist */
			u64 tx_drop_enoent;           /* -ENOENT: Interface/endpoint doesn't exist */
			u64 tx_drop_enxio;            /* -ENXIO: Host controller doesn't support URB type */
			u64 tx_drop_einval;           /* -EINVAL: Invalid transfer parameters */
			u64 tx_drop_exdev;            /* -EXDEV: ISO frames expired */
			u64 tx_drop_efbig;            /* -EFBIG: Too many ISO frames */
			u64 tx_drop_epipe;            /* -EPIPE: Pipe type mismatch */
			u64 tx_drop_emsgsize;         /* -EMSGSIZE: Transfer length invalid */
			u64 tx_drop_enospc;           /* -ENOSPC: Bandwidth overcommit */
			u64 tx_drop_eshutdown;        /* -ESHUTDOWN: Device/HC disabled */
			u64 tx_drop_eperm;            /* -EPERM: URB rejected */
			u64 tx_drop_ehostunreach;     /* -EHOSTUNREACH: Device suspended */
			u64 tx_drop_enoexec;          /* -ENOEXEC: Control URB missing Setup packet */
			u64 tx_drop_queue_full;       /* Queue full condition */
			u64 tx_drop_timeout;          /* -ECONNRESET: TX URB aborted by watchdog (link up) */
			u64 tx_drop_unlinked;         /* -ECONNRESET: TX URB unlinked on interface down */
			u64 tx_flush_incomplete;      /* Timer-sent batch with no EOM packet */
			u64 tx_timeouts;              /* TX watchdog firings (stall events) */
			u64 tx_requeued;
			u64 rx_requeued;
			u64 rx_urb_submitted;         /* RX URBs submitted */
			u64 tx_urb_submitted;         /* TX URBs submitted */
		} eid[257];
	} eid_stats;
};

#endif /* __MCTP_USB_INTERNAL_H */
