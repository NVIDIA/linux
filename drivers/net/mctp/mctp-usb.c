// SPDX-License-Identifier: GPL-2.0
/*
 * mctp-usb.c - MCTP-over-USB (DMTF DSP0283) transport binding driver.
 *
 * DSP0283 is available at:
 * https://www.dmtf.org/sites/default/files/standards/documents/DSP0283_1.1.0.pdf
 *
 * Copyright (C) 2024-2026 Code Construct Pty Ltd
 */

#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/rtnetlink.h>
#include <linux/usb.h>
#include <linux/usb/mctp-usb.h>
#include <linux/ethtool.h>

#include <net/mctp.h>
#include <net/mctpdevice.h>
#include <net/pkt_sched.h>

#include <uapi/linux/if_arp.h>

#include "mctp-usb-error-inject.h"
#include "mctp-usb-internal.h"
#include <net/mctp-stats.h>

#include <trace/events/mctp.h>

/* TX watchdog timeout - abort stuck URBs after this time
 */
#define MCTP_USB_TX_TIMEOUT (6 * HZ)

/**
 * mctp_usb_handle_tx_urb_status - Handle TX URB completion status
 * @mctp_usb: MCTP USB device
 * @netdev: Network device
 * @status: URB completion status code
 * @num_packets: Number of packets in the batch
 * @actual_length: Actual transfer length (for success case tracing)
 *
 * Processes TX URB completion status and updates per-EID statistics
 * accordingly; the netdev packet and drop counters are accounted by the
 * caller. All async URB errors are tracked under MCTP_EID_UNKNOWN since batch
 * completion cannot determine individual packet EIDs.
 */
static void mctp_usb_handle_tx_urb_status(struct mctp_usb *mctp_usb,
					   struct net_device *netdev,
					   int status,
					   unsigned int num_packets,
					   unsigned int actual_length)
{
	switch (status) {
	/* Valid USB error codes only */
	case -EBUSY:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_ebusy += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -ENODEV:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_enodev += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -ENOENT:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_enoent += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -ENXIO:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_enxio += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -EINVAL:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_einval += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -EXDEV:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_exdev += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -EFBIG:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_efbig += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -EPIPE:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_epipe += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -EMSGSIZE:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_emsgsize += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -ENOSPC:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_enospc += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -ESHUTDOWN:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_eshutdown += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -EPERM:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_eperm += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -EHOSTUNREACH:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_ehostunreach += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -ENOEXEC:
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_enoexec += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case -ECONNRESET:
		/* URB was unlinked rather than failing on the wire. This happens
		 * in two cases: the TX watchdog (mctp_usb_tx_timeout) aborting a
		 * stuck transfer while the link is up, or mctp_usb_stop() tearing
		 * down on interface down (->rx_stopped set). Only the former is a
		 * transmit timeout; either way it is deliberate, so don't log it
		 * as an "unexpected" status. Account the two cases separately so
		 * neither is conflated with a genuine -ENOENT.
		 */
		if (READ_ONCE(mctp_usb->rx_stopped)) {
			mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_unlinked += num_packets;
			trace_mctp_transport_error("usb", netdev, "tx_urb_unlinked", status);
		} else {
			netdev->stats.tx_errors += num_packets;
			mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_timeout += num_packets;
			trace_mctp_transport_error("usb", netdev, "tx_urb_timeout", status);
		}
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		break;
	case 0:
		trace_mctp_transport_tx("usb", netdev, 0, actual_length);
		break;
	default:
		if (net_ratelimit())
			netdev_warn(netdev, "unexpected tx urb status: %d\n",
				    status);
		mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_drop_urb_error += num_packets;
		set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
		trace_mctp_transport_error("usb", netdev, "tx_urb_unexpected", status);
	}
}

/**
 * mctp_usb_handle_tx_sync_error - Handle synchronous TX error statistics
 * @mctp_usb: MCTP USB device
 * @dest_eid: Destination EID from MCTP header
 * @error_code: Error code from URB submission
 *
 * Maps synchronous TX errors (URB submission failures) to per-EID statistics.
 * Unlike async URB completion errors, these can be attributed to a specific
 * destination EID since the packet header is still available.
 * Only handles valid USB error codes per USB subsystem specification.
 */
static void mctp_usb_handle_tx_sync_error(struct mctp_usb *mctp_usb,
					   u8 dest_eid,
					   int error_code)
{
	switch (error_code) {
	/* Valid USB error codes only */
	case -ENOMEM:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_no_memory);
		break;
	case -EBUSY:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_ebusy);
		break;
	case -ENODEV:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_enodev);
		break;
	case -ENOENT:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_enoent);
		break;
	case -ENXIO:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_enxio);
		break;
	case -EINVAL:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_einval);
		break;
	case -EXDEV:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_exdev);
		break;
	case -EFBIG:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_efbig);
		break;
	case -EPIPE:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_epipe);
		break;
	case -EMSGSIZE:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_emsgsize);
		break;
	case -ENOSPC:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_enospc);
		break;
	case -ESHUTDOWN:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_eshutdown);
		break;
	case -EPERM:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_eperm);
		break;
	case -EHOSTUNREACH:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_ehostunreach);
		break;
	case -ENOEXEC:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_enoexec);
		break;
	default:
		MCTP_STAT_INC(mctp_usb, dest_eid, tx_drop_urb_error);
		break;
	}
}

/**
 * mctp_usb_report_tx_error - Report a TX failure to the socket error queue
 * @netdev: Network device
 * @skb: Failed TX skb, USB header still attached; may hold a batch of packets
 * @err: Positive error code to report
 *
 * Derives a single-packet skb from the first packet of @skb, strips the USB
 * header to expose the MCTP header, then looks up the owning socket and queues
 * the error there, so a subscriber polling POLLERR on its AF_MCTP socket sees
 * driver-level TX failures. @skb itself is left intact.
 */
static void mctp_usb_report_tx_error(struct net_device *netdev,
				     struct sk_buff *skb, int err)
{
	struct mctp_usb_hdr *hdr;
	struct sk_buff *pkt_skb;
	struct mctp_sk_key *key = NULL;
	struct sock *sk;
	unsigned int pkt_total_len;

	if (!skb || skb->len < sizeof(struct mctp_usb_hdr))
		return;

	hdr = (struct mctp_usb_hdr *)skb->data;
	if (be16_to_cpu(hdr->id) != MCTP_USB_DMTF_ID)
		return;

	/* we built this header, so the reserved bits are clear */
	pkt_total_len = be16_to_cpu(hdr->len);
	if (pkt_total_len > skb->len ||
	    pkt_total_len <= sizeof(struct mctp_usb_hdr))
		return;

	/* Copy the first packet so the original (batched) skb is untouched */
	pkt_skb = alloc_skb(pkt_total_len, GFP_ATOMIC);
	if (!pkt_skb)
		return;

	skb_put_data(pkt_skb, skb->data, pkt_total_len);
	pkt_skb->dev = netdev;
	if (skb->sk)
		skb_set_owner_w(pkt_skb, skb->sk);

	/* Strip the USB header to expose the MCTP header for the socket lookup */
	if (skb_pull(pkt_skb, sizeof(struct mctp_usb_hdr))) {
		skb_reset_network_header(pkt_skb);

		sk = mctp_lookup_sock_for_error(pkt_skb, netdev, NULL, &key);
		if (sk) {
			mctp_queue_error(sk, pkt_skb, err, netdev,
					 MCTP_DIR_TX, MCTP_PHYS_BINDING_USB, key);
			sock_put(sk);
		}
		if (key)
			mctp_key_unref(key);
	}
	kfree_skb(pkt_skb);
}

enum {
	MCTP_USB_SUBCLASS_BASE = 0x00,
	MCTP_USB_SUBCLASS_SPAN = 0x02,
};

/* We use a total-size limit for outstanding URBs, as the transfer counts
 * may vary a lot between spanning- and non-spanning modes. In spanning mode,
 * this will allow for a couple of max-sized transfers to be in flight. In
 * non-spanning mode, 32.
 *
 * We want to avoid disabling the tx queue if possible; doing so will end up
 * requeueing to gso_skb, and we only dequeue from that one skb at a time,
 * so can no longer perform transfer packing.
 */
static const unsigned int TX_QMEM_MAX = 16384;

static void mctp_usb_out_complete(struct urb *urb)
{
	struct mctp_usblib_tx_ctx *tx_ctx = urb->context;
	struct mctp_usb *mctp_usb = mctp_usblib_tx_ctx_priv(tx_ctx);
	unsigned int len = urb->transfer_buffer_length;
	struct net_device *netdev = mctp_usb->netdev;
	unsigned long flags;
	int status;

	/* ERROR INJECTION POINT: TX URB completion (asynchronous error)
	 * Note: Injection happens at URB level (may affect multiple batched
	 * packets). Pass urb so async path can apply EID filter from first
	 * packet.
	 */
	status = mctp_usb_error_inject_tx_async(mctp_usb, urb);

	/* Update per-EID statistics; usblib accounts the netdev stats, and
	 * reports failed packets to the socket error queue via ->tx_error.
	 */
	mctp_usb_handle_tx_urb_status(mctp_usb, netdev, status,
				      mctp_usblib_tx_ctx_npkts(tx_ctx),
				      urb->actual_length);

	mctp_usblib_tx_send_complete_status(tx_ctx, netdev, status);

	usb_free_urb(urb);

	spin_lock_irqsave(&mctp_usb->tx_qmem_lock, flags);
	mctp_usb->tx_qmem -= len;
	if (mctp_usb->tx_qmem < TX_QMEM_MAX && netif_running(netdev))
		netif_wake_queue(netdev);
	spin_unlock_irqrestore(&mctp_usb->tx_qmem_lock, flags);
}

static int mctp_usb_tx_send(struct mctp_usblib_tx_ctx *tx_ctx,
			    void *data, size_t len)
{
	struct mctp_usb *mctp_usb = mctp_usblib_tx_ctx_priv(tx_ctx);
	unsigned int npkts = mctp_usblib_tx_ctx_npkts(tx_ctx);
	struct net_device *netdev = mctp_usb->netdev;
	u16 eid = MCTP_EID_UNKNOWN;
	unsigned long flags;
	struct urb *urb;
	int rc;

	/* ERROR INJECTION POINT: TX URB submission (synchronous error) */
	rc = mctp_usb_error_inject_tx_sync(mctp_usb, data, len);
	if (rc)
		goto err;

	urb = usb_alloc_urb(0, GFP_ATOMIC);
	if (!urb) {
		trace_mctp_transport_error("usb", netdev, "tx_urb_alloc_failed", 0);
		rc = -ENOMEM;
		goto err;
	}

	usb_fill_bulk_urb(urb, mctp_usb->usbdev,
			  usb_sndbulkpipe(mctp_usb->usbdev, mctp_usb->ep_out),
			  data, len, mctp_usb_out_complete, tx_ctx);

	if (mctp_usb->span)
		urb->transfer_flags |= URB_ZERO_PACKET;

	usb_anchor_urb(urb, &mctp_usb->tx_anchor);

	rc = usb_submit_urb(urb, GFP_ATOMIC);
	if (rc) {
		netdev_dbg(netdev, "TX urb submit failed, %d\n", rc);
		trace_mctp_transport_error("usb", netdev, "tx_urb_submit_failed", rc);
		usb_unanchor_urb(urb);
		usb_free_urb(urb);
		goto err;
	}

	spin_lock_irqsave(&mctp_usb->tx_qmem_lock, flags);
	mctp_usb->tx_qmem += len;
	if (mctp_usb->tx_qmem >= TX_QMEM_MAX)
		netif_stop_queue(netdev);
	spin_unlock_irqrestore(&mctp_usb->tx_qmem_lock, flags);

	return 0;

err:
	/* Track per-EID sync TX error. A single-packet transfer can be
	 * attributed to its destination EID; multi-packet transfers are
	 * tracked as UNKNOWN. usblib accounts the netdev drop, and reports
	 * the failed packets to the socket error queue via ->tx_error.
	 */
	if (npkts == 1 &&
	    len >= sizeof(struct mctp_usb_hdr) + sizeof(struct mctp_hdr)) {
		const struct mctp_hdr *mh = data + sizeof(struct mctp_usb_hdr);

		eid = mh->dest;
	}
	mctp_usb_handle_tx_sync_error(mctp_usb, eid, rc);
	trace_mctp_transport_error("usb", netdev,
				   npkts == 1 ? "tx_single_drop" : "tx_batch_drop",
				   rc);
	return rc;
}

/* usblib TX hook: called for each packet of a failed transfer */
static void mctp_usb_tx_error(struct mctp_usblib_tx_ctx *tx_ctx,
			      struct sk_buff *skb, int err)
{
	struct mctp_usb *mctp_usb = mctp_usblib_tx_ctx_priv(tx_ctx);

	/* Surface the TX failure on the socket error queue before the skb is
	 * freed.
	 */
	mctp_usb_report_tx_error(mctp_usb->netdev, skb, -err);
}

/* A pending TX batch normally goes out when the EOM packet of its message
 * arrives. If that packet is lost on the way to us (say, a qdisc drop of a
 * later fragment), nothing else would send the batch until the next transmit,
 * so bound the wait.
 */
#define MCTP_USB_TX_FLUSH_DELAY	msecs_to_jiffies(20)

static void mctp_usb_tx_flush_timer(struct timer_list *t)
{
	struct mctp_usb *mctp_usb = timer_container_of(mctp_usb, t,
						       tx_flush_timer);

	struct net_device *netdev = mctp_usb->netdev;
	struct mctp_hdr last;
	unsigned int npkts;

	/* Serialise against ndo_start_xmit: usblib detaches the pending
	 * context and submits it as separate steps, so a concurrent
	 * transmit of the next fragment could otherwise reach the endpoint
	 * ahead of this one and break the receiver's sequence.
	 */
	netif_tx_lock(netdev);
	npkts = mctp_usblib_tx_flush(netdev, &mctp_usb->tx, &last);
	netif_tx_unlock(netdev);
	if (!npkts)
		return;

	/* The packets have been sent, not dropped; just record that the
	 * transfer went out by timeout. Only a transfer ending without EOM
	 * means that the rest of a message did not reach us.
	 */
	trace_mctp_transport_error("usb", netdev, "tx_flush_timeout", npkts);
	if (!(last.flags_seq_tag & MCTP_HDR_FLAG_EOM))
		MCTP_STAT_INC(mctp_usb, last.dest, tx_flush_incomplete);
}

static const struct mctp_usblib_tx_ops tx_ops = {
	.send = mctp_usb_tx_send,
	.tx_error = mctp_usb_tx_error,
};

static netdev_tx_t mctp_usb_start_xmit(struct sk_buff *skb,
				       struct net_device *dev)
{
	struct mctp_usb *mctp_usb = netdev_priv(dev);
	unsigned int pkt_len;
	bool more;
	int rc;

	pkt_len = skb->len + sizeof(struct mctp_usb_hdr);

	if (pkt_len > (mctp_usb->span ? MCTP_USB_1_1_PKTLEN_MAX :
					MCTP_USB_1_0_PKTLEN_MAX)) {
		/* Extract EID for tracking before dropping */
		struct mctp_hdr *mh = mctp_hdr(skb);

		MCTP_STAT_INC(mctp_usb, mh->dest, tx_drop_emsgsize);
		trace_mctp_transport_error("usb", dev, "tx_len_exceeds_max", pkt_len);
		goto err_drop;
	}

	/* Fragments of one message are queued to us back to back, but each
	 * through its own dev_queue_xmit(), so netdev_xmit_more() does not
	 * cover them. A packet without EOM is always followed by the next
	 * fragment of the same message, so treat that as "more" too; this
	 * holds on the qdisc enqueue and requeue paths as well.
	 */
	more = READ_ONCE(mctp_usb->tx_batching_enabled) &&
	       (netdev_xmit_more() ||
		!(mctp_hdr(skb)->flags_seq_tag & MCTP_HDR_FLAG_EOM));

	/* usblib accounts drops, and frees @skb on error */
	rc = mctp_usblib_tx_push(dev, &mctp_usb->tx, skb, more);
	if (rc)
		trace_mctp_transport_error("usb", dev, "tx_dropped_start_xmit", rc);

	/* don't leave a batch pending forever if the rest never arrives */
	if (more)
		mod_timer(&mctp_usb->tx_flush_timer,
			  jiffies + MCTP_USB_TX_FLUSH_DELAY);

	return NETDEV_TX_OK;

err_drop:
	dev_dstats_tx_dropped(dev);
	trace_mctp_transport_error("usb", dev, "tx_dropped_start_xmit", 0);
	kfree_skb(skb);
	return NETDEV_TX_OK;
}

static void mctp_usb_in_complete(struct urb *urb);

/* If we fail to queue an in urb atomically (either due to skb allocation or
 * urb submission), we will schedule a rx queue in nonatomic context
 * after a delay, specified in jiffies
 */
static const unsigned long RX_RETRY_DELAY = HZ / 4;

static int mctp_usb_rx_queue(struct mctp_usb *mctp_usb, gfp_t gfp)
{
	unsigned long flags;
	size_t len;
	void *buf;
	int rc;

	rc = mctp_usblib_rx_prepare(mctp_usb->netdev, &mctp_usb->rx,
				    &buf, &len, gfp);
	if (rc) {
		trace_mctp_transport_error("usb", mctp_usb->netdev, "rx_alloc_skb_failed", 0);
		goto err_retry;
	}

	usb_fill_bulk_urb(mctp_usb->rx_urb, mctp_usb->usbdev,
			  usb_rcvbulkpipe(mctp_usb->usbdev, mctp_usb->ep_in),
			  buf, len, mctp_usb_in_complete, mctp_usb);

	rc = usb_submit_urb(mctp_usb->rx_urb, gfp);
	if (rc) {
		netdev_dbg(mctp_usb->netdev, "rx urb submit failure: %d\n", rc);
		trace_mctp_transport_error("usb", mctp_usb->netdev, "rx_urb_submit_failed", rc);
		mctp_usblib_rx_cancel(&mctp_usb->rx);
		if (rc == -ENOMEM)
			goto err_retry;
	}

	return rc;

err_retry:
	spin_lock_irqsave(&mctp_usb->rx_lock, flags);
	if (!mctp_usb->rx_stopped)
		schedule_delayed_work(&mctp_usb->rx_retry_work, RX_RETRY_DELAY);
	spin_unlock_irqrestore(&mctp_usb->rx_lock, flags);
	return 0;
}

static const unsigned int rx_err_max = 10;

/* Returns -1 if we have hit excessive errors, zero otherwise. */
static int mctp_usb_in_urb_err(struct mctp_usb *mctp_usb, int status,
			       bool stalled)
{
	mctp_usblib_rx_cancel(&mctp_usb->rx);

	if (!mctp_usb->in_err_count++)
		mctp_usb->in_err_orig = status;

	if (mctp_usb->in_err_count >= rx_err_max) {
		netdev_err(mctp_usb->netdev,
			   "excessive errors from%s IN EP, first: %d\n",
			   stalled ? " (stalled)" : "",
			   mctp_usb->in_err_orig);
		return -1;
	}

	return 0;
}

/* Account a failed IN urb; @shutdown for expected shutdown/reset statuses */
static void mctp_usb_in_urb_err_stats(struct mctp_usb *mctp_usb, int status,
				      bool shutdown)
{
	struct net_device *netdev = mctp_usb->netdev;

	if (mctp_usb->error_inject.common.enable_rx)
		netdev_info(netdev,
			    "RX packet DROPPED (error %d) - error injection is ACTIVE\n",
			    status);
	else if (shutdown)
		netdev_dbg(netdev,
			   "RX packet DROPPED (error %d) - expected shutdown/reset\n",
			   status);

	if (!shutdown)
		netdev->stats.rx_errors++;
	netdev->stats.rx_dropped++;
	MCTP_STAT_INC(mctp_usb, MCTP_EID_UNKNOWN, rx_drop_urb_error);
	trace_mctp_transport_error("usb", netdev,
				   shutdown ? "rx_urb_error_shutdown" :
					      "rx_urb_error_unexpected",
				   status);
}

static void mctp_usb_in_complete(struct urb *urb)
{
	struct mctp_usb *mctp_usb = urb->context;
	struct net_device *netdev = mctp_usb->netdev;
	unsigned long flags;
	int rc, status;

	status = urb->status;

	/* ERROR INJECTION POINT: RX URB completion error */
	status = mctp_usb_error_inject_rx(mctp_usb, status);

	switch (status) {
	case -ENOENT:
	case -ECONNRESET:
	case -ESHUTDOWN:
		/* device shutdown, don't resubmit */
		mctp_usb_in_urb_err_stats(mctp_usb, status, true);
		mctp_usblib_rx_cancel(&mctp_usb->rx);
		return;

	case -EPIPE:
		/* endpoint stall: clear halt, which will cause a resubmit */
		mctp_usb_in_urb_err_stats(mctp_usb, status, false);
		rc = mctp_usb_in_urb_err(mctp_usb, status, true);
		if (rc)
			return;

		mctp_usb->clear_halt = true;
		spin_lock_irqsave(&mctp_usb->rx_lock, flags);
		if (!mctp_usb->rx_stopped)
			schedule_delayed_work(&mctp_usb->rx_retry_work,
					      RX_RETRY_DELAY);
		spin_unlock_irqrestore(&mctp_usb->rx_lock, flags);
		return;

	default:
		netdev_dbg(netdev, "unexpected rx urb status: %d\n", status);
		fallthrough;
	case -ETIME:
	case -EPROTO:
	case -EILSEQ:
	case -EOVERFLOW:
		/* possibly transient; record first failure, resubmit */
		mctp_usb_in_urb_err_stats(mctp_usb, status, false);
		rc = mctp_usb_in_urb_err(mctp_usb, status, false);
		if (rc)
			return;
		break;

	case 0:
		mctp_usblib_rx_complete(netdev, &mctp_usb->rx, urb->actual_length);
		mctp_usb->in_err_count = 0;
		break;
	}

	mctp_usb_rx_queue(mctp_usb, GFP_ATOMIC);
}

/* usblib RX hook: called for each received packet before netif_rx() */
static int mctp_usb_rx_packet(struct net_device *netdev, struct sk_buff *skb)
{
	struct mctp_usb *mctp_usb = netdev_priv(netdev);

	/* ERROR INJECTION POINT: Fragment drop/corruption
	 * At this point:
	 * - USB header has been removed
	 * - skb->data points to MCTP header
	 * - Before packet sent to network stack
	 * This is the ideal location to inject fragment errors.
	 */
	if (mctp_usb->error_inject.common.enable_fragment_drop ||
	    mctp_usb->error_inject.common.enable_seq_corrupt ||
	    mctp_usb->error_inject.common.enable_som_clear ||
	    mctp_usb->error_inject.common.enable_rx) {
		int inject_action =
			mctp_usb_error_inject_fragment(mctp_usb, skb);

		if (inject_action == 1) {
			struct mctp_hdr *mh = mctp_hdr(skb);
			u8 src_eid = mh->src;

			/* Drop this fragment; usblib frees the skb */
			netdev->stats.rx_dropped++;
			MCTP_STAT_INC(mctp_usb, src_eid, rx_drop_fragment_error);
			trace_mctp_transport_error("usb", netdev, "rx_drop_fragment_error", 0);
			return 1;
		}
		/* inject_action == 0: pass through (normally or with
		 * corruption)
		 */
	}

	trace_mctp_transport_rx("usb", netdev, 0, skb->len);
	return 0;
}

/* usblib RX hook: called when received data is discarded */
static void mctp_usb_rx_error(struct net_device *netdev,
			      enum mctp_usblib_rx_err err,
			      const void *data, size_t len)
{
	struct mctp_usb *mctp_usb = netdev_priv(netdev);
	const struct mctp_usb_hdr *hdr = data;

	switch (err) {
	case MCTP_USBLIB_RX_ERR_ID:
		netdev->stats.rx_errors++;
		netdev->stats.rx_dropped++;
		/* Try to extract EID for per-EID tracking (MCTP hdr should
		 * follow the USB hdr)
		 */
		if (len >= sizeof(*hdr) + sizeof(struct mctp_hdr)) {
			const struct mctp_hdr *mh = (const void *)(hdr + 1);

			MCTP_STAT_INC(mctp_usb, mh->src, rx_drop_parse_error);
		} else {
			MCTP_STAT_INC(mctp_usb, MCTP_EID_UNKNOWN, rx_drop_parse_error);
		}
		trace_mctp_transport_error("usb", netdev, "rx_invalid_id", be16_to_cpu(hdr->id));
		break;
	case MCTP_USBLIB_RX_ERR_HDR_LEN:
		netdev->stats.rx_dropped++;
		MCTP_STAT_INC(mctp_usb, MCTP_EID_UNKNOWN, rx_drop_invalid_len);
		trace_mctp_transport_error("usb", netdev, "rx_short_packet_hdr",
					   be16_to_cpu(hdr->len));
		break;
	case MCTP_USBLIB_RX_ERR_XFER_LEN:
		netdev->stats.rx_dropped++;
		MCTP_STAT_INC(mctp_usb, MCTP_EID_UNKNOWN, rx_drop_invalid_len);
		trace_mctp_transport_error("usb", netdev, "rx_short_packet_xfer",
					   len - sizeof(*hdr));
		break;
	case MCTP_USBLIB_RX_ERR_NOMEM:
		/* usblib accounts the netdev rx drop */
		MCTP_STAT_INC(mctp_usb, MCTP_EID_UNKNOWN, rx_drop_no_memory);
		trace_mctp_transport_error("usb", netdev, "rx_split_nomem", 0);
		break;
	}
}

static const struct mctp_usblib_rx_ops mctp_usb_rx_ops = {
	.rx_packet = mctp_usb_rx_packet,
	.rx_error = mctp_usb_rx_error,
};

static void mctp_usb_rx_retry_work(struct work_struct *work)
{
	struct mctp_usb *mctp_usb = container_of(work, struct mctp_usb,
						 rx_retry_work.work);
	unsigned long flags;
	int rc;

	/* We are only called when rx completions are suspended */
	if (mctp_usb->clear_halt) {
		int pipe = usb_rcvbulkpipe(mctp_usb->usbdev, mctp_usb->ep_in);

		rc = usb_clear_halt(mctp_usb->usbdev, pipe);
		if (rc) {
			netdev_err(mctp_usb->netdev,
				   "can't clear IN EP halt: %d\n", rc);

			if (++mctp_usb->in_err_count >= rx_err_max)
				return;

			spin_lock_irqsave(&mctp_usb->rx_lock, flags);
			if (!mctp_usb->rx_stopped)
				schedule_delayed_work(&mctp_usb->rx_retry_work,
						      RX_RETRY_DELAY);
			spin_unlock_irqrestore(&mctp_usb->rx_lock, flags);
			return;
		}
		mctp_usb->clear_halt = false;
	}

	mctp_usb_rx_queue(mctp_usb, GFP_KERNEL);
}

static int mctp_usb_open(struct net_device *dev)
{
	struct mctp_usb *mctp_usb = netdev_priv(dev);

	WRITE_ONCE(mctp_usb->rx_stopped, false);
	mctp_usb->clear_halt = false;
	mctp_usb->in_err_count = 0;

	netif_start_queue(dev);

	return mctp_usb_rx_queue(mctp_usb, GFP_KERNEL);
}

static int mctp_usb_stop(struct net_device *dev)
{
	struct mctp_usb *mctp_usb = netdev_priv(dev);
	unsigned long flags;

	netif_stop_queue(dev);

	/* prevent RX submission retry */
	spin_lock_irqsave(&mctp_usb->rx_lock, flags);
	mctp_usb->rx_stopped = true;
	cancel_delayed_work(&mctp_usb->rx_retry_work);
	spin_unlock_irqrestore(&mctp_usb->rx_lock, flags);

	flush_delayed_work(&mctp_usb->rx_retry_work);

	usb_kill_urb(mctp_usb->rx_urb);

	/* the queue is stopped, so the timer will not be re-armed; a flush
	 * that is already running has its URB killed below.
	 */
	timer_delete_sync(&mctp_usb->tx_flush_timer);

	usb_kill_anchored_urbs(&mctp_usb->tx_anchor);

	mctp_usblib_tx_cancel(&mctp_usb->tx, dev, SKB_DROP_REASON_DEV_READY);
	mctp_usblib_rx_cancel(&mctp_usb->rx);

	return 0;
}

static ssize_t tx_batching_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct net_device *netdev = to_net_dev(dev);
	struct mctp_usb *mctp_usb = netdev_priv(netdev);

	return sprintf(buf, "%d\n",
		       READ_ONCE(mctp_usb->tx_batching_enabled) ? 1 : 0);
}

static ssize_t tx_batching_store(struct device *dev,
				 struct device_attribute *attr, const char *buf,
				 size_t count)
{
	struct net_device *netdev = to_net_dev(dev);
	struct mctp_usb *mctp_usb = netdev_priv(netdev);
	bool enabled;
	int rc;

	rc = kstrtobool(buf, &enabled);
	if (rc)
		return rc;

	WRITE_ONCE(mctp_usb->tx_batching_enabled, enabled);

	return count;
}

static DEVICE_ATTR_RW(tx_batching);

/* Apply the spanning mode to the RX and TX state. Nothing may be in flight:
 * call with the interface down and RTNL held.
 */
static void mctp_usb_set_span(struct mctp_usb *mctp_usb, bool span)
{
	struct net_device *netdev = mctp_usb->netdev;

	mctp_usb->span = span;

	/* a partial RX was sized and parsed for the previous mode */
	mctp_usblib_rx_cancel(&mctp_usb->rx);
	mctp_usb->rx.span = span;

	mctp_usb->tx.span = span;

	netdev->max_mtu = span ? MCTP_USB_1_1_MTU_MAX : MCTP_USB_1_0_MTU_MAX;
}

static ssize_t span_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct net_device *netdev = to_net_dev(dev);
	struct mctp_usb *mctp_usb = netdev_priv(netdev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(mctp_usb->span) ? 1 : 0);
}

static ssize_t span_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct net_device *netdev = to_net_dev(dev);
	struct mctp_usb *mctp_usb = netdev_priv(netdev);
	ssize_t rc = count;
	bool span;
	int err;

	err = kstrtobool(buf, &span);
	if (err)
		return err;

	if (!rtnl_trylock())
		return restart_syscall();

	if (span == mctp_usb->span)
		goto out;

	if (netif_running(netdev)) {
		rc = -EBUSY;
		goto out;
	}

	/* the v1.0 length field cannot describe a larger packet */
	if (!span && netdev->mtu > MCTP_USB_1_0_MTU_MAX) {
		err = dev_set_mtu(netdev, MCTP_USB_1_0_MTU_MAX);
		if (err) {
			rc = err;
			goto out;
		}
	}

	mctp_usb_set_span(mctp_usb, span);
	netdev_info(netdev, "spanning mode %s\n",
		    span ? "enabled" : "disabled");

out:
	rtnl_unlock();
	return rc;
}

static DEVICE_ATTR_RW(span);

static struct attribute *mctp_usb_attrs[] = {
	&dev_attr_tx_batching.attr,
	&dev_attr_span.attr,
	NULL,
};

static const struct attribute_group mctp_usb_attr_group = {
	.attrs = mctp_usb_attrs,
};

/* Ethtool statistics support */
/* Per-EID stat descriptors with abbreviated names */
struct mctp_usb_eid_stat_desc {
	const char *name;
	size_t offset;
};

#define MCTP_USB_EID_STAT(abbrev, field) { \
	.name = abbrev, \
	.offset = offsetof(struct mctp_usb_eid_stats, field) \
}

static const struct mctp_usb_eid_stat_desc mctp_usb_eid_stat_descs[] = {
	/* RX statistics */
	MCTP_USB_EID_STAT("rx_drop_no_memory",          rx_drop_no_memory),
	MCTP_USB_EID_STAT("rx_drop_urb_error",          rx_drop_urb_error),
	MCTP_USB_EID_STAT("rx_drop_invalid_len",        rx_drop_invalid_len),
	MCTP_USB_EID_STAT("rx_drop_parse_error",        rx_drop_parse_error),
	MCTP_USB_EID_STAT("rx_drop_fragment_error",     rx_drop_fragment_error),
	/* TX statistics - Valid USB error codes only */
	MCTP_USB_EID_STAT("tx_drop_no_memory",          tx_drop_no_memory),
	MCTP_USB_EID_STAT("tx_drop_urb_error",          tx_drop_urb_error),
	MCTP_USB_EID_STAT("tx_drop_ebusy",              tx_drop_ebusy),
	MCTP_USB_EID_STAT("tx_drop_enodev",             tx_drop_enodev),
	MCTP_USB_EID_STAT("tx_drop_enoent",             tx_drop_enoent),
	MCTP_USB_EID_STAT("tx_drop_enxio",              tx_drop_enxio),
	MCTP_USB_EID_STAT("tx_drop_einval",             tx_drop_einval),
	MCTP_USB_EID_STAT("tx_drop_exdev",              tx_drop_exdev),
	MCTP_USB_EID_STAT("tx_drop_efbig",              tx_drop_efbig),
	MCTP_USB_EID_STAT("tx_drop_epipe",              tx_drop_epipe),
	MCTP_USB_EID_STAT("tx_drop_emsgsize",           tx_drop_emsgsize),
	MCTP_USB_EID_STAT("tx_drop_enospc",             tx_drop_enospc),
	MCTP_USB_EID_STAT("tx_drop_eshutdown",          tx_drop_eshutdown),
	MCTP_USB_EID_STAT("tx_drop_eperm",              tx_drop_eperm),
	MCTP_USB_EID_STAT("tx_drop_ehostunreach",       tx_drop_ehostunreach),
	MCTP_USB_EID_STAT("tx_drop_enoexec",            tx_drop_enoexec),
	MCTP_USB_EID_STAT("tx_drop_queue_full",         tx_drop_queue_full),
	MCTP_USB_EID_STAT("tx_flush_incomplete",        tx_flush_incomplete),
	MCTP_USB_EID_STAT("tx_drop_timeout",            tx_drop_timeout),
	MCTP_USB_EID_STAT("tx_drop_unlinked",           tx_drop_unlinked),
	MCTP_USB_EID_STAT("tx_timeouts",                tx_timeouts),
	/* General statistics */
	MCTP_USB_EID_STAT("tx_requeued",                tx_requeued),
	MCTP_USB_EID_STAT("rx_requeued",                rx_requeued),
	MCTP_USB_EID_STAT("rx_urb_submitted",           rx_urb_submitted),
	MCTP_USB_EID_STAT("tx_urb_submitted",           tx_urb_submitted),
};

#define MCTP_USB_EID_NUM_STATS ARRAY_SIZE(mctp_usb_eid_stat_descs)

/* Generate the per-EID ethtool callbacks and mctp_usb_ethtool_ops */
MCTP_DEFINE_EID_ETHTOOL_OPS(mctp_usb, struct mctp_usb,
			    struct mctp_usb_eid_stats, mctp_usb_eid_stat_descs,
			    "UNKNOWN: URB/pre-parse errors ");

/* Asynchronously unlink every URB on an anchor.*/
static void mctp_usb_unlink_anchored_urbs(struct usb_anchor *anchor)
{
	struct urb *victim;

	while ((victim = usb_get_from_anchor(anchor)) != NULL) {
		usb_unlink_urb(victim);
		usb_put_urb(victim);
	}
}

static void mctp_usb_tx_timeout(struct net_device *netdev, unsigned int txqueue)
{
	struct mctp_usb *mctp_usb = netdev_priv(netdev);

	netdev_dbg(netdev, "TX WDT timeout, unlinking stuck URBs\n");

	/* Count the stall event. The aborted URBs are accounted per-packet as
	 * tx_drop_timeout when they complete with -ECONNRESET.
	 */
	mctp_usb->eid_stats.eid[MCTP_EID_UNKNOWN].tx_timeouts++;
	set_bit(MCTP_EID_UNKNOWN, mctp_usb->eid_stats.active);
	trace_mctp_transport_error("usb", netdev, "tx_watchdog_timeout", 0);
	mctp_usb_unlink_anchored_urbs(&mctp_usb->tx_anchor);
}

static const struct net_device_ops mctp_usb_netdev_ops = {
	.ndo_start_xmit = mctp_usb_start_xmit,
	.ndo_open = mctp_usb_open,
	.ndo_stop = mctp_usb_stop,
	.ndo_tx_timeout = mctp_usb_tx_timeout,
};

static void mctp_usb_netdev_setup(struct net_device *dev)
{
	dev->type = ARPHRD_MCTP;

	dev->mtu = MCTP_USB_MTU_MIN;
	dev->ethtool_ops = &mctp_usb_ethtool_ops;
	dev->min_mtu = MCTP_USB_MTU_MIN;
	dev->max_mtu = MCTP_USB_1_0_MTU_MAX;

	dev->hard_header_len = sizeof(struct mctp_usb_hdr);
	dev->tx_queue_len = DEFAULT_TX_QUEUE_LEN;
	dev->flags = IFF_NOARP;
	dev->netdev_ops = &mctp_usb_netdev_ops;
	dev->watchdog_timeo = MCTP_USB_TX_TIMEOUT;
	dev->pcpu_stat_type = NETDEV_PCPU_STAT_DSTATS;
}

static int mctp_usb_probe(struct usb_interface *intf,
			  const struct usb_device_id *id)
{
	struct usb_endpoint_descriptor *ep_in, *ep_out;
	struct usb_host_interface *iface_desc;
	struct net_device *netdev;
	struct mctp_usb *dev;
	bool span;
	int rc;

	/* only one alternate */
	iface_desc = intf->cur_altsetting;

	rc = usb_find_common_endpoints(iface_desc, &ep_in, &ep_out, NULL, NULL);
	if (rc) {
		dev_err(&intf->dev, "invalid endpoints on device?\n");
		return rc;
	}

	span = iface_desc->desc.bInterfaceSubClass == MCTP_USB_SUBCLASS_SPAN;

	netdev = alloc_netdev(sizeof(*dev), "mctpusb%d", NET_NAME_ENUM,
			      mctp_usb_netdev_setup);
	if (!netdev)
		return -ENOMEM;

	SET_NETDEV_DEV(netdev, &intf->dev);
	dev = netdev_priv(netdev);
	dev->span = span;
	dev->netdev = netdev;
	dev->usbdev = interface_to_usbdev(intf);
	dev->intf = intf;
	spin_lock_init(&dev->rx_lock);
	if (dev->span)
		netdev->max_mtu = MCTP_USB_1_1_MTU_MAX;
	spin_lock_init(&dev->tx_qmem_lock);
	usb_set_intfdata(intf, dev);

	rc = mctp_usblib_rx_init(&dev->rx, le16_to_cpu(ep_in->wMaxPacketSize),
				 dev->span);
	if (rc)
		goto err_free_netdev;
	dev->rx.ops = &mctp_usb_rx_ops;
	mctp_usblib_tx_init(&dev->tx, &tx_ops, dev, dev->span);

	dev->ep_in = ep_in->bEndpointAddress;
	dev->ep_out = ep_out->bEndpointAddress;

	init_usb_anchor(&dev->tx_anchor);

	dev->rx_urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!dev->rx_urb) {
		rc = -ENOMEM;
		goto err_fini_rxtx;
	}

	INIT_DELAYED_WORK(&dev->rx_retry_work, mctp_usb_rx_retry_work);

	dev->tx_batching_enabled = true;
	timer_setup(&dev->tx_flush_timer, mctp_usb_tx_flush_timer, 0);

	rc = mctp_register_netdev(netdev, NULL, MCTP_PHYS_BINDING_USB);
	if (rc)
		goto err_free_urb;

	rc = sysfs_create_group(&netdev->dev.kobj, &mctp_usb_attr_group);
	if (rc) {
		netdev_err(netdev, "failed to create sysfs group: %d\n", rc);
		goto err_unregister_netdev;
	}

	/* Setup error injection after netdev registration (debugfs needs the
	 * netdev name)
	 */
	mctp_usb_error_inject_init(dev);

	return 0;

err_unregister_netdev:
	mctp_unregister_netdev(netdev);
err_free_urb:
	usb_free_urb(dev->rx_urb);
err_fini_rxtx:
	mctp_usblib_tx_fini(&dev->tx);
	mctp_usblib_rx_fini(&dev->rx);
err_free_netdev:
	free_netdev(netdev);
	return rc;
}

static void mctp_usb_disconnect(struct usb_interface *intf)
{
	struct mctp_usb *dev = usb_get_intfdata(intf);

	sysfs_remove_group(&dev->netdev->dev.kobj, &mctp_usb_attr_group);

	/* Cleanup error injection */
	mctp_usb_error_inject_cleanup(dev);

	mctp_unregister_netdev(dev->netdev);
	mctp_usblib_rx_fini(&dev->rx);
	mctp_usblib_tx_fini(&dev->tx);
	usb_free_urb(dev->rx_urb);
	free_netdev(dev->netdev);
}

static const struct usb_device_id mctp_usb_devices[] = {
	{ USB_INTERFACE_INFO(USB_CLASS_MCTP, MCTP_USB_SUBCLASS_BASE, 0x1) },
	{ USB_INTERFACE_INFO(USB_CLASS_MCTP, MCTP_USB_SUBCLASS_SPAN, 0x1) },
	/* NVIDIA compatibility quirk; protocol 0x2 is not spanning mode. */
	{ USB_INTERFACE_INFO(USB_CLASS_MCTP, MCTP_USB_SUBCLASS_BASE, 0x2) },
	{ 0 },
};

MODULE_DEVICE_TABLE(usb, mctp_usb_devices);

static struct usb_driver mctp_usb_driver = {
	.name		= "mctp-usb",
	.id_table	= mctp_usb_devices,
	.probe		= mctp_usb_probe,
	.disconnect	= mctp_usb_disconnect,
};

static int __init mctp_usb_init(void)
{
	int rc;

	/* Initialize error injection infrastructure */
	rc = mctp_usb_error_inject_module_init();
	if (rc)
		pr_warn("MCTP USB: Error injection initialization failed, continuing without it\n");

	rc = usb_register(&mctp_usb_driver);
	if (rc)
		mctp_usb_error_inject_module_exit();

	return rc;
}

static void __exit mctp_usb_exit(void)
{
	usb_deregister(&mctp_usb_driver);
	mctp_usb_error_inject_module_exit();
}

module_init(mctp_usb_init);
module_exit(mctp_usb_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Jeremy Kerr <jk@codeconstruct.com.au>");
MODULE_DESCRIPTION("MCTP USB transport");
