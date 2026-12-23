/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Oleg
 */

#ifndef _NETGRAPH_HCI_SYNC_H_
#define _NETGRAPH_HCI_SYNC_H_

/* Bluetooth Core, Vol 4, Part E, 6.27 and 7.1.26. */
static __inline int
ng_hci_sco_use_sync(const u_int8_t *commands, int valid,
    const u_int8_t *features)
{
	if (valid) {
		if (commands[16] & 0x08)
			return (1);
		return ((commands[0] & 0x40) ? 0 : -1);
	}
	/* eSCO-capable controllers implement the synchronous setup command. */
	return ((features[3] & NG_HCI_LMP_EXT_SCO_LINK) != 0);
}

static __inline void
ng_hci_sco_sync_params(ng_hci_setup_sync_con_cp *cp, u_int16_t handle,
    u_int16_t packet_type)
{
	cp->con_handle = htole16(handle);
	/* Bandwidth is the 64 kbit/s air stream, not the 16-bit PCM rate. */
	cp->tx_bandwidth = htole32(8000);
	cp->rx_bandwidth = htole32(8000);
	cp->max_latency = htole16(0xffff);
	cp->voice_setting = htole16(NG_HCI_VOICE_CVSD_16BIT);
	cp->retransmission_effort = 0;
	/* HV bits move down five places; EDR eSCO exclusion bits are inverted. */
	cp->pkt_type = htole16(((packet_type >> 5) & 0x07) |
	    NG_HCI_SYNC_PKT_NO_EDR);
}

/* HFP mSBC T2: 2-EV3, transparent host data, no CVSD fallback. */
static __inline void
ng_hci_msbc_sync_params(ng_hci_setup_sync_con_cp *cp, u_int16_t handle)
{
	cp->con_handle = htole16(handle);
	cp->tx_bandwidth = htole32(8000);
	cp->rx_bandwidth = htole32(8000);
	cp->max_latency = htole16(13);
	cp->voice_setting = htole16(0x0043);
	cp->retransmission_effort = 2;
	cp->pkt_type = htole16(0x0380);
}

#endif /* _NETGRAPH_HCI_SYNC_H_ */
