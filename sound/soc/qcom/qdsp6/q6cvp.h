/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

struct q6voice_session;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topo, u32 rx_topo);
struct q6voice_session *q6cvp_session_create_v3(enum q6voice_path_type path,
						u16 tx_port, u16 rx_port,
						u32 tx_topo, u32 rx_topo);
int q6cvp_send_channel_info(struct q6voice_session *cvp, bool is_tx);
int q6cvp_send_media_format(struct q6voice_session *cvp, int port_id, bool is_tx);
int q6cvp_send_dev_channels(struct q6voice_session *cvp, u16 tx_ch, u16 rx_ch);
int q6cvp_topology_commit(struct q6voice_session *cvp);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);
int q6cvp_mute(struct q6voice_session *cvp, u16 direction, bool mute);
int q6cvp_set_vol_step(struct q6voice_session *cvp, u32 value);
int q6cvp_register_dev_cfg(struct q6voice_session *cvp, u32 mem_handle,
			   phys_addr_t paddr, u32 size);
int q6cvp_register_cal(struct q6voice_session *cvp, u32 mem_handle,
		       phys_addr_t paddr, u32 size,
		       const u8 *col_info, u32 col_size);
int q6cvp_register_vol_cal(struct q6voice_session *cvp, u32 mem_handle,
			   phys_addr_t paddr, u32 size,
			   const u8 *col_info, u32 col_size);
int q6cvp_deregister_cal(struct q6voice_session *cvp);
int q6cvp_deregister_vol_cal(struct q6voice_session *cvp);
int q6cvp_deregister_dev_cfg(struct q6voice_session *cvp);

#endif /*_Q6_CVP_H */
