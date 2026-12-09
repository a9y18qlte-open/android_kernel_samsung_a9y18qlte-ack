/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_MVM_H
#define _Q6_MVM_H

#include "q6voice.h"

struct q6voice_session;

struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path);

int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp,
		 bool state);
int q6mvm_start(struct q6voice_session *mvm, bool state);
int q6mvm_map_physical(struct q6voice_session *mvm, phys_addr_t table_paddr,
		       u32 table_size, u32 *mem_handle);
int q6mvm_unmap(struct q6voice_session *mvm, u32 mem_handle);

#endif /*_Q6_MVM_H */
