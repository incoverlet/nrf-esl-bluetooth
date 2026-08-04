/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */
#ifndef ESL_PAWR_RUNTIME_H_
#define ESL_PAWR_RUNTIME_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esl_common.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ESL_PAWR_FRAME_QUEUE_DEPTH 8
#define ESL_PAWR_FRAME_MAX_TARGETS CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER
#define ESL_PAWR_FRAME_HASH_LEN 32
#define ESL_PAWR_SUBEVENT_AUTO 0xff
#define ESL_PAWR_DEADLINE_MAX_FUTURE_MS (24U * 60U * 60U * 1000U)

enum esl_pawr_frame_mode {
	ESL_PAWR_FRAME_STANDARD = 0,
	ESL_PAWR_FRAME_VENDOR_BITMAP_V1 = 1,
};

enum esl_pawr_frame_state {
	ESL_PAWR_FRAME_EMPTY = 0,
	ESL_PAWR_FRAME_ACCEPTED,
	ESL_PAWR_FRAME_STAGED,
	ESL_PAWR_FRAME_ON_AIR,
	ESL_PAWR_FRAME_COMPLETE,
	ESL_PAWR_FRAME_FAILED,
	ESL_PAWR_FRAME_CANCELLED,
};

enum esl_pawr_submit_result {
	ESL_PAWR_SUBMIT_ACCEPTED = 0,
	ESL_PAWR_SUBMIT_DUPLICATE,
	ESL_PAWR_SUBMIT_BOOT_ID_MISMATCH,
	ESL_PAWR_SUBMIT_IDENTITY_CONFLICT,
	ESL_PAWR_SUBMIT_STALE_IDENTITY,
	ESL_PAWR_SUBMIT_INVALID_FRAME,
	ESL_PAWR_SUBMIT_QUEUE_FULL,
	ESL_PAWR_SUBMIT_DEADLINE_EXPIRED,
};

struct esl_pawr_target {
	uint8_t slot;
	uint8_t eid;
};

struct esl_pawr_frame_request {
	uint64_t ap_boot_id;
	uint32_t frame_seq;
	uint32_t deadline_ms;
	uint8_t group_id;
	uint8_t subevent_hint;
	uint8_t mode;
	uint8_t plaintext_len;
	uint8_t response_slot_count;
	uint8_t target_count;
	uint8_t frame_hash[ESL_PAWR_FRAME_HASH_LEN];
	uint8_t plaintext[ESL_SYNC_PKT_PAYLOAD_MAX_LEN];
	struct esl_pawr_target targets[ESL_PAWR_FRAME_MAX_TARGETS];
};

struct esl_pawr_frame_record {
	struct esl_pawr_frame_request request;
	enum esl_pawr_frame_state state;
	uint32_t accepted_ms;
	uint32_t staged_ms;
	uint32_t on_air_ms;
	uint32_t completed_ms;
	uint32_t response_bitmap;
	int result;
};

int esl_pawr_runtime_init(void);
uint64_t esl_pawr_runtime_boot_id(void);
enum esl_pawr_submit_result
esl_pawr_runtime_preflight(const struct esl_pawr_frame_request *request);
enum esl_pawr_submit_result
esl_pawr_runtime_submit(const struct esl_pawr_frame_request *request,
			struct esl_pawr_frame_record *record);
int esl_pawr_runtime_get(uint64_t boot_id, uint32_t frame_seq,
			 struct esl_pawr_frame_record *record);
int esl_pawr_runtime_take_ready(uint8_t subevent, uint32_t now_ms,
				struct esl_pawr_frame_record *record);
int esl_pawr_runtime_get_staged(uint8_t subevent, struct esl_pawr_frame_record *record);
int esl_pawr_runtime_return_ready(uint64_t boot_id, uint32_t frame_seq);
int esl_pawr_runtime_mark_on_air(uint64_t boot_id, uint32_t frame_seq, uint32_t now_ms);
int esl_pawr_runtime_record_response(uint8_t subevent, uint8_t slot, uint32_t now_ms,
				     struct esl_pawr_frame_record *record, bool *complete);
int esl_pawr_runtime_complete(uint64_t boot_id, uint32_t frame_seq, int result,
			      uint32_t now_ms);
int esl_pawr_runtime_cancel(uint64_t boot_id, uint32_t frame_seq, uint32_t now_ms);
size_t esl_pawr_runtime_count(enum esl_pawr_frame_state state);

#ifdef __cplusplus
}
#endif

#endif /* ESL_PAWR_RUNTIME_H_ */
