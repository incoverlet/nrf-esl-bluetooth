/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */
#include "esl_pawr_runtime.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(esl_pawr_runtime, CONFIG_BT_ESL_CLIENT_LOG_LEVEL);

BUILD_ASSERT(ESL_PAWR_FRAME_MAX_TARGETS <= 128,
	     "PAwR target count must fit the controller response-slot field");

static struct esl_pawr_frame_record frame_queue[ESL_PAWR_FRAME_QUEUE_DEPTH];
static struct esl_pawr_frame_record frame_history[ESL_PAWR_FRAME_QUEUE_DEPTH];
static size_t frame_history_next;
static K_MUTEX_DEFINE(frame_queue_lock);
static uint64_t runtime_boot_id;
static uint32_t last_frame_seq;
static bool has_frame_seq;

static bool deadline_expired(uint32_t deadline_ms, uint32_t now_ms)
{
	return (int32_t)(deadline_ms - now_ms) <= 0;
}

static bool deadline_too_far(uint32_t deadline_ms, uint32_t now_ms)
{
	return (uint32_t)(deadline_ms - now_ms) > ESL_PAWR_DEADLINE_MAX_FUTURE_MS;
}

static bool hash_is_zero(const uint8_t hash[ESL_PAWR_FRAME_HASH_LEN])
{
	uint8_t combined = 0;

	for (size_t i = 0; i < ESL_PAWR_FRAME_HASH_LEN; i++) {
		combined |= hash[i];
	}
	return combined == 0;
}

static bool standard_payload_valid(const struct esl_pawr_frame_request *request)
{
	size_t offset = 1;
	uint8_t target = 0;

	while (offset < request->plaintext_len) {
		uint8_t command_len = ECP_LEN(request->plaintext[offset]);

		if (target >= request->target_count ||
		    offset + command_len > request->plaintext_len ||
		    request->plaintext[offset + 1] != request->targets[target].eid ||
		    request->targets[target].slot != target) {
			return false;
		}
		offset += command_len;
		target++;
	}
	return offset == request->plaintext_len && target == request->target_count;
}

static bool vendor_bitmap_payload_valid(const struct esl_pawr_frame_request *request)
{
	const uint8_t *command = &request->plaintext[1];
	uint8_t command_len;
	uint8_t bitmap_len;
	uint8_t selected = 0;

	if (request->plaintext_len < 7 || (command[0] & 0x0f) != 0x0f ||
	    command[1] != ESL_ADDR_BROADCAST || (command[2] >> 4) != 1 ||
	    (command[2] & 0x0f) != 0) {
		return false;
	}
	command_len = ECP_LEN(command[0]);
	bitmap_len = command[5];
	if (command_len + 1 != request->plaintext_len || bitmap_len == 0 ||
	    6U + bitmap_len > command_len) {
		return false;
	}
	for (uint8_t byte = 0; byte < bitmap_len; byte++) {
		for (uint8_t bit = 0; bit < 8; bit++) {
			if ((command[6 + byte] & BIT(bit)) == 0) {
				continue;
			}
			if (selected >= request->target_count ||
			    request->targets[selected].slot != selected ||
			    request->targets[selected].eid != command[4] + byte * 8 + bit) {
				return false;
			}
			selected++;
		}
	}
	return selected == request->target_count;
}

static struct esl_pawr_frame_record *find_record(uint64_t boot_id, uint32_t frame_seq)
{
	for (size_t i = 0; i < ARRAY_SIZE(frame_queue); i++) {
		if (frame_queue[i].state != ESL_PAWR_FRAME_EMPTY &&
		    frame_queue[i].request.ap_boot_id == boot_id &&
		    frame_queue[i].request.frame_seq == frame_seq) {
			return &frame_queue[i];
		}
	}
	return NULL;
}

static struct esl_pawr_frame_record *find_history(uint64_t boot_id, uint32_t frame_seq)
{
	for (size_t i = 0; i < ARRAY_SIZE(frame_history); i++) {
		if (frame_history[i].state != ESL_PAWR_FRAME_EMPTY &&
		    frame_history[i].request.ap_boot_id == boot_id &&
		    frame_history[i].request.frame_seq == frame_seq) {
			return &frame_history[i];
		}
	}
	return NULL;
}

static bool frame_valid(const struct esl_pawr_frame_request *request, uint32_t now_ms)
{
	if (request == NULL || request->ap_boot_id != runtime_boot_id ||
	    request->group_id >= CONFIG_ESL_CLIENT_MAX_GROUP ||
	    (request->subevent_hint != ESL_PAWR_SUBEVENT_AUTO &&
	     request->subevent_hint != request->group_id) ||
	    request->mode > ESL_PAWR_FRAME_VENDOR_BITMAP_V1 ||
	    request->plaintext_len == 0 ||
	    request->plaintext_len > sizeof(request->plaintext) ||
	    request->plaintext[0] != request->group_id ||
	    request->target_count == 0 ||
	    request->target_count > ARRAY_SIZE(request->targets) ||
	    request->response_slot_count == 0 ||
	    request->response_slot_count > CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER ||
	    hash_is_zero(request->frame_hash) ||
	    deadline_expired(request->deadline_ms, now_ms) ||
	    deadline_too_far(request->deadline_ms, now_ms)) {
		return false;
	}

	for (uint8_t i = 0; i < request->target_count; i++) {
		if (request->targets[i].eid == ESL_ADDR_BROADCAST ||
		    request->targets[i].slot >= request->response_slot_count ||
		    (i > 0 && request->targets[i - 1].slot >= request->targets[i].slot)) {
			return false;
		}
	}

	if (request->targets[request->target_count - 1].slot + 1 !=
	    request->response_slot_count) {
		return false;
	}

	return request->mode == ESL_PAWR_FRAME_STANDARD ?
		       standard_payload_valid(request) :
		       vendor_bitmap_payload_valid(request);
}

int esl_pawr_runtime_init(void)
{
	if (sys_csrand_get(&runtime_boot_id, sizeof(runtime_boot_id)) != 0 ||
	    runtime_boot_id == 0) {
		LOG_ERR("Unable to create PAwR AP boot identity");
		return -EIO;
	}

	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	memset(frame_queue, 0, sizeof(frame_queue));
	memset(frame_history, 0, sizeof(frame_history));
	frame_history_next = 0;
	last_frame_seq = 0;
	has_frame_seq = false;
	k_mutex_unlock(&frame_queue_lock);
	LOG_INF("PAwR runtime boot id 0x%08x%08x", (uint32_t)(runtime_boot_id >> 32),
		(uint32_t)runtime_boot_id);
	return 0;
}

uint64_t esl_pawr_runtime_boot_id(void)
{
	return runtime_boot_id;
}

enum esl_pawr_submit_result
esl_pawr_runtime_preflight(const struct esl_pawr_frame_request *request)
{
	struct esl_pawr_frame_record *existing;
	uint32_t now_ms = k_uptime_get_32();

	if (request == NULL || request->ap_boot_id != runtime_boot_id) {
		return ESL_PAWR_SUBMIT_BOOT_ID_MISMATCH;
	}
	if (deadline_expired(request->deadline_ms, now_ms)) {
		return ESL_PAWR_SUBMIT_DEADLINE_EXPIRED;
	}
	if (!frame_valid(request, now_ms)) {
		return ESL_PAWR_SUBMIT_INVALID_FRAME;
	}

	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	existing = find_record(request->ap_boot_id, request->frame_seq);
	if (existing == NULL) {
		existing = find_history(request->ap_boot_id, request->frame_seq);
	}
	if (existing != NULL) {
		if (memcmp(existing->request.frame_hash, request->frame_hash,
			   ESL_PAWR_FRAME_HASH_LEN) != 0) {
			k_mutex_unlock(&frame_queue_lock);
			return ESL_PAWR_SUBMIT_IDENTITY_CONFLICT;
		}
		k_mutex_unlock(&frame_queue_lock);
		return ESL_PAWR_SUBMIT_DUPLICATE;
	}
	if (has_frame_seq && (int32_t)(request->frame_seq - last_frame_seq) <= 0) {
		k_mutex_unlock(&frame_queue_lock);
		return ESL_PAWR_SUBMIT_STALE_IDENTITY;
	}
	for (size_t i = 0; i < ARRAY_SIZE(frame_queue); i++) {
		if (frame_queue[i].state == ESL_PAWR_FRAME_EMPTY ||
		    frame_queue[i].state == ESL_PAWR_FRAME_COMPLETE ||
		    frame_queue[i].state == ESL_PAWR_FRAME_FAILED ||
		    frame_queue[i].state == ESL_PAWR_FRAME_CANCELLED) {
			k_mutex_unlock(&frame_queue_lock);
			return ESL_PAWR_SUBMIT_ACCEPTED;
		}
	}
	k_mutex_unlock(&frame_queue_lock);
	return ESL_PAWR_SUBMIT_QUEUE_FULL;
}

enum esl_pawr_submit_result
esl_pawr_runtime_submit(const struct esl_pawr_frame_request *request,
			struct esl_pawr_frame_record *record)
{
	struct esl_pawr_frame_record *existing;
	struct esl_pawr_frame_record *empty = NULL;
	enum esl_pawr_submit_result preflight = esl_pawr_runtime_preflight(request);
	uint32_t now_ms = k_uptime_get_32();

	if (preflight != ESL_PAWR_SUBMIT_ACCEPTED &&
	    preflight != ESL_PAWR_SUBMIT_DUPLICATE) {
		return preflight;
	}

	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	existing = find_record(request->ap_boot_id, request->frame_seq);
	if (existing == NULL) {
		existing = find_history(request->ap_boot_id, request->frame_seq);
	}
	if (existing != NULL) {
		if (record != NULL) {
			*record = *existing;
		}
		k_mutex_unlock(&frame_queue_lock);
		return ESL_PAWR_SUBMIT_DUPLICATE;
	}

	for (size_t i = 0; i < ARRAY_SIZE(frame_queue); i++) {
		if (frame_queue[i].state == ESL_PAWR_FRAME_EMPTY) {
			empty = &frame_queue[i];
			break;
		}
		if (frame_queue[i].state == ESL_PAWR_FRAME_COMPLETE ||
		    frame_queue[i].state == ESL_PAWR_FRAME_FAILED ||
		    frame_queue[i].state == ESL_PAWR_FRAME_CANCELLED) {
			frame_history[frame_history_next] = frame_queue[i];
			frame_history_next = (frame_history_next + 1) % ARRAY_SIZE(frame_history);
			empty = &frame_queue[i];
			break;
		}
	}
	if (empty == NULL) {
		k_mutex_unlock(&frame_queue_lock);
		return ESL_PAWR_SUBMIT_QUEUE_FULL;
	}

	memset(empty, 0, sizeof(*empty));
	empty->request = *request;
	empty->state = ESL_PAWR_FRAME_ACCEPTED;
	empty->accepted_ms = now_ms;
	last_frame_seq = request->frame_seq;
	has_frame_seq = true;
	if (record != NULL) {
		*record = *empty;
	}
	k_mutex_unlock(&frame_queue_lock);
	return ESL_PAWR_SUBMIT_ACCEPTED;
}

int esl_pawr_runtime_get(uint64_t boot_id, uint32_t frame_seq,
			 struct esl_pawr_frame_record *record)
{
	struct esl_pawr_frame_record *found;

	if (record == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	found = find_record(boot_id, frame_seq);
	if (found == NULL) {
		found = find_history(boot_id, frame_seq);
	}
	if (found != NULL) {
		*record = *found;
	}
	k_mutex_unlock(&frame_queue_lock);
	return found == NULL ? -ENOENT : 0;
}

int esl_pawr_runtime_take_ready(uint8_t subevent, uint32_t now_ms,
				struct esl_pawr_frame_record *record)
{
	struct esl_pawr_frame_record *selected = NULL;

	if (record == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	for (size_t i = 0; i < ARRAY_SIZE(frame_queue); i++) {
		struct esl_pawr_frame_record *candidate = &frame_queue[i];

		if (candidate->state != ESL_PAWR_FRAME_ACCEPTED) {
			continue;
		}
		if (deadline_expired(candidate->request.deadline_ms, now_ms)) {
			candidate->state = ESL_PAWR_FRAME_FAILED;
			candidate->result = -ETIMEDOUT;
			candidate->completed_ms = now_ms;
			continue;
		}
		if (candidate->request.subevent_hint != ESL_PAWR_SUBEVENT_AUTO &&
		    candidate->request.subevent_hint != subevent) {
			continue;
		}
		if (candidate->request.group_id != subevent) {
			continue;
		}
		if (selected == NULL ||
		    (int32_t)(candidate->request.deadline_ms -
			      selected->request.deadline_ms) < 0) {
			selected = candidate;
		}
	}
	if (selected != NULL) {
		selected->state = ESL_PAWR_FRAME_STAGED;
		selected->staged_ms = now_ms;
		*record = *selected;
	}
	k_mutex_unlock(&frame_queue_lock);
	return selected == NULL ? -ENOENT : 0;
}

int esl_pawr_runtime_get_staged(uint8_t subevent, struct esl_pawr_frame_record *record)
{
	struct esl_pawr_frame_record *found = NULL;

	if (record == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	for (size_t i = 0; i < ARRAY_SIZE(frame_queue); i++) {
		if (frame_queue[i].state == ESL_PAWR_FRAME_STAGED &&
		    frame_queue[i].request.group_id == subevent) {
			found = &frame_queue[i];
			*record = *found;
			break;
		}
	}
	k_mutex_unlock(&frame_queue_lock);
	return found == NULL ? -ENOENT : 0;
}

int esl_pawr_runtime_return_ready(uint64_t boot_id, uint32_t frame_seq)
{
	struct esl_pawr_frame_record *record;

	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	record = find_record(boot_id, frame_seq);
	if (record == NULL) {
		k_mutex_unlock(&frame_queue_lock);
		return -ENOENT;
	}
	if (record->state != ESL_PAWR_FRAME_STAGED) {
		k_mutex_unlock(&frame_queue_lock);
		return -EALREADY;
	}
	record->state = ESL_PAWR_FRAME_ACCEPTED;
	record->staged_ms = 0;
	k_mutex_unlock(&frame_queue_lock);
	return 0;
}

static int set_state(uint64_t boot_id, uint32_t frame_seq,
		     enum esl_pawr_frame_state expected,
		     enum esl_pawr_frame_state next, int result, uint32_t now_ms)
{
	struct esl_pawr_frame_record *record;

	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	record = find_record(boot_id, frame_seq);
	if (record == NULL) {
		k_mutex_unlock(&frame_queue_lock);
		return -ENOENT;
	}
	if (record->state != expected) {
		k_mutex_unlock(&frame_queue_lock);
		return -EALREADY;
	}
	record->state = next;
	record->result = result;
	if (next == ESL_PAWR_FRAME_ON_AIR) {
		record->on_air_ms = now_ms;
	} else {
		record->completed_ms = now_ms;
	}
	k_mutex_unlock(&frame_queue_lock);
	return 0;
}

int esl_pawr_runtime_mark_on_air(uint64_t boot_id, uint32_t frame_seq, uint32_t now_ms)
{
	return set_state(boot_id, frame_seq, ESL_PAWR_FRAME_STAGED,
			 ESL_PAWR_FRAME_ON_AIR, 0, now_ms);
}

int esl_pawr_runtime_record_response(uint8_t subevent, uint8_t slot, uint32_t now_ms,
				     struct esl_pawr_frame_record *snapshot, bool *complete)
{
	struct esl_pawr_frame_record *record = NULL;
	uint32_t expected;

	if (snapshot == NULL || complete == NULL || slot >= 32) {
		return -EINVAL;
	}
	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	for (size_t i = 0; i < ARRAY_SIZE(frame_queue); i++) {
		if (frame_queue[i].state == ESL_PAWR_FRAME_ON_AIR &&
		    frame_queue[i].request.group_id == subevent) {
			record = &frame_queue[i];
			break;
		}
	}
	if (record == NULL) {
		k_mutex_unlock(&frame_queue_lock);
		return -ENOENT;
	}
	if (slot >= record->request.response_slot_count) {
		k_mutex_unlock(&frame_queue_lock);
		return -ERANGE;
	}
	record->response_bitmap |= BIT(slot);
	expected = BIT_MASK(record->request.response_slot_count);
	*complete = (record->response_bitmap & expected) == expected;
	if (*complete) {
		record->state = ESL_PAWR_FRAME_COMPLETE;
		record->completed_ms = now_ms;
	}
	*snapshot = *record;
	k_mutex_unlock(&frame_queue_lock);
	return 0;
}

int esl_pawr_runtime_complete(uint64_t boot_id, uint32_t frame_seq, int result,
			      uint32_t now_ms)
{
	return set_state(boot_id, frame_seq, ESL_PAWR_FRAME_ON_AIR,
			 ESL_PAWR_FRAME_COMPLETE, result, now_ms);
}

int esl_pawr_runtime_cancel(uint64_t boot_id, uint32_t frame_seq, uint32_t now_ms)
{
	struct esl_pawr_frame_record *record;
	int err = 0;

	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	record = find_record(boot_id, frame_seq);
	if (record == NULL) {
		err = -ENOENT;
	} else if (record->state != ESL_PAWR_FRAME_ACCEPTED) {
		err = -EALREADY;
	} else {
		record->state = ESL_PAWR_FRAME_CANCELLED;
		record->completed_ms = now_ms;
	}
	k_mutex_unlock(&frame_queue_lock);
	return err;
}

size_t esl_pawr_runtime_count(enum esl_pawr_frame_state state)
{
	size_t count = 0;

	k_mutex_lock(&frame_queue_lock, K_FOREVER);
	for (size_t i = 0; i < ARRAY_SIZE(frame_queue); i++) {
		if (frame_queue[i].state == state) {
			count++;
		}
	}
	k_mutex_unlock(&frame_queue_lock);
	return count;
}
