/*
 * Copyright (c) 2022 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/ead.h>


#include <zephyr/sys/check.h>
#include <zephyr/sys/printk.h>
#include <bluetooth/scan.h>
#include <zephyr/logging/log.h>
#include "dk_buttons_and_leds.h"

#include "esl_client.h"
#include "esl_internal.h"
#include "esl_client_internal.h"
#include "esl_client_settings.h"
#include "esl_client_tag_storage.h"
#include "esl_dummy_cmd.h"
#include "esl_pawr_runtime.h"

LOG_MODULE_REGISTER(esl_c, CONFIG_BT_ESL_CLIENT_LOG_LEVEL);
#define ESL_GATT_TIMEOUT K_MSEC(150)
#define ESL_CHRC_MULTI

/* Make the AP discoverable by ordinary phone BLE scanners while the operator
 * is scanning for ESL tags. This is a separate legacy, non-connectable
 * advertising set from the PAwR extended advertising set. */
static const struct bt_data scan_visibility_ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME,
		sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static void esl_c_scan_visibility_set(bool visible)
{
	int err;

	if (visible) {
		err = bt_le_adv_start(BT_LE_ADV_NCONN_IDENTITY, scan_visibility_ad,
				      ARRAY_SIZE(scan_visibility_ad), NULL, 0);
		if (err != 0 && err != -EALREADY) {
			LOG_WRN("AP scan visibility advertising failed to start (err %d)", err);
		}
	} else {
		err = bt_le_adv_stop();
		if (err != 0 && err != -EALREADY) {
			LOG_WRN("AP scan visibility advertising failed to stop (err %d)", err);
		}
	}
}

CREATE_FLAG(read_disp_chrc);
CREATE_FLAG(read_img_chrc);
CREATE_FLAG(read_sensor_chrc);
CREATE_FLAG(read_led_chrc);
CREATE_FLAG(read_chrc);
CREATE_FLAG(write_chrc);
/* 2026-07-22 코드 확인: esl_c_write_attr()가 ATT 콜백의 err(진짜 write 성공
 * 여부, ATT_ERROR_RSP 등)을 완전히 무시하고 SET_FLAG만 했다 — WAIT_FOR_FLAG는
 * "응답이 왔다"만 보장하지 "성공했다"는 보장을 안 한다. 그래서 태그가 ESL_ADDR/
 * 키 write를 전부 거부해도 esl_ap_config_work_fn은 그걸 모르고 configure
 * success를 보고했다(실기로 재현: 태그가 State 0->1도 못 가는데 Nordic은
 * "success"). 마지막 write의 실제 ATT 에러를 여기 저장해 확인 가능하게 한다. */
static uint8_t last_write_chrc_err;

/* 2026-07-22 실기로 확인: GATT write 4개는 ATT 레벨에서 전부 성공(err=0)해도,
 * 태그의 SMP 본딩 절차(Central Identification 등 키 분배)가 아직 안 끝난
 * 시점에 PAST를 보내면 "Pairing failed reason 9"로 태그 쪽 절차가 깨지고
 * 연결이 끊긴다 - 태그 로그에도 State 0->1조차 안 찍힌다. main.c의
 * pairing_complete()(진짜 본딩 완료, SMP 키 분배까지 끝남)가 뜰 때까지
 * esl_ap_config_work_fn이 기다리게 한다. */
ATOMIC_DEFINE(bonding_complete, CONFIG_BT_MAX_CONN);
ATOMIC_DEFINE(discovery_started, CONFIG_BT_MAX_CONN);
CREATE_FLAG(esl_ots_select_flag);
CREATE_FLAG(esl_ots_write_flag);

K_SEM_DEFINE(esl_write_sem, 1, 1);
K_SEM_DEFINE(esl_ecp_write_sem, 1, 1);
K_SEM_DEFINE(esl_read_sem, 0, 1);
K_SEM_DEFINE(esl_sync_buf_sem, 1, 1);

/* Telink 호환 쉘 계층 훅 — 기본은 no-op, esl_client_shell_telink_compat.c가
 * 링크되면 강한 심볼로 덮어써서 Telink 프로토콜 문자열을 대신 출력한다.
 * (esl_client_internal.h 선언 참고) */
__weak void esl_c_telink_compat_on_scanned(const bt_addr_le_t *addr, int8_t rssi)
{
	ARG_UNUSED(addr);
	ARG_UNUSED(rssi);
}

__weak void esl_c_telink_compat_on_discovered(uint8_t conn_idx)
{
	ARG_UNUSED(conn_idx);
}

__weak void esl_c_telink_compat_on_configured(uint8_t conn_idx, uint16_t esl_addr, bool success)
{
	ARG_UNUSED(conn_idx);
	ARG_UNUSED(esl_addr);
	ARG_UNUSED(success);
}

__weak void esl_c_telink_compat_on_pawr_response(uint8_t group_id, uint8_t esl_id,
						 const uint8_t *payload, uint16_t len)
{
	ARG_UNUSED(group_id);
	ARG_UNUSED(esl_id);
	ARG_UNUSED(payload);
	ARG_UNUSED(len);
}

__weak void esl_c_telink_compat_on_ecp_response(uint8_t conn_idx, const uint8_t *command,
						uint16_t len)
{
	ARG_UNUSED(conn_idx);
	ARG_UNUSED(command);
	ARG_UNUSED(len);
}

/** Thread for PAwR **/
#define PAWR_WQ_PRIORITY K_LOWEST_APPLICATION_THREAD_PRIO - 1
#define TELINK_COMPAT_PAWR_SID 0
#define TELINK_COMPAT_SCAN_INTERVAL BT_GAP_MS_TO_SCAN_INTERVAL(100)
static K_THREAD_STACK_DEFINE(pawr_wq_stack_area, KB(4));
struct k_work_q pawr_work_q;

enum {
	ESL_C_INITIALIZED,
	ESL_C_ECP_NOTIF_ENABLED,
	ESL_C_ECP_WRITE_PENDING,
	ESL_C_ECP_READ_PENDING
};

struct esl_ap_pawr_work_info {
	struct k_work_delayable work;
	bool onoff;
} esl_ap_pawr_work;

static struct bt_le_ext_adv *adv_pawr;
static struct bt_le_ext_adv_cb pawr_cbs;
static bool is_pawr_init;
static bool is_pawr_param_set;

static const char telink_compat_ap_name[] = "Telink AP (ESL)";
static const struct bt_data telink_compat_pawr_ad[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, telink_compat_ap_name,
		sizeof(telink_compat_ap_name) - 1),
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_LIMITED | BT_LE_AD_NO_BREDR)),
};

/** Thread for Configuring Tag **/
#define AP_CONFIG_PRIORITY K_LOWEST_APPLICATION_THREAD_PRIO
static K_THREAD_STACK_DEFINE(ap_config_wq_stack_area, KB(4));
struct k_work_q ap_config_work_q;

static struct esl_ap_config_work_info {
	struct k_work_delayable work;
	uint8_t conn_idx;
	bool send_update_complete;
	struct bt_esl_tag_configure_param param;
} esl_ap_config_work;

static struct esl_ap_disc_work_info {
	struct k_work_delayable work;
	uint8_t conn_idx;
} esl_ap_disc_work;

K_MSGQ_DEFINE(kdisc_worker_msgq, sizeof(uint8_t), CONFIG_BT_ESL_PERIPHERAL_MAX, sizeof(uint8_t));

static struct esl_ap_sync_fill_buf_work_info {
	struct k_work work;
	uint8_t group_id;
	struct bt_le_per_adv_data_request info;
	uint64_t callback_ts_us;
} esl_ap_sync_fill_buf_work;

struct esl_ap_resp_event {
	struct bt_le_per_adv_response_info info;
	uint64_t callback_ts_us;
	uint8_t data_len;
	uint8_t data[ESL_ENCRTYPTED_DATA_MAX_LEN];
};

BUILD_ASSERT(CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER >= CONFIG_ESL_NUM_RESPONSE_SLOTS,
	     "PAwR response buffer must cover every advertised response slot");

K_MSGQ_DEFINE(esl_ap_resp_msgq, sizeof(struct esl_ap_resp_event),
	      CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER, sizeof(uint32_t));
static struct k_work esl_ap_resp_fill_buf_work;
static struct k_work esl_ap_resp_diag_work;
static atomic_t esl_ap_resp_invalid_subevent;
static atomic_t esl_ap_resp_invalid_slot;
static atomic_t esl_ap_resp_oversize;
static atomic_t esl_ap_resp_queue_overflow;

/* 1M PHY packet estimate: preamble(1) + access address(4) + LL header(2) +
 * payload + CRC(3), eight microseconds per octet. This is an estimate, not a
 * controller-reported radio-on duration. */
static uint32_t pawr_airtime_estimate_us(uint16_t payload_len)
{
	return ((uint32_t)payload_len + 10U) * 8U;
}

static uint64_t pawr_timestamp_us(void)
{
	return k_cyc_to_us_floor64(k_cycle_get_64());
}

#if defined(CONFIG_BT_ESL_TAG_STORAGE)
static struct esl_tag_load_work_info {
	struct k_work_delayable work;
	const bt_addr_le_t *ble_addr;
	uint8_t conn_idx;
} esl_tag_load_work;
#endif /* CONFIG_BT_ESL_TAG_STORAGE */

static struct esl_list_tag_work_info {
	struct k_work_delayable work;
	uint8_t conn_idx;
} esl_list_tag_work;

#if defined(CONFIG_BT_ESL_AP_AUTO_MODE)
K_SEM_DEFINE(sem_auto_config, 1, 1);
#define MAX_IMAGE_PER_TAG 3
struct image_worker_data {
	uint8_t conn_idx;
	uint8_t img_idx;
	uint8_t tag_img_idx;
};

static struct esl_ots_write_img_work_info {
	struct k_work_delayable work;
} esl_ots_write_img_work;

K_MSGQ_DEFINE(kimage_worker_msgq, sizeof(struct image_worker_data), MAX_IMAGE_PER_TAG,
	      sizeof(uint8_t));
static struct k_thread esl_auto_ap_connect_thread;
static K_THREAD_STACK_DEFINE(esl_auto_ap_connect_thread_stack, KB(4));
#endif /* (CONFIG_BT_ESL_AP_AUTO_MODE) */

#if defined(CONFIG_BT_ESL_LED_INDICATION)
#define BLINK_FREQ_MS	   500
#define INDICATION_LED_NUM 3
static void led_blink_work_handler(struct k_work *work);
struct led_unit_cfg {
	bool blink;
};

static struct led_unit_cfg ind_led[INDICATION_LED_NUM];

K_WORK_DEFINE(led_blink_work, led_blink_work_handler);

/**
 * @brief Submit a k_work on timer expiry.
 */
void led_blink_timer_handler(struct k_timer *dummy)
{
	k_work_submit(&led_blink_work);
}

K_TIMER_DEFINE(led_blink_timer, led_blink_timer_handler, NULL);

/**
 * @brief Periodically invoked by the timer to blink LEDs.
 */
static void led_blink_work_handler(struct k_work *work)
{
	static bool on_phase;

	for (uint8_t i = 0; i < INDICATION_LED_NUM; i++) {
		if (ind_led[i].blink) {
			if (on_phase) {
				dk_set_led(DK_LED1 + i, 1);
			} else {
				dk_set_led(DK_LED1 + i, 0);
			}
		}
	}
	on_phase = !on_phase;
}
#endif /* (CONFIG_BT_ESL_LED_INDICATION) */

struct bt_esl_client *esl_c_obj_l;
static int64_t abs_time_anchor;
static uint8_t ecp_buf[ESL_ECP_COMMAND_MAX_LEN] = {0};

static uint8_t sensor_temp_buf[BT_ATT_MAX_ATTRIBUTE_LEN];
static uint16_t chrc_read_offset;
/* 52840dk uses CONFIG_BT_CTLR_SDC_PERIODIC_ADV_RSP_TX_BUFFER_COUNT */
/* 5340dk has to retrieve CONFIG_BT_CTLR_SDC_PERIODIC_ADV_RSP_TX_BUFFER_COUNT from netcore*/
#ifndef CONFIG_BT_CTLR_SDC_PERIODIC_ADV_RSP_TX_BUFFER_COUNT
#define CONFIG_BT_CTLR_SDC_PERIODIC_ADV_RSP_TX_BUFFER_COUNT 3
#endif
static struct bt_le_per_adv_subevent_data_params
	subevent_data_params[CONFIG_BT_CTLR_SDC_PERIODIC_ADV_RSP_TX_BUFFER_COUNT];
static struct net_buf_simple subevent_bufs[CONFIG_BT_CTLR_SDC_PERIODIC_ADV_RSP_TX_BUFFER_COUNT];
static uint8_t subevent_bufs_data[CONFIG_BT_CTLR_SDC_PERIODIC_ADV_RSP_TX_BUFFER_COUNT]
				 [ESL_ENCRTYPTED_DATA_MAX_LEN];

bt_security_t esl_ap_security_level;
bool esl_c_auto_ap_mode =
	(IS_ENABLED(CONFIG_BT_ESL_AP_AUTO_MODE) && !IS_ENABLED(CONFIG_BT_ESL_AP_PTS));
uint16_t esl_c_tags_per_group =
	COND_CODE_1(CONFIG_BT_ESL_AP_AUTO_MODE, (CONFIG_BT_ESL_AP_AUTO_TAG_PER_GROUP),
		    (CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER));
uint8_t groups_per_button = COND_CODE_1(IS_ENABLED(CONFIG_BT_ESL_AP_AUTO_MODE),
					(CONFIG_BT_ESL_AP_GROUP_PER_BUTTON), (1));
bool esl_c_write_wo_rsp;

/**
 * @brief This function checks if Auto PAST is needed and sends PAST if necessary.
 *
 * @param conn_idx The index of the connection.
 * @return int Returns 0 if PAST is successful, 1 if no PAST is needed, and non-zero if there is an
 * error.
 */
static int esl_c_past_unsynced_tag(uint8_t conn_idx);

int esl_c_push_sync_to_controller(uint8_t group_id, uint8_t count)
{
	int err = 0;
	uint8_t current_subevent;
	uint8_t num_subevents = 0;

	LOG_DBG("subevent %d count %d", group_id, count);
	for (size_t i = 0; i < count; i++) {
		/* Deal with subevent wrap-around*/
		current_subevent = (group_id + i) % CONFIG_ESL_CLIENT_MAX_GROUP;
		LOG_DBG("CURRENT subevent %d STATUS %d sync_buf len %d", current_subevent,
			esl_c_obj_l->sync_buf[current_subevent].status,
			esl_c_obj_l->sync_buf[current_subevent].data_len);

		if (esl_c_obj_l->sync_buf[current_subevent].status != SYNC_READY_TO_PUSH) {
			continue;
		}

		LOG_DBG("group %d status %d ready to push", current_subevent,
			esl_c_obj_l->sync_buf[current_subevent].status);

		subevent_data_params[num_subevents].subevent = current_subevent;
		subevent_data_params[num_subevents].response_slot_start = DEFAULT_RESPONSE_START;
		subevent_data_params[num_subevents].response_slot_count =
			CONFIG_ESL_NUM_RESPONSE_SLOTS;
		net_buf_simple_reset(&subevent_bufs[num_subevents]);
		net_buf_simple_add_mem(&subevent_bufs[num_subevents],
				       esl_c_obj_l->sync_buf[current_subevent].data,
				       esl_c_obj_l->sync_buf[current_subevent].data_len);
		subevent_data_params[num_subevents].data = &subevent_bufs[num_subevents];
		LOG_DBG("push_sync %d group %d subevent data_len %d sync_buf data_len %d\n", i,
			current_subevent, subevent_data_params[num_subevents].data->len,
			esl_c_obj_l->sync_buf[current_subevent].data_len);
		esl_c_obj_l->sync_buf[current_subevent].status = SYNC_PUSHED;
		num_subevents++;
	}

	if (num_subevents > 0) {
		err = bt_le_per_adv_set_subevent_data(adv_pawr, num_subevents,
						      subevent_data_params);
		if (err != 0) {
			LOG_ERR("bt_le_pawr_set_subevent_data failed (err %d)", err);
			for (size_t i = 0; i < num_subevents; i++) {
				esl_c_obj_l->sync_buf[subevent_data_params[i].subevent].status =
					SYNC_READY_TO_PUSH;
			}
		} else {
			for (size_t i = 0; i < num_subevents; i++) {
				struct esl_pawr_frame_record frame;
				uint8_t subevent = subevent_data_params[i].subevent;
				uint16_t payload_len = subevent_data_params[i].data->len;

				printk("#PAWR_TELEM:v=1,event=subevent_set,ts_us=%llu,subevent=%u,"
				       "slot_start=%u,slot_count=%u,len=%u,phy=1M,airtime_est_us=%u\n",
				       pawr_timestamp_us(), subevent,
				       subevent_data_params[i].response_slot_start,
				       subevent_data_params[i].response_slot_count, payload_len,
				       pawr_airtime_estimate_us(payload_len));

				if (esl_pawr_runtime_get_staged(
					    subevent, &frame) == 0) {
					(void)esl_pawr_runtime_mark_on_air(
						frame.request.ap_boot_id,
						frame.request.frame_seq,
						k_uptime_get_32());
					LOG_INF("PAwR frame on air: seq %u group %u",
						frame.request.frame_seq,
						frame.request.group_id);
				}
			}
		}
	}

	if (IS_ENABLED(CONFIG_BT_ESL_LED_INDICATION)) {
		dk_set_led(DK_LED3, 0);
	}

	return err;
}

static void esl_ap_sync_fill_buf_work_fn(struct k_work *work)
{
	struct esl_ap_sync_fill_buf_work_info *sync_buf_work =
		CONTAINER_OF(work, struct esl_ap_sync_fill_buf_work_info, work);

	printk("#PAWR_TELEM:v=1,event=data_request,ts_us=%llu,start=%u,count=%u\n",
	       sync_buf_work->callback_ts_us, sync_buf_work->info.start,
	       sync_buf_work->info.count);

	for (uint8_t i = 0; i < sync_buf_work->info.count; i++) {
		uint8_t subevent =
			(sync_buf_work->info.start + i) % CONFIG_ESL_CLIENT_MAX_GROUP;
		struct esl_pawr_frame_record frame;

		if (esl_pawr_runtime_take_ready(subevent, k_uptime_get_32(), &frame) != 0) {
			continue;
		}
		if (esl_c_push_sync_buf(frame.request.plaintext,
					frame.request.plaintext_len,
					frame.request.group_id) != 0) {
			(void)esl_pawr_runtime_return_ready(frame.request.ap_boot_id,
							   frame.request.frame_seq);
		} else {
			LOG_INF("PAwR frame staged: seq %u group %u",
				frame.request.frame_seq, frame.request.group_id);
		}
	}
	(void)esl_c_push_sync_to_controller(sync_buf_work->info.start, sync_buf_work->info.count);
}

static void esl_ap_resp_fill_buf_work_fn(struct k_work *work)
{
	struct esl_ap_resp_event event;

	ARG_UNUSED(work);

	while (k_msgq_get(&esl_ap_resp_msgq, &event, K_NO_WAIT) == 0) {
		uint8_t group_id = event.info.subevent;
		uint8_t response_slot = event.info.response_slot;
		struct net_buf_simple buf;
		char decrypted_data[ESL_ENCRTYPTED_DATA_MAX_LEN];
		size_t esl_payload_len;
		int err;

		printk("#PAWR_TELEM:v=1,event=response,ts_us=%llu,subevent=%u,slot=%u,"
		       "tx_status=%u,rssi=%d,tx_power=%d,len=%u,phy=1M,airtime_est_us=%u\n",
		       event.callback_ts_us, group_id, response_slot, event.info.tx_status,
		       event.info.rssi, event.info.tx_power, event.data_len,
		       pawr_airtime_estimate_us(event.data_len));

		memcpy(esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].data,
		       event.data, event.data_len);
		esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].rsp_len =
			event.data_len;

		LOG_INF("group_id %d slot %d buf len %d", group_id, response_slot,
			esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].rsp_len);
		esl_c_obj_l->sync_buf[group_id].status = SYNC_RESP_FULL;
		esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].rsp_slot =
			response_slot;
		net_buf_simple_init_with_data(
			&buf, esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].data,
			esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].rsp_len);

		/* Check packet rational here to reduce time in pawr recv callback */
		if ((esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].rsp_len !=
		     (esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].data[0] + 1)) ||
		    esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].data[1] !=
			    BT_DATA_ENCRYPTED_AD_DATA) {
			LOG_ERR("PAWR response packet is not legit EAD AD data");
			continue;
		}

		esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].status =
			SYNC_RESP_FULL;

		esl_payload_len = BT_EAD_DECRYPTED_PAYLOAD_SIZE(buf.len) - AD_HEADER_LEN;
		net_buf_simple_pull(&buf, AD_HEADER_LEN);
		err = bt_ead_decrypt(
			esl_c_obj_l->sync_buf[group_id]
				.rsp_buffer[response_slot]
				.rsp_key.key.session_key,
			esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].rsp_key.key.iv,
			buf.data, buf.len, decrypted_data);

		if (err == 0) {
			struct esl_pawr_frame_record frame;
			bool frame_complete;

			/* Copy decrypted plaintext to response buffer */
			memcpy(esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].data,
			       decrypted_data, esl_payload_len);
			esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].rsp_len =
				esl_payload_len;

			/* Telink 호환 콘솔에는 이 원본 진단 출력을 안 내보낸다. */
			LOG_DBG("#RESPONSE:%03d #SLOT:%d", group_id,
				esl_c_obj_l->sync_buf[group_id]
					.rsp_buffer[response_slot]
					.rsp_slot);
			LOG_HEXDUMP_DBG(
				esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].data,
				esl_c_obj_l->sync_buf[group_id].rsp_buffer[response_slot].rsp_len,
				"response data");

			esl_c_telink_compat_on_pawr_response(
				group_id,
				esl_c_obj_l->sync_buf[group_id]
					.rsp_buffer[response_slot]
					.expect_esl_addr,
				(const uint8_t *)decrypted_data, (uint16_t)esl_payload_len);

			if (esl_pawr_runtime_record_response(group_id, response_slot,
							    k_uptime_get_32(), &frame,
							    &frame_complete) == 0 &&
			    frame_complete) {
				LOG_INF("PAwR frame complete: seq %u group %u",
					frame.request.frame_seq, frame.request.group_id);
				esl_c_obj_l->sync_buf[group_id].status = SYNC_EMPTY;
			}
		} else {
			LOG_WRN("Decrypt EAD (err %d)", err);
		}

	}
}

static void esl_ap_resp_diag_work_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	atomic_val_t invalid_subevent = atomic_get(&esl_ap_resp_invalid_subevent);
	atomic_val_t invalid_slot = atomic_get(&esl_ap_resp_invalid_slot);
	atomic_val_t oversize = atomic_get(&esl_ap_resp_oversize);
	atomic_val_t queue_overflow = atomic_get(&esl_ap_resp_queue_overflow);

	if (invalid_subevent || invalid_slot || oversize || queue_overflow) {
		LOG_ERR("PAwR response drop totals: subevent %ld slot %ld oversize %ld queue %ld",
			(long)invalid_subevent, (long)invalid_slot, (long)oversize,
			(long)queue_overflow);
	}
}
/* OTS client related start */
static struct bt_ots_client_cb otc_cb;
void on_obj_selected(struct bt_ots_client *ots_inst, struct bt_conn *conn, int err);

void on_obj_metadata_read(struct bt_ots_client *ots_inst, struct bt_conn *conn, int err,
			  uint8_t metadata_read);

void on_obj_data_written(struct bt_ots_client *ots_inst, struct bt_conn *conn, uint32_t len);
static int otc_handles_assign(struct bt_gatt_dm *dm, struct bt_esl_client *esl_c, uint8_t conn_idx);

void on_obj_selected(struct bt_ots_client *ots_inst, struct bt_conn *conn, int err)
{
	LOG_INF("Current object selected conn_idx %d", bt_conn_index(conn));
	if (err == BT_GATT_OTS_OLCP_RES_OUT_OF_BONDS) {
		char id_str[BT_OTS_OBJ_ID_STR_LEN];

		bt_ots_obj_id_to_str(ots_inst->cur_object.id, id_str, sizeof(id_str));

		LOG_ERR("BT_GATT_OTS_OLCP_RES_OUT_OF_BONDS %d %s", err, id_str);
	}
	err = bt_ots_client_read_object_metadata(ots_inst, conn, BT_OTS_METADATA_REQ_ALL);
	LOG_DBG("bt_ots_client_read_object_metadata (err %d)", err);
}

void on_obj_metadata_read(struct bt_ots_client *ots_inst, struct bt_conn *conn, int err,
			  uint8_t metadata_read)
{
	LOG_INF("Object's meta data: conn_idx %d", bt_conn_index(conn));

	bt_ots_metadata_display(&ots_inst->cur_object, 1);
	SET_FLAG(esl_ots_select_flag);
}

void on_obj_data_written(struct bt_ots_client *ots_inst, struct bt_conn *conn, uint32_t len)
{
	uint8_t conn_idx = bt_conn_index(conn);
	uint64_t tag_img_idx = (esl_c_obj_l->gatt[conn_idx].otc.cur_object.id - BT_OTS_OBJ_ID_MIN);

	LOG_DBG("Object 0x%16llx written", esl_c_obj_l->gatt[conn_idx].otc.cur_object.id);
	LOG_DBG("#OTS_WRITTEN:1,%02d,%d,%d,0x%08x", conn_idx, (uint8_t)tag_img_idx, len,
		esl_c_obj_l->gatt[conn_idx].last_image_crc);
	SET_FLAG(esl_ots_write_flag);
}

void obj_checksum_calculated(struct bt_ots_client *ots_inst, struct bt_conn *conn, int err,
			     uint32_t crc)
{
	uint8_t conn_idx = bt_conn_index(conn);

	LOG_DBG("Object checksum OACP result (%d) crc 0x%08x last crc 0x%08x\n", err, crc,
		esl_c_obj_l->gatt[conn_idx].last_image_crc);
	if (crc != esl_c_obj_l->gatt[conn_idx].last_image_crc) {
		LOG_ERR("Last transferred image not valid\n");
		printk("Last transferred image not valid\n");
	} else {
		LOG_DBG("Last transferred image is valid\n");
		printk("Last transferred image is valid\n");
	}
}

static void bt_otc_init(void)
{
	otc_cb.obj_selected = on_obj_selected;
	otc_cb.obj_metadata_read = on_obj_metadata_read;
	otc_cb.obj_data_written = on_obj_data_written;
	otc_cb.obj_checksum_calculated = obj_checksum_calculated;
	LOG_DBG("Current object selected callback: %p", otc_cb.obj_selected);
	LOG_DBG("Content callback: %p", otc_cb.obj_data_read);
	LOG_DBG("Metadata callback: %p", otc_cb.obj_metadata_read);
	for (uint8_t idx = 0; idx < CONFIG_BT_ESL_PERIPHERAL_MAX; idx++) {
		esl_c_obj_l->gatt[idx].otc.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
		esl_c_obj_l->gatt[idx].otc.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
		esl_c_obj_l->gatt[idx].otc.cb = &otc_cb;
	}
}

void esl_c_obj_write(uint8_t conn_idx, uint8_t tag_img_idx, uint16_t img_idx)
{
	char fname[CONFIG_MCUMGR_GRP_FS_PATH_LEN];

	snprintk(fname, sizeof(fname), OBJECT_NAME_TEMPLETE, img_idx);
	(void)esl_c_obj_write_by_name(conn_idx, tag_img_idx, fname);
}

int esl_c_obj_write_by_name(uint8_t conn_idx, uint8_t tag_img_idx, uint8_t *img_name)
{
	int err;
	size_t size;
	uint64_t obj_id = BT_OTS_OBJ_ID_MIN + tag_img_idx;
	char id_str[BT_OTS_OBJ_ID_STR_LEN];
	char fname[CONFIG_MCUMGR_GRP_FS_PATH_LEN];

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return -EINVAL;
	}

	bt_ots_obj_id_to_str(obj_id, id_str, sizeof(id_str));
	UNSET_FLAG(esl_ots_select_flag);
	err = bt_ots_client_select_id(&esl_c_obj_l->gatt[conn_idx].otc, esl_c_obj_l->conn[conn_idx],
				      obj_id);
	if (err) {
		LOG_ERR("OTS client select %s failed %d\n", id_str, err);
		printk("#OTS_WRITE:0,%02x,Tag Img IDX out of range", tag_img_idx);
		return -ENOENT;
	}

	WAIT_FOR_FLAG(esl_ots_select_flag);
	if (IS_ENABLED(CONFIG_BT_ESL_AP_PTS) && strcmp(img_name, "PTS") == 0) {
		/* generate random content for PTS */
		size = 100;
		(void)bt_rand(esl_c_obj_l->img_obj_buf, size);
	} else {
		/* Read image from storage */
		snprintk(fname, sizeof(fname), "%s/%s", MNT_POINT, img_name);
		size = esl_c_obj_l->cb.ap_read_img_size_from_storage(fname);
		memset(esl_c_obj_l->img_obj_buf, 0, size);
		err = esl_c_obj_l->cb.ap_read_img_from_storage(fname, esl_c_obj_l->img_obj_buf,
							       &size);
		if (err) {
			LOG_ERR("Image %s not exists\n", img_name);
			printk("OTS_WRITE:0,%s,No Image\n", img_name);
			return -ENXIO;
		}
	}

	esl_c_obj_l->gatt[conn_idx].last_image_crc = crc32_ieee(esl_c_obj_l->img_obj_buf, size);
	UNSET_FLAG(esl_ots_write_flag);
	LOG_INF("conn_idx %d curr_obj alloc %d", conn_idx,
		esl_c_obj_l->gatt[conn_idx].otc.cur_object.size.alloc);
	err = bt_ots_client_write_object_data(&esl_c_obj_l->gatt[conn_idx].otc,
					      esl_c_obj_l->conn[conn_idx], esl_c_obj_l->img_obj_buf,
					      size, 0, BT_OTS_OACP_WRITE_OP_MODE_TRUNCATE);
	if (err) {
		LOG_ERR("bt_ots_client_write_object_data (err %d)", err);
		printk("Write Image (err %d)\n", err);
		/* Release wait flag after error */
		SET_FLAG(esl_ots_write_flag);

	} else {
		printk("#OTS_WRITE:1,%d,%d,%s\n", conn_idx, tag_img_idx, img_name);
	}

	return err;
}

/** Telink 호환: 파일시스템 대신 시리얼로 들어온 바이트를 곧장 OTS로 전송.
 * esl_c_obj_write_by_name()과 select/write 파이프라인은 같고 "이미지를 어디서
 * 읽어오는가"만 다르다(파일 -> 호출자가 넘긴 버퍼). */
int esl_c_obj_write_from_buf(uint8_t conn_idx, uint8_t tag_img_idx, const uint8_t *data, size_t len)
{
	int err;
	uint64_t obj_id = BT_OTS_OBJ_ID_MIN + tag_img_idx;
	char id_str[BT_OTS_OBJ_ID_STR_LEN];

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return -EINVAL;
	}
	if (len > CONFIG_ESL_IMAGE_FILE_SIZE) {
		LOG_ERR("image len %zu exceeds buffer %d", len, CONFIG_ESL_IMAGE_FILE_SIZE);
		return -ENOMEM;
	}

	bt_ots_obj_id_to_str(obj_id, id_str, sizeof(id_str));
	UNSET_FLAG(esl_ots_select_flag);
	err = bt_ots_client_select_id(&esl_c_obj_l->gatt[conn_idx].otc, esl_c_obj_l->conn[conn_idx],
				      obj_id);
	if (err) {
		LOG_ERR("OTS client select %s failed %d", id_str, err);
		return -ENOENT;
	}

	WAIT_FOR_FLAG(esl_ots_select_flag);
	memcpy(esl_c_obj_l->img_obj_buf, data, len);
	esl_c_obj_l->gatt[conn_idx].last_image_crc = crc32_ieee(esl_c_obj_l->img_obj_buf, len);
	UNSET_FLAG(esl_ots_write_flag);
	err = bt_ots_client_write_object_data(&esl_c_obj_l->gatt[conn_idx].otc,
					      esl_c_obj_l->conn[conn_idx], esl_c_obj_l->img_obj_buf,
					      len, 0, BT_OTS_OACP_WRITE_OP_MODE_TRUNCATE);
	if (err) {
		LOG_ERR("bt_ots_client_write_object_data (err %d)", err);
		SET_FLAG(esl_ots_write_flag);
	} else {
		/* Telink는 ots_chan_send가 들어올 때마다 그 즉시 실제로 무선 전송한다
		 * (blc_otsc_writeToObjectTransferChannel, app_ap.c:1472-1495) — GUI가
		 * 마지막 청크를 보낸 시점엔 이미 데이터가 다 나가 있는 셈이라, 곧바로
		 * ots_chan_close를 불러도 안전하다. Nordic은 bt_ots_client_write_object_data()
		 * 를 한 번에 호출하고 즉시 리턴하므로, 호출자(cmd_telink_ots_chan_send)가
		 * "OTS object transfer data sent"를 GUI에 보내는 시점에 실제 전송은
		 * 아직 안 끝났을 수 있다 — on_obj_data_written()이 SET하는 이 플래그를
		 * 여기서 기다려 "함수가 반환됐다 = 실제로 다 전송됐다"를 보장한다. */
		WAIT_FOR_FLAG(esl_ots_write_flag);
		LOG_DBG("#OTS_WRITE:1,%d,%d,<buf>", conn_idx, tag_img_idx);
	}

	return err;
}
/* OTS client related end*/

static void lookup_bond_peer(const struct bt_bond_info *info, void *user_data)
{
	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(&info->addr, addr, sizeof(addr));
	printk("\nBonded TAG\t\t%s", addr);
}

struct bond_lookup_ctx {
	const bt_addr_le_t *peer;
	bool found;
};

static void lookup_matching_bond(const struct bt_bond_info *info, void *user_data)
{
	struct bond_lookup_ctx *ctx = user_data;

	if (bt_addr_le_eq(&info->addr, ctx->peer)) {
		ctx->found = true;
	}
}

static bool peer_is_bonded(const bt_addr_le_t *peer)
{
	struct bond_lookup_ctx ctx = {
		.peer = peer,
	};

	bt_foreach_bond(BT_ID_DEFAULT, lookup_matching_bond, &ctx);
	return ctx.found;
}

void bt_esl_c_bond_dump(void *user_data)
{
	bt_foreach_bond(BT_ID_DEFAULT, lookup_bond_peer, user_data);
}

/* Service Discovery related start */
enum discovery_state {
	DISCOVERY_STATE_START,
	DISCOVERY_STATE_ESL,
	DISCOVERY_STATE_OTS,
	DISCOVERY_STATE_DIS,

	DISCOVERY_STATE_COUNT,
};
static enum discovery_state disc_state;
static void esl_gatt_discover(struct bt_conn *conn);
static void ots_gatt_discover(struct bt_conn *conn);
static void dis_gatt_discover(struct bt_conn *conn);
/* Demo Auto AP mode related start */
#if defined(CONFIG_BT_ESL_AP_AUTO_MODE)
static void esl_auto_ap_connect_work_fn(void *p1, void *p2, void *p3)
{
	bt_addr_le_t addr;
	int ret;
	struct tag_addr_node *cur = NULL, *next = NULL;

	while (true) {
		if (esl_c_auto_ap_mode == false) {
			k_msleep(1000);
			continue;
		}

		if (sys_slist_peek_head(&esl_c_obj_l->scanned_tag_addr_list) == NULL) {
			k_msleep(CONFIG_ESL_SUBEVENT_INTERVAL);
			continue;
		}

		SYS_SLIST_FOR_EACH_CONTAINER_SAFE(&esl_c_obj_l->scanned_tag_addr_list, cur, next,
						  node) {
			if (cur && !cur->connected) {
				bt_addr_le_copy(&addr, &cur->addr);
				if (!atomic_test_and_set_bit(&esl_c_obj_l->acl_state,
							     ESL_C_CONNECTING)) {
					ret = esl_c_connect(&addr, ESL_ADDR_BROADCAST);
					if (ret) {
						atomic_clear_bit(&esl_c_obj_l->acl_state,
								 ESL_C_CONNECTING);
					}
				}

				k_sem_take(&sem_auto_config, K_SECONDS(60));
			} else {
				continue;
			}
		}
	}
}

static void esl_ots_write_img_work_fn(struct k_work *work)
{
	int ret;
	uint32_t msg_left;
	struct image_worker_data qk_data;

	ret = k_msgq_get(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
	if (ret) {
		LOG_WRN("No more image need to be transferred");
		goto past;
	}

	esl_c_obj_write(qk_data.conn_idx, qk_data.tag_img_idx, qk_data.img_idx);
	WAIT_FOR_FLAG(esl_ots_write_flag);

	msg_left = k_msgq_num_used_get(&kimage_worker_msgq);
	if (msg_left) {
		LOG_INF("Continue to send images");
		k_work_reschedule_for_queue(&ap_config_work_q, &esl_ots_write_img_work.work,
					    K_NO_WAIT);
		return;
	}
past:
	LOG_INF("Finish to send images. Let's PAST.");
	ret = esl_c_past(0);
	if (ret) {
		LOG_ERR("Send PAST %02d (ret %d)", qk_data.conn_idx, ret);
	}
}

static void esl_c_auto_configuring_tag(uint8_t conn_idx)
{
	int ret;
	struct image_worker_data qk_data;

	/**
	 * 0x5479 = Display simulated by LED
	 * 0x5480 = Minew, 128x296 3 colors
	 * 0x5481 = papyr, 200x200 2 colors
	 * 0x5482 = 52833, waveshare gdeh0213b72 250x122 2 colors
	 * 0x5483 = 52833, waveshare HINK-E0213A20-A2 104x212 3 colors
	 * 0x5484 = 21540, Lite LED simulated display
	 * 0x5485 = 52833, Power profiler
	 * 0x5486 = 52832dk, LED simulated display
	 * 0x5487 = thingy52, LED simulated display
	 * 0x5488 = 52833, waveshare gdew042t2 400x300 4 grayscale
	 * 0x5489 = 52840 dongle, LED simulated display
	 * 0x548A = 52832dk, waveshare gdeh0213b72 250x122 2 colors
	 * 0x548B = 54L15, LED simulated display
	 * 0x548C = 54L15, waveshare gdeh0213b72 250x122 2 colors
	 * ...
	 **/

	LOG_INF("Auto configuring ESL_ADDR 0x%04x", esl_c_obj_l->esl_addr_start);

	bt_esl_configure(conn_idx, esl_c_obj_l->esl_addr_start);

	qk_data.conn_idx = conn_idx;
	/* Send different image based on pnp_pid */
	switch (esl_c_obj_l->gatt[conn_idx].esl_device.dis_pnp_id.pnp_pid) {
	case 0x5479:
		LOG_INF("Display Tag Simulated Display");
		LOG_INF("No image");

		break;
	case 0x5480:
		/* Minew use image 4,5,6 */
		LOG_INF("Minew");
		LOG_INF("image 4");
		qk_data.tag_img_idx = 0;
		qk_data.img_idx = 4;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		LOG_INF("image 5");
		qk_data.tag_img_idx = 1;
		qk_data.img_idx = 5;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		LOG_INF("image 6");
		qk_data.tag_img_idx = 2;
		qk_data.img_idx = 6;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		break;
	case 0x5481:
		/* Papyr use image 2,3 */
		LOG_INF("papyr");
		LOG_INF("image 2");
		qk_data.tag_img_idx = 0;
		qk_data.img_idx = 2;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		LOG_INF("image 3");
		qk_data.tag_img_idx = 1;
		qk_data.img_idx = 3;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		break;

	case 0x5482:
		/* Waveshare 2.13" use image 0,1 */
		LOG_INF("52DK+Waveshare");
		LOG_INF("image 0");
		qk_data.tag_img_idx = 0;
		qk_data.img_idx = 0;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		LOG_INF("image 1");
		qk_data.tag_img_idx = 1;
		qk_data.img_idx = 1;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		break;
	case 0x5483:
		/* Waveshare 2.13"b 3 colors use image 7,8 */
		LOG_INF("52DK+Waveshare 2.13 RBW 3 colors");
		LOG_INF("image 7");
		qk_data.tag_img_idx = 0;
		qk_data.img_idx = 7;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		LOG_INF("image 8");
		qk_data.tag_img_idx = 1;
		qk_data.img_idx = 8;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		break;
	case 0x5484:
		/* LED display use image 0 */
		LOG_INF("Lite tag Simulated Dieplay");
		LOG_INF("No image");

		break;
	case 0x5485:
		/* Power profiler display use image 0 */
		LOG_INF("Power Profiler");
		LOG_INF("image 0");
		qk_data.tag_img_idx = 0;
		qk_data.img_idx = 0;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		LOG_INF("image 1");
		qk_data.tag_img_idx = 1;
		qk_data.img_idx = 1;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		break;
	case 0x5486:
		/* Thin Simulate no display, but uses image 0 to test OTS */
		LOG_INF("Thin tag on nRF52DK");
		LOG_INF("Image 0");
 		qk_data.tag_img_idx = 0;
 		qk_data.img_idx = 0;
 		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		break;
	case 0x5487:
		/* Thiny52 use image 0 */
		LOG_INF("Thingy tag on nRF52DK");
		LOG_INF("No image");

		break;
	case 0x5488:
		LOG_INF("52DK+Waveshare 4.2 inches");
		LOG_INF("image 9");
		qk_data.tag_img_idx = 0;
		qk_data.img_idx = 9;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		LOG_INF("image A");
		qk_data.tag_img_idx = 1;
		qk_data.img_idx = 0xA;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		break;
	case 0x5489:
		/* Thiny52 no image */
		LOG_INF("52840 dongle tag");
		LOG_INF("No image");

		break;
	case 0x548A:
		/* Thin 2in13 use image 0 and 1 */
		LOG_INF("Thin tag with 2.13 inches on nRF52DK");
		LOG_INF("image 0");
		qk_data.tag_img_idx = 0;
		qk_data.img_idx = 0;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		LOG_INF("image 1");
		qk_data.tag_img_idx = 1;
		qk_data.img_idx = 1;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		break;
	case 0x548B:
		/* 54L15 Simulate no display no image */
		LOG_INF("54L tag on nRF54L15DK");
		LOG_INF("No image");

		break;
	case 0x548C:
		/* 54L15 2.13" EPD uses image 0 and 1 */
		LOG_INF("54L tag with 2.13 EPD on nRF54L15DK");
		qk_data.tag_img_idx = 0;
		qk_data.img_idx = 0;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		qk_data.tag_img_idx = 1;
		qk_data.img_idx = 1;
		ret = k_msgq_put(&kimage_worker_msgq, &qk_data, K_NO_WAIT);
		if (ret) {
			LOG_ERR("No space in the queue for qk_data");
		}

		break;
	default:
		LOG_WRN("Not predefied tag, should manually configuring");
		break;
	}

	k_work_reschedule_for_queue(&ap_config_work_q, &esl_ots_write_img_work.work, K_NO_WAIT);

	/** Tag number in group should be AP ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER if demo decrypt
	 *on-the-fly or number greater than ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER if demo large amount
	 *of tag controlling.
	 **/
	if (LOW_BYTE(++esl_c_obj_l->esl_addr_start) >=
	    CONFIG_ESL_CLIENT_DEFAULT_ESL_ID + esl_c_tags_per_group) {
		esl_c_obj_l->esl_addr_start =
			(((GROUPID_BYTE(esl_c_obj_l->esl_addr_start) + 1) & 0x7f) << 8 |
			 (CONFIG_ESL_CLIENT_DEFAULT_ESL_ID & 0xff));
		LOG_INF("exceed esl_c_tags_per_group %d , change to next group %d",
			esl_c_tags_per_group, GROUPID_BYTE(esl_c_obj_l->esl_addr_start));
	}
}

#endif /* (CONFIG_BT_ESL_AP_AUTO_MODE) */
/* Demo Auto AP mode related end */

static void esl_ap_disc_work_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct esl_ap_disc_work_info *disc_work =
		CONTAINER_OF(dwork, struct esl_ap_disc_work_info, work);
	/** uint8_t conn_idx;
	 *  int ret;
	 **/

	BUILD_ASSERT((DISCOVERY_STATE_DIS + 1) == DISCOVERY_STATE_COUNT,
		     "DIS must be discovered last - after device is verified");
	LOG_INF("Conn_idx:0x%02X disc_state %d", disc_work->conn_idx, disc_state);
	disc_state++;

	switch (disc_state) {
	case DISCOVERY_STATE_ESL:
		/** Remove conn_idx in queue
		 * ret = k_msgq_get(&kdisc_worker_msgq, &conn_idx, K_NO_WAIT);
		 *  disc_work->conn_idx = conn_idx;
		 **/

		esl_gatt_discover(esl_c_obj_l->conn[disc_work->conn_idx]);
		break;
	case DISCOVERY_STATE_OTS:
		ots_gatt_discover(esl_c_obj_l->conn[disc_work->conn_idx]);
		break;

	case DISCOVERY_STATE_DIS:
		dis_gatt_discover(esl_c_obj_l->conn[disc_work->conn_idx]);
		break;
	case DISCOVERY_STATE_COUNT:
		/* Wait PNPID read finished*/
		k_sem_take(&esl_read_sem, K_SECONDS(10));
		LOG_DBG("#DISCOVERY: 1,0x%02x", disc_work->conn_idx);
		esl_c_telink_compat_on_discovered(disc_work->conn_idx);
		if (IS_ENABLED(CONFIG_BT_ESL_AP_AUTO_PAST_TAG)) {
			if (esl_c_past_unsynced_tag(disc_work->conn_idx) == 0) {
				LOG_INF("Auto PAST succeeded");
				return;
			}
		}

		disc_state = DISCOVERY_STATE_START;

#if defined(CONFIG_BT_ESL_AP_AUTO_MODE)
		if (esl_c_auto_ap_mode &&
		    esl_c_obj_l->gatt[disc_work->conn_idx].esl_device.connect_from ==
			    ACL_FROM_SCAN) {
			esl_c_auto_configuring_tag(disc_work->conn_idx);
		}
#endif
		break;
	case DISCOVERY_STATE_START:
	default:
		__ASSERT(false, "disc_state is out of range %d", disc_state);
	}
}

static void esl_discovery_complete(struct bt_gatt_dm *dm, void *context)
{
	uint8_t conn_idx;
	struct bt_esl_client *esl_c = context;
	struct bt_conn *conn = bt_gatt_dm_conn_get(dm);

	LOG_INF("ESL Service discovery completed");
	bt_gatt_dm_data_print(dm);
	/* see if Tag has already in our stored tag */
	conn_idx = ble_addr_to_conn_idx(bt_conn_get_dst(conn));
	LOG_DBG("ble_addr_to_conn_idx %d", conn_idx);

	bt_esl_handles_assign(dm, esl_c, conn_idx);
	bt_esl_c_subscribe_receive(esl_c, conn_idx);

	bt_gatt_dm_data_release(dm);
	esl_ap_disc_work.conn_idx = bt_conn_index(conn);
	k_work_reschedule_for_queue(&ap_config_work_q, &esl_ap_disc_work.work, K_NO_WAIT);
}

static void ots_discovery_complete(struct bt_gatt_dm *dm, void *context)
{
	int err;
	uint8_t conn_idx;
	struct bt_esl_client *esl_c = context;
	struct bt_conn *conn = bt_gatt_dm_conn_get(dm);

	LOG_INF("OTS Service discovery completed");
	bt_gatt_dm_data_print(dm);
	/* see if dst addr has already in our stored tag */
	conn_idx = bt_conn_index(conn);

	LOG_DBG("%s conn_idx %d", __func__, conn_idx);
	err = otc_handles_assign(dm, esl_c, conn_idx);

	bt_gatt_dm_data_release(dm);
	esl_ap_disc_work.conn_idx = bt_conn_index(conn);
	k_work_reschedule_for_queue(&ap_config_work_q, &esl_ap_disc_work.work, K_NO_WAIT);
}

#define VID_POS_IN_PNP_ID sizeof(uint8_t)
#define PID_POS_IN_PNP_ID (VID_POS_IN_PNP_ID + sizeof(uint16_t))

static uint8_t dis_read_attr(struct bt_conn *conn, uint8_t err, struct bt_gatt_read_params *params,
			     const void *data, uint16_t length)
{
	const uint8_t *data_ptr = data;
	uint8_t conn_idx = bt_conn_index(conn);

	if (data != NULL) {
		esl_c_obj_l->gatt[conn_idx].esl_device.dis_pnp_id.pnp_vid =
			sys_get_le16(&data_ptr[VID_POS_IN_PNP_ID]);
		esl_c_obj_l->gatt[conn_idx].esl_device.dis_pnp_id.pnp_pid =
			sys_get_le16(&data_ptr[PID_POS_IN_PNP_ID]);
		LOG_INF("DIS PNPID:VID: 0x%04x PID: 0x%04x",
			sys_get_le16(&data_ptr[VID_POS_IN_PNP_ID]),
			sys_get_le16(&data_ptr[PID_POS_IN_PNP_ID]));
		k_sem_give(&esl_read_sem);
		return BT_GATT_ITER_CONTINUE;
	}

	return BT_GATT_ITER_STOP;
}

static void dis_discovery_complete(struct bt_gatt_dm *dm, void *context)
{
	int err;
	uint8_t conn_idx;
	struct bt_conn *conn = bt_gatt_dm_conn_get(dm);
	const struct bt_gatt_dm_attr *attr;

	LOG_INF("DIS Service discovery completed");
	bt_gatt_dm_data_print(dm);
	conn_idx = bt_conn_index(conn);
	LOG_DBG("bt_conn_index %d", conn_idx);
	attr = bt_gatt_dm_char_by_uuid(dm, BT_UUID_DIS_PNP_ID);
	if (!attr) {
		LOG_WRN("DIS_PNP_ID Characteristic not found");
	}

	static struct bt_gatt_read_params rp = {
		.func = dis_read_attr,
		.handle_count = 1,
		.single.offset = 0,
	};

	esl_c_obj_l->gatt[conn_idx].gatt_handles.handles[HANDLE_DIS_PNPID] = attr->handle + 1;
	rp.single.handle = attr->handle + 1;

	/* Need to know PNPID before auto configuring */
	err = bt_gatt_read(conn, &rp);
	if (err != 0) {
		LOG_ERR("DIS PNP ID GATT read problem (err:%d)", err);
	}

	bt_gatt_dm_data_release(dm);
	esl_ap_disc_work.conn_idx = conn_idx;
	k_work_reschedule_for_queue(&ap_config_work_q, &esl_ap_disc_work.work, K_NO_WAIT);
}

static void discovery_service_not_found(struct bt_conn *conn, void *context)
{
	/* Except ESL service, every service is optional */
	if (disc_state == DISCOVERY_STATE_ESL) {
		LOG_ERR("Service ESL not found. Disconnect");
		peer_disconnect(conn);
	} else {
		LOG_INF("Service (%d) not found", disc_state);
		esl_ap_disc_work.conn_idx = bt_conn_index(conn);
		k_work_reschedule_for_queue(&ap_config_work_q, &esl_ap_disc_work.work, K_NO_WAIT);
	}
}

static void discovery_error(struct bt_conn *conn, int err, void *context)
{
	LOG_ERR("Error while discovering %d service GATT database: (%d)", disc_state, err);
}

static struct bt_gatt_dm_cb esl_discovery_cb = {
	.completed = esl_discovery_complete,
	.service_not_found = discovery_service_not_found,
	.error_found = discovery_error,
};

static struct bt_gatt_dm_cb ots_discovery_cb = {
	.completed = ots_discovery_complete,
	.service_not_found = discovery_service_not_found,
	.error_found = discovery_error,
};

struct bt_gatt_dm_cb dis_discovery_cb = {
	.completed = dis_discovery_complete,
	.service_not_found = discovery_service_not_found,
	.error_found = discovery_error,
};

static void esl_gatt_discover(struct bt_conn *conn)
{
	int err;

	err = bt_gatt_dm_start(conn, BT_UUID_ESL_SERVICE, &esl_discovery_cb, esl_c_obj_l);
	if (err != 0) {
		LOG_ERR("could not start the esl discovery procedure, conn_idx %d, error "
			"code: %d",
			bt_conn_index(conn), err);
	}
}

static void ots_gatt_discover(struct bt_conn *conn)
{
	int err;

	err = bt_gatt_dm_start(conn, BT_UUID_OTS, &ots_discovery_cb, esl_c_obj_l);
	if (err != 0) {
		LOG_ERR("could not start the OTS discovery procedure, conn_idx %d error "
			"code: %d",
			bt_conn_index(conn), err);
	}
}
static void dis_gatt_discover(struct bt_conn *conn)
{
	int err;

	err = bt_gatt_dm_start(conn, BT_UUID_DIS, &dis_discovery_cb, esl_c_obj_l);
	if (err != 0) {
		LOG_ERR("could not start the DIS discovery procedure, conn_idx %d error "
			"code: %d",
			bt_conn_index(conn), err);
	}
}

static void discovery_work_init(void)
{
	k_work_init_delayable(&esl_ap_disc_work.work, esl_ap_disc_work_fn);
	disc_state = DISCOVERY_STATE_START;
}

void esl_discovery_start(uint8_t conn_idx)
{
	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return;
	}

	disc_state = DISCOVERY_STATE_START;
	esl_ap_disc_work.conn_idx = conn_idx;
	k_work_schedule(&esl_ap_disc_work.work, K_NO_WAIT);
}

/* Service Discovery end */
static void exchange_func(struct bt_conn *conn, uint8_t err, struct bt_gatt_exchange_params *params)
{
	if (err != 0) {
		LOG_WRN("MTU exchange failed (err %" PRIu8 ")", err);
	} else {
		LOG_DBG("ATT MTU %d ", bt_gatt_get_mtu(conn));
	}

	esl_discovery_start(bt_conn_index(conn));
}

static void start_mtu_and_discovery(struct bt_conn *conn)
{
	static struct bt_gatt_exchange_params exchange_params[CONFIG_BT_MAX_CONN];
	uint8_t conn_idx = bt_conn_index(conn);
	int err;

	if (atomic_test_and_set_bit(discovery_started, conn_idx)) {
		return;
	}

	exchange_params[conn_idx].func = exchange_func;
	err = bt_gatt_exchange_mtu(conn, &exchange_params[conn_idx]);
	if (err != 0) {
		atomic_clear_bit(discovery_started, conn_idx);
		LOG_WRN("MTU exchange failed (err %d)", err);
	}
}

static void scan_filter_no_match(struct bt_scan_device_info *device_info, bool connectable)
{
	int err;
	struct bt_conn *conn;
	char addr[BT_ADDR_LE_STR_LEN];

	if (device_info->recv_info->adv_type == BT_GAP_ADV_TYPE_ADV_DIRECT_IND) {
		int conn_idx = esl_c_get_free_conn_idx();

		bt_addr_le_to_str(device_info->recv_info->addr, addr, sizeof(addr));
		LOG_DBG("Direct advertising received from %s\n", addr);
		esl_c_scan(false, false);

		err = bt_conn_le_create(device_info->recv_info->addr, BT_CONN_LE_CREATE_CONN,
					device_info->conn_param, &conn);

		if (!err) {
			esl_c_obj_l->conn[conn_idx] = bt_conn_ref(conn);
			bt_conn_unref(conn);
		}
	}
}
static void scan_filter_match(struct bt_scan_device_info *device_info,
			      struct bt_scan_filter_match *filter_match, bool connectable)
{
	int ret;

	if (esl_c_obj_l->scan_one_shot == true) {
		LOG_DBG("Scan oneshot");
		esl_c_scan(false, false);
	}

	ret = esl_c_scanned_tag_add(device_info->recv_info->addr);

	if (ret < 0) {
		LOG_ERR("Add tag to scanned list failed (%d)", ret);
	}

	/* Telink 호환: 중복(ret==0)이어도 GUI 스캔 목록엔 계속 보여야 하므로 매번 emit */
	esl_c_telink_compat_on_scanned(device_info->recv_info->addr, device_info->recv_info->rssi);
}

static void scan_connecting_error(struct bt_scan_device_info *device_info)
{
	LOG_WRN("scan Connecting failed");
}

static void scan_connecting(struct bt_scan_device_info *device_info, struct bt_conn *conn)
{
	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(device_info->recv_info->addr, addr, sizeof(addr));

	LOG_DBG("Found %s", addr);
}

static void connected(struct bt_conn *conn, uint8_t conn_err)
{
	char addr[BT_ADDR_LE_STR_LEN];
	int err;
	uint8_t conn_idx = bt_conn_index(conn);
	struct tag_addr_node *tag;
	const bt_addr_le_t *peer;

	peer = bt_conn_get_dst(conn);
	bt_addr_le_to_str(peer, addr, sizeof(addr));
	atomic_clear_bit(&esl_c_obj_l->acl_state, ESL_C_CONNECTING);
	if (conn_err) {
		LOG_INF("Failed to connect to %s (err %d)", addr, conn_err);
		LOG_DBG("Connected Failed:Conn_idx:%02d", conn_idx);
		bt_conn_unref(esl_c_obj_l->conn[conn_idx]);
#if defined(CONFIG_BT_ESL_AP_AUTO_MODE)
		k_sem_give(&sem_auto_config);
#endif
		goto scan;
	}

	LOG_DBG("Connected:Conn_idx:%02d", conn_idx);
	LOG_INF("Connected: %s", addr);
	atomic_clear_bit(discovery_started, conn_idx);
	if (peer_is_bonded(peer)) {
		atomic_set_bit(bonding_complete, conn_idx);
		LOG_INF("Existing bond found; discovery will start after encryption");
	} else {
		atomic_clear_bit(bonding_complete, conn_idx);
		LOG_INF("New pairing; waiting for SMP key distribution before discovery");
	}

	/* 2026-07-22: le_param_updated는 "재협상이 일어났을 때만" 찍히므로,
	 * 연결이 처음 성사된 시점의 실제 파라미터도 같이 남겨야 전후 비교가
	 * 된다(재협상이 아예 없었는데도 처음부터 느린 값으로 붙었을 가능성도
	 * 배제 못 하므로). */
	struct bt_conn_info conn_info;

	if (bt_conn_get_info(conn, &conn_info) == 0 && conn_info.type == BT_CONN_TYPE_LE) {
		LOG_INF("Initial conn params: interval %d latency %d timeout %d",
			conn_info.le.interval, conn_info.le.latency, conn_info.le.timeout);
	}

#if defined(CONFIG_BT_ESL_TAG_STORAGE)
	esl_tag_load_work.ble_addr = peer;
	esl_tag_load_work.conn_idx = conn_idx;
	k_work_reschedule(&esl_tag_load_work.work, K_NO_WAIT);
#endif /* CONFIG_BT_ESL_TAG_STORAGE */


	tag = esl_c_get_tag_addr(-1, peer);
	if (tag) {
		LOG_DBG("Get tag %p set connected", tag);
		tag->connected = true;
	} else {
		LOG_WRN("tag addr not found");
	}

	if (IS_ENABLED(CONFIG_BT_ESL_SECURITY_ENABLED)) {
		err = bt_conn_set_security(conn, esl_ap_security_level);
		if (err != 0) {
			LOG_WRN("Failed to set security: %d", err);
		}
	} else {
		atomic_set_bit(bonding_complete, conn_idx);
		start_mtu_and_discovery(conn);
	}

	if (IS_ENABLED(CONFIG_BT_ESL_LED_INDICATION)) {
		dk_set_led(DK_LED2, 1);
	}

scan:
	if (atomic_test_and_clear_bit(&esl_c_obj_l->acl_state, ESL_C_SCAN_PENDING)) {
		esl_c_scan(true, esl_c_obj_l->scan_one_shot);
	}
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	char addr[BT_ADDR_LE_STR_LEN];
	uint8_t conn_idx = bt_conn_index(conn);

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	atomic_clear_bit(&esl_c_obj_l->acl_state, ESL_C_CONNECTING);
	LOG_INF("Disconnected: %s (reason 0x%02x)", addr, reason);
	/* Release all flag*/
	SET_FLAG(read_disp_chrc);
	SET_FLAG(read_img_chrc);
	SET_FLAG(read_sensor_chrc);
	SET_FLAG(read_led_chrc);
	SET_FLAG(read_chrc);
	SET_FLAG(write_chrc);
	SET_FLAG(esl_ots_select_flag);
	SET_FLAG(esl_ots_write_flag);

	memset(esl_c_obj_l->gatt[conn_idx].esl_device.esl_rsp_key.key_v, 0, EAD_KEY_MATERIAL_LEN);
	bt_conn_unref(esl_c_obj_l->conn[conn_idx]);
	LOG_DBG("Disconnected:Conn_idx:0x%02X (reason 0x%02x)", bt_conn_index(conn), reason);
#if defined(CONFIG_BT_ESL_DEMO_SECURITY)
	bt_unpair(BT_ID_DEFAULT, bt_conn_get_dst(conn));
#endif
	esl_c_scanned_tag_remove_with_ble_addr(bt_conn_get_dst(conn));
#if defined(CONFIG_BT_ESL_AP_AUTO_MODE)
	k_sem_give(&sem_auto_config);
	if (atomic_test_and_clear_bit(&esl_c_obj_l->acl_state, ESL_C_SCAN_PENDING)) {
		esl_c_scan(true, esl_c_obj_l->scan_one_shot);
	}

#endif
	esl_c_obj_l->gatt[conn_idx].esl_device.past_needed = false;
	esl_c_obj_l->gatt[conn_idx].esl_device.connect_from = ACL_NOT_CONNECTED;
	esl_c_obj_l->conn[conn_idx] = NULL;
	bt_ots_client_unregister(0);
	atomic_clear_bit(&esl_c_obj_l->gatt[conn_idx].notify_state, ESL_C_ECP_NOTIF_ENABLED);

	if (IS_ENABLED(CONFIG_BT_ESL_LED_INDICATION)) {
		dk_set_led(DK_LED2, 0);
	}
}

static void security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

	LOG_INF("security_changed: %s level %u err %d", addr, level, err);
	if (esl_ap_security_level == BT_SECURITY_L1) {
		LOG_DBG("this is for IOP ESLP/ESL/CFG/BI-01-I test ,return");
		return;
	}

	if (err != BT_SECURITY_ERR_SUCCESS) {
		/* 2026-07-22 코드 대조로 확인: Telink app_host_event_callback의
		 * GAP_EVT_SMP_PAIRING_FAIL 핸들러(app.c:117-130)는 실패를 로그만
		 * 남기고 central_smp_pending을 지울 뿐 스스로 재페어링을 하지
		 * 않는다 - 다음 연결/페어링은 전적으로 GUI가 새 명령을 내려야
		 * 시작된다. Nordic만 여기서 즉시 강제 재페어링(FORCE_PAIR)을
		 * 걸었는데, 실기 로그에서 이게 반복적인 연결/페어링실패/재연결
		 * 루프(Security failed -> force pair -> 또 실패 -> ...)를 만드는
		 * 정황이 여러 차례 확인돼 Telink처럼 자동 재시도를 없앤다. */
		LOG_WRN("Security failed: %s level %u err %d", addr, level, err);
	} else {
		LOG_INF("Security changed: %s level %u", addr, level);
		if (atomic_test_bit(bonding_complete, bt_conn_index(conn))) {
			start_mtu_and_discovery(conn);
		} else {
			LOG_INF("Encryption enabled; waiting for SMP key distribution");
		}
	}
}

void esl_c_pairing_complete(uint8_t conn_idx)
{
	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		return;
	}

	atomic_set_bit(bonding_complete, conn_idx);
	LOG_INF("SMP key distribution complete for conn_idx %u", conn_idx);
	if (check_ble_connection(esl_c_obj_l->conn[conn_idx])) {
		start_mtu_and_discovery(esl_c_obj_l->conn[conn_idx]);
	}
}
/* 2026-07-22 실기로 확인: Nordic엔 le_param_req 콜백이 없어서 Zephyr 기본
 * 동작(문서: "If the application does not have this callback then the
 * default is to accept the parameters")대로 태그가 연결 직후 더 느린 interval
 * 로 재협상 요청을 하면 그냥 받아들였다 - 그 결과 등록/PAST 구간의 GATT
 * discovery 각 단계가 초당 하나씩 걸릴 정도로 느려졌고, 그 사이 SMP 절차가
 * 밀려 "Pairing failed reason 9"로 깨지는 정황과 겹친다(태그 로그 실측:
 * Telink AP로는 등록 전체가 1초 안에 끝나는데 Nordic은 discovery 한 단계에만
 * 2초 안팎). 무조건 거부하면 협상 자체가 안 돼 태그가 계속 재요청하거나
 * 다른 문제를 일으킬 수 있으므로, 제안된 interval이 우리가 등록 구간에
 * 쓰는 값(CONFIG_ESL_SUBEVENT_INTERVAL)보다 느리면 그 값으로 낮춰서(자르기)
 * 수락한다 - 태그의 다른 파라미터(latency/timeout)는 그대로 존중한다. */
static bool le_param_req(struct bt_conn *conn, struct bt_le_conn_param *param)
{
	ARG_UNUSED(conn);

	LOG_INF("Peer requested conn param update: interval %d-%d latency %d timeout %d",
		param->interval_min, param->interval_max, param->latency, param->timeout);

	if (param->interval_min > CONFIG_ESL_SUBEVENT_INTERVAL) {
		param->interval_min = CONFIG_ESL_SUBEVENT_INTERVAL;
	}
	if (param->interval_max > CONFIG_ESL_SUBEVENT_INTERVAL) {
		param->interval_max = CONFIG_ESL_SUBEVENT_INTERVAL;
	}
	if (param->interval_min > param->interval_max) {
		param->interval_min = param->interval_max;
	}

	return true;
}

static void le_param_updated(struct bt_conn *conn, uint16_t interval, uint16_t latency,
			     uint16_t timeout)
{
	ARG_UNUSED(conn);

	LOG_INF("Conn params updated: interval %d latency %d timeout %d", interval, latency,
		timeout);
}

#if defined(CONFIG_BT_USER_DATA_LEN_UPDATE)
static void le_data_len_updated(struct bt_conn *conn, struct bt_conn_le_data_len_info *info)
{
	LOG_INF("LE data length updated: conn_idx %u TX %u RX %u", bt_conn_index(conn),
		info->tx_max_len, info->rx_max_len);
}
#endif

#if defined(CONFIG_BT_REMOTE_INFO)
static void remote_info_available(struct bt_conn *conn,
				  struct bt_conn_remote_info *remote_info)
{
	const uint8_t *features;

	if (remote_info->type != BT_CONN_TYPE_LE || remote_info->le.features == NULL) {
		LOG_WRN("Remote info unavailable for LE conn_idx %u", bt_conn_index(conn));
		return;
	}

	features = remote_info->le.features;
	LOG_INF("REMOTE_LE_FEATURES conn_idx %u: %02x %02x %02x %02x %02x %02x %02x %02x",
		bt_conn_index(conn), features[0], features[1], features[2], features[3],
		features[4], features[5], features[6], features[7]);
	LOG_INF("REMOTE_PAST_RECV(bit25)=%u REMOTE_PAWR_SCANNER(bit44)=%u",
		BT_FEAT_LE_PAST_RECV(features) != 0,
		BT_FEAT_LE_PAWR_SCANNER(features) != 0);
}
#endif

static struct bt_conn_cb conn_callbacks = {
	.connected = connected,
	.disconnected = disconnected,
	.security_changed = security_changed,
	.le_param_req = le_param_req,
	.le_param_updated = le_param_updated,
#if defined(CONFIG_BT_USER_DATA_LEN_UPDATE)
	.le_data_len_updated = le_data_len_updated,
#endif
#if defined(CONFIG_BT_REMOTE_INFO)
	.remote_info_available = remote_info_available,
#endif
};
void mtu_updated(struct bt_conn *conn, uint16_t tx, uint16_t rx)
{
	LOG_DBG("Updated MTU: TX: %d RX: %d bytes\n", tx, rx);
}

static struct bt_gatt_cb gatt_callbacks = {.att_mtu_updated = mtu_updated};

uint32_t esl_c_get_abs_time(void)
{
	return (k_uptime_get_32() - abs_time_anchor) % UINT32_MAX;
}

void esl_list_tag_work_fn(struct k_work *work)
{
	esl_c_list_scanned(false);
	/* Only prints scanned list periodically when scanning */
	if (atomic_test_bit(&esl_c_obj_l->acl_state, ESL_C_SCANNING) ||
	    atomic_test_bit(&esl_c_obj_l->acl_state, ESL_C_SCAN_PENDING)) {
		k_work_reschedule(&esl_list_tag_work.work,
				  K_MSEC(CONFIG_BT_ESL_SCAN_REPORT_INTERVAL * MSEC_PER_SEC));
	}
}

BT_SCAN_CB_INIT(scan_cb, scan_filter_match, scan_filter_no_match, scan_connecting_error,
		scan_connecting);

void esl_c_auto_ap_toggle(bool onoff)
{
	esl_c_auto_ap_mode = onoff;
	printk("New ESL_AP_AUTO_MODE %d\n", esl_c_auto_ap_mode);
	if (esl_c_auto_ap_mode) {
		esl_c_scan(true, false);
	} else {
		esl_c_scan(false, false);
	}
}

static int esl_c_scan_init(void)
{
	int err;
	uint8_t mode = BT_SCAN_UUID_FILTER;
	struct bt_le_scan_param *scan_param =
		BT_LE_SCAN_PARAM(BT_LE_SCAN_TYPE_PASSIVE, BT_LE_SCAN_OPT_FILTER_DUPLICATE,
				 CONFIG_ESL_SUBEVENT_INTERVAL, CONFIG_ESL_SUBEVENT_INTERVAL);
	struct bt_scan_init_param scan_init = {
		.scan_param = scan_param,
		.conn_param = BT_LE_CONN_PARAM_DEFAULT,
		.connect_if_match = 0,
	};

	bt_scan_init(&scan_init);
	bt_scan_cb_register(&scan_cb);

	err = bt_scan_filter_add(BT_SCAN_FILTER_TYPE_UUID, BT_UUID_ESL_SERVICE);
	if (err != 0) {
		LOG_ERR("Scanning filters cannot be set (err %d)", err);
		return err;
	}

	err = bt_scan_filter_enable(mode, false);
	if (err != 0) {
		LOG_ERR("Filters cannot be turned on (err %d)", err);
		return err;
	}

	LOG_INF("Scan module initialized");
	return err;
}

void esl_c_abs_timer_update(uint32_t new_abs_time)
{
	abs_time_anchor = k_uptime_get_32() - new_abs_time;
	LOG_DBG("abs_time_anchor %lld new_abs_time %d abs_time %d\n", abs_time_anchor, new_abs_time,
		esl_c_get_abs_time());
}

static void ecp_rsp_handler(uint8_t conn_idx, struct bt_esl_client *esl_obj, const uint8_t *command,
			    uint16_t len)
{
	uint8_t const *ecp_command = esl_c_obj_l->gatt[conn_idx].ecp_write_params.data;

	LOG_DBG("received ECP resp for OP 0x%02x, ecp len %d\n", ecp_command[0],
		esl_c_obj_l->gatt[conn_idx].ecp_write_params.length);
	/* Telink 호환 콘솔에는 이 원본 "#TOKEN:" 진단 출력들을 안 내보낸다 — 같은
	 * 정보는 esl_c_telink_compat_on_ecp_response() 훅이 Telink 형식으로 낸다.
	 * 디버깅용 원본은 LOG_DBG(RTT)로만 남긴다. */
	switch (command[0]) {
	case OP_ERR:
		LOG_DBG("#ECP_ERR:0x%02x,%s for written OP 0x%02x", command[1],
			esl_rcp_error_to_string(command[1]), ecp_command[0]);
		if (command[1] == ERR_RETRY) {
			LOG_WRN("TODO:AUTO retry\n");
		}

		break;
	case OP_LED_STATE:
		LOG_DBG("#LED:%02d", command[1]);
		break;
	case OP_BASIC_STATE:
		esl_obj->gatt[conn_idx].basic_state = sys_get_le16(command + 1);
		LOG_DBG("#BASIC_STATE:1,0x%04x,0x%04lx",
			esl_c_obj_l->gatt[conn_idx].esl_device.esl_addr,
			esl_obj->gatt[conn_idx].basic_state);
		print_basic_state((atomic_t)esl_obj->gatt[conn_idx].basic_state);
		if (ecp_command[0] == OP_UNASSOCIATE) {
			bt_c_esl_post_unassociate(esl_c_obj_l->pending_unassociated_tag);
		}

		break;
	case OP_DISPLAY_STATE:
		LOG_DBG("#DISPLAY:%02d,%02d", command[1], command[2]);
		break;
	default:
		if (command[0] & OP_SENSOR_VALUE_STATE_MASK) {
			LOG_DBG("OP_SENSOR_VALUE");
			/* get some sensor data here */
			dump_sensor_data(command, len);
		} else if (command[0] & OP_VENDOR_SPECIFIC_STATE_MASK) {
			LOG_HEXDUMP_DBG(command, len, "vender value");
		} else {
			LOG_DBG("#ECP_ERR:0x%02x,%s for written OP 0x%02x", command[1],
				esl_rcp_error_to_string(command[1]), ecp_command[0]);
		}

		break;
	}

	esl_c_telink_compat_on_ecp_response(conn_idx, command, len);
}

static uint8_t on_ecp_received(struct bt_conn *conn, struct bt_gatt_subscribe_params *params,
			       const void *data, uint16_t length)
{
	uint8_t conn_idx = bt_conn_index(conn);

	if (!data) {
		LOG_DBG("[UNSUBSCRIBED]");
		params->value_handle = 0;
		return BT_GATT_ITER_STOP;
	}

	LOG_DBG("[NOTIFICATION] data %p length %u", data, length);
	ecp_rsp_handler(conn_idx, esl_c_obj_l, data, length);

	return BT_GATT_ITER_CONTINUE;
}

static void esl_c_write_attr(struct bt_conn *conn, uint8_t err,
			     struct bt_gatt_write_params *write_params)
{
	LOG_DBG("esl_c_write_attr %d err 0x%02x\n", write_params->length, err);
	last_write_chrc_err = err;
	SET_FLAG(write_chrc);
}

int bt_esl_handles_assign(struct bt_gatt_dm *dm, struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	const struct bt_gatt_dm_attr *gatt_service_attr = bt_gatt_dm_service_get(dm);
	const struct bt_gatt_service_val *gatt_service =
		bt_gatt_dm_attr_service_val(gatt_service_attr);
	const struct bt_gatt_dm_attr *gatt_chrc;
	const struct bt_gatt_dm_attr *gatt_desc;

	if (bt_uuid_cmp(gatt_service->uuid, BT_UUID_ESL_SERVICE)) {
		LOG_ERR("ESL SERVICE UUID not match\n");
		return -ENOTSUP;
	}
	LOG_DBG("Getting handles from ESL service. conn_idx %d", conn_idx);
	/* 0x0000 denotes an invalid handle */
	memset(&esl_c->gatt[conn_idx].gatt_handles, BT_ATT_INVALID_HANDLE,
	       sizeof(esl_c->gatt[conn_idx].gatt_handles));

	/* ESL ADDRESS Characteristic */
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_ESL_ADDR);
	if (!gatt_chrc) {
		LOG_ERR("Missing ESL ADDRESS characteristic.");
		return -EINVAL;
	}
	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_ESL_ADDR);
	if (!gatt_desc) {
		LOG_ERR("Missing ESL ADDRESS value descriptor in characteristic.");
		return -EINVAL;
	}
	esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_ADDR] = gatt_desc->handle;
	LOG_DBG("Found handle for ESL ADDRESS characteristic. 0x%x",
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_ADDR]);

	/* AP SYNC KEY Characteristic */
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_AP_SYNC_KEY);
	if (!gatt_chrc) {
		LOG_ERR("Missing AP SYNC KEY characteristic.");
		return -EINVAL;
	}
	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_AP_SYNC_KEY);
	if (!gatt_desc) {
		LOG_ERR("Missing AP SYNC KEY value descriptor in characteristic.");
		return -EINVAL;
	}
	esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_AP_SYNC_KEY] = gatt_desc->handle;
	LOG_DBG("Found handle for AP SYNC KEY characteristic. 0x%x",
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_AP_SYNC_KEY]);

	/* ESL RESP KEY Characteristic */
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_ESL_RESP_KEY);
	if (!gatt_chrc) {
		LOG_ERR("Missing ESL RESPONSE KEY characteristic.");
		return -EINVAL;
	}
	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_ESL_RESP_KEY);
	if (!gatt_desc) {
		LOG_ERR("Missing ESL RESPONSE KEY value descriptor in characteristic.");
		return -EINVAL;
	}
	esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_RESP_KEY] = gatt_desc->handle;
	LOG_DBG("Found handle for ESL RESPONSE KEY characteristic. 0x%x",
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_RESP_KEY]);

	/* ESL ABSOLUTE TIME Characteristic */
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_ESL_ABS_TIME);
	if (!gatt_chrc) {
		LOG_ERR("Missing ESL ABS TIME characteristic.");
		return -EINVAL;
	}
	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_ESL_ABS_TIME);
	if (!gatt_desc) {
		LOG_ERR("Missing ESL ABS TIME value descriptor in characteristic.");
		return -EINVAL;
	}
	esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_ABS_TIME] = gatt_desc->handle;
	LOG_DBG("Found handle for ESL ABS TIME characteristic. 0x%x",
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_ABS_TIME]);

	/* ESL Control Point Characteristic */
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_ESL_CONT_POINT);
	if (!gatt_chrc) {
		LOG_ERR("Missing ESL Control Point characteristic.");
		return -EINVAL;
	}
	/* ESL Control Point */
	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_ESL_CONT_POINT);
	if (!gatt_desc) {
		LOG_ERR("Missing ESL Control Point value descriptor in characteristic.");
		return -EINVAL;
	}
	esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ECP] = gatt_desc->handle;
	LOG_DBG("Found handle for ESL Control Point characteristic. 0x%x",
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ECP]);

	/* ESL Control Point CCC */
	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_GATT_CCC);

	if (!gatt_desc) {
		LOG_ERR("Missing ESL Control Point CCC in characteristic.");
		return -EINVAL;
	}
	esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ECP_CCC] = gatt_desc->handle;
	LOG_DBG("Found handle for CCC of ESL Control Point characteristic. 0x%x",
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ECP_CCC]);

	/* Conditional Characteristics */
	/* Display Information characteristic */
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_DISP_INF);
	if (!gatt_chrc) {
		LOG_DBG("No Display Information characteristic found");

	} else {
		gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_DISP_INF);
		if (!gatt_desc) {
			LOG_ERR("Found handle for Information characteristic value found.");
			return -EINVAL;
		}
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_DISP_INF] = gatt_desc->handle;
		LOG_DBG("Found handle for Display Information characteristic. 0x%x",
			esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_DISP_INF]);
	}

	/* Image Information characteristic */
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_IMG_INF);
	if (!gatt_chrc) {
		LOG_DBG("No Image Information characteristic found");
	} else {
		gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_IMG_INF);
		if (!gatt_desc) {
			LOG_ERR("No Image Information characteristic value found.");
			return -EINVAL;
		}
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_IMAGE_INF] = gatt_desc->handle;
		LOG_DBG("Found handle for Image Information characteristic. 0x%x",
			esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_IMAGE_INF]);
	}

	/* Sensor Information characteristic */
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_SENSOR_INF);
	if (!gatt_chrc) {
		LOG_DBG("No Sensor Information characteristic found");
	} else {
		gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_SENSOR_INF);
		if (!gatt_desc) {
			LOG_ERR("No Sensor Information characteristic value found.");
			return -EINVAL;
		}
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_SENSOR_INF] = gatt_desc->handle;
		LOG_DBG("Found handle for Sensor Information characteristic. 0x%x",
			esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_SENSOR_INF]);
	}

	/* LED Information characteristic */
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_LED_INF);
	if (!gatt_chrc) {
		LOG_DBG("No LED Information characteristic found");
	} else {
		gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_LED_INF);
		if (!gatt_desc) {
			LOG_ERR("No LED Information characteristic value found.");
			return -EINVAL;
		}
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_LED_INF] = gatt_desc->handle;
		LOG_DBG("Found handle for LED Information characteristic. 0x%x",
			esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_LED_INF]);
	}
	if (bt_uuid_cmp(gatt_service->uuid, BT_UUID_ESL_SERVICE)) {
		LOG_ERR("ESL SERVICE UUID not match\n");
		return -ENOTSUP;
	}

	/* Assign connection instance. */
	esl_c->conn[conn_idx] = bt_gatt_dm_conn_get(dm);
	return 0;
}
static int otc_handles_assign(struct bt_gatt_dm *dm, struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	const struct bt_gatt_dm_attr *gatt_service_attr = bt_gatt_dm_service_get(dm);
	const struct bt_gatt_service_val *gatt_service =
		bt_gatt_dm_attr_service_val(gatt_service_attr);
	const struct bt_gatt_dm_attr *gatt_chrc;
	const struct bt_gatt_dm_attr *gatt_desc;
	struct bt_gatt_subscribe_params *sub_params_1 = NULL;
	struct bt_gatt_subscribe_params *sub_params_2 = NULL;
	int err = 0;

	if (bt_uuid_cmp(gatt_service->uuid, BT_UUID_OTS)) {
		LOG_ERR("ESL SERVICE UUID not match\n");
		return -ENOTSUP;
	}
	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_OTS_FEATURE);
	if (!gatt_chrc) {
		LOG_WRN("Missing BT_UUID_OTS_FEATURE characteristic.");
	}

	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_OTS_FEATURE);
	if (!gatt_desc) {
		LOG_WRN("Missing BT_UUID_OTS_FEATURE value descriptor in characteristic.");
	}

	esl_c->gatt[conn_idx].otc.feature_handle = gatt_desc->handle;

	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_OTS_NAME);
	if (!gatt_chrc) {
		LOG_WRN("Missing BT_UUID_OTS_NAME characteristic.");
	}

	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_OTS_NAME);
	if (!gatt_desc) {
		LOG_WRN("Missing BT_UUID_OTS_NAME value descriptor in characteristic.");
	}
	esl_c->gatt[conn_idx].otc.obj_name_handle = gatt_desc->handle;

	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_OTS_TYPE);
	if (!gatt_chrc) {
		LOG_WRN("Missing BT_UUID_OTS_TYPE characteristic.");
	}

	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_OTS_TYPE);
	if (!gatt_desc) {
		LOG_WRN("Missing BT_UUID_OTS_TYPE value descriptor in characteristic.");
	}

	esl_c->gatt[conn_idx].otc.obj_type_handle = gatt_desc->handle;

	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_OTS_SIZE);
	if (!gatt_chrc) {
		LOG_WRN("Missing BT_UUID_OTS_SIZE characteristic.");
	}

	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_OTS_SIZE);
	if (!gatt_desc) {
		LOG_WRN("Missing BT_UUID_OTS_SIZE value descriptor in characteristic.");
	}

	esl_c->gatt[conn_idx].otc.obj_size_handle = gatt_desc->handle;

	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_OTS_ID);
	if (!gatt_chrc) {
		LOG_WRN("Missing BT_UUID_OTS_ID characteristic.");
	}
	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_OTS_ID);
	if (!gatt_desc) {
		LOG_WRN("Missing BT_UUID_OTS_ID value descriptor in characteristic.");
	}

	esl_c->gatt[conn_idx].otc.obj_id_handle = gatt_desc->handle;

	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_OTS_PROPERTIES);
	if (!gatt_chrc) {
		LOG_WRN("Missing BT_UUID_OTS_PROPERTIES characteristic.");
	}

	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_OTS_PROPERTIES);
	if (!gatt_desc) {
		LOG_WRN("Missing BT_UUID_OTS_PROPERTIES value descriptor in characteristic.");
	}

	esl_c->gatt[conn_idx].otc.obj_properties_handle = gatt_desc->handle;

	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_OTS_ACTION_CP);
	if (!gatt_chrc) {
		LOG_WRN("Missing BT_UUID_OTS_ACTION_CP characteristic.");
	}

	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_OTS_ACTION_CP);
	if (!gatt_desc) {
		LOG_WRN("Missing BT_UUID_OTS_ACTION_CP value descriptor in characteristic.");
	}

	esl_c->gatt[conn_idx].otc.oacp_handle = gatt_desc->handle;

	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_OTS_LIST_CP);
	if (!gatt_chrc) {
		LOG_WRN("Missing BT_UUID_OTS_LIST_CP characteristic.");
	}

	gatt_desc = bt_gatt_dm_desc_by_uuid(dm, gatt_chrc, BT_UUID_OTS_LIST_CP);
	if (!gatt_desc) {
		LOG_WRN("Missing BT_UUID_OTS_LIST_CP value descriptor in characteristic.");
	}

	esl_c->gatt[conn_idx].otc.olcp_handle = gatt_desc->handle;

	sub_params_1 = &esl_c->gatt[conn_idx].otc.oacp_sub_params;
	sub_params_1->disc_params = &esl_c->gatt[conn_idx].otc.oacp_sub_disc_params;
	if (sub_params_1) {
		/* With ccc_handle == 0 it will use auto discovery */
		sub_params_1->ccc_handle = 0;
		sub_params_1->end_handle = esl_c->gatt[conn_idx].otc.end_handle;
		sub_params_1->value = BT_GATT_CCC_INDICATE;
		sub_params_1->value_handle = esl_c->gatt[conn_idx].otc.oacp_handle;
		sub_params_1->notify = bt_ots_client_indicate_handler;
		bt_gatt_subscribe(bt_gatt_dm_conn_get(dm), sub_params_1);
	}
	sub_params_2 = &esl_c->gatt[conn_idx].otc.olcp_sub_params;
	sub_params_2->disc_params = &esl_c->gatt[conn_idx].otc.olcp_sub_disc_params;
	if (sub_params_2) {
		/* With ccc_handle == 0 it will use auto discovery */
		sub_params_2->ccc_handle = 0;
		sub_params_2->end_handle = esl_c->gatt[conn_idx].otc.end_handle;
		sub_params_2->value = BT_GATT_CCC_INDICATE;
		sub_params_2->value_handle = esl_c->gatt[conn_idx].otc.olcp_handle;
		sub_params_2->notify = bt_ots_client_indicate_handler;
		bt_gatt_subscribe(bt_gatt_dm_conn_get(dm), sub_params_2);
	}

	err = bt_ots_client_register(&esl_c->gatt[conn_idx].otc);

	if (err) {
		LOG_ERR("Setup complete for OTS bt_ots_client_register failed (err %d)", err);
	} else {
		LOG_DBG("Setup complete for OTS");
	}

	return err;
}

static uint8_t esl_c_read_disp_inf(struct bt_conn *conn, uint8_t err,
				   struct bt_gatt_read_params *params, const void *data,
				   uint16_t length)
{
	uint8_t conn_idx = bt_conn_index(conn);

	if (err != 0) {
		LOG_ERR("Problem reading GATT (err:%" PRIu8 ")", err);
		SET_FLAG(read_disp_chrc);
		return BT_GATT_ITER_STOP;
	}

	LOG_DBG("esl_c_read_disp_inf len %d offset %d\n", length, chrc_read_offset);
	if (data != NULL) {
		LOG_HEXDUMP_DBG(data, length, "esl_c_read_disp_inf");
		memcpy((uint8_t *)esl_c_obj_l->gatt[conn_idx].esl_device.displays +
			       chrc_read_offset,
		       data, length);
		chrc_read_offset += length;
		return BT_GATT_ITER_CONTINUE;
	}

	esl_c_obj_l->gatt[conn_idx].esl_device.display_count = chrc_read_offset / DISP_INF_SIZE;
	chrc_read_offset = 0;
	SET_FLAG(read_disp_chrc);
	return BT_GATT_ITER_STOP;
}

static uint8_t esl_c_read_img_inf(struct bt_conn *conn, uint8_t err,
				  struct bt_gatt_read_params *params, const void *data,
				  uint16_t length)
{
	uint8_t *max_img = (uint8_t *)data;
	uint8_t conn_idx = bt_conn_index(conn);

	/** Retrieve ESL Client module context.
	 * struct bt_esl_client *esl_c;
	 * esl_c = CONTAINER_OF(params, struct bt_esl_client, esl_read_params);
	 **/

	if (err != 0) {
		LOG_ERR("Problem reading GATT (err:%" PRIu8 ")", err);
		SET_FLAG(read_img_chrc);
		return BT_GATT_ITER_STOP;
	}

	LOG_DBG("esl_c_read_img_inf len %d img_idx %d\n", length, *max_img);

	LOG_HEXDUMP_DBG(data, length, "esl_c_read_img_inf");
	memcpy(&esl_c_obj_l->gatt[conn_idx].esl_device.max_image_index, data, length);
	SET_FLAG(read_img_chrc);
	return BT_GATT_ITER_STOP;
}

static uint8_t esl_c_read_sensor_inf(struct bt_conn *conn, uint8_t err,
				     struct bt_gatt_read_params *params, const void *data,
				     uint16_t length)
{
	uint8_t conn_idx = bt_conn_index(conn);

	/** Retrieve ESL Client module context.
	 * struct bt_esl_client *esl_c;
	 * esl_c = CONTAINER_OF(params, struct bt_esl_client, esl_read_params);
	 **/

	if (err != 0) {
		LOG_ERR("Problem reading GATT (err:%" PRIu8 ")", err);
		SET_FLAG(read_sensor_chrc);
		return BT_GATT_ITER_STOP;
	}

	LOG_DBG("esl_c_read_sensor_inf len %d offset %d\n", length, chrc_read_offset);
	if (data != NULL) {
		LOG_HEXDUMP_DBG(data, length, "esl_c_read_sensor_inf");
		memcpy(sensor_temp_buf + chrc_read_offset, data, length);
		chrc_read_offset += length;
		return BT_GATT_ITER_CONTINUE;
	}

	esl_c_obj_l->gatt[conn_idx].esl_device.sensor_count = parse_sensor_info_from_raw(
		esl_c_obj_l->gatt[conn_idx].esl_device.sensors, sensor_temp_buf, chrc_read_offset);
	chrc_read_offset = 0;
	SET_FLAG(read_sensor_chrc);
	return BT_GATT_ITER_STOP;
}

static uint8_t esl_c_read_led_inf(struct bt_conn *conn, uint8_t err,
				  struct bt_gatt_read_params *params, const void *data,
				  uint16_t length)
{
	uint8_t conn_idx = bt_conn_index(conn);

	/** Retrieve ESL Client module context.
	 * struct bt_esl_client *esl_c;
	 * esl_c = CONTAINER_OF(params, struct bt_esl_client, esl_read_params);
	 **/

	if (err != 0) {
		LOG_ERR("Problem reading GATT (err:%" PRIu8 ")", err);
		SET_FLAG(read_led_chrc);
		return BT_GATT_ITER_STOP;
	}
	LOG_INF("esl_c_read_led_inf len %d offset %d\n", length, chrc_read_offset);

	if (data != NULL) {
		LOG_HEXDUMP_DBG(data, length, "esl_c_read_led_inf");
		memcpy((uint8_t *)(esl_c_obj_l->gatt[conn_idx].esl_device.led_type +
				   chrc_read_offset),
		       data, length);
		chrc_read_offset += length;
		return BT_GATT_ITER_CONTINUE;
	}

	esl_c_obj_l->gatt[conn_idx].esl_device.led_count = chrc_read_offset;
	chrc_read_offset = 0;
	SET_FLAG(read_led_chrc);
	return BT_GATT_ITER_STOP;
}

void peer_disconnect(struct bt_conn *conn)
{
	int err = bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);

	if (err && (err != -ENOTCONN)) {
		LOG_ERR("Cannot disconnect peer (err:%d)", err);
	}
}

int bt_esl_c_subscribe_receive(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	int err;

	CHECKIF(!check_ble_connection(esl_c->conn[conn_idx])) {
		LOG_ERR("no valid connection ,quit subscribe TAG ecp");
		return -EBUSY;
	}

	if (atomic_test_and_set_bit(&esl_c->gatt[conn_idx].notify_state, ESL_C_ECP_NOTIF_ENABLED)) {
		LOG_ERR("Already subscribe ECP");
		return -EALREADY;
	}

	esl_c->gatt[conn_idx].ecp_notif_params.notify = on_ecp_received;
	esl_c->gatt[conn_idx].ecp_notif_params.value = BT_GATT_CCC_NOTIFY;
	esl_c->gatt[conn_idx].ecp_notif_params.value_handle =
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ECP];
	esl_c->gatt[conn_idx].ecp_notif_params.ccc_handle =
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ECP_CCC];
	atomic_set_bit(esl_c->gatt[conn_idx].ecp_notif_params.flags,
		       BT_GATT_SUBSCRIBE_FLAG_VOLATILE);

	err = bt_gatt_subscribe(esl_c->conn[conn_idx], &esl_c->gatt[conn_idx].ecp_notif_params);
	if (err != 0) {
		LOG_ERR("Subscribe failed (err %d)", err);
		atomic_clear_bit(&esl_c->gatt[conn_idx].notify_state, ESL_C_ECP_NOTIF_ENABLED);
	} else {
		LOG_DBG("bt_esl_c_subscribe_receive [SUBSCRIBED]");
	}

	LOG_INF("ECP Subscribed %d (err %d)", conn_idx, err);
	return err;
}

int esl_c_read_disp(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	int err = 0;

	/* Read Display Information characteristic */
	esl_c->gatt[conn_idx].esl_read_params.func = esl_c_read_disp_inf;
	esl_c->gatt[conn_idx].esl_read_params.handle_count = 1;
	esl_c->gatt[conn_idx].esl_read_params.single.offset = 0;
	esl_c->gatt[conn_idx].esl_read_params.single.handle =
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_DISP_INF];
	err = bt_gatt_read(esl_c->conn[conn_idx], &esl_c->gatt[conn_idx].esl_read_params);
	if (err != 0) {
		LOG_ERR("esl_c_read_disp GATT read problem (err:%d)", err);
	}

	return 0;
}

static uint8_t esl_c_read_multi(struct bt_conn *conn, uint8_t err,
				struct bt_gatt_read_params *params, const void *data,
				uint16_t length)
{
	uint8_t conn_idx = bt_conn_index(conn);

	if (err != 0) {
		LOG_ERR("Problem reading GATT (err:%" PRIu8 ")", err);
		return BT_GATT_ITER_STOP;
	}

	LOG_DBG("esl_c_read_multi len %d offset %d", length, chrc_read_offset);
	if (length != 0) {
		LOG_HEXDUMP_DBG(data, length, "esl_c_read_multi");
		switch (chrc_read_offset) {
		/* DISPLAY INFO */
		case 0:
			memcpy((uint8_t *)esl_c_obj_l->gatt[conn_idx].esl_device.displays, data,
			       length);
			esl_c_obj_l->gatt[conn_idx].esl_device.display_count =
				length / DISP_INF_SIZE;
			break;
		/* Image INFO */
		case 1:
			memcpy(&esl_c_obj_l->gatt[conn_idx].esl_device.max_image_index, data,
			       length);
			break;
		/* Sensor INFO */
		case 2:
			memcpy(sensor_temp_buf, data, length);
			esl_c_obj_l->gatt[conn_idx].esl_device.sensor_count =
				parse_sensor_info_from_raw(
					esl_c_obj_l->gatt[conn_idx].esl_device.sensors,
					sensor_temp_buf, length);

			break;
		/* LED INFO */
		case 3:
			memcpy((uint8_t *)(esl_c_obj_l->gatt[conn_idx].esl_device.led_type), data,
			       length);
			esl_c_obj_l->gatt[conn_idx].esl_device.led_count = length;
			break;
		/* PNPID */
		case 4:
			const uint8_t *data_ptr = data;

			esl_c_obj_l->gatt[conn_idx].esl_device.dis_pnp_id.pnp_vid =
				sys_get_le16(&data_ptr[VID_POS_IN_PNP_ID]);
			esl_c_obj_l->gatt[conn_idx].esl_device.dis_pnp_id.pnp_pid =
				sys_get_le16(&data_ptr[PID_POS_IN_PNP_ID]);
			LOG_DBG("DIS PNPID:VID: 0x%04x PID: 0x%04x",
				sys_get_le16(&data_ptr[VID_POS_IN_PNP_ID]),
				sys_get_le16(&data_ptr[PID_POS_IN_PNP_ID]));
			break;
		default:
			LOG_ERR("Read count is out of range %d", chrc_read_offset);
			SET_FLAG(read_chrc);
			return BT_GATT_ITER_STOP;
		}

		chrc_read_offset++;
		return BT_GATT_ITER_CONTINUE;
	}

	chrc_read_offset = 0;
	SET_FLAG(read_chrc);
	return BT_GATT_ITER_STOP;
}

/** This API assumes that sum length of information charateristic of Tag would not exceed ATT_MTU
 * -1. So that we could use 4.8.5 Read Multiple Variable Length Characteristic Values
 * ATT_READ_MULTIPLE_VARIABLE_REQ to save transaction nunmber in demo scenario.
 **/
int bt_esl_c_read_chrc_multi(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
#define READ_COUNT 5
	int err;
	struct bt_esl_client_handles gatt_handles = esl_c->gatt[conn_idx].gatt_handles;
	uint16_t handles[READ_COUNT] = {
		gatt_handles.handles[HANDLE_DISP_INF], gatt_handles.handles[HANDLE_IMAGE_INF],
		gatt_handles.handles[HANDLE_SENSOR_INF], gatt_handles.handles[HANDLE_LED_INF],
		gatt_handles.handles[HANDLE_DIS_PNPID]};

	CHECKIF(!check_ble_connection(esl_c->conn[conn_idx])) {
		LOG_ERR("no valid connection ,quit read chrc");
		return -EACCES;
	}

	esl_c->gatt[conn_idx].esl_read_params.handle_count = READ_COUNT;
	esl_c->gatt[conn_idx].esl_read_params.func = esl_c_read_multi;
	esl_c->gatt[conn_idx].esl_read_params.multiple.handles = handles;
	esl_c->gatt[conn_idx].esl_read_params.multiple.variable = true;
	esl_c->gatt[conn_idx].esl_read_params.chan_opt = BT_ATT_CHAN_OPT_NONE;

	memset(sensor_temp_buf, 0, BT_ATT_MAX_ATTRIBUTE_LEN);

	err = bt_gatt_read(esl_c->conn[conn_idx], &esl_c->gatt[conn_idx].esl_read_params);
	LOG_DBG("bt_gatt_read (err %d)", err);
	if (err) {
		SET_FLAG(read_chrc);
	}

	return err;
}

/** This API assumes that sum length of information charateristic of Tag would exceed ATT_MTU -1.
 *  So that we should use 4.8.3 Read Long Characteristic Values for those Tag who might have
 *  information exceeds ATT_MTU -1.
 **/
int bt_esl_c_read_chrc(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	int err;

	CHECKIF(!check_ble_connection(esl_c->conn[conn_idx])) {
		LOG_ERR("no valid connection ,quit read chrc");
		return -EACCES;
	}

	if (esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_DISP_INF] != BT_ATT_INVALID_HANDLE) {
		UNSET_FLAG(read_disp_chrc);
		/* Read Display Information characteristic */
		chrc_read_offset = 0;
		err = esl_c_read_disp(esl_c, conn_idx);
		if (err != 0) {
			LOG_ERR("esl_c_read_disp GATT read problem (err:%d)", err);
		}
		WAIT_FOR_FLAG(read_disp_chrc);

	} else {
		LOG_WRN("Display element is not available on Tag");
	}

	if (esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_IMAGE_INF] != BT_ATT_INVALID_HANDLE) {
		UNSET_FLAG(read_img_chrc);
		/* Read Image Information characteristic */
		chrc_read_offset = 0;
		esl_c->gatt[conn_idx].esl_read_params.func = esl_c_read_img_inf;
		esl_c->gatt[conn_idx].esl_read_params.handle_count = 1;
		esl_c->gatt[conn_idx].esl_read_params.single.offset = 0;
		esl_c->gatt[conn_idx].esl_read_params.single.handle =
			esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_IMAGE_INF];

		err = bt_gatt_read(esl_c->conn[conn_idx], &esl_c->gatt[conn_idx].esl_read_params);
		if (err != 0) {
			LOG_ERR("GATT read problem (err:%d)", err);
		}
		WAIT_FOR_FLAG(read_img_chrc);

	} else {
		LOG_WRN("Image info is not available on Tag");
	}

	if (esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_SENSOR_INF] !=
	    BT_ATT_INVALID_HANDLE) {
		UNSET_FLAG(read_sensor_chrc);
		/* Read Sensor Information characteristic */
		memset(sensor_temp_buf, 0, BT_ATT_MAX_ATTRIBUTE_LEN);
		chrc_read_offset = 0;
		esl_c->gatt[conn_idx].esl_read_params.func = esl_c_read_sensor_inf;
		esl_c->gatt[conn_idx].esl_read_params.handle_count = 1;
		esl_c->gatt[conn_idx].esl_read_params.single.offset = 0;
		esl_c->gatt[conn_idx].esl_read_params.single.handle =
			esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_SENSOR_INF];

		err = bt_gatt_read(esl_c->conn[conn_idx], &esl_c->gatt[conn_idx].esl_read_params);
		if (err != 0) {
			LOG_ERR("GATT read problem (err:%d)", err);
		}
		WAIT_FOR_FLAG(read_sensor_chrc);

	} else {
		LOG_WRN("Sensor element is not available on Tag");
	}

	if (esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_LED_INF] != BT_ATT_INVALID_HANDLE) {
		UNSET_FLAG(read_led_chrc);
		/* Read LED Information characteristic */
		chrc_read_offset = 0;
		esl_c->gatt[conn_idx].esl_read_params.func = esl_c_read_led_inf;
		esl_c->gatt[conn_idx].esl_read_params.handle_count = 1;
		esl_c->gatt[conn_idx].esl_read_params.single.offset = 0;
		esl_c->gatt[conn_idx].esl_read_params.single.handle =
			esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_LED_INF];

		err = bt_gatt_read(esl_c->conn[conn_idx], &esl_c->gatt[conn_idx].esl_read_params);
		if (err != 0) {
			LOG_ERR("GATT read problem (err:%d)", err);
		}
		WAIT_FOR_FLAG(read_led_chrc);
	} else {
		LOG_WRN("LED element is not available on Tag");
	}

	esl_c_dump_chrc(&esl_c_obj_l->gatt[conn_idx].esl_device);
	return 0;
}

/* Prerequisite: connect and discover service. */
static void bt_esl_configure_start(uint8_t conn_idx, uint16_t esl_addr,
				   bool send_update_complete)
{
	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return;
	}

	esl_ap_config_work.conn_idx = conn_idx;
	esl_ap_config_work.send_update_complete = send_update_complete;
	esl_ap_config_work.param.esl_addr = esl_addr;
	k_work_schedule_for_queue(&ap_config_work_q, &esl_ap_config_work.work, K_NO_WAIT);
}

void bt_esl_configure(uint8_t conn_idx, uint16_t esl_addr)
{
	bt_esl_configure_start(conn_idx, esl_addr, true);
}

void bt_esl_configure_provision_only(uint8_t conn_idx, uint16_t esl_addr)
{
	bt_esl_configure_start(conn_idx, esl_addr, false);
}

int bt_esl_c_write_esl_addr(uint8_t conn_idx, uint16_t esl_addr)
{
	int err;
	uint8_t data[ESL_ADDR_LEN];

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return -EINVAL;
	}

	sys_put_le16(esl_addr, data);
	LOG_DBG("0x%04x %s_rsp", esl_c_obj_l->gatt[conn_idx].esl_device.esl_addr,
		(esl_c_write_wo_rsp ? "wo" : "with"));
	if (esl_c_write_wo_rsp) {
		err = bt_gatt_write_without_response(
			esl_c_obj_l->conn[conn_idx],
			esl_c_obj_l->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_ADDR],
			(void *)data, ESL_ADDR_LEN, false);
		if (err != 0) {
			LOG_ERR("GATT write problem (err:%d)", err);
		}
	} else {
		esl_c_obj_l->gatt[conn_idx].esl_write_params.func = esl_c_write_attr;
		/* Write ESL Address characteristic */
		esl_c_obj_l->gatt[conn_idx].esl_write_params.data = (void *)data;
		esl_c_obj_l->gatt[conn_idx].esl_write_params.length = ESL_ADDR_LEN;
		esl_c_obj_l->gatt[conn_idx].esl_write_params.handle =
			esl_c_obj_l->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_ADDR];
		UNSET_FLAG(write_chrc);
		err = bt_gatt_write(esl_c_obj_l->conn[conn_idx],
				    &esl_c_obj_l->gatt[conn_idx].esl_write_params);
		if (err != 0) {
			LOG_ERR("GATT write problem (err:%d)", err);
		}
		WAIT_FOR_FLAG(write_chrc);
	}
	return err;
}

static int bt_esl_c_ecp_command_send(struct bt_esl_client *esl_c, uint8_t *command,
				     enum ESL_OP_CODE op_code, uint8_t conn_idx)
{
	int err = 0;

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("Invalid connection index");
		return -EINVAL;
	}

	CHECKIF(!check_ble_connection(esl_c->conn[conn_idx])) {
		LOG_ERR("no valid connection, quit send ecp command");
		return err;
	}

	esl_c->gatt[conn_idx].ecp_write_params.handle =
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ECP];
	esl_c->gatt[conn_idx].ecp_write_params.func = esl_c_write_attr;
	esl_c->gatt[conn_idx].ecp_write_params.data = ecp_buf;
	ecp_buf[0] = op_code;
	ecp_buf[1] = LOW_BYTE(esl_c->gatt[conn_idx].esl_device.esl_addr);
	switch (op_code) {
	case OP_PING:
		LOG_DBG("OP_PING\n");
		esl_c->gatt[conn_idx].ecp_write_params.length = 2;
		break;
	case OP_UNASSOCIATE:
		LOG_DBG("OP_UNASSOCIATE\n");
		atomic_clear_bit(&esl_c->gatt[conn_idx].basic_state, ESL_SYNCHRONIZED);
		esl_c->gatt[conn_idx].ecp_write_params.length = 2;
		break;
	case OP_SERVICE_RESET:
		LOG_DBG("OP_SERVICE_RESET\n");
		esl_c->gatt[conn_idx].ecp_write_params.length = 2;
		break;
	case OP_FACTORY_RESET:
		LOG_DBG("OP_FACTORY_RESET\n");
		esl_c->gatt[conn_idx].ecp_write_params.length = 2;
		break;
	case OP_UPDATE_COMPLETE:
		LOG_DBG("OP_UPDATE_COMPLETE");
		esl_c->gatt[conn_idx].ecp_write_params.length = 2;
		break;
	case OP_READ_SENSOR_DATA:
		LOG_DBG("OP_READ_SENSOR_DATA\n");
		ecp_buf[2] = command[0];
		esl_c->gatt[conn_idx].ecp_write_params.length = 3;
		break;
	case OP_REFRESH_DISPLAY:
		LOG_DBG("OP_REFRESH_DISPLAY\n");
		ecp_buf[2] = command[0];
		esl_c->gatt[conn_idx].ecp_write_params.length = 3;
		break;
	case OP_DISPLAY_IMAGE:
		LOG_DBG("OP_DISPLAY_IMAGE\n");
		ecp_buf[2] = command[0];
		ecp_buf[3] = command[1];
		esl_c->gatt[conn_idx].ecp_write_params.length = 4;
		break;
	case OP_DISPLAY_TIMED_IMAGE:
		LOG_DBG("OP_DISPLAY_TIMED_IMAGE\n");
		memcpy((ecp_buf + ESL_OP_HEADER_LEN), command, 6);
		esl_c->gatt[conn_idx].ecp_write_params.length = 8;
		break;
	case OP_LED_CONTROL:
		LOG_DBG("OP_LED_CONTROL\n");
		memcpy((ecp_buf + ESL_OP_HEADER_LEN), command, 11);
		esl_c->gatt[conn_idx].ecp_write_params.length = 13;
		break;
	case OP_LED_TIMED_CONTROL:
		LOG_DBG("OP_TIMED_LED_CONTROL\n");
		memcpy((ecp_buf + ESL_OP_HEADER_LEN), command, 15);
		esl_c->gatt[conn_idx].ecp_write_params.length = 17;
		break;
	default:
		if ((op_code & OP_VENDOR_SPECIFIC_STATE_MASK)) {
			LOG_DBG("vendor-specific TAG");
			/** TODO: Do something about vendor-specific command
			 * e.g: Modify price of image
			 **/
		} else {
			LOG_ERR("OP CODE RFU\n");
			return -1;
		}
	}

	if (esl_c_write_wo_rsp) {
		err = bt_gatt_write_without_response(
			esl_c->conn[conn_idx],
			esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ECP], (void *)ecp_buf,
			esl_c->gatt[conn_idx].ecp_write_params.length, false);
		if (err != 0) {
			LOG_ERR("GATT ECP write with rsp problem (err:%d)", err);
		}
	} else {
		UNSET_FLAG(write_chrc);
		LOG_HEXDUMP_DBG(ecp_buf, esl_c->gatt[conn_idx].ecp_write_params.length,
				"bt_esl_c_ecp_command_send");
		err = bt_gatt_write(esl_c->conn[conn_idx], &esl_c->gatt[conn_idx].ecp_write_params);
		WAIT_FOR_FLAG(write_chrc);
		if (err != 0) {
			LOG_ERR("GATT ECP write problem (err:%d)", err);
		} else if (last_write_chrc_err != 0) {
			/* bt_gatt_write() 자체는 큐잉에 성공했어도 ATT 응답이 에러일 수
			 * 있다 - 이 경우도 실패로 취급해 호출자(esl_ap_config_work_fn의
			 * OP_UPDATE_COMPLETE 등)가 알 수 있게 한다. */
			LOG_ERR("GATT ECP write rejected (att_err:0x%02x)", last_write_chrc_err);
			err = last_write_chrc_err;
		}
	}

	return err;
}

int bt_esl_c_led_control(struct bt_esl_client *esl_c, uint8_t conn_idx, uint8_t led_idx,
			 struct led_obj *led, bool timed, uint32_t abs_time)
{
	int err;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	LOG_DBG("led_idx %d", led_idx);
	command[0] = led_idx;
	command[1] = led->color_brightness;
	memcpy((command + ESL_OP_HEADER_LEN), led->flash_pattern, ESL_LED_FLASH_PATTERN_LEN);

	command[ESL_OP_LED_CONTROL_BIT_OFF_PERIOD - ESL_OP_HEADER_LEN] = led->bit_off_period;
	command[ESL_OP_LED_CONTROL_BIT_ON_PERIOD - ESL_OP_HEADER_LEN] = led->bit_on_period;
	pack_repeat_type_duration((command + ESL_OP_LED_CONTROL_REPEAT_TYPE - ESL_OP_HEADER_LEN),
				  led->repeat_type, led->repeat_duration);
	LOG_DBG("repeat_type %d repeat_duration 0x%02x low %d high %d cmd %d %d", led->repeat_type,
		led->repeat_duration, LOW_BYTE(led->repeat_duration),
		HIGH_BYTE(led->repeat_duration),
		command[ESL_OP_LED_CONTROL_REPEAT_TYPE - ESL_OP_HEADER_LEN],
		command[ESL_OP_LED_CONTROL_REPEAT_DURATION - ESL_OP_HEADER_LEN]);
	LOG_DBG("cmd %d %d 11th %d %d", ESL_OP_LED_CONTROL_REPEAT_TYPE - ESL_OP_HEADER_LEN,
		ESL_OP_LED_CONTROL_REPEAT_DURATION - ESL_OP_HEADER_LEN, command[9], command[10]);
	if (timed) {
		memcpy((command + ESL_OP_LED_TIMED_ABS_TIME_IDX - ESL_OP_HEADER_LEN), &abs_time,
		       sizeof(abs_time));
		err = bt_esl_c_ecp_command_send(esl_c, command, OP_LED_TIMED_CONTROL, conn_idx);
	} else {
		err = bt_esl_c_ecp_command_send(esl_c, command, OP_LED_CONTROL, conn_idx);
	}

	return err;
}

int bt_esl_c_display_control(struct bt_esl_client *esl_c, uint8_t conn_idx, uint8_t disp_idx,
			     uint8_t img_idx, bool timed, uint32_t abs_time)
{
	int err;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	LOG_DBG("disp_idx %d", disp_idx);
	command[0] = disp_idx;
	command[1] = img_idx;

	if (timed) {
		memcpy((command + ESL_OP_DISPLAY_TIMED_ABS_TIME_IDX - ESL_OP_HEADER_LEN), &abs_time,
		       sizeof(abs_time));
		err = bt_esl_c_ecp_command_send(esl_c, command, OP_DISPLAY_TIMED_IMAGE, conn_idx);
	} else {
		err = bt_esl_c_ecp_command_send(esl_c, command, OP_DISPLAY_IMAGE, conn_idx);
	}
	return err;
}

int bt_esl_c_display_control_pawr(uint16_t esl_addr, uint8_t disp_idx, uint8_t img_idx, bool timed,
				  uint32_t abs_time)
{
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];
	uint8_t len;

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	command[1] = LOW_BYTE(esl_addr);
	command[2] = disp_idx;
	command[3] = img_idx;

	if (timed) {
		command[0] = OP_DISPLAY_TIMED_IMAGE;
		memcpy(&command[ESL_OP_HEADER_LEN + 2], &abs_time, sizeof(abs_time));
		len = ESL_OP_HEADER_LEN + 2 + sizeof(abs_time);
	} else {
		command[0] = OP_DISPLAY_IMAGE;
		len = ESL_OP_HEADER_LEN + 2;
	}

	return esl_c_push_sync_buf(command, len, GROUPID_BYTE(esl_addr));
}

int bt_esl_c_refresh_display(struct bt_esl_client *esl_c, uint8_t conn_idx, uint8_t disp_idx)
{
	int err;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	LOG_DBG("disp_idx %d", disp_idx);
	command[0] = disp_idx;
	err = bt_esl_c_ecp_command_send(esl_c, command, OP_REFRESH_DISPLAY, conn_idx);
	return err;
}

int bt_esl_c_factory_reset(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	int err;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	err = bt_esl_c_ecp_command_send(esl_c, command, OP_FACTORY_RESET, conn_idx);
	bt_c_esl_post_unassociate(conn_idx);

	return err;
}

int bt_esl_c_ping_op(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	int err;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	err = bt_esl_c_ecp_command_send(esl_c, command, OP_PING, conn_idx);
	return err;
}

int bt_esl_c_service_reset(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	int err;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	err = bt_esl_c_ecp_command_send(esl_c, command, OP_SERVICE_RESET, conn_idx);
	return err;
}

int bt_esl_c_read_sensor(struct bt_esl_client *esl_c, uint8_t conn_idx, uint8_t sensor_idx)
{
	int err;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	command[0] = sensor_idx;
	err = bt_esl_c_ecp_command_send(esl_c, command, OP_READ_SENSOR_DATA, conn_idx);
	return err;
}

int bt_esl_c_update_complete(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	int err;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	err = bt_esl_c_ecp_command_send(esl_c, command, OP_UPDATE_COMPLETE, conn_idx);
	return err;
}

int bt_esl_c_update_complete_no_rsp(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	uint8_t command[2];

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		return -EINVAL;
	}
	if (!check_ble_connection(esl_c->conn[conn_idx])) {
		return -ENOTCONN;
	}

	command[0] = OP_UPDATE_COMPLETE;
	command[1] = LOW_BYTE(esl_c->gatt[conn_idx].esl_device.esl_addr);
	return bt_gatt_write_without_response(
		esl_c->conn[conn_idx],
		esl_c->gatt[conn_idx].gatt_handles.handles[HANDLE_ECP],
		command, sizeof(command), false);
}

/* ── Telink 호환 계층용 PAwR 브로드캐스트 변형 ──
 * bt_esl_c_display_control_pawr()와 동일 패턴: ECP 프레임을 직접 조립해
 * esl_c_push_sync_buf()로 그룹 방송 큐에 넣는다(ACL 연결 불필요). 프레임
 * 배치(opcode/esl_addr_low/payload)는 각 GATT 버전(bt_esl_c_ping_op 등)이
 * bt_esl_c_ecp_command_send()에 넘기는 것과 동일 — 그쪽은 헤더를 그 함수가
 * 채워주지만 여기선 직접 채운다.
 */
int bt_esl_c_ping_op_pawr(uint16_t esl_addr)
{
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	command[0] = OP_PING;
	command[1] = LOW_BYTE(esl_addr);
	return esl_c_push_sync_buf(command, ESL_OP_HEADER_LEN, GROUPID_BYTE(esl_addr));
}

int bt_esl_c_service_reset_pawr(uint16_t esl_addr)
{
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	command[0] = OP_SERVICE_RESET;
	command[1] = LOW_BYTE(esl_addr);
	return esl_c_push_sync_buf(command, ESL_OP_HEADER_LEN, GROUPID_BYTE(esl_addr));
}

int bt_esl_c_factory_reset_pawr(uint16_t esl_addr)
{
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	command[0] = OP_FACTORY_RESET;
	command[1] = LOW_BYTE(esl_addr);
	return esl_c_push_sync_buf(command, ESL_OP_HEADER_LEN, GROUPID_BYTE(esl_addr));
}

int bt_esl_c_read_sensor_pawr(uint16_t esl_addr, uint8_t sensor_idx)
{
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	command[0] = OP_READ_SENSOR_DATA;
	command[1] = LOW_BYTE(esl_addr);
	command[2] = sensor_idx;
	return esl_c_push_sync_buf(command, ESL_OP_HEADER_LEN + 1, GROUPID_BYTE(esl_addr));
}

int bt_esl_c_refresh_display_pawr(uint16_t esl_addr, uint8_t disp_idx)
{
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	command[0] = OP_REFRESH_DISPLAY;
	command[1] = LOW_BYTE(esl_addr);
	command[2] = disp_idx;
	return esl_c_push_sync_buf(command, ESL_OP_HEADER_LEN + 1, GROUPID_BYTE(esl_addr));
}

int bt_esl_c_led_control_pawr(uint16_t esl_addr, uint8_t led_idx, struct led_obj *led)
{
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	command[0] = OP_LED_CONTROL;
	command[1] = LOW_BYTE(esl_addr);
	command[ESL_OP_LED_CONTROL_LED_IDX] = led_idx;
	command[ESL_OP_LED_CONTROL_LED_COLOR_IDX] = led->color_brightness;
	memcpy(&command[ESL_OP_LED_CONTROL_FLASHING_PATTERN], led->flash_pattern,
	       ESL_LED_FLASH_PATTERN_LEN);
	command[ESL_OP_LED_CONTROL_BIT_OFF_PERIOD] = led->bit_off_period;
	command[ESL_OP_LED_CONTROL_BIT_ON_PERIOD] = led->bit_on_period;
	pack_repeat_type_duration(&command[ESL_OP_LED_CONTROL_REPEAT_TYPE], led->repeat_type,
				  led->repeat_duration);

	return esl_c_push_sync_buf(command, ESL_OP_HEADER_LEN + 11, GROUPID_BYTE(esl_addr));
}

static void esl_c_sync_buffer_init(void)
{
	LOG_INF("size sync_buf %d total %d", sizeof(struct bt_esl_sync_buffer),
		sizeof(struct bt_esl_sync_buffer) * CONFIG_ESL_CLIENT_MAX_GROUP);
	memset(esl_c_obj_l->sync_buf, 0,
	       sizeof(struct bt_esl_sync_buffer) * CONFIG_ESL_CLIENT_MAX_GROUP);
}

/**
 * Push ESL SYNC packet format B0FF00F0411000000032FA001F
 **/
static void esl_c_sync_buffer_dummy_cmd_init(void)
{
	size_t idx;

	esl_c_sync_buffer_init();
	for (idx = 0; idx < CONFIG_ESL_CLIENT_MAX_GROUP; idx++) {
		esl_dummy_ap_ad_data(0, idx);
	}

	for (idx = 0; idx < CONFIG_BT_CTLR_SDC_PERIODIC_ADV_RSP_TX_BUFFER_COUNT; idx++) {
		memset(subevent_bufs_data, 0,
		       CONFIG_BT_CTLR_SDC_PERIODIC_ADV_RSP_TX_BUFFER_COUNT *
			       ESL_ENCRTYPTED_DATA_MAX_LEN);
		net_buf_simple_init_with_data(&subevent_bufs[idx], &subevent_bufs_data[idx],
					      ESL_ENCRTYPTED_DATA_MAX_LEN);
		LOG_DBG("subevent_bufs[%d]->data %p size %d len %d", idx,
			(void *)&subevent_bufs[idx].data, subevent_bufs[idx].size,
			subevent_bufs[idx].len);
	}
}

static void setup_pawr_adv(void)
{
	int err;
	/* Create a non-connectable non-scannable advertising set */
	struct bt_le_adv_param *adv_param;

	if (is_pawr_init) {
		return;
	}

	/*
	 * Keep the primary extended advertising set identical to the known-good
	 * Telink AP: non-connectable/non-scannable, 1M PHY, SID 0, 200 ms.
	 *
	 * The periodic train is associated with this set and its SyncInfo.  The
	 * previous code used an 8.8 s interval and stopped extended advertising as
	 * soon as periodic advertising started.  The PAST HCI command could then
	 * complete successfully on the AP while the Telink tag never established
	 * the transferred PAwR synchronization.
	 */
	/*
	 * Telink AP uses OWN_ADDRESS_PUBLIC for ADV_HANDLE0.  PAST transfers the
	 * SyncInfo of this advertising set, so using Zephyr's default private
	 * address here makes the tag receive an NRPA even when the ACL connection
	 * itself uses the configured public identity.
	 */
	adv_param = BT_LE_ADV_PARAM(BT_LE_ADV_OPT_EXT_ADV |
				    BT_LE_ADV_OPT_USE_IDENTITY |
				    BT_LE_ADV_OPT_NO_2M,
				    0x0140, 0x0140, NULL);
	adv_param->sid = TELINK_COMPAT_PAWR_SID;
	err = bt_le_ext_adv_create(adv_param, &pawr_cbs, &adv_pawr);
	if (err != 0) {
		LOG_ERR("Failed to create pawr advertising extended set (err %d)\n", err);
		return;
	}

	/* Telink calls blc_ll_setExtAdvData() before enabling ADV_HANDLE0.
	 * Keep the raw AD structure identical: complete name first, flags 0x05
	 * second. This also gives the set the same ADI/DID lifecycle. */
	err = bt_le_ext_adv_set_data(adv_pawr, telink_compat_pawr_ad,
				     ARRAY_SIZE(telink_compat_pawr_ad), NULL, 0);
	if (err != 0) {
		LOG_ERR("Failed to set Telink-compatible extended advertising data (err %d)",
			err);
		return;
	}

	is_pawr_init = true;
}

void pawr_request(struct bt_le_ext_adv *adv, const struct bt_le_per_adv_data_request *request)
{
	static uint32_t request_count;

	request_count++;
	if (request_count <= 3 || (request_count % 10) == 0) {
		LOG_INF("PAwR data request #%u: start %u count %u", request_count, request->start,
			request->count);
	}
	LOG_DBG("req evt %d %d", request->start, request->count);
	esl_ap_sync_fill_buf_work.info = *request;
	esl_ap_sync_fill_buf_work.callback_ts_us = pawr_timestamp_us();
	(void)k_work_submit_to_queue(&pawr_work_q, &esl_ap_sync_fill_buf_work.work);
}

static void pawr_response(struct bt_le_ext_adv *adv, struct bt_le_per_adv_response_info *info,
			  struct net_buf_simple *buf)
{
	struct esl_ap_resp_event event;

	ARG_UNUSED(adv);

	if (buf->len == 0) {
		return;
	}

	if (info->subevent >= CONFIG_ESL_CLIENT_MAX_GROUP) {
		atomic_inc(&esl_ap_resp_invalid_subevent);
		(void)k_work_submit(&esl_ap_resp_diag_work);
		return;
	}
	if (info->response_slot >= CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER) {
		atomic_inc(&esl_ap_resp_invalid_slot);
		(void)k_work_submit(&esl_ap_resp_diag_work);
		return;
	}
	if (buf->len > sizeof(event.data)) {
		atomic_inc(&esl_ap_resp_oversize);
		(void)k_work_submit(&esl_ap_resp_diag_work);
		return;
	}

	event.info = *info;
	event.callback_ts_us = pawr_timestamp_us();
	event.data_len = buf->len;
	memcpy(event.data, buf->data, buf->len);
	if (k_msgq_put(&esl_ap_resp_msgq, &event, K_NO_WAIT) != 0) {
		atomic_inc(&esl_ap_resp_queue_overflow);
		(void)k_work_submit(&esl_ap_resp_diag_work);
		return;
	}
	(void)k_work_submit(&esl_ap_resp_fill_buf_work);
}

int esl_start_pawr(void)
{
	int err;

	LOG_DBG("%d", k_work_delayable_busy_get(&esl_ap_pawr_work.work));
	esl_ap_pawr_work.onoff = true;
	err = k_work_reschedule_for_queue(&pawr_work_q, &esl_ap_pawr_work.work, K_NO_WAIT);

	return err;
}
int esl_stop_pawr(void)
{
	int err;

	LOG_DBG("%d", k_work_delayable_busy_get(&esl_ap_pawr_work.work));
	esl_ap_pawr_work.onoff = false;
	err = k_work_reschedule_for_queue(&pawr_work_q, &esl_ap_pawr_work.work, K_NO_WAIT);

	return err;
}
void esl_ap_pawr_work_fn(struct k_work *work)
{
	int err;
	uint8_t adv_handle;
	struct bt_le_per_adv_param param = {0};
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct esl_ap_pawr_work_info *pawr_work =
		CONTAINER_OF(dwork, struct esl_ap_pawr_work_info, work);

	if (!pawr_work->onoff) {
		LOG_DBG("PAWR off");
		bt_le_ext_adv_stop(adv_pawr);
		bt_le_per_adv_stop(adv_pawr);
		return;
	}

	LOG_DBG("PAWR off");

	err = bt_hci_get_adv_handle(adv_pawr, &adv_handle);
	if (err) {
		LOG_ERR("pawr adv handle not exists");
	}

	LOG_INF("Start ESL AP Extended Advertising...");
	/* Start extended advertising */
	err = bt_le_ext_adv_start(adv_pawr, BT_LE_EXT_ADV_START_DEFAULT);
	if (err != 0) {
		LOG_ERR("Failed to start extended advertising "
			"(err %d)\n",
			err);
		return;
	}

	/* Match Telink app_start_advertising() command order:
	 * Ext parameters -> Ext data -> Ext enable -> PAwR parameters -> PAwR enable.
	 * setup_pawr_adv() performs the first two steps. */
	if (!is_pawr_param_set) {
		param.interval_min = CONFIG_ESL_PAWR_INTERVAL_MIN;
		param.interval_max = CONFIG_ESL_PAWR_INTERVAL_MAX;
		param.options = BT_LE_PER_ADV_OPT_NONE;
		param.num_subevents = CONFIG_ESL_CLIENT_MAX_GROUP;
		param.subevent_interval = CONFIG_ESL_SUBEVENT_INTERVAL;
		param.response_slot_delay = CONFIG_ESL_RESPONSE_SLOT_DELAY;
		param.response_slot_spacing = CONFIG_ESL_RESPONSE_SLOT_SPACING;
		param.num_response_slots = CONFIG_ESL_NUM_RESPONSE_SLOTS;

		err = bt_le_per_adv_set_param(adv_pawr, &param);
		if (err != 0) {
			LOG_ERR("Failed to set periodic advertising with response parameters"
				" (err %d)",
				err);
			return;
		}
		is_pawr_param_set = true;
	}

	LOG_INF("Start ESL AP Periodic Advertising with Responses...");
	/* Start Periodic Advertising with Responses*/
	err = bt_le_per_adv_start(adv_pawr);
	if (err != 0) {
		LOG_ERR("Failed to enable periodic advertising with Responses %d", err);
	}

	/*
	 * Do not stop the associated extended advertising set here.  Telink's AP
	 * keeps it enabled for the lifetime of the PAwR train; stopping both is
	 * handled by the !onoff branch above.
	 */
	LOG_INF("PAST SyncInfo source: adv_handle %u, public identity, SID %u",
		adv_handle, TELINK_COMPAT_PAWR_SID);
	LOG_INF("ESL AP Extended and Periodic Advertising are active");
}

static int esl_c_past_unsynced_tag(uint8_t conn_idx)
{
	int ret;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	if (!esl_c_obj_l->gatt[conn_idx].esl_device.past_needed) {
		LOG_INF("No need Auto PAST");
		return 1;
	}

	bt_esl_c_write_esl_addr(conn_idx, esl_c_obj_l->gatt[conn_idx].esl_device.esl_addr);
	esl_c_tag_abs_timer_update(conn_idx);
	esl_c_ap_key_update(conn_idx);
	esl_c_rsp_key_update(conn_idx);
	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	ret = bt_esl_c_ecp_command_send(esl_c_obj_l, command, OP_UPDATE_COMPLETE, conn_idx);
	if (ret) {
		LOG_ERR("Send Update complete %02d (ret %d)", conn_idx, ret);
		return ret;
	}

	ret = esl_c_past(conn_idx);
	if (ret) {
		LOG_ERR("Send PAST %02d (ret %d)", conn_idx, ret);
	}

	return ret;
}

#if defined(CONFIG_BT_ESL_TAG_STORAGE)
static void esl_tag_load_work_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct esl_tag_load_work_info *tag_work =
		CONTAINER_OF(dwork, struct esl_tag_load_work_info, work);

	(void)load_tag_in_storage(tag_work->ble_addr,
				  &esl_c_obj_l->gatt[tag_work->conn_idx].esl_device);
}

#endif /* (CONFIG_BT_ESL_TAG_STORAGE) */

int esl_c_import_bt_key(struct bt_keys *new_key)
{
	int err;

	err = bt_keys_store(new_key);
	if (err) {
		LOG_WRN("bt_keys_store failed(err %d)", err);
	}

	/* reload settings to make new bt key working */
	settings_load();

	return err;
}

/* 6.1.1 Configure or reconfigure an ESL procedure */
void esl_ap_config_work_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct esl_ap_config_work_info *config_work =
		CONTAINER_OF(dwork, struct esl_ap_config_work_info, work);
	int err;
	uint8_t data[ESL_ADDR_LEN];
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	LOG_DBG("config_work conn_idx %d, 0x%04x", config_work->conn_idx,
		config_work->param.esl_addr);

	CHECKIF(!check_ble_connection(esl_c_obj_l->conn[config_work->conn_idx])) {
		LOG_ERR("no valid connection ,quit configure TAG");
		LOG_DBG("#CONFIGURED: 0,0x%02x,0x%04x no valid connection", config_work->conn_idx,
			config_work->param.esl_addr);
		esl_c_telink_compat_on_configured(config_work->conn_idx, config_work->param.esl_addr,
						  false);
		return;
	}

	/* Encryption is reported before legacy SMP key distribution is complete.
	 * Defer all provisioning writes until pairing_complete, which is the same
	 * boundary used by the Telink AP before it starts service discovery. */
	if (IS_ENABLED(CONFIG_BT_ESL_SECURITY_ENABLED) &&
	    !atomic_test_bit(bonding_complete, config_work->conn_idx)) {
		LOG_INF("Configure deferred: SMP key distribution is still in progress");
		k_work_reschedule_for_queue(&ap_config_work_q, &config_work->work, K_MSEC(100));
		return;
	}

	/* 2026-07-22 코드 확인: 각 write 함수는 ATT 콜백(esl_c_write_attr)이 SET하는
	 * write_chrc 플래그로만 "응답이 왔다"를 확인하고, 그 응답이 실제 성공인지
	 * (last_write_chrc_err)는 아무도 안 봤다 - 그래서 태그가 write를 전부
	 * 거부해도 이 함수는 끝까지 "성공"으로 훅을 불렀다. 4개 write 각각 직후
	 * last_write_chrc_err를 확인해 하나라도 실패하면 configure 자체를
	 * 실패로 보고한다. */
	bool config_write_failed = false;

	/* Write ESL Address characteristic */
	sys_put_le16(config_work->param.esl_addr, data);
	esl_c_obj_l->gatt[config_work->conn_idx].esl_device.esl_addr = config_work->param.esl_addr;
	err = bt_esl_c_write_esl_addr(config_work->conn_idx, config_work->param.esl_addr);
	if (err != 0 || last_write_chrc_err != 0) {
		LOG_ERR("GATT write problem (err:%d, att_err:0x%02x)", err, last_write_chrc_err);
		config_write_failed = true;
	}

	/* Write AP Sync Key characteristic */
	esl_c_ap_key_update(config_work->conn_idx);
	if (last_write_chrc_err != 0) {
		LOG_ERR("AP sync key write rejected (att_err:0x%02x)", last_write_chrc_err);
		config_write_failed = true;
	}

	/* Write ESL Response Key characteristic */
	esl_c_rsp_key_update(config_work->conn_idx);
	if (last_write_chrc_err != 0) {
		LOG_ERR("ESL response key write rejected (att_err:0x%02x)", last_write_chrc_err);
		config_write_failed = true;
	}

	esl_c_tag_abs_timer_update(config_work->conn_idx);
	if (last_write_chrc_err != 0) {
		LOG_ERR("Current time write rejected (att_err:0x%02x)", last_write_chrc_err);
		config_write_failed = true;
	}

	if (config_write_failed) {
		esl_c_telink_compat_on_configured(config_work->conn_idx,
						  config_work->param.esl_addr, false);
		return;
	}

	/* 2026-07-22 코드 대조로 확인: Telink cmd_esl_configure(app_ap.c:811-847)의
	 * 콜백 체인은 ESL_ADDR->AP_SYNC_KEY->RSP_KEY->CurrentTime 4개 write만 하고
	 * display/image/sensor/led/PNPID 정보를 읽지 않는다. Nordic만 이 5개
	 * characteristic을 추가로 읽고 있었다 - GUI로 나가는 텍스트엔 안 걸리지만
	 * 이 read가 WAIT_FOR_FLAG로 블로킹되는 추가 GATT 왕복이라, configure가
	 * 끝나기까지 시간이 늘어나 태그 쪽 SMP 키 분배(Central Identification 등)가
	 * 밀리는 정황과도 맞물린다(RTT로 6초 지연 관찰) - Telink 스코프에 맞춰
	 * 제거한다. */
	esl_c_obj_l->gatt[config_work->conn_idx].esl_device.past_needed = true;
	/* Save tag */
#if defined(CONFIG_BT_ESL_TAG_STORAGE)
	LOG_DBG("save tag begin");
	save_tag_in_storage(&esl_c_obj_l->gatt[config_work->conn_idx].esl_device);
	LOG_DBG("save tag end");
#endif /* (CONFIG_BT_ESL_TAG_STORAGE) */

	/* The Nordic-native API keeps its original combined configure procedure.
	 * Telink compatibility uses provision-only mode and sends UPDATE_COMPLETE
	 * followed by PAST when the later `cmd upd_cmpl` command arrives. */
	if (config_work->send_update_complete) {
		memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
		err = bt_esl_c_ecp_command_send(esl_c_obj_l, command, OP_UPDATE_COMPLETE,
						config_work->conn_idx);
		if (err != 0) {
			LOG_ERR("Send ECP Update Complete (err:%d)", err);
			config_write_failed = true;
		}
	}

	if (config_write_failed) {
		esl_c_telink_compat_on_configured(config_work->conn_idx,
						  config_work->param.esl_addr, false);
		return;
	}

	LOG_DBG("#CONFIGURED: 1,0x%04x,0x%04x", config_work->conn_idx,
		config_work->param.esl_addr);
	esl_c_telink_compat_on_configured(config_work->conn_idx, config_work->param.esl_addr, true);
}

int bt_c_esl_unassociate(struct bt_esl_client *esl_c, uint8_t conn_idx)
{
	int err;
	uint8_t command[ESL_ECP_COMMAND_MAX_LEN];

	memset(command, 0, ESL_ECP_COMMAND_MAX_LEN);
	esl_c->pending_unassociated_tag = conn_idx;
	err = bt_esl_c_ecp_command_send(esl_c, command, OP_UNASSOCIATE, conn_idx);
	return err;
}

int bt_c_esl_unbond(const bt_addr_le_t *addr)
{
	int err;
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));
	err = bt_unpair(BT_ID_DEFAULT, addr);
	if (err) {
		LOG_ERR("Unbond %s failed (err %d)", addr_str, err);
	}

	return err;
}
int bt_c_esl_unbond_all(void)
{
	int err;

	err = bt_unpair(BT_ID_DEFAULT, BT_ADDR_LE_ANY);
	if (err) {
		LOG_ERR("Unbond all failed (err %d)", err);
	}

	return err;
}

int bt_c_esl_unbond_by_esl_addr(uint16_t esl_addr)
{
	int err;
	bt_addr_le_t addr;
	char addr_str[BT_ADDR_LE_STR_LEN];

	err = find_tag_in_storage_with_esl_addr(esl_addr, &addr);
	if (err) {
		LOG_ERR("ESL address is not in tag DB (err %d)", err);
		return err;
	}

	bt_addr_le_to_str(&addr, addr_str, sizeof(addr_str));
	err = bt_unpair(BT_ID_DEFAULT, &addr);
	if (err) {
		LOG_ERR("Unbond %s failed (err %d)", addr_str, err);
	}

	return err;
}

int bt_c_esl_post_unassociate(uint8_t conn_idx)
{
	int ret;

	LOG_DBG("pending conn_idx %d", conn_idx);
	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return -EINVAL;
	}

	ret = bt_unpair(BT_ID_DEFAULT, &esl_c_obj_l->gatt[conn_idx].esl_device.ble_addr);
	/* Manual unbond ESL if in PTS mode */
	if (!IS_ENABLED(CONFIG_BT_ESL_AP_PTS)) {
		ret = bt_unpair(BT_ID_DEFAULT, &esl_c_obj_l->gatt[conn_idx].esl_device.ble_addr);
	}

	esl_c_obj_l->pending_unassociated_tag = -1;
	LOG_DBG("tag before %d", esl_c_obj_l->current_esl_count);

	if (esl_c_obj_l->current_esl_count > 0) {
		esl_c_obj_l->current_esl_count--;
	}

	LOG_DBG("tag after %d", esl_c_obj_l->current_esl_count);
	return ret;
}

static char *sync_status_to_str(enum AP_SYNC_BUFFER_STATUS status)
{
	switch (status) {
	case SYNC_EMPTY:
		return "EMPTY";
	case SYNC_READY_TO_PUSH:
		return "SYNC_READY_TO_PUSH";
	case SYNC_PUSHED:
		return "SYNC_PUSHED";
	case SYNC_RESP_FULL:
		return "SYNC_RESP_FULL";
	default:
		return "UKNONWN";
	}
}

void esl_c_sync_buf_status(int8_t group_id)
{
	uint8_t idx = 0;
	uint8_t idx_end = CONFIG_ESL_CLIENT_MAX_GROUP;

	if (group_id != -1) {
		idx = group_id;
		idx_end = group_id + 1;
	}

	for (; idx < idx_end; idx++) {
		printk("Group %03d status %d %s len %02d\n", idx, esl_c_obj_l->sync_buf[idx].status,
		       sync_status_to_str(esl_c_obj_l->sync_buf[idx].status),
		       esl_c_obj_l->sync_buf[idx].data_len);
	}
}

int esl_c_push_sync_buf(uint8_t *data, uint8_t data_len, uint8_t group_id)
{
	int err = 0;

	if (esl_c_obj_l->sync_buf[group_id].status == SYNC_EMPTY ||
	    esl_c_obj_l->sync_buf[group_id].status == SYNC_PUSHED) {
		esl_c_obj_l->sync_buf[group_id].status = SYNC_READY_TO_PUSH;
		esl_c_obj_l->sync_buf[group_id].data_len =
			esl_compose_ad_data((esl_c_obj_l->sync_buf[group_id].data), data, data_len,
					    esl_c_obj_l->esl_randomizer, esl_c_obj_l->esl_ap_key);
		/* 2026-07-21 밤: 여기서 즉시 k_work_submit으로 재전송을 강제하면 esl_ap_sync_fill_buf_work.info가
		 * 마지막 컨트롤러 요청(pawr_request) 시점의 낡은 start/count라서 컨트롤러가 "Too Late"(HCI status
		 * 0x46, opcode 0x2082)로 거부한다. 여기서는 상태만 READY_TO_PUSH로 세팅해두고, 곧이어(주기 내)
		 * 정상적으로 들어오는 pawr_request() 콜백이 신선한 start/count로 알아서 집어가게 둔다. */
	} else {
		err = -EBUSY;
	}

	return err;
}

int esl_c_push_rsp_key(
	struct bt_esl_rsp_buffer rsp_buffer[CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER],
	uint8_t group_id)
{
	for (size_t idx = 0; idx < CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER; idx++) {
		memcpy(esl_c_obj_l->sync_buf[group_id].rsp_buffer[idx].rsp_key.key_v,
		       rsp_buffer[idx].rsp_key.key_v, sizeof(rsp_buffer[idx].rsp_key.key_v));
	}

	return 0;
}

int esl_c_prepare_pawr_targets(uint8_t group_id, const struct esl_pawr_target *targets,
			       uint8_t target_count)
{
	struct bt_esl_key_material keys[CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER];
	const uint8_t zero_key[EAD_KEY_MATERIAL_LEN] = {0};

	if (group_id >= CONFIG_ESL_CLIENT_MAX_GROUP || targets == NULL || target_count == 0 ||
	    target_count > CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER) {
		return -EINVAL;
	}

	memset(keys, 0, sizeof(keys));
	for (uint8_t i = 0; i < target_count; i++) {
		uint8_t slot = targets[i].slot;
		uint16_t esl_addr = ((uint16_t)(group_id & 0x7f) << 8) | targets[i].eid;
		const struct bt_esl_key_material *rsp_key = NULL;
		int conn_idx;

		if (slot >= CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER ||
		    targets[i].eid == ESL_ADDR_BROADCAST) {
			return -EINVAL;
		}
		conn_idx = esl_addr_to_conn_idx(esl_addr);
		if (conn_idx >= 0 && esl_c_obj_l->conn[conn_idx] != NULL &&
		    memcmp(esl_c_obj_l->gatt[conn_idx].esl_device.esl_rsp_key.key_v,
			   zero_key, EAD_KEY_MATERIAL_LEN) != 0) {
			rsp_key = &esl_c_obj_l->gatt[conn_idx].esl_device.esl_rsp_key;
		}

#if defined(CONFIG_BT_ESL_TAG_STORAGE)
		struct bt_esl_chrc_data stored_tag = {0};
		bt_addr_le_t ble_addr;

		if (rsp_key == NULL &&
		    find_tag_in_storage_with_esl_addr(esl_addr, &ble_addr) == 0 &&
		    load_tag_in_storage(&ble_addr, &stored_tag) == 0 &&
		    memcmp(stored_tag.esl_rsp_key.key_v, zero_key,
			   EAD_KEY_MATERIAL_LEN) != 0) {
			keys[slot] = stored_tag.esl_rsp_key;
			rsp_key = &keys[slot];
		}
#endif
		if (rsp_key == NULL) {
			LOG_ERR("No PAwR response key for group %u EID %u slot %u",
				group_id, targets[i].eid, slot);
			return -ENOENT;
		}
		keys[slot] = *rsp_key;
	}

	for (uint8_t i = 0; i < target_count; i++) {
		uint8_t slot = targets[i].slot;

		esl_c_obj_l->sync_buf[group_id].rsp_buffer[slot].expect_esl_addr =
			targets[i].eid;
		esl_c_obj_l->sync_buf[group_id].rsp_buffer[slot].rsp_len = 0;
		esl_c_obj_l->sync_buf[group_id].rsp_buffer[slot].status = SYNC_EMPTY;
		esl_c_obj_l->sync_buf[group_id].rsp_buffer[slot].rsp_key = keys[slot];
	}
	return 0;
}

void esl_c_dump_sync_buf(uint8_t group_id)
{
	printk("#GROUP:%03d,0x", group_id);
	print_hex(esl_c_obj_l->sync_buf[group_id].data, esl_c_obj_l->sync_buf[group_id].data_len);
	esl_c_dump_resp_buf(group_id);
}

void esl_c_dump_resp_buf(uint8_t group_id)
{
	uint8_t idx;

	for (idx = 0; idx < CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER; idx++) {
		LOG_HEXDUMP_INF(esl_c_obj_l->sync_buf[group_id].rsp_buffer[idx].rsp_key.key_v,
				EAD_KEY_MATERIAL_LEN, "RSP_KEY");
		if (esl_c_obj_l->sync_buf[group_id].rsp_buffer[idx].rsp_len != 0) {
			printk("#RESPONS:%03d#SLOT:%02d#ESL_ADDR:0x%04x 0x", group_id, esl_c_obj_l->sync_buf[group_id].rsp_buffer[idx].expect_esl_addr, idx);
			print_hex(esl_c_obj_l->sync_buf[group_id].rsp_buffer[idx].data,
				  esl_c_obj_l->sync_buf[group_id].rsp_buffer[idx].rsp_len);
			esl_c_obj_l->sync_buf[group_id].rsp_buffer[idx].rsp_len = 0;
			esl_c_obj_l->sync_buf[group_id].rsp_buffer[idx].status = SYNC_EMPTY;
		}
	}

	esl_c_obj_l->sync_buf[group_id].status = SYNC_EMPTY;
}

void esl_c_scan(bool onoff, bool oneshot)
{
	int err;

	if (onoff) {
		if (atomic_test_bit(&esl_c_obj_l->acl_state, ESL_C_CONNECTING)) {
			LOG_WRN("Connecting, can't scan");
			return;
		}

		err = bt_scan_start(BT_LE_SCAN_TYPE_PASSIVE);
		if (err != 0) {
			LOG_ERR("Scanning ESL TAG failed to start (err %d)", err);
			return;
		}

		atomic_set_bit(&esl_c_obj_l->acl_state, ESL_C_SCANNING);
		esl_c_scan_visibility_set(true);
		k_work_reschedule(&esl_list_tag_work.work, K_NO_WAIT);

		if (IS_ENABLED(CONFIG_BT_ESL_LED_INDICATION)) {
			dk_set_led(DK_LED1, 0);
			ind_led[0].blink = true;
		}

	} else {
		err = bt_scan_stop();
		if (err != 0) {
			LOG_ERR("Stop ESL TAG scanning failed (err %d)", err);
		}

		atomic_clear_bit(&esl_c_obj_l->acl_state, ESL_C_SCANNING);
		esl_c_scan_visibility_set(false);
		k_work_cancel_delayable(&esl_list_tag_work.work);

		if (IS_ENABLED(CONFIG_BT_ESL_LED_INDICATION)) {
			ind_led[0].blink = false;
		}
	}

	esl_c_obj_l->scan_one_shot = oneshot;
}

int esl_c_scanned_tag_add(const bt_addr_le_t *addr)
{
	struct tag_addr_node *tag_addr = NULL, *cur = NULL, *next = NULL;
	int ret = 0;
	char str_addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(addr, str_addr, sizeof(str_addr));

	/* Travel ble addr list */
	if (sys_slist_peek_head(&esl_c_obj_l->scanned_tag_addr_list) != NULL) {
		SYS_SLIST_FOR_EACH_CONTAINER_SAFE(&esl_c_obj_l->scanned_tag_addr_list, cur, next,
						  node) {
			ret = bt_addr_le_cmp(addr, &cur->addr);
			if (ret == 0) {
				/* LOG_DBG("tag %s exists in list", str_addr); */
				return ret;
			}
		}
	}

	/* Add ble addr node if node does not exist */
	if (tag_addr == NULL) {
		tag_addr = (struct tag_addr_node *)k_malloc(sizeof(struct tag_addr_node));
		if (tag_addr == NULL) {
			return -ENOBUFS;
		}

		memset(tag_addr, 0, sizeof(struct tag_addr_node));
		sys_slist_append(&esl_c_obj_l->scanned_tag_addr_list, &tag_addr->node);
		memcpy(&tag_addr->addr, addr, sizeof(bt_addr_le_t));
		tag_addr->connected = false;
		LOG_DBG("#TAG_SCANNED: 1,%s to list", str_addr);
		esl_c_obj_l->scanned_count++;
		ret = 1;
	}

	return ret;
}

void esl_c_list_scanned(bool dump_connected)
{
	struct tag_addr_node *cur = NULL, *next = NULL;
	size_t idx = 0;
	char str_addr[BT_ADDR_LE_STR_LEN];

	/* Telink 호환 콘솔용 원본 억제 — 이 함수는 esl_list_tag_work_fn()이 스캔 중
	 * 주기적으로도 호출해서(esl_client.c:1388) 원래는 항상 콘솔에 새던 노이즈. */
	if (sys_slist_peek_head(&esl_c_obj_l->scanned_tag_addr_list) != NULL) {
		LOG_DBG("#SCANNED_TAG:");
		SYS_SLIST_FOR_EACH_CONTAINER_SAFE(&esl_c_obj_l->scanned_tag_addr_list, cur, next,
						  node) {
			if (cur && (dump_connected || !cur->connected)) {
				bt_addr_le_to_str(&cur->addr, str_addr, sizeof(str_addr));
				LOG_DBG("[%u] %s connected %d", idx++, str_addr, cur->connected);
			}
		}
	}
}

void esl_c_list_connection(void)
{
	char str_addr[BT_ADDR_LE_STR_LEN];

	for (uint8_t idx = 0; idx < CONFIG_BT_ESL_PERIPHERAL_MAX; idx++) {
		if (check_ble_connection(esl_c_obj_l->conn[idx])) {
			bt_addr_le_to_str(bt_conn_get_dst(esl_c_obj_l->conn[idx]), str_addr,
					  sizeof(str_addr));
			printk("CONN[0x%02x]:Connected %s\n", idx, str_addr);
		} else {
			printk("CONN[0x%02x]:Free\n", idx);
		}
	}
}

int esl_c_scanned_tag_remove_with_ble_addr(const bt_addr_le_t *peer_addr)
{
	struct tag_addr_node *tag_addr = NULL;
	int ret = 0;

	tag_addr = esl_c_get_tag_addr(-1, peer_addr);

	if (tag_addr == NULL) {
		ret = -ENOENT;
	} else {
		/* Remove node in list */
		tag_addr->connected = false;

		if (!sys_slist_find_and_remove(&esl_c_obj_l->scanned_tag_addr_list,
					       &tag_addr->node)) {
			ret = -EIO;
		}

		k_free(tag_addr);
	}

	return ret;
}

int esl_c_scanned_tag_remove(int tag_idx)
{
	struct tag_addr_node *tag_addr = NULL;
	bool rc = false;

	if (tag_idx == -1) {
		sys_slist_init(&esl_c_obj_l->scanned_tag_addr_list);
		esl_c_obj_l->scanned_count = 0;
		rc = true;
	} else {
		tag_addr = esl_c_get_tag_addr(tag_idx, NULL);
		if (tag_addr != NULL) {
			rc = sys_slist_find_and_remove(&esl_c_obj_l->scanned_tag_addr_list,
						       &tag_addr->node);
			k_free(tag_addr);
			esl_c_obj_l->scanned_count--;
		}
	}

	LOG_DBG("esl_c_scanned_tag_remove (rc %d)", rc);

	return rc;
}

struct tag_addr_node *esl_c_get_tag_addr(int tag_idx, const bt_addr_le_t *peer_addr)
{
	int idx = 0;
	struct tag_addr_node *cur = NULL, *next = NULL, *ret = NULL;

	if (tag_idx > esl_c_obj_l->scanned_count) {
		LOG_ERR("Looking tag_idx is out of scanned range");
		return NULL;
	}

	if (sys_slist_peek_head(&esl_c_obj_l->scanned_tag_addr_list) != NULL) {
		SYS_SLIST_FOR_EACH_CONTAINER_SAFE(&esl_c_obj_l->scanned_tag_addr_list, cur, next,
						  node) {
			if (idx == tag_idx) {
				LOG_INF("found by index");
				ret = cur;
				break;
			} else if (bt_addr_le_cmp(peer_addr, &cur->addr) == 0) {
				LOG_INF("found by addr");
				ret = cur;
				break;
			}

			idx++;
		}
	}

	if (ret == NULL) {
		LOG_ERR("tag_addr_node not found");
	}

	return ret;
}

int esl_c_get_free_conn_idx(void)
{
	int ret = -1;

	for (uint8_t idx = 0; idx < CONFIG_BT_ESL_PERIPHERAL_MAX; idx++) {
		if (!check_ble_connection(esl_c_obj_l->conn[idx])) {
			ret = idx;
			break;
		}
	}

	if (ret == -1) {
		LOG_ERR("No free conn\n");
	}

	return ret;
}

int esl_c_connect(const bt_addr_le_t *peer_addr, uint16_t esl_addr)
{
	int ret;
	/* 신규(미등록) 스캔 기반 연결 — Telink AP cmd_conn과 동일하게 100ms/latency 0. */
	struct bt_le_conn_param *conn_param = BT_LE_CONN_PARAM(
		(CONFIG_ESL_SUBEVENT_INTERVAL), (CONFIG_ESL_SUBEVENT_INTERVAL), 0, 400);
	/* 2026-07-22 코드 대조: PAwR로 이미 광고 중인(등록된) 태그 재연결(conn_v2)은
	 * Telink AP(app_ap.c conn_v2_fun)가 CONN_INTERVAL_7P5MS(6)를 쓴다 — 신규 연결의
	 * 100ms를 그대로 재사용하면 안 됨. latency는 Telink API 자체에 없어 0으로 맞춘다. */
	struct bt_le_conn_param *conn_param_synced = BT_LE_CONN_PARAM(6, 6, 0, 400);
	struct bt_conn_le_create_param *create_param = BT_CONN_LE_CREATE_PARAM(
		BT_CONN_LE_OPT_NONE, TELINK_COMPAT_SCAN_INTERVAL,
		TELINK_COMPAT_SCAN_INTERVAL);
	int conn_idx = esl_c_get_free_conn_idx();
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(peer_addr, addr_str, sizeof(addr_str));
	if (conn_idx == -1) {
		LOG_ERR("No free conn");
		return -ENOMEM;
	}

	LOG_INF("%s uses conn_idx 0x%02x 0x%04x %s\n", __func__, conn_idx, esl_addr, addr_str);

	if (atomic_test_bit(&esl_c_obj_l->acl_state, ESL_C_SCANNING)) {
		if (esl_c_obj_l->scan_one_shot == false) {
			atomic_set_bit(&esl_c_obj_l->acl_state, ESL_C_SCAN_PENDING);
		}

		esl_c_scan(false, esl_c_obj_l->scan_one_shot);
	}

/* Load BT keys from Tag DB if Tag DB exists */
#if defined(CONFIG_BT_ESL_TAG_STORAGE) && defined(CONFIG_BT_ESL_TAG_BT_KEY_STORAGE)
	struct bt_keys bt_key;

	ret = load_bt_key_in_storage(peer_addr, &bt_key);
	if (!ret) {
		LOG_INF("Load bt key from tag DB %d", ret);
		(void)esl_c_import_bt_key(&bt_key);
	}

#endif
	if (LOW_BYTE(esl_addr) == ESL_ADDR_BROADCAST) {
		ret = bt_conn_le_create(peer_addr, create_param, conn_param,
					&esl_c_obj_l->conn[conn_idx]);
		esl_c_obj_l->gatt[conn_idx].esl_device.connect_from = ACL_FROM_SCAN;
		LOG_DBG("bt_conn_le_create (ret %d)\n", ret);
		if (ret != 0) {
			LOG_ERR("Create BT LE connection %d", ret);
#if defined(CONFIG_BT_ESL_AP_AUTO_MODE)
			k_sem_give(&sem_auto_config);
#endif
		} else {
			ret = conn_idx;
		}
	} else {
		struct bt_conn_le_create_synced_param params;

		params.subevent = GROUPID_BYTE(esl_addr);
		params.peer = peer_addr;
		ret = bt_conn_le_create_synced(adv_pawr, &params, conn_param_synced,
					       &esl_c_obj_l->conn[conn_idx]);
		esl_c_obj_l->gatt[conn_idx].esl_device.connect_from = ACL_FROM_PAWR;
		LOG_INF("bt_conn_le_create_synced conn_idx %d subevent %d (ret %d)\n", conn_idx,
			params.subevent, ret);
		if (ret != 0) {
			LOG_ERR("Create BT LE connection v2 %d", ret);
		} else {
			ret = conn_idx;
		}
	}

	return ret;
}

uint16_t conn_idx_to_esl_addr(uint8_t conn_idx)
{
	uint16_t ret = 0x8000;

	if (conn_idx < CONFIG_BT_ESL_PERIPHERAL_MAX) {
		ret = esl_c_obj_l->gatt[conn_idx].esl_device.esl_addr;
	}

	return ret;
}

int esl_addr_to_conn_idx(uint16_t esl_addr)
{
	int ret = -1;

	/* Ignore GROUP_ID RFU bit */
	BIT_UNSET(esl_addr, ESL_ADDR_RFU_BIT);

	for (uint16_t idx = 0; idx < CONFIG_BT_ESL_PERIPHERAL_MAX; idx++) {
		if (BIT_UNSET(esl_c_obj_l->gatt[idx].esl_device.esl_addr, ESL_ADDR_RFU_BIT) ==
		    esl_addr) {
			ret = idx;
			break;
		}
	}
	return ret;
}

int ble_addr_to_conn_idx(const bt_addr_le_t *addr)
{
	int ret = -1;

	for (uint8_t idx = 0; idx < CONFIG_BT_ESL_PERIPHERAL_MAX; idx++) {
		if (bt_addr_le_cmp(addr, bt_conn_get_dst(esl_c_obj_l->conn[idx])) == 0) {
			ret = idx;
			LOG_DBG("Found conn_idx 0x%02x through ble_addr", ret);
			break;
		}
	}

	if (ret == -1) {
		ret = esl_c_get_free_conn_idx();
		LOG_DBG("Can't find conn_idx through ble_addr, use free conn_idx %d", ret);
	}

	bt_addr_le_copy(&esl_c_obj_l->gatt[ret].esl_device.ble_addr, addr);
	return ret;
}

void esl_c_ap_key_update(uint8_t conn_idx)
{
	int err;
	struct bt_esl_key_material esl_ap_key;

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return;
	}

	esl_c_obj_l->gatt[conn_idx].esl_write_params.func = esl_c_write_attr;
	memcpy(esl_ap_key.key_v, esl_c_obj_l->esl_ap_key.key_v, EAD_KEY_MATERIAL_LEN);
	/* Change endiness of session key before send it out */
	sys_mem_swap(esl_ap_key.key.session_key, BT_EAD_KEY_SIZE);
	/* Write AP Sync Key characteristic */
	esl_c_obj_l->gatt[conn_idx].esl_write_params.data = esl_ap_key.key_v;
	esl_c_obj_l->gatt[conn_idx].esl_write_params.length = EAD_KEY_MATERIAL_LEN;
	esl_c_obj_l->gatt[conn_idx].esl_write_params.offset = 0;
	esl_c_obj_l->gatt[conn_idx].esl_write_params.handle =
		esl_c_obj_l->gatt[conn_idx].gatt_handles.handles[HANDLE_AP_SYNC_KEY];
	LOG_HEXDUMP_DBG(esl_ap_key.key_v, EAD_KEY_MATERIAL_LEN, "ap_sync_key");
	UNSET_FLAG(write_chrc);

	err = bt_gatt_write(esl_c_obj_l->conn[conn_idx],
			    &esl_c_obj_l->gatt[conn_idx].esl_write_params);
	if (err != 0) {
		LOG_ERR("GATT write problem (err:%d)", err);
	}

	WAIT_FOR_FLAG(write_chrc);
}

void esl_c_rsp_key_update(uint8_t conn_idx)
{
	int err;
	uint8_t rsp_key[EAD_KEY_MATERIAL_LEN] = {0};

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return;
	}

	if (memcmp(esl_c_obj_l->gatt[conn_idx].esl_device.esl_rsp_key.key_v, rsp_key,
		   EAD_KEY_MATERIAL_LEN) == 0) {
		err = bt_rand(esl_c_obj_l->gatt[conn_idx].esl_device.esl_rsp_key.key_v,
			      EAD_KEY_MATERIAL_LEN);
		LOG_DBG("bt_rand for esl rsp key (err %d)", err);
	}

	memcpy(rsp_key, esl_c_obj_l->gatt[conn_idx].esl_device.esl_rsp_key.key_v,
	       EAD_KEY_MATERIAL_LEN);
	/* Change endiness of session key before send it out */
	sys_mem_swap(rsp_key, BT_EAD_KEY_SIZE);

	esl_c_obj_l->gatt[conn_idx].esl_write_params.data = rsp_key;
	esl_c_obj_l->gatt[conn_idx].esl_write_params.length = EAD_KEY_MATERIAL_LEN;
	esl_c_obj_l->gatt[conn_idx].esl_write_params.offset = 0;
	esl_c_obj_l->gatt[conn_idx].esl_write_params.handle =
		esl_c_obj_l->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_RESP_KEY];
	LOG_HEXDUMP_DBG(rsp_key, EAD_KEY_MATERIAL_LEN, "esl_rsp_key");
	UNSET_FLAG(write_chrc);
	err = bt_gatt_write(esl_c_obj_l->conn[conn_idx],
			    &esl_c_obj_l->gatt[conn_idx].esl_write_params);
	if (err != 0) {
		LOG_ERR("GATT write problem (err:%d)", err);
	}

	WAIT_FOR_FLAG(write_chrc);

#if defined(CONFIG_BT_ESL_AP_AUTO_MODE)
	/* Auto AP related Parameter */
	uint16_t esl_addr = esl_c_obj_l->gatt[conn_idx].esl_device.esl_addr;
	uint8_t esl_id_offset = LOW_BYTE(esl_addr) - CONFIG_ESL_CLIENT_DEFAULT_ESL_ID;

	if (esl_id_offset <= esl_c_tags_per_group) {
		memcpy(esl_c_obj_l->sync_buf[GROUPID_BYTE(esl_addr)]
			       .rsp_buffer[esl_id_offset]
			       .rsp_key.key_v,
		       esl_c_obj_l->gatt[conn_idx].esl_device.esl_rsp_key.key_v,
		       EAD_KEY_MATERIAL_LEN);
	}

#endif /* CONFIG_BT_ESL_AP_AUTO_MODE */
}

void esl_c_tag_abs_timer_update(uint8_t conn_idx)
{
	int err;
	uint32_t abs_time = esl_c_get_abs_time();

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return;
	}

	esl_c_obj_l->gatt[conn_idx].esl_write_params.func = esl_c_write_attr;

	/* Write ABSOLUTE TIME characteristic */
	esl_c_obj_l->gatt[conn_idx].esl_write_params.data = &abs_time;
	esl_c_obj_l->gatt[conn_idx].esl_write_params.length = sizeof(uint32_t);
	esl_c_obj_l->gatt[conn_idx].esl_write_params.offset = 0;
	esl_c_obj_l->gatt[conn_idx].esl_write_params.handle =
		esl_c_obj_l->gatt[conn_idx].gatt_handles.handles[HANDLE_ESL_ABS_TIME];
	UNSET_FLAG(write_chrc);
	err = bt_gatt_write(esl_c_obj_l->conn[conn_idx],
			    &esl_c_obj_l->gatt[conn_idx].esl_write_params);
	if (err != 0) {
		LOG_ERR("GATT write problem (err:%d)", err);
	}

	WAIT_FOR_FLAG(write_chrc);
}

struct bt_esl_client *esl_c_get_esl_c_obj(void)
{
	return esl_c_obj_l;
}

int bt_esl_c_reset_ap(void)
{
	int err;

	err = esl_c_setting_clear_all();
	esl_c_obj_l->current_esl_count = 0;
	/* Release all flag*/
	SET_FLAG(read_disp_chrc);
	SET_FLAG(read_img_chrc);
	SET_FLAG(read_sensor_chrc);
	SET_FLAG(read_led_chrc);
	SET_FLAG(read_chrc);
	SET_FLAG(write_chrc);
	SET_FLAG(esl_ots_select_flag);
	SET_FLAG(esl_ots_write_flag);

	bt_ots_client_unregister(0);
	for (uint8_t idx = 0; idx < CONFIG_BT_ESL_PERIPHERAL_MAX; idx++) {
		memset(&esl_c_obj_l->gatt[idx].esl_device, 0, sizeof(struct bt_esl_chrc_data));
	}

	(void)bt_c_esl_unbond_all();
#if defined(CONFIG_BT_ESL_TAG_STORAGE)
	err = remove_all_tags_in_storage();
#endif /* (CONFIG_BT_ESL_TAG_STORAGE) */
	return err;
}

void esl_c_gatt_flag_dump(void)
{
	printk("read_disp_chrc 0x%02x\n", (unsigned int)GET_FLAG(read_disp_chrc));
	printk("read_img_chrc 0x%02x\n", (unsigned int)GET_FLAG(read_img_chrc));
	printk("read_sensor_chrc 0x%02x\n", (unsigned int)GET_FLAG(read_sensor_chrc));
	printk("read_led_chrc 0x%02x\n", (unsigned int)GET_FLAG(read_led_chrc));
	printk("read_chrc 0x%02x\n", (unsigned int)GET_FLAG(read_chrc));
	printk("write_chrc 0x%02x\n", (unsigned int)GET_FLAG(write_chrc));
	printk("esl_ots_select_flag 0x%02x\n", (unsigned int)GET_FLAG(esl_ots_select_flag));
	printk("esl_ots_write_flag 0x%02x\n", (unsigned int)GET_FLAG(esl_ots_write_flag));
}

void esl_c_dump_chrc(const struct bt_esl_chrc_data *chrc)
{
	printk("#CHR_READ:1\n");
	printk("ESL_ADDR:0x%04x\n", chrc->esl_addr);
	printk("RSP_KEY:0x");
	print_hex((uint8_t *)chrc->esl_rsp_key.key_v, EAD_KEY_MATERIAL_LEN);
	printk("Max_image_index:%d\n", chrc->max_image_index);
	printk("DISPLAY:%d%s", chrc->display_count, (chrc->display_count > 0) ? ",0x" : "");
	print_hex((uint8_t *)chrc->displays, (chrc->display_count * sizeof(struct esl_disp_inf)));
	printk("SENSOR:%d%s", chrc->sensor_count, (chrc->sensor_count > 0) ? ",0x" : "");
	print_hex((uint8_t *)(uint8_t *)chrc->sensors,
		  (chrc->sensor_count * sizeof(struct esl_sensor_inf)));
	dump_sensor_inf(chrc->sensors, chrc->sensor_count);
	printk("LED:%d%s", chrc->led_count, (chrc->led_count > 0) ? ",0x" : "");
	print_hex((uint8_t *)chrc->led_type, chrc->led_count);
	dump_led_infs((uint8_t *)chrc->led_type, chrc->led_count);
	printk("PNPID:VID:0x%04x, PID:0x%04x\n", chrc->dis_pnp_id.pnp_vid,
	       chrc->dis_pnp_id.pnp_pid);
}

void esl_c_gatt_flag_set(uint8_t flag_idx, uint8_t set_unset)
{
	switch (flag_idx) {
	case 0:
		(set_unset == 1) ? SET_FLAG(read_disp_chrc) : UNSET_FLAG(read_disp_chrc);
		break;
	case 1:
		(set_unset == 1) ? SET_FLAG(read_img_chrc) : UNSET_FLAG(read_img_chrc);
		break;
	case 2:
		(set_unset == 1) ? SET_FLAG(read_sensor_chrc) : UNSET_FLAG(read_sensor_chrc);
		break;
	case 3:
		(set_unset == 1) ? SET_FLAG(read_led_chrc) : UNSET_FLAG(read_led_chrc);
		break;
	case 4:
		(set_unset == 1) ? SET_FLAG(read_chrc) : UNSET_FLAG(read_chrc);
		break;
	case 5:
		(set_unset == 1) ? SET_FLAG(write_chrc) : UNSET_FLAG(write_chrc);
		break;
	case 6:
		(set_unset == 1) ? SET_FLAG(esl_ots_select_flag) : UNSET_FLAG(esl_ots_select_flag);
		break;
	case 7:
		(set_unset == 1) ? SET_FLAG(esl_ots_write_flag) : UNSET_FLAG(esl_ots_write_flag);
		break;
	default:
		break;
	}
}

int esl_c_past(uint8_t conn_idx)
{
	int err = 0;
	bt_addr_le_t peer_addr;
	char peer_addr_str[BT_ADDR_LE_STR_LEN];
	char cur_peer_addr_str[BT_ADDR_LE_STR_LEN];

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		LOG_ERR("conn_idx %d out of range", conn_idx);
		return -EINVAL;
	}

	bt_addr_le_copy(&peer_addr, bt_conn_get_dst(esl_c_obj_l->conn[conn_idx]));
	bt_addr_le_to_str(&peer_addr, peer_addr_str, sizeof(peer_addr_str));
	for (size_t i = 0; i <= CONFIG_BT_ESL_AUTO_PAST_RETRY_TIME; i++) {
		bt_addr_le_t cur_peer_addr;

		bt_addr_le_copy(&cur_peer_addr, bt_conn_get_dst(esl_c_obj_l->conn[conn_idx]));
		bt_addr_le_to_str(&cur_peer_addr, cur_peer_addr_str, sizeof(cur_peer_addr_str));
		LOG_INF("PAST attempt %d %s  %s", i, peer_addr_str, cur_peer_addr_str);
		LOG_INF("check_ble_connection %d bt_addr_le_eq %d",
			check_ble_connection(esl_c_obj_l->conn[conn_idx]),
			bt_addr_le_eq(&peer_addr, &cur_peer_addr));
		CHECKIF((check_ble_connection(esl_c_obj_l->conn[conn_idx]) &&
			 bt_addr_le_eq(&peer_addr, &cur_peer_addr))) {
			if ((i == CONFIG_BT_ESL_AUTO_PAST_RETRY_TIME) &&
			    !IS_ENABLED(CONFIG_BT_ESL_AP_PTS)) {
				LOG_ERR("PAST time is over retry times %d",
					CONFIG_BT_ESL_AUTO_PAST_RETRY_TIME);
				peer_disconnect(esl_c_obj_l->conn[conn_idx]);
				return -EAGAIN;
			}

			/* 2026-07-21 밤: Telink 자체 AP 데모(app_ap.c:403)는 PAST의 Service_Data 필드로
			 * 0xff를 쓴다(BT_UUID_ESL_VAL=0x1857 아님). Nordic 레퍼런스 태그(esl.c)는 이 값을
			 * 검증 안 하지만 실제 Telink 태그 펌웨어는 검증할 수 있어 태그 쪽 값으로 맞춰 실기
			 * 확인 중. */
			err = bt_le_per_adv_set_info_transfer(adv_pawr, esl_c_obj_l->conn[conn_idx],
							      0xff);
			if (!err) {
				LOG_INF("PAST HCI complete: status 0x00 conn_idx %u", conn_idx);
				/* 2026-07-22 코드 대조로 확인: 전송 성공(err==0)해도 여기서
				 * break하지 않으면 루프가 RETRY_TIME까지 계속 재전송을
				 * 반복한다(최대 약 51초, CONFIG_BT_ESL_AUTO_PAST_RETRY_TIME=30
				 * x k_msleep 간격). Telink AP는 PAST를 한 번만 보내고 넘어가고,
				 * 태그의 PAST syncTimeout(2초)도 짧아 재전송이 무의미한데,
				 * GUI의 esl_configure 완료 대기(30초)보다 이 루프가 더 오래
				 * 걸려 매번 GUI가 먼저 포기하고 disc를 보내는 상황이 RTT로
				 * 재현됨(PAST 0~9까지 err 없이 계속 찍힘). 첫 성공 시 즉시
				 * 반환하도록 수정. */
				LOG_DBG("#PAST:1,%02d", conn_idx);
				return 0;
			}

			LOG_ERR("Send PAST %02d (err %d)", conn_idx, err);
			LOG_DBG("#PAST:0,%02d,%d", conn_idx, err);
			return err;
		} else {
			/* Previous PAST sent to Tag successful */
			if (i > 0) {
				err = 0;
			}

			break;
		}
	}

	return err;
}

int bt_esl_client_init(struct bt_esl_client *esl_c,
		       const struct bt_esl_client_init_param *esl_c_init)
{
	int err;

	err = esl_pawr_runtime_init();
	if (err != 0) {
		return err;
	}
	uint8_t empty_key[EAD_KEY_MATERIAL_LEN] = {0};
	struct k_work_queue_config pawr_q_config = {
		.name = "pawr_workq",
	};

	struct k_work_queue_config ap_config_q_config = {
		.name = "ap_config_workq",
	};

	if (!esl_c || !esl_c_init) {
		return -EINVAL;
	}

	sys_slist_init(&esl_c->scanned_tag_addr_list);
	esl_c->scan_one_shot = false;
	esl_c->current_esl_count = 0;
	esl_c->pending_unassociated_tag = -1;
	esl_c->acl_state = ATOMIC_INIT(0);
	esl_ap_security_level =
		IS_ENABLED(CONFIG_BT_ESL_SECURITY_ENABLED) ? BT_SECURITY_L2 : BT_SECURITY_L1;
	esl_c_obj_l = esl_c;
	esl_c_obj_l->esl_addr_start = (CONFIG_ESL_CLIENT_DEFAULT_GROUP_ID & 0xff) << 8 |
				      (CONFIG_ESL_CLIENT_DEFAULT_ESL_ID & 0xff);
	esl_c_settings_init();

	esl_c_sync_buffer_dummy_cmd_init();
	bt_conn_cb_register(&conn_callbacks);
	bt_gatt_cb_register(&gatt_callbacks);

	esl_c_scan_init();
	if (memcmp(esl_c->esl_ap_key.key_v, empty_key, EAD_KEY_MATERIAL_LEN) == 0) {
		LOG_DBG("ap_key is not set");
		err = bt_rand(esl_c->esl_ap_key.key_v, EAD_KEY_MATERIAL_LEN);
		LOG_INF("bt_rand ap_key (err %d)", err);
		esl_c_setting_ap_key_save();
	}

	LOG_HEXDUMP_DBG(esl_c->esl_ap_key.key_v, EAD_KEY_MATERIAL_LEN,
			"bt_esl_client_init esl_ap_key");

	abs_time_anchor = k_uptime_get_32();
	esl_c_write_wo_rsp = false;
	esl_init_randomizer(esl_c->esl_randomizer);
	bt_otc_init();
	/* PAwR workqueue init */
	k_work_queue_start(&pawr_work_q, pawr_wq_stack_area,
			   K_THREAD_STACK_SIZEOF(pawr_wq_stack_area), PAWR_WQ_PRIORITY,
			   &pawr_q_config);
	/* AP config workqueue init */
	k_work_queue_start(&ap_config_work_q, ap_config_wq_stack_area,
			   K_THREAD_STACK_SIZEOF(ap_config_wq_stack_area), AP_CONFIG_PRIORITY,
			   &ap_config_q_config);
	k_work_init(&esl_ap_sync_fill_buf_work.work, esl_ap_sync_fill_buf_work_fn);
	k_work_init_delayable(&esl_ap_config_work.work, esl_ap_config_work_fn);
	k_work_init_delayable(&esl_list_tag_work.work, esl_list_tag_work_fn);
	k_work_init_delayable(&esl_ap_pawr_work.work, esl_ap_pawr_work_fn);
	k_work_init(&esl_ap_resp_fill_buf_work, esl_ap_resp_fill_buf_work_fn);
	k_work_init(&esl_ap_resp_diag_work, esl_ap_resp_diag_work_fn);
#if defined(CONFIG_BT_ESL_TAG_STORAGE)
	k_work_init_delayable(&esl_tag_load_work.work, esl_tag_load_work_fn);
#endif
#if defined(CONFIG_BT_ESL_AP_AUTO_MODE)
	k_work_init_delayable(&esl_ots_write_img_work.work, esl_ots_write_img_work_fn);
	k_thread_create(&esl_auto_ap_connect_thread, esl_auto_ap_connect_thread_stack,
			K_THREAD_STACK_SIZEOF(esl_auto_ap_connect_thread_stack),
			esl_auto_ap_connect_work_fn, NULL, NULL, NULL,
			K_LOWEST_APPLICATION_THREAD_PRIO + 2, K_USER, K_NO_WAIT);
#endif /* CONFIG_BT_ESL_AP_AUTO_MODE */

	pawr_cbs.pawr_data_request = pawr_request;
	pawr_cbs.pawr_response = pawr_response;
	setup_pawr_adv();
	esl_start_pawr();

	discovery_work_init();

	esl_c_obj_l->cb = esl_c_init->cb;
	if (IS_ENABLED(CONFIG_BT_ESL_LED_INDICATION)) {
		(void)dk_leds_init();
		k_timer_start(&led_blink_timer, K_MSEC(BLINK_FREQ_MS / 2),
			      K_MSEC(BLINK_FREQ_MS / 2));
		dk_set_led(DK_LED1, 1);
	}

	return 0;
}
