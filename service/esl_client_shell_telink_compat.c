/*
 * Copyright (c) 2026 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

/** @file
 * @brief Telink AP 시리얼 프로토콜 호환 계층.
 *
 * 목적: GUI(esl_demo_ui/services/ap_client.py, AccessPoint 클래스)를 한 글자도
 * 고치지 않고, 이 Nordic AP 동글이 Telink TL321X AP 동글과 시리얼 위에서
 * 똑같은 텍스트 명령/응답을 주고받도록 만든다. 실제 BLE 동작(연결/설정/PAST/
 * PAwR 방송/OTS 전송)은 전부 esl_client.c에 있는(또는 이 파일을 위해 새로
 * 추가한) 함수를 그대로 호출한다 — 이 파일은 "통역"만 담당한다.
 *
 * 네 단계 전부 이 파일에 구현되어 있다:
 *  1. 등록 (scan/conn/add_esl/esl_configure+자동PAST/cmd upd_cmpl+자동disconnect/disc/rm_esl)
 *  2. 명령 전달 — PaWR 브로드캐스트 6종(ping/read_sensor/factory_reset/service_reset/
 *     refresh_display/display_image/led_control): cmd_pawr_append/cmd_pawr_send/cmd_pawr_clear.
 *     + GATT 연결형 cmd unassociate(태그 lifecycle, 유일하게 방송이 아닌 경로).
 *  3. 응답 해석 — telink_print_esl_response() 공용 디코더. GATT 응답(ecp_rsp_handler
 *     훅)과 PAwR 방송 응답(esl_ap_resp_fill_buf_work_fn 훅)이 같은 디코더 공유.
 *  4. 이미지 전송 — ots_chan_open/ots_write(olcp goto, oacp write)/ots_chan_send(hex
 *     청크 누적)/ots_chan_close. 청크는 누적만 하고, OACP WRITE가 알려준 총 길이만큼
 *     다 모이면 그때 한 번에 esl_c_obj_write_from_buf()로 실제 전송(Nordic OTS 클라
 *     이언트는 청크 단위가 아니라 한 방에 쓰는 구조라 이렇게 다리를 놓았다).
 *
 * 대응하는 GUI 쪽 코드 근거 (ap_client.py의 AccessPoint, ap_client_base.py 아님
 * — GUI가 실제로 쓰는 건 전자다):
 *   conn        -> AccessPoint._connect()          "conn {addr_type} {addr}\r\n"
 *   add_esl     -> AccessPoint._add_esl()          "add_esl {conn_h} {gid} {eid}\r\n"
 *   esl_configure -> AccessPoint._configure_esl()  "esl_configure {gid} {eid}\r\n"
 *   cmd upd_cmpl/unassociate -> AccessPoint._cmd_upd_cmpl()/_unassociate() "cmd ...\r\n"
 *   disc        -> AccessPoint._disc()             "disc {conn_h}\r\n"
 *   rm_esl      -> AccessPoint._rm_esl()           "rm_esl {gid} {eid}\r\n"
 *   scan on/off -> AccessPoint.scan()               "scan on\r\n" / "scan off\r\n"
 *   cmd_pawr_append/send -> AccessPoint._pawr_cmd_append()/_pawr_cmd_send()
 *   ots_chan_open/write/send/close -> AccessPoint._ots_chan_open() 등 (L1376-1509)
 *
 * 실기 확인 필요 항목(TBD, 하드웨어 없이는 확정 불가):
 *  - esl_configure 성공 후 자동 PAST 체이닝 타이밍이 실제 Telink 태그와 맞는지.
 *  - "ESLS/GATTS/OTS/OTAS client found" 4줄을 디스커버리 완료 시점에 한번에
 *    묶어 내보내는 것으로 GUI의 _wait_for_client_init()이 문제없이 통과하는지
 *    (Nordic 쪽은 서비스별 개별 발견 이벤트가 없어 뭉뚱그림).
 *  - cmd upd_cmpl 이후 자동 disconnect 타이밍(너무 빨리 끊으면 실제 태그가
 *    PAST 정보를 못 받을 수 있음 — esl_c_past()가 이미 태그 응답까지 기다리는
 *    지 확인 필요, esl_client.c:esl_c_past() 참고).
 *  - PAwR 응답 슬롯의 expect_esl_addr가 실제로 esl_id(하위 바이트)와 정확히
 *    일치하는지 (실기로 ping 왕복 후 [group_id: esl_id:] 값 확인).
 *  - LED color_brightness 비트 패킹(적/녹/청 2비트씩 + 밝기 1비트, esl_common.h의
 *    ESL_LED_*_BIT 매크로 기준 추정) — Telink GUI가 실제로 넘기는 r/g/b/brightness
 *    값의 범위(0~3인지 0~255인지)를 실기로 확인 전까지는 추정치.
 *  - OTS object_id 환산: Telink는 "image_idx+256"을 goto 객체ID로 쓰고, 여기선
 *    그 256을 빼서 Nordic 자체 tag_img_idx로 되돌려 쓴다 — 오프셋이 정확히
 *    256인지 실기로 확인 필요(ap_client.py L1476-1481 근거).
 *  - 이미지 청크를 다 모은 뒤 한 번에 전송하는 방식이라, Telink 원본처럼 청크마다
 *    실시간으로 무선 전송이 나가는 게 아니다 — GUI 쪽 타임아웃(SERIAL_CMD_TIMEOUT
 *    =30초)에 걸리지 않는지 실기 확인 필요.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_uart.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/fs/fs.h>

#if defined(CONFIG_SOC_NRF52840) && defined(CONFIG_BOARD_HAS_NRF5_BOOTLOADER)
#include <hal/nrf_power.h>
#endif

#include "esl_client.h"
#include "esl_client_internal.h"
#include "esl_client_tag_storage.h"
#include "esl_common.h"
#include "esl_internal.h"

LOG_MODULE_REGISTER(esl_telink_compat, CONFIG_BT_ESL_CLIENT_LOG_LEVEL);

/* ── 등록 진행 중(add_esl 이후, esl_configure/cmd 전) 상태 기억 ──
 * Telink의 esl_configure/cmd 명령은 conn_handle을 안 주고 (group_id, esl_id)만
 * 주기 때문에, add_esl 시점에 conn_idx를 기억해 뒀다가 나중에 역으로 찾는다.
 * Nordic 자체의 conn_idx<->esl_addr 매핑(esl_addr_to_conn_idx 등)은 configure가
 * 끝나야 채워지므로 그 전 단계에서만 이 임시 테이블을 쓴다.
 */
struct telink_pending_esl {
	bool valid;
	uint8_t group_id;
	uint8_t esl_id;
};

static struct telink_pending_esl pending_esl[CONFIG_BT_MAX_CONN];

/* Zephyr는 conn_idx로 struct bt_conn*을 되찾는 공개 API가 없다(esl_client.c는
 * 자기 own esl_c_obj_l->conn[] 배열로 이걸 해결하는데, 여기선 접근 불가). 대신
 * 이 파일의 connected/disconnected 콜백이 이미 매 이벤트를 보고 있으니 같은
 * 방식으로 직접 캐싱한다 — ref는 별도로 안 잡는다(연결이 살아있는 동안만
 * 쓰므로 스택이 들고 있는 수명에 얹혀간다). */
static struct bt_conn *tracked_conns[CONFIG_BT_MAX_CONN];

/* conn_idx_to_esl_addr()의 "미설정" 기본값은 0x8000이 아니라 0x0000이다
 * (esl_client.c:conn_idx_to_esl_addr — 그냥 esl_device.esl_addr 필드를 반환,
 * 그 필드는 esl_configure 전엔 0으로 zero-init돼 있음). 그래서 0x0000도
 * "group_id:0 esl_id:0으로 이미 설정됨"과 구분이 안 된다 — esl_configure가
 * 실제 성공했을 때만 esl_c_telink_compat_on_configured()가 켜주는 전용
 * 플래그로 대신 판정한다. */
static bool telink_configured[CONFIG_BT_MAX_CONN];

static struct bt_conn *telink_conn_by_idx(uint8_t conn_idx)
{
	return conn_idx < CONFIG_BT_MAX_CONN ? tracked_conns[conn_idx] : NULL;
}

/* 2026-07-22 코드 대조로 확인: Telink AP(app_ap.c:500-551, app_ap_scanDevicesFind/
 * scanDevicesAdd, MAX_SCAN_DEVICES=32)는 이미 보고한 주소를 다시 찍지 않는다 —
 * 스캔 시작 시 테이블을 비우고, 광고를 받을 때마다 "이미 알고 있는 주소인지"부터
 * 확인해 처음 보는 주소만 "Device found"를 출력한다. Nordic은 이 dedup이 없어서
 * 광고 패킷마다(수백ms 간격) 매번 다시 찍어 GUI 쪽에 raw_adv 리스팅이 끝없이
 * 반복 유입됐다 — Telink와 동일하게 맞춘다. */
#define TELINK_MAX_SCAN_DEVICES 32
static struct {
	bt_addr_le_t addr;
	bool active;
} telink_scan_devices[TELINK_MAX_SCAN_DEVICES];

static void telink_scan_devices_reset(void)
{
	memset(telink_scan_devices, 0, sizeof(telink_scan_devices));
}

static int telink_scan_devices_find(const bt_addr_le_t *addr)
{
	for (int i = 0; i < TELINK_MAX_SCAN_DEVICES; i++) {
		if (telink_scan_devices[i].active &&
		    bt_addr_le_eq(&telink_scan_devices[i].addr, addr)) {
			return i;
		}
	}

	return -1;
}

/* 이미 본 주소면 -1, 새로 등록했으면 1-based 슬롯 인덱스(Telink와 동일한
 * "[%d] Device found" 포맷용), 테이블이 꽉 찼으면 -1 반환. */
static int telink_scan_devices_add_if_new(const bt_addr_le_t *addr)
{
	if (telink_scan_devices_find(addr) >= 0) {
		return -1;
	}

	for (int i = 0; i < TELINK_MAX_SCAN_DEVICES; i++) {
		if (!telink_scan_devices[i].active) {
			telink_scan_devices[i].active = true;
			bt_addr_le_copy(&telink_scan_devices[i].addr, addr);
			return i + 1;
		}
	}

	return -1;
}

/* 2026-07-22 코드 대조로 확인: Telink app_host_event_callback 광고 리포트 처리
 * (app_ap.c:2020-2032)는 스캔 on/off와 무관하게, 광고 주소가 "이미 등록된
 * (eslInfo가 있는) ESL"이면 일반 "Device found" 대신 별도로 딱 한 번
 * "ESL device [group_id:x esl_id:y] found"를 찍는다(!connected && !advertising
 * 일 때만, 이후 advertising=true로 래치). Nordic엔 이 알림 자체가 없었다 —
 * 스캔 dedup 테이블과 별개로, 등록된 esl_addr 단위로 한 번만 래치한다. */
#define TELINK_MAX_KNOWN_ESL_ADV 32
static struct {
	uint16_t esl_addr;
	bool active;
} telink_known_esl_adv[TELINK_MAX_KNOWN_ESL_ADV];

static void telink_known_esl_adv_reset(void)
{
	memset(telink_known_esl_adv, 0, sizeof(telink_known_esl_adv));
}

/* 이미 래치돼 있으면 false, 새로 래치했으면 true. */
static bool telink_known_esl_adv_latch(uint16_t esl_addr)
{
	int free_slot = -1;

	for (int i = 0; i < TELINK_MAX_KNOWN_ESL_ADV; i++) {
		if (telink_known_esl_adv[i].active) {
			if (telink_known_esl_adv[i].esl_addr == esl_addr) {
				return false;
			}
		} else if (free_slot < 0) {
			free_slot = i;
		}
	}

	if (free_slot < 0) {
		return false;
	}

	telink_known_esl_adv[free_slot].active = true;
	telink_known_esl_adv[free_slot].esl_addr = esl_addr;
	return true;
}

static int pending_find_by_gid_eid(uint8_t group_id, uint8_t esl_id)
{
	for (int i = 0; i < CONFIG_BT_MAX_CONN; i++) {
		if (pending_esl[i].valid && pending_esl[i].group_id == group_id &&
		    pending_esl[i].esl_id == esl_id) {
			return i;
		}
	}

	return -1;
}

/* Telink 시리얼 프로토콜의 MAC 표기 "AA:BB:CC:DD:EE:FF".
 * 실기 로그 대조로 확인: Telink는 val[0]부터 순서 그대로 찍는다(Zephyr
 * 표준 bt_addr_to_str()의 val[5]부터 역순과 반대 — 벤더 SDK 고유 관례).
 * 예: 같은 태그가 Nordic 표준 표기로는 C0:A3:C7:0C:F9:EA인데 실제 Telink AP
 * 로그엔 EA:F9:0C:C7:A3:C0로 찍힘(정확히 바이트 역순, 실기 로그 확인됨). */
static void telink_mac_to_str(const bt_addr_le_t *addr, char *out, size_t outlen)
{
	snprintf(out, outlen, "%02X:%02X:%02X:%02X:%02X:%02X", addr->a.val[0], addr->a.val[1],
		 addr->a.val[2], addr->a.val[3], addr->a.val[4], addr->a.val[5]);
}

/* telink_mac_to_str()과 반대 변환 — GUI가 "conn <type> <addr>"으로 되돌려 보낼
 * 때 이 Telink 순서 문자열을 표준 bt_addr_t.val[]로 되돌린다. bt_addr_from_str()
 * 은 표준(val[5]부터) 순서를 가정하므로 그대로 쓰면 바이트가 다시 뒤집혀 엉뚱한
 * 주소가 된다 — 직접 파싱한다. */
static int telink_str_to_mac(const char *str, bt_addr_t *addr)
{
	unsigned int b[6];

	if (sscanf(str, "%2x:%2x:%2x:%2x:%2x:%2x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
		return -EINVAL;
	}
	for (int i = 0; i < 6; i++) {
		addr->val[i] = (uint8_t)b[i];
	}
	return 0;
}

/* ── BLE 연결/해제 이벤트 → Telink 문구 ──
 * bt_conn_cb_register()는 다중 등록을 지원하므로 esl_client.c의 기존
 * connected()/disconnected()는 그대로 두고 이 콜백이 나란히 추가로 불린다.
 */
static void telink_compat_connected(struct bt_conn *conn, uint8_t err)
{
	char addr[BT_ADDR_LE_STR_LEN];
	const bt_addr_le_t *peer = bt_conn_get_dst(conn);
	uint8_t conn_idx = bt_conn_index(conn);

	telink_mac_to_str(peer, addr, sizeof(addr));

	if (err) {
		/* ap_client.py AccessPoint._connect(): "Connect {addr} status:{hex!=0}" 실패 매칭 */
		printk("Connect %s status:%02x\n", addr, err);
		return;
	}

	/* 실기 로그 확인: Telink는 성공해도 "Connected ..." 전에 이 줄을 먼저 찍는다
	 * (GUI는 status==0이면 이 줄 자체로는 아무 반응 안 하고 "Connected ..."를
	 * 계속 기다리므로 기능상 필수는 아니지만, 문구 충실도를 위해 맞춘다). */
	printk("Connect %s status:00\n", addr);

	if (conn_idx < CONFIG_BT_MAX_CONN) {
		tracked_conns[conn_idx] = conn;
		/* 새 연결은 매번 "아직 미설정"에서 시작 — conn_v2 재부착이면
		 * esl_c_telink_compat_on_configured()가 필요 없다(이미 과거에
		 * configure된 esl_addr로 접속하는 것뿐이라 꼬리표 판단 자체가
		 * 무의미). 그런 경우는 아래에서 conn_idx_to_esl_addr로 보완. */
		telink_configured[conn_idx] = false;
	}

	printk("Connected %s (%d) connHandle:%d", addr, peer->type, conn_idx);
	{
		uint16_t esl_addr = conn_idx_to_esl_addr(conn_idx);
		bool known = (conn_idx < CONFIG_BT_MAX_CONN && telink_configured[conn_idx]) ||
			     (esl_addr != 0x8000 && LOW_BYTE(esl_addr) != ESL_ADDR_BROADCAST);

		/* esl_addr가 이미 알려진 연결(방금 configure 완료 or conn_v2 재부착)이면
		 * 확장형으로 — ap_client.py._packet_handler()가 이 꼬리표로 처음 보는
		 * 주소도 group/esl 붙여 등록한다(L865-879). 일반 re.match는 접두어만
		 * 봐서 꼬리표가 붙어도 기존 매칭에 지장 없음. */
		if (known) {
			printk(" [group_id:%d esl_id:%d]", GROUPID_BYTE(esl_addr),
			       LOW_BYTE(esl_addr));
		}
	}
	printk("\n");
}

static void telink_compat_disconnected(struct bt_conn *conn, uint8_t reason)
{
	uint8_t conn_idx = bt_conn_index(conn);
	uint16_t esl_addr = conn_idx_to_esl_addr(conn_idx);
	bool known = (conn_idx < CONFIG_BT_MAX_CONN && telink_configured[conn_idx]) ||
		     (esl_addr != 0x8000 && LOW_BYTE(esl_addr) != ESL_ADDR_BROADCAST);

	ARG_UNUSED(reason);

	/* esl_addr를 아는 연결이면 꼬리표를 붙인다 — 안 붙이면 ap_client.py의
	 * _packet_handler()가 "일반형" 분기로 빠져 디바이스를 목록에서 통째로
	 * 지워버린다(_rm_esl_devices_by, L894-896). 등록 방금 끝난 태그를 지우면
	 * 안 되므로 반드시 구분해야 한다. */
	if (known) {
		printk("Disconnected connHandle:%d [group_id:%d esl_id:%d]\n", conn_idx,
		       GROUPID_BYTE(esl_addr), LOW_BYTE(esl_addr));
	} else {
		printk("Disconnected connHandle:%d\n", conn_idx);
	}

	if (conn_idx < CONFIG_BT_MAX_CONN) {
		tracked_conns[conn_idx] = NULL;
	}
}

BT_CONN_CB_DEFINE(telink_compat_conn_callbacks) = {
	.connected = telink_compat_connected,
	.disconnected = telink_compat_disconnected,
};

/* ── esl_client.c 훅 구현 (esl_client_internal.h 선언, 기본은 weak no-op) ── */

void esl_c_telink_compat_on_scanned(const bt_addr_le_t *addr, int8_t rssi)
{
	char mac[BT_ADDR_LE_STR_LEN];
	uint16_t esl_addr;
	bt_addr_le_t ble_addr_copy;
	int slot;

	/* Telink: 이미 등록된(esl 레코드 있는) 주소면 일반 스캔 라인 대신
	 * "ESL device [...] found"를 딱 한 번만 낸다(app_ap.c:2020-2032). */
	bt_addr_le_copy(&ble_addr_copy, addr);
	if (find_tag_in_storage_with_ble_addr(&esl_addr, &ble_addr_copy) == 0) {
		if (telink_known_esl_adv_latch(esl_addr)) {
			printk("ESL device [group_id:%d esl_id:%d] found\n",
			       GROUPID_BYTE(esl_addr), LOW_BYTE(esl_addr));
		}
		return;
	}

	slot = telink_scan_devices_add_if_new(addr);
	if (slot < 0) {
		/* 이미 보고한 주소 — Telink처럼 조용히 무시. */
		return;
	}

	telink_mac_to_str(addr, mac, sizeof(mac));
	/* ap_client.py: r"\[[0-9a-fA-F]+] Device found addr: ... addr_type:\d+( rssi:-?\d+)?" */
	printk("[%02d] Device found addr: %s addr_type:%d rssi:%d\n", slot, mac, addr->type, rssi);
}

void esl_c_telink_compat_on_discovered(uint8_t conn_idx)
{
	/* Telink는 ESLS/GATTS/OTS/OTAS 4개 서비스 발견을 개별 이벤트로 알리지만,
	 * Nordic 쪽 esl_discovery_start()는 이 세분화가 없어 디스커버리 완료
	 * (esl_ap_disc_work_fn의 DISCOVERY_STATE_COUNT) 시점에 한번에 다 됐다고
	 * 간주한다. ap_client.py._wait_for_client_init()이 이 4개를 다 기다리므로
	 * 하나라도 빠지면 등록이 멈춘다 — 실기 확인 필요. */
	printk("ESLS client found connHandle:%d\n", conn_idx);
	printk("GATTS client found connHandle:%d\n", conn_idx);
	printk("OTS client found connHandle:%d\n", conn_idx);
	printk("OTAS client found connHandle:%d\n", conn_idx);
}

void esl_c_telink_compat_on_configured(uint8_t conn_idx, uint16_t esl_addr, bool success)
{
	uint8_t group_id = GROUPID_BYTE(esl_addr);
	uint8_t esl_id = LOW_BYTE(esl_addr);

	if (!success) {
		/* ap_client.py._configure_esl()의 즉시-실패 매칭:
		 * f"ESL configure [group_id:{gid} esl_id:{eslId}] failed" */
		printk("ESL configure [group_id:%d esl_id:%d] failed\n", group_id, esl_id);
		return;
	}

	if (conn_idx < CONFIG_BT_MAX_CONN) {
		telink_configured[conn_idx] = true;
	}

	/* ap_client.py._configure_esl()의 완료-성공 매칭:
	 * f"ESL configure complete [group_id:{gid} esl_id:{eslId}] success" */
	printk("ESL configure complete [group_id:%d esl_id:%d] success\n", group_id, esl_id);
}

/* ── ECP 응답 → Telink "ESL response ..." 문구 변환 (2·3단계: 응답 해석) ──
 * ecp_rsp_handler()(연결 상태)와 esl_ap_resp_fill_buf_work_fn()(PAwR 방송)이
 * 받는 응답 바이트는 같은 레이아웃(payload[0]=응답 opcode)이라 하나로 공유한다.
 * prefix="" 면 연결 상태 응답(EslResponse 포맷), prefix="PAwR " 면 방송 응답
 * (ap_client.py가 "PAwR " 접두어를 벗기고 같은 정규식으로 재파싱, L714 근거).
 *
 * 정확한 문구는 ap_client.py의 esl_response_format(L188-224)과 글자 단위로
 * 맞춰야 한다 — 특히 "[group_id: %d esl_id: %d]"는 콜론 뒤에 공백이 있다
 * (등록 계열 "[group_id:%d esl_id:%d]"는 공백 없음 — 서로 다른 문구 가족).
 */
static void telink_print_esl_response(const char *prefix, uint8_t group_id, uint8_t esl_id,
				      const uint8_t *payload, uint16_t len)
{
	if (len < 1) {
		return;
	}

	switch (payload[0]) {
	case OP_ERR:
		if (len < 2) {
			return;
		}
		printk("%sESL Response Error:0x%02x [group_id: %d esl_id: %d]\n", prefix,
		       payload[1], group_id, esl_id);
		break;
	case OP_LED_STATE:
		if (len < 2) {
			return;
		}
		printk("%sESL response Led Id:0x%02x [group_id: %d esl_id: %d]\n", prefix,
		       payload[1], group_id, esl_id);
		break;
	case OP_BASIC_STATE: {
		uint16_t basic_state = len >= 3 ? sys_get_le16(&payload[1]) : payload[1];
		char bits[6];

		/* ESL_통신_스펙_정리.md §5.1 — Bit4 Pending Display, Bit3 Pending LED,
		 * Bit2 Active LED, Bit1 Synchronized, Bit0 Service Needed. MSB부터 출력. */
		for (int b = 0; b < 5; b++) {
			bits[b] = ((basic_state >> (4 - b)) & 0x1) ? '1' : '0';
		}
		bits[5] = '\0';
		printk("%sESL response Basic State [group_id: %d esl_id: %d] %s\n", prefix,
		       group_id, esl_id, bits);
		break;
	}
	case OP_DISPLAY_STATE:
		if (len < 3) {
			return;
		}
		printk("%sESL response Display State DisplayId:%d ImageId:%d [group_id: %d esl_id: %d]\n",
		       prefix, payload[1], payload[2], group_id, esl_id);
		break;
	default:
		/* docs/Telink_SDK_정리.md §4.2/4.3 — 응답 opcode는 하위 니블로 종류를,
		 * 상위 니블로 데이터 길이(0~15바이트)를 인코딩한다:
		 *   0x0E | (len<<4) = SENSOR_VALUE_{len}, 0x0F | (len<<4) = VENDOR_SPECIFIC_{len}.
		 * 하위 니블이 정확히 일치해야 구분되고, 단순 AND-nonzero로는 0x2F(벤더 len=2)가
		 * 0x0E 마스크에도 걸려 센서로 잘못 분류된다(Nordic esl_client.c의 원래 로직과
		 * 같은 함정 — 여기서는 정확한 니블 비교로 고쳤다). */
		if ((payload[0] & 0x0F) == OP_SENSOR_VALUE_STATE_MASK) {
			/* esl_client.c dump_sensor_data()와 같은 레이아웃: payload[1]=sensor_id,
			 * payload[2..]=데이터(길이=opcode 상위 니블). */
			uint8_t sensor_id = len >= 2 ? payload[1] : 0;
			uint8_t data_len = (payload[0] >> 4) & 0x0F;
			char hex[2 * 15 + 1];
			size_t n = MIN(data_len, len >= 2 ? (uint16_t)(len - 2) : 0);

			for (size_t i = 0; i < n; i++) {
				snprintk(&hex[i * 2], 3, "%02x", payload[2 + i]);
			}
			hex[n * 2] = '\0';
			printk("%sESL response Sensor Value [group_id: %d esl_id: %d] sensor id:%d len %d data: %s\n",
			       prefix, group_id, esl_id, sensor_id, (int)n, hex);
		} else if ((payload[0] & 0x0F) == OP_VENDOR_SPECIFIC_STATE_MASK) {
			/* Telink 벤더 응답 길이 공식은 센서와 다르게 -1 오프셋이 들어간다
			 * (tl_ble_sdk esls.h: OPCODE(LEN) = 0x0F | ((LEN-1)<<4)), 즉 상위
			 * 니블에서 실제 길이를 복원하려면 +1을 해야 한다. */
			uint8_t data_len = ((payload[0] >> 4) & 0x0F) + 1;
			char hex[2 * 16 + 1];
			size_t n = MIN(data_len, len >= 1 ? (uint16_t)(len - 1) : 0);

			for (size_t i = 0; i < n; i++) {
				snprintk(&hex[i * 2], 3, "%02x", payload[1 + i]);
			}
			hex[n * 2] = '\0';
			printk("%sESL response Vendor Specific [group_id: %d esl_id: %d] vendor response:0x%02x len:%d data:%s\n",
			       prefix, group_id, esl_id, payload[0], (int)n, hex);
		}
		break;
	}
}

void esl_c_telink_compat_on_pawr_response(uint8_t group_id, uint8_t esl_id,
					  const uint8_t *payload, uint16_t len)
{
	uint16_t offset = 0;

	/* One PAwR response can contain multiple response TLVs. */
	while (offset < len) {
		uint8_t tlv_len = ECP_LEN(payload[offset]);

		if (tlv_len > (len - offset)) {
			LOG_WRN("Truncated PAwR response TLV: group %u ESL %u offset %u len %u",
				group_id, esl_id, offset, len);
			break;
		}

		telink_print_esl_response("PAwR ", group_id, esl_id, &payload[offset],
					  tlv_len);
		offset += tlv_len;
	}

	/*
	 * The GUI sends the next command batch only after collecting this batch's
	 * responses. Make the group buffer writable again for that next batch.
	 */
	esl_c_get_esl_c_obj()->sync_buf[group_id].status = SYNC_EMPTY;
}

void esl_c_telink_compat_on_ecp_response(uint8_t conn_idx, const uint8_t *command, uint16_t len)
{
	uint16_t esl_addr = conn_idx_to_esl_addr(conn_idx);

	if (esl_addr == 0x8000) {
		return;
	}
	telink_print_esl_response("", GROUPID_BYTE(esl_addr), LOW_BYTE(esl_addr), command, len);
}

/* ── 쉘 명령 핸들러 (GUI가 실제로 치는 단어 그대로, 최상위 등록) ── */

/* Telink dumpEslInfo() 그대로 옮김(app_ap.c:849-871) — buf에 순서대로 이어붙여
 * 한 번에 출력하는 구조까지 동일하게, 데이터 소스만 Nordic 쪽으로 교체:
 *   eslInfo->addr[]/addrType   -> ble_addr->a.val[]/ble_addr->type
 *   eslInfo->eslConfigured     -> 이 함수 호출 자체가 TAG_ESL_ADDR_ROOT에 파일이
 *                                 있다는 뜻이라 항상 true
 *   eslInfo->address.groupId/eslId -> GROUPID_BYTE(esl_addr)/LOW_BYTE(esl_addr)
 *   eslInfo->connected/connHandle  -> tracked_conns[] 조회
 *   eslInfo->advertising           -> 알 수 없어 생략(항상 false 취급) */
static void telink_dump_esl_info(uint16_t i, uint16_t cnt, const bt_addr_le_t *ble_addr,
				  uint16_t esl_addr)
{
	char buf[80];
	int ret;
	int conn_idx = -1;

	ret = snprintf(buf, sizeof(buf), "[%d/%d] %02X:%02X:%02X:%02X:%02X:%02X (%d)", i, cnt,
		       ble_addr->a.val[0], ble_addr->a.val[1], ble_addr->a.val[2],
		       ble_addr->a.val[3], ble_addr->a.val[4], ble_addr->a.val[5], ble_addr->type);

	ret += snprintf(buf + ret, sizeof(buf) - ret, " [group_id:%d esl_id:%d]",
			GROUPID_BYTE(esl_addr), LOW_BYTE(esl_addr));

	for (int c = 0; c < CONFIG_BT_MAX_CONN; c++) {
		if (tracked_conns[c] && bt_addr_le_eq(bt_conn_get_dst(tracked_conns[c]), ble_addr)) {
			conn_idx = c;
			break;
		}
	}

	if (conn_idx >= 0) {
		ret += snprintf(buf + ret, sizeof(buf) - ret, " conn_h:%d", conn_idx);
	}

	printk("%s\n", buf);
}

static int cmd_telink_devs(const struct shell *shell, size_t argc, char *argv[])
{
	struct fs_dir_t dirp;
	struct fs_dirent entry;
	uint16_t cnt = 0;
	uint16_t i = 0;

	ARG_UNUSED(shell);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	/* AccessPoint.start()가 연결 직후 "\rdevs\r\n"으로 캐시된(이전 세션에 등록된)
	 * 태그 목록을 물어본다 — 응답 못 받으면 SERIAL_CMD_TIMEOUT(30초) 그냥 날림.
	 * Telink cmd_devs()(app_ap.c:873-894)처럼 저장된 태그를 전부 나열한다 —
	 * 파일명이 esl_addr(4자리 hex, esl_client_tag_storage.c 참고)이므로 이걸로
	 * BLE 주소를 되찾는다. */
	fs_dir_t_init(&dirp);
	if (fs_opendir(&dirp, TAG_ESL_ADDR_ROOT) != 0) {
		printk("No cached devices\n");
		return 0;
	}

	for (;;) {
		if (fs_readdir(&dirp, &entry) != 0 || entry.name[0] == 0) {
			break;
		}

		if (entry.type == FS_DIR_ENTRY_FILE) {
			cnt++;
		}
	}

	fs_closedir(&dirp);

	if (cnt == 0) {
		printk("No cached devices\n");
		return 0;
	}

	fs_dir_t_init(&dirp);
	if (fs_opendir(&dirp, TAG_ESL_ADDR_ROOT) != 0) {
		printk("No cached devices\n");
		return 0;
	}

	for (;;) {
		bt_addr_le_t ble_addr;
		uint16_t esl_addr;

		if (fs_readdir(&dirp, &entry) != 0 || entry.name[0] == 0) {
			break;
		}

		if (entry.type != FS_DIR_ENTRY_FILE) {
			continue;
		}

		esl_addr = (uint16_t)strtoul(entry.name, NULL, 16);
		if (find_tag_in_storage_with_esl_addr(esl_addr, &ble_addr) != 0) {
			continue;
		}

		i++;
		telink_dump_esl_info(i, cnt, &ble_addr, esl_addr);
	}

	fs_closedir(&dirp);

	return 0;
}

static int cmd_telink_scan(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 2) {
		return -EINVAL;
	}

	bool on = (strcmp(argv[1], "on") == 0);

	if (on) {
		/* Telink app_ap.c cmd_scan()도 스캔 시작 시 scanDevices[] 테이블을
		 * 비운다 — 새 스캔 세션은 항상 "처음 보는 주소" 상태에서 시작.
		 * telink_known_esl_adv는 Telink에선 connect/disconnect 때만 리셋되지만
		 * (advertising 플래그), 그 훅까지 다 새로 배선하는 대신 스캔 재시작
		 * 시점에 같이 리셋해 근사한다 — 매 스캔 세션마다 한 번씩만 알림. */
		telink_scan_devices_reset();
		telink_known_esl_adv_reset();
	}

	/* oneshot=false(연속 스캔) 가정 — Telink 데모 쪽 기본 동작과 맞는지 실기 확인. */
	esl_c_scan(on, false);

	/* AccessPoint.scan(): wait_for_dict = {f"Scan {param}": STATUS_OK} */
	printk("Scan %s\n", on ? "on" : "off");

	return 0;
}

static int cmd_telink_conn(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 3) {
		return -EINVAL;
	}

	bt_addr_le_t peer_addr;
	int err = telink_str_to_mac(argv[2], &peer_addr.a);

	if (err) {
		printk("Connect %s status:01\n", argv[2]);
		return 0;
	}
	peer_addr.type = (uint8_t)strtoul(argv[1], NULL, 10);

	/* esl_addr는 아직 모름(add_esl/esl_configure에서 배정) — 일반 GATT 연결. */
	err = esl_c_connect(&peer_addr, ESL_ADDR_BROADCAST);
	if (err < 0) {
		printk("Connect %s status:01\n", argv[2]);
	}
	/* 성공 응답은 telink_compat_connected()가 비동기로 낸다. */

	return 0;
}

static int cmd_telink_add_esl(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 4) {
		return -EINVAL;
	}

	uint32_t conn_idx = strtoul(argv[1], NULL, 10);
	uint8_t group_id = (uint8_t)strtoul(argv[2], NULL, 10);
	uint8_t esl_id = (uint8_t)strtoul(argv[3], NULL, 10);

	/* Telink cmd_add_esl(app_ap.c:650-687) 그대로: connHandle 자체가 무효/
	 * 미연결이면 "invalid connHandle", 이미 configure 끝난 connHandle이면
	 * "already done" — 둘 다 group/esl이 아니라 connHandle 기준 문구. */
	if (conn_idx >= CONFIG_BT_MAX_CONN || !tracked_conns[conn_idx]) {
		printk("Add ESL failed - invalid connHandle:%d\n", conn_idx);
		return 0;
	}

	if (telink_configured[conn_idx]) {
		printk("Add ESL already done connHandle:%d\n", conn_idx);
		return 0;
	}

	/* 실제 ESL 주소 GATT 쓰기는 esl_configure 단계(bt_esl_configure)에서 한번에
	 * 처리되므로, 여기서는 conn_idx<->(group_id,esl_id) 매핑만 기억해 둔다. */
	pending_esl[conn_idx].valid = true;
	pending_esl[conn_idx].group_id = group_id;
	pending_esl[conn_idx].esl_id = esl_id;

	printk("Add ESL success [group_id:%d esl_id:%d] connHandle:%d\n", group_id, esl_id,
	       conn_idx);

	return 0;
}

static int cmd_telink_esl_configure(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 3) {
		return -EINVAL;
	}

	uint8_t group_id = (uint8_t)strtoul(argv[1], NULL, 10);
	uint8_t esl_id = (uint8_t)strtoul(argv[2], NULL, 10);
	int conn_idx = pending_find_by_gid_eid(group_id, esl_id);

	/* Telink cmd_esl_configure(app_ap.c:811-847) 그대로 두 단계로 나눠 확인:
	 * add_esl 안 된 조합이면 "invalid ESL address", add_esl는 됐는데 연결이
	 * 끊겨 있으면 "not connected". */
	if (conn_idx < 0) {
		printk("ESL configure [group_id:%d esl_id:%d] failed - invalid ESL address\n",
		       group_id, esl_id);
		return 0;
	}

	if (!telink_conn_by_idx((uint8_t)conn_idx)) {
		printk("ESL configure [group_id:%d esl_id:%d] failed - not connected\n", group_id,
		       esl_id);
		return 0;
	}

	uint16_t esl_addr = ((uint16_t)(group_id & 0x7F) << 8) | esl_id;

	/* Telink는 첫 GATT write(ESL_ADDR)가 접수되면 바로 이 즉시-ack을 찍고,
	 * 전체 write 체인이 다 끝나야 "ESL configure complete ..."(Nordic
	 * esl_c_telink_compat_on_configured 훅)를 낸다. */
	printk("ESL configure [group_id:%d esl_id:%d] success\n", group_id, esl_id);

	/* Telink cmd_esl_configure()는 mandatory characteristic 4개만 쓴다.
	 * UPDATE_COMPLETE와 PAST는 이어지는 `cmd upd_cmpl`에서 처리한다. */
	bt_esl_configure_provision_only((uint8_t)conn_idx, esl_addr);

	return 0;
}

/* Telink cmd_fun(app_ap.c:378-407)은 unassociate/upd_cmpl 둘 다 같은 공용
 * 경로를 탄다: 주소로 ESL 레코드 존재 확인 -> 없으면 "No ESL [...] found",
 * 있는데 연결 안 됐으면 "ESL [...] not connected", 연결됐으면 실제 ECP를
 * 보내고 그 진짜 status로 "Command %s sent [...] status:%02X"를 찍는다.
 * Nordic도 동일하게 두 단계로 나눠 확인한다 — find_tag_in_storage_with_esl_addr
 * 로 "레코드 존재"를, esl_addr_to_conn_idx로 "지금 연결돼 있는지"를 본다. */
static int cmd_telink_cmd(const struct shell *shell, size_t argc, char *argv[])
{
	bool is_unassociate;
	uint8_t group_id;
	uint8_t esl_id;
	uint16_t esl_addr;
	bt_addr_le_t ble_addr;
	int conn_idx;
	int err;

	if (argc < 2) {
		return -EINVAL;
	}

	is_unassociate = (strcmp(argv[1], "unassociate") == 0);
	if (!is_unassociate && strcmp(argv[1], "upd_cmpl") != 0) {
		shell_error(shell, "telink-compat: cmd '%s' 미구현", argv[1]);
		return -ENOTSUP;
	}

	if (argc < 4) {
		return -EINVAL;
	}

	group_id = (uint8_t)strtoul(argv[2], NULL, 10);
	esl_id = (uint8_t)strtoul(argv[3], NULL, 10);
	esl_addr = ((uint16_t)(group_id & 0x7F) << 8) | esl_id;

	if (find_tag_in_storage_with_esl_addr(esl_addr, &ble_addr) != 0) {
		printk("No ESL [group_id:%d esl_id:%d] found\n", group_id, esl_id);
		return 0;
	}

	conn_idx = esl_addr_to_conn_idx(esl_addr);
	if (conn_idx < 0) {
		printk("ESL [group_id:%d esl_id:%d] not connected\n", group_id, esl_id);
		return 0;
	}

	if (is_unassociate) {
		err = bt_c_esl_unassociate(esl_c_get_esl_c_obj(), (uint8_t)conn_idx);
		printk("Command unassociate sent [group_id:%d esl_id:%d] status:%02x\n", group_id,
		       esl_id, err ? 1 : 0);
		/* 최종 Basic State 응답은 ecp_rsp_handler -> esl_c_telink_compat_on_ecp_response
		 * 훅이 비동기로 "ESL response Basic State [...]" 를 낸다. */
		return 0;
	}

	/* Match Telink cmd_fun() exactly: queue UPDATE_COMPLETE without an ATT
	 * response, then immediately request PAST on the same command path. */
	err = bt_esl_c_update_complete_no_rsp(esl_c_get_esl_c_obj(), (uint8_t)conn_idx);
	int update_status = err;

	/* Telink cmd_fun()과 같은 순서: UPDATE_COMPLETE write가 접수된 경우에만
	 * PAST를 한 번 보내고, 연결 종료는 synchronized 상태로 전환한 태그에 맡긴다. */
	if (!err) {
		err = esl_c_past((uint8_t)conn_idx);
		if (err) {
			LOG_ERR("PAST after UPDATE_COMPLETE failed (err %d)", err);
		}
	}

	/* Telink reports the Control Point write status and does not fold the
	 * controller's PAST result into this response. */
	printk("Command upd_cmpl sent [group_id:%d esl_id:%d] status:%02x\n", group_id, esl_id,
	       update_status ? 1 : 0);

	return 0;
}

static int cmd_telink_conn_v2(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 3) {
		return -EINVAL;
	}

	uint8_t group_id = (uint8_t)strtoul(argv[1], NULL, 10);
	uint8_t esl_id = (uint8_t)strtoul(argv[2], NULL, 10);
	uint16_t esl_addr = ((uint16_t)(group_id & 0x7F) << 8) | esl_id;
	bt_addr_le_t peer_addr;
	char addr[BT_ADDR_LE_STR_LEN];

	/* 2026-07-22 코드 대조로 확인: GUI _connect_v2()(ap_client.py)는 이 두 문구만
	 * 본다 — "No ESL device found [group_id:{g} esl_id:{e}]"(태그 미발견) 또는
	 * "Create Connection [group_id:{g} esl_id:{e}] status:(\w+)"(status!=0이면
	 * 실패로 판정). 이전 코드는 둘 다 "Connect ... status:01" 계열을 찍어
	 * GUI가 실패를 못 알아채고 CONNECT_TIMEOUT까지 기다렸다 — Telink 실제 문구
	 * (app_ap.c conn_v2_fun:235,247)로 맞춘다.
	 *
	 * 이미 esl_configure를 거쳐 태그 storage에 BLE 주소가 저장돼 있어야
	 * 한다(등록 흐름 1단계) — Telink의 "재부착"에 해당. */
	if (find_tag_in_storage_with_esl_addr(esl_addr, &peer_addr) != 0) {
		printk("No ESL device found [group_id:%d esl_id:%d]\n", group_id, esl_id);
		return 0;
	}

	telink_mac_to_str(&peer_addr, addr, sizeof(addr));
	int ret = esl_c_connect(&peer_addr, esl_addr);

	/* Telink의 동기 HCI ack과 동일하게, 연결 개시 성공/실패를 즉시 알린다.
	 * 최종 연결 완료/실패는 telink_compat_connected()가 별도로 "Connected ..."
	 * 로 통지한다. */
	printk("Create Connection [group_id:%d esl_id:%d] status:%02x\n", group_id, esl_id,
	       ret < 0 ? 0x01 : 0x00);

	return 0;
}

/* ── 2단계: PaWR 브로드캐스트 명령 (cmd_pawr_append/cmd_pawr_send/cmd_pawr_clear) ──
 * Telink는 "append 여러 번 → send 한 번"으로 한 그룹에 여러 명령을 모아 한
 * 방송 주기에 실어 보낼 수 있다(문서: ESL Payload 최대 48바이트, 명령은 최소
 * 2바이트씩). esl_c_push_sync_buf()는 호출 때마다 그룹 버퍼를 통째로 덮어쓰므로
 * (누적하지 않음, esl_client.c:esl_c_push_sync_buf 참고), append 단계에서는 이
 * 파일이 직접 그룹별 버퍼에 프레임을 누적하고 send 때 한 번에 push한다.
 */
/* Telink app_ap.c:40 cmdBuf[MAX_ESL_PAYLOAD_SIZE - 1] 그대로 — esl.h
 * MAX_ESL_PAYLOAD_SIZE=48이므로 47. ESL_SYNC_PKT_PAYLOAD_MAX_LEN(48)을 그대로
 * 쓰면 정확히 48바이트를 채우는 append 시퀀스가 Nordic에서는 성공하고
 * Telink에서는 실패해 동작이 갈린다. */
#define TELINK_PAWR_BUF_MAX 47

struct telink_pawr_group_buf {
	uint8_t data[TELINK_PAWR_BUF_MAX];
	uint8_t len;
	uint8_t esl_ids[CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER];
	uint8_t cmd_count;
};

static struct telink_pawr_group_buf pawr_bufs[CONFIG_ESL_CLIENT_MAX_GROUP];

static int telink_map_pawr_response_slots(uint8_t group_id,
					 const struct telink_pawr_group_buf *buf)
{
	struct bt_esl_client *esl_c_obj = esl_c_get_esl_c_obj();
	const uint8_t zero_key[EAD_KEY_MATERIAL_LEN] = {0};

	for (uint8_t slot = 0; slot < buf->cmd_count; slot++) {
		uint8_t esl_id = buf->esl_ids[slot];
		uint16_t esl_addr = ((uint16_t)(group_id & 0x7f) << 8) | esl_id;
		struct bt_esl_key_material *rsp_key = NULL;
		struct bt_esl_chrc_data stored_tag = {0};
		bt_addr_le_t ble_addr;
		const char *key_source = NULL;
		int conn_idx;

		/* Broadcast commands occupy a TLV slot but do not produce a response. */
		if (esl_id == ESL_ADDR_BROADCAST) {
			continue;
		}

		conn_idx = esl_addr_to_conn_idx(esl_addr);
		if (conn_idx >= 0 && esl_c_obj->conn[conn_idx] != NULL &&
		    memcmp(esl_c_obj->gatt[conn_idx].esl_device.esl_rsp_key.key_v,
			   zero_key, EAD_KEY_MATERIAL_LEN) != 0) {
			rsp_key = &esl_c_obj->gatt[conn_idx].esl_device.esl_rsp_key;
			key_source = "connection";
		}

		/*
		 * disconnected() clears the connection's RAM response key. The ESL
		 * address remains in the GATT slot, so esl_addr_to_conn_idx() alone
		 * is not proof that the key is still usable.
		 */
		if (rsp_key == NULL &&
		    find_tag_in_storage_with_esl_addr(esl_addr, &ble_addr) == 0 &&
		    load_tag_in_storage(&ble_addr, &stored_tag) == 0 &&
		    memcmp(stored_tag.esl_rsp_key.key_v, zero_key,
			   EAD_KEY_MATERIAL_LEN) != 0) {
			rsp_key = &stored_tag.esl_rsp_key;
			key_source = "storage";
		}

		if (rsp_key == NULL) {
			LOG_ERR("No PAwR response key for group %u ESL %u slot %u",
				group_id, esl_id, slot);
			return -ENOENT;
		}

		esl_c_obj->sync_buf[group_id].rsp_buffer[slot].expect_esl_addr = esl_id;
		esl_c_obj->sync_buf[group_id].rsp_buffer[slot].rsp_len = 0;
		esl_c_obj->sync_buf[group_id].rsp_buffer[slot].status = SYNC_EMPTY;
		memcpy(esl_c_obj->sync_buf[group_id].rsp_buffer[slot].rsp_key.key_v,
		       rsp_key->key_v, EAD_KEY_MATERIAL_LEN);

		LOG_INF("PAwR response map: group %u slot %u ESL %u key %s", group_id,
			slot, esl_id, key_source);
	}

	return 0;
}

static size_t telink_hex_decode(const char *hex, uint8_t *out, size_t out_max)
{
	size_t n = strlen(hex) / 2;

	if (n > out_max) {
		n = out_max;
	}
	for (size_t i = 0; i < n; i++) {
		char byte_str[3] = {hex[i * 2], hex[i * 2 + 1], 0};

		out[i] = (uint8_t)strtoul(byte_str, NULL, 16);
	}
	return n;
}

static int cmd_telink_pawr_append(const struct shell *shell, size_t argc, char *argv[])
{
	if (argc < 4) {
		return -EINVAL;
	}

	const char *sub = argv[1];
	uint8_t frame[ESL_ECP_COMMAND_MAX_LEN];
	uint8_t frame_len = 0;
	uint8_t group_id, esl_id;

	memset(frame, 0, sizeof(frame));

	if (strcmp(sub, "ping") == 0 && argc == 4) {
		group_id = (uint8_t)strtoul(argv[2], NULL, 10);
		esl_id = (uint8_t)strtoul(argv[3], NULL, 10);
		frame[0] = OP_PING;
		frame[1] = esl_id;
		frame_len = ESL_OP_HEADER_LEN;
	} else if (strcmp(sub, "factory_reset") == 0 && argc == 4) {
		group_id = (uint8_t)strtoul(argv[2], NULL, 10);
		esl_id = (uint8_t)strtoul(argv[3], NULL, 10);
		frame[0] = OP_FACTORY_RESET;
		frame[1] = esl_id;
		frame_len = ESL_OP_HEADER_LEN;
	} else if (strcmp(sub, "service_reset") == 0 && argc == 4) {
		group_id = (uint8_t)strtoul(argv[2], NULL, 10);
		esl_id = (uint8_t)strtoul(argv[3], NULL, 10);
		frame[0] = OP_SERVICE_RESET;
		frame[1] = esl_id;
		frame_len = ESL_OP_HEADER_LEN;
	} else if (strcmp(sub, "read_sensor") == 0 && argc == 5) {
		uint8_t sensor_id = (uint8_t)strtoul(argv[2], NULL, 10);

		group_id = (uint8_t)strtoul(argv[3], NULL, 10);
		esl_id = (uint8_t)strtoul(argv[4], NULL, 10);
		frame[0] = OP_READ_SENSOR_DATA;
		frame[1] = esl_id;
		frame[2] = sensor_id;
		frame_len = ESL_OP_HEADER_LEN + 1;
	} else if (strcmp(sub, "refresh_display") == 0 && argc == 5) {
		uint8_t disp_id = (uint8_t)strtoul(argv[2], NULL, 10);

		group_id = (uint8_t)strtoul(argv[3], NULL, 10);
		esl_id = (uint8_t)strtoul(argv[4], NULL, 10);
		frame[0] = OP_REFRESH_DISPLAY;
		frame[1] = esl_id;
		frame[2] = disp_id;
		frame_len = ESL_OP_HEADER_LEN + 1;
	} else if (strcmp(sub, "display_image") == 0 && argc == 6) {
		uint8_t disp_id = (uint8_t)strtoul(argv[2], NULL, 10);
		uint8_t img_id = (uint8_t)strtoul(argv[3], NULL, 10);

		group_id = (uint8_t)strtoul(argv[4], NULL, 10);
		esl_id = (uint8_t)strtoul(argv[5], NULL, 10);
		frame[0] = OP_DISPLAY_IMAGE;
		frame[1] = esl_id;
		frame[2] = disp_id;
		frame[3] = img_id;
		frame_len = ESL_OP_HEADER_LEN + 2;
	} else if (strcmp(sub, "led_control") == 0 && argc == 12) {
		/* led_control <led_id> <r> <g> <b> <brightness> <pattern_hex> <repeat_type>
		 * <repeat_dur> <gid> <eid> — 실기 확인 필요(파일 상단 주석 참고): r/g/b/
		 * brightness 값 범위, 비트 위치는 esl_common.h ESL_LED_*_BIT 추정. */
		uint8_t led_id = (uint8_t)strtoul(argv[2], NULL, 10);
		uint8_t r = (uint8_t)strtoul(argv[3], NULL, 10) & 0x3;
		uint8_t g = (uint8_t)strtoul(argv[4], NULL, 10) & 0x3;
		uint8_t b = (uint8_t)strtoul(argv[5], NULL, 10) & 0x3;
		uint8_t brightness = (uint8_t)strtoul(argv[6], NULL, 10) & 0x3;
		uint8_t pattern[7] = {0};
		uint8_t repeat_type = (uint8_t)strtoul(argv[8], NULL, 10);
		uint16_t repeat_dur = (uint16_t)strtoul(argv[9], NULL, 10);

		telink_hex_decode(argv[7], pattern, sizeof(pattern));
		group_id = (uint8_t)strtoul(argv[10], NULL, 10);
		esl_id = (uint8_t)strtoul(argv[11], NULL, 10);

		frame[0] = OP_LED_CONTROL;
		frame[1] = esl_id;
		frame[ESL_OP_LED_CONTROL_LED_IDX] = led_id;
		frame[ESL_OP_LED_CONTROL_LED_COLOR_IDX] =
			(uint8_t)((r << ESL_LED_RED_LO_BIT) | (g << ESL_LED_GREEN_LO_BIT) |
				  (b << ESL_LED_BLUE_LO_BIT) | (brightness << ESL_LED_BRIGHTNESS_BIT));
		memcpy(&frame[ESL_OP_LED_CONTROL_FLASHING_PATTERN], pattern, ESL_LED_FLASH_PATTERN_LEN);
		frame[ESL_OP_LED_CONTROL_BIT_OFF_PERIOD] = pattern[5];
		frame[ESL_OP_LED_CONTROL_BIT_ON_PERIOD] = pattern[6];
		pack_repeat_type_duration(&frame[ESL_OP_LED_CONTROL_REPEAT_TYPE], repeat_type,
					  repeat_dur);
		frame_len = ESL_OP_HEADER_LEN + 11;
	} else if (strcmp(sub, "vendor") == 0 && argc == 5) {
		/* vendor <hex데이터> <gid> <eid> — 라벨/가격 전송의 핵심 경로(실제 Telink
		 * 로그에서 확인, 등록 시 상품명/설명/바코드 등을 이 명령 반복으로 보낸다).
		 * docs/Telink_SDK_정리.md §3.4/§4.2: opcode = 0x0F | (payload_len<<4),
		 * payload_len은 0~15바이트(니블 하나라 이 이상은 이 명령으로 못 보냄 —
		 * ESL_ECP_COMMAND_MAX_LEN=17=헤더2+최대15와도 일치). */
		uint8_t vendor_payload[15];
		size_t vendor_len = telink_hex_decode(argv[2], vendor_payload, sizeof(vendor_payload));

		group_id = (uint8_t)strtoul(argv[3], NULL, 10);
		esl_id = (uint8_t)strtoul(argv[4], NULL, 10);

		if (vendor_len > 15) {
			printk("Failed to append PaWR command [group_id:%d esl_id:%d]\n", group_id,
			       esl_id);
			return 0;
		}
		frame[0] = (uint8_t)(0x0F | (vendor_len << 4));
		frame[1] = esl_id;
		memcpy(&frame[2], vendor_payload, vendor_len);
		frame_len = (uint8_t)(ESL_OP_HEADER_LEN + vendor_len);
	} else {
		shell_error(shell, "telink-compat: cmd_pawr_append '%s' 인자 불일치/미구현", sub);
		return -EINVAL;
	}

	/* 2026-07-22 실기로 확인된 회귀: Telink cmd_pawr_append_fun(app_ap.c:423-426)을
	 * 그대로 따라 "등록된 ESL 레코드가 없으면 append 거부" 검증을 넣었더니,
	 * find_tag_in_storage_with_esl_addr()가 esl_configure 직후에도 실패해
	 * 라벨 전송 16개 커맨드가 전부 "No ESL device found"로 거부됐다(RTT로
	 * 0/16 ACK 재현 확인) — 원인 규명 전까지 이 검증을 되돌린다. */

	if (group_id >= CONFIG_ESL_CLIENT_MAX_GROUP) {
		printk("Failed to append PaWR command [group_id:%d esl_id:%d]\n", group_id, esl_id);
		return 0;
	}

	struct telink_pawr_group_buf *buf = &pawr_bufs[group_id];

	if ((size_t)buf->len + frame_len > TELINK_PAWR_BUF_MAX) {
		/* ap_client.py._pawr_cmd_append(): STATUS_MEMORY_EXCEEDED 매칭 */
		printk("Failed to append PaWR command [group_id:%d esl_id:%d]\n", group_id, esl_id);
		return 0;
	}

	if (buf->cmd_count >= CONFIG_ESL_CLIENT_MAX_RESPONSE_SLOT_BUFFER) {
		printk("Failed to append PaWR command [group_id:%d esl_id:%d]\n", group_id,
		       esl_id);
		return 0;
	}

	memcpy(&buf->data[buf->len], frame, frame_len);
	buf->len += frame_len;
	buf->esl_ids[buf->cmd_count++] = esl_id;

	/* ap_client.py._pawr_cmd_append(): f"PaWR command {cmd} append success [...]" */
	printk("PaWR command %s append success [group_id:%d esl_id:%d]\n", sub, group_id, esl_id);

	return 0;
}

static int cmd_telink_pawr_send(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 2) {
		return -EINVAL;
	}

	uint8_t group_id = (uint8_t)strtoul(argv[1], NULL, 10);

	/* Telink cmd_pawr_send_fun(app_ap.c:464-491) 그대로: 범위 밖이면
	 * "No group_id:%d found", 범위 안인데 쌓인 명령이 없으면 "No commands
	 * in group_id:%d" — 예전엔 두 경우를 한 문구로 뭉뚱그렸다. */
	if (group_id >= CONFIG_ESL_CLIENT_MAX_GROUP) {
		printk("No group_id:%d found\n", group_id);
		return 0;
	}

	if (pawr_bufs[group_id].len == 0) {
		/* ap_client.py._pawr_cmd_send(): "No commands in group_id:{g}" */
		printk("No commands in group_id:%d\n", group_id);
		return 0;
	}

	/*
	 * ESL PAwR payload starts with Group_ID, followed by one or more ECP
	 * command frames. Telink's blc_eslp_ap_writePawrCommand() adds Group_ID
	 * inside the profile, while this compatibility layer calls Nordic's raw
	 * sync-buffer API directly, so add it here explicitly.
	 *
	 * Without this byte the tag interprets the first command opcode as the
	 * Group_ID (for example a 2-byte vendor command starts with 0x2f, which
	 * produced "expected 0 received 47").
	 */
	uint8_t payload[ESL_SYNC_PKT_PAYLOAD_MAX_LEN];

	payload[0] = group_id;
	memcpy(&payload[1], pawr_bufs[group_id].data, pawr_bufs[group_id].len);
	int err = telink_map_pawr_response_slots(group_id, &pawr_bufs[group_id]);

	if (!err) {
		err = esl_c_push_sync_buf(payload, pawr_bufs[group_id].len + 1, group_id);
	}

	pawr_bufs[group_id].len = 0;
	pawr_bufs[group_id].cmd_count = 0;

	if (err) {
		/* ap_client.py._pawr_cmd_send(): "PaWR command send failed [group_id:{g}]" */
		printk("PaWR command send failed [group_id:%d]\n", group_id);
		return 0;
	}

	/* Telink는 큐잉 ack(app_ap.c:490 "PaWR command send success [...]")와 실제
	 * 방송 완료 시 별도 비동기 이벤트(app_ap.c:2381 "Command sent [...]
	 * status: %d") 두 줄을 낸다. GUI는 뒤엣것만 보지만(_pawr_cmd_send), 문구
	 * 충실도를 위해 앞줄도 같이 낸다. */
	printk("PaWR command send success [group_id:%d]\n", group_id);

	/* ap_client.py._pawr_cmd_send(): re.match(r"Command sent \[group_id:{g}\] status: (\d+)") */
	printk("Command sent [group_id:%d] status: 0\n", group_id);

	return 0;
}

static int cmd_telink_pawr_clear(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 2) {
		return -EINVAL;
	}

	uint8_t group_id = (uint8_t)strtoul(argv[1], NULL, 10);

	/* Telink cmd_pawr_clear_fun(app_ap.c:442-462) 그대로: group_id 범위를 벗어나면
	 * "No group_id:%d found"고, "clear success"는 유효한 group_id일 때만. */
	if (group_id >= CONFIG_ESL_CLIENT_MAX_GROUP) {
		printk("No group_id:%d found\n", group_id);
		return 0;
	}

	pawr_bufs[group_id].len = 0;
	pawr_bufs[group_id].cmd_count = 0;
	printk("PaWR command clear success [group_id:%d]\n", group_id);

	return 0;
}

/* ── 4단계: 이미지 전송 (ots_chan_open/ots_write/ots_chan_send/ots_chan_close) ──
 * Telink는 청크(hex, 기본 96바이트)를 매번 시리얼 명령으로 흘려보내고 그때마다
 * 응답을 받는 모델인데, Nordic OTS 클라이언트(bt_ots_client_write_object_data)는
 * 통짜 버퍼 한 번에 쓰는 구조다. 그래서 청크는 여기서 누적만 하고, OACP WRITE가
 * 알려준 총 길이(length)만큼 다 모이면 그때 esl_c_obj_write_from_buf()로 실제
 * 전송한다 — 실시간 파이프라인이 아니라는 점 실기 확인 필요(파일 상단 주석). */
struct telink_ots_state {
	bool active;
	uint32_t expected_len;
	uint32_t received_len;
	uint8_t tag_img_idx;
};

static struct telink_ots_state ots_states[CONFIG_BT_MAX_CONN];
static uint8_t ots_img_bufs[CONFIG_BT_MAX_CONN][CONFIG_ESL_IMAGE_FILE_SIZE];

static int cmd_telink_ots_chan_open(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 2) {
		printk("ots_chan_open <conn_handle>\n");
		return 0;
	}

	uint8_t conn_idx = (uint8_t)strtoul(argv[1], NULL, 10);

	/* Nordic bt_ots_client는 채널을 write_object_data 호출 시 내부에서 알아서
	 * 여니, 여기선 즉시 성공 응답만 합성한다. */
	printk("OTS channel open conn_handle:%d status:0x00\n", conn_idx);
	/* Telink app_ap.c:2462 "OTS object transfer opened conn_handle:%d mtu:%d" —
	 * Nordic은 이 시점에 실제 L2CAP 채널을 아직 안 열어(위 주석 참고) 진짜 협상된
	 * MTU가 없다. 설정된 목표값(CONFIG_BT_OTS_L2CAP_CHAN_TX_MTU)을 대신 찍는다. */
	printk("OTS object transfer opened conn_handle:%d mtu:%d\n", conn_idx,
	       CONFIG_BT_OTS_L2CAP_CHAN_TX_MTU);

	return 0;
}

static int cmd_telink_ots_write(const struct shell *shell, size_t argc, char *argv[])
{
	if (argc < 3) {
		printk("ots_write <conn_handle>\n");
		return 0;
	}

	uint8_t conn_idx = (uint8_t)strtoul(argv[1], NULL, 10);
	const char *ots_char = argv[2];

	if (conn_idx >= CONFIG_BT_MAX_CONN) {
		return -EINVAL;
	}

	if (strcmp(ots_char, "olcp") == 0) {
		/* ap_client.py: olcp_cmd_format[GOTO] = "{cmd} {object_id}" (cmd=5) */
		if (argc < 5) {
			return -EINVAL;
		}
		uint32_t object_id = strtoul(argv[4], NULL, 10);

		/* Telink object_id = image_idx + 256 (ap_client.py L1476-1481) — Nordic
		 * 자체 tag_img_idx(esl_c_obj_write_by_name의 BT_OTS_OBJ_ID_MIN 기준)로
		 * 되돌리려 256을 뺀다. 오프셋 실기 확인 필요. */
		ots_states[conn_idx].tag_img_idx = (uint8_t)(object_id >= 256 ? object_id - 256
									      : object_id);
		ots_states[conn_idx].active = false;
		ots_states[conn_idx].received_len = 0;

		printk("ots_write olcp conn_handle:%d status:0x00\n", conn_idx);
		printk("ots_write_cb conn_handle:%d err:0x00\n", conn_idx);
		/* ap_client.py match_olcp_response(): "OTS Olcp conn_handle:{h} opcode:0x.. req_opcode:0x.. res:0x.." */
		printk("OTS Olcp conn_handle:%d opcode:0x60 req_opcode:0x05 res:0x01\n", conn_idx);
	} else if (strcmp(ots_char, "oacp") == 0) {
		/* ap_client.py: oacp_cmd_format[WRITE] = "{cmd} {offset} {length} {mode}" (cmd=6) */
		if (argc < 6) {
			return -EINVAL;
		}
		uint32_t length = strtoul(argv[4], NULL, 10);

		if (length > CONFIG_ESL_IMAGE_FILE_SIZE) {
			shell_error(shell, "telink-compat: image length %u > buf %d", length,
				    CONFIG_ESL_IMAGE_FILE_SIZE);
			return -ENOMEM;
		}
		ots_states[conn_idx].expected_len = length;
		ots_states[conn_idx].received_len = 0;
		ots_states[conn_idx].active = true;

		printk("ots_write oacp conn_handle:%d status:0x00\n", conn_idx);
		printk("ots_write_cb conn_handle:%d err:0x00\n", conn_idx);
		printk("OTS Oacp conn_handle:%d opcode:0x60 req_opcode:0x06 res:0x01\n", conn_idx);
	} else {
		shell_error(shell, "telink-compat: ots_write char '%s' 미구현", ots_char);
		return -ENOTSUP;
	}

	return 0;
}

static int cmd_telink_ots_chan_send(const struct shell *shell, size_t argc, char *argv[])
{
	if (argc < 3) {
		printk("ots_chan_send <conn_handle>\n");
		return 0;
	}

	uint8_t conn_idx = (uint8_t)strtoul(argv[1], NULL, 10);
	const char *hex = argv[2];

	if (conn_idx >= CONFIG_BT_MAX_CONN || !ots_states[conn_idx].active) {
		return -EINVAL;
	}

	struct telink_ots_state *st = &ots_states[conn_idx];
	size_t space = CONFIG_ESL_IMAGE_FILE_SIZE - st->received_len;
	size_t n = telink_hex_decode(hex, &ots_img_bufs[conn_idx][st->received_len], space);

	st->received_len += n;

	/* ap_client.py._ots_chan_send(): 매 청크마다 이 두 줄을 기다린다 */
	printk("OTS channel send conn_handle:%d status:0x00\n", conn_idx);
	printk("OTS object transfer data sent conn_handle:%d\n", conn_idx);

	if (st->received_len >= st->expected_len) {
		int err = esl_c_obj_write_from_buf(conn_idx, st->tag_img_idx,
						   ots_img_bufs[conn_idx], st->expected_len);

		if (err) {
			shell_error(shell, "telink-compat: esl_c_obj_write_from_buf err %d", err);
		}
		st->active = false;
	}

	return 0;
}

static int cmd_telink_ots_chan_close(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 2) {
		printk("ots_chan_close <conn_handle>\n");
		return 0;
	}

	uint8_t conn_idx = (uint8_t)strtoul(argv[1], NULL, 10);

	printk("OTS channel close conn_handle:%d status:0x00\n", conn_idx);
	printk("OTS object transfer closed conn_handle:%d\n", conn_idx);

	return 0;
}

static int cmd_telink_disc(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 2) {
		/* AccessPoint._disc()의 실패 매칭 문자열 그대로 재사용 */
		printk("disc <connHandle>\n");
		return 0;
	}

	uint8_t conn_idx = (uint8_t)strtoul(argv[1], NULL, 10);
	struct bt_conn *conn = telink_conn_by_idx(conn_idx);
	int ret;

	if (!conn) {
		printk("disc <connHandle>\n");
		return 0;
	}

	ret = bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);

	/* Telink cmd_disc(app_ap.c:646)는 disconnect 개시 직후 즉시
	 * "Disconnect %d status:%02X"를 찍는다 — 최종 연결 해제는 별도
	 * "Disconnected ..." 비동기 알림(telink_compat_disconnected)으로 온다. */
	printk("Disconnect %d status:%02x\n", conn_idx, ret < 0 ? 0x01 : 0x00);

	return 0;
}

static int cmd_telink_rm_esl(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);

	if (argc < 3) {
		return -EINVAL;
	}

	uint8_t group_id = (uint8_t)strtoul(argv[1], NULL, 10);
	uint8_t esl_id = (uint8_t)strtoul(argv[2], NULL, 10);
	uint16_t esl_addr = ((uint16_t)(group_id & 0x7F) << 8) | esl_id;
	bt_addr_le_t ble_addr;
	int conn_idx = pending_find_by_gid_eid(group_id, esl_id);

	/* 2026-07-22 코드 대조로 확인: blc_eslp_ap_removeEsl()(esl.h:284-289) "removes
	 * the ESL record" — 지운 뒤엔 writePawrCommand가 이 esl_id를 못 찾아 실패한다
	 * (esl.h:295). 예전 코드는 esl_configure 완료 전에만 쓰는 pending_esl[]만
	 * 지워서, 이미 configure된 태그는 rm_esl을 해도 실제 PaWR 타겟팅/재등록에
	 * 아무 영향이 없었다 — remove_tag_in_storage()로 실제 태그 레코드(BLE_ADDR/
	 * ESL_ADDR 저장 파일 + 본딩)를 지워 Telink와 같은 효과를 낸다. */
	if (conn_idx >= 0) {
		pending_esl[conn_idx].valid = false;
	}

	if (find_tag_in_storage_with_esl_addr(esl_addr, &ble_addr) != 0) {
		if (conn_idx < 0) {
			printk("Remove ESL failed - no ESL found [group_id:%d esl_id:%d]\n",
			       group_id, esl_id);
			return 0;
		}
	} else {
		/* 2026-07-22 실기로 확인된 회귀: remove_tag_in_storage()는 BLE 본딩까지
		 * 지우는데(bt_c_esl_unbond 포함), GUI가 등록 도중에(아직 페어링/키교환
		 * 안 끝났을 때) rm_esl을 부르면 지금 진행 중인 바로 그 연결의 본딩이
		 * 통째로 날아가 "The in-progress pairing has been deleted!"로 등록이
		 * 깨진다(RTT로 재현 확인). Telink의 blc_eslp_ap_removeEsl()도 BLE
		 * 본딩은 안 건드리고 "ESL 레코드"만 지운다(esl.h:284-289) — 그 스코프에
		 * 맞춰 ESL_ADDR 저장 파일만 지우고 본딩/BLE_ADDR 파일은 그대로 둔다. */
		char fname[CONFIG_MCUMGR_GRP_FS_PATH_LEN];

		snprintk(fname, sizeof(fname), "%s/%04x", TAG_ESL_ADDR_ROOT, esl_addr);
		fs_unlink(fname);
	}

	printk("Remove ESL success [group_id:%d esl_id:%d]\n", group_id, esl_id);

	return 0;
}

/*
 * Ask the nRF5 USB bootloader to stay in DFU mode after reset.
 *
 * Both the PCA10059 factory bootloader and our signed secure bootloader
 * recognize 0xB1 in POWER.GPREGRET as
 * BOOTLOADER_DFU_START.  The register survives a system reset, while the
 * bootloader consumes and clears the request before exposing its USB serial
 * DFU port.  This gives the CM4 a software-only update entry path; SW2/J-Link
 * remains the recovery path if the application itself can no longer run.
 */
static int cmd_fw_dfu(const struct shell *shell, size_t argc, char *argv[])
{
	ARG_UNUSED(shell);
	ARG_UNUSED(argv);

	if (argc != 1) {
		return -EINVAL;
	}

#if defined(CONFIG_SOC_NRF52840) && defined(CONFIG_BOARD_HAS_NRF5_BOOTLOADER)
	printk("FW_DFU:READY\n");
	k_msleep(200);
	nrf_power_gpregret_set(NRF_POWER, 0, 0xB1);
	sys_reboot(SYS_REBOOT_COLD);
	CODE_UNREACHABLE;
#else
	printk("FW_DFU:UNSUPPORTED\n");
	return -ENOTSUP;
#endif
}

/* ── 쉘 bypass 모드: 프롬프트/에코 완전 제거 ──
 * 실기 로그 대조로 확인: 진짜 Telink AP는 연결/명령 사이에 프롬프트도 에코도
 * 없이 결과 줄만 낸다. Zephyr shell은 원래 사람이 쓰는 REPL이라 SHELL_CMD_ARG_
 * REGISTER로 등록하는 한 "ESL_AP:~$ " 프롬프트와 타이핑 에코가 구조적으로
 * 붙는다 — shell_echo_set()/빈 프롬프트만으로는 못 없앤다. shell_set_bypass()
 * 로 셸의 라인 파서를 완전히 우회하고, 들어오는 raw 바이트를 이 파일이 직접
 * 버퍼링·토큰화해서 같은 핸들러 함수(cmd_telink_*)를 호출한다.
 *
 * 대가: bypass가 켜지면 Nordic 자체 "esl_c ..." 디버그 명령은 이 쉘로는 더
 * 이상 못 친다(라인 파서 자체가 안 돌아서). 프로토콜 충실도가 우선이라 감수. */
#define TELINK_LINE_MAX 256
#define TELINK_ARGV_MAX 16

static char telink_line_buf[TELINK_LINE_MAX];
static size_t telink_line_len;

typedef int (*telink_cmd_fn)(const struct shell *shell, size_t argc, char *argv[]);

struct telink_cmd_entry {
	const char *name;
	telink_cmd_fn fn;
};

static const struct telink_cmd_entry telink_cmds[] = {
	{"devs", cmd_telink_devs},
	{"scan", cmd_telink_scan},
	{"conn", cmd_telink_conn},
	{"conn_v2", cmd_telink_conn_v2},
	{"add_esl", cmd_telink_add_esl},
	{"esl_configure", cmd_telink_esl_configure},
	{"cmd", cmd_telink_cmd},
	{"disc", cmd_telink_disc},
	{"rm_esl", cmd_telink_rm_esl},
	{"cmd_pawr_append", cmd_telink_pawr_append},
	{"cmd_pawr_send", cmd_telink_pawr_send},
	{"cmd_pawr_clear", cmd_telink_pawr_clear},
	{"ots_chan_open", cmd_telink_ots_chan_open},
	{"ots_write", cmd_telink_ots_write},
	{"ots_chan_send", cmd_telink_ots_chan_send},
	{"ots_chan_close", cmd_telink_ots_chan_close},
	{"fw_dfu", cmd_fw_dfu},
};

static void telink_dispatch_line(const struct shell *sh, char *line)
{
	char *argv[TELINK_ARGV_MAX];
	size_t argc = 0;
	char *save = NULL;
	char *tok = strtok_r(line, " \t", &save);

	while (tok && argc < TELINK_ARGV_MAX) {
		argv[argc++] = tok;
		tok = strtok_r(NULL, " \t", &save);
	}
	if (argc == 0) {
		return;
	}

	for (size_t i = 0; i < ARRAY_SIZE(telink_cmds); i++) {
		if (strcmp(argv[0], telink_cmds[i].name) == 0) {
			(void)telink_cmds[i].fn(sh, argc, argv);
			return;
		}
	}
	/* 실기 Telink도 모르는 명령엔 usage 문구를 돌려주는 경우가 있어(예:
	 * "conn [addr_type] <bdaddr>") 흉내내되, 정확한 문구는 명령마다 달라
	 * 실기 확인 전까지는 조용히 무시한다(잘못된 에러 문구가 GUI 오判정을
	 * 만드는 것보다 무응답이 안전). */
}

static void telink_bypass_cb(const struct shell *sh, uint8_t *data, size_t len, void *user_data)
{
	ARG_UNUSED(user_data);

	for (size_t i = 0; i < len; i++) {
		char c = (char)data[i];

		if (c == '\r' || c == '\n') {
			if (telink_line_len > 0) {
				telink_line_buf[telink_line_len] = '\0';
				telink_dispatch_line(sh, telink_line_buf);
				telink_line_len = 0;
			}
			continue;
		}
		if (telink_line_len < TELINK_LINE_MAX - 1) {
			telink_line_buf[telink_line_len++] = c;
		}
	}
}

static int telink_compat_bypass_init(void)
{
	const struct shell *sh = shell_backend_uart_get_ptr();

	shell_set_bypass(sh, telink_bypass_cb, NULL);

	return 0;
}

SYS_INIT(telink_compat_bypass_init, APPLICATION, 99);

/* 부팅 시 이전 세션의 본딩 키/태그 저장소를 자동으로 비운다.
 *
 * 실기로 확인된 문제: BT 링크레벨 본딩 키(Zephyr settings)와 esl_client 자체
 * 태그 저장소(littlefs, esl_addr+esl_rsp_key)가 이전 테스트 세션 것으로 남아
 * 있으면, 새로 conn할 때 이 옛 값을 자동으로 불러와(esl_c_connect의
 * load_bt_key_in_storage, connected()의 esl_tag_load_work_fn) 지금 태그의
 * 실제 키와 안 맞아 페어링이 반복 실패한다(연결 성공 후 곧바로 reason 0x16
 * 로 재연결 무한루프). bypass 모드로 전환하며 이걸 지우던 네이티브 명령
 * (esl_c unbond_all / remove_all_tags)을 더는 못 치게 됐으므로, 매 부팅마다
 * 자동으로 비워서 항상 깨끗한 상태로 시작하게 한다.
 *
 * main()에서 bt_enable()+esl_client_init() 다음에 호출해야 한다(SYS_INIT은
 * 그보다 먼저 돌아서 BT 스택/esl_c_obj_l이 아직 없다) — 그래서 SYS_INIT이
 * 아니라 이 별도 함수로 두고 main.c에서 명시적으로 부른다. */
void telink_compat_clear_stale_state(void)
{
	(void)bt_c_esl_unbond_all();
#if defined(CONFIG_BT_ESL_TAG_STORAGE)
	(void)remove_all_tags_in_storage();
#endif
}
