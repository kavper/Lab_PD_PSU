#include "ldo_link.h"
#include "ldo_tlm_layout.h"

#include "board_rev.h"
#include "debug_uart.h"
#include "fan_pwm.h"
#include "fan_tach.h"
#include "h7_link_proto.h"
#include "ldo_ctrl_policy.h"
#include "ldo_prereg.h"
#include "power_limit.h"
#include "link_uart.h"
#include "remote_sense.h"
#include "psu_gui_api.h"

#include <stdio.h>
#include <string.h>

#define LDO_PROTO_SOF1               0xA5U
#define LDO_PROTO_SOF2               0x5AU
#define LDO_PROTO_MIN_LENGTH         2U
#define LDO_PROTO_MAX_PAYLOAD        80U
#define LDO_PROTO_MAX_LENGTH         (LDO_PROTO_MIN_LENGTH + LDO_PROTO_MAX_PAYLOAD)
#define LDO_PROTO_MAX_FRAME          (2U + 1U + LDO_PROTO_MAX_LENGTH + 2U)
#define LDO_PROTO_SET_OUTPUT         0x03U
#define LDO_PROTO_PING               0x04U
#define LDO_PROTO_SETPOINT           0x05U
#define LDO_PROTO_TELEMETRY          0x80U
#define LDO_PROTO_ACK                0x81U
#define LDO_PROTO_NACK               0x82U
#define LDO_TLM_PAYLOAD_LENGTH       LDO_TLM_BYTES
#define LDO_FAULT_VIN_LOW            (1UL << 3)
#define LDO_TLM_STALE_MS             500U
#define LDO_FAN_FAILSAFE_PERCENT     40U
#define LDO_LINK_HEALTH_MS           2000U
#define LDO_RX_RECOVER_MS            1000U
#define LDO_CMD_TIMEOUT_MS           150U
#define LDO_CMD_RETRY_MAX            4U
#define LDO_OUT_ON_RETRY_SETTLE_MS   20U
#define LDO_VIN_MIN_MV               1000U
#define LDO_VOUT_ZERO_MV             250U
#define LDO_V_MIN                    0.0f
#define LDO_V_MAX                    30.0f
#define LDO_I_MIN                    0.0f
#define LDO_I_MAX                    5.0f
#define LDO_DEFAULT_V                5.0f
#define LDO_DEFAULT_I                0.1f

typedef enum {
    LDO_PENDING_NONE = 0,
    LDO_PENDING_SET,
    LDO_PENDING_OUT_ON,
    LDO_PENDING_OUT_OFF
} LdoPendingCmd_t;

typedef enum {
    LDO_RX_WAIT_SOF1 = 0,
    LDO_RX_WAIT_SOF2,
    LDO_RX_WAIT_LENGTH,
    LDO_RX_WAIT_BODY,
    LDO_RX_WAIT_CRC_LOW,
    LDO_RX_WAIT_CRC_HIGH
} LdoRxState_t;

static UART_HandleTypeDef *s_huart_g0 = NULL;
static LdoRxState_t s_rx_state;
static uint8_t s_rx_length;
static uint8_t s_rx_body[LDO_PROTO_MAX_LENGTH];
static uint8_t s_rx_body_index;
static uint16_t s_rx_crc;
static uint16_t s_rx_received_crc;

static LdoLink_Status_t s_status;
static bool s_dcdc_permit_request;
static uint8_t s_applied_bleed;
static uint8_t s_applied_fan;
static bool s_applied_permit;
static uint32_t s_last_health_ms;
static uint32_t s_last_recover_ms;

static bool s_output_wanted;
static LdoKillConfirm s_kill_confirm;
static uint8_t s_stop_reason;
static PwrLimit_Trip_t s_pwr_trip;
static float s_g0_volts = LDO_DEFAULT_V;
static float s_g0_amps = LDO_DEFAULT_I;
static bool s_setpoint_dirty;
static LdoLink_CtrlState_t s_ctrl;
static LdoPendingCmd_t s_pending;
static uint8_t s_pending_type;
static uint8_t s_pending_seq;
static uint8_t s_tx_sequence;
static uint32_t s_pending_since_ms;
static uint8_t s_retry_count;
static uint32_t s_state_since_ms;
static bool s_ack_set_ok;
static bool s_ack_out_on_ok;
static bool s_ack_out_off_ok;
static bool s_nack_seen;
static uint8_t s_nack_reason;
static uint32_t s_out_nack_ms;
static uint32_t s_out_nack_tlm_count;
static char s_nack_line[48];
static LinkUart s_link;
static bool s_link_drop_latched;
static LdoPendingSet s_host_pending;
static bool s_host_inflight;
static uint8_t s_host_inflight_seq;
static bool s_host_result_ready;
static uint8_t s_host_result_seq;
static uint8_t s_host_result_ack;
static uint8_t s_host_result_reason;
static bool s_host_replay_valid;
static uint8_t s_host_replay_seq;
static uint8_t s_host_replay_ack;
static uint8_t s_host_replay_reason;
/* One extra completion if the METER slot is still unread. */
static bool s_host_hold_valid;
static uint8_t s_host_hold_seq;
static uint8_t s_host_hold_ack;
static uint8_t s_host_hold_reason;

static float LdoLink_Clampf(float value, float min_v, float max_v)
{
    if (value < min_v) {
        return min_v;
    }
    if (value > max_v) {
        return max_v;
    }
    return value;
}

static void LdoLink_ParseByte(uint8_t byte);

static void LdoLink_OnRxByte(uint8_t ch, void *ctx)
{
    (void)ctx;
    s_status.rx_bytes++;
    s_status.last_rx_ms = HAL_GetTick();
    if (s_status.first_rx_len < sizeof(s_status.first_rx)) {
        s_status.first_rx[s_status.first_rx_len++] = ch;
    }
    LdoLink_ParseByte(ch);
}

static void LdoLink_ArmRx(void)
{
    if (s_huart_g0 != NULL) {
        LinkUart_OnError(s_huart_g0);
    }
}

static void LdoLink_DumpFirstRx(void)
{
    char hex[64];
    size_t n = 0U;
    uint8_t i;

    if (s_status.first_rx_dumped || (s_status.first_rx_len == 0U)) {
        return;
    }

    for (i = 0U; (i < s_status.first_rx_len) && (n + 4U < sizeof(hex)); i++) {
        int wrote = snprintf(&hex[n], sizeof(hex) - n, "%02X ",
                             (unsigned int)s_status.first_rx[i]);
        if (wrote <= 0) {
            break;
        }
        n += (size_t)wrote;
    }
    if ((n > 0U) && (hex[n - 1U] == ' ')) {
        hex[n - 1U] = '\0';
    }
    Debug_Printf("[LDO] G0 first RX (%u B): %s\r\n",
                 (unsigned int)s_status.first_rx_len, hex);
    s_status.first_rx_dumped = true;
}

static void LdoLink_RecoverRx(uint32_t now_ms)
{
    if (s_huart_g0 == NULL) {
        return;
    }
    if ((uint32_t)(now_ms - s_last_recover_ms) < LDO_RX_RECOVER_MS) {
        return;
    }
    s_last_recover_ms = now_ms;

    (void)HAL_UART_AbortReceive(s_huart_g0);
    __HAL_UART_CLEAR_OREFLAG(s_huart_g0);
    __HAL_UART_CLEAR_NEFLAG(s_huart_g0);
    __HAL_UART_CLEAR_FEFLAG(s_huart_g0);
    __HAL_UART_CLEAR_PEFLAG(s_huart_g0);
    s_rx_state = LDO_RX_WAIT_SOF1;
    LdoLink_ArmRx();
}

static void LdoLink_SetBleed(bool on)
{
    HAL_GPIO_WritePin(BLEED_ON_GPIO_Port, BLEED_ON_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    s_applied_bleed = on ? 1U : 0U;
}

static void LdoLink_SetPermitPin(bool permit)
{
#if (BOARD_POWER_PERMIT_ACTIVE_HIGH != 0U)
    HAL_GPIO_WritePin(POWER_PERMIT_G4_GPIO_Port, POWER_PERMIT_G4_Pin,
                      permit ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    HAL_GPIO_WritePin(POWER_PERMIT_G4_GPIO_Port, POWER_PERMIT_G4_Pin,
                      permit ? GPIO_PIN_RESET : GPIO_PIN_SET);
#endif
    s_applied_permit = permit;
}

static uint16_t LdoLink_Crc16Update(uint16_t crc, uint8_t byte)
{
    uint8_t bit;

    crc ^= (uint16_t)byte << 8;
    for (bit = 0U; bit < 8U; bit++) {
        crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                              : (uint16_t)(crc << 1);
    }
    return crc;
}

static uint32_t LdoLink_GetU32Le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static void LdoLink_PutU32Le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static bool LdoLink_TxFrame(uint8_t type, uint8_t sequence,
                            const uint8_t *payload, uint8_t payload_length,
                            LinkUartPri priority)
{
    uint8_t frame[LDO_PROTO_MAX_FRAME];
    uint8_t length;
    uint16_t index = 0U;
    uint16_t crc = 0xFFFFU;
    uint8_t i;

    if ((s_huart_g0 == NULL) || (payload_length > LDO_PROTO_MAX_PAYLOAD)) {
        return false;
    }

    length = (uint8_t)(payload_length + LDO_PROTO_MIN_LENGTH);
    frame[index++] = LDO_PROTO_SOF1;
    frame[index++] = LDO_PROTO_SOF2;
    frame[index++] = length;
    frame[index++] = type;
    frame[index++] = sequence;
    crc = LdoLink_Crc16Update(crc, length);
    crc = LdoLink_Crc16Update(crc, type);
    crc = LdoLink_Crc16Update(crc, sequence);
    for (i = 0U; i < payload_length; i++) {
        frame[index++] = payload[i];
        crc = LdoLink_Crc16Update(crc, payload[i]);
    }
    frame[index++] = (uint8_t)crc;
    frame[index++] = (uint8_t)(crc >> 8);

    if (!LinkUart_Submit(&s_link, priority, 0U, frame, index)) {
        Debug_Printf("[LDO] binary TX queue full type=0x%02X seq=%u\r\n",
                     (unsigned int)type, (unsigned int)sequence);
        return false;
    }
    return true;
}

static void LdoLink_RememberHostReplay(uint8_t seq, uint8_t ack, uint8_t reason)
{
    s_host_replay_valid = true;
    s_host_replay_seq = seq;
    s_host_replay_ack = ack;
    s_host_replay_reason = reason;
}

static bool LdoLink_HostResultWaiting(void)
{
    return s_host_result_ready || s_host_hold_valid;
}

static void LdoLink_FlushHeldHostResult(void)
{
    if (!s_host_hold_valid) {
        return;
    }
    if (!Ldo_TryPostHostResult(&s_host_result_ready, &s_host_result_seq,
                               &s_host_result_ack, &s_host_result_reason,
                               s_host_hold_seq, s_host_hold_ack != 0U,
                               s_host_hold_reason)) {
        return;
    }
    LdoLink_RememberHostReplay(s_host_hold_seq, s_host_hold_ack,
                               s_host_hold_reason);
    s_host_hold_valid = false;
}

static void LdoLink_PostHostResult(uint8_t seq, bool ack, uint8_t reason)
{
    uint8_t ack_byte = ack ? 1U : 0U;

    if (!Ldo_TryPostHostResult(&s_host_result_ready, &s_host_result_seq,
                               &s_host_result_ack, &s_host_result_reason,
                               seq, ack, reason)) {
        /* The unread slot stays. This completion waits for the next take. */
        if (!s_host_hold_valid) {
            s_host_hold_valid = true;
            s_host_hold_seq = seq;
            s_host_hold_ack = ack_byte;
            s_host_hold_reason = reason;
        }
        s_host_inflight = false;
        return;
    }
    LdoLink_RememberHostReplay(seq, ack_byte, reason);
    s_host_inflight = false;
}

static void LdoLink_ClearPendingAcks(void)
{
    s_ack_set_ok = false;
    s_ack_out_on_ok = false;
    s_ack_out_off_ok = false;
    s_nack_seen = false;
    s_nack_reason = 0U;
    s_nack_line[0] = '\0';
    s_pending = LDO_PENDING_NONE;
}

static void LdoLink_HardKillFromFault(const char *why, uint8_t reason);

static void LdoLink_EnterState(LdoLink_CtrlState_t next, uint32_t now_ms)
{
    /* Failed SET/OUT retries must stop once, not restart from FAULT on
     * the next task tick while the old ON request is still true. */
    if (next == LDO_G0_CTRL_FAULT && s_output_wanted) {
        LdoLink_HardKillFromFault("G0 startup/command failed", LDO_STOP_START_FAILURE);
        return;
    }
    if (s_ctrl != next) {
        if (next == LDO_G0_CTRL_FAULT && s_stop_reason == LDO_STOP_NONE)
            s_stop_reason = LDO_STOP_START_FAILURE;
        Debug_Printf("[LDO] ctrl %u -> %u\r\n",
                     (unsigned int)s_ctrl, (unsigned int)next);
        s_ctrl = next;
        s_state_since_ms = now_ms;
        s_status.ctrl_state = next;
    }
}

static void LdoLink_HardKillFromFault(const char *why, uint8_t reason)
{
    if (s_stop_reason == LDO_STOP_NONE) s_stop_reason = reason;
    s_kill_confirm.active = false;
    Debug_Printf("[LDO] HARD KILL PB7 (%s)\r\n", (why != NULL) ? why : "?");
    LdoLink_SetPermitPin(false);
    s_dcdc_permit_request = false;
    s_output_wanted = false;
    s_status.output_wanted = false;
    LdoPrereg_SetPermitOverrideOff(true);
    LdoPrereg_SetForceDisable(true);
    LdoLink_ClearPendingAcks();
    if (s_host_inflight) {
        LdoLink_PostHostResult(s_host_inflight_seq, false,
                               (reason == LDO_STOP_G0_LINK || reason == LDO_STOP_HOST_LINK)
                                   ? H7_LINK_NACK_LINK : H7_LINK_NACK_UNSAFE);
    }
    s_host_pending.valid = false;
    LdoLink_EnterState(LDO_G0_CTRL_FAULT, HAL_GetTick());
    PSU_Stop();
}

static bool LdoLink_SendSet(uint32_t now_ms, bool reuse_seq)
{
    uint8_t payload[8];
    uint32_t v_mv = (uint32_t)((s_g0_volts * 1000.0f) + 0.5f);
    uint32_t i_ma = (uint32_t)((s_g0_amps * 1000.0f) + 0.5f);

    LdoLink_ClearPendingAcks();
    if (!reuse_seq) {
        s_pending_seq = s_tx_sequence++;
    }
    s_pending_type = LDO_PROTO_SETPOINT;
    LdoLink_PutU32Le(&payload[0], v_mv);
    LdoLink_PutU32Le(&payload[4], i_ma);
    if (!LdoLink_TxFrame(s_pending_type, s_pending_seq, payload, sizeof(payload),
                         LINK_UART_PRI_ACK)) {
        return false;
    }

    s_pending = LDO_PENDING_SET;
    s_pending_since_ms = now_ms;
    s_setpoint_dirty = false;
    return true;
}

static bool LdoLink_SendOutOn(uint32_t now_ms)
{
    const uint8_t enabled = 1U;

    LdoLink_ClearPendingAcks();
    s_pending_seq = s_tx_sequence++;
    s_pending_type = LDO_PROTO_SET_OUTPUT;
    if (!LdoLink_TxFrame(s_pending_type, s_pending_seq, &enabled, 1U,
                         LINK_UART_PRI_ACK)) {
        return false;
    }
    s_pending = LDO_PENDING_OUT_ON;
    s_pending_since_ms = now_ms;
    return true;
}

static bool LdoLink_SendOutOff(uint32_t now_ms)
{
    const uint8_t enabled = 0U;

    LdoLink_ClearPendingAcks();
    s_pending_seq = s_tx_sequence++;
    s_pending_type = LDO_PROTO_SET_OUTPUT;
    if (!LdoLink_TxFrame(s_pending_type, s_pending_seq, &enabled, 1U,
                         LINK_UART_PRI_SAFETY)) {
        return false;
    }
    s_pending = LDO_PENDING_OUT_OFF;
    s_pending_since_ms = now_ms;
    return true;
}

static void LdoLink_HandleAck(uint8_t sequence, const uint8_t *payload,
                              uint8_t payload_length)
{
    if ((payload_length != 1U) || (s_pending == LDO_PENDING_NONE) ||
        (sequence != s_pending_seq) || (payload[0] != s_pending_type)) {
        return;
    }

    s_status.ack_ok_count++;
    if ((s_pending == LDO_PENDING_SET) && (payload[0] == LDO_PROTO_SETPOINT)) {
        s_ack_set_ok = true;
        if (s_host_inflight) {
            LdoLink_PostHostResult(s_host_inflight_seq, true, 0U);
        }
    } else if (s_pending == LDO_PENDING_OUT_ON) {
        s_ack_out_on_ok = true;
    } else if (s_pending == LDO_PENDING_OUT_OFF) {
        s_ack_out_off_ok = true;
    }
    s_pending = LDO_PENDING_NONE;
}

static void LdoLink_HandleNack(uint8_t sequence, const uint8_t *payload,
                               uint8_t payload_length)
{
    if ((payload_length != 2U) || (s_pending == LDO_PENDING_NONE) ||
        (sequence != s_pending_seq) || (payload[0] != s_pending_type)) {
        return;
    }

    s_status.nack_count++;
    s_nack_seen = true;
    s_nack_reason = payload[1];
    if (s_pending == LDO_PENDING_OUT_ON) {
        s_out_nack_ms = HAL_GetTick();
        s_out_nack_tlm_count = s_status.tlm_count;
    }
    (void)snprintf(s_nack_line, sizeof(s_nack_line),
                   "NACK type=%02X reason=%02X",
                   (unsigned int)payload[0], (unsigned int)payload[1]);
    (void)strncpy(s_status.last_nack, s_nack_line,
                  sizeof(s_status.last_nack) - 1U);
    s_status.last_nack[sizeof(s_status.last_nack) - 1U] = '\0';
}

static void LdoLink_HandleTelemetry(const uint8_t *payload,
                                    uint8_t payload_length)
{
    if (payload_length != LDO_TLM_PAYLOAD_LENGTH) {
        s_status.rx_errors++;
        return;
    }

    s_status.telemetry_valid = true;
    s_status.last_tlm_ms = HAL_GetTick();
    s_status.tlm_count++;
    s_status.vout_mv = LdoLink_GetU32Le(&payload[0]);
    s_status.iout_ma = LdoLink_GetU32Le(&payload[4]);
    s_status.vin_mv = LdoLink_GetU32Le(&payload[8]);
    s_status.dac_cv_mv = LdoLink_GetU32Le(&payload[LDO_TLM_DAC_CV_MV]);
    s_status.dac_cc_mv = LdoLink_GetU32Le(&payload[LDO_TLM_DAC_CC_MV]);
    s_status.vset_mv = LdoLink_GetU32Le(&payload[20]);
    s_status.iset_ma = LdoLink_GetU32Le(&payload[24]);
    s_status.vpre_mv = LdoLink_GetU32Le(&payload[28]);
    s_status.vpre_present = true;
    s_status.mode = payload[32];
    s_status.output_on = payload[33] != 0U;
    s_status.bleed_request = payload[LDO_TLM_BLEED] != 0U;
    s_status.pgood = payload[LDO_TLM_PGOOD] != 0U;
    s_status.fault_flags = LdoLink_GetU32Le(&payload[36]);
    if (s_status.fault_flags == 0U) {
        (void)strncpy(s_status.fault, "NONE", sizeof(s_status.fault) - 1U);
    } else {
        (void)strncpy(s_status.fault, "G0_FLAGS", sizeof(s_status.fault) - 1U);
    }
    s_status.fault[sizeof(s_status.fault) - 1U] = '\0';
    s_status.temp_centi_c[0] = LdoTlm_TempCenti(payload, 0U);
    s_status.temp_centi_c[1] = LdoTlm_TempCenti(payload, 1U);
    s_status.temp_centi_c[2] = LdoTlm_TempCenti(payload, 2U);
    s_status.temp_centi_c[3] = LdoTlm_TempCenti(payload, 3U);
    s_status.fan_percent = payload[LDO_TLM_FAN];
    s_status.kill_reported = payload[65] != 0U;
    s_status.cc_cv = payload[66] != 0U;
    s_status.outoff_reported = payload[67] != 0U;
}

static void LdoLink_DispatchFrame(void)
{
    uint8_t type = s_rx_body[0];
    uint8_t sequence = s_rx_body[1];
    const uint8_t *payload = &s_rx_body[2];
    uint8_t payload_length = (uint8_t)(s_rx_length - LDO_PROTO_MIN_LENGTH);

    s_status.rx_lines++;
    if (type == LDO_PROTO_TELEMETRY) {
        LdoLink_HandleTelemetry(payload, payload_length);
    } else if (type == LDO_PROTO_ACK) {
        LdoLink_HandleAck(sequence, payload, payload_length);
    } else if (type == LDO_PROTO_NACK) {
        LdoLink_HandleNack(sequence, payload, payload_length);
    }
}

static void LdoLink_ResetParser(void)
{
    s_rx_state = LDO_RX_WAIT_SOF1;
    s_rx_length = 0U;
    s_rx_body_index = 0U;
    s_rx_crc = 0xFFFFU;
    s_rx_received_crc = 0U;
}

static void LdoLink_ParseByte(uint8_t byte)
{
    switch (s_rx_state) {
    case LDO_RX_WAIT_SOF1:
        if (byte == LDO_PROTO_SOF1) {
            s_rx_state = LDO_RX_WAIT_SOF2;
        }
        break;
    case LDO_RX_WAIT_SOF2:
        if (byte == LDO_PROTO_SOF2) {
            s_rx_state = LDO_RX_WAIT_LENGTH;
        } else if (byte != LDO_PROTO_SOF1) {
            s_rx_state = LDO_RX_WAIT_SOF1;
        }
        break;
    case LDO_RX_WAIT_LENGTH:
        if ((byte < LDO_PROTO_MIN_LENGTH) || (byte > LDO_PROTO_MAX_LENGTH)) {
            s_status.rx_errors++;
            LdoLink_ResetParser();
            break;
        }
        s_rx_length = byte;
        s_rx_body_index = 0U;
        s_rx_crc = LdoLink_Crc16Update(0xFFFFU, byte);
        s_rx_state = LDO_RX_WAIT_BODY;
        break;
    case LDO_RX_WAIT_BODY:
        s_rx_body[s_rx_body_index++] = byte;
        s_rx_crc = LdoLink_Crc16Update(s_rx_crc, byte);
        if (s_rx_body_index >= s_rx_length) {
            s_rx_state = LDO_RX_WAIT_CRC_LOW;
        }
        break;
    case LDO_RX_WAIT_CRC_LOW:
        s_rx_received_crc = byte;
        s_rx_state = LDO_RX_WAIT_CRC_HIGH;
        break;
    case LDO_RX_WAIT_CRC_HIGH:
        s_rx_received_crc |= (uint16_t)byte << 8;
        if (s_rx_received_crc == s_rx_crc) {
            LdoLink_DispatchFrame();
        } else {
            s_status.rx_errors++;
        }
        LdoLink_ResetParser();
        break;
    default:
        LdoLink_ResetParser();
        break;
    }
}

static void LdoLink_ApplyActuators(uint32_t now_ms)
{
    uint8_t fan = s_status.fan_percent;
    bool permit;

    if (!s_status.telemetry_valid ||
        ((uint32_t)(now_ms - s_status.last_tlm_ms) > LDO_TLM_STALE_MS)) {
        fan = LDO_FAN_FAILSAFE_PERCENT;
    }

    if (fan > 100U) {
        fan = 100U;
    }

    LdoLink_SetBleed(s_status.bleed_request != 0U);
    FanPwm_SetPercent(fan);
    s_applied_fan = fan;
    s_status.fan_applied = fan;

    permit = s_dcdc_permit_request;
    if (s_applied_permit != permit) {
        LdoLink_SetPermitPin(permit);
    }
}

static bool LdoLink_TlmFresh(uint32_t now_ms)
{
    return s_status.telemetry_valid &&
           ((uint32_t)(now_ms - s_status.last_tlm_ms) <= LDO_TLM_STALE_MS);
}

static bool LdoLink_PendingTimedOut(uint32_t now_ms)
{
    return (s_pending != LDO_PENDING_NONE) &&
           ((uint32_t)(now_ms - s_pending_since_ms) >= LDO_CMD_TIMEOUT_MS);
}

static void LdoLink_CtrlTask(uint32_t now_ms)
{
    LdoLink_FlushHeldHostResult();
    s_status.output_wanted = s_output_wanted;
    s_status.ctrl_state = s_ctrl;
    if (s_ctrl != LDO_G0_CTRL_RUNNING || !s_output_wanted)
        s_kill_confirm.active = false;

    if (s_output_wanted && s_status.telemetry_valid &&
        ((uint32_t)(now_ms - s_status.last_tlm_ms) > LDO_TLM_STALE_MS)) {
        if (!s_link_drop_latched) {
            s_link_drop_latched = true;
            LdoLink_HardKillFromFault("G0 telemetry lost", LDO_STOP_G0_LINK);
            Debug_Printf("[LDO] link lost — output stays off until a new ON\r\n");
        }
    } else if (LdoLink_TlmFresh(now_ms)) {
        s_link_drop_latched = false;
    }

    if ((s_ctrl == LDO_G0_CTRL_RUNNING) && s_output_wanted &&
        LdoLink_TlmFresh(now_ms) && s_status.output_on) {
        if (PwrLimit_TripUpdate(&s_pwr_trip, now_ms,
                                s_status.vout_mv, s_status.iout_ma)) {
            PwrLimit_TripReset(&s_pwr_trip);
            LdoLink_HardKillFromFault("output overpower", LDO_STOP_OVERPOWER);
            return;
        }
    } else {
        PwrLimit_TripReset(&s_pwr_trip);
    }

    if (!s_output_wanted && (s_pending == LDO_PENDING_NONE)) {
        if ((s_ctrl != LDO_G0_CTRL_IDLE) &&
            (s_ctrl != LDO_G0_CTRL_SEND_OUT_OFF) &&
            (s_ctrl != LDO_G0_CTRL_WAIT_OUT_OFF_ACK) &&
            (s_ctrl != LDO_G0_CTRL_FAULT)) {
            s_retry_count = 0U;
            LdoLink_EnterState(LDO_G0_CTRL_SEND_OUT_OFF, now_ms);
        }
    }

    switch (s_ctrl) {
    case LDO_G0_CTRL_IDLE:
        if (s_output_wanted) {
            s_retry_count = 0U;
            LdoLink_EnterState(LDO_G0_CTRL_WAIT_LINK, now_ms);
        }
        break;

    case LDO_G0_CTRL_WAIT_LINK:
        if (!s_output_wanted) {
            LdoLink_EnterState(LDO_G0_CTRL_IDLE, now_ms);
            break;
        }
        if (LdoLink_TlmFresh(now_ms)) {
            s_retry_count = 0U;
            LdoLink_EnterState(LDO_G0_CTRL_WAIT_PERMIT, now_ms);
        }
        break;

    case LDO_G0_CTRL_WAIT_PERMIT:
        if (!s_output_wanted) {
            break;
        }
        /* PB7 follows the explicit preregulator permit request. The
         * next state independently waits for G0 VIN and PGOOD before OUT. */
        if (LdoLink_TlmFresh(now_ms) &&
            (s_status.kill_reported == 0U) &&
            LdoPrereg_IsPermitGranted() &&
            LdoLink_IsPowerPermitted()) {
            s_retry_count = 0U;
            LdoLink_EnterState(LDO_G0_CTRL_WAIT_VIN, now_ms);
        } else if ((uint32_t)(now_ms - s_state_since_ms) > 2000U) {
            Debug_Printf("[LDO] wait permit: kill=%u pin=%u granted=%u pgood=%u\r\n",
                         (unsigned int)s_status.kill_reported,
                         LdoLink_IsPowerPermitted() ? 1U : 0U,
                         LdoPrereg_IsPermitGranted() ? 1U : 0U,
                         (unsigned int)s_status.pgood);
            s_state_since_ms = now_ms;
        }
        break;

    case LDO_G0_CTRL_WAIT_VIN:
        if (!s_output_wanted) {
            break;
        }
        if (LdoLink_TlmFresh(now_ms) &&
            (s_status.pgood != 0U) &&
            (s_status.vin_mv >= LDO_VIN_MIN_MV) &&
            (s_status.kill_reported == 0U)) {
            s_retry_count = 0U;
            LdoLink_EnterState(LDO_G0_CTRL_SEND_SET, now_ms);
        } else if ((uint32_t)(now_ms - s_state_since_ms) > 2000U) {
            Debug_Printf("[LDO] wait VIN: pgood=%u vin=%lu kill=%u\r\n",
                         (unsigned int)s_status.pgood,
                         (unsigned long)s_status.vin_mv,
                         (unsigned int)s_status.kill_reported);
            s_state_since_ms = now_ms;
            if (s_status.kill_reported != 0U) {
                LdoLink_EnterState(LDO_G0_CTRL_WAIT_PERMIT, now_ms);
            }
        }
        break;

    case LDO_G0_CTRL_SEND_SET:
        if (!s_output_wanted) {
            break;
        }
        if (LdoLink_SendSet(now_ms, s_retry_count > 0U)) {
            LdoLink_EnterState(LDO_G0_CTRL_WAIT_SET_ACK, now_ms);
        } else if (++s_retry_count >= LDO_CMD_RETRY_MAX) {
            LdoLink_EnterState(LDO_G0_CTRL_FAULT, now_ms);
        }
        break;

    case LDO_G0_CTRL_WAIT_SET_ACK:
        if (!s_output_wanted &&
            (s_ack_set_ok || s_nack_seen || LdoLink_PendingTimedOut(now_ms))) {
            if (s_host_inflight && !s_ack_set_ok) {
                LdoLink_PostHostResult(s_host_inflight_seq, false,
                                       s_nack_seen ? H7_LINK_NACK_UNSAFE
                                                   : H7_LINK_NACK_TIMEOUT);
            }
            LdoLink_ClearPendingAcks();
            s_retry_count = 0U;
            LdoLink_EnterState(LDO_G0_CTRL_SEND_OUT_OFF, now_ms);
            break;
        }
        if (s_ack_set_ok) {
            s_retry_count = 0U;
            if (Ldo_SetAckRequiresVoutZero(false) &&
                (s_status.vout_mv > LDO_VOUT_ZERO_MV)) {
                LdoLink_EnterState(LDO_G0_CTRL_WAIT_VOUT_ZERO, now_ms);
            } else {
                LdoLink_EnterState(LDO_G0_CTRL_SEND_OUT_ON, now_ms);
            }
        } else if (s_nack_seen) {
            s_nack_seen = false;
            if (++s_retry_count >= LDO_CMD_RETRY_MAX) {
                LdoLink_EnterState(LDO_G0_CTRL_FAULT, now_ms);
            } else {
                LdoLink_EnterState(LDO_G0_CTRL_SEND_SET, now_ms);
            }
        } else if (LdoLink_PendingTimedOut(now_ms)) {
            s_status.cmd_timeout_count++;
            if (++s_retry_count >= LDO_CMD_RETRY_MAX) {
                LdoLink_EnterState(LDO_G0_CTRL_FAULT, now_ms);
            } else {
                LdoLink_EnterState(LDO_G0_CTRL_SEND_SET, now_ms);
            }
        }
        break;

    case LDO_G0_CTRL_WAIT_VOUT_ZERO:
        if (!s_output_wanted) {
            break;
        }
        if (!LdoLink_TlmFresh(now_ms)) {
            break;
        }
        if (s_status.vout_mv <= LDO_VOUT_ZERO_MV) {
            s_retry_count = 0U;
            LdoLink_EnterState(LDO_G0_CTRL_SEND_OUT_ON, now_ms);
        } else if ((uint32_t)(now_ms - s_state_since_ms) > 3000U) {
            /* Ask G0 to discharge, then retry zero wait. */
            (void)LdoLink_SendOutOff(now_ms);
            s_state_since_ms = now_ms;
        }
        break;

    case LDO_G0_CTRL_SEND_OUT_ON:
        if (!s_output_wanted) {
            break;
        }
        if (s_status.kill_reported != 0U) {
            LdoLink_EnterState(LDO_G0_CTRL_WAIT_PERMIT, now_ms);
            break;
        }
        if (LdoLink_SendOutOn(now_ms)) {
            LdoLink_EnterState(LDO_G0_CTRL_WAIT_OUT_ON_ACK, now_ms);
        } else if (++s_retry_count >= LDO_CMD_RETRY_MAX) {
            LdoLink_EnterState(LDO_G0_CTRL_FAULT, now_ms);
        }
        break;

    case LDO_G0_CTRL_WAIT_OUT_ON_ACK:
        if (s_ack_out_on_ok ||
            (LdoLink_TlmFresh(now_ms) && s_status.output_on &&
             (s_status.kill_reported == 0U))) {
            s_retry_count = 0U;
            LdoLink_EnterState(LDO_G0_CTRL_RUNNING, now_ms);
            Debug_Printf("[LDO] G0 OUT ON ok (vset=%lu mV iset=%lu mA)\r\n",
                         (unsigned long)((s_g0_volts * 1000.0f) + 0.5f),
                         (unsigned long)((s_g0_amps * 1000.0f) + 0.5f));
        } else if (s_nack_seen) {
            LdoOnReject_t reject;

            /* UNSAFE describes conditions at G0, not the older telemetry
             * in our snapshot. Four immediate retries formerly exhausted
             * the entire startup budget before the next 5 ms frame.
             * Wait for settling AND a new snapshot before classifying it. */
            if (((uint32_t)(now_ms - s_out_nack_ms)
                    < LDO_OUT_ON_RETRY_SETTLE_MS) ||
                (s_status.tlm_count == s_out_nack_tlm_count)) {
                break;
            }
            s_nack_seen = false;
            reject = Ldo_RejectOutOn(s_nack_reason, LdoLink_TlmFresh(now_ms),
                                     s_status.fault_flags,
                                     s_status.kill_reported, s_status.vin_mv,
                                     s_status.vout_mv, LDO_VIN_MIN_MV,
                                     LDO_VOUT_ZERO_MV, s_retry_count,
                                     LDO_CMD_RETRY_MAX);
            if (reject == LDO_ON_WAIT_PERMIT) {
                LdoLink_EnterState(LDO_G0_CTRL_WAIT_PERMIT, now_ms);
            } else if (reject == LDO_ON_WAIT_VIN) {
                LdoLink_EnterState(LDO_G0_CTRL_WAIT_VIN, now_ms);
            } else if (reject == LDO_ON_WAIT_ZERO) {
                LdoLink_EnterState(LDO_G0_CTRL_WAIT_VOUT_ZERO, now_ms);
            } else if (reject == LDO_ON_FAIL) {
                LdoLink_EnterState(LDO_G0_CTRL_FAULT, now_ms);
            } else {
                s_retry_count++;
                LdoLink_EnterState(LDO_G0_CTRL_SEND_OUT_ON, now_ms);
            }
        } else if (LdoLink_PendingTimedOut(now_ms)) {
            s_status.cmd_timeout_count++;
            if (++s_retry_count >= LDO_CMD_RETRY_MAX) {
                LdoLink_EnterState(LDO_G0_CTRL_FAULT, now_ms);
            } else {
                LdoLink_EnterState(LDO_G0_CTRL_SEND_OUT_ON, now_ms);
            }
        }
        break;

    case LDO_G0_CTRL_RUNNING:
        if (!s_output_wanted) {
            break;
        }
        if (Ldo_KillConfirmed(&s_kill_confirm,
                              LdoLink_TlmFresh(now_ms) && (s_status.kill_reported != 0U),
                              now_ms)) {
            Debug_Printf("[LDO] kill asserted while running — hard kill\r\n");
            LdoLink_HardKillFromFault("confirmed TLM kill=1", LDO_STOP_G0_KILL);
            break;
        }
        if (LdoLink_TlmFresh(now_ms) && (s_status.fault_flags != 0U)) {
            if (s_status.fault_flags == LDO_FAULT_VIN_LOW) {
                Debug_Printf("[LDO] G0 VIN_LOW; keep pre-reg alive and recover\r\n");
                LdoLink_ClearPendingAcks();
                LdoLink_EnterState(LDO_G0_CTRL_WAIT_VIN, now_ms);
            } else {
                LdoLink_HardKillFromFault("G0 fault flags", LDO_STOP_G0_FAULT);
            }
            break;
        }
        if ((s_nack_seen || LdoLink_PendingTimedOut(now_ms)) &&
            (s_pending == LDO_PENDING_SET)) {
            if (LdoLink_PendingTimedOut(now_ms)) {
                s_status.cmd_timeout_count++;
            }
            s_nack_seen = false;
            if (++s_retry_count >= LDO_CMD_RETRY_MAX) {
                if (s_host_inflight) {
                    LdoLink_PostHostResult(s_host_inflight_seq, false,
                                           H7_LINK_NACK_TIMEOUT);
                }
                s_pending = LDO_PENDING_NONE;
                s_host_pending.valid = false;
                s_setpoint_dirty = false;
            } else if (!LdoLink_SendSet(now_ms, true)) {
                s_pending = LDO_PENDING_NONE;
            }
            break;
        }
        if (s_pending == LDO_PENDING_NONE) {
            if (s_host_pending.valid &&
                Ldo_MayDispatchHostSet(LdoLink_HostResultWaiting())) {
                s_g0_volts = (float)s_host_pending.mv / 1000.0f;
                s_g0_amps = (float)s_host_pending.ma / 1000.0f;
                s_host_inflight = true;
                s_host_inflight_seq = s_host_pending.seq;
                s_host_pending.valid = false;
                s_retry_count = 0U;
                (void)LdoLink_SendSet(now_ms, false);
            } else if (s_setpoint_dirty) {
                s_retry_count = 0U;
                (void)LdoLink_SendSet(now_ms, false);
            }
        }
        break;

    case LDO_G0_CTRL_SEND_OUT_OFF:
        if (LdoLink_SendOutOff(now_ms)) {
            LdoLink_EnterState(LDO_G0_CTRL_WAIT_OUT_OFF_ACK, now_ms);
        } else {
            LdoLink_EnterState(LDO_G0_CTRL_IDLE, now_ms);
        }
        break;

    case LDO_G0_CTRL_WAIT_OUT_OFF_ACK:
        if (s_ack_out_off_ok ||
            (LdoLink_TlmFresh(now_ms) && (!s_status.output_on)) ||
            LdoLink_PendingTimedOut(now_ms)) {
            LdoLink_ClearPendingAcks();
            LdoLink_EnterState(LDO_G0_CTRL_IDLE, now_ms);
        }
        break;

    case LDO_G0_CTRL_FAULT:
        if (s_output_wanted) {
            /* Host cleared force-disable / re-requested ON. */
            if (!LdoPrereg_IsPermitGranted() && s_dcdc_permit_request) {
                /* wait */
            }
            s_retry_count = 0U;
            LdoLink_EnterState(LDO_G0_CTRL_WAIT_LINK, now_ms);
        }
        break;

    default:
        LdoLink_EnterState(LDO_G0_CTRL_IDLE, now_ms);
        break;
    }

    if ((s_pending == LDO_PENDING_NONE) && s_host_pending.valid &&
        Ldo_MayDispatchHostSet(LdoLink_HostResultWaiting()) &&
        (s_ctrl != LDO_G0_CTRL_SEND_OUT_OFF) &&
        (s_ctrl != LDO_G0_CTRL_WAIT_OUT_OFF_ACK)) {
        s_g0_volts = (float)s_host_pending.mv / 1000.0f;
        s_g0_amps = (float)s_host_pending.ma / 1000.0f;
        s_host_inflight = true;
        s_host_inflight_seq = s_host_pending.seq;
        s_host_pending.valid = false;
        s_retry_count = 0U;
        (void)LdoLink_SendSet(now_ms, false);
    }
}

void LdoLink_Init(UART_HandleTypeDef *huart_g0)
{
    memset(&s_status, 0, sizeof(s_status));
    s_status.temp_centi_c[0] = (int16_t)INT16_MIN;
    s_status.temp_centi_c[1] = (int16_t)INT16_MIN;
    s_status.temp_centi_c[2] = (int16_t)INT16_MIN;
    s_status.temp_centi_c[3] = (int16_t)INT16_MIN;
    strncpy(s_status.fault, "NONE", sizeof(s_status.fault) - 1U);

    s_huart_g0 = huart_g0;
    LdoLink_ResetParser();
    s_dcdc_permit_request = false;
    s_last_health_ms = 0U;
    s_last_recover_ms = 0U;
    s_output_wanted = false;
    s_kill_confirm.active = false;
    s_stop_reason = LDO_STOP_NONE;
    s_g0_volts = LDO_DEFAULT_V;
    s_g0_amps = LDO_DEFAULT_I;
    s_setpoint_dirty = false;
    s_host_pending.valid = false;
    s_host_inflight = false;
    s_host_result_ready = false;
    s_host_hold_valid = false;
    s_host_replay_valid = false;
    s_link_drop_latched = false;
    s_ctrl = LDO_G0_CTRL_IDLE;
    s_retry_count = 0U;
    s_tx_sequence = 0U;
    s_pending_seq = 0U;
    s_pending_type = 0U;
    s_state_since_ms = HAL_GetTick();
    LdoLink_ClearPendingAcks();

    FanPwm_Init();
    FanTach_Init();
    LdoLink_SetBleed(false);
#if (BOARD_BRINGUP_PERMIT_EARLY != 0U)
    LdoLink_SetPermitPin(true);
    s_dcdc_permit_request = true;
#else
    LdoLink_SetPermitPin(false);
#endif
    HAL_GPIO_WritePin(REMOTE_ON_GPIO_Port, REMOTE_ON_Pin, GPIO_PIN_RESET);

    LinkUart_Init(&s_link, huart_g0);
    Debug_Printf("[LDO] USART2 G0 binary link ready (460800 DMA, CRC16)\r\n");
#if (BOARD_USART2_G0_PIN_SWAP != 0U)
    Debug_Printf("[LDO] USART2 TX/RX SWAP=1 at boot (G0SWAP 0|1 to change)\r\n");
#else
    Debug_Printf("[LDO] USART2 TX/RX SWAP=0 at boot (G0SWAP 0|1 to change)\r\n");
#endif
    Debug_Printf("[LDO] Sense: LOCAL; default G0 SET V=%lu.%03lu I=%lu.%03lu\r\n",
                 (unsigned long)((uint32_t)((s_g0_volts * 1000.0f) + 0.5f) / 1000U),
                 (unsigned long)((uint32_t)((s_g0_volts * 1000.0f) + 0.5f) % 1000U),
                 (unsigned long)((uint32_t)((s_g0_amps * 1000.0f) + 0.5f) / 1000U),
                 (unsigned long)((uint32_t)((s_g0_amps * 1000.0f) + 0.5f) % 1000U));
#if (BOARD_BRINGUP_PERMIT_EARLY != 0U)
    Debug_Printf("[LDO] Bring-up: POWER_PERMIT early HIGH/ena (clear G0 POWER_KILL)\r\n");
#endif
    LdoLink_DumpDiag();
}

void LdoLink_SetDcdcPermitRequest(bool permit)
{
    s_dcdc_permit_request = permit;
}

bool LdoLink_IsDcdcPermitRequested(void)
{
    return s_dcdc_permit_request;
}

void LdoLink_RequestOutput(bool on)
{
    s_output_wanted = on;
    s_status.output_wanted = on;
    if (on) {
        s_stop_reason = LDO_STOP_NONE;
        s_kill_confirm.active = false;
        s_link_drop_latched = false;
        LdoPrereg_SetForceDisable(false);
        LdoPrereg_SetPermitOverrideOff(false);
        if (s_ctrl == LDO_G0_CTRL_FAULT) {
            LdoLink_EnterState(LDO_G0_CTRL_WAIT_LINK, HAL_GetTick());
        }
        Debug_Printf("[LDO] output WANT ON (V=%lu mV I=%lu mA)\r\n",
                     (unsigned long)((s_g0_volts * 1000.0f) + 0.5f),
                     (unsigned long)((s_g0_amps * 1000.0f) + 0.5f));
    } else {
        s_dcdc_permit_request = false;
        LdoLink_SetPermitPin(false);
        LdoPrereg_SetForceDisable(true);
        LdoPrereg_SetPermitOverrideOff(true);
        Debug_Printf("[LDO] output WANT OFF (permit dropped)\r\n");
    }
}

void LdoLink_HostLinkLost(void)
{
    LdoLink_HardKillFromFault("H7 heartbeat lost", LDO_STOP_HOST_LINK);
}

/* CLEAR is an explicit stop/recovery, never an automatic ON. G0 OFF
 * clears its console fault after it has disabled the output locally. */
void LdoLink_ClearFaults(void)
{
    s_stop_reason = LDO_STOP_NONE;
    s_kill_confirm.active = false;
    LdoLink_RequestOutput(false);
    LdoLink_ClearPendingAcks();
    if (s_host_inflight) {
        LdoLink_PostHostResult(s_host_inflight_seq, false, H7_LINK_NACK_UNSAFE);
    }
    s_host_pending.valid = false;
    s_retry_count = 0U;
    s_link_drop_latched = false;
    LdoLink_EnterState(LDO_G0_CTRL_SEND_OUT_OFF, HAL_GetTick());
}

uint8_t LdoLink_GetStopReason(void)
{
    return s_stop_reason;
}

bool LdoLink_IsOutputWanted(void)
{
    return s_output_wanted;
}

void LdoLink_SetG0Setpoint(float volts, float amps)
{
    LdoLink_SetG0Voltage(volts);
    LdoLink_SetG0Current(amps);
}

void LdoLink_SetG0Voltage(float volts)
{
    float v = LdoLink_Clampf(volts, LDO_V_MIN, LDO_V_MAX);
    if (v != s_g0_volts) {
        s_g0_volts = v;
        s_setpoint_dirty = true;
    }
}

void LdoLink_SetG0Current(float amps)
{
    float a = LdoLink_Clampf(amps, LDO_I_MIN, LDO_I_MAX);
    if (a != s_g0_amps) {
        s_g0_amps = a;
        s_setpoint_dirty = true;
    }
}

float LdoLink_GetG0Voltage(void)
{
    return s_g0_volts;
}

float LdoLink_GetG0Current(void)
{
    return s_g0_amps;
}

LdoLink_CtrlState_t LdoLink_GetCtrlState(void)
{
    return s_ctrl;
}

void LdoLink_DumpDiag(void)
{
    uint32_t isr = 0U;
    uint32_t cr1 = 0U;
    uint32_t cr2 = 0U;
    uint32_t swap = 0U;

    if (s_huart_g0 == NULL) {
        Debug_Printf("[LDO] DIAG no huart\r\n");
        return;
    }

    isr = s_huart_g0->Instance->ISR;
    cr1 = s_huart_g0->Instance->CR1;
    cr2 = s_huart_g0->Instance->CR2;
    swap = (cr2 & USART_CR2_SWAP) ? 1U : 0U;

    Debug_Printf("[LDO] DIAG swap=%lu RxSt=%u err=0x%lX ISR=0x%08lX CR1=0x%08lX "
                 "PB3=%u PB4=%u rx=%lu tlm=%lu RE=%u UE=%u RXNE=%u ORE=%u FE=%u\r\n",
                 (unsigned long)swap,
                 (unsigned int)s_huart_g0->RxState,
                 (unsigned long)s_status.last_error_code,
                 (unsigned long)isr,
                 (unsigned long)cr1,
                 (GPIOB->IDR & GPIO_PIN_3) ? 1U : 0U,
                 (GPIOB->IDR & GPIO_PIN_4) ? 1U : 0U,
                 (unsigned long)s_status.rx_bytes,
                 (unsigned long)s_status.tlm_count,
                 (cr1 & USART_CR1_RE) ? 1U : 0U,
                 (cr1 & USART_CR1_UE) ? 1U : 0U,
                 (isr & USART_ISR_RXNE_RXFNE) ? 1U : 0U,
                 (isr & USART_ISR_ORE) ? 1U : 0U,
                 (isr & USART_ISR_FE) ? 1U : 0U);
}

void LdoLink_SetUartPinSwap(bool enable)
{
    if (s_huart_g0 == NULL) {
        return;
    }

    CLEAR_BIT(s_huart_g0->Instance->CR1, USART_CR1_UE);
    if (enable) {
        SET_BIT(s_huart_g0->Instance->CR2, USART_CR2_SWAP);
    } else {
        CLEAR_BIT(s_huart_g0->Instance->CR2, USART_CR2_SWAP);
    }
    SET_BIT(s_huart_g0->Instance->CR1, USART_CR1_UE);

    s_status.first_rx_len = 0U;
    s_status.first_rx_dumped = false;
    LdoLink_ResetParser();
    (void)HAL_UART_AbortReceive(s_huart_g0);
    LdoLink_ArmRx();

    Debug_Printf("[LDO] USART2 SWAP now %u\r\n", enable ? 1U : 0U);
}

bool LdoLink_IsUartPinSwapEnabled(void)
{
    if (s_huart_g0 == NULL) {
        return false;
    }
    return (s_huart_g0->Instance->CR2 & USART_CR2_SWAP) != 0U;
}

void LdoLink_SetRemoteSense(bool enable)
{
    /* The relay clicks only after the sense self-test passes. */
    RemoteSense_Request(enable);
}

bool LdoLink_IsRemoteSenseEnabled(void)
{
    return RemoteSense_IsClosed();
}

void LdoLink_GetStatus(LdoLink_Status_t *out)
{
    if (out != NULL) {
        *out = s_status;
        out->output_wanted = s_output_wanted;
        out->ctrl_state = s_ctrl;
    }
}

void LdoLink_Task(void)
{
    uint32_t now_ms;
    uint32_t age_ms;

    LinkUart_Poll(&s_link, LdoLink_OnRxByte, NULL);
    LdoLink_DumpFirstRx();
    /* RX callbacks stamp telemetry with HAL_GetTick(). Sample time AFTER
     * parsing: a tick crossing during Poll otherwise makes now-last_tlm
     * underflow to UINT32_MAX and falsely trips the link watchdog. */
    now_ms = HAL_GetTick();

    if (s_status.last_rx_ms != 0U) {
        age_ms = now_ms - s_status.last_rx_ms;
    } else {
        age_ms = 0xFFFFFFFFu;
    }

    if (!s_status.telemetry_valid ||
        ((s_status.last_tlm_ms != 0U) &&
         ((uint32_t)(now_ms - s_status.last_tlm_ms) > LDO_TLM_STALE_MS))) {
        if (age_ms > LDO_RX_RECOVER_MS) {
            LdoLink_RecoverRx(now_ms);
        }
        if ((uint32_t)(now_ms - s_last_health_ms) >= LDO_LINK_HEALTH_MS) {
            s_last_health_ms = now_ms;
            LdoLink_DumpFirstRx();
            Debug_Printf("[LDO] G0 link weak: rx=%lu lines=%lu tlm=%lu err=%lu "
                         "age_ms=%lu ctrl=%u want=%u swap=%u\r\n",
                         (unsigned long)s_status.rx_bytes,
                         (unsigned long)s_status.rx_lines,
                         (unsigned long)s_status.tlm_count,
                         (unsigned long)s_status.rx_errors,
                         (unsigned long)age_ms,
                         (unsigned int)s_ctrl,
                         s_output_wanted ? 1U : 0U,
                         LdoLink_IsUartPinSwapEnabled() ? 1U : 0U);
            LdoLink_DumpDiag();
        }
    }

    LdoLink_CtrlTask(now_ms);
    LdoLink_ApplyActuators(now_ms);
}

void LdoLink_RxCplt(UART_HandleTypeDef *huart)
{
    (void)huart;
}

void LdoLink_OnUartError(UART_HandleTypeDef *huart)
{
    if ((huart != NULL) && (huart == s_huart_g0)) {
        s_status.rx_errors++;
        s_status.last_error_code |= huart->ErrorCode;
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        LinkUart_OnError(huart);
    }
}

int LdoLink_SubmitHostSet(uint8_t seq, uint32_t mv, uint32_t ma,
                          uint8_t *nack_reason)
{
    if ((mv > 30000U) || (ma > 5000U)) {
        if (nack_reason != NULL) {
            *nack_reason = H7_LINK_NACK_RANGE;
        }
        return LDO_HOST_SET_REPLAY_NACK;
    }
    if (Ldo_SameSeqReplay(s_host_replay_valid, s_host_replay_seq, seq)) {
        if (nack_reason != NULL) {
            *nack_reason = s_host_replay_reason;
        }
        return (s_host_replay_ack != 0U) ? LDO_HOST_SET_REPLAY_ACK
                                         : LDO_HOST_SET_REPLAY_NACK;
    }
    if (s_host_inflight && (seq == s_host_inflight_seq)) {
        return LDO_HOST_SET_QUEUED;
    }
    Ldo_PendingSetStore(&s_host_pending, mv, ma, seq);
    return LDO_HOST_SET_QUEUED;
}

bool LdoLink_TakeHostSetResult(uint8_t *seq, uint8_t *ack, uint8_t *reason)
{
    if (!s_host_result_ready || (seq == NULL) || (ack == NULL) ||
        (reason == NULL)) {
        return false;
    }
    *seq = s_host_result_seq;
    *ack = s_host_result_ack;
    *reason = s_host_result_reason;
    s_host_result_ready = false;
    return true;
}

uint8_t LdoLink_HostSetPhase(void)
{
    if (s_host_inflight || s_host_hold_valid) {
        return H7_SET_PHASE_INFLIGHT;
    }
    if (s_host_pending.valid) {
        return H7_SET_PHASE_PENDING;
    }
    return H7_SET_PHASE_IDLE;
}

bool LdoLink_IsPowerPermitted(void)
{
#if (BOARD_POWER_PERMIT_ACTIVE_HIGH != 0U)
    return HAL_GPIO_ReadPin(POWER_PERMIT_G4_GPIO_Port, POWER_PERMIT_G4_Pin) ==
           GPIO_PIN_SET;
#else
    return HAL_GPIO_ReadPin(POWER_PERMIT_G4_GPIO_Port, POWER_PERMIT_G4_Pin) ==
           GPIO_PIN_RESET;
#endif
}
