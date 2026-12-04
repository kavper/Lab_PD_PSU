#ifndef LDO_LINK_H
#define LDO_LINK_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * G0 LDO link on USART2 PB3 TX / PB4 RX (460800 8N1, DMA).
 * Protocol v2: docs/G4_LDO_UART.md and LDO_controller docs/G4_G0_UART_PROTOCOL_V2.md.
 */

typedef enum {
    LDO_G0_CTRL_IDLE = 0,
    LDO_G0_CTRL_WAIT_LINK,
    LDO_G0_CTRL_WAIT_PERMIT,
    LDO_G0_CTRL_WAIT_VIN,
    LDO_G0_CTRL_SEND_SET,
    LDO_G0_CTRL_WAIT_SET_ACK,
    LDO_G0_CTRL_WAIT_VOUT_ZERO,
    LDO_G0_CTRL_SEND_OUT_ON,
    LDO_G0_CTRL_WAIT_OUT_ON_ACK,
    LDO_G0_CTRL_RUNNING,
    LDO_G0_CTRL_SEND_OUT_OFF,
    LDO_G0_CTRL_WAIT_OUT_OFF_ACK,
    LDO_G0_CTRL_FAULT
} LdoLink_CtrlState_t;

typedef struct {
    bool telemetry_valid;
    bool output_on;
    uint8_t mode;
    uint8_t bleed_request;
    uint8_t fan_percent; /* last request from G0 */
    uint8_t fan_applied; /* duty actually written to FAN_PWM */
    uint8_t pgood;
    uint8_t kill_reported;
    uint8_t outoff_reported;
    uint8_t cc_cv;
    uint32_t vset_mv;
    uint32_t vout_mv;
    uint32_t vin_mv;
    uint32_t iset_ma;
    uint32_t iout_ma;
    uint32_t vpre_mv;
    uint32_t dac_cv_mv;
    uint32_t dac_cc_mv;
    int16_t temp_centi_c[4]; /* T1..T4, °C×10 from G0; INT16_MIN = missing */
    uint32_t fault_flags;
    bool vpre_present;
    uint32_t last_tlm_ms;
    uint32_t last_rx_ms;
    uint32_t tlm_count;
    uint32_t rx_bytes;
    uint32_t rx_lines;
    uint32_t rx_errors;
    uint32_t last_error_code; /* HAL_UART_ERROR_* latch */
    uint8_t first_rx[16];
    uint8_t first_rx_len;
    bool first_rx_dumped;
    char fault[24];
    char last_nack[48];
    LdoLink_CtrlState_t ctrl_state;
    bool output_wanted;
    uint32_t ack_ok_count;
    uint32_t nack_count;
    uint32_t cmd_timeout_count;
} LdoLink_Status_t;

void LdoLink_Init(UART_HandleTypeDef *huart_g0);
void LdoLink_Task(void);
void LdoLink_RxCplt(UART_HandleTypeDef *huart);
void LdoLink_OnUartError(UART_HandleTypeDef *huart);

void LdoLink_SetDcdcPermitRequest(bool permit);
bool LdoLink_IsDcdcPermitRequested(void);
void LdoLink_GetStatus(LdoLink_Status_t *out);
bool LdoLink_IsPowerPermitted(void);

/* G0 final-output control (binary atomic SETPOINT / SET_OUTPUT). */
void LdoLink_RequestOutput(bool on);
void LdoLink_ClearFaults(void);
void LdoLink_HostLinkLost(void);
/* Durable supervisory cause, exported in AUX byte 30. Reset on CLEAR/new ON. */
enum { LDO_STOP_NONE, LDO_STOP_HOST_LINK, LDO_STOP_G0_LINK,
       LDO_STOP_G0_KILL, LDO_STOP_G0_FAULT, LDO_STOP_START_FAILURE,
       LDO_STOP_OVERPOWER };
uint8_t LdoLink_GetStopReason(void);
bool LdoLink_IsOutputWanted(void);
void LdoLink_SetG0Setpoint(float volts, float amps);
void LdoLink_SetG0Voltage(float volts);
void LdoLink_SetG0Current(float amps);
float LdoLink_GetG0Voltage(void);
float LdoLink_GetG0Current(void);
LdoLink_CtrlState_t LdoLink_GetCtrlState(void);

/* Host SET: one G0 transaction in flight, one overwritten pending V+I.
 * Result is delivered only after the G0 ACK/NACK/timeout. Same SEQ replays. */
#define LDO_HOST_SET_QUEUED          0
#define LDO_HOST_SET_REPLAY_ACK      1
#define LDO_HOST_SET_REPLAY_NACK     2
int LdoLink_SubmitHostSet(uint8_t seq, uint32_t mv, uint32_t ma,
                          uint8_t *nack_reason);
bool LdoLink_TakeHostSetResult(uint8_t *seq, uint8_t *ack, uint8_t *reason);
uint8_t LdoLink_HostSetPhase(void);

/*
 * Remote sense relay (PB6 REMOTE_ON, K1). Default OFF = local Kelvin.
 * Host "REMOTE ON" only requests remote. The relay clicks after the
 * PB14/PB0/PB1 self-test says the leads are on the right nodes.
 * The DCDC loop still regulates from ADC_VOUT (PB2). K1 switches the LDO
 * feedback sense, not the preregulator ADC.
 */
void LdoLink_SetRemoteSense(bool enable);
bool LdoLink_IsRemoteSenseEnabled(void);

/* Bench: dump USART2 ISR/GPIO/SWAP; optional runtime TX/RX SWAP. */
void LdoLink_DumpDiag(void);
void LdoLink_SetUartPinSwap(bool enable);
bool LdoLink_IsUartPinSwapEnabled(void);

#endif /* LDO_LINK_H */
