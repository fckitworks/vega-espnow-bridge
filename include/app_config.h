#pragma once

/* ---- Vega USB ---------------------------------------------------------- */
#define VEGA_USB_VID              0x28E9 /* GD32-CDC_ACM */
#define VEGA_USB_PID              0x018A
#define VEGA_USB_BAUD             921600u

#define VEGA_DTR_PULSE_MS         250u
#define VEGA_AUTH_TIMEOUT_MS      2000u
#define VEGA_POLL_TIMEOUT_MS      250u
#define VEGA_DISCOVERY_TIMEOUT_MS 220u
#define VEGA_MAX_CONSECUTIVE_TIMEOUTS 3

/* Wrong PIN => tracker cooldown (~2 min), so never retry faster than this. */
#define VEGA_BACKOFF_REJECTED_MS  120000u
#define VEGA_RECOVERY_DELAY_MS    750u

/* Poll gap between full rounds (a round itself takes ~100-300 ms). */
#ifndef VEGA_POLL_GAP_MS
#define VEGA_POLL_GAP_MS          100u
#endif

/* ---- ESP-NOW ----------------------------------------------------------- */
#ifndef ESPNOW_CHANNEL
#define ESPNOW_CHANNEL            1u   /* must match on sender and receiver, 1..11 */
#endif
#ifndef ESPNOW_SEND_TIMEOUT_MS
#define ESPNOW_SEND_TIMEOUT_MS    40u
#endif
#define ESPNOW_SEND_RETRIES       2
/* Heartbeat keeps the ESP-NOW link known to be alive without tracker data. */
#ifndef ESPNOW_HEARTBEAT_MS
#define ESPNOW_HEARTBEAT_MS       500u
#endif

/*
 * PIN is supplied at build time from the environment:
 *   export VEGA_PIN='...'
 *   pio run -e sender
 * It is deliberately not stored in the repository or printed in logs.
 */
#ifndef VEGA_PIN
#define VEGA_PIN ""
#endif
