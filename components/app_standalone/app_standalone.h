#ifndef APP_STANDALONE_H
#define APP_STANDALONE_H

#include <stdint.h>
#include "esp_err.h"

// Forward endpoint for traffic between the PM5 and this module (see STANDALONE-DESIGN.md)
#define APP_STANDALONE_EP           2

typedef enum {
    APP_SEQ_IDLE = 0,
    APP_SEQ_RUNNING,
    APP_SEQ_DONE,
    APP_SEQ_BUSY,       // the PM5 answered PM3_EOPABORTED: a client took over
    APP_SEQ_FAILED,     // no or bad reply
    APP_SEQ_SIMULATING, // a simulation runs until the PM5 button ends it
} app_seq_state_t;

// Stored dump: MIFARE Classic 1K, in pieces of one emulator write (16 blocks)
#define APP_STANDALONE_DUMP_CHUNK   256
#define APP_STANDALONE_DUMP_SLOTS  8
#define APP_STANDALONE_DUMP_PIECES  4

// Response payload of APP_CMD_GET_SEQUENCE_STATUS
typedef struct __attribute__((packed)) {
    uint8_t state;      // app_seq_state_t
    uint8_t id;
    uint8_t sent;       // commands sent
    uint8_t ok;         // replies that checked out
    int8_t  last_status; // PM3 status of the last reply
} app_seq_status_t;

typedef struct __attribute__((packed)) {
    uint8_t active;   // slot the next button start simulates
    uint8_t stored;   // bit n: slot n holds a dump
} app_dump_info_t;

// Sends one NG frame to the PM5 on the local endpoint.
typedef esp_err_t (*app_standalone_send_fn)(const uint8_t *frame, uint16_t len);

esp_err_t app_standalone_init(app_standalone_send_fn send);
// A reply frame from the PM5 for the local endpoint (APP_CMD_SEND_FORWARD_DATA_TO).
void app_standalone_on_reply(const uint8_t *data, uint16_t len);
// ESP_ERR_INVALID_ARG: unknown id. ESP_ERR_INVALID_STATE: one is running.
#define APP_STANDALONE_SLOT_NEXT  0xFF   // run: the active slot, then make the next stored one active
// slot: for sequence 1, < 0 for the active slot.
esp_err_t app_standalone_run(uint8_t id, int slot);
// Ends a running sequence; the host link was reset.
void app_standalone_cancel(void);
void app_standalone_get_status(app_seq_status_t *out);
// Stores piece idx of count of the dump in NVS; piece 0 replaces the old dump.
esp_err_t app_standalone_dump_write(uint8_t slot, uint8_t idx, uint8_t count, const uint8_t *data, uint16_t len);
esp_err_t app_standalone_dump_info(app_dump_info_t *info);
esp_err_t app_standalone_dump_select(uint8_t slot);
esp_err_t app_standalone_dump_erase(uint8_t slot);

#endif
