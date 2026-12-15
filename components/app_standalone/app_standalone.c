#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/message_buffer.h"
#include "esp_log.h"
#include "nvs.h"
#include "app_standalone.h"

static const char *TAG = "app_standalone";

// pm3 NG frame layout (proxmark3 include/pm3_cmd.h)
#define NG_CMD_MAGIC        0x61334d50  // PM3a
#define NG_CMD_POST_MAGIC   0x3361      // a3, accepted in place of a CRC
#define NG_RSP_MAGIC        0x62334d50  // PM3b
#define NG_CMD_HDR          8
#define NG_RSP_HDR          10
#define NG_POST             2
#define PM3_CMD_PING        0x0109
#define PM3_CMD_MF_EML_MEMSET   0x0602
#define PM3_CMD_MF_SIMULATE     0x0610
#define PM3_SUCCESS         0
#define PM3_EOPABORTED      (-5)    // the PM5 refused (a client is active), or the button ended a sim

#define MF_EML_CLEAR        0x01    // MFEMUL_MEMSET_CLEAR
#define MF_SIM_FLAGS        0x0041  // FLAG_MF_1K | FLAG_INTERACTIVE (replies when it ends), UID from emulator memory
#define MF_BLOCK            16

#define SEQ_PING_COUNT      20
#define SEQ_PING_LEN        32
#define SEQ_PING_GAP_MS     100
#define SEQ_REPLY_MS        1000
#define SEQ_MEMSET_MS       3000
#define SEQ_CANCEL_POLL_MS  500
#define SEQ_TASK_STACK      4096
#define SEQ_RX_BUF          1024
#define SEQ_DATA_MAX        (5 + APP_STANDALONE_DUMP_CHUNK)   // mf_eml_memset_t + one piece
#define SEQ_RSP_MAX         256

#define DUMP_NS             "sa_dump"

static app_standalone_send_fn s_send;
static MessageBufferHandle_t s_rx;
static volatile app_seq_status_t s_status;
static volatile bool s_cancel;
static uint8_t s_slot;   // slot sequence 1 simulates

static void put16(uint8_t *p, uint16_t v) {
    p[0] = v & 0xFF;
    p[1] = v >> 8;
}

static void put32(uint8_t *p, uint32_t v) {
    put16(p, v & 0xFFFF);
    put16(p + 2, v >> 16);
}

static uint16_t get16(const uint8_t *p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}

static esp_err_t send_ng(uint16_t cmd, const uint8_t *data, uint16_t len) {
    static uint8_t frame[NG_CMD_HDR + SEQ_DATA_MAX + NG_POST];   // seqTask only
    if (len > SEQ_DATA_MAX) {
        return ESP_ERR_INVALID_SIZE;
    }
    put32(frame, NG_CMD_MAGIC);
    put16(frame + 4, (uint16_t)(len | 0x8000));   // ng bit
    put16(frame + 6, cmd);
    memcpy(frame + NG_CMD_HDR, data, len);
    put16(frame + NG_CMD_HDR + len, NG_CMD_POST_MAGIC);
    return s_send(frame, NG_CMD_HDR + len + NG_POST);
}

// Waits for the reply to `cmd`, forever with timeout_ms 0. Returns its data length
// (1 if empty), 0 on timeout; *status gets the PM3 status.
static size_t wait_reply(uint16_t cmd, uint8_t *data, size_t max, int8_t *status, uint32_t timeout_ms) {
    static uint8_t buf[NG_RSP_HDR + SEQ_RSP_MAX + NG_POST];   // seqTask only
    TickType_t until = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    for (;;) {
        if (s_cancel) {
            return 0;
        }
        TickType_t wait = pdMS_TO_TICKS(SEQ_CANCEL_POLL_MS);
        if (timeout_ms) {
            TickType_t now = xTaskGetTickCount();
            if ((int32_t)(until - now) <= 0) {
                return 0;
            }
            if ((TickType_t)(until - now) < wait) {
                wait = until - now;
            }
        }
        size_t n = xMessageBufferReceive(s_rx, buf, sizeof(buf), wait);
        if (n < NG_RSP_HDR + NG_POST) {
            continue;   // timeout, or a frame too short to be a reply
        }
        uint32_t magic = get16(buf) | ((uint32_t)get16(buf + 2) << 16);
        uint16_t len = get16(buf + 4) & 0x7FFF;
        if ((magic != NG_RSP_MAGIC) || (get16(buf + 8) != cmd) || (NG_RSP_HDR + len + NG_POST > n)) {
            continue;   // a stale reply to an earlier command
        }
        *status = (int8_t)buf[6];
        size_t copy = (len < max) ? len : max;
        memcpy(data, buf + NG_RSP_HDR, copy);
        return (len > 0) ? copy : 1;
    }
}

// Sequence 0: ping the PM5 SEQ_PING_COUNT times and check each echo.
static void seq_ping(void) {
    uint8_t out[SEQ_PING_LEN];
    uint8_t in[SEQ_PING_LEN];
    for (int i = 0; i < SEQ_PING_COUNT; i++) {
        for (int b = 0; b < SEQ_PING_LEN; b++) {
            out[b] = (uint8_t)(i * 7 + b);
        }
        xMessageBufferReset(s_rx);
        if (send_ng(PM3_CMD_PING, out, sizeof(out)) != ESP_OK) {
            s_status.state = APP_SEQ_FAILED;
            return;
        }
        s_status.sent++;
        int8_t st = 0;
        size_t n = wait_reply(PM3_CMD_PING, in, sizeof(in), &st, SEQ_REPLY_MS);
        if (n == 0) {
            s_status.state = APP_SEQ_FAILED;
            return;
        }
        s_status.last_status = st;
        if (st == PM3_EOPABORTED) {
            s_status.state = APP_SEQ_BUSY;
            return;
        }
        if ((st != PM3_SUCCESS) || (n != sizeof(out)) || memcmp(in, out, sizeof(out)) != 0) {
            s_status.state = APP_SEQ_FAILED;
            return;
        }
        s_status.ok++;
        vTaskDelay(pdMS_TO_TICKS(SEQ_PING_GAP_MS));
    }
    s_status.state = APP_SEQ_DONE;
}

// Sends one command and checks its status. False stops the sequence.
static bool step(uint16_t cmd, const uint8_t *data, uint16_t len, uint32_t timeout_ms, size_t *rlen) {
    xMessageBufferReset(s_rx);
    if (send_ng(cmd, data, len) != ESP_OK) {
        s_status.state = APP_SEQ_FAILED;
        return false;
    }
    s_status.sent++;
    int8_t st = 0;
    uint8_t in[8];
    size_t n = wait_reply(cmd, in, sizeof(in), &st, timeout_ms);
    if (rlen) {
        *rlen = n;
    }
    if (n == 0) {
        s_status.state = APP_SEQ_FAILED;
        return false;
    }
    s_status.last_status = st;
    if (st == PM3_EOPABORTED) {
        s_status.state = APP_SEQ_BUSY;
        return false;
    }
    if (st != PM3_SUCCESS) {
        s_status.state = APP_SEQ_FAILED;
        return false;
    }
    s_status.ok++;
    return true;
}

// NVS keys per slot: "<slot>n" piece count, "<slot>c<idx>" pieces; "act" the active slot.
static void slot_key(char *key, uint8_t slot, char kind, uint8_t idx) {
    key[0] = (char)('0' + slot);
    key[1] = kind;
    key[2] = (char)('0' + idx / 10);
    key[3] = (char)('0' + idx % 10);
    key[4] = 0;
    if (kind == 'n') {
        key[2] = 0;
    }
}

static uint8_t stored_slots(nvs_handle_t h) {
    uint8_t map = 0;
    for (uint8_t s = 0; s < APP_STANDALONE_DUMP_SLOTS; s++) {
        char key[6];
        uint8_t n = 0;
        slot_key(key, s, 'n', 0);
        if ((nvs_get_u8(h, key, &n) == ESP_OK) && (n > 0)) {
            map |= (uint8_t)(1u << s);
        }
    }
    return map;
}

static uint8_t next_slot(uint8_t map, uint8_t from) {
    for (uint8_t i = 1; i <= APP_STANDALONE_DUMP_SLOTS; i++) {
        uint8_t s = (uint8_t)((from + i) % APP_STANDALONE_DUMP_SLOTS);
        if (map & (1u << s)) {
            return s;
        }
    }
    return from;
}

// Sequence 1: load the stored MIFARE Classic 1K dump into emulator memory and
// simulate it until the PM5 button (or host data) ends the simulation.
static void seq_dump_sim(void) {
    nvs_handle_t h;
    uint8_t count = 0;
    char key[6];
    slot_key(key, s_slot, 'n', 0);
    if ((nvs_open(DUMP_NS, NVS_READONLY, &h) != ESP_OK) || (nvs_get_u8(h, key, &count) != ESP_OK) ||
            (count == 0) || (count > APP_STANDALONE_DUMP_PIECES)) {
        ESP_LOGW(TAG, "no stored dump");
        s_status.state = APP_SEQ_FAILED;
        return;
    }
    static uint8_t req[SEQ_DATA_MAX];   // mf_eml_memset_t + data
    for (uint8_t i = 0; i < count; i++) {
        slot_key(key, s_slot, 'c', i);
        size_t len = APP_STANDALONE_DUMP_CHUNK;
        if (nvs_get_blob(h, key, req + 5, &len) != ESP_OK || (len != APP_STANDALONE_DUMP_CHUNK)) {
            nvs_close(h);
            s_status.state = APP_SEQ_FAILED;
            return;
        }
        uint16_t blockno = (uint16_t)(i * (APP_STANDALONE_DUMP_CHUNK / MF_BLOCK));
        req[0] = blockno & 0xFF;
        req[1] = blockno >> 8;
        req[2] = APP_STANDALONE_DUMP_CHUNK / MF_BLOCK;
        req[3] = MF_BLOCK;
        req[4] = (i == 0) ? MF_EML_CLEAR : 0;
        if (!step(PM3_CMD_MF_EML_MEMSET, req, 5 + APP_STANDALONE_DUMP_CHUNK, SEQ_MEMSET_MS, NULL)) {
            nvs_close(h);
            return;
        }
    }
    nvs_close(h);

    uint8_t sim[16] = {0};   // mf_sim_t: flags, exitAfter, uid[10], atqa, sak
    sim[0] = MF_SIM_FLAGS & 0xFF;
    sim[1] = MF_SIM_FLAGS >> 8;
    s_status.state = APP_SEQ_SIMULATING;
    // The button ends a running sim with PM3_EOPABORTED plus nonce data; a refusal has no data.
    size_t rlen = 0;
    if (step(PM3_CMD_MF_SIMULATE, sim, sizeof(sim), 0, &rlen) || ((s_status.last_status == PM3_EOPABORTED) && (rlen > 1))) {
        s_status.state = APP_SEQ_DONE;
    }
}

static void seq_task(void *arg) {
    (void)arg;
    if (s_status.id == 1) {
        seq_dump_sim();
    } else {
        seq_ping();
    }
    ESP_LOGI(TAG, "sequence %u: state %u, %u/%u ok", s_status.id, s_status.state, s_status.ok, s_status.sent);
    vTaskDelete(NULL);
}

esp_err_t app_standalone_init(app_standalone_send_fn send) {
    s_send = send;
    s_rx = xMessageBufferCreate(SEQ_RX_BUF);
    return (s_rx != NULL) ? ESP_OK : ESP_ERR_NO_MEM;
}

void app_standalone_on_reply(const uint8_t *data, uint16_t len) {
    if ((s_rx == NULL) || ((s_status.state != APP_SEQ_RUNNING) && (s_status.state != APP_SEQ_SIMULATING))) {
        return;
    }
    if ((len > NG_RSP_HDR + SEQ_RSP_MAX + NG_POST) || (xMessageBufferSend(s_rx, data, len, 0) != len)) {
        ESP_LOGW(TAG, "reply of %u B dropped", len);
    }
}

esp_err_t app_standalone_run(uint8_t id, int slot) {
    if (id > 1) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((s_rx == NULL) || (s_status.state == APP_SEQ_RUNNING) || (s_status.state == APP_SEQ_SIMULATING)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (id == 1) {
        app_dump_info_t info;
        esp_err_t err = app_standalone_dump_info(&info);
        if (err != ESP_OK) {
            return err;
        }
        if (slot == APP_STANDALONE_SLOT_NEXT) {
            slot = info.active;
            nvs_handle_t h;
            if (nvs_open(DUMP_NS, NVS_READWRITE, &h) == ESP_OK) {
                nvs_set_u8(h, "act", next_slot(info.stored, info.active));
                nvs_commit(h);
                nvs_close(h);
            }
        } else if (slot < 0) {
            slot = info.active;
        }
        if ((slot >= APP_STANDALONE_DUMP_SLOTS) || !(info.stored & (1u << slot))) {
            return ESP_ERR_NOT_FOUND;
        }
        s_slot = (uint8_t)slot;
    }
    memset((void *)&s_status, 0, sizeof(s_status));
    s_cancel = false;
    s_status.id = id;
    s_status.state = APP_SEQ_RUNNING;
    if (xTaskCreate(seq_task, "seqTask", SEQ_TASK_STACK, NULL, 5, NULL) != pdPASS) {
        s_status.state = APP_SEQ_FAILED;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void app_standalone_cancel(void) {
    if ((s_status.state == APP_SEQ_RUNNING) || (s_status.state == APP_SEQ_SIMULATING)) {
        s_cancel = true;
    }
}

void app_standalone_get_status(app_seq_status_t *out) {
    memcpy(out, (const void *)&s_status, sizeof(*out));
}

static esp_err_t erase_slot(nvs_handle_t h, uint8_t slot) {
    char key[6];
    slot_key(key, slot, 'n', 0);
    esp_err_t err = nvs_erase_key(h, key);
    for (uint8_t i = 0; i < APP_STANDALONE_DUMP_PIECES; i++) {
        slot_key(key, slot, 'c', i);
        esp_err_t e = nvs_erase_key(h, key);
        if ((e != ESP_OK) && (e != ESP_ERR_NVS_NOT_FOUND)) {
            err = e;
        }
    }
    return (err == ESP_ERR_NVS_NOT_FOUND) ? ESP_OK : err;
}

esp_err_t app_standalone_dump_write(uint8_t slot, uint8_t idx, uint8_t count, const uint8_t *data, uint16_t len) {
    if ((slot >= APP_STANDALONE_DUMP_SLOTS) || (count == 0) || (count > APP_STANDALONE_DUMP_PIECES) || (idx >= count) ||
            (len != APP_STANDALONE_DUMP_CHUNK)) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(DUMP_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    char key[6];
    if (idx == 0) {
        err = erase_slot(h, slot);   // a new dump replaces the slot's old one
    }
    if (err == ESP_OK) {
        slot_key(key, slot, 'c', idx);
        err = nvs_set_blob(h, key, data, len);
    }
    if ((err == ESP_OK) && (idx == count - 1)) {
        slot_key(key, slot, 'n', 0);
        err = nvs_set_u8(h, key, count);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

esp_err_t app_standalone_dump_info(app_dump_info_t *info) {
    memset(info, 0, sizeof(*info));
    nvs_handle_t h;
    esp_err_t err = nvs_open(DUMP_NS, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;   // nothing stored yet
    }
    if (err != ESP_OK) {
        return err;
    }
    info->stored = stored_slots(h);
    if ((nvs_get_u8(h, "act", &info->active) != ESP_OK) || (info->active >= APP_STANDALONE_DUMP_SLOTS) ||
            !(info->stored & (1u << info->active))) {
        info->active = next_slot(info->stored, APP_STANDALONE_DUMP_SLOTS - 1);
    }
    nvs_close(h);
    return ESP_OK;
}

esp_err_t app_standalone_dump_select(uint8_t slot) {
    app_dump_info_t info;
    esp_err_t err = app_standalone_dump_info(&info);
    if (err != ESP_OK) {
        return err;
    }
    if ((slot >= APP_STANDALONE_DUMP_SLOTS) || !(info.stored & (1u << slot))) {
        return ESP_ERR_NOT_FOUND;
    }
    nvs_handle_t h;
    err = nvs_open(DUMP_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_u8(h, "act", slot);
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    return err;
}

esp_err_t app_standalone_dump_erase(uint8_t slot) {
    if (slot >= APP_STANDALONE_DUMP_SLOTS) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(DUMP_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = erase_slot(h, slot);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}
