#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/message_buffer.h"
#include "esp_log.h"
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
#define PM3_SUCCESS         0
#define PM3_EOPABORTED      (-5)    // the PM5 refused: a client is active

#define SEQ_PING_COUNT      20
#define SEQ_PING_LEN        32
#define SEQ_PING_GAP_MS     100
#define SEQ_REPLY_MS        1000
#define SEQ_TASK_STACK      3072
#define SEQ_RX_BUF          1024

static app_standalone_send_fn s_send;
static MessageBufferHandle_t s_rx;
static volatile app_seq_status_t s_status;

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
    uint8_t frame[NG_CMD_HDR + SEQ_PING_LEN + NG_POST];
    if (len > SEQ_PING_LEN) {
        return ESP_ERR_INVALID_SIZE;
    }
    put32(frame, NG_CMD_MAGIC);
    put16(frame + 4, (uint16_t)(len | 0x8000));   // ng bit
    put16(frame + 6, cmd);
    memcpy(frame + NG_CMD_HDR, data, len);
    put16(frame + NG_CMD_HDR + len, NG_CMD_POST_MAGIC);
    return s_send(frame, NG_CMD_HDR + len + NG_POST);
}

// Waits for the reply to `cmd`. Returns its length, 0 on timeout; *status gets the PM3 status.
static size_t wait_reply(uint16_t cmd, uint8_t *data, size_t max, int8_t *status) {
    uint8_t buf[NG_RSP_HDR + SEQ_PING_LEN + NG_POST];
    TickType_t until = xTaskGetTickCount() + pdMS_TO_TICKS(SEQ_REPLY_MS);
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        if ((int32_t)(until - now) <= 0) {
            return 0;
        }
        size_t n = xMessageBufferReceive(s_rx, buf, sizeof(buf), until - now);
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
        size_t n = wait_reply(PM3_CMD_PING, in, sizeof(in), &st);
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

static void seq_task(void *arg) {
    (void)arg;
    seq_ping();
    ESP_LOGI(TAG, "sequence %u: state %u, %u/%u ok", s_status.id, s_status.state, s_status.ok, s_status.sent);
    vTaskDelete(NULL);
}

esp_err_t app_standalone_init(app_standalone_send_fn send) {
    s_send = send;
    s_rx = xMessageBufferCreate(SEQ_RX_BUF);
    return (s_rx != NULL) ? ESP_OK : ESP_ERR_NO_MEM;
}

void app_standalone_on_reply(const uint8_t *data, uint16_t len) {
    if ((s_rx == NULL) || (s_status.state != APP_SEQ_RUNNING)) {
        return;
    }
    if (xMessageBufferSend(s_rx, data, len, 0) != len) {
        ESP_LOGW(TAG, "reply of %u B dropped", len);
    }
}

esp_err_t app_standalone_run(uint8_t id) {
    if (id != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((s_rx == NULL) || (s_status.state == APP_SEQ_RUNNING)) {
        return ESP_ERR_INVALID_STATE;
    }
    memset((void *)&s_status, 0, sizeof(s_status));
    s_status.id = id;
    s_status.state = APP_SEQ_RUNNING;
    if (xTaskCreate(seq_task, "seqTask", SEQ_TASK_STACK, NULL, 5, NULL) != pdPASS) {
        s_status.state = APP_SEQ_FAILED;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void app_standalone_get_status(app_seq_status_t *out) {
    memcpy(out, (const void *)&s_status, sizeof(*out));
}
