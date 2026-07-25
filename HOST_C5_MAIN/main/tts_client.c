/*
 * TTS Client — Doubao TTS V3 HTTP
 *
 *   POST https://openspeech.bytedance.com/api/v3/tts/unidirectional
 *
 * Response: JSON Lines with base64 "data" fields.
 * We accumulate the full HTTP body into PSRAM, then parse/decode/play.
 */
#include "tts_client.h"

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_http_client.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include "cJSON.h"
#include "audio_out.h"

extern esp_err_t esp_crt_bundle_attach(void *conf);

static const char *TAG = "tts_client";

#define TTS_V3_URL      "https://openspeech.bytedance.com/api/v3/tts/unidirectional"
#define TTS_RESOURCE_ID "seed-tts-2.0"
#define TTS_SPEAKER     "zh_female_vv_uranus_bigtts"

static char s_appid[64]         = "YOUR_APPID";
static char s_access_token[128] = "YOUR_TOKEN";
static volatile bool s_processing = false;
#define TTS_REQUEST_QUEUE_LEN 2
typedef struct { char text[61]; } tts_request_t;
static QueueHandle_t s_request_queue = NULL;
static TaskHandle_t s_worker_task = NULL;

/* Buffer sizes — allocated from PSRAM (ESP32-C5 has 8MB) */
#define HTTP_BUF_CAP    393216   /* 384KB — enough for ~30 Chinese chars of TTS */
#define B64_BUF_CAP     393216   /* 384KB — accumulated base64 */
#define PCM_CHUNK       32768    /* 32KB — decode & play in chunks */

static char *s_http_buf = NULL;
static int   s_http_len = 0;

/* Simple accumulation — no parsing/playback in event handler */
static esp_err_t http_evt(esp_http_client_event_t *evt)
{
    if (evt->event_id == HTTP_EVENT_ON_DATA) {
        if (s_http_buf && (s_http_len + evt->data_len < HTTP_BUF_CAP)) {
            memcpy(s_http_buf + s_http_len, evt->data, evt->data_len);
            s_http_len += evt->data_len;
            s_http_buf[s_http_len] = '\0';
        }
    }
    return ESP_OK;
}

static void gen_reqid(char *buf, size_t size)
{
    uint32_t r1 = esp_random(), r2 = esp_random();
    snprintf(buf, size, "%08x-%04x-%04x-%04x-%04x%08x",
             (unsigned)r1, (unsigned)(r1>>16)&0xFFFF,
             (unsigned)(r2&0xFFFF), (unsigned)(r2>>16)&0xFFFF,
             (unsigned)(r1&0xFFFF), (unsigned)r2);
}

/* base64 decode (resets at '=' for concat'd chunks) */
static int b64_decode(const char *src, int slen, uint8_t *dst, int dcap)
{
    static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    int out = 0, val = 0, bits = 0;
    for (int i = 0; i < slen; i++) {
        char c = src[i];
        if (c == '\n' || c == '\r' || c == ' ') continue;
        if (c == '=') { bits = 0; val = 0; continue; }
        const char *p = strchr(T, c);
        if (!p) continue;
        val = (val << 6) | (int)(p - T);
        bits += 6;
        if (bits >= 8) { bits -= 8; if (out < dcap) dst[out++] = (uint8_t)(val >> bits); val &= (1 << bits) - 1; }
    }
    return out;
}

/* Extract base64 from JSON Lines response → accumulate into b64_buf */
static int parse_and_collect(const char *raw, int raw_len,
                             char *b64_buf, int b64_cap)
{
    int off = 0;
    /* Work on a mutable copy for strtok_r */
    char *copy = strdup(raw);
    if (!copy) return -1;

    char *sp = NULL;
    char *line = strtok_r(copy, "\n", &sp);
    while (line) {
        while (*line == ' ' || *line == '\r') line++;
        if (!*line) { line = strtok_r(NULL, "\n", &sp); continue; }

        cJSON *obj = cJSON_Parse(line);
        if (obj) {
            cJSON *code = cJSON_GetObjectItem(obj, "code");
            if (code && code->valueint == 0) {
                cJSON *d = cJSON_GetObjectItem(obj, "data");
                if (d && cJSON_IsString(d) && d->valuestring[0]) {
                    int cl = strlen(d->valuestring);
                    if (off + cl + 1 < b64_cap) {
                        memcpy(b64_buf + off, d->valuestring, cl);
                        off += cl;
                        b64_buf[off] = '\0';
                    } else {
                        ESP_LOGW(TAG, "B64 buffer overflow at %d/%d", off + cl, b64_cap);
                        cJSON_Delete(obj);
                        free(copy);
                        return off;  /* return what we have */
                    }
                }
            }
            cJSON_Delete(obj);
        }
        line = strtok_r(NULL, "\n", &sp);
    }
    free(copy);
    return off;
}

/* Decode b64 and play. With format=wav, the decoded data has a RIFF/WAV
 * header. We parse the RIFF structure to locate the "data" chunk. */
static void decode_and_play(const char *b64_buf, int b64_len)
{
    if (b64_len <= 0 || !audio_out_is_ready()) return;

    int pcm_cap = (b64_len * 3) / 4 + 8;
    uint8_t *raw = malloc(pcm_cap);
    if (!raw) { ESP_LOGE(TAG, "raw alloc fail"); return; }

    int raw_len = b64_decode(b64_buf, b64_len, raw, pcm_cap);
    if (raw_len < 44) {
        ESP_LOGE(TAG, "Too short: %d bytes", raw_len);
        free(raw);
        return;
    }

    /* Parse RIFF/WAV structure to find "data" chunk */
    uint8_t *pcm_data = raw;
    int pcm_total = raw_len;

    if (raw[0] == 'R' && raw[1] == 'I' && raw[2] == 'F' && raw[3] == 'F') {
        /* Log first 80 header bytes for diagnosis */
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, raw, raw_len < 80 ? raw_len : 80, ESP_LOG_INFO);

        /* RIFF structure: "RIFF" <size> "WAVE" <chunk-id> <chunk-size> <chunk-data> ...
         * Walk chunks until we find "data" or run out of header space (max 512 bytes). */
        int pos = 12;  /* skip "RIFF" + size + "WAVE" */
        int search_limit = raw_len < 512 ? raw_len : 512;
        bool found = false;

        while (pos + 8 <= search_limit) {
            uint32_t ck_size = raw[pos+4] | ((uint32_t)raw[pos+5] << 8) |
                               ((uint32_t)raw[pos+6] << 16) | ((uint32_t)raw[pos+7] << 24);
            if (raw[pos] == 'd' && raw[pos+1] == 'a' && raw[pos+2] == 't' && raw[pos+3] == 'a') {
                pcm_data = raw + pos + 8;
                pcm_total = (int)ck_size;
                if (pcm_total > raw_len - (pos + 8)) pcm_total = raw_len - (pos + 8);
                if (pcm_total < 0) pcm_total = raw_len - (pos + 8);
                ESP_LOGI(TAG, "WAV data at offset=%d, size=%d", pos + 8, pcm_total);
                found = true;
                break;
            }
            pos += 8 + (int)ck_size;
            /* Align to 2-byte boundary (WAV chunks are word-aligned) */
            if (ck_size & 1) pos++;
        }

        if (!found) {
            /* Fallback: assume standard 44-byte header */
            ESP_LOGW(TAG, "WAV data chunk not found, using offset 44");
            pcm_data = raw + 44;
            pcm_total = raw_len - 44;
        }
    }

    if (pcm_total <= 0) {
        ESP_LOGE(TAG, "No PCM data (pcm_total=%d)", pcm_total);
        free(raw);
        return;
    }

    /* Log first samples for diagnosis */
    if (pcm_total >= 16) {
        int16_t *s = (int16_t *)pcm_data;
        ESP_LOGI(TAG, "PCM first 8: %d %d %d %d %d %d %d %d",
                 s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]);
    }

    /* Play PCM in chunks */
    int offset = 0;
    while (offset < pcm_total) {
        int chunk = pcm_total - offset;
        if (chunk > PCM_CHUNK) chunk = PCM_CHUNK;
        audio_out_play((const int16_t *)(pcm_data + offset), chunk);
        offset += chunk;
    }
    ESP_LOGI(TAG, "Played %d bytes PCM", pcm_total);
    free(raw);
}

static char *build_json(const char *text)
{
    cJSON *r = cJSON_CreateObject();
    cJSON *u = cJSON_CreateObject();
    cJSON_AddStringToObject(u, "uid", "esp32_c5");
    cJSON_AddItemToObject(r, "user", u);

    cJSON *rp = cJSON_CreateObject();
    cJSON_AddStringToObject(rp, "text", text);
    cJSON_AddStringToObject(rp, "speaker", TTS_SPEAKER);
    cJSON *ap = cJSON_CreateObject();
    cJSON_AddStringToObject(ap, "format", "wav");
    cJSON_AddNumberToObject(ap, "sample_rate", 16000);
    cJSON_AddItemToObject(rp, "audio_params", ap);
    cJSON_AddItemToObject(r, "req_params", rp);

    char *j = cJSON_PrintUnformatted(r);
    cJSON_Delete(r);
    return j;
}

static void tts_process(const char *text)
{
    char *body = build_json(text);
    if (!body) { ESP_LOGE(TAG, "json fail"); goto done; }

    /* Allocate HTTP response buffer from PSRAM */
    s_http_buf = heap_caps_malloc(HTTP_BUF_CAP, MALLOC_CAP_SPIRAM);
    if (!s_http_buf) {
        ESP_LOGE(TAG, "http buf alloc fail (%d bytes)", HTTP_BUF_CAP);
        free(body);
        goto done;
    }
    s_http_len = 0;
    s_http_buf[0] = '\0';

    /* Allocate b64 accumulation buffer from PSRAM */
    char *b64_buf = heap_caps_malloc(B64_BUF_CAP, MALLOC_CAP_SPIRAM);
    if (!b64_buf) {
        ESP_LOGE(TAG, "b64 buf alloc fail (%d bytes)", B64_BUF_CAP);
        free(body);
        free(s_http_buf);
        s_http_buf = NULL;
        goto done;
    }
    b64_buf[0] = '\0';

    char reqid[64];
    gen_reqid(reqid, sizeof(reqid));

    esp_http_client_config_t cfg = {
        .url = TTS_V3_URL,
        .method = HTTP_METHOD_POST,
        .event_handler = http_evt,
        .timeout_ms = 30000,
        .buffer_size = 16384,
        .keep_alive_enable = false,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t cli = esp_http_client_init(&cfg);
    if (!cli) {
        ESP_LOGE(TAG, "http init fail");
        free(body);
        free(s_http_buf); s_http_buf = NULL;
        free(b64_buf);
        goto done;
    }

    esp_http_client_set_header(cli, "Content-Type", "application/json");
    esp_http_client_set_header(cli, "X-Api-App-Id", s_appid);
    esp_http_client_set_header(cli, "X-Api-Access-Key", s_access_token);
    esp_http_client_set_header(cli, "X-Api-Resource-Id", TTS_RESOURCE_ID);
    esp_http_client_set_header(cli, "X-Api-Request-Id", reqid);
    esp_http_client_set_post_field(cli, body, strlen(body));

    ESP_LOGI(TAG, "TTS req...");
    esp_err_t err = esp_http_client_perform(cli);
    int st = esp_http_client_get_status_code(cli);
    ESP_LOGI(TAG, "HTTP done: err=%s status=%d len=%d",
             esp_err_to_name(err), st, s_http_len);

    if (s_http_len > 0) {
        int b64_len = parse_and_collect(s_http_buf, s_http_len,
                                        b64_buf, B64_BUF_CAP);
        if (b64_len > 0) {
            ESP_LOGI(TAG, "Collected %d bytes b64", b64_len);
            decode_and_play(b64_buf, b64_len);
        } else {
            ESP_LOGE(TAG, "No b64 data extracted");
            if (s_http_len < 800) ESP_LOGE(TAG, "Raw: %s", s_http_buf);
        }
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTTP err: %s", esp_err_to_name(err));
    }

    esp_http_client_cleanup(cli);
    free(body);
    free(s_http_buf); s_http_buf = NULL;
    free(b64_buf);

done:
    return;
}

static void tts_worker(void *arg)
{
    (void)arg;
    tts_request_t request;
    while (xQueueReceive(s_request_queue, &request, portMAX_DELAY) == pdTRUE) {
        s_processing = true;
        tts_process(request.text);
        s_processing = false;
    }
}

void tts_client_init(const char *appid, const char *access_token)
{
    if (appid && appid[0]) {
        strncpy(s_appid, appid, sizeof(s_appid) - 1);
        s_appid[sizeof(s_appid) - 1] = '\0';
    }
    if (access_token && access_token[0]) {
        strncpy(s_access_token, access_token, sizeof(s_access_token) - 1);
        s_access_token[sizeof(s_access_token) - 1] = '\0';
    }
    if (!s_request_queue) {
        s_request_queue = xQueueCreate(TTS_REQUEST_QUEUE_LEN, sizeof(tts_request_t));
        if (!s_request_queue) { ESP_LOGE(TAG, "Failed to create TTS request queue"); return; }
    }
    if (!s_worker_task && xTaskCreate(tts_worker, "tts_worker", 6144, NULL, 1,
                                       &s_worker_task) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create TTS worker"); s_worker_task = NULL; return;
    }
    ESP_LOGI(TAG, "TTS init (appid=%s)", s_appid);
}

void tts_request(const char *text)
{
    if (!text || !text[0]) return;
    if (!s_request_queue) return;
    tts_request_t request = {0};
    size_t len = strlen(text);
    if (len >= sizeof(request.text)) len = sizeof(request.text) - 1;
    memcpy(request.text, text, len);
    if (xQueueSend(s_request_queue, &request, 0) != pdTRUE)
        ESP_LOGW(TAG, "TTS request queue full; speech dropped");
}

bool tts_is_busy(void)
{
    return s_processing ||
           (s_request_queue && uxQueueMessagesWaiting(s_request_queue) > 0);
}
