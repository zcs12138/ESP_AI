/*
 * LLM Client — Doubao (豆包) API from Volcengine (火山引擎)
 * API compatible with OpenAI chat completions format.
 *
 * Endpoint: https://ark.cn-beijing.volces.com/api/v3/chat/completions
 * Auth: Bearer token (API Key)
 *
 * TODO: Replace DOUBAO_API_KEY and DOUBAO_ENDPOINT_ID with your actual values.
 */
#include "llm_client.h"

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_http_client.h"
#include "esp_wifi.h"
#include "cJSON.h"

/* Certificate bundle for HTTPS */
extern esp_err_t esp_crt_bundle_attach(void *conf);

static const char *TAG = "llm_client";

/* ── Fallback (override via llm_client_init) ── */
#define DOUBAO_API_KEY      ""
#define DOUBAO_API_URL      "https://ai-gateway.vei.volces.com/v1/chat/completions"
#define DOUBAO_MODEL        "doubao-seed-1.6-vision"

/* ── System prompt for fitness trainer ── */
#define SYSTEM_PROMPT \
    "你是一个专业的健身教练助手。用户正在进行穿戴式健身训练。" \
    "根据传感器数据（动作类型、次数、角度、加速度）判断动作是否标准。" \
    "如果动作有问题，指出问题并给出正确做法；如果动作标准，给予简短鼓励。" \
    "要求：1.语言口语化 2.每次反馈不超过30字"

/* ── Response buffer ── */
#define RESPONSE_BUF_SIZE   512
static char s_response_buf[RESPONSE_BUF_SIZE];
static volatile bool s_response_ready = false;
static char s_api_key[128] = DOUBAO_API_KEY;
static portMUX_TYPE s_response_mux = portMUX_INITIALIZER_UNLOCKED;

/* ── HTTP response accumulation ── */
#define HTTP_BUF_SIZE       8192
static char *s_http_buf = NULL;
static int   s_http_len = 0;

static esp_err_t http_event_handler(esp_http_client_event_t *evt)
{
    switch (evt->event_id) {
    case HTTP_EVENT_ON_DATA:
        if (s_http_buf && (s_http_len + evt->data_len < HTTP_BUF_SIZE)) {
            memcpy(s_http_buf + s_http_len, evt->data, evt->data_len);
            s_http_len += evt->data_len;
            s_http_buf[s_http_len] = '\0';
        }
        break;
    default:
        break;
    }
    return ESP_OK;
}

/* ── Build JSON request body ── */
static char *build_request_json(const char *user_msg)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "model", DOUBAO_MODEL);
    cJSON_AddNumberToObject(root, "temperature", 0.7);
    cJSON_AddNumberToObject(root, "max_tokens", 100);

    cJSON *messages = cJSON_AddArrayToObject(root, "messages");

    /* System message */
    cJSON *sys_msg = cJSON_CreateObject();
    cJSON_AddStringToObject(sys_msg, "role", "system");
    cJSON_AddStringToObject(sys_msg, "content", SYSTEM_PROMPT);
    cJSON_AddItemToArray(messages, sys_msg);

    /* User message */
    cJSON *user_msg_obj = cJSON_CreateObject();
    cJSON_AddStringToObject(user_msg_obj, "role", "user");
    cJSON_AddStringToObject(user_msg_obj, "content", user_msg);
    cJSON_AddItemToArray(messages, user_msg_obj);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return json;
}

/* ── Parse response to extract assistant message ── */
static bool parse_response(const char *json_str, char *out, size_t out_size)
{
    cJSON *root = cJSON_Parse(json_str);
    if (!root) return false;

    cJSON *choices = cJSON_GetObjectItem(root, "choices");
    if (!choices || !cJSON_IsArray(choices)) {
        cJSON_Delete(root);
        return false;
    }

    cJSON *first = cJSON_GetArrayItem(choices, 0);
    if (!first) {
        cJSON_Delete(root);
        return false;
    }

    cJSON *message = cJSON_GetObjectItem(first, "message");
    if (!message) {
        cJSON_Delete(root);
        return false;
    }

    cJSON *content = cJSON_GetObjectItem(message, "content");
    if (!content || !cJSON_IsString(content)) {
        cJSON_Delete(root);
        return false;
    }

    strncpy(out, content->valuestring, out_size - 1);
    out[out_size - 1] = '\0';
    cJSON_Delete(root);
    return true;
}

/* ── Send request to Doubao API (blocking) ── */
static bool send_request(const char *user_msg)
{
    char *req_body = build_request_json(user_msg);
    if (!req_body) {
        ESP_LOGE(TAG, "Failed to build request JSON");
        return false;
    }

    /* Allocate HTTP response buffer */
    s_http_buf = malloc(HTTP_BUF_SIZE);
    if (!s_http_buf) {
        free(req_body);
        ESP_LOGE(TAG, "Failed to allocate HTTP buffer");
        return false;
    }
    s_http_len = 0;
    s_http_buf[0] = '\0';

    char auth_header[256];
    snprintf(auth_header, sizeof(auth_header), "Bearer %s", s_api_key);

    esp_http_client_config_t config = {
        .url = DOUBAO_API_URL,
        .method = HTTP_METHOD_POST,
        .event_handler = http_event_handler,
        .timeout_ms = 20000,
        .buffer_size = 2048,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    /* Check WiFi before connecting */
    wifi_ap_record_t ap_info;
    if (esp_wifi_sta_get_ap_info(&ap_info) != ESP_OK) {
        ESP_LOGE(TAG, "WiFi not connected, cannot send HTTP");
        free(req_body);
        free(s_http_buf);
        s_http_buf = NULL;
        return false;
    }
    ESP_LOGI(TAG, "WiFi OK, RSSI=%d, sending HTTP...", ap_info.rssi);
    ESP_LOGI(TAG, "Request body: %s", req_body);

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        free(req_body);
        free(s_http_buf);
        s_http_buf = NULL;
        ESP_LOGE(TAG, "HTTP client init failed");
        return false;
    }

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "Authorization", auth_header);
    esp_http_client_set_post_field(client, req_body, strlen(req_body));

    /* Retry up to 3 times on transient errors (EAGAIN, timeout, etc.) */
    esp_err_t err = ESP_FAIL;
    int status = -1;
    for (int attempt = 0; attempt < 3; attempt++) {
        s_http_len = 0;
        s_http_buf[0] = '\0';
        err = esp_http_client_perform(client);
        status = esp_http_client_get_status_code(client);
        if (err == ESP_OK && status == 200) break;
        ESP_LOGW(TAG, "HTTP attempt %d: err=%s status=%d",
                 attempt + 1, esp_err_to_name(err), status);
        if (attempt < 2) vTaskDelay(pdMS_TO_TICKS(2000));
    }
    ESP_LOGI(TAG, "HTTP done: err=%s, status=%d", esp_err_to_name(err), status);

    bool success = false;
    if (err == ESP_OK && status == 200) {
        char parsed_response[RESPONSE_BUF_SIZE];
        success = parse_response(s_http_buf, parsed_response, sizeof(parsed_response));
        if (success) {
            portENTER_CRITICAL(&s_response_mux);
            strncpy(s_response_buf, parsed_response, sizeof(s_response_buf) - 1);
            s_response_buf[sizeof(s_response_buf) - 1] = '\0';
            s_response_ready = true;
            portEXIT_CRITICAL(&s_response_mux);
            ESP_LOGI(TAG, "LLM response: %s", s_response_buf);
        } else {
            ESP_LOGE(TAG, "Failed to parse LLM response");
            ESP_LOGW(TAG, "Raw: %.200s", s_http_buf ? s_http_buf : "(null)");
        }
    } else {
        ESP_LOGE(TAG, "HTTP request failed after 3 attempts");
    }

    esp_http_client_cleanup(client);
    free(req_body);
    free(s_http_buf);
    s_http_buf = NULL;

    return success;
}

/* ── Background task for async LLM requests ── */
typedef struct {
    char user_msg[384];
} llm_task_arg_t;

#define LLM_REQUEST_QUEUE_LEN 3
static QueueHandle_t s_request_queue = NULL;
static TaskHandle_t s_worker_task = NULL;

static void llm_task(void *arg)
{
    (void)arg;
    llm_task_arg_t task_arg;
    while (xQueueReceive(s_request_queue, &task_arg, portMAX_DELAY) == pdTRUE) {
        ESP_LOGI(TAG, "LLM worker handling request, msg=%.60s...", task_arg.user_msg);
        send_request(task_arg.user_msg);
    }
}

static void enqueue_request(const char *user_msg)
{
    if (!s_request_queue || !s_worker_task || !user_msg) return;
    llm_task_arg_t request = {0};
    strncpy(request.user_msg, user_msg, sizeof(request.user_msg) - 1);
    if (xQueueSend(s_request_queue, &request, 0) != pdTRUE) {
        ESP_LOGW(TAG, "LLM request queue full; feedback dropped");
    }
}

/* ── Public API ── */

void llm_client_init(const char *api_key)
{
    if (api_key && api_key[0]) {
        strncpy(s_api_key, api_key, sizeof(s_api_key) - 1);
        s_api_key[sizeof(s_api_key) - 1] = '\0';
    }
    s_response_buf[0] = '\0';
    s_response_ready = false;
    if (!s_request_queue) {
        s_request_queue = xQueueCreate(LLM_REQUEST_QUEUE_LEN, sizeof(llm_task_arg_t));
        if (!s_request_queue) { ESP_LOGE(TAG, "Failed to create LLM request queue"); return; }
    }
    if (!s_worker_task && xTaskCreate(llm_task, "llm_worker", 8192, NULL, 1,
                                       &s_worker_task) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create LLM worker"); s_worker_task = NULL;
    }
    ESP_LOGI(TAG, "LLM client initialized");
}

void llm_request_feedback(int rep_count, const char *motion_name,
                          float roll, float pitch,
                          float waist_ax, float waist_ay, float waist_az,
                          float wrist_ax, float wrist_ay, float wrist_az)
{
    ESP_LOGI(TAG, "Requesting AI feedback for %s rep %d...", motion_name, rep_count);

    char user_msg[384];
    snprintf(user_msg, sizeof(user_msg),
             "动作：%s，第%d次。"
             "腰部角度 roll=%.1f pitch=%.1f，腰部加速度 ax=%.2f ay=%.2f az=%.2f。"
             "手腕加速度 ax=%.2f ay=%.2f az=%.2f。"
             "请针对该动作给出简短的纠错建议。",
             motion_name, rep_count,
             roll, pitch, waist_ax, waist_ay, waist_az,
             wrist_ax, wrist_ay, wrist_az);

    enqueue_request(user_msg);
}

void llm_request_summary(int rep_count, int duration_sec)
{
    char user_msg[256];
    snprintf(user_msg, sizeof(user_msg),
             "训练结束。总计%d次，耗时%d秒。请生成简短的训练总结。",
             rep_count, duration_sec);

    enqueue_request(user_msg);
}

bool llm_get_response(char *buf, size_t buf_size)
{
    if (!buf || buf_size == 0) return false;
    portENTER_CRITICAL(&s_response_mux);
    if (!s_response_ready) { portEXIT_CRITICAL(&s_response_mux); return false; }

    strncpy(buf, s_response_buf, buf_size - 1);
    buf[buf_size - 1] = '\0';
    s_response_ready = false;
    portEXIT_CRITICAL(&s_response_mux);
    return true;
}
