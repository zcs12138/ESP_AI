#include "llm_client.h"
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "cJSON.h"

static const char *TAG = "LLM";

#define LLM_API_URL   "https://ark.cn-beijing.volces.com/api/v3/chat/completions"
#define LLM_MODEL     "doubao-pro-32k"
#define RESPONSE_MAX  512
#define QUEUE_DEPTH   4

/* ---- 请求队列 ---- */
typedef enum { REQ_FEEDBACK, REQ_SUMMARY } req_type_t;

typedef struct {
    req_type_t type;
    int   rep_count;
    float waist_roll, waist_pitch;
    float wrist_ax, wrist_ay, wrist_az;
    int   duration_sec;
} llm_request_t;

static QueueHandle_t  s_req_queue  = NULL;
static char           s_response[RESPONSE_MAX];
static volatile bool  s_has_response = false;
static char           s_api_key[96] = {0};

/* ---- HTTP POST helper ---- */
static esp_err_t http_post_json(const char *url, const char *body,
                                char *resp_buf, int resp_max)
{
    esp_http_client_config_t cfg = {
        .url = url,
        .timeout_ms = 15000,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) return ESP_FAIL;

    esp_http_client_set_method(client, HTTP_METHOD_POST);
    esp_http_client_set_header(client, "Content-Type", "application/json");

    char auth_hdr[128];
    snprintf(auth_hdr, sizeof(auth_hdr), "Bearer %s", s_api_key);
    esp_http_client_set_header(client, "Authorization", auth_hdr);

    esp_http_client_set_post_field(client, body, strlen(body));

    esp_err_t err = esp_http_client_perform(client);
    if (err == ESP_OK) {
        int status = esp_http_client_get_status_code(client);
        int read = esp_http_client_read_response(client, resp_buf, resp_max - 1);
        if (read >= 0) resp_buf[read] = '\0';
        ESP_LOGI(TAG, "HTTP %d, %d bytes", status, read);
        if (status != 200) err = ESP_FAIL;
    } else {
        ESP_LOGE(TAG, "HTTP perform failed: %s", esp_err_to_name(err));
    }

    esp_http_client_cleanup(client);
    return err;
}

/* ---- Build prompt ---- */
static char *build_feedback_prompt(const llm_request_t *r)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "model", LLM_MODEL);
    cJSON_AddStringToObject(root, "stream", "false");

    cJSON *msgs = cJSON_CreateArray();

    /* system */
    cJSON *sys = cJSON_CreateObject();
    cJSON_AddStringToObject(sys, "role", "system");
    cJSON_AddStringToObject(sys, "content",
        "你是一个健身教练。用户在做深蹲，以下是他当前动作的传感器数据。"
        "用简短中文给出动作建议（不超过50字）。");
    cJSON_AddItemToArray(msgs, sys);

    /* user */
    char prompt[256];
    snprintf(prompt, sizeof(prompt),
        "当前次数:%d, 腰部roll:%.1f° pitch:%.1f°, "
        "手腕加速度 ax:%.2fg ay:%.2fg az:%.2fg",
        r->rep_count, r->waist_roll, r->waist_pitch,
        r->wrist_ax, r->wrist_ay, r->wrist_az);

    cJSON *usr = cJSON_CreateObject();
    cJSON_AddStringToObject(usr, "role", "user");
    cJSON_AddStringToObject(usr, "content", prompt);
    cJSON_AddItemToArray(msgs, usr);

    cJSON_AddItemToObject(root, "messages", msgs);

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return out;
}

static char *build_summary_prompt(const llm_request_t *r)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "model", LLM_MODEL);
    cJSON_AddStringToObject(root, "stream", "false");

    cJSON *msgs = cJSON_CreateArray();

    cJSON *sys = cJSON_CreateObject();
    cJSON_AddStringToObject(sys, "role", "system");
    cJSON_AddStringToObject(sys, "content",
        "你是一个健身教练。用户刚完成一组深蹲训练。"
        "根据以下数据给出简短总结和改进建议（不超过80字）。");
    cJSON_AddItemToArray(msgs, sys);

    char prompt[128];
    snprintf(prompt, sizeof(prompt),
        "总计完成 %d 个深蹲，训练时长 %d 秒。",
        r->rep_count, r->duration_sec);

    cJSON *usr = cJSON_CreateObject();
    cJSON_AddStringToObject(usr, "role", "user");
    cJSON_AddStringToObject(usr, "content", prompt);
    cJSON_AddItemToArray(msgs, usr);

    cJSON_AddItemToObject(root, "messages", msgs);

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return out;
}

/* ---- Extract reply from JSON response ---- */
static bool extract_reply(const char *json, char *out, int max)
{
    cJSON *root = cJSON_Parse(json);
    if (!root) return false;

    cJSON *choices = cJSON_GetObjectItem(root, "choices");
    if (!choices || !cJSON_IsArray(choices)) { cJSON_Delete(root); return false; }

    cJSON *first = cJSON_GetArrayItem(choices, 0);
    if (!first) { cJSON_Delete(root); return false; }

    cJSON *msg = cJSON_GetObjectItem(first, "message");
    if (!msg) { cJSON_Delete(root); return false; }

    cJSON *content = cJSON_GetObjectItem(msg, "content");
    if (!content || !cJSON_IsString(content)) { cJSON_Delete(root); return false; }

    strncpy(out, content->valuestring, max - 1);
    out[max - 1] = '\0';
    cJSON_Delete(root);
    return true;
}

/* ---- Background task ---- */
static void llm_task(void *arg)
{
    llm_request_t req;
    while (1) {
        if (xQueueReceive(s_req_queue, &req, portMAX_DELAY) != pdTRUE)
            continue;

        char *body = NULL;
        if (req.type == REQ_FEEDBACK)
            body = build_feedback_prompt(&req);
        else
            body = build_summary_prompt(&req);

        if (!body) continue;

        char http_resp[2048] = {0};
        esp_err_t err = http_post_json(LLM_API_URL, body, http_resp, sizeof(http_resp));
        free(body);

        if (err == ESP_OK) {
            if (extract_reply(http_resp, s_response, RESPONSE_MAX)) {
                s_has_response = true;
                ESP_LOGI(TAG, "Reply: %s", s_response);
            }
        }
    }
}

/* ---- Public API ---- */

void llm_client_init(const char *api_key)
{
    if (api_key) {
        strncpy(s_api_key, api_key, sizeof(s_api_key) - 1);
    }
    s_req_queue = xQueueCreate(QUEUE_DEPTH, sizeof(llm_request_t));
    xTaskCreate(llm_task, "llm_task", 8192, NULL, 3, NULL);
    ESP_LOGI(TAG, "LLM client init OK");
}

bool llm_request_feedback(int rep_count,
                          float waist_roll, float waist_pitch,
                          float wrist_ax, float wrist_ay, float wrist_az)
{
    if (!s_req_queue) return false;
    llm_request_t req = {
        .type = REQ_FEEDBACK,
        .rep_count = rep_count,
        .waist_roll = waist_roll,
        .waist_pitch = waist_pitch,
        .wrist_ax = wrist_ax,
        .wrist_ay = wrist_ay,
        .wrist_az = wrist_az,
    };
    return xQueueSend(s_req_queue, &req, 0) == pdTRUE;
}

bool llm_request_summary(int total_reps, int duration_sec)
{
    if (!s_req_queue) return false;
    llm_request_t req = {
        .type = REQ_SUMMARY,
        .rep_count = total_reps,
        .duration_sec = duration_sec,
    };
    return xQueueSend(s_req_queue, &req, 0) == pdTRUE;
}

bool llm_get_response(char *buf, int buf_size)
{
    if (!s_has_response) return false;
    strncpy(buf, s_response, buf_size - 1);
    buf[buf_size - 1] = '\0';
    s_has_response = false;
    return true;
}
