#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize TTS client (V3 API, old-console auth)
 * @param appid         Volcengine speech App ID
 * @param access_token  Volcengine speech Access Token
 *
 * Get these from: https://console.volcengine.com/speech/service/10007
 * Auth uses headers: X-Api-App-Id + X-Api-Access-Key + X-Api-Resource-Id
 */
void tts_client_init(const char *appid, const char *access_token);

/**
 * @brief Request TTS synthesis (async — spawns a FreeRTOS task)
 * @param text  Chinese text to synthesize (max ~300 bytes)
 */
void tts_request(const char *text);

/**
 * @brief Check if TTS is currently processing a request
 */
bool tts_is_busy(void);

#ifdef __cplusplus
}
#endif
