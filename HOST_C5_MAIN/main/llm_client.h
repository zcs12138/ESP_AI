#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

void llm_client_init(const char *api_key);
void llm_request_feedback(int rep_count, const char *motion_name,
                          float roll, float pitch,
                          float waist_ax, float waist_ay, float waist_az,
                          float wrist_ax, float wrist_ay, float wrist_az);
void llm_request_summary(int rep_count, int duration_sec);
bool llm_get_response(char *buf, size_t buf_size);

#ifdef __cplusplus
}
#endif
