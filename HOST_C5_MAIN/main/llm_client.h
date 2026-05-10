#ifndef _LLM_CLIENT_H_
#define _LLM_CLIENT_H_

#include <stdbool.h>

/* Initialize LLM client (call after WiFi connected) */
void llm_client_init(const char *api_key);

/* Request real-time feedback after a rep.
 * Returns true if request was sent (response comes asynchronously). */
bool llm_request_feedback(int rep_count,
                          float waist_roll, float waist_pitch,
                          float wrist_ax, float wrist_ay, float wrist_az);

/* Request training summary after session ends.
 * Returns true if request was sent. */
bool llm_request_summary(int total_reps, int duration_sec);

/* Check if there's a new response ready.
 * If yes, copies up to buf_size chars into buf and returns true. */
bool llm_get_response(char *buf, int buf_size);

#endif
