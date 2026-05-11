#include "llm_client.h"
#include <string.h>

void llm_client_init(const char *api_key)
{
    (void)api_key;
}

void llm_request_feedback(int rep_count, float roll, float pitch,
                          float ax, float ay, float az)
{
    (void)rep_count; (void)roll; (void)pitch;
    (void)ax; (void)ay; (void)az;
}

void llm_request_summary(int rep_count, int duration_sec)
{
    (void)rep_count; (void)duration_sec;
}

bool llm_get_response(char *buf, size_t buf_size)
{
    if (buf && buf_size) buf[0] = '\0';
    return false;
}
