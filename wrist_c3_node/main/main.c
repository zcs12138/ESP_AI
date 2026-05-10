#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mpu6500.h"
#include "espnow_send.h"
#include "data_type.h"

void app_main(void)
{
    mpu6500_init();
    espnow_send_init();

    imu_packet_t pkt;
    pkt.node_id = 2;

    int cnt = 0;
    while(1)
    {
        pkt.timestamp = xTaskGetTickCount();

        mpu6500_read(&pkt.ax,&pkt.ay,&pkt.az,
                     &pkt.gx,&pkt.gy,&pkt.gz);

        espnow_send_imu(&pkt);

        /* 每500ms打印一次 */
        if (cnt++ % 25 == 0) {
            printf("SEND: %.2f %.2f %.2f | %.2f %.2f %.2f\n",
                   pkt.ax,pkt.ay,pkt.az,pkt.gx,pkt.gy,pkt.gz);
        }

        vTaskDelay(pdMS_TO_TICKS(20)); //50Hz
    }
}
