#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "esp_log.h"

#define LED_PIN1 7

void setup(void)
{
    gpio_config_t led_conf = {
        .pin_bit_mask = 1ULL << LED_PIN1,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    gpio_config(&led_conf);
    gpio_set_level((gpio_num_t)LED_PIN1, true);
}



void app_main() {
    setup();

    while(1) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
