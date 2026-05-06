// #include "unity.h"

// void app_main(void)
// {
//     unity_run_menu();
// }

#include "CANInterface.h"
#include "EspCANDriver.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"

#include "EspOSInterface.h"

EspCANDriver*  driver = nullptr;
EspOSInterface osInterface;

[[noreturn]] void writerTask(void* pvParameters)
{
    OSInterfaceSetLogLevel("writerTask", OSInterface_LOG_INFO);
    OSInterfaceLogInfo("writerTask", "Starting writer task...");
    int16_t i = 0;
    while (true)
    {
        CANFrame frame = {
            .id  = {.N_AI = 0x1},
            .ide = true,
        };
        snprintf(reinterpret_cast<char*>(frame.data), sizeof(frame.data), "%i", i++);
        OSInterfaceLogInfo("writerTask", "Sending frame %s", toString(frame));

        driver->sendFrame(frame, 1000); // Wait up to 1 second to enqueue the frame

        vTaskDelay(pdMS_TO_TICKS(1000)); // Send a message every second
    }
}

[[noreturn]] void readerTask(void* pvParameters)
{
    OSInterfaceSetLogLevel("readerTask", OSInterface_LOG_INFO);
    OSInterfaceLogInfo("readerTask", "Starting reader task...");
    int16_t i = 0;
    while (true)
    {
        OSInterfaceLogInfo("readerTask", "Waiting for event from ISR...");
        CANEvent event = driver->getEvent(portMAX_DELAY);
        OSInterfaceLogInfo("readerTask", "Received event: %s", toString(event));
        if (std::holds_alternative<CANRXDoneEvent>(event))
        {
            CANRXDoneEvent& rxEvent       = std::get<CANRXDoneEvent>(event);
            int16_t         receivedValue = atoi(reinterpret_cast<char*>(rxEvent.frame.data));
            if (receivedValue != i)
            {
                OSInterfaceLogError("readerTask", "Expected value %i but received %i\n", i, receivedValue);
                i = receivedValue + 1; // Resync
            }
            else
            {
                OSInterfaceLogWarning("readerTask", "Received value %i is correct\n", i);
                i++;
            }
        }
    }
}

extern "C" void app_main(void)
{
    OSInterfaceSetLogLevel("main", OSInterface_LOG_INFO);
    OSInterfaceLogInfo("main", "Starting TWAI example...");

    constexpr twai_onchip_node_config_t node_config = {
        .io_cfg         = {.tx = GPIO_NUM_4, .rx = GPIO_NUM_5}, // TWAI TX GPIO pin// TWAI RX GPIO pin
        .clk_src        = TWAI_CLK_SRC_DEFAULT,
        .bit_timing     = {.bitrate = 200000}, // 200 kbps bitrate
        .tx_queue_depth = 5,                   // Transmit queue depth set to 5
        .flags          = {.enable_self_test   = true,
                           .enable_loopback    = true,
                           .enable_listen_only = false,
                           .no_receive_rtr     = false},
    };

    esp_err_t err;
    driver = new EspCANDriver(node_config, 4, osInterface, err);
    ESP_ERROR_CHECK(err);

    driver->enable();

    xTaskCreate(readerTask, "readerTask", 4096, nullptr, 5, nullptr);
    xTaskCreate(writerTask, "writerTask", 4096, nullptr, 5, nullptr);
}
