//#include "unity.h"

// void app_main(void)
// {
//     unity_run_menu();
// }

#include "CANInterface.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/message_buffer.h"

#include "EspOSInterface.h"

twai_node_handle_t node_hdl = nullptr;
StreamBufferHandle_t msg_buf = nullptr;

void writerTask( void* pvParameters)
{
    OSInterfaceSetLogLevel("writerTask", OSInterface_LOG_INFO);
    OSInterfaceLogInfo("writerTask", "Starting writer task...");
    int16_t i = 0;
    while (true)
    {
        char send_buff[8];
        snprintf(send_buff, sizeof(send_buff), "%i", i++);
        twai_frame_t tx_msg = {
            .header = {.id = 0x1, .ide = true, },
            .buffer = reinterpret_cast<uint8_t*>(send_buff),        // Pointer to data to transmit
            .buffer_len = sizeof(send_buff),  // Length of data to transmit
        };
        OSInterfaceLogInfo("writerTask", "Sending message %s\n", send_buff);
        ESP_ERROR_CHECK(twai_node_transmit(node_hdl, &tx_msg, 0));  // Timeout = 0: returns immediately if queue is full
        vTaskDelay(pdMS_TO_TICKS(1000)); // Send a message every second
    }
}

static bool twai_rx_cb(twai_node_handle_t handle, const twai_rx_done_event_data_t *edata, void *user_ctx)
{
    CANFrame frame;
    twai_frame_t rx_frame = {
        .buffer = frame.data,
        .buffer_len = sizeof(frame.data),
    };

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (ESP_OK == twai_node_receive_from_isr(handle, &rx_frame))
    {
        frame.id.N_AI = rx_frame.header.id;
        frame.dlc = rx_frame.header.dlc;
        frame.ide = rx_frame.header.ide;
        frame.rtr = rx_frame.header.rtr;
        frame.fdf = rx_frame.header.fdf;
        frame.brs = rx_frame.header.brs;
        frame.esi = rx_frame.header.esi;
        frame.timestamp = rx_frame.header.timestamp;

        size_t xBytesSent = xMessageBufferSendFromISR(msg_buf, &frame, sizeof(frame), &xHigherPriorityTaskWoken);
        if (xBytesSent == sizeof(frame))
        {
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }
    return xHigherPriorityTaskWoken;
}

[[noreturn]] void readerTask(void* pvParameters)
{
    OSInterfaceSetLogLevel("readerTask", OSInterface_LOG_INFO);
    OSInterfaceLogInfo("readerTask", "Starting reader task...");
    CANFrame frame;
    while (true)
    {
        OSInterfaceLogInfo("readerTask", "Waiting for message from ISR...");
        size_t xBytesReceived = xMessageBufferReceive(msg_buf, &frame, sizeof(frame), portMAX_DELAY);
        if (xBytesReceived == sizeof(frame))
        {
            // Process the received frame
            OSInterfaceLogInfo("readerTask", "Received frame: data: %s, all: %s\n", frame.data, frameToString(frame));
        }
    }
}

extern "C" void app_main(void)
{
    OSInterfaceSetLogLevel("main", OSInterface_LOG_INFO);
    OSInterfaceLogInfo("main", "Starting TWAI example...");

    msg_buf = xMessageBufferCreate(100);
    ESP_ERROR_CHECK(msg_buf == nullptr ? ESP_ERR_NO_MEM : ESP_OK);

    xTaskCreate(readerTask, "readerTask", 4096, nullptr, 5, nullptr);

    constexpr twai_onchip_node_config_t node_config = {
        .io_cfg = {.tx = GPIO_NUM_4, .rx = GPIO_NUM_5},             // TWAI TX GPIO pin// TWAI RX GPIO pin
        .clk_src = TWAI_CLK_SRC_DEFAULT,
        .bit_timing = {.bitrate = 200000},  // 200 kbps bitrate
        .tx_queue_depth = 5,        // Transmit queue depth set to 5
        .flags = {.enable_self_test = true, .enable_loopback = true, .enable_listen_only = false, .no_receive_rtr = false},
    };
    // Create a new TWAI controller driver instance
    ESP_ERROR_CHECK(twai_new_node_onchip(&node_config, &node_hdl));

    twai_event_callbacks_t user_cbs = {
        .on_rx_done = twai_rx_cb,
    };
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node_hdl, &user_cbs, nullptr));

    // Start the TWAI controller
    ESP_ERROR_CHECK(twai_node_enable(node_hdl));

    xTaskCreate(writerTask, "writerTask", 4096, nullptr, 5, nullptr);
}
