#include "esp_camera.h"
#include <WiFi.h>
#include "esp32-hal-cpu.h"

// WIFI
const char* WIFI_SSID = "Eten";
const char* WIFI_PASSWORD = "999999999";

// AI SERVER
const char* AI_SERVER_IP = "172.31.136.187";
const uint16_t AI_SERVER_PORT = 10000;

#define STM32_UART_BAUD 115200  // Tốc độ UART giữa ESP32-CAM và STM32.

// CAMERA PIN - AI THINKER ESP32-CAM + OV2640
#define PWDN_GPIO_NUM     32                                  // Chân PWDN của camera.
#define RESET_GPIO_NUM    -1                                  // Camera không sử dụng chân RESET riêng.
#define XCLK_GPIO_NUM      0                                  // Chân clock XCLK của camera.
#define SIOD_GPIO_NUM     26                                  // Chân dữ liệu SCCB/SIOD của camera.
#define SIOC_GPIO_NUM     27                                  // Chân clock SCCB/SIOC của camera.
#define Y9_GPIO_NUM       35                                  // Chân dữ liệu D7 của camera.
#define Y8_GPIO_NUM       34                                  // Chân dữ liệu D6 của camera.
#define Y7_GPIO_NUM       39                                  // Chân dữ liệu D5 của camera.
#define Y6_GPIO_NUM       36                                  // Chân dữ liệu D4 của camera.
#define Y5_GPIO_NUM       21                                  // Chân dữ liệu D3 của camera.
#define Y4_GPIO_NUM       19                                  // Chân dữ liệu D2 của camera.
#define Y3_GPIO_NUM       18                                  // Chân dữ liệu D1 của camera.
#define Y2_GPIO_NUM        5                                  // Chân dữ liệu D0 của camera.
#define VSYNC_GPIO_NUM    25                                  // Chân đồng bộ VSYNC của camera.
#define HREF_GPIO_NUM     23                                  // Chân đồng bộ HREF của camera.
#define PCLK_GPIO_NUM     22                                  // Chân pixel clock PCLK của camera.

// TIMING / BUFFER
const uint32_t IMAGE_INTERVAL_MS = 5000U;                    // Khoảng thời gian tối thiểu giữa hai lần gửi ảnh.
const uint32_t AI_COMMAND_TIMEOUT_MS = 10000U;                // Chờ Python/OpenAI tối đa 5 giây.
const uint32_t STM32_ACK_TIMEOUT_MS = 5000U;                 // Thời gian tối đa chờ STM32 xác nhận SEQ.
const uint32_t WIFI_RECONNECT_INTERVAL_MS = 2000U;           // Chu kỳ thử kết nối lại Wi-Fi.
const uint32_t MAX_IMAGE_SIZE = 300000U;                     // Giới hạn kích thước JPEG để bảo vệ TCP buffer/logic.

uint32_t lastImageTime = 0U;                                  // Thời điểm lần chụp ảnh gần nhất.
uint32_t lastWiFiRetryTime = 0U;                              // Thời điểm thử kết nối Wi-Fi gần nhất.

// TCP CLIENT
WiFiClient client;                                             // Đối tượng TCP kết nối tới Python.

// UART RECEIVE BUFFER FROM STM32
String stm32UartLine = "";
String pendingEvent = "";

// CAMERA INIT
bool Camera_Init()                                             // Khởi tạo camera OV2640.
{
    camera_config_t config = {};                               // Tạo và khởi tạo cấu hình camera về 0.

    config.ledc_channel = LEDC_CHANNEL_0;                      // Chọn kênh LEDC tạo XCLK cho camera.
    config.ledc_timer = LEDC_TIMER_0;                          // Chọn timer LEDC tạo XCLK cho camera.

    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;

    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3 // Kiểm tra ESP32 Arduino Core 3.x trở lên.
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
#else
    config.pin_sscb_sda = SIOD_GPIO_NUM;
    config.pin_sscb_scl = SIOC_GPIO_NUM;
#endif

    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;                            // Sử dụng XCLK 20 MHz cho OV2640.
    config.pixel_format = PIXFORMAT_JPEG;                      // Chụp trực tiếp JPEG để giảm dữ liệu truyền TCP.

    if (psramFound())                                          // Kiểm tra ESP32-CAM có PSRAM hay không.
    {
        config.frame_size = FRAMESIZE_VGA;                     // Sử dụng VGA 640x480 khi có PSRAM.
        config.jpeg_quality = 12;                              // Chất lượng JPEG tương đối cao nhưng vẫn phù hợp truyền mạng.
        config.fb_count = 2;                                   // Dùng hai frame buffer khi có PSRAM.
        config.grab_mode = CAMERA_GRAB_LATEST;                 // Ưu tiên khung hình mới nhất.
        config.fb_location = CAMERA_FB_IN_PSRAM;               // Đặt frame buffer trong PSRAM.
    }
    else                                                       // Xử lý trường hợp không có PSRAM.
    {
        config.frame_size = FRAMESIZE_QVGA;                    // Giảm xuống QVGA 320x240 để tránh thiếu RAM.
        config.jpeg_quality = 14;                              // Giảm chất lượng JPEG để giảm kích thước ảnh.
        config.fb_count = 1;                                   // Chỉ dùng một frame buffer khi không có PSRAM.
        config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;             // Chỉ lấy frame khi buffer trống.
        config.fb_location = CAMERA_FB_IN_DRAM;                // Đặt frame buffer trong RAM nội.
    }

    esp_err_t result = esp_camera_init(&config);                // Khởi tạo driver camera.

    if (result != ESP_OK)                                      // Kiểm tra kết quả khởi tạo camera.
    {
        return false;
    }

    sensor_t* sensor = esp_camera_sensor_get();                 // Lấy đối tượng cảm biến OV2640.

    if (sensor != NULL)                                        // Kiểm tra cảm biến có tồn tại.
    {
        sensor->set_vflip(sensor, 1);                          // Lật ảnh theo chiều dọc.
        sensor->set_hmirror(sensor, 1);                        // Lật ảnh theo chiều ngang.
        sensor->set_brightness(sensor, 0);                     // Giữ độ sáng mặc định.
        sensor->set_contrast(sensor, 0);                       // Giữ độ tương phản mặc định.
        sensor->set_saturation(sensor, 0);                     // Giữ độ bão hòa mặc định.
    }

    return true;
}

// WIFI INIT
bool WiFi_Init()                                                // Khởi tạo kết nối Wi-Fi.
{
    setCpuFrequencyMhz(80);                                     // Giảm CPU trong giai đoạn kết nối Wi-Fi.
    WiFi.mode(WIFI_STA);                                        // Đặt ESP32 ở chế độ Wi-Fi Station.
    WiFi.persistent(false);                                     // Không ghi cấu hình Wi-Fi vào flash.
    WiFi.setAutoReconnect(true);                                // Cho phép tự động kết nối lại Wi-Fi.
    WiFi.setSleep(true);                                        // Cho phép Wi-Fi sleep để giảm tiêu thụ điện.
    WiFi.setTxPower(WIFI_POWER_8_5dBm);                         // Giảm công suất phát để hạn chế dòng đỉnh.
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);                       // Bắt đầu kết nối tới Wi-Fi.

    uint32_t startTime = millis();

    while (WiFi.status() != WL_CONNECTED)                       // Chờ tới khi Wi-Fi kết nối thành công.
    {
        delay(250);

        if (millis() - startTime > 20000U)
        {
            return false;
        }
    }

    delay(500);
    setCpuFrequencyMhz(160);                                    // Tăng CPU để xử lý camera và TCP.
    return true;
}

// WIFI RECONNECT
void WiFi_Reconnect_Update()                                    // Kiểm tra và khôi phục kết nối Wi-Fi.
{
    if (WiFi.status() == WL_CONNECTED)
    {
        return;
    }

    if (millis() - lastWiFiRetryTime < WIFI_RECONNECT_INTERVAL_MS) // Kiểm tra thời gian giữa hai lần reconnect.
    {
        return;
    }

    lastWiFiRetryTime = millis();
    client.stop();
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// CONNECT AI SERVER
bool Connect_AI_Server()                                        // Kết nối TCP tới Python/OpenAI server.
{
    if (WiFi.status() != WL_CONNECTED)
    {
        return false;
    }

    if (client.connected())                                     // Kiểm tra TCP hiện tại.
    {
        return true;
    }

    client.stop();
    client.setTimeout(5);
    return client.connect(AI_SERVER_IP, AI_SERVER_PORT);
}

// SEND IMAGE SIZE - TEXT LINE IMAGE_SIZE:<bytes>
bool Send_Image_Size(uint32_t imageSize)
{
    client.print("IMAGE_SIZE:");
    client.println(imageSize);
    return client.connected();
}

// SEND JPEG
bool Send_Image(camera_fb_t* fb)                                // Gửi toàn bộ JPEG tới Python.
{
    if (fb == NULL)
    {
        return false;
    }

    if (fb->len == 0U || fb->len > MAX_IMAGE_SIZE)
    {
        return false;
    }

    if (!Send_Image_Size((uint32_t)fb->len))
    {
        return false;
    }

    size_t totalSent = 0U;

    while (totalSent < fb->len)                                // Tiếp tục cho tới khi gửi hết ảnh.
    {
        size_t remaining = fb->len - totalSent;
        size_t chunkSize = remaining > 4096U ? 4096U : remaining;
        size_t sent = client.write(fb->buf + totalSent, chunkSize);

        if (sent == 0U)
        {
            return false;
        }

        totalSent += sent; 
    }

    return true;
}

// CAPTURE + SEND IMAGE
bool Capture_And_Send()                                          // Chụp một ảnh và gửi tới Python.
{
    camera_fb_t* fb = esp_camera_fb_get();

    if (fb == NULL)
    {
        return false;
    }
    bool result = Send_Image(fb);                               // Gửi ảnh tới Python.
    esp_camera_fb_return(fb);
    return result;
}

// RECEIVE ONE LINE FROM PYTHON
String Receive_AI_Command()                                      // Nhận một frame SEQ/TARGET/COMMAND từ Python.
{
    String response = "";
    uint32_t startTime = millis();

    while (millis() - startTime < AI_COMMAND_TIMEOUT_MS)
    {
        while (client.available())
        {
            char c = (char)client.read();

            if (c == '\n')
            {
                response.trim();
                return response;
            }

            if (response.length() < 192U) 
            {
                response += c;
            }
            else
            {
                return "";
            }
        }

        delay(1);
    }

    return "";
}
// PARSE SEQ
uint32_t Extract_Command_Sequence(const String& command)
{
    int start = command.indexOf("SEQ:");

    if (start < 0)
    {
        return 0U;
    }

    start += 4;
    int end = command.indexOf(';', start);

    if (end < 0)
    {
        end = command.length();
    }

    String value = command.substring(start, end);
    value.trim();
    return (uint32_t)value.toInt();
}

// VALIDATE AI FRAME
bool Validate_AI_Command(const String& command)
{
    if (!command.startsWith("SEQ:"))
    {
        return false;
    }

    if (command.indexOf("TARGET:") < 0)
    {
        return false;
    }

    if (command.indexOf("COMMAND:") < 0)
    {
        return false;
    }

    uint32_t sequence = Extract_Command_Sequence(command);

    if (sequence == 0U)
    {
        return false;
    }

    return true;
}

// READ STM32 UART UNTIL ACK FOR EXPECTED SEQ
bool Process_STM32_Line(const String& line, uint32_t expectedSeq, bool& ackReceived)
{
    if (line.startsWith("ACK:STM32;SEQ:"))
    {
        String seqText = line.substring(14);
        uint32_t receivedSeq = (uint32_t)seqText.toInt();
        if (receivedSeq == expectedSeq)
        {
            ackReceived = true;
            return true;
        }
    }
    else if (line.startsWith("EVENT:"))
    {
        pendingEvent = line.substring(6);
        pendingEvent.trim();
    }

    return false;
}

bool Read_STM32_Line(String& line)
{
    while (Serial.available())
    {
        char c = (char)Serial.read();

        if (c == '\n')
        {
            line.trim();
            return line.length() > 0U;
        }

        if (c != '\r')
        {
            if (line.length() < 192U)
                line += c;
            else
                line = "";
        }
    }

    return false;
}

bool Wait_For_STM32_ACK(uint32_t expectedSeq, uint32_t timeoutMs)
{
    uint32_t startTime = millis();
    String line = "";
    bool ackReceived = false;

    while (millis() - startTime < timeoutMs)
    {
        if (Read_STM32_Line(line))
        {
            Process_STM32_Line(line, expectedSeq, ackReceived);
            line = "";

            if (ackReceived)
                return true;
        }
        delay(1);
    }

    return false;
}

// SEND COMMAND TO STM32
bool Send_Command_To_STM32(const String& command)
{
    if (!Validate_AI_Command(command))
    {
        return false;
    }

    uint32_t sequence = Extract_Command_Sequence(command);

    Serial.println(command);

    return Wait_For_STM32_ACK(sequence, STM32_ACK_TIMEOUT_MS);
}

// SEND TCP ACK TO PYTHON
void Send_TCP_Result(uint32_t sequence, bool ackOk)
{
    if (ackOk)
    {
        client.print("ACK:STM32;SEQ:");
        client.println(sequence);
    }
    else
    {
        client.print("ACK:TIMEOUT;SEQ:");
        client.println(sequence);
    }
}

// UART DEBUG / TELEMETRY DRAIN
void Drain_STM32_UART()
{
    String line = "";

    while (Read_STM32_Line(line))
    {
        bool ignoredAck = false;
        Process_STM32_Line(line, 0U, ignoredAck);
        line = "";
    }
}

void Send_Pending_Events()
{
    if (pendingEvent.length() == 0U)
        return;

    client.print("EVENT:");
    client.println(pendingEvent);
    pendingEvent = "";
}

// SETUP
void setup()                                                       // Khởi tạo toàn bộ ESP32-CAM.
{
    setCpuFrequencyMhz(80);                                      // Khởi động ở 80 MHz để giảm dòng đỉnh.
    Serial.begin(STM32_UART_BAUD);                               // Mở UART0 115200 bps để giao tiếp STM32.
    delay(1000);                                                  // Chờ nguồn và MCU ổn định.

    if (!WiFi_Init())                                            // Khởi tạo Wi-Fi.
    {
        setCpuFrequencyMhz(80);                                  // Giữ CPU ở 80 MHz khi Wi-Fi lỗi.

        while (true)
        {
            delay(1000);
        }
    }

    delay(1000);

    if (!Camera_Init())                                          // Khởi tạo camera OV2640.
    {
        while (true)
        {
            delay(1000);
        }
    }

    delay(1000);
    lastImageTime = millis() - IMAGE_INTERVAL_MS;
}

// LOOP
void loop()
{
    WiFi_Reconnect_Update();                                      // Kiểm tra trạng thái Wi-Fi và reconnect khi cần.

    if (WiFi.status() != WL_CONNECTED)
    {
        delay(100);
        return;
    }

    Drain_STM32_UART();                                          // Luôn thu thập ACK/event từ STM32.

    if (millis() - lastImageTime < IMAGE_INTERVAL_MS)
    {
        delay(10);
        return;
    }

    lastImageTime = millis();

    if (!Connect_AI_Server())                                     // Kết nối tới Python/OpenAI server.
    {
        delay(100);
        return;
    }

    Send_Pending_Events();                                       // Báo phase transition cho Python trước ảnh mới.

    if (!Capture_And_Send())                                      // Chụp và gửi ảnh JPEG cho Python.
    {
        client.stop();
        delay(100);
        return;
    }

    String command = Receive_AI_Command();                        // Nhận TARGET/COMMAND từ Python/OpenAI.

    if (command.length() == 0)                                   // Kiểm tra Python có trả lệnh hay không.
    {
        client.stop();
        return;
    }

    uint32_t sequence = Extract_Command_Sequence(command);        // Lấy SEQ để báo kết quả cho Python.
    bool ackOk = Send_Command_To_STM32(command);                  // Chuyển lệnh xuống STM32 và chờ ACK.
    Send_TCP_Result(sequence, ackOk);                             // Báo kết quả end-to-end cho Python.

    client.stop();
}
