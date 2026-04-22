#include "frame_cap_pipeline.hpp"
#include "who_detect_app_lcd.hpp"
#include "who_detect_app_term.hpp"
#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_camera.h"
#include "esp_http_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "cJSON.h"
#include "mbedtls/base64.h"

#include "bsp/display.h"        // 這裡會定義顯示相關 API
#include "esp_lcd_panel_ops.h"


#include <string.h>
#include <stdio.h>
#include <errno.h>
#if defined(CONFIG_HUMAN_FACE_DETECT_MODEL_LOCATION)
#include "human_face_detect.hpp"
#elif defined(CONFIG_PEDESTRIAN_DETECT_MODEL_LOCATION)
#include "pedestrian_detect.hpp"
#elif defined(CONFIG_CAT_DETECT_MODEL_LOCATION)
#include "cat_detect.hpp"
#elif defined(CONFIG_DOG_DETECT_MODEL_LOCATION)
#include "dog_detect.hpp"
#endif
extern "C" void on_person_detected(int num_persons);
extern "C" void request_capture_once(); 
using namespace who::frame_cap;
using namespace who::app;



static esp_lcd_panel_handle_t s_panel = nullptr;
static esp_lcd_panel_io_handle_t s_panel_io = nullptr;
static const int s_lcd_width  = BSP_LCD_H_RES;  // 在 display.h 裡會定義
static const int s_lcd_height = BSP_LCD_V_RES;
static void lcd_simple_init(void);
static const char *TAG_CAPTURE = "CAPTURE";
static const char *TAG_HTTP = "HTTP"; 
static const char *TAG_WIFI = "WIFI"; 
#define SERVER_HOST   "140.115.58.7"   // ← 你 PC 在 ROSA_Lab 上的 IP
#define SERVER_PORT   5000
#define SERVER_URL    "http://" SERVER_HOST ":5000/invocations"
/* 設定你的 AP SSID / 密碼 */
// #define WIFI_SSID      "ROSA_Lab"
// #define WIFI_PASS      "rosalabrosalab"
#define WIFI_SSID      "ROSA_Lab_IoT"
#define WIFI_PASS      "rosalabrosalab"



// 用 binary semaphore 讓「偵測到人」可以 request 一次截圖
static SemaphoreHandle_t s_capture_sem = nullptr;
// 你本機 server 的 URL（記得換成實際 IP / port）

// 這個函式給 term 偵測那邊 call（只會「要求一次」）
extern "C" void request_capture_once(void)
{
    if (s_capture_sem) {
        xSemaphoreGive(s_capture_sem);
        ESP_LOGI(TAG_CAPTURE, "request_capture_once: give semaphore");
    } else {
        ESP_LOGW(TAG_CAPTURE, "request_capture_once: semaphore not ready yet");
    }
}

static void print_ip_info(void)
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!netif) {
        ESP_LOGE(TAG_WIFI, "get_handle_from_ifkey WIFI_STA_DEF failed");
        return;
    }

    esp_netif_ip_info_t ip;
    while (true) {
        esp_netif_get_ip_info(netif, &ip);
        if (ip.ip.addr != 0) {
            ESP_LOGI(TAG_WIFI, "My IP: " IPSTR ", GW: " IPSTR,
                     IP2STR(&ip.ip), IP2STR(&ip.gw));
            break;
        }
        ESP_LOGI(TAG_WIFI, "Waiting IP...");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}


static void display_result_on_lcd(const uint8_t *rgb565_data, size_t rgb565_len,
                                  int img_w, int img_h)
{
    if (!rgb565_data || rgb565_len == 0) {
        ESP_LOGW("LCD", "display_result_on_lcd: empty image");
        return;
    }
    if (!s_panel) {
        ESP_LOGW("LCD", "display_result_on_lcd: panel not initialized");
        return;
    }

    ESP_LOGI("LCD", "display_result_on_lcd: got RGB565 len=%d, w=%d, h=%d",
             (int)rgb565_len, img_w, img_h);

    int draw_w = img_w <= s_lcd_width  ? img_w : s_lcd_width;
    int draw_h = img_h <= s_lcd_height ? img_h : s_lcd_height;

    size_t expect = (size_t)draw_w * draw_h * 2;
    if (rgb565_len < expect) {
        ESP_LOGW("LCD", "RGB565 length(%d) < expected(%d), image may be truncated",
                 (int)rgb565_len, (int)expect);
    }

    // 🔹一次只畫 20 行，節省 DMA 記憶體
    const int TILE_H = 20;
    size_t tile_bytes = (size_t)draw_w * TILE_H * 2;

    uint8_t *dma_buf = (uint8_t *)heap_caps_malloc(tile_bytes, MALLOC_CAP_DMA);
    if (!dma_buf) {
        ESP_LOGE("LCD", "heap_caps_malloc(MALLOC_CAP_DMA, %d) failed (tile)", (int)tile_bytes);
        return;
    }

    esp_err_t err = ESP_OK;

    for (int y = 0; y < draw_h; y += TILE_H) {
        int cur_h = (y + TILE_H <= draw_h) ? TILE_H : (draw_h - y);
        size_t cur_bytes = (size_t)draw_w * cur_h * 2;

        // 原圖中這一塊的起點
        const uint8_t *src = rgb565_data + (size_t)y * draw_w * 2;

        // 複製到 DMA buffer
        memcpy(dma_buf, src, cur_bytes);

        err = esp_lcd_panel_draw_bitmap(
            s_panel,
            0,      y,          // x_start, y_start
            draw_w, y + cur_h,  // x_end,   y_end
            dma_buf
        );
        if (err != ESP_OK) {
            ESP_LOGE("LCD", "esp_lcd_panel_draw_bitmap failed at y=%d: %s",
                     y, esp_err_to_name(err));
            break;
        }
    }

    heap_caps_free(dma_buf);
}

// 真正做「拿 frame + HTTP POST」的背景 Task
extern "C" void capture_and_send_task(void *pv)
{
    ESP_LOGI(TAG_CAPTURE, "capture_and_send_task started");

    while (true) {
        // 等待偵測邏輯呼叫 request_capture_once()
        if (xSemaphoreTake(s_capture_sem, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        ESP_LOGI(TAG_CAPTURE, "Semaphore taken, start capture + send to server");

        // 1. 從 camera 拿一張 frame
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG_CAPTURE, "esp_camera_fb_get failed");
            continue;
        }

        ESP_LOGI(TAG_CAPTURE, "fb->format=%d, len=%d", fb->format, (int)fb->len);

        // 2. 準備 JPEG buffer：可能直接用 fb，也可能要轉
        const uint8_t *jpeg_buf = nullptr;
        size_t jpeg_len = 0;
        bool jpeg_from_malloc = false;  // 紀錄是不是自己 malloc 的

        if (fb->format == PIXFORMAT_JPEG) {
            // ✅ 已經是 JPEG，直接用
            jpeg_buf = fb->buf;
            jpeg_len = fb->len;
            ESP_LOGI(TAG_CAPTURE, "Use original JPEG frame");
        } else {
            // ⚠️ 不是 JPEG，轉一次
            uint8_t *out_buf = nullptr;
            size_t out_len = 0;
            // quality 80 可以自己調整
            if (!frame2jpg(fb, 80, &out_buf, &out_len)) {
                ESP_LOGE(TAG_CAPTURE, "frame2jpg failed");
                esp_camera_fb_return(fb);
                continue;
            }
            jpeg_buf = out_buf;
            jpeg_len = out_len;
            jpeg_from_malloc = true;
            ESP_LOGI(TAG_CAPTURE, "Converted to JPEG: len=%d", (int)jpeg_len);
        }

        ESP_LOGI(TAG_CAPTURE, "Final JPEG len=%d bytes", (int)jpeg_len);

        // 原始 frame 用完就可以還回去
        esp_camera_fb_return(fb);

        // 3. 建立 HTTP client
        esp_http_client_config_t config = {
            .url = SERVER_URL,
            .method = HTTP_METHOD_POST,
            .transport_type = HTTP_TRANSPORT_OVER_TCP,   // 純 HTTP
        };
        esp_http_client_handle_t client = esp_http_client_init(&config);
        if (!client) {
            ESP_LOGE(TAG_HTTP, "Failed to init http client");
            if (jpeg_from_malloc && jpeg_buf) {
                free((void *)jpeg_buf);
            }
            continue;
        }

        esp_err_t err = esp_http_client_set_header(client, "Content-Type", "image/jpeg");
        if (err != ESP_OK) {
            ESP_LOGE(TAG_HTTP, "set_header failed: %s", esp_err_to_name(err));
            esp_http_client_cleanup(client);
            if (jpeg_from_malloc && jpeg_buf) {
                free((void *)jpeg_buf);
            }
            continue;
        }

        // 4. open + write body
        err = esp_http_client_open(client, jpeg_len);
        if (err != ESP_OK) {
            ESP_LOGE(TAG_HTTP, "http open failed: %s", esp_err_to_name(err));
            esp_http_client_cleanup(client);
            if (jpeg_from_malloc && jpeg_buf) {
                free((void *)jpeg_buf);
            }
            continue;
        }

        int wlen = esp_http_client_write(client, (const char *)jpeg_buf, jpeg_len);
        ESP_LOGI(TAG_HTTP, "http write return=%d, expect=%d", wlen, (int)jpeg_len);
        if (wlen < 0 || wlen != (int)jpeg_len) {
            ESP_LOGE(TAG_HTTP, "http write failed or incomplete");
            esp_http_client_close(client);
            esp_http_client_cleanup(client);
            if (jpeg_from_malloc && jpeg_buf) {
                free((void *)jpeg_buf);
            }
            continue;
        }

        // JPEG buffer 不再需要
        if (jpeg_from_malloc && jpeg_buf) {
            free((void *)jpeg_buf);
        }

        // 5. 收 response header + body
        int content_length = esp_http_client_fetch_headers(client);
        if (content_length <= 0) {
            ESP_LOGW(TAG_HTTP, "No content or unknown length, content_length=%d", content_length);
        }

        const int MAX_RESP = 256 * 1024;
        int alloc_len = (content_length > 0 && content_length < MAX_RESP) ? content_length : MAX_RESP;
        uint8_t *resp_buf = (uint8_t *)malloc(alloc_len + 1);
        if (!resp_buf) {
            ESP_LOGE(TAG_HTTP, "malloc resp_buf failed");
            esp_http_client_close(client);
            esp_http_client_cleanup(client);
            continue;
        }

        int total_read = 0;
        while (true) {
            int read_len = esp_http_client_read(client,
                                                (char *)resp_buf + total_read,
                                                alloc_len - total_read);
            if (read_len <= 0) {
                break;
            }
            total_read += read_len;
            if (total_read >= alloc_len) {
                break;
            }
        }
        resp_buf[total_read] = '\0';

        int status_code = esp_http_client_get_status_code(client);
        ESP_LOGI(TAG_HTTP, "HTTP status=%d, body_len=%d", status_code, total_read);

        esp_http_client_close(client);
        esp_http_client_cleanup(client);

        if (status_code != 200 || total_read <= 0) {
            ESP_LOGE(TAG_HTTP, "Bad HTTP response: status=%d, body=%s",
                     status_code, (char *)resp_buf);
            free(resp_buf);
            continue;
        }

        // 6. 解析 JSON，對齊 server.py
       bool has_helmet = false;
        uint8_t *img_from_server = nullptr;
        size_t   img_from_server_len = 0;
        int img_w = s_lcd_width;
        int img_h = s_lcd_height;

        if (resp_buf[0] == '{') {
            cJSON *root = cJSON_Parse((char *)resp_buf);
            if (!root) {
                ESP_LOGE(TAG_HTTP, "cJSON_Parse failed");
                free(resp_buf);
                continue;
            }

            // 1) helmet_status: "helmet" / "no_helmet" / "mixed" / "unknown"
            cJSON *jhs = cJSON_GetObjectItem(root, "helmet_status");
            if (cJSON_IsString(jhs) && jhs->valuestring) {
                const char *hs = jhs->valuestring;
                ESP_LOGI(TAG_HTTP, "helmet_status=%s", hs);
                if (strcmp(hs, "helmet") == 0) {
                    has_helmet = true;
                } else {
                    has_helmet = false; // no_helmet / mixed / unknown 都先當沒戴
                }
            } else {
                ESP_LOGW(TAG_HTTP, "JSON helmet_status missing or not string");
            }

            // 2) 圖片寬高
            cJSON *jw = cJSON_GetObjectItem(root, "image_width");
            cJSON *jh = cJSON_GetObjectItem(root, "image_height");
            if (cJSON_IsNumber(jw)) img_w = jw->valueint;
            if (cJSON_IsNumber(jh)) img_h = jh->valueint;

            if (img_w > s_lcd_width)  img_w = s_lcd_width;
            if (img_h > s_lcd_height) img_h = s_lcd_height;

            // 3) RGB565 base64
            cJSON *jimg = cJSON_GetObjectItem(root, "image_rgb565_base64");
            if (cJSON_IsString(jimg) && jimg->valuestring) {
                const char *b64 = jimg->valuestring;
                size_t b64_len  = strlen(b64);

                size_t out_max = (size_t)img_w * img_h * 2;
                img_from_server = (uint8_t *)malloc(out_max);
                if (img_from_server) {
                    size_t out_len = 0;
                    int ret = mbedtls_base64_decode(img_from_server, out_max, &out_len,
                                                    (const unsigned char *)b64, b64_len);
                    if (ret != 0) {
                        ESP_LOGE(TAG_HTTP, "base64 decode failed: %d", ret);
                        free(img_from_server);
                        img_from_server = nullptr;
                    } else {
                        img_from_server_len = out_len;
                    }
                } else {
                    ESP_LOGE(TAG_HTTP, "malloc img_from_server failed");
                }
            } else {
                ESP_LOGW(TAG_HTTP, "JSON image_rgb565_base64 missing");
            }

            cJSON_Delete(root);
        } else {
            ESP_LOGW(TAG_HTTP, "Response not JSON, ignore image");
            has_helmet = false;
        }
        
#ifdef BSP_BOARD_ESP32_S3_EYE
        // 6. LED 顯示：有安全帽 → 綠燈；沒戴 / unknown → 關掉或當警示
        if (has_helmet) {
            bsp_led_set(BSP_LED_GREEN, false);  // 看你原本硬體，false 可能是亮
        } else {
            bsp_led_set(BSP_LED_GREEN, true);
        }
#endif

        // 7. 把圖片畫到 LCD 上（如果有）
        if (img_from_server && img_from_server_len > 0) {
            display_result_on_lcd(img_from_server, img_from_server_len, img_w, img_h);
        }

        // 8. free buffer
        free(resp_buf);
        if (img_from_server) {
            free(img_from_server);
        }

        // 小小 cool down
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}


static void wifi_init_sta(void)
{
    // 1. 初始化 NVS（WiFi 會用到）
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    // 2. 初始化 TCP/IP stack & 事件迴圈
    ESP_ERROR_CHECK(esp_netif_init());
    // 如果已經有 default event loop 再呼叫會回傳 INVALID_STATE，可以忽略
    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(ret);
    }

    // 3. 建立一個 default STA netif
    esp_netif_create_default_wifi_sta();

    // 4. 初始化 WiFi 驅動
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // 5. 設定為 STA 模式
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    wifi_config_t wifi_config = {};
    strcpy((char *)wifi_config.sta.ssid, WIFI_SSID);
    strcpy((char *)wifi_config.sta.password, WIFI_PASS);

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));

    // 6. 啟動 WiFi
    ESP_ERROR_CHECK(esp_wifi_start());

    // ✅ 這行很重要：真的去連 AP
    ESP_ERROR_CHECK(esp_wifi_connect());

    ESP_LOGI(TAG_WIFI, "wifi_init_sta finished, connecting to %s", WIFI_SSID);
    // 這裡我沒等「一定連上」才回傳，簡單版就先這樣
}


dl::detect::Detect *get_detect_model()
{
#if defined(CONFIG_HUMAN_FACE_DETECT_MODEL_LOCATION)
    return new HumanFaceDetect(static_cast<HumanFaceDetect::model_type_t>(CONFIG_DEFAULT_HUMAN_FACE_DETECT_MODEL),
                               false);
#elif defined(CONFIG_PEDESTRIAN_DETECT_MODEL_LOCATION)
    return new PedestrianDetect(static_cast<PedestrianDetect::model_type_t>(CONFIG_DEFAULT_PEDESTRIAN_DETECT_MODEL),
                                false);
#elif defined(CONFIG_CAT_DETECT_MODEL_LOCATION)
    return new CatDetect(static_cast<CatDetect::model_type_t>(CONFIG_DEFAULT_CAT_DETECT_MODEL), false);
#elif defined(CONFIG_DOG_DETECT_MODEL_LOCATION)
    return new DogDetect(static_cast<DogDetect::model_type_t>(CONFIG_DEFAULT_DOG_DETECT_MODEL), false);
#else
    ESP_LOGE("MAIN", "No detect model component in idf_component.yml");
    return nullptr;
#endif
}

void run_detect_lcd()
{
    WhoFrameCapNode *lcd_disp_frame_cap_node = nullptr;
#if CONFIG_IDF_TARGET_ESP32S3
    auto frame_cap = get_lcd_dvp_frame_cap_pipeline();
#elif CONFIG_IDF_TARGET_ESP32P4
    auto frame_cap = get_lcd_mipi_csi_frame_cap_pipeline();
    // auto frame_cap = get_lcd_mipi_csi_ppa_frame_cap_pipeline(&lcd_disp_frame_cap_node);
    // auto frame_cap = get_lcd_uvc_frame_cap_pipeline();
#endif
    auto detect_app = new WhoDetectAppLCD({{255, 0, 0}}, frame_cap, lcd_disp_frame_cap_node);
    // create model later to avoid memory fragmentation.
    detect_app->set_model(get_detect_model());
    detect_app->run();
}

void run_detect_term()
{
#if CONFIG_IDF_TARGET_ESP32S3
    auto frame_cap = get_term_dvp_frame_cap_pipeline();
#elif CONFIG_IDF_TARGET_ESP32P4
    auto frame_cap = get_term_mipi_csi_frame_cap_pipeline();
    // auto frame_cap = get_term_mipi_csi_ppa_frame_cap_pipeline();
    // auto frame_cap = get_term_uvc_frame_cap_pipeline();
#endif
    auto detect_app = new WhoDetectAppTerm(frame_cap);
    // create model later to avoid memory fragmentation.
    detect_app->set_model(get_detect_model());
    detect_app->run();
}

extern "C" void app_main(void)
{
    vTaskPrioritySet(xTaskGetCurrentTaskHandle(), 5);
        // 🔴 建立 binary semaphore（只會存 0/1）
    s_capture_sem = xSemaphoreCreateBinary();
    configASSERT(s_capture_sem);  // 如果建立失敗會直接 assert
    wifi_init_sta();
    print_ip_info();
    // 🔴 開一個專門負責「截圖 + 傳到 PC」的 task
    xTaskCreate(
        &capture_and_send_task,
        "capture_and_send",
        8192,          // stack 大小，之後如果跑 socket / JPEG 不夠再加
        nullptr,
        5,             // priority，比預設高一點
        nullptr
    );

#if CONFIG_HUMAN_FACE_DETECT_MODEL_IN_SDCARD || CONFIG_PEDESTRIAN_DETECT_MODEL_IN_SDCARD ||  \
    CONFIG_CAT_DETECT_MODEL_IN_SDCARD || CONFIG_DOG_DETECT_MODEL_IN_SDCARD
    ESP_ERROR_CHECK(bsp_sdcard_mount());
#endif


// close led
#ifdef BSP_BOARD_ESP32_S3_EYE
    ESP_ERROR_CHECK(bsp_leds_init());
    // 一上電就先亮綠燈 3 秒測試
    ESP_ERROR_CHECK(bsp_led_set(BSP_LED_GREEN, false));
    lcd_simple_init();  
#endif

    // run_detect_lcd();
    // try this if you don't have a lcd.
    run_detect_term();
    // run_detect_lcd();
}


extern "C" void on_person_detected(int num_persons)
{
#ifdef BSP_BOARD_ESP32_S3_EYE    // 簡單版本：只要「有人數 > 0」就亮綠燈，沒人就關
    static bool last_has_person = false;
    bool has_person = (num_persons > 0);

    if (has_person != last_has_person) {         // 之後可以換成 RED LED / buzzer，先用綠燈測試
        bsp_led_set(BSP_LED_GREEN, has_person);
    }
    last_has_person = has_person;
#endif


    // 後面階段 B / C 的東西也會加在這邊：
    // - 如果 has_person 剛從 false → true，就拍照、上傳 AWS
}

static void lcd_simple_init(void)
{
    // 配置 SPI transfer 大小（直接用整個畫面大小也可以）
    bsp_display_config_t disp_cfg = {
        .max_transfer_sz = BSP_LCD_H_RES * BSP_LCD_V_RES * 2, // 240*240*2 = 115200 bytes
    };

    esp_err_t err = bsp_display_new(&disp_cfg, &s_panel, &s_panel_io);
    if (err != ESP_OK) {
        ESP_LOGE("LCD", "bsp_display_new failed: %s", esp_err_to_name(err));
        return;
    }

    // 初始化背光 PWM
    ESP_ERROR_CHECK(bsp_display_brightness_init());
    // 設亮度 100%
    ESP_ERROR_CHECK(bsp_display_brightness_set(100));
    // 開背光
    ESP_ERROR_CHECK(bsp_display_backlight_on());

    // 開啟 panel 顯示
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));

    ESP_LOGI("LCD", "lcd_simple_init done, panel=%p", s_panel);
}
