#include "who_detect_app_lcd.hpp"
#include "who_yield2idle.hpp"
#include "esp_log.h"
#include <algorithm> 


//新增
static const char *TAG_DETECT_LCD = "DetectLCD";
// 要不要截圖的旗子
static volatile bool s_capture_requested = false;

// 更改高一點confident static constexpr float kPersonScoreThreshold = 0.65f;
static constexpr float kPersonScoreThreshold = 0.65f;
static const char *TAG = "WHO_LCDA";

extern "C" void on_person_detected(int num_persons);
// extern "C" void request_capture_once(); 
namespace who {
namespace app {
WhoDetectAppLCD::WhoDetectAppLCD(const std::vector<std::vector<uint8_t>> &palette,
                                 frame_cap::WhoFrameCap *frame_cap,
                                 frame_cap::WhoFrameCapNode *lcd_disp_frame_cap_node) :
    WhoDetectAppBase(frame_cap)
{
    if (!lcd_disp_frame_cap_node) {
        lcd_disp_frame_cap_node = frame_cap->get_last_node();
    }
    m_lcd_disp = new lcd_disp::WhoFrameLCDDisp("LCDDisp", lcd_disp_frame_cap_node);
    WhoApp::add_task(m_lcd_disp);
    m_lcd_disp->set_lcd_disp_cb(std::bind(&WhoDetectAppLCD::lcd_disp_cb, this, std::placeholders::_1));
#if !BSP_CONFIG_NO_GRAPHIC_LIB
    m_result_lcd_disp = new lcd_disp::WhoDetectResultLCDDisp(m_detect, m_lcd_disp->get_canvas(), palette);
#else
    m_result_lcd_disp = new lcd_disp::WhoDetectResultLCDDisp(m_detect, palette);
#endif
    m_detect->set_detect_result_cb(std::bind(&WhoDetectAppLCD::detect_result_cb, this, std::placeholders::_1));
    m_detect->set_cleanup_func(std::bind(&WhoDetectAppLCD::cleanup, this));

    auto detect_frame_cap_node = frame_cap->get_last_node();
#if CONFIG_SOC_PPA_SUPPORTED
    if (lcd_disp_frame_cap_node != detect_frame_cap_node) {
        if (detect_frame_cap_node->get_type() == "PPAResizeNode" &&
            detect_frame_cap_node->get_prev_node() == lcd_disp_frame_cap_node) {
            float rescale_x = dl::image::get_ppa_scale(lcd_disp_frame_cap_node->get_fb_width(),
                                                       detect_frame_cap_node->get_fb_width());
            float rescale_y = dl::image::get_ppa_scale(lcd_disp_frame_cap_node->get_fb_height(),
                                                       detect_frame_cap_node->get_fb_height());
            m_detect->set_rescale_params(rescale_x,
                                         rescale_y,
                                         lcd_disp_frame_cap_node->get_fb_width(),
                                         lcd_disp_frame_cap_node->get_fb_height());
        } else {
            ESP_LOGE("WhoDetectAppLCD", "Wrong frame cap node.");
        }
    }
#else
    assert(lcd_disp_frame_cap_node == detect_frame_cap_node);
#endif
}

WhoDetectAppLCD::~WhoDetectAppLCD()
{
    delete m_result_lcd_disp;
}

bool WhoDetectAppLCD::run()
{
    bool ret = WhoYield2Idle::get_instance()->run();
    for (const auto &frame_cap_node : m_frame_cap->get_all_nodes()) {
        ret &= frame_cap_node->run(4096, 2, 0);
    }
    ret &= m_lcd_disp->run(2560, 2, 0);
    ret &= m_detect->run(4096, 2, 1);
    return ret;
}



void WhoDetectAppLCD::detect_result_cb(const detect::WhoDetect::result_t &result)
{
    // 先用一份可修改的拷貝來做過濾
    detect::WhoDetect::result_t filtered = result;

    // 把低於門檻的框剔除掉
    filtered.det_res.erase(
        std::remove_if(filtered.det_res.begin(), filtered.det_res.end(),
                       [](const auto &det) {
                           return det.score < kPersonScoreThreshold;  // 這裡用你的 score 欄位
                       }),
        filtered.det_res.end()
    );

    // 只把過濾後的結果畫到 LCD
    m_result_lcd_disp->save_detect_result(filtered);

    // 真正用來算人數的是「過濾後」的 detection list
    int num_persons = static_cast<int>(filtered.det_res.size());

    // ====== 在這裡把「有人時」的 score 印出來 ======
    if (num_persons > 0) {
        // request_capture_once();
        ESP_LOGI(TAG, "detect_result_cb: persons=%d (score >= %.2f)",
                 num_persons, kPersonScoreThreshold);

        int idx = 0;
        for (const auto &det : filtered.det_res) {
            ESP_LOGI(TAG,
                     "  person #%d: score=%.3f, box=[%d, %d, %d, %d]",
                     idx,
                     det.score,
                     det.box[0], det.box[1], det.box[2], det.box[3]);
            ++idx;
        }
    }// else {
    //     ESP_LOGI(TAG, "detect_result_cb: no person (all score < %.2f)", kPersonScoreThreshold);
    // }
    // ==========================================

    on_person_detected(num_persons);
}

void WhoDetectAppLCD::lcd_disp_cb(who::cam::cam_fb_t *fb) //  送截圖
{
    m_result_lcd_disp->lcd_disp_cb(fb);

     if (s_capture_requested) {
        s_capture_requested = false;  // 只抓一次
        // send_frame_to_aws(fb);        // ➜ 下一步實作
    }


}

void WhoDetectAppLCD::cleanup()
{
    m_result_lcd_disp->cleanup();
}

//下面都是新增的99999*******************************

// extern "C" void request_capture_once()
// {
//     s_capture_requested = true;
// }


// void WhoDetectAppLCD::send_frame_to_aws(who::cam::cam_fb_t *fb)
// {
//     // 這裡先用「原始影像」上傳，之後你可以改成 JPEG
//     // fb->buf : 影像資料
//     // fb->len : 長度
//     // 如果你知道寬高，也可以從 fb->width / fb->height 帶上去（視 struct 定義而定）

//     ESP_LOGI(TAG_DETECT_LCD, "Sending frame to AWS, len = %u bytes", fb->len);

//     esp_http_client_config_t config = {
//         .url = "https://racw0hp8c7.execute-api.us-east-1.amazonaws.com/upload",  // TODO: 換成你的 AWS endpoint
//         .method = HTTP_METHOD_POST,
//         .timeout_ms = 8000,
//     };

//     esp_http_client_handle_t client = esp_http_client_init(&config);
//     if (!client) {
//         ESP_LOGE(TAG_DETECT_LCD, "Failed to init HTTP client");
//         return;
//     }

//     // 告訴對方這是二進位資料，之後在 Lambda 端自己解碼
//     esp_http_client_set_header(client, "Content-Type", "application/octet-stream");
//     esp_http_client_set_post_field(client, (const char *)fb->buf, fb->len);

//     esp_err_t err = esp_http_client_perform(client);
//     if (err == ESP_OK) {
//         int status = esp_http_client_get_status_code(client);
//         ESP_LOGI(TAG_DETECT_LCD, "AWS HTTP status = %d", status);
//     } else {
//         ESP_LOGE(TAG_DETECT_LCD, "HTTP request failed: %s", esp_err_to_name(err));
//     }

//     esp_http_client_cleanup(client);
// }


} // namespace app
} // namespace who
