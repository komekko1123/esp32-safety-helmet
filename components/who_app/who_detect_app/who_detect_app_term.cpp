#include "who_detect_app_term.hpp"
#include "who_detect_result_handle.hpp"
#include "who_yield2idle.hpp"
#include "esp_log.h"
extern "C" void request_capture_once();
namespace who {
namespace app {
    static const char *TAG_DETECT_TERM = "WHO_TERM";
WhoDetectAppTerm::WhoDetectAppTerm(frame_cap::WhoFrameCap *frame_cap) : WhoDetectAppBase(frame_cap)
{
    m_detect->set_detect_result_cb(std::bind(&WhoDetectAppTerm::detect_result_cb, this, std::placeholders::_1));
}

bool WhoDetectAppTerm::run()
{
    bool ret = WhoYield2Idle::get_instance()->run();
    for (const auto &frame_cap_node : m_frame_cap->get_all_nodes()) {
        ret &= frame_cap_node->run(4096, 2, 0);
    }
    ret &= m_detect->run(2560, 2, 1);
    return ret;
}

void WhoDetectAppTerm::detect_result_cb(const detect::WhoDetect::result_t &result)
{
    int persons = static_cast<int>(result.det_res.size());
    ESP_LOGI(TAG_DETECT_TERM, "detect_result_cb: persons=%d", persons);

    // 我們只在「從 0 → >0」時觸發一次截圖
    static bool last_has_person = false;
    bool has_person = (persons > 0);

    if (!last_has_person && has_person) {
        ESP_LOGI(TAG_DETECT_TERM, "Person appeared, request capture once");
        // bsp_led_set(BSP_LED_GREEN, has_person);
        request_capture_once();
    }

    last_has_person = has_person;

    detect::print_detect_results(result.det_res);
}
} // namespace app
} // namespace who
