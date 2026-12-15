#include "AP_Mins50.h"

#if AP_MINS50_ENABLED

// APM_BUILD_TYPE must appear in this .cpp. waf does not follow headers.
static_assert(APM_BUILD_TYPE(APM_BUILD_ArduSub), "AP_Mins50 is ArduSub only");

#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>
#include <AP_SerialManager/AP_SerialManager.h>

AP_Mins50 *AP_Mins50::_singleton;

AP_Mins50::AP_Mins50()
{
    _singleton = this;
}

AP_Mins50 *AP_Mins50::get_singleton()
{
    return _singleton;
}

void AP_Mins50::init()
{
    _uart = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_Mins50, 0);
}

void AP_Mins50::update()
{
    if (_uart == nullptr) {
        return;
    }

    switch (_state) {
    case State::IDLE:
        send_read_yaw();
        break;
    case State::WAIT_READ:
        read_yaw_reply();
        break;
    }
}

void AP_Mins50::send_read_yaw()
{
    uint8_t frame[8] = { 0x01, 0x03, 0x00, 0x03, 0x00, 0x01 };
    const uint16_t crc = calc_crc_modbus(frame, 6);
    frame[6] = uint8_t(crc & 0xFF);
    frame[7] = uint8_t(crc >> 8);
    _uart->write(frame, sizeof(frame));
    _buf_len = 0;
    _sent_ms = AP_HAL::millis();
    _state = State::WAIT_READ;
}

void AP_Mins50::read_yaw_reply()
{
    while (_buf_len < 7 && _uart->available() > 0) {
        const int16_t b = _uart->read();
        if (b < 0) {
            break;
        }
        _buf[_buf_len++] = uint8_t(b);
    }

    if (_buf_len < 7) {
        if (AP_HAL::millis() - _sent_ms > 200) {
            _uart->discard_input();
            _buf_len = 0;
            _state = State::IDLE;
        }
        return;
    }

    const uint16_t crc = calc_crc_modbus(_buf, 5);
    const bool crc_ok = (_buf[5] == uint8_t(crc & 0xFF)) && (_buf[6] == uint8_t(crc >> 8));
    if (crc_ok && _buf[0] == 0x01 && _buf[1] == 0x03 && _buf[2] == 0x02) {
        const uint16_t raw = uint16_t((_buf[3] << 8) | _buf[4]);
        publish_yaw(raw);
    } else {
        _uart->discard_input();
    }
    _buf_len = 0;
    _state = State::IDLE;
}

void AP_Mins50::publish_yaw(uint16_t raw)
{
    const float yaw_deg = -((float(raw) - 20000.0f) * 0.01f);
    Quaternion quat;
    quat.from_euler(0.0f, 0.0f, radians(yaw_deg));
    const Vector3f pos{0.0f, 0.0f, 0.0f};
    AP::ahrs().writeExtNavData(pos, quat, 0.0f, radians(5.0f), AP_HAL::millis(), 20, 0);
}

namespace AP {
AP_Mins50 &mins50()
{
    return *AP_Mins50::get_singleton();
}
}

#endif  // AP_MINS50_ENABLED
