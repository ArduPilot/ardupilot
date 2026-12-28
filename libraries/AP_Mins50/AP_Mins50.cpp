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

void AP_Mins50::init()    //初始化串口，让串口去寻找SERIALn_PROTOCOL = 51 的那一个，我在qgc参数中将串口5的协议设置成了mins50，51号协议
{                        //找到了把uart指针指向这个串口
    _uart = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_Mins50, 0);
}

bool AP_Mins50::is_serial_connected() const
{
    return _uart != nullptr;
}

void AP_Mins50::capture_yaw_reference()
{
    _ref_pending = true;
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

void AP_Mins50::send_read_yaw()    //发modbus读传感器的数据，状态为idle的时候调用
{
    uint8_t frame[8] = { 0x01, 0x03, 0x00, 0x03, 0x00, 0x01 };
    const uint16_t crc = calc_crc_modbus(frame, 6);
    frame[6] = uint8_t(crc & 0xFF);
    frame[7] = uint8_t(crc >> 8);
    _uart->write(frame, sizeof(frame));
    _buf_len = 0;   //清空缓冲准备读数据
    _sent_ms = AP_HAL::millis();   //记录时间判断超时
    _state = State::WAIT_READ;   //状态变成WAIT_READ
}

void AP_Mins50::read_yaw_reply()    //读取回复，状态为WAIT_READ的时候调用
{
    while (_buf_len < 7 && _uart->available() > 0) {  //如果缓冲区小于7，并且有数据可读，则读取数据
        const int16_t b = _uart->read();
        if (b < 0) {   //如果读取失败，则退出循环
            break;
        }
        _buf[_buf_len++] = uint8_t(b);   //将读取到的数据存入缓冲区
    }

    if (_buf_len < 7) {   //如果缓冲区小于7，则判断是否超时
        if (AP_HAL::millis() - _sent_ms > 200) {
            _uart->discard_input();   //如果超时，则清空缓冲区
            _buf_len = 0;   //清空缓冲区
            _state = State::IDLE;   //状态变成IDLE
        }
        return;   //如果缓冲区小于7，则返回
    }

    const uint16_t crc = calc_crc_modbus(_buf, 5);   //计算crc校验
    const bool crc_ok = (_buf[5] == uint8_t(crc & 0xFF)) && (_buf[6] == uint8_t(crc >> 8));   //判断crc校验是否正确
    if (crc_ok && _buf[0] == 0x01 && _buf[1] == 0x03 && _buf[2] == 0x02) {   //如果crc校验正确，并且命令正确，则发布数据
        const uint16_t raw = uint16_t((_buf[3] << 8) | _buf[4]);   //将读取到的数据转换为uint16_t
        publish_yaw(raw);   //发布数据
    } else {
        _uart->discard_input();   //如果crc校验不正确，则清空缓冲区
    }
    _buf_len = 0;   //清空缓冲区
    _state = State::IDLE;   //状态变成IDLE
}

void AP_Mins50::publish_yaw(uint16_t raw)
{
    const float yaw_deg = -((float(raw) - 20000.0f) * 0.01f);

    if (_ref_pending || !_relative_valid) {
        _ref_yaw_deg = yaw_deg;
        _relative_valid = true;
        _ref_pending = false;
    }

    const float relative_yaw_deg = wrap_180(yaw_deg - _ref_yaw_deg);
    Quaternion quat;
    quat.from_euler(0.0f, 0.0f, radians(relative_yaw_deg));
    const Vector3f pos{0.0f, 0.0f, 0.0f};
    AP::ahrs().writeExtNavData(pos, quat, 0.0f, radians(5.0f), AP_HAL::millis(), 10, 0);
}

namespace AP {
AP_Mins50 &mins50()
{
    return *AP_Mins50::get_singleton();
}
}

#endif  // AP_MINS50_ENABLED