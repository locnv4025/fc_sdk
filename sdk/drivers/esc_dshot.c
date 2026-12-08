/*
 * esc_dshot.c — xem esc_dshot.h.
 */
#include "esc_dshot.h"

uint16_t esc_dshot_frame(uint16_t _value, bool _telemetry)
{
    const uint16_t v = (_value > ESC_DSHOT_THR_MAX) ? (uint16_t)ESC_DSHOT_THR_MAX : _value;
    const uint16_t packet = (uint16_t)((v << 1) | (_telemetry ? 1u : 0u));
    const uint16_t crc = (uint16_t)((packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0Fu);
    return (uint16_t)((packet << 4) | crc);
}

uint16_t esc_dshot_from_us(uint16_t _us, uint16_t _off_us, uint16_t _max_us)
{
    if (_us <= _off_us || _max_us <= _off_us) {
        return 0u;
    }
    if (_us >= _max_us) {
        return (uint16_t)ESC_DSHOT_THR_MAX;
    }
    const uint32_t span = (uint32_t)(_max_us - _off_us);
    const uint32_t num = (uint32_t)(_us - _off_us) * (ESC_DSHOT_THR_MAX - ESC_DSHOT_THR_MIN);
    return (uint16_t)(ESC_DSHOT_THR_MIN + (num + span / 2u) / span);
}

static int32_t send(sm_hal_dshot_t *_dshot, const uint8_t _index[ESC_DSHOT_MOTORS],
                    const uint16_t _value[ESC_DSHOT_MOTORS], const bool _telem[ESC_DSHOT_MOTORS])
{
    uint16_t frames[SM_HAL_DSHOT_CH_MAX] = { 0 };
    uint8_t count = 0;
    for (uint32_t i = 0; i < ESC_DSHOT_MOTORS; i++) {
        const uint8_t idx = _index[i];
        if (idx >= SM_HAL_DSHOT_CH_MAX) {
            return SM_ERR_PARAM;
        }
        frames[idx] = esc_dshot_frame(_value[i], _telem[i]);
        if ((uint8_t)(idx + 1u) > count) {
            count = (uint8_t)(idx + 1u);
        }
    }
    return sm_hal_dshot_write(_dshot, frames, count);
}

int32_t esc_dshot_write_us(sm_hal_dshot_t *_dshot, const uint8_t _index[ESC_DSHOT_MOTORS],
                           const uint16_t _us[ESC_DSHOT_MOTORS],
                           uint16_t _off_us, uint16_t _max_us)
{
    if (!_dshot || !_index || !_us) {
        return SM_ERR_PARAM;
    }
    uint16_t value[ESC_DSHOT_MOTORS];
    const bool telem[ESC_DSHOT_MOTORS] = { false, false, false, false };
    for (uint32_t i = 0; i < ESC_DSHOT_MOTORS; i++) {
        value[i] = esc_dshot_from_us(_us[i], _off_us, _max_us);
    }
    return send(_dshot, _index, value, telem);
}

int32_t esc_dshot_command(sm_hal_dshot_t *_dshot, const uint8_t _index[ESC_DSHOT_MOTORS],
                          uint8_t _motor_mask, esc_dshot_cmd_t _cmd)
{
    if (!_dshot || !_index || (uint32_t)_cmd >= ESC_DSHOT_THR_MIN) {
        return SM_ERR_PARAM;
    }
    uint16_t value[ESC_DSHOT_MOTORS];
    bool telem[ESC_DSHOT_MOTORS];
    for (uint32_t i = 0; i < ESC_DSHOT_MOTORS; i++) {
        const bool sel = (_motor_mask & (1u << i)) != 0u;
        value[i] = sel ? (uint16_t)_cmd : 0u;
        telem[i] = sel;
    }
    return send(_dshot, _index, value, telem);
}
