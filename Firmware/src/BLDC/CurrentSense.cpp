#include "CurrentSense.h"

#include <Arduino.h>

CurrentSense::CurrentSense(int so1Pin, int so2Pin) :
    _pin{so1Pin, so2Pin}
{}

void CurrentSense::setup()
{
    // 11 dB attenuation -> ~0..3.1 V input range
    for (int pin : _pin)
    {
        analogSetPinAttenuation(pin, ADC_11db);
    }
}

void CurrentSense::calibrateOffset(uint16_t samples)
{
    for (int ch = 0; ch < 2; ch++)
    {
        _offset_mV[ch] = readAvg_mV(_pin[ch], samples);
    }
    _calibrated = true;
}

float CurrentSense::readAmps1(uint8_t samples) const
{
    return readAmps(0, samples);
}

float CurrentSense::readAmps2(uint8_t samples) const
{
    return readAmps(1, samples);
}

float CurrentSense::readAmps(int ch, uint8_t samples) const
{
    const float mv = readAvg_mV(_pin[ch], samples);
    return ((mv - _offset_mV[ch]) / 1000.0f) / VoltsPerAmp;
}

float CurrentSense::readAvg_mV(int pin, uint16_t samples)
{
    if (samples == 0) samples = 1;
    uint32_t sum = 0;
    for (uint16_t i = 0; i < samples; i++)
    {
        // analogReadMilliVolts uses the eFuse ADC calibration
        sum += analogReadMilliVolts(pin);
    }
    return static_cast<float>(sum) / samples;
}
