#pragma once
/*
 * DRV8302 shunt amplifier readout (SO1 / SO2).
 *
 *   BR_SO1 -> GPIO4 (ADC1_CH3)   (bodge wired, was GPIO33 - no ADC)
 *   BR_SO2 -> GPIO7 (ADC1_CH6)   (bodge wired, was GPIO47 - no ADC)
 *
 * Shunts are 10 mOhm on legs A and C (leg B has none), GAIN = GND -> 10 V/V,
 * so 0.1 V per amp around a ~VREF/2 (~1.65 V) zero point.
 * The amp output is only linear over ~0.3 V .. VREF-0.3 V, so readings
 * saturate at roughly +/-13 A. Anything near that is "at least that much".
 *
 * Which of SO1/SO2 is leg A vs leg C, and the sign convention, haven't been
 * verified on hardware yet - check with a known current before trusting them.
 *
 * The amps are only powered with EN_GATE high, so calibrateOffset() must be
 * called after the gate driver is enabled (and with all FETs off).
 */

#include <cstdint>

class CurrentSense
{
public:
    static constexpr float ShuntR_Ohm = 0.010f;
    static constexpr float Gain = 10.0f;
    static constexpr float VoltsPerAmp = ShuntR_Ohm * Gain; // 0.1 V/A
    static constexpr float NominalOffset_mV = 1650.0f;      // used until calibrated

    CurrentSense(int so1Pin, int so2Pin);

    void setup();

    // average `samples` readings of each channel with the amp inputs shorted
    // (caller holds DC_CAL high) and store them as the zero point
    void calibrateOffset(uint16_t samples = 64);
    bool isCalibrated() const { return _calibrated; }

    // amps through shunt 1 / 2, averaged over `samples` ADC reads
    float readAmps1(uint8_t samples = 4) const;
    float readAmps2(uint8_t samples = 4) const;

    float offset1_mV() const { return _offset_mV[0]; }
    float offset2_mV() const { return _offset_mV[1]; }

private:
    const int _pin[2];
    float _offset_mV[2] = {NominalOffset_mV, NominalOffset_mV};
    bool _calibrated = false;

    float readAmps(int ch, uint8_t samples) const;
    static float readAvg_mV(int pin, uint16_t samples);
};
