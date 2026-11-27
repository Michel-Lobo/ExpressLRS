#pragma once

#include "handset.h"

/**
 * @brief Handset implementation for a "self-contained" radio, where the gimbals (potentiometers)
 * and switches are wired directly to the ESP32 that also drives the RF chip.
 *
 * Configured from the hardware layout (hardware.json):
 *
 *  - "handset_adc":        [pin, ...]  ADC pins. The first 4 are CH1..CH4 (AETR: roll, pitch, throttle, yaw),
 *                                      extra pins (pots / 3-pos switches on a divider) follow the switches.
 *  - "handset_adc_invert": bitmask     bit N inverts handset_adc[N]
 *  - "handset_adc_linear": bitmask     bit N maps handset_adc[N] linearly min..max (no center point).
 *                                      Default 0b100 (throttle). Other axes use min/center/max.
 *  - "handset_sw":         [pin, ...]  Switch / button pins (active LOW, internal pull-up).
 *                                      handset_sw[0] is CH5 = AUX1 = ARM.
 *  - "handset_sw_toggle":  bitmask     bit N makes switch N a momentary button that toggles a latched state
 *  - "handset_sw_ladder":  [pin, ...]  ADC pins that each read TWO on/off switches through a resistor divider:
 *                                      10k pull-up to 3V3, switch A ("strong") to GND via 6k8,
 *                                      switch B ("weak") to GND via 12k. Each pin adds 2 switches (A then B)
 *                                      after the handset_sw ones, so with no handset_sw the first A is ARM.
 *  - "handset_sw_ladder_mv": [3 values] decode thresholds in mV, default [2500, 1560, 1160]:
 *                                      >t0 none | t1..t0 B | t2..t1 A | <t2 A+B
 *
 * Calibration is stored in NVS. It starts automatically when no calibration is stored, or when all four
 * gimbal axes are held at an extreme (any corner of both sticks) for 1s during the first 5s after power up.
 */
class AnalogHandset final : public Handset
{
public:
    void Begin() override;
    void End() override;
    void handleInput() override;

    static bool isConfigured();

private:
    static constexpr unsigned MAX_ADC = 8;
    static constexpr unsigned MAX_SW = 8;
    static constexpr unsigned MAX_LADDER = MAX_SW / 2;

    enum State : uint8_t
    {
        STATE_RUN,
        STATE_CAL_RELEASE,  // waiting for the sticks to leave the "enter calibration" corner
        STATE_CAL_RANGE,    // recording min/max, waiting for sticks centred and still
    };

    struct Calibration
    {
        uint32_t magic;
        uint8_t count;
        uint16_t min[MAX_ADC];
        uint16_t ctr[MAX_ADC];
        uint16_t max[MAX_ADC];
    };

    void readInputs(uint32_t now);
    void readSwitches(bool active[]) const;
    void sendChannels();
    uint16_t mapAxis(unsigned idx) const;
    bool cornerGesture() const;
    void startCalibration();
    void processCalibration(uint32_t now);
    bool loadCalibration();
    void saveCalibration();
    void setDefaultCalibration();
    void setConnected(bool conn);

    uint8_t numAdc = 0;
    uint8_t numSw = 0;
    int8_t adcPin[MAX_ADC] = {};
    int8_t swPin[MAX_SW] = {};
    uint16_t adcInvert = 0;
    uint16_t adcLinear = 0;
    uint16_t swToggle = 0;
    uint8_t numDigitalSw = 0;
    uint8_t numLadder = 0;
    int8_t ladderPin[MAX_LADDER] = {};
    uint16_t ladderMv[3] = {2500, 1560, 1160};
    uint32_t ladderFilt[MAX_LADDER] = {}; // mV << 4

    // filtered raw ADC readings (12 bit << 4 for IIR precision)
    uint32_t adcFilt[MAX_ADC] = {};
    // switch state
    bool swRaw[MAX_SW] = {};
    bool swStable[MAX_SW] = {};
    bool swLatched[MAX_SW] = {};
    uint32_t swChangedAt[MAX_SW] = {};
    bool armLockout = true; // ARM switch must be seen OFF once after boot

    Calibration cal = {};
    Calibration calBackup = {};
    bool calValid = false;

    State state = STATE_RUN;
    uint32_t beginMs = 0;
    uint32_t lastSampleUs = 0;
    uint32_t gestureSinceMs = 0;
    uint32_t calStartMs = 0;
    uint32_t stillSinceMs = 0;
    uint32_t ctrAccum[MAX_ADC] = {};
    uint32_t ctrSamples = 0;
    uint16_t stillRef[MAX_ADC] = {};
};
