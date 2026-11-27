#include "targets.h"

#if defined(PLATFORM_ESP32) && defined(TARGET_TX)

#include "AnalogHandset.h"
#include "OTA.h"
#include "crsf_protocol.h"
#include "device.h"
#include "logging.h"

#include <nvs.h>

static constexpr uint32_t CAL_MAGIC = 0xA7A10002;
static constexpr char NVS_NAMESPACE[] = "ELRS_AHS";
static constexpr char NVS_KEY[] = "cal";

static constexpr uint16_t ADC_FULL = 4095;
static constexpr uint16_t EXTREME_LO = ADC_FULL / 10;          // < 10% counts as "at the end stop"
static constexpr uint16_t EXTREME_HI = ADC_FULL - ADC_FULL / 10; // > 90%
static constexpr uint32_t GESTURE_WINDOW_MS = 5000;  // gesture only accepted shortly after power-up
static constexpr uint32_t GESTURE_HOLD_MS = 1000;
static constexpr uint32_t CAL_STILL_MS = 2000;       // sticks centred & still this long to finish calibration
static constexpr uint32_t CAL_TIMEOUT_MS = 60000;    // give up (keep old calibration) after this
static constexpr uint16_t CAL_MIN_SPAN = ADC_FULL / 2; // each axis must travel at least this much
static constexpr uint16_t CAL_STILL_TOL = 60;        // ADC counts of jitter allowed while "still"
static constexpr uint16_t DEADBAND_PERMILLE = 15;    // centre deadband, 1.5% of half travel
static constexpr uint16_t ENDBAND_PERMILLE = 10;     // end stop band, so 100% is always reachable
static constexpr uint32_t SW_DEBOUNCE_MS = 30;  // also hides intermediate divider levels while a ladder switch flips

bool AnalogHandset::isConfigured()
{
    return hardware_i16_array(HARDWARE_handset_adc) != nullptr && hardware_int(HARDWARE_handset_adc_count) > 0;
}

void AnalogHandset::Begin()
{
    const int16_t *adc = hardware_i16_array(HARDWARE_handset_adc);
    const int16_t *sw = hardware_i16_array(HARDWARE_handset_sw);
    numAdc = adc ? std::min<int>(hardware_int(HARDWARE_handset_adc_count), MAX_ADC) : 0;
    const int16_t *ladder = hardware_i16_array(HARDWARE_handset_sw_ladder);
    numDigitalSw = sw ? std::min<int>(hardware_int(HARDWARE_handset_sw_count), MAX_SW) : 0;
    numLadder = ladder ? std::min<int>(hardware_int(HARDWARE_handset_sw_ladder_count), (MAX_SW - numDigitalSw) / 2) : 0;
    numSw = numDigitalSw + 2 * numLadder;
    const int16_t *mv = hardware_i16_array(HARDWARE_handset_sw_ladder_mv);
    if (mv && hardware_int(HARDWARE_handset_sw_ladder_mv_count) >= 3)
    {
        for (unsigned i = 0; i < 3; i++)
            ladderMv[i] = mv[i];
    }

    // INT fields read as -1 when absent from the layout
    const int inv = hardware_int(HARDWARE_handset_adc_invert);
    const int lin = hardware_int(HARDWARE_handset_adc_linear);
    const int tog = hardware_int(HARDWARE_handset_sw_toggle);
    adcInvert = inv < 0 ? 0 : inv;
    adcLinear = lin < 0 ? (1 << 2) : lin;
    swToggle = tog < 0 ? 0 : tog;

    analogReadResolution(12);
    for (unsigned i = 0; i < numAdc; i++)
    {
        adcPin[i] = adc[i];
        pinMode(adcPin[i], INPUT);
        analogSetPinAttenuation(adcPin[i], ADC_11db);
        adcFilt[i] = (uint32_t)analogRead(adcPin[i]) << 4;
    }
    for (unsigned i = 0; i < numDigitalSw; i++)
    {
        swPin[i] = sw[i];
        pinMode(swPin[i], INPUT_PULLUP);
    }
    for (unsigned i = 0; i < numLadder; i++)
    {
        // No internal pull-up: the external 10k sets the divider levels
        ladderPin[i] = ladder[i];
        pinMode(ladderPin[i], INPUT);
        analogSetPinAttenuation(ladderPin[i], ADC_11db);
    }
    delay(2); // let the pull-ups settle
    const uint32_t now = millis();
    for (unsigned i = 0; i < numLadder; i++)
        ladderFilt[i] = analogReadMilliVolts(ladderPin[i]) << 4;
    bool active[MAX_SW];
    readSwitches(active);
    for (unsigned i = 0; i < numSw; i++)
    {
        swRaw[i] = swStable[i] = active[i];
        swChangedAt[i] = now;
        swLatched[i] = false;
    }
    // Safety: never boot armed. A maintained ARM switch must be switched off once first.
    armLockout = numSw > 0 && (swToggle & 1) == 0 && swStable[0];

    beginMs = now;
    calValid = loadCalibration();
    DBGLN("AnalogHandset: %u axes, %u switches, cal %s", numAdc, numSw, calValid ? "loaded" : "missing");
    if (!calValid)
    {
        setDefaultCalibration();
        startCalibration();
    }
    else
    {
        state = STATE_RUN;
    }
}

void AnalogHandset::End()
{
    setConnected(false);
}

void AnalogHandset::setConnected(bool conn)
{
    if (conn && !controllerConnected)
    {
        controllerConnected = true;
        if (connected) connected();
    }
    else if (!conn && controllerConnected)
    {
        controllerConnected = false;
        if (isArmed)
        {
            isArmed = false;
            devicesTriggerEvent(EVENT_ARM_FLAG_CHANGED);
        }
        if (disconnected) disconnected();
    }
}

void AnalogHandset::readInputs(uint32_t now)
{
    for (unsigned i = 0; i < numAdc; i++)
    {
        // IIR low-pass (alpha 1/4), stored as raw << 4
        const uint32_t raw = analogRead(adcPin[i]);
        adcFilt[i] = adcFilt[i] - (adcFilt[i] >> 2) + (raw << 2);
    }

    for (unsigned i = 0; i < numLadder; i++)
    {
        const uint32_t mv = analogReadMilliVolts(ladderPin[i]);
        ladderFilt[i] = ladderFilt[i] - (ladderFilt[i] >> 2) + (mv << 2);
    }

    bool active[MAX_SW];
    readSwitches(active);
    for (unsigned i = 0; i < numSw; i++)
    {
        if (active[i] != swRaw[i])
        {
            swRaw[i] = active[i];
            swChangedAt[i] = now;
        }
        else if (active[i] != swStable[i] && now - swChangedAt[i] >= SW_DEBOUNCE_MS)
        {
            swStable[i] = active[i];
            if (active[i] && (swToggle & (1 << i)))
                swLatched[i] = !swLatched[i];
        }
    }

    if (armLockout && !swStable[0])
    {
        DBGLN("AnalogHandset: ARM switch off, arming allowed");
        armLockout = false;
    }
}

void AnalogHandset::readSwitches(bool active[]) const
{
    unsigned n = 0;
    for (unsigned i = 0; i < numDigitalSw; i++)
        active[n++] = digitalRead(swPin[i]) == LOW;
    for (unsigned i = 0; i < numLadder; i++)
    {
        // 10k pull-up, A = 6k8 to GND, B = 12k to GND
        // none ~3300mV (ADC saturates ~3100), B ~1800mV, A ~1335mV, A+B ~1000mV
        const uint32_t mv = ladderFilt[i] >> 4;
        const bool a = mv < ladderMv[1];
        const bool b = a ? mv < ladderMv[2] : mv < ladderMv[0];
        active[n++] = a;
        active[n++] = b;
    }
}

uint16_t AnalogHandset::mapAxis(unsigned idx) const
{
    int32_t raw = adcFilt[idx] >> 4;
    const int32_t lo = cal.min[idx];
    const int32_t hi = cal.max[idx];
    const int32_t span = hi - lo;
    int32_t out;

    if (span <= 0)
        return CRSF_CHANNEL_VALUE_MID;

    if (adcLinear & (1 << idx))
    {
        const int32_t band = span * ENDBAND_PERMILLE / 1000;
        const int32_t l = lo + band;
        const int32_t h = hi - band;
        raw = constrain(raw, l, h);
        out = CRSF_CHANNEL_VALUE_STD_MIN + (raw - l) * (CRSF_CHANNEL_VALUE_STD_MAX - CRSF_CHANNEL_VALUE_STD_MIN) / (h - l);
    }
    else
    {
        const int32_t ctr = cal.ctr[idx];
        const int32_t d = raw - ctr;
        // Half travel on the side the stick is on, less the end band
        int32_t half = d >= 0 ? hi - ctr : ctr - lo;
        half -= half * ENDBAND_PERMILLE / 1000;
        const int32_t db = half * DEADBAND_PERMILLE / 1000;
        int32_t mag = std::abs(d) - db;
        if (half - db <= 0 || mag <= 0)
        {
            out = CRSF_CHANNEL_VALUE_MID;
        }
        else
        {
            mag = std::min(mag, half - db);
            const int32_t range = d >= 0 ? CRSF_CHANNEL_VALUE_STD_MAX - CRSF_CHANNEL_VALUE_MID
                                         : CRSF_CHANNEL_VALUE_MID - CRSF_CHANNEL_VALUE_STD_MIN;
            const int32_t delta = mag * range / (half - db);
            out = d >= 0 ? CRSF_CHANNEL_VALUE_MID + delta : CRSF_CHANNEL_VALUE_MID - delta;
        }
    }

    if (adcInvert & (1 << idx))
        out = CRSF_CHANNEL_VALUE_STD_MIN + CRSF_CHANNEL_VALUE_STD_MAX - out;
    return constrain(out, CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MAX);
}

void AnalogHandset::sendChannels()
{
    uint32_t ch[CRSF_NUM_CHANNELS];
    for (auto &c : ch)
        c = CRSF_CHANNEL_VALUE_MID;
    ch[4] = CRSF_CHANNEL_VALUE_STD_MIN; // AUX1/ARM defaults to disarmed

    // CH1..CH4: gimbals, then switches (CH5 = ARM), then any extra analog inputs
    unsigned n = 0;
    for (unsigned i = 0; i < numAdc && i < 4; i++)
        ch[n++] = mapAxis(i);
    if (n < 4)
        n = 4;
    for (unsigned i = 0; i < numSw && n < CRSF_NUM_CHANNELS; i++, n++)
    {
        bool on = (swToggle & (1 << i)) ? swLatched[i] : swStable[i];
        if (i == 0 && armLockout)
            on = false;
        ch[n] = on ? CRSF_CHANNEL_VALUE_STD_MAX : CRSF_CHANNEL_VALUE_STD_MIN;
    }
    for (unsigned i = 4; i < numAdc && n < CRSF_NUM_CHANNELS; i++)
        ch[n++] = mapAxis(i);

    PerformChannelOverrides(ch, CRSF_NUM_CHANNELS);

    const bool armCmd = CRSF_to_BIT(ch[4]);
    if (isArmed != armCmd)
    {
        isArmed = armCmd;
        devicesTriggerEvent(EVENT_ARM_FLAG_CHANGED);
    }

    RCDataReceived(ch, CRSF_NUM_CHANNELS);
}

bool AnalogHandset::cornerGesture() const
{
    if (numAdc < 4)
        return false;
    for (unsigned i = 0; i < 4; i++)
    {
        const uint16_t raw = adcFilt[i] >> 4;
        if (raw > EXTREME_LO && raw < EXTREME_HI)
            return false;
    }
    return true;
}

void AnalogHandset::startCalibration()
{
    DBGLN("AnalogHandset: calibration started");
    calBackup = cal;
    state = STATE_CAL_RELEASE;
    calStartMs = millis();
    // Stop transmitting while calibrating, the receiver will go to failsafe
    setConnected(false);
}

void AnalogHandset::processCalibration(uint32_t now)
{
    if (state == STATE_CAL_RELEASE)
    {
        // Wait for the sticks to leave the corners so the gesture itself doesn't count as "centred"
        if (!cornerGesture())
        {
            for (unsigned i = 0; i < numAdc; i++)
            {
                const uint16_t raw = adcFilt[i] >> 4;
                cal.min[i] = raw;
                cal.max[i] = raw;
            }
            stillSinceMs = 0;
            state = STATE_CAL_RANGE;
        }
        return;
    }

    // STATE_CAL_RANGE: record extremes
    bool rangeOk = true;
    bool centred = true;
    for (unsigned i = 0; i < numAdc; i++)
    {
        const uint16_t raw = adcFilt[i] >> 4;
        cal.min[i] = std::min(cal.min[i], raw);
        cal.max[i] = std::max(cal.max[i], raw);
        const uint16_t span = cal.max[i] - cal.min[i];
        if (span < CAL_MIN_SPAN)
            rangeOk = false;
        // Self centring axes must rest in the middle third of their travel
        if (!(adcLinear & (1 << i)) && (raw < cal.min[i] + span / 3 || raw > cal.max[i] - span / 3))
            centred = false;
    }

    if (rangeOk && centred)
    {
        bool still = stillSinceMs != 0;
        for (unsigned i = 0; i < numAdc && still; i++)
            if (std::abs((int)(adcFilt[i] >> 4) - (int)stillRef[i]) > CAL_STILL_TOL)
                still = false;

        if (!still)
        {
            // (re)start the "sticks at rest" window
            stillSinceMs = now;
            ctrSamples = 0;
            for (unsigned i = 0; i < numAdc; i++)
            {
                stillRef[i] = adcFilt[i] >> 4;
                ctrAccum[i] = 0;
            }
        }
        for (unsigned i = 0; i < numAdc; i++)
            ctrAccum[i] += adcFilt[i] >> 4;
        ctrSamples++;

        if (now - stillSinceMs >= CAL_STILL_MS)
        {
            for (unsigned i = 0; i < numAdc; i++)
                cal.ctr[i] = ctrAccum[i] / ctrSamples;
            cal.count = numAdc;
            cal.magic = CAL_MAGIC;
            saveCalibration();
            calValid = true;
            state = STATE_RUN;
            DBGLN("AnalogHandset: calibration saved");
            return;
        }
    }
    else
    {
        stillSinceMs = 0;
    }

    if (calValid && now - calStartMs > CAL_TIMEOUT_MS)
    {
        DBGLN("AnalogHandset: calibration timed out, keeping previous values");
        cal = calBackup;
        state = STATE_RUN;
    }
}

void AnalogHandset::handleInput()
{
    const uint32_t nowUs = micros();
    const uint32_t interval = constrain(RequestedRCpacketInterval, 1000, 4000);
    if (nowUs - lastSampleUs < interval)
        return;
    lastSampleUs = nowUs;

    const uint32_t now = millis();
    readInputs(now);

    if (state != STATE_RUN)
    {
        processCalibration(now);
        return;
    }

    // Calibration gesture: all 4 gimbal axes at an end stop for 1s shortly after power up, while disarmed
    if (now - beginMs < GESTURE_WINDOW_MS && !isArmed && cornerGesture())
    {
        if (gestureSinceMs == 0)
            gestureSinceMs = now;
        else if (now - gestureSinceMs >= GESTURE_HOLD_MS)
        {
            gestureSinceMs = 0;
            startCalibration();
            return;
        }
    }
    else
    {
        gestureSinceMs = 0;
    }

    setConnected(true);
    sendChannels();
}

void AnalogHandset::setDefaultCalibration()
{
    cal.magic = 0;
    cal.count = numAdc;
    for (unsigned i = 0; i < MAX_ADC; i++)
    {
        cal.min[i] = 200;
        cal.ctr[i] = ADC_FULL / 2;
        cal.max[i] = ADC_FULL - 200;
    }
}

bool AnalogHandset::loadCalibration()
{
    nvs_handle handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK)
        return false;
    Calibration tmp;
    size_t len = sizeof(tmp);
    const esp_err_t err = nvs_get_blob(handle, NVS_KEY, &tmp, &len);
    nvs_close(handle);
    if (err != ESP_OK || len != sizeof(tmp) || tmp.magic != CAL_MAGIC || tmp.count != numAdc)
        return false;
    cal = tmp;
    return true;
}

void AnalogHandset::saveCalibration()
{
    nvs_handle handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK)
        return;
    nvs_set_blob(handle, NVS_KEY, &cal, sizeof(cal));
    nvs_commit(handle);
    nvs_close(handle);
}

#endif
