// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2022-2026 Thomas Basler and others
 */
#include "HoymilesRadio_NRF.h"
#include "Hoymiles.h"
#include "HoymilesUtils.h"
#include "commands/RequestFrameCommand.h"
#include <Every.h>
#include <FunctionalInterrupt.h>
#include <esp_log.h>
#include <esp_timer.h>

#undef TAG
static const char* TAG = "hoymiles";

static constexpr uint32_t TIME_SLOT = 2596;           // slot time in microseconds
static constexpr uint32_t TIME_SLOTS_PER_CHANNEL = 2; // number of slots per channel
static constexpr uint32_t CHANNEL_SLOT = TIME_SLOTS_PER_CHANNEL * TIME_SLOT; // channel time in microseconds

// technical background why I think we can use 2 seconds for sync lifetime
// if we assume +/- 100ppm clock tolerance on inverter and DTU
// in worst case scenario we have 200ppm between both clocks
// on 2 seconds the maximum failure would be 400us, about 20% of the TIME_SLOT
static constexpr uint32_t SYNC_LIFETIME_MAX = 2 * 1000 * 1000; // maximum sync time in microseconds

// the other methods listen on the five channels in turn for this time each, independent of what was sent
static constexpr uint32_t OTHER_RX_HOP = 4000;
// as upstream; a higher priority (15) made no measurable difference on a single core C3
static constexpr UBaseType_t RADIO_TASK_PRIORITY = 4;

HoymilesRadio_NRF* HoymilesRadio_NRF::_waitTimerInstance = nullptr;
HoymilesRadio_NRF* HoymilesRadio_NRF::_loopTimerInstance = nullptr;

// An inverter without any answer for this long is polled with the configured interval again (night).
static constexpr int64_t PRED_SILENT_US = 10 * 60 * 1000000LL;
static constexpr int64_t LOG_CLOCK_US = 5 * 60 * 1000000LL; // time between two lines with the learned slot length

// A HM300 starts its answer 11 to 18 ms after the request, on the channel its hopping has reached then: two channels above the request up
// to about 14.3 ms after the END of the request, mostly three above afterwards (measured on the air; the border is not sharp). The receiver
// follows this to catch the first copy. The times here count from the START of the request, which takes about 1.3 ms until it is sent.
static constexpr int64_t ANSWER_STEP_US = 15600;
static constexpr int64_t ANSWER_LISTEN_US = 22000;

// Staggered search: single transmissions on one channel, each two inverter cycles plus a part of a cycle after the previous one, so
// that they try all positions within the cycle; stop with the first answer. The inverter does not acknowledge, but the answer comes before
// the next transmission, so it is known which one was heard.
static constexpr int SEARCH_STEPS = 9; // 25.9 ms / 9 = 2.9 ms between the positions
// The last resend of a request is always the split burst: it hardly depends on the timing the search assumes (measured on a HM300 only).
// An inverter that has not answered for SEARCH_QUIET_US is probably off: SEARCH_TRIES searches, the split burst, then a pause.
static constexpr int SEARCH_TRIES = 3;
static constexpr int64_t SEARCH_QUIET_US = 2 * 60 * 1000000LL;
static constexpr int64_t SEARCH_PAUSE_US = 60 * 1000000LL;

void HoymilesRadio_NRF::init(SPIClass* initialisedSpiBus, const uint8_t pinCE, const uint8_t pinIRQ)
{
    _dtuSerial.u64 = 0;

    _spiPtr.reset(initialisedSpiBus);
    _radio.reset(new RF24(pinCE, initialisedSpiBus->pinSS()));

    _radio->begin(_spiPtr.get());
    _radio->setDataRate(RF24_250KBPS);
    _radio->enableDynamicPayloads();
    _radio->setCRCLength(RF24_CRC_16);
    _radio->setAddressWidth(5);
    _radio->setRetries(0, 0);
    _radio->setAutoAck(true);
    _radio->setStatusFlags(RF24_RX_DR); // enable only receiving interrupts
    if (!_radio->isChipConnected()) {
        ESP_LOGE(TAG, "NRF: Connection error!!");
        return;
    }
    ESP_LOGI(TAG, "NRF: Connection successful");

    _waitTimerSemaphore = xSemaphoreCreateBinary();
    _waitTimer = timerBegin(1, 80, true);
    if (_waitTimer != nullptr && _waitTimerSemaphore != nullptr) {
        _waitTimerInstance = this;
        timerAttachInterrupt(_waitTimer, &HoymilesRadio_NRF::waitTimerIsr, true);
        timerAlarmWrite(_waitTimer, 1, false);
        timerAlarmDisable(_waitTimer);
    } else {
        if (_waitTimer != nullptr) {
            timerEnd(_waitTimer);
            _waitTimer = nullptr;
        }
        if (_waitTimerSemaphore != nullptr) {
            vSemaphoreDelete(_waitTimerSemaphore);
            _waitTimerSemaphore = nullptr;
        }
        ESP_LOGW(TAG, "NRF: Hardware wait timer unavailable; using software waits");
    }

    attachInterrupt(digitalPinToInterrupt(pinIRQ), std::bind(&HoymilesRadio_NRF::handleIntr, this), FALLING);

    openReadingPipe();
    _radio->startListening();
    _isInitialized = true;
}

void HoymilesRadio_NRF::loop()
{
    if (!_isInitialized) {
        return;
    }

    if (!_timerLoopAttempted) {
        _timerLoopAttempted = true;
        if (startTimerLoop()) {
            return;
        }
    }

    if (_loopTaskHandle != nullptr && xTaskGetCurrentTaskHandle() != _loopTaskHandle) {
        return;
    }

    loopInternal();
}

bool HoymilesRadio_NRF::startTimerLoop()
{
    _loopTimer = timerBegin(0, 80, true);
    if (_loopTimer == nullptr) {
        ESP_LOGE(TAG, "NRF: Could not create radio loop timer; using scheduler loop");
        return false;
    }

    if (xTaskCreatePinnedToCore(loopTask, "nrfLoop", 6144, this,
            RADIO_TASK_PRIORITY, &_loopTaskHandle, ARDUINO_RUNNING_CORE)
        != pdPASS) {
        timerEnd(_loopTimer);
        _loopTimer = nullptr;
        ESP_LOGE(TAG, "NRF: Could not create radio loop task; using scheduler loop");
        return false;
    }

    _loopTimerInstance = this;
    timerAttachInterrupt(_loopTimer, &HoymilesRadio_NRF::loopTimerIsr, true);
    timerAlarmWrite(_loopTimer, 100, true);
    timerAlarmEnable(_loopTimer);
    return true;
}

void ARDUINO_ISR_ATTR HoymilesRadio_NRF::loopTimerIsr()
{
    HoymilesRadio_NRF* instance = _loopTimerInstance;
    if (instance != nullptr && instance->_loopTaskHandle != nullptr) {
        BaseType_t taskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(instance->_loopTaskHandle, &taskWoken);
        if (taskWoken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

void HoymilesRadio_NRF::loopTask(void* parameter)
{
    HoymilesRadio_NRF* instance = static_cast<HoymilesRadio_NRF*>(parameter);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        instance->loop();
    }
}

void HoymilesRadio_NRF::loopInternal()
{

    quickRetry(); // both do nothing unless the predictive mode armed them
    splitSecondPart();

    // in predictive mode do not rely on the IRQ edge alone
    if (_packetReceived || (_txMode == TX_MODE_PREDICT && _radio->available())) {
        ESP_LOGV(TAG, "Interrupt received");
        _packetReceived = false;
        while (_radio->available()) {
            if (_rxBuffer.size() > FRAGMENT_BUFFER_SIZE) {
                ESP_LOGE(TAG, "NRF: Buffer full");
                _radio->flush_rx();
                continue;
            }

            fragment_t f;
            memset(f.fragment, 0xcc, MAX_RF_PAYLOAD_SIZE);
            f.len = std::min<uint8_t>(_radio->getDynamicPayloadSize(), MAX_RF_PAYLOAD_SIZE);
            f.channel = _radio->getChannel();
            f.rssi = _radio->testRPD() ? -30 : -80;
            _radio->read(f.fragment, f.len);
            _rxBuffer.push(f);

            // due to our often too late channel switching, we can improve performance by an additional receiver synchronizing.
            if (_packetMicros != 0) {

                // approximate time in microseconds for 250kbps, we have to add 5 bytes for the address and 2 bytes for the CRC, 36us for the preamble,
                // 130us for the standby and 20us for the interrupt handling.
                // and we add 250us to have the receiver ready before the transmitter starts sending the packet.
                uint32_t airTime = (7 + f.len) * 32 + 36 + 130 + 20 + 250;
                uint32_t newRefMicros = _packetMicros - airTime;
                ESP_LOGV(TAG, "Sync time shift: %.3f ms", (static_cast<float>(newRefMicros) - static_cast<float>(_refMicros)) / 1000.0f);
                _refMicros = newRefMicros;
                _inSync = true;
                _syncLifetime = _packetMicros;
                _packetMicros = 0;
            }
        }
    }

    // time slot statistics, we count how many times we are in the first, second or later half of the time slot
    uint32_t elapsedMicros = micros() - _refMicros;
    if (elapsedMicros >= CHANNEL_SLOT) {
        uint32_t lateMicros = elapsedMicros - CHANNEL_SLOT;
        if (lateMicros < TIME_SLOT / 2) {
            _inPercentCounter[0]++;
        } else if (lateMicros < TIME_SLOT) {
            _inPercentCounter[1]++;
        } else {
            _inPercentCounter[2]++;
        }
        uint32_t allCounter = _inPercentCounter[0] + _inPercentCounter[1] + _inPercentCounter[2];
        if (allCounter > 50000) {
            for (uint8_t i = 0; i < MAX_COUNTER; i++) { _inPercentCounter[i] /= 2; }
        }
    }

    switchRxCh(); // first check

    while (!_rxBuffer.empty()) {
        fragment_t f = _rxBuffer.front();
        if (checkFragmentCrc(f)) {
            std::shared_ptr<InverterAbstract> inv = Hoymiles.getInverterByFragment(f);

            if (nullptr != inv) {
                // Save packet in inverter rx buffer
                ESP_LOGD(TAG, "RX Channel: %" PRIu8 " --> %s | %" PRId8 " dBm",
                    f.channel, HoymilesUtils::dumpArray(f.fragment, f.len).c_str(), f.rssi);

                inv->addRxFragment(f.fragment, f.len, f.rssi);
                _splitOn = false; // the inverter has heard us: no second part of the split burst
                answerReceived(inv->serial());
                settlePending(true);
            } else {
                ESP_LOGE(TAG, "Inverter Not found!");
            }

        } else {
            ESP_LOGW(TAG, "Frame kaputt");
        }

        // Remove packet from buffer even it was corrupted
        _rxBuffer.pop();
    }

    handleReceivedPackage();

    switchRxCh(); // second check
}

void HoymilesRadio_NRF::setPALevel(const rf24_pa_dbm_e paLevel)
{
    if (!_isInitialized) {
        return;
    }
    _radio->setPALevel(paLevel);
}

void HoymilesRadio_NRF::setDtuSerial(const uint64_t serial)
{
    HoymilesRadio::setDtuSerial(serial);

    if (!_isInitialized) {
        return;
    }
    openReadingPipe();
}

bool HoymilesRadio_NRF::isConnected() const
{
    if (!_isInitialized) {
        return false;
    }
    return _radio->isChipConnected();
}

bool HoymilesRadio_NRF::isPVariant() const
{
    if (!_isInitialized) {
        return false;
    }
    return _radio->isPVariant();
}

void HoymilesRadio_NRF::openReadingPipe()
{
    const serial_u s = convertSerialToRadioId(_dtuSerial);
    _radio->openReadingPipe(1, s.b);
}

void HoymilesRadio_NRF::openWritingPipe(const serial_u serial)
{
    const serial_u s = convertSerialToRadioId(serial);
    _radio->stopListening(s.b);
}

void HoymilesRadio_NRF::waitForMicros(uint32_t waitMicros)
{
    if (waitMicros == 0) {
        return;
    }
    if (_waitTimer == nullptr || _waitTimerSemaphore == nullptr) {
        delayMicroseconds(waitMicros);
        return;
    }

    while (xSemaphoreTake(_waitTimerSemaphore, 0) == pdTRUE) { }
    timerWrite(_waitTimer, 0);
    timerAlarmWrite(_waitTimer, waitMicros, false);
    timerAlarmEnable(_waitTimer);
    xSemaphoreTake(_waitTimerSemaphore, portMAX_DELAY);
    timerAlarmDisable(_waitTimer);
}

void ARDUINO_ISR_ATTR HoymilesRadio_NRF::waitTimerIsr()
{
    HoymilesRadio_NRF* instance = _waitTimerInstance;
    if (instance != nullptr && instance->_waitTimerSemaphore != nullptr) {
        BaseType_t taskWoken = pdFALSE;
        xSemaphoreGiveFromISR(instance->_waitTimerSemaphore, &taskWoken);
        if (taskWoken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

void ARDUINO_ISR_ATTR HoymilesRadio_NRF::handleIntr()
{
    _packetReceived = true;
    if (_packetMicros == 0) { _packetMicros = micros(); }
}

uint8_t HoymilesRadio_NRF::getTxNxtChannel()
{
    uint32_t addCh = 1;         // default not in sync
    uint8_t chIdx = _txChIdx;   // default not in sync
    uint32_t nowMicros = micros();

    if (_inSync) {
        // we are in sync, we start transmitting at begin of the next Rx channel slot.
        addCh = (nowMicros - _refMicros) / CHANNEL_SLOT + 1;
        chIdx = _rxChIdx;
        _refMicros = _refMicros + addCh * CHANNEL_SLOT;

        uint32_t delayMicros = _refMicros - nowMicros;
        if (delayMicros < CHANNEL_SLOT) {
            waitForMicros(delayMicros); // wait for the next channel slot
        }
    } else {
        // we are not in sync, we do not have to wait for the next channel slot, we use the next Tx channel
        _refMicros = nowMicros;
    }

    _txChIdx = (chIdx + addCh) % MAX_CHANNELS;
    return _chLst[_txChIdx];
}

void HoymilesRadio_NRF::switchRxCh(bool const ignoreTime)
{
    // channel slot hopping should be kept as precise as possible, even if the function has not been called for
    // a longer period of time or if the function is called multiple times in the same channel slot.
    // only after transmitting a packet, the time is ignored (ignoreTime = true), because we want to switch back to receiving mode
    if (_txMode != TX_MODE_SLOTS) {
        if (_listenFrom != 0) {
            const int64_t since = esp_timer_get_time() - _listenFrom;
            if (since < ANSWER_LISTEN_US) {
                const uint8_t idx = answerChannel(_listenTxIdx, since);
                if (ignoreTime || idx != _rxChIdx) {
                    listenOn(idx);
                }
                return;
            }
            _listenFrom = 0;
        }
        if (ignoreTime || micros() - _lastHopMicros >= OTHER_RX_HOP) {
            _lastHopMicros = micros();
            _rxChIdx = (_rxChIdx + 1) % MAX_CHANNELS;
            _radio->stopListening();
            _radio->setChannel(_chLst[_rxChIdx]);
            _radio->startListening();
        }
        return;
    }

    uint32_t diffMicros = micros() - _refMicros;

    if ((diffMicros > CHANNEL_SLOT) || ignoreTime) {
        uint32_t addCh = diffMicros / CHANNEL_SLOT;
        _refMicros = _refMicros + addCh * CHANNEL_SLOT;
        _rxChIdx = (_rxChIdx + addCh) % MAX_CHANNELS;

        _radio->stopListening();
        _radio->setChannel(_chLst[_rxChIdx]);
        _radio->startListening();
    }
}

// ---- 16-fold burst and predictive request ---------------------------------------------------------------------------------
// Used instead of the time slot method of sendEsbPacket() when selected in the DTU settings.

void HoymilesRadio_NRF::setTxMode(const uint8_t mode)
{
    // called from other tasks: only remember the wish, the radio task applies it before the next transmission
    _txModeWanted = mode;
    if (mode == TX_MODE_PREDICT && _wantedInterval == 0 && esp_timer_get_time() < PRED_SILENT_US) {
        _wantedInterval = PLAN_INTERVAL_S[0]; // learn right after the start, not only after the first configured interval
    }
}

void HoymilesRadio_NRF::applyTxMode()
{
    const uint8_t mode = _txModeWanted;
    if (mode == _txMode) {
        return;
    }
    _txMode = mode;
    _pend = nullptr;
    _grid.clear();
    _wantedInterval = mode == TX_MODE_PREDICT ? PLAN_INTERVAL_S[0] : 0;
    _inSync = false;
    ESP_LOGI(TAG, "NRF transmit method: %s",
        mode == TX_MODE_PREDICT ? "predictive" : (mode == TX_MODE_BURST ? "16-fold burst" : "time slots"));
}

uint8_t HoymilesRadio_NRF::getBurstChannel()
{
    _txChIdx = (_txChIdx + 1) % MAX_CHANNELS;
    return _chLst[_txChIdx];
}

uint8_t HoymilesRadio_NRF::answerChannel(const uint8_t txIdx, const int64_t sinceUs) const
{
    return (txIdx + (sinceUs < ANSWER_STEP_US ? 2 : 3)) % MAX_CHANNELS;
}

void HoymilesRadio_NRF::listenOn(const uint8_t idx)
{
    _rxChIdx = idx;
    _lastHopMicros = micros();
    _radio->stopListening();
    _radio->setChannel(_chLst[idx]);
    _radio->startListening();
}

void HoymilesRadio_NRF::resumeReceive()
{
    openReadingPipe();
    switchRxCh(true);
}

// sleep with the hardware timer, spin for the last part
void HoymilesRadio_NRF::waitUntil(const int64_t at)
{
    const int64_t sleep = at - esp_timer_get_time() - 200;
    if (sleep > 0) {
        waitForMicros(sleep);
    }
    while (esp_timer_get_time() < at) { }
}

void HoymilesRadio_NRF::sendOtherMethod(CommandAbstract& cmd)
{
    cmd.incrementSendCount();
    cmd.setRouterAddress(DtuSerial().u64);

    serial_u s;
    s.u64 = cmd.getTargetAddress();
    openWritingPipe(s); // also leaves the receive mode
    _listenFrom = 0;

    if (_txMode == TX_MODE_PREDICT) {
        sendPredictive(cmd);
    } else {
        _radio->setChannel(getBurstChannel());
        _radio->setRetries(3, 15);
        ESP_LOGD(TAG, "TX %s Channel: %" PRIu8 " --> %s",
            cmd.getCommandName().c_str(), _radio->getChannel(), cmd.dumpDataPayload().c_str());
        _radio->write(cmd.getDataPayload(), cmd.getDataSize());
    }

    _radio->setRetries(0, 0);
    resumeReceive();
    _busyFlag = true;
    _rxTimeout.set(cmd.getTimeout());
}

// ---- predictive request ----------------------------------------------------------------------------------------------------
// An HM inverter listens on one of the 5 channels at a time and steps to the next one every ~5.19 ms. It does not acknowledge in hardware,
// so the only evidence that a transmission was heard is its answer. Once the phase of that grid is known, a request usually needs a single
// transmission at the right time. Switched on in the DTU settings; off = the previous behaviour (16 transmissions on one channel).

static constexpr double PRED_SLOT_MS = 5.18811; // slot length of the listening grid (measured on a HM300), refined while tracking
static constexpr double PRED_DITHER_MS = 1.0; // send alternately early and late, this keeps the phase
static constexpr double PRED_LEAD_MS = 3.0; // setup time before a predicted transmission
static constexpr int PRED_MAX_MISS = 6; // unanswered requests in a row until the grid counts as lost
static constexpr double PRED_RETRY_MS = 55.0; // no answer after this time: send again (the answer usually starts within 50 ms)
static constexpr int PRED_RETRIES = 2; // quick retries of a data request
static constexpr int PRED_FRAGMENT_TRIES = 3; // predicted re-requests of missing fragments per data request
static constexpr int PRED_FRAGMENT_RETRIES = 1; // quick retries of one re-request (its receive period is short)

// split burst, used while the grid is unknown and when the predicted transmissions stay unanswered
static constexpr uint8_t SPLIT_FIRST_RETRIES = 6; // 7 transmissions, about 15 ms: over before the earliest answer
static constexpr uint8_t SPLIT_SECOND_RETRIES = 3; // 4 more transmissions, only without an answer
// the second part starts two inverter cycles later, shifted to the part of the cycle the first one did not cover
static constexpr int64_t SPLIT_SECOND_DELAY_US = 2 * 25940 + 16500;

static inline double nowMs() { return esp_timer_get_time() / 1000.0; }

HoymilesRadio_NRF::GridTrack& HoymilesRadio_NRF::gridFor(const uint64_t target)
{
    GridTrack& g = _grid[target];
    if (!g.init) {
        tr_init(g.tr, PRED_SLOT_MS, PRED_MAX_MISS);
        g.init = true;
    }
    return g;
}

// The pending predicted transmission is settled by the answer (loop) or by the next transmission (no answer).
void HoymilesRadio_NRF::settlePending(const bool answered)
{
    if (_pend == nullptr) {
        return;
    }
    GridTrack& g = *_pend;
    _pend = nullptr;

    // refinement after the search: single transmissions at -4..+4 ms, the middle of the answered ones is the phase error
    if (g.pSweep >= 0) {
        g.sweepHit[g.pSweep] = answered;
        if (g.sweep == g.pSweep && ++g.sweep >= SWEEP_STEPS) {
            int lo = SWEEP_STEPS, hi = -1;
            for (int k = 0; k < SWEEP_STEPS; k++) {
                if (g.sweepHit[k]) {
                    lo = std::min(lo, k);
                    hi = std::max(hi, k);
                }
            }
            if (hi < 0) {
                ESP_LOGI(TAG, "Grid not confirmed, searching again");
                tr_search(g.tr);
            } else {
                const double correction = (lo + hi) / 2.0 - SWEEP_STEPS / 2;
                tr_shift(g.tr, g.pT / 1000.0, correction);
                g.tr.miss = 0;
                ESP_LOGD(TAG, "Grid phase corrected by %+.1f ms", correction);
            }
            g.sweep = -1;
        }
        return;
    }

    // Only the first transmission of a data request may count as a miss: retries and re-requests of one difficult request would otherwise
    // reach the limit on their own. Their answers still feed the early/late loop.
    if (!answered && !g.pFirst) {
        return;
    }
    tr_result(g.tr, g.pT / 1000.0, g.pE, answered);
    if (g.tr.state == TR_LOST) {
        ESP_LOGI(TAG, "Grid lost, searching again");
        g.lost++;
        plan_reset(g.plan);
        tr_search(g.tr);
    }
}

// One transmission at the predicted slot centre: alternately a little early or late, at a fixed offset during the refinement, or at
// the offset given for a quick retry.
void HoymilesRadio_NRF::sendPredicted(const uint8_t* data, const uint8_t len, GridTrack& g, const bool first, const double* retryOffset)
{
    double slot = 0;
    if (g.sweep < 0 && fit_slot(g.fit, PRED_SLOT_MS, slot)) {
        tr_set_slot(g.tr, nowMs(), slot);
    }

    int c = 0;
    const double centre = tr_next(g.tr, nowMs(), PRED_LEAD_MS, c);
    if (g.sweep < 0 && first && centre >= g.fitFromMs) {
        fit_add(g.fit, centre, g.tr.d);
    }

    double e;
    if (g.sweep >= 0) {
        e = g.sweep - SWEEP_STEPS / 2;
    } else if (retryOffset != nullptr) {
        e = *retryOffset;
    } else {
        e = (g.dither++ & 1) ? PRED_DITHER_MS : -PRED_DITHER_MS;
    }

    _radio->setRetries(0, 0);
    _radio->setChannel(_chLst[c]);
    _radio->clearStatusFlags(RF24_TX_DS | RF24_TX_DF);
    _radio->startFastWrite(data, len, false, false);
    const int64_t at = static_cast<int64_t>((centre + e) * 1000.0);
    waitUntil(at);
    const int64_t start = esp_timer_get_time();
    _radio->ce(true);
    _radio->txStandBy(); // without a timeout: with one it restarts the transmission until the time is up, the inverter never acknowledges
    _radio->clearStatusFlags(RF24_IRQ_ALL); // like write(): a stale flag would keep the IRQ pin low and hide the next answer

    g.pFirst = first;
    g.pT = start;
    g.pE = e;
    g.pCh = c;
    g.pSweep = g.sweep;
    _pend = &g;
    _listenFrom = start;
    _listenTxIdx = c;
    _statTransmissions++;
    ESP_LOGD(TAG, "TX predicted, channel index %d, offset %+.1f ms", c, e);
}

// remember a predicted transmission for the quick retry (the payload is copied, the command may change until the retry is due)
void HoymilesRadio_NRF::armRetry(CommandAbstract& cmd, const GridTrack& g, const int maxRetries)
{
    if (g.pSweep >= 0 || cmd.getDataSize() > MAX_RF_PAYLOAD_SIZE) { // no retries during the refinement (its result is per request)
        return;
    }
    memcpy(_retryData, cmd.getDataPayload(), cmd.getDataSize());
    _retryLen = cmd.getDataSize();
    _retryTarget = cmd.getTargetAddress();
    _retryN = 0;
    _retryMax = maxRetries;
    _retryOffset = g.pE;
    _retryAt = nowMs() + PRED_RETRY_MS;
    _retryOn = true;
}

// A predicted transmission without an answer is sent again in the next slot: first with the same offset (was it just garbled?), then with
// the opposite one (has the grid moved?). Afterwards the resend after the receive timeout takes over (split burst).
void HoymilesRadio_NRF::quickRetry()
{
    if (!_retryOn) {
        return;
    }
    if (_pend == nullptr) { // answered
        _retryOn = false;
        return;
    }
    if (nowMs() < _retryAt) {
        return;
    }
    if (_retryN >= _retryMax) {
        _retryOn = false;
        return;
    }
    GridTrack& g = *_pend;
    settlePending(false);
    if (g.tr.state != TR_TRACK) {
        _retryOn = false;
        return;
    }
    const double e = (_retryN == 0) ? _retryOffset : -_retryOffset;

    serial_u s;
    s.u64 = _retryTarget;
    openWritingPipe(s);
    sendPredicted(_retryData, _retryLen, g, false, &e);
    resumeReceive();
    if (_fragmentTries == 0 && _retryN > 0) { // the second retry uses the opposite offset
        g.reqRetried = true;
    }

    _retryN++;
    _retryAt = nowMs() + PRED_RETRY_MS;
}

// First part of the split burst, see splitSecondPart(). The pause between the transmissions keeps the frame spacing at about 2.3 ms for long
// and short payloads, well below the width of the inverter's catch range (about 3.5 ms, measured).
void HoymilesRadio_NRF::sendSplit(CommandAbstract& cmd)
{
    const uint8_t len = cmd.getDataSize();
    const uint8_t channel = getBurstChannel();
    const uint8_t delay = len > 16 ? 3 : 5; // ARD in steps of 250 us
    _radio->setChannel(channel);
    _radio->setRetries(delay, SPLIT_FIRST_RETRIES);
    const int64_t start = esp_timer_get_time();
    _radio->write(cmd.getDataPayload(), len);
    _statTransmissions += SPLIT_FIRST_RETRIES + 1;

    if (len <= MAX_RF_PAYLOAD_SIZE) {
        memcpy(_splitData, cmd.getDataPayload(), len);
        _splitLen = len;
        _splitCh = channel;
        _splitDelay = delay;
        _splitTarget = cmd.getTargetAddress();
        _splitTimeout = cmd.getTimeout();
        _splitAt = start + SPLIT_SECOND_DELAY_US;
        _splitOn = true;
    }
}

void HoymilesRadio_NRF::splitSecondPart()
{
    if (!_splitOn || esp_timer_get_time() < _splitAt - 2000) {
        return;
    }
    _splitOn = false;
    serial_u s;
    s.u64 = _splitTarget;
    openWritingPipe(s);
    _radio->setChannel(_splitCh);
    _radio->setRetries(_splitDelay, SPLIT_SECOND_RETRIES);
    waitUntil(_splitAt);
    _radio->write(_splitData, _splitLen);
    _statTransmissions += SPLIT_SECOND_RETRIES + 1;
    _radio->setRetries(0, 0);
    resumeReceive();
    _rxTimeout.set(_splitTimeout); // the receive period counts from the second part
    ESP_LOGD(TAG, "Split burst: second part sent");
}

// see SEARCH_STEPS
void HoymilesRadio_NRF::sendSearch(CommandAbstract& cmd, GridTrack& g)
{
    _txChIdx = (_txChIdx + 1) % MAX_CHANNELS;
    const uint8_t idx = _txChIdx;
    const double cycle = MAX_CHANNELS * g.tr.d; // ms
    const int64_t spacing = static_cast<int64_t>((2 * cycle + cycle / SEARCH_STEPS) * 1000.0);
    serial_u target;
    target.u64 = cmd.getTargetAddress();

    int64_t at = esp_timer_get_time() + 3000;
    int64_t start = 0, rx = 0;
    int sent = 0;
    while (sent < SEARCH_STEPS && rx == 0) {
        if (sent > 0) {
            openWritingPipe(target); // also leaves the receive mode
        }
        _radio->setRetries(0, 0);
        _radio->setChannel(_chLst[idx]);
        _radio->clearStatusFlags(RF24_TX_DS | RF24_TX_DF);
        _radio->startFastWrite(cmd.getDataPayload(), cmd.getDataSize(), false, false);
        waitUntil(at);
        start = esp_timer_get_time();
        _radio->ce(true);
        _radio->txStandBy();
        _radio->clearStatusFlags(RF24_IRQ_ALL);
        sent++;
        _statTransmissions++;

        openReadingPipe();
        listenOn(answerChannel(idx, 0));
        at += spacing;
        const int64_t until = sent < SEARCH_STEPS ? at - 2500 : start + ANSWER_LISTEN_US + 8000;
        while (esp_timer_get_time() < until) {
            if (_radio->available()) {
                rx = esp_timer_get_time();
                break;
            }
            const uint8_t listen = answerChannel(idx, esp_timer_get_time() - start);
            if (listen != _rxChIdx) {
                listenOn(listen);
            }
            delayMicroseconds(100);
        }
    }

    if (rx != 0) {
        g.searchFails = 0;
        tr_lock(g.tr, idx, start / 1000.0, 0);
        g.sweep = -1;
        fit_reset(g.fit);
        g.fitFromMs = nowMs() + FIT_SETTLE_MS;
        plan_reset(g.plan);
        ESP_LOGI(TAG, "Grid found on channel index %u by transmission %d of the search, answer after %.1f ms", idx, sent, (rx - start) / 1000.0);
    } else {
        ESP_LOGD(TAG, "Grid search without answer, channel index %u", idx);
        g.searchFails++;
    }
}

// The learned slot length together with the temperature of the inverter, to see how its clock depends on it
void HoymilesRadio_NRF::logClock(const uint64_t target, const GridTrack& g)
{
    float temperature = 0;
    int age = -1; // s since the temperature was received, -1 = never
    const auto inv = Hoymiles.getInverterBySerial(target);
    if (inv != nullptr && inv->Statistics()->getLastUpdate() > 0) {
        temperature = inv->Statistics()->getChannelFieldValue(TYPE_INV, CH0, FLD_T);
        age = (millis() - inv->Statistics()->getLastUpdate()) / 1000;
    }
    ESP_LOGI(TAG, "NRF clock: slot %.6f ms (%+.1f ppm), inverter %.1f C (%d s old), %s, grid lost %" PRIu32 " times, fit %.0f s, interval %" PRIu32 " s",
        g.tr.d, (g.tr.d / PRED_SLOT_MS - 1) * 1e6, temperature, age,
        g.tr.state != TR_TRACK ? "searching" : g.sweep >= 0 ? "refining" : "tracking", g.lost, g.fit.span / 1000.0, plan_interval(g.plan));
}

// the previous live data request is complete, the next one starts
void HoymilesRadio_NRF::rateRequest(GridTrack& g)
{
    if (g.reqPredicted && g.tr.state == TR_TRACK && g.sweep < 0) {
        const uint32_t before = plan_interval(g.plan);
        plan_result(g.plan, g.reqFailed ? PLAN_FAILED : g.reqRetried ? PLAN_RETRIED : PLAN_FIRST, g.fit.span);
        if (plan_interval(g.plan) != before) {
            ESP_LOGI(TAG, "Poll plan: %" PRIu32 " s (fit %.0f s)", plan_interval(g.plan), g.fit.span / 1000.0);
        }
    }
    g.reqPredicted = g.reqRetried = g.reqFailed = false;
}

// the shortest spacing any inverter that answers asks for
void HoymilesRadio_NRF::updateWantedInterval()
{
    const int64_t now = esp_timer_get_time();
    uint32_t wanted = 0;
    for (const auto& [serial, g] : _grid) {
        if (now - g.lastAnswerUs > PRED_SILENT_US) { // also: nothing heard since the boot 10 minutes ago
            continue;
        }
        const uint32_t w = plan_interval(g.plan);
        wanted = wanted == 0 ? w : std::min(wanted, w);
    }
    _wantedInterval = wanted;
}

void HoymilesRadio_NRF::answerReceived(const uint64_t target)
{
    const auto it = _grid.find(target);
    if (it == _grid.end()) {
        return;
    }
    const bool wasSilent = esp_timer_get_time() - it->second.lastAnswerUs > PRED_SILENT_US;
    it->second.searchFails = 0;
    it->second.pauseUntilUs = 0;
    it->second.lastAnswerUs = esp_timer_get_time();
    if (wasSilent) {
        updateWantedInterval();
    }
}

void HoymilesRadio_NRF::sendPredictive(CommandAbstract& cmd)
{
    ESP_LOGD(TAG, "TX %s --> %s", cmd.getCommandName().c_str(), cmd.dumpDataPayload().c_str());

    settlePending(false); // the previous transmission got no answer

    const bool isRequest = cmd.getCommandName() != "RequestFrame";
    GridTrack& g = gridFor(cmd.getTargetAddress());

    const bool live = cmd.getCommandName() == "RealTimeRunData";
    // a grid that has not been confirmed for long is stale (night, no polling): search instead of trusting it
    if (g.tr.state == TR_TRACK && g.lastAnswerUs != 0 && esp_timer_get_time() - g.lastAnswerUs > PRED_SILENT_US) {
        ESP_LOGI(TAG, "No answer for a long time, searching the grid again");
        tr_search(g.tr);
        plan_reset(g.plan);
        g.lastAnswerUs = 0;
    }
    // The pause holds for all queries (the failing ones are queued again with every poll), commands that change something still go out.
    const bool control = cmd.getCommandName().indexOf("Control") >= 0;
    if (!control && g.tr.state != TR_TRACK && esp_timer_get_time() < g.pauseUntilUs) {
        return; // the command runs into its timeout
    }
    if (live && cmd.getSendCount() == 1) {
        rateRequest(g);
        updateWantedInterval();
        const auto inv = Hoymiles.getInverterBySerial(cmd.getTargetAddress());
        double slot = 0;
        if (inv != nullptr && g.tr.state == TR_TRACK && fit_slot(g.fit, PRED_SLOT_MS, slot)) {
            inv->GridClock.SlotPpm = (slot / PRED_SLOT_MS - 1) * 1e6;
            inv->GridClock.FitMinutes = g.fit.span / 60000.0;
        } else if (inv != nullptr) {
            inv->GridClock.FitMinutes = 0;
        }
        if (esp_timer_get_time() - g.lastLogUs > LOG_CLOCK_US) {
            g.lastLogUs = esp_timer_get_time();
            logClock(cmd.getTargetAddress(), g);
        }
    }

    if (isRequest && cmd.getSendCount() == 1) {
        _fragmentTries = 0;
        if (g.tr.state == TR_TRACK) {
            g.reqPredicted = g.reqPredicted || live;
            sendPredicted(cmd.getDataPayload(), cmd.getDataSize(), g, true, nullptr);
            armRetry(cmd, g, PRED_RETRIES);
        } else {
            sendSearch(cmd, g);
        }
        if (++_statRequests % 50 == 0) {
            ESP_LOGI(TAG, "NRF predict: %" PRIu32 " requests, %.1f transmissions per request",
                _statRequests, static_cast<double>(_statTransmissions) / _statRequests);
        }
    } else if (!isRequest && g.tr.state == TR_TRACK && g.sweep < 0 && _fragmentTries < PRED_FRAGMENT_TRIES) {
        _fragmentTries++;
        sendPredicted(cmd.getDataPayload(), cmd.getDataSize(), g, false, nullptr);
        armRetry(cmd, g, PRED_FRAGMENT_RETRIES);
    } else {
        // resends after the receive timeout, further re-requests, and re-requests while the grid is unknown
        if (isRequest && live) {
            g.reqFailed = true;
        }
        if (!isRequest || g.tr.state == TR_TRACK) {
            sendSplit(cmd);
            return;
        }
        // the grid is unknown: search, but fall back to the split burst for the last resend of the request
        const int64_t now = esp_timer_get_time();
        const bool quietLongEnough = g.searchFails >= SEARCH_TRIES && now - g.lastAnswerUs > SEARCH_QUIET_US;
        if (cmd.getSendCount() > cmd.getMaxResendCount()) {
            sendSplit(cmd);
            if (quietLongEnough) {
                g.searchFails = 0;
                g.pauseUntilUs = now + SEARCH_PAUSE_US; // an answer to the split burst lifts it again
                ESP_LOGD(TAG, "No answer: pause of %" PRId64 " s", SEARCH_PAUSE_US / 1000000);
            }
        } else if (!quietLongEnough) {
            sendSearch(cmd, g); // as good as the split burst to get data, and it finds the grid
        }
    }
}

void HoymilesRadio_NRF::sendEsbPacket(CommandAbstract& cmd)
{
    _retryOn = false;
    _splitOn = false;
    applyTxMode();
    if (_txMode != TX_MODE_SLOTS) {
        sendOtherMethod(cmd);
        return;
    }

    cmd.incrementSendCount();

    cmd.setRouterAddress(DtuSerial().u64);

    serial_u s;
    s.u64 = cmd.getTargetAddress();

    // we can only be in sync with one inverter at a time and if the max sync lifetime is not exceeded
    if (s.u64 != _syncInverterSerial) {
        _inSync = false;
        _syncInverterSerial = s.u64;
    } else {
        _inSync = _inSync && ((micros() - _syncLifetime) <= SYNC_LIFETIME_MAX);
    }

    if (_inSync) {
        ESP_LOGV(TAG, "In Sync: Yes, Sync Lifetime: %ums", static_cast<uint32_t>((micros() - _syncLifetime) / 1000));
    } else {
        ESP_LOGV(TAG, "In Sync: No");
    }

    _radio->stopListening();
    _radio->setChannel(getTxNxtChannel());
    openWritingPipe(s);
    _radio->setRetries(2, 0); // ARD = 2 (750us), ARC = 0 (no retry)

    // to keep the timing as precise as possible, we do not use the automatic retransmission feature of the NRF24L01.
    // Instead, we manually calculate the timing and use a loop.
    uint32_t spiTime = (cmd.getDataSize() * 8u) / 10u; // time in microseconds to send the payload over SPI (10MHz) to the NRF24L01
    auto newRefMicros = _refMicros;
    auto result = false;
    uint8_t attempt = 1;
    while(attempt <= (TIME_SLOTS_PER_CHANNEL * MAX_CHANNELS)) {

        // we send the packet and wait for acknowledgment. If we get acknowledgment or if this is the last attempt, we are done.
        result = _radio->write(cmd.getDataPayload(), cmd.getDataSize());
        if (result || (attempt == (TIME_SLOTS_PER_CHANNEL * MAX_CHANNELS))) { break; }

        // if we did not get acknowledgment, we wait for the next time slot to retry
        uint32_t diffMicros = micros() - newRefMicros + spiTime;
        if (diffMicros < TIME_SLOT) {
            waitForMicros(TIME_SLOT - diffMicros);
        }
        newRefMicros += TIME_SLOT;
        ++attempt;
    }

    if (result) {
        // we got acknowledge, we can sync the rx channel to the tx channel
        _syncLifetime = micros();
        _inSync = true;
        _rxChIdx = _txChIdx;

        // we always sync the channel slot to the time slot before the acknowledge was received.
        // Note: This is the same result as described in the Gazell paper with "resetting the time_slot_counter"
        _refMicros = newRefMicros;
    } else {
        // we did not get acknowledge, we are not in sync anymore and we keep the tx channel
        _inSync = false;
    }

    _radio->setRetries(0, 0);
    openReadingPipe();
    switchRxCh(true); // switch back to receive mode to be ready for the response.
    _busyFlag = true;
    _rxTimeout.set(cmd.getTimeout());

    // now we can log the transmission result and statistics
    // we do this after switching back to receive mode, because the logging can take some time and negatively influence the timing.
    ESP_LOGD(TAG, "TX %s Channel: %" PRIu8 " --> %s",
        cmd.getCommandName().c_str(), _chLst[_txChIdx], cmd.dumpDataPayload().c_str());

    _txCounter++;
    if (!result) { _txFailCounter++; }
    if (_txCounter > 50000) { _txCounter /= 2; _txFailCounter /= 2; }
    ESP_LOGV(TAG, "Acknowledge: %s, Attempts: %u, Performance: %0.2f%%",
        result ? "Yes" : "No", attempt, (_txCounter - _txFailCounter) * 100.0f / _txCounter);

    uint32_t allCounter = _inPercentCounter[0] + _inPercentCounter[1] + _inPercentCounter[2];
    if (allCounter > 10) {
        auto percent0 = _inPercentCounter[0] * 100 / allCounter;
        auto percent1 = _inPercentCounter[1] * 100 / allCounter;
        auto percent2 = 100 - (percent0 + percent1);
        ESP_LOGV(TAG, "Channel-Slot timing performance: 0-0.25CS: %u%%, 0.25-0.5CS: %u%%, 0.5-1CS: %u%%",
            percent0, percent1, percent2);
    }
}
