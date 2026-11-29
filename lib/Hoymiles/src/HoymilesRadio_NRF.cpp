// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2022-2026 Thomas Basler and others
 */
#include "HoymilesRadio_NRF.h"
#include "Hoymiles.h"
#include "Utils.h"
#include "commands/RequestFrameCommand.h"
#include <Every.h>
#include <FunctionalInterrupt.h>
#include <esp_log.h>
#include <esp_timer.h>

#undef TAG
static const char* TAG = "hoymiles";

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
    _radio->setStatusFlags(RF24_RX_DR); // enable only receiving interrupts
    if (!_radio->isChipConnected()) {
        ESP_LOGE(TAG, "NRF: Connection error!!");
        return;
    }
    ESP_LOGI(TAG, "NRF: Connection successful");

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

    quickRetry(); // both do nothing unless the predictive mode armed them
    splitSecondPart();

    EVERY_N_MILLIS(4)
    {
        switchRxCh();
    }

    // in predictive mode do not rely on the IRQ edge alone
    if (_packetReceived || (_predict && _radio->available())) {
        ESP_LOGV(TAG, "Interrupt received");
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
        }
        _packetReceived = false;

    } else {
        // Perform package parsing only if no packages are received
        if (!_rxBuffer.empty()) {
            fragment_t f = _rxBuffer.back();
            if (checkFragmentCrc(f)) {
                std::shared_ptr<InverterAbstract> inv = Hoymiles.getInverterByFragment(f);

                if (nullptr != inv) {
                    // Save packet in inverter rx buffer
                    ESP_LOGD(TAG, "RX Channel: %" PRIu8 " --> %s | %" PRId8 " dBm",
                        f.channel, Utils::dumpArray(f.fragment, f.len).c_str(), f.rssi);

                    inv->addRxFragment(f.fragment, f.len, f.rssi);
                    _splitOn = false; // the inverter has heard us: no second part of the split burst
                    settlePending(true);
                } else {
                    ESP_LOGE(TAG, "Inverter Not found!");
                }

            } else {
                ESP_LOGW(TAG, "Frame kaputt");
            }

            // Remove paket from buffer even it was corrupted
            _rxBuffer.pop();
        }
    }

    handleReceivedPackage();
}

void HoymilesRadio_NRF::setPALevel(const rf24_pa_dbm_e paLevel)
{
    if (!_isInitialized) {
        return;
    }
    _radio->setPALevel(paLevel);
}

void HoymilesRadio_NRF::setPredict(const bool enable)
{
    if (enable == _predict) {
        return;
    }
    _predict = enable;
    _pend = nullptr;
    _retryOn = false;
    _splitOn = false;
    _grid.clear();
    ESP_LOGI(TAG, "NRF request mode: %s", enable ? "predictive" : "original (16 transmissions)");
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
    _radio->openReadingPipe(1, s.u64);
}

void HoymilesRadio_NRF::openWritingPipe(const serial_u serial)
{
    const serial_u s = convertSerialToRadioId(serial);
    _radio->stopListening(s.u64);
}

void ARDUINO_ISR_ATTR HoymilesRadio_NRF::handleIntr()
{
    _packetReceived = true;
}

uint8_t HoymilesRadio_NRF::getRxNxtChannel()
{
    if (++_rxChIdx >= sizeof(_rxChLst))
        _rxChIdx = 0;
    return _rxChLst[_rxChIdx];
}

uint8_t HoymilesRadio_NRF::getTxNxtChannel()
{
    if (++_txChIdx >= sizeof(_txChLst))
        _txChIdx = 0;
    return _txChLst[_txChIdx];
}

void HoymilesRadio_NRF::switchRxCh()
{
    _radio->stopListening();
    _radio->setChannel(getRxNxtChannel());
    _radio->startListening();
}

// ---- predictive request ----------------------------------------------------------------------------------------------------
// An HM inverter listens on one of the 5 channels at a time and steps to the next one every ~5.19 ms. It does not acknowledge in hardware,
// so the only evidence that a transmission was heard is its answer. Once the phase of that grid is known, a request usually needs a single
// transmission at the right time. Switched on in the DTU settings; off = the previous behaviour (16 transmissions on one channel).

static constexpr double PRED_SLOT_MS = 5.18811; // slot length of the listening grid (measured on a HM300), refined while tracking
static constexpr double PRED_DITHER_MS = 1.0; // send alternately early and late, this keeps the phase
static constexpr double PRED_LEAD_MS = 3.0; // setup time before a predicted transmission
static constexpr int PRED_MAX_MISS = 6; // unanswered requests in a row until the grid counts as lost
static constexpr double PRED_PROBE_BIAS_MS = 1.2; // answered probe (2 transmissions): estimated slot centre relative to its start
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

// The pending transmission (predicted or probe) is settled by the answer (loop) or by the next transmission (no answer).
void HoymilesRadio_NRF::settlePending(const bool answered)
{
    if (_pend == nullptr) {
        return;
    }
    GridTrack& g = *_pend;
    _pend = nullptr;

    if (g.pProbe) {
        if (answered) {
            tr_lock(g.tr, g.pCh, g.pT / 1000.0, PRED_PROBE_BIAS_MS);
            g.sweep = 0;
            ESP_LOGI(TAG, "Grid found on channel index %d", g.pCh);
        }
        return;
    }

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
        tr_search(g.tr);
    }
}

// One transmission at the predicted slot centre: alternately a little early or late, at a fixed offset during the refinement, or at
// the offset given for a quick retry.
void HoymilesRadio_NRF::sendPredicted(const uint8_t* data, const uint8_t len, GridTrack& g, const bool first, const double* retryOffset)
{
    int c = 0;
    const double centre = tr_next(g.tr, nowMs(), PRED_LEAD_MS, c);

    double e;
    if (g.sweep >= 0) {
        e = g.sweep - SWEEP_STEPS / 2;
    } else if (retryOffset != nullptr) {
        e = *retryOffset;
    } else {
        e = (g.dither++ & 1) ? PRED_DITHER_MS : -PRED_DITHER_MS;
    }

    _radio->setRetries(0, 0);
    _radio->setChannel(_txChLst[c]);
    _radio->clearStatusFlags(RF24_TX_DS | RF24_TX_DF);
    _radio->startFastWrite(data, len, false, false);
    const int64_t at = static_cast<int64_t>((centre + e) * 1000.0);
    while (esp_timer_get_time() < at) { }
    const int64_t start = esp_timer_get_time();
    _radio->ce(true);
    _radio->txStandBy(10);
    _radio->clearStatusFlags(RF24_IRQ_ALL); // like write(): a stale flag would keep the IRQ pin low and hide the next answer

    g.pProbe = false;
    g.pFirst = first;
    g.pT = start;
    g.pE = e;
    g.pCh = c;
    g.pSweep = g.sweep;
    _pend = &g;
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

    _radio->stopListening();
    serial_u s;
    s.u64 = _retryTarget;
    openWritingPipe(s);
    sendPredicted(_retryData, _retryLen, g, false, &e);
    openReadingPipe();
    _radio->setChannel(getRxNxtChannel());
    _radio->startListening();

    _retryN++;
    _retryAt = nowMs() + PRED_RETRY_MS;
}

// First part of the split burst, see splitSecondPart(). The pause between the transmissions keeps the frame spacing at about 2.3 ms for long
// and short payloads, well below the width of the inverter's catch range (about 3.5 ms, measured).
void HoymilesRadio_NRF::sendSplit(CommandAbstract& cmd)
{
    const uint8_t len = cmd.getDataSize();
    const uint8_t channel = getTxNxtChannel();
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
    _radio->stopListening();
    serial_u s;
    s.u64 = _splitTarget;
    openWritingPipe(s);
    _radio->setChannel(_splitCh);
    _radio->setRetries(_splitDelay, SPLIT_SECOND_RETRIES);
    while (esp_timer_get_time() < _splitAt) { }
    _radio->write(_splitData, _splitLen);
    _statTransmissions += SPLIT_SECOND_RETRIES + 1;
    _radio->setRetries(0, 0);
    openReadingPipe();
    _radio->setChannel(getRxNxtChannel());
    _radio->startListening();
    _rxTimeout.set(_splitTimeout); // the receive period counts from the second part
    ESP_LOGD(TAG, "Split burst: second part sent");
}

// Search: two transmissions on the next channel. An answer means the inverter listened on that channel during these ~2 ms.
void HoymilesRadio_NRF::sendProbe(CommandAbstract& cmd, GridTrack& g)
{
    if (++_txChIdx >= sizeof(_txChLst)) {
        _txChIdx = 0;
    }
    _radio->setRetries(3, 1);
    _radio->setChannel(_txChLst[_txChIdx]);
    _radio->clearStatusFlags(RF24_TX_DS | RF24_TX_DF);
    _radio->startFastWrite(cmd.getDataPayload(), cmd.getDataSize(), false, false);
    delayMicroseconds(1700); // the module settles after the switch from receive
    const int64_t start = esp_timer_get_time();
    _radio->ce(true);
    _radio->txStandBy(10);
    _radio->clearStatusFlags(RF24_IRQ_ALL);

    g.pProbe = true;
    g.pT = start;
    g.pCh = _txChIdx;
    _pend = &g;
    _statTransmissions += 2;
    ESP_LOGD(TAG, "TX probe, channel index %d", g.pCh);
}

void HoymilesRadio_NRF::sendPredictive(CommandAbstract& cmd)
{
    ESP_LOGD(TAG, "TX %s --> %s", cmd.getCommandName().c_str(), cmd.dumpDataPayload().c_str());

    settlePending(false); // the previous transmission got no answer

    const bool isRequest = cmd.getCommandName() != "RequestFrame";
    GridTrack& g = gridFor(cmd.getTargetAddress());

    if (isRequest && cmd.getSendCount() == 1) {
        _fragmentTries = 0;
        if (g.tr.state == TR_TRACK) {
            sendPredicted(cmd.getDataPayload(), cmd.getDataSize(), g, true, nullptr);
            armRetry(cmd, g, PRED_RETRIES);
        } else {
            sendProbe(cmd, g);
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
        sendSplit(cmd);
    }
}

void HoymilesRadio_NRF::sendEsbPacket(CommandAbstract& cmd)
{
    _retryOn = false;
    _splitOn = false;
    cmd.incrementSendCount();

    cmd.setRouterAddress(DtuSerial().u64);

    _radio->stopListening();

    serial_u s;
    s.u64 = cmd.getTargetAddress();
    openWritingPipe(s);

    if (_predict) {
        sendPredictive(cmd);
    } else {
        _radio->setChannel(getTxNxtChannel());
        _radio->setRetries(3, 15);
        ESP_LOGD(TAG, "TX %s Channel: %" PRIu8 " --> %s",
            cmd.getCommandName().c_str(), _radio->getChannel(), cmd.dumpDataPayload().c_str());
        _radio->write(cmd.getDataPayload(), cmd.getDataSize());
    }

    _radio->setRetries(0, 0);
    openReadingPipe();
    _radio->setChannel(getRxNxtChannel());
    _radio->startListening();
    _busyFlag = true;
    _rxTimeout.set(cmd.getTimeout());
}
