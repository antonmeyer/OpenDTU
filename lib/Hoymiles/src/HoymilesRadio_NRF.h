// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include "HoymilesRadio.h"
#include "commands/CommandAbstract.h"
#include <RF24.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <map>
#include <memory>
#include <nRF24L01.h>
#include <queue>
#include "GridTracker.h"
#include "PollPlan.h"
#include "SlotFit.h"

// number of fragments hold in buffer
#define FRAGMENT_BUFFER_SIZE 30
#define MAX_CHANNELS 5
#define MAX_COUNTER 3

// transmit methods (DTU setting)
#define TX_MODE_SLOTS 0 // time slots, synchronized by hardware acknowledgements and answers (default)
#define TX_MODE_BURST 1 // 16 transmissions on one channel
#define TX_MODE_PREDICT 2 // single transmission in the predicted slot, split burst as fallback

class HoymilesRadio_NRF : public HoymilesRadio {
public:
    void init(SPIClass* initialisedSpiBus, const uint8_t pinCE, const uint8_t pinIRQ);
    void loop();
    void setPALevel(const rf24_pa_dbm_e paLevel);
    void setTxMode(const uint8_t mode);

    virtual void setDtuSerial(const uint64_t serial);

    bool isConnected() const;
    bool isPVariant() const;

private:
    void ARDUINO_ISR_ATTR handleIntr();
    uint8_t getTxNxtChannel();
    void switchRxCh(bool const ignoreTime = false);
    void openReadingPipe();
    void openWritingPipe(const serial_u serial);
    void waitForMicros(uint32_t waitMicros);
    static void ARDUINO_ISR_ATTR waitTimerIsr();
    bool startTimerLoop();
    void loopInternal();
    static void ARDUINO_ISR_ATTR loopTimerIsr();
    static void loopTask(void* parameter);

    void sendEsbPacket(CommandAbstract& cmd);

public:
    uint32_t wantedPollInterval() const { return _wantedInterval; }

private:

    // The NRF radio queues received fragments in _rxBuffer which are parsed
    // one per loop iteration in loop().
    virtual bool isRxBufferEmpty() const { return _rxBuffer.empty(); }

    // predictive request, see the description in the .cpp file
    static constexpr int SWEEP_STEPS = 9; // refinement after the search: -4..+4 ms

    struct GridTrack {
        tracker_t tr;
        bool init = false;
        uint32_t dither = 0;
        slotfit_t fit; // slot length from the history of the predicted centres
        double fitFromMs = 0; // centres before this time are not used
        pollplan_t plan; // how often the inverter should be polled
        // the current live data request, rated when the next one is sent
        bool reqPredicted = false, reqRetried = false, reqFailed = false;
        int64_t lastAnswerUs = 0, lastLogUs = 0;
        int sweep = -1; // next refinement step, -1 = not refining
        uint32_t lost = 0; // for the log
        int searchFails = 0; // searches without answer in a row
        int64_t pauseUntilUs = 0; // no transmissions for the live data before this time
        bool sweepHit[SWEEP_STEPS] = { false };
        // the pending transmission, waiting for its answer
        bool pFirst = false; // first transmission of a data request: only this one may count as a miss
        int64_t pT = 0; // start time in us
        double pE = 0; // offset from the predicted slot centre in ms
        int pCh = 0; // channel index
        int pSweep = -1;
    };

    GridTrack& gridFor(const uint64_t target);
    void sendPredictive(CommandAbstract& cmd);
    void sendPredicted(const uint8_t* data, const uint8_t len, GridTrack& g, const bool first, const double* retryOffset);
    void sendSearch(CommandAbstract& cmd, GridTrack& g);
    uint8_t answerChannel(const uint8_t txIdx, const int64_t sinceUs) const;
    void listenOn(const uint8_t idx);
    // after a single transmission the receiver follows the channel the answer would start on, see answerChannel()
    int64_t _listenFrom = 0; // start of that transmission in us, 0 = none
    uint8_t _listenTxIdx = 0;
    void sendSplit(CommandAbstract& cmd);
    void logClock(const uint64_t target, const GridTrack& g);
    void rateRequest(GridTrack& g);
    void updateWantedInterval();
    void answerReceived(const uint64_t target);
    void splitSecondPart();
    void armRetry(CommandAbstract& cmd, const GridTrack& g, const int maxRetries);
    void quickRetry();
    void settlePending(const bool answered);

    // transmit method; _txModeWanted is set by other tasks
    volatile uint8_t _txModeWanted = TX_MODE_SLOTS;
    uint8_t _txMode = TX_MODE_SLOTS;
    uint32_t _lastHopMicros = 0;
    void applyTxMode();
    void sendOtherMethod(CommandAbstract& cmd);
    uint8_t getBurstChannel();
    void resumeReceive();
    void waitUntil(const int64_t at);

    std::map<uint64_t, GridTrack> _grid; // per inverter
    // per inverter poll spacing the predictive method asks for in s, 0 = none (the configured interval applies)
    volatile uint32_t _wantedInterval = 0;
    GridTrack* _pend = nullptr;
    int _fragmentTries = 0; // predicted re-requests for the current data request

    bool _retryOn = false;
    uint8_t _retryData[MAX_RF_PAYLOAD_SIZE] = { 0 };
    uint8_t _retryLen = 0;
    uint64_t _retryTarget = 0;
    int _retryN = 0, _retryMax = 0;
    double _retryAt = 0, _retryOffset = 0;

    bool _splitOn = false;
    uint8_t _splitData[MAX_RF_PAYLOAD_SIZE] = { 0 };
    uint8_t _splitLen = 0, _splitCh = 0, _splitDelay = 0;
    uint64_t _splitTarget = 0;
    uint32_t _splitTimeout = 0;
    int64_t _splitAt = 0;

    uint32_t _statRequests = 0, _statTransmissions = 0;

    std::unique_ptr<SPIClass> _spiPtr;
    std::unique_ptr<RF24> _radio;
    hw_timer_t* _waitTimer = nullptr;
    SemaphoreHandle_t _waitTimerSemaphore = nullptr;
    static HoymilesRadio_NRF* _waitTimerInstance;
    hw_timer_t* _loopTimer = nullptr;
    TaskHandle_t _loopTaskHandle = nullptr;
    bool _timerLoopAttempted = false;
    static HoymilesRadio_NRF* _loopTimerInstance;
    uint8_t _chLst[MAX_CHANNELS] = { 3, 23, 40, 61, 75 };
    uint8_t _rxChIdx = 0;
    uint8_t _txChIdx = 0;

    uint32_t _refMicros = 0;
    uint64_t _syncInverterSerial = 0;
    uint32_t _syncLifetime = 0;
    bool _inSync = false;

    uint16_t _txCounter = 0;
    uint16_t _txFailCounter = 0;
    uint16_t _inPercentCounter[MAX_COUNTER] = {0, 0, 0};

    volatile bool _packetReceived = false;
    volatile uint32_t _packetMicros = 0;

    std::queue<fragment_t> _rxBuffer;
};
