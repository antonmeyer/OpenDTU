// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include "HoymilesRadio.h"
#include "commands/CommandAbstract.h"
#include <RF24.h>
#include <memory>
#include <nRF24L01.h>
#include <map>
#include <queue>
#include "GridTracker.h"

// number of fragments hold in buffer
#define FRAGMENT_BUFFER_SIZE 30

class HoymilesRadio_NRF : public HoymilesRadio {
public:
    void init(SPIClass* initialisedSpiBus, const uint8_t pinCE, const uint8_t pinIRQ);
    void loop();
    void setPALevel(const rf24_pa_dbm_e paLevel);
    void setPredict(const bool enable);

    virtual void setDtuSerial(const uint64_t serial);

    bool isConnected() const;
    bool isPVariant() const;

private:
    void ARDUINO_ISR_ATTR handleIntr();
    uint8_t getRxNxtChannel();
    uint8_t getTxNxtChannel();
    void switchRxCh();
    void openReadingPipe();
    void openWritingPipe(const serial_u serial);

    void sendEsbPacket(CommandAbstract& cmd);

    // predictive request, see the description in the .cpp file
    static constexpr int SWEEP_STEPS = 9; // refinement after the search: -4..+4 ms

    struct GridTrack {
        tracker_t tr;
        bool init = false;
        uint32_t dither = 0;
        int sweep = -1; // next refinement step, -1 = not refining
        bool sweepHit[SWEEP_STEPS] = { false };
        // the pending transmission, waiting for its answer
        bool pProbe = false;
        bool pFirst = false; // first transmission of a data request: only this one may count as a miss
        int64_t pT = 0; // start time in us
        double pE = 0; // offset from the predicted slot centre in ms
        int pCh = 0; // channel index
        int pSweep = -1;
    };

    GridTrack& gridFor(const uint64_t target);
    void sendPredictive(CommandAbstract& cmd);
    void sendPredicted(const uint8_t* data, const uint8_t len, GridTrack& g, const bool first, const double* retryOffset);
    void sendProbe(CommandAbstract& cmd, GridTrack& g);
    void sendSplit(CommandAbstract& cmd);
    void splitSecondPart();
    void armRetry(CommandAbstract& cmd, const GridTrack& g, const int maxRetries);
    void quickRetry();
    void settlePending(const bool answered);

    bool _predict = false;
    std::map<uint64_t, GridTrack> _grid; // per inverter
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
    uint8_t _rxChLst[5] = { 3, 23, 40, 61, 75 };
    uint8_t _rxChIdx = 0;

    uint8_t _txChLst[5] = { 3, 23, 40, 61, 75 };
    uint8_t _txChIdx = 0;

    volatile bool _packetReceived = false;

    std::queue<fragment_t> _rxBuffer;
};