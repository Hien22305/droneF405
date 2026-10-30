#pragma once
#include "GpsParser.h"

// BZ251 documented ceiling: 10 Hz. No flash save, baud change or GNSS reset.
// First try M10 VALSET (UART1/RAM), then legacy CFG-MSG/CFG-RATE.
// Always request 100 ms; an unconfirmed feed never triggers a 200 ms request.
class GpsAutoConfig {
public:
    enum class Phase : uint8_t { Waiting=0, Configuring=1, Verifying=2,
                                Verified=3, Unconfirmed=4, Paused=5 };
    struct Status {
        Phase state = Phase::Waiting;
        uint16_t targetMs = 100;
        uint8_t method = 1; // 1 VALSET; 2 legacy
    };
    void begin(uint32_t now);
    void update(const GpsParser& parser, uint32_t now, bool allowConfiguration);
    const Status& status() const { return status_; }
    bool txAvailable() const { return txOffset_ < txLength_; }
    uint8_t txByte() const { return tx_[txOffset_]; }
    void txConsumed(uint32_t now);
private:
    Status status_;
    uint8_t tx_[128] = {}, txLength_=0, txOffset_=0;
    uint8_t step_=0, attempts_=0, expectedId_=0;
    bool awaiting_=false, paused_=false;
    uint32_t startMs_=0, sentMs_=0, actionMs_=0, ackSequence_=0;
    uint32_t seenSequence_=0, goodStartMs_=0, lastEpochMs_=0;
    uint16_t goodCount_=0;
    void queue(const GpsParser& parser, uint32_t now);
    void next(bool accepted, uint32_t now);
    void startVerification(uint32_t now);
    void stopUnconfirmed();
};
