#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include "Pins.h"
#include "TestConfig.h"
#include "RadioLink.h"
namespace {
RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);
bool ready = false;
uint8_t nextPart = 0;
TestProtocol::Snapshot frozen {};
void queue(const TestProtocol::Snapshot& latest) {
    if (nextPart == 0) frozen = latest;
    TestProtocol::Fragment f {};
    f.magic = TestProtocol::MAGIC; f.version = TestProtocol::VERSION;
    f.part = nextPart; f.sequence = frozen.sequence;
    memcpy(f.data, reinterpret_cast<const uint8_t*>(&frozen) + nextPart * TestProtocol::PART_BYTES, sizeof(f.data));
    // Only one pending ACK: next request gets this fragment, not an old FIFO backlog.
    radio.flush_tx();
    if (radio.writeAckPayload(1, &f, sizeof(f))) nextPart = (nextPart + 1) % TestProtocol::PARTS;
}
}
bool RadioLink::begin() {
    SPI.setMOSI(Pins::NRF_MOSI); SPI.setMISO(Pins::NRF_MISO); SPI.setSCLK(Pins::NRF_SCK); SPI.begin();
    ready = radio.begin(&SPI); if (!ready) return false;
    radio.setChannel(TestConfig::RADIO_CHANNEL); radio.setDataRate(RF24_1MBPS); radio.setPALevel(RF24_PA_MIN);
    radio.setCRCLength(RF24_CRC_16); radio.setAutoAck(true); radio.enableDynamicPayloads(); radio.enableAckPayload();
    radio.setRetries(1, 3); radio.openReadingPipe(1, TestConfig::RADIO_ADDRESS); radio.startListening();
    return true;
}
void RadioLink::update(const TestProtocol::Snapshot& snapshot) {
    if (!ready) return;
    while (radio.available()) {
        uint8_t length = radio.getDynamicPayloadSize();
        if (length == 0 || length > 32) { radio.flush_rx(); break; }
        uint8_t bytes[32]; radio.read(bytes, length);
        if (length != sizeof(TestProtocol::Request)) continue;
        TestProtocol::Request r; memcpy(&r, bytes, sizeof(r));
        if (r.magic == TestProtocol::MAGIC && r.version == TestProtocol::VERSION) queue(snapshot);
    }
}
