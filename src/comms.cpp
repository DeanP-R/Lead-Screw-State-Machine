#include "comms.hpp"
#include "config.hpp"

namespace
{
    uint8_t receiveBuffer[Protocol::PacketLength] = {};
    size_t receiveLength = 0;
    uint32_t lastByte = 0;
    uint16_t crcErrors = 0, malformed = 0, txDrops = 0;
    void increment(uint16_t& counter) { if (counter != UINT16_MAX) ++counter; }
}

void initialiseComms()
{
    receiveLength = 0;
    lastByte = 0;
    crcErrors = malformed = txDrops = 0;
    Serial.begin(Config::SERIAL_BAUDRATE);
}

uint16_t getCommsCounter(uint8_t index)
{
    switch (index)
    {
        case 0: return crcErrors;
        case 1: return malformed;
        default: return txDrops;
    }
}

PacketStatus receivePacket(Packet& packet, uint8_t& rejectedSequence)
{
    const uint32_t now = millis();
    if (receiveLength && now - lastByte >= 50)
    {
        receiveLength = 0;
        increment(malformed);
    }
    // Process at most one AVR RX buffer per call, even with continuous input.
    for (uint8_t budget = 64; budget && Serial.available() > 0; --budget)
    {
        const uint8_t byte = static_cast<uint8_t>(Serial.read());
        if (receiveLength == 0 && byte != Protocol::StartByte) continue;
        lastByte = now;
        receiveBuffer[receiveLength++] = byte;
        if (receiveLength < Protocol::PacketLength) continue;

        rejectedSequence = receiveBuffer[2];
        const Protocol::DecodeStatus status = Protocol::decode(receiveBuffer, packet);
        if (status == Protocol::DecodeStatus::Valid)
        {
            receiveLength = 0;
            return PacketStatus::Valid;
        }

        size_t nextStart = 1;
        while (nextStart < Protocol::PacketLength &&
               receiveBuffer[nextStart] != Protocol::StartByte) ++nextStart;
        receiveLength = Protocol::PacketLength - nextStart;
        for (size_t index = 0; index < receiveLength; ++index)
            receiveBuffer[index] = receiveBuffer[nextStart + index];
        if (status == Protocol::DecodeStatus::InvalidCrc)
        {
            increment(crcErrors);
            return PacketStatus::InvalidCrc;
        }
        increment(malformed);
    }
    return PacketStatus::NoPacket;
}

bool sendPacket(Response response, uint8_t sequence, int32_t value, uint8_t flags)
{
    if (Serial.availableForWrite() < static_cast<int>(Protocol::PacketLength))
    {
        increment(txDrops);
        return false;
    }
    const Packet packet {static_cast<uint8_t>(response), sequence, value, flags};
    uint8_t frame[Protocol::PacketLength] = {};
    Protocol::encode(packet, frame);
    return Serial.write(frame, sizeof(frame)) == sizeof(frame);
}

void sendAck(uint8_t sequence) { sendPacket(Response::Ack, sequence); }
void sendNack(uint8_t sequence, NackReason reason)
{
    sendPacket(Response::Nack, sequence, 0, static_cast<uint8_t>(reason));
}
