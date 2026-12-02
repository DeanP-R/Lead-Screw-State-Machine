// Safety-oriented ACFM lifter replacement for Arduino Nano ATmega328P.
// Automatic movement is compile-time inhibited until physical commissioning.
#include "comms.hpp"
#include "command_handler.hpp"
#include "state_machine.hpp"
#include "motor_driver.hpp"
#include "encoder.hpp"
#include "distance_sensor.hpp"

#ifdef __AVR__
#include <avr/io.h>
#endif

void setup()
{
    // Disable the bridge before starting Serial/Wire or any state logic.
    initialiseMotor();
    initialiseEncoder();
    initialiseComms();
#ifdef __AVR__
    initialiseCommandHandler(MCUSR);
    MCUSR = 0;
#else
    initialiseCommandHandler(0);
#endif
    const bool sensorInitialised = initialiseDistanceSensor();
    initialiseStateMachine(sensorInitialised, millis());
}

void loop()
{
    const LifterState initialState = getLifterState();
    Packet ordinary;
    bool pending = false;
    bool stopped = false;
    // One Nano receive buffer holds at most six complete frames and a partial.
    for (uint8_t index = 0; index < 7; ++index)
    {
        Packet packet;
        uint8_t rejectedSequence = 0;
        const PacketStatus status = receivePacket(packet, rejectedSequence);
        if (status == PacketStatus::NoPacket) break;
        if (status == PacketStatus::InvalidCrc)
            sendNack(rejectedSequence, NackReason::BadCrc);
        else if (packet.command == static_cast<uint8_t>(Command::Stop))
        {
            handlePacket(packet);
            stopped = true;
        }
        else if (!pending)
        {
            ordinary = packet;
            pending = true;
        }
        else
            sendNack(packet.sequence, NackReason::Busy);
    }

    if (consumeMotorCutoff()) reportControlCutoff();
    checkCommunication(millis());
    updateDistanceSensor(millis());
    if (consumeMotorCutoff()) reportControlCutoff();
    const unsigned long now = millis();
    checkCommunication(now);
    updateStateMachine(now);
    if (pending)
    {
        const bool movementRequest = ordinary.command >= static_cast<uint8_t>(Command::Home) &&
            ordinary.command <= static_cast<uint8_t>(Command::StartTracking);
        if (stopped || (movementRequest && initialState != LifterState::Idle &&
                        getLifterState() == LifterState::Idle))
            sendNack(ordinary.sequence, NackReason::Busy);
        else
            handlePacket(ordinary);
    }
    serviceMotorControl();
}
