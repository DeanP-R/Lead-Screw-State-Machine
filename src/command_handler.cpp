#include "command_handler.hpp"

#include "comms.hpp"
#include "encoder.hpp"
#include "state_machine.hpp"
#include "tracking.hpp"

namespace
{
    uint8_t resetCause = 0;
    uint8_t lastMotionSequence = 0;
    bool motionSequenceSeen = false;

    bool isNewMotionSequence(uint8_t sequence)
    {
        const uint8_t delta = sequence - lastMotionSequence;
        return !motionSequenceSeen || (delta != 0 && delta < 128);
    }

    RequestResult recordMotion(const Packet& packet, RequestResult result)
    {
        if (result == RequestResult::Accepted)
        {
            lastMotionSequence = packet.sequence;
            motionSequenceSeen = true;
        }
        return result;
    }
    NackReason nackFor(RequestResult result)
    {
        switch (result)
        {
            case RequestResult::Busy: return NackReason::Busy;
            case RequestResult::NotHomed: return NackReason::NotHomed;
            case RequestResult::OutOfRange: return NackReason::OutOfRange;
            case RequestResult::NotCommissioned: return NackReason::NotCommissioned;
            case RequestResult::SensorInvalid: return NackReason::SensorInvalid;
            default: return NackReason::InvalidState;
        }
    }

    void acknowledgeResult(uint8_t sequence, RequestResult result)
    {
        if (result == RequestResult::Accepted) sendAck(sequence);
        else sendNack(sequence, nackFor(result));
    }
}

void initialiseCommandHandler(uint8_t resetFlags)
{
    resetCause = resetFlags;
    motionSequenceSeen = false;
    lastMotionSequence = 0;
}

void handlePacket(const Packet& packet)
{
    const Command command =
        static_cast<Command>(packet.command);

    const bool startsMotion = command == Command::Home || command == Command::MoveAbsolute ||
        command == Command::MoveRelative || command == Command::StartTracking;
    if (startsMotion && !isNewMotionSequence(packet.sequence))
    {
        sendNack(packet.sequence, NackReason::Duplicate);
        return;
    }

    switch (command)
    {
        case Command::GetDiagnostic:
        {
            int32_t value = 0;
            uint8_t flags = 0;
            if (packet.value == 0)
            {
                value = 0x020000; // Firmware/protocol 2.0.0, packed as major/minor/patch.
                flags = resetCause;
            }
            else if (packet.value == 18)
            {
                value = lastMotionSequence;
                flags = motionSequenceSeen ? 1 : 0;
            }
            else if (packet.value >= 15 && packet.value <= 17)
                value = getCommsCounter(static_cast<uint8_t>(packet.value - 15));
            else if (packet.value < 1 || packet.value > 14 ||
                     !readDiagnostic(static_cast<uint8_t>(packet.value), millis(), value, flags))
            {
                sendNack(packet.sequence, NackReason::OutOfRange);
                break;
            }
            sendPacket(Response::Diagnostic, packet.sequence, value, flags);
            break;
        }
        case Command::Ping:
        {
            renewCommunication(millis());
            sendAck(packet.sequence);
            break;
        }

        case Command::ConfirmHome:
        {
            acknowledgeResult(packet.sequence, confirmHome(packet.sequence, millis()));
            break;
        }

        case Command::Home:
        {
            acknowledgeResult(packet.sequence,
                recordMotion(packet, requestHoming(packet.sequence, millis())));

            break;
        }

        case Command::MoveAbsolute:
        {
            acknowledgeResult(packet.sequence, recordMotion(packet,
                requestMoveAbsolute(packet.sequence, packet.value, millis())));

            break;
        }

        case Command::MoveRelative:
        {
            acknowledgeResult(packet.sequence, recordMotion(packet,
                requestMoveRelative(packet.sequence, packet.value, millis())));

            break;
        }

        case Command::StartTracking:
        {
            acknowledgeResult(packet.sequence, requestStartTracking(
                packet.sequence, millis()));

            break;
        }

        case Command::StopTracking:
        {
            acknowledgeResult(packet.sequence, requestStopTracking());

            break;
        }

        case Command::Stop:
        {
            requestStop();
            sendAck(packet.sequence);
            break;
        }

        case Command::GetStatus:
        {
            sendPacket(Response::Status, packet.sequence, getEncoderPosition(),
                       static_cast<uint8_t>(getLifterState()));

            break;
        }

        case Command::ClearFault:
        {
            if (clearFault()) sendAck(packet.sequence);
            else sendNack(packet.sequence, NackReason::InvalidState);
            break;
        }

        case Command::SetStandoff:
        {
            if (packet.value > 0 && packet.value <= 2000 &&
                setTrackingStandoff(static_cast<uint16_t>(packet.value)))
                sendAck(packet.sequence);
            else sendNack(packet.sequence, NackReason::OutOfRange);
            break;
        }

        case Command::EnableTelemetry:
        {
            setTelemetryEnabled(true);
            sendAck(packet.sequence);
            break;
        }

        case Command::DisableTelemetry:
        {
            setTelemetryEnabled(false);
            sendAck(packet.sequence);
            break;
        }

        default:
        {
            sendNack(
                packet.sequence,
                NackReason::UnknownCommand
            );

            break;
        }
    }
}
