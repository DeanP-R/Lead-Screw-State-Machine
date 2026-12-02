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
    Packet lastRequest;
    uint8_t lastRejection = 0;
    bool requestSeen = false;

    bool recordsRequest(const Packet& packet)
    {
        const auto command = static_cast<Command>(packet.command);
        return command != Command::Ping && command != Command::GetDiagnostic &&
            command != Command::GetStatus;
    }

    void recordRequest(const Packet& packet, uint8_t rejection = 0)
    {
        if (!recordsRequest(packet)) return;
        lastRequest = packet;
        lastRejection = rejection;
        requestSeen = true;
    }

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

    void acknowledgeResult(const Packet& packet, RequestResult result)
    {
        if (result == RequestResult::Accepted) sendAck(packet.sequence);
        else rejectCommand(packet, nackFor(result));
    }
}

void initialiseCommandHandler(uint8_t resetFlags)
{
    resetCause = resetFlags;
    motionSequenceSeen = false;
    lastMotionSequence = 0;
    lastRequest = Packet{};
    lastRejection = 0;
    requestSeen = false;
}

void rejectCommand(const Packet& packet, NackReason reason)
{
    recordRequest(packet, static_cast<uint8_t>(reason));
    sendNack(packet.sequence, reason);
}

void handlePacket(const Packet& packet)
{
    const Command command = static_cast<Command>(packet.command);
    recordRequest(packet);

    const bool startsMotion = command == Command::Home || command == Command::MoveAbsolute ||
        command == Command::MoveRelative || command == Command::StartTracking;
    if (startsMotion && !isNewMotionSequence(packet.sequence))
    {
        rejectCommand(packet, NackReason::Duplicate);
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
                value = 0x020100; // Firmware/protocol 2.1.0, packed as major/minor/patch.
                flags = resetCause;
            }
            else if (packet.value == 18)
            {
                value = lastMotionSequence;
                flags = motionSequenceSeen ? 1 : 0;
            }
            else if (packet.value == 19)
            {
                value = lastRequest.value;
                flags = lastRequest.command;
            }
            else if (packet.value == 20)
            {
                value = lastRequest.sequence;
                flags = requestSeen ? lastRejection : 0xFF;
            }
            else if (packet.value >= 15 && packet.value <= 17)
                value = getCommsCounter(static_cast<uint8_t>(packet.value - 15));
            else if (packet.value < 1 || packet.value > 14 ||
                     !readDiagnostic(static_cast<uint8_t>(packet.value), millis(), value, flags))
            {
                rejectCommand(packet, NackReason::OutOfRange);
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
            acknowledgeResult(packet, confirmHome(packet.sequence, millis()));
            break;
        }

        case Command::Home:
        {
            acknowledgeResult(packet,
                recordMotion(packet, requestHoming(packet.sequence, millis())));

            break;
        }

        case Command::MoveAbsolute:
        {
            acknowledgeResult(packet, recordMotion(packet,
                requestMoveAbsolute(packet.sequence, packet.value, millis())));

            break;
        }

        case Command::MoveRelative:
        {
            acknowledgeResult(packet, recordMotion(packet,
                requestMoveRelative(packet.sequence, packet.value, millis())));

            break;
        }

        case Command::StartTracking:
        {
            acknowledgeResult(packet, recordMotion(packet,
                requestStartTracking(packet.sequence, millis())));

            break;
        }

        case Command::StopTracking:
        {
            acknowledgeResult(packet, requestStopTracking());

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
            else rejectCommand(packet, NackReason::InvalidState);
            break;
        }

        case Command::SetStandoff:
        {
            if (packet.value > 0 && packet.value <= 2000 &&
                setTrackingStandoff(static_cast<uint16_t>(packet.value)))
                sendAck(packet.sequence);
            else rejectCommand(packet, NackReason::OutOfRange);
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
            rejectCommand(packet, NackReason::UnknownCommand);

            break;
        }
    }
}
