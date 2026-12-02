#pragma once

#include "comms.hpp"

void handlePacket(const Packet& packet);
void initialiseCommandHandler(uint8_t resetFlags);
