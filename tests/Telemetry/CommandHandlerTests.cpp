#include <gtest/gtest.h>
#include "Telemetry/CommandHandler.h"
#include "FlightSoftware/ADCSManager.h"
#include "DataModels/CommandData.h"

using namespace cubesat;

TEST(CommandHandler, NOOPSucceeds) {
    FlightLoop::Config cfg;
    ADCSManager adcs{cfg};
    CommandHandler handler{adcs};

    CommandPacket pkt;
    pkt.command.id = CommandId::NOOP;
    EXPECT_TRUE(handler.dispatch(pkt));
    EXPECT_EQ(handler.commandCount(), 1u);
}

TEST(CommandHandler, CountIncrementsPerDispatch) {
    FlightLoop::Config cfg;
    ADCSManager adcs{cfg};
    CommandHandler handler{adcs};

    CommandPacket pkt;
    pkt.command.id = CommandId::NOOP;
    handler.dispatch(pkt);
    handler.dispatch(pkt);
    EXPECT_EQ(handler.commandCount(), 2u);
}

TEST(CommandHandler, ResetFaultCommand) {
    FlightLoop::Config cfg;
    ADCSManager adcs{cfg};
    CommandHandler handler{adcs};

    CommandPacket pkt;
    pkt.command.id = CommandId::RESET_FAULT;
    const bool ok = handler.dispatch(pkt);
    EXPECT_TRUE(ok);
}
