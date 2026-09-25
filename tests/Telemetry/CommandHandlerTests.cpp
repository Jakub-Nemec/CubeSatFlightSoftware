#include <gtest/gtest.h>
#include "Telemetry/CommandHandler.h"
#include "FlightSoftware/ADCSManager.h"
#include "DataModels/CommandData.h"
#include <cmath>
#include <initializer_list>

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

    adcs.injectSensorFault(SensorId::GYRO, true);
    adcs.step();
    ASSERT_TRUE(adcs.faultActive());

    const bool ok = handler.dispatch(pkt);
    EXPECT_TRUE(ok);
    EXPECT_FALSE(adcs.faultActive());
}

namespace {
CommandPacket makeCmd(CommandId id, std::initializer_list<double> params = {}) {
    CommandPacket pkt;
    pkt.command.id = id;
    std::size_t i = 0;
    for (double v : params) pkt.command.params[i++] = v;
    return pkt;
}
}  // namespace

TEST(CommandHandler, SetAdcsModeForcesMode) {
    ADCSManager adcs{FlightLoop::Config{}};
    CommandHandler h{adcs};
    EXPECT_TRUE(h.dispatch(makeCmd(CommandId::SET_ADCS_MODE, {1})));
    EXPECT_EQ(adcs.mode(), ADCSMode::SAFE_MODE);
}

TEST(CommandHandler, SetAdcsModeRejectsInvalidMode) {
    ADCSManager adcs{FlightLoop::Config{}};
    CommandHandler h{adcs};
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::SET_ADCS_MODE, {7})));
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::SET_ADCS_MODE, {-1})));
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::SET_ADCS_MODE, {1.5})));
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::SET_ADCS_MODE, {std::nan("")})));
    EXPECT_EQ(adcs.mode(), ADCSMode::DETUMBLING);
    EXPECT_EQ(h.rejectedCount(), 4u);
}

TEST(CommandHandler, SetTargetAttitudeNormalises) {
    ADCSManager adcs{FlightLoop::Config{}};
    CommandHandler h{adcs};
    EXPECT_TRUE(h.dispatch(makeCmd(CommandId::SET_TARGET_ATT, {2, 0, 0, 2})));
    const auto& q = adcs.loop().targetAttitude();
    EXPECT_NEAR(q.norm(), 1.0, 1e-12);
    EXPECT_NEAR(q.z(), std::sqrt(0.5), 1e-12);
}

TEST(CommandHandler, SetTargetAttitudeRejectsZeroAndNaN) {
    ADCSManager adcs{FlightLoop::Config{}};
    CommandHandler h{adcs};
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::SET_TARGET_ATT, {0, 0, 0, 0})));
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::SET_TARGET_ATT, {std::nan(""), 0, 0, 1})));
    EXPECT_NEAR(adcs.loop().targetAttitude().w(), 1.0, 1e-12);  // unchanged
}

TEST(CommandHandler, DisableAndEnableActuator) {
    ADCSManager adcs{FlightLoop::Config{}};
    CommandHandler h{adcs};
    EXPECT_TRUE(h.dispatch(makeCmd(CommandId::DISABLE_ACTUATOR, {2})));
    EXPECT_FALSE(adcs.loop().actuatorEnabled(2));
    EXPECT_TRUE(h.dispatch(makeCmd(CommandId::ENABLE_ACTUATOR, {2})));
    EXPECT_TRUE(adcs.loop().actuatorEnabled(2));
    EXPECT_TRUE(h.dispatch(makeCmd(CommandId::DISABLE_ACTUATOR, {3})));  // magnetorquer
    EXPECT_FALSE(adcs.loop().actuatorEnabled(3));
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::DISABLE_ACTUATOR, {4})));
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::DISABLE_ACTUATOR, {0.5})));
}

TEST(CommandHandler, UnsupportedOverridesAreRejected) {
    ADCSManager adcs{FlightLoop::Config{}};
    CommandHandler h{adcs};
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::SET_RW_SPEED, {0, 100})));
    EXPECT_FALSE(h.dispatch(makeCmd(CommandId::SET_MTQ_DIPOLE, {0.1, 0, 0})));
    EXPECT_EQ(h.rejectedCount(), 2u);
    EXPECT_EQ(h.commandCount(), 2u);
}
