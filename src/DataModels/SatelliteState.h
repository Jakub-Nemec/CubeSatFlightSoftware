#pragma once

#include "Math/Vector3.h"
#include "Math/Quaternion.h"
#include "Common/Types.h"

namespace cubesat {

// Complete kinematic and dynamic state of the spacecraft at one instant.
// All quantities are strongly typed by reference frame.
struct SatelliteState {
    // Orbital state (ECI frame)
    Vector3<InertialFrame> position;         // [m]
    Vector3<InertialFrame> velocity;         // [m/s]

    // Attitude: rotation from Body frame to Inertial frame.
    //   v_inertial = attitude.rotate(v_body)
    Quaternion<BodyFrame, InertialFrame> attitude;

    // Angular velocity of body frame w.r.t. inertial, expressed in body frame [rad/s]
    Vector3<BodyFrame> angularVelocity;

    // Simulation time [s]
    double time{0.0};

    SatelliteState() = default;
    SatelliteState(Vector3<InertialFrame> pos,
                   Vector3<InertialFrame> vel,
                   Quaternion<BodyFrame, InertialFrame> att,
                   Vector3<BodyFrame> omega,
                   double t = 0.0)
        : position(pos), velocity(vel), attitude(att),
          angularVelocity(omega), time(t) {}
};

}  // namespace cubesat
