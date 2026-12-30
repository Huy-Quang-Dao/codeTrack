// CodeTrack: how a real Unitree G1 keeps its balance while dancing.
// Runs 200 times per second. No neural network.

void balance(Leg& leg, const State& s) {
  // 1. Ankles: push the body back over the feet
  double pitch = 0.127 * s.lean.y      // leaning forward / back?
               + 0.012 * s.leanRate.y  // how fast?
               + 2.528 * s.offset.x    // body off its place over the feet?
               + 0.395 * s.velocity.x; // body drifting?

  double roll  = 0.350 * s.lean.x      // same idea, left / right
               + 0.020 * s.leanRate.x
               - 1.000 * s.offset.y
               - 0.345 * s.velocity.y;

  leg.anklePitch += clamp(pitch, -0.24, 0.24) - 0.007;
  leg.ankleRoll  += clamp(roll,  -0.15, 0.15);

  // 2. Hips: bring the torso upright with the dance
  leg.hipPitch += 0.259 * s.lean.y + 0.013 * s.leanRate.y;
  leg.hipRoll  += 0.300 * s.lean.x + 0.020 * s.leanRate.x;
}

// Each leg starts from the dance pose, then gets these small corrections.
// Not shown: yaw correction, feedforward torque, smoothing, safety checks.
