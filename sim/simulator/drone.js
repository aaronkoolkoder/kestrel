// The real drone in numbers, and where each one comes from.
// Units: kg, m, s, N, rad, V, A. Body axes: x forward, y right, z down (like PX4).
// Motor order (PX4 quad X): 1 front right, 2 rear left, 3 front left, 4 rear right.
(function () {
const K = globalThis.Kestrel = globalThis.Kestrel || {};

K.drone = {
  // Weighed: 1357 g with the drone battery, without water or the pump's own 14500 cell (~20 g).
  mass: 1.357, pumpCell: 0.020,
  arm: 0.1591,                       // F450: motors 225 mm from the middle, 45 deg -> 159 mm each way
  // Resistance to turning (roll, pitch, yaw), kg m2. Roll and pitch: fitted so the simulated hover wobbles
  // like logs 96 and 101 at every frequency from 0.6 to 6 Hz (within ~20%). Yaw: from the yaw response.
  inertia: [0.0135, 0.0135, 0.021],
  // Measured on a photo against the 450 mm frame, so give or take 1 cm.
  legs: 0.19, feet: 0.106,           // m, height of the middle of the drone when it stands, and how far out its feet are (each way)

  motor: {                           // 2212 920 kV with 1045 props and 30 A ESCs
    ke: 60 / (2 * Math.PI * 920),    // V per rad/s, also N m per A (from 920 kV)
    // Fitted together: hover throttle at 9.5-11.2 V (logs 88-100), lift vs stick (63, 72, 74, 82, 88),
    // ~800 g per motor at full throttle on 11.1 V (the motor's data sheet).
    R: 0.17, idle: 0.55,             // ohm (motor + ESC + wires), A to overcome friction
    J: 4.5e-5,                       // kg m2, prop + bell (same fit): the motors need ~50 ms to react
    kf: 1.289e-5, kq: 2.79e-7,       // N and N m per (rad/s)^2
    dead: 0.137,                     // ESC ignores the first 13.7% of its 1000-2000 range
    climb: 28,                       // lift lost when climbing: 28 / rotor speed per m/s (~5.5% per m/s in a hover)
    side: 1.67e-4,                   // sideways drag of a prop, N per (rad/s) per (m/s)
    radius: 0.127,
  },
  dragArea: 0.018,                   // m2, frame, battery, tank (estimate)
  twist: [0.0195, 0.008], twistTime: 0.04,   // N m and s: random twisting (gusts, prop wash), same fit

  battery: {                         // 3S 2500 mAh
    capacity: 2.5,                   // Ah
    // Resting voltage per cell. Matches battery 1 over logs 90-100 within ~0.1 V (whole pack).
    ocv: [[0, 3.30], [.05, 3.50], [.1, 3.61], [.2, 3.69], [.3, 3.73], [.4, 3.77], [.5, 3.81],
          [.6, 3.86], [.7, 3.92], [.8, 4.00], [.9, 4.09], [1, 4.20]],
    R0: 0.043, R1: 0.020, tau1: 25,  // ohm for the whole pack: instant sag, slow sag and how slow (s)
    // PX4's current sensor reads ~22% high: battery 1 gave "2841 mAh" in logs 90-100 but holds 2500.
    sensorGain: 1.22,
    electronics: 0.75,               // A for the Pi, Pixhawk, camera, fan, GPS
  },
  packMass: 0.205,                   // kg, the drone battery (typical for this size, not weighed)

  water: {
    full: 0.150,                     // kg (150 ml, estimated by Ryan; lift in log 101 says 150-170 g)
    at: [-0.066, 0.049, 0],          // where it seems to sit: log 101 was 7 mm heavy to the back, 5 to the right
    flow: 0.0055,                    // kg/s (a full tank is just under 30 s of spraying)
    // Spray tests 2026-12-15: 3 cm below at ~2 m, 10 cm at 2.5 m -> 9.9 m/s, 4.9 deg up from level.
    speed: 9.9, up: 4.9, nozzle: [0.067, 0, 0.107],   // nozzle: from the photo
  },
  camera: { tiltDown: 11, hfov: 90, vfov: 73.7, yaw: 0, at: [0.060, 0, 0.0925] },   // measured 2026-12-15, at: from the photo
};

// PX4 settings on the real Pixhawk (v1.16). Only the ones the simulator uses.
K.px4 = {
  PWM_MIN: 1175, PWM_MAX: 2000,
  MC_ROLL_P: 6.5, MC_PITCH_P: 6.5, MC_YAW_P: 2.8, MC_YAW_WEIGHT: 0.4,
  MC_ROLLRATE_P: 0.15, MC_ROLLRATE_I: 0.2, MC_ROLLRATE_D: 0.003, MC_ROLLRATE_MAX: 220,
  MC_PITCHRATE_P: 0.15, MC_PITCHRATE_I: 0.2, MC_PITCHRATE_D: 0.003, MC_PITCHRATE_MAX: 220,
  MC_YAWRATE_P: 0.2, MC_YAWRATE_I: 0.1, MC_YAWRATE_D: 0, MC_YAWRATE_MAX: 200,
  MC_INT_LIM: 0.3, MC_YAW_TQ_CUTOFF: 2, IMU_GYRO_CUTOFF: 40, IMU_DGYRO_CUTOFF: 30,
  MPC_THR_HOVER: 0.5, HTE_THR_RANGE: 0.2, MPC_THR_MIN: 0.12, MPC_THR_MAX: 1, MPC_MANTHR_MIN: 0.08, MPC_THR_XY_MARG: 0.3,
  MPC_XY_P: 0.95, MPC_Z_P: 1, MPC_XY_VEL_P_ACC: 1.8, MPC_XY_VEL_I_ACC: 0.4, MPC_XY_VEL_D_ACC: 0.2,
  MPC_Z_VEL_P_ACC: 4, MPC_Z_VEL_I_ACC: 2, MPC_Z_VEL_D_ACC: 0, MPC_VELD_LP: 5, MPC_XY_VEL_MAX: 12,
  MPC_Z_VEL_MAX_UP: 1, MPC_Z_VEL_MAX_DN: 1.5, MPC_ACC_UP_MAX: 2, MPC_ACC_DOWN_MAX: 3, MPC_ACC_HOR: 3, MPC_JERK_MAX: 8,
  MPC_VEL_MANUAL: 3, MPC_TILTMAX_AIR: 25, MPC_MAN_TILT_MAX: 25, MPC_TILTMAX_LND: 12,
  MPC_MAN_Y_MAX: 150, MPC_MAN_Y_TAU: 0.08, MPC_HOLD_DZ: 0.1, MPC_XY_MAN_EXPO: 0.6, MPC_Z_MAN_EXPO: 0.6, MPC_YAW_EXPO: 0.6,
  MPC_TKO_RAMP_T: 3, MPC_TKO_SPEED: 1, MPC_LAND_SPEED: 0.7, COM_SPOOLUP_TIME: 1, COM_DISARM_LAND: 2,
  COM_RC_STICK_OV: 30, COM_OF_LOSS_T: 1, COM_LOW_BAT_ACT: 2, COM_FAIL_ACT_T: 5,
  BAT_CAPACITY: 2500, BAT_V_CHARGED: 4.2, BAT_V_EMPTY: 3.5, BAT_R_INTERNAL: 0.016, BAT_LOW_THR: 0.4, BAT_CRIT_THR: 0.3,
};
// The battery numbers until 2026-12-22 (log 104). 0.05 is about the whole pack's resistance, but PX4 wants one cell's:
// ~0.017 as its current sensor reads it. 0.016 with a lower "empty" lands in time from any start (battery_test.js).
K.px4OldBattery = { BAT_R_INTERNAL: 0.05, BAT_V_EMPTY: 3.6 };
// The settings the drone had in the logged flights (changed on 2026-12-19, after log 103).
K.px4Before = Object.assign({}, K.px4, {
  PWM_MAX: 1900, MPC_Z_VEL_MAX_UP: 3, MPC_ACC_UP_MAX: 4, MPC_TKO_SPEED: 1.5, MPC_TILTMAX_AIR: 45, MPC_MAN_TILT_MAX: 35,
  MPC_VEL_MANUAL: 10, BAT_V_CHARGED: 4.05, BAT_V_EMPTY: 3.5, BAT_R_INTERNAL: 0.05, BAT_LOW_THR: 0.25, BAT_CRIT_THR: 0.15, COM_LOW_BAT_ACT: 0,
});
})();
