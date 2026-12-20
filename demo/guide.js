export const architectures = {
    historical: {
        label: 'Baseline',
        summary: 'Predicts motion from a vehicle model and can redistribute thrust using its detector in faulted runs.',
        technical: 'The baseline (StageAGuarded) uses an 18-state dynamics-driven EKF, actuator-effectiveness estimates and an identification probe. Its faulted scenarios use effectiveness estimates in thrust allocation.',
    },
    final: {
        label: 'Final controller',
        summary: 'Uses motion sensors and replays late readings at their original time. Integral control corrects persistent tracking error.',
        technical: 'The IMU-driven 15-state ESKF estimates the vehicle state using acquisition-time replay. A bounded PI controller requests forces and moments, and the allocator uses nominal thruster effectiveness without identification excitation. The detector monitors thruster health without influencing thrust allocation.',
    },
    arrival: {
        label: 'Arrival-time filter',
        summary: 'Applies a delayed position or velocity reading to the time it arrives, as though the vehicle were still there.',
        technical: 'Arrival-time fusion uses the same IMU-driven ESKF, controller and nominal allocation as acquisition-time replay.',
    },
    replay: {
        label: 'Acquisition-time replay',
        summary: 'Applies a late reading at the time it was taken, then recomputes navigation forward to the present.',
        technical: 'Replay uses the same estimator and controller as arrival-time fusion and admits aiding within its 700 ms measurement-age limit.',
    },
};

export const scenarios = {
    Healthy: {
        label: 'Normal operation',
        summary: 'Tests path following with nominal models and noisy sensors. There is no injected thruster fault, extra sensor delay, or extra packet loss.',
        choices: ['historical','final'],
    },
    Transport: {
        label: 'Delayed sensors',
        summary: 'Tests navigation when aiding arrives late or goes missing. The plant and thrusters are nominal. A late reading describes where the vehicle was. Compare arrival-time with acquisition-time replay to see the effect of applying it at the right time.',
        choices: ['historical','final','arrival','replay'],
    },
    Combined: {
        label: 'Combined disturbances',
        summary: 'Tests path following with mismatched drag and thruster response, varying current, delayed or lost readings, and a loss of thrust during the descent.',
        choices: ['historical','final'],
    },
};

export const seriesColors = {primary: '#166b62', secondary: '#724487'};

export function missionCue(mission, time, comparison) {
    if (time === 0 && mission.scenario === 'Combined') {
        const start = mission.tracking_error[0].toFixed(2)+' m off the path.';
        return ['Ready to replay', comparison
            ? 'Both runs start '+start+' Play to compare how they track after the fault.'
            : 'The vehicle starts '+start+' Play to follow the descent, or enable Baseline to compare.'];
    }
    const [latch] = mission.shadow.latch;
    const fault = mission.fault;
    if (time >= mission.time.at(-1)) {
        return ['Mission complete', 'Compare each system’s tracking RMSE in the two scoring windows. Lower is closer to the path. These metrics describe individual recorded missions.'];
    }
    if (fault && time >= fault.time) {
        const response = mission.shadow.affects_allocation
            ? ' The baseline can redistribute thrust using its detector estimate.'
            : ' The controller keeps following the path without using the detector to allocate thrust.';
        return [`${fault.time.toFixed(2)} s · T${fault.thruster} loses thrust`,
            `The simulator removes ${Math.round(fault.loss*100)}% of T${fault.thruster} effectiveness.${response}`];
    }
    if (latch && time >= latch[0]) {
        const message = fault ? 'This is a false alarm before fault onset.'
            : 'This is a false alarm in a run with no injected fault.';
        return [`${latch[0].toFixed(2)} s · Diagnostic prediction: T${latch[1]}`, message+
            (mission.shadow.affects_allocation ? '' : ' The flag does not change thrust allocation.')];
    }
    return ['The descent begins', `The simulated robot starts ${mission.tracking_error[0].toFixed(2)} m from the programmed path. Each architecture uses the same initial position offset.`];
}

export const components = [
    ['Reference trajectory', 'A programmed path gives the robot a target position and orientation at each point in the descent.'],
    ['Controller', 'The outer loop converts pose error into target velocity. The inner loop compares target and estimated body velocity and requests forces and moments. Integral action corrects persistent velocity error, and anti-windup limits the integral when allocation cannot deliver the request.'],
    ['Thrust allocation', 'The allocator converts the requested body wrench into eight thruster commands subject to thrust and command-rate limits. It uses nominal effectiveness. The detector monitors thruster health without influencing thrust allocation.'],
    ['Eight thrusters', 'Four fixed horizontal thrusters push forward or sideways and turn the nose. Four vertical thrusters change depth and tilt. The simulator models response lag, thrust limits and loss of effectiveness.'],
    ['Vehicle dynamics', 'The nonlinear six-degree-of-freedom marine model converts produced thrust into vehicle accelerations and motion. It includes rigid-body inertia, added mass, hydrodynamic drag, restoring forces and current.'],
    ['Sensors', 'The IMU measures acceleration and rotation. The Doppler velocity log (DVL) measures motion relative to the bottom, the pressure sensor measures depth, and the acoustic USBL system provides position fixes. Those fixes can arrive late.'],
    ['State estimator', 'The inertial error-state Kalman filter (ESKF) uses IMU measurements to propagate position, velocity and attitude. DVL, depth and USBL correct the estimate. Acquisition-time replay applies delayed observations at acquisition time and recomputes the intervening state history.'],
    ['Vehicle response and feedback', 'The vehicle moves in response to the produced thrust and disturbances. Sensors measure that motion, the estimator updates the state and the controller uses the new estimate to calculate the next wrench request. This closes the feedback loop.'],
];
