export const architectures = {
    historical: {
        label: 'Baseline',
        summary: 'Predicts motion from a vehicle model and can redistribute thrust using its detector in faulted runs.',
        technical: 'StageAGuarded uses the 18-state dynamics-driven EKF, health-aware prediction and a diagnostic probe. Its faulted profiles use adaptive allocation.',
    },
    final: {
        label: 'Final controller',
        summary: 'Uses motion sensors and replays late readings at their original time. Integral control corrects persistent tracking error.',
        technical: 'The Stage E selection uses the 15-state IMU-driven ESKF, acquisition-time replay, bounded PI with anti-windup, nominal allocation and zero probe. The detector monitors thruster health without influencing thrust allocation.',
    },
    arrival: {
        label: 'Arrival-time filter',
        summary: 'Applies a delayed position or velocity reading to the time it arrives, as though the vehicle were still there.',
        technical: 'The controlled arrival-time arm uses the same IMU-driven ESKF, controller and nominal allocation as the acquisition-time replay arm.',
    },
    replay: {
        label: 'Acquisition-time replay',
        summary: 'Applies a late reading at the time it was taken, then recomputes navigation forward to the present.',
        technical: 'The controlled replay arm uses the same configuration as the arrival-time arm and admits aiding within its fixed 700 ms history.',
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
    ['Controller', 'The controller compares the target with the estimated motion and requests forces and moments. The final PI controller responds to current error and adds a correction for persistent error. Anti-windup limits that buildup when the thrusters cannot deliver the request.'],
    ['Thrust allocation', 'The allocator divides the requested forces and moments among eight thrusters while respecting thrust and rate limits. The final allocator uses nominal thruster health. The detector monitors thruster health without influencing thrust allocation because it can flag the wrong thruster.'],
    ['Eight thrusters', 'Four fixed horizontal thrusters push forward or sideways and turn the nose. Four vertical thrusters change depth and tilt. The simulator models response lag, thrust limits and loss of effectiveness.'],
    ['Vehicle physics', 'The Fossen marine dynamics model calculates how the vehicle moves through water. It includes inertia, the water carried along with the vehicle, drag, buoyancy and motion relative to the current.'],
    ['Sensors', 'The IMU measures acceleration and rotation. The Doppler velocity log (DVL) measures motion relative to the bottom, the pressure sensor measures depth, and the acoustic USBL system provides position fixes. Those fixes can arrive late.'],
    ['Navigation estimator', 'The error-state Kalman filter (ESKF) uses the IMU to predict motion and the other sensors to correct it. Acquisition-time replay inserts a delayed reading into recent history, then re-applies later steps to bring the estimate up to date.'],
    ['Feedback', 'The controller uses the latest position, orientation and motion estimates for its next decision. Repeating this process closes the loop from the trajectory to the thrusters and back.'],
];
