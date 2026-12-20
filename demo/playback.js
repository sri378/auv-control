import {seriesColors} from './guide.js';

export function floorIndex(values, time, getTime = n => n) {
    let left = 0;
    let right = values.length;
    while (left < right) {
        const i = (left + right) >>> 1;
        if (getTime(values[i]) <= time) left = i + 1;
        else right = i;
    }
    return left - 1;
}

export function sample(mission, time) {
    const i = Math.max(0, floorIndex(mission.time, time));
    const j = Math.min(i + 1, mission.time.length - 1);
    const span = mission.time[j] - mission.time[i];
    const u = span ? (time - mission.time[i]) / span : 0;
    const mix = (a, b) => a + (b - a) * u;
    return {
        position: mission.actual[i].map((v, axis) => mix(v, mission.actual[j][axis])),
        start: mission.orientation[i], end: mission.orientation[j], blend: u,
        orientation: mission.orientation[i].map((v,k) => {
            const d = mission.orientation[j][k] - v;
            return v + u*Math.atan2(Math.sin(d),Math.cos(d));
        }),
        velocity: mission.velocity[i].map((v,k) => mix(v,mission.velocity[j][k])),
        produced: mission.produced[i].map((v, k) => mission.health[i][k] === mission.health[j][k]
            ? mix(v, mission.produced[j][k]) : v),
        command: mission.command[i],
        health: mission.health[i],
        error: mix(mission.tracking_error[i], mission.tracking_error[j]),
    };
}

export function buildChart(canvas, mission, comparison, events) {
    const ctx = canvas.getContext('2d');
    const maxTime = mission.time.at(-1);
    const maxError = Math.ceil(Math.max(...mission.tracking_error, ...(comparison?.tracking_error ?? [])) * 10) / 10;
    return (time, error, alternate) => {
        const width = canvas.clientWidth;
        const height = canvas.clientHeight;
        const ratio = Math.min(window.devicePixelRatio || 1, 2);
        if (!width || !height) return;
        if (canvas.width !== width * ratio || canvas.height !== height * ratio) {
            canvas.width = width * ratio;
            canvas.height = height * ratio;
        }
        ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
        ctx.clearRect(0, 0, width, height);
        ctx.font = '11px ui-monospace, monospace';
        const x = t => 59 + t / maxTime * (width - 79);
        const y = e => 10 + (1 - e / maxError) * (height - 38);
        for (const tick of [0, maxError/3, 2*maxError/3, maxError]) {
            ctx.fillStyle = '#445666';
            ctx.fillText(tick.toFixed(2) + ' m', 10, y(tick) + 3);
            ctx.strokeStyle = '#dce4eb';
            ctx.beginPath();
            ctx.moveTo(x(0), y(tick));
            ctx.lineTo(x(maxTime), y(tick));
            ctx.stroke();
        }
        for (let tick = 0; tick <= maxTime; tick += 10) {
            ctx.fillText(tick + ' s', Math.min(x(tick)-7, width-22), height-4);
        }
        for (const [series,color] of [
            [comparison,seriesColors.secondary],[mission,seriesColors.primary],
        ]) {
            if (!series) continue;
            ctx.strokeStyle = color;
            ctx.lineWidth = 1.9;
            ctx.beginPath();
            series.time.forEach((t,i) => ctx.lineTo(x(t),y(series.tracking_error[i])));
            ctx.stroke();
        }
        ctx.lineWidth = 1;
        for (const event of events) {
            const upcoming = time < event.time;
            ctx.strokeStyle = upcoming ? '#8495a2' : event.type === 'fault' ? '#a53933' : '#865b18';
            ctx.setLineDash(upcoming || event.type === 'latch' ? [3,3] : []);
            ctx.beginPath();
            ctx.moveTo(x(event.time),y(maxError));
            ctx.lineTo(x(event.time),y(0));
            ctx.stroke();
        }
        ctx.setLineDash([]);
        ctx.strokeStyle = '#455b6b';
        ctx.beginPath();
        ctx.moveTo(x(time),y(maxError));
        ctx.lineTo(x(time),y(0));
        ctx.stroke();
        if (comparison) {
            ctx.fillStyle = seriesColors.secondary;
            ctx.beginPath();
            ctx.arc(x(time),y(alternate),3,0,2*Math.PI);
            ctx.fill();
        }
        ctx.fillStyle = seriesColors.primary;
        ctx.beginPath();
        ctx.arc(x(time), y(error), 3, 0, 2*Math.PI);
        ctx.fill();
    };
}
