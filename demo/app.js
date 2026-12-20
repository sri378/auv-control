import {createView} from './vehicle.js';
import {buildChart, floorIndex, sample} from './playback.js';
import {architectures, components, missionCue, scenarios} from './guide.js';

const el = id => document.getElementById(id);
const name = key => architectures[key].label;

function replaceOptions(element, pairs, selected) {
    element.replaceChildren(...pairs.map(([value,label]) => new Option(label,value,false,value===selected)));
}

function formatVector(vector, digits) {
    return vector.map(v => (Math.abs(v) < .5*10**(-digits) ? 0 : v).toFixed(digits)).join(' / ');
}

function describeMount(geometry,i) {
    const position = formatVector(geometry.position[i],2);
    const direction = geometry.direction[i];
    const horizontal = Math.hypot(...direction.slice(0,2));
    const radians = 180/Math.PI;
    const azimuth = horizontal > 1e-12 ? (Math.atan2(direction[1],direction[0])*radians).toFixed(0)+'°' : '—';
    const depression = (Math.atan2(direction[2],horizontal)*radians).toFixed(0)+'°';
    return {position,direction:formatVector(direction,3),angles:azimuth+' / '+depression,
        group:horizontal > 1e-12 ? 'Horizontal' : 'Vertical'};
}

function fillGeometry(geometry) {
    const rows = geometry.position.map((_,i) => {
        const {position,direction,angles,group} = describeMount(geometry,i);
        const row = document.createElement('tr');
        for (const [j,value] of [
            'T'+(i+1), position, direction, angles, group,
        ].entries()) {
            const cell = document.createElement(j===0 ? 'th' : 'td');
            if (j===0) cell.scope = 'row';
            cell.textContent = value;
            row.append(cell);
        }
        return row;
    });
    el('geometry_rows').replaceChildren(...rows);
}

// display labels
export const diagnosticLabels = {
    'premature latch': 'False alarm before fault onset',
    'false alarm': 'False alarm',
    'wrong isolation': 'Incorrect thruster prediction',
    'correct isolation': 'Correct fault isolation',
    'missed isolation': 'Fault not identified',
    'no latch': 'No prediction',
};

export function diagnosticText(thruster, time, outcome) {
    const description = outcome === 'correct isolation' ? 'correctly flagged' : 'incorrectly flagged';
    return `T${thruster} ${description} at ${time.toFixed(2)} s`;
}

function eventMarkers(missions) {
    const markers = new Map();
    missions.filter(Boolean).forEach((mission,lane) => {
        function add(type,time,text,short = text) {
            const id = type+'|'+time;
            if (!markers.has(id)) markers.set(id,{type,time,lane:type==='fault' ? 0 : lane,labels:[],short:[]});
            const event = markers.get(id);
            event.labels.push(type==='fault' ? 'Actual fault · '+text : name(mission.architecture)+' · '+text);
            const system = name(mission.architecture);
            event.short.push(type==='fault' ? 'Actual fault · '+text : system+' · '+short);
        }
        if (mission.fault) add('fault',mission.fault.time,'T'+mission.fault.thruster);
        for (const [time,thruster] of mission.shadow.latch) {
            if (thruster) {
                const label = diagnosticLabels[mission.shadow.outcome];
                add('latch',time,'T'+thruster+' diagnostic prediction · '+label,'T'+thruster+' diagnostic prediction');
            }
        }
    });
    return [...markers.values()].sort((a,b) => a.time-b.time);
}

async function main() {
    const scrub = el('scrub');
    const play = el('play');
    const restart = el('restart');
    const selector = el('architecture');
    const overlay = el('comparison');
    const scenario = el('scenario');
    const cache = new Map();
    let time = 0, duration = 40, previous = null, animation = null, revision = 0;
    let mission, comparison, chart, view;
    let timeline = [];
    const options = {mode:'mission',preset:'iso',follow:false,arrows:false,layout:'true',labels:true,thruster:0};
    let selectedThruster = 0;

    function inspectThruster(index) {
        options.thruster = index;
        const mount = describeMount(initial.thrusters,index);
        el('thruster_name').textContent = `T${index+1} · ${mount.group.toLowerCase()}`;
        el('thruster_mount').textContent = mount.position;
        el('thruster_direction').textContent = mount.direction;
        el('thruster_angles').textContent = mount.angles+' (azimuth / depression)';
        seek(time);
    }

    function load(profile,arm) {
        const key = profile.toLowerCase()+'_'+arm;
        if (!cache.has(key)) {
            cache.set(key,fetch('./data/'+key+'.json').then(response => {
                if (!response.ok) throw new Error('The recorded mission could not be loaded.');
                return response.json();
            }).catch(error => { cache.delete(key); throw error; }));
        }
        return cache.get(key);
    }

    function pause() {
        if (animation !== null) cancelAnimationFrame(animation);
        animation = previous = null;
        play.textContent = 'Play mission';
    }

    function displayMetrics() {
        const rows = [mission,comparison].filter(Boolean).map((run,i) => {
            const term = document.createElement('dt');
            const value = document.createElement('dd');
            const item = document.createElement('div');
            const end = run.time.at(-1);
            term.textContent = name(run.architecture);
            item.className = i ? 'secondary_series' : 'primary_series';
            const headline = document.createElement('strong');
            headline.textContent = run.metrics.PositionRMSE_m.toFixed(3)+' m';
            if (i === 0) headline.id = 'rmse';
            const boundary = document.createElement('span');
            boundary.textContent = `${run.fault ? 'Post-fault' : 'Scoring window'} ${run.evaluation_start}–${end} s RMSE: ${run.metrics.PositionPostOnsetRMSE_m.toFixed(3)} m`;
            value.append(headline,' · Full-mission RMSE 0–'+end+' s',document.createElement('br'),boundary);
            item.append(term,value);
            return item;
        });
        el('metrics').replaceChildren(...rows);
    }

    function seek(value) {
        if (!mission) return;
        time = Math.max(0,Math.min(value,duration));
        const frame = sample(mission,time);
        const other = comparison ? sample(comparison,time).error : null;
        scrub.value = String(time);
        el('clock').value = `${time.toFixed(2)} / ${duration.toFixed(2)} s`;
        el('current_error').textContent = 'At '+time.toFixed(2)+' s';
        const now = [frame.error,other].filter(v => v !== null);
        now.forEach((value,i) => {
            const reading = document.createElement('span');
            reading.className = i ? 'secondary_series' : 'primary_series';
            reading.textContent = value.toFixed(3)+' m';
            reading.title = name(i ? comparison.architecture : mission.architecture);
            el('current_error').append(reading);
        });
        const [title,text] = missionCue(mission,time,comparison);
        if (el('guide_title').textContent !== title) {
            el('guide_title').textContent = title;
            el('guide_text').textContent = text;
        }
        bars.forEach(({row,fill,command,value},i) => {
            const limit = Math.max(mission.thrusters.high[i],-mission.thrusters.low[i]);
            const scale = n => Math.max(0,Math.min(100,50+50*n/limit));
            const pivot = scale(frame.produced[i]);
            fill.style.left = Math.min(50,pivot)+'%';
            fill.style.width = Math.abs(pivot-50)+'%';
            command.style.left = scale(frame.command[i])+'%';
            value.textContent = frame.produced[i].toFixed(1)+' N';
            row.classList.toggle('failed',frame.health[i]<.999);
            row.title = `T${i+1} · command ${frame.command[i].toFixed(1)} N · health ${Math.round(100*frame.health[i])}%`;
        });
        const fault = mission.fault;
        const faulted = Boolean(fault && time >= fault.time);
        el('fault').textContent = faulted
            ? `T${fault.thruster} · ${Math.round(fault.loss*100)}% thrust loss at ${fault.time.toFixed(2)} s`
            : fault ? 'No fault yet' : 'No injected fault';
        el('fault').parentElement.classList.toggle('active',faulted);
        const latch = mission.shadow.latch[floorIndex(mission.shadow.latch,time,e => e[0])];
        const warning = latch?.[1] && mission.shadow.outcome !== 'correct isolation' ? latch[1] : null;
        el('shadow').textContent = latch?.[1]
            ? diagnosticText(latch[1],latch[0],mission.shadow.outcome)
            : time === duration && mission.fault ? diagnosticLabels[mission.shadow.outcome] : 'No prediction yet';
        el('shadow').title = latch?.[1] ? diagnosticLabels[mission.shadow.outcome] : '';
        el('shadow').parentElement.classList.toggle('active',Boolean(warning));
        bars.forEach(({row},i) => row.classList.toggle('warning',warning === i+1));
        el('depth').textContent = frame.position[2].toFixed(2)+' m';
        el('orientation').textContent = formatVector(frame.orientation.map(v => v*180/Math.PI),1)+'°';
        ['u','v','w'].forEach((axis,i) => {
            el('velocity_'+axis).textContent = formatVector([frame.velocity[i]],2)+' m/s';
        });
        timeline.forEach(({event,marker,label,status}) => {
            const upcoming = time < event.time;
            marker.classList.toggle('upcoming',upcoming);
            label.classList.toggle('upcoming',upcoming);
            status.hidden = !upcoming;
        });
        chart(time,frame.error,other);
        view?.render(frame,options,warning);
    }

    async function display(reset) {
        pause();
        document.body.dataset.ready = 'loading';
        const request = ++revision;
        const profile = scenario.value;
        const arm = selector.value;
        try {
            const [active,other] = await Promise.all([
                load(profile,arm), overlay.value ? load(profile,overlay.value) : null,
            ]);
            if (request !== revision) return;
            if (other && (other.seed !== active.seed || other.scenario !== active.scenario)) {
                throw new Error('The selected records are not a matched pair.');
            }
            mission = active;
            comparison = other;
            duration = mission.time.at(-1);
            scrub.max = String(duration);
            el('mission').textContent = comparison ? 'Matched recorded runs' : 'Single recorded run';
            el('scenario_summary').textContent = scenarios[mission.scenario].summary;
            const systems = [mission,comparison].filter(Boolean).map(run => architectures[run.architecture]);
            el('architecture_summary').textContent = systems.map(system => system.label+': '+system.summary).join(' ');
            el('architecture_technical').textContent = systems.map(system => system.technical).join(' ');
            el('guide_title').textContent = '';
            el('recording_details').textContent = `Recorded MATLAB holdout · Seed ${mission.seed} · Scenario ${mission.scenario} · Candidate final-candidate-v1 · Preregistration ccfc874`;
            el('recording_sources').replaceChildren(...[mission,comparison].filter(Boolean).map(run => {
                const source = document.createElement('li');
                source.textContent = `${name(run.architecture)} · ${run.id} · ${run.source} · SHA-256 ${run.source_sha256}`;
                return source;
            }));
            el('detector_title').textContent = mission.shadow.affects_allocation
                ? 'Fault detector · allocation input'
                : 'Fault diagnosis (monitoring only)';
            el('overlay_label').hidden = !comparison;
            el('overlay_label').textContent = comparison ? name(comparison.architecture) : '';
            displayMetrics();
            const events = eventMarkers([mission,comparison]);
            const eventKey = el('event_key');
            eventKey.hidden = events.length === 0;
            timeline = events.map((event,index) => {
                const marker = document.createElement('button');
                marker.type = 'button';
                marker.className = event.type+' lane_'+event.lane;
                marker.style.left = 100*event.time/duration+'%';
                const stamp = event.time.toFixed(2)+' s';
                const description = [...new Set(event.labels)].join(' / ')+' at '+stamp;
                marker.title = description;
                marker.setAttribute('aria-label','Seek to '+description);
                marker.addEventListener('click',() => { pause(); seek(event.time); });
                const label = document.createElement('span');
                label.className = 'event_label '+event.type;
                label.id = 'event_label_'+index;
                marker.setAttribute('aria-describedby',label.id);
                label.append(stamp+' · '+[...new Set(event.short)].join(' / '));
                const status = document.createElement('small');
                status.textContent = 'upcoming';
                label.append(status);
                return {event,marker,label,status};
            });
            el('markers').replaceChildren(...timeline.map(item => item.marker));
            eventKey.replaceChildren(...timeline.map(item => item.label));
            chart = buildChart(el('chart'),mission,comparison,events);
            view?.paths(mission,comparison);
            seek(reset ? 0 : time);
            document.body.dataset.ready = 'true';
            for (const element of [play,restart,scrub]) element.disabled = false;
        } catch (error) {
            if (request === revision) { document.body.dataset.ready = 'error'; showError(error.message); }
        }
    }

    function fillComparison(preferred) {
        const list = scenarios[scenario.value].choices.filter(arm => arm!==selector.value);
        replaceOptions(overlay,[['','Off'],...list.map(arm => [arm,name(arm)])],
            list.includes(preferred) ? preferred : '');
    }

    function setMode(mode) {
        pause();
        options.mode = mode;
        const inspect = mode === 'geometry';
        const replay = mode === 'mission';
        document.body.dataset.mode = mode;
        el('scene_title').textContent = inspect ? 'Thruster geometry' : '3D trajectory';
        el('geometry_mode').setAttribute('aria-pressed',String(inspect));
        el('mission_mode').setAttribute('aria-pressed',String(replay));
        el('how_mode').setAttribute('aria-pressed',String(mode === 'how'));
        for (const id of ['geometry_controls','geometry_details','vehicle_intro']) el(id).hidden = !inspect;
        el('configuration_heading').parentElement.hidden = !inspect;
        for (const id of ['simulation_intro','mission_guide','playback_strip','legend','view_controls']) el(id).hidden = !replay;
        el('how_view').hidden = mode !== 'how';
        document.querySelector('.workspace').hidden = mode === 'how';
        if (mode !== 'how') seek(time);
    }

    function step(now) {
        if (previous !== null) seek(time+(now-previous)/1000*Number(el('speed').value));
        previous = now;
        if (time >= duration) pause();
        else animation = requestAnimationFrame(step);
    }

    const initial = await load('Combined','final');
    fillGeometry(initial.thrusters);
    inspectThruster(0);
    const bars = initial.thrusters.position.map((_,i) => {
        const row = document.createElement('div');
        row.className = 'thruster';
        row.innerHTML = `<span>T${i+1}</span><div class="track" aria-hidden="true"><i class="thrust_fill"></i><i class="command"></i></div><span class="thrust_value"></span>`;
        el('thrusters').append(row);
        return {row,fill:row.querySelector('.thrust_fill'),command:row.querySelector('.command'),
            value:row.querySelector('.thrust_value')};
    });
    try {
        view = await createView(el('viewport'),initial.thrusters,(index,pin) => {
            if (pin) selectedThruster = index;
            inspectThruster(index ?? selectedThruster);
        });
        document.body.dataset.renderer = 'webgl';
    } catch (error) {
        showError('3D rendering is unavailable. Recorded telemetry can still be played.');
        console.warn(error);
    }
    replaceOptions(scenario,Object.entries(scenarios).map(([key,value]) => [key,value.label]),'Combined');
    replaceOptions(selector,scenarios.Combined.choices.map(arm => [arm,name(arm)]),'final');
    fillComparison('');
    await display(true);
    scenario.addEventListener('change',() => {
        const preferred = selector.value;
        const list = scenarios[scenario.value].choices;
        replaceOptions(selector,list.map(arm => [arm,name(arm)]),list.includes(preferred) ? preferred : 'final');
        fillComparison(overlay.value);
        display(true);
    });
    selector.addEventListener('change',() => { fillComparison(overlay.value); display(false); });
    overlay.addEventListener('change',() => display(false));
    el('geometry_mode').addEventListener('click',() => setMode('geometry'));
    el('mission_mode').addEventListener('click',() => setMode('mission'));
    el('how_mode').addEventListener('click',() => setMode('how'));
    const steps = components.map(([title,text],index) => {
        const li = document.createElement('li');
        const button = document.createElement('button');
        button.type = 'button';
        button.textContent = title;
        button.setAttribute('aria-pressed','false');
        function activate() {
            el('component_title').textContent = title;
            el('component_text').textContent = text;
            document.querySelectorAll('#loop_steps button').forEach((b,i) =>
                b.setAttribute('aria-pressed',String(i===index)));
        }
        button.addEventListener('click',activate);
        li.append(button);
        return li;
    });
    el('loop_steps').append(...steps);
    steps[0].firstElementChild.click();
    el('layout').addEventListener('change',event => {
        options.layout = event.target.value;
        el('layout_note').textContent = options.layout === 'true'
            ? 'Pods are centered on their recorded mounts.'
            : 'Render offsets reveal adjacent thrusters.';
        seek(time);
    });
    el('pod_labels').addEventListener('change',event => { options.labels = event.target.checked; seek(time); });
    el('preset').addEventListener('change',event => { options.preset = event.target.value; seek(time); });
    el('follow').addEventListener('change',event => { options.follow = event.target.checked; seek(time); });
    el('arrows').addEventListener('change',event => { options.arrows = event.target.checked; seek(time); });
    play.addEventListener('click',() => {
        if (animation !== null) { pause(); return; }
        if (time >= duration) seek(0);
        play.textContent = 'Pause';
        animation = requestAnimationFrame(step);
    });
    restart.addEventListener('click',() => { pause(); seek(0); });
    scrub.addEventListener('input',() => { pause(); seek(Number(scrub.value)); });
    new ResizeObserver(() => seek(time)).observe(el('chart'));
}

function showError(message) {
    el('error').textContent = message;
    el('error').hidden = false;
}

main().catch(error => showError(error.message));
