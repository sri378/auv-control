import * as THREE from './vendor/three.module.min.js';
import {GLTFLoader} from './vendor/GLTFLoader.js';
import {RoomEnvironment} from './vendor/RoomEnvironment.js';
import {Line2} from './vendor/Line2.js';
import {LineGeometry} from './vendor/LineGeometry.js';
import {LineMaterial} from './vendor/LineMaterial.js';

export const ned = ([n, e, d]) => new THREE.Vector3(n, -d, e);
const unitX = new THREE.Vector3(1, 0, 0);
const unitY = new THREE.Vector3(0, 1, 0);
const axes = [unitX, new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, -1, 0)];

export function attitude([roll, pitch, yaw]) {
    const [qx, qy, qz] = [roll, pitch, yaw].map((a, i) =>
        new THREE.Quaternion().setFromAxisAngle(axes[i], a));
    return qz.multiply(qy).multiply(qx);
}

export function signedThrust(direction, thrust) {
    return ned(direction).multiplyScalar(thrust);
}

export function displayMount(position, direction, schematic) {
    const mount = ned(position);
    if (schematic) {
        const horizontal = Math.abs(direction[2]) < .5;
        const fore = Math.sign(position[0]);
        const side = Math.sign(position[1]);
        mount.x += fore*(horizontal ? .08 : -.09);
        mount.y += (horizontal ? .045 : -.075) + fore*.04 + side*.034;
        mount.z += side*(horizontal ? .095 : -.065);
    }
    return mount;
}

export async function loadVehicle(geometry) {
    const url = new URL('./assets/auv_model.glb',import.meta.url);
    const {scene} = await new GLTFLoader().loadAsync(url.href);
    const body = scene.getObjectByName('AUV_Control_mechanical_preview');
    const cables = scene.getObjectByName('Cable_harness');
    if (!body || !cables) throw new Error('Incomplete AUV model');
    const pods = geometry.position.map((position,i) => {
        const pod = body.getObjectByName('T'+(i+1));
        if (!pod) throw new Error('Missing GLB node T'+(i+1));
        const mount = displayMount(position,geometry.direction[i],false);
        const force = unitY.clone().applyQuaternion(pod.quaternion);
        const moment = pod.position.clone().cross(force);
        const rows = geometry.allocation.map(row => row[i]);
        const tolerance = 2e-7;
        if (pod.parent !== body || pod.position.distanceTo(mount) > tolerance ||
                force.distanceTo(ned(rows.slice(0,3))) > tolerance ||
                moment.distanceTo(ned(rows.slice(3))) > tolerance) {
            throw new Error('Model transform differs from recorded geometry for '+pod.name);
        }
        return pod;
    });
    return {scene,pods,cables};
}

function vehicle(geometry, model) {
    const {scene:group,cables} = model;
    const outline = new THREE.RingGeometry(.052,.055,48);
    const highlight = new THREE.MeshBasicMaterial({color:0x217990,side:THREE.DoubleSide,
        depthTest:false,toneMapped:false});
    const pods = model.pods.map((pod,i) => {
        const position = geometry.position[i];
        const direction = geometry.direction[i];
        const mount = displayMount(position,direction,false);
        const separated = displayMount(position,direction,true);
        const color = Math.abs(direction[2]) < .5 ? 0x48cbd6 : 0x9aa8ee;
        pod.userData.thruster = i;
        const shell = [];
        pod.traverse(child => {
            if (child.material?.name === 'T200 black moulded polymer') {
                child.material = child.material.clone();
                shell.push(child.material);
            }
        });
        const selection = new THREE.Mesh(outline,highlight);
        selection.visible = false;
        selection.raycast = () => {};
        selection.renderOrder = 2;
        pod.add(selection);
        const link = new THREE.Line(new THREE.BufferGeometry().setFromPoints([mount,separated]),
            new THREE.LineDashedMaterial({color,transparent:true,opacity:.62,dashSize:.019,gapSize:.012}));
        link.computeLineDistances();
        link.visible = false;
        group.add(link);
        const arrow = new THREE.ArrowHelper(unitY,mount,.3,color,.07,.038);
        arrow.line.material.fog = arrow.cone.material.fog = false;
        group.add(arrow);
        return {pod,shell,selection,mount,separated,link,arrow,color};
    });
    return {group,pods,cables};
}

function trajectory(parent, samples, color, dash = 0) {
    const geometry = new THREE.BufferGeometry().setFromPoints(samples.map(ned));
    const material = dash ? new THREE.LineDashedMaterial({color,dashSize:dash,gapSize:dash*.55})
        : new THREE.LineBasicMaterial({color});
    material.toneMapped = false;
    material.fog = false;
    const line = new THREE.Line(geometry, material);
    if (dash) line.computeLineDistances();
    parent.add(line);
}

function replacePaths(paths, mission, comparison) {
    for (const line of [...paths.children]) {
        line.geometry.dispose();
        line.material.dispose();
        line.removeFromParent();
    }
    const palette = getComputedStyle(document.documentElement);
    const color = name => palette.getPropertyValue(`--trajectory-${name}`).trim();
    trajectory(paths, mission.estimated, color('estimate'), .06);
    trajectory(paths, mission.reference, color('reference'), .27);
    if (comparison) trajectory(paths, comparison.actual, color('baseline'), .14);
    const actual = new LineGeometry().setPositions(mission.actual.flatMap(([n,e,d]) => [n,-d,e]));
    const stroke = new LineMaterial({color:color('actual'),linewidth:1.75,fog:false,toneMapped:false});
    paths.add(new Line2(actual,stroke));
}

function orientationGizmo(element) {
    const ns = 'http://www.w3.org/2000/svg';
    const svg = document.createElementNS(ns,'svg');
    svg.setAttribute('class','orientation_gizmo');
    svg.setAttribute('viewBox','0 0 84 84');
    svg.setAttribute('role','img');
    element.append(svg);
    const axes = [
        [[1,0,0],'X','N','#a73132'],
        [[0,1,0],'Y','E','#21754b'],
        [[0,0,1],'Z','D','#2c559a'],
    ].map(([axis,body,world,color]) => {
        const line = document.createElementNS(ns,'line');
        const text = document.createElementNS(ns,'text');
        line.setAttribute('x1',42);
        line.setAttribute('y1',42);
        line.setAttribute('stroke',color);
        text.setAttribute('fill',color);
        svg.append(line,text);
        return {axis:ned(axis),line,text,body,world};
    });
    return (camera, inspect) => {
        svg.setAttribute('aria-label', inspect
            ? 'Body orientation. X forward, Y starboard, Z down.'
            : 'World orientation. N north, E east, D down.');
        const inverse = camera.quaternion.clone().invert();
        for (const {axis,line,text,body,world} of axes) {
            text.textContent = inspect ? body : world;
            const d = axis.clone().applyQuaternion(inverse);
            line.setAttribute('x2',42+26*d.x);
            line.setAttribute('y2',42-26*d.y);
            const endOn = Math.hypot(d.x,d.y) < .1;
            text.setAttribute('x',42+(endOn ? 9 : 33*d.x));
            text.setAttribute('y',42-(endOn ? -7 : 33*d.y));
            line.setAttribute('opacity',d.z < -.1 ? '.65' : '1');
        }
    };
}

function contactShadow(bounds) {
    const canvas = document.createElement('canvas');
    canvas.width = canvas.height = 64;
    const ctx = canvas.getContext('2d');
    const ink = ctx.createRadialGradient(32,32,3,32,32,31);
    ink.addColorStop(0,'rgba(40,52,65,.32)');
    ink.addColorStop(.55,'rgba(40,52,65,.15)');
    ink.addColorStop(1,'rgba(40,52,65,0)');
    ctx.fillStyle = ink;
    ctx.fillRect(0,0,64,64);
    const size = bounds.getSize(new THREE.Vector3());
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(size.x*1.25,size.z*1.27),
        new THREE.MeshBasicMaterial({map:new THREE.CanvasTexture(canvas),transparent:true,
            depthWrite:false,toneMapped:false}));
    mesh.rotation.x = -Math.PI/2;
    mesh.position.y = bounds.min.y-.004;
    return mesh;
}

export async function createView(element, geometry, selectThruster) {
    const model = await loadVehicle(geometry);
    const scene = new THREE.Scene();
    const missionFog = new THREE.Fog(0x21475d,8,105);
    const studioBackground = new THREE.Color(0xe8edf2);
    const renderer = new THREE.WebGLRenderer({antialias:true,alpha:true});
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1,2));
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    const room = new RoomEnvironment();
    const pmrem = new THREE.PMREMGenerator(renderer);
    scene.environment = pmrem.fromScene(room,.04).texture;
    room.dispose();
    pmrem.dispose();
    element.append(renderer.domElement);
    const updateGizmo = orientationGizmo(element);
    const layer = document.createElement('div');
    layer.className = 'scene_labels';
    element.append(layer);
    const camera = new THREE.PerspectiveCamera(36,1,.04,100);
    const inspection = new THREE.OrthographicCamera(-1,1,1,-1,.02,25);
    const overview = new THREE.Vector3(0,-3.65,2.85);
    let azimuth = .88, polar = 1.04, radius = 10.1;
    let closeRadius = 2.95;
    let options = {labels:true,mode:'mission',preset:'iso',follow:false,arrows:false};
    scene.add(new THREE.HemisphereLight(0xf1f5f6,0x77808a,1.05));
    const key = new THREE.DirectionalLight(0xfff6e9,1.8);
    key.position.set(4,6,3);
    scene.add(key);
    const rim = new THREE.DirectionalLight(0xdce9ff,1.4);
    rim.position.set(2,3,-5);
    scene.add(rim);

    const ocean = new THREE.Group();
    const fill = new THREE.DirectionalLight(0xe5edff,.65);
    fill.position.set(-4,2,1);
    scene.add(fill);
    const bounds = new THREE.Box3().setFromObject(model.scene,true);
    const pad = contactShadow(bounds);
    scene.add(pad);
    const geometryPoints = [];
    model.scene.traverse(object => {
        if (!object.isMesh) return;
        const positions = object.geometry.getAttribute('position');
        for (let i=0;i<positions.count;i+=3) {
            geometryPoints.push(new THREE.Vector3().fromBufferAttribute(positions,i).applyMatrix4(object.matrixWorld));
        }
    });
    const fittedViews = new Map();
    const paths = new THREE.Group();
    ocean.add(paths);
    scene.add(ocean);
    for (const depth of [2,6]) {
        const grid = new THREE.GridHelper(14,7,0x89a5b3,0x6b8496);
        grid.position.set(0,-depth,3);
        grid.material.transparent = true;
        grid.material.opacity = depth === 6 ? .14 : .055;
        ocean.add(grid);
    }
    const {group,pods,cables} = vehicle(geometry,model);
    scene.add(group);
    const podLabels = pods.map((_,i) => {
        const button = document.createElement('button');
        button.className = 'pod_label';
        button.type = 'button';
        button.textContent = 'T'+(i+1);
        button.setAttribute('aria-label','Inspect thruster T'+(i+1));
        const leader = document.createElement('span');
        leader.className = 'pod_leader';
        leader.setAttribute('aria-hidden','true');
        layer.append(leader,button);
        button.addEventListener('mouseenter',() => {
            if (options.mode === 'geometry') selectThruster(i,false);
        });
        button.addEventListener('mouseleave',() => {
            if (options.mode === 'geometry') selectThruster(null,false);
        });
        button.addEventListener('click',() => selectThruster(i,true));
        return {element:button,leader};
    });

    function projected(position, activeCamera, body=false) {
        const at = position.clone();
        if (body) group.localToWorld(at);
        at.project(activeCamera);
        return {
            x:(at.x+1)*element.clientWidth/2,
            y:(1-at.y)*element.clientHeight/2,
            visible:at.z >= -1 && at.z <= 1 && Math.abs(at.x) < .99 && Math.abs(at.y) < .99,
        };
    }

    function placePods(activeCamera, inspect) {
        const visible = inspect ? options.labels : options.follow;
        const sides = [[],[]];
        const w = element.clientWidth;
        const h = element.clientHeight;
        const center = projected(new THREE.Vector3(),activeCamera,true);
        pods.forEach(({pod},i) => {
            const item = podLabels[i];
            const at = projected(pod.position,activeCamera,true);
            item.element.hidden = item.leader.hidden = !visible || !at.visible;
            item.element.tabIndex = inspect ? 0 : -1;
            if (!item.element.hidden) sides[at.x<center.x ? 0 : 1].push({item,at});
        });
        sides.forEach((side,index) => {
            if (!side.length) return;
            side.sort((a,b) => a.at.y-b.at.y);
            const far = index ? Math.max(...side.map(p => p.at.x)) : Math.min(...side.map(p => p.at.x));
            const x = THREE.MathUtils.clamp(far+(index ? 25 : -25),17,w-17);
            let previous = -20;
            side.forEach(({item,at},i) => {
                const y = Math.max(previous+20,THREE.MathUtils.clamp(at.y,15,h-15-20*(side.length-1-i)));
                previous = y;
                const dx = x-at.x;
                const dy = y-at.y;
                item.element.style.left = x+'px';
                item.element.style.top = y+'px';
                Object.assign(item.leader.style,{left:at.x+'px',top:at.y+'px',
                    width:Math.hypot(dx,dy)+'px',transform:`rotate(${Math.atan2(dy,dx)}rad)`});
            });
        });
    }

    function draw() {
        const inspect = options.mode === 'geometry';
        ocean.visible = !inspect;
        pad.visible = inspect;
        scene.background = inspect ? studioBackground : null;
        scene.fog = inspect ? null : missionFog;
        scene.environmentIntensity = inspect ? 1.15 : .82;
        renderer.toneMappingExposure = inspect ? 1.06 : 1.29;
        const activeCamera = inspect ? inspection : camera;
        if (inspect) {
            const presets = {top:[0,3,0],front:[3,0,0],side:[0,0,3],iso:[1.65,1.35,2.8]};
            inspection.up.copy(options.preset === 'top' ? unitX : unitY);
            inspection.position.set(...presets[options.preset]);
            inspection.lookAt(0,0,0);
            for (const {pod,selection} of pods) {
                if (selection.visible) selection.quaternion.copy(pod.quaternion).invert().multiply(inspection.quaternion);
            }
            const aspect = camera.aspect;
            if (!fittedViews.has(options.preset)) {
                const inverse = inspection.quaternion.clone().invert();
                const view = new THREE.Box3();
                const point = new THREE.Vector3();
                for (const sample of geometryPoints) view.expandByPoint(point.copy(sample).applyQuaternion(inverse));
                fittedViews.set(options.preset,view);
            }
            const view = fittedViews.get(options.preset);
            const size = view.getSize(new THREE.Vector3());
            const center = view.getCenter(new THREE.Vector3());
            const span = Math.max(size.x/(1.43*aspect),size.y/1.51) *
                (options.layout === 'schematic' ? 1.22 : 1);
            Object.assign(inspection,{left:center.x-span*aspect,right:center.x+span*aspect,
                bottom:center.y-span,top:center.y+span});
            inspection.updateProjectionMatrix();
        } else {
            const center = options.follow ? group.position : overview;
            const distance = options.follow ? closeRadius : radius;
            camera.position.copy(center).add(new THREE.Vector3().setFromSphericalCoords(distance,polar,azimuth));
            camera.lookAt(center);
        }
        renderer.render(scene,activeCamera);
        updateGizmo(activeCamera,inspect);
        placePods(activeCamera,inspect);
    }

    function resize() {
        const {clientWidth:width,clientHeight:height} = element;
        if (!width || !height) return;
        renderer.setSize(width,height,false);
        camera.aspect = width/height;
        camera.updateProjectionMatrix();
        draw();
    }
    new ResizeObserver(resize).observe(element);
    const canvas = renderer.domElement;
    const ray = new THREE.Raycaster();
    const targets = pods.map(({pod}) => pod);
    canvas.addEventListener('click',event => {
        if (options.mode !== 'geometry') return;
        const bounds = canvas.getBoundingClientRect();
        ray.setFromCamera(new THREE.Vector2(
            2*(event.clientX-bounds.left)/bounds.width-1,1-2*(event.clientY-bounds.top)/bounds.height,
        ),inspection);
        let object = ray.intersectObjects(targets,true)[0]?.object;
        while (object && object.userData.thruster === undefined) object = object.parent;
        if (object) selectThruster(object.userData.thruster,true);
    });
    canvas.addEventListener('pointerdown', e => {
        if (options.mode !== 'geometry') canvas.setPointerCapture(e.pointerId);
    });
    canvas.addEventListener('pointermove', e => {
        if (options.mode === 'geometry' || !canvas.hasPointerCapture(e.pointerId)) return;
        azimuth -= e.movementX*.007;
        polar = THREE.MathUtils.clamp(polar-e.movementY*.007,.16,Math.PI-.16);
        draw();
    });
    canvas.addEventListener('wheel', e => {
        if (options.mode === 'geometry') return;
        e.preventDefault();
        const change = Math.exp(e.deltaY*.001);
        if (options.follow) closeRadius = THREE.MathUtils.clamp(closeRadius*change,1.8,12);
        else radius = THREE.MathUtils.clamp(radius*change,3,30);
        draw();
    },{passive:false});

    return {
        paths: (mission,comparison) => replacePaths(paths,mission,comparison),
        render(frame,next,warning) {
            options = next;
            const inspect = options.mode === 'geometry';
            group.position.copy(inspect ? ned([0,0,0]) : ned(frame.position));
            group.quaternion.identity();
            if (!inspect) group.quaternion.copy(attitude(frame.start)).slerp(attitude(frame.end),frame.blend);

            const schematic = inspect && options.layout === 'schematic';
            cables.visible = !schematic;
            pods.forEach(({pod,shell,selection,mount,separated,link,arrow,color},i) => {
                pod.position.copy(schematic ? separated : mount);
                arrow.position.copy(pod.position);
                link.visible = schematic;
                const selected = inspect && options.thruster === i;
                selection.visible = selected;
                podLabels[i].element.classList.toggle('selected',selected);
                podLabels[i].element.setAttribute('aria-pressed',String(selected));
                podLabels[i].leader.classList.toggle('selected',selected);
                const failed = !inspect && frame.health[i] < .999;
                const wrong = !inspect && warning === i+1;
                const paint = failed ? 0xff656a : wrong ? 0xffbc59 : color;
                for (const material of shell) {
                    material.emissive.setHex(paint);
                    material.emissiveIntensity = failed || wrong ? .48 : 0;
                }
                podLabels[i].element.classList.toggle('failed',failed);
                podLabels[i].element.classList.toggle('warning',wrong);
                const force = signedThrust(geometry.direction[i],inspect ? 1 : frame.produced[i]);
                const length = inspect ? .255 : force.length()*.016;
                arrow.visible = (inspect || options.arrows) && length > 0;
                if (arrow.visible) {
                    arrow.setDirection(force.normalize());
                    arrow.setLength(length,Math.min(.065,length*.38),Math.min(.032,length*.22));
                    arrow.setColor(paint);
                }
            });
            draw();
        },
    };
}
