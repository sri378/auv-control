"""Verify the replay in Chrome and optionally capture its README animation."""
import argparse
import base64
import json
import subprocess
import tempfile
import time
from pathlib import Path
from urllib.request import urlopen

import websocket

ROOT = Path(__file__).resolve().parent
MISSION = json.loads((ROOT / "data/combined_final.json").read_text())


class Chrome:
    def __init__(self, port):
        with urlopen(f"http://127.0.0.1:{port}/json/list", timeout=5) as response:
            page = next(p for p in json.load(response) if p["type"] == "page")
        self.socket = websocket.create_connection(page["webSocketDebuggerUrl"], timeout=12, suppress_origin=True)
        self.sequence = 0

    def send(self, method, **params):
        self.sequence += 1
        self.socket.send(json.dumps(dict(id=self.sequence, method=method, params=params)))
        while True:
            reply = json.loads(self.socket.recv())
            if reply.get("id") == self.sequence:
                if "error" in reply:
                    raise RuntimeError(reply["error"])
                return reply["result"]

    def evaluate(self, expression):
        result = self.send("Runtime.evaluate", expression=expression, returnByValue=True,
                           awaitPromise=True)
        if "exceptionDetails" in result:
            raise RuntimeError(result["exceptionDetails"])
        return result["result"].get("value")

    def viewport(self, width, height, mobile=False):
        self.send("Emulation.setDeviceMetricsOverride", width=width, height=height,
                  deviceScaleFactor=1, mobile=mobile)

    def seek(self, seconds):
        self.evaluate(f"scrub.value={seconds}; scrub.dispatchEvent(new Event('input'));")

    def screenshot(self, path, fmt="png", clip=None):
        options = {"clip": clip, "captureBeyondViewport": True} if clip else {}
        data = self.send("Page.captureScreenshot", format=fmt, fromSurface=True, **options)["data"]
        path.write_bytes(base64.b64decode(data))


def wait_ready(chrome):
    deadline = time.monotonic() + 10
    while not chrome.evaluate("document.body?.dataset.ready === 'true'"):
        if time.monotonic() > deadline:
            raise RuntimeError(chrome.evaluate("document.querySelector('#error')?.textContent"))
        time.sleep(.1)


def select(chrome, element, value):
    chrome.evaluate(f"document.getElementById({json.dumps(element)}).value={json.dumps(value)};"
                    f"document.getElementById({json.dumps(element)}).dispatchEvent(new Event('change'));")
    if element in ("scenario", "architecture", "comparison"):
        wait_ready(chrome)


def verify(chrome):
    chrome.viewport(1120, 860)
    wait_ready(chrome)
    assert chrome.evaluate("document.body.dataset.renderer === 'webgl'")
    assert chrome.evaluate("document.querySelector('.mode').textContent") == "MATLAB · 6-DOF Replay"
    assert chrome.evaluate("document.querySelector('.orientation_gizmo').textContent") == "NED"
    assert chrome.evaluate("document.querySelectorAll('.thruster').length") == 8
    assert chrome.evaluate("rmse.textContent") == f"{MISSION['metrics']['PositionRMSE_m']:.3f} m"
    assert chrome.evaluate("comparison.value === '' && overlay_label.hidden")
    assert chrome.evaluate("Array.from(document.querySelectorAll('#legend span:not([hidden])'), e=>e.textContent).join(',')") == "Reference,Actual,Estimate"
    assert chrome.evaluate("document.querySelectorAll('#metrics dd').length === 1")
    assert "T8 diagnostic prediction" not in chrome.evaluate("event_key.textContent")
    assert chrome.evaluate("!document.body.innerText.includes('Seed 9201') && !document.body.innerText.includes('eval_v1_9201')")
    assert chrome.evaluate("recording_details.textContent.includes('Recorded MATLAB mission') && recording_details.textContent.includes('Seed 9201') && recording_sources.textContent.includes('eval_v1_9201_Combined_final')")
    assert chrome.evaluate("!recording_details.textContent.includes('final-candidate') && !recording_details.textContent.includes('Preregistration')")
    clip = chrome.evaluate("""(() => {
        const r=document.querySelector('#viewport').getBoundingClientRect();
        return {x:r.x,y:r.y,width:r.width,height:r.height,scale:1};
    })()""")
    def scene():
        time.sleep(.12)
        return chrome.send("Page.captureScreenshot",clip=clip,fromSurface=True)["data"]
    single_view = scene()
    select(chrome,"comparison","historical")
    assert chrome.evaluate("!overlay_label.hidden && overlay_label.textContent === 'Baseline'")
    assert scene() != single_view
    for asset, selector in [("combined_final", ".primary_series"), ("combined_historical", ".secondary_series")]:
        run = json.loads((ROOT / "data" / (asset+".json")).read_text())
        metrics = chrome.evaluate(f"document.querySelector('#metrics {selector} dd').textContent")
        for metric in ("PositionRMSE_m", "PositionPostOnsetRMSE_m"):
            assert f"{run['metrics'][metric]:.3f} m" in metrics
    assert "0.24 m" in chrome.evaluate("guide_text.textContent")
    assert chrome.evaluate("play.textContent") == "Play mission"
    assert chrome.evaluate("fault.textContent") == "No fault yet"
    assert chrome.evaluate("shadow.textContent") == "No prediction yet"
    assert chrome.evaluate("document.querySelectorAll('#event_key .upcoming').length") == 3
    assert "T8 diagnostic prediction" in chrome.evaluate("event_key.textContent")
    assert "T6 diagnostic prediction" in chrome.evaluate("event_key.textContent")
    assert "Actual fault · T2" in chrome.evaluate("event_key.textContent")
    assert chrome.evaluate("mission.textContent === 'Matched recorded runs'")
    assert "StageAGuarded" in chrome.evaluate("architecture_technical.textContent")
    assert "15-state ESKF" in chrome.evaluate("architecture_technical.textContent")
    assert "eval_v1_9201_Combined_historical" in chrome.evaluate("recording_sources.textContent")
    assert "SHA-256" in chrome.evaluate("recording_sources.textContent")
    chrome.evaluate("document.querySelector('#simulation_intro details summary').click()")
    assert chrome.evaluate("document.querySelector('#simulation_intro details').open")
    chrome.evaluate("document.querySelector('#simulation_intro details summary').click()")
    mark_labels = chrome.evaluate("Array.from(document.querySelectorAll('#markers .latch'),e=>e.title)")
    assert any("Final controller · T6" in label and "2.60 s" in label for label in mark_labels)
    assert any("Baseline · T8" in label and "2.80 s" in label for label in mark_labels)
    chrome.evaluate("document.querySelector('#markers .latch').focus()")
    chrome.send("Input.dispatchKeyEvent", type="keyDown", key="Enter", code="Enter", windowsVirtualKeyCode=13, text="\r")
    chrome.send("Input.dispatchKeyEvent", type="keyUp", key="Enter", code="Enter", windowsVirtualKeyCode=13)
    assert chrome.evaluate("Number(scrub.value)") == 2.6
    assert chrome.evaluate("document.querySelectorAll('#event_key .upcoming').length") == 2
    assert "Diagnostic prediction: T6" in chrome.evaluate("guide_title.textContent")
    assert chrome.evaluate("shadow.textContent") == "T6 incorrectly flagged at 2.60 s"
    assert chrome.evaluate("detector_title.textContent") == "Fault diagnosis (monitoring only)"
    assert chrome.evaluate("shadow.title") == "False alarm before fault onset"
    assert chrome.evaluate("""(async () => {
        const {diagnosticText, diagnosticLabels} = await import('./app.js');
        return diagnosticText(2,16,'correct isolation') === 'T2 correctly flagged at 16.00 s' &&
            diagnosticLabels['correct isolation'] === 'Correct fault isolation' &&
            diagnosticText(5,16,'wrong isolation') === 'T5 incorrectly flagged at 16.00 s' &&
            diagnosticLabels['missed isolation'] === 'Fault not identified';
    })()""")
    assert all("False alarm before fault onset" in label for label in mark_labels)
    assert chrome.evaluate("document.querySelector('.thruster.warning span').textContent") == "T6"
    assert chrome.evaluate("document.querySelectorAll('#metrics dd').length") == 2
    chrome.seek(0)
    select(chrome,"comparison","")
    assert chrome.evaluate("overlay_label.hidden && document.querySelectorAll('#metrics dd').length===1 && document.querySelectorAll('#markers .latch').length===1")
    assert "T8 diagnostic prediction" not in chrome.evaluate("event_key.textContent")
    assert scene() == single_view
    select(chrome,"comparison","historical")
    assert chrome.evaluate("document.querySelector('#markers .fault').getAttribute('aria-label').includes('15.00 s')")
    chrome.seek(1)
    assert "initial position offset" in chrome.evaluate("guide_text.textContent")
    chrome.seek(14.995)
    assert chrome.evaluate("document.querySelectorAll('.thruster.failed').length") == 0
    chrome.seek(15)
    assert "70% thrust loss at 15.00 s" in chrome.evaluate("fault.textContent")
    assert chrome.evaluate("document.querySelector('.thruster.failed span').textContent") == "T2"
    assert "15.00 s" in chrome.evaluate("guide_title.textContent")
    assert "without using the detector" in chrome.evaluate("guide_text.textContent")
    chrome.seek(40)
    assert chrome.evaluate("guide_title.textContent") == "Mission complete"
    assert "individual recorded missions" in chrome.evaluate("guide_text.textContent")
    chrome.seek(18)
    frame = MISSION["time"].index(18)
    bar = MISSION["produced"][frame][1]
    assert chrome.evaluate("document.querySelectorAll('.thrust_value')[1].textContent") == f"{bar:.1f} N"
    error = MISSION["tracking_error"][frame]
    assert f"{error:.3f} m" in chrome.evaluate("document.querySelector('#current_error').textContent")
    assert chrome.evaluate("depth.textContent") == f"{MISSION['actual'][frame][2]:.2f} m"
    for axis,label,recorded in zip("uvw",("Forward","Sideways","Downward"),MISSION["velocity"][frame]):
        value = 0 if abs(recorded) < .005 else recorded
        assert chrome.evaluate(f"document.getElementById('velocity_{axis}').textContent") == f"{value:.2f} m/s"
        assert label in chrome.evaluate(f"document.getElementById('velocity_{axis}').previousElementSibling.textContent")
    geometry = json.dumps(MISSION["thrusters"])
    assert chrome.evaluate(f"""(async () => {{
      const {{ned,signedThrust,loadVehicle}} = await import('./vehicle.js');
      const g = {geometry};
      const model = await loadVehicle(g);
      if (model.pods.length !== 8 || !model.cables.isMesh) return false;
      return g.position.every((r,i) => {{
        const d = g.direction[i];
        const f = signedThrust(d,-2);
        const m = ned(g.allocation.slice(3).map(row => row[i]));
        return f.distanceTo(ned(d).multiplyScalar(-2)) < 1e-14 &&
          ned(r).cross(ned(d)).distanceTo(m) < 1e-14 &&
          signedThrust(d,0).lengthSq() === 0;
      }});
    }})()""")
    angles = json.dumps(MISSION["orientation"][frame])
    assert chrome.evaluate(f"""(async () => {{
      const {{ned, attitude}} = await import('./vehicle.js');
      const [r, p, y] = {angles};
      const forward = ned([1, 0, 0]).applyQuaternion(attitude([r, p, y]));
      return ned([2, 3, 4]).toArray().join(',') === '2,-4,3' &&
        forward.distanceTo(ned([Math.cos(y)*Math.cos(p), Math.sin(y)*Math.cos(p), -Math.sin(p)])) < 1e-12;
    }})()""")
    before = chrome.send("Page.captureScreenshot")["data"]
    chrome.evaluate("document.querySelector('#viewport canvas').dispatchEvent(new WheelEvent('wheel',{deltaY:-120,cancelable:true}))")
    assert chrome.send("Page.captureScreenshot")["data"] != before
    chrome.evaluate("play.click()")
    time.sleep(.3)
    assert chrome.evaluate("Number(scrub.value)") > 18
    chrome.evaluate("play.click()")
    paused = chrome.evaluate("Number(scrub.value)")
    time.sleep(.15)
    assert chrome.evaluate("Number(scrub.value)") == paused
    chrome.evaluate("restart.click()")
    assert chrome.evaluate("Number(scrub.value)") == 0
    chrome.evaluate("follow.click(); arrows.click()")
    assert chrome.evaluate("follow.checked && arrows.checked")
    select(chrome,"speed","4")
    chrome.evaluate("play.click()")
    deadline = time.monotonic() + 2
    while chrome.evaluate("Number(scrub.value)") <= .7 and time.monotonic() < deadline:
        time.sleep(.08)
    assert chrome.evaluate("Number(scrub.value)") > .7
    chrome.evaluate("restart.click()")
    select(chrome,"scenario","Transport")
    select(chrome,"architecture","arrival")
    select(chrome,"comparison","replay")
    assert chrome.evaluate("scenario.selectedOptions[0].textContent === 'Delayed sensors'")
    assert "arrives late or goes missing" in chrome.evaluate("scenario_summary.textContent")
    assert "Scoring window 15–40 s RMSE" in chrome.evaluate("metrics.textContent")
    assert "Post-fault" not in chrome.evaluate("metrics.textContent")
    assert chrome.evaluate("document.querySelectorAll('#markers .fault').length") == 0
    chrome.seek(3.6)
    assert "no injected fault" in chrome.evaluate("guide_text.textContent")
    assert chrome.evaluate("shadow.textContent") == "T1 incorrectly flagged at 3.60 s"
    assert chrome.evaluate("shadow.title") == "False alarm"
    assert chrome.evaluate("""(() => {
        const prototype=CanvasRenderingContext2D.prototype;
        const stroke=prototype.stroke;
        const colors=[];
        prototype.stroke=function(...args) {
          if(this.canvas.id==='chart') colors.push(this.strokeStyle);
          return stroke.apply(this,args);
        };
        try { scrub.dispatchEvent(new Event('input')); }
        finally { prototype.stroke=stroke; }
        return colors.includes('#166b62') && colors.includes('#724487') &&
          getComputedStyle(document.querySelector('#metrics .primary_series strong')).color === 'rgb(22, 107, 98)' &&
          getComputedStyle(document.querySelector('#metrics .secondary_series strong')).color === 'rgb(114, 68, 135)';
    })()""")
    assert chrome.evaluate("overlay_label.textContent.includes('Acquisition-time replay')")
    assert chrome.evaluate("fault.textContent") == "No injected fault"
    select(chrome,"scenario","Healthy")
    assert chrome.evaluate("scenario.selectedOptions[0].textContent === 'Normal operation'")
    assert "no injected thruster fault" in chrome.evaluate("scenario_summary.textContent")
    assert chrome.evaluate("document.querySelectorAll('#markers button').length") == 0
    select(chrome,"comparison","historical")
    assert chrome.evaluate("document.querySelectorAll('#metrics dd').length") == 2
    chrome.evaluate("geometry_mode.click()")
    assert chrome.evaluate("document.body.dataset.mode") == "geometry"
    assert chrome.evaluate("document.querySelectorAll('#geometry_rows tr').length") == 8
    for preset in ("top","front","side","iso"):
        select(chrome,"preset",preset)
        assert chrome.evaluate("document.querySelectorAll('.pod_label:not([hidden])').length") == 8
    select(chrome,"layout","true")
    assert "recorded mounts" in chrome.evaluate("layout_note.textContent")
    chrome.evaluate("document.querySelectorAll('.pod_label')[4].click()")
    assert "T5 · vertical" in chrome.evaluate("thruster_name.textContent")
    assert chrome.evaluate("document.querySelectorAll('.motion_key li').length") == 6
    chrome.evaluate("how_mode.click()")
    assert not chrome.evaluate("how_view.hidden")
    assert chrome.evaluate("document.querySelectorAll('#loop_steps button').length") == 8
    chrome.evaluate("document.querySelectorAll('#loop_steps button')[5].click()")
    assert "pressure sensor" in chrome.evaluate("component_text.textContent")
    assert "Final evaluation · 30 matched trials per condition" in chrome.evaluate("document.querySelector('.findings').textContent")
    assert "Sensitivity study · 20 matched trials" in chrome.evaluate("document.querySelector('.findings').textContent")
    chrome.viewport(390,844,mobile=True)
    time.sleep(.2)
    assert chrome.evaluate("document.documentElement.scrollWidth") == 390
    chrome.evaluate("mission_mode.click()")
    select(chrome,"scenario","Combined")
    chrome.viewport(390, 844, mobile=True)
    time.sleep(.15)
    assert chrome.evaluate("document.documentElement.scrollWidth") == 390
    chrome.viewport(1120, 860)
    print("PASS visitor introduction, scenarios and architectures, source metrics and chart colors, guided events, playback, geometry and layouts, component explanations and narrow screens.")


def verify_presentation(chrome):
    chrome.viewport(1120, 860)
    wait_ready(chrome)
    assert chrome.evaluate("document.body.dataset.renderer === 'webgl'")
    select(chrome,"comparison","historical")
    chrome.seek(18)
    original_error = chrome.evaluate("document.querySelector('#current_error').textContent")
    assert "Baseline" in chrome.evaluate("document.querySelector('#current_error .secondary_series').title")
    assert "70% thrust loss at 15.00 s" in chrome.evaluate("fault.textContent")
    chrome.evaluate("geometry_mode.click()")
    assert chrome.evaluate("!geometry_details.hidden && document.body.dataset.mode === 'geometry'")
    assert chrome.evaluate("parseFloat(getComputedStyle(document.querySelector('#vehicle_intro h1')).fontSize) < 28")
    select(chrome,"preset","top")
    assert chrome.evaluate("layout.value") == "true"
    true_layout = chrome.evaluate("Array.from(document.querySelectorAll('.pod_leader'),x=>x.style.left+':'+x.style.top)")
    assert chrome.evaluate("document.querySelector('.orientation_gizmo').textContent") == "XYZ"
    chrome.evaluate("pod_labels.click()")
    assert chrome.evaluate("document.querySelectorAll('.pod_label:not([hidden])').length === 0")
    chrome.evaluate("pod_labels.click()")
    assert chrome.evaluate("document.querySelectorAll('.pod_label:not([hidden])').length === 8")
    select(chrome,"layout","schematic")
    schematic = chrome.evaluate("Array.from(document.querySelectorAll('.pod_leader'),x=>x.style.left+':'+x.style.top)")
    select(chrome,"layout","true")
    assert all(a != b for a,b in zip(schematic,true_layout))
    assert "recorded mounts" in chrome.evaluate("layout_note.textContent")
    geometry = json.dumps(MISSION["thrusters"])
    assert chrome.evaluate(f"""(async () => {{
      const {{displayMount,ned}} = await import('./vehicle.js');
      const g = {geometry};
      return g.position.every((p,i) =>
        displayMount(p,g.direction[i],false).equals(ned(p)) &&
        !displayMount(p,g.direction[i],true).equals(ned(p)));
    }})()""")
    chrome.evaluate("document.querySelectorAll('.pod_label')[4].click()")
    assert chrome.evaluate("thruster_name.textContent") == "T5 · vertical"
    assert chrome.evaluate("thruster_mount.textContent") == "0.45 / 0.30 / 0.00"
    chrome.evaluate("document.querySelectorAll('.pod_label')[0].dispatchEvent(new MouseEvent('mouseenter'))")
    assert chrome.evaluate("thruster_name.textContent") == "T1 · horizontal"
    chrome.evaluate("document.querySelectorAll('.pod_label')[0].dispatchEvent(new MouseEvent('mouseleave'))")
    assert chrome.evaluate("thruster_name.textContent") == "T5 · vertical"

    for layout in ("true","schematic"):
        select(chrome,"layout",layout)
        for preset in ("top","front","side","iso"):
            select(chrome,"preset",preset)
            assert chrome.evaluate("""(() => {
                const a=[...document.querySelectorAll('.pod_label:not([hidden])')].map(x=>x.getBoundingClientRect());
                return a.length===8 && a.every((v,i)=>a.slice(i+1).every(w=>
                    v.right<=w.left || w.right<=v.left || w.bottom<=v.top || v.bottom<=w.top));
            })()"""), (layout,preset)
    select(chrome,"preset","top")
    point = chrome.evaluate("""(() => {
        const viewport=document.getElementById('viewport').getBoundingClientRect();
        const leader=document.querySelectorAll('.pod_leader')[1];
        return [viewport.left+parseFloat(leader.style.left),viewport.top+parseFloat(leader.style.top)];
    })()""")
    for event in ("mousePressed","mouseReleased"):
        chrome.send("Input.dispatchMouseEvent",type=event,x=point[0],y=point[1],button="left",clickCount=1)
    assert chrome.evaluate("thruster_name.textContent") == "T2 · horizontal"
    chrome.viewport(390,844,mobile=True)
    time.sleep(.15)
    assert chrome.evaluate("document.documentElement.scrollWidth") == 390
    chrome.viewport(1120,860)
    chrome.evaluate("mission_mode.click()")
    assert chrome.evaluate("document.querySelector('#current_error').textContent") == original_error
    assert chrome.evaluate("Number(scrub.value)") == 18
    print("PASS compact heading, eight non-overlapping leader labels in all views/layouts, exact true mounts, hover and mesh inspection, mobile width, unchanged replay time and overlay telemetry.")


def review(chrome):
    chrome.send("Page.reload")
    wait_ready(chrome)
    output = ROOT / "assets" / "review"
    output.mkdir(exist_ok=True)
    for width,height in ((1440,900),(1920,1080)):
        chrome.viewport(width,height)
        chrome.evaluate("mission_mode.click(); window.scrollTo(0,0)")
        select(chrome,"scenario","Combined")
        select(chrome,"architecture","final")
        select(chrome,"comparison","historical")
        chrome.seek(23)
        time.sleep(.15)
        assert chrome.evaluate("scrub.value==='23' && guide_title.textContent.includes('15.00 s')")
        assert chrome.evaluate("playback_strip.getBoundingClientRect().bottom<=innerHeight && chart.getBoundingClientRect().bottom<playback_strip.getBoundingClientRect().top")
        chrome.screenshot(output / f"combined_{width}x{height}.png")
        select(chrome,"scenario","Transport")
        select(chrome,"architecture","arrival")
        select(chrome,"comparison","replay")
        chrome.seek(23)
        time.sleep(.15)
        assert chrome.evaluate("architecture.value==='arrival' && comparison.value==='replay'")
        chrome.screenshot(output / f"transport_{width}x{height}.png")
        chrome.evaluate("geometry_mode.click()")
        select(chrome,"preset","iso")
        select(chrome,"layout","schematic")
        time.sleep(.15)
        assert chrome.evaluate("document.querySelectorAll('.pod_label:not([hidden])').length===8")
        chrome.screenshot(output / f"vehicle_{width}x{height}.png")
    print("Captured six review screenshots at 1440×900 and 1920×1080.")


def capture_views(chrome, output):
    output.mkdir(parents=True, exist_ok=True)
    for width, height in [(1440, 900), (1920, 1080)]:
        chrome.viewport(width, height)
        chrome.evaluate("mission_mode.click()")
        select(chrome, "scenario", "Combined")
        select(chrome, "architecture", "final")
        select(chrome, "comparison", "historical")
        chrome.seek(23)
        time.sleep(.2)
        chrome.screenshot(output / f"mission_{width}x{height}.png")
        chrome.evaluate("geometry_mode.click()")
        select(chrome, "layout", "true")
        select(chrome, "preset", "iso")
        time.sleep(.2)
        chrome.screenshot(output / f"vehicle_{width}x{height}.png")


def capture_mission(chrome, output):
    output.mkdir(parents=True, exist_ok=True)
    chrome.viewport(1440, 900)
    chrome.send("Page.reload")
    wait_ready(chrome)
    chrome.evaluate("mission_mode.click(); restart.click()")
    select(chrome, "scenario", "Combined")
    select(chrome, "architecture", "final")
    select(chrome, "comparison", "historical")
    select(chrome, "speed", "1")
    chrome.evaluate("if (!arrows.checked) arrows.click()")
    for camera in ("overview", "follow"):
        enabled = str(camera == "follow").lower()
        chrome.evaluate(f"if (follow.checked !== {enabled}) follow.click()")
        for seconds in (0, 20, 40):
            chrome.seek(seconds)
            assert chrome.evaluate("Number(scrub.value)") == seconds
            time.sleep(.15)
            chrome.screenshot(output / f"mission_{camera}_{seconds:02d}s.png")


def record(chrome):
    assets = ROOT / "assets"
    chrome.viewport(1120, 960)
    time.sleep(.2)
    chrome.seek(23)
    height = chrome.send("Page.getLayoutMetrics")["cssContentSize"]["height"]
    clip = dict(x=0,y=0,width=1120,height=height,scale=1)
    chrome.screenshot(assets / "mission_preview.png", clip=clip)
    with tempfile.TemporaryDirectory(prefix="auv-frames-") as folder:
        target = Path(folder)
        for i in range(200):
            chrome.seek(40*i/199)
            chrome.screenshot(target / f"frame_{i:03d}.jpg", "jpeg", clip=clip)
        subprocess.run([
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
            "-framerate", "10", "-i", str(target / "frame_%03d.jpg"),
            "-filter_complex_threads", "1", "-filter_complex",
            "scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=80[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle",
            "-loop", "0", str(assets / "mission_replay.gif"),
        ], check=True)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port", type=int, default=9228, help="Chrome DevTools port")
    cli.add_argument("--url", default="http://127.0.0.1:8765/")
    cli.add_argument("--record", action="store_true")
    cli.add_argument("--screenshots", type=Path)
    cli.add_argument("--mission-screenshots", type=Path)
    cli.add_argument("--review", action="store_true", help="Capture both desktop design review sizes")
    cli.add_argument("--geometry", action="store_true")
    cli.add_argument("--presentation", action="store_true", help="Test only the layout and inspection refinement")
    args = cli.parse_args()
    chrome = Chrome(args.port)
    chrome.send("Page.navigate", url=args.url)
    (verify_presentation if args.presentation else verify)(chrome)
    if args.mission_screenshots:
        capture_mission(chrome,args.mission_screenshots)
    if args.screenshots:
        capture_views(chrome,args.screenshots)
    if args.review:
        review(chrome)
    if args.geometry:
        chrome.evaluate("geometry_mode.click()")
        select(chrome,"layout","schematic")
        for preset in ("top","iso"):
            select(chrome,"preset",preset)
            time.sleep(.15)
            chrome.screenshot(ROOT / "assets" / f"geometry_{preset}.png")
    if args.record:
        chrome.send("Page.reload")
        verify_ready = "document.body?.dataset.ready === 'true'"
        for _ in range(100):
            if chrome.evaluate(verify_ready):
                break
            time.sleep(.1)
        record(chrome)


if __name__ == "__main__":
    main()
