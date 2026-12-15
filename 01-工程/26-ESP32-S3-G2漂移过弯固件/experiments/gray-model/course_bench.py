"""Distance-domain small-course replay and synthetic taped corners.

Build the real C controller as a host library. These are sensitivity tests,
not recovered vehicle trajectories. Distances in metres unless marked mm.
"""
import argparse
import csv
import ctypes as c
import json
import tempfile
from math import cos, sin, tan, hypot, radians
from pathlib import Path
from track_bench import Controller

HERE = Path(__file__).resolve().parent
FIXTURE = json.loads((HERE / "course_03.json").read_text())
# Response time, sensor overhang, black tape width, wheel travel scale.
CASES = [(.09, .145, .016, 1.03), (.12, .142, .023, .98),
         (.11, .155, .017, 1.01), (.13, .135, .020, .97)]


def course(scale=1):
    points = [(x / 1000, y / 1000) for x, y in FIXTURE["points"]]
    segments = []
    for (x, y), (u, v) in zip(points, points[1:]):
        length = hypot(u-x, v-y)
        segments.append((scale*x, scale*y, (u-x)/length, (v-y)/length, scale*length))
    return segments


def taped(side):
    # Synthetic diagonal splice, not a measured survey of the big track.
    edges = []
    x = y = 0
    for angle in (0, 90, 180, 270):
        for degrees, length in [(0, 2.7 if angle % 180 == 0 else .92), (12, .136),
                                (24, .12), (36, .12), (45, .38), (56, .135),
                                (68, .14), (79, .15)]:
            yaw = radians(angle+degrees)*side
            u, v = cos(yaw), sin(yaw)
            edges.append((x, y, u, v, length))
            x += length*u
            y += length*v
    return edges


def run(ctrl, edges, duty, tail, mapped, case, shift, ai, preview):
    lag, sensor, width, bias = case
    x, y, yaw = shift-.065, 0, -.01
    ml = mr = servo = desired = drive_l = drive_r = dist = delta = worst = 0
    raw = [0]*5
    blank = gaps = j = steps = 0
    n = len(edges)
    ctrl.prepare(0x18, track_preview_cm=preview)
    if not ctrl.dll.set_course(ctrl.state, FIXTURE["packet"].encode(), mapped, tail):
        raise ValueError("Invalid test profile")
    for ms in range(52000):
        ca, sa = cos(yaw), sin(yaw)
        sx, sy = x + sensor*ca, y + sensor*sa
        a, b, u, v, length = edges[j % n]
        if (sx-a)*u + (sy-b)*v > length:
            j += 1
            a, b, u, v, length = edges[j % n]
        error = (sx-a)*v - (sy-b)*u
        worst = max(worst, abs(error))
        if abs(error) > .14 or j >= 2*n+1:
            break
        mask = 0
        for i in range(8):
            if abs(error - .0095*(i-3.5)*(ca*u+sa*v)) < width/2:
                mask |= 1 << i
        if mask:
            gaps += blank >= 25
            blank = 0
        else:
            blank += 1
        raw[ms % 5] = mask
        if ms % 5 == 4:
            steps += 1
            out = ctrl.step(raw, duty, ai, dist*bias, delta*bias)
            drive_l = 0 if out.brake else .0117*max(0, out.left-2)
            drive_r = 0 if out.brake else .01135*max(0, out.right-2)
            if ms % 20 == 19:
                desired = (.41 if out.steer >= 0 else .51)*out.steer - .084
            dist = delta = 0
        ml += (drive_l-ml)*.001/.066
        mr += (drive_r-mr)*.001/.066
        servo += (desired-servo)*.001/(lag+.001)
        speed = (ml+mr)/2
        turn = speed/.155*tan(servo)
        dist += speed
        delta += .07*turn + .75*(ml-mr)
        yaw += .001*(turn + .20*(ml-mr)/.14)
        x += .001*speed*ca
        y += .001*speed*sa
    return dict(completed=int(j >= 2*n+1 and worst <= .14), gaps=gaps+int(blank >= 25),
                peak_mm=round(worst*1000, 1), elapsed_s=round(ms/1000, 3),
                lock_pct=round(100*ctrl.dll.locked_steps(ctrl.state)/steps, 2),
                drops=ctrl.dll.lock_drops(ctrl.state), tail_ms=5*ctrl.dll.tail_steps(ctrl.state))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=HERE.parents[1] / "main")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--no-ai", action="store_true")
    parser.add_argument("--preview-cm", type=int, default=0)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as temp, args.output.open("w", newline="") as file:
        ctrl = Controller(args.source.resolve(), "course", "gcc", Path(temp),
                          FIXTURE["settings"], course=True)
        ctrl.dll.set_course.argtypes = [c.c_void_p, c.c_char_p, c.c_bool, c.c_bool]
        ctrl.dll.set_course.restype = c.c_bool
        for field in ("locked_steps", "lock_drops", "tail_steps"):
            getattr(ctrl.dll, field).argtypes = [c.c_void_p]
        writer = None
        try:
            for name in ("map03", "scaled", "splice"):
                for duty in (70, 80, 100):
                    for tail in (0, 1):
                        for idx, case in enumerate(CASES):
                            for side in (1, -1):
                                mapped = name == "map03"
                                if name == "splice":
                                    edges, shift = taped(side), .08
                                else:
                                    edges = course(1 if mapped else 1.34)
                                    shift = -.12 if side == 1 else .06
                                params = dict(track=name, duty=duty, tail=tail, case=idx, side=side,
                                              ai=int(not args.no_ai), preview_cm=args.preview_cm)
                                params.update(run(ctrl, edges, duty, tail, mapped, case, shift,
                                                  not args.no_ai, args.preview_cm))
                                if writer is None:
                                    writer = csv.DictWriter(file, params.keys())
                                    writer.writeheader()
                                writer.writerow(params)
        finally:
            ctrl.close()


if __name__ == "__main__":
    main()

