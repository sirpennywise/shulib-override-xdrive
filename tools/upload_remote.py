"""upload_remote.py -- build a program on this PC, then upload it to its slot THROUGH THE RASPBERRY PI by the field.

python tools/upload_remote.py white drive        the same robot and program words as upload_auton.py
python tools/upload_remote.py black competition  (white/black/one/two; tester, drive, competition, bench,
python tools/upload_remote.py white all           calibrate, tune or all -- no program word means the Auton Tester)

The Pi (PI below) has the V5 CONTROLLER plugged into it by USB; the controller's radio carries the upload to the
brain, so turn the brain on and link it to the controller first. Slots, names and descriptions come from
upload_auton.py, so the two tools always put a program in the same slot under the same name. The first upload after a
new PROS kernel also sends the cold package (~1.3 MB) over the radio: minutes, not seconds.
"""
import shlex
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import upload_auton as ua  # noqa: E402  (the slot table and the build helpers: one source for both tools)

PI = "sirpi@VexUploader.local"      # the Pi's user@host
PI_PROS = "~/pros-venv/bin/pros"     # pros-cli on the Pi
REMOTE = "robot_upload"              # folder in the Pi user's home the package is copied to


def upload_one(root, which, key, log):
    ok, bad, to = ua.marks()
    program, slot, name = ua.PROGRAMS[key]
    make, _pros, env = ua.find_tools()
    if not make:
        print(f"{bad} make not found. Run this in {ua.TERMINAL}, or install PROS: {ua.PROS_HELP}")
        return 1
    print(f"Building {ua.NAMES[which]}'s {name}: make ROBOT={ua.ROBOTS[which]} PROGRAM={program}...", flush=True)
    code, text = ua.run([make, f"-j{ua.JOBS}", f"ROBOT={ua.ROBOTS[which]}", f"PROGRAM={program}"], root, log, env=env)
    if code != 0:
        print(f"{bad} NOT BUILT")
        print("\n".join("  " + x for x in ua.build_error(text, root)))
        print(f"  (everything make printed: {log})")
        return 1
    print(f"{ok} BUILT", flush=True)

    r = ua.region(root)
    names = r[2] if r and r[2] else []
    desc = ua.description(root, names if program in ("autontest", "competition") else None)

    packages = sorted(p.name for p in (root / "bin").glob("*.bin"))
    if not packages:
        print(f"{bad} NOT UPLOADED: the build made no bin/*.bin (did something delete bin/ mid-build?)")
        return 1
    print(f"Copying {', '.join(packages)} to {PI}...", flush=True)
    code, _ = ua.run(["ssh", PI, f"rm -rf {REMOTE} && mkdir -p {REMOTE}/bin"], root, log, timeout=60)
    if code == 0:
        code, _ = ua.run(["scp", "-q", "project.pros", f"{PI}:{REMOTE}/"], root, log, timeout=120)
    if code == 0:
        code, _ = ua.run(["scp", "-q", *[f"bin/{p}" for p in packages], f"{PI}:{REMOTE}/bin/"], root, log,
                         timeout=300)
    if code != 0:
        print(f"{bad} NOT UPLOADED: could not copy to the Pi ({PI}). Is it on and on Wi-Fi? Try: ssh {PI}")
        return 1

    remote = (f"cd {REMOTE} && PYTHONWARNINGS=ignore {PI_PROS} upload --slot {slot} "
              f"--name {shlex.quote(name)} --description {shlex.quote(desc)}")
    print(f"Uploading to slot {slot} through the Pi and the controller's radio...", flush=True)
    code, text = ua.run(["ssh", PI, remote], root, log, timeout=900)
    if code != 0 or "finished uploading" not in text.lower():
        said = ("pros did not say it finished uploading." if code == 0 else
                ua.no_answer(900) if code is None else ua.upload_error(text, slot, name, desc))
        print(f"{bad} NOT UPLOADED: {said}")
        print(f"  (everything printed: {log})")
        return 1
    print(f"{ok} UPLOADED to slot {slot}. On the brain: {name}")
    return 0


def main(argv):
    root = Path(__file__).resolve().parent.parent
    if not 1 <= len(argv) <= 2 or not ua.robot_id(argv[0]) or (len(argv) == 2 and argv[1] not in (*ua.PROGRAMS, "all")):
        print("Say which robot, and which program if not the Auton Tester: python tools/upload_remote.py white drive   "
              "(or black; then drive, competition, tester, bench, calibrate, tune or all)")
        return 2
    which = ua.robot_id(argv[0])
    keys = ua.ALL if len(argv) == 2 and argv[1] == "all" else (argv[1] if len(argv) == 2 else "tester",)
    log = root / "build" / "upload_remote.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    log.write_text("", encoding="utf-8")
    ok, bad, _to = ua.marks()
    done = []
    for key in keys:
        if len(keys) > 1:
            print(f"\n== {ua.PROGRAMS[key][2]} (slot {ua.PROGRAMS[key][1]}) ==", flush=True)
        done.append((key, upload_one(root, which, key, log)))
    if len(keys) > 1:
        print("\n" + "\n".join(f"{ok if c == 0 else bad} slot {ua.PROGRAMS[k][1]} {ua.PROGRAMS[k][2]}" for k, c in done))
    return 0 if all(c == 0 for _k, c in done) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
