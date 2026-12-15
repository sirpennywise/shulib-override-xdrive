"""Build the X-drive program (make ROBOT=xdrive) and upload it to the brain over USB, slot 1, as "shulib X-Drive".

    python tools/upload_xdrive.py           slot 1
    python tools/upload_xdrive.py 3         another slot (1-8)

VS Code: Terminal -> Run Task -> "Upload X-drive to the robot". Plug the brain in by USB first. Finds make and pros the
same way tools/upload_auton.py does (PATH, else the PROS extension's toolchain), so it works from a plain VS Code task.
Ends with ✓ UPLOADED, or ✗ and the first real error. Everything make and pros print goes to build/upload_xdrive.log.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import upload_auton as ua  # noqa: E402  (its helpers: the toolchain finder, the runner, the error readers)

NAME = "shulib X-Drive"


def main(argv):
    root = Path(__file__).resolve().parent.parent
    if len(argv) > 1 or (argv and argv[0] not in [str(n) for n in range(1, 9)]):
        print("Usage: python tools/upload_xdrive.py [slot 1-8]")
        return 2
    slot = int(argv[0]) if argv else 1
    ok, bad, _to = ua.marks()
    make, pros, env = ua.find_tools()
    if not make or not pros:
        missing = " and ".join(n for n, p in (("make", make), ("pros", pros)) if not p)
        print(f"{bad} {missing} not found. Run this in {ua.TERMINAL}, or install PROS: {ua.PROS_HELP}")
        return 1
    log = root / "build" / "upload_xdrive.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    log.write_text("", encoding="utf-8")

    print("Building the X-drive program: make ROBOT=xdrive (a few minutes the first time; Ctrl+C stops it)...",
          flush=True)
    code, text = ua.run([make, f"-j{ua.JOBS}", "ROBOT=xdrive"], root, log, env=env)
    if code != 0:
        print(f"{bad} NOT BUILT")
        print("\n".join("  " + x for x in ua.build_error(text, root)))
        print(f"  (everything make printed: {log})")
        return 1
    print(f"{ok} BUILT", flush=True)

    code, text = ua.run([pros, "lsusb"], root, log, timeout=60)
    port, why = ua.brain_port(text) if code == 0 else (None, None)
    if code is None:
        why = ua.no_answer(60)
    if why:
        print(f"{bad} NOT UPLOADED: {why}")
        return 1
    desc = "X-drive + LED colour picker"
    cmd = [pros, "upload", "--slot", str(slot), "--name", NAME, "--description", desc] + ([".", port] if port else [])
    print(f"Uploading to slot {slot}{' on ' + port if port else ''}...", flush=True)
    code, text = ua.run(cmd, root, log, timeout=300)
    if code != 0 or "finished uploading" not in text.lower():
        said = ("pros did not say it finished uploading." if code == 0 else
                ua.no_answer(300) if code is None else ua.upload_error(text, slot, NAME, desc))
        print(f"{bad} NOT UPLOADED: {said}")
        print(f"  (everything pros printed: {log})")
        return 1
    print(f"{ok} UPLOADED to slot {slot}. On the brain: {NAME}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
