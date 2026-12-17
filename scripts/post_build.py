# After each build, copy the firmware image next to the web UI and write a
# manifest, so the UI can offer a one-tap "update available" install over BLE.
Import("env")  # noqa: F821  (provided by PlatformIO)

import hashlib
import json
import os
import re
import shutil


def publish_firmware(source, target, env):
    if env["PIOENV"] != "esp32c3":  # only the release build is published
        return
    proj = env.subst("$PROJECT_DIR")
    bin_path = str(target[0])
    with open(os.path.join(proj, "src", "version.h"), encoding="utf-8") as f:
        version = re.search(r'FW_VERSION\s+"([^"]+)"', f.read()).group(1)

    out_dir = os.path.join(proj, "ui", "firmware")
    os.makedirs(out_dir, exist_ok=True)
    dst = os.path.join(out_dir, "drl-firmware.bin")
    shutil.copyfile(bin_path, dst)
    with open(dst, "rb") as f:
        data = f.read()
    manifest = {
        "version": version,
        "file": "drl-firmware.bin",
        "size": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    }
    with open(os.path.join(out_dir, "manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)
    print(f"[drl] firmware v{version} ({len(data)} bytes) -> ui/firmware/")


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", publish_firmware)  # noqa: F821
