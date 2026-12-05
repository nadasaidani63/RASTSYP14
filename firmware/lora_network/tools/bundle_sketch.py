"""Copy a sketch and the library files it needs into one ready-to-use folder.

The Arduino IDE wants every file of a sketch in ONE folder named like the .ino file.
Our library files live in lib/, so this script gathers them:

    python3 tools/bundle_sketch.py --all            (every program)
    python3 tools/bundle_sketch.py beacon dongle    (only these)

It creates ready_to_upload/<name>/ with <name>.ino and the needed .h/.cpp files.
Arduino IDE: open ready_to_upload/<name>/<name>.ino and upload.
It also writes libraries.txt (the Arduino libraries to install: "LoRa").
Never edit the copies in ready_to_upload/: edit lib/ and firmware/, then run this again.
"""
import os
import shutil
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = ["lib/config/livingmap_config.h"]
FRAME = ["lib/beacon_frame/beacon_frame.h", "lib/beacon_frame/beacon_frame.cpp"]
RADIO = ["lib/radio/radio.h", "lib/radio/radio_fake.cpp", "lib/radio/radio_lora.cpp"]
MESSAGE = ["lib/message/message.h", "lib/message/message.cpp",
           "lib/message/hex_text.h", "lib/message/hex_text.cpp"]
FRAME_TEXT = ["lib/message/frame_text.h", "lib/message/frame_text.cpp"]
BEACON = ["firmware/beacon/" + f for f in (
    "storage.h", "dedupe.h", "relay_queue.h", "beacon_rules.h", "beacon_node.h", "beacon_commands.h",
    "dedupe.cpp", "relay_queue.cpp", "beacon_rules.cpp", "beacon_node.cpp", "beacon_commands.cpp")]
DONGLE = ["firmware/dongle/dongle_protocol.h", "firmware/dongle/dongle_protocol.cpp"]

# Each sketch: where it is, which library files it needs (headers in dependency order),
# which Arduino libraries it needs.
SKETCHES = {
    "beacon": ("firmware/beacon/beacon.ino", CONFIG + FRAME + RADIO + MESSAGE + FRAME_TEXT + BEACON, ["LoRa"]),
    "dongle": ("firmware/dongle/dongle.ino", CONFIG + FRAME + RADIO + MESSAGE + DONGLE, ["LoRa"]),
    "radio_check": ("firmware/radio_check/radio_check.ino", CONFIG, ["LoRa"]),
    "writer_test": ("firmware/writer_test/writer_test.ino", CONFIG + FRAME + RADIO + MESSAGE + FRAME_TEXT + DONGLE, ["LoRa"]),
}

def main():
    names = list(SKETCHES) if sys.argv[1:] == ["--all"] else sys.argv[1:]
    if not names or any(n not in SKETCHES for n in names):
        print("usage: python3 tools/bundle_sketch.py <sketch> | --all\nsketches:", ", ".join(SKETCHES))
        sys.exit(1)
    for name in names:
        bundle(name)


def bundle(name):
    sketch, files, libraries = SKETCHES[name]
    out = os.path.join(ROOT, "ready_to_upload", name)
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(out)
    shutil.copy(os.path.join(ROOT, sketch), os.path.join(out, name + ".ino"))
    for f in files:
        shutil.copy(os.path.join(ROOT, f), out)
    with open(os.path.join(out, "libraries.txt"), "w") as fh:
        fh.write("\n".join(libraries) + "\n")
    print(f"ready_to_upload/{name}/:")
    for f in sorted(os.listdir(out)):
        print("   ", f)



main()
