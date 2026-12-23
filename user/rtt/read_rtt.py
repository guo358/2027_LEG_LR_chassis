"""Read LR telemetry through an attached SWD probe without halting the MCU."""
import argparse
import csv
import struct
import time
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.debug.rtt import RTTControlBlock

parser = argparse.ArgumentParser()
parser.add_argument("elf")
parser.add_argument("--uid")
parser.add_argument("--timeout", type=float, default=15)
parser.add_argument("--imu", metavar="CSV", help="capture live RTT channel 2 IMU1/IMU2 samples to CSV")
parser.add_argument("--verify", action="store_true", help="compare flash contents to the ELF")
args = parser.parse_args()
with open(args.elf, "rb") as f:
    elf = ELFFile(f)
    address = elf.get_section_by_name(".symtab").get_symbol_by_name("_SEGGER_RTT")[0]["st_value"]
    segments = [(s["p_paddr"], s.data()) for s in elf.iter_segments()
                if s["p_type"] == "PT_LOAD" and s["p_filesz"] and 0x08000000 <= s["p_paddr"] < 0x08100000]

session = ConnectHelper.session_with_chosen_probe(
    unique_id=args.uid, target_override="stm32h723xx", connect_mode="attach",
    frequency=1000000, auto_unlock=False, resume_on_disconnect=False)
if session is None:
    raise SystemExit("No matching probe")
with session:
    target = session.target
    if args.verify:
        total = 0
        for base, data in segments:
            for i in range(0, len(data), 4096):
                block = data[i:i+4096]
                if bytes(target.read_memory_block8(base+i, len(block))) != block:
                    raise SystemExit(f"Flash mismatch in block at {base+i:#x}")
                total += len(block)
        if not total:
            raise SystemExit("No flash data found")
        print(f"Verified {total} bytes of ELF flash data", flush=True)
    rtt = RTTControlBlock.from_target(target, address=address, size=0)
    rtt.start()
    if args.imu:
        packet = struct.Struct("<4s4I26f")
        ch = rtt.up_channels[2]
        if ch.size < packet.size:
            raise SystemExit("IMU channel unavailable. Check firmware and task startup.")
        ch.read()  # discard buffered samples from before the requested window
        pending = bytearray()
        count = 0
        end = time.monotonic() + args.timeout
        with open(args.imu, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(("ms updates stable converged tempC gx gy gz ax ay az qw qx qy qz "
                             "bx by bz cx cy cz yaw pitch roll wx wy wz lax lay laz imu_version").split())
            while time.monotonic() < end:
                pending.extend(ch.read())
                while len(pending) >= packet.size:
                    if pending[:4] not in (b"IMU1", b"IMU2"):
                        raise SystemExit("Unexpected IMU frame header")
                    version = int(pending[3:4])
                    row = packet.unpack_from(pending)[1:]
                    del pending[:packet.size]
                    writer.writerow((*row, version))
                    if count % 250 == 0:
                        f.flush()
                        print(f"ms={row[0]} updates={row[1]} T={row[4]} q={row[11:15]}", flush=True)
                    count += 1
                time.sleep(0.04)
        if not count:
            raise SystemExit("No IMU samples received")
        print(f"Saved {count} samples to {args.imu}")
        raise SystemExit(0)
    end = time.monotonic() + args.timeout
    while time.monotonic() < end:
        data = rtt.up_channels[0].read()
        if data:
            print(data.decode("ascii", errors="replace"), end="", flush=True)
        time.sleep(0.04)
