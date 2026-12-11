import gdb
import os
import time

FILENAME = "stock_firmware.bin"
START_ADDR = 0x08000000
TOTAL_SIZE = 0x10000  # 64 KB
CHUNK_SIZE = 0x400    # 1 KB per read

gdb.execute("set confirm off")
gdb.execute("set mem inaccessible-by-default off")

# Resume from existing file size if partially dumped
offset = os.path.getsize(FILENAME) if os.path.exists(FILENAME) else 0
offset = (offset // CHUNK_SIZE) * CHUNK_SIZE
print(f"[*] Starting at offset {hex(offset)} ({offset // 1024} KB / 64 KB)")

mode = "r+b" if os.path.exists(FILENAME) else "wb"
with open(FILENAME, mode) as f:
    f.seek(offset)
    while offset < TOTAL_SIZE:
        print(f"\n[*] Scanning... reset/power-cycle the GD32 ON now (need {64 - offset // 1024} KB more)")
        attached = False
        scans = 0
        while not attached:
            try:
                out = gdb.execute("monitor swdp_scan", to_string=True)
                if "Available Targets" in out:
                    gdb.execute("attach 1", to_string=True)
                    # Freeze both watchdogs immediately
                    try:
                        gdb.execute("set *(unsigned int*)0xE0042004 = 0x00000307", to_string=True)
                    except gdb.error:
                        pass
                    attached = True
                    print(f"\n[+] Attached! Dumping from {hex(START_ADDR + offset)}...")
            except gdb.error:
                pass
            scans += 1
            if scans % 10 == 0:
                print(".", end="", flush=True)

        inf = gdb.selected_inferior()
        try:
            while offset < TOTAL_SIZE:
                data = inf.read_memory(START_ADDR + offset, CHUNK_SIZE).tobytes()
                f.write(data)
                f.flush()
                offset += CHUNK_SIZE
                if offset % 0x1000 == 0:
                    print(f"    -> Saved {offset // 1024} KB / 64 KB")
        except gdb.error:
            print(f"\n[!] Link dropped at {hex(START_ADDR + offset)} ({offset // 1024} KB saved).")
            try:
                gdb.execute("detach", to_string=True)
            except gdb.error:
                pass
            time.sleep(0.5)

print("\n[+] COMPLETE! Full 64 KB saved to stock_firmware.bin")