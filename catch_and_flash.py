import gdb, time, os

HEX_FILE = "stock_firmware.hex"
if not os.path.exists(HEX_FILE):
    raise gdb.GdbError(f"{HEX_FILE} not found in current directory.")

gdb.execute("set confirm off")
gdb.execute("set pagination off")
gdb.execute("monitor connect_rst disable")

print("[*] Pulsing NRST and scanning (up to 30 attempts)...")
found = False
for attempt in range(1, 31):
    try:
        gdb.execute("monitor reset 200", to_string=True)
    except gdb.error:
        pass
    for delay in (0.0, 0.2):
        if delay:
            time.sleep(delay)
        try:
            out = gdb.execute("monitor swd_scan", to_string=True)
            if "Available Targets" in out:
                print(f"\n[+] Found on attempt {attempt}:\n{out.strip()}")
                found = True
                break
        except gdb.error:
            pass
    if found:
        break
    print(f"[{attempt}] miss...", flush=True)

if not found:
    raise gdb.GdbError("GD32 not detected after 30 attempts.")

print("[*] Attaching immediately...")
gdb.execute("attach 1")
try:
    gdb.execute("set *(unsigned int*)0xE0042004 = 0x00000307")
except gdb.error as e:
    print(f"[!] Watchdog freeze skipped: {e}")

print(f"[*] Flashing {HEX_FILE}...")
gdb.execute(f"load {HEX_FILE}")
gdb.execute("detach")
print("[+] Flash complete! Quit GDB, unplug SWD wires, and power-cycle the imager.")