import gdb

HEX_FILE = "stock_firmware.hex"

gdb.execute("set confirm off")
gdb.execute("set pagination off")

print("[*] Scanning... power-cycle or reset the GD32 ON now (Ctrl+C to stop)")
attached = False
scans = 0
while not attached:
    try:
        out = gdb.execute("monitor swdp_scan", to_string=True)
        if "Available Targets" in out:
            print("\n" + out.strip())
            gdb.execute("attach 1", to_string=True)
            try:
                gdb.execute("set *(unsigned int*)0xE0042004 = 0x00000307", to_string=True)
            except gdb.error:
                pass
            attached = True
            print("[+] Attached! Flashing stock firmware...")
    except gdb.error:
        pass
    scans += 1
    if scans % 10 == 0:
        print(".", end="", flush=True)

gdb.execute(f"load {HEX_FILE}")
print("[+] Flash complete! Detaching...")
gdb.execute("detach")
print("[+] Done. Power-cycle the thermal imager OFF then ON.")