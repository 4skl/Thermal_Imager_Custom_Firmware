python
import gdb
print("Scanning... plug in the GD32 now (Ctrl+C to stop)")
while True:
    try:
        out = gdb.execute("monitor swdp_scan", to_string=True)
        if "Available Targets" in out:
            print(out)
            gdb.execute("attach 1")
            break
    except gdb.error:
        pass
end