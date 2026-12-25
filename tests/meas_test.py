import usbtmc

inst = usbtmc.Instrument(0x1209, 0x3502)
inst.timeout = 15000            # с запасом на 10k точек
inst.read_termination = "\n"

inst.write(":MODE:SIN:5:5")     # 5 периодов, ±5 В
print(inst.ask(":MODE?"))

raw  = inst.ask(":MEAS:10000?")
vals = [float(x) for x in raw.strip().split(",")]
print(len(vals), min(vals), max(vals))    # 10000 ~-5.0 ~5.0