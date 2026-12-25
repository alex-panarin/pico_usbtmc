import usbtmc

inst = usbtmc.Instrument(0x1209, 0x3502)
inst.timeout = 2

print(inst.ask("*IDN?"))
inst.write("SWITCH LED ON")        # светодиод должен загореться
print(inst.ask("SWITCH LED?"))     # 1
inst.write("SWITCH LED OFF")
print(inst.ask("SWITCH LED?"))     # 0

