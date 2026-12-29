import usbtmc

inst = usbtmc.Instrument(0x1209, 0x3502)
inst.timeout = 15000            # с запасом на 10k точек
inst.read_termination = "\n"

# 5 периодов, амплитуда 5 В: вместо одной легаси-команды — три SCPI
inst.write(":SOUR:FUNC:SHAP SIN")
inst.write(":SOUR:VOLT:AMPL 5.0")
inst.write(":SOUR:PER 5")

print(inst.ask(":SOUR:FUNC:SHAP?"))   # SIN
print(inst.ask(":SOUR:VOLT:AMPL?"))   # +5.000
print(inst.ask(":SOUR:PER?"))         # 5

raw  = inst.ask(":MEAS? 10000")
vals = [float(x) for x in raw.strip().split(",")]
print(len(vals), min(vals), max(vals))    # 10000 ~-5.0 ~5.0

# Проверка очереди ошибок: должна быть пуста
print(inst.ask(":SYST:ERR?"))         # 0,"No error"
