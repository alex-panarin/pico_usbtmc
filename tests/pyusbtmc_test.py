import usbtmc

inst = usbtmc.Instrument(0x1209, 0x3502)
inst.timeout = 15   # секунды: с запасом под любые ответы

print(inst.ask("*IDN?"))

inst.write(":SYST:LED ON")        # светодиод должен загореться
print(inst.ask(":SYST:LED?"))     # 1
inst.write(":SYST:LED OFF")
print(inst.ask(":SYST:LED?"))     # 0

# Контроль ошибок после сеанса
print(inst.ask(":SYST:ERR?"))     # 0,"No error"
