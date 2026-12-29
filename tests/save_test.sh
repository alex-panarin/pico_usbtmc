q() { echo "$1" > /dev/usbtmc1; dd if=/dev/usbtmc1 bs=131072 count=1 status=none; }

q ':SOUR:FUNC:SHAP RAMP'
q ':SOUR:VOLT:AMPL 3.5'
q ':SOUR:PER 20'
q '*SAV'                 # пусто, ~50 мс «молчания»
q ':SOUR:VOLT:AMPL?'     # +3.500
# перепрошивка или отключение питания, затем:
q ':SOUR:FUNC:SHAP?'     # RAMP
q ':SOUR:VOLT:AMPL?'     # +3.500
q ':SOUR:PER?'           # 20
q '*RST'
q ':SOUR:VOLT:AMPL?'     # +1.000 — дефолт
q '*RCL'
q ':SOUR:VOLT:AMPL?'     # снова +3.500
q ':SYST:ERR?'           # 0,"No error"
