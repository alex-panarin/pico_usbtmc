q() { echo "$1" > /dev/usbtmc1; dd if=/dev/usbtmc1 bs=131072 count=1 status=none; }

echo ":SOUR:FUNC:SHAP SQU" > /dev/usbtmc1
echo ":SOUR:VOLT:AMPL 5.0" > /dev/usbtmc1
echo ":SOUR:PER 7" > /dev/usbtmc1
q ":SOUR:FUNC:SHAP?"        # SQR
q ":SOUR:VOLT:AMPL?"        # +5.000
q ":SOUR:PER?"              # 7
q ":MEAS? 8"                # 5.000,5.000,5.000,5.000,-5.000,-5.000,-5.000,-5.000
