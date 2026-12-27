q() { echo "$1" > /dev/usbtmc0; dd if=/dev/usbtmc0 bs=131072 count=1 status=none; }

echo ":MODE:SQR:1:2" > /dev/usbtmc0
q ":MODE?"        # SQR,1.000,2
q ":MEAS:8?"      # 1.000,1.000,-1.000,-1.000,1.000,1.000,-1.000,-1.000

echo ":MODE:SIN:2.5" > /dev/usbtmc0     # периоды не указаны -> 1
q ":MODE?"        # SIN,2.500,1
q ":MEAS:8?"      # 0.000,1.768,2.500,1.768,0.000,-1.768,-2.500,-1.768

echo ":MODE:PWM:5:2:25" > /dev/usbtmc0
q ":MODE?"        # PWM,5.000,1,25.0
q ":PWM?"         # 25
q ":MEAS:10?" 
