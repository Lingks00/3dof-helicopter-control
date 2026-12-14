%ACS 336 Fan module Task 2 pt6 plot fan thrust
%clear all 

x=0:0.5:10
y=[ 0 -0.00017 -0.00025 -0.00031 -0.00043 -0.00046 0.0014 0.0028 0.0048 0.0067 0.0090 0.011 0.0135 0.0164 0.0183 0.021 0.0234 0.0257 0.0284 0.0301 0.0333]

plot(x,y);
title('Fan control input signal against Fan Thrust');
xlabel('Control input');
ylabel('Thrust Force (N)');
