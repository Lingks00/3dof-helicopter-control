%ACS 336 Fan module Task 3 pt6 plot fan data
close all
clear
clc
FanDynData = load('FanDynData.txt');
TimeArray = FanDynData(1,:);
Excitation = FanDynData(2,:);
Response = FanDynData(3,:);
figure(1)
plot(TimeArray,Excitation,TimeArray,Response)   
grid
xlabel('Time (s)')
ylabel('Amplitude')
legend('Control Signal Excitation','Force (g)')
