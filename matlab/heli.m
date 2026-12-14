
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% heli.m
%% Matlab script to be run before Simulink files
%% ACS336 / ACS6336 / ACS6110
%% Last revised: 23.02.2015
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

close all;      % close all figures
clear all;      % clear workspace variables

%% Define Discrete Time MyDAQ Dynamics
T           = 0.015;            % Sample period (s)
ADC_Vres    = 20/((2^16)-1);    % ADC voltage resolution (V/bit)
Encoder_res = 2*pi/500;         % Encoder resolution (rad/wheel count)
DAC_Vres    = 20/((2^16)-1);    % DAC voltage resolution (V/bit)
DAC_lim_u   = 10;               % DAC upper saturation limit (V)
DAC_lim_l   = 0;                % DAC enforced lower saturation limit (V)
%% Define Continuous Time Helicopter Dynamics
g   = 9.81;     % Gravitational acceleration (ms^-2) 
% Rigid body parameters
% Masses and lengths
m1  = 0.0505;   % mass of fan assembly (kg)
m2  = 0.100;    % mass of counterweight (kg)
l1  = 0.110;    % distance from helicopter arm to elevation axis (m);
l2  = 0.070;    % distance from fan centres to pitch axis (m);
l3  = 0.108;    % distance from counterweight to elevation axis (m);
% Inertias
Je  = 2*m1*(l1^2)+m2*(l3^2);    % Inertia about elevation axis (kg*m^2);
Jt  = Je;                       % Travel axis inertia
Jp  = 2*m1*(l2^2);              % Pitch axis inertia
% Constraints
p_lim_u     = 80*pi/180;    % Upper pitch axis limit (rad)
p_lim_l     = -80*pi/180;   % Lower pitch axis limit (rad)
e_lim_u     = 50*pi/180;    % Upper elevation axis limit (rad)
e_lim_l     = -50*pi/180;   % Lower elevation axis limit (rad)

 %% Ex 1: DETERMINE PITCH AXIS SPRING AND DAMPING COEFFICIENTS %%%%%%%%%%%%%
 % Pitch axis spring and damping constants
 %k_s =0.0004;           % Spring constant (kg*m^2*s^-2)
 %k_d =0.0001;           % Viscous damping (kg*m^2*s^-1)
 k_s =0.0008;           
 k_d =0.0001;
 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% 
 %% Ex 2: DETERMINE POWER AMPLIFIER GAIN AND SATURATION LIMITS %%%%%%%%%%%%%
 % Power amplifier
 k_a         = 1.2;   % Power amplifier voltage gain   %12 volt power supplied 
 amp_sat_u   = 10.8;   % Power amplifier upper saturation limit (V)
 amp_sat_l   = 0;   % Power amplifier lower saturation limit (V)
 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% 
 %% Ex 3: CONSTRUCT FAN MODEL %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
 % Fan voltage - thrust steady state behaviour
 V_ab   = 0:0.5:10;          % Fan voltage input (V)
 Fss_ab =[ 0 -0.00017 -0.00025 -0.00031 -0.00043 -0.00046 0.0014 0.0028 0.0048 0.0067 0.0090 0.011 0.0135 0.0164 0.0183 0.021 0.0234 0.0257 0.0284 0.0301 0.0333] ; % Steady-state fan thrust output (N)
% Fan voltage - thrust transient model.
tau=0.7861 ;             % 1st order time constant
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

figure(2)
plot(TimeArray,Response)
grid
xlabel('Time (s)')
ylabel('Force')

%system ID
figure (3)
TimeArrayone = transpose(FanDynData(1,:));
Excitationone =transpose(FanDynData(2,:));
Responseone =(transpose(FanDynData(3,:))); %abs taken
FanDynDataone = iddata(Responseone,TimeArrayone,1);
sys=ssest(FanDynDataone,1)

compare(sys,FanDynDataone)

% finding tao
Time = FanDynData(1,:)'; Ts = Time(2)-Time(1);
input =FanDynData(2,:)';
output = FanDynData(3,:)';
data = iddata(output,input,Ts);
% plot(data,'r')

sysTF = tfest(data,1,0) % estimate transfer function

s = tf('s'); % define laplace operator s
sys = sysTF*exp(-s); % add time delay to transfer function
[y,t] = step(10*sys,10); % simulate response for 10 seconds

figure (4)
plot(Time,output,'r') % plot measured output
hold on
plot(t, squeeze(y),'k', 'LineWidth',2)
grid on

xlabel('Time [s]')
ylabel('Thrust [N]')
legend('Measured Data','Simulated Response')

 %% Ex 4: DETERMINE EQUILIBRIUM CONTROL SIGNAL %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% % Constant control input required to achieve hover
 U_e =4.81 ;           % Voltage output from myDAQ
% 
 %% Ex 5: DEFINE LTI STATE-SPACE CONTROL MODEL %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
 %  Approximate the fan voltage/thrust relationship by an affine           %
 %  function of the form F_ab = alpha*V_ab+beta. Define alpha and beta.    %
 figure(5)
 
x=0:0.5:10
y=[ 0 -0.00017 -0.00025 -0.00031 -0.00043 -0.00046 0.0014 0.0028 0.0048 0.0067 0.0090 0.011 0.0135 0.0164 0.0183 0.021 0.0234 0.0257 0.0284 0.0301 0.0333]

plot(x,y);
title('Fan control input signal against Fan Thrust');
xlabel('Control input');
ylabel('Thrust Force (N)');
hold on

 %F_ab = alpha*V_ab+beta;
 alpha =0.0044;
 beta = -0.0116;
 plot(V_ab,Fss_ab,'kx');           % plot raw thrust data
 grid on; hold on;
 xlabel('Fan Voltage (V)');
 ylabel('Output Thrust (N)');
 plot(V_ab,alpha*V_ab+beta,'k-'); % plot linear approximation
 hold off
 %  State vector x:=[elev; pitch; trav; elev_dot; pitch_dot; trav_dot]     %
 %  Note; these states model the dynamics of small perturbations around    %
 %  the state of steady, level hover.                                      %
 %  Define the control model given by x_dot = Ax + Bu, y = Cx + Du         %
 A =[0 0 0 1 0 0; 0 0 0 0 1 0; 0 0 0 0 0 1; 0 0 0 0 0 0; 0 (-k_s/Jp) 0 0 (-k_d/Jp) 0; 0 ((-2*l1)*((alpha*k_a*U_e) + beta)/Je) 0 0 0 0]; 
 B =[0 0; 0 0; 0 0; ((l1*alpha*k_a)/Je) ((l1*alpha*k_a)/Je); ((l2*alpha*k_a)/Jp) ((-l2*alpha*k_a)/Jp); 0 0] ;
 C = [1 0 0 0 0 0; 0 1 0 0 0 0; 0 0 1 0 0 0];
 D = zeros(3,2);
 %rank_Wo = rank(obsv(A,C));
% 
 %% Ex 6: Discrete Time Full state feedback control %%%%%%%%%%%%%%%%%%%%%%%%
% % State feedback control design (integral control via state augmentation)
% % x:=[elev; pitch; trav; elev_dot; pitch_dot; trav_dot; int_elev; int_trav]
% % Define augmented system matrices
 Cr      = [1 0 0 0 0 0
            0 0 1 0 0 0];    % Elevation and travel are controlled outputs
 r       = 2;                                % number of reference inputs
 n       = size(A,2);                        % number of states
 q       = size(Cr,1);                       % number of controlled outputs
 Dr      = zeros(q,2);
 Aaug    = [A zeros(n,r); -Cr zeros(q,r)];
 Baug    = [B; -Dr];
% Define LQR weighting matrices
Qxmatrix=[20 8 10 700 2000 500 10 7]; %high meidum low etc
%Qxmatrix=[50 9000 100 70 6000 500 5 10]; %high meidum low etc
%Qxmatrix=[5000 7000 1000 8000 5000 1000 15 8]; %high meidum low etc
%Qxmatrix=[6900 9000 200 7000 8000 500 6 6]; %high meidum low etc
%Qxmatrix=[1000 5000 150 6800 2200 80 2 3]; %BEST 
%Qxmatrix=[1020 5000 20 9800 5400 80 5 4]; %high meidum low etc

Qx = diag(Qxmatrix);    % State penalty
%Qu = eye(2);    % Control penalty
Qumatrix=[1 1]; %BEST
%Qumatrix=[600 3];
Qu = diag(Qumatrix);    % State penalty

% Discrete-Time LQR synthesis
Kdtaug  = lqrd(Aaug,Baug,Qx,Qu,T);      % DT state-feedback controller
Kdt     = Kdtaug(:,1:n); Kidt = -Kdtaug(:,n+1:end);
 %Discrete-Time Kalman Filter Design
sysdt = c2d(ss(A,B,C,D),T,'zoh');     % Generate discrete-time system
Adt   = sysdt.a; Bdt = sysdt.b; Cdt = sysdt.c; Ddt = sysdt.d;
%  Kalman filter design; x_dot = A*x + B*u + G*w, y = C*x + D*u + H*w + v
Gdt     = 1e-1*eye(n);
Hdt     = zeros(size(C,1),size(Gdt,2)); % No process noise on measurements
Rwmatrix=[1 1 1 1 1 1];
Rw      = diag(Rwmatrix);   % Process noise covariance matrix
RVmatrix=[0.03 0.005 0.001];
Rv      = diag(RVmatrix);   % Measurement noise covariance matrix
sys4kf  = ss(Adt,[Bdt Gdt],Cdt,[Ddt Hdt],T);
[kdfilt Ldt] = kalman(sys4kf,Rw,Rv);     % Kalman filter synthesis

% Output Files %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Uncomment these lines when ready to implement your feedback controller  %
k_amp       = k_a;
Vfan        = V_ab;
Thrust      = Fss_ab;

KF_Initial  = [e_lim_l 0 0 0 0 0];
Kdi_Initial = [0 0];

csvwrite('aMatrix.txt',kdfilt.a)
csvwrite('bMatrix.txt',kdfilt.b)
csvwrite('cMatrix.txt',kdfilt.c(size(C,1)+1:end,:))
csvwrite('dMatrix.txt',kdfilt.d(size(C,1)+1:end,:))
csvwrite('crMatrix.txt',Cr)
csvwrite('KdMatrix.txt',Kdt)
csvwrite('KdiMatrix.txt',Kidt)
csvwrite('FanChar.txt',[Vfan,Thrust])
csvwrite('ModelParameters.txt',[T,U_e,l1,l2,l3,Jp,Jt,Je,m1,m2,g,...
    k_amp, amp_sat_u, amp_sat_l, DAC_lim_u, DAC_lim_l,...
    e_lim_l, e_lim_u, p_lim_l, p_lim_u])
csvwrite('KF_Initial.txt',KF_Initial)
csvwrite('Kdi_Initial.txt',Kdi_Initial)

%% Task 8 on quiz 3
% figure
% subplot(2,1,1)
% plot(Elevation_graph,'color',[0,0.7,0.3],'linewidth',3)
% %ylim([0 10])
% grid minor
% hold on
% plot(Refernce_elevation,'color',[0.2,0.2,0.9],'linewidth',3)
% title('Elevation angles against Time')
% ylabel('Elevation Angle (Degree)')
% xlabel('Time (seconds)')
% legend('Elevation','Reference Elevation')
% hold off
% 
% subplot(2,1,2)
% plot(Travel_graph,'color',[0,0.7,0.3],'linewidth',3)
% hold on
% grid minor
% plot(Refernce_Travel,'color',[0.2,0.2,0.9],'linewidth',3)
% title('Travel angles against Time')
% ylabel('Travel Angle (Degree)')
% xlabel('Time (Seconds)')
% legend('Travel','Reference Travel')
% 
% 
% figure
% subplot(2,1,1)
% plot(Pitch_graph,'color',[0,0.7,0.3],'linewidth',3)
% title('Pitch angles against Time')
% ylabel('Pitch Angle (Degree)')
% xlabel('Time (Seconds)')
% hold on
% grid minor
% legend('Pitch')
% 
% subplot(2,1,2)
% plot(UA_graph,'color',[0,0.7,0.3],'linewidth',4)
% hold on
% grid minor
% plot(UB_Graph,'color',[0.2,0.2,0.9],'linewidth',2)
% title('Control signal Ua,b against Time')
% ylabel('Control Voltage (Volts)')
% xlabel('Time (Seconds)')
% legend('Ua','Ub')
