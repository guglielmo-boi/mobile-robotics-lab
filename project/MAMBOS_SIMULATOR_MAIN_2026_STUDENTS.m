%% -------------------- SIMULATEUR COMMANDE DRONE MAMBOS ----------------
% --------------- Plateforme Robotique Aérienne - Gipsa LAB ---------------
% --------------- Pierre Susbielle : pierre.susbielle@gipsa-lab.fr --------


clear all
close all


%% I. Simulation Parameters: [DO NOT MODIFY]

% global Ts m g Kv

Ts = 0.01 ;     % [s] Sample time 
m = 0.075 ;     % [kg] Drone mass
g = 9.81 ;      % [m.s-2] Gravity acceleration
Kd = 0.00887 ;  % [-] Air friction 

GLOBAL_PARAMETERS = [Ts m g Kd] ;

initial_pos_conditions_M1 = [0 0 0] ;

UAV(1).IP = '192.168.0.50' ;
UAV(2).IP = '192.168.0.51' ;


%% II. Parot MAMBO drone model -- simulation: 

delay = 0.08 ;          % [s] Communication delay 

% Dynamic model of thrust: DO NOT MODIFY ----------------------------------
Ac_thrust = [0.92] ;
Bc_thrust = [0.04 1] ;
sysc_thrust = tf(Ac_thrust, Bc_thrust) ;
sysd_thrust = c2d(sysc_thrust,Ts) ;
B_thrust = sysd_thrust.num ;      % BT{1} numerator of drone pitch/roll model 
A_thrust = sysd_thrust.den ;      % AT{1} den of drone pitch/roll model
Tmin = 0.4786 ;         % [N] Saturation in T 
Tmax = 1.0088;          % [N] Maximal thrust
%step(sysc)

% Dynamic model of yaw: DO NOT MODIFY -------------------------------------
Ac_yaw = [1] ;
Bc_yaw = [0.4 1] ;
sysc_yaw = tf(Ac_yaw,Bc_yaw) ;
sysd_yaw = c2d(sysc_yaw, Ts) ;
B_yaw = sysd_yaw.num ;       % B{1} numerator of drone pitch/roll model 
A_yaw = sysd_yaw.den ;       % A{1} den of drone pitch/roll model
%step(sysc)


% Dynamic model of angles : Question 2.3 ----------------------------------
AngleMax=0.25;
Ac_angle=[1];
tau1_angles=complex(0.1, 0.2);
tau2_angles=complex(0.1, -0.2);
Bc_angle=conv([tau1_angles 1], [tau2_angles 1]);




%% II. Position and Speed control
% [TO DO]