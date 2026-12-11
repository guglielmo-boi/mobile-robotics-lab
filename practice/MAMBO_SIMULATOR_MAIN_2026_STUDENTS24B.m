%% -------------------- SIMULATEUR COMMANDE DRONE MAMBOS ----------------
% --------------- Plateforme Robotique Aérienne - Gipsa LAB ---------------
% --------------- Pierre Susbielle : pierre.susbielle@gipsa-lab.fr --------


clear all
close all
clc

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
zeta_angles  = 0.7 ;      % [-]
tr_angles    = 0.11 ;     % [s]  measured rise time 10-90 %
delay_angles = 0.11 ;     % [s]  measured pure delay (for zeta = 0.7)
angle_max    = 0.25 ;     % [rad]

wn_angles = 2.13 / tr_angles ;     % valid for zeta = 0.7  (~19.3 rad/s)
Ac_angles = [1] ;
Bc_angles = [1/wn_angles^2  2*zeta_angles/wn_angles  1] ;

sysc_angles = tf(Ac_angles, Bc_angles) ;
sysd_angles = c2d(sysc_angles, Ts) ;
B_angles = sysd_angles.num ;
A_angles = sysd_angles.den ;
% Check (Q2.3): compare with Fig. 4
%step(0.5*sysc_angles) ; grid on ;

function R = rotation_matrix_from_RPY(phi, theta, psi)
% Rotation matrix from body frame B to Earth frame E,
% Tait-Bryan ZYX:  R = Rz(psi)*Ry(theta)*Rx(phi)
cph = cos(phi);   sph = sin(phi);
cth = cos(theta); sth = sin(theta);
cps = cos(psi);   sps = sin(psi);

R = [ cps*cth,  cps*sth*sph - sps*cph,  cps*sth*cph + sps*sph ;
    sps*cth,  sps*sth*sph + cps*cph,  sps*sth*cph - cps*sph ;
    -sth,      cth*sph,                cth*cph               ] ;
end

%% II. Position and Speed control
T_hover = m*g/0.92;

%% ---- Question 4.4: state-space model, X = [xi ; nu] ----------------
A_pos = [zeros(3) eye(3) ; zeros(3) zeros(3)] ;
B_pos = [zeros(3) ; eye(3)] ;
sysd_pos = c2d(ss(A_pos, B_pos, eye(6), zeros(6,3)), Ts, 'zoh') ;
Ad_pos = sysd_pos.A ;      % = [I Ts*I ; 0 I]
Bd_pos = sysd_pos.B ;      % = [Ts^2/2*I ; Ts*I]

%% ---- Question 4.5: LQR without integral (for comparison) ------------
q_pos = 0.7 ;    % position error weight
q_vel = 1.2 ;    % speed error weight
r_acc = 1 ;      % acceleration weight
K_lqr_noint = dlqr(Ad_pos, Bd_pos, blkdiag(q_pos*eye(3), q_vel*eye(3)), r_acc*eye(3)) ;

%% ---- Question 6: LQR with integral action ---------------------------
q_int = 0.05 ;   % integral weight (small)
A_int = [A_pos zeros(6,3) ; eye(3) zeros(3) zeros(3)] ;
B_int = [B_pos ; zeros(3)] ;
sysd_int = c2d(ss(A_int, B_int, eye(9), zeros(9,3)), Ts, 'zoh') ;
Q_lqr = blkdiag(q_pos*eye(3), q_vel*eye(3), q_int*eye(3)) ;
[K_lqr, ~, poles_cl] = dlqr(sysd_int.A, sysd_int.B, Q_lqr, r_acc*eye(3)) ;
K_state = K_lqr(:,1:6) ;           % LQR gain        (3x6)
S_pos   = [eye(3) zeros(3)] ;      % Position error  (3x6): prende x,y,z dall'errore
Ki      = K_lqr(:,7:9) ;           % Integral gain   (3x3)
K_thrust = 0.92 ;
%% ---- Parameters for the Position Control blocks ---------------------
pos_err_max = 0.5 ;     % [m]   horizontal position error saturation
v_int_max   = 0.05 ;    % [m/s] integrate only when almost still
K_thrust    = 0.92 ;    % static gain of the thrust model
CTRL_PARAMETERS = [Ts m g pos_err_max v_int_max K_thrust angle_max] ;


