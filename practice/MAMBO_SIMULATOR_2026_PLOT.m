
%% ________________________  UAV X4 SIMULATOR  __________________________
% -------------------------- SUSBIELLE Pierre -----------------------------
% --------------- piere.susbielle@gipsa-lab.grenoble-inp.fr ---------------
% ----------------------------- GIPSA-Lab ---------------------------------

% ---------------------------- Plots MAMBOS -------------------------------


close all


% --------------------- Position plot ------------------------
signal1 = out.pos_ref ;
signal2 = out.out_pos ;

figure() ;
subplot(311) ; title("Position response in E") ;
plot(signal1.Time, signal1.Data(:,1)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,1)) ; grid on ; legend("x_{ref}", "x") , xlabel("Time [s]") ; ylabel("Position [m]") ; 
ylim([min(signal2.Data(:,1))-0.2*max(signal2.Data(:,1)) max(signal2.Data(:,1))+0.2*max(signal2.Data(:,1))]) ;

subplot(312) ; 
plot(signal1.Time, signal1.Data(:,2)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,2)) ; grid on ; legend("y_{ref}", "y") , xlabel("Time [s]") ; ylabel("Position [m]") ; 
ylim([min(signal2.Data(:,2))-0.2*max(signal2.Data(:,2)) max(signal2.Data(:,2))+0.2*max(signal2.Data(:,2))]) ;

subplot(313) ; 
plot(signal1.Time, signal1.Data(:,3)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,3)) ; grid on ; legend("z_{ref}", "z") , xlabel("Time [s]") ; ylabel("Position [m]") ; 
ylim([min(signal2.Data(:,3))-0.2*max(signal2.Data(:,3)) max(signal2.Data(:,3))+0.2*max(signal2.Data(:,3))]) ;



% --------------------- Velocity plot ------------------------
signal1 = out.vel_ref ;
signal2 = out.out_vel ;

figure() ;
subplot(311) ; title("Velocity response in E") ;
plot(signal1.Time, signal1.Data(:,1)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,1)) ; grid on ; legend("vx_{ref}", "vx") , xlabel("Time [s]") ; ylabel("Velocity [m.s-1]") ; 
ylim([min(signal2.Data(:,1))-0.2*max(signal2.Data(:,1)) max(signal2.Data(:,1))+0.2*max(signal2.Data(:,1))]) ;

subplot(312) ; 
plot(signal1.Time, signal1.Data(:,2)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,2)) ; grid on ; legend("vy_{ref}", "vy") , xlabel("Time [s]") ; ylabel("Velocity [m.s-1]") ; 
ylim([min(signal2.Data(:,2))-0.2*max(signal2.Data(:,2)) max(signal2.Data(:,2))+0.2*max(signal2.Data(:,2))]) ;

subplot(313) ; 
plot(signal1.Time, signal1.Data(:,3)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,3)) ; grid on ; legend("vz_{ref}", "vz") , xlabel("Time [s]") ; ylabel("Velocity [m.s-1]") ; 
ylim([min(signal2.Data(:,3))-0.2*max(signal2.Data(:,3)) max(signal2.Data(:,3))+0.2*max(signal2.Data(:,3))]) ;



% --------------------- RPY plot ------------------------
signal1 = out.rpy_ref ;
signal2 = out.out_rpy ;

figure() ;
subplot(311) ; title("Roll Pitch Yaw response in E") ;
plot(signal1.Time, signal1.Data(:,1)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,1)) ; grid on ; legend("phi_{ref}", "phi") , xlabel("Time [s]") ; ylabel("Angle [rad]") ; 
ylim([min(signal2.Data(:,1))-0.2*max(signal2.Data(:,1)) max(signal2.Data(:,1))+0.2*max(signal2.Data(:,1))]) ;

subplot(312) ; 
plot(signal1.Time, signal1.Data(:,2)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,2)) ; grid on ; legend("theta_{ref}", "theta") , xlabel("Time [s]") ; ylabel("Angle [rad]") ; 
ylim([min(signal2.Data(:,2))-0.2*max(signal2.Data(:,2)) max(signal2.Data(:,2))+0.2*max(signal2.Data(:,2))]) ;

subplot(313) ; 
plot(signal1.Time, signal1.Data(:,3)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,3)) ; grid on ; legend("psi_{ref}", "psi") , xlabel("Time [s]") ; ylabel("Angle [rad]") ; 
ylim([min(signal2.Data(:,3))-0.2*max(signal2.Data(:,3)) max(signal2.Data(:,3))+0.2*max(signal2.Data(:,3))]) ;


% --------------------- Simulation Thrust plot ------------------------
signal1 = out.thrust_ref ;
signal2 = out.out_thrust ;

figure() ;
title("Thrust ref vs Thrust --simulation only--") ;
plot(signal1.Time, signal1.Data(:,1)) ; hold on ; 
plot(signal2.Time,signal2.Data(:,1)) ; grid on ; legend("Thrust_{ref}", "Thrust") , xlabel("Time [s]") ; ylabel("Thrust [N]") ; 
ylim([min(signal2.Data(:,1))-0.2*max(signal2.Data(:,1)) max(signal2.Data(:,1))+0.2*max(signal2.Data(:,1))]) ;


% --------------------- 3D Position plot ------------------------
signal1 = out.out_pos ;
signal2 = out.pos_ref ;

figure() ;
title("3D Position response in E") ;
plot3(signal1.Data(:,1), signal1.Data(:,2), signal1.Data(:,3)) ; 
hold on ; grid on ;
plot3(signal2.Data(:,1), signal2.Data(:,2), signal2.Data(:,3)) ; 
legend("Measured trajectory", "Desired trajectory") , xlabel("Position x [m]") ; ylabel("Position y [m]") ; zlabel("Position z [m]") ;

