% plot_results.m  -- run AFTER the main script
out = sim('MAMBO_SIMULATOR_2026_STUDENTS_R2024B') ;

t   = out.out_pos.Time ;
pos = squeeze(out.out_pos.Data) ;  if size(pos,1)==3, pos = pos.' ; end
vel = squeeze(out.out_vel.Data) ;  if size(vel,1)==3, vel = vel.' ; end
rpy = squeeze(out.out_rpy.Data) ;  if size(rpy,1)==3, rpy = rpy.' ; end

figure
subplot(3,1,1) ; plot(t, rpy) ; grid on ; ylabel('angles [rad]') ; legend('\phi','\theta','\psi')
subplot(3,1,2) ; plot(t, vel) ; grid on ; ylabel('speed [m/s]')  ; legend('v_x','v_y','v_z')
subplot(3,1,3) ; plot(t, pos) ; grid on ; ylabel('position [m]') ; legend('x','y','z')
xlabel('time [s]')