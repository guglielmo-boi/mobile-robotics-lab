% Run in the directory containing the edited SLX and original main script.
MAMBOS_SIMULATOR_MAIN_2026_STUDENTS;
mdl = 'MAMBO_SIMULATOR_2026_STUDENTS_R2024B';
load_system(mdl);
% Ensure simulation only, not hardware control.
set_param([mdl '/Subsystem'], 'run_type', 'Simulator');
out = sim(mdl, 'StopTime', '2', 'ReturnWorkspaceOutputs', 'on');
ref = out.roll_ref;
y = out.roll_actual;
figure;
stairs(ref.Time, ref.Data, '--k', 'LineWidth', 1.5);
hold on;
plot(y.Time, y.Data, 'b', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]'); ylabel('Roll angle [rad]');
title('Roll closed-loop step response');
legend('Reference', 'Simulated response', 'Location', 'southeast');
xlim([0.9 1.8]); ylim([-0.01 0.12]);
exportgraphics(gcf, 'Q2_roll_response.pdf', 'ContentType', 'vector');
