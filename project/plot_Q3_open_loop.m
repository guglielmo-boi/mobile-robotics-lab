% Question 3.3 - Open-loop attitude step experiments.
% Run from the folder containing this script, MAMBO_SIMULATOR_Q3.slx,
% and the supplied MAMBOS_SIMULATOR_MAIN_2026_STUDENTS.m.
% The supplied main script initializes the model parameters (and clears the workspace).
MAMBO_SIMULATOR_MAIN_2026_STUDENTS;

mdl = 'MAMBO_SIMULATOR_2026_STUDENTS_Q3';
load_system(mdl);

% Force simulation only, bypass ground reaction, and use no external disturbance.
set_param([mdl '/Subsystem'], 'run_type', 'Simulator');
set_param([mdl '/Subsystem/SIMULATOR/Ground Reaction Model'], ...
    'use_ground', 'No Ground Reaction Model');
set_param([mdl '/Constant1'], 'Value', '[0;0;0]');
set_param([mdl '/Q3 Hover thrust'], 'Value', 'T_hover');

step_time = 5;           % [s]
stop_time = 15;          % [s]

% Reference step amplitudes: [phi, theta, psi] in radians.
% Both steps in the combined test occur at t = 5 s.
amplitudes = [0.1, 0,   0; ...
              0,   0.1, 0; ...
              0,   0,   pi/2; ...
              0,   0.1, pi/2];
labels = {'Roll step', 'Pitch step', 'Yaw step', 'Pitch and yaw steps'};
filenames = {'Q3_roll.pdf', 'Q3_pitch.pdf', 'Q3_yaw.pdf', 'Q3_pitch_yaw.pdf'};
step_blocks = {'Q3 Roll step', 'Q3 Pitch step', 'Q3 Yaw step'};

outdir = fullfile(pwd, 'Q3_figures');
if ~exist(outdir, 'dir'), mkdir(outdir); end
results = struct([]);
final_pos = zeros(4,3);
final_vel = zeros(4,3);

for i = 1:size(amplitudes,1)
    % Each simulation starts from the original zero initial conditions.
    % SimulationInput changes are temporary; the saved model is not overwritten.
    in = Simulink.SimulationInput(mdl);
    in = in.setModelParameter('StopTime', num2str(stop_time), ...
        'ReturnWorkspaceOutputs', 'on', 'SimulationMode', 'normal', ...
        'MaxStep', num2str(Ts));
    for j = 1:3
        b = [mdl '/' step_blocks{j}];
        in = in.setBlockParameter(b, 'Time', num2str(step_time));
        in = in.setBlockParameter(b, 'Before', '0');
        in = in.setBlockParameter(b, 'After', num2str(amplitudes(i,j),17));
        in = in.setBlockParameter(b, 'SampleTime', 'Ts');
    end
    fprintf('\nRunning experiment %d/4: %s\n', i, labels{i});
    out = sim(in);

    % Reuse the actual model's existing To Workspace timeseries outputs.
    [tp, pos] = unpack_ts(out.out_pos, 3);
    [tv, vel] = unpack_ts(out.out_vel, 3);
    [ta, rpy] = unpack_ts(out.out_rpy, 3);
    [tt, thrust] = unpack_ts(out.out_thrust, 1);
    [tr, ref] = unpack_ts(out.rpy_ref, 3);
    [to, omega] = unpack_ts(out.out_omega, 3);

    % Store data for quantitative analysis in the report.
    results(i).test = labels{i};
    results(i).step_time = step_time;
    results(i).reference = amplitudes(i,:);
    results(i).t_pos = tp; results(i).pos = pos;
    results(i).t_vel = tv; results(i).vel = vel;
    results(i).t_rpy = ta; results(i).rpy = rpy;
    results(i).t_thrust = tt; results(i).thrust = thrust;
    results(i).t_ref = tr; results(i).rpy_ref = ref;
    results(i).t_omega = to; results(i).omega = omega;
    final_pos(i,:) = pos(end,:);
    final_vel(i,:) = vel(end,:);

    % One vector PDF per experiment: all three axes for position and velocity.
    fig = figure('Name', labels{i}, 'Color','w', ...
        'Position', [100 100 900 640]);
    tl = tiledlayout(fig,2,1,'TileSpacing','compact','Padding','compact');
    ax1 = nexttile(tl);
    plot(ax1,tp,pos,'LineWidth',1.4); grid(ax1,'on');
    ylabel(ax1,'Position [m]');
    legend(ax1,{'x','y','z'},'Location','best');
    xline(ax1,step_time,'--k','Step','HandleVisibility','off');
    ax2 = nexttile(tl);
    plot(ax2,tv,vel,'LineWidth',1.4); grid(ax2,'on');
    ylabel(ax2,'Velocity [m/s]'); xlabel(ax2,'Time [s]');
    legend(ax2,{'v_x','v_y','v_z'},'Location','best');
    xline(ax2,step_time,'--k','Step','HandleVisibility','off');
    linkaxes([ax1 ax2],'x'); xlim(ax1,[0 stop_time]);
    title(tl,sprintf('%s: open-loop position and velocity',labels{i}));
    exportgraphics(tl,fullfile(outdir,filenames{i}),'ContentType','vector');
end

% Save the actual simulation data and a table of final states.
summary = array2table([final_pos,final_vel], ...
    'VariableNames',{'x_m','y_m','z_m','vx_m_s','vy_m_s','vz_m_s'}, ...
    'RowNames',labels);
disp(summary);
writetable(summary,fullfile(outdir,'Q3_summary.csv'),'WriteRowNames',true);
save(fullfile(outdir,'Q3_results.mat'),'results','summary','amplitudes', ...
    'step_time','stop_time','T_hover','Ts');
fprintf('\nFigures and simulation data saved to:\n%s\n',outdir);

function [t,y] = unpack_ts(sig,nchannels)
% Convert a scalar/vector Simulink timeseries to N-by-nchannels.
    t = sig.Time(:);
    y = squeeze(sig.Data);
    if isvector(y) && nchannels == 1
        y = y(:);
    elseif size(y,1) ~= numel(t) && size(y,2) == numel(t)
        y = y.';
    end
    assert(size(y,1) == numel(t) && size(y,2) == nchannels, ...
        'Unexpected shape for logged timeseries (expected %d channels).',nchannels);
end
