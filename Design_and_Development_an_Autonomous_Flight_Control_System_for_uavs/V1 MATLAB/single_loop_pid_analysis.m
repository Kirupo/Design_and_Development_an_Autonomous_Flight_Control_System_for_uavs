%% SINGLE-LOOP PID QUADCOPTER: PARAMETERS, SIMULATION AND RESULTS
% This script works with an ALREADY-BUILT Simulink model.
% It does NOT create, modify, or rebuild any Simulink blocks.
%
% Required file in the same folder:
%   single_loop_pid_model.slx
%
% Run this script to:
%   1. Declare the quadcopter and controller parameters.
%   2. Calculate the six single-loop PID gain sets.
%   3. Assign parameters to the existing model workspace.
%   4. Run step, disturbance, and combined-axis simulations.
%   5. Calculate performance measures and save figures/results.

clear; clc; close all;

%% 0. LOCATE AND LOAD THE EXISTING MODEL
here = fileparts(mfilename('fullpath'));
if isempty(here)
    here = pwd;
end

mdl = 'single_loop_pid_model';
mdlFile = fullfile(here, [mdl '.slx']);
resdir = fullfile(here, 'results');

if ~exist(mdlFile, 'file')
    error(['Cannot find %s. Place this script in the same folder ' ...
           'as the existing Simulink model.'], [mdl '.slx']);
end

if ~exist(resdir, 'dir')
    mkdir(resdir);
end

if ~bdIsLoaded(mdl)
    load_system(mdlFile);
end

fprintf('Using existing Simulink model: %s\n', mdlFile);

%% 1. QUADCOPTER PARAMETERS
% These values follow the supplied single_loop_pid.m file.
P.m    = 1.5;          % Total mass (kg)
P.g    = 9.81;         % Gravitational acceleration (m/s^2)
P.L    = 0.131;        % Arm length, centre to motor (m)
P.Ix   = 0.004337;     % Roll moment of inertia (kg.m^2)
P.Iy   = 0.004337;     % Pitch moment of inertia (kg.m^2)
P.Iz   = 0.0087434;    % Yaw moment of inertia (kg.m^2)
P.Tmax = 7.3575;       % Maximum thrust of one motor (N)

P.a  = P.L/sqrt(2);    % X-frame lever arm (m)
P.c  = 0.0875/P.Tmax;  % Reaction torque/thrust ratio (m)
P.tm = 0.03;           % Motor and ESC lag (s)
P.tf = 0.005;          % Sensor and derivative filter lag (s)

tilt_max = 0.35;       % Maximum tilt command (rad)

% Controller output limits:
% [delta_U, tau_x, tau_y, tau_z, tilt_x, tilt_y]
P.umax = [P.m*P.g, ...
          2*P.a*P.Tmax, ...
          2*P.a*P.Tmax, ...
          2*P.c*P.Tmax, ...
          tilt_max, tilt_max];

% X-configuration motor mixer.
% [U1; tau_x; tau_y; tau_z] = Bmix*[T1; T2; T3; T4]
P.Bmix = [ 1,     1,     1,     1;
           P.a,   P.a,  -P.a,  -P.a;
          -P.a,   P.a,   P.a,  -P.a;
           P.c,  -P.c,   P.c,  -P.c];

P.Binv = inv(P.Bmix);

%% 2. PLANT GAINS AND AXIS DEFINITIONS
% Axis order used by the Simulink model:
% z, roll, pitch, yaw, x, y
axisname = {'z','roll','pitch','yaw','x','y'};

% Double-integrator plant: G(s) = k/s^2
k = [1/P.m, 1/P.Ix, 1/P.Iy, 1/P.Iz, P.g, P.g];

%% 3. SINGLE-LOOP PID GAIN CALCULATION
% Desired characteristic polynomial:
% (s+p3)(s^2 + 2*zeta*wn*s + wn^2)
%
% Matching coefficients with:
% s^3 + k*Kd*s^2 + k*Kp*s + k*Ki
%
% gives:
% Kd = (p3 + 2*zeta*wn)/k
% Kp = (wn^2 + 2*zeta*wn*p3)/k
% Ki = (p3*wn^2)/k

% Axis order: z, roll, pitch, yaw, x, y
zeta = [0.707, 1.25, 1.25, 1, 0.707, 0.707];
wn   = [4,     5,    5,    5, 2,     2];
p3   = [3,     2,    2,    2, 1,     1];

P.Kp = sig3((wn.^2 + 2*zeta.*wn.*p3)./k);
P.Ki = sig3(p3.*wn.^2./k);
P.Kd = sig3((p3 + 2*zeta.*wn)./k);

%% 4. ASSIGN PARAMETERS TO THE EXISTING MODEL WORKSPACE
% The existing model uses individual workspace variables such as m, g,
% Ix, Kp, Ki, Kd, Bmix, Binv, tm, tf, and umax.
% Assigning them to Model Workspace makes the model independent of the
% MATLAB base workspace.

modelWS = get_param(mdl, 'ModelWorkspace');

parameterNames = fieldnames(P);
for n = 1:numel(parameterNames)
    assignin(modelWS, parameterNames{n}, P.(parameterNames{n}));
end

fprintf('\nParameters assigned to the Model Workspace.\n');

%% 5. STABILITY / FREQUENCY-DOMAIN CHECK
w = logspace(-2, 3, 60000);
s = 1i*w;

A = 1./(P.tm*s + 1);   % Motor/ESC lag
F = 1./(P.tf*s + 1);   % Sensor and derivative filter

Cfun = @(i) P.Kp(i) + P.Ki(i)./s + P.Kd(i)*s.*F;

Lroll = Cfun(2).*F.*k(2)./s.^2.*A;
Att = Cfun(2).*k(2)./s.^2.*A./(1 + Lroll);

wc = nan(1,6);
PM = nan(1,6);
GM = nan(1,6);

for i = 1:6
    actuator = A;
    if i > 4
        actuator = Att;  % x and y axes act through tilt
    end

    [wc(i), PM(i), GM(i)] = margins( ...
        Cfun(i).*F.*k(i)./s.^2.*actuator, w);
end

% Ideal-plant Routh condition for each PID-controlled double integrator.
routh = k.*P.Kp.*P.Kd > P.Ki;

%% 6. DEFINE SIMULATION TESTS
d2r = pi/180;

% Step references: z (m), roll/pitch/yaw (rad), x/y (m)
stepv = [1, 10*d2r, 10*d2r, 10*d2r, 1, 1];

% Disturbances: z (N), roll/pitch/yaw (N.m), x/y (N)
distv = [2, 0.1, 0.1, 0.03, 1, 1];

% Simulation duration for each axis (s)
Tend = [7, 7, 7, 7, 14, 14];

% Initialize result structure.
R = struct();

%% 7. STEP RESPONSE AND DISTURBANCE-REJECTION TESTS
for i = 1:6
    fprintf('Running step and disturbance tests for %s axis...\n', ...
            axisname{i});

    % Step-response test
    c = base_case();
    c.att_mode = double(i >= 2 && i <= 4);
    c.ref(i) = stepv(i);

    R.step{i} = run_case(mdl, modelWS, c, Tend(i));
    R.met(i) = step_metrics(R.step{i}, i, stepv(i));

    % Disturbance-rejection test
    c = base_case();
    c.att_mode = double(i >= 2 && i <= 4);
    c.dist(i) = distv(i);
    c.t_dist = 1;

    R.dist{i} = run_case(mdl, modelWS, c, Tend(i)+1);
    R.peak(i) = max(abs(R.dist{i}.pos(:,i)));
    R.area(i) = trapz(R.dist{i}.t, abs(R.dist{i}.pos(:,i)));
end

%% 8. COMBINED-AXIS TESTS
% Simultaneous references:
% z = 1 m, yaw = 10 degrees, x = 1 m, y = 1 m.
% Disturbance is applied at 6 seconds.

combname = {'nominal', 'inertia +30%', 'inertia -30%', 'gyro noise'};
iscale = [1, 1.3, 0.7, 1];
noise = [0, 0, 0, 0.02];  % Gyro noise standard deviation (rad/s)
cref = [1, 0, 0, 10*d2r, 1, 1];

for j = 1:4
    fprintf('Running combined-axis test: %s...\n', combname{j});

    c = base_case();
    c.ref = cref;
    c.dist = [-2, 0, 0, 0, 1, 1];
    c.t_dist = 6;
    c.Iscale = iscale(j);
    c.gyro_noise = noise(j);

    R.comb{j} = run_case(mdl, modelWS, c, 14);

    e = R.comb{j}.pos - repmat(cref, size(R.comb{j}.pos,1), 1);
    R.rms(j,:) = sqrt(mean(e.^2, 1));
    R.tilt(j) = max(max(abs(R.comb{j}.pos(:,2:3))))/d2r;
    R.effort(j) = sqrt(mean(mean( ...
        (R.comb{j}.T - P.m*P.g/4).^2)));
end

%% 9. SET THE MODEL TO THE COMBINED TEST CONDITION
% This changes workspace test variables only; it does not rebuild the model.
c = base_case();
c.ref = cref;
c.dist = [-2, 0, 0, 0, 1, 1];
c.t_dist = 6;
set_case(modelWS, c);

set_param(mdl, 'StopTime', '14');
save_system(mdl);

%% 10. SAVE NUMERICAL RESULTS
R.P = P;
R.PM = PM;
R.GM = GM;
R.wc = wc;
R.routh = routh;
R.stepv = stepv;
R.distv = distv;
R.cref = cref;

save(fullfile(resdir, 'single_loop_results.mat'), 'R');

%% 11. WRITE PID GAINS AND PERFORMANCE TABLES
valueFile = fullfile(resdir, 'single_loop_values.txt');
fid = fopen(valueFile, 'w');

if fid == -1
    error('Could not create the results text file.');
end

out = @(varargin) write_both(fid, varargin{:});

out('SINGLE-LOOP PID RESULTS (Existing Simulink Model)\n\n');
out('%-7s %9s %9s %9s %8s %8s %8s %6s\n', ...
    'Axis','Kp','Ki','Kd','wc','PM(deg)','GM(dB)','Routh');

for i = 1:6
    out('%-7s %9.4g %9.4g %9.4g %8.2f %8.1f %8.1f %6d\n', ...
        axisname{i}, P.Kp(i), P.Ki(i), P.Kd(i), ...
        wc(i), PM(i), GM(i), routh(i));
end

write_tables(out, R, axisname, combname);
fclose(fid);

%% 12. GENERATE AND SAVE FIGURES
sets = {R};
leg = {'Single PID'};
col = [0.76, 0.25, 0.05];

make_plots(sets, leg, col, resdir, 'single', axisname);

fprintf('\nAnalysis completed successfully.\n');
fprintf('Existing model: %s\n', mdlFile);
fprintf('Results folder: %s\n', resdir);
fprintf('The Simulink model was not rebuilt.\n');

%% ======================== LOCAL FUNCTIONS ========================

function y = sig3(x)
% Round values to three significant figures.
    y = zeros(size(x));
    for n = 1:numel(x)
        if x(n) ~= 0
            e = 10^(2 - floor(log10(abs(x(n)))));
            y(n) = round(x(n)*e)/e;
        end
    end
end

function [wc, PM, GM] = margins(L, w)
% Estimate gain crossover frequency, phase margin and gain margin.
    mag = abs(L);
    ph = unwrap(angle(L));
    ph = ph - 2*pi*round((ph(1) + 1.25*pi)/(2*pi));

    i = find(mag(1:end-1) >= 1 & mag(2:end) < 1);

    if isempty(i)
        wc = NaN;
        PM = NaN;
        GM = NaN;
        return;
    end

    PM = min(180 + ph(i)*180/pi);
    wc = w(i(end));

    j = find(ph(1:end-1) >= -pi & ph(2:end) < -pi & ...
             w(1:end-1) > wc, 1);

    if isempty(j)
        GM = Inf;
    else
        GM = -20*log10(mag(j));
    end
end

function c = base_case()
% Default test condition: hover, no disturbance and no gyro noise.
    c.ref = zeros(1,6);
    c.dist = zeros(1,6);
    c.t_dist = 1;
    c.att_mode = 0;
    c.Iscale = 1;
    c.gyro_noise = 0;
end

function set_case(modelWS, c)
% Write simulation-condition variables into the existing Model Workspace.
    f = fieldnames(c);
    for n = 1:numel(f)
        assignin(modelWS, f{n}, c.(f{n}));
    end
end

function r = run_case(mdl, modelWS, c, T)
% Assign test conditions and simulate the existing model.
    set_case(modelWS, c);

    simOut = sim(mdl, ...
        'StopTime', num2str(T), ...
        'ReturnWorkspaceOutputs', 'on');

    r.t = simOut.log_time;
    r.pos = simOut.log_pos;
    r.rate = simOut.log_rate;
    r.T = simOut.log_T;
end

function q = step_metrics(r, i, ref)
% Calculate rise time, overshoot, settling time, SSE and IAE.
    t = r.t;
    y = r.pos(:,i)/ref;

    n10 = find(y >= 0.1, 1);
    n90 = find(y >= 0.9, 1);

    q.tr = NaN;
    if ~isempty(n10) && ~isempty(n90)
        q.tr = t(n90) - t(n10);
    end

    q.OS = max(0, (max(y)-1)*100);

    b = find(abs(y-1) > 0.02, 1, 'last');
    if isempty(b)
        q.ts = 0;
    elseif b == numel(t)
        q.ts = NaN;
    else
        q.ts = t(b+1);
    end

    q.ess = abs(1-y(end))*100;
    q.iae = trapz(t, abs(1-y));
end

function write_both(fid, varargin)
% Write the same formatted text to the command window and file.
    fprintf(varargin{:});
    fprintf(fid, varargin{:});
end

function write_tables(out, R, axisname, combname)
    u = [100, 180/pi, 180/pi, 180/pi, 100, 100];

    out('\nSTEP RESPONSE (1 m or 10 deg)\n');
    out('%-7s %9s %9s %9s %9s %9s\n', ...
        'Axis','Rise(s)','OS(%)','Settle(s)','ess(%)','IAE');

    for i = 1:6
        q = R.met(i);
        out('%-7s %9.3f %9.2f %9.3f %9.4f %9.4f\n', ...
            axisname{i}, q.tr, q.OS, q.ts, q.ess, q.iae);
    end

    out('\nDISTURBANCE REJECTION\n');
    out('%-7s %14s %14s\n', ...
        'Axis','Peak(cm,deg)','Area(cm s,deg s)');

    for i = 1:6
        out('%-7s %14.3f %14.3f\n', ...
            axisname{i}, R.peak(i)*u(i), R.area(i)*u(i));
    end

    out('\nALL AXES TOGETHER: RMS ERROR\n');
    out('%-14s %8s %8s %8s %8s %9s %10s\n', ...
        'Case','z(cm)','yaw(deg)','x(cm)','y(cm)','tilt(deg)','effort(N)');

    for j = 1:4
        e = R.rms(j,:).*u;
        out('%-14s %8.2f %8.2f %8.2f %8.2f %9.2f %10.3f\n', ...
            combname{j}, e(1), e(4), e(5), e(6), ...
            R.tilt(j), R.effort(j));
    end
end

function make_plots(sets, leg, col, resdir, tag, axisname)
% Generate step, disturbance, combined response, motor, rate and path plots.
    u = [1, 180/pi, 180/pi, 180/pi, 1, 1];
    yl = {'m','deg','deg','deg','m','m'};

    kinds = {'step','dist','comb'};
    ttl = {'Step response', ...
           'Disturbance rejection (starts at 1 s)', ...
           'All axes together (wind at 6 s)'};

    for n = 1:3
        f = figure('Name', ttl{n}, 'Color', 'w', ...
                   'Position', [80 80 1100 600]);

        for i = 1:6
            subplot(2,3,i);
            hold on;
            grid on;

            h = gobjects(1, numel(sets));

            for m = 1:numel(sets)
                if n == 3
                    r = sets{m}.comb{1};
                else
                    r = sets{m}.(kinds{n}){i};
                end

                h(m) = plot(r.t, r.pos(:,i)*u(i), ...
                    'Color', col(m,:), 'LineWidth', 1.5);
            end

            if n == 1
                plot([0 r.t(end)], ...
                    [1 1]*sets{1}.stepv(i)*u(i), 'k--');
                xlim([0 r.t(end)*0.6]);
            end

            if n == 3 && i ~= 2 && i ~= 3
                plot([0 r.t(end)], ...
                    [1 1]*sets{1}.cref(i)*u(i), 'k--');
            end

            title(axisname{i});
            xlabel('Time (s)');
            ylabel(yl{i});

            if i == 1
                legend(h, leg, 'Location', 'best');
            end
        end

        print(f, fullfile(resdir, [tag '_' kinds{n} '.png']), ...
              '-dpng', '-r150');
    end

    % Motor thrust and angular velocity plots.
    nm = numel(sets);
    f = figure('Name', 'Motor thrust and rates', ...
               'Color', 'w', 'Position', [80 80 1100 600]);

    for m = 1:nm
        r = sets{m}.comb{1};

        subplot(2,nm,m);
        plot(r.t, r.T);
        grid on;
        xlim([0 14]);
        title([leg{m} ': motor thrust']);
        xlabel('Time (s)');
        ylabel('Thrust (N)');
        legend('T1','T2','T3','T4');

        subplot(2,nm,nm+m);
        plot(r.t, r.rate(:,2:4)*180/pi);
        grid on;
        xlim([0 14]);
        title([leg{m} ': angular velocity']);
        xlabel('Time (s)');
        ylabel('Angular velocity (deg/s)');
        legend('p','q','r');
    end

    print(f, fullfile(resdir, [tag '_motors_rates.png']), ...
          '-dpng', '-r150');

    % Three-dimensional flight path.
    f = figure('Name', 'Flight path', 'Color', 'w');
    hold on;
    grid on;

    h2 = gobjects(1, nm);
    for m = 1:nm
        r = sets{m}.comb{1};
        h2(m) = plot3(r.pos(:,5), r.pos(:,6), r.pos(:,1), ...
            'Color', col(m,:), 'LineWidth', 1.5);
    end

    xlabel('x (m)');
    ylabel('y (m)');
    zlabel('z (m)');
    view(40,25);
    legend(h2, leg);
    title('Flight path, all axes together');

    print(f, fullfile(resdir, [tag '_path.png']), ...
          '-dpng', '-r150');
end
