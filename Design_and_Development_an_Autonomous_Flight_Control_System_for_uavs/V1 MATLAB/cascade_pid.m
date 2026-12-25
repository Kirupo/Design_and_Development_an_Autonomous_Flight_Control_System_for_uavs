%% CASCADE PID CONTROLLER FOR A 6-DOF QUADCOPTER
%  Project: Design and Development of an Autonomous Flight Control System
%           for UAVs Using PID
%
%  Each axis (z, roll, pitch, yaw, x, y) has TWO loops:
%    Outer loop : angle/position error  -> desired rate   (Ki = Kd = 0)
%    Inner loop : rate error            -> thrust/torque/tilt command
%
%  HOW TO USE
%    1. Run single_loop_pid.m first.   2. Then run this file.
%  It calculates the gains, builds cascade_pid_model.slx, runs the same tests
%  and compares the results with the single-loop controller.
%  WARNING: running it again rebuilds (overwrites) the .slx model.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
resdir = fullfile(here,'results');
if ~exist(resdir,'dir'), mkdir(resdir); end

%% 1. QUADCOPTER PARAMETERS
P.m    = 1.5;            % total mass (kg)                        - report
P.g    = 9.81;           % gravity (m/s^2)                        - report
P.L    = 0.131;          % arm length, centre to motor (m)        - report
P.Ix   = 0.004337;       % roll inertia (kg m^2)                  - report
P.Iy   = 0.004337;       % pitch inertia (kg m^2)                 - report
P.Iz   = 0.0087434;      % yaw inertia (kg m^2)                   - report
P.Tmax = 7.3575;         % maximum thrust of one motor (N)        - report
P.a    = P.L/sqrt(2);    % X-frame lever arm (m)
P.c    = 0.0875/P.Tmax;  % reaction torque / thrust ratio (m)
P.tm   = 0.03;           % motor + ESC lag (s)                    - assumed
P.tf   = 0.005;          % sensor and derivative filter lag (s)   - assumed
tilt_max = 0.35;         % maximum tilt command, 20 deg (rad)     - assumed

% Controller output limits: [dU(N) tau_x tau_y tau_z(N m) tilt_x tilt_y(rad)]
P.umax = [P.m*P.g, 2*P.a*P.Tmax, 2*P.a*P.Tmax, 2*P.c*P.Tmax, tilt_max, tilt_max];

% Mixer. Motors 1 and 3 turn clockwise, motors 2 and 4 counter-clockwise.
% [U1; tau_x; tau_y; tau_z] = Bmix*[T1; T2; T3; T4]
P.Bmix = [  1     1     1     1
            P.a   P.a  -P.a  -P.a
           -P.a   P.a   P.a  -P.a
            P.c  -P.c   P.c  -P.c ];
P.Binv = inv(P.Bmix);

% Plant gains, G(s) = k/s^2 for every axis
axisname = {'z','roll','pitch','yaw','x','y'};
k = [1/P.m, 1/P.Ix, 1/P.Iy, 1/P.Iz, P.g, P.g];
% Sway is y'' = -g*phi. The minus sign is applied once, where the y
% controller output becomes the roll command, so its gains stay positive.

%% 2. CONTROLLER GAINS
%  Inner plant is k/s:  Kp = wi/k,  Ki = Kp/Ti,  Kd = Kp*Td
%       z     roll   pitch  yaw    x      y
wi = [  20    30     30     20     4      4     ];   % inner crossover (rad/s)
Ti = [  0.4   0.3    0.3    0.4    1      1     ];   % integral time (s)
Td = [  0.02  0.02   0.02   0.02   0.1    0.1   ];   % derivative time (s)

P.Ko  = [ 5     7      7      5      1.25   1.25  ];   % outer loop Kp
P.Koi = [ 0     0      0      0      0      0     ];   % outer loop Ki
P.Kod = [ 0     0      0      0      0      0     ];   % outer loop Kd
P.Kp  = sig3(wi./k);
P.Ki  = sig3(wi./k./Ti);
P.Kd  = sig3(wi./k.*Td);

% Limits on the rate commanded by the outer loop (assumed):
% [m/s  rad/s  rad/s  rad/s  m/s  m/s]
P.rmax = [ 2     4      4      1.5    2      2     ];

%  Ziegler-Nichols starting point for the z, roll, pitch, yaw inner loops
Ku = (P.tm+P.tf)./(k(1:4)*P.tm*P.tf);          % ultimate gain
Tu = 2*pi*sqrt(P.tm*P.tf);                     % ultimate period (s)
ZN = [0.6*Ku; 1.2*Ku/Tu; 0.075*Ku*Tu];         % rows: Kp, Ki, Kd

%% 3. STABILITY CHECK (motor and sensor lags included)
w = logspace(-2,3,60000);  s = 1i*w;
A = 1./(P.tm*s+1);  F = 1./(P.tf*s+1);
PIin  = @(i) P.Kp(i) + P.Ki(i)./s;
Cout  = @(i) P.Ko(i) + P.Koi(i)./s + P.Kod(i)*s.*F;
Cfun  = @(i) PIin(i).*(Cout(i) + s) + P.Kd(i)*s.^2.*F;   % both loops together
Lroll = Cfun(2).*F.*k(2)./s.^2.*A;
Att   = PIin(2).*Cout(2).*k(2)./s.^2.*A./(1+Lroll);      % closed attitude loop
for i = 1:6
    act = A;  if i > 4, act = Att; end         % x and y act through the tilt
    [wc(i),PM(i),GM(i)] = margins(Cfun(i).*F.*k(i)./s.^2.*act, w);
end

%% 4. BUILD THE SIMULINK MODEL
mdl = 'cascade_pid_model';
fprintf('Building %s.slx ...\n', mdl);
build_model(mdl, P);
save_system(mdl, fullfile(here,[mdl '.slx']));

%% 5. RUN THE TESTS
d2r  = pi/180;
%          z     roll    pitch   yaw     x   y
stepv = [  1     10*d2r  10*d2r  10*d2r  1   1 ];     % step sizes (m, rad)
distv = [  2     0.1     0.1     0.03    1   1 ];     % disturbances (N, N m)
Tend  = [  7     7       7       7       14  14 ];    % simulation time (s)

for i = 1:6
    fprintf('Test %d of 16: step and disturbance on %s\n', 2*i-1, axisname{i});
    c = base_case;  c.att_mode = double(i>=2 && i<=4);
    c.ref(i) = stepv(i);
    R.step{i} = run_case(mdl, c, Tend(i));
    R.met(i)  = step_metrics(R.step{i}, i, stepv(i));

    c = base_case;  c.att_mode = double(i>=2 && i<=4);
    c.dist(i) = distv(i);  c.t_dist = 1;
    R.dist{i} = run_case(mdl, c, Tend(i)+1);
    R.peak(i) = max(abs(R.dist{i}.pos(:,i)));
    R.area(i) = trapz(R.dist{i}.t, abs(R.dist{i}.pos(:,i)));
end

% All six axes together: 1 m in x, y, z and 10 deg yaw; wind starts at 6 s
combname = {'nominal','inertia +30%','inertia -30%','gyro noise'};
iscale   = [1 1.3 0.7 1];
noise    = [0 0 0 0.02];                       % rad/s, 1 sigma
cref     = [1 0 0 10*d2r 1 1];
for j = 1:4
    fprintf('Test %d of 16: all axes together, %s\n', 12+j, combname{j});
    c = base_case;  c.ref = cref;  c.dist = [-2 0 0 0 1 1];  c.t_dist = 6;
    c.Iscale = iscale(j);  c.gyro_noise = noise(j);
    R.comb{j} = run_case(mdl, c, 14);
    e = R.comb{j}.pos - repmat(cref, size(R.comb{j}.pos,1), 1);
    R.rms(j,:) = sqrt(mean(e.^2,1));
    R.tilt(j)  = max(max(abs(R.comb{j}.pos(:,2:3))))/d2r;
    R.effort(j)= sqrt(mean(mean((R.comb{j}.T - P.m*P.g/4).^2)));
end
% Leave the saved model set to the combined test, so you can press Run
c = base_case;  c.ref = cref;  c.dist = [-2 0 0 0 1 1];  c.t_dist = 6;
set_case(mdl, c);
set_param(mdl,'StopTime','14');
save_system(mdl, fullfile(here,[mdl '.slx']));

R.P = P;  R.PM = PM;  R.GM = GM;  R.wc = wc;
R.stepv = stepv;  R.distv = distv;  R.cref = cref;
save(fullfile(resdir,'cascade_results.mat'),'R');

%% 6. SAVE THE VALUES
fid = fopen(fullfile(resdir,'cascade_values.txt'),'w');
out = @(varargin) both(fid, varargin{:});
out('CASCADE PID RESULTS (Simulink)\n\n');
out('%-7s %8s %9s %9s %9s %8s %8s %8s\n','Axis','Outer Kp','Inner Kp','Inner Ki','Inner Kd','wc','PM(deg)','GM(dB)');
for i = 1:6
    out('%-7s %8.4g %9.4g %9.4g %9.4g %8.2f %8.1f %8.1f\n',axisname{i},P.Ko(i),P.Kp(i),P.Ki(i),P.Kd(i),wc(i),PM(i),GM(i));
end
out('\nZiegler-Nichols starting point, inner loops (Tu = %.5f s)\n',Tu);
out('%-7s %9s %9s %9s %9s\n','Axis','Ku','Kp','Ki','Kd');
for i = 1:4
    out('%-7s %9.4g %9.4g %9.4g %9.4g\n',axisname{i},Ku(i),ZN(1,i),ZN(2,i),ZN(3,i));
end
write_tables(out, R, axisname, combname);

%% 7. COMPARE WITH THE SINGLE-LOOP CONTROLLER
sfile = fullfile(resdir,'single_loop_results.mat');
have_single = exist(sfile,'file') == 2;
if have_single
    q = load(sfile);  S = q.R;
    unit = [100 1/d2r 1/d2r 1/d2r 100 100];    % cm or deg
    out('\nCOMPARISON (single | cascade)\n');
    out('%-7s %17s %17s %17s %19s\n','Axis','Overshoot(%)','Rise time(s)','Settling(s)','Dist. peak(cm,deg)');
    for i = 1:6
        out('%-7s %8.2f|%8.2f %8.3f|%8.3f %8.3f|%8.3f %9.2f|%9.2f\n',axisname{i}, ...
            S.met(i).OS,R.met(i).OS,S.met(i).tr,R.met(i).tr,S.met(i).ts,R.met(i).ts, ...
            S.peak(i)*unit(i),R.peak(i)*unit(i));
    end
else
    out('\nNo single-loop results found. Run single_loop_pid.m first.\n');
end
fclose(fid);

%% 8. PLOTS
make_plots({R}, {'Cascade PID'}, [0.11 0.31 0.85], resdir, 'cascade', axisname);
if have_single
    make_plots({S,R}, {'Single PID','Cascade PID'}, [0.76 0.25 0.05; 0.11 0.31 0.85], ...
        resdir, 'compare', axisname);
end
save_diagrams(mdl, resdir);
fprintf('\nDone. Everything is saved in:\n%s\n', resdir);
open_system(mdl);

%% ======================= LOCAL FUNCTIONS =======================
function y = sig3(x)
% Round to 3 significant figures
y = zeros(size(x));
for n = 1:numel(x)
    if x(n) ~= 0
        e = 10^(2 - floor(log10(abs(x(n)))));
        y(n) = round(x(n)*e)/e;
    end
end
end

function [wc,PM,GM] = margins(L, w)
% Gain crossover (rad/s), phase margin (deg) and upper gain margin (dB)
mag = abs(L);  ph = unwrap(angle(L));
ph = ph - 2*pi*round((ph(1)+1.25*pi)/(2*pi));
i = find(mag(1:end-1)>=1 & mag(2:end)<1);
PM = min(180 + ph(i)*180/pi);  wc = w(i(end));
j = find(ph(1:end-1)>=-pi & ph(2:end)<-pi & w(1:end-1)>wc, 1);
if isempty(j), GM = Inf; else, GM = -20*log10(mag(j)); end
end

function c = base_case
% Default test: hover, no disturbance, no noise
c.ref = zeros(1,6);  c.dist = zeros(1,6);  c.t_dist = 1;
c.att_mode = 0;      % 1 = roll/pitch follow ref directly (attitude tests)
c.Iscale = 1;  c.gyro_noise = 0;
end

function set_case(mdl, c)
ws = get_param(mdl,'ModelWorkspace');
f = fieldnames(c);
for n = 1:numel(f), assignin(ws, f{n}, c.(f{n})); end
end

function r = run_case(mdl, c, T)
set_case(mdl, c);
o = sim(mdl,'StopTime',num2str(T),'ReturnWorkspaceOutputs','on');
r.t = o.log_time;   r.pos = o.log_pos;
r.rate = o.log_rate; r.T = o.log_T;
end

function q = step_metrics(r, i, ref)
t = r.t;  y = r.pos(:,i)/ref;
n10 = find(y>=0.1,1);  n90 = find(y>=0.9,1);
q.tr = NaN;  if ~isempty(n90), q.tr = t(n90) - t(n10); end
q.OS = max(0,(max(y)-1)*100);
b = find(abs(y-1)>0.02, 1, 'last');
if b == numel(t), q.ts = NaN; else, q.ts = t(b+1); end   % NaN = not settled
q.ess = abs(1-y(end))*100;
q.iae = trapz(t, abs(1-y));
end

function both(fid, varargin)
fprintf(varargin{:});  fprintf(fid, varargin{:});
end

function write_tables(out, R, axisname, combname)
u = [100 180/pi 180/pi 180/pi 100 100];
out('\nSTEP RESPONSE (1 m or 10 deg)\n');
out('%-7s %9s %9s %9s %9s %9s\n','Axis','Rise(s)','OS(%)','Settle(s)','ess(%)','IAE');
for i = 1:6
    q = R.met(i);
    out('%-7s %9.3f %9.2f %9.3f %9.4f %9.4f\n',axisname{i},q.tr,q.OS,q.ts,q.ess,q.iae);
end
out('\nDISTURBANCE (2 N z, 0.1 N m roll/pitch, 0.03 N m yaw, 1 N x/y)\n');
out('%-7s %14s %14s\n','Axis','Peak(cm,deg)','Area(cm s,deg s)');
for i = 1:6
    out('%-7s %14.3f %14.3f\n',axisname{i},R.peak(i)*u(i),R.area(i)*u(i));
end
out('\nALL AXES TOGETHER: RMS error\n');
out('%-14s %8s %8s %8s %8s %9s %10s\n','Case','z(cm)','yaw(deg)','x(cm)','y(cm)','tilt(deg)','effort(N)');
for j = 1:4
    e = R.rms(j,:).*u;
    out('%-14s %8.2f %8.2f %8.2f %8.2f %9.2f %10.3f\n',combname{j},e(1),e(4),e(5),e(6),R.tilt(j),R.effort(j));
end
end

function make_plots(sets, leg, col, resdir, tag, axisname)
u = [1 180/pi 180/pi 180/pi 1 1];  yl = {'m','deg','deg','deg','m','m'};
kinds = {'step','dist','comb'};
ttl = {'Step response','Disturbance rejection (starts at 1 s)','All axes together (wind at 6 s)'};
for n = 1:3
    f = figure('Name',ttl{n},'Color','w','Position',[80 80 1100 600]);
    for i = 1:6
        subplot(2,3,i);  hold on;  grid on;
        for m = 1:numel(sets)
            if n == 3, r = sets{m}.comb{1}; else, r = sets{m}.(kinds{n}){i}; end
            h(m) = plot(r.t, r.pos(:,i)*u(i), 'Color',col(m,:),'LineWidth',1.5);
        end
        if n == 1, plot([0 r.t(end)], [1 1]*sets{1}.stepv(i)*u(i),'k--'); xlim([0 r.t(end)*0.6]); end
        if n == 3 && i ~= 2 && i ~= 3, plot([0 r.t(end)],[1 1]*sets{1}.cref(i)*u(i),'k--'); end
        title(axisname{i});  xlabel('time (s)');  ylabel(yl{i});
        if i == 1, legend(h, leg, 'Location','best'); end
    end
    print(f, fullfile(resdir,[tag '_' kinds{n} '.png']),'-dpng','-r150');
end
% Motor thrusts and angular velocities in the combined test
f = figure('Name','Motor thrust and rates','Color','w','Position',[80 80 1100 600]);
nm = numel(sets);
for m = 1:nm
    r = sets{m}.comb{1};
    subplot(2,nm,m);     plot(r.t, r.T);  grid on;  xlim([0 14]);
    title([leg{m} ': motor thrust']);  xlabel('time (s)');  ylabel('N');
    legend('T1','T2','T3','T4');
    subplot(2,nm,nm+m);  plot(r.t, r.rate(:,2:4)*180/pi);  grid on;  xlim([0 14]);
    title([leg{m} ': angular velocity']);  xlabel('time (s)');  ylabel('deg/s');
    legend('p','q','r');
end
print(f, fullfile(resdir,[tag '_motors_rates.png']),'-dpng','-r150');
% Flight path
f = figure('Name','Flight path','Color','w');  hold on;  grid on;
for m = 1:nm
    r = sets{m}.comb{1};
    h2(m) = plot3(r.pos(:,5),r.pos(:,6),r.pos(:,1),'Color',col(m,:),'LineWidth',1.5);
end
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)'); view(40,25);
legend(h2, leg); title('Flight path, all axes together');
print(f, fullfile(resdir,[tag '_path.png']),'-dpng','-r150');
end

function save_diagrams(mdl, resdir)
% Pictures of the Simulink block diagrams
sys = {mdl,[mdl '/Controller'],[mdl '/Mixer'],[mdl '/Motors'],[mdl '/Quadcopter 6DOF'],[mdl '/Sensors']};
for n = 1:numel(sys)
    name = strrep(strrep(sys{n},'/','_'),' ','_');
    try
        open_system(sys{n});
        print(['-s' sys{n}],'-dpng','-r150',fullfile(resdir,['diagram_' name '.png']));
        if n > 1, close_system(sys{n}); end
    catch err
        fprintf('Could not save the picture of %s (%s)\n', sys{n}, err.message);
    end
end
end

%% ---------------------- MODEL BUILDER ----------------------
function build_model(mdl, P)
load_system('simulink');
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);
set_param(mdl,'SolverType','Fixed-step','Solver','ode4','FixedStep','0.001','StopTime','14');
% All values are stored inside the model, so the .slx also runs on its own
ws = get_param(mdl,'ModelWorkspace');
f = fieldnames(P);
for n = 1:numel(f), assignin(ws, f{n}, P.(f{n})); end
set_case(mdl, base_case);

% ---- Top level ----
add(mdl,'SubSystem','Reference',      [ 30  60 120 120]);
add(mdl,'SubSystem','Controller',     [190  50 320 150]);
add(mdl,'SubSystem','Mixer',          [370  70 460 130]);
add(mdl,'SubSystem','Motors',         [510  70 600 130]);
add(mdl,'SubSystem','Quadcopter 6DOF',[660  60 800 150]);
add(mdl,'SubSystem','Disturbance',    [510 190 600 240]);
add(mdl,'SubSystem','Sensors',        [510 290 600 360]);
add(mdl,'Clock','Clock',              [860 260 890 290]);
logs = {'log_pos','log_rate','log_T','log_time'};
ypos = [60 110 200 260];
for n = 1:4
    add(mdl,'ToWorkspace',logs{n},[930 ypos(n) 1020 ypos(n)+30], ...
        'VariableName',logs{n},'SaveFormat','Array','MaxDataPoints','inf','SampleTime','-1');
end

build_source([mdl '/Reference'],  '0','ref');
build_source([mdl '/Disturbance'],'t_dist','dist');
build_controller([mdl '/Controller']);
build_mixer([mdl '/Mixer']);
build_motors([mdl '/Motors']);
build_quad([mdl '/Quadcopter 6DOF']);
build_sensors([mdl '/Sensors']);

wire(mdl,'Reference/1','Controller/1');
wire(mdl,'Sensors/1','Controller/2');
wire(mdl,'Sensors/2','Controller/3');
wire(mdl,'Controller/1','Mixer/1');
wire(mdl,'Mixer/1','Motors/1');
wire(mdl,'Motors/1','Quadcopter 6DOF/1');
wire(mdl,'Disturbance/1','Quadcopter 6DOF/2');
wire(mdl,'Quadcopter 6DOF/1','Sensors/1');
wire(mdl,'Quadcopter 6DOF/2','Sensors/2');
wire(mdl,'Quadcopter 6DOF/1','log_pos/1');
wire(mdl,'Quadcopter 6DOF/2','log_rate/1');
wire(mdl,'Motors/1','log_T/1');
wire(mdl,'Clock/1','log_time/1');

subs = {'Controller','Mixer','Motors','Sensors','Reference','Disturbance','Quadcopter 6DOF', ...
    'Quadcopter 6DOF/Rotation','Quadcopter 6DOF/Euler angles','Quadcopter 6DOF/Translation'};
for n = 1:numel(subs), tidy([mdl '/' subs{n}]); end
end

function add(sys, type, name, pos, varargin)
add_block(['built-in/' type],[sys '/' name],'Position',pos,varargin{:});
end

function wire(sys, from, to)
add_line(sys, from, to, 'autorouting','on');
end

function tidy(sys)
% Automatic layout (only changes how the diagram looks)
old = warning('off','all');      % hide the harmless layout warning
try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
warning(old);
end

function build_source(sys, t0, value)
add(sys,'Step','Step',[40 40 80 80],'Time',t0,'Before','zeros(1,6)','After',value,'SampleTime','0');
add(sys,'Outport','out',[140 50 170 70]);
wire(sys,'Step/1','out/1');
end

function build_controller(sys)
% Outer loop: position/angle error -> desired rate
% Inner loop: rate error -> thrust, torque or tilt command
% The inner block is a 2-DOF PID with c = 0: P and I act on the rate error,
% D acts on the measured rate only, so a command step causes no D kick.
ax = {'z','roll','pitch','yaw','x','y'};
add(sys,'Inport','ref',[20 100 50 120]);
add(sys,'Inport','pos_m',[20 300 50 320]);
add(sys,'Inport','rate_m',[20 500 50 520]);
add(sys,'Demux','Split ref',[100 40 105 640],'Outputs','6');
add(sys,'Demux','Split pos',[100 700 105 1300],'Outputs','6');
add(sys,'Demux','Split rate',[100 1360 105 1960],'Outputs','6');
add(sys,'Mux','Join',[800 40 805 440],'Inputs','4');
add(sys,'Outport','u',[860 230 890 250]);
wire(sys,'ref/1','Split ref/1');  wire(sys,'pos_m/1','Split pos/1');
wire(sys,'rate_m/1','Split rate/1');
for i = 1:6
    y = 100*i-50;  n = num2str(i);
    add(sys,'Sum',['e ' ax{i}],[300 y 320 y+25],'Inputs','+-');
    add_pid('PID Controller',[sys '/Outer ' ax{i}],[350 y-10 430 y+35], ...
        'P',['Ko(' n ')'],'I',['Koi(' n ')'],'D',['Kod(' n ')'], ...
        'UpperSaturationLimit',['rmax(' n ')'],'LowerSaturationLimit',['-rmax(' n ')']);
    add_pid('PID Controller (2DOF)',[sys '/Inner ' ax{i}],[560 y-10 660 y+35], ...
        'P',['Kp(' n ')'],'I',['Ki(' n ')'],'D',['Kd(' n ')'],'b','1','c','0', ...
        'UpperSaturationLimit',['umax(' n ')'],'LowerSaturationLimit',['-umax(' n ')']);
    wire(sys,['Split pos/' n],['e ' ax{i} '/2']);
    wire(sys,['e ' ax{i} '/1'],['Outer ' ax{i} '/1']);
    wire(sys,['Outer ' ax{i} '/1'],['Inner ' ax{i} '/1']);
    wire(sys,['Split rate/' n],['Inner ' ax{i} '/2']);
    if i <= 4, wire(sys,['Inner ' ax{i} '/1'],['Join/' n]); end
end
% x output -> pitch command, y output -> roll command (with the minus sign).
% att_mode = 1 disconnects x and y, for testing roll and pitch on their own.
add(sys,'Gain','x to pitch',[470 560 540 590],'Gain','1-att_mode');
add(sys,'Gain','y to roll',[470 660 540 690],'Gain','-(1-att_mode)');
add(sys,'Gain','Roll test ref',[150 160 220 185],'Gain','att_mode');
add(sys,'Gain','Pitch test ref',[150 260 220 285],'Gain','att_mode');
add(sys,'Sum','Roll ref',[250 160 270 185],'Inputs','++');
add(sys,'Sum','Pitch ref',[250 260 270 285],'Inputs','++');
for i = [1 4 5 6], wire(sys,sprintf('Split ref/%d',i),['e ' ax{i} '/1']); end
wire(sys,'Split ref/2','Roll test ref/1');   wire(sys,'Roll test ref/1','Roll ref/1');
wire(sys,'Split ref/3','Pitch test ref/1');  wire(sys,'Pitch test ref/1','Pitch ref/1');
wire(sys,'Inner y/1','y to roll/1');   wire(sys,'y to roll/1','Roll ref/2');
wire(sys,'Inner x/1','x to pitch/1');  wire(sys,'x to pitch/1','Pitch ref/2');
wire(sys,'Roll ref/1','e roll/1');   wire(sys,'Pitch ref/1','e pitch/1');
wire(sys,'Join/1','u/1');
end

function add_pid(lib, path, pos, varargin)
% Simulink PID block with derivative filter 1/(tf*s+1), output limit and
% anti-windup (the integrator stops while the output is at its limit)
add_block(['simulink/Continuous/' lib], path, 'Position', pos);
set_param(path,'Controller','PID');
set_param(path, varargin{:});
set_param(path,'N','1/tf','LimitOutput','on');
set_param(path,'AntiWindupMode','clamping');
end

function build_mixer(sys)
% Adds the hover weight and converts [dU tau_x tau_y tau_z] to 4 thrusts
add(sys,'Inport','u',[20 50 50 70]);
add(sys,'Constant','Hover weight',[20 110 90 140],'Value','[m*g 0 0 0]');
add(sys,'Sum','Add',[130 50 160 110],'Inputs','++');
add(sys,'Gain','Inverse mixer',[200 55 290 105],'Gain','Binv','Multiplication','Matrix(K*u)');
add(sys,'Saturate','Thrust limit',[330 60 380 100],'UpperLimit','Tmax','LowerLimit','0');
add(sys,'Outport','T_cmd',[420 70 450 90]);
wire(sys,'u/1','Add/1');  wire(sys,'Hover weight/1','Add/2');
wire(sys,'Add/1','Inverse mixer/1');  wire(sys,'Inverse mixer/1','Thrust limit/1');
wire(sys,'Thrust limit/1','T_cmd/1');
end

function build_motors(sys)
% Four first-order lags 1/(tm*s+1), starting at hover thrust
lag(sys,'T_cmd','T','1/tm','m*g/4*ones(1,4)','');
end

function lag(sys, inname, outname, gain, ic, tag)
add(sys,'Inport',inname,[20 50 50 70]);
add(sys,'Sum',['Sum' tag],[90 45 120 75],'Inputs','+-');
add(sys,'Gain',['Rate' tag],[150 45 200 75],'Gain',gain);
add(sys,'Integrator',['Integrator' tag],[230 45 270 75],'InitialCondition',ic);
add(sys,'Outport',outname,[320 50 350 70]);
wire(sys,[inname '/1'],['Sum' tag '/1']);
wire(sys,['Sum' tag '/1'],['Rate' tag '/1']);
wire(sys,['Rate' tag '/1'],['Integrator' tag '/1']);
wire(sys,['Integrator' tag '/1'],['Sum' tag '/2']);
wire(sys,['Integrator' tag '/1'],[outname '/1']);
end

function build_sensors(sys)
% First-order sensor filters, plus optional white noise on p, q, r
lag(sys,'pos','pos_m','1/tf','zeros(1,6)',' pos');
add(sys,'Inport','rate',[20 150 50 170]);
add(sys,'RandomNumber','Noise',[20 210 60 240],'Mean','zeros(1,6)','Variance','ones(1,6)', ...
    'Seed','[1 2 3 4 5 6]','SampleTime','0.001');
add(sys,'Gain','Noise level',[90 210 160 240],'Gain','gyro_noise*[0 1 1 1 0 0]');
add(sys,'Sum','Sum rate',[190 145 220 195],'Inputs','++-');
add(sys,'Gain','Rate gain',[250 150 300 180],'Gain','1/tf');
add(sys,'Integrator','Integrator rate',[330 150 370 180],'InitialCondition','zeros(1,6)');
add(sys,'Outport','rate_m',[420 155 450 175]);
wire(sys,'Noise/1','Noise level/1');
wire(sys,'rate/1','Sum rate/1');  wire(sys,'Noise level/1','Sum rate/2');
wire(sys,'Sum rate/1','Rate gain/1');  wire(sys,'Rate gain/1','Integrator rate/1');
wire(sys,'Integrator rate/1','Sum rate/3');  wire(sys,'Integrator rate/1','rate_m/1');
end

function build_quad(sys)
% Nonlinear Newton-Euler model
% pos = [z phi theta psi x y],  rate = [vz p q r vx vy]
add(sys,'Inport','T',[20 60 50 80]);
add(sys,'Inport','Dist',[20 160 50 180]);
add(sys,'Gain','Forces and torques',[90 50 190 90],'Gain','Bmix','Multiplication','Matrix(K*u)');
add(sys,'SubSystem','Rotation',[250 130 350 200]);
add(sys,'SubSystem','Euler angles',[400 130 500 200]);
add(sys,'SubSystem','Translation',[550 50 650 140]);
fcn_block([sys '/Rotation'],{'F','D','w'},[4 6 3], ...
   {'p_dot','((Iy-Iz)*Iscale*u(12)*u(13)+u(2)+u(6))/(Ix*Iscale)'; ...
    'q_dot','((Iz-Ix)*Iscale*u(11)*u(13)+u(3)+u(7))/(Iy*Iscale)'; ...
    'r_dot','((Ix-Iy)*Iscale*u(11)*u(12)+u(4)+u(8))/(Iz*Iscale)'});
fcn_block([sys '/Euler angles'],{'w','ang'},[3 3], ...
   {'phi_dot','u(1)+(u(2)*sin(u(4))+u(3)*cos(u(4)))*tan(u(5))'; ...
    'theta_dot','u(2)*cos(u(4))-u(3)*sin(u(4))'; ...
    'psi_dot','(u(2)*sin(u(4))+u(3)*cos(u(4)))/cos(u(5))'});
tr = [sys '/Translation'];
fcn_block(tr,{'F','D','ang'},[4 6 3], ...
   {'x_ddot','(u(1)*(cos(u(13))*sin(u(12))*cos(u(11))+sin(u(13))*sin(u(11)))+u(9))/m'; ...
    'y_ddot','(u(1)*(sin(u(13))*sin(u(12))*cos(u(11))-cos(u(13))*sin(u(11)))+u(10))/m'; ...
    'z_ddot','(u(1)*cos(u(12))*cos(u(11))+u(5))/m-g'});
% Second integration: velocity [vx vy vz] -> position [x y z]
add(tr,'Integrator','Position',[520 120 560 150],'InitialCondition','zeros(1,3)');
add(tr,'Outport','xyz',[620 125 650 145]);
wire(tr,'Integrator/1','Position/1');  wire(tr,'Position/1','xyz/1');
% Collect the outputs
add(sys,'Demux','Split v',[700 40 705 100],'Outputs','3');
add(sys,'Demux','Split p',[700 120 705 180],'Outputs','3');
add(sys,'Mux','Join pos',[780 110 785 200],'Inputs','[1 3 1 1]');
add(sys,'Mux','Join rate',[780 20 785 100],'Inputs','[1 3 1 1]');
add(sys,'Outport','pos',[840 145 870 165]);
add(sys,'Outport','rate',[840 50 870 70]);
wire(sys,'T/1','Forces and torques/1');
wire(sys,'Forces and torques/1','Rotation/1');  wire(sys,'Dist/1','Rotation/2');
wire(sys,'Rotation/1','Rotation/3');
wire(sys,'Rotation/1','Euler angles/1');  wire(sys,'Euler angles/1','Euler angles/2');
wire(sys,'Forces and torques/1','Translation/1');  wire(sys,'Dist/1','Translation/2');
wire(sys,'Euler angles/1','Translation/3');
wire(sys,'Translation/1','Split v/1');  wire(sys,'Translation/2','Split p/1');
wire(sys,'Split p/3','Join pos/1');   wire(sys,'Euler angles/1','Join pos/2');
wire(sys,'Split p/1','Join pos/3');   wire(sys,'Split p/2','Join pos/4');
wire(sys,'Split v/3','Join rate/1');  wire(sys,'Rotation/1','Join rate/2');
wire(sys,'Split v/1','Join rate/3');  wire(sys,'Split v/2','Join rate/4');
wire(sys,'Join pos/1','pos/1');  wire(sys,'Join rate/1','rate/1');
end

function fcn_block(sys, ins, widths, eq)
% inputs -> Mux -> one equation block per state -> Mux -> Integrator
n = numel(ins);  h = 60;
add(sys,'Mux','Inputs',[120 30 125 30+h*n],'Inputs',mat2str(widths));
for i = 1:n
    add(sys,'Inport',ins{i},[30 20+h*i-h 60 40+h*i-h]);
    wire(sys,[ins{i} '/1'],sprintf('Inputs/%d',i));
end
add(sys,'Mux','Join',[380 30 385 210],'Inputs','3');
for i = 1:3
    add(sys,'Fcn',eq{i,1},[170 h*i-30 340 h*i],'Expr',eq{i,2});
    wire(sys,'Inputs/1',[eq{i,1} '/1']);
    wire(sys,[eq{i,1} '/1'],sprintf('Join/%d',i));
end
add(sys,'Integrator','Integrator',[420 100 460 130],'InitialCondition','zeros(1,3)');
add(sys,'Outport','out',[520 60 550 80]);
wire(sys,'Join/1','Integrator/1');  wire(sys,'Integrator/1','out/1');
end
