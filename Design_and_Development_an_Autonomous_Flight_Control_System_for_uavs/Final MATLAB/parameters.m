%% Flight test
% Choose 'step', 'disturbance', 'combined' or 'wind'.
test = 'wind';
axisName = 'roll';                % z, roll, pitch, yaw, x, y
Iscale = 1;                       % 1.3 or 0.7 for inertia tests
gyro_noise = 0;                   % rad/s, use 0.02 for gyro test

%% X-frame and motors
m = 1.5;
g = 9.81;
L = 0.131;
Ix = 0.004337;
Iy = Ix;
Iz = 0.0087434;
a = L/sqrt(2);
Thover = m*g/4;
Tmax = 2*Thover;
c = 0.0875/Tmax;
tm = 0.030;                       % motor and ESC lag (s)
tau_f = 0.005;                       % sensor and derivative filter (s)
Bmix = [1 1 1 1; a a -a -a; -a a a -a; c -c c -c];
Binv = Bmix\eye(4);

%% Axis order is z, roll, pitch, yaw, x, y. Sway sign is in the roll command.
axesList = {'z','roll','pitch','yaw','x','y'};
k = [1/m 1/Ix 1/Iy 1/Iz g g];
umax = [m*g 2*a*Tmax 2*a*Tmax 2*c*Tmax 0.35 0.35];
rmax = [2 4 4 1.5 2 2];

%% Single PID, pole placement with retuned design values
zeta = [0.707 1.25 1.25 1 0.707 0.707];
wn = [4 5 5 5 2 2];
p3 = [3 2 2 2 1 1];
Kp = round((wn.^2 + 2*zeta.*wn.*p3)./k,3,'significant');
Ki = round(p3.*wn.^2./k,3,'significant');
Kd = round((p3 + 2*zeta.*wn)./k,3,'significant');

%% Cascade outer P and inner rate PID
Ko = [5 7 7 5 1.25 1.25];
wi = [20 30 30 20 4 4];
Ti = [0.4 0.3 0.3 0.4 1 1];
Td = [0.02 0.02 0.02 0.02 0.1 0.1];
Kpr = round(wi./k,3,'significant');
Kir = round(wi./k./Ti,3,'significant');
Kdr = round(wi./k.*Td,3,'significant');

%% Step inputs in metres and radians, loads in N and N m
ref = zeros(1,6);
dist = zeros(1,6);
att_mode = 0;
t_dist = 1;
Tsim = 14;
switch test
    case {'step','disturbance'}
        i = find(strcmpi(axisName,axesList));
        assert(isscalar(i),'Choose z, roll, pitch, yaw, x or y.')
        att_mode = double(ismember(i,2:4));
        Tsim = 7 + 7*(i>4);
        if strcmp(test,'step')
            steps = [1 pi/18 pi/18 pi/18 1 1];
            ref(i) = steps(i);
        else
            loads = [2 0.1 0.1 0.03 1 1];
            dist(i) = loads(i);
            Tsim = Tsim + 1;
        end
    case {'combined','wind'}
        ref = [1 0 0 pi/18 1 1];
        t_dist = 6;
        if strcmp(test,'wind')
            dist = [-2 0 0 0 1 1];
        end
    otherwise
        error('Unknown flight test.')
end

