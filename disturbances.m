%% Cart–pendulum: strong LQR + high disturbance
% Cart moves fast, pendulum oscillates less
clear; clc; close all;

%% ---------- Parameters ----------
M = 1.0;      % Cart mass (kg)
m = 0.2;      % Pendulum mass (kg)
l = 0.5;      % Pendulum length (m)
g = 9.81;     % Gravity (m/s^2)

% Damping
b_cart = 0.2;
b_pend = 0.3;

% Initial state: [x; xdot; theta; thetad]
x0      = 0;
xdot0   = 0;
theta0  = deg2rad(10);    % small initial tilt
thetad0 = 0;
y0 = [x0; xdot0; theta0; thetad0];

% Longer window to watch behavior
tspan = [0 12];

%% ---------- LQR design (around upright) ----------
A = [ 0, 1, 0, 0;
      0, -b_cart/M, -m*g/M, 0;
      0, 0, 0, 1;
      0, 0, (M+m)*g/(l*M), -b_pend/(l*M) ];

B = [ 0;
      1/M;
      0;
     -1/(l*M) ];

% MUCH stronger focus on keeping theta small
Q = diag([0.01, 0.001, 1500, 250]);   % <<< huge weights on theta, theta_dot
R = 0.02;                             % <<< small R = aggressive controller
K = lqr(A, B, Q, R);

% Time when LQR is enabled
t_LQR = 0.3;   % seconds

% ---------- Disturbance settings ----------
t_dist_start = 6.0;     % start time for continuous disturbance
F_dist_amp   = 20.0;    % [N] still strong, but slightly reduced
f_dist       = 0.7;     % [Hz] disturbance frequency
omega_dist   = 2*pi*f_dist;


%% ---------- Simulate dynamics ----------
opts = odeset('RelTol',1e-4,'AbsTol',1e-6,'MaxStep',0.02);
[t, y] = ode45(@(t,y) cart_pendulum_dynamics(t, y, ...
    M, m, l, g, b_cart, b_pend, K, t_LQR, ...
    t_dist_start, F_dist_amp, omega_dist), ...
    tspan, y0, opts);

x     = y(:,1);
theta = y(:,3);
theta_deg = rad2deg(theta);
tMax = t(end);

%% ---------- Setup figure & video ----------
videoName = 'cart_pendulum_fastCart_smallTheta.mp4';
v = VideoWriter(videoName, 'MPEG-4');
v.FrameRate = 30;
open(v);

fig = figure('Color','w');
set(fig,'Position',[100 100 1000 600]);

% --- Animation axis (left) ---
axAnim = subplot(2,2,[1 3]);
hold(axAnim,'on'); grid(axAnim,'on'); axis(axAnim,'equal');

cart_width  = 0.4;
cart_height = 0.2;
pend_length = l;

xc0 = x(1);

ground = plot(axAnim,[xc0-2 xc0+2],[0 0],'k','LineWidth',1.2);
cart   = rectangle(axAnim,'Position',[xc0 - cart_width/2, 0, cart_width, cart_height], ...
                   'LineWidth',1.5);

px = xc0; py = cart_height;
th0 = theta(1);
bx0 = px + pend_length * sin(th0);
by0 = py + pend_length * cos(th0);
rod = plot(axAnim,[px bx0],[py by0],'LineWidth',2);
bob = plot(axAnim,bx0,by0,'o','MarkerSize',8,'MarkerFaceColor','k');

xlabel(axAnim,'x (m)');
ylabel(axAnim,'y (m)');
xlim(axAnim,[xc0-2 xc0+2]);
ylim(axAnim,[-0.2 pend_length+0.8]);
title(axAnim,'Cart–Pendulum: fast cart, small θ');

% --- Cart position plot x(t) (top-right) ---
axX = subplot(2,2,2);
hold(axX,'on'); grid(axX,'on');
plot(axX,t,x,':');                            % full trajectory (faint)
lineX   = plot(axX,t(1),x(1),'LineWidth',1.5);% live trace
cursorX = xline(axX,t(1),'r--');             % moving time cursor
xlabel(axX,'Time (s)');
ylabel(axX,'x (m)');
title(axX,'Cart Position');
xlim(axX,[0 tMax]);

% --- Pendulum angle plot theta(t) (bottom-right) ---
axTh = subplot(2,2,4);
hold(axTh,'on'); grid(axTh,'on');
plot(axTh,t,theta_deg,':');
lineTh   = plot(axTh,t(1),theta_deg(1),'LineWidth',1.5);
cursorTh = xline(axTh,t(1),'r--');
xlabel(axTh,'Time (s)');
ylabel(axTh,'\theta (deg)');
title(axTh,'Pendulum Angle (0 = upright)');
xlim(axTh,[0 tMax]);

drawnow;

%% ---------- Animation loop ----------
n    = length(t);
step = 2;    % use >1 to speed up drawing

for k = 1:step:n
    if ~ishandle(fig) || ~ishandle(cart) || ~ishandle(rod) || ~ishandle(bob)
        disp('Figure closed, stopping animation.');
        break;
    end

    tk = t(k);
    xk = x(k);
    thk = theta(k);

    % --- Update cart and ground ---
    set(cart,'Position',[xk - cart_width/2, 0, cart_width, cart_height]);
    set(ground,'XData',[xk-2 xk+2],'YData',[0 0]);

    % --- Update pendulum ---
    px = xk; py = cart_height;
    bx = px + pend_length * sin(thk);
    by = py + pend_length * cos(thk);
    set(rod,'XData',[px bx],'YData',[py by]);
    set(bob,'XData',bx,'YData',by);

    % --- Camera follows cart more widely (fast motion) ---
    xlim(axAnim,[xk-2 xk+2]);

    % --- Update x(t) plot up to current time ---
    set(lineX,'XData',t(1:k),'YData',x(1:k));
    set(cursorX,'Value',tk);

    % --- Update theta(t) plot up to current time ---
    set(lineTh,'XData',t(1:k),'YData',theta_deg(1:k));
    set(cursorTh,'Value',tk);

    % --- Title shows phase ---
    if tk < t_LQR
        phaseText = 'Free (no control)';
    elseif tk < t_dist_start
        phaseText = 'Strong LQR (balancing)';
    else
        phaseText = 'Strong LQR + high sinusoidal disturbance';
    end
    title(axAnim,sprintf('%s   t = %.2f s', phaseText, tk));

    drawnow;

    % --- Save frame to video ---
    frame = getframe(fig);
    writeVideo(v,frame);
end

close(v);
disp(['Video saved as: ' videoName]);


%% ---------- Dynamics: free, then strong LQR, then disturbed LQR ----------
function dy = cart_pendulum_dynamics(t, y, ...
    M, m, l, g, b_cart, b_pend, K, t_LQR, ...
    t_dist_start, F_dist_amp, omega_dist)

    x   = y(1);
    xd  = y(2);
    th  = y(3);
    thd = y(4);

    % ---- LQR control force ----
    if t < t_LQR
        F_ctrl = 0;                       % free phase
    else
        F_ctrl = -K * [x; xd; th; thd];   % LQR phase
    end

    % ---- Continuous disturbance after t_dist_start ----
    if t >= t_dist_start
        F_dist = F_dist_amp * sin(omega_dist * (t - t_dist_start));
    else
        F_dist = 0;
    end

    % Total force
    F = F_ctrl + F_dist;

    % Allow very strong control so theta stays small
    Fmax = 150;                      % N (big!)
    F = max(min(F, Fmax), -Fmax);

    % Effective force with cart damping
    F_eff = F - b_cart * xd;
    den   = M + m * sin(th)^2;

    % Nonlinear dynamics
    xdd = (F_eff + m*l*thd^2*sin(th) - m*g*sin(th)*cos(th)) / den;

    thdd = (-F_eff*cos(th) + (M+m)*g*sin(th) ...
            - l*m*thd^2*sin(th)*cos(th) - b_pend*thd) ...
           / (l*den);

    dy = [xd; xdd; thd; thdd];
end
