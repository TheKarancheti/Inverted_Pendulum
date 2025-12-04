%% Cart–pendulum: animation + live plots + video recording
clear; clc; close all;

% ---------- Parameters ----------
M = 1.0;      % Cart mass (kg)
m = 0.2;      % Pendulum mass (kg)
l = 0.5;      % Pendulum length (m) (pivot to COM)
g = 9.81;     % Gravity (m/s^2)

% Damping
b_cart = 0.2;    % N·s/m
b_pend = 0.3;   % N·m·s

% Initial state: [x; xdot; theta; thetad]
% theta from vertical UP (0 = upright)
x0      = 0;
xdot0   = 0;
theta0  = deg2rad(2);    % very small tilt
thetad0 = 0;
y0 = [x0; xdot0; theta0; thetad0];

% Time span
tspan = [0 10];

% ---------- Simulate dynamics ----------
[t, y] = ode45(@(t,y) cart_pendulum_dynamics(t, y, M, m, l, g, b_cart, b_pend), ...
               tspan, y0);

x     = y(:,1);
theta = y(:,3);

% ---------- Setup figure & video ----------
videoName = 'cart_pendulum_sim.mp4';
v = VideoWriter(videoName, 'MPEG-4');
v.FrameRate = 30;     % FPS
open(v);

fig = figure('Color','w');
set(fig, 'Position', [100 100 1000 600]);  % wider window

tMax = t(end);

% Use subplots:
%   (1,1) animation
%   (1,2) x(t)
%   (2,2) theta(t)
%   (2,1) left empty or used for text

% --- Animation axis ---
axAnim = subplot(2,2,[1 3]);
hold(axAnim,'on'); grid(axAnim,'on');
axis(axAnim,'equal');

cart_width  = 0.4;
cart_height = 0.2;
pend_length = l;

% Initial cart position
xc0 = x(1);

% Draw static ground
ground = plot(axAnim, [xc0-3 xc0+3], [0 0], 'k', 'LineWidth', 1);

% Cart (rectangle)
cart = rectangle(axAnim, 'Position', [xc0 - cart_width/2, 0, cart_width, cart_height], ...
                 'LineWidth', 1.5);

% Pivot point marker
px = xc0;
py = cart_height;

% Pendulum rod and bob
th0 = theta(1);
bx0 = px + pend_length * sin(th0);
by0 = py + pend_length * cos(th0);
rod = plot(axAnim, [px bx0], [py by0], 'LineWidth', 2);
bob = plot(axAnim, bx0, by0, 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'k');

xlabel(axAnim,'x (m)');
ylabel(axAnim,'y (m)');
title(axAnim, 'Cart–Pendulum Animation');

% Set initial axis limits (will update as cart moves)
xlim(axAnim, [xc0-2 xc0+2]);
ylim(axAnim, [-0.2, pend_length+0.8]);

% --- Cart position plot x(t) ---
axX = subplot(2,2,2);
hold(axX,'on'); grid(axX,'on');
plot(axX, t, x, ':');  % faint full trajectory as reference
lineX = plot(axX, t(1), x(1), 'LineWidth', 1.5);
xlabel(axX,'Time (s)');
ylabel(axX,'x (m)');
title(axX,'Cart Position');
xlim(axX, [0 tMax]);

% --- Pendulum angle plot theta(t) ---
axTh = subplot(2,2,4);
hold(axTh,'on'); grid(axTh,'on');
plot(axTh, t, rad2deg(theta), ':');  % faint full trajectory
lineTh = plot(axTh, t(1), rad2deg(theta(1)), 'LineWidth', 1.5);
xlabel(axTh,'Time (s)');
ylabel(axTh,'\theta (deg, 0 = upright)');
title(axTh,'Pendulum Angle');
xlim(axTh, [0 tMax]);

% Optional moving vertical line on both plots
cursorX  = xline(axX, t(1), 'r--');
cursorTh = xline(axTh, t(1), 'r--');

drawnow;

% ---------- Animation loop ----------
n = length(t);
step = 2;   % skip some points for speed (2 = every 2nd time step)

for k = 1:step:n
    % Current state
    tk = t(k);
    xk = x(k);
    thk = theta(k);

    % Update cart
    set(cart, 'Position', [xk - cart_width/2, 0, cart_width, cart_height]);

    % Update ground to stay around cart
    set(ground, 'XData', [xk-3 xk+3], 'YData', [0 0]);

    % Pivot
    px = xk;
    py = cart_height;

    % Pendulum bob position (theta from vertical up)
    bx = px + pend_length * sin(thk);
    by = py + pend_length * cos(thk);

    set(rod, 'XData', [px bx], 'YData', [py by]);
    set(bob, 'XData', bx, 'YData', by);

    % Update animation axis limits (camera follows cart)
    xlim(axAnim, [xk-2 xk+2]);
    ylim(axAnim, [-0.2, pend_length+0.8]);

    % Update x(t) plot line up to current time
    set(lineX, 'XData', t(1:k), 'YData', x(1:k));
    set(cursorX, 'Value', tk);

    % Update theta(t) plot
    set(lineTh, 'XData', t(1:k), 'YData', rad2deg(theta(1:k)));
    set(cursorTh, 'Value', tk);

    % Update titles/time
    title(axAnim, sprintf('Cart–Pendulum Animation (t = %.2f s)', tk));

    drawnow;

    % Capture frame for video
    frame = getframe(fig);
    writeVideo(v, frame);
end

% ---------- Finish up ----------
close(v);
disp(['Video saved as: ' videoName]);

%% --------- Dynamics (theta from vertical UP, with damping) ----------
function dy = cart_pendulum_dynamics(t, y, M, m, l, g, b_cart, b_pend)
    % State
    x   = y(1);
    xd  = y(2);
    th  = y(3);   % from vertical UP
    thd = y(4);

    % Cart force profile
    F = cart_force_profile(t);

    % Effective force including viscous friction
    F_eff = F - b_cart * xd;

    % Denominator
    den = M + m * sin(th)^2;

    % Equations of motion
    xdd  = (F_eff + m*l*thd^2*sin(th) - m*g*sin(th)*cos(th)) / den;

    thdd = (-F_eff*cos(th) + (M+m)*g*sin(th) ...
            - l*m*thd^2*sin(th)*cos(th) - b_pend*thd) ...
           / (l*den);

    dy      = zeros(4,1);
    dy(1)   = xd;
    dy(2)   = xdd;
    dy(3)   = thd;
    dy(4)   = thdd;
end

%% --------- Cart force profile (initial kicks + extra wiggle) ----------
function F = cart_force_profile(t)
    Fmax = 1.0;  % small -> small oscillations

    if t < 2
        F = 0;
    elseif t < 2.7
        F = Fmax;         % small push right
    elseif t < 3.4
        F = -Fmax;        % small push left
    elseif t < 6
        % gentle sinusoidal wiggle -> cart moves left/right toward the end
        F = 0.8 * sin(2 * pi * 0.7 * (t - 3.4));
    else
        F = 0;
    end
end
