%% Cart–Spring–Damper + Inverted Pendulum
% Live animation + live plots + video recording
clear; clc; close all;

% ---------- Parameters ----------
M = 1.0;
m = 0.2;
l = 0.5;
g = 9.81;

k_cart  = 30;     % spring stiffness
b_cart  = 1.0;    % cart damper
b_pend  = 0.08;   % pendulum joint damping

% Initial conditions
x0 = 0;
xdot0 = 0;
theta0 = deg2rad(2);
thetad0 = 0;

y0    = [x0; xdot0; theta0; thetad0];
tspan = [0 12];

% ---------- Numerical simulation ----------
[t, y] = ode45(@(t,y) dyn(t,y,M,m,l,g,k_cart,b_cart,b_pend), tspan, y0);

x     = y(:,1);
theta = y(:,3);
tMax  = t(end);

% ---------- Prepare Video Writer ----------
videoName = 'cart_pendulum_sim.mp4';
v = VideoWriter(videoName, 'MPEG-4');
v.FrameRate = 30;
open(v);

% ---------- Figure layout ----------
fig = figure('Position',[200 200 1100 600],'Color','w');

% ============================
%      Animation Axis
% ============================
axAnim = subplot(2,2,[1 3]);
hold(axAnim,'on'); grid(axAnim,'on');
xlabel(axAnim,'x (m)');
ylabel(axAnim,'y (m)');
title(axAnim,'Cart–Spring–Damper + Inverted Pendulum');

cart_width  = 0.4;
cart_height = 0.2;

wall_x        = -1.0;
spring_coils  = 12;
spring_width  = 0.12;
damper_height = 0.10;

xc0 = x(1);
th0 = theta(1);

% Wall
wallLine = plot(axAnim, [wall_x wall_x], [-0.2 cart_height+0.2], ...
                'k','LineWidth',3);

% Ground
groundLine = plot(axAnim, [xc0-3 xc0+3], [0 0], 'k','LineWidth',1);

% Cart
cartRect = rectangle(axAnim, 'Position', ...
    [xc0 - cart_width/2, 0, cart_width, cart_height], ...
    'LineWidth',1.5,'FaceColor',[0.9 0.9 0.9]);

% Pendulum
px0 = xc0; py0 = cart_height;
bx0 = px0 + l*sin(th0);
by0 = py0 + l*cos(th0);
rodLine = plot(axAnim, [px0 bx0], [py0 by0], 'k','LineWidth',2);
bobPt   = plot(axAnim, bx0, by0, 'ko','MarkerSize',8,'MarkerFaceColor','k');

% Spring
springLine = plot(axAnim, [wall_x xc0], [cart_height/2 cart_height/2], ...
                  'k','LineWidth',1.4);

% Damper (body + rod)
damperBody = rectangle(axAnim, 'Position', ...
    [wall_x, cart_height/2 - damper_height/2, 0.3, damper_height], ...
    'FaceColor',[0.8 0.8 0.8],'LineWidth',1.2);
damperRod = plot(axAnim, [wall_x xc0], [cart_height/2 cart_height/2], ...
                 'LineWidth',3,'Color',[0.3 0.3 0.3]);

axis(axAnim,'equal');
xlim(axAnim,[xc0-2 xc0+2]);
ylim(axAnim,[-0.4 l+0.8]);

% ============================
%      Cart Position Plot
% ============================
axX = subplot(2,2,2);
hold(axX,'on'); grid(axX,'on');
plot(axX,t,x,':')
lineX    = plot(axX,t(1),x(1),'LineWidth',1.6);
cursorX  = xline(axX,t(1),'r--');
xlabel(axX,'Time (s)');
ylabel(axX,'x(t) [m]');
title(axX,'Cart Position');
xlim(axX,[0 tMax]);

% ============================
%      Pendulum Angle Plot
% ============================
axTh = subplot(2,2,4);
hold(axTh,'on'); grid(axTh,'on');
plot(axTh,t,rad2deg(theta),':')
lineTh    = plot(axTh,t(1),rad2deg(theta(1)),'LineWidth',1.6);
cursorTh  = xline(axTh,t(1),'r--');
xlabel(axTh,'Time (s)');
ylabel(axTh,'\theta(t) [deg]');
title(axTh,'Pendulum Angle (0 = upright)');
xlim(axTh,[0 tMax]);

drawnow;

% ============================
%      Animation Loop
% ============================
n    = length(t);
step = 2;   % skip steps for speed

for k = 1:step:n
    tk = t(k);
    xc = x(k);
    th = theta(k);

    % --- CART ---
    set(cartRect,'Position',[xc - cart_width/2, 0, cart_width, cart_height]);

    % --- GROUND ---
    set(groundLine,'XData',[xc-3 xc+3]);

    % --- PENDULUM ---
    px = xc; py = cart_height;
    bx = px + l*sin(th);
    by = py + l*cos(th);
    set(rodLine,'XData',[px bx],'YData',[py by]);
    set(bobPt, 'XData',bx,'YData',by);

    % --- SPRING ---
    spring_start = [wall_x, cart_height/2];
    spring_end   = [xc - cart_width/2 - 0.05, cart_height/2];

    xs = linspace(spring_start(1), spring_end(1), spring_coils*2);
    ys = spring_start(2) + spring_width * sin(2*pi*(0:length(xs)-1)/length(xs));
    set(springLine,'XData',xs,'YData',ys);

    % --- DAMPER ---
    damper_start = spring_start(1) + 0.1;
    damper_end   = spring_end(1) - 0.15;

    set(damperBody,'Position',[ ...
        damper_start, cart_height/2 - damper_height/2, ...
        damper_end - damper_start, damper_height ]);

    set(damperRod,'XData',[damper_end spring_end(1)], ...
                  'YData',[cart_height/2 cart_height/2]);

    % --- CAMERA ---
    xlim(axAnim,[xc-2 xc+2]);

    % --- LIVE PLOTS ---
    set(lineX,'XData',t(1:k),'YData',x(1:k));
    set(cursorX,'Value',tk);

    set(lineTh,'XData',t(1:k),'YData',rad2deg(theta(1:k)));
    set(cursorTh,'Value',tk);

    % --- Title Update ---
    title(axAnim,sprintf('Animation (t = %.2f s)',tk));

    drawnow;

    % --- RECORD FRAME ---
    frame = getframe(fig);
    writeVideo(v, frame);
end

% Finish video
close(v);
disp("Video saved to: " + videoName);

%% ---------- Dynamics ----------
function dy = dyn(t,y,M,m,l,g,k_cart,b_cart,b_pend)
    x   = y(1);
    xd  = y(2);
    th  = y(3);
    thd = y(4);

    % External force profile
    F = inputForce(t);

    % Effective force on cart
    F_eff = F - k_cart*x - b_cart*xd;

    den = M + m*sin(th)^2;

    xdd  = (F_eff + m*l*thd^2*sin(th) - m*g*sin(th)*cos(th)) / den;

    thdd = (-F_eff*cos(th) + (M+m)*g*sin(th) ...
           - m*l*thd^2*sin(th)*cos(th) - b_pend*thd) ...
           / (l*den);

    dy = [xd; xdd; thd; thdd];
end

%% ---------- Force profile ----------
function F = inputForce(t)
    Fmax = 1;

    if t < 2
        F = 0;
    elseif t < 2.7
        F = Fmax;
    elseif t < 3.4
        F = -Fmax;
    elseif t < 6
        F = 0.8 * sin(2*pi*0.7*(t-3.4));
    else
        F = 0;
    end
end
