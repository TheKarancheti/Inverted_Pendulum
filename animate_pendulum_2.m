function animate_pendulum(X, l, Tsim)
    % X: [N x 4] = [x, xdot, theta, thetadot]
    % l: pendulum length/COM distance
    % Tsim: total simulation time

    if nargin < 3
        Tsim = 10;
    end

    if isempty(X) || size(X,2) < 3
        error('X must be N x 4 with [x, xdot, theta, thetadot].');
    end

    x     = X(:,1);
    theta = X(:,3);

    N = size(X,1);
    t = linspace(0, Tsim, N);

    cart_width  = 0.4;
    cart_height = 0.2;

    xmin = min(x) - 0.5;
    xmax = max(x) + 0.5;
    if xmin == xmax
        xmin = xmin - 1;
        xmax = xmax + 1;
    end

    figure;

    for k = 1:N
        clf;

        % --- Top: cart + pendulum ---
        subplot(2,1,1);
        hold on; grid on; axis equal;

        % reference vertical at x = 0
        plot([0 0], [0 1.2], 'k--');

        xc = x(k);
        rectangle('Position',[xc-cart_width/2, 0, cart_width, cart_height], ...
                  'FaceColor',[0.2 0.2 0.8]);

        % theta = 0 => straight up
        px = xc + l*sin(theta(k));
        py = cart_height + l*cos(theta(k));
        plot([xc, px], [cart_height, py], 'k-', 'LineWidth', 3);
        plot(px, py, 'ro', 'MarkerSize', 10, 'MarkerFaceColor','r');

        axis([xmin xmax -0.2 1.2]);
        title(sprintf('Cart–Pendulum (t = %.2f s)', t(k)));
        xlabel('x (m)');
        ylabel('height (m)');

        % --- Bottom: theta vs time ---
        subplot(2,1,2);
        plot(t, theta, 'b'); hold on; grid on;
        plot(t(k), theta(k), 'ro', 'MarkerFaceColor','r');
        xlabel('Time (s)');
        ylabel('\theta (rad)');
        if max(theta) == min(theta)
            ylim([theta(1)-0.1, theta(1)+0.1]);
        else
            ylim([min(theta)-0.1, max(theta)+0.1]);
        end

        drawnow;
        pause(0.01);
    end
end
