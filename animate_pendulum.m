function animate_pendulum(X, l, Tsim)

    if nargin < 3
        Tsim = 10;
    end

    x     = X(:,1);
    theta = X(:,3);

    N = size(X,1);
    t = linspace(0, Tsim, N);

    cart_width  = 0.4;
    cart_height = 0.2;

    xmin = min(x) - 0.5;
    xmax = max(x) + 0.5;

    % === Start video ===
    v = VideoWriter('pendulum_animation.mp4', 'MPEG-4');
    v.FrameRate = 30;
    open(v);

    for k = 1:N
        clf;

        % ------- Draw the pendulum animation -------
        subplot(2,1,1)
        hold on; grid on; axis equal;
        plot([0 0], [0 1.2], 'k--');  % reference line

        xc = x(k);
        rectangle('Position',[xc-cart_width/2, 0, cart_width, cart_height],...
                  'FaceColor',[0.2 0.2 0.8]);

        px = xc + l * sin(theta(k));
        py = cart_height + l * cos(theta(k));
        plot([xc, px], [cart_height, py], 'k-', 'LineWidth', 3);
        plot(px, py, 'ro', 'MarkerSize', 12, 'MarkerFaceColor','r');

        axis([xmin xmax -0.2 1.2]);
        title(sprintf('Inverted Pendulum (t = %.2f s)', t(k)));

        % ------- Theta plot -------
        subplot(2,1,2)
        plot(t, theta, 'b'); hold on; grid on;
        plot(t(k), theta(k), 'ro', 'MarkerFaceColor','r');
        xlabel('Time (s)'); ylabel('\theta (rad)');
        ylim([min(theta)-0.1, max(theta)+0.1]);

        drawnow;

        % === Write frame to video ===
        frame = getframe(gcf);
        writeVideo(v, frame);
    end

    close(v);
    disp('✔ Video saved as pendulum_animation.mp4');
end
