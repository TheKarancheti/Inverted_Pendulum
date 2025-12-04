function cart_lqr_setup()
    % Physical parameters
    M = 0.5;    % cart mass (kg)
    m = 0.2;    % pendulum mass (kg)
    b = 0.1;    % cart friction (N s/m)
    I = 0.006;  % pendulum inertia about COM (kg m^2)
    g = 9.81;   % gravity (m/s^2)
    l = 0.3;    % distance to pendulum COM (m)

    % Linearized dynamics around upright (your original form)
    q = (M + m) * (I + m*l^2) - (m*l)^2;

    A = [0, 1, 0, 0;
         0, -(I + m*l^2)*b/q,  (m^2*g*l^2)/q, 0;
         0, 0, 0, 1;
         0, -(m*l*b)/q, m*g*l*(M + m)/q, 0];

    B = [0;
         (I + m*l^2)/q;
         0;
         m*l/q];

    C = eye(4);
    D = zeros(4,1);

    % LQR weights (you can tune later)
    Q = diag([10 1 100 1]);
    R = 0.1;

    K = lqr(A, B, Q, R);

    % Push variables into base workspace for Simulink
    assignin('base','M',M);
    assignin('base','m',m);
    assignin('base','b',b);
    assignin('base','I',I);
    assignin('base','g',g);
    assignin('base','l',l);

    assignin('base','A',A);
    assignin('base','B',B);
    assignin('base','C',C);
    assignin('base','D',D);
    assignin('base','Q',Q);
    assignin('base','R',R);
    assignin('base','K',K);

    fprintf('LQR gain K = [%.3f  %.3f  %.3f  %.3f]\n', K);
end
