%% inv_setup.m
M = 0.5;  
m = 0.2;
b = 0.1;
I = 0.006;
g = 9.81;
l = 0.3;

q = (M+m)*(I+m*l^2) - (m*l)^2;

A = [0, 1, 0, 0;
     0, -(I+m*l^2)*b/q, (m^2*g*l^2)/q, 0;
     0, 0, 0, 1;
     0, -(m*l*b)/q, m*g*l*(M+m)/q, 0];

B = [0;
     (I+m*l^2)/q;
     0;
     m*l/q];

C = eye(4);
D = zeros(4,1);

Q = diag([10 1 100 1]);
R = 0.01;

K = lqr(A,B,Q,R);
