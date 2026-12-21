clear all;close all;clc

%% ======================Ορισμός Παραμέτρων Συστήματος (Ενδεικτικές τιμές)======================

mp = 0.024;
mr = 0.0975;
Lr = 0.085;
Lp = 0.129;
J = 1.5278 * 10^-5;
Jr = J + 5.87e-5;    % Ροπή αδράνειας βραχίονα [kg*m^2]
Jp = (1/12)* mp *Lp^2;   % Ροπή αδράνειας εκκρεμούς [kg*m^2]
Dr = 3.1392e-5;   % Απόσβεση βραχίονα [N*m*s/rad]
Dp = 0.0005;  % Απόσβεση εκκρεμούς [N*m*s/rad]
g  = 9.81;  % Βαρύτητα [m/s^2]

%% ======================Συμβολικές Μεταβλητές======================

% x1 = theta (γωνία βραχίονα)
% x2 = alpha (γωνία εκκρεμούς)
% x3 = theta_dot (ταχύτητα βραχίονα)
% x4 = alpha_dot (ταχύτητα εκκρεμούς)

syms x1 x2 x3 x4 u real
syms theta_ddot alpha_ddot real

theta = x1;
alpha = x2;
theta_dot = x3;
alpha_dot = x4;

%% ====================== Εισαγωγή των Μη Γραμμικών Εξισώσεων ======================

% ====================== Equation 2-1 ======================
eq1_LHS = (mp*Lr^2 + (1/4)*mp*Lp^2 - (1/4)*mp*Lp^2*cos(alpha)^2 + Jr)*theta_ddot ...
        + ((1/2)*mp*Lp*Lr*cos(alpha))*alpha_ddot ...
        + ((1/2)*mp*Lp^2*sin(alpha)*cos(alpha))*theta_dot*alpha_dot ...
        - ((1/2)*mp*Lp*Lr*sin(alpha))*alpha_dot^2;

eq1_RHS = u - Dr*theta_dot; 

% ====================== Equation 2-2 ======================
eq2_LHS = ((1/2)*mp*Lp*Lr*cos(alpha))*theta_ddot ...
        + (Jp + (1/4)*mp*Lp^2)*alpha_ddot ...
        - (1/4)*mp*Lp^2*cos(alpha)*sin(alpha)*theta_dot^2 ...
        + (1/2)*mp*Lp*g*sin(alpha);

eq2_RHS = -Dp*alpha_dot;

% ====================== Σύστημα εξισώσεων ======================
eq1 = eq1_LHS == eq1_RHS;
eq2 = eq2_LHS == eq2_RHS;

% Επίλυση ως προς τις επιταχύνσεις (theta_ddot, alpha_ddot)
sol = solve([eq1, eq2], [theta_ddot, alpha_ddot]);

f3 = sol.theta_ddot; % Επιτάχυνση βραχίονα
f4 = sol.alpha_ddot; % Επιτάχυνση εκκρεμούς

%% ======================Ορισμός Διανύσματος Καταστάσεων f(x,u)======================
% x_dot = [theta_dot; alpha_dot; theta_ddot; alpha_ddot]
f = [x3; 
     x4; 
     f3; 
     f4];

% Εξισώσεις εξόδων 
h = [x1; x2]; 

% Διάνυσμα καταστάσεων
x = [x1; x2; x3; x4];

%% ====================== Υπολογισμός Ιακωβιανών - Γραμμικοποίηση ======================
A_sym = jacobian(f, x);
B_sym = jacobian(f, u);
C_sym = jacobian(h, x);
D_sym = jacobian(h, u);

%% ====================== Σημείο Ισορροπίας ======================
x1_eq = 0;
x2_eq = pi; 
x3_eq = 0;
x4_eq = 0;
u_eq  = 0;


A_eq = subs(A_sym, {x1, x2, x3, x4, u}, {x1_eq, x2_eq, x3_eq, x4_eq, u_eq});
B_eq = subs(B_sym, {x1, x2, x3, x4, u}, {x1_eq, x2_eq, x3_eq, x4_eq, u_eq});
C_eq = subs(C_sym, {x1, x2, x3, x4, u}, {x1_eq, x2_eq, x3_eq, x4_eq, u_eq});
D_eq = subs(D_sym, {x1, x2, x3, x4, u}, {x1_eq, x2_eq, x3_eq, x4_eq, u_eq});

A_eq_new = double(A_eq);
B_eq_new = double(B_eq);
C_eq_new = double(C_eq);
D_eq_new = double(D_eq);

sys_openloop = ss(A_eq_new, B_eq_new, C_eq_new, D_eq_new);
poles_openLoop = pole(sys_openloop)

%Ελεγξιμότητα και παρατηρησιμότητα
R = ctrb(A_eq_new, B_eq_new);
disp('Ο πίνακας R έχει rank:');
rank(R)

O = obsv(A_eq_new, C_eq_new);
disp('Ο πίνακας Ο έχει rank:');
rank(O)

%% ====================== Εμφάνιση Αποτελεσμάτων ======================
disp('=== Linearized System Matrices (Upright Position) ===');
disp('Matrix A:');
disp(double(A_eq));

disp('Matrix B:');
disp(double(B_eq));

disp('Matrix C:');
disp(double(C_eq));

disp('Matrix D:');
disp(double(D_eq));

%% ====================== Pole Placement ======================

zita = 0.7;
omega_n = 4;
omega_d = omega_n * sqrt(1-zita^2);
sigma = zita*omega_n;
m1 = -sigma + j*omega_d;
m2 = -sigma - j*omega_d;
m3 = -25;
m4 = -25;

% Διάνυσμα με όλους τους πόλους
desired_poles = [m1, m2, m3, m4];

K = acker(A_eq_new, B_eq_new, desired_poles)
A_new = A_eq_new - B_eq_new*K;

sys_cl = ss(A_new, B_eq_new, C_eq_new, D_eq_new);


x0 = [0; 1.5*0.17; 0; 0]; 

t = 0:0.001:4; 

[y, t, x] = initial(sys_cl, x0, t);
torque = -x*K';


fig1 = figure('Name', ' Results: Position, Velocity & Torque');
%Γράφημα Θέσεων (Radians)
subplot(3,1,1);
plot(t, x(:,1), 'LineWidth', 2); hold on;
plot(t, x(:,2), 'LineWidth', 2);
xlabel('Time (sec)', 'Interpreter', 'latex');
ylabel('Position (rad)', 'Interpreter', 'latex');
legend('Arm (\theta)', 'Pendulum (\alpha)');
title('Positions (Radians)', 'Interpreter', 'latex');
grid on;

%Γράφημα Ταχυτήτων (Radians/sec)
subplot(3,1,2);
plot(t, x(:,3), 'LineWidth', 2); hold on;
plot(t, x(:,4), 'LineWidth', 2);
xlabel('Time (sec)', 'Interpreter', 'latex');
ylabel('Velocity (rad/s)', 'Interpreter', 'latex');
legend('Arm Vel ($\dot{\theta}$)', 'Pendulum Vel ($\dot{\alpha}$)', 'Interpreter', 'latex');
title('Velocities (Radians/sec)', 'Interpreter', 'latex');
grid on;

%Γράφημα Ροπής (Nm)
subplot(3,1,3);
plot(t, torque, 'r', 'LineWidth', 2);
xlabel('Time (sec)', 'Interpreter', 'latex');
ylabel('Torque (Nm)', 'Interpreter', 'latex');
title(['Control Effort (Torque). Max: ', num2str(max(abs(torque))), ' Nm'], 'Interpreter', 'latex');
grid on;


sgtitle('Position, Velocity & Torque for balance position at 180 degrees', 'Interpreter', 'latex'); 


% Αποθήκευση σε PNG 
exportgraphics(fig1, 'Position, Velocity & Torque.png', 'Resolution', 300);


%============================== Για το Simulink model ======================
% figure ('Name', 'Result: Position');
% subplot(2,1,1);
% plot(t,q1);hold on;
% % plot(t, q1_obs);
% legend('q1');
% xlabel('time (s)')
% ylabel('Angle (rad)');
% title("Angle - Controler - q1")
% grid on;
% 
% subplot(2,1,2);
% plot(t,q2);hold on;
% % plot(t, q2_obs, 'r','--');
% legend('q2');
% xlabel('time (s)')
% ylabel('Angle (rad)');
% title("Angle - Controler  - q2")
% grid on;
% 
% figure ('Name', 'Result: Velocity');
% subplot(2,1,1);
% plot(t,dq1);hold on;
% % plot(t, dq1_obs, 'r','--');
% legend('dq1');
% xlabel('time (s)')
% ylabel('Angular Velocity (rad/s)');
% title("Angular Velocity - Controler ")
% grid on;
% 
% subplot(2,1,2);
% plot(t,dq2);hold on;
% % plot(t, dq2_obs, 'r','--');
% legend('dq2');
% xlabel('time (s)')
% ylabel('Angular Velocity  (rad/s)');
% title("Angular Velocity - Controler ")
% grid on;
% 
% figure ('Name', 'Result: Torque');
% % subplot(2,3,5);
% plot(t,u);
% legend('u');
% xlabel('time (s)')
% ylabel('Commanded Torque (Nm)');
% title('Torque')
% grid on;
