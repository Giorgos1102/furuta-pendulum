%% ===================== Δημιουργία του συνεχούς συστήματος========================= 
clc;
% Ts = 0.001; % 1kHz
% Ts = 5e-04; % 200Hz
Ts = 8e-03; %125Hz
sys_cl_new = ss(A_eq_new, B_eq_new, C_eq_new, D_eq_new);
sys_discrete = c2d(sys_cl_new, Ts, 'zoh');

Ad = sys_discrete.A;
Bd = sys_discrete.B;
Cd = sys_discrete.C;
Dd = sys_discrete.D;

disp('Ο Διακριτός Πίνακας Ad είναι:');
disp(Ad)

disp('Ο Διακριτός Πίνακας Bd είναι:');
disp(Bd)

desired_poles_continuous = [m1, m2, m3, m4]; 

desired_poles_discrete = exp(desired_poles_continuous * Ts);

Kd = acker(Ad, Bd, desired_poles_discrete);

disp('Το διακριτό κέρδος Kd είναι:');
disp(Kd)

%%  Προσομοίωσης
t_final = 5;
k_steps = t_final / Ts; 
time = 0:Ts:t_final;

% Αρχικές συνθήκες 
x = [0; 0.17; 0; 0]; 
x_history = zeros(4, length(time));

for k = 1:length(time)
    x_history(:, k) = x;
    u = -Kd * x;
    x = Ad * x + Bd * u;
end

fig2 = figure;
subplot(2,1,1);
plot(time, x_history(1,:), 'b', 'LineWidth', 2); hold on;
plot(time, x_history(2,:), 'r', 'LineWidth', 2); 
xlabel('Time (sec)', 'Interpreter', 'latex');
ylabel('Position (rad)', 'Interpreter', 'latex');
legend('\theta (Arm)', '\alpha (Pendulum)');
title('Discrete Time Response (Positions)','Interpreter', 'latex');
grid on;

subplot(2,1,2);
plot(time, x_history(3,:), 'g', 'LineWidth', 2); hold on;
plot(time, x_history(4,:), 'k', 'LineWidth', 2); 
xlabel('Time (sec)', 'Interpreter', 'latex');
ylabel('Velocity (rad/s)', 'Interpreter', 'latex');
legend('Arm Vel ($\dot{\theta}$)', 'Pendulum Vel ($\dot{\alpha}$)','Interpreter', 'latex');
title('Discrete Time Response (Velocities)','Interpreter', 'latex');
grid on;

sgtitle('Discrete-Position-Velocity-180 degrees-125Hz', 'Interpreter', 'latex'); 

exportgraphics(fig2, 'Discrete Position, Velocity_PI_125Hz.png', 'Resolution', 300);



