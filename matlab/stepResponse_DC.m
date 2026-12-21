close all; clear all; clc

%% ================================= Step response =========================
Ra = 4;       
J = 1.5278e-5;        
b = 3.1392e-5;   
Kt = 0.033;     
Kb = 0.033;     
V = 10-0.4;
omega_final = 265.79;

K_theory = Kt/(Ra*b+Kt*Kb);
t_theory = (Ra*J) / (Ra*b+Kt*Kb);

K_exp = omega_final/V;
t_exp = 0.0496; 

num_theory = [K_theory];
den_theory = [t_theory, 1];
sys_motor_theory = tf(num_theory, den_theory)

num_exp = [K_exp];
den_exp = [t_exp, 1];
sys_motor_exp = tf(num_exp, den_exp)

fig3 = figure("Name", "Step Response - Theoretical");
step(sys_motor_theory); 
xlabel('Time (sec)','Interpreter', 'latex');
ylabel('Amplitude','Interpreter', 'latex');
title('Theoretical Step Response','Interpreter', 'latex');
grid on;

fig4 = figure("Name", "Step Response - Experimental");
step(sys_motor_exp);
xlabel("Time",'Interpreter', 'latex');
ylabel("Amplitude",'Interpreter', 'latex');
title("Experimental Step Response",'Interpreter', 'latex');
grid on; 

% sgtitle('Step_Response_Theoretical', 'Interpreter', 'latex'); 

exportgraphics(fig3, 'Step_Response_Theoretical.png', 'Resolution', 300);
exportgraphics(fig4, 'Step_Response_Experimental.png', 'Resolution', 300);


