clear all; close all; clc

%% ============================ Φόρτωση των δεδομένων =====================
data = load('message.txt'); 

% Διαχωρισμός στηλών
time = data(:,1);     
velocity = data(:,2);  


figure;
plot(time, velocity, 'LineWidth', 2);
grid on;
xlabel('Χρόνος (sec)');
ylabel('Ταχύτητα (rad/s)');
title('Υπολογισμός σταθεράς χρόνου');

%% ==================== Εύρεση της σταθεράς χρόνου τ (63.2%) ================================
omega_final = max(velocity); 
target = 0.632 * omega_final;


[velocity_unique, idx] = unique(velocity);
t_target = interp1(velocity_unique, time(idx), target);

hold on;
yline(target, '--r', ['Target: ', num2str(target)]); 
xline(t_target, '--g', ['t = ', num2str(t_target), 's']); 
plot(t_target, target, 'ro', 'MarkerSize', 10, 'LineWidth', 2); 

%% =============================== Εκτύπωση αποτελεσμάτων =====================
fprintf('--- Αποτελέσματα Ανάλυσης ---\n');
fprintf('Τελική Ταχύτητα (omega_final): %.2f rad/s\n', omega_final);
fprintf('Τιμή Στόχου (63.2%%): %.2f rad/s\n', target);
fprintf('Χρονική Στιγμή (t_target): %.4f sec\n', t_target);

