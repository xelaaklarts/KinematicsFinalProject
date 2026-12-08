%% MME 3381 - Analytical Loop-Closure Kinematic Analysis (5-Second Run)
% Coordinate System: Origin at crank pivot O, +X right, +Y upward.
% All punch displacements below O are NEGATIVE (y_C < 0).
% Velocity (v_y) and Acceleration (a_y) are POSITIVE upward.
clear; clc; close all;

%% 1. Synthesized Mechanism Parameters (mm, rpm)
h    = 15.0;       % Stock thickness [mm]
r1   = 15.0;       % Slider eccentricity (+X) [mm]
r2   = 149.5;      % Crank length [mm]
r3   = 900.0;      % Connecting-rod length [mm]
L_BC = 150.0;      % Wrist pin B to punch tip C [mm]
y_f  = -1145.0;    % Stock bottom Y-coordinate below O [mm]
y_s  = y_f + h;    % Stock top Y-coordinate below O (-1130 mm)
n    = 100.0;      % Crank speed [rpm] (CCW)

w2    = 2*pi*n/60; % Constant crank angular velocity [rad/s] (CCW)
t_end = 5.0;       % Total simulation duration [s]

%% 2. Analytical Loop-Closure Solution (0 to 5 s)
N      = 501;                    % 1 ms time step
t      = linspace(0, t_end, N);   % Time [s]
theta2 = w2 .* t;                 % Crank angle [rad], CCW from +X

% Position Analysis (y_C < 0, measured upward from origin O)
theta3 = -acos((r1 - r2.*cos(theta2)) ./ r3);
y_C    = r2.*sin(theta2) + r3.*sin(theta3) - L_BC; % [mm]

% Velocity Analysis (v_y = dy_C/dt, POSITIVE upward)
w3  = -(r2 .* w2 .* sin(theta2)) ./ (r3 .* sin(theta3));       % [rad/s]
v_y = (r2 .* w2 .* sin(theta3 - theta2)) ./ sin(theta3);       % [mm/s]

% Acceleration Analysis (a_y = d2y_C/dt2, POSITIVE upward, alpha2 = 0)
a3  = -(r2 .* w2^2 .* cos(theta2) + r3 .* w3.^2 .* cos(theta3)) ./ (r3 .* sin(theta3));
a_y = -r2 .* w2^2 .* sin(theta2) - r3 .* w3.^2 .* sin(theta3) + r3 .* a3 .* cos(theta3); % [mm/s^2]

%% 3. Key Verification Metrics (Printed to Command Window)
fprintf('=== ANALYTICAL RESULTS AT THETA_2 = 0 DEG (t = 0 s) ===\n');
fprintf('theta3  = %.3f deg (%.4f rad)\n', rad2deg(theta3(1)), theta3(1));
fprintf('y_C     = %.3f mm\n', y_C(1));
fprintf('w3      = %.4f rad/s\n', w3(1));
fprintf('v_y     = %.3f mm/s (%.4f m/s)  [Positive = Upward]\n', v_y(1), v_y(1)/1000);
fprintf('a3      = %.4f rad/s^2\n', a3(1));
fprintf('a_y     = %.3f mm/s^2 (%.4f m/s^2) [Negative = Downward]\n\n', a_y(1), a_y(1)/1000);

% Extreme Positions, Stroke & Peaks
y_TDC = max(y_C);          % Highest position (least negative: -900.35 mm)
y_BDC = min(y_C);          % Lowest position (most negative: -1199.39 mm)
stroke = y_TDC - y_BDC;
overtravel = y_f - y_BDC;  % Penetration below stock bottom
fprintf('=== FULL-CYCLE PEAKS & SPECS ===\n');
fprintf('y_TDC = %.3f mm | y_BDC = %.3f mm | Stroke = %.3f mm\n', y_TDC, y_BDC, stroke);
fprintf('Over-travel below stock bottom = %.3f mm (Req >= %.1f mm)\n', overtravel, 3*h);
fprintf('v_y range (upward +): [%.2f, %.2f] mm/s\n', min(v_y), max(v_y));
fprintf('a_y range (upward +): [%.2f, %.2f] mm/s^2\n\n', min(a_y), max(a_y));

% Timing Ratio Q (CCW rotation)
th2_TDC = pi/2 + asin(r1/(r3 - r2));
th2_BDC = 3*pi/2 + asin(r1/(r2 + r3));
dth_punch  = th2_BDC - th2_TDC;
dth_return = 2*pi - dth_punch;
Q = dth_punch / dth_return;
fprintf('=== TIMING RATIO & STOCK CONTACT ===\n');
fprintf('theta2_TDC = %.3f deg | theta2_BDC = %.3f deg\n', rad2deg(th2_TDC), rad2deg(th2_BDC));
fprintf('Punch stroke = %.3f deg | Return stroke = %.3f deg | Q = %.4f\n', ...
    rad2deg(dth_punch), rad2deg(dth_return), Q);

% Initial Stock Contact Velocity (y_C = y_s on downward stroke)
yB_c  = y_s + L_BC; % Pin B Y-coordinate at contact (-980 mm)
th2_c = atan2(yB_c, r1) - acos((r2^2 + r1^2 + yB_c^2 - r3^2)/(2*r2*sqrt(r1^2 + yB_c^2)));
th3_c = -acos((r1 - r2*cos(th2_c))/r3);
v_c   = (r2*w2*sin(th3_c - th2_c)/sin(th3_c)) / 1000; % [m/s] (Negative = Downward)
fprintf('Stock contact: theta2 = %.2f deg, theta3 = %.2f deg, v_y_contact = %.3f m/s (|v| = %.3f m/s)\n', ...
    rad2deg(th2_c), rad2deg(th3_c), v_c, abs(v_c));

%% 4. Optional: Load SolidWorks CSV Exports for Superimposed Comparison
use_SW = false;
if use_SW
    sw_pos = readmatrix('SW_Position.csv');     % [Time(s), Y_Disp(mm)]
    sw_vel = readmatrix('SW_Velocity.csv');     % [Time(s), Y_Vel(mm/s)]
    sw_acc = readmatrix('SW_Acceleration.csv'); % [Time(s), Y_Acc(mm/s^2)]
end

%% 5. Publication-Quality Plots (Times New Roman, 0 to 5 s)
set(0, 'DefaultAxesFontName', 'Times New Roman');
set(0, 'DefaultTextFontName', 'Times New Roman');

figure('Color','w','Position',[100 100 900 750]);

% --- Subplot 1: Position y_C(t) ---
subplot(3,1,1); hold on; grid on; box on;
plot(t, y_C, 'k-', 'LineWidth', 1.4, 'DisplayName', 'Analytical (Loop-Closure)');
yline(y_s, '--b', 'y_s = -1130 mm (Stock Top)', 'LabelHorizontalAlignment','left', 'FontName','Times New Roman');
yline(y_f, ':r',  'y_f = -1145 mm (Stock Bottom)', 'LabelHorizontalAlignment','left', 'FontName','Times New Roman');
if use_SW
    plot(sw_pos(:,1), sw_pos(:,2), 'ro', 'MarkerSize', 2.5, 'DisplayName', 'SolidWorks Motion');
end
ylabel('Position y_C (mm)'); title('Punch Tip Kinematics Over 5 Seconds (n = 100 rpm, Origin at O)');
xlim([0 t_end]); legend('Location','northeast');

% --- Subplot 2: Velocity v_y(t) ---
subplot(3,1,2); hold on; grid on; box on;
plot(t, v_y/1000, 'k-', 'LineWidth', 1.4, 'DisplayName', 'Analytical (Loop-Closure)');
if use_SW
    plot(sw_vel(:,1), sw_vel(:,2)/1000, 'ro', 'MarkerSize', 2.5, 'DisplayName', 'SolidWorks Motion');
end
ylabel('Velocity v_y (m/s)');
xlim([0 t_end]); legend('Location','northeast');

% --- Subplot 3: Acceleration a_y(t) ---
subplot(3,1,3); hold on; grid on; box on;
plot(t, a_y/1000, 'k-', 'LineWidth', 1.4, 'DisplayName', 'Analytical (Loop-Closure)');
if use_SW
    plot(sw_acc(:,1), sw_acc(:,2)/1000, 'ro', 'MarkerSize', 2.5, 'DisplayName', 'SolidWorks Motion');
end
xlabel('Time t (s)'); ylabel('Acceleration a_y (m/s^2)');
xlim([0 t_end]); legend('Location','northeast');
%% 6. Export Analytical Plot Data to CSV
% Transpose row vectors to columns using (:) so each variable is a column
T_export = table( ...
    t(:), ...
    rad2deg(theta2(:)), ...
    y_C(:), ...
    v_y(:), ...
    v_y(:)/1000, ...
    a_y(:), ...
    a_y(:)/1000, ...
    'VariableNames', { ...
        'Time_s', ...
        'Theta2_deg', ...
        'Position_yC_mm', ...
        'Velocity_vy_mm_s', ...
        'Velocity_vy_m_s', ...
        'Acceleration_ay_mm_s2', ...
        'Acceleration_ay_m_s2' ...
    });

writetable(T_export, 'MATLAB_Analytical_Data.csv');
disp('Exported data to MATLAB_Analytical_Data.csv');