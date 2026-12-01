clear; clc; close all;

%% PHYSICAL PARAMETERS

p_phy.m1 = 1.0;  p_phy.m2 = 1.0;  % masses (kg)
p_phy.l1 = 1.0;  p_phy.l2 = 1.0;  % link lengths (m)
p_phy.lc1 = 0.5; p_phy.lc2 = 0.5; % center of mass distances (m)
p_phy.I1 = 0.083; p_phy.I2 = 0.1; % moments of inertia (kg*m^2)
p_phy.g = 9.81;

%% SIMULATION SETUP
dt = 0.001;
T_end = 6.0;
t = (0:dt:T_end);
N = length(t);

% State Vector: x = [q1; q2; dq1; dq2]
x = zeros(4,N);
x(:,1) = [0.2; -0.2; 0; 0]; % Initial joint angles
tau_log = zeros(2,N);       % Log of joint torques
s_log = zeros(2,N);         % Log of sliding surface values

% Controller Parameters
gain.lambda = diag([8,8]); % Sliding surface slope
gain.K = diag([15,10]);    % Switching Gain
gain.phi = 0.05;           % Boundary Layer Thickness
gain.k1 = [12; 10];        % Super-Twisting Fractional Power Gain
gain.k2 = [25; 10];        % Super-Twisting Internal Switching Gain
v = [0; 0];                % Super-Twisting Internal Integral State

%% REFERENCE SINUSOIDAL TRAJECTORY
function [qd, dqd, ddqd] = reference(t)
    qd   = [0.5*sin(1.5*t);       0.4*cos(1.5*t)];
    dqd  = [0.75*cos(1.5*t);     -0.6*sin(1.5*t)];
    ddqd = [-1.125*sin(1.5*t);   -0.9*cos(1.5*t)];
end

%% RUN ALL 3 CONTROLLER MODES
res_smc = run_sim('classical', t, dt, p_phy,  gain);
res_bl  = run_sim('boundary',  t, dt, p_phy, gain);
res_sta = run_sim('twisting',  t, dt, p_phy, gain);

%% COMPARISON PLOTS
figure('Name', 'SMC vs Boundary-Layer vs Super-Twisting', 'Position', [80 80 1150 650]);

% Chattering Comparison in Torque Control
subplot(2,2,1);
plot(t, res_smc.tau(1,:), 'b', 'LineWidth', 0.8); hold on;
plot(t, res_bl.tau(1,:),  'r', 'LineWidth', 1.2);
plot(t, res_sta.tau(1,:), 'g',   'LineWidth', 1.5);
title('Joint 1 Torque (\tau_1) — Chattering Elimination');
xlabel('Time (s)'); ylabel('N\cdotm');
legend('Classical SMC', 'Boundary-Layer', 'Super-Twisting'); grid on;

subplot(2,2,2);
plot(t, res_smc.tau(2,:), 'b', 'LineWidth', 0.8); hold on;
plot(t, res_bl.tau(2,:),  'r', 'LineWidth', 1.2);
plot(t, res_sta.tau(2,:), 'g',   'LineWidth', 1.5);
title('Joint 2 Torque (\tau_2) — Chattering Elimination');
xlabel('Time (s)'); ylabel('N\cdotm');
legend('Classical SMC', 'Boundary-Layer', 'Super-Twisting'); grid on;

% Error Tracking
qd=reference(t);

subplot(2,2,3);
plot(t, qd(1,:) - res_smc.x(1,:), 'b', 'LineWidth', 1.0); hold on;
plot(t, qd(1,:) - res_bl.x(1,:),  'r', 'LineWidth', 1.2);
plot(t, qd(1,:) - res_sta.x(1,:), 'g',   'LineWidth', 1.5);
ylim([-0.03 0.03]);
title('Joint 1 Error (e_1) — Zoomed');
xlabel('Time (s)'); ylabel('Error (rad)');
legend('Classical SMC', 'Boundary-Layer', 'Super-Twisting'); grid on;

subplot(2,2,4);
plot(t, qd(2,:) - res_smc.x(2,:), 'b', 'LineWidth', 1.0); hold on;
plot(t, qd(2,:) - res_bl.x(2,:),  'r', 'LineWidth', 1.2);
plot(t, qd(2,:) - res_sta.x(2,:), 'g',   'LineWidth', 1.5);
ylim([-0.03 0.03]);
title('Joint 2 Error (e_2) — Zoomed');
xlabel('Time (s)'); ylabel('Error (rad)');
legend('Classical SMC', 'Boundary-Layer', 'Super-Twisting'); grid on;

%% SIMULATION ENGINE

function out = run_sim(mode, t, dt, p_phy, gain)
N = length(t);

% State Vector: x = [q1; q2; dq1; dq2]
x = zeros(4,N);
x(:,1) = [0.2; -0.2; 0; 0]; % Initial joint angles
tau_log = zeros(2,N);       % Log of joint torques
s_log = zeros(2,N);         % Log of sliding surface values
v = [0; 0];      

for k = 1 :N-1
    tk = t(k);
    xk = x(:,k);

    [tau, s, dv] = controller(mode, tk, xk, v, p_phy, gain);
    tau_log(:,k) = tau;
    s_log(:,k)   = s;

    % Update Super-Twisting integral state
    v = v + dt * dv;

    % External disturbance pulse between t = 3s and t = 4s
    tau_dist = [0; 0];
    if tk >= 3.0 && tk <= 4.0
        tau_dist = [3.0; 1.5];
    end

    % RK4 integration of arm dynamics
    k1 = plant_ode(xk,              tau + tau_dist, p_phy);
    k2 = plant_ode(xk + 0.5*dt*k1,  tau + tau_dist, p_phy);
    k3 = plant_ode(xk + 0.5*dt*k2,  tau + tau_dist, p_phy);
    k4 = plant_ode(xk + dt*k3,      tau + tau_dist, p_phy);

    x(:,k+1) = xk + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
end
tau_log(:,N) = tau_log(:,N-1);
s_log(:,N)   = s_log(:,N-1);

out.x   = x;
out.tau = tau_log;
out.s   = s_log;
end

%% CONTROLLER MODES
function [tau, s, dv] = controller(mode, t, x, v, p_phy, gain)
    q  = x(1:2);
    dq = x(3:4);
    [qd, dqd, ddqd] = reference(t);
    
    e  = qd - q;  %error
    de = dqd - dq;  %differential error
    s  = de + gain.lambda * e;  %sliding surface
    
    % Equivalent control (model-based feedforward)
    dqr  = dqd + gain.lambda * e; 
    ddqr = ddqd + gain.lambda * de;
    [M_hat, C_hat, G_hat] = get_matrices(q, dq, p_phy);
    tau_eq = M_hat*ddqr + C_hat*dqr + G_hat;
    dv = [0; 0]; % Used in 'twisting' mode
    
    switch mode
        case 'classical'
            % Discontinuous sign(s): causes severe chattering
            u_sw = gain.K * sign(s);
    
        case 'boundary'
            % Continuous tanh approximation: smooths torque, leaves small error
            u_sw = gain.K * tanh(s / gain.phi);
    
        case 'twisting'
            % Super-Twisting 2nd-Order SMC: continuous torque + zero steady error
            u_sw = gain.k1 .* (abs(s).^0.5) .* sign(s) + v;
            dv   = gain.k2 .* sign(s);
    end
    
    tau = tau_eq + u_sw;
end


%% DYNAMICS EQUATION MATRICES
function [M, C, G] = get_matrices(q, dq, p)
    q1 = q(1); q2 = q(2);
    dq1 = dq(1); dq2 = dq(2);
    
    m11 = p.m1*p.lc1^2 + p.m2*(p.l1^2 + p.lc2^2 + 2*p.l1*p.lc2*cos(q2)) + p.I1 + p.I2;
    m12 = p.m2*(p.lc2^2 + p.l1*p.lc2*cos(q2)) + p.I2;
    m22 = p.m2*p.lc2^2 + p.I2;
    M = [m11, m12; m12, m22];
    
    h = -p.m2 * p.l1 * p.lc2 * sin(q2);
    C = [h*dq2, h*(dq1 + dq2); -h*dq1, 0];
    
    g1 = (p.m1*p.lc1 + p.m2*p.l1)*p.g*cos(q1) + p.m2*p.lc2*p.g*cos(q1 + q2);
    g2 = p.m2*p.lc2*p.g*cos(q1 + q2);
    G = [g1; g2];
    end
    
    %% RK4 ODE SOLVER
    function dx = plant_ode(x, tau, p)
        q = x(1:2);
        dq = x(3:4);
        [M, C, G] = get_matrices(q, dq, p);
        ddq = M \ (tau - C*dq - G);   % Solve M*ddq = tau - C*dq - G
        dx = [dq; ddq];
end

%% 2D ANIMATION RENDERING AND MP4 VIDEO DOWNLOADER 
% AI - Assisted
figure('Name', '2-Link Manipulator Rendering: Classical SMC vs Super-Twisting', 'Position', [100 100 1100 520]);

% Precompute desired end-effector path
xd_ee = p_phy.l1 * cos(qd(1,:)) + p_phy.l2 * cos(qd(1,:) + qd(2,:));
yd_ee = p_phy.l1 * sin(qd(1,:)) + p_phy.l2 * sin(qd(1,:) + qd(2,:));

% Precompute actual end-effector paths
x_smc_ee = p_phy.l1 * cos(res_smc.x(1,:)) + p_phy.l2 * cos(res_smc.x(1,:) + res_smc.x(2,:));
y_smc_ee = p_phy.l1 * sin(res_smc.x(1,:)) + p_phy.l2 * sin(res_smc.x(1,:) + res_smc.x(2,:));

x_sta_ee = p_phy.l1 * cos(res_sta.x(1,:)) + p_phy.l2 * cos(res_sta.x(1,:) + res_sta.x(2,:));
y_sta_ee = p_phy.l1 * sin(res_sta.x(1,:)) + p_phy.l2 * sin(res_sta.x(1,:) + res_sta.x(2,:));

v_writer = VideoWriter('arm_comparison.avi', 'Motion JPEG AVI');
open(v_writer);

step = 20; % Render every 20 ms for smooth real-time playback
for k = 1:step:length(t)
    % --- Left Subplot: Classical SMC ---
    subplot(1,2,1); cla; hold on; grid on; axis equal;
    plot(xd_ee, yd_ee, 'k--', 'LineWidth', 1.2);                     % Desired path
    plot(x_smc_ee(1:k), y_smc_ee(1:k), 'b-', 'LineWidth', 1.0);      % Traced path

    q1 = res_smc.x(1,k); q2 = res_smc.x(2,k);
    x1 = p_phy.l1*cos(q1); y1 = p_phy.l1*sin(q1);
    x2 = x1 + p_phy.l2*cos(q1+q2); y2 = y1 + p_phy.l2*sin(q1+q2);

    plot([0 x1], [0 y1], 'Color', [0.2 0.2 0.2], 'LineWidth', 5);    % Link 1
    plot([x1 x2], [y1 y2], 'Color', [0.1 0.4 0.8], 'LineWidth', 4);  % Link 2
    plot([0 x1 x2], [0 y1 y2], 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 7); % Joints

    xlim([-2.2 2.2]); ylim([-2.2 2.2]);
    xlabel('X (m)'); ylabel('Y (m)');
    title(sprintf('Classical SMC (t = %.2f s)', t(k)));
    if t(k) >= 3.0 && t(k) <= 4.0
        text(-2.0, 1.9, 'DISTURBANCE ACTIVE!', 'Color', 'r', 'FontWeight', 'bold');
    end

    % --- Right Subplot: Super-Twisting (STA) ---
    subplot(1,2,2); cla; hold on; grid on; axis equal;
    plot(xd_ee, yd_ee, 'k--', 'LineWidth', 1.2);                     % Desired path
    plot(x_sta_ee(1:k), y_sta_ee(1:k), 'r-', 'LineWidth', 1.2);      % Traced path

    q1 = res_sta.x(1,k); q2 = res_sta.x(2,k);
    x1 = p_phy.l1*cos(q1); y1 = p_phy.l1*sin(q1);
    x2 = x1 + p_phy.l2*cos(q1+q2); y2 = y1 + p_phy.l2*sin(q1+q2);

    plot([0 x1], [0 y1], 'Color', [0.2 0.2 0.2], 'LineWidth', 5);    % Link 1
    plot([x1 x2], [y1 y2], 'Color', [0.85 0.2 0.2], 'LineWidth', 4); % Link 2
    plot([0 x1 x2], [0 y1 y2], 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 7); % Joints

    xlim([-2.2 2.2]); ylim([-2.2 2.2]);
    xlabel('X (m)'); ylabel('Y (m)');
    title(sprintf('Super-Twisting SMC (t = %.2f s)', t(k)));
    if t(k) >= 3.0 && t(k) <= 4.0
        text(-2.0, 1.9, 'DISTURBANCE ACTIVE!', 'Color', 'r', 'FontWeight', 'bold');
    end

    drawnow;
    writeVideo(v_writer, getframe(gcf));
end
close(v_writer);