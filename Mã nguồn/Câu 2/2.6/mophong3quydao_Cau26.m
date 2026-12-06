%% MO PHONG DIEU KHIEN BAM 3 QUY DAO (THANG - VUONG - XOAN OC) - SCARA 4-DOF
clear; clc; close all;

% 1. THONG SO VAT LY THUC TE CUA ROBOT (Plant)
p_real.L1 = 0.170; p_real.L2 = 0.225; p_real.L3 = 0.175; p_real.L4 = 0.060;
p_real.m1 = 2.5;   p_real.m2 = 2.0;   p_real.m3 = 1.2;   p_real.m4 = 0.5;
p_real.lc1 = 0.1125; p_real.lc2 = 0.0875;
p_real.Iz1 = 0.015; p_real.Iz2 = 0.010; p_real.Iz3 = 0.002; p_real.Iz4 = 0.001;
p_real.b = [0.10; 0.08; 1.50; 0.02];
p_real.g = 9.81;

% 2. THONG SO DANH DINH TRONG BO DIEU KHIEN (Sai lech mo hinh 20%)
p_est = p_real;
p_est.m1 = 0.8*p_real.m1; p_est.m2 = 0.8*p_real.m2;
p_est.m3 = 0.8*p_real.m3; p_est.m4 = 0.8*p_real.m4;
p_est.b  = 0.8*p_real.b;

% Tham so bo dieu khien CTC-PID
ctrl.Kp = diag([525, 525, 525, 525]);
ctrl.Kd = diag([40,  40,  40,  40]);
ctrl.Ki = diag([2250, 2250, 2250, 2250]);

T = 4.0;
t_eval = linspace(0, T, 401);
N = length(t_eval);

titles = {'QUY DAO 1: DUONG THANG 3D (BAC 3)', ...
          'QUY DAO 2: HINH VUONG 3D (BAC 3 TUNG DOAN)', ...
          'QUY DAO 3: DUONG XOAN OC 3D (BAC 5)'};

for mode = 1:3
    % Tinh quy dao mong muon va mo-men dong luc hoc nghich ly thuyet
    Xd = zeros(4,N); qd = zeros(4,N); dqd = zeros(4,N); ddqd = zeros(4,N);
    M_inv = zeros(4,N);
    for k = 1:N
        [Xd(:,k), dXd, ddXd] = get_traj_new(t_eval(k), T, mode);
        [qd(:,k), dqd(:,k), ddqd(:,k)] = inv_kin_full(Xd(:,k), dXd, ddXd, p_real);
        [D, C, G, Fv] = get_dyn(qd(:,k), dqd(:,k), p_real);
        M_inv(:,k) = D*ddqd(:,k) + C*dqd(:,k) + G + Fv*dqd(:,k);
    end
    
    % Trang thai ban dau co sai lech: y = [q; dq; int_e]
    q0 = qd(:,1) + [0.08; -0.08; 0.015; 0.08];
    y0 = [q0; zeros(4,1); zeros(4,1)];
    
    % Giai he phuong trinh vi phan vong kin
    opts = odeset('RelTol', 1e-5, 'AbsTol', 1e-6);
    [t_sim, y_sim] = ode45(@(t,y) closed_loop_ode(t, y, T, mode, p_real, p_est, ctrl), t_eval, y0, opts);
    
    q_act = y_sim(:, 1:4)';
    X_act = zeros(4,N);
    M_ctrl = zeros(4,N);
    for k = 1:N
        X_act(:,k) = fwd_kin(q_act(:,k), p_real);
        [~, M_ctrl(:,k)] = closed_loop_ode(t_sim(k), y_sim(k,:)', T, mode, p_real, p_est, ctrl);
    end
    
    % In sai so xac lap RMS (t >= 1s) ra Command Window
    err = qd - q_act;
    rmse = sqrt(mean(err(:, 100:end).^2, 2));
    fprintf('=== %s ===\n', titles{mode});
    fprintf('RMSE sau qua do: e1=%.5f rad | e2=%.5f rad | e3=%.5f m | e4=%.5f rad\n\n', rmse);
    
    % VE DO THI KET QUA MO PHONG
    figure('Name', titles{mode}, 'Color', 'w', 'Position', [40+30*mode, 40+20*mode, 1250, 780]);
    
    % 1. Quy dao 3D thuc te vs Dat
    subplot(2,3,1);
    plot3(Xd(1,:), Xd(2,:), Xd(3,:), 'r--', 'LineWidth', 2.2); hold on;
    plot3(X_act(1,:), X_act(2,:), X_act(3,:), 'b-', 'LineWidth', 1.6);
    plot3(X_act(1,1), X_act(2,1), X_act(3,1), 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 7);
    grid on; xlabel('P_x (m)'); ylabel('P_y (m)'); zlabel('P_z (m)');
    title('Quy dao 3D: Dat vs Thuc te');
    legend('Quy dao dat', 'Dap ung thuc te', 'Vi tri lech ban dau', 'Location', 'best');
    
    % 2. Dap ung vi tri khop quay
    subplot(2,3,2);
    plot(t_eval, rad2deg(qd(1,:)), 'r--', t_sim, rad2deg(q_act(1,:)), 'r-', 'LineWidth', 1.5); hold on;
    plot(t_eval, rad2deg(qd(2,:)), 'b--', t_sim, rad2deg(q_act(2,:)), 'b-', 'LineWidth', 1.5);
    plot(t_eval, rad2deg(qd(4,:)), 'm--', t_sim, rad2deg(q_act(4,:)), 'm-', 'LineWidth', 1.5);
    grid on; xlabel('Thoi gian (s)'); ylabel('Goc khop (do)');
    title('Dap ung vi tri khop quay (Net dut: Dat)');
    legend('\theta_{1d}','\theta_1','\theta_{2d}','\theta_2','\theta_{4d}','\theta_4', 'Location', 'best');
    
    % 3. Dap ung vi tri khop tinh tien d3
    subplot(2,3,3);
    plot(t_eval, qd(3,:)*1000, 'k--', 'LineWidth', 2); hold on;
    plot(t_sim, q_act(3,:)*1000, 'g-', 'LineWidth', 1.6);
    xline(1.5, 'r:', 'Nhieu tai (t=1.5s)', 'LabelVerticalAlignment', 'bottom');
    grid on; xlabel('Thoi gian (s)'); ylabel('Dich chuyen d_3 (mm)');
    title('Dap ung khop tinh tien d_3'); legend('d_{3d}', 'd_3 thuc te', 'Location', 'best');
    
    % 4. Sai so bam quy dao e(t)
    subplot(2,3,4);
    plot(t_sim, err(1,:), 'r-', t_sim, err(2,:), 'b-', t_sim, err(3,:), 'g-', t_sim, err(4,:), 'm-', 'LineWidth', 1.5);
    xline(1.5, 'k:', 'LineWidth', 1.2);
    grid on; xlabel('Thoi gian (s)'); ylabel('Sai so (rad / m)');
    title('Sai so bam quy dao e(t) = q_d - q');
    legend('e_1 (\theta_1)', 'e_2 (\theta_2)', 'e_3 (d_3)', 'e_4 (\theta_4)', 'Location', 'best');
    
    % 5. Mo-men dieu khien khop quay
    subplot(2,3,5);
    plot(t_eval, M_inv(1,:), 'r--', t_sim, M_ctrl(1,:), 'r-', 'LineWidth', 1.4); hold on;
    plot(t_eval, M_inv(2,:), 'b--', t_sim, M_ctrl(2,:), 'b-', 'LineWidth', 1.4);
    plot(t_eval, M_inv(4,:), 'm--', t_sim, M_ctrl(4,:), 'm-', 'LineWidth', 1.4);
    ylim([-2.5 2.5]);
    grid on; xlabel('Thoi gian (s)'); ylabel('Mo-men (N.m)');
    title('Mo-men khop quay (Net dut: DLH nghich)');
    legend('\tau_{1,inv}','\tau_{1,ctrl}','\tau_{2,inv}','\tau_{2,ctrl}','\tau_{4,inv}','\tau_{4,ctrl}', 'Location', 'best');
    
    % 6. Luc dieu khien khop tinh tien F3
    subplot(2,3,6);
    plot(t_eval, M_inv(3,:), 'k--', 'LineWidth', 1.8); hold on;
    plot(t_sim, M_ctrl(3,:), 'c-', 'LineWidth', 1.5);
    ylim([-25 -14]);
    grid on; xlabel('Thoi gian (s)'); ylabel('Luc F_3 (N)');
    title('Luc dan dong khop 3 (Co bu nhieu tai)');
    legend('F_{3,inv} (Ly thuyet)', 'F_{3,ctrl} (Dieu khien)', 'Location', 'best');
    
    sgtitle([titles{mode}, ' - MO PHONG DIEU KHIEN BAM QUY DAO'], 'FontWeight', 'bold', 'FontSize', 12);
end

%% --- CAC HAM HO TRO ---
function [dy, M_ctrl] = closed_loop_ode(t, y, T, mode, p_real, p_est, ctrl)
    q = y(1:4); dq = y(5:8); ie = y(9:12);
    [Xd, dXd, ddXd] = get_traj_new(t, T, mode);
    [qd, dqd, ddqd] = inv_kin_full(Xd, dXd, ddXd, p_real);
    
    e = qd - q; de = dqd - dq;
    [D_hat, C_hat, G_hat, Fv_hat] = get_dyn(q, dq, p_est);
    v = ddqd + ctrl.Kd*de + ctrl.Kp*e + ctrl.Ki*ie;
    M_ctrl = D_hat*v + C_hat*dq + G_hat + Fv_hat*dq;
    
    % Nhieu tai trong ngoai tu t >= 1.5s (Hut vat 0.3 kg -> tang tai huong xuong -> tau_dist(3) = -2.943 N)
    if t >= 1.5
        tau_dist = [0.15; -0.08; -2.943; 0.02];
    else
        tau_dist = zeros(4,1);
    end
    
    [D, C, G, Fv] = get_dyn(q, dq, p_real);
    ddq = D \ (M_ctrl - C*dq - G - Fv*dq - tau_dist);
    dy = [dq; ddq; e];
end

function [X, dX, ddX] = get_traj_new(t, T, mode)
    tau_n = t / T;
    if mode == 1 % Duong thang 3D
        s = 3*tau_n^2 - 2*tau_n^3; ds = (6*tau_n - 6*tau_n^2)/T; dds = (6 - 12*tau_n)/T^2;
        PA = [0.24; 0.25; 0.10; 0]; PB = [0.24; -0.10; 0.04; pi/2];
        X = PA + s*(PB - PA); dX = ds*(PB - PA); ddX = dds*(PB - PA);
    elseif mode == 2 % Hinh vuong 3D
        if t <= 1
            tau = t; s = 3*tau^2 - 2*tau^3; ds = 6*tau - 6*tau^2; dds = 6 - 12*tau;
            X = [0.16 + 0.12*s; -0.06; 0.06; 0]; dX = [0.12*ds; 0; 0; 0]; ddX = [0.12*dds; 0; 0; 0];
        elseif t <= 2
            tau = t - 1; s = 3*tau^2 - 2*tau^3; ds = 6*tau - 6*tau^2; dds = 6 - 12*tau;
            X = [0.28; -0.06 + 0.12*s; 0.06; 0]; dX = [0; 0.12*ds; 0; 0]; ddX = [0; 0.12*dds; 0; 0];
        elseif t <= 3
            tau = t - 2; s = 3*tau^2 - 2*tau^3; ds = 6*tau - 6*tau^2; dds = 6 - 12*tau;
            X = [0.28 - 0.12*s; 0.06; 0.06; 0]; dX = [-0.12*ds; 0; 0; 0]; ddX = [-0.12*dds; 0; 0; 0];
        else
            tau = t - 3; s = 3*tau^2 - 2*tau^3; ds = 6*tau - 6*tau^2; dds = 6 - 12*tau;
            X = [0.16; 0.06 - 0.12*s; 0.06; 0]; dX = [0; -0.12*ds; 0; 0]; ddX = [0; -0.12*dds; 0; 0];
        end
    else % Duong xoan oc 3D
        s = 10*tau_n^3 - 15*tau_n^4 + 6*tau_n^5;
        ds = (30*tau_n^2 - 60*tau_n^3 + 30*tau_n^4)/T;
        dds = (60*tau_n - 180*tau_n^2 + 120*tau_n^3)/T^2;
        R = 0.08; xc = 0.22; yc = 0.05;
        gam = 2*pi*s; dgam = 2*pi*ds; ddgam = 2*pi*dds;
        X = [xc + R*cos(gam); yc + R*sin(gam); 0.10 - 0.08*s; 0];
        dX = [-R*sin(gam)*dgam; R*cos(gam)*dgam; -0.08*ds; 0];
        ddX = [-R*cos(gam)*dgam^2 - R*sin(gam)*ddgam;
               -R*sin(gam)*dgam^2 + R*cos(gam)*ddgam; -0.08*dds; 0];
    end
end

function X = fwd_kin(q, p)
    X = [p.L2*cos(q(1)) + p.L3*cos(q(1)+q(2));
         p.L2*sin(q(1)) + p.L3*sin(q(1)+q(2));
         p.L1 - q(3) - p.L4;
         q(1) + q(2) - q(4)];
end

function [q, dq, ddq] = inv_kin_full(X, dX, ddX, p)
    px = X(1); py = X(2); pz = X(3); phi = X(4);
    d3 = p.L1 - p.L4 - pz;
    c2 = max(min((px^2 + py^2 - p.L2^2 - p.L3^2)/(2*p.L2*p.L3), 1), -1);
    s2 = sqrt(1 - c2^2);
    th2 = atan2(s2, c2);
    th1 = atan2(py, px) - atan2(p.L3*s2, p.L2 + p.L3*c2);
    th4 = th1 + th2 - phi;
    q = [th1; th2; d3; th4];
    s1 = sin(th1); c1 = cos(th1); s12 = sin(th1+th2); c12 = cos(th1+th2);
    J = [-p.L2*s1 - p.L3*s12, -p.L3*s12, 0, 0;
          p.L2*c1 + p.L3*c12,  p.L3*c12, 0, 0;
          0, 0, -1, 0; 1, 1, 0, -1];
    dq = J \ dX;
    dth1 = dq(1); dth2 = dq(2);
    dJ = [-p.L2*c1*dth1 - p.L3*c12*(dth1+dth2), -p.L3*c12*(dth1+dth2), 0, 0;
          -p.L2*s1*dth1 - p.L3*s12*(dth1+dth2), -p.L3*s12*(dth1+dth2), 0, 0;
           0, 0, 0, 0; 0, 0, 0, 0];
    ddq = J \ (ddX - dJ*dq);
end

function [D, C, G, Fv] = get_dyn(q, dq, p)
    th2 = q(2); dth1 = dq(1); dth2 = dq(2);
    m34 = p.m3 + p.m4;
    p1 = p.m1*p.lc1^2 + p.Iz1 + (p.m2 + m34)*p.L2^2;
    p2 = p.m2*p.lc2^2 + p.Iz2 + m34*p.L3^2 + p.Iz3 + p.Iz4;
    p3 = (p.m2*p.lc2 + m34*p.L3)*p.L2;
    p4 = p.Iz4;
    D = [p1 + p2 + 2*p3*cos(th2), p2 + p3*cos(th2), 0, -p4;
         p2 + p3*cos(th2),        p2,               0, -p4;
         0,                       0,                m34, 0;
        -p4,                     -p4,               0,  p4];
    h = -p3*sin(th2);
    C = [h*dth2, h*(dth1 + dth2), 0, 0;
        -h*dth1, 0,               0, 0;
         0,      0,               0, 0;
         0,      0,               0, 0];
    G = [0; 0; -m34*p.g; 0];
    Fv = diag(p.b);
end