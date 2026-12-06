%% KHAO SAT ANH HUONG CUA VAN TOC, GIA TOC VA GIOI HAN MO-MEN/LUC (MUC 7)
clear; clc; close all;

% 1. THONG SO VAT LY THUC TE & DANH DINH (Sai lech 20%)
p_real.L1 = 0.170; p_real.L2 = 0.225; p_real.L3 = 0.175; p_real.L4 = 0.060;
p_real.m1 = 2.5;   p_real.m2 = 2.0;   p_real.m3 = 1.2;   p_real.m4 = 0.5;
p_real.lc1 = 0.1125; p_real.lc2 = 0.0875;
p_real.Iz1 = 0.015; p_real.Iz2 = 0.010; p_real.Iz3 = 0.002; p_real.Iz4 = 0.001;
p_real.b = [0.10; 0.08; 1.50; 0.02];
p_real.g = 9.81;

p_est = p_real;
p_est.m1 = 0.8*p_real.m1; p_est.m2 = 0.8*p_real.m2;
p_est.m3 = 0.8*p_real.m3; p_est.m4 = 0.8*p_real.m4;
p_est.b  = 0.8*p_real.b;

% Tham so bo dieu khien CTC-PID va gioi han bao hoa co cau chap hanh
ctrl.Kp = diag([525, 525, 525, 525]);
ctrl.Kd = diag([40,  40,  40,  40]);
ctrl.Ki = diag([2250, 2250, 2250, 2250]);
ctrl.M_max = [2.5; 1.2; 25.0; 0.5]; % Gioi han [tau1, tau2, F3, tau4]

T_list = [4.0, 2.0, 1.0];
traj_names = {'Duong thang 3D', 'Hinh vuong 3D', 'Duong xoan oc 3D'};
colors = {'b-', 'g-', 'r-'};

fprintf('=============================================================================================\n');
fprintf('  Quy dao         |  T(s) | RMSE 3D (mm) | Max Err 3D (mm) | Max |tau1| (Nm) | Bao hoa (%%)\n');
fprintf('=============================================================================================\n');

for mode = 1:3
    figure('Name', ['Khao sat Muc 7 - ', traj_names{mode}], 'Color', 'w', 'Position', [50+30*mode, 50, 1200, 700]);
    
    for idx_T = 1:length(T_list)
        T = T_list(idx_T);
        N = 401;
        t_eval = linspace(0, T, N);
        tau_norm = t_eval / T; % Truc thoi gian chuan hoa [0, 1] de so sanh truc tiep
        
        % Tinh quy dao mong muon
        Xd = zeros(4,N); qd = zeros(4,N);
        for k = 1:N
            [Xd(:,k), dXd, ddXd] = get_traj_new(t_eval(k), T, mode);
            [qd(:,k), ~, ~] = inv_kin_full(Xd(:,k), dXd, ddXd, p_real);
        end
        
        % Bat dau tai dung diem dau quy dao (tap trung khao sat anh huong toc do & bao hoa)
        y0 = [qd(:,1); zeros(4,1); zeros(4,1)];
        opts = odeset('RelTol', 1e-5, 'AbsTol', 1e-6);
        [~, y_sim] = ode45(@(t,y) closed_loop_sat(t, y, T, mode, p_real, p_est, ctrl), t_eval, y0, opts);
        
        q_act = y_sim(:, 1:4)';
        X_act = zeros(4,N); M_raw = zeros(4,N); M_sat = zeros(4,N);
        for k = 1:N
            X_act(:,k) = fwd_kin(q_act(:,k), p_real);
            [~, M_raw(:,k), M_sat(:,k)] = closed_loop_sat(t_eval(k), y_sim(k,:)', T, mode, p_real, p_est, ctrl);
        end
        
        % Tinh sai so vi tri 3D (mm)
        err_3d = sqrt(sum((Xd(1:3,:) - X_act(1:3,:)).^2, 1)) * 1000;
        rmse_3d = sqrt(mean(err_3d.^2));
        max_err_3d = max(err_3d);
        
        % Tinh ty le thoi gian bi bao hoa o bat ky khop nao
        is_sat = any(abs(M_raw) > ctrl.M_max, 1);
        sat_pct = mean(is_sat) * 100;
        
        fprintf(' %-16s |  %3.1f  |    %6.3f    |     %7.3f     |     %6.3f      |   %5.1f%%\n', ...
            traj_names{mode}, T, rmse_3d, max_err_3d, max(abs(M_raw(1,:))), sat_pct);
        
        % --- VE DO THI SO SANH ---
        % 1. Quy dao 3D
        subplot(2,2,1);
        if idx_T == 1
            plot3(Xd(1,:), Xd(2,:), Xd(3,:), 'k--', 'LineWidth', 2); hold on;
        end
        plot3(X_act(1,:), X_act(2,:), X_act(3,:), colors{idx_T}, 'LineWidth', 1.5);
        grid on; xlabel('P_x (m)'); ylabel('P_y (m)'); zlabel('P_z (m)');
        title('So sanh quy dao 3D thuc te');
        
        % 2. Sai so bam 3D theo thoi gian chuan hoa t/T
        subplot(2,2,2);
        plot(tau_norm, err_3d, colors{idx_T}, 'LineWidth', 1.6); hold on;
        grid on; xlabel('Thoi gian chuan hoa (t/T)'); ylabel('Sai so 3D (mm)');
        title('Sai so bam vi tri 3D theo toc do');
        
        % 3. Mo-men khop 1 (Sau bao hoa)
        subplot(2,2,3);
        plot(tau_norm, M_sat(1,:), colors{idx_T}, 'LineWidth', 1.5); hold on;
        if idx_T == 3
            yline(ctrl.M_max(1), 'k:', 'Gioi han +2.5 Nm');
            yline(-ctrl.M_max(1), 'k:', 'Gioi han -2.5 Nm');
        end
        grid on; xlabel('Thoi gian chuan hoa (t/T)'); ylabel('\tau_1 (N.m)');
        title('Mo-men dieu khien khop 1 (Co bao hoa)');
        
        % 4. Mo-men khop 2 (Sau bao hoa)
        subplot(2,2,4);
        plot(tau_norm, M_sat(2,:), colors{idx_T}, 'LineWidth', 1.5); hold on;
        if idx_T == 3
            yline(ctrl.M_max(2), 'k:', 'Gioi han +1.2 Nm');
            yline(-ctrl.M_max(2), 'k:', 'Gioi han -1.2 Nm');
        end
        grid on; xlabel('Thoi gian chuan hoa (t/T)'); ylabel('\tau_2 (N.m)');
        title('Mo-men dieu khien khop 2 (Co bao hoa)');
    end
    
    subplot(2,2,1); legend('Dat', 'T = 4s', 'T = 2s', 'T = 1s', 'Location', 'best');
    subplot(2,2,2); legend('T = 4s (Cham)', 'T = 2s (Nhanh)', 'T = 1s (Rat nhanh)', 'Location', 'best');
    subplot(2,2,3); legend('T = 4s', 'T = 2s', 'T = 1s', 'Location', 'best');
    subplot(2,2,4); legend('T = 4s', 'T = 2s', 'T = 1s', 'Location', 'best');
    sgtitle(['KHAO SAT TOC DO & BAO HOA MO-MEN - ', upper(traj_names{mode})], 'FontWeight', 'bold');
end

%% --- CAC HAM HO TRO ---
function [dy, M_raw, M_sat] = closed_loop_sat(t, y, T, mode, p_real, p_est, ctrl)
    q = y(1:4); dq = y(5:8); ie = y(9:12);
    [Xd, dXd, ddXd] = get_traj_new(t, T, mode);
    [qd, dqd, ddqd] = inv_kin_full(Xd, dXd, ddXd, p_real);
    
    e = qd - q; de = dqd - dq;
    [D_hat, C_hat, G_hat, Fv_hat] = get_dyn(q, dq, p_est);
    v = ddqd + ctrl.Kd*de + ctrl.Kp*e + ctrl.Ki*ie;
    M_raw = D_hat*v + C_hat*dq + G_hat + Fv_hat*dq;
    
    % Ap dat gioi han bao hoa mo-men/luc
    M_sat = max(min(M_raw, ctrl.M_max), -ctrl.M_max);
    
    % Nhieu tai trong ngoai tac dong tu giua hanh trinh (t >= 0.4*T)
    if t >= 0.4*T
        tau_dist = [0.15; -0.08; 2.943; 0.02];
    else
        tau_dist = zeros(4,1);
    end
    
    [D, C, G, Fv] = get_dyn(q, dq, p_real);
    ddq = D \ (M_sat - C*dq - G - Fv*dq - tau_dist);
    dy = [dq; ddq; e];
end

function [X, dX, ddX] = get_traj_new(t, T, mode)
    tau_n = t / T;
    if mode == 1 % Duong thang 3D
        s = 3*tau_n^2 - 2*tau_n^3; ds = (6*tau_n - 6*tau_n^2)/T; dds = (6 - 12*tau_n)/T^2;
        PA = [0.24; 0.25; 0.10; 0]; PB = [0.24; -0.10; 0.04; pi/2];
        X = PA + s*(PB - PA); dX = ds*(PB - PA); ddX = dds*(PB - PA);
    elseif mode == 2 % Hinh vuong 3D (chia 4 doan theo T)
        T_seg = T / 4;
        if t <= T_seg
            tau = t/T_seg; s = 3*tau^2 - 2*tau^3; ds = (6*tau - 6*tau^2)/T_seg; dds = (6 - 12*tau)/T_seg^2;
            X = [0.16 + 0.12*s; -0.06; 0.06; 0]; dX = [0.12*ds; 0; 0; 0]; ddX = [0.12*dds; 0; 0; 0];
        elseif t <= 2*T_seg
            tau = (t - T_seg)/T_seg; s = 3*tau^2 - 2*tau^3; ds = (6*tau - 6*tau^2)/T_seg; dds = (6 - 12*tau)/T_seg^2;
            X = [0.28; -0.06 + 0.12*s; 0.06; 0]; dX = [0; 0.12*ds; 0; 0]; ddX = [0; 0.12*dds; 0; 0];
        elseif t <= 3*T_seg
            tau = (t - 2*T_seg)/T_seg; s = 3*tau^2 - 2*tau^3; ds = (6*tau - 6*tau^2)/T_seg; dds = (6 - 12*tau)/T_seg^2;
            X = [0.28 - 0.12*s; 0.06; 0.06; 0]; dX = [-0.12*ds; 0; 0; 0]; ddX = [-0.12*dds; 0; 0; 0];
        else
            tau = (t - 3*T_seg)/T_seg; s = 3*tau^2 - 2*tau^3; ds = (6*tau - 6*tau^2)/T_seg; dds = (6 - 12*tau)/T_seg^2;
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