%% TINH TOAN DONG LUC HOC NGHICH CHO 3 QUY DAO (THANG - VUONG - XOAN OC)
clear; clc; close all;

% 1. THONG SO VAT LY ROBOT SCARA 4-DOF
p.L1 = 0.170; p.L2 = 0.225; p.L3 = 0.175; p.L4 = 0.060;
p.m1 = 2.5;   p.m2 = 2.0;   p.m3 = 1.2;   p.m4 = 0.5;
p.lc1 = 0.1125; p.lc2 = 0.0875;
p.Iz1 = 0.015; p.Iz2 = 0.010; p.Iz3 = 0.002; p.Iz4 = 0.001;
p.b = [0.10; 0.08; 1.50; 0.02];
p.g = 9.81;

T = 4.0; N = 401;
t = linspace(0, T, N);

names = {'Quy dao 1: Duong thang 3D (Bac 3)', ...
         'Quy dao 2: Hinh vuong 3D (Bac 3 tung doan)', ...
         'Quy dao 3: Duong xoan oc 3D (Bac 5)'};

figure('Name', 'Dong luc hoc nghich - 3 Quy dao', 'Color', 'w', 'Position', [50 50 1250 780]);

for mode = 1:3
    M_inv = zeros(4, N);
    for k = 1:N
        [X, dX, ddX] = get_traj_new(t(k), T, mode);
        [q, dq, ddq] = inv_kin_full(X, dX, ddX, p);
        [D, C, G, Fv] = get_dyn(q, dq, p);
        M_inv(:,k) = D*ddq + C*dq + G + Fv*dq;
    end
    
    % In gia tri cuc dai va bang gia tri chi tiet (de dien vao Bang 5.2)
    fprintf('=== %s ===\n', names{mode});
    fprintf('Max |tau1|=%.4f Nm | Max |tau2|=%.4f Nm | Max |F3|=%.4f N | Max |tau4|=%.4f Nm\n', ...
        max(abs(M_inv(1,:))), max(abs(M_inv(2,:))), max(abs(M_inv(3,:))), max(abs(M_inv(4,:))));
    if mode == 2
        idx_check = [1, 51, 151, 251, 351]; % t = 0, 0.5, 1.5, 2.5, 3.5 s
    else
        idx_check = [1, 101, 201, 301, 401]; % t = 0, 1, 2, 3, 4 s
    end
    fprintf('  t(s) |   tau1 (Nm) |   tau2 (Nm) |    F3 (N)   |   tau4 (Nm)\n');
    fprintf('---------------------------------------------------------------\n');
    for id = idx_check
        fprintf(' %4.1f  | %+11.4f | %+11.4f | %+11.4f | %+11.4f\n', ...
            t(id), M_inv(1,id), M_inv(2,id), M_inv(3,id), M_inv(4,id));
    end
    fprintf('\n');
    
    % Ve mo-men cac khop quay (Cot trai)
    subplot(3, 2, 2*mode - 1);
    plot(t, M_inv(1,:), 'r-', t, M_inv(2,:), 'b-', t, M_inv(4,:), 'm-', 'LineWidth', 1.6);
    grid on; ylabel('Mo-men (N.m)');
    if mode == 3, xlabel('Thoi gian t (s)'); end
    title([names{mode}, ' - Mo-men khop quay']);
    legend('\tau_1', '\tau_2', '\tau_4', 'Location', 'best');
    
    % Ve luc khop tinh tien F3 (Cot phai)
    subplot(3, 2, 2*mode);
    plot(t, M_inv(3,:), 'k-', 'LineWidth', 1.6);
    grid on; ylabel('Luc F_3 (N)');
    if mode == 3, xlabel('Thoi gian t (s)'); end
    title([names{mode}, ' - Luc khop tinh tien F_3']);
    ylim([-17.2 -16.2]);
end
sgtitle('MO-MEN VA LUC DAN DONG (DONG LUC HOC NGHICH) - 3 QUY DAO', 'FontWeight', 'bold');

%% --- CAC HAM HO TRO ---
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
    else % Xoan oc 3D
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