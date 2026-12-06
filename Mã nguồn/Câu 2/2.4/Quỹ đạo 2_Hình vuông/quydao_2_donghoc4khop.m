%% MO PHONG VI TRI, VAN TOC VA GIA TOC 4 KHOP QUY DAO 2 (HINH VUONG 3D) - SCARA 4-DOF
clear; clc; close all;

% 1. THONG SO HINH HOC ROBOT SCARA 4-DOF (Don vi: m)
L1 = 0.170; L2 = 0.225; L3 = 0.175; L4 = 0.060;
T = 4.0; N = 401; t = linspace(0, T, N);

% Khoi tao cac mang luu tru du lieu
X   = zeros(4, N); dX  = zeros(4, N); ddX = zeros(4, N);
q   = zeros(4, N); dq  = zeros(4, N); ddq = zeros(4, N);

% 2. TINH TOAN DONG HOC 4 KHOP THEO THOI GIAN t
for k = 1:N
    tk = t(k);
    if tk <= 1
        tau = tk;
        s = 3*tau^2 - 2*tau^3; ds = 6*tau - 6*tau^2; dds = 6 - 12*tau;
        px = 0.16 + 0.12*s; py = -0.06;
        dpx = 0.12*ds; dpy = 0; ddpx = 0.12*dds; ddpy = 0;
    elseif tk <= 2
        tau = tk - 1;
        s = 3*tau^2 - 2*tau^3; ds = 6*tau - 6*tau^2; dds = 6 - 12*tau;
        px = 0.28; py = -0.06 + 0.12*s;
        dpx = 0; dpy = 0.12*ds; ddpx = 0; ddpy = 0.12*dds;
    elseif tk <= 3
        tau = tk - 2;
        s = 3*tau^2 - 2*tau^3; ds = 6*tau - 6*tau^2; dds = 6 - 12*tau;
        px = 0.28 - 0.12*s; py = 0.06;
        dpx = -0.12*ds; dpy = 0; ddpx = -0.12*dds; ddpy = 0;
    else
        tau = tk - 3;
        s = 3*tau^2 - 2*tau^3; ds = 6*tau - 6*tau^2; dds = 6 - 12*tau;
        px = 0.16; py = 0.06 - 0.12*s;
        dpx = 0; dpy = -0.12*ds; ddpx = 0; ddpy = -0.12*dds;
    end
    
    X(:,k)   = [px; py; 0.06; 0];
    dX(:,k)  = [dpx; dpy; 0; 0];
    ddX(:,k) = [ddpx; ddpy; 0; 0];
    
    % Dong hoc nghich
    d3 = L1 - L4 - 0.06;
    c2 = max(min((px^2 + py^2 - L2^2 - L3^2)/(2*L2*L3), 1), -1);
    s2 = sqrt(1 - c2^2);
    th2 = atan2(s2, c2);
    th1 = atan2(py, px) - atan2(L3*s2, L2 + L3*c2);
    th4 = th1 + th2;
    q(:,k) = [th1; th2; d3; th4];
    
    % Jacobian & Dao ham Jacobian
    s1 = sin(th1); c1 = cos(th1); s12 = sin(th1+th2); c12 = cos(th1+th2);
    J = [-L2*s1 - L3*s12, -L3*s12, 0, 0;
          L2*c1 + L3*c12,  L3*c12, 0, 0;
          0, 0, -1, 0; 1, 1, 0, -1];
    dq(:,k) = J \ dX(:,k);
    
    dth1 = dq(1,k); dth2 = dq(2,k);
    dJ = [-L2*c1*dth1 - L3*c12*(dth1+dth2), -L3*c12*(dth1+dth2), 0, 0;
          -L2*s1*dth1 - L3*s12*(dth1+dth2), -L3*s12*(dth1+dth2), 0, 0;
           0, 0, 0, 0; 0, 0, 0, 0];
    ddq(:,k) = J \ (ddX(:,k) - dJ*dq(:,k));
end
%{
% 3. VE DO THI VI TRI, VAN TOC, GIA TOC 4 KHOP
figure('Name', 'Quy dao 2 - Dong hoc 4 khop', 'Color', 'w', 'Position', [100 50 1200 750]);

subplot(3,2,1); plot(t, rad2deg(q(1,:)), 'r-', t, rad2deg(q(2,:)), 'b-', t, rad2deg(q(4,:)), 'm-', 'LineWidth', 1.8);
grid on; ylabel('Goc khop (do)'); title('Vi tri cac khop quay (\theta_1, \theta_2, \theta_4)'); legend('\theta_1','\theta_2','\theta_4');

subplot(3,2,2); plot(t, q(3,:)*1000, 'k-', 'LineWidth', 1.8);
grid on; ylabel('Dich chuyen (mm)'); title('Vi tri khop tinh tien (d_3)'); legend('d_3'); ylim([0 100]);

subplot(3,2,3); plot(t, dq(1,:), 'r-', t, dq(2,:), 'b-', t, dq(4,:), 'm-', 'LineWidth', 1.8);
grid on; ylabel('Van toc goc (rad/s)'); title('Van toc cac khop quay'); legend('d\theta_1/dt','d\theta_2/dt','d\theta_4/dt');

subplot(3,2,4); plot(t, dq(3,:)*1000, 'k-', 'LineWidth', 1.8);
grid on; ylabel('Van toc dai (mm/s)'); title('Van toc khop tinh tien'); legend('dd_3/dt');

subplot(3,2,5); plot(t, ddq(1,:), 'r-', t, ddq(2,:), 'b-', t, ddq(4,:), 'm-', 'LineWidth', 1.8);
grid on; xlabel('Thoi gian t (s)'); ylabel('Gia toc goc (rad/s^2)'); title('Gia toc cac khop quay'); legend('d^2\theta_1/dt^2','d^2\theta_2/dt^2','d^2\theta_4/dt^2');

subplot(3,2,6); plot(t, ddq(3,:)*1000, 'k-', 'LineWidth', 1.8);
grid on; xlabel('Thoi gian t (s)'); ylabel('Gia toc dai (mm/s^2)'); title('Gia toc khop tinh tien'); legend('d^2d_3/dt^2');

sgtitle('DONG HOC QUY DAO 2: HINH VUONG 3D (DA THUC BAC 3 TUNG DOAN)', 'FontWeight', 'bold', 'FontSize', 12);
%}
t_col = t(:);
in_th1 = [t_col, q(1,:)'];
in_th2 = [t_col, q(2,:)'];
in_d3  = [t_col, q(3,:)'];
in_th4 = [t_col, q(4,:)'];

P_traj = X(1:3,:)';
P_traj(:,3) = P_traj(:,3) + 0.035;
P_traj = unique(round(P_traj, 6), 'rows', 'stable');

open_system('SCARA_ROBOT_QD2');
sim('SCARA_ROBOT_QD2');
