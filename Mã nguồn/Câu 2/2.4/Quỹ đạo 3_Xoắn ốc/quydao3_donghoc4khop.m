%% MO PHONG VI TRI, VAN TOC VA GIA TOC 4 KHOP QUY DAO 3 - ROBOT SCARA 4-DOF
clear; clc; close all;

% 1. THONG SO HINH HOC ROBOT SCARA 4-DOF (Don vi: m)
L1 = 0.170; 
L2 = 0.225; 
L3 = 0.175; 
L4 = 0.060;

% Gioi han co khi cac khop theo bao cao (Muc 1.1)
th1_lim = deg2rad(132);   % [-132, 132] do
th2_lim = deg2rad(150);   % [-150, 150] do
d3_min  = 0.000;          % 0 m
d3_max  = 0.110;          % 0.110 m (110 mm)

% Thoi gian thuc hien quy dao
T = 4.0;                  % (s)
N = 401;                  % So diem lay mau (buoc thoi gian dt = 0.01s)
t = linspace(0, T, N);

% Thong so quy dao xoan oc (Helix) 3D
xc = 0.22;                % Toa do X tam duong tron (m)
yc = 0.05;                % Toa do Y tam duong tron (m)
R  = 0.08;                % Ban kinh xoan oc (m)
z0 = 0.10;                % Cao do ban dau (m)
dz = -0.08;               % Do ha cao do (m)

% Khoi tao cac mang luu tru du lieu
X   = zeros(4, N); dX  = zeros(4, N); ddX  = zeros(4, N);
q   = zeros(4, N); dq  = zeros(4, N); ddq  = zeros(4, N);

% 2. TINH TOAN DONG HOC 4 KHOP THEO THOI GIAN t
for k = 1:N
    tk  = t(k);
    tau = tk / T;
    
    % --- Buoc 1: Noi suy da thuc bac 5 cho bien tham so s5(t) ---
    s5   = 10*tau^3 - 15*tau^4 + 6*tau^5;
    ds5  = (30*tau^2 - 60*tau^3 + 30*tau^4) / T;
    dds5 = (60*tau - 180*tau^2 + 120*tau^3) / T^2;
    
    % Goc quay xoan oc gamma(t) = 2*pi*s5(t)
    gam   = 2*pi*s5;
    dgam  = 2*pi*ds5;
    ddgam = 2*pi*dds5;
    
    % Vi tri, van toc, gia toc dau cong tac X(t), dX(t), ddX(t)
    px = xc + R*cos(gam);
    py = yc + R*sin(gam);
    pz = z0 + dz*s5;
    phi = 0;
    X(:,k) = [px; py; pz; phi];
    
    dpx = -R*sin(gam)*dgam;
    dpy =  R*cos(gam)*dgam;
    dpz = dz*ds5;
    dphi = 0;
    dX(:,k) = [dpx; dpy; dpz; dphi];
    
    ddpx = -R*cos(gam)*dgam^2 - R*sin(gam)*ddgam;
    ddpy = -R*sin(gam)*dgam^2 + R*cos(gam)*ddgam;
    ddpz = dz*dds5;
    ddphi = 0;
    ddX(:,k) = [ddpx; ddpy; ddpz; ddphi];
    
    % --- Buoc 2: Tinh vi tri cac khop q(t) qua Dong hoc nghich ---
    d3 = L1 - L4 - pz;
    c2_raw = (px^2 + py^2 - L2^2 - L3^2) / (2*L2*L3);
    if abs(c2_raw) > 1 + 1e-9
        error('Quy dao 3 vuot ngoai vung lam viec tai t = %.2fs (|c2| = %.4f > 1).', tk, abs(c2_raw));
    end
    c2 = max(min(c2_raw, 1), -1); % Gioi han sai so so hoc dau phay dong
    s2 = sqrt(1 - c2^2);          % Chon cau hinh khuyu tay phai (s2 >= 0)
    if abs(s2) < 1e-5
        error('Quy dao 3 di qua diem suy bien Jacobian tai t = %.2fs (sin(th2) = %.2e).', tk, s2);
    end
    
    th2 = atan2(s2, c2);
    psi = atan2(py, px) - atan2(L3*s2, L2 + L3*c2);
    th1 = atan2(sin(psi), cos(psi)); % Chuan hoa goc th1 ve (-pi, pi]
    th4 = th1 + th2 - phi;
    
    q(:,k) = [th1; th2; d3; th4];
    
    % --- Buoc 3: Tinh van toc cac khop dq(t) qua ma tran Jacobian J(q) ---
    s1 = sin(th1); c1 = cos(th1);
    s12 = sin(th1 + th2); c12 = cos(th1 + th2);
    
    J = [-L2*s1 - L3*s12, -L3*s12,  0,  0;
          L2*c1 + L3*c12,  L3*c12,  0,  0;
          0,               0,      -1,  0;
          1,               1,       0, -1];
      
    dq(:,k) = J \ dX(:,k);
    
    % --- Buoc 4: Tinh gia toc cac khop ddq(t) qua dao ham Jacobian dJ ---
    dth1 = dq(1,k); dth2 = dq(2,k);
    
    dJ = [-L2*c1*dth1 - L3*c12*(dth1 + dth2), -L3*c12*(dth1 + dth2), 0, 0;
          -L2*s1*dth1 - L3*s12*(dth1 + dth2), -L3*s12*(dth1 + dth2), 0, 0;
           0,                                  0,                    0, 0;
           0,                                  0,                    0, 0];
       
    ddq(:,k) = J \ (ddX(:,k) - dJ*dq(:,k));
end

% Kiem tra gioi han khop tren toan quy dao
if any(abs(q(1,:)) > th1_lim) || any(abs(q(2,:)) > th2_lim) || ...
   any(q(3,:) < d3_min | q(3,:) > d3_max) || any(q(4,:) < 0 | q(4,:) > 2*pi)
    warning('Quy dao 3 co khop vuot gioi han co khi!');
end

% 3. IN BANG GIA TRI KIEM CHUNG RA COMMAND WINDOW
fprintf('=== BANG KIEM CHUNG DONG HOC KHOP - QUY DAO 3 ===\n');
fprintf('Don vi: q = [rad, rad, m, rad] | dq = [rad/s, rad/s, m/s, rad/s] | ddq = [rad/s^2, rad/s^2, m/s^2, rad/s^2]\n');
fprintf('t(s) |   q = [th1, th2, d3, th4]   |  dq = [dth1, dth2, dd3, dth4] | ddq = [ddth1, ddth2, ddd3, ddth4]\n');
fprintf('-----------------------------------------------------------------------------------------------------\n');
check_idx = round(linspace(1, N, 5)); % Tu dong lay 5 moc thoi gian cach deu tren [0, T]
for idx = check_idx
    fprintf('%4.1f | [%6.3f %6.3f %6.3f %6.3f] | [%6.3f %6.3f %7.4f %6.3f] | [%6.3f %6.3f %7.4f %6.3f]\n', ...
        t(idx), q(:,idx), dq(:,idx), ddq(:,idx));
end
%{
% 4. VE DO THI VI TRI, VAN TOC, GIA TOC 4 KHOP
figure('Name', 'Quy dao 3 - Dong hoc 4 khop', 'Color', 'w', 'Position', [100 50 1200 750]);

% --- Vi tri khop ---
subplot(3,2,1);
plot(t, rad2deg(q(1,:)), 'r-', t, rad2deg(q(2,:)), 'b-', t, rad2deg(q(4,:)), 'm-', 'LineWidth', 1.8);
grid on; ylabel('Goc khop (do)'); title('Vi tri cac khop quay (\theta_1, \theta_2, \theta_4)');
legend('\theta_1', '\theta_2', '\theta_4', 'Location', 'best');

subplot(3,2,2);
plot(t, q(3,:)*1000, 'k-', 'LineWidth', 1.8);
grid on; ylabel('Dich chuyen (mm)'); title('Vi tri khop tinh tien (d_3)');
legend('d_3', 'Location', 'best');

% --- Van toc khop ---
subplot(3,2,3);
plot(t, dq(1,:), 'r-', t, dq(2,:), 'b-', t, dq(4,:), 'm-', 'LineWidth', 1.8);
grid on; ylabel('Van toc goc (rad/s)'); title('Van toc cac khop quay');
legend('d\theta_1/dt', 'd\theta_2/dt', 'd\theta_4/dt', 'Location', 'best');

subplot(3,2,4);
plot(t, dq(3,:)*1000, 'k-', 'LineWidth', 1.8);
grid on; ylabel('Van toc dai (mm/s)'); title('Van toc khop tinh tien');
legend('dd_3/dt', 'Location', 'best');

% --- Gia toc khop ---
subplot(3,2,5);
plot(t, ddq(1,:), 'r-', t, ddq(2,:), 'b-', t, ddq(4,:), 'm-', 'LineWidth', 1.8);
grid on; xlabel('Thoi gian t (s)'); ylabel('Gia toc goc (rad/s^2)'); title('Gia toc cac khop quay');
legend('d^2\theta_1/dt^2', 'd^2\theta_2/dt^2', 'd^2\theta_4/dt^2', 'Location', 'best');

subplot(3,2,6);
plot(t, ddq(3,:)*1000, 'k-', 'LineWidth', 1.8);
grid on; xlabel('Thoi gian t (s)'); ylabel('Gia toc dai (mm/s^2)'); title('Gia toc khop tinh tien');
legend('d^2d_3/dt^2', 'Location', 'best');

sgtitle('DONG HOC QUY DAO 3: DUONG XOAN OC 3D (DA THUC BAC 5)', 'FontWeight', 'bold', 'FontSize', 12);
%}
t_col = t(:);
in_th1 = [t_col, q(1,:)'];
in_th2 = [t_col, q(2,:)'];
in_d3  = [t_col, q(3,:)'];
in_th4 = [t_col, q(4,:)'];

P_traj = X(1:3,:)';
P_traj(:,3) = P_traj(:,3) + 0.035;
P_traj = unique(round(P_traj, 6), 'rows', 'stable');

open_system('SCARA_ROBOT_QD3');
sim('SCARA_ROBOT_QD3');
