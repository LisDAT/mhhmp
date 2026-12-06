%% TINH TOAN VA VE VUNG LAM VIEC (WORKSPACE) ROBOT SCARA 4 BAC TU DO (RRPR)
% Ten file: SCARA_4DOF_Workspace.m
clc; clear; close all;

% Thiet lap font chu mac dinh dong bo de chen bao cao Word
set(0, 'DefaultAxesFontName', 'Arial');
set(0, 'DefaultTextFontName', 'Arial');
set(0, 'DefaultAxesFontSize', 10);

%% 1. THONG SO HINH HOC VA GIOI HAN KHOP CUA ROBOT
L1 = 0.170;    % Chieu cao de (m)
L2 = 0.225;    % Chieu dai khau 1 (m)
L3 = 0.175;    % Chieu dai khau 2 (m)
L4 = 0.060;    % Chieu dai dau cong tac (m)

th1_min = deg2rad(-132);  th1_max = deg2rad(132);   % Gioi han khop 1 (rad)
th2_min = deg2rad(-150);  th2_max = deg2rad(150);   % Gioi han khop 2 (rad)
d3_min  = 0.00;           d3_max  = 0.11;           % Gioi han khop 3 (m)

% Ban kinh bien ngoai va bien trong thuc te (tai theta2 = +-150 deg)
R_max = L2 + L3;
R_min = sqrt(L2^2 + L3^2 + 2*L2*L3*cos(th2_max));
dZ    = d3_max - d3_min;

%% 2. LAY MAU MONTE CARLO VA DONG HOC THUAN VI TRI
rng(42);       % Co dinh hat giong ngau nhien de ket qua lap lai on dinh
N = 45000;     % So diem lay mau Monte Carlo

th1 = th1_min + (th1_max - th1_min) * rand(N, 1);
th2 = th2_min + (th2_max - th2_min) * rand(N, 1);
d3  = d3_min  + (d3_max  - d3_min)  * rand(N, 1);

% Phuong trinh dong hoc thuan vi tri dau cong tac
Px = L2 * cos(th1) + L3 * cos(th1 + th2);
Py = L2 * sin(th1) + L3 * sin(th1 + th2);
Pz = L1 - d3 - L4;

%% 3. TINH DIEN TICH MAT PHANG OXY VA THE TICH XAP XI VUNG LAM VIEC
% Kiem tra tinh kha thi dong hoc nghich tren luoi De-cac min de tinh chinh xac
M_grid = 500;
xv = linspace(-R_max, R_max, M_grid);
yv = linspace(-R_max, R_max, M_grid);
dx = xv(2) - xv(1);
[Xg, Yg] = meshgrid(xv, yv);

R2 = Xg.^2 + Yg.^2;
c2 = (R2 - L2^2 - L3^2) ./ (2 * L2 * L3);
valid_r = (R2 >= R_min^2) & (R2 <= R_max^2) & (abs(c2) <= 1);

c2_clip = max(min(c2, 1), -1);
s2_pos  = sqrt(1 - c2_clip.^2);
phi_xy  = atan2(Yg, Xg);
beta    = atan2(L3 * s2_pos, L2 + L3 * c2_clip);

% Kiem tra ca 2 cau hinh khuyu tay (s2 > 0 va s2 < 0) voi |theta1| <= 132 deg
th1_a = atan2(sin(phi_xy - beta), cos(phi_xy - beta));
th1_b = atan2(sin(phi_xy + beta), cos(phi_xy + beta));
reachable = valid_r & ((abs(th1_a) <= th1_max) | (abs(th1_b) <= th1_max));

Area_xy = sum(reachable(:)) * dx * dx;   % Dien tich hinh chieu Oxy (m^2)
Vol_3D  = Area_xy * dZ;                  % The tich vung lam viec 3D (m^3)

%% 4. IN THONG SO TOM TAT RA COMMAND WINDOW
fprintf('==============================================================\n');
fprintf('   THONG SO VUNG LAM VIEC (WORKSPACE) ROBOT SCARA 4-DOF\n');
fprintf('==============================================================\n');
fprintf('  Ban kinh bien ngoai (R_max)           : %.4f m\n', R_max);
fprintf('  Ban kinh bien trong thuc te (R_min)   : %.4f m (tai theta2 = +-150 deg)\n', R_min);
fprintf('  Dai toa do truc X (Px)                : [%.4f, %.4f] m\n', min(Px), max(Px));
fprintf('  Dai toa do truc Y (Py)                : [%.4f, %.4f] m\n', min(Py), max(Py));
fprintf('  Dai toa do truc Z (Pz)                : [%.4f, %.4f] m\n', min(Pz), max(Pz));
fprintf('  Dien tich hinh chieu mat phang Oxy    : %.5f m^2 (%.2f cm^2)\n', Area_xy, Area_xy*1e4);
fprintf('  The tich khong gian lam viec xap xi   : %.6f m^3 (%.3f lit)\n', Vol_3D, Vol_3D*1e3);
fprintf('==============================================================\n');

%% 5. VE DO THI VUNG LAM VIEC (CHI VE WORKSPACE)
fig = figure('Name', 'Vùng làm việc Robot SCARA 4-DOF', ...
             'Color', 'w', 'Position', [80, 100, 1180, 500]);

% --- Bieu do 1 (Trai): Khong gian lam viec 3D ---
ax1 = subplot(1, 2, 1);
scatter3(Px, Py, Pz, 4, Pz, 'filled', ...
         'MarkerFaceAlpha', 0.28, 'MarkerEdgeColor', 'none');
hold on; grid on; box on;
set(ax1, 'GridLineStyle', ':', 'FontSize', 10);
colormap(ax1, parula);

cb = colorbar(ax1);
cb.Label.String   = 'Z (m)';
cb.Label.FontName = 'Arial';
cb.Label.FontSize = 10;
cb.Label.FontWeight = 'bold';

xlim([-0.42, 0.42]);
ylim([-0.42, 0.42]);
zlim([0.00, 0.115]);
pbaspect([1, 1, 0.65]);   % Giu ty le X:Y = 1:1 va hien thi ro chieu cao Z
view(-52, 30);            % Goc nhin 3D thay ro phan khuyet phia sau (-X)

xlabel('X (m)', 'FontWeight', 'bold', 'FontSize', 10);
ylabel('Y (m)', 'FontWeight', 'bold', 'FontSize', 10);
zlabel('Z (m)', 'FontWeight', 'bold', 'FontSize', 10);
title('Không gian làm việc 3D (Workspace)', 'FontWeight', 'bold', 'FontSize', 11);

% --- Bieu do 2 (Phai): Hinh chieu vung lam viec tren mat phang Oxy ---
ax2 = subplot(1, 2, 2);
hold on; grid on; box on; axis equal;
set(ax2, 'GridLineStyle', ':', 'FontSize', 10);

% Ve mien lam viec thuc te bang dam may diem
c_ws = [0.22, 0.52, 0.78];
scatter(Px, Py, 3, c_ws, 'filled', ...
        'MarkerFaceAlpha', 0.25, 'MarkerEdgeColor', 'none', ...
        'HandleVisibility', 'off');
% Tao doi tuong dai dien de hien thi ro trong chu thich (legend)
h_ws = scatter(NaN, NaN, 45, c_ws, 'filled', ...
               'MarkerFaceAlpha', 0.65, 'MarkerEdgeColor', 'none');

% Ve 02 duong bien tham chieu R_max va R_min
ang = linspace(0, 2*pi, 400);
h_rmax = plot(R_max * cos(ang), R_max * sin(ang), 'k--', 'LineWidth', 1.4);
h_rmin = plot(R_min * cos(ang), R_min * sin(ang), 'r:',  'LineWidth', 1.8);

% Danh dau tam khop de (0, 0)
h_org = plot(0, 0, 'ko', 'MarkerFaceColor', [0.85, 0.15, 0.15], 'MarkerSize', 7);

xlim([-0.46, 0.46]);
ylim([-0.46, 0.46]);
xlabel('X (m)', 'FontWeight', 'bold', 'FontSize', 10);
ylabel('Y (m)', 'FontWeight', 'bold', 'FontSize', 10);
title('Hình chiếu vùng làm việc trên mặt phẳng Oxy', 'FontWeight', 'bold', 'FontSize', 11);

legend([h_ws, h_rmax, h_rmin, h_org], ...
       {'Miền làm việc thực tế', ...
        sprintf('Biên ngoài R_{max} = %.3f m', R_max), ...
        sprintf('Biên trong R_{min} = %.3f m', R_min), ...
        'Tâm khớp đế (0, 0)'}, ...
       'Location', 'southwest', 'FontSize', 9, 'EdgeColor', [0.3 0.3 0.3]);

%% 6. XUAT ANH CHAT LUONG CAO (300 DPI)
exportgraphics(fig, 'Workspace_SCARA_4DOF.png', 'Resolution', 300);
fprintf('Da xuat anh thanh cong: Workspace_SCARA_4DOF.png (300 DPI)\n');