clc; clear; close all;

set(0, 'DefaultAxesFontName', 'Arial');
set(0, 'DefaultTextFontName', 'Arial');
set(0, 'DefaultAxesFontSize', 10);

p.mb  = 2500;   p.It  = 4500;
p.mwf = 80;     p.mwr = 80;
p.lf  = 1.28;   p.lr  = 1.57;
p.ksf = 70000;  p.ksr = 60000;
p.ktf = 250000; p.ktr = 250000;
p.csf = 4500;   p.csr = 4000;
p.input_type = 'bump';
p.v = 15;       p.h_bump = 0.08;  p.L_bump = 1.5;

[Mq, Cq, Kq, Fu] = build_matrices(p);
A_ss = [zeros(4), eye(4); -Mq\Kq, -Mq\Cq];
B_ss = [zeros(4,2); Mq\Fu];
[V_eig, D_eig] = eig(A_ss);
eig_A = diag(D_eig);
fprintf('Max Re(eig(A)) = %.4f\n', max(real(eig_A)));

tspan = (0:0.005:4)';
y0    = zeros(8,1);
opts_ode = odeset('RelTol', 1e-8, 'AbsTol', 1e-8, 'MaxStep', 0.005);

ode_fun = @(t, y) A_ss*y + B_ss*road_input(t, p);
[T_ode, Y_ode] = ode45(ode_fun, tspan, y0, opts_ode);
fprintf('Max |zb| = %.3f cm | Max |theta| = %.3f deg\n', ...
        max(abs(Y_ode(:,1)))*100, max(abs(rad2deg(Y_ode(:,2)))));

c_blue   = [0.000 0.447 0.741];
c_red    = [0.850 0.325 0.098];
c_green  = [0.133 0.545 0.133];
c_purple = [0.494 0.184 0.556];

figure('Name','Đáp ứng dao động hệ thống treo','Color','w','Position',[100 100 860 540]);
subplot(2,1,1); hold on; box on; grid on; set(gca, 'GridLineStyle', ':');
plot(T_ode, Y_ode(:,1)*100, 'Color', c_blue,  'LineStyle', '-',  'LineWidth', 1.8);
plot(T_ode, Y_ode(:,3)*100, 'Color', c_red,   'LineStyle', '--', 'LineWidth', 1.4);
plot(T_ode, Y_ode(:,4)*100, 'Color', c_green, 'LineStyle', '-.', 'LineWidth', 1.4);
ylabel('Chuyển vị (cm)');
title('Đáp ứng dao động đứng thân xe và hai bánh xe (v = 15 m/s)', 'FontWeight', 'bold');
legend({'Thân xe z_b', 'Bánh trước z_{wf}', 'Bánh sau z_{wr}'}, ...
       'Location', 'northeast', 'NumColumns', 3, 'EdgeColor', 'k');

subplot(2,1,2); box on; grid on; set(gca, 'GridLineStyle', ':');
plot(T_ode, rad2deg(Y_ode(:,2)), 'Color', c_purple, 'LineStyle', '-', 'LineWidth', 1.8);
xlabel('Thời gian t (s)'); ylabel('\theta (deg)');
title('Đáp ứng góc lắc dọc thân xe \theta(t)', 'FontWeight', 'bold');
legend({'Góc lắc dọc \theta(t)'}, 'Location', 'northeast', 'EdgeColor', 'k');

factors  = [0.5, 1.0, 2.0];
colors_d = {c_red, c_blue, c_green};
styles   = {'--', '-', '-.'};
figure('Name','Khảo sát hệ số giảm chấn','Color','w','Position',[130 130 860 540]);
for i = 1:length(factors)
    pt = p; pt.csf = p.csf*factors(i); pt.csr = p.csr*factors(i);
    [Mi, Ci, Ki, Fi] = build_matrices(pt);
    Ai = [zeros(4), eye(4); -Mi\Ki, -Mi\Ci]; Bi = [zeros(4,2); Mi\Fi];
    [Ti, Yi] = ode45(@(t, y) Ai*y + Bi*road_input(t, pt), tspan, y0, opts_ode);
    az = zeros(length(Ti),1);
    for k = 1:length(Ti), dyk = Ai*Yi(k,:)' + Bi*road_input(Ti(k),pt); az(k) = dyk(5); end
    subplot(2,1,1); hold on;
    plot(Ti, Yi(:,1)*100, 'Color', colors_d{i}, 'LineStyle', styles{i}, 'LineWidth', 1.6);
    subplot(2,1,2); hold on;
    plot(Ti, az, 'Color', colors_d{i}, 'LineStyle', styles{i}, 'LineWidth', 1.6);
end
subplot(2,1,1); box on; grid on; set(gca, 'GridLineStyle', ':');
ylabel('z_b (cm)');
title('Ảnh hưởng của hệ số giảm chấn đến chuyển vị thân xe z_b(t)', 'FontWeight', 'bold');
legend({'0.5c (Giảm chấn mềm)', '1.0c (Tiêu chuẩn)', '2.0c (Giảm chấn cứng)'}, ...
       'Location', 'northeast', 'EdgeColor', 'k');
subplot(2,1,2); box on; grid on; set(gca, 'GridLineStyle', ':');
xlabel('Thời gian t (s)'); ylabel('a_{zb} (m/s^2)');
title('Ảnh hưởng của hệ số giảm chấn đến gia tốc thẳng đứng thân xe', 'FontWeight', 'bold');

v_list   = [10, 20, 30];
colors_v = {c_blue, c_red, c_green};
figure('Name','Khảo sát vận tốc xe','Color','w','Position',[160 160 860 540]);
for i = 1:length(v_list)
    pt = p; pt.v = v_list(i);
    [Ti, Yi] = ode45(@(t, y) A_ss*y + B_ss*road_input(t, pt), tspan, y0, opts_ode);
    subplot(2,1,1); hold on;
    plot(Ti, Yi(:,1)*100, 'Color', colors_v{i}, 'LineStyle', styles{i}, 'LineWidth', 1.6);
    subplot(2,1,2); hold on;
    plot(Ti, rad2deg(Yi(:,2)), 'Color', colors_v{i}, 'LineStyle', styles{i}, 'LineWidth', 1.6);
end
subplot(2,1,1); box on; grid on; set(gca, 'GridLineStyle', ':');
ylabel('z_b (cm)');
title('Ảnh hưởng của vận tốc xe đến dao động đứng z_b(t)', 'FontWeight', 'bold');
legend({'v = 10 m/s (\tau = 0.29 s)', 'v = 20 m/s (\tau = 0.14 s)', 'v = 30 m/s (\tau = 0.10 s)'}, ...
       'Location', 'northeast', 'EdgeColor', 'k');
subplot(2,1,2); box on; grid on; set(gca, 'GridLineStyle', ':');
xlabel('Thời gian t (s)'); ylabel('\theta (deg)');
title('Ảnh hưởng của vận tốc xe đến góc lắc dọc \theta(t)', 'FontWeight', 'bold');

y0_ic = [0.05; deg2rad(3); 0; 0; 0; 0; 0; 0];
[T_ic, Y_ic] = ode45(@(t, y) A_ss*y, tspan, y0_ic, opts_ode);
figure('Name','Dao động tắt dần tự do','Color','w','Position',[190 190 860 360]);
hold on; box on; grid on; set(gca, 'GridLineStyle', ':');
plot(T_ic, Y_ic(:,1)*100, 'Color', c_blue, 'LineStyle', '-',  'LineWidth', 1.8);
plot(T_ic, rad2deg(Y_ic(:,2)), 'Color', c_red, 'LineStyle', '--', 'LineWidth', 1.6);
xlabel('Thời gian t (s)'); ylabel('Biên độ');
title('Dao động tắt dần tự do với z_b(0) = 5 cm, \theta(0) = 3^\circ', 'FontWeight', 'bold');
legend({'z_b (cm)', '\theta (deg)'}, 'Location', 'northeast', 'EdgeColor', 'k');

function [Mq, Cq, Kq, Fu] = build_matrices(p)
    Mq = diag([p.mb, p.It, p.mwf, p.mwr]);
    Cq = [p.csf+p.csr,          -p.csf*p.lf+p.csr*p.lr, -p.csf,       -p.csr;
         -p.csf*p.lf+p.csr*p.lr, p.csf*p.lf^2+p.csr*p.lr^2, p.csf*p.lf, -p.csr*p.lr;
         -p.csf,                 p.csf*p.lf,             p.csf,        0;
         -p.csr,                -p.csr*p.lr,             0,            p.csr];
    Kq = [p.ksf+p.ksr,          -p.ksf*p.lf+p.ksr*p.lr, -p.ksf,       -p.ksr;
         -p.ksf*p.lf+p.ksr*p.lr, p.ksf*p.lf^2+p.ksr*p.lr^2, p.ksf*p.lf, -p.ksr*p.lr;
         -p.ksf,                 p.ksf*p.lf,             p.ksf+p.ktf,  0;
         -p.ksr,                -p.ksr*p.lr,             0,            p.ksr+p.ktr];
    Fu = [0 0; 0 0; p.ktf 0; 0 p.ktr];
end

function u = road_input(t, p)
    if strcmp(p.input_type, 'step')
        val = double(t >= 1.0); u = [val; val];
    else
        t0 = 0.2; Tb = p.L_bump / p.v; tau = (p.lf + p.lr) / p.v;
        zrf = (t>=t0 && t<=t0+Tb) * p.h_bump * sin(pi*(t-t0)/Tb);
        zrr = (t>=t0+tau && t<=t0+tau+Tb) * p.h_bump * sin(pi*(t-t0-tau)/Tb);
        u = [zrf; zrr];
    end
end
