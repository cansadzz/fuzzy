%% 模糊PID与常规PID闭环仿真对比
clear; clc; close all;

%% 创建图片输出文件夹
figDir = fullfile(pwd, 'figures');
if ~exist(figDir, 'dir')
    mkdir(figDir);
end

%% 加载模糊控制器
fisFile = 'fuzzy_1.fis';
if ~isfile(fisFile)
    error('未找到 FIS 文件: %s，请先运行 build_fuzzy_1.m', fisFile);
end
fis = readfis(fisFile);

%% 仿真参数
Ts = 0.01;          % 采样时间 10ms
Tsim = 30;          % 仿真总时长 30s
N = round(Tsim/Ts); % 总步数
t = (0:N-1)' * Ts;  % 时间向量
r = ones(N, 1);     % 单位阶跃参考输入

%% PID基准参数 (预整定值)
Kp0 = 10;
Ki0 = 0.8;
Kd0 = 3;

%% 常规PID参数 (用于对比, 与基准值相同)
Kp_fixed = Kp0;
Ki_fixed = Ki0;
Kd_fixed = Kd0;

%% ================== 模糊PID仿真 ==================
% 模糊控制器输出增量 dKp/dKi/dKd, 叠加到基准值上
y_fuzzy = zeros(N, 1);      % 系统输出
u_fuzzy = zeros(N, 1);      % 控制量
Kp_rec = zeros(N, 1);       % Kp记录 (实际值)
Ki_rec = zeros(N, 1);       % Ki记录
Kd_rec = zeros(N, 1);       % Kd记录

% 状态空间: x1'=x2, x2'=(u-x1-11*x2)/10
x1 = 0; x2 = 0;
integral_e = 0;
e_prev = 0;

for k = 1:N
    e = r(k) - x1;
    ec = (e - e_prev) / Ts;

    % 模糊推理: 输入限幅到论域[-2,2]
    e_fuzz = max(-2, min(2, e));
    ec_fuzz = max(-2, min(2, ec));
    fuzzy_out = evalfis(fis, [e_fuzz, ec_fuzz]);

    % 增量式: 实际PID参数 = 基准值 + 模糊输出增量
    Kp_now = Kp0 + fuzzy_out(1);   % dKp ∈ [-10, 10]
    Ki_now = Ki0 + fuzzy_out(2);   % dKi ∈ [-2, 2]
    Kd_now = Kd0 + fuzzy_out(3);   % dKd ∈ [-1, 1]

    % 参数限幅保护 (确保非负)
    Kp_now = max(0, Kp_now);
    Ki_now = max(0, Ki_now);
    Kd_now = max(0, Kd_now);

    % PID控制律
    integral_e = integral_e + e * Ts;
    integral_e = max(-20, min(20, integral_e));  % 积分限幅
    derivative = (e - e_prev) / Ts;
    u = Kp_now * e + Ki_now * integral_e + Kd_now * derivative;

    % 被控对象状态更新 (欧拉法)
    x1_new = x1 + Ts * x2;
    x2_new = x2 + Ts * (u - x1 - 11*x2) / 10;
    x1 = x1_new;
    x2 = x2_new;

    % 记录
    y_fuzzy(k) = x1;
    u_fuzzy(k) = u;
    Kp_rec(k) = Kp_now;
    Ki_rec(k) = Ki_now;
    Kd_rec(k) = Kd_now;
    e_prev = e;
end

%% ================== 常规PID仿真 ==================
y_pid = zeros(N, 1);
u_pid = zeros(N, 1);

x1 = 0; x2 = 0;
integral_e = 0;
e_prev = 0;

for k = 1:N
    e = r(k) - x1;
    integral_e = integral_e + e * Ts;
    integral_e = max(-20, min(20, integral_e));
    derivative = (e - e_prev) / Ts;
    u = Kp_fixed * e + Ki_fixed * integral_e + Kd_fixed * derivative;

    x1_new = x1 + Ts * x2;
    x2_new = x2 + Ts * (u - x1 - 11*x2) / 10;
    x1 = x1_new;
    x2 = x2_new;

    y_pid(k) = x1;
    u_pid(k) = u;
    e_prev = e;
end

%% ================== 性能指标计算 ==================
fprintf('================ 性能指标对比 ================\n');
fprintf('指标              常规PID        模糊PID        要求\n');
fprintf('--------------------------------------------------\n');

% 稳态误差
ess_pid = abs(1 - y_pid(end));
ess_fuzzy = abs(1 - y_fuzzy(end));

% 超调量
Mp_pid = (max(y_pid) - y_pid(end)) / y_pid(end) * 100;
Mp_fuzzy = (max(y_fuzzy) - y_fuzzy(end)) / y_fuzzy(end) * 100;

% 上升时间 (首次达到90%稳态值)
idx_tr_pid = find(y_pid >= 0.9, 1);
idx_tr_fuzzy = find(y_fuzzy >= 0.9, 1);
tr_pid = t(idx_tr_pid);
tr_fuzzy = t(idx_tr_fuzzy);

% 调节时间 (最后一次离开±2%带)
idx_ts_pid = find(abs(y_pid - y_pid(end)) > 0.02, 1, 'last');
idx_ts_fuzzy = find(abs(y_fuzzy - y_fuzzy(end)) > 0.02, 1, 'last');
ts_pid = t(min(idx_ts_pid + 1, N));
ts_fuzzy = t(min(idx_ts_fuzzy + 1, N));

fprintf('稳态误差 ess      %.4f          %.4f          = 0\n', ess_pid, ess_fuzzy);
fprintf('超调量 Mp(%%)      %.2f           %.2f           < 15%%\n', Mp_pid, Mp_fuzzy);
fprintf('调节时间 ts(s)    %.2f           %.2f           < 10s\n', ts_pid, ts_fuzzy);
fprintf('上升时间 tr(s)    %.2f           %.2f           —\n', tr_pid, tr_fuzzy);

fprintf('\n================ 模糊PID最终整定参数 ================\n');
fprintf('基准参数: Kp0=%.2f, Ki0=%.2f, Kd0=%.2f\n', Kp0, Ki0, Kd0);
fprintf('稳态时:   Kp=%.4f, Ki=%.4f, Kd=%.4f\n', Kp_rec(end), Ki_rec(end), Kd_rec(end));

%% ================== 绘图并保存 ==================

% 图1: 模糊PID与常规PID系统输出对比
fig1 = figure('Name', 'System Output Comparison', 'Position', [100 100 800 500]);
plot(t, y_fuzzy, 'b-', 'LineWidth', 1.5); hold on;
plot(t, y_pid, 'r--', 'LineWidth', 1.5);
plot(t, r, 'k:', 'LineWidth', 1);
xlabel('时间 t/s'); ylabel('系统输出 y(t)');
title('模糊PID与常规PID系统阶跃响应对比');
legend('模糊PID', '常规PID', '参考输入', 'Location', 'southeast');
grid on; xlim([0 15]);
saveas(fig1, fullfile(figDir, '01_系统输出对比.png'));

% 图2: 模糊PID的Kp变化曲线
fig2 = figure('Name', 'Kp Variation', 'Position', [100 100 800 400]);
plot(t, Kp_rec, 'b-', 'LineWidth', 1.5);
xlabel('时间 t/s'); ylabel('Kp');
title('模糊PID控制器 Kp 参数变化曲线');
grid on; xlim([0 15]);
saveas(fig2, fullfile(figDir, '02_Kp变化曲线.png'));

% 图3: 模糊PID的Ki变化曲线
fig3 = figure('Name', 'Ki Variation', 'Position', [100 100 800 400]);
plot(t, Ki_rec, 'b-', 'LineWidth', 1.5);
xlabel('时间 t/s'); ylabel('Ki');
title('模糊PID控制器 Ki 参数变化曲线');
grid on; xlim([0 15]);
saveas(fig3, fullfile(figDir, '03_Ki变化曲线.png'));

% 图4: 模糊PID的Kd变化曲线
fig4 = figure('Name', 'Kd Variation', 'Position', [100 100 800 400]);
plot(t, Kd_rec, 'b-', 'LineWidth', 1.5);
xlabel('时间 t/s'); ylabel('Kd');
title('模糊PID控制器 Kd 参数变化曲线');
grid on; xlim([0 15]);
saveas(fig4, fullfile(figDir, '04_Kd变化曲线.png'));

% 图5: 模糊PID控制量曲线
fig5 = figure('Name', 'Fuzzy PID Control Signal', 'Position', [100 100 800 400]);
plot(t, u_fuzzy, 'b-', 'LineWidth', 1.5);
xlabel('时间 t/s'); ylabel('控制量 u(t)');
title('模糊PID控制量变化曲线');
grid on; xlim([0 15]);
saveas(fig5, fullfile(figDir, '05_模糊PID控制量.png'));

% 图6: 常规PID系统输出曲线
fig6 = figure('Name', 'Conventional PID Output', 'Position', [100 100 800 500]);
plot(t, y_pid, 'r-', 'LineWidth', 1.5); hold on;
plot(t, r, 'k:', 'LineWidth', 1);
xlabel('时间 t/s'); ylabel('系统输出 y(t)');
title('常规PID系统阶跃响应');
legend('常规PID输出', '参考输入', 'Location', 'southeast');
grid on; xlim([0 15]);
saveas(fig6, fullfile(figDir, '06_常规PID系统输出.png'));

% 图7: Kp/Ki/Kd 三参数合并图
fig7 = figure('Name', 'PID Parameters', 'Position', [100 100 800 600]);
subplot(3,1,1);
plot(t, Kp_rec, 'b-', 'LineWidth', 1.5);
ylabel('Kp'); title('模糊PID三参数在线整定变化'); grid on; xlim([0 15]);
subplot(3,1,2);
plot(t, Ki_rec, 'r-', 'LineWidth', 1.5);
ylabel('Ki'); grid on; xlim([0 15]);
subplot(3,1,3);
plot(t, Kd_rec, 'g-', 'LineWidth', 1.5);
xlabel('时间 t/s'); ylabel('Kd'); grid on; xlim([0 15]);
saveas(fig7, fullfile(figDir, '07_三参数变化合图.png'));

fprintf('\n所有图片已保存到: %s\n', figDir);
fprintf('共生成 7 张图。\n');
