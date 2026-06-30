%% 创建模糊PID控制器 FIS 文件
clear; clc;

fis = mamfis('Name', 'fuzzy_1', ...
    'AndMethod', 'min', ...
    'OrMethod', 'max', ...
    'ImplicationMethod', 'min', ...
    'AggregationMethod', 'max', ...
    'DefuzzificationMethod', 'centroid');

%% 输入 E (误差, 论域[-2, 2])
fis = addInput(fis, [-2 2], 'Name', 'E');
fis = addMF(fis, 'E', 'trimf', [-2 -2 0], 'Name', 'N');
fis = addMF(fis, 'E', 'trimf', [-2  0 2], 'Name', 'Z');
fis = addMF(fis, 'E', 'trimf', [ 0  2 2], 'Name', 'P');

%% 输入 Ec (误差变化率, 论域[-2, 2])
fis = addInput(fis, [-2 2], 'Name', 'Ec');
fis = addMF(fis, 'Ec', 'trimf', [-2 -2 0], 'Name', 'N');
fis = addMF(fis, 'Ec', 'trimf', [-2  0 2], 'Name', 'Z');
fis = addMF(fis, 'Ec', 'trimf', [ 0  2 2], 'Name', 'P');

%% 输出 Kp (增量, 论域[-10, 10])
fis = addOutput(fis, [-10 10], 'Name', 'Kp');
fis = addMF(fis, 'Kp', 'trimf', [-10 -10 0], 'Name', 'N');
fis = addMF(fis, 'Kp', 'trimf', [-10   0 10], 'Name', 'Z');
fis = addMF(fis, 'Kp', 'trimf', [  0  10 10], 'Name', 'P');

%% 输出 Ki (增量, 论域[-2, 2])
fis = addOutput(fis, [-2 2], 'Name', 'Ki');
fis = addMF(fis, 'Ki', 'trimf', [-2 -2 0], 'Name', 'N');
fis = addMF(fis, 'Ki', 'trimf', [-2  0 2], 'Name', 'Z');
fis = addMF(fis, 'Ki', 'trimf', [ 0  2 2], 'Name', 'P');

%% 输出 Kd (增量, 论域[-1, 1])
fis = addOutput(fis, [-1 1], 'Name', 'Kd');
fis = addMF(fis, 'Kd', 'trimf', [-1 -1 0], 'Name', 'N');
fis = addMF(fis, 'Kd', 'trimf', [-1  0 1], 'Name', 'Z');
fis = addMF(fis, 'Kd', 'trimf', [ 0  1 1], 'Name', 'P');

%% 模糊规则
ruleList = [
    1 1 1 2 1 1 1   % E=N, Ec=N -> Kp=N, Ki=Z, Kd=N
    1 2 1 2 1 1 1   % E=N, Ec=Z -> Kp=N, Ki=Z, Kd=N
    1 3 1 2 1 1 1   % E=N, Ec=P -> Kp=N, Ki=Z, Kd=N
    2 1 1 3 1 1 1   % E=Z, Ec=N -> Kp=N, Ki=P, Kd=N
    2 2 3 3 3 1 1   % E=Z, Ec=Z -> Kp=P, Ki=P, Kd=P
    2 3 3 3 3 1 1   % E=Z, Ec=P -> Kp=P, Ki=P, Kd=P
    3 1 3 2 3 1 1   % E=P, Ec=N -> Kp=P, Ki=Z, Kd=P
    3 2 3 2 3 1 1   % E=P, Ec=Z -> Kp=P, Ki=Z, Kd=P
    3 3 3 2 3 1 1   % E=P, Ec=P -> Kp=P, Ki=Z, Kd=P
];

fis = addRule(fis, ruleList);

%% 导出FIS文件
writeFIS(fis, 'fuzzy_1');
fprintf('已生成 FIS 文件: %s\n', fullfile(pwd, 'fuzzy_1.fis'));

%% 测试题目指定点 e=0.5, ec=-0.2
x = [0.5 -0.2];
y = evalfis(fis, x);
fprintf('\n题目测试点: E=%.2f, Ec=%.2f\n', x(1), x(2));
fprintf('输出: dKp=%.4f, dKi=%.4f, dKd=%.4f\n', y(1), y(2), y(3));

%% 可视化隶属函数
figure('Name', 'Input MFs');
subplot(2,1,1); plotmf(fis, 'input', 1); title('E 隶属函数 (论域[-2, 2])');
subplot(2,1,2); plotmf(fis, 'input', 2); title('Ec 隶属函数 (论域[-2, 2])');

figure('Name', 'Output MFs');
subplot(3,1,1); plotmf(fis, 'output', 1); title('Kp 隶属函数 (论域[-10, 10])');
subplot(3,1,2); plotmf(fis, 'output', 2); title('Ki 隶属函数 (论域[-2, 2])');
subplot(3,1,3); plotmf(fis, 'output', 3); title('Kd 隶属函数 (论域[-1, 1])');

figure('Name', 'Kp Surface');
gensurf(fis, [1 2], 1); title('Kp 控制曲面');

ruleview(fis);
