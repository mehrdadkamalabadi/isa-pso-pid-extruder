%% ????????? ??????? ?????????? ?????????? PID ?? ???????? ??????? ?? ???????? ISA-PSO
% ??? ?????: G(s) = 1.948 * exp(-10s) / (320.06s^2 + 58s + 1)
% ?????????? ?????? ???????????? ???? ???? ?? Simulink

clc; clear; close all;
rng(42); % ????? ??? ?????? ???? ?????????? ?????

%% 1. ??????? ????????? ? ?????? ?????
dt = 0.2;           % ??? ????? ?????????? (?????)
T_end = 250;        % ???? ?? ????????? (?????)
setpoint = 180;     % ???? ???? ???? ???????? (???? ??????????)

sys_params.K_sys = 1.948;
sys_params.a2 = 320.06;
sys_params.a1 = 58.0;
sys_params.a0 = 1.0;
sys_params.tau = 10.0; % ????? ????? (?????)
sys_params.u_min = 0;
sys_params.u_max = 100;

%% 2. ??????? ???????????? ??????????
nPop = 25;              % ????? ???? ?????
maxIter = 60;           % ?????? ????? ?????
lb = [0.1, 0.001, 0.1]; % ???? ????? [Kp, Ki, Kd]
ub = [30.0, 2.0, 100.0];% ???? ???? [Kp, Ki, Kd]

% ????? ???? ???? ????????? ? ???? ?????
sim_fn = @(Kp, Ki, Kd) run_extruder_sim(Kp, Ki, Kd, dt, T_end, setpoint, sys_params);
fit_fn = @(params) calc_fitness(params, sim_fn, setpoint);

%% 3. ????? ?????????? ?? PSO ????????? ? ISA-PSO
fprintf('?? ??? ????? ???????? PSO ?????????...\n');
[pid_pso, cost_pso, conv_pso] = run_optimizer('PSO', nPop, maxIter, lb, ub, fit_fn);

fprintf('?? ??? ????? ???????? ?????? ISA-PSO...\n');
[pid_isapso, cost_isapso, conv_isapso] = run_optimizer('ISA-PSO', nPop, maxIter, lb, ub, fit_fn);

% ????? PID ?????? (?????-?????? ??????) ???? ??????
pid_zn = [15.5, 0.38, 60.0];
cost_zn = fit_fn(pid_zn);

%% 4. ????????? ????? ???? ??????? ??????? ? ??? ?????
[t, y_zn, u_zn, ~]         = sim_fn(pid_zn(1), pid_zn(2), pid_zn(3));
[~, y_pso, u_pso, ~]       = sim_fn(pid_pso(1), pid_pso(2), pid_pso(3));
[~, y_isapso, u_isapso, ~] = sim_fn(pid_isapso(1), pid_isapso(2), pid_isapso(3));

fprintf('\n================ ????? ????? ?????????? ================\n');
fprintf('ZN-PID      -> Kp = %.4f, Ki = %.4f, Kd = %.4f | Cost = %.2f\n', pid_zn(1), pid_zn(2), pid_zn(3), cost_zn);
fprintf('PSO-PID     -> Kp = %.4f, Ki = %.4f, Kd = %.4f | Cost = %.2f\n', pid_pso(1), pid_pso(2), pid_pso(3), cost_pso);
fprintf('ISA-PSO-PID -> Kp = %.4f, Ki = %.4f, Kd = %.4f | Cost = %.2f\n', pid_isapso(1), pid_isapso(2), pid_isapso(3), cost_isapso);

%% 5. ??? ? ?????? ???? ?????

% ?????? ?: ???? ??? ????? (Step Response)
figure('Name', 'Step Response', 'Color', 'w', 'Position', [100, 100, 760, 460]);
plot(t, setpoint * ones(size(t)), 'k--', 'LineWidth', 1.4); hold on;
plot(t, y_zn, 'g-.', 'LineWidth', 1.6);
plot(t, y_pso, 'b--', 'LineWidth', 1.8);
plot(t, y_isapso, 'r-', 'LineWidth', 2.2);
grid on;
xlabel('Time (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Temperature (°C)', 'FontSize', 11, 'FontWeight', 'bold');
title('Extruder Barrel Temperature Step Response', 'FontSize', 12, 'FontWeight', 'bold');
legend('Setpoint (180 °C)', 'Conventional PID', 'PSO-PID', 'ISA-PSO-PID (Proposed)', 'Location', 'SouthEast');
ylim([0, setpoint * 1.25]);

% ?????? ?: ????? ??????? ???????? ?????????? (Convergence Curve)
figure('Name', 'Convergence Curve', 'Color', 'w', 'Position', [160, 160, 760, 460]);
plot(1:maxIter, conv_pso, 'b--', 'LineWidth', 1.8); hold on;
plot(1:maxIter, conv_isapso, 'r-', 'LineWidth', 2.2);
grid on;
xlabel('Iteration', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Fitness Value (ITAE + Overshoot Penalty)', 'FontSize', 11, 'FontWeight', 'bold');
title('Optimization Convergence Comparison', 'FontSize', 12, 'FontWeight', 'bold');
legend('Standard PSO', 'ISA-PSO (Proposed)', 'Location', 'NorthEast');

% ?????? ?: ?????? ???? ?????? (Control Effort u(t))
figure('Name', 'Control Signal', 'Color', 'w', 'Position', [220, 220, 760, 460]);
plot(t, u_zn, 'g-.', 'LineWidth', 1.5); hold on;
plot(t, u_pso, 'b--', 'LineWidth', 1.6);
plot(t, u_isapso, 'r-', 'LineWidth', 2.0);
grid on;
xlabel('Time (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Control Signal u(t) (%)', 'FontSize', 11, 'FontWeight', 'bold');
title('Controller Output (Heater Power Signal)', 'FontSize', 12, 'FontWeight', 'bold');
legend('Conventional PID', 'PSO-PID', 'ISA-PSO-PID (Proposed)', 'Location', 'NorthEast');
ylim([-5, 110]);

%% ????? ???? (Local Functions)

function [t, y, u, e] = run_extruder_sim(Kp, Ki, Kd, dt, T_end, setpoint, p)
    t = 0:dt:T_end;
    N = length(t);

    A = [0, 1; -p.a0/p.a2, -p.a1/p.a2];
    B = [0; p.K_sys/p.a2];
    C = [1, 0];

    delay_steps = round(p.tau / dt);
    u_buffer = zeros(1, delay_steps + 1);

    x = [0; 0];
    y = zeros(1, N);
    u = zeros(1, N);
    e = zeros(1, N);

    integral_e = 0;
    prev_e = 0;

    for k = 1:N
        e(k) = setpoint - y(k);

        P_term = Kp * e(k);
        integral_e = integral_e + e(k) * dt;
        I_term = Ki * integral_e;

        if k == 1
            D_term = 0;
        else
            D_term = Kd * (e(k) - prev_e) / dt;
        end
        prev_e = e(k);

        u_raw = P_term + I_term + D_term;
        u(k) = min(max(u_raw, p.u_min), p.u_max);
        if u(k) ~= u_raw
            integral_e = integral_e - e(k) * dt;
        end

        u_buffer = [u(k), u_buffer(1:end-1)];
        u_delayed = u_buffer(end);

        if k < N
            k1 = A * x + B * u_delayed;
            k2 = A * (x + 0.5 * dt * k1) + B * u_delayed;
            k3 = A * (x + 0.5 * dt * k2) + B * u_delayed;
            k4 = A * (x + dt * k3) + B * u_delayed;
            x = x + (dt / 6) * (k1 + 2*k2 + 2*k3 + k4);
            y(k+1) = C * x;
        end
    end
end

function J = calc_fitness(params, sim_fn, setpoint)
    Kp = params(1);
    Ki = params(2);
    Kd = params(3);

    [t, y, ~, e] = sim_fn(Kp, Ki, Kd);

    if any(isnan(y)) || any(isinf(y)) || max(abs(y)) > 5 * setpoint
        J = 1e9;
        return;
    end

    dt = t(2) - t(1);
    ITAE = sum(t .* abs(e)) * dt;

    y_max = max(y);
    if y_max > setpoint
        OS = ((y_max - setpoint) / setpoint) * 100;
    else
        OS = 0;
    end

    w_os = 500;
    J = ITAE + w_os * OS;
end

function [best_params, best_cost, conv_curve] = run_optimizer(mode, nPop, maxIter, lb, ub, fit_fn)
    dim = 3;
    pos = zeros(nPop, dim);
    vel = zeros(nPop, dim);

    for d = 1:dim
        pos(:, d) = lb(d) + rand(nPop, 1) .* (ub(d) - lb(d));
    end
    v_max = 0.2 * (ub - lb);

    pBest_pos = pos;
    pBest_cost = inf(nPop, 1);

    gBest_pos = zeros(1, dim);
    gBest_cost = inf;

    mem_size = 5;
    memory_pos = zeros(mem_size, dim);
    memory_cost = inf(mem_size, 1);

    for i = 1:nPop
        cost = fit_fn(pos(i, :));
        pBest_cost(i) = cost;
        if cost < gBest_cost
            gBest_cost = cost;
            gBest_pos = pos(i, :);
        end
    end

    T0 = 100;
    T_min = 0.01;
    cycles = 3;
    conv_curve = zeros(1, maxIter);

    for iter = 1:maxIter
        w = 0.9 - 0.5 * (iter / maxIter);
        c1 = 1.8;
        c2 = 1.8;

        if strcmp(mode, 'ISA-PSO')
            Temp = T_min + 0.5 * (T0 - T_min) * (1 + cos(pi * mod(iter - 1, maxIter / cycles) / (maxIter / cycles)));
        end

        for i = 1:nPop
            r1 = rand(1, dim);
            r2 = rand(1, dim);
            vel(i, :) = w * vel(i, :) + c1 * r1 .* (pBest_pos(i, :) - pos(i, :)) + c2 * r2 .* (gBest_pos - pos(i, :));
            vel(i, :) = max(min(vel(i, :), v_max), -v_max);

            new_pos = pos(i, :) + vel(i, :);
            new_pos = max(min(new_pos, ub), lb);

            new_cost = fit_fn(new_pos);

            if strcmp(mode, 'ISA-PSO')
                delta_E = new_cost - pBest_cost(i);
                if delta_E < 0 || rand() < exp(-delta_E / (Temp + eps))
                    pos(i, :) = new_pos;
                    if new_cost < pBest_cost(i)
                        pBest_cost(i) = new_cost;
                        pBest_pos(i, :) = new_pos;
                    end
                else
                    mem_idx = randi(mem_size);
                    if isfinite(memory_cost(mem_idx))
                        pos(i, :) = memory_pos(mem_idx, :) + 0.05 * randn(1, dim) .* (ub - lb);
                        pos(i, :) = max(min(pos(i, :), ub), lb);
                    end
                end
            else
                pos(i, :) = new_pos;
                if new_cost < pBest_cost(i)
                    pBest_cost(i) = new_cost;
                    pBest_pos(i, :) = new_pos;
                end
            end

            if new_cost < gBest_cost
                gBest_cost = new_cost;
                gBest_pos = new_pos;

                [max_mem, idx_max] = max(memory_cost);
                if new_cost < max_mem
                    memory_cost(idx_max) = new_cost;
                    memory_pos(idx_max, :) = new_pos;
                end
            end
        end

        conv_curve(iter) = gBest_cost;
    end

    best_params = gBest_pos;
    best_cost = gBest_cost;
end