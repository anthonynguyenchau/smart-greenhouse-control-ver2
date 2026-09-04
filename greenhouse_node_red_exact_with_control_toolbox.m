% ================================================================
% GREENHOUSE CONTROL SYSTEM — MATLAB SIMULATION WITH CONTROL TOOLBOX
% Node-RED Exact Logic:
%   Fan  : PID temperature controller, EMA derivative, deadband,
%          anti-windup, PWM 0-255
%   Pump : PI soil moisture controller, 5-minute duty window,
%          MQTT command payload = runtime seconds
%
% Requires:
%   Control System Toolbox
%
% Generated to match your Node-RED Fan PID and Pump PI functions.
% ================================================================

clear; clc; close all;

%% ================================================================
% 1. SIMULATION SETTINGS
% ================================================================

DT = 2.0;                 % Node-RED function execution period [s]

% Fan simulation
t_end_f = 3600;           % 1 hour
N_f = round(t_end_f / DT) + 1;
t_f = (0:N_f-1)' * DT;

% Pump simulation
t_end_p = 14400;          % 4 hours
N_p = round(t_end_p / DT) + 1;
t_p = (0:N_p-1)' * DT;


%% ================================================================
% 2. FAN PID PARAMETERS — MATCH NODE-RED VARIABLES
% ================================================================

fan_sp        = 28.0;     % flow.get("fan_sp") default
fan_kp        = 10.0;     % flow.get("fan_kp")
fan_ki        = 0.1;      % flow.get("fan_ki")
fan_kd        = 5.0;      % flow.get("fan_kd")
fan_iMax      = 500.0;    % flow.get("fan_i_max")
fan_deadband  = 0.5;      % flow.get("fan_deadband")
fan_alpha     = 0.3;      % flow.get("fan_ema_alpha")
fan_min_pwm   = 0.0;      % flow.get("fan_min_pwm")

% Fan physical/process model
% This is a simple greenhouse temperature model.
T_initial     = 32.0;     % initial temperature [deg C]
T_ambient     = 35.0;     % outside heat source [deg C]
tau_heat      = 3600.0;   % natural heating time constant [s]
tau_fan       = 600.0;    % fan cooling time constant [s]
L_fan         = 30.0;     % fan dead time [s]
K_fan         = 15.0/255; % 255 PWM gives about 15 deg C cooling potential


%% ================================================================
% 3. PUMP PI PARAMETERS — MATCH NODE-RED VARIABLES
% ================================================================

pump_sp        = 60.0;             % flow.get("pump_sp")
pump_kp        = 2.0;              % flow.get("pump_kp")
pump_ki        = 0.01;             % flow.get("pump_ki")
pump_iMax      = 50.0;             % flow.get("pump_i_max")
pump_deadband  = 3.0;              % flow.get("pump_deadband_set")
pump_window_s  = 5 * 60;           % flow.get("pump_window_ms") / 1000

% Pump physical/process model
soil_initial   = 40.0;             % initial soil moisture [%]
tau_dry        = 86400.0;          % slow drying time constant [s]
tau_pump       = 1800.0;           % moisture absorption time constant [s]
L_pump         = 300.0;            % water percolation delay [s]
K_pump         = 0.8;              % gain [% moisture per % full pump effect]


%% ================================================================
% 4. FAN PID DISCRETE SIMULATION — EXACT NODE-RED LOGIC
% ================================================================

dead_N_f = max(1, round(L_fan / DT));

T = zeros(N_f,1);
T(1) = T_initial;
T_proc = T_initial;

fan_pwm = zeros(N_f,1);
fan_pct = zeros(N_f,1);
fan_err = zeros(N_f,1);
fan_raw_err = zeros(N_f,1);
fan_integral_arr = zeros(N_f,1);
fan_deriv = zeros(N_f,1);
fan_pTerm = zeros(N_f,1);
fan_iTerm = zeros(N_f,1);
fan_dTerm = zeros(N_f,1);
fan_inside_db = zeros(N_f,1);
fan_filtered = zeros(N_f,1);

integral_f = 0.0;
last_filtered_temp = T_initial;
pwm_delay_buffer = zeros(dead_N_f,1);

for k = 2:N_f
    temp = T(k-1);

    % EMA filter for derivative only
    filteredTemp = fan_alpha * temp + (1 - fan_alpha) * last_filtered_temp;

    % ERROR: cooling convention, positive means too hot
    rawErr = temp - fan_sp;
    insideDeadband = abs(rawErr) < fan_deadband;
    if insideDeadband
        err = 0.0;
    else
        err = rawErr;
    end

    % Integral decay inside deadband
    if insideDeadband
        integral_f = integral_f * 0.95;
        if abs(integral_f) < 0.01
            integral_f = 0.0;
        end
    end

    % Derivative on EMA-filtered measurement
    if insideDeadband
        deriv = 0.0;
    else
        deriv = (filteredTemp - last_filtered_temp) / DT;
    end

    % Preliminary output for anti-windup
    prelimOutput = fan_kp * err + fan_ki * integral_f + fan_kd * deriv;

    saturatedHigh = prelimOutput >= 255 && err > 0;
    saturatedLow  = prelimOutput <= 0   && err < 0;

    if ~insideDeadband && ~saturatedHigh && ~saturatedLow
        integral_f = integral_f + err * DT;
        integral_f = max(-fan_iMax, min(fan_iMax, integral_f));
    end

    % Final PID
    pTerm = fan_kp * err;
    iTerm = fan_ki * integral_f;
    dTerm = fan_kd * deriv;

    output = pTerm + iTerm + dTerm;

    if insideDeadband
        output = 0.0;
    end

    output = max(0, min(255, round(output)));

    % Minimum PWM
    if ~insideDeadband && output > 0 && output < fan_min_pwm
        output = fan_min_pwm;
    end

    % Dead time
    pwm_delay_buffer = circshift(pwm_delay_buffer, 1);
    pwm_delay_buffer(1) = output;
    eff_pwm = pwm_delay_buffer(end);

    % Greenhouse temperature process model
    % Heating pulls T toward ambient. Fan removes heat.
    dT = (T_ambient - T_proc) / tau_heat - (K_fan / tau_fan) * eff_pwm;
    T_proc = T_proc + dT * DT;

    % Save
    T(k) = T_proc;
    fan_pwm(k) = output;
    fan_pct(k) = output / 255 * 100;
    fan_raw_err(k) = rawErr;
    fan_err(k) = err;
    fan_integral_arr(k) = integral_f;
    fan_deriv(k) = deriv;
    fan_pTerm(k) = pTerm;
    fan_iTerm(k) = iTerm;
    fan_dTerm(k) = dTerm;
    fan_inside_db(k) = double(insideDeadband);
    fan_filtered(k) = filteredTemp;

    last_filtered_temp = filteredTemp;
end


%% ================================================================
% 5. PUMP PI DISCRETE SIMULATION — EXACT NODE-RED DUTY WINDOW LOGIC
% ================================================================

dead_N_p = max(1, round(L_pump / DT));

soil = zeros(N_p,1);
soil(1) = soil_initial;
soil_proc = soil_initial;

pump_duty = zeros(N_p,1);
pump_cmd_s = zeros(N_p,1);
pump_on = zeros(N_p,1);
pump_status = zeros(N_p,1);
pump_err = zeros(N_p,1);
pump_integral_arr = zeros(N_p,1);
pump_pTerm = zeros(N_p,1);
pump_iTerm = zeros(N_p,1);
pump_win_left = zeros(N_p,1);

integral_p = 0.0;
windowStart = 0.0;
commandSent = false;
dutySeconds = 0.0;
pumpRemaining = 0.0;
pump_delay_buffer = zeros(dead_N_p,1);

for k = 2:N_p
    now_s = t_p(k);
    s_meas = soil(k-1);

    % Error
    err = pump_sp - s_meas;
    if abs(err) < pump_deadband
        err = 0.0;
    end

    % Integral
    if err > 0
        integral_p = min(pump_iMax, integral_p + err * DT);
    else
        integral_p = integral_p * 0.95;
        if integral_p < 0.01
            integral_p = 0.0;
        end
    end

    % PI terms
    pTerm = pump_kp * err;
    iTerm = pump_ki * integral_p;

    % PI to duty %
    dutyPercent = max(0, min(100, pTerm + iTerm));

    % Window logic: recalculate duty only at new window
    if windowStart == 0 || (now_s - windowStart) >= pump_window_s
        windowStart = now_s;
        dutySeconds = round(dutyPercent / 100 * pump_window_s);
        commandSent = false;
    end

    % Current pump status from simulated ESP32
    if pumpRemaining > 0
        currentPumpStatus = 1;
    else
        currentPumpStatus = 0;
    end

    % Send one MQTT time command per window if pump is off
    pumpCmd = 0;
    if dutySeconds > 0 && ~commandSent && currentPumpStatus == 0
        pumpCmd = dutySeconds;
        pumpRemaining = dutySeconds;
        commandSent = true;
    end

    % Pump run countdown
    if pumpRemaining > 0
        p_on = 1;
        pumpRemaining = max(0, pumpRemaining - DT);
    else
        p_on = 0;
    end

    % Dead time for water arrival
    pump_delay_buffer = circshift(pump_delay_buffer, 1);
    pump_delay_buffer(1) = p_on;
    eff_pump = pump_delay_buffer(end);

    % Soil moisture process model
    ds = -(soil_proc / tau_dry) + (K_pump / tau_pump) * eff_pump * 100.0;
    soil_proc = soil_proc + ds * DT;
    soil_proc = max(0, min(100, soil_proc));

    % Save
    soil(k) = soil_proc;
    pump_duty(k) = dutyPercent;
    pump_cmd_s(k) = pumpCmd;
    pump_on(k) = p_on;
    pump_status(k) = currentPumpStatus;
    pump_err(k) = err;
    pump_integral_arr(k) = integral_p;
    pump_pTerm(k) = pTerm;
    pump_iTerm(k) = iTerm;
    pump_win_left(k) = max(0, round(pump_window_s - (now_s - windowStart)));
end


%% ================================================================
% 6. PERFORMANCE METRICS
% ================================================================

fan_metrics = calc_metrics_general(t_f, T, fan_sp, 0.02);
pump_metrics = calc_metrics_general(t_p, soil, pump_sp, 0.02);

fprintf('\n%s\n', repmat('=',1,62));
fprintf(' FAN PID — NODE-RED EXACT LOGIC\n');
fprintf('%s\n', repmat('=',1,62));
fprintf(' Initial temp:          %.2f deg C\n', T_initial);
fprintf(' Setpoint:              %.2f deg C\n', fan_sp);
fprintf(' Final temp:            %.2f deg C\n', T(end));
fprintf(' Final PWM:             %.0f / 255\n', fan_pwm(end));
fprintf(' Final output:          %.2f %%\n', fan_pct(end));
fprintf(' Rise time:             %s\n', fmt_time(fan_metrics.rise_time));
fprintf(' Settling time:         %s\n', fmt_time(fan_metrics.settling_time));
fprintf(' Overshoot:             %.2f %%\n', fan_metrics.overshoot_pct);
fprintf(' Steady-state error:    %.4f deg C\n', fan_metrics.sse);

fprintf('\n%s\n', repmat('=',1,62));
fprintf(' PUMP PI — NODE-RED EXACT DUTY WINDOW LOGIC\n');
fprintf('%s\n', repmat('=',1,62));
fprintf(' Initial soil:          %.2f %%\n', soil_initial);
fprintf(' Setpoint:              %.2f %%\n', pump_sp);
fprintf(' Final soil:            %.2f %%\n', soil(end));
fprintf(' Final duty:            %.2f %%\n', pump_duty(end));
last_cmd_idx = find(pump_cmd_s > 0, 1, 'last');
if isempty(last_cmd_idx)
    last_cmd = 0;
else
    last_cmd = pump_cmd_s(last_cmd_idx);
end
fprintf(' Last pump command:     %.0f s\n', last_cmd);
fprintf(' Rise time:             %s\n', fmt_time(pump_metrics.rise_time));
fprintf(' Settling time:         %s\n', fmt_time(pump_metrics.settling_time));
fprintf(' Overshoot:             %.2f %%\n', pump_metrics.overshoot_pct);
fprintf(' Steady-state error:    %.4f %%\n', pump_metrics.sse);


%% ================================================================
% 7. CONTROL SYSTEM TOOLBOX ANALYSIS
% ================================================================

s = tf('s');

% Use first-order plus dead-time with first-order Pade approximation.
% Fan loop uses positive cooling-direction gain for loop analysis.
Gfan_no_delay = K_fan / (tau_fan*s + 1);
[numDelayF, denDelayF] = pade(L_fan, 1);
DelayF = tf(numDelayF, denDelayF);
Gfan = Gfan_no_delay * DelayF;
Cfan = fan_kp + fan_ki/s + fan_kd*s;
Lfan = Cfan * Gfan;
Tfan_cl = feedback(Lfan, 1);

Gpump_no_delay = K_pump / (tau_pump*s + 1);
[numDelayP, denDelayP] = pade(L_pump, 1);
DelayP = tf(numDelayP, denDelayP);
Gpump = Gpump_no_delay * DelayP;
Cpump = pump_kp + pump_ki/s;
Lpump = Cpump * Gpump;
Tpump_cl = feedback(Lpump, 1);

[gmF, pmF, wcgF, wcpF] = margin(Lfan);
[gmP, pmP, wcgP, wcpP] = margin(Lpump);

gmF_dB = safe_db(gmF);
gmP_dB = safe_db(gmP);

fprintf('\n%s\n', repmat('=',1,62));
fprintf(' CONTROL SYSTEM TOOLBOX — OPEN-LOOP MARGINS\n');
fprintf('%s\n', repmat('=',1,62));
fprintf(' Fan gain margin:       %s dB\n', fmt_num(gmF_dB));
fprintf(' Fan phase margin:      %s deg\n', fmt_num(pmF));
fprintf(' Fan Wcg:               %s rad/s\n', fmt_num(wcgF));
fprintf(' Fan Wcp:               %s rad/s\n', fmt_num(wcpF));
fprintf(' Pump gain margin:      %s dB\n', fmt_num(gmP_dB));
fprintf(' Pump phase margin:     %s deg\n', fmt_num(pmP));
fprintf(' Pump Wcg:              %s rad/s\n', fmt_num(wcgP));
fprintf(' Pump Wcp:              %s rad/s\n', fmt_num(wcpP));


%% ================================================================
% 8. FIGURE 1 — FAN PID DISCRETE NODE-RED SIMULATION
% ================================================================

tmin_f = t_f / 60;

figure('Name','Fan PID Node-RED Exact Simulation','NumberTitle','off', ...
       'Position',[80 60 1350 850], 'Color','white');

sgtitle('Fan PID — Node-RED Exact Logic', 'FontWeight','bold');

subplot(3,2,[1 2]);
fill([tmin_f; flipud(tmin_f)], ...
     [(fan_sp-fan_deadband)*ones(N_f,1); (fan_sp+fan_deadband)*ones(N_f,1)], ...
     [1 0.25 0.25], 'FaceAlpha',0.12, 'EdgeColor','none');
hold on;
plot(tmin_f, T, 'b', 'LineWidth',2);
yline(fan_sp, 'r--', 'LineWidth',1.5);
yline(T_initial, 'k:', 'LineWidth',1.0);
grid on;
xlabel('Time (min)');
ylabel('Temperature (deg C)');
title('Temperature vs Setpoint');
legend('Deadband','Temperature','Setpoint','Initial','Location','northeast');

metricsTxt = sprintf('Rise time: %s\nSettling:  %s\nOvershoot: %.2f %%\nSS error:  %.3f C', ...
    fmt_time(fan_metrics.rise_time), fmt_time(fan_metrics.settling_time), ...
    fan_metrics.overshoot_pct, fan_metrics.sse);
text(0.02,0.08,metricsTxt,'Units','normalized','FontName','Courier New', ...
     'BackgroundColor',[0.92 0.96 1],'EdgeColor',[0.65 0.75 0.9]);

subplot(3,2,3);
plot(tmin_f, fan_pwm, 'LineWidth',1.8);
grid on;
xlabel('Time (min)');
ylabel('PWM');
title('Fan PWM Output');
ylim([-5 270]);
yline(255,'r:');

subplot(3,2,4);
plot(tmin_f, fan_pTerm, 'LineWidth',1.5); hold on;
plot(tmin_f, fan_iTerm, 'LineWidth',1.5);
plot(tmin_f, fan_dTerm, 'LineWidth',1.5);
grid on;
xlabel('Time (min)');
ylabel('PWM contribution');
title('PID Terms');
legend('P Term','I Term','D Term','Location','best');

subplot(3,2,5);
plot(tmin_f, fan_raw_err, 'LineWidth',1.5); hold on;
yline(fan_deadband, 'r--');
yline(-fan_deadband, 'r--');
yline(0,'k:');
grid on;
xlabel('Time (min)');
ylabel('Error (deg C)');
title('Temperature Error');

subplot(3,2,6);
plot(tmin_f, fan_integral_arr, 'LineWidth',1.5); hold on;
plot(tmin_f, fan_inside_db*fan_iMax, '--', 'LineWidth',1.2);
grid on;
xlabel('Time (min)');
ylabel('Integral');
title('Integral Accumulator and Deadband State');
legend('Integral','Inside deadband x iMax','Location','best');


%% ================================================================
% 9. FIGURE 2 — PUMP PI DISCRETE NODE-RED SIMULATION
% ================================================================

thr_p = t_p / 3600;

figure('Name','Pump PI Node-RED Exact Duty Window Simulation','NumberTitle','off', ...
       'Position',[100 70 1350 850], 'Color','white');

sgtitle('Pump PI — Node-RED Exact Duty Window Logic', 'FontWeight','bold');

subplot(3,2,[1 2]);
% shade pump ON periods
hold on;
inOn = false;
xStart = 0;
for k = 1:N_p
    if pump_on(k)==1 && ~inOn
        xStart = thr_p(k);
        inOn = true;
    elseif pump_on(k)==0 && inOn
        patch([xStart thr_p(k) thr_p(k) xStart], [0 0 100 100], ...
              [0.30 0.80 0.30], 'FaceAlpha',0.12, 'EdgeColor','none');
        inOn = false;
    end
end
if inOn
    patch([xStart thr_p(end) thr_p(end) xStart], [0 0 100 100], ...
          [0.30 0.80 0.30], 'FaceAlpha',0.12, 'EdgeColor','none');
end

fill([thr_p; flipud(thr_p)], ...
     [(pump_sp-pump_deadband)*ones(N_p,1); (pump_sp+pump_deadband)*ones(N_p,1)], ...
     [1 0.25 0.25], 'FaceAlpha',0.12, 'EdgeColor','none');
plot(thr_p, soil, 'b', 'LineWidth',2);
yline(pump_sp, 'r--', 'LineWidth',1.5);
yline(soil_initial, 'k:', 'LineWidth',1.0);
grid on;
xlabel('Time (hours)');
ylabel('Soil Moisture (%)');
title('Soil Moisture vs Setpoint');
legend('Pump ON','Deadband','Soil','Setpoint','Initial','Location','southeast');

metricsTxt2 = sprintf('Rise time: %s\nSettling:  %s\nOvershoot: %.2f %%\nSS error:  %.3f %%', ...
    fmt_time(pump_metrics.rise_time), fmt_time(pump_metrics.settling_time), ...
    pump_metrics.overshoot_pct, pump_metrics.sse);
text(0.02,0.08,metricsTxt2,'Units','normalized','FontName','Courier New', ...
     'BackgroundColor',[0.92 1.00 0.92],'EdgeColor',[0.55 0.80 0.55]);

subplot(3,2,3);
plot(thr_p, pump_duty, 'LineWidth',1.8);
grid on;
xlabel('Time (hours)');
ylabel('Duty (%)');
title('PI Output Duty Cycle');
ylim([-5 105]);
yline(100,'r:');

subplot(3,2,4);
plot(thr_p, pump_pTerm, 'LineWidth',1.5); hold on;
plot(thr_p, pump_iTerm, 'LineWidth',1.5);
grid on;
xlabel('Time (hours)');
ylabel('Duty contribution (%)');
title('PI Terms');
legend('P Term','I Term','Location','best');

subplot(3,2,5);
plot(thr_p, pump_err, 'LineWidth',1.5); hold on;
yline(pump_deadband,'r--');
yline(-pump_deadband,'r--');
yline(0,'k:');
grid on;
xlabel('Time (hours)');
ylabel('Error (%)');
title('Soil Error');

subplot(3,2,6);
yyaxis left;
plot(thr_p, pump_on*100, 'LineWidth',1.3);
ylabel('Pump ON x100');
yyaxis right;
stem(thr_p, pump_cmd_s, '.', 'LineWidth',1.0);
ylabel('MQTT command seconds');
grid on;
xlabel('Time (hours)');
title('Pump ON State and gh/pump/time Payload');


%% ================================================================
% 10. FIGURE 3 — CONTROL SYSTEM TOOLBOX BODE / MARGIN
% ================================================================

figure('Name','Control System Toolbox — Bode and Margins','NumberTitle','off', ...
       'Position',[130 80 1350 780], 'Color','white');

subplot(2,2,1);
margin(Lfan);
grid on;
title(sprintf('Fan PID Open Loop — GM=%s dB, PM=%s deg', fmt_num(gmF_dB), fmt_num(pmF)));

subplot(2,2,2);
margin(Lpump);
grid on;
title(sprintf('Pump PI Open Loop — GM=%s dB, PM=%s deg', fmt_num(gmP_dB), fmt_num(pmP)));

subplot(2,2,3);
step(Tfan_cl, 3600);
grid on;
title('Fan Linear Closed-Loop Step Response');
xlabel('Time (s)');

subplot(2,2,4);
step(Tpump_cl, 14400);
grid on;
title('Pump Linear Closed-Loop Step Response');
xlabel('Time (s)');

sgtitle('Control System Toolbox Analysis', 'FontWeight','bold');


%% ================================================================
% 11. FIGURE 4 — LINEAR CLOSED-LOOP COMPARED WITH DISCRETE SIM
% ================================================================

figure('Name','Linear Closed-Loop vs Node-RED Discrete Simulation','NumberTitle','off', ...
       'Position',[160 90 1250 500], 'Color','white');

% For comparison only: linear CL response is in normalized cooling/moisture
% direction, so it is shifted/scaled to match the scenario.
t_step_f = 0:1:t_end_f;
[yFanCL, tFanCL] = step((T_initial - fan_sp) * Tfan_cl, t_step_f);
T_linear = T_initial - yFanCL;     % cooling reduction from initial

subplot(1,2,1);
plot(tFanCL/60, T_linear, 'b', 'LineWidth',2); hold on;
plot(t_f/60, T, 'r--', 'LineWidth',1.5);
yline(fan_sp, 'k:');
grid on;
xlabel('Time (min)');
ylabel('Temperature (deg C)');
title('Fan: Linear CL vs Node-RED Sim');
legend('Linear CL approx','Node-RED discrete sim','Setpoint','Location','best');

t_step_p = 0:1:t_end_p;
[yPumpCL, tPumpCL] = step((pump_sp - soil_initial) * Tpump_cl, t_step_p);
soil_linear = soil_initial + yPumpCL;

subplot(1,2,2);
plot(tPumpCL/3600, soil_linear, 'b', 'LineWidth',2); hold on;
plot(t_p/3600, soil, 'r--', 'LineWidth',1.5);
yline(pump_sp, 'k:');
grid on;
xlabel('Time (hours)');
ylabel('Soil Moisture (%)');
title('Pump: Linear CL vs Node-RED Sim');
legend('Linear CL approx','Node-RED discrete sim','Setpoint','Location','best');

sgtitle('Linear Model Compared with Exact Node-RED Discrete Logic', ...
        'FontWeight','bold');

fprintf('\nAll figures generated.\n\n');


%% ================================================================
% LOCAL FUNCTIONS
% MATLAB requires local functions at the end of a script.
% ================================================================

function metrics = calc_metrics_general(t, y, sp, band)
    if nargin < 4
        band = 0.02;
    end

    y0 = y(1);
    total = sp - y0;

    metrics.rise_time = NaN;
    metrics.settling_time = NaN;
    metrics.overshoot_pct = 0;
    metrics.sse = abs(mean(y(max(1,round(0.9*length(y))):end)) - sp);

    if abs(total) < 1e-9
        return;
    end

    yn = (y - y0) / total;

    % Rise time 10% to 90%
    idx10 = find(yn >= 0.10, 1, 'first');
    idx90 = find(yn >= 0.90, 1, 'first');
    if ~isempty(idx10) && ~isempty(idx90)
        metrics.rise_time = t(idx90) - t(idx10);
    end

    % Overshoot in normalized direction
    metrics.overshoot_pct = max(0, (max(yn) - 1) * 100);

    % Settling time within +/- band around setpoint
    tolerance = abs(total) * band;
    outside = find(abs(y - sp) > tolerance);
    if isempty(outside)
        metrics.settling_time = 0;
    else
        lastOutside = outside(end);
        if lastOutside < length(t)
            metrics.settling_time = t(lastOutside + 1);
        else
            metrics.settling_time = NaN;
        end
    end
end

function s = fmt_time(sec)
    if isnan(sec)
        s = 'N/A';
    elseif sec < 60
        s = sprintf('%.0f s', sec);
    elseif sec < 3600
        s = sprintf('%.1f min', sec/60);
    else
        s = sprintf('%.2f h', sec/3600);
    end
end

function y = safe_db(x)
    if isinf(x)
        y = Inf;
    elseif isnan(x)
        y = NaN;
    elseif x <= 0
        y = NaN;
    else
        y = 20*log10(x);
    end
end

function s = fmt_num(x)
    if isnan(x)
        s = 'NaN';
    elseif isinf(x)
        s = 'Inf';
    else
        s = sprintf('%.4g', x);
    end
end
