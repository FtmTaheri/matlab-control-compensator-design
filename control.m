% Classical compensator design with negative unity feedback.
clear;
close all;
clc;

s = tf('s');
baselineColor = [0.27 0.39 0.55];
compensatedColor = [0.02 0.47 0.41];
targetColor = [0.73 0.24 0.15];

%% Case 1. Root locus and step responses
plant1 = 10 / (s * (s + 2));
controller1 = 0.192 * s + 1.6;
loop1 = controller1 * plant1;
baselineClosed1 = feedback(plant1, 1);
compensatedClosed1 = feedback(loop1, 1);
desiredPoles = [-2 + 2i * sqrt(3); -2 - 2i * sqrt(3)];
achievedPoles = pole(compensatedClosed1);

gains = [0 logspace(-4, 2, 1000)];
baselineRoots = rlocus(plant1, gains);
compensatedRoots = rlocus(loop1, gains);

figure('Name', 'Case 1 - Root loci', 'Color', 'w');
subplot(1, 2, 1);
plot(real(baselineRoots.'), imag(baselineRoots.'), ...
    'Color', baselineColor, 'LineWidth', 1.5);
hold on;
target = plot(real(desiredPoles), imag(desiredPoles), 'x', ...
    'Color', targetColor, 'MarkerSize', 10, 'LineWidth', 1.8);
title('Proportional gain only');
xlabel('Real part (1/s)');
ylabel('Imaginary part (1/s)');
xlim([-10 1]);
ylim([-8 8]);
grid on;
legend(target, 'Target poles', 'Location', 'best');

subplot(1, 2, 2);
plot(real(compensatedRoots.'), imag(compensatedRoots.'), ...
    'Color', compensatedColor, 'LineWidth', 1.5);
hold on;
target = plot(real(desiredPoles), imag(desiredPoles), 'x', ...
    'Color', targetColor, 'MarkerSize', 10, 'LineWidth', 1.8);
achieved = plot(real(achievedPoles), imag(achievedPoles), 'o', ...
    'Color', compensatedColor, 'MarkerSize', 12, 'LineWidth', 1.4);
title('With ideal PD controller');
xlabel('Real part (1/s)');
ylabel('Imaginary part (1/s)');
xlim([-10 1]);
ylim([-8 8]);
grid on;
legend([target achieved], {'Target poles', 'Achieved poles'}, 'Location', 'best');

stepTime = (0:0.01:6)';
openStep = step(plant1, stepTime);
baselineStep = step(baselineClosed1, stepTime);
compensatedStep = step(compensatedClosed1, stepTime);

figure('Name', 'Case 1 - Step responses', 'Color', 'w');
subplot(1, 2, 1);
plot(stepTime, openStep, 'Color', baselineColor, 'LineWidth', 1.6);
title('Open loop - plant only');
xlabel('Time (s)');
ylabel('Output');
grid on;

subplot(1, 2, 2);
plot(stepTime, baselineStep, '--', 'Color', baselineColor, 'LineWidth', 1.6);
hold on;
plot(stepTime, compensatedStep, 'Color', compensatedColor, 'LineWidth', 1.6);
title('Closed loop - unity feedback');
xlabel('Time (s)');
ylabel('Output');
grid on;
legend('Proportional baseline, K = 1', 'Ideal PD', 'Location', 'best');

%% Case 2. Bode margins and ramp tracking error
plant2 = 1 / (s * (0.1 * s + 1) * (s + 1));
baselineLoop2 = 4 * plant2;
controller2 = (17.3 * s + 32.9) / (s + 8.3);
loop2 = controller2 * plant2;
closed2 = feedback(loop2, 1);

[baselineGainMargin, baselinePhaseMargin] = margin(baselineLoop2);
[gainMargin, phaseMargin] = margin(loop2);
frequency = logspace(-1, 2, 1000);
[baselineMagnitude, baselinePhase] = bode(baselineLoop2, frequency);
[magnitude, phase] = bode(loop2, frequency);

figure('Name', 'Case 2 - Bode comparison', 'Color', 'w');
subplot(2, 1, 1);
semilogx(frequency, 20 * log10(squeeze(baselineMagnitude)), '--', ...
    'Color', baselineColor, 'LineWidth', 1.6);
hold on;
semilogx(frequency, 20 * log10(squeeze(magnitude)), ...
    'Color', compensatedColor, 'LineWidth', 1.6);
title('Loop transfer functions');
ylabel('Magnitude (dB)');
legend('Proportional baseline, K = 4', 'Phase-lead compensation', 'Location', 'best');
grid on;

subplot(2, 1, 2);
semilogx(frequency, squeeze(baselinePhase), '--', ...
    'Color', baselineColor, 'LineWidth', 1.6);
hold on;
semilogx(frequency, squeeze(phase), 'Color', compensatedColor, 'LineWidth', 1.6);
xlabel('Frequency (rad/s)');
ylabel('Phase (deg)');
grid on;

rampTime = (0:0.01:20)';
rampInput = rampTime;
output = lsim(closed2, rampInput, rampTime);
trackingError = rampInput - output;
% The plant satisfies lim(s * G2(s), s -> 0) = 1.
velocityConstant = dcgain(controller2);
expectedError = 1 / velocityConstant;

figure('Name', 'Case 2 - Unit-ramp tracking error', 'Color', 'w');
plot(rampTime, trackingError, 'Color', compensatedColor, 'LineWidth', 1.6);
hold on;
plot([rampTime(1) rampTime(end)], [expectedError expectedError], '--', ...
    'Color', targetColor, 'LineWidth', 1.3);
title('Unit-ramp tracking error');
xlabel('Time (s)');
ylabel('Error r(t) - y(t)');
legend('Simulated error', 'Analytical steady-state limit', 'Location', 'best');
grid on;

fprintf('Case 1 target poles:\n');
disp(desiredPoles);
fprintf('Case 1 achieved poles:\n');
disp(achievedPoles);
fprintf('Case 2 margins: phase %.2f -> %.2f deg, gain %.2f -> %.2f dB\n', ...
    baselinePhaseMargin, phaseMargin, 20 * log10(baselineGainMargin), 20 * log10(gainMargin));
fprintf('Case 2 velocity constant: %.4f 1/s\n', velocityConstant);
fprintf('Case 2 unit-ramp error: analytical %.4f, simulated at 20 s %.4f\n', ...
    expectedError, trackingError(end));
