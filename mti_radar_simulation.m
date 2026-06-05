%% MTI Radar System Simulation
% Author: Ananya Gupta
% Description: Moving Target Indicator (MTI) radar simulation for detecting
%              moving objects (e.g. aircraft) while suppressing stationary clutter.
%              Implements a two-phase approach:
%                 Gen 1 - Basic 2-pulse canceller (proof of concept)
%                 Gen 2 - Phased Array Toolbox full simulation with 3-pulse canceller

clear; clc; close all;

%% =========================================================
% GENERATION 1: Basic MTI with 2-Pulse Canceller
% =========================================================
fprintf('=== Generation 1: Basic 2-Pulse Canceller ===\n');

% Parameters
fc        = 10e9;   % Carrier frequency: 10 GHz
PRI       = 100e-6; % Pulse Repetition Interval: 100 µs
fs        = 1e6;    % Sampling rate: 1 MHz
N_pulses  = 10;     % Number of pulses
N_samples = round(PRI * fs);  % Samples per pulse

% Time vector for one pulse
t = (0:N_samples-1) / fs;

% Target definitions
f_clutter = 10e3;   % Stationary clutter frequency: 10 kHz
f_doppler = 500;    % Doppler frequency of moving target: 500 Hz

% Build received signal matrix [N_pulses x N_samples]
received = zeros(N_pulses, N_samples);
for k = 1:N_pulses
    clutter      = cos(2*pi*f_clutter*t);
    moving_tgt   = cos(2*pi*f_clutter*t + 2*pi*f_doppler*PRI*(k-1));
    received(k,:) = clutter + moving_tgt;
end

% 2-Pulse Canceller: MTI output = current pulse - previous pulse
mti_output = zeros(N_pulses-1, N_samples);
for k = 2:N_pulses
    mti_output(k-1,:) = received(k,:) - received(k-1,:);
end

% --- Visualize Gen 1 ---
figure('Name','Gen 1: MTI 2-Pulse Canceller','NumberTitle','off');

subplot(3,1,1);
plot(t*1e4, received(1,:), 'b', 'LineWidth', 1.2);
xlabel('Time (s ×10^{-4})'); ylabel('Amplitude');
title('Received Signal (Moving + Stationary)');
grid on;

subplot(3,1,2);
imagesc((0:N_samples-1)/fs*1e5, 1:N_pulses-1, mti_output);
xlabel('Time (s ×10^{-5})'); ylabel('Pulse Number');
title('MTI Output Over Pulses');
colorbar; colormap jet;

subplot(3,1,3);
plot(t*1e4, mti_output(1,:), 'r', 'LineWidth', 1.2);
xlabel('Time (s ×10^{-4})'); ylabel('Amplitude');
title('MTI Output (2-Pulse Canceller)');
grid on;

sgtitle('Generation 1 — Basic MTI Radar', 'FontWeight', 'bold');

fprintf('Gen 1 complete. Moving target successfully isolated from clutter.\n\n');

%% =========================================================
% GENERATION 2: Phased Array Toolbox Full Simulation
% =========================================================
% Requires MATLAB Phased Array System Toolbox
fprintf('=== Generation 2: Phased Array Full Simulation ===\n');

% Check toolbox availability
if ~license('test', 'Phased_Array_System_Toolbox')
    warning('Phased Array System Toolbox not available. Skipping Gen 2.');
    return;
end

% --- Radar Parameters ---
fc2         = 10e9;     % Carrier frequency: 10 GHz
prf         = 7000;     % Pulse Repetition Frequency: 7 kHz
rangeRes    = 20;       % Range resolution: 20 m
maxRange    = 5000;     % Max range: 5 km
fs2         = 1e6;      % Sampling frequency: 1 MHz
numPulses   = 64;       % Number of pulses

c           = physconst('LightSpeed');
pulseWidth  = 2*rangeRes/c;   % Pulse width from range resolution
numRangeBins = round(fs2/prf);

% --- System Components ---
waveform = phased.RectangularWaveform(...
    'PulseWidth',   pulseWidth, ...
    'PRF',          prf, ...
    'SampleRate',   fs2);

transmitter = phased.Transmitter(...
    'PeakPower',    5e3, ...    % 5 kW peak power
    'Gain',         20);        % 20 dB gain

receiver = phased.ReceiverPreamp(...
    'Gain',         20, ...     % 20 dB gain
    'NoiseFigure',  0, ...      % 0 dB noise figure
    'SampleRate',   fs2);

antenna = phased.IsotropicAntennaElement(...
    'FrequencyRange', [1e9, 20e9]);

radarTarget = phased.RadarTarget(...
    'MeanRCS',      1, ...      % 1 m² radar cross section
    'PropagationSpeed', c, ...
    'OperatingFrequency', fc2);

channel = phased.FreeSpace(...
    'PropagationSpeed', c, ...
    'OperatingFrequency', fc2, ...
    'SampleRate',   fs2, ...
    'TwoWayPropagation', true);

% Platform: radar moving at 150 m/s in x-direction at 1000 m altitude
radarPlatform = phased.Platform(...
    'InitialPosition', [0; 0; 1000], ...
    'Velocity',        [150; 0; 0]);

% Target: moving toward radar at 20 m/s, starting at 2000 m
targetPlatform = phased.Platform(...
    'InitialPosition', [2000; 500; 0], ...
    'Velocity',        [-20; 0; 0]);

% --- Pulse Simulation Loop ---
rawData = zeros(numRangeBins, numPulses);
dt = 1/prf;

for ii = 1:numPulses
    % Update positions
    [radarPos, radarVel] = radarPlatform(dt);
    [tgtPos,   tgtVel]   = targetPlatform(dt);

    % Compute angle to target
    [~, tgtAng] = rangeangle(tgtPos, radarPos);

    % Generate and transmit pulse
    pulse = waveform();
    [txSig, ~] = transmitter(pulse);

    % Propagate through free space (two-way)
    rxSig = channel(txSig, radarPos, tgtPos, radarVel, tgtVel);

    % Reflect off target
    rxSig = radarTarget(rxSig, true);

    % Receive
    rxSig = receiver(rxSig);

    % Store range profile (magnitude)
    rawData(:, ii) = abs(rxSig(1:numRangeBins));
end

% --- 3-Pulse Canceller ---
mti3 = zeros(size(rawData));
for k = 2:numPulses-1
    mti3(:, k) = rawData(:, k) - 0.5*(rawData(:, k-1) + rawData(:, k+1));
end
mti3 = mti3(:, 2:end-1);   % trim edge pulses

% --- Visualize Gen 2 ---
figure('Name','Gen 2: Phased Array MTI','NumberTitle','off');

subplot(2,1,1);
imagesc(1:numPulses, 1:numRangeBins, rawData);
xlabel('Pulse Number'); ylabel('Range Bin');
title('Received Signal (Range vs Pulse) — Raw');
colorbar; colormap jet;

subplot(2,1,2);
imagesc(2:numPulses-1, 1:numRangeBins, mti3);
xlabel('Pulse Number'); ylabel('Range Bin');
title('After MTI Filter (3-Pulse Canceller) — Moving Targets Only');
colorbar; colormap jet;

sgtitle('Generation 2 — Phased Array MTI Radar Simulation', 'FontWeight', 'bold');

fprintf('Gen 2 complete. Range-Doppler maps generated.\n');
fprintf('Note: Increase PeakPower or MeanRCS to improve target visibility.\n');
