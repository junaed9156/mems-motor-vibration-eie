%% build_and_run_simulink.m
%  Builds a Simulink model of the 0.75 kW single-phase induction motor vibration
%  seen by an MPU-6050 (ESP32 board), runs 3 scenarios and exports
%  CSV files, HD figures and a picture of the model.
%
%  ALL RESULTS ARE SIMULATED. They are not measurements.
%
%  Scenarios (100 % load, 1400 rpm): normal, bearing outer-race damage 1.0 mm,
%  static eccentricity 0.10 mm.
%
%  Needs: MATLAB + Simulink + Signal Processing Toolbox (pwelch).
%  Run:   >> build_and_run_simulink

clear; clc; close all;
outDir = fullfile(fileparts(mfilename('fullpath')), 'simulink_results');
if ~exist(outDir, 'dir'), mkdir(outDir); end

%% ---------------- constants (same as the Python model) -------------------
G      = 9.80665;          % m/s^2
Fs     = 1000;             % sensor output rate (Hz)
Tsolv  = 1e-4;             % fixed solver step (s)
Tstop  = 10;               % seconds per run
rpm    = 1400;  fr = rpm/60;  fl = 50;
nb = 8; d = 7.94; D = 33.5;                       % bearing 6204
BPFO = nb/2*fr*(1 - d/D);
wn_res = 2*pi*160; zeta_res = 0.08;               % bearing resonance (in sensor band)
pw = Tsolv;                                       % one-step impulse (s)
wc = 2*pi*184;                                    % sensor DLPF (2nd-order Butterworth)

p.a_fr = 0.15; p.a_2fr = 0.05; p.a_2fl = 0.55*1.2; p.a_4fl = 0.12;   % 100 % load -> 1.2 x
p.noise_rms = 0.053;

scen(1) = struct('name','NORMAL',   'A_bpf',0,    'a_sb',0);
scen(2) = struct('name','BEARING_1p0mm','A_bpf',0.60*1.2,'a_sb',0);
scen(3) = struct('name','ECC_0p10mm',   'A_bpf',0,    'a_sb',0.28*1.0);

%% ---------------- build the model ----------------------------------------
mdl = 'motor_vibration_sim';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); open_system(mdl);
set_param(mdl, 'SolverType','Fixed-step', 'Solver','ode4', ...
    'FixedStep', num2str(Tsolv), 'StopTime', num2str(Tstop));

add = @(lib, name, pos, varargin) add_block(lib, [mdl '/' name], 'Position', pos, varargin{:});

% rotating / electrical vibration lines (m/s^2 peak)
y0 = 30; dy = 60;
srcs = { ...
  's_fr'  , 'p.a_fr'  , '2*pi*fr'            ; ...
  's_2fr' , 'p.a_2fr' , '2*pi*2*fr'          ; ...
  's_2fl' , 'p.a_2fl' , '2*pi*2*fl'          ; ...
  's_4fl' , 'p.a_4fl' , '2*pi*4*fl'          ; ...
  's_sbL' , 'a_sb'    , '2*pi*(2*fl-fr)'     ; ...
  's_sbH' , 'a_sb'    , '2*pi*(2*fl+fr)'     };
for k = 1:size(srcs,1)
    add('simulink/Sources/Sine Wave', srcs{k,1}, [30 y0+(k-1)*dy 80 y0+(k-1)*dy+40], ...
        'Amplitude', srcs{k,2}, 'Frequency', srcs{k,3}, 'Phase', num2str(0.7*k), 'SampleTime', num2str(Tsolv));
end
% bearing defect: impulse train at BPFO -> resonance
% impulse train at BPFO is pre-computed per scenario (workspace variable 'bearing_pulses'),
% because a Pulse Generator period must be an integer multiple of the solver step
add('simulink/Sources/From Workspace', 'pulse_BPFO', [30 y0+6*dy 80 y0+6*dy+40], ...
    'VariableName','bearing_pulses', 'Interpolate','off', 'SampleTime', num2str(Tsolv), ...
    'OutputAfterFinalValue','Holding final value');
add('simulink/Continuous/Transfer Fcn', 'bearing_resonance', [130 y0+6*dy 230 y0+6*dy+40], ...
    'Numerator','[wn_res^2]', 'Denominator','[1 2*zeta_res*wn_res wn_res^2]');

nIn = size(srcs,1) + 1;
add('simulink/Math Operations/Sum', 'sum_vib', [300 150 330 150+30*nIn/2], 'Inputs', repmat('+',1,nIn));
add('simulink/Continuous/Transfer Fcn', 'sensor_DLPF_184Hz', [380 190 500 230], ...
    'Numerator','[wc^2]', 'Denominator','[1 sqrt(2)*wc wc^2]');

add('simulink/Sources/Band-Limited White Noise', 'sensor_noise', [380 300 440 340], ...
    'Cov', 'p.noise_rms^2*Tsolv', 'Ts', num2str(Tsolv), 'seed','[23341]');
add('simulink/Sources/Constant', 'gravity_on_z', [380 360 440 390], 'Value','G');
add('simulink/Math Operations/Sum', 'sum_out', [560 220 590 290], 'Inputs','+++');
add('simulink/Discrete/Zero-Order Hold', 'sample_1kHz', [630 235 690 275], 'SampleTime', num2str(1/Fs));
add('simulink/Discontinuities/Quantizer', 'ADC_16bit_2g', [730 235 810 275], ...
    'QuantizationInterval','G/16384');
add('simulink/Sinks/To Workspace', 'acc_to_ws', [860 220 940 260], ...
    'VariableName','acc_z', 'SaveFormat','Array', 'SampleTime', num2str(1/Fs));
add('simulink/Sinks/Scope', 'scope', [860 290 900 330]);

for k = 1:size(srcs,1)
    add_line(mdl, [srcs{k,1} '/1'], ['sum_vib/' num2str(k)], 'autorouting','on');
end
add_line(mdl, 'pulse_BPFO/1', 'bearing_resonance/1', 'autorouting','on');
add_line(mdl, 'bearing_resonance/1', ['sum_vib/' num2str(nIn)], 'autorouting','on');
add_line(mdl, 'sum_vib/1', 'sensor_DLPF_184Hz/1', 'autorouting','on');
add_line(mdl, 'sensor_DLPF_184Hz/1', 'sum_out/1', 'autorouting','on');
add_line(mdl, 'sensor_noise/1', 'sum_out/2', 'autorouting','on');
add_line(mdl, 'gravity_on_z/1', 'sum_out/3', 'autorouting','on');
add_line(mdl, 'sum_out/1', 'sample_1kHz/1', 'autorouting','on');
add_line(mdl, 'sample_1kHz/1', 'ADC_16bit_2g/1', 'autorouting','on');
add_line(mdl, 'ADC_16bit_2g/1', 'acc_to_ws/1', 'autorouting','on');
add_line(mdl, 'ADC_16bit_2g/1', 'scope/1', 'autorouting','on');

save_system(mdl, fullfile(outDir, [mdl '.slx']));
print(['-s' mdl], '-dpng', '-r300', fullfile(outDir, 'simulink_model_diagram.png'));

%% ---------------- run scenarios ------------------------------------------
colors = [0.12 0.47 0.71; 0.84 0.15 0.16; 0.17 0.63 0.17];
figure('Color','w','Position',[100 100 1300 950]); try, theme(gcf,'light'); catch, end
specs = cell(1,3);
for s = 1:numel(scen)
    A_bpf = scen(s).A_bpf; a_sb = scen(s).a_sb;                     %#ok<NASGU>
    assignin('base','A_bpf',A_bpf);  assignin('base','a_sb',a_sb);
    assignin('base','p',p); assignin('base','fr',fr); assignin('base','fl',fl);
    assignin('base','BPFO',BPFO); assignin('base','pw',pw);
    assignin('base','wn_res',wn_res); assignin('base','zeta_res',zeta_res);
    assignin('base','wc',wc); assignin('base','G',G); assignin('base','Tsolv',Tsolv);
    % impulse train at BPFO with ~1 % random slip (as in the Python model)
    tt = (0:Tsolv:Tstop)';  pls = zeros(size(tt));
    if A_bpf > 0
        rng(7); T0 = 1/BPFO; tk = rand*T0;
        while tk < Tstop
            pls(round(tk/Tsolv)+1) = A_bpf/(pw*wn_res);
            tk = tk + T0*(1 + 0.01*randn);
        end
    end
    assignin('base','bearing_pulses', timeseries(pls, tt));
    so = sim(mdl);
    az = so.get('acc_z'); az = az(:);                                       % m/s^2, quantised, 1 kHz
    t  = (0:numel(az)-1)'/Fs;
    raw = round(az/G*16384);
    T = table(round(t*1e6), raw, az, 'VariableNames', {'t_us','az_raw','az_mps2'});
    writetable(T, fullfile(outDir, ['SIMULINK_' scen(s).name '_SIM.csv']));

    [P, f] = pwelch(az - mean(az), hann(2048), 1024, 2048, Fs);
    specs{s} = sqrt(P);
    subplot(3,1,s);
    semilogy(f, sqrt(P), 'Color', colors(s,:), 'LineWidth', 1.4); hold on; grid on;
    xline(fr, '--k', 'f_r', 'FontSize', 12);
    xline(2*fl, '--', '2 f_{line}', 'Color', [0.4 0.4 0.4], 'FontSize', 12);
    if s == 2, xline(BPFO,'--r','BPFO','FontSize',12); xline(2*BPFO,'--r','2 BPFO','FontSize',12); end
    if s == 3, xline(2*fl-fr,'--g','2f_{line} - f_r','FontSize',12); xline(2*fl+fr,'--g','2f_{line} + f_r','FontSize',12); end
    xlim([0 250]); ylim([1e-4 2]);
    ylabel('ASD (m/s^2/\surd Hz)', 'FontSize', 14);
    title([strrep(scen(s).name,'_',' ') '  (Simulink, SIMULATED)'], 'FontSize', 15);
    set(gca, 'FontSize', 13);
end
xlabel('Frequency (Hz)', 'FontSize', 14);
exportgraphics(gcf, fullfile(outDir, 'simulink_spectra.png'), 'Resolution', 300);

%% ---------------- 3-D picture: spectra of the three scenarios -------------
figure('Color','w','Position',[100 100 1200 800]); try, theme(gcf,'light'); catch, end
for s = 1:3
    m = f <= 200;
    plot3(f(m), s*ones(sum(m),1), specs{s}(m), 'Color', colors(s,:), 'LineWidth', 2); hold on;
end
grid on; view(-62, 28);
xlabel('Frequency (Hz)', 'FontSize', 14); zlabel('ASD (m/s^2/\surd Hz)', 'FontSize', 14);
yticks(1:3); yticklabels({'Normal','Bearing 1.0 mm','Eccentricity 0.10 mm'});
set(gca, 'FontSize', 13); zlim([0 0.7]);
title('3-D spectra from the Simulink model (SIMULATED)', 'FontSize', 15);
exportgraphics(gcf, fullfile(outDir, 'simulink_3d_spectra.png'), 'Resolution', 300);

disp(['Done. Results in: ' outDir]);
