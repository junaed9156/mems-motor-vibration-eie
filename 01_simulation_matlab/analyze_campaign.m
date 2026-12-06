%% analyze_campaign.m
%  Reads the 54 CSV runs (SIMULATED now, REAL later: same column names) and does
%  the daily checks of the measurement plan, spectra, a spectrogram and a 3-D
%  waterfall.  Set dataDir to the folder with the CSV files.
%
%  Run:  >> analyze_campaign

clear; clc; close all;
here    = fileparts(mfilename('fullpath'));
dataDir = fullfile(here, '..', 'data');          % <- change if needed
outDir  = fullfile(here, 'matlab_results');
if ~exist(outDir,'dir'), mkdir(outDir); end
G = 9.80665;

meta = readtable(fullfile(dataDir, 'run_metadata_SIM.csv'));

%% ---------- daily checks (plan, Section 9) ---------------------------------
n = height(meta);
chk = table(strings(n,1), zeros(n,1), zeros(n,1), zeros(n,1), false(n,1), zeros(n,1), ...
    'VariableNames', {'run_id','fs_Hz','max_gap_ms','gravity_mps2','steps16bit','clipped'});
for i = 1:n
    T  = readtable(fullfile(dataDir, meta.file{i}));
    dt = diff(T.t_us);
    gmag = mean(sqrt(T.ax_mps2.^2 + T.ay_mps2.^2 + T.az_mps2.^2));
    chk.run_id(i)       = string(meta.run_id{i});
    chk.fs_Hz(i)        = 1e6/mean(dt);
    chk.max_gap_ms(i)   = max(dt)/1e3;
    chk.gravity_mps2(i) = gmag;
    chk.steps16bit(i)   = all(abs(T.ax_mps2*16384/G - T.ax_raw) < 0.01);
    chk.clipped(i)      = sum(abs([T.ax_raw; T.ay_raw; T.az_raw]) >= 32767);
end
writetable(chk, fullfile(outDir, 'daily_checks_matlab.csv'));
disp(head(chk, 5));

%% ---------- spectra of one run per condition (100 % load, repeat 1) ---------
conds  = {'NOR_A','BRG2','ECC2'};
titles = {'Normal','Bearing damage 1.0 mm (outer race)','Static eccentricity 0.10 mm'};
col    = [0.12 0.47 0.71; 0.84 0.15 0.16; 0.17 0.63 0.17];
figure('Color','w','Position',[100 100 1300 950]);
for k = 1:3
    r = meta(strcmp(meta.condition, conds{k}) & meta.load_pct==100 & meta.repeat==1, :);
    T = readtable(fullfile(dataDir, r.file{1}));
    x = T.ay_mps2 - mean(T.ay_mps2);
    [P,f] = pwelch(x, hann(2048), 1024, 2048, 1000);
    subplot(3,1,k); semilogy(f, sqrt(P), 'Color', col(k,:), 'LineWidth', 1.4); grid on; hold on;
    xline(r.f_r_Hz, '--k', 'f_r', 'FontSize', 12);
    xline(2*r.f_line_Hz, '--', '2 f_{line}', 'Color', [0.4 0.4 0.4], 'FontSize', 12);
    if k==2, xline(r.BPFO_Hz,'--r','BPFO','FontSize',12); xline(2*r.BPFO_Hz,'--r','2 BPFO','FontSize',12); end
    if k==3, xline(2*r.f_line_Hz-r.f_r_Hz,'--g','2f_{line} - f_r','FontSize',12); ...
             xline(2*r.f_line_Hz+r.f_r_Hz,'--g','2f_{line} + f_r','FontSize',12); end
    xlim([0 250]); ylim([1e-4 2]); ylabel('ASD (m/s^2/\surd Hz)','FontSize',14);
    title([titles{k} '  (SIMULATED)'], 'FontSize', 15); set(gca,'FontSize',13);
end
xlabel('Frequency (Hz)','FontSize',14);
exportgraphics(gcf, fullfile(outDir,'matlab_spectra.png'), 'Resolution', 300);

%% ---------- spectrogram (bearing run) --------------------------------------
r = meta(strcmp(meta.condition,'BRG2') & meta.load_pct==100 & meta.repeat==1, :);
T = readtable(fullfile(dataDir, r.file{1}));
figure('Color','w','Position',[100 100 1200 650]);
spectrogram(T.ay_mps2 - mean(T.ay_mps2), hann(512), 384, 1024, 1000, 'yaxis');
ylim([0 0.25]); set(gca,'FontSize',13); title('Spectrogram, bearing damage 1.0 mm (SIMULATED)','FontSize',15);
exportgraphics(gcf, fullfile(outDir,'matlab_spectrogram.png'), 'Resolution', 300);

%% ---------- 3-D waterfall over load for eccentricity -----------------------
figure('Color','w','Position',[100 100 1200 800]);
loads = [0 50 100];
for k = 1:3
    r = meta(strcmp(meta.condition,'ECC2') & meta.load_pct==loads(k) & meta.repeat==1, :);
    T = readtable(fullfile(dataDir, r.file{1}));
    [P,f] = pwelch(T.ay_mps2 - mean(T.ay_mps2), hann(2048), 1024, 2048, 1000);
    m = f>=60 & f<=140;
    plot3(f(m), loads(k)*ones(sum(m),1), sqrt(P(m)), 'LineWidth', 2); hold on;
end
grid on; view(-60,26);
xlabel('Frequency (Hz)','FontSize',14); ylabel('Load (%)','FontSize',14); zlabel('ASD (m/s^2/\surd Hz)','FontSize',14);
set(gca,'FontSize',13); title('Static eccentricity 0.10 mm: sidebands vs load (SIMULATED)','FontSize',15);
exportgraphics(gcf, fullfile(outDir,'matlab_3d_ecc_vs_load.png'), 'Resolution', 300);
disp(['Done. Results in: ' outDir]);
