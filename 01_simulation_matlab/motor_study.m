function motor_study(doFigures, doSimulink)
%MOTOR_STUDY  Simulation study of the 0.75 kW single-phase induction motor with the
%  ESP32 + MPU-6050 sensor board (BOM / Gerber / CPL supplied by the user).
%
%  ALL RESULTS ARE SIMULATED. Amplitudes and mount stiffness are assumptions listed in
%  study_results/parameters.csv. Replace them with measured values when available.
%
%  Mathematical model (vertical axis, one degree of freedom per axis)
%     m x'' + c x' + k x = F(t),   x(0) = x'(0) = 0,   base fixed (x_base = 0)
%     wn = sqrt(k/m),  zeta = c / (2 sqrt(k m)),  F_T = k x + c x'  (force into the base)
%     a_body = x'' = (F - c x' - k x)/m        (what the sensor board sees)
%     F(t) = F_unbalance + F_electromagnetic + F_fault
%        F_unbalance   = m_rot * G * w_r * sin(w_r t)            (ISO 1940 grade G)
%        F_electromag  = F_2fl sin(2 w_l t) + F_4fl sin(4 w_l t)  (single-phase pulsating field)
%        F_fault, bearing (outer race) : impulses at BPFO, impulse J (N s) per roll-over
%        F_fault, static eccentricity  : sidebands at 2 f_line +/- f_r, amplitude ~ e/g
%     Sensor chain: board mount SDOF -> MPU-6050 DLPF (184 Hz) -> 1 kHz -> noise -> 16-bit
%
%  Needs base MATLAB only (Simulink only for the optional verification model).
%  Run:  >> motor_study            (everything, figures + Simulink check)
%        >> motor_study(false,false)   (numbers only, no figures, no Simulink)

if nargin < 1, doFigures = true; end
if nargin < 2, doSimulink = true; end
t0 = tic;
here = fileparts(mfilename('fullpath'));
OUT  = fullfile(here, 'study_results');
if ~exist(OUT, 'dir'), mkdir(OUT); end
P = parameters();
write_parameters(OUT, P);
isOct = exist('OCTAVE_VERSION', 'builtin') ~= 0;
fprintf('Motor study started (figures=%d, simulink=%d)\n', doFigures, doSimulink);

%% ---------------- 1. model verification ------------------------------------------
V = verification(P, OUT, doSimulink && ~isOct);
%% ---------------- 2. frequency response ------------------------------------------
FR = frequency_response(P, OUT);
%% ---------------- 3. parameter sweeps --------------------------------------------
SW = parameter_sweeps(P, OUT);
%% ---------------- 4. operating conditions + run-up -------------------------------
OC = operating_conditions(P, OUT);
RU = run_up(P, OUT);
%% ---------------- 5. error + sensitivity analysis -------------------------------
ER = error_analysis(P, OUT, V);
SE = sensitivity_analysis(P, OUT);
%% ---------------- 6. baseline vs proposed fault detection -----------------------
DT = detection_study(P, OUT);
%% ---------------- 7. 54-run dataset ----------------------------------------------
DS = generate_dataset(P, OUT);
%% ---------------- 8. figures -----------------------------------------------------
if doFigures
    make_figures(P, OUT, V, FR, SW, OC, RU, ER, SE, DT, DS);
end
fprintf('Done in %.1f s. Results: %s\n', toc(t0), OUT);
end

%% =====================================================================================
%  PARAMETERS
%% =====================================================================================
function P = parameters()
P.G      = 9.80665;
P.m      = 11.0;            % motor mass (kg), assumption for IEC frame 80
P.m_rot  = 3.5;             % rotor mass (kg), assumption
P.Gisoo  = 0.0063;          % balance grade G6.3 (m/s)
P.fline  = 50;
P.rpm_load = [1470 1435 1400];   % 0 / 50 / 100 % load
P.loads  = [0 50 100];
P.F2fl   = 6.0;             % N, electromagnetic force at 2 f_line (scaled 0.8+0.4*load)
P.F4fl   = 1.3;             % N at 4 f_line
P.bear   = struct('nb',8,'d',7.94,'D',33.5);          % 6204
P.J      = [0.004 0.010];   % N s, impulse per roll-over: 0.5 mm / 1.0 mm outer race defect
P.ecc_N_per_pct = 0.10;     % N of sideband force per % eccentricity
P.air_gap_mm = 0.30;
P.ecc_offsets_mm = [0.05 0.10];
P.axis_w  = [0.35 1.0 0.8]; % force share on x (axial), y (radial horiz.), z (radial vert.)
P.axis_fn = [0.70 0.85 1.0];% natural frequency factor per axis
% mounts
P.mount(1) = struct('name','Bolted (baseline)',   'fn',150, 'zeta',0.05);
P.mount(2) = struct('name','Isolator (proposed)', 'fn',10,  'zeta',0.15);
% sensor board (from Gerber / BOM / CPL analysis)
P.board_mass_kg = 0.0114;   % estimate, weigh the real board
P.mpu_offset_m  = 0.01398;  % MPU-6050 distance from board centre (CPL)
P.board_fn = 1500; P.board_zeta = 0.02;   % board-on-M3-mount mode, assumption
P.noise_rms = 0.053;        % m/s^2 (400 ug/sqrt(Hz) over 184 Hz)
P.dlpf_hz = 184;  P.fs_sim = 10000;  P.fs_out = 1000;
P.lsb = P.G/16384;
end

function [k, c] = kc(P, mount, m)
if nargin < 3, m = P.m; end
k = m*(2*pi*mount.fn)^2;
c = 2*mount.zeta*sqrt(k*m);
end

function write_parameters(OUT, P)
rows = {
 'motor mass m', P.m, 'kg', 'assumption (IEC 80, 0.75 kW)';
 'rotor mass', P.m_rot, 'kg', 'assumption';
 'balance grade G', P.Gisoo*1000, 'mm/s', 'G6.3 (ISO 1940)';
 'line frequency', P.fline, 'Hz', 'plan';
 'rpm at 0/50/100 % load', P.rpm_load(1), 'rpm', '1470 / 1435 / 1400 (plan)';
 'F at 2 f_line', P.F2fl, 'N', 'assumption, scaled 0.8+0.4*load';
 'F at 4 f_line', P.F4fl, 'N', 'assumption';
 'bearing impulse J (0.5 mm)', P.J(1), 'N s', 'assumption';
 'bearing impulse J (1.0 mm)', P.J(2), 'N s', 'assumption';
 'eccentricity force', P.ecc_N_per_pct, 'N per %', 'assumption';
 'air gap', P.air_gap_mm, 'mm', 'plan, typical';
 'bolted mount fn', P.mount(1).fn, 'Hz', 'assumption (base + soft-foot compliance)';
 'bolted mount zeta', P.mount(1).zeta, '-', 'assumption';
 'isolator fn', P.mount(2).fn, 'Hz', 'design choice (< f_r/sqrt2)';
 'isolator zeta', P.mount(2).zeta, '-', 'rubber-like damping, assumption';
 'board mass', P.board_mass_kg*1000, 'g', 'estimate from Gerber area + typical parts';
 'MPU-6050 offset from board centre', P.mpu_offset_m*1000, 'mm', 'CPL file';
 'board mount mode fn', P.board_fn, 'Hz', 'assumption';
 'sensor noise', P.noise_rms, 'm/s^2 rms', 'datasheet 400 ug/rtHz over 184 Hz';
 'sensor range / resolution', 2, 'g', '16384 LSB/g';
 'DLPF', P.dlpf_hz, 'Hz', 'DLPF_CFG = 1';
 'output rate', P.fs_out, 'Hz', 'SMPLRT_DIV = 0'};
fid = fopen(fullfile(OUT, 'parameters.csv'), 'w');
fprintf(fid, 'parameter,value,unit,basis\n');
for i = 1:size(rows,1)
    fprintf(fid, '"%s",%g,"%s","%s"\n', rows{i,1}, rows{i,2}, rows{i,3}, rows{i,4});
end
fclose(fid);
end

%% =====================================================================================
%  CORE NUMERICS
%% =====================================================================================
function [b, a] = sdof_tf(m, k, c, fs, out)
% exact (zero-order-hold) discretisation of m x'' + c x' + k x = F
% out = 'acc' (x''), 'ft' (k x + c x'), 'x' (displacement)
dt = 1/fs;
A  = [0 1; -k/m -c/m];  B = [0; 1/m];
Ad = expm(A*dt);
Bd = A \ ((Ad - eye(2)) * B);
switch out
    case 'acc', C = [-k/m, -c/m]; D = 1/m;
    case 'ft',  C = [k, c];       D = 0;
    otherwise,  C = [1 0];        D = 0;
end
den1 = -(Ad(1,1)+Ad(2,2));  den0 = Ad(1,1)*Ad(2,2) - Ad(1,2)*Ad(2,1);
n1 = C(1)*Bd(1) + C(2)*Bd(2);
n0 = -C(1)*Ad(2,2)*Bd(1) + C(1)*Ad(1,2)*Bd(2) + C(2)*Ad(2,1)*Bd(1) - C(2)*Ad(1,1)*Bd(2);
b = [D, n1 + D*den1, n0 + D*den0];
a = [1, den1, den0];
end

function [b, a] = tustin2(num, den, fs)
% bilinear transform of a 2nd-order analogue filter num(s)/den(s), s = c (1-z^-1)/(1+z^-1)
c = 2*fs;
num = [zeros(1,3-numel(num)) num];  den = [zeros(1,3-numel(den)) den];
B0 = num(1)*c^2 + num(2)*c + num(3);  B1 = 2*(num(3) - num(1)*c^2);  B2 = num(1)*c^2 - num(2)*c + num(3);
A0 = den(1)*c^2 + den(2)*c + den(3);  A1 = 2*(den(3) - den(1)*c^2);  A2 = den(1)*c^2 - den(2)*c + den(3);
b = [B0 B1 B2]/A0;  a = [1 A1/A0 A2/A0];
end

function y = sensor_chain(a_body, P, seed)
% board mount mode -> DLPF -> 1 kHz -> noise -> 16-bit  (a_body sampled at fs_sim)
wb = 2*pi*P.board_fn;  zb = P.board_zeta;
[b1, a1] = tustin2([2*zb*wb wb^2], [1 2*zb*wb wb^2], P.fs_sim);   % absolute-acceleration transmissibility
wc = 2*pi*P.dlpf_hz;
[b2, a2] = tustin2([wc^2], [1 sqrt(2)*wc wc^2], P.fs_sim);
x = filter(b2, a2, filter(b1, a1, a_body));
step = P.fs_sim / P.fs_out;
x = x(1:step:end);
rng(seed);
x = x + P.noise_rms*randn(size(x));
y = round(x / P.lsb) * P.lsb;
y = max(min(y, 2*P.G), -2*P.G);
end

function [t, F, info] = force_signal(P, scen, load, dur, seed, wprofile)
% excitation force on the motor (vertical axis weight 1)
% scen: struct(type,'normal'|'bearing'|'ecc', size index or offset)
fs = P.fs_sim;  n = round(dur*fs);  t = (0:n-1)'/fs;
rng(seed);
lf  = load/100;
rpm = interp1(P.loads, P.rpm_load, load) + 2*randn;
fl  = P.fline + 0.03*randn;
if nargin >= 6 && ~isempty(wprofile)      % run-up: speed profile 0..1 times final
    sp = wprofile(t);
else
    sp = ones(n,1);
end
fr  = rpm/60;  wr = 2*pi*fr;
ph  = 2*pi*rand(6,1);
phase_r = 2*pi*cumsum(fr*sp)/fs;
Fu  = P.m_rot*P.Gisoo*wr*sp .* sin(phase_r + ph(1));
Fe  = P.F2fl*(0.8+0.4*lf)*sin(2*pi*2*fl*t + ph(2)) + P.F4fl*sin(2*pi*4*fl*t + ph(3));
F   = Fu + Fe;
bf  = bearing_freqs(P.bear, fr);
info = struct('rpm',rpm,'fr',fr,'fline',fl,'BPFO',bf.BPFO,'BPFI',bf.BPFI,'BSF',bf.BSF,'FTF',bf.FTF);
switch scen.type
    case 'bearing'
        J = P.J(scen.idx) * (0.8+0.4*lf);
        imp = zeros(n,1);  T0 = 1/bf.BPFO;  tk = rand*T0;
        while tk < dur
            i = round(tk*fs) + 1;
            if i <= n, imp(i) = imp(i) + J*fs; end      % one-sample impulse of area J
            tk = tk + T0*(1 + 0.01*randn);
        end
        F = F + imp;
    case 'ecc'
        pct = scen.offset_mm / P.air_gap_mm * 100;
        s   = P.ecc_N_per_pct*pct*(0.7+0.3*lf);
        F = F + s*sin(2*pi*(2*fl+fr)*t + ph(4)) + s*sin(2*pi*(2*fl-fr)*t + ph(5)) ...
              + 0.25*s*sin(phase_r + ph(6)) + 0.4*s*sin(2*pi*2*fl*t + ph(2) + 0.7);
end
end

function bf = bearing_freqs(b, fr)
r = b.d/b.D;
bf.BPFO = b.nb/2*fr*(1-r);  bf.BPFI = b.nb/2*fr*(1+r);
bf.BSF  = b.D/(2*b.d)*fr*(1-r^2);  bf.FTF = fr/2*(1-r);
end

function s = scen_list()
s = {struct('type','normal','name','NORMAL'), ...
     struct('type','bearing','idx',1,'name','BRG_0p5mm'), struct('type','bearing','idx',2,'name','BRG_1p0mm'), ...
     struct('type','ecc','offset_mm',0.05,'name','ECC_0p05mm'), struct('type','ecc','offset_mm',0.10,'name','ECC_0p10mm')};
end

function r = rms(x), r = sqrt(mean((x(:)-mean(x(:))).^2)); end
function p = peak(x), p = max(abs(x(:)-mean(x(:)))); end

%% =====================================================================================
%  1. VERIFICATION
%% =====================================================================================
function V = verification(P, OUT, runSimulink)
fprintf('[1/8] verification ...\n');
freqs = [5 10 15 23.3 50 100 150 200];
V.freqs = freqs;
V.analytic = zeros(2, numel(freqs));  V.numeric = V.analytic;  V.simulink = nan(size(V.analytic));
for mi = 1:2
    [k, c] = kc(P, P.mount(mi));
    for fi = 1:numel(freqs)
        w = 2*pi*freqs(fi);
        V.analytic(mi,fi) = w^2 / sqrt((k - P.m*w^2)^2 + (c*w)^2);          % |a/F| (m/s^2 per N)
        fs = 20000;  t = (0:round(4*fs)-1)'/fs;
        [b, a] = sdof_tf(P.m, k, c, fs, 'acc');
        y = filter(b, a, sin(w*t));
        V.numeric(mi,fi) = max(abs(y(end-round(1*fs):end)));
    end
end
if runSimulink
    try
        V.simulink = simulink_verify(P, freqs);
    catch err
        fprintf('   Simulink verification skipped: %s\n', err.message);
    end
end
V.err_numeric_pct  = 100*abs(V.numeric - V.analytic)./V.analytic;
V.err_simulink_pct = 100*abs(V.simulink - V.analytic)./V.analytic;
fid = fopen(fullfile(OUT, 'verification_table.csv'), 'w');
fprintf(fid, 'mount,freq_Hz,analytic_mps2_per_N,numeric_expm_mps2_per_N,simulink_ode4_mps2_per_N,err_numeric_pct,err_simulink_pct\n');
for mi = 1:2
    for fi = 1:numel(freqs)
        fprintf(fid, '"%s",%g,%.6g,%.6g,%.6g,%.4g,%.4g\n', P.mount(mi).name, freqs(fi), ...
            V.analytic(mi,fi), V.numeric(mi,fi), V.simulink(mi,fi), V.err_numeric_pct(mi,fi), V.err_simulink_pct(mi,fi));
    end
end
fclose(fid);
end

function S = simulink_verify(P, freqs)
% Simulink mass-spring-damper, fixed-step ode4, 1e-5 s. Needs Simulink.
mdl = 'msd_verification';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
add_block('simulink/Sources/Sine Wave', [mdl '/F'], 'Amplitude','1', 'Frequency','w_drive', 'SampleTime','0', 'Position',[20 100 60 130]);
add_block('simulink/Math Operations/Sum', [mdl '/sum'], 'Inputs','+--', 'Position',[110 95 130 135]);
add_block('simulink/Math Operations/Gain', [mdl '/inv_m'], 'Gain','1/m_v', 'Position',[170 100 210 130]);
add_block('simulink/Continuous/Integrator', [mdl '/int_v'], 'Position',[250 100 280 130]);
add_block('simulink/Continuous/Integrator', [mdl '/int_x'], 'Position',[320 100 350 130]);
add_block('simulink/Math Operations/Gain', [mdl '/c_gain'], 'Gain','c_v', 'Orientation','left', 'Position',[250 200 290 230]);
add_block('simulink/Math Operations/Gain', [mdl '/k_gain'], 'Gain','k_v', 'Orientation','left', 'Position',[320 260 360 290]);
add_block('simulink/Sinks/To Workspace', [mdl '/acc_ws'], 'VariableName','acc_sim', 'SaveFormat','Array', 'Position',[250 40 330 70]);
add_line(mdl, 'F/1', 'sum/1');  add_line(mdl, 'sum/1', 'inv_m/1');
add_line(mdl, 'inv_m/1', 'int_v/1');  add_line(mdl, 'int_v/1', 'int_x/1');
add_line(mdl, 'int_v/1', 'c_gain/1'); add_line(mdl, 'int_x/1', 'k_gain/1');
add_line(mdl, 'c_gain/1', 'sum/2');   add_line(mdl, 'k_gain/1', 'sum/3');
add_line(mdl, 'inv_m/1', 'acc_ws/1');
set_param(mdl, 'SolverType','Fixed-step', 'Solver','ode4', 'FixedStep','1e-5', 'StopTime','3');
S = zeros(2, numel(freqs));
for mi = 1:2
    [k, c] = kc(P, P.mount(mi));
    assignin('base','m_v',P.m); assignin('base','k_v',k); assignin('base','c_v',c);
    for fi = 1:numel(freqs)
        assignin('base','w_drive', 2*pi*freqs(fi));
        so = sim(mdl);
        y = so.get('acc_sim');  y = y(:);
        S(mi,fi) = max(abs(y(round(0.7*numel(y)):end)));
    end
end
save_system(mdl, fullfile(fileparts(mfilename('fullpath')), 'study_results', [mdl '.slx']));
close_system(mdl, 0);
end

%% =====================================================================================
%  2. FREQUENCY RESPONSE
%% =====================================================================================
function FR = frequency_response(P, OUT)
fprintf('[2/8] frequency response ...\n');
f = logspace(0, log10(300), 600)';  w = 2*pi*f;
FR.f = f;  FR.acc = zeros(numel(f), 2);  FR.T = FR.acc;  FR.rec = FR.acc;
for mi = 1:2
    [k, c] = kc(P, P.mount(mi));
    H = 1 ./ (k - P.m*w.^2 + 1i*c*w);            % receptance x/F
    FR.rec(:,mi) = abs(H);
    FR.acc(:,mi) = abs(-w.^2 .* H);              % accelerance
    FR.T(:,mi)   = abs((k + 1i*c*w) .* H);       % force transmissibility F_T/F
    [~, ip] = max(FR.acc(:,mi));
    FR.fn_analytic(mi) = P.mount(mi).fn;
    FR.fpeak_acc(mi)   = f(ip);
    FR.fdamped(mi)     = P.mount(mi).fn*sqrt(1 - P.mount(mi).zeta^2);
    FR.Tmax(mi)        = max(FR.T(:,mi));
end
% key operating points
pts = [23.3 100 200];
FR.T_at = zeros(2, numel(pts));
for mi = 1:2
    [k, c] = kc(P, P.mount(mi));
    for j = 1:numel(pts)
        ww = 2*pi*pts(j);
        FR.T_at(mi,j) = abs((k + 1i*c*ww)/(k - P.m*ww^2 + 1i*c*ww));
    end
end
fid = fopen(fullfile(OUT, 'frf_transmissibility.csv'), 'w');
fprintf(fid, 'freq_Hz,accelerance_bolted,accelerance_isolator,T_bolted,T_isolator,receptance_bolted_m_per_N,receptance_isolator_m_per_N\n');
fprintf(fid, '%.5g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n', [FR.f FR.acc FR.T FR.rec]');
fclose(fid);
fid = fopen(fullfile(OUT, 'natural_frequency_summary.csv'), 'w');
fprintf(fid, 'mount,fn_Hz,fn_damped_Hz,accelerance_peak_Hz,T_max,T_at_23p3Hz,T_at_100Hz,T_at_200Hz\n');
for mi = 1:2
    fprintf(fid, '"%s",%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n', P.mount(mi).name, FR.fn_analytic(mi), ...
        FR.fdamped(mi), FR.fpeak_acc(mi), FR.Tmax(mi), FR.T_at(mi,1), FR.T_at(mi,2), FR.T_at(mi,3));
end
fclose(fid);
end

%% =====================================================================================
%  3. PARAMETER SWEEPS  (damping / stiffness / mass / excitation frequency)
%% =====================================================================================
function SW = parameter_sweeps(P, OUT)
fprintf('[3/8] parameter sweeps ...\n');
pts = [23.3 100];
Tfun = @(k,c,m,f) abs((k + 1i*c*2*pi*f)./(k - m*(2*pi*f).^2 + 1i*c*2*pi*f));
% damping ratio sweep (isolator stiffness)
SW.zeta = linspace(0.02, 0.5, 49);
[k2, ~] = kc(P, P.mount(2));
SW.T_zeta = zeros(numel(SW.zeta), 2);
for i = 1:numel(SW.zeta)
    c = 2*SW.zeta(i)*sqrt(k2*P.m);
    SW.T_zeta(i,:) = [Tfun(k2,c,P.m,pts(1)) Tfun(k2,c,P.m,pts(2))];
end
% stiffness sweep (natural frequency 4..60 Hz, zeta 0.15)
SW.fn = linspace(4, 60, 57);
SW.T_fn = zeros(numel(SW.fn), 2);
for i = 1:numel(SW.fn)
    k = P.m*(2*pi*SW.fn(i))^2;  c = 2*0.15*sqrt(k*P.m);
    SW.T_fn(i,:) = [Tfun(k,c,P.m,pts(1)) Tfun(k,c,P.m,pts(2))];
end
% mass sweep (isolator stiffness fixed, damping coefficient fixed)
SW.mass = linspace(6, 16, 41);
[k2, c2] = kc(P, P.mount(2));
SW.T_m = zeros(numel(SW.mass), 2);  SW.fn_m = zeros(numel(SW.mass),1);
for i = 1:numel(SW.mass)
    SW.T_m(i,:) = [Tfun(k2,c2,SW.mass(i),pts(1)) Tfun(k2,c2,SW.mass(i),pts(2))];
    SW.fn_m(i)  = sqrt(k2/SW.mass(i))/(2*pi);
end
% 3-D surfaces: T(f, zeta) and percentage reduction(fn, zeta)
SW.f3 = logspace(0.3, 2.4, 70);  SW.z3 = linspace(0.02, 0.5, 40);
SW.T3 = zeros(numel(SW.z3), numel(SW.f3));
for i = 1:numel(SW.z3)
    c = 2*SW.z3(i)*sqrt(k2*P.m);
    SW.T3(i,:) = Tfun(k2,c,P.m,SW.f3);
end
[kb, cb] = kc(P, P.mount(1));
Tb = [Tfun(kb,cb,P.m,23.3) Tfun(kb,cb,P.m,100)];
SW.fnr = linspace(4, 20, 33);  SW.zr = linspace(0.02, 0.5, 25);
SW.red = zeros(numel(SW.zr), numel(SW.fnr));
for i = 1:numel(SW.zr)
    for j = 1:numel(SW.fnr)
        k = P.m*(2*pi*SW.fnr(j))^2;  c = 2*SW.zr(i)*sqrt(k*P.m);
        % % reduction of rms force at 100 Hz (dominant electromagnetic line), baseline = bolted
        SW.red(i,j) = 100*(1 - Tfun(k,c,P.m,100)/Tb(2));
    end
end
% frequency sweep of both mounts at several damping ratios (excitation frequency study)
SW.ff = logspace(0, log10(300), 300);
SW.zlist = [0.05 0.15 0.30];
SW.Tz = zeros(numel(SW.zlist), numel(SW.ff));
for i = 1:numel(SW.zlist)
    c = 2*SW.zlist(i)*sqrt(k2*P.m);  SW.Tz(i,:) = Tfun(k2,c,P.m,SW.ff);
end
wr = @(M) writematrix_csv(fullfile(OUT, M{1}), M{2}, M{3});
wr({'sweep_damping.csv', 'zeta,T_at_23p3Hz,T_at_100Hz', [SW.zeta' SW.T_zeta]});
wr({'sweep_stiffness.csv', 'fn_Hz,T_at_23p3Hz,T_at_100Hz', [SW.fn' SW.T_fn]});
wr({'sweep_mass.csv', 'mass_kg,fn_Hz,T_at_23p3Hz,T_at_100Hz', [SW.mass' SW.fn_m SW.T_m]});
[FF, ZZ] = meshgrid(SW.fnr, SW.zr);
wr({'surface_pct_reduction_100Hz.csv', 'fn_Hz,zeta,pct_reduction_force_100Hz', [FF(:) ZZ(:) SW.red(:)]});
end

function writematrix_csv(fn, header, M)
fid = fopen(fn, 'w');  fprintf(fid, '%s\n', header);
fmt = [repmat('%.6g,', 1, size(M,2)-1) '%.6g\n'];
fprintf(fid, fmt, M');  fclose(fid);
end

%% =====================================================================================
%  4. OPERATING CONDITIONS
%% =====================================================================================
function OC = operating_conditions(P, OUT)
fprintf('[4/8] operating conditions ...\n');
sc = scen_list();
dur = 6;  fs = P.fs_sim;
nrow = 0;  rows = {};
OC.rms_FT = zeros(numel(sc), 3, 2);  OC.pk_FT = OC.rms_FT;  OC.rms_a = OC.rms_FT;  OC.pk_a = OC.rms_FT;
for si = 1:numel(sc)
    for li = 1:3
        [t, F, info] = force_signal(P, sc{si}, P.loads(li), dur, 100*si + li);  %#ok<ASGLU>
        for mi = 1:2
            [k, c] = kc(P, P.mount(mi));
            [b, a] = sdof_tf(P.m, k, c, fs, 'ft');   FT = filter(b, a, F);
            [b, a] = sdof_tf(P.m, k, c, fs, 'acc');  ab = filter(b, a, F);
            ys = sensor_chain(ab, P, 7*si + li);
            i0 = round(1.0*fs) + 1;  j0 = round(1.0*P.fs_out) + 1;
            OC.rms_FT(si,li,mi) = rms(FT(i0:end));  OC.pk_FT(si,li,mi) = peak(FT(i0:end));
            OC.rms_a(si,li,mi)  = rms(ys(j0:end));  OC.pk_a(si,li,mi)  = peak(ys(j0:end));
        end
    end
end
fid = fopen(fullfile(OUT, 'operating_conditions.csv'), 'w');
fprintf(fid, ['condition,load_pct,rms_FT_bolted_N,rms_FT_isolator_N,pct_reduction_rms_FT,peak_FT_bolted_N,peak_FT_isolator_N,' ...
    'pct_reduction_peak_FT,rms_sensor_bolted_mps2,rms_sensor_isolator_mps2,peak_sensor_bolted_mps2,peak_sensor_isolator_mps2\n']);
for si = 1:numel(sc)
    for li = 1:3
        rb = OC.rms_FT(si,li,1);  ri = OC.rms_FT(si,li,2);  pb = OC.pk_FT(si,li,1);  pi_ = OC.pk_FT(si,li,2);
        fprintf(fid, '%s,%d,%.5g,%.5g,%.4g,%.5g,%.5g,%.4g,%.5g,%.5g,%.5g,%.5g\n', sc{si}.name, P.loads(li), rb, ri, ...
            100*(1-ri/rb), pb, pi_, 100*(1-pi_/pb), OC.rms_a(si,li,1), OC.rms_a(si,li,2), OC.pk_a(si,li,1), OC.pk_a(si,li,2));
    end
end
fclose(fid);
OC.names = cellfun(@(s) s.name, sc, 'UniformOutput', false);
end

function RU = run_up(P, OUT)
% start-up: speed ramps 0 -> final over 1.5 s (single-phase motor), electromagnetic force on from t = 0
fprintf('       run-up ...\n');
fs = P.fs_sim;  dur = 4;  tr = 1.5;
prof = @(t) min(t/tr, 1);
RU.t = [];
sc = struct('type','normal','name','NORMAL');
[t, F, info] = force_signal(P, sc, 100, dur, 555, prof);
RU.t = t;  RU.speed_rpm = info.rpm*prof(t);
RU.FT = zeros(numel(t), 2);  RU.pk = zeros(1,2);  RU.pk_ss = zeros(1,2);
for mi = 1:2
    [k, c] = kc(P, P.mount(mi));
    [b, a] = sdof_tf(P.m, k, c, fs, 'ft');   RU.FT(:,mi) = filter(b, a, F);
    RU.pk(mi)    = max(abs(RU.FT(t <= tr+0.3, mi)));
    RU.pk_ss(mi) = peak(RU.FT(t > 3, mi));
end
% short-time spectra of the transmitted force (0.25 s Hann windows, hop 0.05 s)
RU.fgrid = (0:2:200)';  win = round(0.25*fs);  hop = round(0.05*fs);
starts = 1:hop:(numel(t)-win);
RU.tspec = (starts + win/2 - 1)/fs;
RU.S = zeros(numel(RU.fgrid), numel(starts), 2);
h = 0.5 - 0.5*cos(2*pi*(0:win-1)'/(win-1));
fgrid_full = (0:win-1)'*fs/win;
for mi = 1:2
    for si = 1:numel(starts)
        seg = RU.FT(starts(si):starts(si)+win-1, mi) .* h;
        X = abs(fft(seg))*2/sum(h);
        RU.S(:,si,mi) = interp1(fgrid_full(1:floor(win/2)), X(1:floor(win/2)), RU.fgrid, 'linear', 0);
    end
end
RU.pct_peak_reduction = 100*(1 - RU.pk(2)/RU.pk(1));
fid = fopen(fullfile(OUT, 'runup_summary.csv'), 'w');
fprintf(fid, 'mount,peak_transmitted_force_during_runup_N,peak_transmitted_force_steady_N\n');
for mi = 1:2, fprintf(fid, '"%s",%.5g,%.5g\n', P.mount(mi).name, RU.pk(mi), RU.pk_ss(mi)); end
fclose(fid);
step = round(fs/200);   % 200 Hz export
writematrix_csv(fullfile(OUT, 'runup_time_series.csv'), 'time_s,speed_rpm,FT_bolted_N,FT_isolator_N', ...
    [t(1:step:end) RU.speed_rpm(1:step:end) RU.FT(1:step:end,:)]);
end

%% =====================================================================================
%  5. ERROR + SENSITIVITY ANALYSIS
%% =====================================================================================
function ER = error_analysis(P, OUT, V)
fprintf('[5/8] error analysis ...\n');
rng(2026);
N = 500;
T100 = @(m,k,c) abs((k + 1i*c*2*pi*100)/(k - m*(2*pi*100)^2 + 1i*c*2*pi*100));
Tfr  = @(m,k,c) abs((k + 1i*c*2*pi*23.3)/(k - m*(2*pi*23.3)^2 + 1i*c*2*pi*23.3));
red100 = zeros(N,1);  redfr = zeros(N,1);  fn_iso = zeros(N,1);  fn_bolt = zeros(N,1);
[kb0, cb0] = kc(P, P.mount(1));  [ki0, ci0] = kc(P, P.mount(2));
for i = 1:N
    m  = P.m*(1 + 0.05*randn);
    kb = kb0*(1 + 0.15*randn);  cb = cb0*(1 + 0.20*randn);   % bolted base uncertain
    ki = ki0*(1 + 0.10*randn);  ci = ci0*(1 + 0.20*randn);   % isolator tolerance
    red100(i) = 100*(1 - T100(m,ki,ci)/T100(m,kb,cb));
    redfr(i)  = 100*(1 - Tfr(m,ki,ci)/Tfr(m,kb,cb));
    fn_iso(i) = sqrt(ki/m)/(2*pi);  fn_bolt(i) = sqrt(kb/m)/(2*pi);
end
ER.mc_red100 = red100;  ER.mc_redfr = redfr;
q = @(x) [mean(x) std(x) prctile_(x,2.5) prctile_(x,97.5)];
ER.mc = [q(red100); q(redfr); q(fn_iso); q(fn_bolt)];
ER.mc_names = {'pct_reduction_force_100Hz','pct_reduction_force_fr','fn_isolator_Hz','fn_bolted_Hz'};
% sensor errors: quantisation + noise + board-mount amplification
wb = 2*pi*P.board_fn;  zb = P.board_zeta;
fch = [23.3 50 100 150 184];
amp = abs((1 + 2i*zb*(fch*2*pi/wb)) ./ (1 - (fch*2*pi/wb).^2 + 2i*zb*(fch*2*pi/wb)));
ER.board_amp_pct = 100*(amp - 1);
ER.fch = fch;
ER.quant_lsb = P.lsb;  ER.quant_rms = P.lsb/sqrt(12);
fid = fopen(fullfile(OUT, 'error_analysis.csv'), 'w');
fprintf(fid, 'quantity,mean,std,ci95_low,ci95_high\n');
for i = 1:4, fprintf(fid, '%s,%.5g,%.5g,%.5g,%.5g\n', ER.mc_names{i}, ER.mc(i,:)); end
fprintf(fid, 'numerical_error_expm_vs_analytic_max_pct,%.4g,,,\n', max(V.err_numeric_pct(:)));
if any(~isnan(V.err_simulink_pct(:)))
    fprintf(fid, 'numerical_error_simulink_ode4_vs_analytic_max_pct,%.4g,,,\n', max(V.err_simulink_pct(:)));
end
for i = 1:numel(fch), fprintf(fid, 'board_mount_amplification_pct_at_%gHz,%.4g,,,\n', fch(i), ER.board_amp_pct(i)); end
fprintf(fid, 'sensor_quantisation_lsb_mps2,%.4g,,,\n', ER.quant_lsb);
fprintf(fid, 'sensor_quantisation_rms_mps2,%.4g,,,\n', ER.quant_rms);
fprintf(fid, 'sensor_noise_rms_mps2,%.4g,,,\n', P.noise_rms);
fclose(fid);
end

function p = prctile_(x, pc)
x = sort(x(:));  n = numel(x);
idx = 1 + (n-1)*pc/100;  lo = floor(idx);  hi = ceil(idx);
p = x(lo) + (idx-lo)*(x(hi)-x(lo));
end

function SE = sensitivity_analysis(P, OUT)
fprintf('       sensitivity ...\n');
% metric 1: rms transmitted force (isolator) in steady state, 100 % load, normal
% metric 2: natural frequency of the isolator
names = {'mass m','stiffness k','damping ratio zeta','2 f_line force amplitude','rotor unbalance (G grade)','speed (rpm)'};
frac = 0.10;
base = rms_ft_iso(P, 1, 1, 1, 1, 1, 1);
fn0  = P.mount(2).fn;
SE.names = names;  SE.S_rms = zeros(1,6);  SE.S_fn = zeros(1,6);  SE.up = zeros(1,6);  SE.dn = zeros(1,6);
for i = 1:6
    s = ones(1,6);  s(i) = 1 + frac;   up = rms_ft_iso(P, s(1), s(2), s(3), s(4), s(5), s(6));
    s = ones(1,6);  s(i) = 1 - frac;   dn = rms_ft_iso(P, s(1), s(2), s(3), s(4), s(5), s(6));
    SE.up(i) = 100*(up/base - 1);  SE.dn(i) = 100*(dn/base - 1);
    SE.S_rms(i) = ((up - dn)/base) / (2*frac);              % normalised sensitivity coefficient
    if i == 1,      fnu = fn0/sqrt(1+frac); fnd = fn0/sqrt(1-frac);
    elseif i == 2,  fnu = fn0*sqrt(1+frac); fnd = fn0*sqrt(1-frac);
    else,           fnu = fn0; fnd = fn0; end
    SE.S_fn(i) = ((fnu - fnd)/fn0)/(2*frac);
end
fid = fopen(fullfile(OUT, 'sensitivity_analysis.csv'), 'w');
fprintf(fid, 'parameter,change_pct_rms_FT_for_plus10pct,change_pct_rms_FT_for_minus10pct,normalised_sensitivity_rms_FT,normalised_sensitivity_fn\n');
for i = 1:6
    fprintf(fid, '"%s",%.4g,%.4g,%.4g,%.4g\n', names{i}, SE.up(i), SE.dn(i), SE.S_rms(i), SE.S_fn(i));
end
fclose(fid);
end

function r = rms_ft_iso(P, sm, sk, sz, sF, sU, sW)
% steady-state rms transmitted force of the isolator, analytic (sum of line powers)
m = P.m*sm;  k = m*(2*pi*P.mount(2).fn)^2/sm*sk;       % stiffness scaled independently of m
zeta = P.mount(2).zeta*sz;  c = 2*zeta*sqrt(k*m);
rpm = P.rpm_load(3)*sW;  fr = rpm/60;  wr = 2*pi*fr;
lines = [fr,        P.m_rot*P.Gisoo*wr*sU; ...
         2*P.fline, P.F2fl*1.2*sF; ...
         4*P.fline, P.F4fl*sF];
Tfun = @(f) abs((k + 1i*c*2*pi*f)./(k - m*(2*pi*f).^2 + 1i*c*2*pi*f));
r = sqrt(sum((lines(:,2).*arrayfun(Tfun, lines(:,1))).^2)/2);
end

%% =====================================================================================
%  6. DETECTION: BASELINE vs PROPOSED
%% =====================================================================================
function DT = detection_study(P, OUT)
fprintf('[6/8] fault-detection study ...\n');
sc = scen_list();  Nw = 60;  fs = P.fs_sim;  dur = 2.5;
loads = [0 50 100];
stat = struct();
for mi = 1:2
    [k0, c0] = kc(P, P.mount(mi));
    for si = 1:numel(sc)
        S = zeros(Nw, 5);   % bearing: [A_BPFO, envSNR_BPFO, ...]; ecc: [A_2fl, sideband SNR, ...]
        for wi = 1:Nw
            rng(1000*mi + 100*si + wi);
            load = loads(1 + mod(wi, 3));
            mk = 1 + 0.03*randn;  mc = 1 + 0.10*randn;           % mount tolerance
            [t, F, info] = force_signal(P, sc{si}, load, dur, 7919*wi + 13*si + mi); %#ok<ASGLU>
            [b, a] = sdof_tf(P.m, k0*mk, c0*mc, fs, 'acc');
            ab = filter(b, a, F);
            y = sensor_chain(ab, P, 31*wi + si);
            y = y(round(0.5*P.fs_out)+1:end);
            S(wi,:) = detector_features(y, info, P.fs_out);
        end
        stat(mi, si).S = S; %#ok<AGROW>
    end
end
% detectors
% bearing  : baseline = raw spectrum amplitude at BPFO ; proposed = envelope-spectrum SNR (BPFO + 2 BPFO)
% eccentric: baseline = 100 Hz line amplitude        ; proposed = sideband ratio SNR (2fl +/- fr)
DT.rows = {};  DT.roc = struct();
tests = {'bearing 0.5 mm', 2, 'bearing'; 'bearing 1.0 mm', 3, 'bearing'; 'eccentricity 0.05 mm', 4, 'ecc'; 'eccentricity 0.10 mm', 5, 'ecc'};
for mi = 1:2
    for ti = 1:size(tests,1)
        si = tests{ti,2};  typ = tests{ti,3};
        Sn = stat(mi,1).S;  Sf = stat(mi,si).S;
        if strcmp(typ, 'bearing'), cb = 1; cp = 2; else, cb = 3; cp = 4; end
        for method = 1:2
            col = (method == 1)*cb + (method == 2)*cp;
            neg = Sn(:,col);  pos = Sf(:,col);
            thr = prctile_(neg, 99);
            tpr = mean(pos > thr);  fpr = mean(neg > thr);
            auc = auc_rank(pos, neg);
            acc = 0.5*(tpr + (1 - fpr));
            DT.rows(end+1,:) = {P.mount(mi).name, tests{ti,1}, ternary(method==1,'baseline','proposed'), tpr, fpr, auc, acc}; %#ok<AGROW>
            [fp, tp] = roc_curve(pos, neg);
            DT.roc(end+1).mount = mi; DT.roc(end).test = ti; DT.roc(end).method = method; %#ok<AGROW>
            DT.roc(end).fpr = fp; DT.roc(end).tpr = tp; DT.roc(end).auc = auc;
        end
    end
end
DT.stat = stat;
fid = fopen(fullfile(OUT, 'detection_results.csv'), 'w');
fprintf(fid, 'mount,fault,method,TPR_at_threshold,FPR_at_threshold,AUC,balanced_accuracy,windows_per_class\n');
for i = 1:size(DT.rows,1)
    fprintf(fid, '"%s","%s",%s,%.4g,%.4g,%.4g,%.4g,%d\n', DT.rows{i,:}, Nw);
end
fclose(fid);
end

function v = ternary(c, a, b), if c, v = a; else, v = b; end, end

function f = detector_features(y, info, fs)
% f = [A_BPFO, envSNR_BPFO, A_2fl, sideband SNR, extra]
y = y - mean(y);  n = numel(y);
w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/(n-1));
X = abs(fft(y.*w))*2/sum(w);  fx = (0:n-1)'*fs/n;
la = @(f0) max(X(abs(fx - f0) <= 1.5));
A_bpfo = la(info.BPFO);
% envelope: remove content below 100 Hz in the frequency domain, analytic signal, magnitude
Y = fft(y);  h = zeros(n,1);  h(1) = 1;  h(2:floor(n/2)) = 2;  if mod(n,2)==0, h(n/2+1) = 1; end
Yh = Y.*h;  Yh(fx < 100 & fx >= 0) = 0;  Yh(fx > fs/2) = 0;
env = abs(ifft(Yh));  env = env - mean(env);
we = 0.5 - 0.5*cos(2*pi*(0:n-1)'/(n-1));
E = abs(fft(env.*we))*2/sum(we);
lae = @(f0) max(E(abs(fx - f0) <= 1.0));
med = median(E(fx > 5 & fx < 200));
envSNR = (lae(info.BPFO) + lae(2*info.BPFO))/(2*med);
A2 = la(2*info.fline);
band = X(fx > 60 & fx < 140);  medx = median(band);
sb = (la(2*info.fline - info.fr) + la(2*info.fline + info.fr))/(2*medx);
f = [A_bpfo, envSNR, A2, sb, med];
end

function a = auc_rank(pos, neg)
pos = pos(:); neg = neg(:);
a = 0;
for i = 1:numel(pos), a = a + sum(pos(i) > neg) + 0.5*sum(pos(i) == neg); end
a = a/(numel(pos)*numel(neg));
end

function [fpr, tpr] = roc_curve(pos, neg)
th = sort([pos(:); neg(:)], 'descend');  th = [inf; th; -inf];
fpr = zeros(numel(th),1); tpr = fpr;
for i = 1:numel(th), tpr(i) = mean(pos > th(i)); fpr(i) = mean(neg > th(i)); end
end

%% =====================================================================================
%  7. DATASET  (54 runs, bolted mount, same layout as the measurement plan)
%% =====================================================================================
function DS = generate_dataset(P, OUT)
fprintf('[7/8] dataset (54 runs) ...\n');
dsDir = fullfile(OUT, 'dataset_csv');
if ~exist(dsDir, 'dir'), mkdir(dsDir); end
conds = {'NOR_A', struct('type','normal'), 1; 'BRG1', struct('type','bearing','idx',1), 2; ...
         'BRG2', struct('type','bearing','idx',2), 2; 'ECC1', struct('type','ecc','offset_mm',0.05), 3; ...
         'ECC2', struct('type','ecc','offset_mm',0.10), 3; 'NOR_B', struct('type','normal'), 4};
labels = {'normal','bearing_outer_race','bearing_outer_race','ecc_static','ecc_static','normal'};
fs = P.fs_sim;  dur = 10;
[kb, cb] = kc(P, P.mount(1));
fidm = fopen(fullfile(OUT, 'run_metadata_matlab_SIM.csv'), 'w');
fprintf(fidm, ['run_id,file,day,condition,fault_label,fault_detail,load_pct,repeat,rpm_sim,f_r_Hz,f_line_Hz,BPFO_Hz,BPFI_Hz,BSF_Hz,FTF_Hz,' ...
    'ecc_percent,mount_fn_Hz,mount_zeta,rms_ax_mps2,rms_ay_mps2,rms_az_mps2,data_source\n']);
rid = 0;  DS.n = 0;  DS.rms = [];
details = {'normal, new bearings (start)','outer race defect 0.5 mm','outer race defect 1.0 mm', ...
           'static eccentricity 0.05 mm offset','static eccentricity 0.10 mm offset','normal, new bearings (end)'};
for ci = 1:size(conds,1)
    for li = 1:3
        for rep = 1:3
            rid = rid + 1;
            scn = conds{ci,2};
            [t, F, info] = force_signal(P, scn, P.loads(li), dur, 31*rid + 5);  %#ok<ASGLU>
            acc = zeros(numel(t)/(fs/P.fs_out), 3);
            for ax = 1:3
                kk = kb*P.axis_fn(ax)^2;  cc = 2*P.mount(1).zeta*sqrt(kk*P.m);
                [b, a] = sdof_tf(P.m, kk, cc, fs, 'acc');
                ab = filter(b, a, P.axis_w(ax)*F);
                acc(:,ax) = sensor_chain(ab, P, 97*rid + ax);
            end
            % gravity along z with a small remount tilt, scale and offset
            rng(10000 + 7*rid + rep);
            tilt = deg2rad_(1.5*randn(1,2));
            g = P.G*[sin(tilt(1)), sin(tilt(2)), cos(tilt(1))*cos(tilt(2))];
            sc_ = 1 + 0.004*randn(1,3);  of_ = 0.05*randn(1,3);
            acc = (acc + g).*sc_ + of_;
            % gyro: small rocking tied to the acceleration, bias and noise
            gyr = 0.4*(acc - mean(acc)) + 0.07*randn(size(acc)) + 0.4*randn(1,3);
            araw = max(min(round(acc/P.lsb), 32767), -32768);
            graw = max(min(round(gyr*131), 32767), -32768);
            nn = size(acc,1);
            ts = cumsum(1000 + randi([-6 6], nn, 1)) + 5000000;
            fn = sprintf('R%03d_%s_L%d_r%d_SIM.csv', rid, conds{ci,1}, P.loads(li), rep);
            M = [ts araw graw araw*P.lsb graw/131];
            fid = fopen(fullfile(dsDir, fn), 'w');
            fprintf(fid, 't_us,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw,ax_mps2,ay_mps2,az_mps2,gx_dps,gy_dps,gz_dps\n');
            fprintf(fid, '%d,%d,%d,%d,%d,%d,%d,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f\n', M');
            fclose(fid);
            ecc = 0;  if strcmp(scn.type,'ecc'), ecc = scn.offset_mm/P.air_gap_mm*100; end
            r3 = std(acc);
            fprintf(fidm, 'R%03d,%s,%d,%s,%s,"%s",%d,%d,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%g,%g,%.4f,%.4f,%.4f,SIMULATED\n', ...
                rid, fn, conds{ci,3}, conds{ci,1}, labels{ci}, details{ci}, P.loads(li), rep, info.rpm, info.fr, info.fline, ...
                info.BPFO, info.BPFI, info.BSF, info.FTF, ecc, P.mount(1).fn, P.mount(1).zeta, r3(1), r3(2), r3(3));
            DS.rms(end+1,:) = [ci li rep r3]; %#ok<AGROW>
            if mod(rid, 9) == 0, fprintf('   %d/54\n', rid); end
        end
    end
end
fclose(fidm);
DS.n = rid;
end

function r = deg2rad_(d), r = d*pi/180; end

%% =====================================================================================
%  8. FIGURES (300 dpi, large fonts)
%% =====================================================================================
function make_figures(P, OUT, V, FR, SW, OC, RU, ER, SE, DT, DS) %#ok<INUSD>
fprintf('[8/8] figures ...\n');
FD = fullfile(OUT, 'figures');
if ~exist(FD, 'dir'), mkdir(FD); end
colB = [0.84 0.15 0.16];  colI = [0.12 0.47 0.71];  fsz = 14;
fr = P.rpm_load(3)/60;
tag = 'SIMULATED DATA';
% -- F1 FRF accelerance
f = newfig();  loglog(FR.f, FR.acc(:,1), 'Color', colB, 'LineWidth', 2.2); hold on;
loglog(FR.f, FR.acc(:,2), 'Color', colI, 'LineWidth', 2.2);
xline(fr, '--k', 'f_r = 23.3 Hz', 'FontSize', fsz); xline(100, '--', '2 f_{line} = 100 Hz', 'Color', [0.4 0.4 0.4], 'FontSize', fsz);
fmt(P.mount, 'Frequency (Hz)', 'Accelerance |a / F| (m/s^2 per N)', 'Frequency response (accelerance) of the motor body', fsz);
legend({P.mount.name}, 'Location', 'southwest'); sv(f, FD, 'm01_frf_accelerance');
% -- F2 transmissibility
f = newfig();  loglog(FR.f, FR.T(:,1), 'Color', colB, 'LineWidth', 2.2); hold on;
loglog(FR.f, FR.T(:,2), 'Color', colI, 'LineWidth', 2.2); yline(1, ':k');
xline(fr, '--k', 'f_r', 'FontSize', fsz); xline(100, '--', '2 f_{line}', 'Color', [0.4 0.4 0.4], 'FontSize', fsz);
xline(10*sqrt(2), ':', '\surd2 f_n (isolation starts)', 'Color', colI, 'FontSize', 12);
fmt(P.mount, 'Frequency (Hz)', 'Force transmissibility F_T / F (-)', 'Transmissibility', fsz); ylim([1e-3 20]);
legend({P.mount.name}, 'Location', 'southwest'); sv(f, FD, 'm02_transmissibility');
% -- F3 damping sweep
f = newfig(); plot(SW.zeta, SW.T_zeta(:,1), 'Color', colB, 'LineWidth', 2.2); hold on;
plot(SW.zeta, SW.T_zeta(:,2), 'Color', colI, 'LineWidth', 2.2); set(gca, 'YScale', 'log');
fmt([], 'Damping ratio \zeta (-)', 'Transmissibility (-)', 'Damping sweep, isolator stiffness (f_n = 10 Hz)', fsz);
legend({'at f_r = 23.3 Hz', 'at 100 Hz'}, 'Location', 'east'); sv(f, FD, 'm03_damping_sweep');
% -- F4 stiffness sweep
f = newfig(); semilogy(SW.fn, SW.T_fn(:,1), 'Color', colB, 'LineWidth', 2.2); hold on;
semilogy(SW.fn, SW.T_fn(:,2), 'Color', colI, 'LineWidth', 2.2);
fmt([], 'Mount natural frequency f_n (Hz)  (stiffness k = m (2\pi f_n)^2)', 'Transmissibility (-)', 'Stiffness sweep, \zeta = 0.15', fsz);
legend({'at f_r = 23.3 Hz', 'at 100 Hz'}, 'Location', 'southeast'); sv(f, FD, 'm04_stiffness_sweep');
% -- F5 mass sweep
f = newfig(); yyaxis left; semilogy(SW.mass, SW.T_m(:,1), 'Color', colB, 'LineWidth', 2.2); hold on;
semilogy(SW.mass, SW.T_m(:,2), 'Color', colI, 'LineWidth', 2.2); ylabel('Transmissibility (-)', 'FontSize', fsz);
yyaxis right; plot(SW.mass, SW.fn_m, 'k--', 'LineWidth', 2); ylabel('Natural frequency (Hz)', 'FontSize', fsz);
xlabel('Motor mass (kg)', 'FontSize', fsz); title('Mass sweep (isolator k and c fixed)', 'FontSize', 16); grid on; set(gca, 'FontSize', fsz);
legend({'T at f_r', 'T at 100 Hz', 'f_n'}, 'Location', 'northeast'); sv(f, FD, 'm05_mass_sweep');
% -- F6 3-D surface T(f, zeta)
f = newfig(); surf(SW.f3, SW.z3, SW.T3); set(gca, 'XScale', 'log', 'ZScale', 'log'); shading interp; view(-125, 28);
xlabel('Frequency (Hz)', 'FontSize', fsz); ylabel('Damping ratio \zeta', 'FontSize', fsz); zlabel('T (-)', 'FontSize', fsz);
title('Transmissibility surface (isolator, f_n = 10 Hz)', 'FontSize', 16); colorbar; set(gca, 'FontSize', fsz); sv(f, FD, 'm06_3d_transmissibility_surface');
% -- F7 3-D % reduction
f = newfig(); surf(SW.fnr, SW.zr, SW.red); shading interp; view(-125, 28);
xlabel('Isolator f_n (Hz)', 'FontSize', fsz); ylabel('Damping ratio \zeta', 'FontSize', fsz); zlabel('Reduction (%)', 'FontSize', fsz);
title('Reduction of transmitted force at 100 Hz vs bolted mount', 'FontSize', 15); colorbar; set(gca, 'FontSize', fsz); sv(f, FD, 'm07_3d_percent_reduction');
% -- F8 operating conditions
f = newfig(); rb = squeeze(OC.rms_FT(:,3,:));
bar(rb); set(gca, 'XTickLabel', strrep(OC.names, '_', ' '), 'FontSize', 12); set(gca, 'YScale', 'log');
fmt([], '', 'RMS transmitted force (N), 100 % load', 'Operating conditions: bolted vs isolator', fsz); legend({P.mount.name}, 'Location', 'northwest');
sv(f, FD, 'm08_operating_conditions');
% -- F9 run-up
f = newfig(); subplot(2,1,1); plot(RU.t, RU.FT(:,1), 'Color', colB, 'LineWidth', 1.2); hold on; plot(RU.t, RU.FT(:,2), 'Color', colI, 'LineWidth', 1.2);
ylabel('F_T (N)', 'FontSize', fsz); title(sprintf('Start-up: peak force bolted %.1f N, isolator %.1f N', RU.pk(1), RU.pk(2)), 'FontSize', 15);
legend({P.mount.name}); grid on; set(gca, 'FontSize', fsz); xlim([0 4]);
subplot(2,1,2); plot(RU.t, RU.speed_rpm, 'k', 'LineWidth', 2); xlabel('Time (s)', 'FontSize', fsz); ylabel('Speed (rpm)', 'FontSize', fsz); grid on; set(gca, 'FontSize', fsz); xlim([0 4]);
sv(f, FD, 'm09_runup_time');
f = newfig(); surf(RU.tspec, RU.fgrid, RU.S(:,:,2)); shading interp; view(-135, 35);
xlabel('Time (s)', 'FontSize', fsz); ylabel('Frequency (Hz)', 'FontSize', fsz); zlabel('|F_T| (N)', 'FontSize', fsz);
title('Start-up of the isolator: transmitted force, crossing f_n = 10 Hz', 'FontSize', 15); colorbar; set(gca, 'FontSize', fsz); sv(f, FD, 'm10_3d_runup_waterfall_isolator');
f = newfig(); surf(RU.tspec, RU.fgrid, RU.S(:,:,1)); shading interp; view(-135, 35);
xlabel('Time (s)', 'FontSize', fsz); ylabel('Frequency (Hz)', 'FontSize', fsz); zlabel('|F_T| (N)', 'FontSize', fsz);
title('Start-up of the bolted mount: transmitted force', 'FontSize', 15); colorbar; set(gca, 'FontSize', fsz); sv(f, FD, 'm11_3d_runup_waterfall_bolted');
% -- F10 tornado
f = newfig(); [~, ord] = sort(abs(SE.up), 'ascend');
barh(1:6, [SE.dn(ord)' SE.up(ord)']); set(gca, 'YTick', 1:6, 'YTickLabel', SE.names(ord), 'FontSize', 12);
fmt([], 'Change in rms transmitted force (%)', '', 'Sensitivity: -10 % (left bar) and +10 % (right bar) of each parameter', 14);
legend({'-10 %', '+10 %'}, 'Location', 'southeast'); sv(f, FD, 'm12_sensitivity_tornado');
% -- F11 Monte Carlo
f = newfig(); hist(ER.mc_red100, 30); xlabel('Reduction of transmitted force at 100 Hz (%)', 'FontSize', fsz); ylabel('Count', 'FontSize', fsz);
title(sprintf('Parameter uncertainty (500 draws): %.1f %% mean, 95%% interval %.1f to %.1f %%', ER.mc(1,1), ER.mc(1,3), ER.mc(1,4)), 'FontSize', 14);
grid on; set(gca, 'FontSize', fsz); sv(f, FD, 'm13_monte_carlo_reduction');
% -- F12 ROC
f = newfig(); k = 0;
for ti = [2 4]
    k = k + 1; subplot(1,2,k); hold on;
    nm = {'bearing 1.0 mm', 'eccentricity 0.10 mm'};
    for r = 1:numel(DT.roc)
        q = DT.roc(r);
        if isfield(q,"mount") && ~isempty(q.mount) && q.mount == 1 && q.test == ti
            plot(q.fpr, q.tpr, 'LineWidth', 2.4, 'Color', ternary(q.method==1, colB, colI));
        end
    end
    plot([0 1], [0 1], 'k:'); xlabel('False-positive rate', 'FontSize', fsz); ylabel('True-positive rate', 'FontSize', fsz);
    title(['ROC, ' nm{k} ' (bolted mount)'], 'FontSize', 15); legend({'baseline', 'proposed'}, 'Location', 'southeast'); grid on; set(gca, 'FontSize', fsz);
end
sv(f, FD, 'm14_detection_roc');
% -- F13 detection TPR
f = newfig(); labs = {}; vals = zeros(0,2);
faultNames = {'bearing 0.5 mm','bearing 1.0 mm','eccentricity 0.05 mm','eccentricity 0.10 mm'};
faultShort = {'brg 0.5','brg 1.0','ecc 0.05','ecc 0.10'}; mountShort = {'B ','I '};
for mi = 1:2
    for ti = 1:4
        v = [NaN NaN];
        for r = 1:size(DT.rows,1)
            if strcmp(DT.rows{r,1}, P.mount(mi).name) && strcmp(DT.rows{r,2}, faultNames{ti})
                v(1 + strcmp(DT.rows{r,3}, 'proposed')) = DT.rows{r,6};
            end
        end
        vals(end+1,:) = v; labs{end+1} = sprintf('%s%s', mountShort{mi}, faultShort{ti}); %#ok<AGROW>
    end
end
bar(vals); set(gca, 'XTickLabel', labs, 'FontSize', 12); ylim([0 1.05]);
fmt([], '', 'Area under ROC curve (AUC)', 'Baseline vs proposed detection (B = bolted, I = isolator)', 14); legend({'baseline', 'proposed'}, 'Location', 'southwest');
sv(f, FD, 'm15_detection_auc');
% -- F16 dataset spectra (bolted mount, sensor data)
f = newfig(); labsd = {'NORMAL', 'BEARING 1.0 mm', 'ECC. 0.10 mm'}; ids = {'NOR_A', 'BRG2', 'ECC2'}; cc = {[0.12 0.47 0.71], colB, [0.17 0.63 0.17]};
for i = 1:3
    L = dir(fullfile(OUT, 'dataset_csv', ['*_' ids{i} '_L100_r1_SIM.csv']));
    T = readmatrix_(fullfile(OUT, 'dataset_csv', L(1).name));
    y = T(:,9) - mean(T(:,9));  n = numel(y);  w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/(n-1));
    X = abs(fft(y.*w))*2/sum(w);  fx = (0:n-1)'*1000/n;  m = fx <= 250;
    subplot(3,1,i); semilogy(fx(m), X(m), 'Color', cc{i}, 'LineWidth', 1.4); grid on; ylim([1e-4 2]);
    ylabel('|a_y| (m/s^2)', 'FontSize', fsz); title([labsd{i} ' (100 % load, bolted mount)'], 'FontSize', 15); set(gca, 'FontSize', fsz);
    if i == 3, xlabel('Frequency (Hz)', 'FontSize', fsz); end
end
sv(f, FD, 'm16_dataset_spectra');
% -- F17 verification
f = newfig(); loglog(V.freqs, V.analytic(1,:), 'ro-', 'LineWidth', 2, 'MarkerSize', 9); hold on;
loglog(V.freqs, V.numeric(1,:), 'k+', 'LineWidth', 2, 'MarkerSize', 12);
loglog(V.freqs, V.analytic(2,:), 'bo-', 'LineWidth', 2, 'MarkerSize', 9); loglog(V.freqs, V.numeric(2,:), 'k+', 'LineWidth', 2, 'MarkerSize', 12);
if any(~isnan(V.simulink(:))), loglog(V.freqs, V.simulink(1,:), 'gs', 'MarkerSize', 12, 'LineWidth', 2); loglog(V.freqs, V.simulink(2,:), 'gs', 'MarkerSize', 12, 'LineWidth', 2); end
fmt([], 'Frequency (Hz)', 'Accelerance (m/s^2 per N)', 'Verification: analytic (circles), numerical (+), Simulink (squares)', 14);
sv(f, FD, 'm17_verification');
end

function f = newfig()
f = figure('Color', 'w', 'Position', [100 100 1300 800]);
if exist('OCTAVE_VERSION', 'builtin'), set(f, 'visible', 'off'); end
try, theme(f, 'light'); catch, end                      % MATLAB R2025a dark-mode safe
set(f, 'DefaultAxesColor', 'w', 'DefaultAxesXColor', 'k', 'DefaultAxesYColor', 'k', 'DefaultAxesZColor', 'k', ...
    'DefaultAxesGridColor', [0.15 0.15 0.15], 'DefaultAxesMinorGridColor', [0.3 0.3 0.3], 'DefaultTextColor', 'k');
end
function fmt(~, xl, yl, tl, fsz)
xlabel(xl, 'FontSize', fsz); ylabel(yl, 'FontSize', fsz); title(tl, 'FontSize', 16); grid on; set(gca, 'FontSize', fsz);
end
function sv(f, FD, name)
annotation(f, 'textbox', [0.80 0.005 0.19 0.04], 'String', 'SIMULATED DATA', 'EdgeColor', 'none', ...
    'Color', [0.7 0 0.13], 'FontAngle', 'italic', 'FontSize', 11, 'HorizontalAlignment', 'right');
fn = fullfile(FD, [name '.png']);
if exist('exportgraphics', 'file') || exist('exportgraphics', 'builtin')
    exportgraphics(f, fn, 'Resolution', 300);
else
    print(f, fn, '-dpng', '-r300');
end
close(f);
end
function M = readmatrix_(fn)
fid = fopen(fn); fgetl(fid); C = textscan(fid, '%f', 'Delimiter', ','); fclose(fid);
M = reshape(C{1}, 13, [])';
end
