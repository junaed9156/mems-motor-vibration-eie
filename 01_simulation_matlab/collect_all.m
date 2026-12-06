%% collect_all.m
%  Gathers every updated result of the motor study into ONE MATLAB folder:
%  MotorSim\matlab\all_results   (all data SIMULATED, none measured)
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
out  = fullfile(here, 'all_results');
if ~exist(out, 'dir'), mkdir(out); end
items = { ...
  fullfile(root,'data'),                           'python_dataset_csv'; ...
  fullfile(here,'study_results','dataset_csv'),    'matlab_dataset_csv'; ...
  fullfile(here,'study_results','figures'),        'matlab_figures'; ...
  fullfile(here,'simulink_results'),               'simulink_results'; ...
  fullfile(root,'figures'),                        'python_figures'; ...
  fullfile(root,'board'),                          'board_analysis'; ...
  fullfile(root,'results'),                        'classifier_results'; ...
  fullfile(root,'report'),                         'reports'; ...
  fullfile(root,'python'),                         'python_code'; ...
  fullfile(root,'firmware'),                       'esp32_firmware'};
for k = 1:size(items,1)
    if exist(items{k,1},'dir')
        copyfile(items{k,1}, fullfile(out, items{k,2}));
    end
end
% tables of the MATLAB study
T = dir(fullfile(here,'study_results','*.csv'));
tdir = fullfile(out,'matlab_tables'); if ~exist(tdir,'dir'), mkdir(tdir); end
for k = 1:numel(T), copyfile(fullfile(T(k).folder,T(k).name), tdir); end
% scripts
sdir = fullfile(out,'matlab_scripts'); if ~exist(sdir,'dir'), mkdir(sdir); end
S = dir(fullfile(here,'*.m'));
for k = 1:numel(S), copyfile(fullfile(S(k).folder,S(k).name), sdir); end
% sample counts
nfiles = 0; nsamp = 0;
for d = {'python_dataset_csv','matlab_dataset_csv'}
    F = dir(fullfile(out,d{1},'R*.csv'));
    for k = 1:numel(F)
        nfiles = nfiles + 1;
        fid = fopen(fullfile(F(k).folder,F(k).name)); c = textscan(fid,'%s%*[^\n]','HeaderLines',1); fclose(fid);
        nsamp = nsamp + numel(c{1});
    end
end
fprintf('Done. %d run files, %d samples in total.\nAll results: %s\n', nfiles, nsamp, out);
winopen(out)
