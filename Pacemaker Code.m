%% ========================================================================
%  Artificial Pacemaker using Mamdani FPD Controller
%  Paper basis: Elnaggar et al. (2019)
%  What this script does:
%    1) Creates the Mamdani FIS (2 inputs, 1 output, 9 MFs each, 81 rules)
%    2) Saves the FIS to FPD_Controller.fis
%    3) Creates the Simulink model from the paper's Fig. 5 structure
%    4) Tries the official Fuzzy Logic Controller block first
%    5) If that is unavailable, tries Interpreted MATLAB Function block
%    6) If that is unavailable too, uses a MATLAB Function block fallback
%    7) Saves the completed model ready for simulation
%% ========================================================================

clear; clc; close all;

%% ---------------- USER CHOICE: SET POINT ----------------
% Allowed set-points from the paper: 80, 75, 60 bpm
SP = 80;

%% ---------------- PAPER CONTROLLER GAINS ----------------
% Table 2, trapezoidal + triangular membership functions
KP = 0.0176;
KD = 0.0061;

switch SP
    case 80
        KO = 70.01;
    case 75
        KO = 65.634;
    case 60
        KO = 52.5075;
    otherwise
        error('SP must be one of: 80, 75, or 60 bpm.');
end

%% ---------------- FILE/MODEL NAMES ----------------
MODEL_NAME    = 'Artificial_Pacemaker_FPD';
FIS_VAR_NAME  = 'FPD_fis';
FIS_BASE_NAME = 'FPD_Controller';
FIS_FILE_NAME = [FIS_BASE_NAME '.fis'];
HELPER_MFILE  = 'pacemaker_eval_fis.m';

%% ---------------- LOAD REQUIRED LIBRARIES ----------------
load_system('simulink');
try, load_system('fuzzy'); catch, end
try, load_system('fuzzylogic'); catch, end

%% ========================================================================
%% PART 1: BUILD THE MAMDANI FIS
%% ========================================================================

useNewAPI = ~isempty(which('mamfis'));

if useNewAPI
    fis = mamfis('Name', FIS_BASE_NAME, ...
                 'AndMethod', 'min', ...
                 'OrMethod', 'max', ...
                 'ImplicationMethod', 'min', ...
                 'AggregationMethod', 'max', ...
                 'DefuzzificationMethod', 'centroid');
else
    fis = newfis(FIS_BASE_NAME, 'mamdani', 'min', 'max', 'min', 'max', 'centroid');
end

% Universe of discourse: [-1, 1]
% Labels used in the paper:
% ES, VS, MS, S, Zero, L, ML, VL, EL
labels = {'ES','VS','MS','S','Zero','L','ML','VL','EL'};
centers = -1:0.25:1;

% Two edge trapezoids + seven triangles
mfTypes  = cell(1,9);
mfParams = cell(1,9);

% Edge membership functions chosen to saturate at discourse limit
mfTypes{1}  = 'trapmf';
mfParams{1} = [-1.25 -1.25 -1.00 -0.75];

for k = 2:8
    mfTypes{k}  = 'trimf';
    mfParams{k} = [centers(k)-0.25, centers(k), centers(k)+0.25];
end

mfTypes{9}  = 'trapmf';
mfParams{9} = [0.75 1.00 1.25 1.25];

if useNewAPI
    fis = addInput(fis, [-1 1], 'Name', 'error');
    fis = addInput(fis, [-1 1], 'Name', 'change_of_error');
    fis = addOutput(fis, [-1 1], 'Name', 'pace');

    for k = 1:9
        fis = addMF(fis, 'error',           mfTypes{k}, mfParams{k}, 'Name', labels{k});
        fis = addMF(fis, 'change_of_error', mfTypes{k}, mfParams{k}, 'Name', labels{k});
        fis = addMF(fis, 'pace',            mfTypes{k}, mfParams{k}, 'Name', labels{k});
    end
else
    fis = addvar(fis, 'input',  'error',           [-1 1]);
    fis = addvar(fis, 'input',  'change_of_error', [-1 1]);
    fis = addvar(fis, 'output', 'pace',            [-1 1]);

    for k = 1:9
        fis = addmf(fis, 'input',  1, labels{k}, mfTypes{k}, mfParams{k});
        fis = addmf(fis, 'input',  2, labels{k}, mfTypes{k}, mfParams{k});
        fis = addmf(fis, 'output', 1, labels{k}, mfTypes{k}, mfParams{k});
    end
end

% Exact 81-rule table from Table 1 of the paper.
% Mapping: ES=1 VS=2 MS=3 S=4 Zero=5 L=6 ML=7 VL=8 EL=9
ruleTable = [ ...
    1 2 3 3 3 4 7 6 6;  % error = ES
    1 2 3 3 3 3 6 6 6;  % error = VS
    2 2 2 3 3 4 4 6 7;  % error = MS
    2 3 3 4 4 4 6 6 7;  % error = S
    3 3 4 4 5 6 7 7 7;  % error = Zero
    3 4 4 6 6 7 7 8 8;  % error = L
    4 4 6 6 7 7 7 8 8;  % error = ML
    4 6 6 7 7 7 8 8 9;  % error = VL
    6 6 7 7 7 8 8 9 9]; % error = EL

ruleList = zeros(81,5);
idx = 1;
for i = 1:9
    for j = 1:9
        ruleList(idx,:) = [i j ruleTable(i,j) 1 1];
        idx = idx + 1;
    end
end

if useNewAPI
    fis = addRule(fis, ruleList);
else
    fis = addrule(fis, ruleList);
end

assignin('base', FIS_VAR_NAME, fis);
assignin('base', FIS_BASE_NAME, fis);
save_fis_robust(fis, FIS_FILE_NAME);
write_evalfis_helper(HELPER_MFILE, FIS_VAR_NAME, FIS_FILE_NAME, FIS_BASE_NAME);
rehash;

fprintf('[OK] FIS created and saved as %s\n', FIS_FILE_NAME);
fprintf('[OK] Helper evaluator file created: %s\n', HELPER_MFILE);

%% ========================================================================
%% PART 2: BUILD THE SIMULINK MODEL
%% ========================================================================

if bdIsLoaded(MODEL_NAME)
    close_system(MODEL_NAME, 0);
end
if exist([MODEL_NAME '.slx'], 'file')
    delete([MODEL_NAME '.slx']);
end

new_system(MODEL_NAME);
open_system(MODEL_NAME);

set_param(MODEL_NAME, ...
    'Solver', 'ode45', ...
    'StartTime', '0', ...
    'StopTime', '10', ...
    'MaxStep', '0.005', ...
    'RelTol', '1e-5', ...
    'AbsTol', '1e-7');

%% ---------------- BLOCK POSITIONS ----------------
pos.Step        = [30 185 70 215];
pos.Sum         = [110 182 140 218];
pos.Pacemaker   = [180 175 295 225];
pos.KP          = [340 145 395 180];
pos.Derivative  = [340 220 395 255];
pos.KD          = [435 220 490 255];
pos.MuxIn       = [530 155 535 255];
pos.DisplayIn   = [560 40 660 80];
pos.Fuzzy       = [595 175 740 235];
pos.DisplayFuz  = [745 40 845 80];
pos.KO          = [785 175 840 210];
pos.DisplayDef  = [860 40 980 80];
pos.Heart       = [885 170 1015 225];
pos.MuxOut      = [1050 145 1055 250];
pos.DisplayHR   = [1120 155 1215 195];
pos.Scope       = [1110 245 1265 335];

%% ---------------- ADD BASIC BLOCKS ----------------
add_block('simulink/Sources/Step', [MODEL_NAME '/Step'], ...
    'Time', '0', ...
    'Before', '0', ...
    'After', num2str(SP), ...
    'SampleTime', '0', ...
    'Position', pos.Step);

add_block('simulink/Math Operations/Sum', [MODEL_NAME '/Sum'], ...
    'Inputs', '+-', ...
    'IconShape', 'round', ...
    'Position', pos.Sum);

add_block('simulink/Continuous/Transfer Fcn', [MODEL_NAME '/Pacemaker'], ...
    'Numerator', '[8]', ...
    'Denominator', '[1 8]', ...
    'Position', pos.Pacemaker);

add_block('simulink/Math Operations/Gain', [MODEL_NAME '/KP'], ...
    'Gain', num2str(KP), ...
    'Position', pos.KP);

add_block('simulink/Continuous/Derivative', [MODEL_NAME '/Derivative'], ...
    'Position', pos.Derivative);

add_block('simulink/Math Operations/Gain', [MODEL_NAME '/KD'], ...
    'Gain', num2str(KD), ...
    'Position', pos.KD);

add_block('simulink/Signal Routing/Mux', [MODEL_NAME '/Controller Input'], ...
    'Inputs', '2', ...
    'Position', pos.MuxIn);

add_block('simulink/Sinks/Display', [MODEL_NAME '/Controller Input Display'], ...
    'Position', pos.DisplayIn);

%% ---------------- ADD CONTROLLER BLOCK ----------------
[controllerBlockPath, controllerMode] = add_controller_block_robust(MODEL_NAME, pos.Fuzzy);
configure_controller_block(controllerBlockPath, controllerMode, FIS_VAR_NAME, FIS_FILE_NAME, FIS_BASE_NAME);

add_block('simulink/Sinks/Display', [MODEL_NAME '/Controller Output'], ...
    'Position', pos.DisplayFuz);

add_block('simulink/Math Operations/Gain', [MODEL_NAME '/KO'], ...
    'Gain', num2str(KO), ...
    'Position', pos.KO);

add_block('simulink/Sinks/Display', [MODEL_NAME '/Defuzzification Output'], ...
    'Position', pos.DisplayDef);

add_block('simulink/Continuous/Transfer Fcn', [MODEL_NAME '/Heart'], ...
    'Numerator', '[169]', ...
    'Denominator', '[1 20.8 0]', ...
    'Position', pos.Heart);

add_block('simulink/Signal Routing/Mux', [MODEL_NAME '/Output Mux'], ...
    'Inputs', '2', ...
    'Position', pos.MuxOut);

add_block('simulink/Sinks/Display', [MODEL_NAME '/Heart Pace'], ...
    'Position', pos.DisplayHR);

add_block('simulink/Sinks/Scope', [MODEL_NAME '/Check Step Response Characteristics'], ...
    'NumInputPorts', '1', ...
    'Position', pos.Scope);

%% ---------------- CONNECTIONS ----------------
add_line(MODEL_NAME, 'Step/1',      'Sum/1',                             'autorouting', 'on');
add_line(MODEL_NAME, 'Sum/1',       'Pacemaker/1',                       'autorouting', 'on');
add_line(MODEL_NAME, 'Pacemaker/1', 'KP/1',                              'autorouting', 'on');
add_line(MODEL_NAME, 'Pacemaker/1', 'Derivative/1',                      'autorouting', 'on');
add_line(MODEL_NAME, 'Derivative/1','KD/1',                              'autorouting', 'on');
add_line(MODEL_NAME, 'KP/1',        'Controller Input/1',                'autorouting', 'on');
add_line(MODEL_NAME, 'KD/1',        'Controller Input/2',                'autorouting', 'on');
add_line(MODEL_NAME, 'Controller Input/1', [get_param(controllerBlockPath,'Name') '/1'], 'autorouting', 'on');
add_line(MODEL_NAME, 'Controller Input/1', 'Controller Input Display/1', 'autorouting', 'on');
add_line(MODEL_NAME, [get_param(controllerBlockPath,'Name') '/1'], 'Controller Output/1', 'autorouting', 'on');
add_line(MODEL_NAME, [get_param(controllerBlockPath,'Name') '/1'], 'KO/1', 'autorouting', 'on');
add_line(MODEL_NAME, 'KO/1',        'Defuzzification Output/1',          'autorouting', 'on');
add_line(MODEL_NAME, 'KO/1',        'Heart/1',                           'autorouting', 'on');
add_line(MODEL_NAME, 'Heart/1',     'Sum/2',                             'autorouting', 'on');
add_line(MODEL_NAME, 'Heart/1',     'Heart Pace/1',                      'autorouting', 'on');
add_line(MODEL_NAME, 'Step/1',      'Output Mux/1',                      'autorouting', 'on');
add_line(MODEL_NAME, 'Heart/1',     'Output Mux/2',                      'autorouting', 'on');
add_line(MODEL_NAME, 'Output Mux/1','Check Step Response Characteristics/1', 'autorouting', 'on');

%% ---------------- SAVE ----------------
save_system(MODEL_NAME);
open_system(MODEL_NAME);

fprintf('[OK] Simulink model created: %s.slx\n', MODEL_NAME);
fprintf('[OK] Controller implementation used: %s\n', controllerMode);
fprintf('Set point = %g bpm | KP = %.4f | KD = %.4f | KO = %.4f\n', SP, KP, KD, KO);
fprintf('Now press Run in Simulink, or type: sim(''%s'');\n', MODEL_NAME);

%% ========================================================================
%% LOCAL FUNCTIONS
%% ========================================================================
function save_fis_robust(fisObj, fileName)
    try
        writeFIS(fisObj, fileName);
        return;
    catch
    end

    try
        writefis(fisObj, fileName);
        return;
    catch
    end

    try
        [folderPart, namePart, extPart] = fileparts(fileName);
        if isempty(extPart)
            target = fileName;
        else
            target = fullfile(folderPart, namePart);
        end
        fisObj.save(target);
        return;
    catch ME
        error('Could not save FIS file. Original error: %s', ME.message);
    end
end

function write_evalfis_helper(helperFileName, fisVarName, fisFileName, fisBaseName)
    fid = fopen(helperFileName, 'w');
    if fid < 0
        error('Could not create helper file: %s', helperFileName);
    end

    fprintf(fid, 'function y = pacemaker_eval_fis(u)\n');
    fprintf(fid, '%% Auto-generated helper for Simulink fallback path\n');
    fprintf(fid, 'persistent fisObj\n');
    fprintf(fid, 'if isempty(fisObj)\n');
    fprintf(fid, '    try\n');
    fprintf(fid, '        fisObj = evalin(''base'', ''%s'');\n', fisVarName);
    fprintf(fid, '    catch\n');
    fprintf(fid, '        try\n');
    fprintf(fid, '            fisObj = evalin(''base'', ''%s'');\n', fisBaseName);
    fprintf(fid, '        catch\n');
    fprintf(fid, '            fisObj = readfis(''%s'');\n', fisFileName);
    fprintf(fid, '        end\n');
    fprintf(fid, '    end\n');
    fprintf(fid, 'end\n');
    fprintf(fid, 'u = double(u(:)'');\n');
    fprintf(fid, 'u = max(min(u,1),-1); %% clamp to discourse [-1,1]\n');
    fprintf(fid, 'try\n');
    fprintf(fid, '    y = evalfis(fisObj, u);\n');
    fprintf(fid, 'catch\n');
    fprintf(fid, '    y = evalfis(u, fisObj);\n');
    fprintf(fid, 'end\n');
    fprintf(fid, 'if isempty(y)\n');
    fprintf(fid, '    y = 0;\n');
    fprintf(fid, 'end\n');
    fprintf(fid, 'if numel(y) > 1\n');
    fprintf(fid, '    y = y(1);\n');
    fprintf(fid, 'end\n');
    fprintf(fid, 'y = double(y);\n');
    fprintf(fid, 'end\n');
    fclose(fid);
end

function [blkPath, modeUsed] = add_controller_block_robust(modelName, position)
    blkPath = [modelName '/Fuzzy Controller'];

    fuzzyCandidates = { ...
        'fuzzylogic/Fuzzy Logic Controller', ...
        'fuzzy/Fuzzy Logic Controller', ...
        'fuzzylogic/Fuzzy Logic Controller with Ruleviewer', ...
        'fuzzy/Fuzzy Logic Controller with Ruleviewer', ...
        'fuzzylogic/General FIS Evaluator', ...
        'fuzzy/General FIS Evaluator'};

    for k = 1:numel(fuzzyCandidates)
        try
            add_block(fuzzyCandidates{k}, blkPath, 'Position', position);
            modeUsed = 'Official Fuzzy Logic Controller block';
            return;
        catch
        end
    end

    interpretedCandidates = { ...
        'simulink/User-Defined Functions/Interpreted MATLAB Function', ...
        'simulink/User-Defined Functions/Interpreted MATLAB Fcn'};

    for k = 1:numel(interpretedCandidates)
        try
            add_block(interpretedCandidates{k}, blkPath, 'Position', position);
            modeUsed = 'Interpreted MATLAB Function fallback using evalfis';
            return;
        catch
        end
    end

    try
        add_block('simulink/User-Defined Functions/MATLAB Function', ...
                  blkPath, 'Position', position);
        modeUsed = 'MATLAB Function fallback using evalfis helper';
        return;
    catch ME
        error(['Could not add the official fuzzy block, the Interpreted MATLAB ' ...
               'Function block, or the MATLAB Function block. Original error: ' ME.message]);
    end
end

function configure_controller_block(blkPath, modeUsed, fisVarName, fisFileName, fisBaseName)
    if strcmp(modeUsed, 'Official Fuzzy Logic Controller block')
        attach_fis_to_fuzzy_block(blkPath, fisVarName, fisFileName, fisBaseName);
        try
            set_param(blkPath, 'NamePlacement', 'alternate');
        catch
        end
        return;
    end

    if strcmp(modeUsed, 'Interpreted MATLAB Function fallback using evalfis')
        set_interpreted_fcn_params(blkPath);
        return;
    end

    if strcmp(modeUsed, 'MATLAB Function fallback using evalfis helper')
        populate_matlab_function_block(blkPath);
        return;
    end

    error('Unknown controller mode: %s', modeUsed);
end

function set_interpreted_fcn_params(blkPath)
    ok = false;

    paramSets = { ...
        {'MATLABFcn', 'pacemaker_eval_fis(u)'}, ...
        {'Fcn',       'pacemaker_eval_fis(u)'}};

    for k = 1:numel(paramSets)
        try
            set_param(blkPath, paramSets{k}{1}, paramSets{k}{2});
            ok = true;
            break;
        catch
        end
    end

    if ~ok
        p = get_param(blkPath, 'DialogParameters');
        names = fieldnames(p);
        for k = 1:numel(names)
            try
                set_param(blkPath, names{k}, 'pacemaker_eval_fis(u)');
                ok = true;
                break;
            catch
            end
        end
    end

    if ~ok
        error('Interpreted MATLAB Function block was added, but its expression parameter could not be set.');
    end

    try
        set_param(blkPath, 'OutputDimensions', '1');
    catch
    end
end

function populate_matlab_function_block(blkPath)
    try
        rt = sfroot;
        chart = find(rt, '-isa', 'Stateflow.EMChart', 'Path', blkPath);
        if isempty(chart)
            error('Could not locate Stateflow.EMChart object for MATLAB Function block.');
        end

        scriptText = [ ...
            'function y = fcn(u)' newline ...
            '%#codegen' newline ...
            'coder.extrinsic(''pacemaker_eval_fis'');' newline ...
            'y = 0;' newline ...
            'tmp = pacemaker_eval_fis(u);' newline ...
            'y = double(tmp);' newline ...
            'end' newline];

        chart.Script = scriptText;
    catch ME
        error('MATLAB Function block was added, but its code could not be populated: %s', ME.message);
    end
end

function attach_fis_to_fuzzy_block(blkPath, fisVarName, fisFileName, fisBaseName)
    p = get_param(blkPath, 'DialogParameters');
    names = fieldnames(p);

    if ismember('FISSource', names)
        try
            set_param(blkPath, 'FISSource', 'Workspace');
        catch
            try
                set_param(blkPath, 'FISSource', 'Dialog');
            catch
                try
                    set_param(blkPath, 'FISSource', 'File');
                catch
                end
            end
        end
    end

    paramCandidates = {'FIS', 'fis', 'FISName', 'FISFileName', 'fisfile'};
    valueCandidates = {fisVarName, fisFileName, fisBaseName};

    for i = 1:numel(paramCandidates)
        if ismember(paramCandidates{i}, names)
            for j = 1:numel(valueCandidates)
                try
                    set_param(blkPath, paramCandidates{i}, valueCandidates{j});
                    return;
                catch
                end
            end
        end
    end

    for i = 1:numel(names)
        for j = 1:numel(valueCandidates)
            try
                set_param(blkPath, names{i}, valueCandidates{j});
                return;
            catch
            end
        end
    end

    error('Fuzzy block was added, but the FIS could not be attached automatically.');
end
