%% Housekeeping
clc; clear; close all;


%% Run Options
opts.statics = true; % MTBDesign_Statics.m
opts.latDyn = true; % MTBDesign_LateralDynamics.m
opts.kinematics = true; % MTBDesign_SuspensionKinematics.m (skipped if file not found)
opts.cg = true; % MTBDesign_CGCalculation.m
opts.geomCalc = true; % MTBDesign_GeometryCalculation.m
opts.geomGraph = true; % MTBDesign_GeometryGraph.m
opts.saveMat = false; % save results to MTBDesign_Results.mat

results = struct();
runTimes = struct();
fprintf('\n#################### MTB DESIGN - RUN ALL ####################\n');


%% Frame Geometry (always runs -- every other module depends on it)
t0 = tic;
run('MTBDesign_FrameGeometry.m');
checkWorkspace(exist('opts', 'var'), 'MTBDesign_FrameGeometry.m');
runTimes.geom = toc(t0);

results.geom = struct( ...
    'theta', theta, 'thetaSag', thetaSag, ... % head angle [deg]
    'w', w, 'wSag', wSag, ...                 % wheelbase [mm]
    'hBB', hBB, 'hBBSag', hBBSag, ...         % BB height [mm]
    'stack', S, 'reach', Re, ...              % [mm]
    'trailMech', tm, 'trailGround', c, ...    % [mm]
    'RPos', RPos, 'FPos', FPos);              % axle positions, BB origin [mm]


%% Statics
if opts.statics
    t0 = tic;
    run('MTBDesign_Statics.m');
    checkWorkspace(exist('opts', 'var'), 'MTBDesign_Statics.m');
    runTimes.statics = toc(t0);

    results.statics = data;
    clear data % LateralDynamics also writes to "data" -- keep them separate
end


%% Lateral Dynamics
if opts.latDyn
    t0 = tic;
    run('MTBDesign_LateralDynamics.m');
    checkWorkspace(exist('opts', 'var'), 'MTBDesign_LateralDynamics.m');
    runTimes.latDyn = toc(t0);

    results.latdyn = data;
    clear data
end


%% Geometry Calculation
if opts.geomCalc
    t0 = tic;
    run('MTBDesign_GeometryCalculation.m');
    checkWorkspace(exist('opts', 'var'), 'MTBDesign_GeometryCalculation.m');
    runTimes.geomCalc = toc(t0);

    results.geomCalc = data;
    clear data
end


%% CG Calculation
if opts.cg
    t0 = tic;
    run('MTBDesign_CGCalculation.m');
    checkWorkspace(exist('opts', 'var'), 'MTBDesign_CGCalculation.m');
    runTimes.cg = toc(t0);

    results.cg = data;
    clear data
end


%% Geometry Graph
if opts.geomGraph
    t0 = tic;
    run('MTBDesign_GeometryGraph.m');
    checkWorkspace(exist('opts', 'var'), 'MTBDesign_GeometryGraph.m');
    runTimes.geomGraph = toc(t0);

    results.geomGraph = data;
    clear data
end


%% Suspension Kinematics
if opts.kinematics
    if exist('MTBDesign_SuspensionKinematics.m', 'file')
        t0 = tic;
        run('MTBDesign_SuspensionKinematics.m');
        checkWorkspace(exist('opts', 'var'), 'MTBDesign_SuspensionKinematics.m');
        runTimes.kin = toc(t0);

        if exist('kin', 'var'); results.kin = kin; end % store its outputs in a "kin" struct
    else
        fprintf('\n[skip] MTBDesign_SuspensionKinematics.m not found\n');
    end
end


%% Summary
fprintf('\n######################### SUMMARY ##########################\n');

g_ = results.geom;
fprintf('\n--- Frame geometry ---\n');
fprintf('%-28s %10s %10s\n', 'Parameter', 'Static', 'Sag');
fprintf('%s\n', repmat('-', 1, 50));
fprintf('%-28s %10.2f %10.2f\n', 'Head angle [deg]', g_.theta, g_.thetaSag);
fprintf('%-28s %10.1f %10.1f\n', 'Wheelbase [mm]', g_.w, g_.wSag);
fprintf('%-28s %10.1f %10.1f\n', 'BB height [mm]', g_.hBB, g_.hBBSag);
fprintf('%-28s %10.1f\n', 'Stack [mm]', g_.stack);
fprintf('%-28s %10.1f\n', 'Reach [mm]', g_.reach);
fprintf('%-28s %10.1f\n', 'Mech. trail [mm]', g_.trailMech);
fprintf('%-28s %10.1f\n', 'Ground trail [mm]', g_.trailGround);

if isfield(results, 'statics')
    s_ = results.statics;
    fprintf('\n--- Statics ---\n');
    fprintf('%-38s %8.1f %%\n', 'Front load, level ground', 100*s_.level.frontFrac);
    fprintf('%-38s %8.1f deg\n', 'Steepest descent before pitch-over', s_.desc.thMax);
    fprintf('%-38s %8.1f deg\n', 'Steepest climb before front lift', s_.climb.thMax);
end

if isfield(results, 'latdyn')
    l_ = results.latdyn;
    fprintf('\n--- Lateral dynamics ---\n');
    fprintf('%-38s %6.2f m/s (%5.1f km/h)\n', 'Weave speed (stable above)', l_.vWeave, 3.6*l_.vWeave);
    fprintf('%-38s %6.2f m/s (%5.1f km/h)\n', 'Capsize speed (unstable above)', l_.vCapsize, 3.6*l_.vCapsize);
    fprintf('%-38s %s\n', 'Rideable at 2-4 m/s', string(l_.rideableLow));
end

fprintf('\n--- Run time ---\n');
mods = fieldnames(runTimes);
for k = 1:numel(mods)
    fprintf('%-12s %6.2f s\n', mods{k}, runTimes.(mods{k}));
end
fprintf('############################################################\n');

if opts.saveMat
    save('MTBDesign_Results.mat', 'results');
    fprintf('Saved results to MTBDesign_Results.mat\n');
end


%% Local Functions -------------------------------------------------------
function checkWorkspace(optsExists, scriptName)
% Stops with a clear message if a called script wiped the workspace.
if ~optsExists
    error(['%s cleared the workspace. Remove "clc; clear; close all;" ' ...
        'from it so it can run from MTBDesign_Run.m.'], scriptName);
end
end