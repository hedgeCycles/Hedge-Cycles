%% Housekeeping
clc; clear; close all;


%% Run Files
% Frame Geometry (frame + suspension points, axle positions)
run("MTBDesign_FrameGeometry.m");

% Geometry Calculation (saddle, cockpit, grip, fork points)
run("MTBDesign_GeometryCalculation.m");

% CG Calculation + Statics for every rider pose
poses = ["standing","hipsBack","seated"];   % seated last so the plot shows seated
for iPose = 1:length(poses)
    riderPose = poses(iPose);
    run("MTBDesign_CGCalculation.m");
    run("MTBDesign_Statics.m");

    results.(riderPose).hip = rider.jointPos.Hip; % [mm]
    results.(riderPose).joints = rider.jointPos; % all joint positions [mm]
    results.(riderPose).riderCG = rider.CG; % [mm]
    results.(riderPose).CG = CG; % rider + bike [mm]
    results.(riderPose).statics = results; % level / desc / climb
end

% Geometry Graph (bike, rider, and CG plot)
run("MTBDesign_GeometryGraph.m");