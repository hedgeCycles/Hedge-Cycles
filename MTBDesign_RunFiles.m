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

    poseResults.(riderPose).hip = rider.jointPos.Hip; % [mm]
    poseResults.(riderPose).joints = rider.jointPos; % all joint positions [mm]
    poseResults.(riderPose).riderCG = rider.CG; % [mm]
    poseResults.(riderPose).CG = CG; % rider + bike [mm]
    poseResults.(riderPose).statics = results; % level / desc / climb
end

% Geometry Graph (bike, rider, and CG plot)
run("MTBDesign_GeometryGraph.m");