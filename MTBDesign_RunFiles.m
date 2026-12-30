%% Housekeeping
% Clearing the Workspace
clc; clear; close all;

% Exporting Command Window to Text File
if exist("MTBDesign_Results.txt","file"), delete("MTBDesign_Results.txt"); end
diary("MTBDesign_Results.txt");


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

% Drivetrain Calculation
run("MTBDesign_Drivetrain.m");

% Rear Suspension Geometry
run("MTBDesign_RearSusGeometry.m");

% Geometry Graph (bike, rider, and CG plot)
run("MTBDesign_GeometryGraph.m");

% Build Geometry Graph
run("MTBDesign_BuildGeometryGraph.m");

% Ending Text File Export
diary off;