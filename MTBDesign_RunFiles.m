%% Housekeeping
clc; clear; close all;


%% Run Files
% Frame Geometry (frame + suspension points, axle positions)
run("MTBDesign_FrameGeometry.m");

% Geometry Calculation (saddle, cockpit, grip, fork points)
run("MTBDesign_GeometryCalculation.m");

% CG Calculation (rider, bike, overall CG)
run("MTBDesign_CGCalculation.m");

% Statics
run("MTBDesign_Statics.m");

% Geometry Graph (bike, rider, and CG plot)
run("MTBDesign_GeometryGraph.m");