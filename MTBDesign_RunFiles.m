%% Housekeeping
% Clearing the Workspace
clc; clear; close all;


%% Run Files (iterate until the sag geometry converges)
tol = 0.05; % [mm]
maxIter = 10;

for iter = 1:maxIter
    % Start each pass clean
    close all; clc;

    % Keep only the latest pass in the results file
    diary off;

    if exist("MTBDesign_Results.txt","file")
        delete("MTBDesign_Results.txt"); 
    end

    diary("MTBDesign_Results.txt");

    % Frame Geometry (frame + suspension points, axle positions)
    run("MTBDesign_FrameGeometry.m");

    % Geometry Calculation (saddle, cockpit, grip, fork points)
    run("MTBDesign_GeometryCalculation.m");

    % CG Calculation + Statics for every rider pose
    poses = ["standing","hipsBack","seated"]; % seated last so the plot shows seated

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

    % New values from the linkage
    dRNew = wheelTravel(iPick,jPick,kPick); % rear axle travel [mm]
    sigmaRNew = sagFraction(iPick,jPick,kPick); % sag fraction
    dxSagNew = RPosSag(1) - AFrame(1); % horizontal axle shift top-out -> sag [mm]

    % Convergence check (all in mm)
    change = max(abs([dRNew - dR, (sigmaRNew - sigmaR) * dR, dxSagNew - dxSag]));
    fprintf("Pass %d: dR = %.2f mm, sigmaR = %.4f, dxSag = %.2f mm, change = %.3f mm\n", ...
        iter, dRNew, sigmaRNew, dxSagNew, change);

    dR = dRNew;
    sigmaR = sigmaRNew;
    dxSag = dxSagNew;

    if change < tol
        break; 
    end
end

% Suspension Kinematics
run("MTBDesign_SuspensionKinematics.m");

% Shock Setup
run("MTBDesign_ShockSetup.m");

% Inertia Calculation
run("MTBDesign_InertiaCalculation.m");

% Lateral Dynamics
run("MTBDesign_LateralDynamics.m");

% Rider Loads - Braking
run("MTBDesign_RiderLoadsBraking.m");

% Rider Loads - Pedaling
run("MTBDesign_RiderLoadsPedaling.m");

% Rider Loads - Bottom Out Landing
run("MTBDesign_BottomOutLanding.m");

% Geometry Graph (bike, rider, and CG plot)
run("MTBDesign_GeometryGraph.m");

% Build Geometry Graph
run("MTBDesign_BuildGeometryGraph.m");

% Export Frame Points to CSV
run("MTBDesign_ExportPoints.m");

% Ending Text File Export
diary off;